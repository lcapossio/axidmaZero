// axidmaZero - RX packet scheduler
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One per PKT_RX queue (docs/architecture.md section 9, RX payload path),
// between the SQ fetch, the RX port (axidmaz_rx_port), the write mover's
// command arbiter and the CQ publisher. SPILL admits and publishes each
// buffer independently, using the same physical END and info per packet.
//
//   sq_fetch entries -> take -> admit (port) -> issue pieces -> results
//                                     retire (outcome) -> push -> cq_pub
//
// Every stage works in SQ order on one ring of 2^PKT_LOG2 entries (the
// TAG CTX). An entry is NEW (fetched, no packet yet), PLACED (a packet
// admitted to it), ABORT (retired by STOP or a fault before any packet)
// or REJECT (rejected by validation: the faulting entry).
//
//   - Take: while the ring has room, outside a global reset and before a
//     fault (after a rejection the owed entries up to it are still
//     taken). A rejected entry is REJECT at once.
//   - Admit, at the oldest undecided entry: while RUNNING the port admits
//     a packet to a NEW entry (adm_take) when the CQ has a slot for it
//     (cq_accepted + reserved + 1 - cq_consumer <= 2^cfg_cq_log2,
//     reserved counting PLACED entries not yet given to cq_pub). The
//     head NEW entry reaches the port through a registered offer:
//     adm_room: the offer; adm_res: the offer and the slot; adm_nores:
//     no entry (none in the ring or offered by sq_fetch) or no slot,
//     confirmed (not while the offer or the credit refreshes, when the
//     port holds). Outside RUNNING (STOPPING, FAULT)
//     a NEW entry becomes ABORT: no packet for it (STOP policy of stage
//     1, open decision 17).
//   - Issue, PLACED entries in order (movers.md section 10, CHUNK rule):
//     the port's push_pos and END FIFO tell how many bytes of the packet
//     the FIFO holds and whether its END is there. A piece of CHUNK bytes
//     goes once the FIFO holds them; once END is there, CHUNK pieces while
//     more than CHUNK bytes remain, then the last piece, whose LEN is
//     what the buffer still allows (at most CHUNK; an empty packet still
//     gets one, for its END beat). An END beat without bytes (end_empty)
//     must be consumed too: the last piece then needs more room than the
//     bytes left, so it goes only with fewer than CHUNK left, possibly
//     none after the CHUNK pieces. One MOVE per piece to ADDR + bytes
//     planned, STREAM, no TRUNC (the port cut the packet at its budget).
//     A command offered stays offered until taken (it counts as issued).
//   - Results come in command order; TAG CTX locates the entry. BYTES add
//     up to what the entry consumed. WINDOW is BOUNDS and always halts;
//     RESP is AXI_WR_PAYLOAD and halts unless cfg_nonhalt. A halting
//     result stops the entry's pieces.
//   - Retire, in order, once decided: REJECT and ABORT at once; PLACED
//     once its pieces are issued (or stopped), every result is in, and
//     the port's record of the packet is there. ACTUAL_BYTES = consumed
//     bytes less the RX offset (if any consumed), PACKET_BYTES = bytes
//     seen; BAD_FRAME = an error flag or an empty packet; TRUNCATED =
//     truncated or cut; ERROR + CLASS = a payload error or the rejection;
//     else ABORTED = ABORT, or a packet cut by STOP or a fault.
//   - Push: one completion per clock to cq_pub, owed ones only, every one
//     with cpl_last (an RX entry is its own publication group).
//   - Fault (abi.md section 12): the first one decides, from sq_fetch
//     (f_*: a rejection with its entry, or a failed fetch without one),
//     x_fault (no entry: CQ or status write failure, doorbell, watchdog),
//     a halting result (its entry), or the queue entering FAULT by itself.
//     With an entry the boundary is the entry after it; without, the
//     retired entries (the one retiring on that clock included).
//     Same-clock faults: one without an entry wins, then a result (its
//     entry is older than any rejected one). flt_valid / flt_end tell
//     cq_pub. Unless a rejection decided, f_cancel discards sq_fetch's
//     buffer. After the fault no piece goes to an entry past the boundary
//     or to one whose payload failed (first fault or later): once its
//     issued pieces are back, skip has the port pop the rest of its packet
//     (without waiting for its END position, so a full FIFO cannot stall
//     it), and once nothing is left but the END, the entry retires on its
//     END position without a pop (no empty piece); the owed entries after
//     it go on. Once the issued
//     pieces have all returned (so their bytes left the FIFO) and no owed
//     entry has pieces or a skip left, drain pops the FIFO and the END
//     positions without the mover until the queue resets.
//   - cancel (global reset): nothing more is taken, admitted, issued or
//     retired; an offered command stays offered; every result is taken.
//   - busy (folded into MEM_QUIESCENT): an entry in the ring, a command
//     offered or a result outstanding, END positions left while draining,
//     or the fault being reported. Under cancel: commands and results
//     only.
//   - q_reset (the queue entered DISABLED) restarts every sequence at 0.

`timescale 1ns/1ps

module axidmaz_rx_sched #(
    parameter integer QUEUE       = 1,         // CMD.QUEUE
    parameter integer P_ADDR_BITS = 32,
    parameter integer DW_LOG2     = 3,         // mover bus bytes, log2
    parameter integer RX_OFFSET   = 0,         // CAPS0.RX_OFFSET built
    parameter [31:0]  MAX_LEN     = 32'd1518,
    parameter integer CHUNK       = 256,       // piece bytes, a multiple of the bus width
    parameter integer PKT_LOG2    = 3,         // entry ring, log2
    parameter integer RING_LOG2_MAX = 16,      // largest CQ ring CONFIGURE accepts, log2
    parameter integer POS_W       = 32,        // FIFO byte position width (axidmaz_rxq)
    parameter integer RECORD_LOG2 = 0          // nonzero when validation writes the record ring
) (
    input  wire                   clk,
    input  wire                   rst_n,
    // queue (axidmaz_queue_csr)
    input  wire [2:0]             state,
    input  wire                   q_reset,
    input  wire                   cancel,          // global reset
    input  wire [3:0]             gen,
    input  wire                   cfg_nonhalt,
    input  wire                   cfg_spill,
    input  wire [3:0]             cfg_p_cache,
    input  wire [2:0]             cfg_p_prot,
    input  wire [3:0]             cfg_qos,
    input  wire [4:0]             cfg_cq_log2,
    input  wire [31:0]            cfg_max_packet,
    input  wire [6:0]             cfg_rx_offset,
    input  wire [31:0]            cq_consumer,
    // SQ fetch (axidmaz_sq_fetch)
    input  wire                   ent_valid,
    input  wire                   ent_pending,   // fetched into a shared store, possibly awaiting refill
    output wire                   ent_ready,
    input  wire [P_ADDR_BITS-1:0] ent_addr,
    input  wire [31:0]            ent_len,
    input  wire [31:0]            ent_cookie,
    input  wire [7:0]             ent_class,
    input  wire [31:0]            sq_consumer,
    input  wire                   record_valid,
    input  wire [255:0]           record_entry,
    input  wire [7:0]             record_class,
    input  wire                   f_fault,
    input  wire [7:0]             f_fault_class,
    input  wire                   f_fault_has_seq,
    input  wire [31:0]            f_fault_seq,
    output reg                    f_cancel,        // pulse: discard sq_fetch's buffer
    // faults without an SQ entry from elsewhere (cq_pub, doorbell, watchdog)
    input  wire                   x_fault,
    input  wire [7:0]             x_fault_class,
    // RX port (axidmaz_rx_port)
    output wire                   adm_res,
    output wire                   adm_room,
    output wire [31:0]            adm_budget,
    output wire [31:0]            adm_space,       // adm_budget - offset
    output wire                   adm_nores,       // no SQ entry or no CQ credit (not merely refreshing)
    input  wire                   adm_take,
    input  wire                   inf_valid,
    output wire                   inf_ready,
    input  wire [31:0]            inf_seen,
    input  wire                   inf_bad,
    input  wire                   inf_trunc,
    input  wire                   inf_cut,
    input  wire [POS_W-1:0]       push_pos,
    input  wire                   end_valid,
    output wire                   end_ready,
    input  wire [POS_W-1:0]       end_pos,
    input  wire                   end_empty,       // the END beat holds no bytes
    output reg                    drain,
    output wire                   skip,            // the port pops the stopped entry's rest
    input  wire                   skip_end,        // ... and its END beat this clock
    output reg                    discard_src,     // discard the mover's offset in the bypassed beat
    // write mover (via axidmaz_cmd_arb): payload MOVEs, their results
    output reg                    cmd_valid,
    input  wire                   cmd_ready,
    output wire [159:0]           cmd_data,
    input  wire                   res_valid,
    input  wire [111:0]           res_data,
    // CQ publisher (axidmaz_cq_pub)
    output wire                   cpl_valid,
    input  wire                   cpl_ready,
    output wire [31:0]            cpl_cookie,
    output wire [31:0]            cpl_actual,
    output wire [31:0]            cpl_packet,
    output wire [31:0]            cpl_meta,
    output wire [15:0]            cpl_status,
    output wire                   cpl_last,
    input  wire [31:0]            cq_accepted,
    output reg                    flt_valid,
    output reg  [31:0]            flt_end,
    // to the queue
    output reg                    fault,
    output reg  [7:0]             fault_class,
    output wire [31:0]            res_seq,         // SQ sequence of the result on res_* (fault record)
    output wire                   pay_out,         // a payload command issued, its result not in
    output wire                   work,            // an admitted packet unpublished, a piece offered or out
    output wire                   busy
);

`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer PKTS = 1 << PKT_LOG2;
    localparam integer REC_BITS = RECORD_LOG2 == 0 ? PKT_LOG2 : RECORD_LOG2;
    localparam integer RECORDS = 1 << REC_BITS;
    localparam integer PTR_BITS = (REC_BITS > PKT_LOG2) ? REC_BITS : PKT_LOG2 + 1;
    localparam integer DWB  = 1 << DW_LOG2;
    localparam [1:0]   K_NEW = 2'd0, K_PLACED = 2'd1, K_ABORT = 2'd2, K_REJECT = 2'd3;
    localparam [1:0]   E_NONE = 2'd0, E_PAYLOAD = 2'd1, E_BOUNDS = 2'd2;
    localparam [31:0]  CHUNK32 = CHUNK;
    // Stored widths. A budget is at most MAX_LEN plus the RX offset
    // (below 128); bytes planned and consumed never pass the budget, a
    // piece never exceeds CHUNK, and an entry takes at most NPMAX pieces.
    // The arithmetic stays 32-bit on the zero-extended values.
    localparam [63:0]  BMAX64  = {32'd0, MAX_LEN} + ((RX_OFFSET != 0) ? 64'd127 : 64'd0);
    localparam integer BB      = (BMAX64 >= 64'hffffffff) ? 32 : $clog2(BMAX64 + 64'd1);
    localparam integer CB      = $clog2(CHUNK + 1);
    // 64-bit CHUNK; Verilator 5.020 rejects a parameter in a concatenation
    localparam [63:0]  CHUNK64 = CHUNK * 64'd1;
    localparam [63:0]  NPMAX   = (BMAX64 + CHUNK64 - 64'd1) / CHUNK64;
    localparam integer NB      = (NPMAX >= 64'd65535) ? 16 : $clog2(NPMAX + 64'd2);
    // The rejecting entry is already in the fetch FIFO when reported.
    // This FIFO and the scheduler ring each hold at most 256 entries.
    localparam integer FA      = 10;          // 0..512 entries to the fault boundary

    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_pkt, PKT_LOG2 < 1 || PKT_LOG2 > 8, "PKT_LOG2 must be 1..8 (TAG CTX)")
        `AXDZ_CHECK(bad_record, RECORD_LOG2 != 0 && (RECORD_LOG2 <= PKT_LOG2 || RECORD_LOG2 > 9),
                    "record ring must hold prefetched and active RX entries")
        `AXDZ_CHECK(bad_ring, RING_LOG2_MAX < AXDZ_RING_LOG2_MIN || RING_LOG2_MAX > 16,
                    "RING_LOG2_MAX must be RING_LOG2_MIN..16")
        `AXDZ_CHECK(bad_pos, POS_W < 8 || POS_W > 32 || (POS_W < 32 && (POS_W < BB + 1 || POS_W < CB + 1)),
                    "POS_W must be 32, or 8..31 and hold a budget and a piece with a sign bit")
        `AXDZ_CHECK(bad_chunk, CHUNK < DWB || CHUNK % DWB != 0 || CHUNK > 65536,
                    "CHUNK must be a multiple of the bus width, at most 64 KiB")
    endgenerate

    wire [31:0] off = (RX_OFFSET != 0) ? {25'd0, cfg_rx_offset} : 32'd0;
    wire        running = state == AXDZ_QSTATE_RUNNING[2:0];

    // ring
    reg  [P_ADDR_BITS-1:0] e_addr   [0:RECORDS-1];
    reg  [31:0]            e_cookie [0:RECORDS-1];
    reg  [BB-1:0]          e_budget [0:RECORDS-1];
    reg  [1:0]             e_kind   [0:PKTS-1];
    reg  [7:0]             e_rcls   [0:RECORDS-1];
    reg  [BB-1:0]          e_cons   [0:PKTS-1];
    reg  [NB-1:0]          e_pending [0:PKTS-1];
    reg  [1:0]             e_err    [0:PKTS-1];
    reg  [PKTS-1:0]        e_stop;
    reg  [PKTS-1:0]        e_first, e_more, e_cut;
    reg  [BB-1:0]          o_actual [0:PKTS-1];   // ACTUAL_BYTES cannot exceed the budget
    reg  [31:0]            o_packet [0:PKTS-1];
    reg  [15:0]            o_status [0:PKTS-1];

    reg  [PTR_BITS-1:0] p_take, p_adm, p_iss, p_ret, p_out;
    reg  [31:0]       s_ret;            // sequence of p_ret
    reg  [FA-1:0]     s_out;            // low bits of the sequence of p_out
    reg  [31:0]       s_ret1;           // s_ret + 1, kept in a register
    reg  [PKT_LOG2:0] reserved;
    reg  [8:0]        out_n;            // pieces issued, result not in
    reg               faulted, fseq_v, rej, dead, owe_z;
    reg  [31:0]       f_seq;
    // The port packs one continuous packet. After a non-EOF entry
    // closes, its successor can reserve a slot while the writes retire.
    reg               spill_open, spill_wait, orphan_info;

    // ------------------------------------------------------------------
    // Take
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pt = p_take[PKT_LOG2-1:0];
    wire        room    = (p_take[PKT_LOG2:0] - p_out[PKT_LOG2:0]) != PKTS[PKT_LOG2:0];
    assign ent_ready    = room && !dead && !cancel && (!faulted || rej);
    wire        e_take  = ent_valid && ent_ready;
    // lim and ob are registered for Fmax: the configuration changes only
    // while DISABLED, and entries arrive only after RUNNING
    reg  [31:0] lim, off_r;
    reg  [32:0] ob;
    always @(posedge clk) begin
        lim   <= (cfg_max_packet != 32'd0 && cfg_max_packet < MAX_LEN) ? cfg_max_packet : MAX_LEN;
        off_r <= off;
        ob    <= {1'b0, off_r} + {1'b0, lim};
    end
    wire [31:0] record_len = RECORD_LOG2 != 0 ? record_entry[AXDZ_PKT_SQ_LENGTH_OFF*8 +: 32] : ent_len;
    wire [31:0] t_bud   = ({1'b0, record_len} < ob) ? record_len : ob[31:0];
    wire [7:0] take_class = RECORD_LOG2 != 0 ? e_rcls[p_take[REC_BITS-1:0]] : ent_class;
    wire record_write = RECORD_LOG2 != 0 ? record_valid : e_take;
    wire [REC_BITS-1:0] record_slot = RECORD_LOG2 != 0 ? sq_consumer[REC_BITS-1:0] : p_take[REC_BITS-1:0];

    // ------------------------------------------------------------------
    // Admit
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pa = p_adm[PKT_LOG2-1:0];
    wire        a_have  = p_adm != p_take;
    wire        a_new   = a_have && e_kind[pa] == K_NEW;
    // For Fmax the CQ credit is registered: cq_gt* compare last clock's
    // free entries with 0, 1 and 2, and last clock's admission (c_adm),
    // completion handshake (c_acc) and reserved completion out (c_pub)
    // correct it. That is exact but for a CQ_CONSUMER advance, seen one
    // clock late, and a handshake cq_pub drops (counted, conservatively).
    // Legal doorbells keep cq_accepted - cq_consumer within the ring
    // (2^RING_LOG2_MAX at most): OW bits; the free count, signed, FW bits.
    // With a single legal ring size, the size is that constant.
    localparam integer OW = RING_LOG2_MAX + 1;
    localparam integer FW = ((RING_LOG2_MAX > PKT_LOG2) ? RING_LOG2_MAX : PKT_LOG2) + 2;
    localparam [31:0]  RL32 = RING_LOG2_MAX;
    wire [4:0]    cq_l2   = (RING_LOG2_MAX == AXDZ_RING_LOG2_MIN) ? RL32[4:0] : cfg_cq_log2;
    wire [OW-1:0] cq_occ  = cq_accepted[OW-1:0] - cq_consumer[OW-1:0];
    wire [FW-1:0] cq_used = {{(FW - OW){1'b0}}, cq_occ} + {{(FW - PKT_LOG2 - 1){1'b0}}, reserved};
    wire [FW-1:0] cq_free = ({{(FW - 1){1'b0}}, 1'b1} << cq_l2) - cq_used;   // negative: cq_free[FW-1]
    reg         cq_ge0, cq_gt0, cq_gt1, cq_gt2, c_adm, c_acc, c_pub;
    wire        cq_ok   = c_pub ? (c_adm && c_acc ? cq_gt1 : c_adm || c_acc ? cq_gt0 : cq_ge0)
                                : (c_adm && c_acc ? cq_gt2 : c_adm || c_acc ? cq_gt1 : cq_gt0);   // one more fits
    // For Fmax the port sees the head NEW entry through a registered
    // offer, refreshed a clock after the head moves (offer_v is cleared
    // on every head advance, so it always describes the current head).
    // While the offer refreshes, a new entry is arriving or a CQ credit
    // return is not yet in cq_ok, the port holds: adm_nores is set only
    // for a confirmed lack of resources.
    reg         offer_v, empty_r;
    reg  [BB-1:0] offer_budget;
    reg  [BB-1:0] offer_space;
    reg  [OW-1:0] cq_cons_q;            // a legal advance is at most 2^RING_LOG2_MAX < 2^OW
    wire        adm_live = !dead && !cancel && !faulted;
    wire        sq_empty = empty_r && !a_have && !ent_valid && !ent_pending;
    wire        cq_refresh = cq_consumer[OW-1:0] != cq_cons_q;
    assign adm_room     = adm_live && offer_v && !spill_open;
    assign adm_res      = adm_live && offer_v && cq_ok && !spill_open;
    assign adm_nores    = !adm_live || (!spill_open && (sq_empty || (!cq_ok && !cq_refresh)));
    assign adm_budget   = {{(32 - BB){1'b0}}, offer_budget};
    assign adm_space    = cfg_spill ? lim : (RX_OFFSET != 0) ? {{(32 - BB){1'b0}}, offer_space} : adm_budget;
    // decided this clock: admitted, aborted, or a rejection passed
    wire        a_cont  = spill_wait && running && adm_live && offer_v && cq_ok;
    wire        a_place = adm_take || a_cont;
    wire        a_abort = a_new && !running && !cancel && !dead;
    wire        a_go    = a_have && !dead && (e_kind[pa] == K_REJECT || a_abort || (a_new && a_place));

    // ------------------------------------------------------------------
    // Issue
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pi = p_iss[PKT_LOG2-1:0];
    reg  [POS_W-1:0] s_pos;             // FIFO position of the packet's first byte
    reg  [BB-1:0] planned;              // bytes planned
    reg  [POS_W-1:0] s_plan;            // s_pos + planned: the next byte to plan, a register for Fmax
    reg         iss_any;
    reg         spill_cursor;
    reg  [BB-1:0] spill_left;
    reg  [POS_W-1:0] spill_end_pos;
    wire        i_have  = p_iss != p_adm;
    wire        i_plc   = e_kind[pi] == K_PLACED;
    // owed: before the boundary (sequences from s_out on are in ring order)
    wire [PKT_LOG2:0] i_ahead = p_iss[PKT_LOG2:0] - p_out[PKT_LOG2:0];
    reg  [FA-1:0] b_ahead;              // flt_end - s_out, kept in a register for Fmax
    // i_ahead < b_ahead on the narrow bits (i_ahead is below 2^(PKT_LOG2+1))
    wire        b_far   = |b_ahead[FA-1:PKT_LOG2 + 1];
    wire        i_owed  = !faulted || (!owe_z && (b_far || i_ahead < b_ahead[PKT_LOG2:0]));
    wire        i_ok    = i_have && i_plc && !e_stop[pi] && i_owed && !dead && !cancel && !drain;
    // positions and their differences modulo 2^POS_W (axidmaz_rxq)
    localparam [POS_W-1:0] CHUNKP = CHUNK32[POS_W-1:0];
    (* keep = "true" *) wire [POS_W-1:0] chunk_pos = s_plan + CHUNKP;
    wire [POS_W-1:0] planp = {{(POS_W - BB){1'b0}}, planned};
    wire [POS_W-1:0] total = end_pos - s_pos;
    wire [POS_W-1:0] rest  = end_pos - s_plan;      // total - planned
    wire [POS_W-1:0] span  = push_pos - s_pos;
    wire [POS_W-1:0] avail = push_pos - s_plan;     // span - planned
    wire [31:0] plan32  = {{(32 - BB){1'b0}}, planned};
    wire [BB-1:0] i_budget = e_budget[p_iss[REC_BITS-1:0]];
    wire [31:0] b_left  = {{(32 - BB){1'b0}}, i_budget} - plan32;
    wire [31:0] spill_bytes_left = {{(32 - BB){1'b0}}, spill_left};
    wire        short_piece = spill_bytes_left < CHUNK32;
    wire [31:0] b_piece = short_piece ? spill_bytes_left : CHUNK32;
    wire [31:0] rest32  = {{(32 - POS_W){1'b0}}, rest};
    wire        at_end  = end_pos == s_plan;
    // an empty END beat needs a piece longer than the bytes left (the
    // mover stops at LEN before it): budget - planned > rest then, as a
    // packet reaching its budget ends on a beat with bytes
    wire        piece_end;
    localparam integer CHUNK_SHIFT = $clog2(CHUNK);
    generate
        if ((CHUNK & (CHUNK - 1)) == 0 && CHUNK_SHIFT > 0 && CHUNK_SHIFT < POS_W) begin : g_pow2_piece
            // For a power of two, the modular distance is at most one
            // chunk when END is in this chunk or the next, taking the
            // low-coordinate wrap and exact boundary into account.
            wire same_chunk = end_pos[POS_W-1:CHUNK_SHIFT] == s_plan[POS_W-1:CHUNK_SHIFT];
            wire next_chunk = end_pos[POS_W-1:CHUNK_SHIFT] == chunk_pos[POS_W-1:CHUNK_SHIFT];
            wire low_wrap = end_pos[CHUNK_SHIFT-1:0] < s_plan[CHUNK_SHIFT-1:0];
            wire low_equal = end_pos[CHUNK_SHIFT-1:0] == s_plan[CHUNK_SHIFT-1:0];
            assign piece_end = end_valid &&
                ((same_chunk && !low_wrap) || (next_chunk && (low_wrap || (low_equal && !end_empty))));
        end else begin : g_generic_piece
            assign piece_end = end_valid && (end_empty ? rest < CHUNKP : rest <= CHUNKP);
        end
    endgenerate
    wire        spill_end = piece_end && (end_empty ? rest32 < spill_bytes_left : rest32 <= spill_bytes_left);
    reg         can_spill, spill_last, spill_fin, spill_mark, spill_more;
    wire        i_end   = cfg_spill ? spill_last : piece_end;
    wire        i_fin   = cfg_spill ? spill_fin : i_end && at_end && iss_any && !end_empty;
    // While spilling, admission of a fresh packet is held until the
    // current packet's END is taken. Thus push_pos never crosses its END.
    wire        i_piece = i_ok && !cmd_valid && !i_fin && (cfg_spill ? can_spill : (end_valid || avail >= CHUNKP));
    wire [31:0] i_len   = cfg_spill ? b_piece : (i_end && b_left < CHUNK32 ? b_left : CHUNK32);
    // At exact capacity, wait for physical END or another byte before
    // declaring the buffer intermediate. STOP can inject a separate empty
    // END after a held full beat has left the packer. Consume it directly
    // after the previous writes retire, with no extra descriptor or MOVE.
    wire        i_empty_end = cfg_spill && i_ok && !cmd_valid && spill_mark;
    wire        i_full_more = cfg_spill && i_ok && !cmd_valid && spill_more;
    wire        i_split     = i_full_more && running;
    wire        i_cut_tail  = i_full_more && !running;
    // an owed entry whose payload failed (e_stop) issues nothing more.
    // If its pieces already took its END (all bytes planned, an END with
    // bytes), the END is retired with no pop (i_sfin). Otherwise, once
    // its pieces are back, the port pops the rest of its packet up to and
    // including its END (skip), without waiting for the END to be known:
    // with no piece outstanding, every beat in the FIFO before that END
    // is this packet's (an END and its beat are pushed on one clock), and
    // a FIFO full of them must drain for the END to arrive.
    wire        i_stp   = i_have && i_plc && e_stop[pi] && i_owed;
    wire        i_sgo   = i_stp && !dead && !cancel && !drain && !cmd_valid;
    wire        i_sfin  = i_sgo && end_valid && at_end && !end_empty && iss_any;
    wire        skip_entry = (i_sgo && !i_sfin || i_cut_tail || i_empty_end) && out_n == 9'd0;
    wire        skip_orphan = spill_wait && !running && !cmd_valid && out_n == 9'd0 && !dead && !cancel;
    assign skip         = skip_entry || skip_orphan;
    // Skip and drain start only after all RX moves have returned. The
    // offset may clear a clock after the FIFO pop. Register this control
    // before it reaches the shared mover and both CQ publishers.
    always @(posedge clk)
        discard_src <= rst_n && !q_reset && cfg_spill && (skip || drain);
    // A non-spill final piece already implies END is present. For spill,
    // the registered predicates say whether END can be taken this clock.
    // Form the FIFO pop directly, without the command-issue eligibility cone.
    wire        final_piece = cfg_spill ? spill_fin || (can_spill && spill_last) : piece_end;
    wire        take_end = (i_ok && !cmd_valid && final_piece) || i_sfin || (skip_entry && skip_end);
    wire        i_adv   = i_have && !drain && (!i_plc || take_end || i_split);
    assign end_ready    = take_end || (skip_orphan && skip_end) || (drain && end_valid);
    // Full pieces advance by CHUNK. The one short spill piece reaches the
    // registered descriptor endpoint unless the packet ended earlier.
    wire [POS_W-1:0] next_pos = cfg_spill && short_piece ? spill_end_pos : chunk_pos;
    (* keep = "true" *) wire [POS_W-1:0] drain_pos = end_pos + planp;

    // the command
    reg  [P_ADDR_BITS-1:0] c_addr;
    reg  [CB-1:0]          c_len;
    reg  [PKT_LOG2-1:0]    c_slot;
    wire [63:0]            c_addr64;
    wire [7:0]             c_ctx;
    assign c_addr64[P_ADDR_BITS-1:0] = c_addr;
    assign c_ctx[PKT_LOG2-1:0] = c_slot;
    generate
        if (P_ADDR_BITS < 64) begin : g_addr
            assign c_addr64[63:P_ADDR_BITS] = {(64 - P_ADDR_BITS){1'b0}};
        end
        if (PKT_LOG2 < 8) begin : g_ctx
            assign c_ctx[7:PKT_LOG2] = {(8 - PKT_LOG2){1'b0}};
        end
    endgenerate
    reg  [159:0] cmd_w;
    always @* begin
        cmd_w = 160'd0;
        cmd_w[AXDZ_MV_CMD_OP_LSB +: 2]    = AXDZ_MV_OP_MOVE;
        cmd_w[AXDZ_MV_CMD_PORT_LSB +: 2]  = AXDZ_MV_PORT_STREAM;
        cmd_w[AXDZ_MV_CMD_CLASS_LSB]      = AXDZ_MV_CLASS_PAYLOAD;
        cmd_w[AXDZ_MV_CMD_QUEUE_LSB +: 4] = QUEUE[3:0];
        cmd_w[AXDZ_MV_CMD_GEN_LSB +: 4]   = gen;
        cmd_w[AXDZ_MV_CMD_TAG_LSB +: 24]  = {8'd0, c_ctx, 8'd0};
        cmd_w[AXDZ_MV_CMD_CACHE_LSB +: 4] = cfg_p_cache;
        cmd_w[AXDZ_MV_CMD_PROT_LSB +: 3]  = cfg_p_prot;
        cmd_w[AXDZ_MV_CMD_QOS_LSB +: 4]   = cfg_qos;
        cmd_w[AXDZ_MV_CMD_LEN_LSB +: 32]  = {{(32 - CB){1'b0}}, c_len};
        cmd_w[AXDZ_MV_CMD_ADDR_LSB +: 64] = c_addr64;
    end
    assign cmd_data = cmd_w;
    wire        cmd_hs  = cmd_valid && cmd_ready;

    // ------------------------------------------------------------------
    // Results
    // ------------------------------------------------------------------
    wire [1:0]  r_resp  = res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire        r_win   = res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire [23:0] r_tag   = res_data[AXDZ_MV_RESULT_TAG_LSB +: 24];
    wire [31:0] r_bytes = res_data[AXDZ_MV_RESULT_BYTES_LSB +: 32];
    wire [PKT_LOG2-1:0] r_slot = r_tag[8 +: PKT_LOG2];
    wire [PKT_LOG2-1:0] r_rel  = r_slot - p_ret[PKT_LOG2-1:0];
    wire [31:0] r_seq   = s_ret + {{(32 - PKT_LOG2){1'b0}}, r_rel};
    wire [1:0]  r_err   = r_win ? E_BOUNDS : r_resp != AXDZ_MV_RESP_OKAY ? E_PAYLOAD : E_NONE;
    wire        r_halt  = res_valid && (r_err == E_BOUNDS || (r_err == E_PAYLOAD && !cfg_nonhalt));

    // ------------------------------------------------------------------
    // Retire
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pr = p_ret[PKT_LOG2-1:0];
    wire        t_have  = p_ret != p_adm;
    wire [1:0]  t_kind  = e_kind[pr];
    wire        t_plc   = t_kind == K_PLACED;
    wire        t_sof   = !cfg_spill || !t_plc || e_first[pr];
    wire        t_eof   = !cfg_spill || !t_plc || !e_more[pr];
    wire        t_cmd   = cmd_valid && c_slot == pr;
    wire        t_go    = t_have && !dead && !cancel
                          && (!t_plc || ((p_iss != p_ret || drain) && e_pending[pr] == 0
                                         && !t_cmd && !(res_valid && r_slot == pr) && (!t_eof || inf_valid)));
    wire        take_orphan_info = orphan_info && !t_have && inf_valid;
    assign inf_ready    = (t_go && t_plc && t_eof) || take_orphan_info;
    // s_ret + 1 is a register so that t_go, which arrives late, only
    // selects (for Fmax: synthesis folds a select of an adder output back
    // into the adder)
    wire [31:0] s_ret_n = t_go ? s_ret1 : s_ret;
    wire [31:0] t_cons  = {{(32 - BB){1'b0}}, e_cons[pr]};
    wire        t_empty = inf_seen == 32'd0 && !inf_cut && !inf_trunc;
    wire [7:0]  t_class = t_kind == K_REJECT ? e_rcls[p_ret[REC_BITS-1:0]]
                        : !t_plc ? AXDZ_ERRCLASS_NONE
                        : e_err[pr] == E_BOUNDS ? AXDZ_ERRCLASS_BOUNDS
                        : e_err[pr] == E_PAYLOAD ? AXDZ_ERRCLASS_AXI_WR_PAYLOAD : AXDZ_ERRCLASS_NONE;
    wire        t_error = t_class != AXDZ_ERRCLASS_NONE;
    wire        t_cut   = inf_cut || (cfg_spill && e_cut[pr]);
    wire        t_abort = !t_error && (t_kind == K_ABORT || (t_plc && t_eof && t_cut));
    wire        t_bad   = t_plc && t_eof && (inf_bad || t_empty);
    wire        t_trunc = t_plc && t_eof && (inf_trunc || t_cut);
    // STATUS: SOF, EOF, BAD_FRAME, TRUNCATED, ABORTED, ERROR, FID, CLASS
    wire [15:0] t_status = {t_class, 2'b00, t_error, t_abort, t_trunc, t_bad, t_eof, t_sof};

    // ------------------------------------------------------------------
    // Push
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] po = p_out[PKT_LOG2-1:0];
    wire        o_have  = p_out != p_ret;
    wire        o_end   = owe_z || b_ahead == {FA{1'b0}};
    wire        o_owed  = !faulted || !o_end;
    wire        o_adv   = o_have && !dead && (!o_owed || cpl_ready);
    wire        o_rsvd  = e_kind[po] == K_PLACED;

    assign cpl_valid  = o_have && o_owed && !dead;
    assign cpl_cookie = e_cookie[p_out[REC_BITS-1:0]];
    assign cpl_actual = {{(32 - BB){1'b0}}, o_actual[po]};
    assign cpl_packet = o_packet[po];
    assign cpl_meta   = 32'd0;
    assign cpl_status = o_status[po];
    assign cpl_last   = 1'b1;

    // ------------------------------------------------------------------
    // Fault decision
    // ------------------------------------------------------------------
    wire        s_flt    = state == AXDZ_QSTATE_FAULT[2:0];
    wire        fb_noseq = (f_fault && !f_fault_has_seq) || x_fault || (s_flt && !faulted);
    wire        f_now    = !faulted && !dead && (fb_noseq || r_halt || f_fault);
    wire        f_cut    = fb_noseq || r_halt;          // not a rejection: sq_fetch's buffer is younger
    // r_seq + 1 with the increment on the narrow offset: one 32-bit adder
    wire [PKT_LOG2:0] r_rel1 = {1'b0, r_rel} + {{PKT_LOG2{1'b0}}, 1'b1};
    // Keep the boundary candidates independent of the late fault priority
    // select, so synthesis cannot put that select in front of a carry chain.
    (* keep = "true" *) wire [31:0] f_result_end = s_ret + {{(31 - PKT_LOG2){1'b0}}, r_rel1};
    (* keep = "true" *) wire [31:0] f_reject_end = f_fault_seq + 32'd1;
    wire [31:0] f_bnd    = fb_noseq ? s_ret_n : r_halt ? f_result_end : f_reject_end;
    // f_bnd - s_out without the wide sequences: s_ret - s_out = p_ret - p_out
    wire [PKT_LOG2:0]   ret_out = p_ret[PKT_LOG2:0] - p_out[PKT_LOG2:0];
    wire [PKT_LOG2+1:0] d_noseq = {1'b0, ret_out} + {{(PKT_LOG2 + 1){1'b0}}, t_go};
    wire [PKT_LOG2+1:0] d_halt  = {1'b0, ret_out} + {2'b00, r_rel} + {{(PKT_LOG2 + 1){1'b0}}, 1'b1};
    wire [FA-1:0] f_ahead = fb_noseq ? {{(FA - PKT_LOG2 - 2){1'b0}}, d_noseq}
                           : r_halt ? {{(FA - PKT_LOG2 - 2){1'b0}}, d_halt}
                           : f_fault_seq[FA-1:0] + 1'b1 - s_out;
    wire        f_report = f_fault || x_fault || r_halt;    // not the queue's own FAULT
    wire [7:0]  f_cls    = (f_fault && !f_fault_has_seq) ? f_fault_class : x_fault ? x_fault_class
                         : r_halt ? (r_err == E_BOUNDS ? AXDZ_ERRCLASS_BOUNDS : AXDZ_ERRCLASS_AXI_WR_PAYLOAD)
                         : f_fault_class;

    // drain: faulted, nothing offered or outstanding, no owed piece or
    // skip left
    wire        d_now    = faulted && !cmd_valid && out_n == 9'd0 && !spill_wait &&
                           !(i_ok || i_stp || (i_have && !i_plc));

    always @(posedge clk) begin
        if (!rst_n || q_reset || i_adv || drain)
            spill_cursor <= 1'b0;
        else if (cfg_spill && i_have && i_plc && !spill_cursor) begin
            spill_cursor  <= 1'b1;
            spill_left    <= i_budget;
            spill_end_pos <= s_pos + {{(POS_W - BB){1'b0}}, i_budget};
        end else if (cfg_spill && i_piece)
            spill_left <= short_piece ? {BB{1'b0}} : spill_left - CHUNK32[BB-1:0];
    end

    // The byte FIFO can only add data to the current packet. A preview
    // stays valid while its cursor is fixed. Invalidate it on issue or
    // advance before looking at the next piece or descriptor.
    always @(posedge clk) begin
        if (!rst_n || q_reset || !spill_cursor || i_adv || i_piece || drain) begin
            can_spill  <= 1'b0;
            spill_last <= 1'b0;
            spill_fin  <= 1'b0;
            spill_mark <= 1'b0;
            spill_more <= 1'b0;
        end else begin
            can_spill  <= spill_left != 0 && (spill_end || avail >= b_piece[POS_W-1:0]);
            spill_last <= spill_end;
            spill_fin  <= spill_end && at_end && iss_any && !end_empty;
            spill_mark <= end_valid && end_empty && at_end && spill_left == 0 && iss_any;
            spill_more <= spill_left == 0 && push_pos != s_plan;
        end
    end

    // ------------------------------------------------------------------
    // Ring contents (no reset)
    // ------------------------------------------------------------------
    genvar entry;
    generate for (entry = 0; entry < PKTS; entry = entry + 1) begin : g_pending
        localparam [PKT_LOG2-1:0] SLOT = entry[PKT_LOG2-1:0];
        wire issued = cmd_hs && c_slot == SLOT;
        wire returned = res_valid && r_slot == SLOT;
        always @(posedge clk) begin
            if (e_take && pt == SLOT)
                e_pending[entry] <= {NB{1'b0}};
            else if (issued != returned)
                e_pending[entry] <= e_pending[entry] + {{(NB-1){returned}}, 1'b1};
        end
    end endgenerate

    always @(posedge clk) begin
        if (record_write) begin
            // The shared assembler normalizes the RX address to SRC_ADDR.
            e_addr[record_slot] <= RECORD_LOG2 != 0 ? record_entry[AXDZ_PKT_SQ_SRC_ADDR_OFF*8 +: P_ADDR_BITS] : ent_addr;
            e_cookie[record_slot] <= RECORD_LOG2 != 0 ? record_entry[AXDZ_PKT_SQ_COOKIE_OFF*8 +: 32] : ent_cookie;
            e_budget[record_slot] <= t_bud[BB-1:0];
            e_rcls[record_slot] <= RECORD_LOG2 != 0 ? record_class : ent_class;
        end
        if (e_take) begin
            e_kind[pt]   <= take_class != AXDZ_ERRCLASS_NONE ? K_REJECT : K_NEW;
            e_cons[pt]   <= {BB{1'b0}};
            e_err[pt]    <= E_NONE;
            e_more[pt]   <= 1'b0;
            e_cut[pt]    <= 1'b0;
        end
        if (a_go && e_kind[pa] == K_NEW) begin
            e_kind[pa] <= a_place && running ? K_PLACED : K_ABORT;
            e_first[pa] <= adm_take;
        end
        if (i_split)
            e_more[pi] <= 1'b1;
        if (i_cut_tail && skip_entry && skip_end)
            e_cut[pi] <= 1'b1;
        if (res_valid) begin
            e_cons[r_slot] <= e_cons[r_slot] + r_bytes[BB-1:0];
            if (e_err[r_slot] == E_NONE)
                e_err[r_slot] <= r_err;
        end
        if (t_go) begin
            o_actual[pr] <= (t_plc && t_cons != 0) ? t_cons[BB-1:0] - (t_sof ? off[BB-1:0] : {BB{1'b0}}) : {BB{1'b0}};
            o_packet[pr] <= t_plc && t_eof ? inf_seen : 32'd0;
            o_status[pr] <= t_status;
        end
        // also on the clock the head is taken (for Fmax, not gated by
        // adm_take): the offer then already holds that head's values,
        // and offer_v drops
        if (a_new) begin
            offer_budget <= e_budget[p_adm[REC_BITS-1:0]];
            offer_space  <= e_budget[p_adm[REC_BITS-1:0]] - off_r[BB-1:0];
        end
        if (i_piece) begin
            c_addr <= e_addr[p_iss[REC_BITS-1:0]] + {{(P_ADDR_BITS - BB){1'b0}}, planned};
            c_len  <= i_len[CB-1:0];
            c_slot <= pi;
        end
    end

    // ------------------------------------------------------------------
    // Control
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n || q_reset) begin
            p_take      <= {PTR_BITS{1'b0}};
            p_adm       <= {PTR_BITS{1'b0}};
            p_iss       <= {PTR_BITS{1'b0}};
            p_ret       <= {PTR_BITS{1'b0}};
            p_out       <= {PTR_BITS{1'b0}};
            s_ret       <= 32'd0;
            s_ret1      <= 32'd1;
            s_out       <= {FA{1'b0}};
            reserved    <= {(PKT_LOG2 + 1){1'b0}};
            planned     <= {BB{1'b0}};
            iss_any     <= 1'b0;
            cmd_valid   <= 1'b0;
            e_stop      <= {PKTS{1'b0}};
            spill_open  <= 1'b0;
            spill_wait  <= 1'b0;
            orphan_info <= 1'b0;
            drain       <= 1'b0;
            faulted     <= 1'b0;
            fseq_v      <= 1'b0;
            rej         <= 1'b0;
            f_seq       <= 32'd0;
            owe_z       <= 1'b0;
            f_cancel    <= 1'b0;
            flt_valid   <= 1'b0;
            flt_end     <= 32'd0;
            b_ahead     <= {FA{1'b0}};
            cq_ge0      <= 1'b0;
            cq_gt0      <= 1'b0;
            cq_gt1      <= 1'b0;
            cq_gt2      <= 1'b0;
            c_adm       <= 1'b0;
            c_acc       <= 1'b0;
            c_pub       <= 1'b0;
            offer_v     <= 1'b0;
            empty_r     <= 1'b0;
            cq_cons_q   <= {OW{1'b0}};
            fault       <= 1'b0;
            fault_class <= 8'd0;
            if (!rst_n) begin
                dead   <= 1'b0;
                out_n  <= 9'd0;
                s_pos  <= {POS_W{1'b0}};
                s_plan <= {POS_W{1'b0}};
            end else begin
                dead   <= 1'b0;
                s_plan <= s_pos;                // planned restarts at 0
            end
        end else begin
            if (cancel)
                dead <= 1'b1;
            if (e_take)
                p_take <= p_take + 1'b1;
            if (a_go)
                p_adm <= p_adm + 1'b1;
            if (a_place)
                reserved <= reserved + 1'b1 - {{PKT_LOG2{1'b0}}, o_adv && o_rsvd};
            else if (o_adv && o_rsvd)
                reserved <= reserved - 1'b1;
            if (cfg_spill && adm_take)
                spill_open <= 1'b1;
            if (end_ready)
                spill_open <= 1'b0;
            if (i_split)
                spill_wait <= 1'b1;
            if (a_cont || (skip_orphan && skip_end))
                spill_wait <= 1'b0;
            if (skip_orphan && skip_end)
                orphan_info <= 1'b1;
            if (take_orphan_info)
                orphan_info <= 1'b0;

            // pieces
            if (cmd_hs)
                cmd_valid <= 1'b0;
            if (i_piece) begin
                cmd_valid <= 1'b1;
                planned   <= cfg_spill && short_piece ? i_budget : planned + CHUNK32[BB-1:0];
                iss_any   <= 1'b1;
            end
            out_n <= out_n + {8'd0, cmd_hs} - {8'd0, res_valid};
            if (end_ready)
                s_pos <= end_pos;
            else if (i_split)
                s_pos <= s_plan;
            if (i_adv) begin
                p_iss   <= p_iss + 1'b1;
                planned <= {BB{1'b0}};
                iss_any <= 1'b0;
            end
            // s_plan follows s_pos + planned: an END taken without an
            // advance is a drain's, which plans nothing
            if (i_adv)
                s_plan <= end_ready ? end_pos : i_split ? s_plan : s_pos;
            else if (end_ready)
                s_plan <= drain_pos;
            else if (i_piece)
                s_plan <= next_pos;
            if (drain)
                p_iss <= p_adm;
            if (r_halt)
                e_stop[r_slot] <= 1'b1;
            if (d_now)
                drain <= 1'b1;

            // retire and push
            if (t_go) begin
                p_ret <= p_ret + 1'b1;
                s_ret  <= s_ret1;
                s_ret1 <= s_ret1 + 32'd1;
            end
            if (o_adv) begin
                p_out <= p_out + 1'b1;
                s_out <= s_out + 1'b1;
            end
            if (faulted && o_end)
                owe_z <= 1'b1;
            b_ahead <= (f_now ? f_ahead : b_ahead) - {{(FA-1){1'b0}}, o_adv};

            // CQ credit
            cq_ge0 <= !cq_free[FW-1];
            cq_gt0 <= !cq_free[FW-1] && cq_free[FW-2:0] != {(FW - 1){1'b0}};
            cq_gt1 <= !cq_free[FW-1] && cq_free[FW-2:1] != {(FW - 2){1'b0}};
            cq_gt2 <= !cq_free[FW-1] && (cq_free[FW-2:2] != {(FW - 3){1'b0}} || cq_free[1:0] == 2'd3);
            c_adm  <= a_place;
            c_acc  <= cpl_valid && cpl_ready;
            c_pub  <= o_adv && o_rsvd;

            // the head offer
            offer_v   <= a_new && !a_go;
            empty_r   <= !a_have && !ent_valid;
            cq_cons_q <= cq_consumer[OW-1:0];

            // the first fault
            f_cancel  <= 1'b0;
            flt_valid <= 1'b0;
            fault     <= 1'b0;
            if (f_now) begin
                faulted     <= 1'b1;
                fseq_v      <= !fb_noseq;
                rej         <= !f_cut;
                f_seq       <= r_halt && !fb_noseq ? r_seq : f_fault_seq;
                flt_valid   <= 1'b1;
                flt_end     <= f_bnd;
                f_cancel    <= f_cut;
                fault       <= f_report;
                fault_class <= f_cls;
            end
            if (cancel)
                f_cancel <= 1'b1;
        end
    end

    assign res_seq = r_seq;

    // the watchdog's work: entries taken but without a packet are not
    assign pay_out = out_n != 9'd0;

    assign work = p_adm != p_out || cmd_valid || out_n != 9'd0 || spill_open || orphan_info;

    assign busy = dead ? (cmd_valid || out_n != 9'd0)
                       : (p_take != p_out || cmd_valid || out_n != 9'd0 || (drain && end_valid)
                           || fault || flt_valid || f_cancel || spill_open || orphan_info);

    wire unused = &{1'b0, res_data, r_tag, cq_consumer[31:OW], cq_accepted[31:OW], fseq_v, f_seq, DWB[0],
                    sq_consumer, record_valid, record_entry, record_class};

`ifndef SYNTHESIS
    wire [31:0] t_cons_r = {{(32 - BB){1'b0}}, e_cons[r_slot]};
    wire [REC_BITS-1:0] result_record_slot = RECORD_LOG2 != 0 ? r_seq[REC_BITS-1:0]
                                                             : {{(REC_BITS-PKT_LOG2){1'b0}}, r_slot};
    wire [31:0] rejected_distance = f_fault_seq + 32'd1 - (s_ret - {{(31-PKT_LOG2){1'b0}}, ret_out});
    always @(posedge clk) begin
        if (rst_n && !q_reset) begin
            if (s_ret1 != s_ret + 32'd1)
                $error("rx_sched: s_ret1 out of step");
            if (f_now && !fb_noseq && !r_halt && rejected_distance > 32'd512)
                $error("rx_sched: rejection beyond the bounded outstanding entries");
            if (s_plan != s_pos + planp)
                $error("rx_sched: s_plan out of step");
            if (res_valid && out_n == 9'd0)
                $error("rx_sched: a result without a command");
            if (res_valid && (res_data[AXDZ_MV_RESULT_QUEUE_LSB +: 4] != QUEUE[3:0]
                              || res_data[AXDZ_MV_RESULT_GEN_LSB +: 4] != gen))
                $error("rx_sched: a result of another queue or generation");
            if (res_valid && e_kind[r_slot] != K_PLACED)
                $error("rx_sched: a result for an entry without a packet");
            if (adm_take && !adm_room)
                $error("rx_sched: admission without a NEW entry");
            if (o_adv && o_rsvd && reserved == {(PKT_LOG2 + 1){1'b0}} && !a_place)
                $error("rx_sched: reservation count underflow");
            if (i_piece && i_len == 32'd0)
                $error("rx_sched: a piece of no bytes");
            if (i_ok && end_valid && planp > total)
                $error("rx_sched: pieces planned past the packet's END");
            if (cfg_spill && i_ok && end_valid && push_pos != end_pos)
                $error("rx_sched: spill input advanced past the current packet's END");
            // the narrow positions (POS_W): the bytes from s_pos to
            // push_pos stay below 2^(POS_W-1), the END and, where an
            // entry issues (not while draining, which moves s_pos on with
            // planned left as it was), the bytes planned within them; a
            // span growing past that bound shows here before it wraps (it
            // grows by at most a beat a clock); 32-bit positions are those
            // of the full-width design, which has no such bound and may
            // wrap with a budget near 4 GiB, so none of these apply
            if (POS_W < 32 && span[POS_W-1])
                $error("rx_sched: FIFO byte span past the position width");
            if (POS_W < 32 && end_valid && total > span)
                $error("rx_sched: an END position outside the FIFO span");
            if (POS_W < 32 && (i_ok || i_stp) && planp > span)
                $error("rx_sched: bytes planned past the FIFO span");
            // the stored widths (BB, CB, NB)
            if (record_write && {1'b0, t_bud} > BMAX64[32:0])
                $error("rx_sched: a budget past MAX_LEN and the offset");
            if (RECORD_LOG2 != 0 && record_write && (sq_consumer[REC_BITS-1:0] == p_out[REC_BITS-1:0]) && p_take != p_out)
                $error("rx_sched: would overwrite a live validated record");
            if (i_piece && (i_len > CHUNK32 || plan32 + i_len > {{(32 - BB){1'b0}}, i_budget}))
                $error("rx_sched: a piece past CHUNK or the budget");
            if (res_valid && {1'b0, t_cons_r} + {1'b0, r_bytes} > {{(33 - BB){1'b0}}, e_budget[result_record_slot]})
                $error("rx_sched: bytes consumed past the budget");
            if (res_valid && e_pending[r_slot] == 0)
                $error("rx_sched: no pending piece for result slot");
            if (cmd_hs && !(res_valid && c_slot == r_slot) && e_pending[c_slot] == {NB{1'b1}})
                $error("rx_sched: pieces outstanding overflow");
        end
    end
    generate if (RX_OFFSET != 0) begin : g_offset_check
        always @(posedge clk)
            if (rst_n && !q_reset && t_go && t_plc && t_sof && t_cons != 0 && t_cons < off)
                $error("rx_sched: entry consumed only part of its RX offset");
    end endgenerate
`endif

endmodule
