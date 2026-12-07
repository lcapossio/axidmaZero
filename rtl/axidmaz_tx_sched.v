// axidmaZero - TX packet scheduler
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One per PKT_TX queue (docs/architecture.md section 9), between the SQ
// fetch, the read mover's command arbiter, the TX packet buffer and the
// CQ publisher. The reference is model/axidmazero_model/txcpl.py.
//
//   sq_fetch units/entries -> take -> admit -> issue -> results
//                                                  \-> tx_buf rsv / done
//                             retire (outcome, ABORTED) -> push -> cq_pub
//
// Every stage works in SQ order on two rings: segments (one per entry,
// 2^SEG_LOG2) and packets (one per unit, 2^PKT_LOG2; the packet index is
// the command TAG's CTX). A packet is one of: NORMAL (a complete packet,
// read and sent), REJECT (a unit ended by a rejected entry: never read)
// or ORPHAN (entries of a packet cut by STOP: never read).
//
//   - Take: a unit, then its entries (the unit no later than its first
//     entry, sq_fetch's contract), while both rings have room. In STOPPING,
//     once sq_fetch's tail_open is low and no unit is left, the entries up
//     to sq_consumer - 1 are an ORPHAN packet.
//   - Admission reserves the packet's CQ slots, in order:
//     cq_accepted + reserved + n - cq_consumer <= 2^cfg_cq_log2, reserved
//     counting admitted entries not yet given to cq_pub. REJECT and ORPHAN
//     packets, and every packet after a fault, need no reservation: they
//     complete without payload, and cq_pub's own slot check paces them.
//     STOPPING keeps admitting and sending fetched complete packets
//     (architecture.md section 18, open decision 4: drain).
//   - Issue: reserve the packet's beats in tx_buf (ceil(bytes / bus
//     bytes): the mover's beats are dense across JOIN), then one MOVE per
//     segment, back to back, JOIN on all but the EOP one. The packet is
//     issued at the handshake of its first command; from then on its chain
//     is issued whole, even in FAULT or a global reset (movers.md section
//     4). A fault before that handshake withdraws the command and undoes
//     the reservation (rsv_undo), so at most one reservation is unissued.
//   - Results come in command order (the arbiter routes them per
//     requester). TAG locates the segment (SOP: the packet's first). WINDOW
//     is BOUNDS and always halts; RESP is AXI_RD_PAYLOAD and halts unless
//     cfg_nonhalt (abi.md section 3).
//   - Retire, in order: a packet is complete when it is not in tx_buf, or
//     when its done (SENT, or done_drop: DROPPED) and all its results are
//     in. ABORTED is decided then, once: a packet not sent while the queue
//     is faulted (REJECT and ORPHAN always), every entry but the faulting
//     one. A packet that completed earlier keeps what it had.
//   - Push: one completion per clock to cq_pub, owed ones only. cpl_last
//     ends a publication group: a packet's last entry, or the last owed
//     one. PACKET_BYTES = the sum of LENGTH on a sent packet's EOF entry
//     (the read mover delivers exactly LENGTH bytes).
//   - Fault (abi.md section 12): the first one decides, from sq_fetch
//     (f_*: a rejection with its entry, or a failed fetch without one),
//     x_fault (no entry: CQ or status write failure, watchdog), a halting
//     read result (its entry), or the queue entering FAULT by itself (a
//     doorbell or command fault). With an entry the boundary is the entry
//     after it; without, the end of the completed packets (retire's
//     pointer, the packet completing on that clock included). Same-clock
//     faults: one without an entry wins (its boundary is older), then a
//     result (its entry is taken, a rejection's is not yet). flt_valid and
//     flt_end tell cq_pub. Unless a rejection decided, f_cancel discards
//     sq_fetch's buffer (all of it is younger) and a packet partly taken
//     is dropped; after a rejection the entries up to it are owed and
//     still taken. fault/fault_class report the deciding fault to the
//     queue once; later faults are for the core's fault record, which
//     takes them from their sources.
//   - cancel (global reset): nothing more is taken, admitted, reserved or
//     published, and nothing waits for tx_buf (discard suppresses done).
//     Started chains are still issued and every result is taken.
//   - busy (folded into MEM_QUIESCENT): a packet or entry not yet pushed,
//     a reservation or command in progress, a result outstanding, or the
//     fault being reported. Under cancel: commands and results only.
//   - q_reset (the queue entered DISABLED) restarts every sequence at 0.
//
// The core holds tx_buf's flush while the queue is in FAULT and its
// discard during a global reset.

`timescale 1ns/1ps

module axidmaz_tx_sched #(
    parameter integer QUEUE       = 0,         // CMD.QUEUE
    parameter integer P_ADDR_BITS = 32,
    parameter integer DW_LOG2     = 3,         // mover bus bytes, log2
    parameter integer BUF_LOG2    = 8,         // tx_buf beats, log2
    parameter integer MAX_GATHER  = 1,         // entries per packet, at most
    parameter integer SEG_LOG2    = 4,         // segment ring, log2
    parameter integer PKT_LOG2    = 3,         // packet ring, log2
    parameter [31:0]  MAX_LEN     = 32'hffffffff,  // validated packet bytes, at most (sq_fetch)
    parameter integer RING_LOG2_MAX = 16,      // largest CQ ring CONFIGURE accepts, log2
    parameter integer RECORD_LOG2 = SEG_LOG2,  // extra address bit when validation writes the ring
    parameter integer RECORD_META = 1
) (
    input  wire                   clk,
    input  wire                   rst_n,
    // queue (axidmaz_queue_csr)
    input  wire [2:0]             state,
    input  wire                   q_reset,
    input  wire                   cancel,          // global reset
    input  wire [3:0]             gen,
    input  wire                   cfg_nonhalt,
    input  wire [3:0]             cfg_p_cache,
    input  wire [2:0]             cfg_p_prot,
    input  wire [3:0]             cfg_qos,
    input  wire [4:0]             cfg_cq_log2,
    input  wire [31:0]            cq_consumer,
    // SQ fetch (axidmaz_sq_fetch)
    input  wire                   ent_valid,
    output wire                   ent_ready,
    input  wire [P_ADDR_BITS-1:0] ent_addr,
    input  wire [31:0]            ent_len,
    input  wire [31:0]            ent_cookie,
    input  wire [31:0]            ent_meta,
    input  wire                   ent_sop,
    input  wire                   ent_eop,
    input  wire                   ent_notify,
    input  wire [7:0]             ent_class,
    input  wire                   unit_valid,
    output wire                   unit_ready,
    input  wire [7:0]             unit_segs,
    input  wire                   tail_open,
    input  wire [31:0]            sq_consumer,
    input  wire                   record_valid,   // accepted result of TX SQ validation
    input  wire [255:0]           record_entry,
    input  wire [7:0]             record_class,
    input  wire                   f_fault,
    input  wire [7:0]             f_fault_class,
    input  wire                   f_fault_has_seq,
    input  wire [31:0]            f_fault_seq,
    output reg                    f_cancel,        // pulse: discard sq_fetch's buffer
    // faults without an SQ entry from elsewhere (cq_pub, watchdog)
    input  wire                   x_fault,
    input  wire [7:0]             x_fault_class,
    // TX packet buffer (axidmaz_tx_buf)
    output reg                    rsv_valid,
    input  wire                   rsv_ready,
    output reg  [BUF_LOG2:0]      rsv_beats,
    output reg  [31:0]            rsv_meta,
    output reg                    rsv_undo,
    input  wire                   done,
    input  wire                   done_drop,
    // read mover (via axidmaz_cmd_arb): payload MOVEs, their results
    output wire                   cmd_valid,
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
    output wire                   busy
);

`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer SEGS = 1 << SEG_LOG2;
    localparam integer RECORDS = 1 << RECORD_LOG2;
    localparam         DIRECT_RECORD = RECORD_LOG2 > SEG_LOG2;
    // Without gather every entry is a packet (sq_fetch: each one ends a
    // unit), so packets are one segment and STOP leaves no ORPHAN.
    localparam         G1   = MAX_GATHER == 1;
    localparam integer PKTS = 1 << PKT_LOG2;
    localparam integer DWB  = 1 << DW_LOG2;
    localparam [1:0]   K_NORMAL = 2'd0, K_REJECT = 2'd1, K_ORPHAN = 2'd2;
    localparam [1:0]   E_NONE = 2'd0, E_PAYLOAD = 2'd1, E_BOUNDS = 2'd2;
    localparam [1:0]   I_IDLE = 2'd0, I_RSV = 2'd1, I_CMD = 2'd2;
    // Stored byte counts: a packet that passed validation (the only kind
    // issued or reporting bytes) holds at most MAX_LEN bytes, so its
    // segment lengths, result BYTES and total fit LB bits. Arithmetic
    // stays 32-bit on the zero-extended values.
    localparam [32:0]  ML33 = {1'b0, MAX_LEN} + 33'd1;
    localparam integer LB   = (MAX_LEN == 32'hffffffff) ? 32 : $clog2(ML33);

    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_seg, SEG_LOG2 < 1 || SEG_LOG2 > 8, "SEG_LOG2 must be 1..8")
        `AXDZ_CHECK(bad_record, RECORD_LOG2 < SEG_LOG2 || RECORD_LOG2 > 9,
                    "record ring must hold all scheduler segments")
        `AXDZ_CHECK(bad_gather, MAX_GATHER < 1 || MAX_GATHER > 255 || (1 << SEG_LOG2) < MAX_GATHER,
                    "MAX_GATHER must be 1..255 and fit the segment ring")
        `AXDZ_CHECK(bad_pkt, PKT_LOG2 < 1 || PKT_LOG2 > 8, "PKT_LOG2 must be 1..8 (TAG CTX)")
        `AXDZ_CHECK(bad_ring, RING_LOG2_MAX < AXDZ_RING_LOG2_MIN || RING_LOG2_MAX > 16,
                    "RING_LOG2_MAX must be RING_LOG2_MIN..16")
        `AXDZ_CHECK(bad_buf, BUF_LOG2 < 1 || BUF_LOG2 > 16, "BUF_LOG2 must be 1..16")
        `AXDZ_CHECK(bad_addr, P_ADDR_BITS < 12 || P_ADDR_BITS > 64, "P_ADDR_BITS must be 12..64")
    endgenerate

    wire s_stp = state == AXDZ_QSTATE_STOPPING[2:0];
    wire s_flt = state == AXDZ_QSTATE_FAULT[2:0];

    reg  dead;                          // global reset: only commands and results go on
    reg  faulted;                       // the first fault was decided
    reg  fseq_v;                        // ... with an SQ entry: the last owed one
    reg  [15:0] f_seq;                  // ... that entry
    reg  owe_z;                         // after a fault: s_out reached flt_end

    // ------------------------------------------------------------------
    // Rings
    // ------------------------------------------------------------------
    reg  [LB-1:0]          sg_len    [0:RECORDS-1];
    reg  [31:0]            sg_cookie [0:RECORDS-1];
    reg  [1:0]             sg_sope   [0:RECORDS-1];   // {eop, sop}
    reg  [LB-1:0]          sg_bytes  [0:SEGS-1];   // result BYTES
    reg  [1:0]             sg_err    [0:SEGS-1];   // result error

    reg  [7:0]  pk_n     [0:PKTS-1];
    reg  [LB-1:0] pk_bytes [0:PKTS-1];
    reg  [31:0] pk_meta  [0:PKTS-1];
    reg  [1:0]  pk_kind  [0:PKTS-1];
    reg  [7:0]  pk_rcls  [0:PKTS-1];                // REJECT: the rejected entry's class
    reg  [PKTS-1:0] pk_inbuf;           // issued: in tx_buf, results expected
    reg  [PKTS-1:0] pk_resd;            // every result in
    reg  [PKTS-1:0] pk_rsvd;            // CQ slots reserved
    reg  [PKTS-1:0] pk_abort;           // retired ABORTED
    reg  [PKTS-1:0] pk_sent;            // retired SENT

    // packet pointers (one extra bit) and sequences
    reg  [PKT_LOG2:0]   p_take, p_adm, p_iss, p_ret, p_out;
    reg  [31:0]         s_take, s_rdy, s_out;
    reg  [RECORD_LOG2-1:0] s_rd;        // next segment record to load into a command

    // ------------------------------------------------------------------
    // Take
    // ------------------------------------------------------------------
    reg  [7:0]  tk_left;                // entries still to take of the packet
    reg  [LB-1:0] tk_bytes;             // bytes so far of the packet being taken (0 between packets)
    reg         tk_orph;                // the packet being taken is an ORPHAN
    reg         tk_first;               // its next entry is its first
    reg         cut;                    // sq_fetch's buffer was cancelled: take nothing more
    wire [PKT_LOG2-1:0] pt = p_take[PKT_LOG2-1:0];
    wire [PKT_LOG2:0]   p_used = p_take - p_out;
    reg  [SEG_LOG2:0] seg_free;         // SEGS - (s_take - s_out), in 0..SEGS
    wire [8:0] free_entries = {{(8-SEG_LOG2){1'b0}}, seg_free};
    reg  [8:0]  orph_r;                 // fetched entries not taken, at most the 256-entry SQ buffer
    reg         o_arm;                  // last clock: sealed in STOPPING, no entry taken (orph_r is current)
    wire        pk_room = p_used != PKTS[PKT_LOG2:0];
    wire        tk_stop = dead || cut;
    wire        u_take  = unit_valid && tk_left == 8'd0 && pk_room && {1'b0, unit_segs} <= free_entries && !tk_stop;
    wire        o_cand  = o_arm && s_stp && !tail_open && !unit_valid && tk_left == 8'd0 && orph_r != 9'd0
                          && pk_room && orph_r <= free_entries && !tk_stop && !faulted;
    wire        o_start = !G1 && o_cand;
    wire [7:0]  n_pa    = G1 ? 8'd1 : pk_n[pa];
    wire [7:0]  n_pi    = G1 ? 8'd1 : pk_n[pi];
    wire [31:0] n_pi32  = {24'd0, n_pi};
    wire [7:0]  n_pr    = G1 ? 8'd1 : pk_n[pr];
    wire [7:0]  n_po    = G1 ? 8'd1 : pk_n[po];
    wire [7:0]  tk_cur  = u_take ? unit_segs : tk_left;
    wire        e_take  = ent_valid && ent_ready;
    wire        e_first = u_take || tk_first;
    wire        e_last  = tk_cur == 8'd1;
    // without gather a packet is its entry: no running sum
    wire [RECORD_LOG2-1:0] take_record = s_take[RECORD_LOG2-1:0];
    wire [31:0] take_len = DIRECT_RECORD ? {{(32-LB){1'b0}}, sg_len[take_record]} : ent_len;
    wire [31:0] take_meta;
    wire [7:0] take_class;
    generate
        if (DIRECT_RECORD) begin : g_record_summary
            reg [7:0] classes [0:RECORDS-1];
            always @(posedge clk) if (record_valid)
                classes[sq_consumer[RECORD_LOG2-1:0]] <= record_class;
            assign take_class = classes[take_record];
            if (RECORD_META != 0) begin : g_metadata
                reg [31:0] metadata [0:RECORDS-1];
                always @(posedge clk) if (record_valid)
                    metadata[sq_consumer[RECORD_LOG2-1:0]] <= record_entry[AXDZ_PKT_SQ_METADATA_OFF*8 +: 32];
                assign take_meta = metadata[take_record];
            end else begin : g_no_metadata
                assign take_meta = 32'd0;
            end
        end else begin : g_take_fields
            assign take_class = ent_class;
            assign take_meta = ent_meta;
        end
    endgenerate
    wire [31:0] tk_sum = G1 ? take_len : {{(32 - LB){1'b0}}, tk_bytes} + take_len;

    assign unit_ready = u_take;
    assign ent_ready  = (tk_left != 8'd0 && !tk_stop) || u_take;

    // ------------------------------------------------------------------
    // Admission
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pa = p_adm[PKT_LOG2-1:0];
    wire        a_have  = p_adm != p_take;
    wire        a_rsv   = pk_kind[pa] == K_NORMAL && !faulted && !dead;
    // Legal doorbells keep cq_accepted - cq_consumer within the ring
    // (2^RING_LOG2_MAX at most): OW bits; reservations are entries in the
    // segment ring: RW bits; the free count, signed, FW bits. With a
    // single legal ring size, the size is that constant.
    localparam integer OW = RING_LOG2_MAX + 1;
    localparam integer RW = SEG_LOG2 + 1;
    localparam integer FW = ((RING_LOG2_MAX > SEG_LOG2) ? RING_LOG2_MAX : SEG_LOG2) + 2;
    localparam [31:0]  RL32 = RING_LOG2_MAX;
    wire [4:0]    cq_l2   = (RING_LOG2_MAX == AXDZ_RING_LOG2_MIN) ? RL32[4:0] : cfg_cq_log2;
    wire [OW-1:0] cq_occ  = cq_accepted[OW-1:0] - cq_consumer[OW-1:0];
    reg  [RW-1:0] reserved;             // admitted entries not yet given to cq_pub
    reg  [FW-1:0] space_r;              // free CQ slots, one clock old (negative: none)
    reg         adm_last, unres_last;
    wire [31:0] pk_n32  = {24'd0, n_pa};
    wire        a_ok    = !adm_last && !space_r[FW-1]
                          && {{(32 - FW){1'b0}}, space_r} >= pk_n32 + {31'd0, unres_last};
    wire        a_go    = a_have && (!a_rsv || a_ok) && !dead;

    // ------------------------------------------------------------------
    // Issue
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pi = p_iss[PKT_LOG2-1:0];
    reg  [1:0]  ist;
    reg         c_valid;                // a command on offer (cmd_valid unless withdrawn)
    reg         c_first;                // the command on offer is the packet's first
    reg  [7:0]  c_left;                 // commands of the packet still to hand over
    reg  [P_ADDR_BITS-1:0] c_addr;
    reg  [LB-1:0] c_len;
    reg         c_sop, c_eop;
    reg  [SEG_LOG2-1:0] c_seg;
    wire        i_have  = p_iss != p_adm;
    wire        i_send  = pk_kind[pi] == K_NORMAL && !faulted && !dead;
    // a chain not started is withdrawn once faulted (cmd_valid falls
    // without a handshake); a started one is issued whole
    assign cmd_valid = c_valid && !(c_first && (faulted || dead));
    wire        cmd_hs  = cmd_valid && cmd_ready;
    wire        rsv_hs  = rsv_valid && rsv_ready;
    // Without gather a packet's bytes are its segment's LENGTH (no pk_bytes
    // copy); while idle, s_rd is the packet's segment, and rsv_beats is
    // loaded only then (elsewhere the original reloaded the same value)
    wire [LB-1:0] i_bytes = G1 ? sg_len[s_rd] : pk_bytes[pi];
    wire [31:0] beats_w = ({{(32 - LB){1'b0}}, i_bytes} + (DWB - 1)) >> DW_LOG2;
    wire        i_skip  = ist == I_IDLE && i_have && !i_send;
    wire        i_drop  = ist == I_RSV && (faulted || dead);
    wire        c_drop  = ist == I_CMD && c_first && (faulted || dead);
    wire        c_done  = ist == I_CMD && cmd_hs && c_left == 8'd1;
    reg  [8:0]  out_n;                  // commands handed over, result not yet in

    wire [63:0]  c_addr64;
    wire [7:0]   c_ctx;
    assign c_addr64[P_ADDR_BITS-1:0] = c_addr;
    assign c_ctx[PKT_LOG2-1:0]       = pi;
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
        cmd_w[AXDZ_MV_CMD_JOIN_LSB]       = !c_eop;
        cmd_w[AXDZ_MV_CMD_QUEUE_LSB +: 4] = QUEUE[3:0];
        cmd_w[AXDZ_MV_CMD_GEN_LSB +: 4]   = gen;
        cmd_w[AXDZ_MV_CMD_TAG_LSB +: 24]  = {G1 ? 8'd0 : {{(8-SEG_LOG2){1'b0}}, c_seg}, c_ctx, 6'd0, c_eop, c_sop};
        cmd_w[AXDZ_MV_CMD_CACHE_LSB +: 4] = cfg_p_cache;
        cmd_w[AXDZ_MV_CMD_PROT_LSB +: 3]  = cfg_p_prot;
        cmd_w[AXDZ_MV_CMD_QOS_LSB +: 4]   = cfg_qos;
        cmd_w[AXDZ_MV_CMD_LEN_LSB +: 32]  = {{(32 - LB){1'b0}}, c_len};
        cmd_w[AXDZ_MV_CMD_ADDR_LSB +: 64] = c_addr64;
    end
    assign cmd_data = cmd_w;

    // ------------------------------------------------------------------
    // Results
    // ------------------------------------------------------------------
    wire [1:0]  r_resp  = res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire        r_win   = res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire [23:0] r_tag   = res_data[AXDZ_MV_RESULT_TAG_LSB +: 24];
    wire [PKT_LOG2-1:0] r_ctx = r_tag[8 +: PKT_LOG2];
    wire        r_sop   = r_tag[0];
    wire        r_eop   = r_tag[1];
    // Reconstruct the full sequence from the retained slot and the take
    // pointer. A result's slot is 1..ring depth behind s_take. A slot is
    // held until its CQ entry is taken, and no new allocations occur once
    // cancellation lets the queue discard slots with results outstanding.
    localparam integer RESULT_LOG2 = G1 ? PKT_LOG2 : SEG_LOG2;
    wire [RESULT_LOG2-1:0] r_index = G1 ? r_tag[8 +: RESULT_LOG2] : r_tag[16 +: RESULT_LOG2];
    wire [RESULT_LOG2-1:0] take_slot = s_take[RESULT_LOG2-1:0];
    wire [RESULT_LOG2-1:0] r_next_slot = r_index + 1'b1;
    wire [31:RESULT_LOG2] take_high = s_take[31:RESULT_LOG2];
    wire [31:RESULT_LOG2] previous_high = take_high - 1'b1;
    wire [31:0] r_seq = {r_index >= take_slot ? previous_high : take_high, r_index};
    wire [31:0] r_seq1 = {r_next_slot > take_slot ? previous_high : take_high, r_next_slot};
    wire [1:0]  r_err   = r_win ? E_BOUNDS : r_resp != AXDZ_MV_RESP_OKAY ? E_PAYLOAD : E_NONE;
    wire        r_halt  = res_valid && (r_err == E_BOUNDS || (r_err == E_PAYLOAD && !cfg_nonhalt));

    // ------------------------------------------------------------------
    // Done (tx_buf, in order of the packets in it)
    // ------------------------------------------------------------------
    reg  [PKTS-1:0]   dq_drop;
    reg  [PKT_LOG2:0] dq_w, dq_r;
    wire        dq_have = dq_w != dq_r;

    // ------------------------------------------------------------------
    // Retire
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] pr = p_ret[PKT_LOG2-1:0];
    wire        t_have  = p_ret != p_iss;
    wire        t_inbuf = pk_inbuf[pr];
    wire        t_sent  = t_inbuf && !dq_drop[dq_r[PKT_LOG2-1:0]];
    wire        t_go    = t_have && (dead || !t_inbuf || (dq_have && pk_resd[pr]));

    // pk_abort and pk_sent need no reset (Fmax: no q_reset fanout): an
    // entry's are written when it retires, before p_ret lets them out
    always @(posedge clk) begin
        if (t_go) begin
            pk_abort[pr] <= pk_kind[pr] != K_NORMAL || (faulted && !t_sent);
            pk_sent[pr]  <= t_sent && !dead;
        end
    end

    // Keep the late retirement decision off the carry chain to flt_end.
    (* keep = "true" *) wire [31:0] s_rdy_advance = s_rdy + {24'd0, n_pr};
    wire [31:0] s_rdy_n = t_go ? s_rdy_advance : s_rdy;

    // ------------------------------------------------------------------
    // Push
    // ------------------------------------------------------------------
    wire [PKT_LOG2-1:0] po = p_out[PKT_LOG2-1:0];
    wire [SEG_LOG2-1:0] so = s_out[SEG_LOG2-1:0];
    wire [RECORD_LOG2-1:0] out_record = s_out[RECORD_LOG2-1:0];
    reg  [7:0]  o_i;                    // entry of the packet being pushed
    wire        o_have   = p_out != p_ret;
    // after a fault the entries s_out..flt_end-1 are owed; once s_out
    // reaches flt_end the rest are skipped (owe_z holds that)
    wire        o_end    = owe_z || s_out[15:0] == flt_end[15:0];
    wire        o_owed   = !faulted || !o_end;
    wire        o_lastp  = o_i == n_po - 8'd1;
    wire        o_inbuf  = pk_inbuf[po];
    wire        o_eop    = sg_sope[out_record][1];
    wire        o_fseq   = fseq_v && !o_end && s_out[15:0] == f_seq;
    wire        o_rej    = pk_kind[po] == K_REJECT && o_lastp;
    wire [1:0]  o_err    = o_inbuf ? sg_err[so] : E_NONE;
    wire [7:0]  o_class  = o_rej ? pk_rcls[po] : o_err == E_BOUNDS ? AXDZ_ERRCLASS_BOUNDS
                         : o_err == E_PAYLOAD ? AXDZ_ERRCLASS_AXI_RD_PAYLOAD : AXDZ_ERRCLASS_NONE;
    wire        o_abort  = pk_abort[po] && !o_fseq;     // the faulting entry: not aborted
    wire        o_adv    = o_have && (dead || !o_owed || cpl_ready);

    assign cpl_valid  = o_have && o_owed && !dead;
    assign cpl_cookie = sg_cookie[out_record];
    assign cpl_actual = o_inbuf ? {{(32 - LB){1'b0}}, sg_bytes[so]} : 32'd0;
    wire [LB-1:0] o_bytes = G1 ? sg_len[out_record] : pk_bytes[po];
    assign cpl_packet = (o_eop && pk_sent[po]) ? {{(32 - LB){1'b0}}, o_bytes} : 32'd0;
    assign cpl_meta   = 32'd0;
    assign cpl_status = {o_class, 2'b00, o_class != AXDZ_ERRCLASS_NONE, o_abort, 2'b00, o_eop, sg_sope[out_record][0]};
    // without an entry the boundary ends a packet: its last owed entry is
    // o_lastp; with one, that entry closes the group
    assign cpl_last   = o_lastp || o_fseq;

    // ------------------------------------------------------------------
    // Fault decision
    // ------------------------------------------------------------------
    wire        fb_noseq = (f_fault && !f_fault_has_seq) || x_fault || (s_flt && !faulted);
    wire        f_now    = !faulted && !dead && (fb_noseq || r_halt || f_fault);
    wire        f_cut    = fb_noseq || r_halt;          // not a rejection: sq_fetch's buffer is younger
    wire [31:0] f_bnd    = fb_noseq ? s_rdy_n : r_halt ? r_seq1 : f_fault_seq + 32'd1;
    wire        f_report = f_fault || x_fault || r_halt;    // not the queue's own FAULT
    wire [7:0]  f_cls    = (f_fault && !f_fault_has_seq) ? f_fault_class : x_fault ? x_fault_class
                         : r_halt ? (r_err == E_BOUNDS ? AXDZ_ERRCLASS_BOUNDS : AXDZ_ERRCLASS_AXI_RD_PAYLOAD)
                         : f_fault_class;
    wire [31:0] s_out_n  = s_out + {31'd0, o_adv};

    // ------------------------------------------------------------------
    // Ring contents and command / reservation registers (no reset)
    // ------------------------------------------------------------------
    wire [RECORD_LOG2-1:0] record_wr_slot = DIRECT_RECORD ? sq_consumer[RECORD_LOG2-1:0] : take_record;
    wire record_write = DIRECT_RECORD ? record_valid : e_take;
    wire [P_ADDR_BITS-1:0] record_address = DIRECT_RECORD ?
        record_entry[AXDZ_PKT_SQ_SRC_ADDR_OFF*8 +: P_ADDR_BITS] : ent_addr;
    generate
        if (DIRECT_RECORD && P_ADDR_BITS == 32) begin : g_block_addr
            (* ram_style = "block" *) reg [31:0] addresses [0:RECORDS-1];
            always @(posedge clk) begin
                if (record_write)
                    addresses[record_wr_slot] <= record_address;
                if (!c_valid || cmd_hs)
                    c_addr <= addresses[s_rd];
            end
        end else begin : g_distributed_addr
            reg [P_ADDR_BITS-1:0] addresses [0:RECORDS-1];
            always @(posedge clk) begin
                if (record_write)
                    addresses[record_wr_slot] <= record_address;
                if (!c_valid || cmd_hs)
                    c_addr <= addresses[s_rd];
            end
        end
    endgenerate
    always @(posedge clk) begin
        if (record_write) begin
            sg_len[record_wr_slot] <= DIRECT_RECORD ? record_entry[AXDZ_PKT_SQ_LENGTH_OFF*8 +: LB] : ent_len[LB-1:0];
            sg_cookie[record_wr_slot] <= DIRECT_RECORD ? record_entry[AXDZ_PKT_SQ_COOKIE_OFF*8 +: 32] : ent_cookie;
            sg_sope[record_wr_slot] <= DIRECT_RECORD ?
                {record_entry[AXDZ_PKT_SQ_CONTROL_OFF*8 + AXDZ_PKT_SQ_CONTROL_EOP_LSB],
                 record_entry[AXDZ_PKT_SQ_CONTROL_OFF*8 + AXDZ_PKT_SQ_CONTROL_SOP_LSB]} : {ent_eop, ent_sop};
        end
        if (e_take) begin
            if (e_first)
                pk_meta[pt] <= take_meta;
            if (e_last) begin
                pk_bytes[pt] <= tk_sum[LB-1:0];
                pk_kind[pt]  <= tk_orph ? K_ORPHAN : take_class != AXDZ_ERRCLASS_NONE ? K_REJECT : K_NORMAL;
                pk_rcls[pt]  <= take_class;
            end
        end
        if (u_take)
            pk_n[pt] <= unit_segs;
        else if (o_start)
            pk_n[pt] <= orph_r[7:0];
        if (res_valid) begin
            sg_bytes[r_seq[SEG_LOG2-1:0]] <= res_data[AXDZ_MV_RESULT_BYTES_LSB +: LB];
            sg_err[r_seq[SEG_LOG2-1:0]]   <= r_err;
        end
        if (done)
            dq_drop[dq_w[PKT_LOG2-1:0]] <= done_drop;
        if (!rsv_valid && (!G1 || ist == I_IDLE)) begin
            rsv_beats <= beats_w[BUF_LOG2:0];
            rsv_meta  <= pk_meta[pi];
        end
        if (!c_valid || cmd_hs) begin
            c_len          <= sg_len[s_rd];
            {c_eop, c_sop} <= sg_sope[s_rd];
            c_seg          <= s_rd[SEG_LOG2-1:0];
        end
    end

    // ------------------------------------------------------------------
    // Control
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n || q_reset) begin
            dead        <= 1'b0;
            faulted     <= 1'b0;
            fseq_v      <= 1'b0;
            f_seq       <= 16'd0;
            owe_z       <= 1'b0;
            p_take      <= {(PKT_LOG2+1){1'b0}};
            p_adm       <= {(PKT_LOG2+1){1'b0}};
            p_iss       <= {(PKT_LOG2+1){1'b0}};
            p_ret       <= {(PKT_LOG2+1){1'b0}};
            p_out       <= {(PKT_LOG2+1){1'b0}};
            s_take      <= 32'd0;
            s_rdy       <= 32'd0;
            s_out       <= 32'd0;
            s_rd        <= {RECORD_LOG2{1'b0}};
            tk_left     <= 8'd0;
            tk_bytes    <= {LB{1'b0}};
            seg_free    <= SEGS[SEG_LOG2:0];
            orph_r      <= 9'd0;
            o_arm       <= 1'b0;
            tk_orph     <= 1'b0;
            tk_first    <= 1'b0;
            cut         <= 1'b0;
            pk_inbuf    <= {PKTS{1'b0}};
            pk_resd     <= {PKTS{1'b0}};
            pk_rsvd     <= {PKTS{1'b0}};
            reserved    <= {RW{1'b0}};
            space_r     <= {FW{1'b0}};
            adm_last    <= 1'b0;
            unres_last  <= 1'b0;
            ist         <= I_IDLE;
            rsv_valid   <= 1'b0;
            rsv_undo    <= 1'b0;
            c_valid     <= 1'b0;
            c_first     <= 1'b0;
            c_left      <= 8'd0;
            out_n       <= 9'd0;
            dq_w        <= {(PKT_LOG2+1){1'b0}};
            dq_r        <= {(PKT_LOG2+1){1'b0}};
            o_i         <= 8'd0;
            f_cancel    <= 1'b0;
            flt_valid   <= 1'b0;
            flt_end     <= 32'd0;
            fault       <= 1'b0;
            fault_class <= 8'd0;
        end else begin
            if (cancel)
                dead <= 1'b1;

            // take
            if (o_start)
                tk_orph <= 1'b1;
            else if (e_take && e_last)
                tk_orph <= 1'b0;
            tk_left  <= (o_start ? orph_r[7:0] : tk_cur) - {7'd0, e_take};
            if (e_take != o_adv)
                seg_free <= seg_free + {{SEG_LOG2{e_take}}, 1'b1};
            orph_r   <= sq_consumer[8:0] - s_take[8:0];
            o_arm    <= s_stp && !tail_open && !e_take;
            tk_first <= o_start || ((u_take || tk_first) && !e_take);
            if (e_take) begin
                s_take   <= s_take + 32'd1;
                tk_bytes <= e_last ? {LB{1'b0}} : tk_sum[LB-1:0];   // a cut stops taking until q_reset
                if (e_last)
                    p_take <= p_take + 1'b1;
            end
            if (u_take || o_start)
                pk_resd[pt] <= 1'b0;

            // admission
            space_r    <= ({{(FW - 1){1'b0}}, 1'b1} << cq_l2) - {{(FW - OW){1'b0}}, cq_occ}
                          - {{(FW - RW){1'b0}}, reserved};
            adm_last   <= a_go && a_rsv;
            unres_last <= o_adv && cpl_valid && !pk_rsvd[po];
            if (a_go) begin
                p_adm       <= p_adm + 1'b1;
                pk_rsvd[pa] <= a_rsv;
            end
            reserved <= reserved + ((a_go && a_rsv) ? pk_n32[RW-1:0] : {RW{1'b0}})
                                 - {{(RW - 1){1'b0}}, o_adv && pk_rsvd[po]};

            // issue
            rsv_undo <= 1'b0;
            case (ist)
                I_IDLE: begin
                    if (i_skip) begin
                        pk_inbuf[pi] <= 1'b0;
                        p_iss        <= p_iss + 1'b1;
                        s_rd         <= s_rd + n_pi32[RECORD_LOG2-1:0];
                    end else if (i_have) begin
                        rsv_valid <= 1'b1;
                        ist       <= I_RSV;
                    end
                end
                I_RSV: begin
                    if (i_drop) begin
                        rsv_valid    <= 1'b0;
                        rsv_undo     <= rsv_hs && !dead;    // taken on the clock of the fault's effect
                        pk_inbuf[pi] <= 1'b0;
                        p_iss        <= p_iss + 1'b1;
                        s_rd         <= s_rd + n_pi32[RECORD_LOG2-1:0];
                        ist          <= I_IDLE;
                    end else if (rsv_hs) begin
                        rsv_valid <= 1'b0;
                        c_valid   <= 1'b1;          // c_* take segment s_rd on this edge
                        c_first   <= 1'b1;
                        c_left    <= n_pi;
                        s_rd      <= s_rd + 1'b1;
                        ist       <= I_CMD;
                    end
                end
                default: begin
                    if (c_drop) begin
                        c_valid      <= 1'b0;
                        rsv_undo     <= !dead;
                        pk_inbuf[pi] <= 1'b0;
                        p_iss        <= p_iss + 1'b1;
                        s_rd         <= s_rd - 1'b1 + n_pi32[RECORD_LOG2-1:0];
                        ist          <= I_IDLE;
                    end else if (cmd_hs) begin
                        c_first <= 1'b0;
                        c_left  <= c_left - 8'd1;
                        if (c_first)
                            pk_inbuf[pi] <= 1'b1;
                        if (c_done) begin
                            c_valid   <= 1'b0;
                            p_iss     <= p_iss + 1'b1;
                            ist       <= I_IDLE;
                        end else begin
                            s_rd      <= s_rd + 1'b1;
                        end
                    end
                end
            endcase
            out_n <= out_n + {8'd0, cmd_hs} - {8'd0, res_valid};

            // results
            if (res_valid && r_eop)
                pk_resd[r_ctx] <= 1'b1;

            // done
            if (done)
                dq_w <= dq_w + 1'b1;

            // retire
            if (t_go) begin
                p_ret        <= p_ret + 1'b1;
                s_rdy        <= s_rdy_advance;
                if (t_inbuf && !dead)
                    dq_r <= dq_r + 1'b1;
            end

            // push
            if (o_adv) begin
                s_out <= s_out_n;
                if (o_lastp) begin
                    o_i   <= 8'd0;
                    p_out <= p_out + 1'b1;
                end else begin
                    o_i   <= o_i + 8'd1;
                end
            end
            if (faulted && o_end)
                owe_z <= 1'b1;

            // the first fault
            f_cancel  <= 1'b0;
            flt_valid <= 1'b0;
            fault     <= 1'b0;
            if (f_now) begin
                faulted     <= 1'b1;
                fseq_v      <= !fb_noseq;
                f_seq       <= r_halt ? r_seq[15:0] : f_fault_seq[15:0];
                flt_valid   <= 1'b1;
                flt_end     <= f_bnd;
                f_cancel    <= f_cut;
                fault       <= f_report;
                fault_class <= f_cls;
                if (f_cut) begin
                    // sq_fetch discards its buffer: a packet partly taken
                    // is younger than the boundary and never completes
                    cut     <= 1'b1;
                    tk_left <= 8'd0;
                    tk_orph <= 1'b0;
                end
            end
            if (cancel) begin
                f_cancel <= 1'b1;
                tk_left  <= 8'd0;
                tk_orph  <= 1'b0;
            end
        end
    end

    assign res_seq = r_seq;

    assign busy = dead ? (c_valid || out_n != 9'd0)
                       : (p_take != p_out || tk_left != 8'd0 || ist != I_IDLE || out_n != 9'd0
                          || fault || flt_valid || f_cancel);

    wire unused = &{1'b0, ent_notify, res_data, cq_consumer[31:OW], cq_accepted[31:OW],
                    pk_n32[31:8], n_pi32[31:RECORD_LOG2], sq_consumer[31:9], r_tag, record_entry,
                    record_valid, record_class};

`ifndef SYNTHESIS
    // the stored widths (LB): a valid entry keeps its packet within MAX_LEN
    generate
        if (MAX_LEN != 32'hffffffff) begin : g_lb
            always @(posedge clk)
                if (rst_n && !q_reset) begin
                    if (e_take && !tk_orph && take_class == AXDZ_ERRCLASS_NONE && tk_sum > MAX_LEN)
                        $error("tx_sched: a valid packet past MAX_LEN");
                    if (res_valid && res_data[AXDZ_MV_RESULT_BYTES_LSB +: 32] > MAX_LEN)
                        $error("tx_sched: result BYTES past MAX_LEN");
                end
        end
    endgenerate

    reg [31:0] first_sequence [0:PKTS-1];
    reg [31:0] next_result;
    wire [31:0] result_reference = r_sop ? first_sequence[r_ctx] : next_result;
    always @(posedge clk) begin
        if (e_take && e_first)
            first_sequence[pt] <= s_take;
        if (res_valid)
            next_result <= result_reference + 32'd1;
    end

    reg r_open;                         // a packet's results begun, not ended
    always @(posedge clk)
        if (!rst_n || q_reset)
            r_open <= 1'b0;
        else if (res_valid)
            r_open <= !r_eop;

    always @(posedge clk) begin
        if (rst_n && !q_reset) begin
            if (res_valid && out_n == 9'd0)
                $error("tx_sched: a result without a command");
            if (res_valid && (res_data[AXDZ_MV_RESULT_QUEUE_LSB +: 4] != QUEUE[3:0]
                              || res_data[AXDZ_MV_RESULT_GEN_LSB +: 4] != gen))
                $error("tx_sched: a result of another queue or generation");
            if (res_valid && !pk_inbuf[r_ctx])
                $error("tx_sched: a result for a packet not issued");
            if (res_valid && r_sop == r_open)
                $error("tx_sched: results out of command order");
            if (G1 && (o_cand || (u_take && unit_segs != 8'd1)))
                $error("tx_sched: a multi-entry packet or ORPHAN without gather");
            if (unit_valid && unit_segs == 8'd0)
                $error("tx_sched: empty gathered unit");
            if (DIRECT_RECORD && record_valid && sq_consumer - s_out >= RECORDS)
                $error("tx_sched: would overwrite a live validated record");
            if (seg_free > SEGS[SEG_LOG2:0] || (e_take && seg_free == 0))
                $error("tx_sched: segment storage credit out of range");
            // without gather: the derived values against the stored ones
            // (still written in simulation, unread in synthesis)
            if (G1 && (p_out != s_out[PKT_LOG2:0] || p_take != s_take[PKT_LOG2:0]))
                $error("tx_sched: packet and entry pointers apart without gather");
            if (res_valid && (r_seq != result_reference || r_seq1 != r_seq + 32'd1))
                $error("tx_sched: derived result sequence wrong");
            if (G1 && ist == I_IDLE && i_have && i_bytes != pk_bytes[pi])
                $error("tx_sched: derived issue bytes wrong");
            if (G1 && o_have && o_bytes != pk_bytes[po])
                $error("tx_sched: derived packet bytes wrong");
            if (o_start && orph_r > 9'd255)
                $error("tx_sched: more than 255 entries cut by STOP");
            if (rsv_valid && beats_w > (32'd1 << BUF_LOG2))
                $error("tx_sched: a packet larger than the TX buffer");
            if (a_go && a_rsv && pk_n32 > SEGS)
                $error("tx_sched: a packet of more entries than the segment ring");
            if (o_adv && pk_rsvd[po] && reserved == {RW{1'b0}})
                $error("tx_sched: reservation count underflow");
            if (done && dq_w - dq_r == PKTS[PKT_LOG2:0])
                $error("tx_sched: done queue overflow");
        end
    end
`endif

endmodule
