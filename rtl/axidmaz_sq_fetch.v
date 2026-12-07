// axidmaZero - packet SQ fetch
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Fetches one packet queue's SQ entries through the read mover's CONTROL
// port (docs/movers.md sections 2 and 12), validates them in SQ order
// (axidmaz_desc_check) and buffers them for the scheduler.
//
//   - Fetch: while the queue is RUNNING, entries published and not yet
//     requested are read in commands of at most 2^FETCH_LOG2 entries that
//     never cross the ring end, CLASS = QUEUE, TAG KIND = SQ fetch with
//     the first slot. A command is issued only when the entry buffer has
//     room for all of it, counting entries already requested. A CONTROL
//     beat is accepted immediately or, for two entries on a 512-bit bus,
//     after one extra clock.
//   - SQ_CONSUMER (the fetch point, abi.md section 8) advances as each
//     entry leaves validation into the buffer, never before its bytes have
//     arrived, so software never rewrites a slot still being read.
//   - A rejected entry (a fault class) is buffered with its class and is
//     the last one: the fetcher halts (no fetch, nothing more buffered)
//     and reports the fault with the entry's sequence. The entries before
//     it stay buffered; they are owed their completions.
//   - A fetch that fails (RESP or WINDOW in its result; its beats carry
//     ERR) is a fault without an SQ entry: AXI_RD_SQ, or BOUNDS for a
//     window violation. Nothing from the failing entry on is buffered;
//     the fetcher stops and discards its buffer, as for cancel (a fault
//     whose boundary is older than the buffered entries). Discarded and
//     later arriving entries are dropped; outstanding fetches still finish.
//     After a rejection the first fault is decided: a failed fetch then
//     discards nothing (the buffered entries are owed) and is reported as
//     a later fault. Every failed fetch is reported, for the fault record.
//   - The packet state of validation is cleared outside RUNNING, STOPPING
//     and FAULT: a packet cut by STOP is never continued after ENABLE.
//   - g_cancel (global reset) stops issuing on its first clock: the
//     core takes the queue as quiet once nothing is offered or
//     outstanding, so no fetch may start after that.
//   - q_reset (the queue entered DISABLED) restarts every sequence at 0.
//     RESET needs memory quiescence and a global reset cancels first, so
//     no fetch is outstanding then (asserted in simulation).
//
// The entry buffer is a FIFO of validated entries. On a TX queue a second
// FIFO holds the segment count of each complete unit (up to EOP, or up to
// a rejected entry), which the scheduler needs to reserve CQ slots before
// it reads a packet; 2^ENT_LOG2 >= MAX_GATHER so a whole packet fits.
// The scheduler takes a unit no later than its first entry: room is
// counted in entries only, so the unit FIFO, as deep as the entry FIFO,
// cannot overflow. Entries of a packet cut by STOP have no unit.
//
// busy: a fetch outstanding, an entry in flight or validation, or entries
// or units buffered. The core folds it into MEM_QUIESCENT.
//
// fetched: one clock per entry validated into the buffer, as SQ_CONSUMER
// advances (the SQ_FETCHES counter).
//
// tail_open: busy without the buffered entries (a fault not yet reported
// included). Fetches are issued only in RUNNING, so outside RUNNING a low
// tail_open seals the buffer: no entry, unit or fault comes after it and
// sq_consumer is final. The scheduler retires the entries of a packet cut
// by STOP (no unit) up to sq_consumer - 1 only then; ent_valid alone
// cannot tell, the FIFO shows a pushed entry two clocks late.
//
// On a 512-bit bus a fetch starting in the upper half reads one entry.
// Aligned fetches can batch normally; the assembler takes one entry a clock.

`timescale 1ns/1ps

module axidmaz_sq_fetch #(
    parameter integer   QTYPE         = 0,         // PKT_TX or PKT_RX
    parameter integer   QUEUE         = 0,         // CMD.QUEUE
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   P_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,         // mover data width
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   MAX_GATHER    = 1,
    parameter integer   RING_LOG2_MAX = 4,
    parameter integer   DRE           = 0,
    parameter integer   ENT_LOG2      = 4,         // entry buffer: 2^ENT_LOG2 entries
    parameter integer   FETCH_LOG2    = 3,         // at most 2^FETCH_LOG2 entries per fetch
    parameter integer   META          = 1,         // CAPS0.TX_METADATA: TX METADATA kept (else 0)
    parameter integer   SHARED_CHECK  = 0,         // serialized SQ bus supplies assembled/checked records
    parameter integer   SHARED_STORE  = 0,         // validated entries buffered in the common store
    parameter integer   DIRECT_RECORD = 0          // scheduler retains the record from validation
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // queue (axidmaz_queue_csr)
    input  wire [2:0]             state,
    input  wire                   q_reset,
    input  wire                   cancel,          // pulse: discard the buffer (fault boundary older)
    input  wire                   g_cancel,        // global reset: issue nothing
    input  wire [3:0]             gen,
    input  wire [63:0]            cfg_sq_base,
    input  wire [4:0]             cfg_sq_log2,
    input  wire [4:0]             cfg_cq_log2,
    input  wire [31:0]            cfg_max_packet,
    input  wire [1:0]             cfg_rx_policy,
    input  wire [2:0]             cfg_rx_offset,
    input  wire [3:0]             cfg_q_cache,
    input  wire [2:0]             cfg_q_prot,
    input  wire [3:0]             cfg_qos,
    input  wire [31:0]            sq_producer,
    output reg  [31:0]            sq_consumer,

    // read mover command
    output reg                    cmd_valid,
    input  wire                   cmd_ready,
    output reg  [159:0]           cmd_data,

    // CONTROL beats of this queue
    input  wire                   beat_valid,
    output wire                   beat_ready,
    input  wire [(8<<MM_BYTES_LOG2)-1:0] beat_data,
    input  wire [39:0]            beat_side,

    // Shared assembler/validator, used by the serial 32-bit queue bus.
    input  wire                   shared_arrive,
    input  wire                   shared_error,
    output wire                   shared_request,
    input  wire                   shared_valid,
    input  wire [255:0]           shared_entry,
    input  wire [7:0]             shared_class,
    input  wire                   shared_end,
    output wire                   store_push, store_pop,
    output wire                   store_pending,
    input  wire                   store_full, store_valid,
    input  wire [138:0]           store_head,

    // results of this queue's fetches (always taken)
    input  wire                   res_valid,
    input  wire [111:0]           res_data,

    // faults
    output reg                    fault,
    output reg  [7:0]             fault_class,
    output reg                    fault_has_seq,   // the fault has an SQ entry
    output reg  [31:0]            fault_seq,

    // validated entries
    output wire                   ent_valid,
    input  wire                   ent_ready,
    output wire [P_ADDR_BITS-1:0] ent_addr,
    output wire [31:0]            ent_len,
    output wire [31:0]            ent_cookie,
    output wire [31:0]            ent_meta,
    output wire                   ent_sop,
    output wire                   ent_eop,
    output wire                   ent_notify,
    output wire [7:0]             ent_class,

    // complete units (TX): segment count of the oldest
    output wire                   unit_valid,
    input  wire                   unit_ready,
    output wire [7:0]             unit_segs,

    output wire                   fetched,
    output wire                   busy,
    output wire                   tail_open
);

    localparam integer DW = 8 << MM_BYTES_LOG2;

`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam [31:0] QT_TX   = {28'd0, AXDZ_QTYPE_PKT_TX};
    localparam        IS_TX   = (QTYPE == QT_TX);
    localparam integer EW_BEAT = (DW > 256) ? 256 : DW;
    localparam integer K      = 256 / EW_BEAT;         // assembler beats per entry
    localparam integer KB     = (K > 1) ? $clog2(K) : 1;
    localparam integer EW     = P_ADDR_BITS + 32 * 3 + 3 + 8;   // buffered entry
    // Ring, room and fetch counts are at most 2^RING_LOG2_MAX and 2^ENT_LOG2:
    // MW bits. With a single legal ring size, the size is that constant.
    localparam integer MW     = (RING_LOG2_MAX > ENT_LOG2) ? RING_LOG2_MAX + 1 : ENT_LOG2 + 1;
    localparam integer NW     = FETCH_LOG2 + 1;
    localparam integer OUT_W  = SHARED_CHECK != 0 ? 1 : 7;
    localparam [31:0]  FMAX32 = 32'd1 << FETCH_LOG2;
    localparam [31:0]  DEPTH32 = 32'd1 << ENT_LOG2;
    localparam [31:0]  RL32   = RING_LOG2_MAX;
    localparam [MW-1:0] FMAX  = FMAX32[MW-1:0];
    localparam [MW-1:0] DEPTHM = DEPTH32[MW-1:0];

    generate
        `AXDZ_CHECK(bad_shared_store, SHARED_STORE != 0 && (SHARED_CHECK == 0 || P_ADDR_BITS != 32),
                    "shared store requires normalized 32-bit validation results")
        `AXDZ_CHECK(bad_direct_record, DIRECT_RECORD != 0 && SHARED_CHECK == 0,
                    "direct records require the shared validator")
        `AXDZ_CHECK(bad_mm, MM_BYTES_LOG2 < 2 || MM_BYTES_LOG2 > 6, "MM_BYTES_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_qaddr, Q_ADDR_BITS < 32 || Q_ADDR_BITS > 64, "Q_ADDR_BITS must be 32..64")
        `AXDZ_CHECK(bad_queue, QUEUE < 0 || QUEUE > 15, "QUEUE must be 0..15")
        `AXDZ_CHECK(bad_fetch, FETCH_LOG2 < 0 || FETCH_LOG2 > ENT_LOG2, "FETCH_LOG2 must be 0..ENT_LOG2")
        `AXDZ_CHECK(bad_ent, ENT_LOG2 < 1 || ENT_LOG2 > 8, "ENT_LOG2 must be 1..8")
        `AXDZ_CHECK(bad_gdepth, (1 << ENT_LOG2) < MAX_GATHER, "2^ENT_LOG2 must hold MAX_GATHER entries")
    endgenerate

    wire s_run  = state == AXDZ_QSTATE_RUNNING[2:0];
    wire s_stp  = state == AXDZ_QSTATE_STOPPING[2:0];
    wire s_flt  = state == AXDZ_QSTATE_FAULT[2:0];
    wire s_dis  = state == AXDZ_QSTATE_DISABLED[2:0];
    wire s_cfg  = state == AXDZ_QSTATE_CONFIGURED[2:0];

    reg         halted;                 // a rejected entry was buffered
    reg         dead;                   // fetch failed or cancelled: buffer discarded
    reg         ferr;                   // an ERR beat seen: nothing more is buffered

    // ------------------------------------------------------------------
    // Fetch issue
    // ------------------------------------------------------------------
    reg  [31:0]         fetch_seq;      // next entry to request
    reg  [Q_ADDR_BITS-1:5] fetch_word;  // its address in 32-byte SQ entries
    wire [63:0]         fetch_addr64;
    assign fetch_addr64[Q_ADDR_BITS-1:0] = {fetch_word, 5'd0};
    generate
        if (Q_ADDR_BITS < 64) begin : g_addr
            assign fetch_addr64[63:Q_ADDR_BITS] = {(64 - Q_ADDR_BITS){1'b0}};
            wire unused_hi = &{1'b0, cfg_sq_base[63:Q_ADDR_BITS]};
        end
    endgenerate
    reg  [ENT_LOG2:0]   resv;           // entries requested and not yet popped or dropped
    reg  [OUT_W-1:0]   outst;          // fetch commands without a result
    reg  [8:0]          inflight;       // entries requested, not yet arrived

    wire [4:0]  sq_l2    = (RING_LOG2_MAX == AXDZ_RING_LOG2_MIN) ? RL32[4:0] : cfg_sq_log2;
    wire [MW-1:0] ring_mask;
    wire [MW-1:0] slot = {1'b0, fetch_seq[MW-2:0]} & ring_mask;
    wire          end_in_batch;
    wire [NW-1:0] end_entries;
    generate
        genvar bit_num;
        for (bit_num = 0; bit_num < MW; bit_num = bit_num + 1) begin : g_slot_mask
            localparam [4:0] BIT_INDEX = bit_num;
            assign ring_mask[bit_num] = sq_l2 > BIT_INDEX;
        end
        if (FETCH_LOG2 <= AXDZ_RING_LOG2_MIN) begin : g_fixed_tail
            // Every legal ring is a multiple of the maximum batch size.
            assign end_in_batch = ((ring_mask & ~slot) >> FETCH_LOG2) == {MW{1'b0}};
            assign end_entries = FMAX[NW-1:0] - (slot[NW-1:0] & (FMAX[NW-1:0] - 1'b1));
        end else begin : g_variable_tail
            wire [MW-1:0] ring_n = {{(MW-1){1'b0}}, 1'b1} << sq_l2;
            wire [MW-1:0] to_end = ring_n - slot;
            assign end_in_batch = to_end <= FMAX;
            assign end_entries = to_end[NW-1:0];
        end
    endgenerate
    wire [31:0] avail_w  = sq_producer - fetch_seq;
    wire [MW-1:0] avail  = avail_w[MW-1:0];             // occupancy is at most the ring (legal doorbells)
    wire [31:0] resv32   = {{(31-ENT_LOG2){1'b0}}, resv};
    wire [MW-1:0] room   = DEPTHM - resv32[MW-1:0];
    // For Fmax the size is found over two clocks: the bounds are
    // registered (n_a, n_b), the command one clock later. Between
    // commands the published count and the room only grow, so stale
    // bounds are safe; the clock after a command handshake (fetch_seq and
    // resv moving) issues nothing.
    wire [MW-1:0] ready_entries = (avail < room) ? avail : room;
    reg  [NW-1:0] n_a, n_b;             // the two bounds, capped at FMAX
    reg  [MW-2:0] slot_r;
    reg         near_end;
    wire [31:0] slot32   = {{(33 - MW){1'b0}}, slot_r};
    reg         cool;                   // a command was taken last clock
    wire [NW-1:0] n_fetch = (n_a < n_b) ? n_a : n_b;
    wire        issue    = s_run && !g_cancel && !halted && !dead && !ferr && !cmd_valid && !cool && n_fetch != {NW{1'b0}}
                        && (SHARED_CHECK != 0 || !(&outst));
    wire        cmd_hs   = cmd_valid && cmd_ready;

    always @(posedge clk) begin
        n_a      <= (ready_entries < FMAX) ? ready_entries[NW-1:0] : FMAX[NW-1:0];
        n_b      <= end_in_batch ? end_entries : FMAX[NW-1:0];
        slot_r   <= slot[MW-2:0];
        near_end <= end_in_batch;
        cool     <= rst_n && cmd_hs;
    end
    reg  [NW-1:0] cmd_n;                // entries of the command on offer
    wire [31:0] cmd_n32  = {{(32 - NW){1'b0}}, cmd_n};
    reg         cmd_wrap;               // it ends at the ring end

    always @(posedge clk) begin
        if (!rst_n) begin
            cmd_valid <= 1'b0;
            cmd_data  <= 160'd0;
            cmd_n     <= {NW{1'b0}};
            cmd_wrap  <= 1'b0;
        end else begin
            if (cmd_hs)
                cmd_valid <= 1'b0;
            if (issue) begin
                cmd_valid <= 1'b1;
                cmd_n     <= n_fetch;
                cmd_wrap  <= near_end && n_fetch == n_b;
                cmd_data  <= 160'd0;
                cmd_data[AXDZ_MV_CMD_OP_LSB +: 2]     <= AXDZ_MV_OP_MOVE;
                cmd_data[AXDZ_MV_CMD_PORT_LSB +: 2]   <= AXDZ_MV_PORT_CONTROL;
                cmd_data[AXDZ_MV_CMD_CLASS_LSB]       <= AXDZ_MV_CLASS_QUEUE;
                cmd_data[AXDZ_MV_CMD_QUEUE_LSB +: 4]  <= QUEUE[3:0];
                cmd_data[AXDZ_MV_CMD_GEN_LSB +: 4]    <= gen;
                cmd_data[AXDZ_MV_CMD_TAG_LSB +: 24]   <= {6'd0, slot32[15:0], 2'd0};   // KIND 0: SQ fetch
                cmd_data[AXDZ_MV_CMD_CACHE_LSB +: 4]  <= cfg_q_cache;
                cmd_data[AXDZ_MV_CMD_PROT_LSB +: 3]   <= cfg_q_prot;
                cmd_data[AXDZ_MV_CMD_QOS_LSB +: 4]    <= cfg_qos;
                cmd_data[AXDZ_MV_CMD_LEN_LSB +: 32]   <= {{(27 - NW){1'b0}}, n_fetch, 5'd0};
                cmd_data[AXDZ_MV_CMD_ADDR_LSB +: 64]  <= fetch_addr64;
            end
        end
    end

    // ------------------------------------------------------------------
    // Beat assembly: K beats per 32-byte entry
    // ------------------------------------------------------------------
    wire [EW_BEAT-1:0] asm_data;
    wire               asm_valid, b_err;
    generate
        if (SHARED_CHECK != 0) begin : g_shared_input
            assign beat_ready = 1'b1;
            assign asm_valid = 1'b0;
            assign asm_data = {EW_BEAT{1'b0}};
            assign b_err = 1'b0;
            wire unused_beats = &{1'b0, beat_valid, beat_data, beat_side};
        end else if (DW == 512) begin : g_split
            reg         upper_pending;
            wire [6:0]  nb = beat_side[AXDZ_MV_BEAT_NBYTES_LSB +: 7];
            wire        pair = nb == 7'd64;

            // The mover holds a pair stable until both entries have reached
            // the assembler. Its result is eligible only after that handshake.
            assign beat_ready = !beat_valid || !pair || upper_pending;
            assign asm_valid  = beat_valid;
            assign asm_data   = upper_pending ? beat_data[511:256] : beat_data[255:0];
            assign b_err      = beat_side[AXDZ_MV_BEAT_ERR_LSB];

            always @(posedge clk) begin
                if (!rst_n || q_reset)
                    upper_pending <= 1'b0;
                else if (beat_valid)
                    upper_pending <= pair && !upper_pending;
            end
`ifndef SYNTHESIS
            always @(posedge clk)
                if (rst_n && beat_valid && beat_ready && nb != 7'd32 && nb != 7'd64)
                    $error("sq_fetch: expected one or two entries in a read beat");
`endif
        end else begin : g_direct
            assign beat_ready = 1'b1;
            assign asm_valid  = beat_valid;
            assign asm_data   = beat_data;
            assign b_err      = beat_side[AXDZ_MV_BEAT_ERR_LSB];
        end
    endgenerate
    reg  [KB-1:0] asm_i;
    reg          asm_err;
    wire         asm_last = (K == 1) || asm_i == K[KB-1:0] - 1'b1;
    wire         arrive   = SHARED_CHECK != 0 ? shared_arrive : asm_valid && asm_last;
    wire         arr_err  = SHARED_CHECK != 0 ? shared_error : asm_err || b_err;
    // The entry as validation needs it, word by word: a field validation
    // only tests for zero (the other direction's address) is kept as one
    // bit, the payload address bits at and above P_ADDR_BITS as one bit
    // (bit P_ADDR_BITS), the reserved CONTROL bits as one (bit 4). Every
    // class and buffered field is unchanged, and the assembler stores only
    // the bits that remain. Each word depends on itself alone, so a beat
    // is reduced in place before it is stored.
    localparam [31:0] HI_MASK = (P_ADDR_BITS >= 64) ? 32'hFFFF_FFFF : ((32'd1 << (P_ADDR_BITS - 32)) - 32'd1);
    localparam [31:0] HI_BIT  = (P_ADDR_BITS >= 64) ? 32'd0 : (32'd1 << (P_ADDR_BITS - 32));
    localparam integer W_SRC  = AXDZ_PKT_SQ_SRC_ADDR_OFF / 4;
    localparam integer W_DST  = AXDZ_PKT_SQ_DST_ADDR_OFF / 4;
    localparam integer W_CTRL = AXDZ_PKT_SQ_CONTROL_OFF / 4;
    localparam integer W_ADDR = IS_TX ? W_SRC : W_DST;       // the payload address
    localparam integer W_ZERO = IS_TX ? W_DST : W_SRC;       // must be 0

    function [255:0] reduce(input [255:0] e);
        reg [31:0] w;
        integer i;
        begin
            for (i = 0; i < 8; i = i + 1) begin
                w = e[i*32 +: 32];
                if (i == W_ZERO || i == W_ZERO + 1)
                    reduce[i*32 +: 32] = {31'd0, |w};
                else if (i == W_ADDR + 1)
                    reduce[i*32 +: 32] = (w & HI_MASK) | ((|(w & ~HI_MASK)) ? HI_BIT : 32'd0);
                else if (i == W_CTRL)
                    reduce[i*32 +: 32] = (w & ~AXDZ_PKT_SQ_CONTROL_RESERVED)
                                       | ((|(w & AXDZ_PKT_SQ_CONTROL_RESERVED)) ? 32'h10 : 32'd0);
                else
                    reduce[i*32 +: 32] = w;
            end
        end
    endfunction

    // the beat reduced as if it were at each of the K places
    wire [255:0] beat_r = reduce({K{asm_data}});
    wire [255:0] arr_ent;
    generate
        if (K == 1) begin : g_one
            assign arr_ent = beat_r;
        end else begin : g_many
            reg [255-EW_BEAT:0] asm_q;  // the entry's earlier beats, at their places
            assign arr_ent = {beat_r[255-:EW_BEAT], asm_q};
            genvar j;
            for (j = 0; j < K - 1; j = j + 1) begin : g_place
                always @(posedge clk)
                    if (asm_valid && asm_i == j)
                        asm_q[j*EW_BEAT +: EW_BEAT] <= beat_r[j*EW_BEAT +: EW_BEAT];
            end
        end
    endgenerate
    wire         to_check = arrive && !arr_err && !ferr && !halted && !dead;

    always @(posedge clk) begin
        if (!rst_n) begin
            asm_i   <= {KB{1'b0}};
            asm_err <= 1'b0;
        end else if (asm_valid) begin
            asm_i   <= asm_last ? {KB{1'b0}} : asm_i + 1'b1;
            asm_err <= !asm_last && arr_err;
        end
    end

    // ------------------------------------------------------------------
    // Validation
    // ------------------------------------------------------------------
    wire         v_valid;
    wire [255:0] v_entry;
    wire [7:0]   v_class;
    wire         v_end;
    wire         gclear = !(s_run || s_stp || s_flt);

    generate
        if (SHARED_CHECK != 0) begin : g_shared_check
            assign shared_request = to_check;
            assign {v_valid, v_entry, v_class, v_end} = {shared_valid, shared_entry, shared_class, shared_end};
            wire unused_assembly = &{1'b0, arr_ent, gclear, cfg_max_packet, cfg_cq_log2, cfg_rx_policy, cfg_rx_offset};
        end else begin : g_local_check
            assign shared_request = 1'b0;
            wire unused_shared = &{1'b0, shared_arrive, shared_error, shared_valid, shared_entry, shared_class, shared_end};
            wire unused_rx;
            axidmaz_desc_check #(
                .QTYPE(QTYPE), .P_ADDR_BITS(P_ADDR_BITS), .MM_BYTES_LOG2(MM_BYTES_LOG2), .MAX_LEN(MAX_LEN),
                .MAX_GATHER(MAX_GATHER), .RING_LOG2_MAX(RING_LOG2_MAX), .DRE(DRE), .META(META),
                .SPACED_INPUT((K > 1) ? 1 : 0)
            ) u_check (
                .clk(clk), .rst_n(rst_n), .clear(gclear),
                .cfg_max_packet(cfg_max_packet), .cfg_sq_log2(cfg_sq_log2), .cfg_cq_log2(cfg_cq_log2),
                .cfg_rx_spill(cfg_rx_policy == 2'd1), .cfg_rx_offset(cfg_rx_offset),
                .in_valid(to_check), .in_rx(1'b0), .in_entry(arr_ent),
                .out_valid(v_valid), .out_rx(unused_rx), .out_entry(v_entry), .out_class(v_class), .out_end(v_end)
            );
        end
    endgenerate

    wire push    = v_valid && !halted && !dead;
    wire v_drop  = v_valid && !push;
    wire reject  = push && v_class != AXDZ_ERRCLASS_NONE;
    reg  [1:0] chk_n;                   // entries inside validation

    // ------------------------------------------------------------------
    // Entry buffer and unit counts
    // ------------------------------------------------------------------
    wire [63:0] v_addr = (SHARED_CHECK != 0 || IS_TX) ? v_entry[AXDZ_PKT_SQ_SRC_ADDR_OFF*8 +: 64]
                                                    : v_entry[AXDZ_PKT_SQ_DST_ADDR_OFF*8 +: 64];
    wire [31:0] v_ctrl = v_entry[AXDZ_PKT_SQ_CONTROL_OFF*8 +: 32];
    // TX METADATA is ignored without CAPS0.TX_METADATA (RX keeps it: it must be 0)
    wire [31:0] v_meta = (IS_TX && META == 0) ? 32'd0 : v_entry[AXDZ_PKT_SQ_METADATA_OFF*8 +: 32];
    wire [EW-1:0] f_din = {v_class, v_ctrl[AXDZ_PKT_SQ_CONTROL_NOTIFY_LSB], v_ctrl[AXDZ_PKT_SQ_CONTROL_EOP_LSB],
                           v_ctrl[AXDZ_PKT_SQ_CONTROL_SOP_LSB], v_meta,
                           v_entry[AXDZ_PKT_SQ_COOKIE_OFF*8 +: 32], v_entry[AXDZ_PKT_SQ_LENGTH_OFF*8 +: 32],
                           v_addr[P_ADDR_BITS-1:0]};
    wire [EW-1:0] f_dout;
    wire          f_valid, f_full;
    wire          units_held;                         // TX: units not taken yet
    wire          flush   = dead || s_dis;            // discard: nobody takes these
    wire          f_pop   = f_valid && (flush || ent_ready);
    reg  [ENT_LOG2:0] held;                           // entries in the buffer
    assign store_pending = SHARED_STORE != 0 && !flush && held != 0;

    generate
        if (DIRECT_RECORD != 0) begin : g_direct_record
            // The sequence is the record index. Only entry availability is
            // buffered here; the scheduler reads the validation-time copy.
            assign {store_push, store_pop} = 2'd0;
            assign f_full = held[ENT_LOG2];
            if (IS_TX) begin : g_tx_ready
                assign f_valid = held != 0;
            end else begin : g_rx_ready
                // Register availability before combining it with the RX
                // admission path. DRAIN treats a pending record as present.
                reg available;
                always @(posedge clk)
                    available <= rst_n && !q_reset && held > {{ENT_LOG2{1'b0}}, f_pop};
                assign f_valid = available;
            end
            assign f_dout = {EW{1'b0}};
            wire unused_store = &{1'b0, f_din, store_full, store_valid, store_head};
        end else if (SHARED_STORE != 0) begin : g_shared_store
            assign {store_push, store_pop} = {push, f_pop};
            assign {f_full, f_valid, f_dout} = {store_full, store_valid, store_head};
            wire unused_local_data = &{1'b0, f_din};
        end else begin : g_local_store
            assign {store_push, store_pop} = 2'd0;
            wire unused_store = &{1'b0, store_full, store_valid, store_head};
            axidmaz_fifo #(.WIDTH(EW), .DEPTH_LOG2(ENT_LOG2), .LUTRAM(1)) u_ent (
                .clk(clk), .rst_n(rst_n), .push(push), .din(f_din), .full(f_full),
                .pop(f_pop), .dout(f_dout), .dout_valid(f_valid)
            );
        end
    endgenerate

    assign ent_valid  = f_valid && !flush;
    assign {ent_class, ent_notify, ent_eop, ent_sop, ent_meta, ent_cookie, ent_len, ent_addr} = f_dout;

    generate
        if (IS_TX) begin : g_units
            reg  [7:0] segs;            // entries of the unit being buffered
            wire       u_push = push && v_end;
            wire       u_valid, u_full;
            wire       u_pop  = u_valid && (flush || unit_ready);
            reg  [ENT_LOG2:0] u_n;      // units in the FIFO
            always @(posedge clk) begin
                if (!rst_n || flush || gclear)
                    segs <= 8'd0;
                else if (push)
                    segs <= v_end ? 8'd0 : segs + 8'd1;
                if (!rst_n)
                    u_n <= {(ENT_LOG2+1){1'b0}};
                else
                    u_n <= u_n + {{ENT_LOG2{1'b0}}, u_push} - {{ENT_LOG2{1'b0}}, u_pop};
            end
            assign units_held = u_n != {(ENT_LOG2+1){1'b0}};
            axidmaz_fifo #(.WIDTH(8), .DEPTH_LOG2(ENT_LOG2), .LUTRAM(1)) u_unit (
                .clk(clk), .rst_n(rst_n), .push(u_push), .din(MAX_GATHER > 1 ? segs + 8'd1 : 8'd1), .full(u_full),
                .pop(u_pop), .dout(unit_segs), .dout_valid(u_valid)
            );
            assign unit_valid = u_valid && !flush;
            wire unused_u = &{1'b0, u_full};
        end else begin : g_nounits
            assign unit_valid = 1'b0;
            assign unit_segs  = 8'd0;
            assign units_held = 1'b0;
            wire unused_u = &{1'b0, unit_ready, v_end};     // every RX entry is a unit
        end
    endgenerate

    // ------------------------------------------------------------------
    // Results, faults, sequences and counts
    // ------------------------------------------------------------------
    wire [1:0] r_resp   = res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire       r_window = res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire       r_fail   = res_valid && (r_resp != AXDZ_MV_RESP_OKAY || r_window);
    wire [7:0] r_class  = r_window ? AXDZ_ERRCLASS_BOUNDS : AXDZ_ERRCLASS_AXI_RD_SQ;
    // A failed fetch is reported the next clock, unless a rejection takes
    // the fault output: then it waits one clock in rf_pend. Rejections
    // happen once (halted), so one waiting failure is enough.
    reg        rf_pend;                 // a failed fetch not yet reported
    reg  [7:0] rf_class;
    wire       rep_pend = !reject && rf_pend;
    wire       rep_now  = !reject && !rf_pend && r_fail;

    always @(posedge clk) begin
        if (!rst_n || q_reset) begin
            halted      <= 1'b0;
            dead        <= 1'b0;
            ferr        <= 1'b0;
            fetch_seq   <= 32'd0;
            sq_consumer <= 32'd0;
            resv        <= {(ENT_LOG2+1){1'b0}};
            outst       <= {OUT_W{1'b0}};
            inflight    <= 9'd0;
            chk_n       <= 2'd0;
            held        <= {(ENT_LOG2+1){1'b0}};
            rf_pend     <= 1'b0;
            rf_class    <= 8'd0;
            fault       <= 1'b0;
            fault_class <= 8'd0;
            fault_has_seq <= 1'b0;
            fault_seq   <= 32'd0;
        end else begin
            if (cmd_hs)
                fetch_seq <= fetch_seq + cmd_n32;
            if (push)
                sq_consumer <= sq_consumer + 32'd1;
            resv     <= resv + (cmd_hs ? cmd_n32[ENT_LOG2:0] : {(ENT_LOG2+1){1'b0}})
                             - {{ENT_LOG2{1'b0}}, f_pop} - {{ENT_LOG2{1'b0}}, arrive && !to_check}
                             - {{ENT_LOG2{1'b0}}, v_drop};
            if (SHARED_CHECK == 0)
                outst <= outst + {{(OUT_W-1){1'b0}}, cmd_hs} - {{(OUT_W-1){1'b0}}, res_valid};
            else if (cmd_hs || res_valid)
                outst <= {{(OUT_W-1){1'b0}}, cmd_hs};
            inflight <= inflight + (cmd_hs ? cmd_n32[8:0] : 9'd0) - {8'd0, arrive};
            chk_n    <= chk_n + {1'b0, to_check} - {1'b0, v_valid};
            held     <= held + {{ENT_LOG2{1'b0}}, push} - {{ENT_LOG2{1'b0}}, f_pop};
            if (arrive && arr_err)
                ferr <= 1'b1;
            if (reject)
                halted <= 1'b1;
            // a failed fetch discards the buffer unless a rejection, older,
            // already fixed the fault boundary: its entries are owed
            if (cancel || (r_fail && !halted && !reject))
                dead <= 1'b1;
            if (r_fail && !rep_now) begin
                rf_pend  <= 1'b1;
                rf_class <= r_class;
            end else if (rep_pend) begin
                rf_pend  <= 1'b0;
            end
            // one fault per clock: a rejection first (its entry is older
            // than any fetch failing at the same time)
            fault         <= reject || rf_pend || r_fail;
            fault_class   <= reject ? v_class : rf_pend ? rf_class : r_class;
            fault_has_seq <= reject;
            fault_seq     <= reject ? sq_consumer : 32'd0;
        end
    end

    // the address of fetch_seq: the ring base outside RUNNING's history
    // (CONFIGURED starts at slot 0), then advanced per command
    always @(posedge clk) begin
        if (s_dis || s_cfg)
            fetch_word <= cfg_sq_base[Q_ADDR_BITS-1:5];
        else if (cmd_hs)
            fetch_word <= cmd_wrap ? cfg_sq_base[Q_ADDR_BITS-1:5] : fetch_word + {{(Q_ADDR_BITS-5-NW){1'b0}}, cmd_n};
    end

    // a fault not yet seen by the queue keeps it from reaching QUIESCENT
    // The serial mover consumes the entire burst before returning a result,
    // including on RRESP error. Its outstanding bit covers all read beats.
    assign tail_open = cmd_valid || outst != 0 || (SHARED_CHECK == 0 && inflight != 9'd0)
                                     || chk_n != 2'd0 || units_held || rf_pend || fault;
    assign busy      = tail_open || held != {(ENT_LOG2+1){1'b0}};
    assign fetched   = push;

    wire unused_ok = &{1'b0, f_full, cfg_sq_base[4:0], beat_side[39:9], beat_side[7:0], res_data[111:3], avail_w[31:MW], resv32[31:MW], slot32[31:16], cmd_n32[31:9],
                       v_ctrl[31:11], v_ctrl[7:0], v_addr[63:0]};

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && q_reset && (outst != 0 || inflight != 9'd0 || cmd_valid))
            $error("sq_fetch: queue reset with a fetch outstanding");
        if (rst_n && !q_reset && r_fail && reject && rf_pend)
            $error("sq_fetch: two failed fetches waiting to be reported");
        if (rst_n && q_reset && (held != {(ENT_LOG2+1){1'b0}} || units_held))
            $error("sq_fetch: queue reset with entries or units buffered");
        if (rst_n && arrive && inflight == 9'd0)
            $error("sq_fetch: an entry nobody requested");
        if (rst_n && SHARED_CHECK != 0 && ((res_valid && inflight != 9'd0) ||
                                           (cmd_hs && outst != 0 && !res_valid)))
            $error("sq_fetch: serial mover retired early or accepted overlapping fetches");
        if (rst_n && res_valid && outst == 0)
            $error("sq_fetch: a result without a fetch");
        if (rst_n && r_fail && !ferr && !(arrive && arr_err))
            $error("sq_fetch: a failed fetch without ERR beats");
        if (rst_n && push && f_full)
            $error("sq_fetch: entry buffer overflow");
    end
`endif

endmodule
