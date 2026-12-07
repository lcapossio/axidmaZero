// axidmaZero - packet CQ and status publication
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Publishes one packet queue's completions (docs/abi.md sections 8, 9, 11
// and 12): writes the CQ entries through the write mover's CONTROL port,
// then the status record that covers them (docs/movers.md sections 2, 5,
// 7 and 12), and gives the published CQ producer to the queue block.
//
//   - Completions come from the scheduler in SQ order, each after the
//     results of its payload commands (movers.md section 7, payload_done
//     before cq_issue). The n-th completion since CONFIGURE reports SQ
//     entry n, so SQ_SEQ and CQ_SEQ are both its sequence.
//   - A completion is accepted only when its CQ slot is free: accepted
//     entries minus CQ_CONSUMER stay within the ring, so a write never
//     lands on an unconsumed entry. cq_accepted is that count; the
//     scheduler keeps the slot reservations of TX admission (abi.md
//     section 9) against it, so a reserved completion is never refused.
//   - CQ writes: contiguous accepted entries, at most 2^BATCH_LOG2 per
//     command and never across the ring end, TAG KIND = CQ write with the
//     first slot. Several may be outstanding.
//   - Publication groups (abi.md section 9, TX completion): cpl_last
//     marks the last completion of a group, which one status update
//     publishes whole: a TX packet's EOF entry, the last entry of a
//     rejected or aborted packet, every RX entry. A CQ write carries the
//     group end it completes, if any, to its result.
//   - Status writes: the 64-byte record (CQ_PRODUCER, SQ_CONSUMER, EPOCH,
//     STATE = Q_STATUS, the rest 0), CQ_PRODUCER = the latest group end
//     whose CQ writes have all returned OKAY, so it is issued only after
//     the results of the CQ writes it covers and never splits a group.
//     One is outstanding at a time, so the record never moves
//     backwards. cq_producer, the register and the CQ
//     interrupt's reference, moves when the status write returns OKAY.
//     cq_issued (st_last) is the record's CQ_PRODUCER from the clock its
//     write is offered: software may see it in memory before the result
//     returns, so the CQ_CONSUMER check is against it (its CQ writes
//     have all returned). It never rolls back, not on a failed write.
//     Publication lags by the writes ahead of the status write, up to
//     2^OUT_LOG2 of them: a deep OUT_LOG2 with small batches (a small
//     ring the consumer keeps full) costs latency, not bus rate.
//   - Fault boundary (flt_valid, the queue's first fault): flt_end is
//     the first sequence no longer owed, from the scheduler, which knows
//     what has completed (abi.md section 12): with an SQ entry, the entry
//     after it; without one, the end of the completed entries contiguous
//     with the published ones, a completion still waiting for cpl_ready
//     included. It is a group end. Completions from flt_end on are taken
//     and dropped. Later pulses change nothing.
//   - A CQ or status write that fails (RESP or WINDOW) is a fault
//     (AXI_WR_CQ, AXI_WR_STATUS, or BOUNDS for WINDOW; without an SQ
//     entry), every one of them
//     reported; publication ends: nothing more is issued (not even on
//     the clock of the failed result or of cancel), completions
//     are dropped, the commands already accepted still get their source
//     bytes and results. cancel (global reset) ends publication the same
//     way without a fault.
//   - busy: a command or result outstanding, a fault not yet seen by the
//     queue, a completion buffered (or accepted last clock, before the
//     buffer shows it), or entries owed (accepted, or up to the fault
//     boundary, and not yet published). The core folds it into
//     MEM_QUIESCENT.
//   - q_reset (the queue entered DISABLED) restarts every sequence at 0;
//     nothing is outstanding then (asserted in simulation).
//
// On a 512-bit bus all batches pack two entries per dense beat, with
// a partial beat if needed. The mover handles upper-half starts.

`timescale 1ns/1ps

module axidmaz_cq_pub #(
    parameter integer   QUEUE         = 0,         // CMD.QUEUE
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,         // mover data width
    parameter integer   CPL_LOG2      = 4,         // completion buffer: 2^CPL_LOG2 entries
    parameter integer   BATCH_LOG2    = 3,         // at most 2^BATCH_LOG2 entries per CQ write
    parameter integer   OUT_LOG2      = 2,         // at most 2^OUT_LOG2 commands outstanding
    parameter integer   RING_LOG2_MAX = 16,        // largest CQ ring CONFIGURE accepts, log2
    parameter integer   SERIAL_QUEUE  = 0,        // the mover accepts a new command at or after the old result
    parameter integer   SEQ_CHECK_BITS = 32,      // sufficient to distinguish publisher and frontend sequences
    parameter integer   SHARED_SOURCE = 0         // serial 32-bit writer formats the selected record
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // queue (axidmaz_queue_csr)
    input  wire [2:0]             state,
    input  wire                   q_reset,
    input  wire                   cancel,          // pulse: global reset, unissued publication cancelled
    input  wire [3:0]             gen,
    input  wire [63:0]            cfg_cq_base,
    input  wire [4:0]             cfg_cq_log2,
    input  wire [63:0]            cfg_status_addr,
    input  wire [31:0]            cfg_epoch,
    input  wire [3:0]             cfg_q_cache,
    input  wire [2:0]             cfg_q_prot,
    input  wire [3:0]             cfg_qos,
    input  wire [31:0]            cq_consumer,
    input  wire [31:0]            sq_consumer,     // for the status record
    input  wire [31:0]            q_status,        // Q_STATUS, for the status record
    output reg  [31:0]            cq_producer,     // published (status write returned OKAY)
    output wire [31:0]            cq_issued,       // CQ_PRODUCER of the latest status write issued

    // completions, in SQ order
    input  wire                   cpl_valid,
    output wire                   cpl_ready,
    input  wire [31:0]            cpl_cookie,
    input  wire [31:0]            cpl_actual,
    input  wire [31:0]            cpl_packet,
    input  wire [31:0]            cpl_meta,
    input  wire [15:0]            cpl_status,
    input  wire                   cpl_last,        // the last completion of a publication group
    output reg  [31:0]            cq_accepted,     // completions accepted since CONFIGURE

    // fault boundary: the queue's first fault
    input  wire                   flt_valid,
    input  wire [31:0]            flt_end,         // first sequence not owed

    // write mover command
    output reg                    cmd_valid,
    input  wire                   cmd_ready,
    output reg  [159:0]           cmd_data,

    // CONTROL source of this queue
    output wire                   src_valid,
    input  wire                   src_ready,
    output wire [(8<<MM_BYTES_LOG2)-1:0] src_data,
    output wire [39:0]            src_beat,
    input  wire [3:0]             shared_word,
    input  wire                   shared_last,
    output wire [383:0]           shared_record,  // {first four status words, CQ entry}

    // results of this queue's writes (always taken)
    input  wire                   res_valid,
    input  wire [111:0]           res_data,

    // faults of publication
    output reg                    fault,
    output reg  [7:0]             fault_class,

    output wire                   busy
);

    localparam integer DW   = 8 << MM_BYTES_LOG2;
    localparam integer DWB  = DW / 8;

`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer PART  = (DW > 256) ? 256 : DW;
    localparam integer K     = 256 / PART;             // source pieces per CQ entry
    localparam integer KS    = 2 * K;                  // beats per status record
    localparam integer BW    = $clog2(KS);             // beat counter
    localparam integer CW    = 32 * 4 + 16 + 1;        // buffered completion
    localparam integer OUT_W = SERIAL_QUEUE != 0 ? 1 : OUT_LOG2 + 1;
    // Ring and batch counts are at most 2^RING_LOG2_MAX and BMAX: MW bits.
    // With a single legal ring size, the size is that constant.
    localparam integer RL    = RING_LOG2_MAX;
    localparam integer NW    = BATCH_LOG2 + 1;
    localparam integer MW    = (RL + 1 > NW) ? RL + 1 : NW;
    localparam [31:0]  BMAX32 = 32'd1 << BATCH_LOG2;
    localparam [MW-1:0] BMAX = BMAX32[MW-1:0];
    localparam [1:0]   KIND_CQ = 2'd1;
    localparam [1:0]   KIND_ST = 2'd2;

    generate
        `AXDZ_CHECK(bad_mm, MM_BYTES_LOG2 < 2 || MM_BYTES_LOG2 > 6, "MM_BYTES_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_qaddr, Q_ADDR_BITS < 32 || Q_ADDR_BITS > 64, "Q_ADDR_BITS must be 32..64")
        `AXDZ_CHECK(bad_queue, QUEUE < 0 || QUEUE > 15, "QUEUE must be 0..15")
        `AXDZ_CHECK(bad_cpl, CPL_LOG2 < 1 || CPL_LOG2 > 8, "CPL_LOG2 must be 1..8")
        `AXDZ_CHECK(bad_batch, BATCH_LOG2 < 0 || BATCH_LOG2 > CPL_LOG2, "BATCH_LOG2 must be 0..CPL_LOG2")
        `AXDZ_CHECK(bad_out, OUT_LOG2 < 1 || OUT_LOG2 > 6, "OUT_LOG2 must be 1..6")
        `AXDZ_CHECK(bad_ring, RING_LOG2_MAX < AXDZ_RING_LOG2_MIN || RING_LOG2_MAX > 16,
                    "RING_LOG2_MAX must be RING_LOG2_MIN..16")
        `AXDZ_CHECK(bad_seq_compare, SEQ_CHECK_BITS < RING_LOG2_MAX + 3 || SEQ_CHECK_BITS > 32,
                    "SEQ_CHECK_BITS must cover two rings and the frontend's buffered entries")
        `AXDZ_CHECK(bad_shared_source, SHARED_SOURCE != 0 && (SERIAL_QUEUE == 0 || DW != 32),
                    "shared source requires a serial 32-bit writer")
    endgenerate

    wire s_dis = state == AXDZ_QSTATE_DISABLED[2:0];
    wire s_cfg = state == AXDZ_QSTATE_CONFIGURED[2:0];

    reg  [31:0] iss;                    // entries in issued CQ writes
    reg  [31:0] str;                    // entries whose bytes went to the mover
    reg  [31:0] cqd;                    // entries whose CQ writes returned OKAY
    reg  [31:0] st_last;                // CQ_PRODUCER of the last status write issued
    reg         st_out;                 // a status write without its result
    reg         faulted;                // the fault boundary is fixed
    reg  [31:0] endq;                   // first sequence not owed after the fault
    reg         ended;                  // publication over: a write failed, or cancel
    reg  [OUT_W-1:0] outst;             // commands without a result

    // ------------------------------------------------------------------
    // Completions in
    // ------------------------------------------------------------------
    // For Fmax the free slot count is registered: space_r is one clock
    // old, so it misses at most the completion accepted last clock
    // (CQ_CONSUMER only grows).
    localparam [31:0] RL32 = RL;
    wire [4:0]  cq_l2   = (RL == AXDZ_RING_LOG2_MIN) ? RL32[4:0] : cfg_cq_log2;
    wire [MW-1:0] ring_n = {{(MW-1){1'b0}}, 1'b1} << cq_l2;
    wire [31:0] used_w  = cq_accepted - cq_consumer;
    reg  [MW-1:0] space_r;
    reg         acc_last;
    wire        f_full, f_valid;
    wire        at_fault_end = cq_accepted[SEQ_CHECK_BITS-1:0] == endq[SEQ_CHECK_BITS-1:0];
    wire        drop    = ended || (faulted && at_fault_end);
    assign cpl_ready    = drop || (!f_full && space_r > {{(MW-1){1'b0}}, acc_last});
    wire        acc     = cpl_valid && cpl_ready && !drop;

    always @(posedge clk) begin
        if (!rst_n || q_reset) begin
            space_r  <= {MW{1'b0}};
            acc_last <= 1'b0;
        end else begin
            space_r  <= ring_n - used_w[MW-1:0];
            acc_last <= acc;
        end
    end

    wire [CW-1:0] f_din = {cpl_last, cpl_status, cpl_meta, cpl_packet, cpl_actual, cpl_cookie};
    wire [CW-1:0] f_dout;
    wire          f_pop;

    axidmaz_fifo #(.WIDTH(CW), .DEPTH_LOG2(CPL_LOG2), .LUTRAM(1)) u_cpl (
        .clk(clk), .rst_n(rst_n), .push(acc), .din(f_din), .full(f_full),
        .pop(f_pop), .dout(f_dout), .dout_valid(f_valid)
    );

    // ------------------------------------------------------------------
    // Command issue
    // ------------------------------------------------------------------
    // As in the SQ fetch, the size is found over two clocks: the bounds
    // are registered, the command one clock later. Between commands the
    // unissued count only grows; the clock after a handshake issues
    // nothing.
    wire [31:0] unis_w  = cq_accepted - iss;
    wire [MW-1:0] ring_mask;
    wire [MW-1:0] slot = {1'b0, iss[MW-2:0]} & ring_mask;
    wire          end_in_batch;
    wire [NW-1:0] end_entries;
    generate
        genvar bit_num;
        for (bit_num = 0; bit_num < MW; bit_num = bit_num + 1) begin : g_slot_mask
            localparam [4:0] BIT_INDEX = bit_num;
            assign ring_mask[bit_num] = cq_l2 > BIT_INDEX;
        end
        if (BATCH_LOG2 <= AXDZ_RING_LOG2_MIN) begin : g_fixed_tail
            // Each legal ring has a whole number of batches. In its last
            // batch, only the low batch index is needed for the tail count.
            assign end_in_batch = ((ring_mask & ~slot) >> BATCH_LOG2) == {MW{1'b0}};
            assign end_entries = BMAX[NW-1:0] - (slot[NW-1:0] & (BMAX[NW-1:0] - 1'b1));
        end else begin : g_variable_tail
            wire [MW-1:0] to_end = ring_n - slot;
            assign end_in_batch = to_end <= BMAX;
            assign end_entries = to_end[NW-1:0];
        end
    endgenerate
    reg  [NW-1:0] n_a, n_b;             // the two bounds, capped at BMAX
    reg  [MW-2:0] slot_r;
    reg         near_end;
    wire [31:0] slot32  = {{(33 - MW){1'b0}}, slot_r};
    reg         cool;
    // queue addresses: the accepted CQ ring and status record are inside
    // Q_ADDR_BITS (queue_csr), so only those bits are kept
    reg  [Q_ADDR_BITS-1:5] cq_word;     // the address of slot iss in 32-byte entries
    reg  [NW-1:0] cmd_n;                // entries of the CQ write on offer
    reg         cmd_st;                 // the command on offer is a status write
    reg         cmd_wrap;
    // the record of the status write on offer or outstanding: CQ_PRODUCER
    // is st_last (loaded with it, and unchanged until the next status
    // write); EPOCH is the configuration, constant outside DISABLED, where
    // no status write is in flight; SQ_CONSUMER and STATE are snapshots
    reg  [31:0] st_sqc, st_state;
    wire [511:0] st_rec;
    assign st_rec[AXDZ_STATUS_RECORD_CQ_PRODUCER_OFF*8 +: 32] = st_last;
    assign st_rec[AXDZ_STATUS_RECORD_SQ_CONSUMER_OFF*8 +: 32] = st_sqc;
    assign st_rec[AXDZ_STATUS_RECORD_EPOCH_OFF*8 +: 32]       = cfg_epoch;
    assign st_rec[AXDZ_STATUS_RECORD_STATE_OFF*8 +: 32]       = st_state;
    assign st_rec[511:128]                                    = 384'd0;
    wire [NW-1:0] n_cq  = (n_a < n_b) ? n_a : n_b;
    wire [1:0]  r_resp  = res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire        r_window = res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire        r_ok    = r_resp == AXDZ_MV_RESP_OKAY && !r_window;
    wire        r_fail  = res_valid && !r_ok;
    // A serial mover can stall the pending command until it returns the
    // old result. Offering the next command early hides that turnaround.
    wire        room    = SERIAL_QUEUE != 0 || outst != (1 << OUT_LOG2);
    // nothing new once publication ends, nor on the clock it ends
    wire        can     = !ended && !cancel && !r_fail && !cmd_valid && !cool && room;
    wire        new_groups = cqd[SEQ_CHECK_BITS-1:0] != st_last[SEQ_CHECK_BITS-1:0];
    wire        issue_st = can && !st_out && new_groups;
    assign cq_issued = st_last;
    wire        issue_cq = can && !issue_st && n_cq != {NW{1'b0}};
    wire [Q_ADDR_BITS-1:0] q_addr = issue_st ? {cfg_status_addr[Q_ADDR_BITS-1:6], 6'd0} : {cq_word, 5'd0};
    wire [63:0] q_addr64;
    assign q_addr64[Q_ADDR_BITS-1:0] = q_addr;
    generate
        if (Q_ADDR_BITS < 64) begin : g_addr
            assign q_addr64[63:Q_ADDR_BITS] = {(64 - Q_ADDR_BITS){1'b0}};
            wire unused_hi = &{1'b0, cfg_cq_base[63:Q_ADDR_BITS], cfg_status_addr[63:Q_ADDR_BITS]};
        end
    endgenerate
    wire        cmd_hs  = cmd_valid && cmd_ready;

    // n_a is cleared by a queue reset: a lifetime that ended with entries
    // unissued would otherwise leave a stale count for the next one
    always @(posedge clk) begin
        if (!rst_n || q_reset)
            n_a  <= {NW{1'b0}};
        else
            n_a  <= (unis_w[MW-1:0] < BMAX) ? unis_w[NW-1:0] : BMAX[NW-1:0];
        n_b      <= end_in_batch ? end_entries : BMAX[NW-1:0];
        slot_r   <= slot[MW-2:0];
        near_end <= end_in_batch;
        cool     <= rst_n && cmd_hs;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            cmd_valid <= 1'b0;
            cmd_data  <= 160'd0;
            cmd_n     <= {NW{1'b0}};
            cmd_st    <= 1'b0;
            cmd_wrap  <= 1'b0;
            st_sqc    <= 32'd0;
            st_state  <= 32'd0;
        end else begin
            if (cmd_hs)
                cmd_valid <= 1'b0;
            if (issue_st || issue_cq) begin
                cmd_valid <= 1'b1;
                cmd_n     <= issue_st ? {NW{1'b0}} : n_cq;
                cmd_st    <= issue_st;
                cmd_wrap  <= issue_cq && near_end && n_cq == n_b;
                cmd_data  <= 160'd0;
                cmd_data[AXDZ_MV_CMD_OP_LSB +: 2]     <= AXDZ_MV_OP_MOVE;
                cmd_data[AXDZ_MV_CMD_PORT_LSB +: 2]   <= AXDZ_MV_PORT_CONTROL;
                cmd_data[AXDZ_MV_CMD_CLASS_LSB]       <= AXDZ_MV_CLASS_QUEUE;
                cmd_data[AXDZ_MV_CMD_QUEUE_LSB +: 4]  <= QUEUE[3:0];
                cmd_data[AXDZ_MV_CMD_GEN_LSB +: 4]    <= gen;
                cmd_data[AXDZ_MV_CMD_TAG_LSB +: 24]   <= issue_st ? {22'd0, KIND_ST} : {6'd0, slot32[15:0], KIND_CQ};
                cmd_data[AXDZ_MV_CMD_CACHE_LSB +: 4]  <= cfg_q_cache;
                cmd_data[AXDZ_MV_CMD_PROT_LSB +: 3]   <= cfg_q_prot;
                cmd_data[AXDZ_MV_CMD_QOS_LSB +: 4]    <= cfg_qos;
                cmd_data[AXDZ_MV_CMD_LEN_LSB +: 32]   <= issue_st ? AXDZ_STATUS_RECORD_SIZE : {{(27 - NW){1'b0}}, n_cq, 5'd0};
                cmd_data[AXDZ_MV_CMD_ADDR_LSB +: 64]  <= q_addr64;
            end
            if (issue_st) begin
                st_sqc   <= sq_consumer;
                st_state <= q_status;
            end
        end
    end

    // the address of slot iss: the ring base before the first write
    always @(posedge clk) begin
        if (s_dis || s_cfg)
            cq_word <= cfg_cq_base[Q_ADDR_BITS-1:5];
        else if (cmd_hs && !cmd_st)
            cq_word <= cmd_wrap ? cfg_cq_base[Q_ADDR_BITS-1:5] : cq_word + {{(Q_ADDR_BITS-5-NW){1'b0}}, cmd_n};
    end

    // ------------------------------------------------------------------
    // Source bytes, in command order
    // ------------------------------------------------------------------
    // One record per accepted command for the source side and one for the
    // result side: {status write, entries}.
    wire        sq_valid, sq_full, rq_valid, rq_full;
    wire [NW:0] sq_dout;
    wire [0:0]  rq_dout;
    wire        sq_st   = sq_dout[NW];
    wire [NW-1:0] sq_n  = sq_dout[NW-1:0];
    reg  [BW-1:0] s_b;                  // beat inside the entry or the record
    reg  [NW-1:0] s_e;                  // entry inside the command
    wire        s_valid = sq_valid && (sq_st || f_valid);
    wire        s_ready;
    wire        s_hs    = s_valid && s_ready;
    wire        e_last  = SHARED_SOURCE != 0 ? (sq_st ? shared_last : (&shared_word[2:0]))
                                             : (sq_st ? s_b == KS[BW-1:0] - 1'b1 : s_b == K[BW-1:0] - 1'b1);
    wire        c_last  = SHARED_SOURCE != 0 ? shared_last : e_last && (sq_st || s_e == sq_n - 1'b1);
    wire        sq_pop  = s_hs && c_last;
    // after the end of publication, unissued entries are dropped once no
    // command could still need them (a command's source record shows one
    // clock after its handshake, so outst is the test, not sq_valid)
    wire        f_drop  = f_valid && !cmd_valid && outst == {OUT_W{1'b0}} && (ended || s_dis);
    assign f_pop        = (s_hs && !sq_st && e_last) || f_drop;

    // The group end a CQ write completes, if any, recorded when its last
    // byte goes to the mover and used at its result. The record is read
    // asynchronously: a result may come the clock after the last byte.
    wire        ent_end = s_hs && !sq_st && e_last;
    wire        e_grp   = f_dout[CW-1];
    wire        bq_push = sq_pop && !sq_st;
    wire        bq_pop  = res_valid && !r_st;
    wire [32:0] bq_out;

    generate
        if (SERIAL_QUEUE != 0) begin : g_serial
            // Hold the source fields and last completed group for the
            // accepted command. Its result may coincide with acceptance of
            // the next command, which has not sent any data yet.
            reg [NW:0] active_cmd;
            reg        source_pending, group_seen;
            reg [31:0] group_end;
            assign sq_dout = active_cmd;
            assign sq_valid = source_pending;
            assign rq_dout = active_cmd[NW];
            assign rq_valid = outst[0];
            assign {sq_full, rq_full} = 2'd0;
            assign bq_out = {group_seen, group_end};

            always @(posedge clk) begin
                if (!rst_n || q_reset) begin
                    source_pending <= 1'b0;
                    group_seen <= 1'b0;
                end else begin
                    if (cmd_hs || sq_pop)
                        source_pending <= cmd_hs;
                    if (cmd_hs)
                        group_seen <= 1'b0;
                    else if (ent_end && e_grp)
                        group_seen <= 1'b1;
                end
                if (cmd_hs)
                    active_cmd <= {cmd_st, cmd_n};
                if (ent_end && e_grp)
                    group_end <= str + 32'd1;
            end
        end else begin : g_multi
            axidmaz_fifo #(.WIDTH(NW + 1), .DEPTH_LOG2(OUT_LOG2), .LUTRAM(1)) u_srcq (
                .clk(clk), .rst_n(rst_n), .push(cmd_hs), .din({cmd_st, cmd_n}), .full(sq_full),
                .pop(sq_pop), .dout(sq_dout), .dout_valid(sq_valid)
            );
            axidmaz_fifo #(.WIDTH(1), .DEPTH_LOG2(OUT_LOG2), .LUTRAM(1)) u_resq (
                .clk(clk), .rst_n(rst_n), .push(cmd_hs), .din(cmd_st), .full(rq_full),
                .pop(res_valid), .dout(rq_dout), .dout_valid(rq_valid)
            );

            reg         g_has;         // a group ended in the CQ write being sent
            reg  [31:0] g_end;         // the sequence after it
            reg  [32:0] bq_mem [0:(1<<OUT_LOG2)-1];
            reg  [OUT_LOG2-1:0] bq_w, bq_r;
            assign bq_out = bq_mem[bq_r];

            always @(posedge clk) begin
                if (bq_push)
                    bq_mem[bq_w] <= {g_has || e_grp, e_grp ? str + 32'd1 : g_end};
                if (!rst_n || q_reset) begin
                    g_has <= 1'b0;
                    g_end <= 32'd0;
                    bq_w  <= {OUT_LOG2{1'b0}};
                    bq_r  <= {OUT_LOG2{1'b0}};
                end else begin
                    if (bq_push)
                        g_has <= 1'b0;
                    else if (ent_end && e_grp) begin
                        g_has <= 1'b1;
                        g_end <= str + 32'd1;
                    end
                    if (bq_push)
                        bq_w <= bq_w + 1'b1;
                    if (bq_pop)
                        bq_r <= bq_r + 1'b1;
                end
            end
        end
    endgenerate

    wire [255:0] ent;
    assign ent[AXDZ_PKT_CQ_COOKIE_OFF*8 +: 32]       = f_dout[31:0];
    assign ent[AXDZ_PKT_CQ_SQ_SEQ_OFF*8 +: 32]       = str;
    assign ent[AXDZ_PKT_CQ_ACTUAL_BYTES_OFF*8 +: 32] = f_dout[63:32];
    assign ent[AXDZ_PKT_CQ_PACKET_BYTES_OFF*8 +: 32] = f_dout[95:64];
    assign ent[AXDZ_PKT_CQ_METADATA_OFF*8 +: 32]     = f_dout[127:96];
    assign ent[AXDZ_PKT_CQ_EPOCH_OFF*8 +: 32]        = cfg_epoch;
    assign ent[AXDZ_PKT_CQ_STATUS_OFF*8 +: 32]       = {16'd0, f_dout[143:128]};
    assign ent[AXDZ_PKT_CQ_CQ_SEQ_OFF*8 +: 32]       = str;

    wire [PART-1:0] part = SHARED_SOURCE != 0 ? {PART{1'b0}}
                         : (sq_st ? st_rec[s_b*PART +: PART] : ent[s_b*PART +: PART]);
    assign shared_record = {st_rec[127:0], ent};

    generate
        if (DW == 512) begin : g_pack
            reg [255:0] lower;
            reg         lower_valid;
            // Keep the first piece of a pair until the second arrives.
            // A lone final piece goes to the mover with only 32 valid bytes.
            assign src_valid = s_valid && (lower_valid || c_last);
            assign s_ready   = src_ready || (!lower_valid && !c_last);
            assign src_data  = lower_valid ? {part, lower} : {256'd0, part};
            assign src_beat  = {32'd0, c_last, lower_valid ? 7'd64 : 7'd32};

            always @(posedge clk) begin
                if (!rst_n || q_reset)
                    lower_valid <= 1'b0;
                else if (s_hs)
                    lower_valid <= !lower_valid && !c_last;
                if (s_hs && !lower_valid && !c_last)
                    lower <= part;
            end
        end else begin : g_direct
            assign src_valid = s_valid;
            assign s_ready   = src_ready;
            assign src_data  = part;
            assign src_beat  = {32'd0, c_last, DWB[6:0]};
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n || q_reset) begin
            s_b <= {BW{1'b0}};
            s_e <= {NW{1'b0}};
        end else if (s_hs) begin
            s_b <= e_last ? {BW{1'b0}} : s_b + 1'b1;
            s_e <= c_last ? {NW{1'b0}} : s_e + {{(NW-1){1'b0}}, e_last};
        end
    end

    // ------------------------------------------------------------------
    // Results, faults, sequences
    // ------------------------------------------------------------------
    wire       r_st     = rq_dout[0];

    // busy's owed-completion test, (faulted ? endq : cq_accepted) ==
    // cq_producer, kept in a register (for Fmax: it feeds the queue's
    // quiescence and so the doorbell resets), exact: the comparison of the
    // registers' next values, an accept (late) choosing the comparison
    wire        flt_n   = flt_valid && !faulted;                  // endq <= flt_end
    wire        fo_n    = faulted || flt_n;
    wire [31:0] acc1    = cq_accepted + 32'd1;
    // Sequence values crossing the ABI remain 32 bits. Internally the
    // publisher can be at most one ring behind the software consumer,
    // and the consumer can be at most one ring behind accepted records.
    // Fault boundaries also allow for the scheduler and fetch buffers.
    wire [SEQ_CHECK_BITS-1:0] base_n = fo_n ? (flt_n ? flt_end[SEQ_CHECK_BITS-1:0] : endq[SEQ_CHECK_BITS-1:0])
                                          : cq_accepted[SEQ_CHECK_BITS-1:0];
    wire [SEQ_CHECK_BITS-1:0] prod_n = (res_valid && r_ok && r_st) ? st_last[SEQ_CHECK_BITS-1:0]
                                                               : cq_producer[SEQ_CHECK_BITS-1:0];
    wire        eq_b    = base_n == prod_n;
    wire        eq_a    = acc1[SEQ_CHECK_BITS-1:0] == prod_n;
    reg         owed_eq;

    always @(posedge clk) begin
        if (!rst_n || q_reset) begin
            cq_accepted <= 32'd0;
            iss         <= 32'd0;
            str         <= 32'd0;
            cqd         <= 32'd0;
            st_last     <= 32'd0;
            st_out      <= 1'b0;
            cq_producer <= 32'd0;
            faulted     <= 1'b0;
            endq        <= 32'd0;
            ended       <= 1'b0;
            outst       <= {OUT_W{1'b0}};
            fault       <= 1'b0;
            fault_class <= 8'd0;
            owed_eq     <= 1'b1;
        end else begin
            owed_eq <= (acc && !fo_n) ? eq_a : eq_b;
            if (acc)
                cq_accepted <= acc1;
            if (cmd_hs && !cmd_st)
                iss <= iss + {{(32-NW){1'b0}}, cmd_n};
            if (issue_st)
                st_last <= cqd;
            if (s_hs && !sq_st && e_last)
                str <= str + 32'd1;
            if (SERIAL_QUEUE == 0 || cmd_hs || res_valid)
                outst <= SERIAL_QUEUE != 0 ? {{(OUT_W-1){1'b0}}, cmd_hs}
                       : outst + {{(OUT_W-1){1'b0}}, cmd_hs} - {{(OUT_W-1){1'b0}}, res_valid};
            if (cmd_hs && cmd_st)
                st_out <= 1'b1;
            if (flt_valid && !faulted) begin
                faulted <= 1'b1;
                endq    <= flt_end;
            end
            if (cancel)
                ended <= 1'b1;
            fault <= res_valid && !r_ok;
            fault_class <= r_window ? AXDZ_ERRCLASS_BOUNDS
                         : r_st ? AXDZ_ERRCLASS_AXI_WR_STATUS : AXDZ_ERRCLASS_AXI_WR_CQ;
            if (res_valid) begin
                if (!r_ok)
                    ended <= 1'b1;
                if (r_st)
                    st_out <= 1'b0;
                if (r_ok && !ended && !r_st && bq_out[32])
                    cqd <= bq_out[31:0];
                // a status write issued before the end still lands: the
                // register follows the record
                if (r_ok && r_st)
                    cq_producer <= st_last;
            end
        end
    end

    assign busy = cmd_valid || outst != {OUT_W{1'b0}} || fault || f_valid || acc_last
               || (!ended && !owed_eq);

    wire unused_ok = &{1'b0, cfg_cq_base[4:0], cfg_status_addr[5:0], slot32[31:16], sq_full, rq_full, rq_valid, res_data[111:3], used_w[31:MW], unis_w[31:MW],
                       f_dout[CW-1], bq_push, bq_pop, endq, flt_end, shared_word[3]};

`ifndef SYNTHESIS
    reg g_open;                         // the last accepted completion left its group open
    reg [OUT_LOG2:0] bq_n;              // group-end records held
    always @(posedge clk)
        if (!rst_n || q_reset) begin
            g_open <= 1'b0;
            bq_n   <= {(OUT_LOG2+1){1'b0}};
        end else begin
            if (acc)
                g_open <= !cpl_last;
            bq_n <= bq_n + {{OUT_LOG2{1'b0}}, bq_push} - {{OUT_LOG2{1'b0}}, bq_pop};
        end

    always @(posedge clk) begin
        if (rst_n && q_reset && (outst != {OUT_W{1'b0}} || cmd_valid))
            $error("cq_pub: queue reset with a write outstanding");
        if (rst_n && SERIAL_QUEUE != 0 && cmd_hs && outst[0] && !res_valid)
            $error("cq_pub: a serial mover accepted a second command");
        if (rst_n && res_valid && !rq_valid)
            $error("cq_pub: a result without a command");
        if (rst_n && res_valid && rq_valid && res_data[AXDZ_MV_RESULT_TAG_LSB +: 2] != (r_st ? KIND_ST : KIND_CQ))
            $error("cq_pub: a result out of command order");
        if (rst_n && !q_reset && flt_valid && !faulted && flt_end - cq_producer < cq_accepted + {31'd0, acc} - cq_producer)
            $error("cq_pub: a completion accepted past the fault boundary");
        if (rst_n && !q_reset && flt_valid && !faulted && flt_end == cq_accepted + {31'd0, acc} && (acc ? !cpl_last : g_open))
            $error("cq_pub: the fault boundary inside a group");
        if (rst_n && !q_reset && faulted && acc && cq_accepted + 32'd1 == endq && !cpl_last)
            $error("cq_pub: the fault boundary inside a group");
        if (rst_n && bq_pop && bq_n == {(OUT_LOG2+1){1'b0}})
            $error("cq_pub: a CQ result before its last byte was sent");
        if (rst_n && s_hs && !sq_st && !f_valid)
            $error("cq_pub: CQ bytes sent with no completion buffered");
        if (rst_n && cmd_hs && !cmd_st && iss + {{(32-NW){1'b0}}, cmd_n} - cq_producer > cq_accepted - cq_producer)
            $error("cq_pub: a CQ write of entries never accepted");
        if (rst_n && owed_eq != ((faulted ? endq : cq_accepted) == cq_producer))
            $error("cq_pub: registered owed-completion test out of step");
        if (rst_n && faulted && at_fault_end != (cq_accepted == endq))
            $error("cq_pub: fault boundary outside the sequence comparison window");
        if (rst_n && new_groups != (cqd != st_last))
            $error("cq_pub: unpublished group outside the sequence comparison window");
    end
`endif

endmodule
