// axidmaZero - PKT_TX queue block
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One PKT_TX queue (docs/architecture.md sections 4 and 9): its register
// block and state machine, SQ fetch, TX scheduler, TX packet buffer,
// stream output port and CQ publisher. The movers and their command
// arbiters are the core's, shared by every queue:
//
//   regs -> queue_csr --state/cfg--> every block below
//   rd mover CONTROL beats -> sq_fetch -> tx_sched -> rsv -> tx_buf -> pkt_out -> m_axis
//   rd mover STREAM beats  ------------------------------^
//                             tx_sched -> cq_pub -> wr mover CONTROL source
//
// Requesters: fq_* (sq_fetch, read mover), pq_* (tx_sched payload, read
// mover), cq_* (cq_pub, write mover). Each requester sees only its own
// results (axidmaz_cmd_arb routes them). The core routes the read
// mover's beats by PORT/QUEUE to ctl_* or snk_*, and muxes cq_pub's
// CONTROL source (src_*) to the write mover by src_port/src_queue.
//
//   - Faults: tx_sched decides the first one (sq_fetch's, cq_pub's via
//     x_fault, a halting payload result, or the queue's own FAULT) and
//     reports it to queue_csr once. An illegal doorbell moves queue_csr
//     to FAULT by itself; it reaches tx_sched as x_fault on the same
//     clock (bell_fault), so both take the same first fault when another
//     one comes on that clock.
//   - tx_buf's flush is held while the queue is in FAULT, and on the
//     clock tx_sched reports its fault, before queue_csr shows FAULT:
//     no packet starts on the stream once the fault is decided.
//   - GEN (movers.md section 7) counts accepted queue resets (q_reset).
//   - A command offered to an arbiter counts as issued: the frontends
//     withdraw no offered command but tx_sched's first command of a
//     packet; cancellation and FAULT act on commands not yet offered.
//   - Global reset (movers.md section 9): g_cancel is held from step 1 to
//     the end of step 3. It discards the stream output (tx_buf, pkt_out),
//     cancels unissued work in tx_sched and ends cq_pub's publication;
//     tx_sched pulses sq_fetch's cancel. g_done (one clock, after step
//     3) resets the datapath (tx_buf, pkt_out) and puts the queue in
//     DISABLED, whose q_reset restarts the frontends. g_quiet: under
//     g_cancel, no command offered or left to offer, no payload result
//     owed and sq_fetch's buffer flushed (q_reset needs it empty); with
//     the movers and arbiters idle it ends step 3.
//   - MEM_QUIESCENT: none of sq_fetch, tx_sched and cq_pub busy (each
//     counts its own commands until their results, which come through
//     the arbiter). STREAM_QUIESCENT: no packet partly sent and none
//     offered on m_axis. BUF_EMPTY: tx_buf idle.
//   - Fault record: rec_* reports every fault of this queue for the
//     core's FAULT_INFO (abi.md section 12), first or later, one clock
//     after its source: failed fetches and CQ/status writes from their
//     results (with RESP), halting payload read results (with their
//     sequence), rejected entries (sq_fetch), illegal doorbells
//     (queue_csr), the watchdog. rec_n counts those on one clock: a
//     record keeps the first by that order, the others set OVERFLOW.
//     rec_addr is FAULT_ADDR (abi.md section 12): a failed command's
//     first failing byte (the arbiters' *_res_addr), a rejected entry's
//     SQ slot, 0 for an illegal doorbell or the watchdog.
//   - Watchdog (axidmaz_watchdog, WATCHDOG_US): work is an SQ entry
//     posted or presented, a command or result owed, a packet in the
//     buffer or on m_axis; progress is a completion handed to cq_pub, a
//     TLAST sent, or a result of one of this queue's commands. It faults
//     the queue like a failed CQ write (x_fault). It is held clear under
//     g_cancel: a global reset never ends in a watchdog fault.
//   - Counters (axidmaz_counters, CAPS0.COUNTERS, queue offsets
//     0x100..0x14F, CNT_SNAPSHOT): PACKETS, BAD_FRAME and TRUNCATED count
//     completions handed to cq_pub (EOF, BAD_FRAME, TRUNCATED set), BYTES
//     their ACTUAL_BYTES, SQ_FETCHES the
//     entries sq_fetch validates (as SQ_CONSUMER advances), FAULTS the fault record events, NOTIFY
//     the queue's notifications; DROP_NORES, EVENTS and NORES_CYCLES stay
//     0 on TX. They clear on q_reset (queue RESET and global reset); a
//     counter read on that clock returns 0.

`timescale 1ns/1ps

module axidmaz_txq #(
    parameter integer   QUEUE         = 0,
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   P_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,
    parameter integer   ST_BYTES_LOG2 = 0,
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   MAX_GATHER    = 1,
    parameter integer   RING_LOG2_MAX = 4,
    parameter [31:0]    CAPS0         = 32'h0,
    // sq_fetch
    parameter integer   ENT_LOG2      = 4,
    parameter integer   FETCH_LOG2    = 3,
    // tx_buf
    parameter integer   BUF_LOG2      = 8,
    parameter integer   BPKT_LOG2     = 3,
    parameter integer   SAF           = 0,
    // tx_sched
    parameter integer   SEG_LOG2      = 4,
    parameter integer   PKT_LOG2      = 4,
    // cq_pub
    parameter integer   CPL_LOG2      = 4,
    parameter integer   BATCH_LOG2    = 3,
    parameter integer   OUT_LOG2      = 2,
    parameter integer   COUNTER_BITS  = 0,     // 0, or 32..64 (CAPS0.COUNTERS)
    parameter integer   SERIAL_QUEUE  = 0,     // descriptor write mover accepts one command at a time
    parameter integer   SHARED_CSR   = 0,     // the core supplies address readback and doorbell validation
    parameter integer   SHARED_CHECK  = 0,     // common SQ assembler and validator
    parameter integer   SHARED_CQ     = 0,     // common 32-bit CQ serializer
    parameter integer   SHARED_STORE  = 0,     // common SQ entry store
    // derived, do not override
    parameter integer   DW            = 8 << MM_BYTES_LOG2,
    parameter integer   STB           = 1 << ST_BYTES_LOG2
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // register port (offset inside the queue block)
    input  wire                  wr_en,
    input  wire [9:0]            wr_addr,
    input  wire [31:0]           wr_data,
    input  wire [3:0]            wr_strb,
    input  wire [9:0]            rd_addr,
    output wire [31:0]           rd_data,
    input  wire                  shared_bell_legal,
    output wire [70+2*RING_LOG2_MAX:0] doorbell_cursors,
    output wire [32:0]           validated_cursor,  // {entry accepted, its SQ sequence}
    output wire                  irq,
    output wire [2:0]            state,

    // global reset
    input  wire                  g_cancel,
    input  wire                  g_done,
    output wire                  g_quiet,     // under g_cancel: nothing more to offer, no result owed

    // read mover requester: SQ fetch
    output wire                  fq_cmd_valid,
    input  wire                  fq_cmd_ready,
    output wire [159:0]          fq_cmd_data,
    input  wire                  fq_res_valid,
    input  wire [111:0]          fq_res_data,
    input  wire [63:0]           fq_res_addr,   // each result's first failing byte (cmd_arb)
    // read mover requester: payload
    output wire                  pq_cmd_valid,
    input  wire                  pq_cmd_ready,
    output wire [159:0]          pq_cmd_data,
    input  wire                  pq_res_valid,
    input  wire [111:0]          pq_res_data,
    input  wire [63:0]           pq_res_addr,
    // read mover beats of this queue: CONTROL, STREAM
    input  wire                  ctl_valid,
    output wire                  ctl_ready,
    input  wire [DW-1:0]         ctl_data,
    input  wire [39:0]           ctl_beat,
    input  wire                  sq_arrive, sq_error,
    output wire                  sq_check_request,
    input  wire                  sq_checked_valid, sq_checked_end,
    input  wire [255:0]          sq_checked_entry,
    input  wire [7:0]            sq_checked_class,
    output wire                  sq_store_push, sq_store_pop,
    input  wire                  sq_store_full, sq_store_valid,
    input  wire [138:0]          sq_store_head,
    input  wire [3:0]            cq_word,
    input  wire                  cq_last,
    output wire [383:0]          cq_record,
    output wire [31:0]           sq_check_max_packet,
    output wire [4:0]            sq_check_sq_log2, sq_check_cq_log2,
    input  wire                  snk_valid,
    output wire                  snk_ready,
    input  wire [DW-1:0]         snk_data,
    input  wire [39:0]           snk_beat,

    // write mover requester: CQ publication, and its CONTROL source
    output wire                  cq_cmd_valid,
    input  wire                  cq_cmd_ready,
    output wire [159:0]          cq_cmd_data,
    input  wire                  cq_res_valid,
    input  wire [111:0]          cq_res_data,
    input  wire [63:0]           cq_res_addr,
    output wire                  src_valid,
    input  wire                  src_ready,
    output wire [DW-1:0]         src_data,
    output wire [39:0]           src_beat,

    // AXI4-Stream output
    output wire                  m_axis_tvalid,
    input  wire                  m_axis_tready,
    output wire [8*STB-1:0]      m_axis_tdata,
    output wire [STB-1:0]        m_axis_tkeep,
    output wire                  m_axis_tlast,
    output wire                  m_axis_tuser,

    // fault record
    output reg                   rec_valid,
    output reg  [2:0]            rec_n,
    output reg  [7:0]            rec_class,
    output reg  [1:0]            rec_resp,
    output reg                   rec_has_seq,
    output reg  [31:0]           rec_seq,
    output reg  [63:0]           rec_addr,

    // watchdog
    input  wire                  tick_us,       // one clock per microsecond
    input  wire [31:0]           watchdog_us,   // WATCHDOG_US

    output wire                  notify,
    output wire                  q_reset,

    output wire                  busy
);

    `include "axidmazero_abi.vh"
    `include "axidmazero_mover.vh"

    localparam [2:0] S_FAULT = AXDZ_QSTATE_FAULT[2:0];
    localparam [2:0] S_RUN   = AXDZ_QSTATE_RUNNING[2:0];
    localparam [2:0] S_STOP  = AXDZ_QSTATE_STOPPING[2:0];

    // ------------------------------------------------------------------
    // queue registers and state
    // ------------------------------------------------------------------
    wire [63:0] cfg_sq_base, cfg_cq_base, cfg_status_addr;
    wire [4:0]  cfg_sq_log2, cfg_cq_log2;
    wire [31:0] cfg_epoch, cfg_max_packet;
    wire        cfg_nonhalt, cfg_drain;
    wire [1:0]  cfg_rx_policy;
    wire [2:0]  cfg_rx_offset, cfg_q_prot, cfg_p_prot;
    wire [3:0]  cfg_q_cache, cfg_p_cache, cfg_qos;
    wire [31:0] sq_producer, cq_consumer, sq_consumer, cq_producer, cq_issued, q_status;
    wire        seq_fault, bell_fault;
    wire        s_fault;
    wire [7:0]  s_fclass;
    wire        f_busy, s_busy, c_busy, b_idle;
    wire [31:0] csr_rd;
    wire        f_fetched;
    reg  [3:0]  gen;
    reg         in_pkt;                 // a packet partly sent on m_axis

    always @(posedge clk) begin
        if (!rst_n) begin
            gen    <= 4'd0;
            in_pkt <= 1'b0;
        end else begin
            if (q_reset)
                gen <= gen + 4'd1;
            if (g_done)
                in_pkt <= 1'b0;
            else if (m_axis_tvalid && m_axis_tready)
                in_pkt <= !m_axis_tlast;
        end
    end

    axidmaz_queue_csr #(
        .QTYPE({28'd0, AXDZ_QTYPE_PKT_TX}), .RING_LOG2_MAX(RING_LOG2_MAX), .Q_ADDR_BITS(Q_ADDR_BITS),
        .ST_BYTES_LOG2(ST_BYTES_LOG2), .MM_BYTES_LOG2(MM_BYTES_LOG2), .CAPS0(CAPS0),
        .COMPACT_ADDR(SERIAL_QUEUE), .SHARED_ADDR_READ(SHARED_CSR), .SHARED_DOORBELL(SHARED_CSR),
        .SHARED_REGION_CHECK(SHARED_CSR)
    ) u_csr (
        .clk(clk), .rst_n(rst_n),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data), .wr_strb(wr_strb),
        .rd_addr(rd_addr), .rd_data(csr_rd), .shared_bell_legal(shared_bell_legal),
        .state(state), .cfg_sq_base(cfg_sq_base), .cfg_cq_base(cfg_cq_base),
        .cfg_status_addr(cfg_status_addr), .cfg_sq_log2(cfg_sq_log2), .cfg_cq_log2(cfg_cq_log2),
        .cfg_epoch(cfg_epoch), .cfg_max_packet(cfg_max_packet), .cfg_nonhalt(cfg_nonhalt),
        .cfg_rx_policy(cfg_rx_policy), .cfg_drain(cfg_drain), .cfg_rx_offset(cfg_rx_offset),
        .cfg_q_cache(cfg_q_cache), .cfg_q_prot(cfg_q_prot), .cfg_p_cache(cfg_p_cache),
        .cfg_p_prot(cfg_p_prot), .cfg_qos(cfg_qos),
        .sq_producer(sq_producer), .cq_consumer(cq_consumer), .q_reset(q_reset),
        .sq_consumer(sq_consumer), .cq_producer(cq_producer), .cq_issued(cq_issued),
        .mem_quiescent(!(f_busy || s_busy || c_busy)), .stream_quiescent(!in_pkt && !m_axis_tvalid),
        .buf_empty(b_idle), .resync(1'b0),
        .fault(s_fault), .fault_class(s_fclass),
        .event_in(1'b0), .force_disable(g_done),
        .seq_fault(seq_fault), .bell_fault(bell_fault), .notify(notify), .q_status(q_status), .irq(irq)
    );

    // ------------------------------------------------------------------
    // SQ fetch
    // ------------------------------------------------------------------
    wire                   ent_valid, ent_ready, ent_sop, ent_eop, ent_notify;
    wire                   unused_store_pending;
    wire [P_ADDR_BITS-1:0] ent_addr;
    wire [31:0]            ent_len, ent_cookie, ent_meta;
    wire [7:0]             ent_class;
    wire                   unit_valid, unit_ready, tail_open;
    wire [7:0]             unit_segs;
    wire                   f_fault, f_has_seq, f_cancel;
    wire [7:0]             f_class;
    wire [31:0]            f_seq;
    localparam integer RECORD_LOG2 = SHARED_STORE == 0 ? SEG_LOG2 :
                                      ((SEG_LOG2 > ENT_LOG2 ? SEG_LOG2 : ENT_LOG2) + 1);
    assign sq_check_max_packet = cfg_max_packet;
    assign sq_check_sq_log2 = cfg_sq_log2;
    assign sq_check_cq_log2 = cfg_cq_log2;

    axidmaz_sq_fetch #(
        .QTYPE({28'd0, AXDZ_QTYPE_PKT_TX}), .QUEUE(QUEUE), .Q_ADDR_BITS(Q_ADDR_BITS), .P_ADDR_BITS(P_ADDR_BITS),
        .MM_BYTES_LOG2(MM_BYTES_LOG2), .MAX_LEN(MAX_LEN), .MAX_GATHER(MAX_GATHER),
        .RING_LOG2_MAX(RING_LOG2_MAX), .DRE(CAPS0[AXDZ_CAP_DRE_BIT] ? 1 : 0),
        .ENT_LOG2(ENT_LOG2), .FETCH_LOG2(FETCH_LOG2),
        .META(CAPS0[AXDZ_CAP_TX_METADATA_BIT] ? 1 : 0), .SHARED_CHECK(SHARED_CHECK), .SHARED_STORE(SHARED_STORE),
        .DIRECT_RECORD(SHARED_STORE)
    ) u_fetch (
        .clk(clk), .rst_n(rst_n),
        .state(state), .q_reset(q_reset), .cancel(f_cancel), .g_cancel(g_cancel), .gen(gen),
        .cfg_sq_base(cfg_sq_base), .cfg_sq_log2(cfg_sq_log2), .cfg_cq_log2(cfg_cq_log2),
        .cfg_max_packet(cfg_max_packet), .cfg_rx_policy(cfg_rx_policy), .cfg_rx_offset(cfg_rx_offset),
        .cfg_q_cache(cfg_q_cache), .cfg_q_prot(cfg_q_prot), .cfg_qos(cfg_qos),
        .sq_producer(sq_producer), .sq_consumer(sq_consumer),
        .cmd_valid(fq_cmd_valid), .cmd_ready(fq_cmd_ready), .cmd_data(fq_cmd_data),
        .beat_valid(ctl_valid), .beat_ready(ctl_ready), .beat_data(ctl_data), .beat_side(ctl_beat),
        .shared_arrive(sq_arrive), .shared_error(sq_error), .shared_request(sq_check_request),
        .shared_valid(sq_checked_valid), .shared_entry(sq_checked_entry),
        .shared_class(sq_checked_class), .shared_end(sq_checked_end),
        .store_push(sq_store_push), .store_pop(sq_store_pop), .store_full(sq_store_full),
        .store_pending(unused_store_pending),
        .store_valid(sq_store_valid), .store_head(sq_store_head),
        .res_valid(fq_res_valid), .res_data(fq_res_data),
        .fault(f_fault), .fault_class(f_class), .fault_has_seq(f_has_seq), .fault_seq(f_seq),
        .ent_valid(ent_valid), .ent_ready(ent_ready), .ent_addr(ent_addr), .ent_len(ent_len),
        .ent_cookie(ent_cookie), .ent_meta(ent_meta), .ent_sop(ent_sop), .ent_eop(ent_eop),
        .ent_notify(ent_notify), .ent_class(ent_class),
        .unit_valid(unit_valid), .unit_ready(unit_ready), .unit_segs(unit_segs),
        .fetched(f_fetched), .busy(f_busy), .tail_open(tail_open)
    );

    // ------------------------------------------------------------------
    // TX scheduler
    // ------------------------------------------------------------------
    wire                rsv_valid, rsv_ready, rsv_undo, done, done_drop;
    wire [BUF_LOG2:0]   rsv_beats;
    wire [31:0]         rsv_meta;
    wire                cpl_valid, cpl_ready, cpl_last, flt_valid;
    wire [31:0]         cpl_cookie, cpl_actual, cpl_packet, cpl_meta, flt_end, cq_accepted;
    wire [15:0]         cpl_status;
    wire                x_fault;
    wire [7:0]          x_class;
    wire [31:0]         p_seq;

    axidmaz_tx_sched #(
        .QUEUE(QUEUE), .P_ADDR_BITS(P_ADDR_BITS), .DW_LOG2(MM_BYTES_LOG2), .BUF_LOG2(BUF_LOG2),
        .MAX_GATHER(MAX_GATHER), .SEG_LOG2(SEG_LOG2), .PKT_LOG2(PKT_LOG2), .MAX_LEN(MAX_LEN),
        .RING_LOG2_MAX(RING_LOG2_MAX), .RECORD_LOG2(RECORD_LOG2),
        .RECORD_META(CAPS0[AXDZ_CAP_TX_METADATA_BIT] ? 1 : 0)
    ) u_sched (
        .clk(clk), .rst_n(rst_n),
        .state(state), .q_reset(q_reset), .cancel(g_cancel), .gen(gen),
        .cfg_nonhalt(cfg_nonhalt), .cfg_p_cache(cfg_p_cache), .cfg_p_prot(cfg_p_prot),
        .cfg_qos(cfg_qos), .cfg_cq_log2(cfg_cq_log2), .cq_consumer(cq_consumer),
        .ent_valid(ent_valid), .ent_ready(ent_ready), .ent_addr(ent_addr), .ent_len(ent_len),
        .ent_cookie(ent_cookie), .ent_meta(ent_meta), .ent_sop(ent_sop), .ent_eop(ent_eop),
        .ent_notify(ent_notify), .ent_class(ent_class),
        .unit_valid(unit_valid), .unit_ready(unit_ready), .unit_segs(unit_segs),
        .tail_open(tail_open), .sq_consumer(sq_consumer),
        .record_valid(f_fetched), .record_entry(sq_checked_entry), .record_class(sq_checked_class),
        .f_fault(f_fault), .f_fault_class(f_class), .f_fault_has_seq(f_has_seq), .f_fault_seq(f_seq),
        .f_cancel(f_cancel),
        .x_fault(x_fault), .x_fault_class(x_class),
        .rsv_valid(rsv_valid), .rsv_ready(rsv_ready), .rsv_beats(rsv_beats), .rsv_meta(rsv_meta),
        .rsv_undo(rsv_undo), .done(done), .done_drop(done_drop),
        .cmd_valid(pq_cmd_valid), .cmd_ready(pq_cmd_ready), .cmd_data(pq_cmd_data),
        .res_valid(pq_res_valid), .res_data(pq_res_data),
        .cpl_valid(cpl_valid), .cpl_ready(cpl_ready), .cpl_cookie(cpl_cookie), .cpl_actual(cpl_actual),
        .cpl_packet(cpl_packet), .cpl_meta(cpl_meta), .cpl_status(cpl_status), .cpl_last(cpl_last),
        .cq_accepted(cq_accepted), .flt_valid(flt_valid), .flt_end(flt_end),
        .fault(s_fault), .fault_class(s_fclass),
        .res_seq(p_seq),
        .busy(s_busy)
    );

    // ------------------------------------------------------------------
    // TX packet buffer and stream output
    // ------------------------------------------------------------------
    wire          o_valid, o_ready;
    wire [DW-1:0] o_data;
    wire [39:0]   o_beat;
    wire [31:0]   o_meta;
    wire          out_last = m_axis_tvalid && m_axis_tready && m_axis_tlast;

    axidmaz_tx_buf #(
        .DW_LOG2(MM_BYTES_LOG2), .BUF_LOG2(BUF_LOG2), .PKT_LOG2(BPKT_LOG2), .SAF(SAF)
    ) u_buf (
        .clk(clk), .rst_n(rst_n && !g_done),
        .rsv_valid(rsv_valid), .rsv_ready(rsv_ready), .rsv_beats(rsv_beats), .rsv_meta(rsv_meta),
        .rsv_undo(rsv_undo),
        .snk_valid(snk_valid), .snk_ready(snk_ready), .snk_data(snk_data), .snk_beat(snk_beat),
        .src_valid(o_valid), .src_ready(o_ready), .src_data(o_data), .src_beat(o_beat), .src_meta(o_meta),
        .out_last(out_last), .done(done), .done_drop(done_drop),
        .flush(state == S_FAULT || s_fault), .discard(g_cancel), .idle(b_idle)
    );

    axidmaz_pkt_out #(
        .ST_LOG2(ST_BYTES_LOG2), .DW_LOG2(MM_BYTES_LOG2)
    ) u_out (
        .clk(clk), .rst_n(rst_n && !g_done),
        .snk_valid(o_valid), .snk_ready(o_ready), .snk_data(o_data), .snk_beat(o_beat),
        .discard(g_cancel),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tready(m_axis_tready), .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(m_axis_tkeep), .m_axis_tlast(m_axis_tlast), .m_axis_tuser(m_axis_tuser)
    );

    // ------------------------------------------------------------------
    // CQ publication
    // ------------------------------------------------------------------
    wire c_fault;
    wire [7:0] c_class;
    localparam integer SEQ_BUF_BITS = (SEG_LOG2 > ENT_LOG2) ? SEG_LOG2 : ENT_LOG2;
    localparam integer SEQ_MAX_BITS = (RING_LOG2_MAX > SEQ_BUF_BITS) ? RING_LOG2_MAX : SEQ_BUF_BITS;

    axidmaz_cq_pub #(
        .QUEUE(QUEUE), .Q_ADDR_BITS(Q_ADDR_BITS), .MM_BYTES_LOG2(MM_BYTES_LOG2),
        .CPL_LOG2(CPL_LOG2), .BATCH_LOG2(BATCH_LOG2), .OUT_LOG2(OUT_LOG2), .RING_LOG2_MAX(RING_LOG2_MAX),
        .SERIAL_QUEUE(SERIAL_QUEUE), .SEQ_CHECK_BITS(SERIAL_QUEUE != 0 ? SEQ_MAX_BITS + 3 : 32),
        .SHARED_SOURCE(SHARED_CQ)
    ) u_pub (
        .clk(clk), .rst_n(rst_n),
        .state(state), .q_reset(q_reset), .cancel(g_cancel), .gen(gen),
        .cfg_cq_base(cfg_cq_base), .cfg_cq_log2(cfg_cq_log2), .cfg_status_addr(cfg_status_addr),
        .cfg_epoch(cfg_epoch), .cfg_q_cache(cfg_q_cache), .cfg_q_prot(cfg_q_prot), .cfg_qos(cfg_qos),
        .cq_consumer(cq_consumer), .sq_consumer(sq_consumer), .q_status(q_status),
        .cq_producer(cq_producer), .cq_issued(cq_issued),
        .cpl_valid(cpl_valid), .cpl_ready(cpl_ready), .cpl_cookie(cpl_cookie), .cpl_actual(cpl_actual),
        .cpl_packet(cpl_packet), .cpl_meta(cpl_meta), .cpl_status(cpl_status), .cpl_last(cpl_last),
        .cq_accepted(cq_accepted), .flt_valid(flt_valid), .flt_end(flt_end),
        .cmd_valid(cq_cmd_valid), .cmd_ready(cq_cmd_ready), .cmd_data(cq_cmd_data),
        .shared_word(cq_word), .shared_last(cq_last), .shared_record(cq_record),
        .src_valid(src_valid), .src_ready(src_ready), .src_data(src_data), .src_beat(src_beat),
        .res_valid(cq_res_valid), .res_data(cq_res_data),
        .fault(c_fault), .fault_class(c_class),
        .busy(c_busy)
    );

    // ------------------------------------------------------------------
    // watchdog
    // ------------------------------------------------------------------
    wire wd_fire;
    wire cpl_hs = cpl_valid && cpl_ready;

    axidmaz_watchdog u_wd (
        .clk(clk), .rst_n(rst_n), .clear(q_reset || g_cancel),
        .run(state == S_RUN || state == S_STOP),
        .work(ent_valid || sq_producer != sq_consumer || f_busy || s_busy || c_busy || !b_idle
              || in_pkt || m_axis_tvalid),
        .progress(cpl_hs || out_last || fq_res_valid || pq_res_valid || cq_res_valid),
        .tick(tick_us), .limit(watchdog_us), .fire(wd_fire)
    );

    assign x_fault = c_fault || bell_fault || wd_fire;
    assign x_class = bell_fault ? AXDZ_ERRCLASS_SEQ_ILLEGAL : c_fault ? c_class : AXDZ_ERRCLASS_WATCHDOG;

    // ------------------------------------------------------------------
    // fault record events, one clock late
    // ------------------------------------------------------------------
    wire [1:0] fq_resp = fq_res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire       fq_win  = fq_res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire [1:0] pq_resp = pq_res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire       pq_win  = pq_res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire [1:0] cq_resp = cq_res_data[AXDZ_MV_RESULT_RESP_LSB +: 2];
    wire       cq_win  = cq_res_data[AXDZ_MV_RESULT_WINDOW_LSB];
    wire       cq_st   = cq_res_data[AXDZ_MV_RESULT_TAG_LSB +: 2] == 2'd2;     // status write
    wire       e_rej   = f_fault && f_has_seq;
    wire       e_pay   = pq_res_valid && (pq_win || (pq_resp != AXDZ_MV_RESP_OKAY && !cfg_nonhalt));
    wire       e_fetch = fq_res_valid && (fq_win || fq_resp != AXDZ_MV_RESP_OKAY);
    wire       e_cq    = cq_res_valid && (cq_win || cq_resp != AXDZ_MV_RESP_OKAY);
    // a rejected entry's SQ slot
    // (the accepted ring is inside Q_ADDR_BITS, at most 2^16 entries)
    wire [15:0] sq_mask = ~(16'hFFFF << cfg_sq_log2);
    wire [Q_ADDR_BITS-1:0] rej_q = cfg_sq_base[Q_ADDR_BITS-1:0]
                                 + {{(Q_ADDR_BITS-21){1'b0}}, f_seq[15:0] & sq_mask, 5'd0};
    wire [63:0] rej_addr;
    assign rej_addr[Q_ADDR_BITS-1:0] = rej_q;
    generate
        if (Q_ADDR_BITS < 64) begin : g_rej
            assign rej_addr[63:Q_ADDR_BITS] = {(64 - Q_ADDR_BITS){1'b0}};
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            rec_valid   <= 1'b0;
            rec_n       <= 3'd0;
            rec_class   <= 8'd0;
            rec_resp    <= 2'd0;
            rec_has_seq <= 1'b0;
            rec_seq     <= 32'd0;
            rec_addr    <= 64'd0;
        end else begin
            rec_valid   <= e_rej || e_pay || e_fetch || e_cq || seq_fault || wd_fire;
            rec_n       <= {2'd0, e_rej} + {2'd0, e_pay} + {2'd0, e_fetch} + {2'd0, e_cq} + {2'd0, seq_fault}
                           + {2'd0, wd_fire};
            rec_addr    <= e_rej ? rej_addr : e_pay ? pq_res_addr : e_fetch ? fq_res_addr
                         : e_cq ? cq_res_addr : 64'd0;
            rec_has_seq <= e_rej || e_pay;
            rec_seq     <= e_rej ? f_seq : p_seq;
            rec_resp    <= e_rej ? 2'd0 : e_pay ? pq_resp : e_fetch ? fq_resp : e_cq ? cq_resp : 2'd0;
            rec_class   <= e_rej   ? f_class
                         : e_pay   ? (pq_win ? AXDZ_ERRCLASS_BOUNDS : AXDZ_ERRCLASS_AXI_RD_PAYLOAD)
                         : e_fetch ? (fq_win ? AXDZ_ERRCLASS_BOUNDS : AXDZ_ERRCLASS_AXI_RD_SQ)
                         : e_cq    ? (cq_win ? AXDZ_ERRCLASS_BOUNDS
                                      : cq_st ? AXDZ_ERRCLASS_AXI_WR_STATUS : AXDZ_ERRCLASS_AXI_WR_CQ)
                         : seq_fault ? AXDZ_ERRCLASS_SEQ_ILLEGAL : AXDZ_ERRCLASS_WATCHDOG;
        end
    end

    // ------------------------------------------------------------------
    // counters
    // ------------------------------------------------------------------
    wire [31:0] cnt_rd;
    wire        cnt_snap = wr_en && wr_addr == AXDZ_QREG_CNT_SNAPSHOT[9:0] && wr_strb == 4'hF && wr_data[0];
    wire [9:0]  cnt_inc;
    assign cnt_inc[0] = cpl_hs && cpl_status[AXDZ_CQ_STATUS_EOF_LSB];
    assign cnt_inc[1] = cpl_hs;
    assign cnt_inc[2] = f_fetched;
    assign cnt_inc[3] = 1'b0;
    assign cnt_inc[4] = cpl_hs && cpl_status[AXDZ_CQ_STATUS_BAD_FRAME_LSB];
    assign cnt_inc[5] = cpl_hs && cpl_status[AXDZ_CQ_STATUS_TRUNCATED_LSB];
    assign cnt_inc[6] = rec_valid;
    assign cnt_inc[7] = notify;
    assign cnt_inc[8] = 1'b0;
    assign cnt_inc[9] = 1'b0;

    axidmaz_counters #(.COUNTER_BITS(COUNTER_BITS), .BYTES_W(32)) u_cnt (
        .clk(clk), .rst_n(rst_n), .clear(q_reset),
        .inc(cnt_inc), .inc_bytes(cpl_actual), .inc_faults(rec_n),
        .snapshot(cnt_snap), .rd_off(rd_addr[6:0]), .rd_data(cnt_rd)
    );

    // counters at 0x100..0x14F (read 0 on the clock they clear)
    wire cnt_sel = rd_addr[9:7] == 3'd2 && rd_addr[6:0] < 7'h50;
    assign rd_data = cnt_sel ? (q_reset ? 32'd0 : cnt_rd) : csr_rd;
    assign validated_cursor = {f_fetched, sq_consumer};
    assign doorbell_cursors = {cfg_sq_log2, cq_issued[RING_LOG2_MAX:0], sq_consumer[RING_LOG2_MAX:0], cq_consumer, sq_producer};

    // packet metadata does not reach the stream yet (architecture.md
    // section 18, open decision 16); RX settings are not used on TX
    wire unused = &{1'b0, o_meta, cfg_drain};

    assign g_quiet = g_cancel && !s_busy && !f_busy && !c_busy && !fq_cmd_valid && !cq_cmd_valid;

    assign busy = f_busy || s_busy || c_busy || !b_idle;

endmodule
