// axidmaZero - PKT_RX queue block
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One PKT_RX queue (docs/architecture.md sections 4 and 9): its registers
// and state, SQ fetch, RX port, RX scheduler and CQ publisher, with three
// requester ports toward the core's arbiters and the stream input.
//
//   s_axis -> rx_port (admit, cut, pack, FIFO) -> src_* (write mover STREAM)
//   read arbiter  <- fq_* (SQ fetch) ; CONTROL beats -> sq_fetch
//   write arbiter <- pq_* (RX pieces), cq_* (CQ and status writes)
//                                      src_ctl_* (their CONTROL source)
//
// The same rules as the TX queue block (axidmaz_txq.v):
//   - One first fault for every part: a doorbell fault reaches the
//     scheduler with CQ/status write faults as a fault without an entry.
//   - GEN counts queue resets and goes on every command of the queue.
//   - A command offered to an arbiter counts as issued: cancel never
//     withdraws it.
//   - Global reset: g_cancel stops new work; g_quiet once nothing is
//     offered, no result is owed and sq_fetch's buffer is flushed; g_done resets the port and the
//     scheduler's FIFO accounting and forces DISABLED (q_reset follows).
//   - MEM_QUIESCENT: no fetch, scheduler, port or publication work.
//     STREAM_QUIESCENT: the input is not inside a packet. BUF_EMPTY: no
//     bytes in the port. RESYNC: the port's resynchronisation.
//   - Fault record outputs (rec_*, one clock late): a rejection and a
//     halting payload result with their entries, failed SQ fetch, CQ and
//     status writes with RESP, a doorbell fault, the watchdog. rec_addr
//     is FAULT_ADDR (abi.md section 12): a failed command's first failing
//     byte (the arbiters' *_res_addr), a rejected entry's SQ slot, 0 for
//     an illegal doorbell or the watchdog.
//   - Watchdog (axidmaz_watchdog, WATCHDOG_US): work is an admitted packet
//     not yet published, a piece offered or outstanding, the input inside
//     a packet (placed, dropped or resynchronising), bytes in the port, a
//     fetch in flight or a CQ command owed; posted buffers alone, fetched
//     or not, are not work. Progress is a completion handed to cq_pub, a
//     TLAST taken on s_axis, or a result of one of this queue's commands;
//     other discarded beats are not. It faults the queue like a failed CQ
//     write, and is held clear under g_cancel.
//   - Counters (axidmaz_counters, CAPS0.COUNTERS, queue offsets
//     0x100..0x14F, CNT_SNAPSHOT): PACKETS, BAD_FRAME and TRUNCATED count
//     completions handed to cq_pub (EOF, BAD_FRAME, TRUNCATED set), BYTES
//     their ACTUAL_BYTES, SQ_FETCHES the entries sq_fetch validates (as
//     SQ_CONSUMER advances),
//     DROP_NORES and NORES_CYCLES the port's pulses, FAULTS the fault
//     record events, NOTIFY the queue's notifications; EVENTS stays 0.
//     They clear on q_reset (queue RESET and global reset); a counter
//     read on that clock returns 0.

`timescale 1ns/1ps

module axidmaz_rxq #(
    parameter integer   QUEUE         = 1,
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   P_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,
    parameter integer   ST_BYTES_LOG2 = 0,
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   RING_LOG2_MAX = 4,
    parameter [31:0]    CAPS0         = 32'h0,
    // sq_fetch
    parameter integer   ENT_LOG2      = 4,
    parameter integer   FETCH_LOG2    = 3,
    // rx_port / rx_sched
    parameter integer   RBUF_LOG2     = 7,
    parameter integer   RPKT_LOG2     = 3,
    parameter integer   CHUNK         = 256,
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
    output wire                  g_quiet,

    // read mover requester: SQ fetch, and its CONTROL beats
    output wire                  fq_cmd_valid,
    input  wire                  fq_cmd_ready,
    output wire [159:0]          fq_cmd_data,
    input  wire                  fq_res_valid,
    input  wire [111:0]          fq_res_data,
    input  wire [63:0]           fq_res_addr,   // each result's first failing byte (cmd_arb)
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
    output wire                  sq_check_spill,
    output wire [2:0]            sq_check_offset,

    // write mover requester: payload pieces, and the STREAM source
    output wire                  pq_cmd_valid,
    input  wire                  pq_cmd_ready,
    output wire [159:0]          pq_cmd_data,
    input  wire                  pq_res_valid,
    input  wire [111:0]          pq_res_data,
    input  wire [63:0]           pq_res_addr,
    output wire                  str_valid,
    input  wire                  str_ready,
    output wire [DW-1:0]         str_data,
    output wire [39:0]           str_beat,
    output wire                  discard_src,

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

    // AXI4-Stream input
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    input  wire [8*STB-1:0]      s_axis_tdata,
    input  wire [STB-1:0]        s_axis_tkeep,
    input  wire                  s_axis_tlast,
    input  wire                  s_axis_tuser,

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

    // counter events (also counted here)
    output wire                  cnt_drop_nores,
    output wire                  cnt_nores_cycle,
    output wire                  notify,
    output wire                  q_reset,

    output wire                  busy
);

    `include "axidmazero_abi.vh"
    `include "axidmazero_mover.vh"

    localparam integer RXO = CAPS0[AXDZ_CAP_RX_OFFSET_BIT] ? 1 : 0;
    localparam          SPILL = CAPS0[AXDZ_CAP_RX_SPILL_BIT];
    // FIFO byte positions (rx_port push_pos, END positions, rx_sched
    // s_pos) are kept modulo 2^POS_W: every difference the scheduler
    // takes spans at most one packet (MAX_LEN plus the offset) plus the
    // FIFO plus a piece, below 2^(POS_W-1), so the narrow differences and
    // their compares are those of the 32-bit positions
    localparam [63:0]  RX_SPAN = {32'd0, MAX_LEN} + ((RXO != 0) ? 64'd127 : 64'd0)
                               + (64'd1 << (RBUF_LOG2 + MM_BYTES_LOG2)) + CHUNK * 64'd1;
    // (at least 8 bits for a beat's byte count; 32, the full positions as
    // before, when the span does not fit in 31)
    localparam integer POS_N   = $clog2(RX_SPAN + 64'd1) + 1;
    localparam integer POS_W   = (RX_SPAN >= 64'h7fffffff) ? 32 : (POS_N < 8) ? 8 : POS_N;

    // ------------------------------------------------------------------
    // queue registers and state
    // ------------------------------------------------------------------
    wire [63:0] cfg_sq_base, cfg_cq_base, cfg_status_addr;
    wire [4:0]  cfg_sq_log2, cfg_cq_log2;
    wire [31:0] cfg_epoch, cfg_max_packet;
    wire        cfg_nonhalt, cfg_drain;
    wire [1:0]  cfg_rx_policy;
    wire        cfg_spill = SPILL && cfg_rx_policy == 2'd1;
    wire [2:0]  cfg_rx_offset, cfg_q_prot, cfg_p_prot;
    wire [3:0]  cfg_q_cache, cfg_p_cache, cfg_qos;
    wire [31:0] sq_producer, cq_consumer, sq_consumer, cq_producer, cq_issued, q_status;
    wire        seq_fault, bell_fault;
    wire        s_fault;
    wire [7:0]  s_fclass;
    wire        f_busy, s_busy, c_busy, p_busy, p_resync, p_inpkt, p_empty, s_work, f_fetched;
    wire [31:0] csr_rd;
    reg  [3:0]  gen;

    always @(posedge clk) begin
        if (!rst_n)
            gen <= 4'd0;
        else if (q_reset)
            gen <= gen + 4'd1;
    end

    axidmaz_queue_csr #(
        .QTYPE({28'd0, AXDZ_QTYPE_PKT_RX}), .RING_LOG2_MAX(RING_LOG2_MAX), .Q_ADDR_BITS(Q_ADDR_BITS),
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
        .mem_quiescent(!(f_busy || s_busy || c_busy || p_busy)), .stream_quiescent(!p_inpkt),
        .buf_empty(p_empty), .resync(p_resync),
        .fault(s_fault), .fault_class(s_fclass),
        .event_in(1'b0), .force_disable(g_done),
        .seq_fault(seq_fault), .bell_fault(bell_fault), .notify(notify), .q_status(q_status), .irq(irq)
    );

    // ------------------------------------------------------------------
    // SQ fetch
    // ------------------------------------------------------------------
    wire                   ent_valid, ent_ready, ent_sop, ent_eop, ent_notify;
    wire                   store_pending;
    wire [P_ADDR_BITS-1:0] ent_addr;
    wire [31:0]            ent_len, ent_cookie, ent_meta;
    wire [7:0]             ent_class;
    wire                   unit_valid, tail_open;
    wire [7:0]             unit_segs;
    wire                   f_fault, f_has_seq, f_cancel;
    wire [7:0]             f_class;
    wire [31:0]            f_seq;
    assign sq_check_spill = cfg_rx_policy == 2'd1;
    assign sq_check_offset = cfg_rx_offset;

    axidmaz_sq_fetch #(
        .QTYPE({28'd0, AXDZ_QTYPE_PKT_RX}), .QUEUE(QUEUE), .Q_ADDR_BITS(Q_ADDR_BITS), .P_ADDR_BITS(P_ADDR_BITS),
        .MM_BYTES_LOG2(MM_BYTES_LOG2), .MAX_LEN(MAX_LEN), .MAX_GATHER(1),
        .RING_LOG2_MAX(RING_LOG2_MAX), .DRE(CAPS0[AXDZ_CAP_DRE_BIT] ? 1 : 0),
        .ENT_LOG2(ENT_LOG2), .FETCH_LOG2(FETCH_LOG2), .SHARED_CHECK(SHARED_CHECK), .SHARED_STORE(SHARED_STORE),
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
        .store_pending(store_pending),
        .store_valid(sq_store_valid), .store_head(sq_store_head),
        .res_valid(fq_res_valid), .res_data(fq_res_data),
        .fault(f_fault), .fault_class(f_class), .fault_has_seq(f_has_seq), .fault_seq(f_seq),
        .ent_valid(ent_valid), .ent_ready(ent_ready), .ent_addr(ent_addr), .ent_len(ent_len),
        .ent_cookie(ent_cookie), .ent_meta(ent_meta), .ent_sop(ent_sop), .ent_eop(ent_eop),
        .ent_notify(ent_notify), .ent_class(ent_class),
        .unit_valid(unit_valid), .unit_ready(1'b1), .unit_segs(unit_segs),
        .fetched(f_fetched), .busy(f_busy), .tail_open(tail_open)
    );

    // ------------------------------------------------------------------
    // RX port
    // ------------------------------------------------------------------
    wire        adm_res, adm_room, adm_take, inf_valid, inf_ready, inf_bad, inf_trunc, inf_cut;
    wire        end_valid, end_ready, drain, end_empty, skip, skip_end, pay_out;
    wire        adm_nores;
    wire [31:0] adm_budget, adm_space, inf_seen;
    wire [POS_W-1:0] push_pos, end_pos;
    wire        dp_rst_n = rst_n && !g_done;

    axidmaz_rx_port #(
        .ST_LOG2(ST_BYTES_LOG2), .DW_LOG2(MM_BYTES_LOG2), .RX_OFFSET(RXO),
        .BUF_LOG2(RBUF_LOG2), .PKT_LOG2(RPKT_LOG2), .MAX_LEN(MAX_LEN), .POS_W(POS_W),
        .REG_BEATS(CAPS0[AXDZ_CAP_DRE_BIT] ? 1 : 0)
    ) u_port (
        .clk(clk), .rst_n(dp_rst_n),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready), .s_axis_tdata(s_axis_tdata),
        .s_axis_tkeep(s_axis_tkeep), .s_axis_tlast(s_axis_tlast), .s_axis_tuser(s_axis_tuser),
        .state(state), .cancel(g_cancel), .cfg_drain(cfg_drain), .cfg_rx_offset({4'd0, cfg_rx_offset}),
        .adm_res(adm_res), .adm_room(adm_room), .adm_budget(adm_budget), .adm_space(adm_space), .adm_nores(adm_nores), .adm_take(adm_take),
        .inf_valid(inf_valid), .inf_ready(inf_ready), .inf_seen(inf_seen), .inf_bad(inf_bad),
        .inf_trunc(inf_trunc), .inf_cut(inf_cut),
        .push_pos(push_pos), .end_valid(end_valid), .end_ready(end_ready), .end_pos(end_pos),
        .end_empty(end_empty), .skip(skip), .skip_end(skip_end), .pay_out(pay_out),
        .src_valid(str_valid), .src_ready(str_ready), .src_data(str_data), .src_beat(str_beat),
        .drain(drain),
        .cnt_drop_nores(cnt_drop_nores), .cnt_nores_cycle(cnt_nores_cycle),
        .resync(p_resync), .in_packet(p_inpkt), .buf_empty(p_empty), .busy(p_busy)
    );

    // ------------------------------------------------------------------
    // RX scheduler
    // ------------------------------------------------------------------
    wire                cpl_valid, cpl_ready, cpl_last, flt_valid;
    wire [31:0]         cpl_cookie, cpl_actual, cpl_packet, cpl_meta, flt_end, cq_accepted;
    wire [15:0]         cpl_status;
    wire                x_fault;
    wire [7:0]          x_class;
    wire [31:0]         p_seq;
    localparam integer RECORD_LOG2 = SHARED_STORE == 0 ? 0 :
                                      ((RPKT_LOG2 > ENT_LOG2 ? RPKT_LOG2 : ENT_LOG2) + 1);

    axidmaz_rx_sched #(
        .QUEUE(QUEUE), .P_ADDR_BITS(P_ADDR_BITS), .DW_LOG2(MM_BYTES_LOG2), .RX_OFFSET(RXO),
        .MAX_LEN(MAX_LEN), .CHUNK(CHUNK), .PKT_LOG2(RPKT_LOG2), .RING_LOG2_MAX(RING_LOG2_MAX),
        .POS_W(POS_W), .RECORD_LOG2(RECORD_LOG2)
    ) u_sched (
        .clk(clk), .rst_n(dp_rst_n),
        .state(state), .q_reset(q_reset), .cancel(g_cancel), .gen(gen),
        .cfg_nonhalt(cfg_nonhalt), .cfg_spill(cfg_spill), .cfg_p_cache(cfg_p_cache), .cfg_p_prot(cfg_p_prot),
        .cfg_qos(cfg_qos), .cfg_cq_log2(cfg_cq_log2), .cfg_max_packet(cfg_max_packet),
        .cfg_rx_offset({4'd0, cfg_rx_offset}), .cq_consumer(cq_consumer),
        .ent_pending(store_pending),
        .ent_valid(ent_valid), .ent_ready(ent_ready), .ent_addr(ent_addr), .ent_len(ent_len),
        .ent_cookie(ent_cookie), .ent_class(ent_class),
        .sq_consumer(sq_consumer), .record_valid(f_fetched), .record_entry(sq_checked_entry),
        .record_class(sq_checked_class),
        .f_fault(f_fault), .f_fault_class(f_class), .f_fault_has_seq(f_has_seq), .f_fault_seq(f_seq),
        .f_cancel(f_cancel),
        .x_fault(x_fault), .x_fault_class(x_class),
        .adm_res(adm_res), .adm_room(adm_room), .adm_budget(adm_budget), .adm_space(adm_space), .adm_nores(adm_nores), .adm_take(adm_take),
        .inf_valid(inf_valid), .inf_ready(inf_ready), .inf_seen(inf_seen), .inf_bad(inf_bad),
        .inf_trunc(inf_trunc), .inf_cut(inf_cut),
        .push_pos(push_pos), .end_valid(end_valid), .end_ready(end_ready), .end_pos(end_pos),
        .end_empty(end_empty), .skip(skip), .skip_end(skip_end), .pay_out(pay_out),
        .drain(drain), .discard_src(discard_src),
        .cmd_valid(pq_cmd_valid), .cmd_ready(pq_cmd_ready), .cmd_data(pq_cmd_data),
        .res_valid(pq_res_valid), .res_data(pq_res_data),
        .cpl_valid(cpl_valid), .cpl_ready(cpl_ready), .cpl_cookie(cpl_cookie), .cpl_actual(cpl_actual),
        .cpl_packet(cpl_packet), .cpl_meta(cpl_meta), .cpl_status(cpl_status), .cpl_last(cpl_last),
        .cq_accepted(cq_accepted), .flt_valid(flt_valid), .flt_end(flt_end),
        .fault(s_fault), .fault_class(s_fclass),
        .res_seq(p_seq),
        .work(s_work), .busy(s_busy)
    );

    // ------------------------------------------------------------------
    // CQ publication
    // ------------------------------------------------------------------
    wire c_fault;
    wire [7:0] c_class;
    localparam integer SEQ_BUF_BITS = (RPKT_LOG2 > ENT_LOG2) ? RPKT_LOG2 : ENT_LOG2;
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
        .run(state == AXDZ_QSTATE_RUNNING[2:0] || state == AXDZ_QSTATE_STOPPING[2:0]),
        .work(s_work || p_busy || p_inpkt || c_busy || tail_open),
        .progress(cpl_hs || (s_axis_tvalid && s_axis_tready && s_axis_tlast)
                  || fq_res_valid || pq_res_valid || cq_res_valid),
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
                         : e_pay   ? (pq_win ? AXDZ_ERRCLASS_BOUNDS : AXDZ_ERRCLASS_AXI_WR_PAYLOAD)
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
    assign cnt_inc[3] = cnt_drop_nores;
    assign cnt_inc[4] = cpl_hs && cpl_status[AXDZ_CQ_STATUS_BAD_FRAME_LSB];
    assign cnt_inc[5] = cpl_hs && cpl_status[AXDZ_CQ_STATUS_TRUNCATED_LSB];
    assign cnt_inc[6] = rec_valid;
    assign cnt_inc[7] = notify;
    assign cnt_inc[8] = 1'b0;
    assign cnt_inc[9] = cnt_nores_cycle;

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

    // RX submissions carry no units, metadata, SOP or EOP.
    wire unused = &{1'b0, ent_sop, ent_eop, ent_notify, ent_meta, unit_valid, unit_segs};

    assign g_quiet = g_cancel && !s_busy && !f_busy && !c_busy && !fq_cmd_valid && !cq_cmd_valid;

    assign busy = f_busy || s_busy || c_busy || p_busy;

endmodule
