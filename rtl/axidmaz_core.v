// axidmaZero - stage 1 core: one PKT_TX and one PKT_RX queue
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The core of a two-queue packet build (queue 0 PKT_TX, queue 1 PKT_RX,
// docs/architecture.md section 8): the management CSR block and AXI4-Lite
// slave (axidmaz_mgmt_csr), the two queue blocks (axidmaz_txq,
// axidmaz_rxq) and one merged AXI4 master, a read mover and a write mover
// each behind a command arbiter.
//
//   - Read arbiter (BuildParams.cmd_arb_parameters("rd")): requester 0 the
//     TX SQ fetch, 1 the RX SQ fetch (both in the high class), 2 the TX
//     payload reads. The read mover's beats go by QUEUE and PORT: queue 0
//     CONTROL to the TX SQ fetch, queue 0 STREAM to the TX buffer, queue 1
//     to the RX SQ fetch.
//   - Write arbiter: requester 0 the TX CQ publisher, 1 the RX CQ
//     publisher (high class), 2 the RX payload pieces. The write mover's
//     source goes by QUEUE and PORT: queue 0 the TX CQ publisher, queue 1
//     CONTROL its CQ publisher, queue 1 STREAM the RX port.
//   - Both arbiters keep each command's address (ADDR_BITS) and return
//     the first failing byte with the result, for FAULT_ADDR.
//   - Global reset (abi.md section 12, GLOBAL_CTRL.RESET): soft_reset
//     starts it; RESET_BUSY and g_cancel are set and stream_rst asserts
//     (ARESETn of the stream interfaces). Once both queues report g_quiet
//     and the arbiters and movers are idle, g_done pulses for one clock:
//     it resets the movers and arbiters and forces the queues to DISABLED
//     (their q_reset follows one clock later). g_cancel stays one more
//     clock, through q_reset, then RESET_BUSY clears. A RESET written
//     while RESET_BUSY is set is coalesced into it (mgmt_csr does not
//     pulse soft_reset). The SQ fetchers take g_cancel directly, so no
//     command is offered after the first DRAIN clock and one clock of
//     g_quiet with idle movers is final.
//   - tick_us: one clock per microsecond from CLK_HZ (an accumulator, so
//     the average rate is exact; CLK_HZ must be at least 1 MHz), for the
//     queues' watchdogs. A whole number of MHz needs only a counter, with
//     the same ticks. Without CAPS0.WATCHDOG nothing uses it: it stays 0.
//   - irq: GLOBAL_CTRL.IRQ_EN and any queue's enabled pending cause
//     (one vector, no moderation).
// Reset is synchronous, active low.

`timescale 1ns/1ps

module axidmaz_core #(
    // advertised (BuildParams.csr_parameters; NUM_QUEUES must be 2)
    parameter integer   NUM_QUEUES    = 2,
    parameter integer   NUM_VECTORS   = 1,
    parameter integer   MAX_GATHER    = 1,
    parameter integer   NUM_WINDOWS   = 0,
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   P_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,
    parameter integer   ST_BYTES_LOG2 = 0,
    parameter integer   RING_LOG2_MAX = 4,
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   COUNTER_BITS  = 0,
    parameter [31:0]    CAPS0         = 32'h0,
    parameter integer   HAS_FRAME     = 0,
    parameter [31:0]    FORMATS       = 32'h0,
    parameter [31:0]    FRAME_MAX_LINE_BYTES = 32'd0,
    parameter [31:0]    FRAME_MAX_LINES      = 32'd0,
    parameter [31:0]    CLK_HZ        = 32'd100_000_000,
    parameter [31:0]    TS_FREQ       = 32'd0,
    // queue blocks (BuildParams.txq_parameters / rxq_parameters)
    parameter integer   ENT_LOG2      = 4,
    parameter integer   FETCH_LOG2    = 3,
    parameter integer   CPL_LOG2      = 4,
    parameter integer   BATCH_LOG2    = 3,
    parameter integer   OUT_LOG2      = 2,
    parameter integer   BUF_LOG2      = 8,
    parameter integer   BPKT_LOG2     = 3,
    parameter integer   SAF           = 0,
    parameter integer   SEG_LOG2      = 4,
    parameter integer   PKT_LOG2      = 4,
    parameter integer   RBUF_LOG2     = 7,
    parameter integer   RPKT_LOG2     = 3,
    parameter integer   CHUNK         = 256,
    // movers (BuildParams.rd_mover_parameters / wr_mover_parameters)
    parameter integer   MAX_BURST      = 16,
    parameter integer   RD_OUTSTANDING = 1,
    parameter integer   RD_BUF_LOG2    = 5,
    parameter integer   RD_CMD_LOG2    = 4,
    parameter integer   RD_LEN_BITS    = 32,       // read command LEN below 2**RD_LEN_BITS
    parameter integer   WR_OUTSTANDING = 1,
    parameter integer   WR_BUF_LOG2    = 5,
    parameter integer   WR_CMD_LOG2    = 4,
    parameter integer   WR_LEN_BITS    = 32,       // write command LEN below 2**WR_LEN_BITS
    // derived, do not override
    parameter integer   ADDR_BITS     = (Q_ADDR_BITS > P_ADDR_BITS) ? Q_ADDR_BITS : P_ADDR_BITS,
    parameter integer   DW            = 8 << MM_BYTES_LOG2,
    parameter integer   DWB           = 1 << MM_BYTES_LOG2,
    parameter integer   STB           = 1 << ST_BYTES_LOG2
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // AXI4-Lite slave (management and queue registers)
    input  wire [15:0]           s_axil_awaddr,
    input  wire                  s_axil_awvalid,
    output wire                  s_axil_awready,
    input  wire [31:0]           s_axil_wdata,
    input  wire [3:0]            s_axil_wstrb,
    input  wire                  s_axil_wvalid,
    output wire                  s_axil_wready,
    output wire [1:0]            s_axil_bresp,
    output wire                  s_axil_bvalid,
    input  wire                  s_axil_bready,
    input  wire [15:0]           s_axil_araddr,
    input  wire                  s_axil_arvalid,
    output wire                  s_axil_arready,
    output wire [31:0]           s_axil_rdata,
    output wire [1:0]            s_axil_rresp,
    output wire                  s_axil_rvalid,
    input  wire                  s_axil_rready,

    output wire                  irq,
    output wire                  stream_rst,    // global reset in progress: reset the stream peers

    // queue 0: packet stream out
    output wire                  m_axis_tvalid,
    input  wire                  m_axis_tready,
    output wire [8*STB-1:0]      m_axis_tdata,
    output wire [STB-1:0]        m_axis_tkeep,
    output wire                  m_axis_tlast,
    output wire                  m_axis_tuser,

    // queue 1: packet stream in
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    input  wire [8*STB-1:0]      s_axis_tdata,
    input  wire [STB-1:0]        s_axis_tkeep,
    input  wire                  s_axis_tlast,
    input  wire                  s_axis_tuser,

    // AXI4 master (payload only with CAPS0.SPLIT_MASTER)
    output wire [ADDR_BITS-1:0]  m_axi_araddr,
    output wire [7:0]            m_axi_arlen,
    output wire [2:0]            m_axi_arsize,
    output wire [1:0]            m_axi_arburst,
    output wire                  m_axi_arlock,
    output wire [3:0]            m_axi_arcache,
    output wire [2:0]            m_axi_arprot,
    output wire [3:0]            m_axi_arqos,
    output wire                  m_axi_arvalid,
    input  wire                  m_axi_arready,
    input  wire [DW-1:0]         m_axi_rdata,
    input  wire [1:0]            m_axi_rresp,
    input  wire                  m_axi_rlast,
    input  wire                  m_axi_rvalid,
    output wire                  m_axi_rready,

    output wire [ADDR_BITS-1:0]  m_axi_awaddr,
    output wire [7:0]            m_axi_awlen,
    output wire [2:0]            m_axi_awsize,
    output wire [1:0]            m_axi_awburst,
    output wire                  m_axi_awlock,
    output wire [3:0]            m_axi_awcache,
    output wire [2:0]            m_axi_awprot,
    output wire [3:0]            m_axi_awqos,
    output wire                  m_axi_awvalid,
    input  wire                  m_axi_awready,
    output wire [DW-1:0]         m_axi_wdata,
    output wire [DWB-1:0]        m_axi_wstrb,
    output wire                  m_axi_wlast,
    output wire                  m_axi_wvalid,
    input  wire                  m_axi_wready,
    input  wire [1:0]            m_axi_bresp,
    input  wire                  m_axi_bvalid,
    output wire                  m_axi_bready,

    // Optional queue AXI4 master (SQ, CQ and status records)
    output wire [ADDR_BITS-1:0] m_axi_q_araddr,
    output wire [7:0]           m_axi_q_arlen,
    output wire [2:0]           m_axi_q_arsize,
    output wire [1:0]           m_axi_q_arburst,
    output wire                 m_axi_q_arlock,
    output wire [3:0]           m_axi_q_arcache,
    output wire [2:0]           m_axi_q_arprot,
    output wire [3:0]           m_axi_q_arqos,
    output wire                 m_axi_q_arvalid,
    input  wire                 m_axi_q_arready,
    input  wire [DW-1:0]        m_axi_q_rdata,
    input  wire [1:0]           m_axi_q_rresp,
    input  wire                 m_axi_q_rlast,
    input  wire                 m_axi_q_rvalid,
    output wire                 m_axi_q_rready,
    output wire [ADDR_BITS-1:0] m_axi_q_awaddr,
    output wire [7:0]           m_axi_q_awlen,
    output wire [2:0]           m_axi_q_awsize,
    output wire [1:0]           m_axi_q_awburst,
    output wire                 m_axi_q_awlock,
    output wire [3:0]           m_axi_q_awcache,
    output wire [2:0]           m_axi_q_awprot,
    output wire [3:0]           m_axi_q_awqos,
    output wire                 m_axi_q_awvalid,
    input  wire                 m_axi_q_awready,
    output wire [DW-1:0]        m_axi_q_wdata,
    output wire [DWB-1:0]       m_axi_q_wstrb,
    output wire                 m_axi_q_wlast,
    output wire                 m_axi_q_wvalid,
    input  wire                 m_axi_q_wready,
    input  wire [1:0]           m_axi_q_bresp,
    input  wire                 m_axi_q_bvalid,
    output wire                 m_axi_q_bready,

    // Routed level interrupts alongside the scalar aggregate.
    output wire [NUM_VECTORS-1:0] irq_vector
);

    `include "axidmazero_abi.vh"
    `include "axidmazero_mover.vh"
    `include "axidmaz_check.vh"

    localparam SPLIT = CAPS0[AXDZ_CAP_SPLIT_MASTER_BIT];
    localparam integer SERIAL_QUEUE = (SPLIT && Q_ADDR_BITS == 32 && MM_BYTES_LOG2 == 2 && MAX_BURST == 16 &&
                                      NUM_WINDOWS == 0 && !CAPS0[AXDZ_CAP_FAULT_DETAIL_BIT]) ? 1 : 0;
    localparam integer SHARED_CHECK = (SERIAL_QUEUE != 0 && P_ADDR_BITS == 32) ? 1 : 0;
    localparam integer SHARED_CQ = SERIAL_QUEUE;
    localparam integer SHARED_STORE = SHARED_CHECK;
    localparam DRE = CAPS0[AXDZ_CAP_DRE_BIT];
    localparam RX_SPILL = CAPS0[AXDZ_CAP_RX_SPILL_BIT];
    localparam integer JOIN_CREDITS = (MAX_GATHER < DWB) ? MAX_GATHER : DWB;

    generate
        if (1) begin : g_check
        `AXDZ_CHECK(bad_queues, NUM_QUEUES != 2, "axidmaz_core holds queue 0 PKT_TX and queue 1 PKT_RX")
        `AXDZ_CHECK(bad_clk, CLK_HZ < 32'd1_000_000, "CLK_HZ must be at least 1 MHz (one tick per microsecond)")
        `AXDZ_CHECK(bad_dre_credits, DRE && (1 << RD_CMD_LOG2) < JOIN_CREDITS,
                    "DRE read credits must hold the longest partial JOIN chain up to one beat")
        end
    endgenerate

    // ------------------------------------------------------------------
    // global reset and the microsecond tick
    // ------------------------------------------------------------------
    localparam [1:0] R_IDLE = 2'd0, R_DRAIN = 2'd1, R_DONE = 2'd2, R_SETTLE = 2'd3;

    wire        soft_reset;
    wire        tx_quiet, rx_quiet, ra_idle, rm_idle, wa_idle, wm_idle;
    wire        q_ra_idle, q_rm_idle, q_wa_idle, q_wm_idle;
    reg  [1:0]  r_st;
    wire        g_cancel = r_st != R_IDLE;
    wire        g_done   = r_st == R_DONE;
    wire        mv_rst_n = rst_n && !g_done;      // movers and arbiters restart with the queues

    always @(posedge clk) begin
        if (!rst_n)
            r_st <= R_IDLE;
        else
            case (r_st)
                R_IDLE:   if (soft_reset) r_st <= R_DRAIN;
                R_DRAIN:  if (tx_quiet && rx_quiet && ra_idle && rm_idle && wa_idle && wm_idle &&
                              q_ra_idle && q_rm_idle && q_wa_idle && q_wm_idle)
                              r_st <= R_DONE;
                R_DONE:   r_st <= R_SETTLE;
                default:  r_st <= R_IDLE;
            endcase
    end

    assign stream_rst = g_cancel;

    localparam [32:0] US_STEP = 33'd1_000_000;
    localparam [31:0] US_DIV  = CLK_HZ / 32'd1_000_000;     // clocks per microsecond, whole MHz
    localparam integer US_W   = $clog2(US_DIV + 1);
    reg         tick_us;

    generate
        if (!CAPS0[AXDZ_CAP_WATCHDOG_BIT]) begin : g_us_none
            always @(posedge clk) tick_us <= 1'b0;
        end else if (CLK_HZ % 32'd1_000_000 == 32'd0) begin : g_us_div
            // tick on the US_DIV-th clock, as the accumulator would
            reg  [US_W-1:0] us_cnt;
            always @(posedge clk) begin
                if (!rst_n) begin
                    us_cnt  <= {US_W{1'b0}};
                    tick_us <= 1'b0;
                end else if (us_cnt == US_DIV[US_W-1:0] - 1'b1) begin
                    us_cnt  <= {US_W{1'b0}};
                    tick_us <= 1'b1;
                end else begin
                    us_cnt  <= us_cnt + 1'b1;
                    tick_us <= 1'b0;
                end
            end
        end else begin : g_us_acc
            reg  [32:0] us_acc;
            wire [32:0] us_next = us_acc + US_STEP;
            always @(posedge clk) begin
                if (!rst_n) begin
                    us_acc  <= 33'd0;
                    tick_us <= 1'b0;
                end else if (us_next >= {1'b0, CLK_HZ}) begin
                    us_acc  <= us_next - {1'b0, CLK_HZ};
                    tick_us <= 1'b1;
                end else begin
                    us_acc  <= us_next;
                    tick_us <= 1'b0;
                end
            end
        end
    endgenerate

    // ------------------------------------------------------------------
    // management CSR block
    // ------------------------------------------------------------------
    wire        q_wr_en;
    wire [3:0]  q_wr_q, q_rd_q;
    wire [9:0]  q_wr_addr, q_rd_addr;
    wire [31:0] q_wr_data, tx_rd, rx_rd;
    wire [3:0]  q_wr_strb;
    localparam integer BELL_W = RING_LOG2_MAX + 1;
    wire [68+2*BELL_W:0] tx_doorbells, rx_doorbells;
    wire       bell_legal;
    generate
        if (SERIAL_QUEUE != 0) begin : g_doorbell_check
            wire tx_sel = !q_wr_q[0];
            wire sq_sel = q_wr_addr == AXDZ_QREG_SQ_PRODUCER[9:0];
            wire [31:0] previous = (tx_doorbells[31:0]  & {32{tx_sel && sq_sel}})
                                 | (tx_doorbells[63:32] & {32{tx_sel && !sq_sel}})
                                 | (rx_doorbells[31:0]  & {32{!tx_sel && sq_sel}})
                                 | (rx_doorbells[63:32] & {32{!tx_sel && !sq_sel}});
            wire [BELL_W-1:0] edge_ptr = (tx_doorbells[64 +: BELL_W] & {BELL_W{tx_sel && sq_sel}})
                                       | (tx_doorbells[64+BELL_W +: BELL_W] & {BELL_W{tx_sel && !sq_sel}})
                                       | (rx_doorbells[64 +: BELL_W] & {BELL_W{!tx_sel && sq_sel}})
                                       | (rx_doorbells[64+BELL_W +: BELL_W] & {BELL_W{!tx_sel && !sq_sel}});
            wire [4:0] sq_log2 = tx_sel ? tx_doorbells[64+2*BELL_W +: 5] : rx_doorbells[64+2*BELL_W +: 5];
            wire [BELL_W-1:0] capacity = {{(BELL_W-1){1'b0}}, sq_sel} << sq_log2;
            wire [31:0] advance = q_wr_data - previous;
            wire [BELL_W-1:0] room = edge_ptr + capacity - previous[BELL_W-1:0];
            reg [BELL_W-1:0] advance_q, room_q;
            reg advance_far;
            always @(posedge clk) begin
                advance_q <= advance[BELL_W-1:0];
                advance_far <= |advance[31:BELL_W];
                room_q <= room;
            end
            assign bell_legal = !advance_far && advance_q <= room_q;
        end else begin : g_local_doorbell
            assign bell_legal = 1'b0;
            wire unused_doorbells = &{1'b0, tx_doorbells, rx_doorbells};
        end
    endgenerate
    wire [31:0] watchdog_us;
    wire        irq_en;
    wire        tx_irq, rx_irq;
    wire [2:0]  tx_state, rx_state;
    localparam integer NW_W = NUM_WINDOWS > 0 ? NUM_WINDOWS : 1;
    wire [64*NW_W-1:0] win_base, win_limit;
    wire [NW_W-1:0]    win_en, win_read, win_write, win_queue, win_payload;

    wire        tx_rec_valid, rx_rec_valid, tx_rec_has_seq, rx_rec_has_seq;
    wire [2:0]  tx_rec_n, rx_rec_n;
    wire [7:0]  tx_rec_class, rx_rec_class;
    wire [1:0]  tx_rec_resp, rx_rec_resp;
    wire [31:0] tx_rec_seq, rx_rec_seq;
    wire [63:0] tx_rec_addr, rx_rec_addr;

    localparam [2:0] S_DIS = AXDZ_QSTATE_DISABLED[2:0];
    localparam [2:0] S_FLT = AXDZ_QSTATE_FAULT[2:0];

    axidmaz_mgmt_csr #(
        .NUM_QUEUES(NUM_QUEUES), .NUM_VECTORS(NUM_VECTORS), .MAX_GATHER(MAX_GATHER),
        .NUM_WINDOWS(NUM_WINDOWS), .Q_ADDR_BITS(Q_ADDR_BITS), .P_ADDR_BITS(P_ADDR_BITS),
        .MM_BYTES_LOG2(MM_BYTES_LOG2), .ST_BYTES_LOG2(ST_BYTES_LOG2), .RING_LOG2_MAX(RING_LOG2_MAX),
        .MAX_LEN(MAX_LEN), .COUNTER_BITS(COUNTER_BITS), .CAPS0(CAPS0), .HAS_FRAME(HAS_FRAME),
        .FORMATS(FORMATS), .FRAME_MAX_LINE_BYTES(FRAME_MAX_LINE_BYTES), .FRAME_MAX_LINES(FRAME_MAX_LINES),
        .CLK_HZ(CLK_HZ), .TS_FREQ(TS_FREQ), .SHARED_ADDR_READ(SERIAL_QUEUE), .SHARED_REGION_CHECK(SERIAL_QUEUE)
    ) u_csr (
        .clk(clk), .rst_n(rst_n),
        .s_axil_awaddr(s_axil_awaddr), .s_axil_awvalid(s_axil_awvalid), .s_axil_awready(s_axil_awready),
        .s_axil_wdata(s_axil_wdata), .s_axil_wstrb(s_axil_wstrb), .s_axil_wvalid(s_axil_wvalid),
        .s_axil_wready(s_axil_wready), .s_axil_bresp(s_axil_bresp), .s_axil_bvalid(s_axil_bvalid),
        .s_axil_bready(s_axil_bready), .s_axil_araddr(s_axil_araddr), .s_axil_arvalid(s_axil_arvalid),
        .s_axil_arready(s_axil_arready), .s_axil_rdata(s_axil_rdata), .s_axil_rresp(s_axil_rresp),
        .s_axil_rvalid(s_axil_rvalid), .s_axil_rready(s_axil_rready),
        .q_wr_en(q_wr_en), .q_wr_q(q_wr_q), .q_wr_addr(q_wr_addr), .q_wr_data(q_wr_data),
        .q_wr_strb(q_wr_strb), .q_rd_q(q_rd_q), .q_rd_addr(q_rd_addr),
        .q_rd_data(q_rd_q == 4'd0 ? tx_rd : rx_rd), .q_disabled({rx_state == S_DIS, tx_state == S_DIS}),
        .reset_busy(g_cancel), .any_fault(tx_state == S_FLT || rx_state == S_FLT),
        .all_disabled(tx_state == S_DIS && rx_state == S_DIS), .q_irq({rx_irq, tx_irq}),
        .rec_valid({rx_rec_valid, tx_rec_valid}), .rec_n({rx_rec_n, tx_rec_n}),
        .rec_class({rx_rec_class, tx_rec_class}), .rec_resp({rx_rec_resp, tx_rec_resp}),
        .rec_has_seq({rx_rec_has_seq, tx_rec_has_seq}), .rec_seq({rx_rec_seq, tx_rec_seq}),
        .rec_addr({rx_rec_addr, tx_rec_addr}),
        .irq_en(irq_en), .irq(irq), .watchdog_us(watchdog_us), .soft_reset(soft_reset),
        .win_base(win_base), .win_limit(win_limit), .win_en(win_en), .win_read(win_read),
        .win_write(win_write), .win_queue(win_queue), .win_payload(win_payload),
        .irq_vector(irq_vector)
    );

    // ------------------------------------------------------------------
    // queue 0: PKT_TX
    // ------------------------------------------------------------------
    wire          rd_res_v_tf, rd_res_v_rf, rd_res_v_tp;
    wire [111:0]  rd_res, wr_res, q_rd_res, q_wr_res;
    wire [63:0]   rd_res_addr, wr_res_addr, q_rd_res_addr, q_wr_res_addr;
    wire [111:0]  ctl_rd_res = SPLIT ? q_rd_res : rd_res;
    wire [111:0]  ctl_wr_res = SPLIT ? q_wr_res : wr_res;
    wire [63:0]   ctl_rd_addr = SPLIT ? q_rd_res_addr : rd_res_addr;
    wire [63:0]   ctl_wr_addr = SPLIT ? q_wr_res_addr : wr_res_addr;
    wire          tf_valid, tf_ready, tp_valid, tp_ready, tc_valid, tc_ready;
    wire [159:0]  tf_data, tp_data, tc_data;
    wire          t_ctl_valid, t_ctl_ready, t_snk_valid, t_snk_ready;
    wire          t_src_valid, t_src_ready;
    wire [DW-1:0] t_src_data;
    wire [39:0]   t_src_beat;
    wire          wr_res_v_tc, wr_res_v_rc, wr_res_v_rp;
    wire          tx_notify, tx_q_reset, tx_busy;

    wire          o_valid, o_ready;
    wire [DW-1:0] o_data;
    wire [39:0]   o_beat;
    wire [1:0]    o_port;
    wire [3:0]    o_queue;
    wire [DW-1:0] q_o_data;
    wire [39:0]   q_o_beat;
    wire [DW-1:0] ctl_data = SPLIT ? q_o_data : o_data;
    wire [39:0]   ctl_beat = SPLIT ? q_o_beat : o_beat;
    wire [1:0]    sq_arrive, sq_request, sq_checked_valid;
    wire [1:0]    sq_store_push, sq_store_pop, sq_store_full, sq_store_valid;
    wire [277:0]  sq_store_heads;
    wire          sq_error, sq_checked_end;
    wire [255:0]  sq_checked_entry;
    wire [7:0]    sq_checked_class;
    wire [31:0]   tx_check_max_packet;
    wire [4:0]    tx_check_sq_log2, tx_check_cq_log2;
    wire          rx_check_spill;
    wire [2:0]    rx_check_offset;
    wire          sq_beat_rx;
    wire [3:0]    cq_word;
    wire          cq_last;
    wire [383:0]  tx_cq_record, rx_cq_record;
    wire [32:0]   tx_validated_cursor, rx_validated_cursor;

`ifndef SYNTHESIS
    // Validation must consume a sequence in the posted SQ window. Use
    // full-width subtraction so the check also covers sequence rollover.
    wire [31:0] tx_sq_pending = tx_doorbells[31:0] - tx_validated_cursor[31:0];
    wire [31:0] rx_sq_pending = rx_doorbells[31:0] - rx_validated_cursor[31:0];
    wire [31:0] tx_sq_capacity = 32'd1 << tx_doorbells[64+2*BELL_W +: 5];
    wire [31:0] rx_sq_capacity = 32'd1 << rx_doorbells[64+2*BELL_W +: 5];
    always @(posedge clk) if (rst_n) begin
        if (tx_validated_cursor[32] && (tx_sq_pending == 0 || tx_sq_pending > tx_sq_capacity))
            $error("core: TX validated a sequence outside its posted SQ");
        if (rx_validated_cursor[32] && (rx_sq_pending == 0 || rx_sq_pending > rx_sq_capacity))
            $error("core: RX validated a sequence outside its posted SQ");
    end
`endif

    axidmaz_txq #(
        .QUEUE(0), .Q_ADDR_BITS(Q_ADDR_BITS), .P_ADDR_BITS(P_ADDR_BITS), .MM_BYTES_LOG2(MM_BYTES_LOG2),
        .ST_BYTES_LOG2(ST_BYTES_LOG2), .MAX_LEN(MAX_LEN), .MAX_GATHER(MAX_GATHER),
        .RING_LOG2_MAX(RING_LOG2_MAX), .CAPS0(CAPS0), .ENT_LOG2(ENT_LOG2), .FETCH_LOG2(FETCH_LOG2),
        .BUF_LOG2(BUF_LOG2), .BPKT_LOG2(BPKT_LOG2), .SAF(SAF), .SEG_LOG2(SEG_LOG2), .PKT_LOG2(PKT_LOG2),
        .CPL_LOG2(CPL_LOG2), .BATCH_LOG2(BATCH_LOG2), .OUT_LOG2(OUT_LOG2),
        .COUNTER_BITS(COUNTER_BITS), .SERIAL_QUEUE(SERIAL_QUEUE), .SHARED_CSR(SERIAL_QUEUE), .SHARED_CHECK(SHARED_CHECK),
        .SHARED_CQ(SHARED_CQ), .SHARED_STORE(SHARED_STORE)
    ) u_txq (
        .clk(clk), .rst_n(rst_n),
        .wr_en(q_wr_en && q_wr_q == 4'd0), .wr_addr(q_wr_addr), .wr_data(q_wr_data), .wr_strb(q_wr_strb),
        .rd_addr(q_rd_addr), .rd_data(tx_rd), .irq(tx_irq), .state(tx_state),
        .shared_bell_legal(bell_legal), .doorbell_cursors(tx_doorbells),
        .validated_cursor(tx_validated_cursor),
        .g_cancel(g_cancel), .g_done(g_done), .g_quiet(tx_quiet),
        .fq_cmd_valid(tf_valid), .fq_cmd_ready(tf_ready), .fq_cmd_data(tf_data),
        .fq_res_valid(rd_res_v_tf), .fq_res_data(ctl_rd_res), .fq_res_addr(ctl_rd_addr),
        .pq_cmd_valid(tp_valid), .pq_cmd_ready(tp_ready), .pq_cmd_data(tp_data),
        .pq_res_valid(rd_res_v_tp), .pq_res_data(rd_res), .pq_res_addr(rd_res_addr),
        .ctl_valid(t_ctl_valid), .ctl_ready(t_ctl_ready), .ctl_data(ctl_data), .ctl_beat(ctl_beat),
        .sq_arrive(sq_arrive[0]), .sq_error(sq_error), .sq_check_request(sq_request[0]),
        .sq_checked_valid(sq_checked_valid[0]), .sq_checked_end(sq_checked_end),
        .sq_checked_entry(sq_checked_entry), .sq_checked_class(sq_checked_class),
        .sq_store_push(sq_store_push[0]), .sq_store_pop(sq_store_pop[0]), .sq_store_full(sq_store_full[0]),
        .sq_store_valid(sq_store_valid[0]), .sq_store_head(sq_store_heads[138:0]),
        .cq_word(cq_word), .cq_last(cq_last), .cq_record(tx_cq_record),
        .sq_check_max_packet(tx_check_max_packet), .sq_check_sq_log2(tx_check_sq_log2), .sq_check_cq_log2(tx_check_cq_log2),
        .snk_valid(t_snk_valid), .snk_ready(t_snk_ready), .snk_data(o_data), .snk_beat(o_beat),
        .cq_cmd_valid(tc_valid), .cq_cmd_ready(tc_ready), .cq_cmd_data(tc_data),
        .cq_res_valid(wr_res_v_tc), .cq_res_data(ctl_wr_res), .cq_res_addr(ctl_wr_addr),
        .src_valid(t_src_valid), .src_ready(t_src_ready), .src_data(t_src_data), .src_beat(t_src_beat),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tready(m_axis_tready), .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(m_axis_tkeep), .m_axis_tlast(m_axis_tlast), .m_axis_tuser(m_axis_tuser),
        .rec_valid(tx_rec_valid), .rec_n(tx_rec_n), .rec_class(tx_rec_class), .rec_resp(tx_rec_resp),
        .rec_has_seq(tx_rec_has_seq), .rec_seq(tx_rec_seq), .rec_addr(tx_rec_addr),
        .tick_us(tick_us), .watchdog_us(watchdog_us),
        .notify(tx_notify), .q_reset(tx_q_reset), .busy(tx_busy)
    );

    // ------------------------------------------------------------------
    // queue 1: PKT_RX
    // ------------------------------------------------------------------
    wire          rf_valid, rf_ready, rp_valid, rp_ready, rc_valid, rc_ready;
    wire [159:0]  rf_data, rp_data, rc_data;
    wire          r_ctl_valid, r_ctl_ready;
    wire          r_cs_valid, r_cs_ready, r_st_valid, r_st_ready;
    wire [DW-1:0] r_cs_data, r_st_data;
    wire [39:0]   r_cs_beat, r_st_beat;
    wire          rx_notify, rx_q_reset, rx_busy, rx_drop_nores, rx_nores_cycle;
    wire          rx_discard_src;

    axidmaz_rxq #(
        .QUEUE(1), .Q_ADDR_BITS(Q_ADDR_BITS), .P_ADDR_BITS(P_ADDR_BITS), .MM_BYTES_LOG2(MM_BYTES_LOG2),
        .ST_BYTES_LOG2(ST_BYTES_LOG2), .MAX_LEN(MAX_LEN), .RING_LOG2_MAX(RING_LOG2_MAX), .CAPS0(CAPS0),
        .ENT_LOG2(ENT_LOG2), .FETCH_LOG2(FETCH_LOG2), .RBUF_LOG2(RBUF_LOG2), .RPKT_LOG2(RPKT_LOG2),
        .CHUNK(CHUNK), .CPL_LOG2(CPL_LOG2), .BATCH_LOG2(BATCH_LOG2), .OUT_LOG2(OUT_LOG2),
        .COUNTER_BITS(COUNTER_BITS), .SERIAL_QUEUE(SERIAL_QUEUE), .SHARED_CSR(SERIAL_QUEUE), .SHARED_CHECK(SHARED_CHECK),
        .SHARED_CQ(SHARED_CQ), .SHARED_STORE(SHARED_STORE)
    ) u_rxq (
        .clk(clk), .rst_n(rst_n),
        .wr_en(q_wr_en && q_wr_q == 4'd1), .wr_addr(q_wr_addr), .wr_data(q_wr_data), .wr_strb(q_wr_strb),
        .rd_addr(q_rd_addr), .rd_data(rx_rd), .irq(rx_irq), .state(rx_state),
        .shared_bell_legal(bell_legal), .doorbell_cursors(rx_doorbells),
        .validated_cursor(rx_validated_cursor),
        .g_cancel(g_cancel), .g_done(g_done), .g_quiet(rx_quiet),
        .fq_cmd_valid(rf_valid), .fq_cmd_ready(rf_ready), .fq_cmd_data(rf_data),
        .fq_res_valid(rd_res_v_rf), .fq_res_data(ctl_rd_res), .fq_res_addr(ctl_rd_addr),
        .ctl_valid(r_ctl_valid), .ctl_ready(r_ctl_ready), .ctl_data(ctl_data), .ctl_beat(ctl_beat),
        .sq_arrive(sq_arrive[1]), .sq_error(sq_error), .sq_check_request(sq_request[1]),
        .sq_checked_valid(sq_checked_valid[1]), .sq_checked_end(sq_checked_end),
        .sq_checked_entry(sq_checked_entry), .sq_checked_class(sq_checked_class),
        .sq_store_push(sq_store_push[1]), .sq_store_pop(sq_store_pop[1]), .sq_store_full(sq_store_full[1]),
        .sq_store_valid(sq_store_valid[1]), .sq_store_head(sq_store_heads[277:139]),
        .cq_word(cq_word), .cq_last(cq_last), .cq_record(rx_cq_record),
        .sq_check_spill(rx_check_spill), .sq_check_offset(rx_check_offset),
        .pq_cmd_valid(rp_valid), .pq_cmd_ready(rp_ready), .pq_cmd_data(rp_data),
        .pq_res_valid(wr_res_v_rp), .pq_res_data(wr_res), .pq_res_addr(wr_res_addr),
        .str_valid(r_st_valid), .str_ready(r_st_ready), .str_data(r_st_data), .str_beat(r_st_beat),
        .discard_src(rx_discard_src),
        .cq_cmd_valid(rc_valid), .cq_cmd_ready(rc_ready), .cq_cmd_data(rc_data),
        .cq_res_valid(wr_res_v_rc), .cq_res_data(ctl_wr_res), .cq_res_addr(ctl_wr_addr),
        .src_valid(r_cs_valid), .src_ready(r_cs_ready), .src_data(r_cs_data), .src_beat(r_cs_beat),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready), .s_axis_tdata(s_axis_tdata),
        .s_axis_tkeep(s_axis_tkeep), .s_axis_tlast(s_axis_tlast), .s_axis_tuser(s_axis_tuser),
        .rec_valid(rx_rec_valid), .rec_n(rx_rec_n), .rec_class(rx_rec_class), .rec_resp(rx_rec_resp),
        .rec_has_seq(rx_rec_has_seq), .rec_seq(rx_rec_seq), .rec_addr(rx_rec_addr),
        .tick_us(tick_us), .watchdog_us(watchdog_us),
        .cnt_drop_nores(rx_drop_nores), .cnt_nores_cycle(rx_nores_cycle),
        .notify(rx_notify), .q_reset(rx_q_reset), .busy(rx_busy)
    );

    // The outside ports have one width. Each split path needs only its
    // own address width internally, including in fault-address FIFOs.
    localparam integer P_MOVE_BITS = SPLIT ? P_ADDR_BITS : ADDR_BITS;
    localparam integer REC_ABITS = CAPS0[AXDZ_CAP_FAULT_DETAIL_BIT] ? P_MOVE_BITS : 0;
    wire [P_MOVE_BITS-1:0] p_araddr, p_awaddr;
    assign m_axi_araddr = {{(ADDR_BITS-P_MOVE_BITS){1'b0}}, p_araddr};
    assign m_axi_awaddr = {{(ADDR_BITS-P_MOVE_BITS){1'b0}}, p_awaddr};

    // ------------------------------------------------------------------
    // read side: SQ fetches (high class) and TX payload reads
    // ------------------------------------------------------------------
    wire          rm_cmd_valid, rm_cmd_ready, rm_res_valid, rm_res_ready;
    wire [159:0]  rm_cmd_data;
    wire [111:0]  rm_res_data;
    wire [1:0]    main_r_ready, main_r_valid, q_r_ready, q_r_valid;
    assign {rf_ready, tf_ready} = SPLIT ? q_r_ready : main_r_ready;
    assign {rd_res_v_rf, rd_res_v_tf} = SPLIT ? q_r_valid : main_r_valid;

    generate
        if (SERIAL_QUEUE != 0) begin : g_direct_rd
            // With separate queue traffic, TX is the only payload reader.
            // The mover already queues commands and returns their tags.
            assign {rm_cmd_valid, rm_cmd_data, tp_ready} = {tp_valid, tp_data, rm_cmd_ready};
            assign {rd_res_v_tp, rd_res} = {rm_res_valid, rm_res_data};
            assign {ra_idle, rm_res_ready} = 2'b11;
            assign {main_r_ready, main_r_valid, rd_res_addr} = 68'd0;
        end else begin : g_arb_rd
            axidmaz_cmd_arb #(
                .N(3), .PRIO(32'd3), .CMD_LOG2(RD_CMD_LOG2), .CHAIN(DRE ? 32'd4 : 32'd0), .ADDR_BITS(REC_ABITS)
            ) u_rarb (
                .clk(clk), .rst_n(mv_rst_n),
                .rq_cmd_valid({tp_valid, !SPLIT && rf_valid, !SPLIT && tf_valid}),
                .rq_cmd_ready({tp_ready, main_r_ready}),
                .rq_cmd_data({tp_data, rf_data, tf_data}),
                .rq_res_valid({rd_res_v_tp, main_r_valid}), .rq_res_ready(3'b111),
                .rq_res_data(rd_res), .rq_res_addr(rd_res_addr),
                .m_cmd_valid(rm_cmd_valid), .m_cmd_ready(rm_cmd_ready), .m_cmd_data(rm_cmd_data),
                .m_res_valid(rm_res_valid), .m_res_ready(rm_res_ready), .m_res_data(rm_res_data),
                .idle(ra_idle)
            );
        end
    endgenerate

    axidmaz_rd_mover #(
        .DW_LOG2(MM_BYTES_LOG2), .ADDR_BITS(P_MOVE_BITS), .MAX_BURST(MAX_BURST),
        .RD_OUTSTANDING(RD_OUTSTANDING), .BUF_LOG2(RD_BUF_LOG2), .CMD_LOG2(RD_CMD_LOG2),
        .NUM_WINDOWS(NUM_WINDOWS), .DRE(DRE ? 1 : 0), .DRE_INTERLEAVE(0), .AXI_IDS(1), .LEN_BITS(RD_LEN_BITS)
    ) u_rd (
        .clk(clk), .rst_n(mv_rst_n),
        .cmd_valid(rm_cmd_valid), .cmd_ready(rm_cmd_ready), .cmd_data(rm_cmd_data),
        .res_valid(rm_res_valid), .res_ready(rm_res_ready), .res_data(rm_res_data),
        .out_valid(o_valid), .out_ready(o_ready), .out_data(o_data), .out_beat(o_beat),
        .out_port(o_port), .out_queue(o_queue), .idle(rm_idle),
        .win_en(win_en), .win_base(win_base), .win_limit(win_limit), .win_read(win_read), .win_queue(win_queue),
        .win_payload(win_payload),
        .m_axi_araddr(p_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arlock(m_axi_arlock), .m_axi_arcache(m_axi_arcache),
        .m_axi_arprot(m_axi_arprot), .m_axi_arqos(m_axi_arqos), .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
    );

    // read beats by QUEUE and PORT
    wire o_q0  = o_queue == 4'd0;
    wire o_ctl = o_port == AXDZ_MV_PORT_CONTROL[1:0];
    assign t_snk_valid = o_valid && o_q0 && !o_ctl;
    assign o_ready     = SPLIT ? t_snk_ready : (o_q0 ? (o_ctl ? t_ctl_ready : t_snk_ready) : r_ctl_ready);

    // ------------------------------------------------------------------
    // write side: CQ publication (high class) and RX payload pieces
    // ------------------------------------------------------------------
    wire          wm_cmd_valid, wm_cmd_ready, wm_res_valid, wm_res_ready;
    wire [159:0]  wm_cmd_data;
    wire [111:0]  wm_res_data;
    wire [1:0]    w_port;
    wire [3:0]    w_queue;
    wire          w_drop;
    wire [15:0]   w_partial;
    wire          src_valid, src_ready, src_ready_ctl;
    wire [DW-1:0] src_data;
    wire [39:0]   src_beat;
    wire [1:0]    main_w_ready, main_w_valid, q_w_ready, q_w_valid;
    assign {rc_ready, tc_ready} = SPLIT ? q_w_ready : main_w_ready;
    assign {wr_res_v_rc, wr_res_v_tc} = SPLIT ? q_w_valid : main_w_valid;

    generate
        if (SERIAL_QUEUE != 0) begin : g_direct_wr
            // RX is the only payload writer in this profile.
            assign {wm_cmd_valid, wm_cmd_data, rp_ready} = {rp_valid, rp_data, wm_cmd_ready};
            assign {wr_res_v_rp, wr_res} = {wm_res_valid, wm_res_data};
            assign {wa_idle, wm_res_ready} = 2'b11;
            assign {main_w_ready, main_w_valid, wr_res_addr} = 68'd0;
        end else begin : g_arb_wr
            axidmaz_cmd_arb #(
                .N(3), .PRIO(32'd3), .CMD_LOG2(WR_CMD_LOG2), .CHAIN(32'd0), .ADDR_BITS(REC_ABITS)
            ) u_warb (
                .clk(clk), .rst_n(mv_rst_n),
                .rq_cmd_valid({rp_valid, !SPLIT && rc_valid, !SPLIT && tc_valid}),
                .rq_cmd_ready({rp_ready, main_w_ready}),
                .rq_cmd_data({rp_data, rc_data, tc_data}),
                .rq_res_valid({wr_res_v_rp, main_w_valid}), .rq_res_ready(3'b111),
                .rq_res_data(wr_res), .rq_res_addr(wr_res_addr),
                .m_cmd_valid(wm_cmd_valid), .m_cmd_ready(wm_cmd_ready), .m_cmd_data(wm_cmd_data),
                .m_res_valid(wm_res_valid), .m_res_ready(wm_res_ready), .m_res_data(wm_res_data),
                .idle(wa_idle)
            );
        end
    endgenerate

    // the write mover's source by QUEUE and PORT
    wire w_q0  = w_queue == 4'd0;
    wire w_ctl = w_port == AXDZ_MV_PORT_CONTROL[1:0];
    assign src_valid   = SPLIT ? r_st_valid : (w_q0 ? t_src_valid : w_ctl ? r_cs_valid : r_st_valid);
    assign src_data    = SPLIT ? r_st_data  : (w_q0 ? t_src_data  : w_ctl ? r_cs_data  : r_st_data);
    assign src_beat    = SPLIT ? r_st_beat  : (w_q0 ? t_src_beat  : w_ctl ? r_cs_beat  : r_st_beat);
    assign r_st_ready  = src_ready && (SPLIT || (!w_q0 && !w_ctl));

    axidmaz_wr_mover #(
        .DW_LOG2(MM_BYTES_LOG2), .ADDR_BITS(P_MOVE_BITS), .MAX_BURST(MAX_BURST),
        .WR_OUTSTANDING(WR_OUTSTANDING), .BUF_LOG2(WR_BUF_LOG2), .CMD_LOG2(WR_CMD_LOG2),
        .NUM_WINDOWS(NUM_WINDOWS), .DRE(DRE ? 1 : 0), .DRE_SOURCE_SPLIT(RX_SPILL ? 1 : 0), .DRE_SPLIT_QUEUE(1),
        .AXI_IDS(1), .LEN_BITS(WR_LEN_BITS)
    ) u_wr (
        .clk(clk), .rst_n(mv_rst_n),
        .cmd_valid(wm_cmd_valid), .cmd_ready(wm_cmd_ready), .cmd_data(wm_cmd_data),
        .res_valid(wm_res_valid), .res_ready(wm_res_ready), .res_data(wm_res_data),
        .src_valid(src_valid), .src_ready(src_ready), .src_ready_ctl(src_ready_ctl), .src_data(src_data), .src_beat(src_beat),
        .src_port(w_port), .src_queue(w_queue), .src_drop(w_drop), .src_partial(w_partial),
        .flush({14'd0, rx_discard_src, 1'b0}), .idle(wm_idle),
        .win_en(win_en), .win_base(win_base), .win_limit(win_limit), .win_write(win_write), .win_queue(win_queue),
        .win_payload(win_payload),
        .m_axi_awaddr(p_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache),
        .m_axi_awprot(m_axi_awprot), .m_axi_awqos(m_axi_awqos), .m_axi_awvalid(m_axi_awvalid),
        .m_axi_awready(m_axi_awready), .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb),
        .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready)
    );

    generate
        if (SHARED_STORE != 0) begin : g_sq_store
            wire [31:0] control = sq_checked_entry[AXDZ_PKT_SQ_CONTROL_OFF*8 +: 32];
            wire [31:0] metadata = CAPS0[AXDZ_CAP_TX_METADATA_BIT] ? sq_checked_entry[AXDZ_PKT_SQ_METADATA_OFF*8 +: 32] : 32'd0;
            wire [138:0] record = {sq_checked_class, control[AXDZ_PKT_SQ_CONTROL_NOTIFY_LSB],
                                   control[AXDZ_PKT_SQ_CONTROL_EOP_LSB], control[AXDZ_PKT_SQ_CONTROL_SOP_LSB],
                                   metadata, sq_checked_entry[AXDZ_PKT_SQ_COOKIE_OFF*8 +: 32],
                                   sq_checked_entry[AXDZ_PKT_SQ_LENGTH_OFF*8 +: 32],
                                   sq_checked_entry[AXDZ_PKT_SQ_SRC_ADDR_OFF*8 +: 32]};
            axidmaz_sq_store #(.DEPTH_LOG2(ENT_LOG2)) u_store (
                .clk(clk), .rst_n(mv_rst_n), .push(sq_store_push), .din(record), .full(sq_store_full),
                .pop(sq_store_pop), .valid(sq_store_valid), .dout(sq_store_heads)
            );
            wire unused_control = &{1'b0, control};
        end else begin : g_local_store
            assign {sq_store_full, sq_store_valid, sq_store_heads} = 282'd0;
            wire unused_shared_store = &{1'b0, sq_store_push, sq_store_pop};
        end
    endgenerate

    generate
        if (SHARED_CHECK != 0) begin : g_shared_sq
            wire tx_clear = !(tx_state == AXDZ_QSTATE_RUNNING[2:0] || tx_state == AXDZ_QSTATE_STOPPING[2:0] || tx_state == S_FLT);
            axidmaz_sq_serial #(
                .MAX_LEN(MAX_LEN), .MAX_GATHER(MAX_GATHER), .RING_LOG2_MAX(RING_LOG2_MAX),
                .DRE(DRE ? 1 : 0), .META(CAPS0[AXDZ_CAP_TX_METADATA_BIT] ? 1 : 0)
            ) u_sq (
                .clk(clk), .rst_n(mv_rst_n), .beat_valid(m_axi_q_rvalid && m_axi_q_rready),
                .beat_rx(sq_beat_rx), .beat_data(m_axi_q_rdata[31:0]), .beat_error(m_axi_q_rresp[1]),
                .arrive(sq_arrive), .entry_error(sq_error), .check_request(sq_request), .tx_clear(tx_clear),
                .tx_max_packet(tx_check_max_packet), .tx_sq_log2(tx_check_sq_log2), .tx_cq_log2(tx_check_cq_log2),
                .rx_spill(rx_check_spill), .rx_offset(rx_check_offset),
                .checked_valid(sq_checked_valid), .checked_entry(sq_checked_entry),
                .checked_class(sq_checked_class), .checked_end(sq_checked_end)
            );
        end else begin : g_local_sq
            assign {sq_arrive, sq_error, sq_checked_valid, sq_checked_entry, sq_checked_class, sq_checked_end} = 270'd0;
            wire unused_shared_sq = &{1'b0, sq_request, sq_beat_rx, tx_check_max_packet,
                                      tx_check_sq_log2, tx_check_cq_log2, rx_check_spill, rx_check_offset};
        end
    endgenerate

    generate
        if (SERIAL_QUEUE != 0) begin : g_aligned_queue
            wire [31:0] araddr, awaddr;
            wire [1:0] rd_lane, wr_lane, rd_resp, wr_resp, wr_kind;
            wire [1:0] rd_kind;
            wire [3:0] unused_rd_word;
            wire rd_last, unused_rd_last_cmd, unused_rd_bready;

            // Aligned SQ entries, CQ entries and status records can move
            // directly between the queues and their dedicated AXI bus.
            assign m_axi_q_araddr = {{(ADDR_BITS-32){1'b0}}, araddr};
            assign m_axi_q_awaddr = {{(ADDR_BITS-32){1'b0}}, awaddr};
            assign m_axi_q_arsize = 3'd2;
            assign m_axi_q_awsize = 3'd2;
            assign m_axi_q_arburst = 2'b01;
            assign m_axi_q_awburst = 2'b01;
            assign m_axi_q_arlock = 1'b0;
            assign m_axi_q_awlock = 1'b0;
            assign m_axi_q_wstrb = 4'hf;
            assign sq_beat_rx = rd_lane[1];

            assign {r_ctl_valid, t_ctl_valid} = rd_lane & {2{m_axi_q_rvalid}};
            assign m_axi_q_rready = |(rd_lane & {r_ctl_ready, t_ctl_ready});
            assign q_o_data = m_axi_q_rdata;
            assign q_o_beat = ({39'd0, m_axi_q_rresp[1]} << AXDZ_MV_BEAT_ERR_LSB) | 40'd4;
            assign q_rd_res = {110'd0, rd_resp};
            assign q_wr_res = ({110'd0, wr_kind} << AXDZ_MV_RESULT_TAG_LSB) | {110'd0, wr_resp};
            assign {q_rd_res_addr, q_wr_res_addr} = 128'd0;
            assign {q_ra_idle, q_wa_idle} = 2'b11;

            assign {r_cs_ready, t_src_ready} = wr_lane & {2{m_axi_q_wready}};
            assign m_axi_q_wvalid = |(wr_lane & {r_cs_valid, t_src_valid});

            // Only one writer can own W. Decode its current word for both
            // sources here. Status is a 64-byte record with four data words.
            localparam [1:0] KIND_STATUS = 2'd2;
            wire [3:0] write_word = wr_kind != KIND_STATUS ? {1'b0, cq_word[2:0]}
                                  : (cq_word[3:2] == 2'b00 ? {2'b10, cq_word[1:0]} : 4'd15);
            // The cookie is immutable from accepting a validated SQ entry
            // through writing the first word of its CQ record. Each partition
            // covers queued SQ entries, scheduler slots and the completion FIFO.
            // An extra SQ buffer covers validation already in flight when a
            // publication fault starts discarding younger work.
            localparam integer COOKIE_SCHED = SEG_LOG2 > RPKT_LOG2 ? SEG_LOG2 : RPKT_LOG2;
            localparam integer COOKIE_SPAN = (2 << ENT_LOG2) + (1 << COOKIE_SCHED) + (1 << CPL_LOG2);
            localparam integer COOKIE_BITS = $clog2(COOKIE_SPAN);
            // The two banks together fit one 18-Kibit RAM in this geometry.
            localparam integer STORED_COOKIE = SHARED_STORE != 0 && COOKIE_BITS <= 8;
            wire [31:0] record_cookie;
            if (STORED_COOKIE != 0) begin : g_cookies
                wire wr_rx = rx_validated_cursor[32];
                wire [COOKIE_BITS-1:0] wr_slot = wr_rx ? rx_validated_cursor[COOKIE_BITS-1:0]
                                                      : tx_validated_cursor[COOKIE_BITS-1:0];
                wire take_cmd = |q_w_ready;
                wire take_word = m_axi_q_wvalid && m_axi_q_wready && write_word == 0;
                wire rd_rx = take_cmd ? q_w_ready[1] : wr_lane[1];
                wire [COOKIE_BITS-1:0] first = q_w_ready[1] ? rx_cq_record[32 +: COOKIE_BITS]
                                                           : tx_cq_record[32 +: COOKIE_BITS];
                reg [COOKIE_BITS-1:0] next_slot;
                wire [COOKIE_BITS-1:0] rd_slot = take_cmd ? first : next_slot;
                (* ram_style = "block" *) reg [31:0] cookies [0:(2 << COOKIE_BITS)-1];
                reg [31:0] data;
                always @(posedge clk) begin
                    if (rx_validated_cursor[32] || tx_validated_cursor[32])
                        cookies[{wr_rx, wr_slot}] <= sq_checked_entry[AXDZ_PKT_SQ_COOKIE_OFF*8 +: 32];
                    // A grant precedes the first W beat. After the cookie
                    // handshakes there are seven more words before the next.
                    if (take_cmd || take_word) begin
                        next_slot <= rd_slot + 1'b1;
                        data <= cookies[{rd_rx, rd_slot}];
                    end
                end
                assign record_cookie = data;
`ifndef SYNTHESIS
                wire [31:0] reference = wr_lane[1] ? rx_cq_record[31:0] : tx_cq_record[31:0];
                wire [31:0] age = wr_lane[1] ? rx_validated_cursor[31:0] - rx_cq_record[63:32]
                                             : tx_validated_cursor[31:0] - tx_cq_record[63:32];
                always @(posedge clk) if (rst_n && m_axi_q_wvalid && write_word == 0) begin
                    if (data !== reference)
                        $error("core: immutable cookie differs from scheduler completion");
                    if (age == 0 || age > (32'd1 << COOKIE_BITS))
                        $error("core: live completion cookie exceeds retained depth");
                end
`endif
            end else begin : g_local_cookie
                assign record_cookie = 32'd0;
            end
            wire [31:0] source_word [0:11];
            genvar w;
            for (w = 0; w < 12; w = w + 1) begin : g_source_word
                localparam [3:0] WORD = w;
                wire use_tx = wr_lane[0] && write_word == WORD;
                wire use_rx = wr_lane[1] && write_word == WORD;
                if (w == 0 && STORED_COOKIE != 0) begin : g_cookie
                    assign source_word[w] = record_cookie & {32{use_tx || use_rx}};
                end else begin : g_fields
                    assign source_word[w] = (tx_cq_record[32*w +: 32] & {32{use_tx}})
                                          | (rx_cq_record[32*w +: 32] & {32{use_rx}});
                end
            end
            reg [31:0] write_data;
            integer word_num;
            always @* begin
                write_data = 32'd0;
                for (word_num = 0; word_num < 12; word_num = word_num + 1)
                    write_data = write_data | source_word[word_num];
            end
            assign m_axi_q_wdata = write_data;

            axidmaz_q_mover #(.BATCH_LOG2(FETCH_LOG2)) u_rd (
                .clk(clk), .rst_n(mv_rst_n),
                .cmd_valid({rf_valid, tf_valid}), .cmd_ready(q_r_ready), .cmd_tx(tf_data), .cmd_rx(rf_data),
                .res_valid(q_r_valid), .res_resp(rd_resp), .res_kind(rd_kind), .idle(q_rm_idle),
                .axaddr(araddr), .axlen(m_axi_q_arlen), .axcache(m_axi_q_arcache), .axprot(m_axi_q_arprot),
                .axqos(m_axi_q_arqos), .axvalid(m_axi_q_arvalid), .axready(m_axi_q_arready),
                .lane(rd_lane), .step(m_axi_q_rvalid && m_axi_q_rready), .last(rd_last),
                .word_index(unused_rd_word), .command_last(unused_rd_last_cmd),
                .rresp(m_axi_q_rresp), .rlast(m_axi_q_rlast),
                .bvalid(1'b0), .bready(unused_rd_bready), .bresp(2'd0)
            );
            // The status record needs two 32-byte records even when the CQ
            // batch contains only one record.
            axidmaz_q_mover #(.WRITE(1), .BATCH_LOG2(BATCH_LOG2 < 1 ? 1 : BATCH_LOG2)) u_wr (
                .clk(clk), .rst_n(mv_rst_n),
                .cmd_valid({rc_valid, tc_valid}), .cmd_ready(q_w_ready), .cmd_tx(tc_data), .cmd_rx(rc_data),
                .res_valid(q_w_valid), .res_resp(wr_resp), .res_kind(wr_kind), .idle(q_wm_idle),
                .axaddr(awaddr), .axlen(m_axi_q_awlen), .axcache(m_axi_q_awcache), .axprot(m_axi_q_awprot),
                .axqos(m_axi_q_awqos), .axvalid(m_axi_q_awvalid), .axready(m_axi_q_awready),
                .lane(wr_lane), .step(m_axi_q_wvalid && m_axi_q_wready), .last(m_axi_q_wlast),
                .word_index(cq_word), .command_last(cq_last),
                .rresp(2'd0), .rlast(1'b0),
                .bvalid(m_axi_q_bvalid), .bready(m_axi_q_bready), .bresp(m_axi_q_bresp)
            );
            wire unused_q = &{1'b0, rd_kind, rd_last, r_cs_beat, t_src_beat, r_cs_data, t_src_data};
        end else if (SPLIT) begin : g_split
            assign sq_beat_rx = 1'b0;
            assign {cq_word, cq_last} = 5'd0;
            wire unused_shared_cq = &{1'b0, tx_cq_record, rx_cq_record};
            // The queue bus never carries long packets. Size its buffers to
            // the maximum SQ/CQ/status transfer and keep their credits local.
            localparam integer QR_LEN = 32 << FETCH_LOG2;
            localparam integer QW_LEN = (BATCH_LOG2 < 1) ? 64 : 32 << BATCH_LOG2;
            localparam integer QR_WORDS = (QR_LEN + DWB - 1) / DWB;
            localparam integer QW_WORDS = (QW_LEN + DWB - 1 + ((DWB == 64) ? 32 : 0)) / DWB;
            localparam integer QR_BURST = (QR_WORDS < MAX_BURST) ? QR_WORDS : MAX_BURST;
            localparam integer QW_BURST = (QW_WORDS < MAX_BURST) ? QW_WORDS : MAX_BURST;
            localparam integer QR_BUF = (QR_BURST < 2) ? 1 : $clog2(QR_BURST);
            localparam integer QW_BUF = (QW_BURST < 2) ? 1 : $clog2(QW_BURST);
            localparam integer QR_BITS = (FETCH_LOG2 < 2) ? 8 : FETCH_LOG2 + 6;
            localparam integer QW_BITS = (BATCH_LOG2 < 2) ? 8 : BATCH_LOG2 + 6;
            localparam integer QR_CMD = (RD_CMD_LOG2 < 2) ? RD_CMD_LOG2 : 2;
            localparam integer QW_CMD = (WR_CMD_LOG2 < 2) ? WR_CMD_LOG2 : 2;
            localparam integer Q_REC = CAPS0[AXDZ_CAP_FAULT_DETAIL_BIT] ? Q_ADDR_BITS : 0;

            wire qr_valid, qr_ready, qr_res_valid, qr_res_ready;
            wire qw_valid, qw_ready, qw_res_valid, qw_res_ready;
            wire [159:0] qr_cmd, qw_cmd;
            wire [111:0] qr_res, qw_res;
            wire qo_valid, qo_ready, qs_ready, qs_ready_ctl, qs_drop;
            wire [1:0] qo_port, qs_port;
            wire [3:0] qo_queue, qs_queue;
            wire [15:0] qs_partial;
            wire [Q_ADDR_BITS-1:0] qaraddr, qawaddr;
            wire qo_rx = qo_queue == 4'd1;
            wire qs_rx = qs_queue == 4'd1;
            wire qs_control = qs_port == AXDZ_MV_PORT_CONTROL[1:0];

            assign {t_ctl_valid, r_ctl_valid} = {qo_valid && !qo_rx, qo_valid && qo_rx};
            assign qo_ready = qo_rx ? r_ctl_ready : t_ctl_ready;
            assign t_src_ready = qs_ready && qs_control && !qs_rx;
            assign r_cs_ready = qs_ready && qs_control && qs_rx;
            assign m_axi_q_araddr = {{(ADDR_BITS-Q_ADDR_BITS){1'b0}}, qaraddr};
            assign m_axi_q_awaddr = {{(ADDR_BITS-Q_ADDR_BITS){1'b0}}, qawaddr};

            axidmaz_cmd_arb #(.N(2), .CMD_LOG2(QR_CMD), .ADDR_BITS(Q_REC)) u_rarb (
                .clk(clk), .rst_n(mv_rst_n),
                .rq_cmd_valid({rf_valid, tf_valid}), .rq_cmd_ready(q_r_ready),
                .rq_cmd_data({rf_data, tf_data}), .rq_res_valid(q_r_valid), .rq_res_ready(2'b11),
                .rq_res_data(q_rd_res), .rq_res_addr(q_rd_res_addr),
                .m_cmd_valid(qr_valid), .m_cmd_ready(qr_ready), .m_cmd_data(qr_cmd),
                .m_res_valid(qr_res_valid), .m_res_ready(qr_res_ready), .m_res_data(qr_res), .idle(q_ra_idle)
            );
            axidmaz_cmd_arb #(.N(2), .CMD_LOG2(QW_CMD), .ADDR_BITS(Q_REC)) u_warb (
                .clk(clk), .rst_n(mv_rst_n),
                .rq_cmd_valid({rc_valid, tc_valid}), .rq_cmd_ready(q_w_ready),
                .rq_cmd_data({rc_data, tc_data}), .rq_res_valid(q_w_valid), .rq_res_ready(2'b11),
                .rq_res_data(q_wr_res), .rq_res_addr(q_wr_res_addr),
                .m_cmd_valid(qw_valid), .m_cmd_ready(qw_ready), .m_cmd_data(qw_cmd),
                .m_res_valid(qw_res_valid), .m_res_ready(qw_res_ready), .m_res_data(qw_res), .idle(q_wa_idle)
            );
            axidmaz_rd_mover #(
                .DW_LOG2(MM_BYTES_LOG2), .ADDR_BITS(Q_ADDR_BITS), .MAX_BURST(QR_BURST),
                .RD_OUTSTANDING(1), .BUF_LOG2(QR_BUF), .CMD_LOG2(QR_CMD),
                .NUM_WINDOWS(NUM_WINDOWS), .LEN_BITS(QR_BITS)
            ) u_rd (
                .clk(clk), .rst_n(mv_rst_n),
                .cmd_valid(qr_valid), .cmd_ready(qr_ready), .cmd_data(qr_cmd),
                .res_valid(qr_res_valid), .res_ready(qr_res_ready), .res_data(qr_res),
                .out_valid(qo_valid), .out_ready(qo_ready), .out_data(q_o_data), .out_beat(q_o_beat),
                .out_port(qo_port), .out_queue(qo_queue), .idle(q_rm_idle),
                .win_en(win_en), .win_base(win_base), .win_limit(win_limit),
                .win_read(win_read), .win_queue(win_queue), .win_payload(win_payload),
                .m_axi_araddr(qaraddr),
                .m_axi_arlen(m_axi_q_arlen), .m_axi_arsize(m_axi_q_arsize),
                .m_axi_arburst(m_axi_q_arburst), .m_axi_arlock(m_axi_q_arlock),
                .m_axi_arcache(m_axi_q_arcache), .m_axi_arprot(m_axi_q_arprot),
                .m_axi_arqos(m_axi_q_arqos), .m_axi_arvalid(m_axi_q_arvalid),
                .m_axi_arready(m_axi_q_arready), .m_axi_rdata(m_axi_q_rdata),
                .m_axi_rresp(m_axi_q_rresp), .m_axi_rlast(m_axi_q_rlast),
                .m_axi_rvalid(m_axi_q_rvalid), .m_axi_rready(m_axi_q_rready)
            );
            axidmaz_wr_mover #(
                .DW_LOG2(MM_BYTES_LOG2), .ADDR_BITS(Q_ADDR_BITS), .MAX_BURST(QW_BURST),
                .WR_OUTSTANDING(1), .BUF_LOG2(QW_BUF), .CMD_LOG2(QW_CMD),
                .NUM_WINDOWS(NUM_WINDOWS), .LEN_BITS(QW_BITS)
            ) u_wr (
                .clk(clk), .rst_n(mv_rst_n),
                .cmd_valid(qw_valid), .cmd_ready(qw_ready), .cmd_data(qw_cmd),
                .res_valid(qw_res_valid), .res_ready(qw_res_ready), .res_data(qw_res),
                .src_valid(qs_rx ? r_cs_valid : t_src_valid), .src_ready(qs_ready), .src_ready_ctl(qs_ready_ctl),
                .src_data(qs_rx ? r_cs_data : t_src_data), .src_beat(qs_rx ? r_cs_beat : t_src_beat),
                .src_port(qs_port), .src_queue(qs_queue), .src_drop(qs_drop), .src_partial(qs_partial),
                .flush(16'd0), .idle(q_wm_idle),
                .win_en(win_en), .win_base(win_base), .win_limit(win_limit),
                .win_write(win_write), .win_queue(win_queue), .win_payload(win_payload),
                .m_axi_awaddr(qawaddr),
                .m_axi_awlen(m_axi_q_awlen), .m_axi_awsize(m_axi_q_awsize),
                .m_axi_awburst(m_axi_q_awburst), .m_axi_awlock(m_axi_q_awlock),
                .m_axi_awcache(m_axi_q_awcache), .m_axi_awprot(m_axi_q_awprot),
                .m_axi_awqos(m_axi_q_awqos), .m_axi_awvalid(m_axi_q_awvalid),
                .m_axi_awready(m_axi_q_awready), .m_axi_wdata(m_axi_q_wdata),
                .m_axi_wstrb(m_axi_q_wstrb), .m_axi_wlast(m_axi_q_wlast),
                .m_axi_wvalid(m_axi_q_wvalid), .m_axi_wready(m_axi_q_wready),
                .m_axi_bresp(m_axi_q_bresp), .m_axi_bvalid(m_axi_q_bvalid),
                .m_axi_bready(m_axi_q_bready)
            );
            wire unused_q = &{1'b0, qo_port, qs_drop, qs_partial, qs_ready_ctl};
        end else begin : g_merged
            assign sq_beat_rx = 1'b0;
            assign {cq_word, cq_last} = 5'd0;
            wire unused_shared_cq = &{1'b0, tx_cq_record, rx_cq_record};
            assign t_ctl_valid = o_valid && o_q0 && o_ctl;
            assign r_ctl_valid = o_valid && !o_q0;
            assign t_src_ready = w_q0 && src_ready_ctl;
            assign r_cs_ready  = !w_q0 && w_ctl && src_ready_ctl;
            assign {q_ra_idle, q_rm_idle, q_wa_idle, q_wm_idle} = 4'b1111;
            assign {q_r_ready, q_r_valid, q_w_ready, q_w_valid} = 8'd0;
            assign {q_rd_res, q_wr_res} = 224'd0;
            assign {q_rd_res_addr, q_wr_res_addr} = 128'd0;
            assign q_o_data = {DW{1'b0}};
            assign q_o_beat = 40'd0;
            assign m_axi_q_araddr = {ADDR_BITS{1'b0}};
            assign m_axi_q_arlen = 8'd0;
            assign m_axi_q_arsize = 3'd0;
            assign m_axi_q_arburst = 2'd0;
            assign m_axi_q_arlock = 1'b0;
            assign m_axi_q_arcache = 4'd0;
            assign m_axi_q_arprot = 3'd0;
            assign m_axi_q_arqos = 4'd0;
            assign m_axi_q_arvalid = 1'b0;
            assign m_axi_q_rready = 1'b0;
            assign m_axi_q_awaddr = {ADDR_BITS{1'b0}};
            assign m_axi_q_awlen = 8'd0;
            assign m_axi_q_awsize = 3'd0;
            assign m_axi_q_awburst = 2'd0;
            assign m_axi_q_awlock = 1'b0;
            assign m_axi_q_awcache = 4'd0;
            assign m_axi_q_awprot = 3'd0;
            assign m_axi_q_awqos = 4'd0;
            assign m_axi_q_awvalid = 1'b0;
            assign m_axi_q_wdata = {DW{1'b0}};
            assign m_axi_q_wstrb = {DWB{1'b0}};
            assign m_axi_q_wlast = 1'b0;
            assign m_axi_q_wvalid = 1'b0;
            assign m_axi_q_bready = 1'b0;
            wire unused_q = &{1'b0, m_axi_q_arready, m_axi_q_rdata, m_axi_q_rresp, m_axi_q_rlast, m_axi_q_rvalid,
                              m_axi_q_awready, m_axi_q_wready, m_axi_q_bresp, m_axi_q_bvalid};
        end
    endgenerate

    // counter events and notifications are counted inside the queue blocks
    wire unused = &{1'b0, irq_en, tx_notify, tx_q_reset, tx_busy, rx_notify, rx_q_reset, rx_busy,
                    rx_drop_nores, rx_nores_cycle, w_drop, w_partial, src_ready_ctl};

endmodule
