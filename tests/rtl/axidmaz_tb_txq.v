// axidmaZero - test top: one PKT_TX queue block with its movers
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The integration the core makes for one TX queue: axidmaz_txq, a read
// mover behind a two-requester arbiter (SQ fetch in the high class,
// payload), a write mover behind a one-requester arbiter (CQ
// publication). The read mover's beats go to the queue by PORT (CONTROL
// to the SQ fetch, STREAM to the TX buffer); the write mover's source is
// the CQ publisher's CONTROL source. The AXI4 masters and the queue's
// register port, stream output and global reset inputs are the test
// bench's.

`timescale 1ns/1ps

module axidmaz_tb_txq #(
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   P_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,
    parameter integer   ST_BYTES_LOG2 = 0,
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   MAX_GATHER    = 1,
    parameter integer   RING_LOG2_MAX = 4,
    parameter [31:0]    CAPS0         = 32'h0,
    parameter integer   ENT_LOG2      = 4,
    parameter integer   FETCH_LOG2    = 3,
    parameter integer   BUF_LOG2      = 8,
    parameter integer   BPKT_LOG2     = 3,
    parameter integer   SAF           = 0,
    parameter integer   SEG_LOG2      = 4,
    parameter integer   PKT_LOG2      = 4,
    parameter integer   CPL_LOG2      = 4,
    parameter integer   BATCH_LOG2    = 3,
    parameter integer   OUT_LOG2      = 2,
    parameter integer   MAX_BURST     = 16,
    parameter integer   RD_OUTSTANDING = 1,
    parameter integer   RD_BUF_LOG2   = 5,
    parameter integer   RD_CMD_LOG2   = 4,
    parameter integer   RD_LEN_BITS   = 32,
    parameter integer   WR_OUTSTANDING = 1,
    parameter integer   WR_BUF_LOG2   = 5,
    parameter integer   WR_CMD_LOG2   = 4,
    parameter integer   WR_LEN_BITS   = 32,
    // derived, do not override
    parameter integer   ADDR_BITS     = (Q_ADDR_BITS > P_ADDR_BITS) ? Q_ADDR_BITS : P_ADDR_BITS,
    parameter integer   DW            = 8 << MM_BYTES_LOG2,
    parameter integer   DWB           = 1 << MM_BYTES_LOG2,
    parameter integer   STB           = 1 << ST_BYTES_LOG2
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  wr_en,
    input  wire [9:0]            wr_addr,
    input  wire [31:0]           wr_data,
    input  wire [3:0]            wr_strb,
    input  wire [9:0]            rd_addr,
    output wire [31:0]           rd_data,
    output wire                  irq,
    output wire [2:0]            state,

    input  wire                  g_cancel,
    input  wire                  g_done,
    output wire                  g_idle,      // movers and arbiters idle (global reset step 3)
    output wire                  g_quiet,

    output wire                  m_axis_tvalid,
    input  wire                  m_axis_tready,
    output wire [8*STB-1:0]      m_axis_tdata,
    output wire [STB-1:0]        m_axis_tkeep,
    output wire                  m_axis_tlast,
    output wire                  m_axis_tuser,

    output wire                  rec_valid,
    output wire [2:0]            rec_n,
    output wire [7:0]            rec_class,
    output wire [1:0]            rec_resp,
    output wire                  rec_has_seq,
    output wire [31:0]           rec_seq,
    output wire [63:0]           rec_addr,
    input  wire                  tick_us,
    input  wire [31:0]           watchdog_us,
    output wire                  notify,
    output wire                  q_reset,
    output wire                  busy,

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
    output wire                  m_axi_bready
);

    `include "axidmazero_mover.vh"

    // movers are reset at the end of a global reset (step 3)
    wire mv_rst_n = rst_n && !g_done;

    // ------------------------------------------------------------------
    // queue block
    // ------------------------------------------------------------------
    wire          fq_cmd_valid, fq_cmd_ready, fq_res_valid;
    wire [159:0]  fq_cmd_data;
    wire          pq_cmd_valid, pq_cmd_ready, pq_res_valid;
    wire [159:0]  pq_cmd_data;
    wire          cq_cmd_valid, cq_cmd_ready, cq_res_valid;
    wire [159:0]  cq_cmd_data;
    wire [111:0]  rd_res, wr_res;
    wire [63:0]   rd_addr_r, wr_addr_r;   // each result's first failing byte
    wire          ctl_valid, ctl_ready, snk_valid, snk_ready;
    wire          src_valid, src_ready;
    wire [DW-1:0] src_data;
    wire [39:0]   src_beat;

    wire          o_valid;
    wire          o_ready;
    wire [DW-1:0] o_data;
    wire [39:0]   o_beat;
    wire [1:0]    o_port;
    wire [3:0]    o_queue;

    axidmaz_txq #(
        .QUEUE(0), .Q_ADDR_BITS(Q_ADDR_BITS), .P_ADDR_BITS(P_ADDR_BITS), .MM_BYTES_LOG2(MM_BYTES_LOG2),
        .ST_BYTES_LOG2(ST_BYTES_LOG2), .MAX_LEN(MAX_LEN), .MAX_GATHER(MAX_GATHER),
        .RING_LOG2_MAX(RING_LOG2_MAX), .CAPS0(CAPS0), .ENT_LOG2(ENT_LOG2), .FETCH_LOG2(FETCH_LOG2),
        .BUF_LOG2(BUF_LOG2), .BPKT_LOG2(BPKT_LOG2), .SAF(SAF), .SEG_LOG2(SEG_LOG2), .PKT_LOG2(PKT_LOG2),
        .CPL_LOG2(CPL_LOG2), .BATCH_LOG2(BATCH_LOG2), .OUT_LOG2(OUT_LOG2)
    ) u_q (
        .clk(clk), .rst_n(rst_n),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data), .wr_strb(wr_strb),
        .rd_addr(rd_addr), .rd_data(rd_data), .irq(irq), .state(state),
        .shared_bell_legal(1'b0), .doorbell_cursors(),
        .g_cancel(g_cancel), .g_done(g_done), .g_quiet(g_quiet),
        .fq_cmd_valid(fq_cmd_valid), .fq_cmd_ready(fq_cmd_ready), .fq_cmd_data(fq_cmd_data),
        .fq_res_valid(fq_res_valid), .fq_res_data(rd_res), .fq_res_addr(rd_addr_r),
        .pq_cmd_valid(pq_cmd_valid), .pq_cmd_ready(pq_cmd_ready), .pq_cmd_data(pq_cmd_data),
        .pq_res_valid(pq_res_valid), .pq_res_data(rd_res), .pq_res_addr(rd_addr_r),
        .ctl_valid(ctl_valid), .ctl_ready(ctl_ready), .ctl_data(o_data), .ctl_beat(o_beat),
        .snk_valid(snk_valid), .snk_ready(snk_ready), .snk_data(o_data), .snk_beat(o_beat),
        .cq_cmd_valid(cq_cmd_valid), .cq_cmd_ready(cq_cmd_ready), .cq_cmd_data(cq_cmd_data),
        .cq_res_valid(cq_res_valid), .cq_res_data(wr_res), .cq_res_addr(wr_addr_r),
        .src_valid(src_valid), .src_ready(src_ready), .src_data(src_data), .src_beat(src_beat),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tready(m_axis_tready), .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(m_axis_tkeep), .m_axis_tlast(m_axis_tlast), .m_axis_tuser(m_axis_tuser),
        .rec_valid(rec_valid), .rec_n(rec_n), .rec_class(rec_class), .rec_resp(rec_resp),
        .rec_has_seq(rec_has_seq), .rec_seq(rec_seq), .rec_addr(rec_addr),
        .tick_us(tick_us), .watchdog_us(watchdog_us),
        .notify(notify), .q_reset(q_reset), .busy(busy)
    );

    // ------------------------------------------------------------------
    // read side
    // ------------------------------------------------------------------
    wire          rm_cmd_valid, rm_cmd_ready, rm_res_valid, rm_res_ready;
    wire [159:0]  rm_cmd_data;
    wire [111:0]  rm_res_data;
    wire          ra_idle, rm_idle;
    wire [1:0]    rq_res_v;

    axidmaz_cmd_arb #(.N(2), .PRIO(32'd1), .CMD_LOG2(RD_CMD_LOG2), .CHAIN(32'd0), .ADDR_BITS(64)) u_rarb (
        .clk(clk), .rst_n(mv_rst_n),
        .rq_cmd_valid({pq_cmd_valid, fq_cmd_valid}), .rq_cmd_ready({pq_cmd_ready, fq_cmd_ready}),
        .rq_cmd_data({pq_cmd_data, fq_cmd_data}),
        .rq_res_valid(rq_res_v), .rq_res_ready(2'b11), .rq_res_data(rd_res), .rq_res_addr(rd_addr_r),
        .m_cmd_valid(rm_cmd_valid), .m_cmd_ready(rm_cmd_ready), .m_cmd_data(rm_cmd_data),
        .m_res_valid(rm_res_valid), .m_res_ready(rm_res_ready), .m_res_data(rm_res_data),
        .idle(ra_idle)
    );
    assign fq_res_valid = rq_res_v[0];
    assign pq_res_valid = rq_res_v[1];

    axidmaz_rd_mover #(
        .DW_LOG2(MM_BYTES_LOG2), .ADDR_BITS(ADDR_BITS), .MAX_BURST(MAX_BURST),
        .RD_OUTSTANDING(RD_OUTSTANDING), .BUF_LOG2(RD_BUF_LOG2), .CMD_LOG2(RD_CMD_LOG2),
        .NUM_WINDOWS(0), .DRE(0), .AXI_IDS(1), .LEN_BITS(RD_LEN_BITS)
    ) u_rd (
        .clk(clk), .rst_n(mv_rst_n),
        .cmd_valid(rm_cmd_valid), .cmd_ready(rm_cmd_ready), .cmd_data(rm_cmd_data),
        .res_valid(rm_res_valid), .res_ready(rm_res_ready), .res_data(rm_res_data),
        .out_valid(o_valid), .out_ready(o_ready), .out_data(o_data), .out_beat(o_beat),
        .out_port(o_port), .out_queue(o_queue), .idle(rm_idle),
        .win_en(1'b0), .win_base(64'd0), .win_limit(64'd0), .win_read(1'b0), .win_queue(1'b0),
        .win_payload(1'b0),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arlock(m_axi_arlock), .m_axi_arcache(m_axi_arcache),
        .m_axi_arprot(m_axi_arprot), .m_axi_arqos(m_axi_arqos), .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
    );

    // beat routing by PORT (one queue here)
    wire o_ctl = o_port == AXDZ_MV_PORT_CONTROL[1:0];
    assign ctl_valid = o_valid && o_ctl;
    assign snk_valid = o_valid && !o_ctl;
    assign o_ready   = o_ctl ? ctl_ready : snk_ready;

    // ------------------------------------------------------------------
    // write side
    // ------------------------------------------------------------------
    wire          wm_cmd_valid, wm_cmd_ready, wm_res_valid, wm_res_ready;
    wire [159:0]  wm_cmd_data;
    wire [111:0]  wm_res_data;
    wire          wa_idle, wm_idle;
    wire [1:0]    w_port;
    wire [3:0]    w_queue;
    wire          w_drop;

    axidmaz_cmd_arb #(.N(1), .PRIO(32'd1), .CMD_LOG2(WR_CMD_LOG2), .CHAIN(32'd0), .ADDR_BITS(64)) u_warb (
        .clk(clk), .rst_n(mv_rst_n),
        .rq_cmd_valid(cq_cmd_valid), .rq_cmd_ready(cq_cmd_ready), .rq_cmd_data(cq_cmd_data),
        .rq_res_valid(cq_res_valid), .rq_res_ready(1'b1), .rq_res_data(wr_res), .rq_res_addr(wr_addr_r),
        .m_cmd_valid(wm_cmd_valid), .m_cmd_ready(wm_cmd_ready), .m_cmd_data(wm_cmd_data),
        .m_res_valid(wm_res_valid), .m_res_ready(wm_res_ready), .m_res_data(wm_res_data),
        .idle(wa_idle)
    );

    axidmaz_wr_mover #(
        .DW_LOG2(MM_BYTES_LOG2), .ADDR_BITS(ADDR_BITS), .MAX_BURST(MAX_BURST),
        .WR_OUTSTANDING(WR_OUTSTANDING), .BUF_LOG2(WR_BUF_LOG2), .CMD_LOG2(WR_CMD_LOG2),
        .NUM_WINDOWS(0), .DRE(0), .AXI_IDS(1), .LEN_BITS(WR_LEN_BITS)
    ) u_wr (
        .clk(clk), .rst_n(mv_rst_n),
        .cmd_valid(wm_cmd_valid), .cmd_ready(wm_cmd_ready), .cmd_data(wm_cmd_data),
        .res_valid(wm_res_valid), .res_ready(wm_res_ready), .res_data(wm_res_data),
        .src_valid(src_valid), .src_ready(src_ready), .src_ready_ctl(), .src_data(src_data), .src_beat(src_beat),
        .src_port(w_port), .src_queue(w_queue), .src_drop(w_drop), .src_partial(),
        .flush(16'd0), .idle(wm_idle),
        .win_en(1'b0), .win_base(64'd0), .win_limit(64'd0), .win_write(1'b0), .win_queue(1'b0),
        .win_payload(1'b0),
        .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache),
        .m_axi_awprot(m_axi_awprot), .m_axi_awqos(m_axi_awqos), .m_axi_awvalid(m_axi_awvalid),
        .m_axi_awready(m_axi_awready), .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb),
        .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready)
    );

    assign g_idle = ra_idle && rm_idle && wa_idle && wm_idle;

    wire unused = &{1'b0, o_queue, w_port, w_queue, w_drop};

endmodule
