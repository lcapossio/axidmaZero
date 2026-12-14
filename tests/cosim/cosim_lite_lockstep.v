// axidmaZero - lite core lockstep check for the co-simulation
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Runs the lite core under test (axidmaz_lite_core) and a reference copy
// of it from another revision (gold_axidmaz_lite_core: scripts/run_cosim.py
// --gold <ref> exports and renames it) on the same inputs, and stops the
// simulation at the first clock their outputs differ. The ports are the
// lite core's, driven from the core under test, so the co-simulation
// harness runs unchanged (Verilated with --prefix Vaxidmaz_lite_core).
//
// Every handshake signal and the IRQ are compared on every clock; a payload
// only while its VALID is high (an idle bus may carry anything), and WDATA
// only in the byte lanes WSTRB enables.
//
// SCRAMBLE = 1 puts a pseudo-random gate on each CSR channel between the
// harness and both cores (AW, W, B, AR, R independently): AW before W, W
// before AW, both together, and stalled B and R responses, which the
// harness's own CSR accesses never produce. Handshakes stay legal: a gated
// VALID is held by the harness until the gated READY lets it through.
`timescale 1ns / 1ps

module axidmaz_lite_lockstep #(
    parameter integer DESCRIPTOR_RING  = 1,
    parameter integer RING_LOG2        = 8,
    parameter integer DESC_STRIDE_LOG2 = 6,
    parameter integer TX_SLOTS         = 0,
    parameter integer MAX_LEN          = 1518,
    parameter integer RX_CAP_MAX       = 2048,
    parameter integer MAX_BURST        = 16,
    parameter integer RX_FIFO_WORDS    = 0,
    parameter integer RX_DROP          = 0,
    parameter integer OUTSTANDING      = 1,
    parameter [31:0]  CLK_HZ           = 32'd125_000_000,
    parameter [15:0]  IMPL_REV         = 16'd0,
    parameter integer SCRAMBLE         = 0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [15:0] s_axil_awaddr,
    input  wire        s_axil_awvalid,
    output wire        s_axil_awready,
    input  wire [31:0] s_axil_wdata,
    input  wire [3:0]  s_axil_wstrb,
    input  wire        s_axil_wvalid,
    output wire        s_axil_wready,
    output wire [1:0]  s_axil_bresp,
    output wire        s_axil_bvalid,
    input  wire        s_axil_bready,
    input  wire [15:0] s_axil_araddr,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    output wire [31:0] s_axil_rdata,
    output wire [1:0]  s_axil_rresp,
    output wire        s_axil_rvalid,
    input  wire        s_axil_rready,
    output wire        irq,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire [7:0]  m_axis_tdata,
    output wire        m_axis_tlast,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire [7:0]  s_axis_tdata,
    input  wire        s_axis_tlast,
    input  wire        s_axis_tuser,
    output wire [31:0] m_axi_araddr,
    output wire [7:0]  m_axi_arlen,
    output wire [2:0]  m_axi_arsize,
    output wire [1:0]  m_axi_arburst,
    output wire        m_axi_arlock,
    output wire [3:0]  m_axi_arcache,
    output wire [2:0]  m_axi_arprot,
    output wire [3:0]  m_axi_arqos,
    output wire        m_axi_arvalid,
    input  wire        m_axi_arready,
    input  wire [31:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    input  wire        m_axi_rlast,
    input  wire        m_axi_rvalid,
    output wire        m_axi_rready,
    output wire [31:0] m_axi_awaddr,
    output wire [7:0]  m_axi_awlen,
    output wire [2:0]  m_axi_awsize,
    output wire [1:0]  m_axi_awburst,
    output wire        m_axi_awlock,
    output wire [3:0]  m_axi_awcache,
    output wire [2:0]  m_axi_awprot,
    output wire [3:0]  m_axi_awqos,
    output wire        m_axi_awvalid,
    input  wire        m_axi_awready,
    output wire [31:0] m_axi_wdata,
    output wire [3:0]  m_axi_wstrb,
    output wire        m_axi_wlast,
    output wire        m_axi_wvalid,
    input  wire        m_axi_wready,
    input  wire [1:0]  m_axi_bresp,
    input  wire        m_axi_bvalid,
    output wire        m_axi_bready
);
    // ------------------------------------------------------------------
    // CSR gates
    // ------------------------------------------------------------------
    reg [31:0] lfsr;
    always @(posedge clk) begin
        if (!rst_n)
            lfsr <= 32'h1D872B41;
        else
            lfsr <= {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
    end
    // each gate open about half the clocks, from separate taps
    wire g_aw = SCRAMBLE == 0 || lfsr[3];
    wire g_w  = SCRAMBLE == 0 || lfsr[11];
    wire g_b  = SCRAMBLE == 0 || lfsr[17];
    wire g_ar = SCRAMBLE == 0 || lfsr[23];
    wire g_r  = SCRAMBLE == 0 || lfsr[29];

    wire c_awvalid = s_axil_awvalid && g_aw;
    wire c_wvalid  = s_axil_wvalid && g_w;
    wire c_bready  = s_axil_bready && g_b;
    wire c_arvalid = s_axil_arvalid && g_ar;
    wire c_rready  = s_axil_rready && g_r;

    // ------------------------------------------------------------------
    // The two cores
    // ------------------------------------------------------------------
    `define LOCKSTEP_OUTS(p) \
    wire        p``awready, p``wready, p``bvalid, p``arready, p``rvalid, p``irq; \
    wire [1:0]  p``bresp, p``rresp; \
    wire [31:0] p``rdata; \
    wire        p``tvalid, p``tlast, p``s_tready; \
    wire [7:0]  p``tdata; \
    wire [31:0] p``araddr, p``awaddr, p``wdata; \
    wire [7:0]  p``arlen, p``awlen; \
    wire [2:0]  p``arsize, p``arprot, p``awsize, p``awprot; \
    wire [1:0]  p``arburst, p``awburst; \
    wire        p``arlock, p``awlock; \
    wire [3:0]  p``arcache, p``arqos, p``awcache, p``awqos, p``wstrb; \
    wire        p``arvalid, p``rready, p``awvalid, p``wlast, p``wvalid, p``bready;

    `LOCKSTEP_OUTS(n_)
    wire        n_tuser;
    `LOCKSTEP_OUTS(g_)

    `define LOCKSTEP_PORTS(p) \
        .clk(clk), .rst_n(rst_n), \
        .s_axil_awaddr(s_axil_awaddr), .s_axil_awvalid(c_awvalid), .s_axil_awready(p``awready), \
        .s_axil_wdata(s_axil_wdata), .s_axil_wstrb(s_axil_wstrb), .s_axil_wvalid(c_wvalid), .s_axil_wready(p``wready), \
        .s_axil_bresp(p``bresp), .s_axil_bvalid(p``bvalid), .s_axil_bready(c_bready), \
        .s_axil_araddr(s_axil_araddr), .s_axil_arvalid(c_arvalid), .s_axil_arready(p``arready), \
        .s_axil_rdata(p``rdata), .s_axil_rresp(p``rresp), .s_axil_rvalid(p``rvalid), .s_axil_rready(c_rready), \
        .irq(p``irq), \
        .m_axis_tvalid(p``tvalid), .m_axis_tready(m_axis_tready), .m_axis_tdata(p``tdata), .m_axis_tlast(p``tlast), \
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(p``s_tready), .s_axis_tdata(s_axis_tdata), \
        .s_axis_tlast(s_axis_tlast), .s_axis_tuser(s_axis_tuser), \
        .m_axi_araddr(p``araddr), .m_axi_arlen(p``arlen), .m_axi_arsize(p``arsize), .m_axi_arburst(p``arburst), \
        .m_axi_arlock(p``arlock), .m_axi_arcache(p``arcache), .m_axi_arprot(p``arprot), .m_axi_arqos(p``arqos), \
        .m_axi_arvalid(p``arvalid), .m_axi_arready(m_axi_arready), \
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), \
        .m_axi_rready(p``rready), \
        .m_axi_awaddr(p``awaddr), .m_axi_awlen(p``awlen), .m_axi_awsize(p``awsize), .m_axi_awburst(p``awburst), \
        .m_axi_awlock(p``awlock), .m_axi_awcache(p``awcache), .m_axi_awprot(p``awprot), .m_axi_awqos(p``awqos), \
        .m_axi_awvalid(p``awvalid), .m_axi_awready(m_axi_awready), \
        .m_axi_wdata(p``wdata), .m_axi_wstrb(p``wstrb), .m_axi_wlast(p``wlast), .m_axi_wvalid(p``wvalid), \
        .m_axi_wready(m_axi_wready), \
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(p``bready)

    axidmaz_lite_core #(
        .DESCRIPTOR_RING(DESCRIPTOR_RING), .RING_LOG2(RING_LOG2), .DESC_STRIDE_LOG2(DESC_STRIDE_LOG2),
        .TX_SLOTS(TX_SLOTS), .MAX_LEN(MAX_LEN), .RX_CAP_MAX(RX_CAP_MAX), .MAX_BURST(MAX_BURST),
        .RX_FIFO_WORDS(RX_FIFO_WORDS), .RX_DROP(RX_DROP), .OUTSTANDING(OUTSTANDING), .CLK_HZ(CLK_HZ),
        .IMPL_REV(IMPL_REV)
    ) u_new (.s_axis_tkeep(1'b1), .m_axis_tkeep(), .m_axis_tuser(n_tuser), `LOCKSTEP_PORTS(n_));

    gold_axidmaz_lite_core #(
        .DESCRIPTOR_RING(DESCRIPTOR_RING), .RING_LOG2(RING_LOG2), .DESC_STRIDE_LOG2(DESC_STRIDE_LOG2),
        .TX_SLOTS(TX_SLOTS), .MAX_LEN(MAX_LEN), .RX_CAP_MAX(RX_CAP_MAX), .MAX_BURST(MAX_BURST),
        .RX_FIFO_WORDS(RX_FIFO_WORDS), .RX_DROP(RX_DROP), .OUTSTANDING(OUTSTANDING), .CLK_HZ(CLK_HZ),
        .IMPL_REV(IMPL_REV)
    ) u_gold (`LOCKSTEP_PORTS(g_));

    // ------------------------------------------------------------------
    // Outputs: the core under test, through the gates
    // ------------------------------------------------------------------
    assign s_axil_awready = n_awready && g_aw;
    assign s_axil_wready  = n_wready && g_w;
    assign s_axil_bvalid  = n_bvalid && g_b;
    assign s_axil_bresp   = n_bresp;
    assign s_axil_arready = n_arready && g_ar;
    assign s_axil_rvalid  = n_rvalid && g_r;
    assign s_axil_rdata   = n_rdata;
    assign s_axil_rresp   = n_rresp;
    assign irq            = n_irq;
    assign m_axis_tvalid  = n_tvalid;
    assign m_axis_tdata   = n_tdata;
    assign m_axis_tlast   = n_tlast;
    assign s_axis_tready  = n_s_tready;
    assign m_axi_araddr   = n_araddr;
    assign m_axi_arlen    = n_arlen;
    assign m_axi_arsize   = n_arsize;
    assign m_axi_arburst  = n_arburst;
    assign m_axi_arlock   = n_arlock;
    assign m_axi_arcache  = n_arcache;
    assign m_axi_arprot   = n_arprot;
    assign m_axi_arqos    = n_arqos;
    assign m_axi_arvalid  = n_arvalid;
    assign m_axi_rready   = n_rready;
    assign m_axi_awaddr   = n_awaddr;
    assign m_axi_awlen    = n_awlen;
    assign m_axi_awsize   = n_awsize;
    assign m_axi_awburst  = n_awburst;
    assign m_axi_awlock   = n_awlock;
    assign m_axi_awcache  = n_awcache;
    assign m_axi_awprot   = n_awprot;
    assign m_axi_awqos    = n_awqos;
    assign m_axi_awvalid  = n_awvalid;
    assign m_axi_wdata    = n_wdata;
    assign m_axi_wstrb    = n_wstrb;
    assign m_axi_wlast    = n_wlast;
    assign m_axi_wvalid   = n_wvalid;
    assign m_axi_bready   = n_bready;

    // ------------------------------------------------------------------
    // Compare
    // ------------------------------------------------------------------
    wire [31:0] lane = {{8{n_wstrb[3]}}, {8{n_wstrb[2]}}, {8{n_wstrb[1]}}, {8{n_wstrb[0]}}};
    wire hs_diff = {n_awready, n_wready, n_bvalid, n_arready, n_rvalid, n_irq, n_tvalid, n_s_tready,
                    n_arvalid, n_rready, n_awvalid, n_wvalid, n_bready} !=
                   {g_awready, g_wready, g_bvalid, g_arready, g_rvalid, g_irq, g_tvalid, g_s_tready,
                    g_arvalid, g_rready, g_awvalid, g_wvalid, g_bready};
    wire b_diff  = n_bvalid && n_bresp != g_bresp;
    wire r_diff  = n_rvalid && {n_rdata, n_rresp} != {g_rdata, g_rresp};
    // u_new is built without TX_USER, so its TUSER must stay low
    wire t_diff  = n_tvalid && {n_tdata, n_tlast, n_tuser} != {g_tdata, g_tlast, 1'b0};
    wire ar_diff = n_arvalid && {n_araddr, n_arlen, n_arsize, n_arburst, n_arlock, n_arcache, n_arprot, n_arqos} !=
                                {g_araddr, g_arlen, g_arsize, g_arburst, g_arlock, g_arcache, g_arprot, g_arqos};
    wire aw_diff = n_awvalid && {n_awaddr, n_awlen, n_awsize, n_awburst, n_awlock, n_awcache, n_awprot, n_awqos} !=
                                {g_awaddr, g_awlen, g_awsize, g_awburst, g_awlock, g_awcache, g_awprot, g_awqos};
    wire w_diff  = n_wvalid && ({n_wstrb, n_wlast} != {g_wstrb, g_wlast} || (n_wdata & lane) != (g_wdata & lane));

    reg [63:0] cycle;
    always @(posedge clk) begin
        if (!rst_n)
            cycle <= 64'd0;
        else
            cycle <= cycle + 64'd1;
        if (rst_n && (hs_diff || b_diff || r_diff || t_diff || ar_diff || aw_diff || w_diff))
            $fatal(1, "LOCKSTEP MISMATCH at clock %0d after reset: hs %b b %b r %b t %b ar %b aw %b w %b",
                   cycle, hs_diff, b_diff, r_diff, t_diff, ar_diff, aw_diff, w_diff);
    end
endmodule
