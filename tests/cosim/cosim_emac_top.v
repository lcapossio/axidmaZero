// axidmaZero - co-simulation top: core + emacZero MAC in MII loopback
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The stage-1 core with emacZero's eth_mac_sys (MII) on its streams, the
// MII TX pins looped back to the MII RX pins (one PHY in loopback):
//   queue 0 m_axis -> MAC TX -> MII -> MAC RX -> queue 1 s_axis
// The MAC's terror is the core's s_axis_tuser (BAD_FRAME); TKEEP is 1.
// One AXI4-Lite slave port is steered to the core or the MAC by lite_mac,
// which the harness holds for a whole transaction. The core's streams are
// brought out as taps for the harness to watch. rx_er_inject forces MII
// rx_er while a frame is on the wire (error injection).
// The core parameters come from cosim_core_params.vh (scripts/run_cosim.py).
`default_nettype none

module axidmaz_cosim_emac #(
    parameter integer ADDR_BITS = 40,
    parameter integer CLK_HZ    = 100_000_000
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 mii_clk,        // 25 MHz, both MII directions

    input  wire                 lite_mac,       // 1: the MAC, 0: the core
    input  wire [15:0]          s_axil_awaddr,
    input  wire                 s_axil_awvalid,
    output wire                 s_axil_awready,
    input  wire [31:0]          s_axil_wdata,
    input  wire [3:0]           s_axil_wstrb,
    input  wire                 s_axil_wvalid,
    output wire                 s_axil_wready,
    output wire [1:0]           s_axil_bresp,
    output wire                 s_axil_bvalid,
    input  wire                 s_axil_bready,
    input  wire [15:0]          s_axil_araddr,
    input  wire                 s_axil_arvalid,
    output wire                 s_axil_arready,
    output wire [31:0]          s_axil_rdata,
    output wire [1:0]           s_axil_rresp,
    output wire                 s_axil_rvalid,
    input  wire                 s_axil_rready,

    output wire                 irq,
    output wire                 mac_irq,
    output wire                 stream_rst,
    input  wire                 rx_er_inject,
    output wire                 mii_tx_en,

    // stream taps (read only)
    output wire                 m_axis_tvalid,
    output wire                 m_axis_tready,
    output wire [7:0]           m_axis_tdata,
    output wire [0:0]           m_axis_tkeep,
    output wire                 m_axis_tlast,
    output wire                 m_axis_tuser,
    output wire                 s_axis_tvalid,
    output wire                 s_axis_tready,
    output wire [7:0]           s_axis_tdata,
    output wire                 s_axis_tlast,
    output wire                 s_axis_tuser,

    output wire [ADDR_BITS-1:0] m_axi_araddr,
    output wire [7:0]           m_axi_arlen,
    output wire [2:0]           m_axi_arsize,
    output wire [1:0]           m_axi_arburst,
    output wire                 m_axi_arlock,
    output wire [3:0]           m_axi_arcache,
    output wire [2:0]           m_axi_arprot,
    output wire [3:0]           m_axi_arqos,
    output wire                 m_axi_arvalid,
    input  wire                 m_axi_arready,
    input  wire [63:0]          m_axi_rdata,
    input  wire [1:0]           m_axi_rresp,
    input  wire                 m_axi_rlast,
    input  wire                 m_axi_rvalid,
    output wire                 m_axi_rready,
    output wire [ADDR_BITS-1:0] m_axi_awaddr,
    output wire [7:0]           m_axi_awlen,
    output wire [2:0]           m_axi_awsize,
    output wire [1:0]           m_axi_awburst,
    output wire                 m_axi_awlock,
    output wire [3:0]           m_axi_awcache,
    output wire [2:0]           m_axi_awprot,
    output wire [3:0]           m_axi_awqos,
    output wire                 m_axi_awvalid,
    input  wire                 m_axi_awready,
    output wire [63:0]          m_axi_wdata,
    output wire [7:0]           m_axi_wstrb,
    output wire                 m_axi_wlast,
    output wire                 m_axi_wvalid,
    input  wire                 m_axi_wready,
    input  wire [1:0]           m_axi_bresp,
    input  wire                 m_axi_bvalid,
    output wire                 m_axi_bready
);

    // --- AXI4-Lite steering --------------------------------------------------
    wire        c_awready, c_wready, c_bvalid, c_arready, c_rvalid;
    wire [1:0]  c_bresp, c_rresp;
    wire [31:0] c_rdata;
    wire        e_awready, e_wready, e_bvalid, e_arready, e_rvalid;
    wire [1:0]  e_bresp, e_rresp;
    wire [31:0] e_rdata;

    assign s_axil_awready = lite_mac ? e_awready : c_awready;
    assign s_axil_wready  = lite_mac ? e_wready  : c_wready;
    assign s_axil_bvalid  = lite_mac ? e_bvalid  : c_bvalid;
    assign s_axil_bresp   = lite_mac ? e_bresp   : c_bresp;
    assign s_axil_arready = lite_mac ? e_arready : c_arready;
    assign s_axil_rvalid  = lite_mac ? e_rvalid  : c_rvalid;
    assign s_axil_rresp   = lite_mac ? e_rresp   : c_rresp;
    assign s_axil_rdata   = lite_mac ? e_rdata   : c_rdata;

    // --- the core ------------------------------------------------------------
    wire [7:0] tx_tdata, rx_tdata;
    wire       tx_tvalid, tx_tready, tx_tlast, tx_tuser;
    wire [0:0] tx_tkeep;
    wire       rx_tvalid, rx_tready, rx_tlast, rx_terror;

    axidmaz_core #(
`include "cosim_core_params.vh"
    ) u_core (
        .clk            (clk),
        .rst_n          (rst_n),
        .s_axil_awaddr  (s_axil_awaddr),
        .s_axil_awvalid (s_axil_awvalid && !lite_mac),
        .s_axil_awready (c_awready),
        .s_axil_wdata   (s_axil_wdata),
        .s_axil_wstrb   (s_axil_wstrb),
        .s_axil_wvalid  (s_axil_wvalid && !lite_mac),
        .s_axil_wready  (c_wready),
        .s_axil_bresp   (c_bresp),
        .s_axil_bvalid  (c_bvalid),
        .s_axil_bready  (s_axil_bready && !lite_mac),
        .s_axil_araddr  (s_axil_araddr),
        .s_axil_arvalid (s_axil_arvalid && !lite_mac),
        .s_axil_arready (c_arready),
        .s_axil_rdata   (c_rdata),
        .s_axil_rresp   (c_rresp),
        .s_axil_rvalid  (c_rvalid),
        .s_axil_rready  (s_axil_rready && !lite_mac),
        .irq            (irq),
        .irq_vector     (),
        .stream_rst     (stream_rst),
        .m_axis_tvalid  (tx_tvalid),
        .m_axis_tready  (tx_tready),
        .m_axis_tdata   (tx_tdata),
        .m_axis_tkeep   (tx_tkeep),
        .m_axis_tlast   (tx_tlast),
        .m_axis_tuser   (tx_tuser),
        .s_axis_tvalid  (rx_tvalid),
        .s_axis_tready  (rx_tready),
        .s_axis_tdata   (rx_tdata),
        .s_axis_tkeep   (1'b1),
        .s_axis_tlast   (rx_tlast),
        .s_axis_tuser   (rx_terror),
        .m_axi_araddr   (m_axi_araddr),
        .m_axi_arlen    (m_axi_arlen),
        .m_axi_arsize   (m_axi_arsize),
        .m_axi_arburst  (m_axi_arburst),
        .m_axi_arlock   (m_axi_arlock),
        .m_axi_arcache  (m_axi_arcache),
        .m_axi_arprot   (m_axi_arprot),
        .m_axi_arqos    (m_axi_arqos),
        .m_axi_arvalid  (m_axi_arvalid),
        .m_axi_arready  (m_axi_arready),
        .m_axi_rdata    (m_axi_rdata),
        .m_axi_rresp    (m_axi_rresp),
        .m_axi_rlast    (m_axi_rlast),
        .m_axi_rvalid   (m_axi_rvalid),
        .m_axi_rready   (m_axi_rready),
        .m_axi_awaddr   (m_axi_awaddr),
        .m_axi_awlen    (m_axi_awlen),
        .m_axi_awsize   (m_axi_awsize),
        .m_axi_awburst  (m_axi_awburst),
        .m_axi_awlock   (m_axi_awlock),
        .m_axi_awcache  (m_axi_awcache),
        .m_axi_awprot   (m_axi_awprot),
        .m_axi_awqos    (m_axi_awqos),
        .m_axi_awvalid  (m_axi_awvalid),
        .m_axi_awready  (m_axi_awready),
        .m_axi_wdata    (m_axi_wdata),
        .m_axi_wstrb    (m_axi_wstrb),
        .m_axi_wlast    (m_axi_wlast),
        .m_axi_wvalid   (m_axi_wvalid),
        .m_axi_wready   (m_axi_wready),
        .m_axi_bresp    (m_axi_bresp),
        .m_axi_bvalid   (m_axi_bvalid),
        .m_axi_bready   (m_axi_bready),
        .m_axi_q_araddr(), .m_axi_q_arlen(), .m_axi_q_arsize(),
        .m_axi_q_arburst(), .m_axi_q_arlock(), .m_axi_q_arcache(),
        .m_axi_q_arprot(), .m_axi_q_arqos(), .m_axi_q_arvalid(),
        .m_axi_q_arready(1'b0), .m_axi_q_rdata(64'd0), .m_axi_q_rresp(2'd0),
        .m_axi_q_rlast(1'b0), .m_axi_q_rvalid(1'b0), .m_axi_q_rready(),
        .m_axi_q_awaddr(), .m_axi_q_awlen(), .m_axi_q_awsize(),
        .m_axi_q_awburst(), .m_axi_q_awlock(), .m_axi_q_awcache(),
        .m_axi_q_awprot(), .m_axi_q_awqos(), .m_axi_q_awvalid(),
        .m_axi_q_awready(1'b0), .m_axi_q_wdata(), .m_axi_q_wstrb(),
        .m_axi_q_wlast(), .m_axi_q_wvalid(), .m_axi_q_wready(1'b0),
        .m_axi_q_bresp(2'd0), .m_axi_q_bvalid(1'b0), .m_axi_q_bready()
    );

    // --- the MAC, MII in loopback -------------------------------------------
    wire [3:0] txd;
    wire       tx_en;

    eth_mac_sys #(
        .PHY_INTERFACE ("MII"),
        .MAX_FRAME     (1518),
        .CLK_FREQ_HZ   (CLK_HZ)
    ) u_mac (
        .clk             (clk),
        .rst_n           (rst_n),
        .s_axi_awaddr    (s_axil_awaddr[7:0]),
        .s_axi_awvalid   (s_axil_awvalid && lite_mac),
        .s_axi_awready   (e_awready),
        .s_axi_wdata     (s_axil_wdata),
        .s_axi_wstrb     (s_axil_wstrb),
        .s_axi_wvalid    (s_axil_wvalid && lite_mac),
        .s_axi_wready    (e_wready),
        .s_axi_bresp     (e_bresp),
        .s_axi_bvalid    (e_bvalid),
        .s_axi_bready    (s_axil_bready && lite_mac),
        .s_axi_araddr    (s_axil_araddr[7:0]),
        .s_axi_arvalid   (s_axil_arvalid && lite_mac),
        .s_axi_arready   (e_arready),
        .s_axi_rdata     (e_rdata),
        .s_axi_rresp     (e_rresp),
        .s_axi_rvalid    (e_rvalid),
        .s_axi_rready    (s_axil_rready && lite_mac),
        .s_axis_tdata    (tx_tdata),
        .s_axis_tvalid   (tx_tvalid),
        .s_axis_tready   (tx_tready),
        .s_axis_tlast    (tx_tlast),
        .m_axis_tdata    (rx_tdata),
        .m_axis_tvalid   (rx_tvalid),
        .m_axis_tready   (rx_tready),
        .m_axis_tlast    (rx_tlast),
        .m_axis_terror   (rx_terror),
        .m_axis_tsof     (),
        .mii_txd         (txd),
        .mii_tx_en       (tx_en),
        .mii_tx_clk      (mii_clk),
        .mii_rxd         (txd),
        .mii_rx_dv       (tx_en),
        .mii_rx_er       (tx_en && rx_er_inject),
        .mii_rx_clk      (mii_clk),
        .mii_col         (1'b0),
        .mii_crs         (tx_en),
        .clk_125         (1'b0),
        .clk_125_90      (1'b0),
        .clk_25          (1'b0),
        .clk_2_5         (1'b0),
        .rgmii_txd       (),
        .rgmii_tx_ctl    (),
        .rgmii_txc       (),
        .rgmii_rxd       (4'd0),
        .rgmii_rx_ctl    (1'b0),
        .rgmii_rxc       (1'b0),
        .phy_gmii_txd    (),
        .phy_gmii_tx_en  (),
        .phy_gmii_tx_er  (),
        .phy_gmii_txc    (),
        .phy_gmii_rx_clk (1'b0),
        .phy_gmii_rxd    (8'd0),
        .phy_gmii_rx_dv  (1'b0),
        .phy_gmii_rx_er  (1'b0),
        .mdc             (),
        .mdio_i          (1'b1),
        .mdio_o          (),
        .mdio_oe         (),
        .cfg_ip_addr     (),
        .irq             (mac_irq)
    );

    assign mii_tx_en     = tx_en;
    assign m_axis_tvalid = tx_tvalid;
    assign m_axis_tready = tx_tready;
    assign m_axis_tdata  = tx_tdata;
    assign m_axis_tkeep  = tx_tkeep;
    assign m_axis_tlast  = tx_tlast;
    assign m_axis_tuser  = tx_tuser;
    assign s_axis_tvalid = rx_tvalid;
    assign s_axis_tready = rx_tready;
    assign s_axis_tdata  = rx_tdata;
    assign s_axis_tlast  = rx_tlast;
    assign s_axis_tuser  = rx_terror;

endmodule

`default_nettype wire
