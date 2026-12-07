// axidmaZero - Arty A7 VexRiscv shell: axidmaZero + emacZero (MII)
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The stage-1 core (queue 0 TX, queue 1 RX) with emacZero's eth_mac_sys on
// its streams, for the Arty's DP83848 MII PHY; a block design module
// reference. Same connection as the co-simulation top
// (tests/cosim/cosim_emac_top.v):
//   queue 0 m_axis -> MAC TX;  MAC RX -> queue 1 s_axis
// The MAC's terror is the core's s_axis_tuser (BAD_FRAME); TKEEP is 1. The
// MAC delivers every frame it receives (with passthrough set, errored ones
// too); the core flags them, nothing is dropped in between.
// stream_rst (global reset in progress) resets the MAC with the core's
// streams, so a TX frame cut by the reset never merges with the next one;
// software reprograms the MAC after a global reset.
// The core parameters come from axidmaz_arty_params.vh (build.py, from the
// model's STAGE1 build at 32-bit addresses).
`default_nettype none

module axidmaz_arty_eth #(
    parameter integer CLK_HZ = 100_000_000,
    parameter integer DMA_LOOPBACK = 0
) (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "FREQ_HZ 100000000, ASSOCIATED_BUSIF S_AXI_DMA:S_AXI_MAC:M_AXI, ASSOCIATED_RESET rst_n" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 phy_ref_clk_25 CLK" *)
    (* X_INTERFACE_PARAMETER = "FREQ_HZ 25000000" *)
    input  wire        phy_ref_clk_25,

    // axidmaZero CSRs
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 16" *)
    input  wire [15:0] s_axi_dma_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA AWVALID" *)
    input  wire        s_axi_dma_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA AWREADY" *)
    output wire        s_axi_dma_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA WDATA" *)
    input  wire [31:0] s_axi_dma_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA WSTRB" *)
    input  wire [3:0]  s_axi_dma_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA WVALID" *)
    input  wire        s_axi_dma_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA WREADY" *)
    output wire        s_axi_dma_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA BRESP" *)
    output wire [1:0]  s_axi_dma_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA BVALID" *)
    output wire        s_axi_dma_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA BREADY" *)
    input  wire        s_axi_dma_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA ARADDR" *)
    input  wire [15:0] s_axi_dma_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA ARVALID" *)
    input  wire        s_axi_dma_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA ARREADY" *)
    output wire        s_axi_dma_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA RDATA" *)
    output wire [31:0] s_axi_dma_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA RRESP" *)
    output wire [1:0]  s_axi_dma_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA RVALID" *)
    output wire        s_axi_dma_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_DMA RREADY" *)
    input  wire        s_axi_dma_rready,

    // emacZero CSRs
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 12" *)
    input  wire [11:0] s_axi_mac_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC AWVALID" *)
    input  wire        s_axi_mac_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC AWREADY" *)
    output wire        s_axi_mac_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC WDATA" *)
    input  wire [31:0] s_axi_mac_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC WSTRB" *)
    input  wire [3:0]  s_axi_mac_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC WVALID" *)
    input  wire        s_axi_mac_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC WREADY" *)
    output wire        s_axi_mac_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC BRESP" *)
    output wire [1:0]  s_axi_mac_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC BVALID" *)
    output wire        s_axi_mac_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC BREADY" *)
    input  wire        s_axi_mac_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC ARADDR" *)
    input  wire [11:0] s_axi_mac_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC ARVALID" *)
    input  wire        s_axi_mac_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC ARREADY" *)
    output wire        s_axi_mac_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC RDATA" *)
    output wire [31:0] s_axi_mac_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC RRESP" *)
    output wire [1:0]  s_axi_mac_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC RVALID" *)
    output wire        s_axi_mac_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_MAC RREADY" *)
    input  wire        s_axi_mac_rready,

    // DMA master (DDR)
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4, DATA_WIDTH 64, ADDR_WIDTH 32, ID_WIDTH 0, MAX_BURST_LENGTH 16" *)
    output wire [31:0] m_axi_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWLEN" *)
    output wire [7:0]  m_axi_awlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWSIZE" *)
    output wire [2:0]  m_axi_awsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWBURST" *)
    output wire [1:0]  m_axi_awburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWLOCK" *)
    output wire        m_axi_awlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWCACHE" *)
    output wire [3:0]  m_axi_awcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWPROT" *)
    output wire [2:0]  m_axi_awprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWQOS" *)
    output wire [3:0]  m_axi_awqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWVALID" *)
    output wire        m_axi_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI AWREADY" *)
    input  wire        m_axi_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI WDATA" *)
    output wire [63:0] m_axi_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI WSTRB" *)
    output wire [7:0]  m_axi_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI WLAST" *)
    output wire        m_axi_wlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI WVALID" *)
    output wire        m_axi_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI WREADY" *)
    input  wire        m_axi_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI BRESP" *)
    input  wire [1:0]  m_axi_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI BVALID" *)
    input  wire        m_axi_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI BREADY" *)
    output wire        m_axi_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARADDR" *)
    output wire [31:0] m_axi_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARLEN" *)
    output wire [7:0]  m_axi_arlen,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARSIZE" *)
    output wire [2:0]  m_axi_arsize,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARBURST" *)
    output wire [1:0]  m_axi_arburst,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARLOCK" *)
    output wire        m_axi_arlock,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARCACHE" *)
    output wire [3:0]  m_axi_arcache,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARPROT" *)
    output wire [2:0]  m_axi_arprot,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARQOS" *)
    output wire [3:0]  m_axi_arqos,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARVALID" *)
    output wire        m_axi_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI ARREADY" *)
    input  wire        m_axi_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI RDATA" *)
    input  wire [63:0] m_axi_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI RRESP" *)
    input  wire [1:0]  m_axi_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI RLAST" *)
    input  wire        m_axi_rlast,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI RVALID" *)
    input  wire        m_axi_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 M_AXI RREADY" *)
    output wire        m_axi_rready,

    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq_dma INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire        irq_dma,
    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq_mac INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire        irq_mac,

    // DP83848 MII PHY
    output wire [3:0]  eth_txd,
    output wire        eth_tx_en,
    input  wire        eth_tx_clk,
    input  wire [3:0]  eth_rxd,
    input  wire        eth_rx_dv,
    input  wire        eth_rxerr,
    input  wire        eth_rx_clk,
    input  wire        eth_crs,
    input  wire        eth_col,
    output wire        eth_mdc,
    inout  wire        eth_mdio,
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 eth_ref_clk CLK" *)
    (* X_INTERFACE_PARAMETER = "FREQ_HZ 25000000" *)
    output wire        eth_ref_clk,
    output wire        eth_rstn
);

    // the system reset, registered here once: proc_sys_reset drives one
    // net into thousands of core flops; a local stage lets Vivado
    // replicate it next to its loads
    (* max_fanout = 200 *) reg rst_q;
    always @(posedge clk) rst_q <= rst_n;

    // --- PHY clock and reset -------------------------------------------------
    ddr_output u_ref_clk (
        .clk (phy_ref_clk_25),
        .d1  (1'b1),
        .d2  (1'b0),
        .q   (eth_ref_clk)
    );

    // hold the DP83848 in reset for 200 ms after the clocks run
    localparam [24:0] PHY_RST_CYCLES = CLK_HZ / 5;
    reg [24:0] phy_rst_cnt;
    reg        phy_rst_done;
    always @(posedge clk) begin
        if (!rst_q) begin
            phy_rst_cnt  <= 25'd0;
            phy_rst_done <= 1'b0;
        end else if (phy_rst_cnt < PHY_RST_CYCLES) begin
            phy_rst_cnt <= phy_rst_cnt + 25'd1;
        end else begin
            phy_rst_done <= 1'b1;
        end
    end
    assign eth_rstn = phy_rst_done;

    wire mdio_i, mdio_o, mdio_oe;
    assign eth_mdio = mdio_oe ? mdio_o : 1'bz;
    assign mdio_i   = eth_mdio;

    // --- the core ------------------------------------------------------------
    wire [7:0] tx_tdata, rx_tdata;
    wire       tx_tvalid, tx_tready, tx_tlast;
    wire       rx_tvalid, rx_tready, rx_tlast, rx_terror;
    wire       stream_rst;
    wire [7:0] mac_rx_tdata;
    wire       mac_tx_tready, mac_rx_tvalid, mac_rx_tlast, mac_rx_terror;

    assign tx_tready = DMA_LOOPBACK ? rx_tready : mac_tx_tready;
    assign rx_tvalid = DMA_LOOPBACK ? tx_tvalid : mac_rx_tvalid;
    assign rx_tdata  = DMA_LOOPBACK ? tx_tdata  : mac_rx_tdata;
    assign rx_tlast  = DMA_LOOPBACK ? tx_tlast  : mac_rx_tlast;
    assign rx_terror = !DMA_LOOPBACK && mac_rx_terror;

    axidmaz_core #(
`include "axidmaz_arty_params.vh"
    ) u_core (
        .clk            (clk),
        .rst_n          (rst_q),
        .s_axil_awaddr  (s_axi_dma_awaddr),
        .s_axil_awvalid (s_axi_dma_awvalid),
        .s_axil_awready (s_axi_dma_awready),
        .s_axil_wdata   (s_axi_dma_wdata),
        .s_axil_wstrb   (s_axi_dma_wstrb),
        .s_axil_wvalid  (s_axi_dma_wvalid),
        .s_axil_wready  (s_axi_dma_wready),
        .s_axil_bresp   (s_axi_dma_bresp),
        .s_axil_bvalid  (s_axi_dma_bvalid),
        .s_axil_bready  (s_axi_dma_bready),
        .s_axil_araddr  (s_axi_dma_araddr),
        .s_axil_arvalid (s_axi_dma_arvalid),
        .s_axil_arready (s_axi_dma_arready),
        .s_axil_rdata   (s_axi_dma_rdata),
        .s_axil_rresp   (s_axi_dma_rresp),
        .s_axil_rvalid  (s_axi_dma_rvalid),
        .s_axil_rready  (s_axi_dma_rready),
        .irq            (irq_dma),
        .irq_vector     (),
        .stream_rst     (stream_rst),
        .m_axis_tvalid  (tx_tvalid),
        .m_axis_tready  (tx_tready),
        .m_axis_tdata   (tx_tdata),
        .m_axis_tkeep   (),
        .m_axis_tlast   (tx_tlast),
        .m_axis_tuser   (),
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

    // --- the MAC -------------------------------------------------------------
    // reset with the system and with the core's streams (registered: an
    // asynchronous reset must not see a decode glitch)
    reg mac_rst_n;
    always @(posedge clk or negedge rst_q) begin
        if (!rst_q) mac_rst_n <= 1'b0;
        else        mac_rst_n <= !stream_rst;
    end

    eth_mac_sys #(
        .PHY_INTERFACE ("MII"),
        .MAX_FRAME     (1518),
        .CLK_FREQ_HZ   (CLK_HZ)
    ) u_mac (
        .clk             (clk),
        .rst_n           (mac_rst_n),
        .s_axi_awaddr    (s_axi_mac_awaddr[7:0]),
        .s_axi_awvalid   (s_axi_mac_awvalid),
        .s_axi_awready   (s_axi_mac_awready),
        .s_axi_wdata     (s_axi_mac_wdata),
        .s_axi_wstrb     (s_axi_mac_wstrb),
        .s_axi_wvalid    (s_axi_mac_wvalid),
        .s_axi_wready    (s_axi_mac_wready),
        .s_axi_bresp     (s_axi_mac_bresp),
        .s_axi_bvalid    (s_axi_mac_bvalid),
        .s_axi_bready    (s_axi_mac_bready),
        .s_axi_araddr    (s_axi_mac_araddr[7:0]),
        .s_axi_arvalid   (s_axi_mac_arvalid),
        .s_axi_arready   (s_axi_mac_arready),
        .s_axi_rdata     (s_axi_mac_rdata),
        .s_axi_rresp     (s_axi_mac_rresp),
        .s_axi_rvalid    (s_axi_mac_rvalid),
        .s_axi_rready    (s_axi_mac_rready),
        .s_axis_tdata    (tx_tdata),
        .s_axis_tvalid   (!DMA_LOOPBACK && tx_tvalid),
        .s_axis_tready   (mac_tx_tready),
        .s_axis_tlast    (tx_tlast),
        .m_axis_tdata    (mac_rx_tdata),
        .m_axis_tvalid   (mac_rx_tvalid),
        .m_axis_tready   (!DMA_LOOPBACK && rx_tready),
        .m_axis_tlast    (mac_rx_tlast),
        .m_axis_terror   (mac_rx_terror),
        .m_axis_tsof     (),
        .mii_txd         (eth_txd),
        .mii_tx_en       (eth_tx_en),
        .mii_tx_clk      (eth_tx_clk),
        .mii_rxd         (eth_rxd),
        .mii_rx_dv       (eth_rx_dv),
        .mii_rx_er       (eth_rxerr),
        .mii_rx_clk      (eth_rx_clk),
        .mii_col         (eth_col),
        .mii_crs         (eth_crs),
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
        .mdc             (eth_mdc),
        .mdio_i          (mdio_i),
        .mdio_o          (mdio_o),
        .mdio_oe         (mdio_oe),
        .cfg_ip_addr     (),
        .irq             (irq_mac)
    );

endmodule

`default_nettype wire
