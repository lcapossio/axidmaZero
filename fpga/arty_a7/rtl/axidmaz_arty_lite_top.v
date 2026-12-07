// axidmaZero - Arty A7-100T hardware test top for the lite core
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// axidmaz_arty_lite_core.v (lite core, DMA memory, emacZero on the
// DP83848, loopback, counters) driven by the fcapz JTAG-to-AXI bridge on
// BSCANE2 USER4, so a host runs the lite C driver over the board's
// USB-JTAG (fpga/arty_a7/hw_test_lite.py). Vendor-specific: the bridge
// wrapper instantiates the 7-series BSCANE2 and XPM FIFOs, and an MMCM
// makes the system clock (CLK_MHZ, 100, 125 or 135) and the PHY's 25 MHz
// reference from the board's 100 MHz oscillator.
//
// LED[0] the core's interrupt line, LED[1] PHY out of reset, LED[2] MAC
// mode (else internal loopback), LED[3] heartbeat. BTN0 resets.

`timescale 1ns/1ps

module axidmaz_arty_lite_top #(
    parameter integer DESCRIPTOR_RING = 1,
    parameter integer CLK_MHZ         = 100,     // 100, 125 or 135
    parameter integer OUTSTANDING     = 1        // AXI bursts in flight per direction: 1, 2 or 4
) (
    input  wire       CLK100MHZ,
    input  wire       BTN0,
    output wire [3:0] LED,

    output wire [3:0] ETH_TXD,
    output wire       ETH_TX_EN,
    input  wire       ETH_TX_CLK,
    input  wire [3:0] ETH_RXD,
    input  wire       ETH_RX_DV,
    input  wire       ETH_RXERR,
    input  wire       ETH_RX_CLK,
    input  wire       ETH_CRS,
    input  wire       ETH_COL,
    output wire       ETH_MDC,
    inout  wire       ETH_MDIO,
    output wire       ETH_REF_CLK,
    output wire       ETH_RSTN
);

    // ---- clocks: clk = CLK_MHZ, ref = 25 MHz ----
    // 100, 125: VCO 1000 MHz (/1 x10), clk /10 or /8, ref /40
    // 135:      VCO 675 MHz (/4 x27), clk /5, ref /27
    wire clk, clk_fb, clk_mmcm, ref_mmcm, ref_clk, locked;

    generate
        if (CLK_MHZ != 100 && CLK_MHZ != 125 && CLK_MHZ != 135) begin : gen_bad_clk
            CLK_MHZ_must_be_100_125_or_135 u_bad ();
        end
    endgenerate

    MMCME2_BASE #(
        .CLKIN1_PERIOD    (10.0),
        .DIVCLK_DIVIDE    (CLK_MHZ == 135 ? 4 : 1),
        .CLKFBOUT_MULT_F  (CLK_MHZ == 135 ? 27.0 : 10.0),
        .CLKOUT0_DIVIDE_F (CLK_MHZ == 135 ? 5.0 : CLK_MHZ == 125 ? 8.0 : 10.0),
        .CLKOUT1_DIVIDE   (CLK_MHZ == 135 ? 27 : 40)
    ) u_mmcm (
        .CLKIN1(CLK100MHZ), .CLKFBIN(clk_fb), .CLKFBOUT(clk_fb),
        .CLKOUT0(clk_mmcm), .CLKOUT1(ref_mmcm), .LOCKED(locked),
        .RST(1'b0), .PWRDWN(1'b0),
        .CLKFBOUTB(), .CLKOUT0B(), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6()
    );
    BUFG u_clk_bufg (.I(clk_mmcm), .O(clk));
    BUFG u_ref_bufg (.I(ref_mmcm), .O(ref_clk));

    // the reference forwarded through an output DDR register
    ODDR #(.DDR_CLK_EDGE("SAME_EDGE")) u_ref_oddr (
        .C(ref_clk), .CE(1'b1), .D1(1'b1), .D2(1'b0), .R(1'b0), .S(1'b0), .Q(ETH_REF_CLK)
    );

    // ---- reset: power-on, MMCM lock and BTN0, synchronous release ----
    reg [1:0] btn_sync = 2'b00;
    reg [7:0] por_cnt  = 8'd0;
    reg       rst_n    = 1'b0;

    always @(posedge clk) begin
        btn_sync <= {btn_sync[0], BTN0 || !locked};
        if (btn_sync[1])
            por_cnt <= 8'd0;
        else if (!por_cnt[7])
            por_cnt <= por_cnt + 8'd1;
        rst_n <= por_cnt[7];
    end

    // ---- fcapz JTAG-to-AXI bridge ----
    wire [31:0] awaddr, araddr, wdata, rdata;
    wire [7:0]  awlen, arlen;
    wire [2:0]  awsize, arsize, awprot, arprot;
    wire [1:0]  awburst, arburst, bresp, rresp;
    wire [3:0]  wstrb;
    wire        awvalid, awready, wvalid, wready, wlast, bvalid, bready;
    wire        arvalid, arready, rvalid, rready, rlast;

    fcapz_ejtagaxi_xilinx7 #(
        .ADDR_W(32), .DATA_W(32),
        .FIFO_DEPTH(16), .CMD_FIFO_DEPTH(16), .RESP_FIFO_DEPTH(16),
        .CMD_FIFO_MEMORY_TYPE("distributed"),
        .TIMEOUT(4096), .DEBUG_EN(0)
    ) u_bridge (
        .axi_clk(clk), .axi_rst(!rst_n),
        .m_axi_awaddr(awaddr), .m_axi_awlen(awlen), .m_axi_awsize(awsize),
        .m_axi_awburst(awburst), .m_axi_awvalid(awvalid), .m_axi_awready(awready),
        .m_axi_awprot(awprot),
        .m_axi_wdata(wdata), .m_axi_wstrb(wstrb), .m_axi_wvalid(wvalid),
        .m_axi_wready(wready), .m_axi_wlast(wlast),
        .m_axi_bresp(bresp), .m_axi_bvalid(bvalid), .m_axi_bready(bready),
        .m_axi_araddr(araddr), .m_axi_arlen(arlen), .m_axi_arsize(arsize),
        .m_axi_arburst(arburst), .m_axi_arvalid(arvalid), .m_axi_arready(arready),
        .m_axi_arprot(arprot),
        .m_axi_rdata(rdata), .m_axi_rresp(rresp), .m_axi_rvalid(rvalid),
        .m_axi_rready(rready), .m_axi_rlast(rlast)
    );

    // ---- the harness ----
    wire mdio_i, mdio_o, mdio_oe, irq, mode_mac, phy_rst_n;

    axidmaz_arty_lite_core #(
        .DESCRIPTOR_RING (DESCRIPTOR_RING),
        .OUTSTANDING     (OUTSTANDING),
        .CLK_HZ          (CLK_MHZ * 1_000_000)
    ) u_core (
        .clk(clk), .rst_n(rst_n),
        .s_axi_awaddr(awaddr), .s_axi_awlen(awlen), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast), .s_axi_wvalid(wvalid),
        .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arlen(arlen), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rlast(rlast), .s_axi_rvalid(rvalid),
        .s_axi_rready(rready),
        .mii_txd(ETH_TXD), .mii_tx_en(ETH_TX_EN), .mii_tx_clk(ETH_TX_CLK),
        .mii_rxd(ETH_RXD), .mii_rx_dv(ETH_RX_DV), .mii_rx_er(ETH_RXERR), .mii_rx_clk(ETH_RX_CLK),
        .mii_crs(ETH_CRS), .mii_col(ETH_COL),
        .mdc(ETH_MDC), .mdio_i(mdio_i), .mdio_o(mdio_o), .mdio_oe(mdio_oe),
        .phy_rst_n(phy_rst_n),
        .irq(irq), .mode_mac(mode_mac)
    );

    assign ETH_MDIO    = mdio_oe ? mdio_o : 1'bz;
    assign mdio_i      = ETH_MDIO;
    assign ETH_RSTN    = phy_rst_n;

    reg [25:0] beat = 26'd0;
    always @(posedge clk)
        beat <= beat + 26'd1;

    assign LED = {beat[25], mode_mac, phy_rst_n, irq};

endmodule
