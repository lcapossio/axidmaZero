// axidmaZero - DE25-Nano (Agilex 5) lite core hardware test top
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The Arty lite harness (fpga/arty_a7/rtl/axidmaz_arty_lite_core.v: the
// lite core, its DMA memory, the internal stream loopback, error injection
// and counters) on the DE25-Nano, driven over the USB-Blaster III through
// fcapz's Intel JTAG-to-AXI bridge (sld_virtual_jtag instance 4), the same
// host test as the Arty (fpga/arty_a7/hw_test_lite.py --board de25).
//
// The board's Ethernet PHY belongs to the HPS, so the harness's MAC is
// left with its MII inputs tied off: run without the MAC test (the
// harness's MODE register stays at internal loopback). The core runs on
// the 50 MHz board clock directly (no PLL).
//
// KEY[0] (active low) resets. LEDR (active low): [0] heartbeat, [1] irq.

`timescale 1ns/1ps
`default_nettype none

module axidmaz_de25_lite_top #(
    parameter integer DESCRIPTOR_RING = 1,
    parameter integer OUTSTANDING     = 1        // AXI bursts in flight per direction: 1, 2 or 4
) (
    input  wire       CLOCK1_50,
    input  wire [1:0] KEY,
    output wire [7:0] LEDR
);

    wire clk = CLOCK1_50;

    // ---- reset: power-on and KEY[0], synchronous release ----
    reg [1:0] key_sync = 2'b00;
    reg [7:0] por_cnt  = 8'd0;
    reg       rst_n    = 1'b0;

    always @(posedge clk) begin
        key_sync <= {key_sync[0], !KEY[0]};
        if (key_sync[1])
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
    wire        dbg_tck, dbg_tck_edge, dbg_axi, dbg_axi_edge;

    fcapz_ejtagaxi_intel #(
        .ADDR_W(32), .DATA_W(32),
        .FIFO_DEPTH(16), .CMD_FIFO_DEPTH(16), .RESP_FIFO_DEPTH(16),
        .CMD_FIFO_MEMORY_TYPE("distributed"),
        .TIMEOUT(4096), .DEBUG_EN(0), .ASYNC_FIFO_IMPL(0),
        .CHAIN(4)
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
        .m_axi_rready(rready), .m_axi_rlast(rlast),
        .debug_tck(dbg_tck), .debug_tck_edge(dbg_tck_edge),
        .debug_axi(dbg_axi), .debug_axi_edge(dbg_axi_edge)
    );

    // ---- the harness (MAC idle: no PHY on the FPGA side) ----
    wire [3:0] mii_txd;
    wire       mii_tx_en, mdc, mdio_o, mdio_oe, phy_rst_n, irq, mode_mac;

    axidmaz_arty_lite_core #(
        .DESCRIPTOR_RING (DESCRIPTOR_RING),
        .OUTSTANDING     (OUTSTANDING),
        .CLK_HZ          (50_000_000)
    ) u_core (
        .clk(clk), .rst_n(rst_n),
        .s_axi_awaddr(awaddr), .s_axi_awlen(awlen), .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast), .s_axi_wvalid(wvalid),
        .s_axi_wready(wready),
        .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_araddr(araddr), .s_axi_arlen(arlen), .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rdata(rdata), .s_axi_rresp(rresp), .s_axi_rlast(rlast), .s_axi_rvalid(rvalid),
        .s_axi_rready(rready),
        .mii_txd(mii_txd), .mii_tx_en(mii_tx_en), .mii_tx_clk(1'b0),
        .mii_rxd(4'd0), .mii_rx_dv(1'b0), .mii_rx_er(1'b0), .mii_rx_clk(1'b0),
        .mii_crs(1'b0), .mii_col(1'b0),
        .mdc(mdc), .mdio_i(1'b1), .mdio_o(mdio_o), .mdio_oe(mdio_oe),
        .phy_rst_n(phy_rst_n),
        .irq(irq), .mode_mac(mode_mac)
    );

    reg [24:0] beat = 25'd0;
    always @(posedge clk)
        beat <= beat + 25'd1;

    assign LEDR = ~{6'd0, irq, beat[24]};

    wire unused_ok = &{1'b0, awsize, arsize, awburst, arburst, awprot, arprot, mii_txd, mii_tx_en, mdc,
                       mdio_o, mdio_oe, phy_rst_n, mode_mac, KEY[1],
                       dbg_tck, dbg_tck_edge, dbg_axi, dbg_axi_edge};

endmodule

`default_nettype wire
