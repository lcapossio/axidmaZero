// axidmaZero - Arty A7-100T hardware test top
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The harness core (axidmaz_arty_core.v) driven by the fcapz JTAG-to-AXI
// bridge on BSCANE2 USER4, so a host reaches the CSR blocks over the
// board's USB-JTAG. Vendor-specific: the bridge wrapper instantiates the
// 7-series BSCANE2 and XPM FIFOs.
//
// The bridge is an AXI4 master; the core is AXI4-Lite. Only single-beat
// transfers are supported (host axi_read/axi_write, not the block calls,
// which issue bursts); the burst fields are ignored and RLAST is tied to
// RVALID. Address bits above [19:0] are ignored.
//
// LED[3:0] show each instance's GLOBAL_CTRL.IRQ_EN. BTN0 resets.

`timescale 1ns/1ps

module axidmaz_arty_top (
    input  wire       CLK100MHZ,
    input  wire       BTN0,
    output wire [3:0] LED
);

    // ---- reset: power-on and BTN0, synchronous release ----
    reg [1:0] btn_sync = 2'b00;
    reg [7:0] por_cnt  = 8'd0;
    reg       rst_n    = 1'b0;

    always @(posedge CLK100MHZ) begin
        btn_sync <= {btn_sync[0], BTN0};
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
    wire        arvalid, arready, rvalid, rready;

    fcapz_ejtagaxi_xilinx7 #(
        .ADDR_W(32), .DATA_W(32),
        .FIFO_DEPTH(16), .CMD_FIFO_DEPTH(16), .RESP_FIFO_DEPTH(16),
        .CMD_FIFO_MEMORY_TYPE("distributed"),
        .TIMEOUT(4096), .DEBUG_EN(0)
    ) u_bridge (
        .axi_clk(CLK100MHZ), .axi_rst(!rst_n),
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
        .m_axi_rready(rready), .m_axi_rlast(rvalid)
    );

    // ---- CSR blocks, one per reference profile ----
    axidmaz_arty_core u_core (
        .clk(CLK100MHZ), .rst_n(rst_n),
        .s_axil_awaddr(awaddr[19:0]), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
        .s_axil_wdata(wdata), .s_axil_wstrb(wstrb), .s_axil_wvalid(wvalid), .s_axil_wready(wready),
        .s_axil_bresp(bresp), .s_axil_bvalid(bvalid), .s_axil_bready(bready),
        .s_axil_araddr(araddr[19:0]), .s_axil_arvalid(arvalid), .s_axil_arready(arready),
        .s_axil_rdata(rdata), .s_axil_rresp(rresp), .s_axil_rvalid(rvalid), .s_axil_rready(rready),
        .irq_en(LED)
    );

endmodule
