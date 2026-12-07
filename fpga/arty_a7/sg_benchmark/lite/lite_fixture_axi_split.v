// axidmaZero - matched-burst Arty BRAM benchmark
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0

module lite_fixture_axi_split (
    input wire clk, rst_n,
    input wire [31:0] s_araddr,
    input wire [7:0] s_arlen,
    input wire [2:0] s_arsize,
    input wire s_arvalid,
    input wire s_rready,
    input wire [31:0] s_awaddr,
    input wire [7:0] s_awlen,
    input wire [2:0] s_awsize,
    input wire s_awvalid,
    input wire [31:0] s_wdata,
    input wire [3:0] s_wstrb,
    input wire s_wlast,
    input wire s_wvalid,
    input wire s_bready,
    output wire s_arready,
    output wire [31:0] s_rdata,
    output wire [1:0] s_rresp,
    output wire s_rlast,
    output wire s_rvalid,
    output wire s_awready,
    output wire s_wready,
    output wire [1:0] s_bresp,
    output wire s_bvalid,
    output wire [31:0] p_araddr,
    output wire [7:0] p_arlen,
    output wire [2:0] p_arsize,
    output wire p_arvalid,
    output wire p_rready,
    output wire [31:0] p_awaddr,
    output wire [7:0] p_awlen,
    output wire [2:0] p_awsize,
    output wire p_awvalid,
    output wire [31:0] p_wdata,
    output wire [3:0] p_wstrb,
    output wire p_wlast,
    output wire p_wvalid,
    output wire p_bready,
    input wire p_arready,
    input wire [31:0] p_rdata,
    input wire [1:0] p_rresp,
    input wire p_rlast,
    input wire p_rvalid,
    input wire p_awready,
    input wire p_wready,
    input wire [1:0] p_bresp,
    input wire p_bvalid,
    output wire [31:0] q_araddr,
    output wire [7:0] q_arlen,
    output wire [2:0] q_arsize,
    output wire q_arvalid,
    output wire q_rready,
    output wire [31:0] q_awaddr,
    output wire [7:0] q_awlen,
    output wire [2:0] q_awsize,
    output wire q_awvalid,
    output wire [31:0] q_wdata,
    output wire [3:0] q_wstrb,
    output wire q_wlast,
    output wire q_wvalid,
    output wire q_bready,
    input wire q_arready,
    input wire [31:0] q_rdata,
    input wire [1:0] q_rresp,
    input wire q_rlast,
    input wire q_rvalid,
    input wire q_awready,
    input wire q_wready,
    input wire [1:0] q_bresp,
    input wire q_bvalid
);
    reg [3:0] r_tags, w_tags;
    reg [2:0] r_put, r_get, w_put, w_get, b_get;
    wire read_pending = r_put != r_get;
    wire write_pending = w_put != w_get;
    wire resp_pending = w_put != b_get;
    wire read_space = (r_put-r_get) != 3'd4;
    wire write_space = (w_put-b_get) != 3'd4;
    wire ar_bank = s_araddr[17], aw_bank = s_awaddr[17];
    wire r_bank = r_tags[r_get[1:0]], w_bank = w_tags[w_get[1:0]];
    wire b_bank = w_tags[b_get[1:0]];

    assign s_arready = read_space && (ar_bank ? p_arready : q_arready);
    assign s_awready = write_space && (aw_bank ? p_awready : q_awready);
    assign s_wready = write_pending && (w_bank ? p_wready : q_wready);
    assign s_rvalid = read_pending && (r_bank ? p_rvalid : q_rvalid);
    assign s_bvalid = resp_pending && (b_bank ? p_bvalid : q_bvalid);
    assign s_rlast = r_bank ? p_rlast : q_rlast;
    assign s_rdata = r_bank ? p_rdata : q_rdata;
    assign s_rresp = r_bank ? p_rresp : q_rresp;
    assign s_bresp = b_bank ? p_bresp : q_bresp;

    always @(posedge clk) begin
        if (!rst_n) begin
            r_put <= 0; r_get <= 0;
            w_put <= 0; w_get <= 0; b_get <= 0;
        end else begin
            if (s_arvalid && s_arready) begin
                r_tags[r_put[1:0]] <= ar_bank;
                r_put <= r_put+1'b1;
            end
            if (s_rvalid && s_rready && s_rlast) r_get <= r_get+1'b1;
            if (s_awvalid && s_awready) begin
                w_tags[w_put[1:0]] <= aw_bank;
                w_put <= w_put+1'b1;
            end
            if (s_wvalid && s_wready && s_wlast) w_get <= w_get+1'b1;
            if (s_bvalid && s_bready) b_get <= b_get+1'b1;
        end
    end
    assign p_araddr = s_araddr;
    assign p_arlen = s_arlen;
    assign p_arsize = s_arsize;
    assign p_awaddr = s_awaddr;
    assign p_awlen = s_awlen;
    assign p_awsize = s_awsize;
    assign p_wdata = s_wdata;
    assign p_wstrb = s_wstrb;
    assign p_wlast = s_wlast;
    assign p_arvalid = read_space && s_arvalid && ar_bank;
    assign p_awvalid = write_space && s_awvalid && aw_bank;
    assign p_wvalid = write_pending && s_wvalid && w_bank;
    assign p_rready = read_pending && s_rready && r_bank;
    assign p_bready = resp_pending && s_bready && b_bank;
    assign q_araddr = s_araddr;
    assign q_arlen = s_arlen;
    assign q_arsize = s_arsize;
    assign q_awaddr = s_awaddr;
    assign q_awlen = s_awlen;
    assign q_awsize = s_awsize;
    assign q_wdata = s_wdata;
    assign q_wstrb = s_wstrb;
    assign q_wlast = s_wlast;
    assign q_arvalid = read_space && s_arvalid && !ar_bank;
    assign q_awvalid = write_space && s_awvalid && !aw_bank;
    assign q_wvalid = write_pending && s_wvalid && !w_bank;
    assign q_rready = read_pending && s_rready && !r_bank;
    assign q_bready = resp_pending && s_bready && !b_bank;
endmodule
