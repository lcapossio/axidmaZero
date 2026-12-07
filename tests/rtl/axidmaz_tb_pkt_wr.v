// axidmaZero - test top: write mover with a packet input port on STREAM queue 0
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The integration a frontend makes: the mover's src_port/src_queue select
// the packet input port for STREAM queue 0 and the test bench's source
// (src_valid/src_data/src_beat) for every other port. The mover's ports
// keep their names, so the write mover bench drives this top unchanged.

`timescale 1ns/1ps

module axidmaz_tb_pkt_wr #(
    parameter integer DW_LOG2        = 3,
    parameter integer ADDR_BITS      = 32,
    parameter integer MAX_BURST      = 16,
    parameter integer WR_OUTSTANDING = 4,
    parameter integer BUF_LOG2       = 6,
    parameter integer CMD_LOG2       = 4,
    parameter integer NUM_WINDOWS    = 0,
    parameter integer DRE            = 0,
    parameter integer AXI_IDS        = 1,
    parameter integer LEN_BITS       = 32,
    parameter integer ST_LOG2        = 0,
    parameter integer RX_OFFSET      = 0,
    // derived, do not override
    parameter integer DW             = 8 << DW_LOG2,
    parameter integer DWB            = 1 << DW_LOG2,
    parameter integer STB            = 1 << ST_LOG2,
    parameter integer NW             = (NUM_WINDOWS > 0) ? NUM_WINDOWS : 1
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  cmd_valid,
    output wire                  cmd_ready,
    input  wire [159:0]          cmd_data,
    output wire                  res_valid,
    input  wire                  res_ready,
    output wire [111:0]          res_data,

    // the bench's source, for every port but STREAM queue 0
    input  wire                  src_valid,
    output wire                  src_ready,
    input  wire [DW-1:0]         src_data,
    input  wire [39:0]           src_beat,
    output wire [1:0]            src_port,
    output wire [3:0]            src_queue,
    output wire                  src_drop,

    input  wire [15:0]           flush,
    output wire                  idle,

    input  wire [NW-1:0]         win_en,
    input  wire [64*NW-1:0]      win_base,
    input  wire [64*NW-1:0]      win_limit,
    input  wire [NW-1:0]         win_write,
    input  wire [NW-1:0]         win_queue,
    input  wire [NW-1:0]         win_payload,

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

    // the packet input port of STREAM queue 0
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    input  wire [8*STB-1:0]      s_axis_tdata,
    input  wire [STB-1:0]        s_axis_tkeep,
    input  wire                  s_axis_tlast,
    input  wire                  s_axis_tuser,
    input  wire [6:0]            rx_offset,
    input  wire                  accept_drop,
    output wire                  drop_valid,
    input  wire                  drop_ready,
    output wire [39:0]           drop_data,
    output wire                  dropping,
    output wire                  resync
);

`include "axidmazero_mover.vh"

    wire          sel = src_port == AXDZ_MV_PORT_STREAM && src_queue == 4'd0;
    wire          pk_valid;
    wire [DW-1:0] pk_data;
    wire [39:0]   pk_beat;
    wire [15:0]   src_partial;

    axidmaz_wr_mover #(
        .DW_LOG2(DW_LOG2), .ADDR_BITS(ADDR_BITS), .MAX_BURST(MAX_BURST), .WR_OUTSTANDING(WR_OUTSTANDING),
        .BUF_LOG2(BUF_LOG2), .CMD_LOG2(CMD_LOG2), .NUM_WINDOWS(NUM_WINDOWS), .DRE(DRE), .AXI_IDS(AXI_IDS),
        .LEN_BITS(LEN_BITS)
    ) u_wr (
        .clk(clk), .rst_n(rst_n),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_data(cmd_data),
        .res_valid(res_valid), .res_ready(res_ready), .res_data(res_data),
        .src_valid(sel ? pk_valid : src_valid), .src_ready(src_ready), .src_ready_ctl(),
        .src_data(sel ? pk_data : src_data), .src_beat(sel ? pk_beat : src_beat),
        .src_port(src_port), .src_queue(src_queue), .src_drop(src_drop), .src_partial(src_partial),
        .flush(flush), .idle(idle),
        .win_en(win_en), .win_base(win_base), .win_limit(win_limit),
        .win_write(win_write), .win_queue(win_queue), .win_payload(win_payload),
        .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache),
        .m_axi_awprot(m_axi_awprot), .m_axi_awqos(m_axi_awqos), .m_axi_awvalid(m_axi_awvalid),
        .m_axi_awready(m_axi_awready), .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb),
        .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready));

    axidmaz_pkt_in #(.ST_LOG2(ST_LOG2), .DW_LOG2(DW_LOG2), .RX_OFFSET(RX_OFFSET)) u_pkt (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready), .s_axis_tdata(s_axis_tdata),
        .s_axis_tkeep(s_axis_tkeep), .s_axis_tlast(s_axis_tlast), .s_axis_tuser(s_axis_tuser),
        .rx_offset(rx_offset), .flush(flush[0]), .src_partial(src_partial[0]), .accept_drop(accept_drop),
        .src_valid(pk_valid), .src_ready(src_ready && sel), .src_data(pk_data), .src_beat(pk_beat),
        .src_drop(src_drop),
        .drop_valid(drop_valid), .drop_ready(drop_ready), .drop_data(drop_data),
        .dropping(dropping), .resync(resync));

endmodule
