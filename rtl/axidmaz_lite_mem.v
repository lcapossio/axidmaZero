// axidmaZero - lite memory master arbiter
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Merges the TX (requester 0) and RX (requester 1) engines onto one AXI4
// master with 32-bit data and ADDR_BITS-bit addresses (docs/abi_lite.md
// sections 10 and 14): OUTSTANDING read bursts and OUTSTANDING write bursts in flight
// (1, 2 or 4), each owned by one requester from its request to its last
// R beat / its B response.
//
//   - A direction is idle or owned. When idle, the next owner is chosen
//     from the raised requests, round-robin (the other requester first
//     after each burst), and registered; AxVALID is the owner's request
//     from the following clock until the handshake.
//   - A requester holds its request, address and length stable from
//     raising it until its ack (the Ax handshake): AxVALID is never
//     withdrawn.
//   - R and B are always accepted (RREADY = BREADY = 1) and passed to the
//     owner. The owner of the write direction drives W; it may offer W
//     before AW completes.
//   - Fixed attributes: INCR, 4-byte beats, ID 0, AxCACHE = 0b0010, other
//     attributes 0.
//   - OUTSTANDING > 1: the owners of the bursts in flight are queued in
//     grant order. R beats go to the oldest read, B responses to the
//     oldest write; W beats go to the oldest write whose WLAST has not
//     passed (a write is queued when granted, so its W may lead its AW).
//     A grant needs a free entry; the priority turns after every grant.
//     Same ID, so the responses come back in that order. ARVALID is
//     offered on the grant clock itself (the owner registered only if
//     ARREADY is low), so a read costs no idle clock before its AR.
//
// Reset is synchronous, active low.

`timescale 1ns / 1ps

module axidmaz_lite_mem #(
    parameter integer OUTSTANDING = 1,
    parameter integer ADDR_BITS   = 32        // each requester's address, ADDR_HI above bit 31
) (
    input  wire        clk,
    input  wire        rst_n,

    // read requesters (0 TX, 1 RX)
    input  wire [1:0]  rq,
    input  wire [2*ADDR_BITS-1:0] rq_addr, // {RX, TX}
    input  wire [15:0] rq_len,            // beats - 1, {RX, TX}
    output wire [1:0]  rq_ack,
    output wire [1:0]  r_beat,            // an R beat for this requester
    output wire [31:0] r_data,
    output wire [1:0]  r_resp,
    output wire        r_last,

    // write requesters
    input  wire [1:0]  wq,
    input  wire [2*ADDR_BITS-1:0] wq_addr,
    input  wire [15:0] wq_len,
    output wire [1:0]  wq_ack,
    input  wire [1:0]  w_valid,
    input  wire [63:0] w_data,
    input  wire [7:0]  w_strb,
    input  wire [1:0]  w_last,
    output wire [1:0]  w_ready,
    output wire [1:0]  b_done,            // the B response for this requester
    output wire [1:0]  b_resp,

    output wire [ADDR_BITS-1:0] m_axi_araddr,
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

    output wire [ADDR_BITS-1:0] m_axi_awaddr,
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

`include "axidmaz_check.vh"

    generate
        `AXDZ_CHECK(bad_outst, OUTSTANDING != 1 && OUTSTANDING != 2 && OUTSTANDING != 4,
                    "OUTSTANDING must be 1, 2 or 4")
    endgenerate

    generate if (OUTSTANDING == 1) begin : g_one

    // read direction
    reg r_busy, r_own, r_sent, r_pri;
    wire r_pick = (rq[1] && (r_pri || !rq[0]));

    always @(posedge clk) begin
        if (!rst_n) begin
            r_busy <= 1'b0;
            r_own  <= 1'b0;
            r_sent <= 1'b0;
            r_pri  <= 1'b0;
        end else if (!r_busy) begin
            if (|rq) begin
                r_busy <= 1'b1;
                r_own  <= r_pick;
            end
        end else begin
            if (m_axi_arvalid && m_axi_arready)
                r_sent <= 1'b1;
            if (m_axi_rvalid && m_axi_rlast) begin
                r_busy <= 1'b0;
                r_sent <= 1'b0;
                r_pri  <= !r_own;
            end
        end
    end

    assign m_axi_arvalid = r_busy && !r_sent && rq[r_own];
    assign m_axi_araddr  = r_own ? rq_addr[2*ADDR_BITS-1:ADDR_BITS] : rq_addr[ADDR_BITS-1:0];
    assign m_axi_arlen   = r_own ? rq_len[15:8] : rq_len[7:0];
    assign rq_ack        = {2{m_axi_arvalid && m_axi_arready}} & {r_own, !r_own};
    assign r_beat        = {2{m_axi_rvalid}} & {r_own, !r_own};
    assign r_data        = m_axi_rdata;
    assign r_resp        = m_axi_rresp;
    assign r_last        = m_axi_rlast;
    assign m_axi_rready  = 1'b1;

    // write direction
    reg w_busy, w_own, w_sent, w_pri;
    wire w_pick = (wq[1] && (w_pri || !wq[0]));

    always @(posedge clk) begin
        if (!rst_n) begin
            w_busy <= 1'b0;
            w_own  <= 1'b0;
            w_sent <= 1'b0;
            w_pri  <= 1'b0;
        end else if (!w_busy) begin
            if (|wq) begin
                w_busy <= 1'b1;
                w_own  <= w_pick;
            end
        end else begin
            if (m_axi_awvalid && m_axi_awready)
                w_sent <= 1'b1;
            if (m_axi_bvalid) begin
                w_busy <= 1'b0;
                w_sent <= 1'b0;
                w_pri  <= !w_own;
            end
        end
    end

    assign m_axi_awvalid = w_busy && !w_sent && wq[w_own];
    assign m_axi_awaddr  = w_own ? wq_addr[2*ADDR_BITS-1:ADDR_BITS] : wq_addr[ADDR_BITS-1:0];
    assign m_axi_awlen   = w_own ? wq_len[15:8] : wq_len[7:0];
    assign wq_ack        = {2{m_axi_awvalid && m_axi_awready}} & {w_own, !w_own};
    assign m_axi_wvalid  = w_busy && w_valid[w_own];
    assign m_axi_wdata   = w_own ? w_data[63:32] : w_data[31:0];
    assign m_axi_wstrb   = w_own ? w_strb[7:4] : w_strb[3:0];
    assign m_axi_wlast   = w_own ? w_last[1] : w_last[0];
    assign w_ready       = {2{w_busy && m_axi_wready}} & {w_own, !w_own};
    assign b_done        = {2{m_axi_bvalid}} & {w_own, !w_own};
    assign b_resp        = m_axi_bresp;
    assign m_axi_bready  = 1'b1;

    end else begin : g_pipe

    localparam integer QL = (OUTSTANDING == 4) ? 2 : 1;
    localparam [31:0]  O32 = OUTSTANDING;
    localparam [QL:0]  QN = O32[QL:0];

    // read direction: a_pend/a_own the granted request until its AR
    // handshake; r_q the owners of the bursts in flight, oldest at r_rp
    reg          a_pend, a_own, r_pri;
    reg [OUTSTANDING-1:0] r_q;
    reg [QL-1:0] r_wp, r_rp;
    reg [QL:0]   r_cnt;
    wire r_pick = (rq[1] && (r_pri || !rq[0]));
    wire r_new  = !a_pend && |rq && r_cnt != QN;    // AR offered on the request's first clock
    wire r_own  = a_pend ? a_own : r_pick;
    wire ar_hs  = m_axi_arvalid && m_axi_arready;
    wire r_end  = m_axi_rvalid && m_axi_rlast;
    wire r_head = r_q[r_rp];

    always @(posedge clk) begin
        if (!rst_n) begin
            a_pend <= 1'b0;
            a_own  <= 1'b0;
            r_pri  <= 1'b0;
            r_q    <= {OUTSTANDING{1'b0}};
            r_wp   <= {QL{1'b0}};
            r_rp   <= {QL{1'b0}};
            r_cnt  <= {(QL+1){1'b0}};
        end else begin
            if (!a_pend) begin
                if (r_new) begin
                    r_pri <= !r_pick;
                    if (ar_hs) begin
                        r_q[r_wp] <= r_pick;
                        r_wp      <= r_wp + 1'b1;
                    end else begin
                        a_pend <= 1'b1;             // held until accepted
                        a_own  <= r_pick;
                    end
                end
            end else if (ar_hs) begin
                a_pend     <= 1'b0;
                r_q[r_wp]  <= a_own;
                r_wp       <= r_wp + 1'b1;
            end
            if (r_end)
                r_rp <= r_rp + 1'b1;
            r_cnt <= r_cnt + {{QL{1'b0}}, ar_hs} - {{QL{1'b0}}, r_end};
        end
    end

    assign m_axi_arvalid = a_pend ? rq[a_own] : r_new;
    assign m_axi_araddr  = r_own ? rq_addr[2*ADDR_BITS-1:ADDR_BITS] : rq_addr[ADDR_BITS-1:0];
    assign m_axi_arlen   = r_own ? rq_len[15:8] : rq_len[7:0];
    assign rq_ack        = {2{ar_hs}} & {r_own, !r_own};
    assign r_beat        = {2{m_axi_rvalid}} & {r_head, !r_head};
    assign r_data        = m_axi_rdata;
    assign r_resp        = m_axi_rresp;
    assign r_last        = m_axi_rlast;
    assign m_axi_rready  = 1'b1;

    // write direction: w_q the owners in grant order; w_bp the oldest
    // without its B, w_dp the oldest whose WLAST has not passed
    reg          g_pend, g_own, w_pri;
    reg [OUTSTANDING-1:0] w_q;
    reg [QL-1:0] w_wp, w_dp, w_bp;
    reg [QL:0]   w_cnt, d_cnt;
    wire w_pick = (wq[1] && (w_pri || !wq[0]));
    wire aw_hs  = m_axi_awvalid && m_axi_awready;
    wire w_end  = m_axi_wvalid && m_axi_wready && m_axi_wlast;
    wire w_grant = !g_pend && |wq && w_cnt != QN;
    wire d_own  = w_q[w_dp];
    wire d_have = d_cnt != {(QL+1){1'b0}};
    // b_own = w_q[w_bp], kept in a register: the owner of the next B goes
    // straight into the engines' write-fault logic, without the queue mux.
    // Next clock's head is the entry w_bp moves to, or the owner granted
    // into that entry on this clock.
    reg          b_own;
    wire [QL-1:0] w_bp_nx = m_axi_bvalid ? w_bp + 1'b1 : w_bp;
    always @(posedge clk) begin
        if (!rst_n)
            b_own <= 1'b0;
        else
            b_own <= (w_grant && w_wp == w_bp_nx) ? w_pick : w_q[w_bp_nx];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            g_pend <= 1'b0;
            g_own  <= 1'b0;
            w_pri  <= 1'b0;
            w_q    <= {OUTSTANDING{1'b0}};
            w_wp   <= {QL{1'b0}};
            w_dp   <= {QL{1'b0}};
            w_bp   <= {QL{1'b0}};
            w_cnt  <= {(QL+1){1'b0}};
            d_cnt  <= {(QL+1){1'b0}};
        end else begin
            if (w_grant) begin
                g_pend    <= 1'b1;
                g_own     <= w_pick;
                w_pri     <= !w_pick;
                w_q[w_wp] <= w_pick;
                w_wp      <= w_wp + 1'b1;
            end else if (aw_hs) begin
                g_pend <= 1'b0;
            end
            if (w_end)
                w_dp <= w_dp + 1'b1;
            if (m_axi_bvalid)
                w_bp <= w_bp + 1'b1;
            w_cnt <= w_cnt + {{QL{1'b0}}, w_grant} - {{QL{1'b0}}, m_axi_bvalid};
            d_cnt <= d_cnt + {{QL{1'b0}}, w_grant} - {{QL{1'b0}}, w_end};
        end
    end

    assign m_axi_awvalid = g_pend && wq[g_own];
    assign m_axi_awaddr  = g_own ? wq_addr[2*ADDR_BITS-1:ADDR_BITS] : wq_addr[ADDR_BITS-1:0];
    assign m_axi_awlen   = g_own ? wq_len[15:8] : wq_len[7:0];
    assign wq_ack        = {2{aw_hs}} & {g_own, !g_own};
    assign m_axi_wvalid  = d_have && w_valid[d_own];
    assign m_axi_wdata   = d_own ? w_data[63:32] : w_data[31:0];
    assign m_axi_wstrb   = d_own ? w_strb[7:4] : w_strb[3:0];
    assign m_axi_wlast   = d_own ? w_last[1] : w_last[0];
    assign w_ready       = {2{d_have && m_axi_wready}} & {d_own, !d_own};
    assign b_done        = {2{m_axi_bvalid}} & {b_own, !b_own};
    assign b_resp        = m_axi_bresp;
    assign m_axi_bready  = 1'b1;

`ifndef SYNTHESIS
    always @(posedge clk)
        if (rst_n && b_own != w_q[w_bp])
            $error("lite_mem: b_own is not w_q[w_bp]");
`endif

    end endgenerate

    assign m_axi_arsize  = 3'd2;
    assign m_axi_arburst = 2'b01;
    assign m_axi_arlock  = 1'b0;
    assign m_axi_arcache = 4'b0010;
    assign m_axi_arprot  = 3'd0;
    assign m_axi_arqos   = 4'd0;
    assign m_axi_awsize  = 3'd2;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awlock  = 1'b0;
    assign m_axi_awcache = 4'b0010;
    assign m_axi_awprot  = 3'd0;
    assign m_axi_awqos   = 4'd0;

endmodule
