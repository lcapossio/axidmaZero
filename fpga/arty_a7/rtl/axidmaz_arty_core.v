// axidmaZero - Arty A7 hardware test harness: one CSR block per profile
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One axidmaz_mgmt_csr per reference build profile (model build.py
// PROFILES, emitted as AXDZ_PROFILE_* by scripts/gen_abi.py), behind an
// AXI4-Lite decoder with one transaction in flight per direction:
//
//   0x0_0000  minimal       0x1_0000  ethernet
//   0x2_0000  performance   0x3_0000  video
//   0xF_0000  harness status, read-only, one word per instance:
//             [16] irq_en, [15:0] soft_reset pulses seen
//   other     DECERR (writes to the harness window: SLVERR)
//
// AW and W are latched independently, so they may arrive in either order.

`timescale 1ns/1ps
`include "axidmazero_profiles.vh"

module axidmaz_arty_core (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [19:0] s_axil_awaddr,
    input  wire        s_axil_awvalid,
    output wire        s_axil_awready,
    input  wire [31:0] s_axil_wdata,
    input  wire [3:0]  s_axil_wstrb,
    input  wire        s_axil_wvalid,
    output wire        s_axil_wready,
    output reg  [1:0]  s_axil_bresp,
    output reg         s_axil_bvalid,
    input  wire        s_axil_bready,
    input  wire [19:0] s_axil_araddr,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    output reg  [31:0] s_axil_rdata,
    output reg  [1:0]  s_axil_rresp,
    output reg         s_axil_rvalid,
    input  wire        s_axil_rready,

    output wire [3:0]  irq_en
);

    localparam integer N = 4;
    localparam [1:0] OKAY = 2'b00, SLVERR = 2'b10, DECERR = 2'b11;

    // per-instance AXI4-Lite master side
    wire [N-1:0]    m_awvalid, m_awready, m_wvalid, m_wready, m_bvalid, m_bready;
    wire [N-1:0]    m_arvalid, m_arready, m_rvalid, m_rready;
    wire [2*N-1:0]  m_bresp, m_rresp;
    wire [32*N-1:0] m_rdata;
    wire [N-1:0]    soft_reset;

    // ---- write path ----
    reg        aw_have, w_have, wr_busy, m_aw_pend, m_w_pend;
    reg [19:0] aw_addr;
    reg [31:0] w_data;
    reg [3:0]  w_strb;
    wire [3:0] wsel = aw_addr[19:16];
    wire [1:0] wi   = wsel[1:0];
    wire       wsel_csr = wsel[3:2] == 2'b00;    // windows 0..N-1 (N = 4)

    assign s_axil_awready = !aw_have;
    assign s_axil_wready  = !w_have;

    always @(posedge clk) begin
        if (!rst_n) begin
            aw_have <= 1'b0; w_have <= 1'b0; wr_busy <= 1'b0;
            m_aw_pend <= 1'b0; m_w_pend <= 1'b0;
            s_axil_bvalid <= 1'b0; s_axil_bresp <= OKAY;
            aw_addr <= 20'd0; w_data <= 32'd0; w_strb <= 4'd0;
        end else begin
            if (s_axil_awvalid && s_axil_awready) begin
                aw_have <= 1'b1;
                aw_addr <= s_axil_awaddr;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_have <= 1'b1;
                w_data <= s_axil_wdata;
                w_strb <= s_axil_wstrb;
            end
            if (aw_have && w_have && !wr_busy && !s_axil_bvalid) begin
                if (wsel_csr) begin
                    wr_busy   <= 1'b1;
                    m_aw_pend <= 1'b1;
                    m_w_pend  <= 1'b1;
                end else begin
                    s_axil_bvalid <= 1'b1;
                    s_axil_bresp  <= (wsel == 4'hF) ? SLVERR : DECERR;
                end
            end
            if (m_aw_pend && m_awready[wi])
                m_aw_pend <= 1'b0;
            if (m_w_pend && m_wready[wi])
                m_w_pend <= 1'b0;
            if (wr_busy && !m_aw_pend && !m_w_pend && m_bvalid[wi]) begin
                wr_busy       <= 1'b0;
                s_axil_bvalid <= 1'b1;
                s_axil_bresp  <= m_bresp[2*wi +: 2];
            end
            if (s_axil_bvalid && s_axil_bready) begin
                s_axil_bvalid <= 1'b0;
                aw_have <= 1'b0;
                w_have  <= 1'b0;
            end
        end
    end

    // ---- read path ----
    reg        ar_have, rd_busy, m_ar_pend;
    reg [19:0] ar_addr;
    wire [3:0] rsel = ar_addr[19:16];
    wire [1:0] ri   = rsel[1:0];
    wire       rsel_csr = rsel[3:2] == 2'b00;
    reg  [15:0] rst_cnt [0:N-1];
    wire [31:0] status = {15'd0, irq_en[ar_addr[3:2]], rst_cnt[ar_addr[3:2]]};

    assign s_axil_arready = !ar_have;

    always @(posedge clk) begin
        if (!rst_n) begin
            ar_have <= 1'b0; rd_busy <= 1'b0; m_ar_pend <= 1'b0;
            s_axil_rvalid <= 1'b0; s_axil_rresp <= OKAY; s_axil_rdata <= 32'd0;
            ar_addr <= 20'd0;
        end else begin
            if (s_axil_arvalid && s_axil_arready) begin
                ar_have <= 1'b1;
                ar_addr <= s_axil_araddr;
            end
            if (ar_have && !rd_busy && !s_axil_rvalid) begin
                if (rsel_csr) begin
                    rd_busy   <= 1'b1;
                    m_ar_pend <= 1'b1;
                end else begin
                    s_axil_rvalid <= 1'b1;
                    s_axil_rresp  <= (rsel == 4'hF) ? OKAY : DECERR;
                    s_axil_rdata  <= (rsel == 4'hF && ar_addr[15:4] == 12'd0) ? status : 32'd0;
                end
            end
            if (m_ar_pend && m_arready[ri])
                m_ar_pend <= 1'b0;
            if (rd_busy && !m_ar_pend && m_rvalid[ri]) begin
                rd_busy       <= 1'b0;
                s_axil_rvalid <= 1'b1;
                s_axil_rresp  <= m_rresp[2*ri +: 2];
                s_axil_rdata  <= m_rdata[32*ri +: 32];
            end
            if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
                ar_have <= 1'b0;
            end
        end
    end

    // ---- soft_reset pulse counters ----
    integer k;
    always @(posedge clk) begin
        for (k = 0; k < N; k = k + 1)
            if (!rst_n)
                rst_cnt[k] <= 16'd0;
            else if (soft_reset[k])
                rst_cnt[k] <= rst_cnt[k] + 16'd1;
    end

    // queue-port and core outputs this harness does not use
    wire [N-1:0] nc_q_wr_en;
    wire [4*N-1:0] nc_q_wr_q;
    wire [10*N-1:0] nc_q_wr_addr;
    wire [32*N-1:0] nc_q_wr_data;
    wire [4*N-1:0] nc_q_wr_strb;
    wire [4*N-1:0] nc_q_rd_q;
    wire [10*N-1:0] nc_q_rd_addr;
    wire [N-1:0] nc_irq;
    wire [11:0] nc_irq_vector;
    wire [32*N-1:0] nc_watchdog_us;
    wire [64*N-1:0] nc_win_base, nc_win_limit;
    wire [N-1:0] nc_win_en, nc_win_read, nc_win_write, nc_win_queue, nc_win_payload;
    wire unused_nc = &{1'b0, nc_q_wr_en, nc_q_wr_q, nc_q_wr_addr, nc_q_wr_data, nc_q_wr_strb,
                       nc_q_rd_q, nc_q_rd_addr, nc_irq, nc_irq_vector, nc_watchdog_us, nc_win_base, nc_win_limit,
                       nc_win_en, nc_win_read, nc_win_write, nc_win_queue, nc_win_payload};

    // ---- CSR instances ----
    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_sel
            assign m_awvalid[g] = m_aw_pend && wi == g && wsel_csr;
            assign m_wvalid[g]  = m_w_pend && wi == g && wsel_csr;
            assign m_bready[g]  = wr_busy && !m_aw_pend && !m_w_pend && wi == g;
            assign m_arvalid[g] = m_ar_pend && ri == g && rsel_csr;
            assign m_rready[g]  = rd_busy && !m_ar_pend && ri == g;
        end
    endgenerate

`define AXDZ_ARTY_PORTS(I, NQ, VEC)                                                         .clk(clk), .rst_n(rst_n),                                                       .s_axil_awaddr(aw_addr[15:0]), .s_axil_awvalid(m_awvalid[I]),                   .s_axil_awready(m_awready[I]),                                                  .s_axil_wdata(w_data), .s_axil_wstrb(w_strb),                                   .s_axil_wvalid(m_wvalid[I]), .s_axil_wready(m_wready[I]),                       .s_axil_bresp(m_bresp[2*I +: 2]), .s_axil_bvalid(m_bvalid[I]),                  .s_axil_bready(m_bready[I]),                                                    .s_axil_araddr(ar_addr[15:0]), .s_axil_arvalid(m_arvalid[I]),                   .s_axil_arready(m_arready[I]),                                                  .s_axil_rdata(m_rdata[32*I +: 32]), .s_axil_rresp(m_rresp[2*I +: 2]),           .s_axil_rvalid(m_rvalid[I]), .s_axil_rready(m_rready[I]),                       .irq_en(irq_en[I]), .soft_reset(soft_reset[I]), .q_wr_en(nc_q_wr_en[I]), .q_wr_q(nc_q_wr_q[4*I +: 4]), .q_wr_addr(nc_q_wr_addr[10*I +: 10]), .q_wr_data(nc_q_wr_data[32*I +: 32]), .q_wr_strb(nc_q_wr_strb[4*I +: 4]), .q_rd_q(nc_q_rd_q[4*I +: 4]), .q_rd_addr(nc_q_rd_addr[10*I +: 10]), .q_rd_data(32'd0), .q_disabled({NQ{1'b0}}), .reset_busy(1'b0), .any_fault(1'b0), .all_disabled(1'b0), .q_irq({NQ{1'b0}}), .rec_valid({NQ{1'b0}}), .rec_n({3*NQ{1'b0}}), .rec_class({8*NQ{1'b0}}), .rec_resp({2*NQ{1'b0}}), .rec_has_seq({NQ{1'b0}}), .rec_seq({32*NQ{1'b0}}), .rec_addr({64*NQ{1'b0}}), .irq(nc_irq[I]), .watchdog_us(nc_watchdog_us[32*I +: 32]), \
    .win_base(nc_win_base[64*I +: 64]), .win_limit(nc_win_limit[64*I +: 64]), \
    .win_en(nc_win_en[I]), .win_read(nc_win_read[I]), .win_write(nc_win_write[I]), \
    .win_queue(nc_win_queue[I]), .win_payload(nc_win_payload[I]), .irq_vector(VEC)

    axidmaz_mgmt_csr #(`AXDZ_PROFILE_MINIMAL)     u_minimal     (`AXDZ_ARTY_PORTS(0, 2, nc_irq_vector[0]));
    axidmaz_mgmt_csr #(`AXDZ_PROFILE_ETHERNET)    u_ethernet    (`AXDZ_ARTY_PORTS(1, 2, nc_irq_vector[1]));
    axidmaz_mgmt_csr #(`AXDZ_PROFILE_PERFORMANCE) u_performance (`AXDZ_ARTY_PORTS(2, 8, nc_irq_vector[9:2]));
    axidmaz_mgmt_csr #(`AXDZ_PROFILE_VIDEO)       u_video       (`AXDZ_ARTY_PORTS(3, 4, nc_irq_vector[11:10]));

`undef AXDZ_ARTY_PORTS

endmodule
