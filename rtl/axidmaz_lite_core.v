// axidmaZero - lite core top
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The lite personality (docs/abi_lite.md): one TX and one RX channel, one
// merged AXI4 memory master (32-bit data; 32-bit addresses, or ADDR_BITS
// up to 64 with each channel's ADDR_HI above bit 31), 8- or 32-bit packet
// streams, one AXI4-Lite CSR slave and one interrupt output.
//
//   - CSR: AW and W are accepted independently; once both are in, the
//     write is applied one clock later (wr_en to the addressed block) and
//     B is returned. AR is registered and the register sampled one clock
//     later. Every response is OKAY; unknown offsets read 0.
//   - 0x000..0x0FF: management registers. 0x8000 + c*0x40: channel c
//     (0 TX, 1 RX).
//   - irq = GLOBAL_CTRL.IRQ_EN and either channel's enabled pending causes.
//   - The 1 us tick for IRQ_COAL.AGE_US counts CLK_HZ / 10^6 clocks.
//
// Build parameters (section 14); TX_SLOTS = 0 and RX_FIFO_WORDS = 0 take
// the defaults (2 slots in the ring tier, 1 in the direct tier; FIFO of
// 2 * MAX_BURST words). OUTSTANDING: AXI read and write bursts in flight
// on the merged master (1, 2 or 4). TX_USER: the TX CONTROL / LEN bit
// TLAST_TUSER drives m_axis_tuser on the TLAST beat (m_axis_tuser stays low
// without it). Reset is synchronous, active low.

`timescale 1ns / 1ps

module axidmaz_lite_core #(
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
    parameter integer ST_BYTES_LOG2    = 0,
    parameter integer PACKET_PREFETCH  = 0,
    parameter integer TX_USER          = 0,
    parameter integer ADDR_BITS        = 32    // 33..64: per-channel ADDR_HI supplies the bits above 31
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
    output reg         s_axil_bvalid,
    input  wire        s_axil_bready,
    input  wire [15:0] s_axil_araddr,
    input  wire        s_axil_arvalid,
    output wire        s_axil_arready,
    output reg  [31:0] s_axil_rdata,
    output wire [1:0]  s_axil_rresp,
    output reg         s_axil_rvalid,
    input  wire        s_axil_rready,

    output wire        irq,

    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire [(8 << ST_BYTES_LOG2)-1:0] m_axis_tdata,
    output wire        m_axis_tlast,

    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire [(8 << ST_BYTES_LOG2)-1:0] s_axis_tdata,
    input  wire        s_axis_tlast,
    input  wire        s_axis_tuser,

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
    output wire        m_axi_bready,

    output wire [(1 << ST_BYTES_LOG2)-1:0] m_axis_tkeep,
    input  wire [(1 << ST_BYTES_LOG2)-1:0] s_axis_tkeep,
    output wire        m_axis_tuser
);

`include "axidmazero_lite.vh"
`include "axidmaz_check.vh"

    localparam integer RING  = DESCRIPTOR_RING;
    localparam integer SLOTS = (TX_SLOTS != 0) ? TX_SLOTS : ((RING != 0) ? 2 : 1);
    localparam integer FIFOW = (RX_FIFO_WORDS != 0) ? RX_FIFO_WORDS : 2 * MAX_BURST;
    localparam integer AHW   = (ADDR_BITS > 32) ? ADDR_BITS - 32 : 1;

    generate
        `AXDZ_CHECK(bad_stream, ST_BYTES_LOG2 != 0 && ST_BYTES_LOG2 != 2, "ST_BYTES_LOG2 must be 0 or 2")
        `AXDZ_CHECK(bad_prefetch, (PACKET_PREFETCH != 0 && PACKET_PREFETCH != 1) ||
                    (PACKET_PREFETCH != 0 && (RING != 1 || SLOTS != 2 || ST_BYTES_LOG2 != 2 || OUTSTANDING == 1)),
                    "PACKET_PREFETCH needs a 32-bit ring build with two TX slots and multiple outstanding bursts")
        `AXDZ_CHECK(bad_tier, RING != 0 && RING != 1, "DESCRIPTOR_RING must be 0 or 1")
        `AXDZ_CHECK(bad_slots, RING == 0 && SLOTS != 1, "TX_SLOTS must be 1 in the direct tier")
        `AXDZ_CHECK(bad_stride, RING != 0 && DESC_STRIDE_LOG2 != 4 && DESC_STRIDE_LOG2 != 6,
                    "DESC_STRIDE_LOG2 must be 4 or 6")
        `AXDZ_CHECK(bad_drop, RX_DROP != 0 && RX_DROP != 1, "RX_DROP must be 0 or 1")
        `AXDZ_CHECK(bad_user, TX_USER != 0 && TX_USER != 1, "TX_USER must be 0 or 1")
        `AXDZ_CHECK(bad_addr_bits, ADDR_BITS < 32 || ADDR_BITS > AXDZ_LITE_ADDR_BITS_MAX, "ADDR_BITS must be 32 to 64")
        `AXDZ_CHECK(bad_clk, CLK_HZ < 32'd1_000_000 || CLK_HZ > 32'd1_000_000_000 || CLK_HZ % 32'd1_000_000 != 32'd0,
                    "CLK_HZ must be a multiple of 1000000, up to 10^9")
    endgenerate

    // ------------------------------------------------------------------
    // Discovery words
    // ------------------------------------------------------------------
    localparam [31:0] P_RING  = RING;
    localparam [31:0] P_DROP  = RX_DROP;
    localparam [31:0] P_RL    = (RING != 0) ? RING_LOG2 : 0;
    localparam [31:0] P_SL    = (RING != 0) ? DESC_STRIDE_LOG2 : 0;
    localparam [31:0] P_REV   = (RING != 0) ? AXDZ_LITE_DESC_REV : 0;
    localparam [31:0] P_SLOTS = SLOTS;
    localparam [31:0] P_DD    = (RING != 0) ? 0 : 1;
    localparam [31:0] P_SEQ   = AXDZ_LITE_SEQ_BITS;
    localparam [31:0] P_TXU   = TX_USER;
    localparam [31:0] P_AHI   = (ADDR_BITS > 32) ? 1 : 0;
    localparam [31:0] P_AB    = ADDR_BITS;
    localparam [31:0] LITE_INFO =
        (P_RING  << AXDZ_LITE_LITE_INFO_DESCRIPTOR_RING_LSB) |
        (32'd1   << AXDZ_LITE_LITE_INFO_RX_CUT_THROUGH_LSB) |
        (32'd1   << AXDZ_LITE_LITE_INFO_COUNT_AGE_IRQ_LSB) |
        (P_DROP  << AXDZ_LITE_LITE_INFO_RX_DROP_LSB) |
        (P_REV   << AXDZ_LITE_LITE_INFO_DESC_REV_LSB) |
        (P_RL    << AXDZ_LITE_LITE_INFO_RING_LOG2_LSB) |
        (P_SL    << AXDZ_LITE_LITE_INFO_STRIDE_LOG2_LSB) |
        (P_SEQ   << AXDZ_LITE_LITE_INFO_SEQ_BITS_LSB) |
        (P_SLOTS << AXDZ_LITE_LITE_INFO_TX_SLOTS_LSB) |
        (P_DD    << AXDZ_LITE_LITE_INFO_DIRECT_DEPTH_LSB) |
        (P_TXU   << AXDZ_LITE_LITE_INFO_TX_USER_LSB) |
        (P_AHI   << AXDZ_LITE_LITE_INFO_ADDR_HI_LSB);
    localparam [31:0] P_MB  = MAX_BURST;
    localparam [31:0] P_FW  = FIFOW;
    localparam [31:0] P_CAP = RX_CAP_MAX;
    localparam [31:0] LITE_LIMITS = {P_CAP[15:0], P_FW[7:0], P_MB[7:0]};
    localparam [31:0] P_ML  = MAX_LEN;
    // ADDR_HI builds report their own minor, the features then read from
    // LITE_INFO and BUS_INFO; 32-bit builds keep 0.6 / 0.7 / 0.8
    localparam [31:0] ABI_MINOR = ADDR_BITS > 32    ? AXDZ_LITE_ABI_MINOR_ADDR_HI :
                                  TX_USER != 0      ? AXDZ_LITE_ABI_MINOR_TX_USER :
                                  ST_BYTES_LOG2 == 2 ? AXDZ_LITE_ABI_MINOR_STREAM32 : AXDZ_LITE_ABI_MINOR;
    // the address fields reset to 32: masked out, not OR-ed over
    localparam [31:0] AB_MASK  = (((32'd1 << AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_WIDTH) - 32'd1)
                                  << AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_LSB) |
                                 (((32'd1 << AXDZ_LITE_BUS_INFO_P_ADDR_BITS_WIDTH) - 32'd1)
                                  << AXDZ_LITE_BUS_INFO_P_ADDR_BITS_LSB);
    localparam [31:0] BUS_INFO = (AXDZ_LITE_REG_BUS_INFO_RESET_VALUE & ~AB_MASK) |
                                 (P_AB << AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_LSB) |
                                 (P_AB << AXDZ_LITE_BUS_INFO_P_ADDR_BITS_LSB) |
                                 (ST_BYTES_LOG2 << AXDZ_LITE_BUS_INFO_ST_BYTES_LOG2_LSB);
    localparam [31:0] VERSION = (AXDZ_LITE_ABI_MAJOR << AXDZ_LITE_VERSION_ABI_MAJOR_LSB) |
                                (ABI_MINOR << AXDZ_LITE_VERSION_ABI_MINOR_LSB) | {16'd0, IMPL_REV};

    // ------------------------------------------------------------------
    // CSR slave
    // ------------------------------------------------------------------
    // AW and W are captured into wr_addr and wr_data / wr_strb as they are
    // accepted, which also serve the write's commit (wr_en, a clock after
    // the pair completes): BVALID is set then, so neither channel can take
    // a new handshake on the commit clock
    reg        aw_held, w_held;
    reg        wr_en;
    reg [15:0] wr_addr;
    reg [31:0] wr_data;
    reg [3:0]  wr_strb;
    reg        irq_en;

    assign s_axil_awready = !aw_held && !s_axil_bvalid;
    assign s_axil_wready  = !w_held  && !s_axil_bvalid;
    assign s_axil_bresp   = 2'b00;

    wire aw_fire = s_axil_awvalid && s_axil_awready;
    wire w_fire  = s_axil_wvalid  && s_axil_wready;
    wire wr_go   = (aw_held || aw_fire) && (w_held || w_fire);

    // the write being captured on a wr_go clock
    wire [15:2] cap_addr = aw_held ? wr_addr[15:2] : s_axil_awaddr[15:2];
    wire [31:0] cap_data = w_held ? wr_data : s_axil_wdata;
    wire [3:0]  cap_strb = w_held ? wr_strb : s_axil_wstrb;

    // A RESET command to a channel, decoded at capture: rst_cmd is high in
    // exactly the wr_en clock of a full-strobe write of RESET to that
    // channel's CMD, so the channel's ch_rst needs only its acceptance
    // condition then, not the address and data compares (the channel
    // reset reaches most of the core's registers)
    localparam [31:0] CH_BASE = AXDZ_LITE_CHAN_BASE;
    wire        cap_rst = cap_addr[15:7] == CH_BASE[15:7] && cap_addr[5:2] == AXDZ_LITE_CREG_CMD[5:2] &&
                          cap_strb == 4'hF && cap_data == {28'd0, AXDZ_LITE_QCMD_RESET};
    reg  [1:0]  rst_cmd;
    always @(posedge clk) begin
        if (!rst_n)
            rst_cmd <= 2'b00;
        else
            rst_cmd <= {2{wr_go && cap_rst}} & {cap_addr[6], !cap_addr[6]};
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            aw_held       <= 1'b0;
            w_held        <= 1'b0;
            s_axil_bvalid <= 1'b0;
            wr_en         <= 1'b0;
            wr_addr       <= 16'd0;
            wr_data       <= 32'd0;
            wr_strb       <= 4'd0;
            irq_en        <= 1'b0;
        end else begin
            wr_en <= 1'b0;
            if (s_axil_bvalid && s_axil_bready)
                s_axil_bvalid <= 1'b0;
            if (aw_fire)
                wr_addr <= s_axil_awaddr;
            if (w_fire) begin
                wr_data <= s_axil_wdata;
                wr_strb <= s_axil_wstrb;
            end
            if (wr_go) begin
                aw_held       <= 1'b0;
                w_held        <= 1'b0;
                s_axil_bvalid <= 1'b1;
                wr_en         <= 1'b1;
            end else begin
                if (aw_fire)
                    aw_held <= 1'b1;
                if (w_fire)
                    w_held <= 1'b1;
            end
            if (wr_en && {wr_addr[15:2], 2'b00} == AXDZ_LITE_REG_GLOBAL_CTRL && wr_strb == 4'hF)
                irq_en <= wr_data[AXDZ_LITE_GLOBAL_CTRL_IRQ_EN_LSB];
        end
    end

    wire        wr_ch = wr_addr[15:7] == CH_BASE[15:7];
    wire [1:0]  ch_wr = {2{wr_en && wr_ch}} & {wr_addr[6], !wr_addr[6]};

    reg        rd_pend;
    reg [15:0] ar_addr;
    assign s_axil_arready = !rd_pend && !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;

    wire [31:0] tx_rd, rx_rd;
    wire        tx_pend, rx_pend, tx_fault, rx_fault, tx_dis, rx_dis;

    reg [31:0] rd_mux;
    always @(*) begin
        if (ar_addr[15:7] == CH_BASE[15:7])
            rd_mux = ar_addr[6] ? rx_rd : tx_rd;
        else
            case ({ar_addr[15:2], 2'b00})
                AXDZ_LITE_REG_ID:            rd_mux = AXDZ_LITE_ID;
                AXDZ_LITE_REG_VERSION:       rd_mux = VERSION;
                AXDZ_LITE_REG_CAPS0:         rd_mux = AXDZ_LITE_CAPS0;
                AXDZ_LITE_REG_QUEUE_INFO:    rd_mux = AXDZ_LITE_REG_QUEUE_INFO_RESET_VALUE;
                AXDZ_LITE_REG_BUS_INFO:      rd_mux = BUS_INFO;
                AXDZ_LITE_REG_MAX_LEN:       rd_mux = P_ML;
                AXDZ_LITE_REG_CLK_HZ:        rd_mux = CLK_HZ;
                AXDZ_LITE_REG_LITE_INFO:     rd_mux = LITE_INFO;
                AXDZ_LITE_REG_GLOBAL_CTRL:   rd_mux = {31'd0, irq_en};
                AXDZ_LITE_REG_GLOBAL_STATUS: rd_mux = {29'd0, tx_dis && rx_dis, tx_fault || rx_fault, 1'b0};
                AXDZ_LITE_REG_IRQ_PENDING:   rd_mux = {30'd0, rx_pend, tx_pend};
                AXDZ_LITE_REG_LITE_LIMITS:   rd_mux = LITE_LIMITS;
                default:                     rd_mux = 32'd0;
            endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            rd_pend       <= 1'b0;
            ar_addr       <= 16'd0;
            s_axil_rvalid <= 1'b0;
            s_axil_rdata  <= 32'd0;
        end else begin
            if (s_axil_arvalid && s_axil_arready) begin
                rd_pend <= 1'b1;
                ar_addr <= s_axil_araddr;
            end
            if (rd_pend) begin
                rd_pend       <= 1'b0;
                s_axil_rvalid <= 1'b1;
                s_axil_rdata  <= rd_mux;
            end else if (s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
        end
    end

    assign irq = irq_en && (tx_pend || rx_pend);

    // ------------------------------------------------------------------
    // 1 us tick
    // ------------------------------------------------------------------
    localparam [31:0] US_DIV = CLK_HZ / 32'd1_000_000;
    localparam integer US_W  = $clog2(US_DIV + 1);
    reg  [US_W-1:0] us_cnt;
    reg             tick;
    always @(posedge clk) begin
        if (!rst_n) begin
            us_cnt <= {US_W{1'b0}};
            tick   <= 1'b0;
        end else if (us_cnt == US_DIV[US_W-1:0] - 1'b1) begin
            us_cnt <= {US_W{1'b0}};
            tick   <= 1'b1;
        end else begin
            us_cnt <= us_cnt + 1'b1;
            tick   <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Channels and engines
    // ------------------------------------------------------------------
    wire        tx_run, tx_flt_st, tx_ch_rst, tx_d_sub, tx_d_rsv, tx_d_tlu, tx_cfg_drop;
    wire [31:0] tx_base, tx_d_addr;
    wire [AHW-1:0] tx_ahi, rx_ahi;        // ADDR_HI of each channel
    wire [15:0] tx_prod, tx_done;
    wire [16:0] tx_d_len;
    wire        tx_cpl, tx_cpl_force, tx_flt, tx_quiet, tx_mq, tx_sq;
    wire [15:0] tx_cpl_bytes, tx_flt_seq;
    wire [7:0]  tx_flt_cls;
    wire [1:0]  tx_flt_resp;

    wire        rx_run, rx_flt_st, rx_ch_rst, rx_d_sub, rx_d_rsv, rx_d_tlu, rx_cfg_drop;
    wire [31:0] rx_base, rx_d_addr;
    wire [15:0] rx_prod, rx_done;
    wire [16:0] rx_d_len;
    wire        rx_cpl, rx_cpl_force, rx_cpl_bad, rx_cpl_trunc, rx_cpl_abort;
    wire        rx_flt, rx_quiet, rx_mq, rx_sq, rx_resync, rx_nores, rx_drop_inc;
    wire [15:0] rx_cpl_bytes, rx_flt_seq;
    wire [7:0]  rx_flt_cls;
    wire [1:0]  rx_flt_resp;

    axidmaz_lite_chan #(.IS_RX(0), .RING(RING), .RING_LOG2(RING_LOG2),
                        .DESC_STRIDE_LOG2(DESC_STRIDE_LOG2), .RX_DROP(0), .TX_USER(TX_USER),
                        .ADDR_BITS(ADDR_BITS)) u_tx_chan (
        .clk(clk), .rst_n(rst_n),
        .wr_en(ch_wr[0]), .wr_addr({wr_addr[5:2], 2'b00}), .wr_data(wr_data), .wr_strb(wr_strb),
        .cmd_rst(rst_cmd[0]),
        .rd_addr({ar_addr[5:2], 2'b00}), .rd_data(tx_rd), .tick(tick),
        .run(tx_run), .flt_st(tx_flt_st), .ch_rst(tx_ch_rst), .ring_base(tx_base), .addr_hi(tx_ahi),
        .prod(tx_prod), .cfg_drop(tx_cfg_drop), .done_seq(tx_done),
        .d_sub(tx_d_sub), .d_addr(tx_d_addr), .d_len(tx_d_len), .d_len_rsv(tx_d_rsv), .d_tlast_tuser(tx_d_tlu),
        .cpl(tx_cpl), .cpl_force(tx_cpl_force), .cpl_bytes(tx_cpl_bytes),
        .cpl_bad(1'b0), .cpl_trunc(1'b0), .cpl_abort(1'b0),
        .flt(tx_flt), .flt_cls(tx_flt_cls), .flt_seq_v(1'b1), .flt_seq(tx_flt_seq), .flt_resp(tx_flt_resp),
        .quiet(tx_quiet), .mem_quiet(tx_mq), .stream_quiet(tx_sq), .resync(1'b0),
        .nores(1'b0), .drop_inc(1'b0),
        .pending(tx_pend), .is_fault(tx_fault), .is_disabled(tx_dis)
    );

    axidmaz_lite_chan #(.IS_RX(1), .RING(RING), .RING_LOG2(RING_LOG2),
                        .DESC_STRIDE_LOG2(DESC_STRIDE_LOG2), .RX_DROP(RX_DROP), .TX_USER(0),
                        .ADDR_BITS(ADDR_BITS)) u_rx_chan (
        .clk(clk), .rst_n(rst_n),
        .wr_en(ch_wr[1]), .wr_addr({wr_addr[5:2], 2'b00}), .wr_data(wr_data), .wr_strb(wr_strb),
        .cmd_rst(rst_cmd[1]),
        .rd_addr({ar_addr[5:2], 2'b00}), .rd_data(rx_rd), .tick(tick),
        .run(rx_run), .flt_st(rx_flt_st), .ch_rst(rx_ch_rst), .ring_base(rx_base), .addr_hi(rx_ahi),
        .prod(rx_prod), .cfg_drop(rx_cfg_drop), .done_seq(rx_done),
        .d_sub(rx_d_sub), .d_addr(rx_d_addr), .d_len(rx_d_len), .d_len_rsv(rx_d_rsv), .d_tlast_tuser(rx_d_tlu),
        .cpl(rx_cpl), .cpl_force(rx_cpl_force), .cpl_bytes(rx_cpl_bytes),
        .cpl_bad(rx_cpl_bad), .cpl_trunc(rx_cpl_trunc), .cpl_abort(rx_cpl_abort),
        .flt(rx_flt), .flt_cls(rx_flt_cls), .flt_seq_v(1'b1), .flt_seq(rx_flt_seq), .flt_resp(rx_flt_resp),
        .quiet(rx_quiet), .mem_quiet(rx_mq), .stream_quiet(rx_sq), .resync(rx_resync),
        .nores(rx_nores), .drop_inc(rx_drop_inc),
        .pending(rx_pend), .is_fault(rx_fault), .is_disabled(rx_dis)
    );

    wire [1:0]  rq, rq_ack, r_beat, wq, wq_ack, w_valid, w_ready, b_done, w_last;
    wire [31:0] tx_rq_addr, rx_rq_addr, tx_wq_addr, rx_wq_addr, tx_w_data, rx_w_data;
    wire [7:0]  tx_rq_len, rx_wq_len;
    wire [3:0]  rx_w_strb;
    wire [31:0] r_data;
    wire [1:0]  r_resp, b_resp;
    wire        r_last;

    axidmaz_lite_tx #(.RING(RING), .RING_LOG2(RING_LOG2), .DESC_STRIDE_LOG2(DESC_STRIDE_LOG2),
                      .TX_SLOTS(SLOTS), .MAX_LEN(MAX_LEN), .MAX_BURST(MAX_BURST),
                      .OUTSTANDING(OUTSTANDING), .ST_BYTES_LOG2(ST_BYTES_LOG2),
                      .PACKET_PREFETCH(PACKET_PREFETCH), .TX_USER(TX_USER)) u_tx (
        .clk(clk), .rst_n(rst_n),
        .run(tx_run), .flt_st(tx_flt_st), .ch_rst(tx_ch_rst), .ring_base(tx_base), .prod(tx_prod),
        .done_seq(tx_done), .d_sub(tx_d_sub), .d_addr(tx_d_addr), .d_len(tx_d_len), .d_len_rsv(tx_d_rsv),
        .d_tlast_tuser(tx_d_tlu),
        .cpl(tx_cpl), .cpl_force(tx_cpl_force), .cpl_bytes(tx_cpl_bytes),
        .flt(tx_flt), .flt_cls(tx_flt_cls), .flt_seq(tx_flt_seq), .flt_resp(tx_flt_resp),
        .quiet(tx_quiet), .mem_quiet(tx_mq), .stream_quiet(tx_sq),
        .rq(rq[0]), .rq_addr(tx_rq_addr), .rq_len(tx_rq_len), .rq_ack(rq_ack[0]),
        .r_beat(r_beat[0]), .r_data(r_data), .r_resp(r_resp), .r_last(r_last),
        .wq(wq[0]), .wq_addr(tx_wq_addr), .wq_ack(wq_ack[0]), .w_valid(w_valid[0]), .w_data(tx_w_data),
        .w_ready(w_ready[0]), .b_done(b_done[0]), .b_resp(b_resp),
        .m_axis_tvalid(m_axis_tvalid), .m_axis_tready(m_axis_tready),
        .m_axis_tdata(m_axis_tdata), .m_axis_tkeep(m_axis_tkeep), .m_axis_tlast(m_axis_tlast),
        .m_axis_tuser(m_axis_tuser)
    );
    assign w_last[0] = 1'b1;

    axidmaz_lite_rx #(.RING(RING), .RING_LOG2(RING_LOG2), .DESC_STRIDE_LOG2(DESC_STRIDE_LOG2),
                      .RX_CAP_MAX(RX_CAP_MAX), .MAX_BURST(MAX_BURST), .RX_FIFO_WORDS(FIFOW),
                      .RX_DROP(RX_DROP), .OUTSTANDING(OUTSTANDING), .ST_BYTES_LOG2(ST_BYTES_LOG2),
                      .PACKET_PREFETCH(PACKET_PREFETCH)) u_rx (
        .clk(clk), .rst_n(rst_n),
        .run(rx_run), .flt_st(rx_flt_st), .ch_rst(rx_ch_rst), .cfg_drop(rx_cfg_drop),
        .ring_base(rx_base), .prod(rx_prod), .done_seq(rx_done),
        .d_sub(rx_d_sub), .d_addr(rx_d_addr), .d_len(rx_d_len), .d_len_rsv(rx_d_rsv),
        .cpl(rx_cpl), .cpl_force(rx_cpl_force), .cpl_bytes(rx_cpl_bytes), .cpl_bad(rx_cpl_bad),
        .cpl_trunc(rx_cpl_trunc), .cpl_abort(rx_cpl_abort),
        .flt(rx_flt), .flt_cls(rx_flt_cls), .flt_seq(rx_flt_seq), .flt_resp(rx_flt_resp),
        .quiet(rx_quiet), .mem_quiet(rx_mq), .stream_quiet(rx_sq), .resync(rx_resync),
        .nores(rx_nores), .drop_inc(rx_drop_inc),
        .rq(rq[1]), .rq_addr(rx_rq_addr), .rq_ack(rq_ack[1]),
        .r_beat(r_beat[1]), .r_data(r_data), .r_resp(r_resp), .r_last(r_last),
        .wq(wq[1]), .wq_addr(rx_wq_addr), .wq_len(rx_wq_len), .wq_ack(wq_ack[1]),
        .w_valid(w_valid[1]), .w_data(rx_w_data), .w_strb(rx_w_strb), .w_last(w_last[1]),
        .w_ready(w_ready[1]), .b_done(b_done[1]), .b_resp(b_resp),
        .s_axis_tvalid(s_axis_tvalid), .s_axis_tready(s_axis_tready), .s_axis_tdata(s_axis_tdata),
        .s_axis_tkeep(s_axis_tkeep), .s_axis_tlast(s_axis_tlast), .s_axis_tuser(s_axis_tuser)
    );

    // ADDR_HI goes on top of each engine's 32-bit address; the engines and
    // their BOUNDS check stay 32-bit, so a buffer never leaves its window
    wire [2*ADDR_BITS-1:0] rq_addr_w, wq_addr_w;
    generate
        if (ADDR_BITS > 32) begin : g_addr_hi
            assign rq_addr_w = {rx_ahi, rx_rq_addr, tx_ahi, tx_rq_addr};
            assign wq_addr_w = {rx_ahi, rx_wq_addr, tx_ahi, tx_wq_addr};
        end else begin : g_addr32
            assign rq_addr_w = {rx_rq_addr, tx_rq_addr};
            assign wq_addr_w = {rx_wq_addr, tx_wq_addr};
        end
    endgenerate

    axidmaz_lite_mem #(.OUTSTANDING(OUTSTANDING), .ADDR_BITS(ADDR_BITS)) u_mem (
        .clk(clk), .rst_n(rst_n),
        .rq(rq), .rq_addr(rq_addr_w), .rq_len({8'd1, tx_rq_len}), .rq_ack(rq_ack),
        .r_beat(r_beat), .r_data(r_data), .r_resp(r_resp), .r_last(r_last),
        .wq(wq), .wq_addr(wq_addr_w), .wq_len({rx_wq_len, 8'd0}), .wq_ack(wq_ack),
        .w_valid(w_valid), .w_data({rx_w_data, tx_w_data}), .w_strb({rx_w_strb, 4'hF}), .w_last(w_last),
        .w_ready(w_ready), .b_done(b_done), .b_resp(b_resp),
        .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arlock(m_axi_arlock), .m_axi_arcache(m_axi_arcache),
        .m_axi_arprot(m_axi_arprot), .m_axi_arqos(m_axi_arqos), .m_axi_arvalid(m_axi_arvalid),
        .m_axi_arready(m_axi_arready), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp),
        .m_axi_rlast(m_axi_rlast), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready),
        .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache),
        .m_axi_awprot(m_axi_awprot), .m_axi_awqos(m_axi_awqos), .m_axi_awvalid(m_axi_awvalid),
        .m_axi_awready(m_axi_awready), .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb),
        .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready)
    );

    wire unused_ok = &{1'b0, ar_addr[1:0], wr_addr[1:0], tx_cfg_drop, rx_d_tlu, tx_ahi, rx_ahi};

`ifndef SYNTHESIS
    // wr_addr / wr_data / wr_strb serve both capture and commit: no new
    // AW or W may be accepted on the commit clock
    always @(posedge clk)
        if (rst_n && wr_en && (aw_fire || w_fire))
            $error("lite_core: CSR handshake on the commit clock");
`endif

endmodule
