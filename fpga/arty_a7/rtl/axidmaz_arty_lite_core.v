// axidmaZero - Arty A7 hardware test harness for the lite core
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The lite core (rtl/axidmaz_lite_core.v) with everything a host needs to
// drive it over JTAG, no CPU: an on-chip DMA memory, emacZero's MAC on the
// board's DP83848 (MII), an internal stream loopback, error injection and
// counters. Vendor-neutral; axidmaz_arty_lite_top.v adds the fcapz
// JTAG-to-AXI bridge and the pins.
//
// Host port: AXI4 slave, 32-bit, INCR bursts (the bridge's burst_read /
// burst_write), one transaction at a time, each beat a word access:
//
//   0x0000_0000  lite core CSR window (64 KiB)
//   0x0001_0000  emacZero CSR (256 B)
//   0x0002_0000  harness registers (below)
//   0x1000_0000  DMA memory, MEM_BYTES (the same address on the DMA side)
//   other        DECERR
//
// DMA port: the lite core's memory master on the same memory: INCR
// bursts, a read beat per clock. Outside the memory: DECERR. Beats inside
// [ERR_LO, ERR_HI) get ERR_RESP and are not written. The host's memory
// accesses take the write port in clocks the DMA leaves it free.
// LATENCY sets a memory round trip as tests/cosim models it: a read
// burst's first beat is taken LAT + 2 clocks after its AR, bursts in
// order, and a write's B LAT + 2 clocks after its last W beat, which is
// tests/cosim's latency LAT + 1 (with LAT 0: reads 2, B 1, as with no
// LATENCY register at all). Up to DEPTH read and DEPTH write bursts are
// taken in flight (ARREADY/AWREADY hold off the next), so a core with
// OUTSTANDING > 1 overlaps them. A read burst counts until its last beat
// is offered, a write until its B is taken, as with one at a time. The
// reset values, LAT 0 and DEPTH 1, take one read and one write burst at a
// time with no added delay.
//
// Harness registers (offsets in the harness window):
//   0x00 ID       RO  "AXLH"
//   0x04 INFO     RO  [0] DESCRIPTOR_RING, [6:4] OUTSTANDING,
//                     [31:8] MEM_BYTES / 256
//   0x08 MODE     RW  [0] 0: internal loopback (TX stream -> RX stream),
//                         1: MAC (TX -> emacZero -> PHY -> emacZero -> RX)
//                     [1] with [0] 0: TX sink, the TX stream is taken
//                         every clock and the RX stream gets nothing
//   0x0C INJECT   RW  [31] armed, [15:0] byte: the next loopback packet
//                     carries TUSER on that byte; [31] clears at that
//                     packet's TLAST (also when it is shorter). With
//                     TX_USER, in loopback the core's TX TUSER
//                     (CONTROL.TLAST_TUSER, on TLAST) is ORed into RX TUSER
//   0x10 ERR_LO   RW  DMA error window start (byte address)
//   0x14 ERR_HI   RW  DMA error window end (exclusive)
//   0x18 ERR_RESP RW  [1:0] response in the window (2 SLVERR, 3 DECERR)
//   0x1C STATUS   RO  [0] irq, [1] PHY reset released, [2] mac irq
//   0x20 CLEAR    WO  any write clears the counters below
//   0x24 CYCLES   RO  free-running clock count
//   0x28 TX_PKTS  RO  TX stream TLAST handshakes
//   0x2C RX_PKTS  RO  RX stream TLAST handshakes
//   0x30 IRQ_EDGES RO irq rising edges
//   0x34 TX_FIRST RO  CYCLES at the first TX stream handshake after CLEAR
//   0x38 RX_LAST  RO  CYCLES at the latest RX TLAST handshake
//   0x3C TX_BYTES RO  TX stream handshakes
//   0x40 LATENCY  RW  [7:0] LAT, clocks; [10:8] DEPTH, 1 to 4 (0 is 1)
//   0x44 INFLIGHT RO  [3:0] most read bursts in flight, [11:8] most write
//                     bursts in flight (AR or AW to the last R or the B)
//   0x48 TX_LAST  RO  CYCLES at the latest TX TLAST handshake
//   0x4C TX_USER  RO  [15:0] TX handshakes with TUSER and TLAST,
//                     [31:16] TX handshakes with TUSER but not TLAST
//                     (the core never drives those; both saturate)
// Host writes to RO registers are ignored (OKAY).

`timescale 1ns/1ps
`default_nettype none

module axidmaz_arty_lite_core #(
    parameter integer DESCRIPTOR_RING = 1,
    parameter integer OUTSTANDING     = 1,          // lite core AXI bursts in flight: 1, 2 or 4
    parameter integer MEM_BYTES       = 131072,     // a power of two
    parameter integer CLK_HZ          = 100_000_000,
    parameter integer TX_USER         = 1,          // lite core TX TUSER (CONTROL.TLAST_TUSER)
    parameter integer PHY_RST_CYCLES  = CLK_HZ / 5  // DP83848 reset after power-on (200 ms)
) (
    input  wire        clk,
    input  wire        rst_n,

    // host port (AXI4 slave)
    input  wire [31:0] s_axi_awaddr,
    input  wire [7:0]  s_axi_awlen,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wlast,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output reg  [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,
    input  wire [31:0] s_axi_araddr,
    input  wire [7:0]  s_axi_arlen,
    input  wire        s_axi_arvalid,
    output wire        s_axi_arready,
    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,
    output reg         s_axi_rlast,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    // DP83848 (MII)
    output wire [3:0]  mii_txd,
    output wire        mii_tx_en,
    input  wire        mii_tx_clk,
    input  wire [3:0]  mii_rxd,
    input  wire        mii_rx_dv,
    input  wire        mii_rx_er,
    input  wire        mii_rx_clk,
    input  wire        mii_crs,
    input  wire        mii_col,
    output wire        mdc,
    input  wire        mdio_i,
    output wire        mdio_o,
    output wire        mdio_oe,
    output reg         phy_rst_n,

    output wire        irq,
    output wire        mode_mac
);

    localparam [1:0]  OKAY = 2'b00, DECERR = 2'b11;
    localparam integer MW  = $clog2(MEM_BYTES) - 2;  // memory word address bits
    localparam [31:0] MEM_BASE = 32'h1000_0000;

    // ---- DMA memory ---------------------------------------------------------
    // port A: DMA writes, else host accesses; port B: DMA reads. A read of
    // a word written on the same clock never happens in the test, and
    // Quartus cannot add the pass-through it would otherwise want for a
    // byte-enabled RAM (no_rw_check; other tools ignore the attribute)
    (* ramstyle = "no_rw_check" *)
    reg [31:0] mem [0:(1 << MW) - 1];

    reg          a_en, a_we;
    reg [3:0]    a_strb;
    reg [MW-1:0] a_addr;
    reg [31:0]   a_wdata;
    reg [31:0]   a_rdata;
    integer      bi;

    always @(posedge clk) begin
        if (a_en) begin
            if (a_we) begin
                for (bi = 0; bi < 4; bi = bi + 1)
                    if (a_strb[bi])
                        mem[a_addr][8*bi +: 8] <= a_wdata[8*bi +: 8];
            end else
                a_rdata <= mem[a_addr];
        end
    end

    reg          b_en;
    reg [MW-1:0] b_addr;
    reg [31:0]   b_rdata;

    always @(posedge clk)
        if (b_en)
            b_rdata <= mem[b_addr];

    // ---- harness registers --------------------------------------------------
    reg        mode, sink;
    reg [7:0]  lat;
    reg [2:0]  depth;
    reg [3:0]  max_rd, max_wr;
    reg [31:0] tx_last;
    reg [15:0] tx_user_last, tx_user_mid;
    wire [2:0] dep = depth == 3'd0 ? 3'd1 : depth > 3'd4 ? 3'd4 : depth;
    reg        inj_armed;
    reg [15:0] inj_byte;
    reg [31:0] err_lo, err_hi;
    reg [1:0]  err_resp;
    reg [31:0] cycles, tx_pkts, rx_pkts, irq_edges, tx_first, rx_last, tx_bytes;
    reg        tx_seen, irq_q;
    wire       mac_irq;

    function in_err(input [31:0] a);
        in_err = a >= err_lo && a < err_hi;
    endfunction

    function in_mem(input [31:0] a);
        in_mem = a >= MEM_BASE && a - MEM_BASE < MEM_BYTES;
    endfunction

    // ---- the lite core ------------------------------------------------------
    wire [7:0]  tx_tdata, rx_tdata, mac_rx_tdata;
    wire        tx_tvalid, tx_tready, tx_tlast, tx_tuser;
    wire        rx_tvalid, rx_tready, rx_tlast, rx_tuser;
    wire        mac_tx_tready, mac_rx_tvalid, mac_rx_tlast, mac_rx_terror;

    wire [31:0] m_araddr, m_awaddr, m_wdata;
    wire [7:0]  m_arlen, m_awlen;
    wire [3:0]  m_wstrb;
    wire        m_arvalid, m_awvalid, m_wvalid, m_wlast, m_rready, m_bready;
    wire        m_arready, m_awready, m_wready;
    reg         m_rvalid, m_rlast, m_bvalid;
    reg  [1:0]  m_rresp, m_bresp;

    // host-side AXI4-Lite master to the core and the MAC
    reg         l_aw, l_w, l_ar, l_mac;
    reg  [15:0] l_addr;
    reg  [31:0] l_wdata;
    reg  [3:0]  l_wstrb;
    wire        c_awready, c_wready, c_bvalid, c_arready, c_rvalid;
    wire [1:0]  c_bresp, c_rresp;
    wire [31:0] c_rdata;
    wire        e_awready, e_wready, e_bvalid, e_arready, e_rvalid;
    wire [1:0]  e_bresp, e_rresp;
    wire [31:0] e_rdata;
    reg         l_b, l_r;                         // response still owed

    // outputs of the core and the MAC this harness does not use
    wire [2:0] nc_m_axi_arsize;
    wire [1:0] nc_m_axi_arburst;
    wire nc_m_axi_arlock;
    wire [3:0] nc_m_axi_arcache;
    wire [2:0] nc_m_axi_arprot;
    wire [3:0] nc_m_axi_arqos;
    wire [2:0] nc_m_axi_awsize;
    wire [1:0] nc_m_axi_awburst;
    wire nc_m_axi_awlock;
    wire [3:0] nc_m_axi_awcache;
    wire [2:0] nc_m_axi_awprot;
    wire [3:0] nc_m_axi_awqos;
    wire nc_m_axis_tsof;
    wire [3:0] nc_rgmii_txd;
    wire nc_rgmii_tx_ctl;
    wire nc_rgmii_txc;
    wire [7:0] nc_phy_gmii_txd;
    wire nc_phy_gmii_tx_en;
    wire nc_phy_gmii_tx_er;
    wire nc_phy_gmii_txc;
    wire [31:0] nc_cfg_ip_addr;
    wire unused_nc = &{1'b0, m_awlen, nc_m_axi_arsize, nc_m_axi_arburst, nc_m_axi_arlock, nc_m_axi_arcache, nc_m_axi_arprot, nc_m_axi_arqos, nc_m_axi_awsize, nc_m_axi_awburst, nc_m_axi_awlock, nc_m_axi_awcache, nc_m_axi_awprot, nc_m_axi_awqos, nc_m_axis_tsof, nc_rgmii_txd, nc_rgmii_tx_ctl, nc_rgmii_txc, nc_phy_gmii_txd, nc_phy_gmii_tx_en, nc_phy_gmii_tx_er, nc_phy_gmii_txc, nc_cfg_ip_addr};

    wire unused_dma_tx_keep;

    axidmaz_lite_core #(
        .DESCRIPTOR_RING  (DESCRIPTOR_RING),
        .RING_LOG2        (5),
        .DESC_STRIDE_LOG2 (6),
        .TX_SLOTS         (DESCRIPTOR_RING != 0 ? 2 : 1),
        .MAX_LEN          (1518),
        .RX_CAP_MAX       (2048),
        .MAX_BURST        (16),
        .RX_FIFO_WORDS    (32),
        .RX_DROP          (1),
        .OUTSTANDING      (OUTSTANDING),
        .CLK_HZ           (CLK_HZ),
        .TX_USER          (TX_USER)
    ) u_core (
        .clk            (clk),
        .rst_n          (rst_n),
        .s_axil_awaddr  (l_addr),
        .s_axil_awvalid (l_aw && !l_mac),
        .s_axil_awready (c_awready),
        .s_axil_wdata   (l_wdata),
        .s_axil_wstrb   (l_wstrb),
        .s_axil_wvalid  (l_w && !l_mac),
        .s_axil_wready  (c_wready),
        .s_axil_bresp   (c_bresp),
        .s_axil_bvalid  (c_bvalid),
        .s_axil_bready  (l_b && !l_mac),
        .s_axil_araddr  (l_addr),
        .s_axil_arvalid (l_ar && !l_mac),
        .s_axil_arready (c_arready),
        .s_axil_rdata   (c_rdata),
        .s_axil_rresp   (c_rresp),
        .s_axil_rvalid  (c_rvalid),
        .s_axil_rready  (l_r && !l_mac),
        .irq            (irq),
        .m_axis_tvalid  (tx_tvalid),
        .m_axis_tready  (tx_tready),
        .m_axis_tdata   (tx_tdata),
        .m_axis_tkeep   (unused_dma_tx_keep),
        .m_axis_tlast   (tx_tlast),
        .m_axis_tuser   (tx_tuser),
        .s_axis_tvalid  (rx_tvalid),
        .s_axis_tready  (rx_tready),
        .s_axis_tdata   (rx_tdata),
        .s_axis_tkeep   (1'b1),
        .s_axis_tlast   (rx_tlast),
        .s_axis_tuser   (rx_tuser),
        .m_axi_araddr   (m_araddr),
        .m_axi_arlen    (m_arlen),
        .m_axi_arsize   (nc_m_axi_arsize),
        .m_axi_arburst  (nc_m_axi_arburst),
        .m_axi_arlock   (nc_m_axi_arlock),
        .m_axi_arcache  (nc_m_axi_arcache),
        .m_axi_arprot   (nc_m_axi_arprot),
        .m_axi_arqos    (nc_m_axi_arqos),
        .m_axi_arvalid  (m_arvalid),
        .m_axi_arready  (m_arready),
        .m_axi_rdata    (b_rdata),
        .m_axi_rresp    (m_rresp),
        .m_axi_rlast    (m_rlast),
        .m_axi_rvalid   (m_rvalid),
        .m_axi_rready   (m_rready),
        .m_axi_awaddr   (m_awaddr),
        .m_axi_awlen    (m_awlen),
        .m_axi_awsize   (nc_m_axi_awsize),
        .m_axi_awburst  (nc_m_axi_awburst),
        .m_axi_awlock   (nc_m_axi_awlock),
        .m_axi_awcache  (nc_m_axi_awcache),
        .m_axi_awprot   (nc_m_axi_awprot),
        .m_axi_awqos    (nc_m_axi_awqos),
        .m_axi_awvalid  (m_awvalid),
        .m_axi_awready  (m_awready),
        .m_axi_wdata    (m_wdata),
        .m_axi_wstrb    (m_wstrb),
        .m_axi_wlast    (m_wlast),
        .m_axi_wvalid   (m_wvalid),
        .m_axi_wready   (m_wready),
        .m_axi_bresp    (m_bresp),
        .m_axi_bvalid   (m_bvalid),
        .m_axi_bready   (m_bready)
    );

    // ---- streams: internal loopback or the MAC ------------------------------
    reg  [15:0] lb_pos;                           // byte of the loopback packet
    wire        lb_tuser = inj_armed && lb_pos == inj_byte;

    assign tx_tready = mode ? mac_tx_tready : sink ? 1'b1 : rx_tready;
    assign rx_tvalid = mode ? mac_rx_tvalid : !sink && tx_tvalid;
    assign rx_tdata  = mode ? mac_rx_tdata  : tx_tdata;
    assign rx_tlast  = mode ? mac_rx_tlast  : tx_tlast;
    assign rx_tuser  = mode ? mac_rx_terror : lb_tuser || tx_tuser;
    assign mode_mac  = mode;

    wire tx_hs = tx_tvalid && tx_tready;
    wire rx_hs = rx_tvalid && rx_tready;

    eth_mac_sys #(
        .PHY_INTERFACE ("MII"),
        .MAX_FRAME     (1518),
        .CLK_FREQ_HZ   (CLK_HZ)
    ) u_mac (
        .clk             (clk),
        .rst_n           (rst_n),
        .s_axi_awaddr    (l_addr[7:0]),
        .s_axi_awvalid   (l_aw && l_mac),
        .s_axi_awready   (e_awready),
        .s_axi_wdata     (l_wdata),
        .s_axi_wstrb     (l_wstrb),
        .s_axi_wvalid    (l_w && l_mac),
        .s_axi_wready    (e_wready),
        .s_axi_bresp     (e_bresp),
        .s_axi_bvalid    (e_bvalid),
        .s_axi_bready    (l_b && l_mac),
        .s_axi_araddr    (l_addr[7:0]),
        .s_axi_arvalid   (l_ar && l_mac),
        .s_axi_arready   (e_arready),
        .s_axi_rdata     (e_rdata),
        .s_axi_rresp     (e_rresp),
        .s_axi_rvalid    (e_rvalid),
        .s_axi_rready    (l_r && l_mac),
        .s_axis_tdata    (tx_tdata),
        .s_axis_tvalid   (tx_tvalid && mode),
        .s_axis_tready   (mac_tx_tready),
        .s_axis_tlast    (tx_tlast),
        .m_axis_tdata    (mac_rx_tdata),
        .m_axis_tvalid   (mac_rx_tvalid),
        .m_axis_tready   (rx_tready && mode),
        .m_axis_tlast    (mac_rx_tlast),
        .m_axis_terror   (mac_rx_terror),
        .m_axis_tsof     (nc_m_axis_tsof),
        .mii_txd         (mii_txd),
        .mii_tx_en       (mii_tx_en),
        .mii_tx_clk      (mii_tx_clk),
        .mii_rxd         (mii_rxd),
        .mii_rx_dv       (mii_rx_dv),
        .mii_rx_er       (mii_rx_er),
        .mii_rx_clk      (mii_rx_clk),
        .mii_col         (mii_col),
        .mii_crs         (mii_crs),
        .clk_125         (1'b0),
        .clk_125_90      (1'b0),
        .clk_25          (1'b0),
        .clk_2_5         (1'b0),
        .rgmii_txd       (nc_rgmii_txd),
        .rgmii_tx_ctl    (nc_rgmii_tx_ctl),
        .rgmii_txc       (nc_rgmii_txc),
        .rgmii_rxd       (4'd0),
        .rgmii_rx_ctl    (1'b0),
        .rgmii_rxc       (1'b0),
        .phy_gmii_txd    (nc_phy_gmii_txd),
        .phy_gmii_tx_en  (nc_phy_gmii_tx_en),
        .phy_gmii_tx_er  (nc_phy_gmii_tx_er),
        .phy_gmii_txc    (nc_phy_gmii_txc),
        .phy_gmii_rx_clk (1'b0),
        .phy_gmii_rxd    (8'd0),
        .phy_gmii_rx_dv  (1'b0),
        .phy_gmii_rx_er  (1'b0),
        .mdc             (mdc),
        .mdio_i          (mdio_i),
        .mdio_o          (mdio_o),
        .mdio_oe         (mdio_oe),
        .cfg_ip_addr     (nc_cfg_ip_addr),
        .irq             (mac_irq)
    );

    // ---- DMA port: reads ----------------------------------------------------
    // rd_*: the burst being read out. Bursts taken while one is read out,
    // or still within LAT, wait in q_* with a countdown each. With LAT 0
    // and nothing waiting, a burst starts on its AR clock, as with one at
    // a time. Leaving the queue takes a clock, so the countdown is LAT - 1
    // and the first beat is taken LAT + 2 clocks after the AR.
    reg          rd_act;
    reg  [31:0]  rd_addr;
    reg  [7:0]   rd_left;                         // beats after the current one
    reg  [31:0]  q_addr [0:3];
    reg  [7:0]   q_len  [0:3];
    reg  [7:0]   q_cnt  [0:3];
    reg  [1:0]   q_wp, q_rp;
    reg  [2:0]   q_n;
    integer      qi;

    wire   [2:0] rd_n     = q_n + {2'd0, rd_act};
    assign m_arready      = rd_n < dep;
    wire   ar_hs          = m_arvalid && m_arready;
    wire   rd_adv         = rd_act && (!m_rvalid || m_rready);
    wire   rd_free        = !rd_act || (rd_adv && rd_left == 8'd0);
    wire   q_go           = q_n != 3'd0 && q_cnt[q_rp] == 8'd0 && rd_free;
    wire   ar_now         = ar_hs && lat == 8'd0 && q_n == 3'd0 && !rd_act;
    // in flight on the bus: waiting, read out, or a last beat not yet taken
    wire   [3:0] rd_fl    = {1'b0, rd_n} + {3'd0, m_rvalid && m_rlast && !m_rready};

    always @(*) begin
        b_en   = rd_adv;
        b_addr = rd_addr[MW+1:2];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            rd_act <= 1'b0; rd_addr <= 32'd0; rd_left <= 8'd0;
            m_rvalid <= 1'b0; m_rlast <= 1'b0; m_rresp <= OKAY;
            q_wp <= 2'd0; q_rp <= 2'd0; q_n <= 3'd0;
            for (qi = 0; qi < 4; qi = qi + 1) begin
                q_addr[qi] <= 32'd0; q_len[qi] <= 8'd0; q_cnt[qi] <= 8'd0;
            end
        end else begin
            if (m_rvalid && m_rready && !rd_adv)
                m_rvalid <= 1'b0;
            if (rd_adv) begin
                m_rvalid <= 1'b1;
                m_rlast  <= rd_left == 8'd0;
                m_rresp  <= !in_mem(rd_addr) ? DECERR : in_err(rd_addr) ? err_resp : OKAY;
                rd_addr  <= rd_addr + 32'd4;
                rd_left  <= rd_left - 8'd1;
                if (rd_left == 8'd0)
                    rd_act <= 1'b0;
            end
            for (qi = 0; qi < 4; qi = qi + 1)
                if (q_cnt[qi] != 8'd0)
                    q_cnt[qi] <= q_cnt[qi] - 8'd1;
            if (q_go) begin
                rd_act  <= 1'b1;
                rd_addr <= q_addr[q_rp];
                rd_left <= q_len[q_rp];
                q_rp    <= q_rp + 2'd1;
            end else if (ar_now) begin
                rd_act  <= 1'b1;
                rd_addr <= m_araddr;
                rd_left <= m_arlen;
            end
            if (ar_hs && !ar_now) begin
                q_addr[q_wp] <= m_araddr;
                q_len[q_wp]  <= m_arlen;
                q_cnt[q_wp]  <= lat == 8'd0 ? 8'd0 : lat - 8'd1;  // starting takes a clock
                q_wp         <= q_wp + 2'd1;
            end
            q_n <= q_n + {2'd0, ar_hs && !ar_now} - {2'd0, q_go};
        end
    end

    // ---- DMA port: writes ---------------------------------------------------
    // A burst is written as its beats come. Its response waits in bq_* for
    // LAT clocks; with LAT 0 and nothing waiting it is given at once.
    reg          wr_act;
    reg  [31:0]  wr_addr;
    reg  [1:0]   wr_resp;
    reg  [1:0]   bq_resp [0:3];
    reg  [7:0]   bq_cnt  [0:3];
    reg  [1:0]   bq_wp, bq_rp;
    reg  [2:0]   bq_n;
    integer      wi;

    wire   [2:0] wr_n     = bq_n + {2'd0, m_bvalid};
    assign m_awready      = !wr_act && wr_n < dep;
    assign m_wready       = wr_act;
    wire   aw_hs          = m_awvalid && m_awready;
    wire   dma_w          = m_wvalid && m_wready;
    wire   dma_w_ok       = in_mem(wr_addr) && !in_err(wr_addr);
    wire   b_free         = !m_bvalid || m_bready;
    wire   w_end          = dma_w && m_wlast;
    wire   [1:0] w_resp   = !in_mem(wr_addr) ? DECERR
                          : (in_err(wr_addr) && wr_resp == OKAY) ? err_resp : wr_resp;
    wire   b_now          = w_end && lat == 8'd0 && bq_n == 3'd0 && b_free;
    wire   bq_go          = bq_n != 3'd0 && bq_cnt[bq_rp] == 8'd0 && b_free;
    // in flight on the bus: writing, waiting, or a B not yet taken
    wire   [3:0] wr_fl    = {1'b0, bq_n} + {3'd0, m_bvalid && !m_bready};

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_act <= 1'b0; wr_addr <= 32'd0; wr_resp <= OKAY;
            m_bvalid <= 1'b0; m_bresp <= OKAY;
            bq_wp <= 2'd0; bq_rp <= 2'd0; bq_n <= 3'd0;
            for (wi = 0; wi < 4; wi = wi + 1) begin
                bq_resp[wi] <= OKAY; bq_cnt[wi] <= 8'd0;
            end
        end else begin
            if (m_bvalid && m_bready)
                m_bvalid <= 1'b0;
            if (aw_hs) begin
                wr_act  <= 1'b1;
                wr_addr <= m_awaddr;
                wr_resp <= OKAY;
            end else if (dma_w) begin
                wr_addr <= wr_addr + 32'd4;
                if (!in_mem(wr_addr))
                    wr_resp <= DECERR;
                else if (in_err(wr_addr) && wr_resp == OKAY)
                    wr_resp <= err_resp;
                if (m_wlast)
                    wr_act <= 1'b0;
            end
            for (wi = 0; wi < 4; wi = wi + 1)
                if (bq_cnt[wi] != 8'd0)
                    bq_cnt[wi] <= bq_cnt[wi] - 8'd1;
            if (bq_go) begin
                m_bvalid <= 1'b1;
                m_bresp  <= bq_resp[bq_rp];
                bq_rp    <= bq_rp + 2'd1;
            end else if (b_now) begin
                m_bvalid <= 1'b1;
                m_bresp  <= w_resp;
            end
            if (w_end && !b_now) begin
                bq_resp[bq_wp] <= w_resp;
                bq_cnt[bq_wp]  <= lat;
                bq_wp          <= bq_wp + 2'd1;
            end
            bq_n <= bq_n + {2'd0, w_end && !b_now} - {2'd0, bq_go};
        end
    end

    // ---- host port: one burst at a time, a word access per beat -------------
    localparam [2:0] H_IDLE = 3'd0, H_WBEAT = 3'd1, H_WAIT = 3'd2, H_RBEAT = 3'd3, H_RRESP = 3'd4, H_B = 3'd5;

    reg [2:0]  h_st;
    reg [31:0] h_addr;
    reg [7:0]  h_left;
    reg        h_wr;
    reg [1:0]  h_resp;                            // worst response of the burst
    reg        h_mem_pend;                        // a memory access waits for port A
    reg        h_mem_rd;                          // port A read data next clock
    reg        h_wlast;
    reg [31:0] h_wdata;
    reg [3:0]  h_wstrb;

    wire        h_sel_core = h_addr[31:16] == 16'h0000;
    wire        h_sel_mac  = h_addr[31:16] == 16'h0001 && h_addr[15:8] == 8'h00;
    wire        h_sel_har  = h_addr[31:16] == 16'h0002 && h_addr[15:7] == 9'd0;
    wire        h_sel_mem  = in_mem(h_addr);
    wire        h_mem_go   = h_mem_pend && !dma_w;

    assign s_axi_awready = h_st == H_IDLE && !s_axi_arvalid;
    assign s_axi_arready = h_st == H_IDLE;
    assign s_axi_wready  = h_st == H_WBEAT;

    // port A: a DMA write beat, else the host
    always @(*) begin
        if (dma_w) begin
            a_en = dma_w_ok; a_we = 1'b1; a_strb = m_wstrb; a_addr = wr_addr[MW+1:2]; a_wdata = m_wdata;
        end else begin
            a_en = h_mem_go; a_we = h_wr; a_strb = h_wstrb; a_addr = h_addr[MW+1:2]; a_wdata = h_wdata;
        end
    end

    localparam [2:0] OUT3 = OUTSTANDING[2:0];
    reg [31:0] har_rdata;
    always @(*) begin
        case (h_addr[6:2])
            5'h00: har_rdata = 32'h41584C48;                    // "AXLH"
            5'h01: har_rdata = {MEM_BYTES[31:8], 1'b0, OUT3, 3'd0, DESCRIPTOR_RING != 0};
            5'h02: har_rdata = {30'd0, sink, mode};
            5'h03: har_rdata = {inj_armed, 15'd0, inj_byte};
            5'h04: har_rdata = err_lo;
            5'h05: har_rdata = err_hi;
            5'h06: har_rdata = {30'd0, err_resp};
            5'h07: har_rdata = {29'd0, mac_irq, phy_rst_n, irq};
            5'h09: har_rdata = cycles;
            5'h0A: har_rdata = tx_pkts;
            5'h0B: har_rdata = rx_pkts;
            5'h0C: har_rdata = irq_edges;
            5'h0D: har_rdata = tx_first;
            5'h0E: har_rdata = rx_last;
            5'h0F: har_rdata = tx_bytes;
            5'h10: har_rdata = {21'd0, depth, lat};
            5'h11: har_rdata = {20'd0, max_wr, 4'd0, max_rd};
            5'h12: har_rdata = tx_last;
            5'h13: har_rdata = {tx_user_mid, tx_user_last};
            default: har_rdata = 32'd0;
        endcase
    end

    wire har_wr  = h_st == H_WAIT && h_wr && h_sel_har;
    wire do_clear = har_wr && h_addr[6:2] == 5'h08;

    // beat done: the response of this beat and the next step
    task beat_done(input [1:0] resp, input [31:0] rdata);
        begin
            if (resp > h_resp)
                h_resp <= resp;
            h_addr <= h_addr + 32'd4;
            if (h_wr) begin
                if (h_wlast) begin
                    h_st <= H_B;
                    s_axi_bvalid <= 1'b1;
                    s_axi_bresp  <= resp > h_resp ? resp : h_resp;
                end else
                    h_st <= H_WBEAT;
            end else begin
                h_st <= H_RRESP;
                s_axi_rvalid <= 1'b1;
                s_axi_rdata  <= rdata;
                s_axi_rresp  <= resp;
                s_axi_rlast  <= h_left == 8'd0;
            end
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            h_st <= H_IDLE; h_addr <= 32'd0; h_left <= 8'd0; h_wr <= 1'b0; h_resp <= OKAY;
            h_mem_pend <= 1'b0; h_mem_rd <= 1'b0; h_wlast <= 1'b0; h_wdata <= 32'd0; h_wstrb <= 4'd0;
            s_axi_bvalid <= 1'b0; s_axi_bresp <= OKAY;
            s_axi_rvalid <= 1'b0; s_axi_rresp <= OKAY; s_axi_rdata <= 32'd0; s_axi_rlast <= 1'b0;
            l_aw <= 1'b0; l_w <= 1'b0; l_ar <= 1'b0; l_b <= 1'b0; l_r <= 1'b0; l_mac <= 1'b0;
            l_addr <= 16'd0; l_wdata <= 32'd0; l_wstrb <= 4'd0;
            mode <= 1'b0; sink <= 1'b0; inj_armed <= 1'b0; inj_byte <= 16'd0;
            lat <= 8'd0; depth <= 3'd1;
            err_lo <= 32'd0; err_hi <= 32'd0; err_resp <= 2'b10;
        end else begin
            case (h_st)
                H_IDLE: begin
                    h_resp <= OKAY;
                    if (s_axi_arvalid) begin
                        h_st <= H_RBEAT; h_wr <= 1'b0; h_addr <= s_axi_araddr; h_left <= s_axi_arlen;
                    end else if (s_axi_awvalid) begin
                        h_st <= H_WBEAT; h_wr <= 1'b1; h_addr <= s_axi_awaddr; h_left <= s_axi_awlen;
                    end
                end
                H_WBEAT, H_RBEAT: begin
                    if (h_st == H_RBEAT || s_axi_wvalid) begin
                        if (h_st == H_WBEAT) begin
                            h_wdata <= s_axi_wdata; h_wstrb <= s_axi_wstrb; h_wlast <= s_axi_wlast;
                        end
                        h_st <= H_WAIT;
                        // start the word access
                        if (h_sel_core || h_sel_mac) begin
                            l_mac   <= h_sel_mac;
                            l_addr  <= h_addr[15:0];
                            l_wdata <= s_axi_wdata;
                            l_wstrb <= s_axi_wstrb;
                            l_aw    <= h_st == H_WBEAT;
                            l_w     <= h_st == H_WBEAT;
                            l_b     <= h_st == H_WBEAT;
                            l_ar    <= h_st == H_RBEAT;
                            l_r     <= h_st == H_RBEAT;
                        end else if (h_sel_mem)
                            h_mem_pend <= 1'b1;
                    end
                end
                H_WAIT: begin
                    if (h_sel_core || h_sel_mac) begin
                        // a response may come with the request's handshake
                        // (emacZero raises ARREADY and RVALID together), so
                        // it is taken whenever it shows
                        if (l_aw && (l_mac ? e_awready : c_awready)) l_aw <= 1'b0;
                        if (l_w && (l_mac ? e_wready : c_wready))    l_w  <= 1'b0;
                        if (l_ar && (l_mac ? e_arready : c_arready)) l_ar <= 1'b0;
                        if (l_b && (l_mac ? e_bvalid : c_bvalid)) begin
                            l_b <= 1'b0;
                            beat_done(l_mac ? e_bresp : c_bresp, 32'd0);
                        end
                        if (l_r && (l_mac ? e_rvalid : c_rvalid)) begin
                            l_r <= 1'b0;
                            beat_done(l_mac ? e_rresp : c_rresp, l_mac ? e_rdata : c_rdata);
                        end
                    end else if (h_sel_mem) begin
                        if (h_mem_go) begin
                            h_mem_pend <= 1'b0;
                            if (h_wr)
                                beat_done(OKAY, 32'd0);
                            else
                                h_mem_rd <= 1'b1;
                        end
                        if (h_mem_rd) begin
                            h_mem_rd <= 1'b0;
                            beat_done(OKAY, a_rdata);
                        end
                    end else if (h_sel_har) begin
                        if (h_wr)
                            case (h_addr[6:2])
                                5'h02: if (h_wstrb[0]) begin mode <= h_wdata[0]; sink <= h_wdata[1]; end
                                5'h03: begin inj_armed <= h_wdata[31]; inj_byte <= h_wdata[15:0]; end
                                5'h04: err_lo <= h_wdata;
                                5'h05: err_hi <= h_wdata;
                                5'h06: err_resp <= h_wdata[1:0];
                                5'h10: begin
                                    if (h_wstrb[0]) lat   <= h_wdata[7:0];
                                    if (h_wstrb[1]) depth <= h_wdata[10:8];
                                end
                                default: ;
                            endcase
                        beat_done(OKAY, har_rdata);
                    end else
                        beat_done(DECERR, 32'd0);
                end
                H_RRESP: begin
                    if (s_axi_rready) begin
                        s_axi_rvalid <= 1'b0;
                        if (h_left == 8'd0)
                            h_st <= H_IDLE;
                        else begin
                            h_left <= h_left - 8'd1;
                            h_st <= H_RBEAT;
                        end
                    end
                end
                H_B: begin
                    if (s_axi_bready) begin
                        s_axi_bvalid <= 1'b0;
                        h_st <= H_IDLE;
                    end
                end
                default: h_st <= H_IDLE;
            endcase

            // the injected TUSER is used once, by the next loopback packet
            if (!mode && rx_hs && rx_tlast)
                inj_armed <= 1'b0;
            if (har_wr && h_addr[6:2] == 5'h03)
                inj_armed <= h_wdata[31];
        end
    end

    // ---- loopback position, counters, PHY reset ----------------------------
    reg [24:0] phy_cnt;

    always @(posedge clk) begin
        if (!rst_n) begin
            lb_pos <= 16'd0;
            cycles <= 32'd0; tx_pkts <= 32'd0; rx_pkts <= 32'd0; irq_edges <= 32'd0;
            tx_first <= 32'd0; rx_last <= 32'd0; tx_bytes <= 32'd0; tx_seen <= 1'b0; irq_q <= 1'b0;
            tx_last <= 32'd0; max_rd <= 4'd0; max_wr <= 4'd0;
            tx_user_last <= 16'd0; tx_user_mid <= 16'd0;
            phy_cnt <= 25'd0; phy_rst_n <= 1'b0;
        end else begin
            if (rx_hs)
                lb_pos <= rx_tlast ? 16'd0 : lb_pos + 16'd1;
            cycles <= cycles + 32'd1;
            irq_q  <= irq;
            if (do_clear) begin
                tx_pkts <= 32'd0; rx_pkts <= 32'd0; irq_edges <= 32'd0;
                tx_first <= 32'd0; rx_last <= 32'd0; tx_bytes <= 32'd0; tx_seen <= 1'b0;
                tx_last <= 32'd0; max_rd <= 4'd0; max_wr <= 4'd0;
                tx_user_last <= 16'd0; tx_user_mid <= 16'd0;
            end else begin
                if (ar_hs && rd_fl + 4'd1 > max_rd)
                    max_rd <= rd_fl + 4'd1;
                if (aw_hs && wr_fl + 4'd1 > max_wr)
                    max_wr <= wr_fl + 4'd1;
                if (tx_hs) begin
                    tx_bytes <= tx_bytes + 32'd1;
                    if (tx_tlast) begin tx_pkts <= tx_pkts + 32'd1; tx_last <= cycles; end
                    if (!tx_seen) begin tx_first <= cycles; tx_seen <= 1'b1; end
                    if (tx_tuser && tx_tlast && tx_user_last != 16'hFFFF)
                        tx_user_last <= tx_user_last + 16'd1;
                    if (tx_tuser && !tx_tlast && tx_user_mid != 16'hFFFF)
                        tx_user_mid <= tx_user_mid + 16'd1;
                end
                if (rx_hs && rx_tlast) begin
                    rx_pkts <= rx_pkts + 32'd1;
                    rx_last <= cycles;
                end
                if (irq && !irq_q)
                    irq_edges <= irq_edges + 32'd1;
            end
            if (phy_cnt < PHY_RST_CYCLES[24:0])
                phy_cnt <= phy_cnt + 25'd1;
            else
                phy_rst_n <= 1'b1;
        end
    end

endmodule

`default_nettype wire
