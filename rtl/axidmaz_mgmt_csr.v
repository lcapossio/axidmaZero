// axidmaZero - management CSR block (AXI4-Lite slave)
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The core's AXI4-Lite slave (docs/abi.md sections 5 and 6). It holds the
// management registers and forwards the queue apertures to the queue
// blocks:
//
//   - 0x0000..0x0FFF: identification and limits (ID .. COUNTER_INFO),
//     GLOBAL_CTRL, GLOBAL_STATUS, IRQ_PENDING, WATCHDOG_US, SNAPSHOT and
//     the fault record (FAULT_INFO, FAULT_SEQ, FAULT_ADDR_LO/HI), and
//     optional address windows writable while all queues are DISABLED.
//   - 0x1000 + q*0x400, q < NUM_QUEUES: queue q's registers. A write is
//     passed on as one q_wr_en clock (registered, with the B response);
//     a read presents q_rd_q/q_rd_addr and samples q_rd_data, which is
//     combinational in the queue blocks, one clock after the AR handshake.
//   - Every other offset reads 0 and ignores writes, both OKAY.
//
// Write channel: AW and W are accepted independently, in either order; one
// B response is returned once both have arrived. Command registers
// (GLOBAL_CTRL, SNAPSHOT) act only on a full-word write (WSTRB = 4'hF);
// WATCHDOG_US and the W1C bits of FAULT_INFO follow the byte strobes. A
// queue write waits while reset_busy is set (global reset in progress),
// so it never lands in a queue being reset; management writes and all
// reads go on. Reads are independent of writes, one at a time.
//
// Global reset: soft_reset pulses on a full-word GLOBAL_CTRL write with
// RESET set, unless reset_busy (a RESET written while one runs is part of
// it, so a write on the reset's last clock cannot start another). The
// management registers themselves keep their values across it: IRQ_EN
// follows the GLOBAL_CTRL write, WATCHDOG_US and the fault record stay.
//
// Fault record (abi.md section 12): rec_* carry each queue's fault events
// of one clock (rec_n of them). The lowest queue with an event is the
// candidate. A W1C write of VALID/OVERFLOW applies first; then, if VALID
// is clear, the candidate is recorded and OVERFLOW is set if more than
// one event came on that clock; if VALID is set, OVERFLOW is set.
// FAULT_SEQ is 0 for an event without a sequence. FAULT_ADDR_LO/HI read
// the copy latched by SNAPSHOT, so a 64-bit read is consistent.
//
// IRQ_PENDING bit q is queue q's enabled pending causes, readable whatever
// IRQ_EN says. irq aggregates all queues; irq_vector groups them by route.
// Reset is synchronous, active low.

`timescale 1ns/1ps

module axidmaz_mgmt_csr #(
    parameter integer   NUM_QUEUES    = 2,
    parameter integer   NUM_VECTORS   = 1,
    parameter integer   MAX_GATHER    = 1,
    parameter integer   NUM_WINDOWS   = 0,
    parameter integer   Q_ADDR_BITS   = 32,
    parameter integer   P_ADDR_BITS   = 32,
    parameter integer   MM_BYTES_LOG2 = 3,
    parameter integer   ST_BYTES_LOG2 = 0,
    parameter integer   RING_LOG2_MAX = 4,
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   COUNTER_BITS  = 0,         // queue counter width (0 = no counters)
    parameter [31:0]    CAPS0         = 32'h0,
    parameter integer   HAS_FRAME     = 0,
    parameter [31:0]    FORMATS       = 32'h0,     // frame formats (FORMATS register)
    parameter [31:0]    FRAME_MAX_LINE_BYTES = 32'd0,
    parameter [31:0]    FRAME_MAX_LINES      = 32'd0,
    parameter [31:0]    CLK_HZ        = 32'd100_000_000,
    parameter [31:0]    TS_FREQ       = 32'd0,
    parameter integer   SHARED_ADDR_READ = 0,
    parameter integer   SHARED_REGION_CHECK = 0,
    // derived, do not override
    parameter integer   NQ_W          = (NUM_QUEUES < 1) ? 1 : NUM_QUEUES,
    parameter integer   NW_W          = (NUM_WINDOWS < 1) ? 1 : NUM_WINDOWS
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

    // queue register port
    output reg         q_wr_en,
    output reg  [3:0]  q_wr_q,
    output reg  [9:0]  q_wr_addr,
    output reg  [31:0] q_wr_data,
    output reg  [3:0]  q_wr_strb,
    output wire [3:0]  q_rd_q,
    output wire [9:0]  q_rd_addr,
    input  wire [31:0] q_rd_data,       // queue q_rd_q at q_rd_addr
    input  wire [NQ_W-1:0] q_disabled, // allows configuration writes to each queue

    // core state
    input  wire        reset_busy,      // GLOBAL_STATUS.RESET_BUSY
    input  wire        any_fault,       // GLOBAL_STATUS.ANY_FAULT
    input  wire        all_disabled,    // GLOBAL_STATUS.ALL_DISABLED
    input  wire [NQ_W-1:0] q_irq,       // IRQ_PENDING

    // fault events, per queue
    input  wire [NQ_W-1:0]    rec_valid,
    input  wire [3*NQ_W-1:0]  rec_n,
    input  wire [8*NQ_W-1:0]  rec_class,
    input  wire [2*NQ_W-1:0]  rec_resp,
    input  wire [NQ_W-1:0]    rec_has_seq,
    input  wire [32*NQ_W-1:0] rec_seq,
    input  wire [64*NQ_W-1:0] rec_addr,

    output reg         irq_en,          // GLOBAL_CTRL.IRQ_EN
    output wire        irq,             // IRQ_EN and any IRQ_PENDING bit
    output reg  [31:0] watchdog_us,     // WATCHDOG_US
    output reg         soft_reset,      // one-cycle pulse on GLOBAL_CTRL.RESET

    output wire [64*NW_W-1:0] win_base, win_limit,
    output wire [NW_W-1:0]    win_en, win_read, win_write, win_queue, win_payload,
    output wire [NUM_VECTORS-1:0] irq_vector
);

`include "axidmazero_abi.vh"
`include "axidmaz_check.vh"

    // 32-bit copies; the register fields below take the low byte of each.
    localparam [31:0] NQ  = NUM_QUEUES;
    localparam [31:0] NV  = NUM_VECTORS;
    localparam [31:0] NG  = MAX_GATHER;
    localparam [31:0] NW  = NUM_WINDOWS;
    localparam [31:0] QAB = Q_ADDR_BITS;
    localparam [31:0] PAB = P_ADDR_BITS;
    localparam [31:0] MMB = MM_BYTES_LOG2;
    localparam [31:0] STB = ST_BYTES_LOG2;
    localparam [31:0] RLN = AXDZ_RING_LOG2_MIN;
    localparam [31:0] RLX = RING_LOG2_MAX;
    localparam [31:0] SQB = $clog2(AXDZ_PKT_SQ_SIZE);
    localparam [31:0] CQB = $clog2(AXDZ_PKT_CQ_SIZE);
    localparam [31:0] RSR = AXDZ_PKT_SQ_REV;
    localparam [31:0] RCR = AXDZ_PKT_CQ_REV;
    localparam [31:0] RFS = (HAS_FRAME != 0) ? AXDZ_FRAME_SQ_REV : 0;
    localparam [31:0] RFC = (HAS_FRAME != 0) ? AXDZ_FRAME_CQ_REV : 0;
    localparam [31:0] MXL = MAX_LEN;
    localparam [31:0] CTB = COUNTER_BITS;

    // ------------------------------------------------------------------
    // Build parameter checks (docs/architecture.md section 8; the model's
    // build.build_errors applies the same rules). $error stops synthesis
    // and Verilator at elaboration; Icarus ignores elaboration tasks, so
    // the initial $fatal stops its simulation instead.
    // ------------------------------------------------------------------
    localparam C_GATHER  = CAPS0[AXDZ_CAP_TX_GATHER_BIT];
    localparam C_WINDOWS = CAPS0[AXDZ_CAP_ADDR_WINDOWS_BIT];
    localparam C_OFFSET  = CAPS0[AXDZ_CAP_RX_OFFSET_BIT];
    localparam C_FRAME   = CAPS0[AXDZ_CAP_FRAME_WRITE_BIT] | CAPS0[AXDZ_CAP_FRAME_READ_BIT];
    localparam C_FR_ONLY = CAPS0[AXDZ_CAP_PAGE_LIST_BIT] | CAPS0[AXDZ_CAP_TIMESTAMP_BIT];
    localparam C_REPEAT  = CAPS0[AXDZ_CAP_FRAME_REPEAT_BIT];
    localparam C_READ    = CAPS0[AXDZ_CAP_FRAME_READ_BIT];
    localparam C_TS      = CAPS0[AXDZ_CAP_TIMESTAMP_BIT];
    localparam C_CNT     = CAPS0[AXDZ_CAP_COUNTERS_BIT];
    localparam C_WD      = CAPS0[AXDZ_CAP_WATCHDOG_BIT];       // without it WATCHDOG_US stays 0 (off)
    localparam C_FD      = CAPS0[AXDZ_CAP_FAULT_DETAIL_BIT];   // without it the fault record stays 0
    localparam C_ROUTE   = CAPS0[AXDZ_CAP_IRQ_ROUTING_BIT];

    generate
        `AXDZ_CHECK(bad_caps, (CAPS0 & ~AXDZ_CAPS0_DEFINED) != 0, "CAPS0 sets undefined bits")
        `AXDZ_CHECK(bad_queues, NUM_QUEUES < 1 || NUM_QUEUES > 16, "NUM_QUEUES must be 1..16")
        `AXDZ_CHECK(bad_vectors, NUM_VECTORS < 1 || NUM_VECTORS > 16, "NUM_VECTORS must be 1..16")
        `AXDZ_CHECK(bad_gather, MAX_GATHER < 1 || MAX_GATHER > 255, "MAX_GATHER must be 1..255")
        `AXDZ_CHECK(bad_windows, NUM_WINDOWS < 0 || NUM_WINDOWS > 16, "NUM_WINDOWS must be 0..16")
        `AXDZ_CHECK(bad_addr, Q_ADDR_BITS < 32 || Q_ADDR_BITS > 64 || P_ADDR_BITS < 32 || P_ADDR_BITS > 64,
                    "address widths must be 32..64")
        `AXDZ_CHECK(bad_mm, MM_BYTES_LOG2 < 2 || MM_BYTES_LOG2 > 6, "MM_BYTES_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_st, ST_BYTES_LOG2 < 0 || ST_BYTES_LOG2 > 6, "ST_BYTES_LOG2 must be 0..6")
        `AXDZ_CHECK(bad_ring, RING_LOG2_MAX < AXDZ_RING_LOG2_MIN || RING_LOG2_MAX > AXDZ_RING_LOG2_MAX,
                    "RING_LOG2_MAX out of the ABI ring range")
        `AXDZ_CHECK(bad_len, MAX_LEN == 0, "MAX_LEN must be non-zero")
        `AXDZ_CHECK(bad_cnt_cap, (COUNTER_BITS != 0) != C_CNT, "CAPS0.COUNTERS if and only if COUNTER_BITS != 0")
        `AXDZ_CHECK(bad_cnt_bits, COUNTER_BITS != 0 && (COUNTER_BITS < 32 || COUNTER_BITS > 64),
                    "COUNTER_BITS must be 0 or 32..64")
        `AXDZ_CHECK(bad_gather_cap, (MAX_GATHER > 1) != C_GATHER, "CAPS0.TX_GATHER if and only if MAX_GATHER > 1")
        `AXDZ_CHECK(bad_window_cap, (NUM_WINDOWS > 0) != C_WINDOWS,
                    "CAPS0.ADDR_WINDOWS if and only if NUM_WINDOWS > 0")
        `AXDZ_CHECK(bad_offset_cap, C_OFFSET && ST_BYTES_LOG2 > 1, "CAPS0.RX_OFFSET needs an 8- or 16-bit stream")
        `AXDZ_CHECK(bad_frame_cap, (HAS_FRAME != 0) != C_FRAME,
                    "HAS_FRAME if and only if CAPS0.FRAME_WRITE or FRAME_READ")
        `AXDZ_CHECK(bad_frame_lim, HAS_FRAME != 0 && (FORMATS == 0 || FRAME_MAX_LINE_BYTES == 0 || FRAME_MAX_LINES == 0),
                    "a frame build needs FORMATS and FRAME_MAX_* non-zero")
        `AXDZ_CHECK(bad_frame_lines, HAS_FRAME != 0 && FRAME_MAX_LINES > 32'd65536,
                    "FRAME_MAX_LINES must be at most 65536 (16-bit line tag)")
        `AXDZ_CHECK(bad_formats, HAS_FRAME != 0 && (FORMATS & ~AXDZ_FORMATS_DEFINED) != 0,
                    "FORMATS sets undefined bits")
        `AXDZ_CHECK(bad_frame_only, C_FR_ONLY && HAS_FRAME == 0, "PAGE_LIST and TIMESTAMP need frame queues")
        `AXDZ_CHECK(bad_repeat, C_REPEAT && !C_READ, "FRAME_REPEAT needs FRAME_READ")
        `AXDZ_CHECK(bad_ts, (TS_FREQ != 0) != C_TS, "CAPS0.TIMESTAMP if and only if TS_FREQ != 0")
        `AXDZ_CHECK(bad_clk, CLK_HZ == 0, "CLK_HZ must be non-zero")
        `AXDZ_CHECK(bad_shared_regions, SHARED_REGION_CHECK != 0 && SHARED_ADDR_READ == 0,
                    "shared region check requires the packet queue address bank")
        `AXDZ_CHECK(bad_address_bank, SHARED_ADDR_READ != 0 && (NUM_QUEUES != 2 || Q_ADDR_BITS != 32),
                    "shared address readback requires two queues and 32-bit queue addresses")
    endgenerate

    // ------------------------------------------------------------------
    // Address decode
    // ------------------------------------------------------------------
    // queue aperture: 0x1000 + q*0x400 for q < NUM_QUEUES
    function is_queue;
        // a: address bits [15:10]
        input [5:0] a;
        begin
            is_queue = a[5:2] != 4'd0 && {26'd0, a} < (NQ + 32'd4);
        end
    endfunction

    function [3:0] queue_of;
        input [3:0] a;          // address bits [13:10]
        begin
            queue_of = a[3:0] - 4'd4;
        end
    endfunction

    // ------------------------------------------------------------------
    // Write channel
    // ------------------------------------------------------------------
    // Capture W on its handshake, including when AW and W arrive together.
    // The captured data is held through the B response.
    reg        aw_held, w_held;
    reg [15:0] aw_addr;
    wire       csr_init_done, cfg_wait, cfg_reject;

    assign s_axil_awready = csr_init_done && !aw_held && !s_axil_bvalid;
    assign s_axil_wready  = csr_init_done && !w_held  && !s_axil_bvalid;
    assign s_axil_bresp   = 2'b00;

    wire aw_fire = s_axil_awvalid && s_axil_awready;
    wire w_fire  = s_axil_wvalid  && s_axil_wready;
    wire aw_have = aw_held || aw_fire;
    wire w_have  = w_held  || w_fire;
    wire [15:0] wr_addr = aw_held ? aw_addr : s_axil_awaddr;
    wire [31:0] wr_data = w_held  ? q_wr_data : s_axil_wdata;
    wire [3:0]  wr_strb = w_held  ? q_wr_strb : s_axil_wstrb;
    wire        wr_q    = is_queue(wr_addr[15:10]);
    wire        wr_go   = aw_have && w_have && !(wr_q && reset_busy) && !cfg_wait;
    wire        wr_full = (wr_strb == 4'hF);
    wire [15:0] wr_reg  = {wr_addr[15:2], 2'b00};

    wire wr_ctrl = wr_go && wr_reg == AXDZ_REG_GLOBAL_CTRL && wr_full;
    wire wr_snap = wr_go && wr_reg == AXDZ_REG_SNAPSHOT && wr_full && wr_data[0];
    wire wr_wd   = wr_go && wr_reg == AXDZ_REG_WATCHDOG_US;
    wire wr_fi   = wr_go && wr_reg == AXDZ_REG_FAULT_INFO && wr_strb[0];

    always @(posedge clk) begin
        if (!rst_n) begin
            aw_held       <= 1'b0;
            w_held        <= 1'b0;
            aw_addr       <= 16'd0;
            s_axil_bvalid <= 1'b0;
            q_wr_en       <= 1'b0;
            q_wr_q        <= 4'd0;
            q_wr_addr     <= 10'd0;
            q_wr_data     <= 32'd0;
            q_wr_strb     <= 4'd0;
            irq_en        <= 1'b0;
            soft_reset    <= 1'b0;
            watchdog_us   <= C_WD ? AXDZ_REG_WATCHDOG_US_RESET_VALUE : 32'd0;
        end else begin
            soft_reset <= 1'b0;
            q_wr_en    <= 1'b0;
            if (s_axil_bvalid && s_axil_bready)
                s_axil_bvalid <= 1'b0;
            if (w_fire) begin
                q_wr_data <= s_axil_wdata;
                q_wr_strb <= s_axil_wstrb;
            end

            if (wr_go) begin
                aw_held       <= 1'b0;
                w_held        <= 1'b0;
                s_axil_bvalid <= 1'b1;
                q_wr_en       <= wr_q;
                // An invalid CONFIGURE has the same CMD_ERR and no state change
                // as an unrecognized Q_CMD. Deliver the result on the normal port.
                if (cfg_reject)
                    q_wr_data <= 32'hffffffff;
                q_wr_q        <= queue_of(wr_addr[13:10]);
                q_wr_addr     <= {wr_addr[9:2], 2'b00};
            end else begin
                if (aw_fire) begin
                    aw_held <= 1'b1;
                    aw_addr <= s_axil_awaddr;
                end
                if (w_fire)
                    w_held <= 1'b1;
            end
            if (wr_ctrl) begin
                irq_en     <= wr_data[AXDZ_GLOBAL_CTRL_IRQ_EN_LSB];
                soft_reset <= wr_data[AXDZ_GLOBAL_CTRL_RESET_LSB] && !reset_busy;
            end
            if (wr_wd && C_WD) begin
                if (wr_strb[0]) watchdog_us[7:0]   <= wr_data[7:0];
                if (wr_strb[1]) watchdog_us[15:8]  <= wr_data[15:8];
                if (wr_strb[2]) watchdog_us[23:16] <= wr_data[23:16];
                if (wr_strb[3]) watchdog_us[31:24] <= wr_data[31:24];
            end
        end
    end

    // ------------------------------------------------------------------
    // Fault record
    // ------------------------------------------------------------------
    reg        f_valid, f_ovf;
    reg [3:0]  f_queue;
    reg [1:0]  f_resp;
    reg [7:0]  f_class;
    reg [31:0] f_seq;
    reg [63:0] f_addr, f_addr_snap;

    // the lowest queue with an event, and the events of this clock
    reg        e_any;
    reg [7:0]  e_n;
    reg [3:0]  e_queue;
    reg [1:0]  e_resp;
    reg [7:0]  e_class;
    reg [31:0] e_seq;
    reg [63:0] e_addr;
    integer    i;
    always @(*) begin
        e_any   = 1'b0;
        e_n     = 8'd0;
        e_queue = 4'd0;
        e_resp  = 2'd0;
        e_class = 8'd0;
        e_seq   = 32'd0;
        e_addr  = 64'd0;
        for (i = NUM_QUEUES - 1; i >= 0; i = i - 1)
            if (rec_valid[i]) begin
                e_any   = 1'b1;
                e_n     = e_n + {5'd0, rec_n[3*i +: 3]};
                e_queue = i[3:0];
                e_resp  = rec_resp[2*i +: 2];
                e_class = rec_class[8*i +: 8];
                e_seq   = rec_has_seq[i] ? rec_seq[32*i +: 32] : 32'd0;
                e_addr  = rec_addr[64*i +: 64];
            end
    end

    wire clr_valid = wr_fi && wr_data[AXDZ_FAULT_INFO_VALID_LSB];
    wire clr_ovf   = wr_fi && wr_data[AXDZ_FAULT_INFO_OVERFLOW_LSB];
    wire valid_c   = f_valid && !clr_valid;
    wire ovf_c     = f_ovf && !clr_ovf;

    always @(posedge clk) begin
        if (!rst_n) begin
            f_valid     <= 1'b0;
            f_ovf       <= 1'b0;
            f_queue     <= 4'd0;
            f_resp      <= 2'd0;
            f_class     <= 8'd0;
            f_seq       <= 32'd0;
            f_addr      <= 64'd0;
            f_addr_snap <= 64'd0;
        end else if (C_FD) begin
            f_valid <= valid_c || e_any;
            f_ovf   <= ovf_c || (e_any && (valid_c || e_n > 8'd1));
            if (e_any && !valid_c) begin
                f_queue <= e_queue;
                f_resp  <= e_resp;
                f_class <= e_class;
                f_seq   <= e_seq;
                f_addr  <= e_addr;
            end
            if (wr_snap)
                f_addr_snap <= f_addr;
        end
    end

    // ------------------------------------------------------------------
    // Read channel: AR is registered, the register sampled a clock later
    // ------------------------------------------------------------------
    reg        rd_pend, ar_queue;
    reg [15:0] ar_addr;

    assign s_axil_arready = csr_init_done && !rd_pend && !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;
    assign q_rd_q         = queue_of(ar_addr[13:10]);
    assign q_rd_addr      = {ar_addr[9:2], 2'b00};

    wire [31:0] irq_pend = {{(32 - NQ_W){1'b0}}, q_irq};
    assign irq = irq_en && |q_irq;

    wire [31:0] queue_data;
    generate
        if (SHARED_ADDR_READ != 0) begin : g_queue_addresses
            // The three base/address pairs occupy six consecutive words.
            // A single AXI-Lite port reads them, so both queues can use the
            // same LUTRAM. The queues retain their low words for live use.
            wire [7:0] w_word = q_wr_addr[9:2];
            wire [7:0] r_word = q_rd_addr[9:2];
            wire       wr_address = w_word >= AXDZ_QREG_SQ_BASE_LO[9:2] &&
                                    w_word <= AXDZ_QREG_STATUS_ADDR_HI[9:2];
            wire       rd_address = r_word >= AXDZ_QREG_SQ_BASE_LO[9:2] &&
                                    r_word <= AXDZ_QREG_STATUS_ADDR_HI[9:2];
            wire [3:0] wr_slot = {q_wr_q[0], w_word[2:0]};
            wire [3:0] rd_slot = {q_rd_q[0], r_word[2:0]};
            localparam [2:0] SIZE_SLOT = AXDZ_QREG_RING_SIZE[4:2];
            wire store_size = SHARED_REGION_CHECK != 0 && w_word == AXDZ_QREG_RING_SIZE[9:2];
            wire store = q_wr_en && q_disabled[q_wr_q[0]] && (wr_address || store_size);
            // Scrub the bank at hard reset behind AXI-Lite backpressure.
            // A queue reset preserves configuration, including readback.
            reg [4:0] init_index;
            assign csr_init_done = init_index[4];
            always @(posedge clk) begin
                if (!rst_n)
                    init_index <= 5'd0;
                else if (!csr_init_done)
                    init_index <= init_index + 1'b1;
            end
            wire [3:0] write_slot = csr_init_done ? wr_slot : init_index[3:0];
            wire [3:0] bank_slot;
            wire [31:0] address_word;
            if (SHARED_REGION_CHECK != 0) begin : g_check_regions
                // Phase 1 reads RING_SIZE. Phases 2..7 read SQ_LO, SQ_HI,
                // CQ_LO, CQ_HI, STATUS_LO, STATUS_HI. A pending MMIO read
                // owns the bank on its response clock; resume on the next.
                reg [3:0] phase;
                reg [4:0] sq_size, cq_size;
                reg good;
                wire check = aw_have && w_have && wr_q && !reset_busy && q_disabled[wr_addr[10]] &&
                             wr_reg[9:0] == AXDZ_QREG_Q_CMD[9:0] && wr_full &&
                             wr_data == {28'd0, AXDZ_QCMD_CONFIGURE};
                wire scanning = phase != 0 && !phase[3] && !rd_pend;
                wire [2:0] slot = phase == 1 ? SIZE_SLOT : phase[2:0] + 3'd2;
                assign bank_slot = scanning ? {wr_addr[10], slot} : rd_slot;
                assign cfg_wait = check && !phase[3];
                assign cfg_reject = check && phase[3] && !good;

                // An aligned 32-bit packet ring of N 32-byte entries fits
                // exactly when base <= 2^32 - 32*N. The only variable bits
                // in that upper limit lie between the minimum and maximum
                // supported ring sizes. An aligned 64-byte status always fits.
                wire [4:0] size = phase == 2 ? sq_size : cq_size;
                wire [31:0] limit;
                genvar bit_index;
                for (bit_index = 0; bit_index < 32; bit_index = bit_index + 1) begin : g_limit
                    assign limit[bit_index] = bit_index < AXDZ_RING_LOG2_MIN + 5 ? 1'b0 :
                                              bit_index >= RING_LOG2_MAX + 5 ? 1'b1 :
                                              size <= bit_index - 5;
                end
                wire ring_ok = size >= AXDZ_RING_LOG2_MIN && size <= RING_LOG2_MAX && address_word <= limit;
                wire word_ok = phase[0] ? address_word == 0
                             : address_word[5:0] == 0 && (phase == 6 || ring_ok);
                always @(posedge clk) begin
                    if (!rst_n || !check || phase[3]) begin
                        phase <= 4'd0;
                        good <= 1'b1;
                    end else if (phase == 0 || scanning) begin
                        phase <= phase + 1'b1;
                        if (phase == 1) begin
                            sq_size <= address_word[AXDZ_RING_SIZE_SQ_LOG2_LSB +: 5];
                            cq_size <= address_word[AXDZ_RING_SIZE_CQ_LOG2_LSB +: 5];
                        end else if (phase != 0)
                            good <= good && word_ok;
                    end
                end
            end else begin : g_local_regions
                assign bank_slot = rd_slot;
                assign {cfg_wait, cfg_reject} = 2'b00;
            end
            wire [31:0] init_value = SHARED_REGION_CHECK != 0 && init_index[2:0] == SIZE_SLOT
                                   ? AXDZ_QREG_RING_SIZE_RESET_VALUE : 32'd0;
            genvar lane;
            for (lane = 0; lane < 4; lane = lane + 1) begin : g_byte
                (* ram_style = "distributed" *) reg [7:0] bytes [0:15];
                wire [7:0] data = csr_init_done ? q_wr_data[8*lane +: 8] : init_value[8*lane +: 8];
                wire       write_byte = !csr_init_done || (store && q_wr_strb[lane]);
                always @(posedge clk) if (rst_n && write_byte)
                    bytes[write_slot] <= data;
                assign address_word[8*lane +: 8] = bytes[bank_slot];
            end
            assign queue_data = (rd_address ? address_word : 32'd0) | q_rd_data;
        end else begin : g_queue_csr_local
            assign csr_init_done = 1'b1;
            assign {cfg_wait, cfg_reject} = 2'b00;
            assign queue_data = q_rd_data;
            wire unused_states = &{1'b0, q_disabled};
        end
    endgenerate

    wire [63:0] irq_routes;
    generate
        if (C_ROUTE && NUM_VECTORS > 1) begin : g_irq_route
            localparam integer VW = $clog2(NUM_VECTORS);
            wire wr_lo = wr_go && wr_reg == AXDZ_REG_IRQ_ROUTE0;
            wire wr_hi = wr_go && wr_reg == AXDZ_REG_IRQ_ROUTE1;
            wire [VW-1:0] route [0:NQ_W-1];
            genvar q, v;
            for (q = 0; q < 16; q = q + 1) begin : g_route
                if (q < NUM_QUEUES) begin : g_queue
                    localparam integer NIBBLE = q % 8;
                    wire [3:0] new_route = wr_data[4*NIBBLE +: 4];
                    reg [VW-1:0] selected;
                    always @(posedge clk) begin
                        if (!rst_n)
                            selected <= {VW{1'b0}};
                        else if ((q < 8 ? wr_lo : wr_hi) && wr_strb[NIBBLE/2] &&
                                 {1'b0, new_route} < NV[4:0])
                            selected <= new_route[VW-1:0];
                    end
                    assign route[q] = selected;
                    assign irq_routes[4*q +: 4] = {{(4-VW){1'b0}}, selected};
                end else begin : g_absent
                    assign irq_routes[4*q +: 4] = 4'd0;
                end
            end
            for (v = 0; v < NUM_VECTORS; v = v + 1) begin : g_vector
                localparam [VW-1:0] VECTOR = v;
                wire [NQ_W-1:0] sources;
                for (q = 0; q < NUM_QUEUES; q = q + 1) begin : g_source
                    assign sources[q] = q_irq[q] && route[q] == VECTOR;
                end
                assign irq_vector[v] = irq_en && |sources;
            end
        end else begin : g_irq_aggregate
            assign irq_routes = 64'd0;
            assign irq_vector = {{(NUM_VECTORS-1){1'b0}}, irq};
        end
    endgenerate

    // Each window compares its own CSR address. Its stable configuration
    // goes to both movers, which already check command ranges in setup.
    wire [31:0] win_rd;
    generate
        if (NUM_WINDOWS > 0) begin : g_windows
            wire [31:0] words [0:NW_W-1];
            reg  [31:0] combined;
            integer w;
            always @(*) begin
                combined = 32'd0;
                for (w = 0; w < NW_W; w = w + 1)
                    combined = combined | words[w];
            end
            assign win_rd = combined;

            genvar k;
            for (k = 0; k < NW_W; k = k + 1) begin : g_win
                localparam [15:0] SLOT = AXDZ_WINDOW_BASE + k * AXDZ_WINDOW_STRIDE;
                wire wr_win = wr_go && all_disabled && wr_reg[15:5] == SLOT[15:5];
                wire rd_win = ar_addr[15:5] == SLOT[15:5];
                reg [31:0] bound [0:3];
                reg [4:0]  ctl;

                genvar j;
                for (j = 0; j < 4; j = j + 1) begin : g_bound
                    localparam [1:0] WORD = j;
                    integer b;
                    always @(posedge clk) begin
                        if (!rst_n)
                            bound[j] <= 32'd0;
                        else if (wr_win && !wr_reg[4] && wr_reg[3:2] == WORD)
                            for (b = 0; b < 4; b = b + 1)
                                if (wr_strb[b])
                                    bound[j][8*b +: 8] <= wr_data[8*b +: 8];
                    end
                end
                always @(posedge clk) begin
                    if (!rst_n)
                        ctl <= 5'd0;
                    else if (wr_win && wr_reg[4:0] == AXDZ_WIN_CTRL[4:0] && wr_strb[0])
                        ctl <= wr_data[4:0];
                end

                assign win_base[64*k +: 64] = {bound[1], bound[0]};
                assign win_limit[64*k +: 64] = {bound[3], bound[2]};
                assign {win_payload[k], win_queue[k], win_write[k], win_read[k], win_en[k]} = ctl;
                assign words[k] = !rd_win ? 32'd0
                                : !ar_addr[4] ? bound[ar_addr[3:2]]
                                : ar_addr[4:2] == AXDZ_WIN_CTRL[4:2] ? {27'd0, ctl}
                                : 32'd0;
            end
        end else begin : g_no_windows
            assign win_rd = 32'd0;
            assign win_base    = {64*NW_W{1'b0}};
            assign win_limit   = {64*NW_W{1'b0}};
            assign win_en      = {NW_W{1'b0}};
            assign win_read    = {NW_W{1'b0}};
            assign win_write   = {NW_W{1'b0}};
            assign win_queue   = {NW_W{1'b0}};
            assign win_payload = {NW_W{1'b0}};
        end
    endgenerate

    reg [31:0] rd_mux;
    always @(*) begin
        case ({ar_addr[15:2], 2'b00})
            AXDZ_REG_ID:          rd_mux = AXDZ_ID;
            AXDZ_REG_VERSION:     rd_mux = AXDZ_VERSION_WORD;
            AXDZ_REG_CAPS0:       rd_mux = CAPS0;
            AXDZ_REG_QUEUE_INFO:  rd_mux = {NW[7:0], NG[7:0], NV[7:0], NQ[7:0]};
            AXDZ_REG_BUS_INFO:    rd_mux = {STB[7:0], MMB[7:0], PAB[7:0], QAB[7:0]};
            AXDZ_REG_RING_INFO:   rd_mux = {CQB[7:0], SQB[7:0], RLX[7:0], RLN[7:0]};
            AXDZ_REG_MAX_LEN:     rd_mux = MXL;
            AXDZ_REG_DESC_INFO:   rd_mux = {RFC[7:0], RFS[7:0], RCR[7:0], RSR[7:0]};
            AXDZ_REG_CLK_HZ:      rd_mux = CLK_HZ;
            AXDZ_REG_TS_FREQ:     rd_mux = TS_FREQ;
            AXDZ_REG_FORMATS:     rd_mux = (HAS_FRAME != 0) ? FORMATS : 32'd0;
            AXDZ_REG_FRAME_MAX_LINE_BYTES: rd_mux = (HAS_FRAME != 0) ? FRAME_MAX_LINE_BYTES : 32'd0;
            AXDZ_REG_FRAME_MAX_LINES:      rd_mux = (HAS_FRAME != 0) ? FRAME_MAX_LINES : 32'd0;
            AXDZ_REG_COUNTER_INFO: rd_mux = {24'd0, CTB[7:0]};
            AXDZ_REG_GLOBAL_CTRL:  rd_mux = {31'd0, irq_en};
            AXDZ_REG_GLOBAL_STATUS: rd_mux = {29'd0, all_disabled, any_fault, reset_busy};
            AXDZ_REG_IRQ_PENDING:  rd_mux = irq_pend;
            AXDZ_REG_IRQ_ROUTE0:   rd_mux = irq_routes[31:0];
            AXDZ_REG_IRQ_ROUTE1:   rd_mux = irq_routes[63:32];
            AXDZ_REG_WATCHDOG_US:  rd_mux = watchdog_us;
            AXDZ_REG_FAULT_INFO:   rd_mux = {8'd0, f_class, 6'd0, f_resp, f_queue, 2'd0, f_ovf, f_valid};
            AXDZ_REG_FAULT_SEQ:    rd_mux = f_seq;
            AXDZ_REG_FAULT_ADDR_LO: rd_mux = f_addr_snap[31:0];
            AXDZ_REG_FAULT_ADDR_HI: rd_mux = f_addr_snap[63:32];
            default:              rd_mux = win_rd;
        endcase
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            rd_pend       <= 1'b0;
            ar_addr       <= 16'd0;
            ar_queue      <= 1'b0;
            s_axil_rvalid <= 1'b0;
            s_axil_rdata  <= 32'd0;
        end else begin
            if (s_axil_arvalid && s_axil_arready) begin
                rd_pend <= 1'b1;
                ar_addr <= s_axil_araddr;
                ar_queue <= is_queue(s_axil_araddr[15:10]);
            end
            if (rd_pend) begin
                rd_pend       <= 1'b0;
                s_axil_rvalid <= 1'b1;
                s_axil_rdata  <= ar_queue ? queue_data : rd_mux;
            end else if (s_axil_rready) begin
                s_axil_rvalid <= 1'b0;
            end
        end
    end

    // Low address bits are byte lanes inside a 32-bit register.
    wire unused_ok = &{1'b0, ar_addr[1:0], wr_addr[1:0]};

endmodule
