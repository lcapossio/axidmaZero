// axidmaZero - lite channel registers and channel state machine
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One per lite channel (docs/abi_lite.md sections 6, 7, 9, 10, 13): the
// channel registers, the state machine, the completion sequence DONE, the
// interrupt causes with count/age moderation, and the first-fault record.
// The engine (axidmaz_lite_tx / axidmaz_lite_rx) does the data movement
// and reports completions, faults and quiescence; this block decides the
// state.
//
// Register port as in axidmaz_queue_csr: rd_data is combinational from
// rd_addr, a write takes effect at the edge with wr_en; offsets are the
// low 6 bits inside the channel block.
//
//   - Commands, PROD, LEN and IRQ_ARM act on full-word writes only.
//   - Ring tier: PROD is checked against DONE (the ring cannot overflow);
//     an illegal advance faults with SEQ_ILLEGAL and no sequence.
//   - Direct tier: an accepted LEN snapshots ADDR and LEN into d_addr /
//     d_len and pulses d_sub; the engine owns the transfer from there.
//     LEN.TLAST_TUSER (bit 17) is a flag only on a TX channel with TX_USER;
//     elsewhere it is a reserved bit (d_len_rsv) and reads 0.
//   - Engine faults take priority over a SEQ_ILLEGAL on the same clock
//     (the illegal PROD is acted on one clock later, with the engine's
//     registered fault); the engine has already ordered its own sources.
//   - ch_rst pulses on an accepted RESET; every register returns to its
//     reset value (the RX resynchronisation state is the engine's).

`timescale 1ns / 1ps

module axidmaz_lite_chan #(
    parameter integer IS_RX     = 0,
    parameter integer RING      = 1,       // DESCRIPTOR_RING
    parameter integer RING_LOG2 = 8,
    parameter integer DESC_STRIDE_LOG2 = 6,
    parameter integer RX_DROP   = 0,
    parameter integer TX_USER   = 0,       // TX: LEN.TLAST_TUSER is built
    parameter integer ADDR_BITS = 32       // above 32: ADDR_HI holds bits ADDR_BITS-1:32
) (
    input  wire        clk,
    input  wire        rst_n,

    // register port
    input  wire        wr_en,
    input  wire [5:0]  wr_addr,
    input  wire [31:0] wr_data,
    input  wire [3:0]  wr_strb,
    input  wire        cmd_rst,            // this wr_en is a full-strobe RESET to CMD
                                           // (decoded by the core one clock earlier)
    input  wire [5:0]  rd_addr,
    output reg  [31:0] rd_data,

    input  wire        tick,               // 1 us strobe

    // to the engine
    output wire        run,                // RUNNING
    output wire        flt_st,             // FAULT, or SEQ_ILLEGAL being taken
    output wire        ch_rst,             // accepted RESET (one clock)
    output reg  [31:0] ring_base,
    output wire [((ADDR_BITS > 32) ? ADDR_BITS - 33 : 0):0] addr_hi,  // ADDR_HI (0 when ADDR_BITS = 32)
    output reg  [15:0] prod,
    output wire        cfg_drop,           // RX: CFG.DROP_NORES, outside DISABLED and FAULT
    output wire [15:0] done_seq,           // DONE
    output reg         d_sub,              // direct: transfer submitted
    output reg  [31:0] d_addr,
    output reg  [16:0] d_len,              // {FORCE_IRQ, LEN}
    output reg         d_len_rsv,          // reserved LEN bits were set
    output wire        d_tlast_tuser,      // TX with TX_USER: LEN.TLAST_TUSER

    // from the engine
    input  wire        cpl,                // an entry completed
    input  wire        cpl_force,          // ... with FORCE_IRQ
    input  wire [15:0] cpl_bytes,          // direct result
    input  wire        cpl_bad,
    input  wire        cpl_trunc,
    input  wire        cpl_abort,
    input  wire        flt,                // fatal error
    input  wire [7:0]  flt_cls,
    input  wire        flt_seq_v,
    input  wire [15:0] flt_seq,
    input  wire [1:0]  flt_resp,
    input  wire        quiet,              // nothing admitted left, MEM_QUIET, TX at a packet boundary
    input  wire        mem_quiet,
    input  wire        stream_quiet,
    input  wire        resync,
    input  wire        nores,              // RX: a starvation episode started
    input  wire        drop_inc,           // RX: a packet dropped for want of a submission

    output wire        pending,            // IRQ_STATUS & IRQ_MASK != 0
    output wire        is_fault,
    output wire        is_disabled
);

`include "axidmazero_lite.vh"
`include "axidmaz_check.vh"

    generate
        `AXDZ_CHECK(bad_addr_bits, ADDR_BITS < 32 || ADDR_BITS > AXDZ_LITE_ADDR_BITS_MAX, "ADDR_BITS must be 32 to 64")
        `AXDZ_CHECK(bad_ring, RING != 0 && (RING_LOG2 < AXDZ_LITE_RING_LOG2_MIN || RING_LOG2 > AXDZ_LITE_RING_LOG2_MAX),
                    "RING_LOG2 out of the lite ring range")
    endgenerate

    localparam [2:0] S_DIS  = AXDZ_LITE_QSTATE_DISABLED[2:0];
    localparam [2:0] S_CFG  = AXDZ_LITE_QSTATE_CONFIGURED[2:0];
    localparam [2:0] S_RUN  = AXDZ_LITE_QSTATE_RUNNING[2:0];
    localparam [2:0] S_STOP = AXDZ_LITE_QSTATE_STOPPING[2:0];
    localparam [2:0] S_QUI  = AXDZ_LITE_QSTATE_QUIESCENT[2:0];
    localparam [2:0] S_FLT  = AXDZ_LITE_QSTATE_FAULT[2:0];

    localparam [16:0] ENTRIES = 17'd1 << (RING != 0 ? RING_LOG2 : 4);
    localparam        HAS_DROP = (IS_RX != 0) && (RX_DROP != 0);
    localparam        HAS_TXU  = (IS_RX == 0) && (TX_USER != 0);

    // the PROD legality check below relies on 2 * ENTRIES < 2^16 (the
    // 16-bit PROD and DONE): a full ring plus an advance of ENTRIES must
    // not wrap back into range
    generate
        `AXDZ_CHECK(bad_ring_seq, RING != 0 && RING_LOG2 > 14,
                    "RING_LOG2 above 14 breaks the 16-bit PROD legality check")
    endgenerate

    reg  [2:0]  state;
    wire [31:0] ahi_rd;                    // ADDR_HI read value
    reg  [15:0] done;
    assign done_seq = done;
    reg  [4:0]  irq_st, irq_mask;
    reg  [15:0] coal;
    reg  [7:0]  e_cls;
    reg  [1:0]  e_resp;
    reg         e_valid, e_seq_v;
    reg  [15:0] e_seq;
    reg         cfg_d;
    reg  [31:0] drops;
    reg         armed, timing;
    reg  [7:0]  m_n, m_t;
    reg  [7:0]  m_p1;                      // m_t + 1, kept in step with m_t
    reg  [31:0] addr_r;                    // direct ADDR staging
    reg         busy, d_valid;
    reg  [15:0] r_bytes;
    reg         r_bad, r_trunc, r_abort;

    assign run         = state == S_RUN;
    assign cfg_drop    = HAS_DROP && cfg_d && state != S_DIS && state != S_FLT;
    assign pending     = |(irq_st & irq_mask);
    assign is_fault    = state == S_FLT;
    assign is_disabled = state == S_DIS;

    wire full   = wr_strb == 4'hF;
    wire w_cmd  = wr_en && full && wr_addr == AXDZ_LITE_CREG_CMD[5:0];
    wire w_base = wr_en && wr_addr == AXDZ_LITE_CREG_RING_BASE[5:0];       // = ADDR
    wire w_prod = wr_en && full && wr_addr == AXDZ_LITE_CREG_PROD[5:0];    // = LEN
    wire w_ist  = wr_en && wr_addr == AXDZ_LITE_CREG_IRQ_STATUS[5:0];
    wire w_msk  = wr_en && wr_addr == AXDZ_LITE_CREG_IRQ_MASK[5:0];
    wire w_arm  = wr_en && full && wr_addr == AXDZ_LITE_CREG_IRQ_ARM[5:0];
    wire w_coal = wr_en && wr_addr == AXDZ_LITE_CREG_IRQ_COAL[5:0];
    wire w_cfg  = wr_en && wr_addr == AXDZ_LITE_CREG_CFG[5:0];

    // commands
    wire [31:0] c = wr_data;
    wire c_nop  = c == {28'd0, AXDZ_LITE_QCMD_NOP};
    wire c_conf = c == {28'd0, AXDZ_LITE_QCMD_CONFIGURE};
    wire c_en   = c == {28'd0, AXDZ_LITE_QCMD_ENABLE};
    wire c_stop = c == {28'd0, AXDZ_LITE_QCMD_STOP};
    wire c_rst  = c == {28'd0, AXDZ_LITE_QCMD_RESET};

    // CONFIGURE: the ring base must be aligned to the ring span (an aligned
    // ring cannot cross the end of the 32-bit space)
    localparam integer SPAN_LOG2 = RING_LOG2 + DESC_STRIDE_LOG2;
    wire cfg_ok;
    generate
        if (RING != 0) begin : g_base
            assign cfg_ok = ring_base[SPAN_LOG2-1:0] == {SPAN_LOG2{1'b0}};
        end else begin : g_nobase
            assign cfg_ok = 1'b1;
        end
    endgenerate

    wire ok_conf = c_conf && state == S_DIS && cfg_ok;
    wire ok_en   = c_en && (state == S_CFG || state == S_QUI);
    wire ok_stop = c_stop && state == S_RUN;
    wire rst_ok  = state == S_CFG || state == S_QUI ||
                   (state == S_FLT && mem_quiet && (IS_RX != 0 || stream_quiet));
    wire ok_rst  = c_rst && rst_ok;
    wire bad_cmd = w_cmd && !(c_nop || ok_conf || ok_en || ok_stop || ok_rst);

    // = w_cmd && ok_rst, with the command decode from the core's capture stage
    assign ch_rst = cmd_rst && rst_ok;

    // submissions
    wire sub_ok = state == S_CFG || state == S_RUN || state == S_QUI;
    // A PROD write is legal when it advances by at most the free entries:
    // (wr - prod) <= ENTRIES - (prod - done), all mod 2^16. Since the
    // occupancy prod - done never exceeds ENTRIES (<= 2^14) in the ring
    // tier, that is the same as both the advance and the occupancy after
    // the write, wr - done, being at most ENTRIES: two subtractions side
    // by side instead of three in a row. Both stay 16 bits wide (mod 2^16).
    wire [15:0] adv   = wr_data[15:0] - prod;
    wire [15:0] occ_w = wr_data[15:0] - done;
    wire prod_legal   = wr_data[31:16] == 16'd0 && {1'b0, adv} <= ENTRIES && {1'b0, occ_w} <= ENTRIES;
    wire w_sub        = w_prod && sub_ok;
    wire bad_sub      = w_prod && (!sub_ok || (RING == 0 && busy));
    wire seq_illegal  = RING != 0 && w_sub && !prod_legal;
    wire len_ok       = RING == 0 && w_sub && !busy;

    // faults: SEQ_ILLEGAL is taken one clock late (si_q), when the engine's
    // registered fault of the same clock arrives, so the engine fault wins
    reg  si_q;
    wire live      = state == S_CFG || state == S_RUN || state == S_STOP || state == S_QUI;
    wire take_flt  = live && (flt || si_q);
    // the engines halt on the clock SEQ_ILLEGAL is pending, not one later
    assign flt_st  = state == S_FLT || si_q;

    // completions and moderation
    wire [15:0] done_nx = done + {15'd0, cpl};
    wire        arm_bad = w_arm && wr_data[31:16] != 16'd0;
    wire        arm_ok  = w_arm && !arm_bad;
    wire        arm_now = arm_ok && wr_data[15:0] == done_nx;
    wire        n_inc   = cpl && m_n != 8'hFF;
    wire [7:0]  n_p     = m_n + 8'd1;
    wire [7:0]  n_nx    = n_inc ? n_p : m_n;
    // the increment comes from m_p1, so the t_ge compares see a mux, not
    // an 8-bit increment
    wire        t_inc   = timing && tick && m_t != 8'hFF;
    wire [7:0]  t_nx    = t_inc ? m_p1 : m_t;
    // Against the IRQ_COAL value of this clock, including a write on it.
    // Every compare is made on both candidate counts (incremented or not)
    // and both thresholds (the register, the write), and the increment and
    // write decodes pick a result, so neither sits in front of a compare.
    wire [7:0]  th_w    = (wr_data[7:0] == 8'd0) ? 8'd1 : wr_data[7:0];
    wire [7:0]  th_r    = (coal[7:0] == 8'd0) ? 8'd1 : coal[7:0];
    wire        n_ge_r  = n_inc ? n_p >= th_r : m_n >= th_r;
    wire        n_ge_w  = n_inc ? n_p >= th_w : m_n >= th_w;
    wire        t_ge_r  = t_inc ? m_p1 >= coal[15:8] : m_t >= coal[15:8];
    wire        t_ge_w  = t_inc ? m_p1 >= wr_data[15:8] : m_t >= wr_data[15:8];
    wire        n_ge    = (w_coal && wr_strb[0]) ? n_ge_w : n_ge_r;
    wire        t_ge    = (w_coal && wr_strb[1]) ? t_ge_w : t_ge_r;
    // n_nx != 0: the count is not 0, or this clock's completion makes it 1
    wire        mod_fire = armed && !arm_ok && (m_n != 8'd0 || cpl) &&
                           ((cpl && cpl_force) || n_ge || t_ge);
    wire        c_complete = mod_fire || (arm_ok && !arm_now);

    wire [4:0] set = {nores && IS_RX != 0,
                      state == S_STOP && quiet && !take_flt,
                      bad_cmd || bad_sub || arm_bad || (w_cmd && c_conf && state == S_DIS && !cfg_ok),
                      take_flt,
                      c_complete};

    // Moderation counters, without a reset: they only matter while armed,
    // and the only way to become armed is an accepted IRQ_ARM write, which
    // sets them on the same clock. Kept off the channel reset's fanout.
    always @(posedge clk) begin
        if (arm_ok) begin
            m_n  <= 8'd0;
            m_t  <= 8'd0;
            m_p1 <= 8'd1;
        end else if (armed) begin
            m_n  <= n_nx;
            m_t  <= t_nx;
            m_p1 <= t_nx + 8'd1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n || ch_rst) begin
            state     <= S_DIS;
            done      <= 16'd0;
            prod      <= 16'd0;
            irq_st    <= 5'd0;
            irq_mask  <= 5'd0;
            coal      <= AXDZ_LITE_CREG_IRQ_COAL_RESET_VALUE[15:0];
            e_valid   <= 1'b0;
            e_seq_v   <= 1'b0;
            e_cls     <= 8'd0;
            e_resp    <= 2'd0;
            e_seq     <= 16'd0;
            ring_base <= 32'd0;
            cfg_d     <= 1'b0;
            drops     <= 32'd0;
            armed     <= 1'b0;
            timing    <= 1'b0;
            addr_r    <= 32'd0;
            d_sub     <= 1'b0;
            d_addr    <= 32'd0;
            d_len     <= 17'd0;
            d_len_rsv <= 1'b0;
            busy      <= 1'b0;
            d_valid   <= 1'b0;
            r_bytes   <= 16'd0;
            r_bad     <= 1'b0;
            r_trunc   <= 1'b0;
            r_abort   <= 1'b0;
            si_q      <= 1'b0;
        end else begin
            d_sub <= 1'b0;
            si_q  <= seq_illegal;

            // state
            if (take_flt)
                state <= S_FLT;
            else if (w_cmd && ok_conf)
                state <= S_CFG;
            else if (w_cmd && ok_en)
                state <= S_RUN;
            else if (w_cmd && ok_stop)
                state <= S_STOP;
            else if (state == S_STOP && quiet)
                state <= S_QUI;

            if (take_flt && flt) begin
                e_valid <= 1'b1;
                e_seq_v <= flt_seq_v;
                e_seq   <= flt_seq_v ? flt_seq : 16'd0;
                e_cls   <= flt_cls;
                e_resp  <= flt_resp;
            end else if (take_flt) begin
                e_valid <= 1'b1;
                e_seq_v <= 1'b0;
                e_seq   <= 16'd0;
                e_cls   <= AXDZ_LITE_ERRCLASS_SEQ_ILLEGAL;
                e_resp  <= 2'd0;
            end

            // configuration (RWS: DISABLED only)
            if (w_base && (RING == 0 || state == S_DIS)) begin
                if (wr_strb[0]) begin if (RING != 0) ring_base[7:0]   <= wr_data[7:0];   else addr_r[7:0]   <= wr_data[7:0];   end
                if (wr_strb[1]) begin if (RING != 0) ring_base[15:8]  <= wr_data[15:8];  else addr_r[15:8]  <= wr_data[15:8];  end
                if (wr_strb[2]) begin if (RING != 0) ring_base[23:16] <= wr_data[23:16]; else addr_r[23:16] <= wr_data[23:16]; end
                if (wr_strb[3]) begin if (RING != 0) ring_base[31:24] <= wr_data[31:24]; else addr_r[31:24] <= wr_data[31:24]; end
            end
            if (w_cfg && HAS_DROP && state == S_DIS && wr_strb[0])
                cfg_d <= wr_data[0];

            // submissions
            if (RING != 0 && w_sub && prod_legal)
                prod <= wr_data[15:0];
            if (len_ok) begin
                d_sub     <= 1'b1;
                d_addr    <= addr_r;
                d_len     <= wr_data[16:0];
                d_len_rsv <= HAS_TXU ? wr_data[31:18] != 14'd0 : wr_data[31:17] != 15'd0;
                busy      <= 1'b1;
                d_valid   <= 1'b0;
                r_bytes   <= 16'd0;
                r_bad     <= 1'b0;
                r_trunc   <= 1'b0;
                r_abort   <= 1'b0;
            end

            // completions
            done <= done_nx;
            if (cpl && RING == 0) begin
                busy    <= 1'b0;
                d_valid <= 1'b1;
                r_bytes <= cpl_bytes;
                r_bad   <= cpl_bad;
                r_trunc <= cpl_trunc;
                r_abort <= cpl_abort;
            end
            if (drop_inc && HAS_DROP && drops != 32'hFFFF_FFFF)
                drops <= drops + 32'd1;

            // moderation
            if (arm_ok) begin
                armed  <= arm_now;
                timing <= 1'b0;
            end else if (armed) begin
                if (cpl)
                    timing <= 1'b1;
                if (mod_fire)
                    armed <= 1'b0;
            end

            // causes: a set wins over a W1C clear of the same clock
            irq_st <= (irq_st & ~((w_ist && wr_strb[0]) ? wr_data[4:0] : 5'd0)) | set;
            if (w_msk && wr_strb[0])
                irq_mask <= wr_data[4:0];
            if (w_coal) begin
                if (wr_strb[0]) coal[7:0]  <= wr_data[7:0];
                if (wr_strb[1]) coal[15:8] <= wr_data[15:8];
            end
        end
    end

    // read mux
    wire [7:0]  r_cls = r_abort ? AXDZ_LITE_ERRCLASS_ABORTED :
                        r_trunc ? AXDZ_LITE_ERRCLASS_TRUNCATED :
                        r_bad   ? AXDZ_LITE_ERRCLASS_BAD_FRAME : AXDZ_LITE_ERRCLASS_NONE;
    wire [31:0] status_w = {(RING == 0 && d_valid) ? r_cls : 8'd0,
                            e_valid ? e_cls : 8'd0,
                            1'b0, RING == 0 && d_valid && r_abort, RING == 0 && d_valid && r_trunc,
                            RING == 0 && d_valid && r_bad, RING == 0 && d_valid, RING == 0 && busy,
                            resync && IS_RX != 0, irq_st[2],
                            armed, 1'b0, stream_quiet, mem_quiet, 1'b0, state};
    always @(*) begin
        case (rd_addr)
            AXDZ_LITE_CREG_STATUS[5:0]:     rd_data = status_w;
            AXDZ_LITE_CREG_RING_BASE[5:0]:  rd_data = (RING != 0) ? ring_base : addr_r;
            AXDZ_LITE_CREG_PROD[5:0]:       rd_data = (RING != 0) ? {16'd0, prod} : (HAS_TXU ? {14'd0, d_tlast_tuser, d_len}
                                                                                         : {15'd0, d_len});
            AXDZ_LITE_CREG_DONE[5:0]:       rd_data = {16'd0, done};
            AXDZ_LITE_CREG_IRQ_STATUS[5:0]: rd_data = {27'd0, irq_st};
            AXDZ_LITE_CREG_IRQ_MASK[5:0]:   rd_data = {27'd0, irq_mask};
            AXDZ_LITE_CREG_IRQ_COAL[5:0]:   rd_data = {16'd0, coal};
            AXDZ_LITE_CREG_ERROR_INFO[5:0]: rd_data = {8'd0, e_cls, 6'd0, e_resp, 6'd0, e_seq_v, e_valid};
            AXDZ_LITE_CREG_ERROR_SEQ[5:0]:  rd_data = {16'd0, e_seq};
            AXDZ_LITE_CREG_DROP_NORES[5:0]: rd_data = HAS_DROP ? drops : 32'd0;
            AXDZ_LITE_CREG_CFG[5:0]:        rd_data = {31'd0, HAS_DROP && cfg_d};
            AXDZ_LITE_CREG_RESULT_BYTES[5:0]: rd_data = (RING == 0) ? {16'd0, r_bytes} : 32'd0;
            default: rd_data = (rd_addr == AXDZ_LITE_CREG_ADDR_HI[5:0]) ? ahi_rd : 32'd0;  // ADDR_HI: 0 without it
        endcase
    end

`ifndef SYNTHESIS
    // invariants the timing restructure relies on
    reg arm_seen;                          // an accepted IRQ_ARM since rst_n
    always @(posedge clk) begin
        if (!rst_n)
            arm_seen <= 1'b0;
        else if (arm_ok)
            arm_seen <= 1'b1;
        if (rst_n) begin
            if (RING != 0 && prod - done > ENTRIES[15:0])
                $error("lite_chan: occupancy PROD - DONE above ENTRIES");
            if (RING != 0 && cpl && prod == done)
                $error("lite_chan: completion with an empty ring");
            if (cmd_rst != (w_cmd && c_rst))
                $error("lite_chan: cmd_rst disagrees with the CMD decode");
            if (armed && !arm_seen)
                $error("lite_chan: armed without an IRQ_ARM (moderation counters unset)");
            if (armed && m_p1 != m_t + 8'd1)
                $error("lite_chan: m_p1 is not m_t + 1");
        end
    end
`endif

    // ADDR_HI: RWS in both tiers, so the window cannot move under work the
    // channel has admitted (DISABLED only; an accepted RESET clears it).
    // Only bits below ADDR_BITS - 32 are built.
    generate
        if (ADDR_BITS > 32) begin : g_addr_hi
            localparam [31:0] AMASK = (ADDR_BITS == 64) ? 32'hFFFF_FFFF : ((32'd1 << (ADDR_BITS - 32)) - 32'd1);
            wire        w_ahi = wr_en && wr_addr == AXDZ_LITE_CREG_ADDR_HI[5:0];
            wire [31:0] bm = {{8{wr_strb[3]}}, {8{wr_strb[2]}}, {8{wr_strb[1]}}, {8{wr_strb[0]}}};
            reg  [31:0] ahi;
            always @(posedge clk)
                if (!rst_n || ch_rst)
                    ahi <= 32'd0;
                else if (w_ahi && state == S_DIS)
                    ahi <= ((ahi & ~bm) | (wr_data & bm)) & AMASK;
            assign addr_hi = ahi[ADDR_BITS-33:0];
            assign ahi_rd  = ahi;
        end else begin : g_no_addr_hi
            assign addr_hi = 1'b0;
            assign ahi_rd  = 32'd0;
        end
    endgenerate

    // LEN.TLAST_TUSER: a register only on a TX channel with TX_USER
    generate
        if (HAS_TXU) begin : g_tlast_tuser
            reg tlast_tuser_r;
            always @(posedge clk)
                if (!rst_n || ch_rst)
                    tlast_tuser_r <= 1'b0;
                else if (len_ok)
                    tlast_tuser_r <= wr_data[17];
            assign d_tlast_tuser = tlast_tuser_r;
        end else begin : g_no_tlast_tuser
            assign d_tlast_tuser = 1'b0;
        end
    endgenerate

endmodule
