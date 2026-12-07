// axidmaZero - AXI4 read mover (docs/movers.md sections 4, 6, 7, 8)
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Executes read MOVE commands: plans the AXI bursts (greedy full-width
// bursts within MAX_BURST and 4 KiB, naturally aligned narrow reads at
// the edges, or whole words with OVERFETCH), checks the address windows,
// and delivers exactly LEN bytes per command as dense beats with one
// result per command, in acceptance order.
//
//   command -> accept (TID) -> P0a: sums -> P0b: window check, head /
//           words / tail split -> P1a: one burst or narrow piece per clock
//           -> P1b: credits -> AR
//   R -> data buffer -> beat builder -> output beats; result on the
//        handshake of the beat that holds the command's last byte
//
// Bandwidth: one AR per clock and one output beat per clock, with no
// bubble between bursts or commands. An AR issues only once data buffer
// space is reserved for all its beats, so RREADY never waits for the
// output (movers.md section 6), and at most RD_OUTSTANDING bursts are in
// flight.
//
// One output channel carries every port; PORT and QUEUE travel beside
// each beat and the integration routes them. A stalled port therefore
// holds the beats behind it; frontends issue reads only within their
// sink's credits (movers.md section 9), so it never stalls for long. The
// global-reset discard of section 9 lives in that routing.
//
// LEN_BITS bounds the commands the integration issues: the length and
// offset state then keeps LEN_BITS bits (the upper ones are constant 0).
//
// The same planner serves aligned, 512-bit half-word queue and DRE
// commands. DRE replaces the aligned beat builder and result fence.

`timescale 1ns/1ps

module axidmaz_rd_mover #(
    parameter integer DW_LOG2        = 3,      // bus bytes, log2 (MM_BYTES_LOG2)
    parameter integer ADDR_BITS      = 32,
    parameter integer MAX_BURST      = 16,     // beats per full-width burst
    parameter integer RD_OUTSTANDING = 4,      // bursts in flight
    parameter integer BUF_LOG2       = 6,      // read data buffer, beats, log2
    parameter integer CMD_LOG2       = 4,      // outstanding commands, log2
    parameter integer NUM_WINDOWS    = 0,
    parameter integer DRE            = 0,
    parameter integer AXI_IDS        = 1,
    parameter integer LEN_BITS       = 32,     // every command LEN below 2**LEN_BITS (8..32)
    parameter integer DRE_INTERLEAVE = 1,      // 0 when the arbiter keeps JOIN chains consecutive
    // derived, do not override
    parameter integer DW             = 8 << DW_LOG2,
    parameter integer NW             = (NUM_WINDOWS > 0) ? NUM_WINDOWS : 1
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // commands and results (packed words, docs/movers.md sections 2 and 7)
    input  wire                  cmd_valid,
    output wire                  cmd_ready,
    input  wire [159:0]          cmd_data,
    output wire                  res_valid,
    input  wire                  res_ready,
    output wire [111:0]          res_data,

    // output beats (section 3), every port; PORT/QUEUE select the sink
    output reg                   out_valid,
    input  wire                  out_ready,
    output reg  [DW-1:0]         out_data,
    output reg  [39:0]           out_beat,
    output reg  [1:0]            out_port,
    output reg  [3:0]            out_queue,

    // no command outstanding and no JOIN chain open (global reset step 3)
    output wire                  idle,

    // address windows (abi.md section 6); none enabled = no checking
    input  wire [NW-1:0]         win_en,
    input  wire [64*NW-1:0]      win_base,
    input  wire [64*NW-1:0]      win_limit,     // inclusive
    input  wire [NW-1:0]         win_read,
    input  wire [NW-1:0]         win_queue,
    input  wire [NW-1:0]         win_payload,

    // AXI4 read master (one ID)
    output reg  [ADDR_BITS-1:0]  m_axi_araddr,
    output reg  [7:0]            m_axi_arlen,
    output reg  [2:0]            m_axi_arsize,
    output wire [1:0]            m_axi_arburst,
    output wire                  m_axi_arlock,
    output reg  [3:0]            m_axi_arcache,
    output reg  [2:0]            m_axi_arprot,
    output reg  [3:0]            m_axi_arqos,
    output reg                   m_axi_arvalid,
    input  wire                  m_axi_arready,
    input  wire [DW-1:0]         m_axi_rdata,
    input  wire [1:0]            m_axi_rresp,
    input  wire                  m_axi_rlast,
    input  wire                  m_axi_rvalid,
    output wire                  m_axi_rready
);

`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer L   = DW_LOG2;
    localparam integer DWB = 1 << DW_LOG2;
    localparam integer INFL_W = $clog2(RD_OUTSTANDING + 1) + 1;
    localparam [BUF_LOG2:0] BUF_BEATS = 1 << BUF_LOG2;
    localparam integer LB = LEN_BITS;
    // lengths, offsets and word counts are below 2**LB; pa_s below 2**(LB+1);
    // the high part of a word count (bits 9 up) below 2**(LB-9)
    localparam [31:0] LMASK  = (LB >= 32) ? 32'hFFFF_FFFF : ((32'd1 << LB) - 32'd1);
    localparam [32:0] PSMASK = (LB >= 32) ? {33{1'b1}} : ((33'd1 << (LB + 1)) - 33'd1);
    localparam [22:0] HMASK  = (LB <= 9) ? 23'd0 : ((23'd1 << (LB - 9)) - 23'd1);

    // ------------------------------------------------------------------
    // Build parameter checks (docs/architecture.md section 8)
    // ------------------------------------------------------------------
    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6 (32..512-bit bus)")
        `AXDZ_CHECK(bad_addr, ADDR_BITS < 32 || ADDR_BITS > 64, "ADDR_BITS must be 32..64")
        `AXDZ_CHECK(bad_burst, MAX_BURST < 1 || MAX_BURST > 256 || (MAX_BURST << DW_LOG2) > 4096,
                    "MAX_BURST must be 1..256 beats and at most 4 KiB")
        `AXDZ_CHECK(bad_outst, RD_OUTSTANDING < 1 || RD_OUTSTANDING > 64, "RD_OUTSTANDING must be 1..64")
        `AXDZ_CHECK(bad_buf, (1 << BUF_LOG2) < MAX_BURST || BUF_LOG2 < 1 || BUF_LOG2 > 12,
                    "the read data buffer must hold one burst (2**BUF_LOG2 >= MAX_BURST), BUF_LOG2 1..12")
        `AXDZ_CHECK(bad_cmds, CMD_LOG2 < 1 || (1 << CMD_LOG2) > AXDZ_MV_MAX_CMDS,
                    "2**CMD_LOG2 outstanding commands must be 2..max_cmds")
        `AXDZ_CHECK(bad_windows, NUM_WINDOWS < 0 || NUM_WINDOWS > 16, "NUM_WINDOWS must be 0..16")
        `AXDZ_CHECK(bad_dre, DRE != 0 && DRE != 1, "DRE must be 0 or 1")
        `AXDZ_CHECK(bad_interleave, DRE_INTERLEAVE != 0 && DRE_INTERLEAVE != 1,
                    "DRE_INTERLEAVE must be 0 or 1")
        `AXDZ_CHECK(bad_ids, AXI_IDS != 1, "one AXI ID per mover (movers.md section 6)")
        `AXDZ_CHECK(bad_lbits, LEN_BITS < 8 || LEN_BITS > 32, "LEN_BITS must be 8..32")
        `AXDZ_CHECK(bad_words, AXDZ_MV_CMD_WIDTH != 160 || AXDZ_MV_RESULT_WIDTH != 112 ||
                    AXDZ_MV_BEAT_WIDTH != 40, "mover word widths changed: update the ports")
    endgenerate

    // ------------------------------------------------------------------
    // Command fields
    // ------------------------------------------------------------------
    wire [1:0]  c_op    = cmd_data[AXDZ_MV_CMD_OP_LSB +: 2];
    wire [1:0]  c_port  = cmd_data[AXDZ_MV_CMD_PORT_LSB +: 2];
    wire        c_class = cmd_data[AXDZ_MV_CMD_CLASS_LSB];
    wire        c_ovf   = cmd_data[AXDZ_MV_CMD_OVERFETCH_LSB];
    wire        c_join  = cmd_data[AXDZ_MV_CMD_JOIN_LSB];
    wire        c_trunc = cmd_data[AXDZ_MV_CMD_TRUNC_LSB];
    wire [3:0]  c_queue = cmd_data[AXDZ_MV_CMD_QUEUE_LSB +: 4];
    wire [3:0]  c_gen   = cmd_data[AXDZ_MV_CMD_GEN_LSB +: 4];
    wire [23:0] c_tag   = cmd_data[AXDZ_MV_CMD_TAG_LSB +: 24];
    wire [3:0]  c_cache = cmd_data[AXDZ_MV_CMD_CACHE_LSB +: 4];
    wire [2:0]  c_prot  = cmd_data[AXDZ_MV_CMD_PROT_LSB +: 3];
    wire [3:0]  c_qos   = cmd_data[AXDZ_MV_CMD_QOS_LSB +: 4];
    wire [31:0] c_len_w = cmd_data[AXDZ_MV_CMD_LEN_LSB +: 32];
    wire [31:0] c_len   = c_len_w & LMASK;
    wire [63:0] c_addr  = cmd_data[AXDZ_MV_CMD_ADDR_LSB +: 64];

    // ------------------------------------------------------------------
    // Accept: TID, outstanding count, open chains
    // ------------------------------------------------------------------
    reg  [CMD_LOG2:0] outst;            // accepted, result not yet accepted
    reg  [7:0]        tid;
    reg  [31:0]       chains;           // {PORT[0], QUEUE}: last command had JOIN
    wire              plan_full, info_full;
    wire              res_fire = res_valid && res_ready;

    assign cmd_ready = !outst[CMD_LOG2] && !plan_full && !info_full;
    wire   cmd_fire  = cmd_valid && cmd_ready;
    assign idle      = outst == 0 && chains == 32'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            outst  <= {(CMD_LOG2 + 1){1'b0}};
            tid    <= 8'd0;
            chains <= 32'd0;
        end else begin
            outst <= outst + {{CMD_LOG2{1'b0}}, cmd_fire} - {{CMD_LOG2{1'b0}}, res_fire};
            if (cmd_fire) begin
                tid <= tid + 8'd1;
                chains[{c_port[0], c_queue}] <= c_join;
            end
        end
    end

    // per-command planning input, and the command's info for the beat builder
    localparam integer PW = ADDR_BITS + LB + LB + 1 + 1 + 4 + 3 + 4;
    localparam integer IW = 2 + 4 + 4 + 24 + LB + 1 + 8 + ((DRE != 0) ? L : 3);
    wire [LB-1:0] c_len_m1 = c_len[LB-1:0] - 1'b1;
    wire [PW-1:0] plan_in = {c_addr[ADDR_BITS-1:0], c_len[LB-1:0], c_len_m1, c_ovf, c_class, c_cache,
                             c_prot, c_qos};
    // the beat builder's end-of-command test, decided here: one word, two words
    wire          c_le1   = c_len <= DWB;
    wire          c_le2   = c_len <= 2 * DWB;
    wire          c_upper = L == 6 && c_class == AXDZ_MV_CLASS_QUEUE && c_addr[L-1];
    wire [IW-1:0] info_in;
    generate
        if (DRE != 0) begin : g_offset
            assign info_in = {c_port, c_queue, c_gen, c_tag, c_len[LB-1:0], c_join, tid, c_addr[L-1:0]};
        end else begin : g_align
            assign info_in = {c_port, c_queue, c_gen, c_tag, c_len[LB-1:0], c_join, tid, c_le1, c_le2, c_upper};
        end
    endgenerate

    wire [PW-1:0] plan_q;
    wire          plan_v;
    wire          plan_pop;
    axidmaz_fifo #(.WIDTH(PW), .DEPTH_LOG2(1)) u_plan (
        .clk(clk), .rst_n(rst_n), .push(cmd_fire), .din(plan_in), .full(plan_full),
        .pop(plan_pop), .dout(plan_q), .dout_valid(plan_v));

    wire [IW-1:0] info_q;
    wire          info_v;
    wire          info_pop;
    axidmaz_fifo #(.WIDTH(IW), .DEPTH_LOG2(CMD_LOG2)) u_info (
        .clk(clk), .rst_n(rst_n), .push(cmd_fire), .din(info_in), .full(info_full),
        .pop(info_pop), .dout(info_q), .dout_valid(info_v));

    // ------------------------------------------------------------------
    // P0a: the sums (one address-wide carry chain per stage at most)
    // ------------------------------------------------------------------
    wire [ADDR_BITS-1:0] q_addr;
    wire [LB-1:0]        q_len_n, q_len_m1_n;
    wire                 q_ovf, q_class;
    wire [3:0]           q_cache, q_qos;
    wire [2:0]           q_prot;
    assign {q_addr, q_len_n, q_len_m1_n, q_ovf, q_class, q_cache, q_prot, q_qos} = plan_q;
    wire [LB+31:0]       q_len_x    = {32'd0, q_len_n};
    wire [LB+31:0]       q_len_m1_x = {32'd0, q_len_m1_n};
    wire [31:0]          q_len      = q_len_x[31:0];
    wire [31:0]          q_len_m1   = q_len_m1_x[31:0];

    localparam [ADDR_BITS:0] WMASK = (1 << L) - 1;
    localparam [6:0]         WM7   = WMASK[6:0];

    reg                  pa_v;
    reg  [ADDR_BITS-1:0] pa_addr;
    reg  [ADDR_BITS:0]   pa_hi;         // last byte of the range
    reg  [32:0]          pa_s;          // bytes from the word below ADDR to the end
    reg  [7:0]           pa_len8;
    reg                  pa_ovf, pa_class;
    reg  [3:0]           pa_cache, pa_qos;
    reg  [2:0]           pa_prot;
    wire                 pa_adv;
    wire                 p1_load;

    assign plan_pop = plan_v && (!pa_v || pa_adv);

    always @(posedge clk) begin
        if (!rst_n)
            pa_v <= 1'b0;
        else if (plan_pop)
            pa_v <= 1'b1;
        else if (pa_adv)
            pa_v <= 1'b0;
    end

    always @(posedge clk) begin
        if (plan_pop) begin
            pa_addr  <= q_addr;
            pa_hi    <= {1'b0, q_addr} + {{(ADDR_BITS - 31){1'b0}}, q_len_m1};
            pa_s     <= ({1'b0, q_len} + {26'd0, {1'b0, q_addr[5:0]} & WM7}) & PSMASK;
            pa_len8  <= q_len[7:0];
            pa_ovf   <= q_ovf;
            pa_class <= q_class;
            pa_cache <= q_cache;
            pa_prot  <= q_prot;
            pa_qos   <= q_qos;
        end
    end

    // ------------------------------------------------------------------
    // P0b: window check and per-command setup (one command ahead of P1)
    // ------------------------------------------------------------------
    wire [ADDR_BITS:0] a_dn   = {1'b0, pa_addr} & ~WMASK;
    wire [6:0]         a_lo   = {1'b0, pa_addr[5:0]} & WM7;
    wire               a_un   = a_lo != 7'd0;                 // ADDR not on a word
    // full words: the overfetch range [a_dn, e_up), and the words wholly
    // inside the range; LEN < 2**32, so 32 bits hold either count
    wire [32:0]        ovf_s  = (pa_s + {26'd0, WM7}) >> L;
    wire [32:0]        flo_s  = pa_s >> L;
    wire               mid_nz = flo_s > {32'd0, a_un};
    wire [32:0]        mid_s  = flo_s - {32'd0, a_un};
    wire [31:0]        ovf_words = ovf_s[31:0];
    wire [31:0]        mid_words = mid_nz ? mid_s[31:0] : 32'd0;

    // windows: [lo, hi] inside one enabled window for reads of this class;
    // the overfetch range ends on the last byte of the word holding hi
    wire [64:0] ex_lo, ex_hi, of_lo;
    generate
        if (ADDR_BITS < 64) begin : g_ext
            assign ex_lo = {{(65 - ADDR_BITS){1'b0}}, pa_addr};
            assign ex_hi = {{(64 - ADDR_BITS){1'b0}}, pa_hi};
            assign of_lo = {{(64 - ADDR_BITS){1'b0}}, a_dn};
        end else begin : g_noext
            assign ex_lo = {1'b0, pa_addr};
            assign ex_hi = pa_hi;
            assign of_lo = a_dn;
        end
    endgenerate
    wire [64:0] of_hi = ex_hi | {58'd0, WM7};
    wire [NW-1:0] hit_ex, hit_of;
    genvar gw;
    generate
        for (gw = 0; gw < NW; gw = gw + 1) begin : g_win
            wire [64:0] base  = {1'b0, win_base[64*gw +: 64]};
            wire [64:0] limit = {1'b0, win_limit[64*gw +: 64]};
            wire        use_w = win_en[gw] && win_read[gw] && (pa_class ? win_queue[gw] : win_payload[gw]);
            assign hit_ex[gw] = use_w && base <= ex_lo && ex_hi <= limit;
            assign hit_of[gw] = use_w && base <= of_lo && of_hi <= limit;
        end
    endgenerate
    wire checking = (NUM_WINDOWS > 0) && (|win_en);
    wire ok_exact = !checking || (|hit_ex);
    wire ovf_eff  = pa_ovf && (!checking || (|hit_of));

    // exact mode: narrow head up to the first word boundary, full words,
    // narrow tail; a range with no full word is all head (under 2 words)
    wire [6:0] head_w = (7'd0 - a_lo) & WM7;
    wire [7:0] head_b = ovf_eff ? 8'd0 : mid_nz ? {1'b0, head_w} : pa_len8;
    wire [6:0] tail_b = (ovf_eff || !mid_nz) ? 7'd0 : (pa_s[6:0] & WM7);

    reg                  p0_v;
    reg  [ADDR_BITS-1:0] p0_cur;
    reg  [31:0]          p0_full;
    reg  [7:0]           p0_head;
    reg  [6:0]           p0_tail;
    reg                  p0_fake;
    reg  [3:0]           p0_cache, p0_qos;
    reg  [2:0]           p0_prot;

    assign pa_adv = pa_v && (!p0_v || p1_load);

    always @(posedge clk) begin
        if (!rst_n) begin
            p0_v <= 1'b0;
        end else if (pa_adv) begin
            p0_v <= 1'b1;
        end else if (p1_load) begin
            p0_v <= 1'b0;
        end
    end

    always @(posedge clk) begin
        if (pa_adv) begin
            p0_cur   <= ovf_eff ? a_dn[ADDR_BITS-1:0] : pa_addr;
            p0_full  <= (ovf_eff ? ovf_words : mid_words) & LMASK;
            p0_head  <= head_b;
            p0_tail  <= tail_b;
            p0_fake  <= !ok_exact;
            p0_cache <= pa_cache;
            p0_prot  <= pa_prot;
            p0_qos   <= pa_qos;
        end
    end

    // ------------------------------------------------------------------
    // P1a: plan one full-width burst or narrow piece per clock. Its address
    // loop is gated only by the piece register being free, so the AXI
    // credit checks stay out of it.
    // ------------------------------------------------------------------
    // A command runs as up to three phases: HEAD and TAIL emit narrow
    // pieces, BODY full-width bursts. Every decision comes from small
    // registered values: the address is a 12-bit page offset plus a page
    // number whose increment is kept ready, the word count a 9-bit low part
    // plus a ready decrement of the rest, and the words to the 4 KiB
    // boundary a register of its own.
    localparam [1:0] PH_HEAD = 2'd0, PH_BODY = 2'd1, PH_TAIL = 2'd2;
    localparam integer TPW  = 13 - L;                     // to-page width, words
    localparam integer HI_W = ADDR_BITS - 12;
    localparam [31:0]  MB32 = MAX_BURST;
    localparam [8:0]   MB9  = MB32[8:0];
    // a burst holds at most MAX_BURST beats: BL bits for beats - 1
    localparam integer BL   = (MAX_BURST <= 2) ? 1 : $clog2(MAX_BURST);
    localparam [TPW-1:0] PAGE_W = 1 << (12 - L);

    reg                  p1_busy;
    reg  [1:0]           phase;
    reg  [11:0]          c_off;         // address within the 4 KiB page
    reg  [HI_W-1:0]      c_pg, c_pg1;   // page number, and page number + 1
    reg  [8:0]           f_lo;          // full words still to plan: {f_hi, f_lo}, where
    reg  [22:0]          f_hi1;         // only f_hi - 1 and f_hi != 0 are kept
    reg  [TPW-1:0]       tp;            // words from the next body word to the 4 KiB boundary
    reg  [7:0]           rem;           // bytes left in the current narrow phase
    reg  [6:0]           tail;
    reg                  f_hnz, f_big;  // f_hi != 0; words left >= MAX_BURST
    reg                  has_body, p1_fake;
    reg  [3:0]           p1_cache, p1_qos;
    reg  [2:0]           p1_prot;

    wire narrow = phase != PH_BODY;

    // BODY: beats = min(words to the boundary, MAX_BURST, words left).
    // The next state is computed for both outcomes of the tp_lt compare
    // (a burst to the boundary, or one of b_lim1 words), which then selects.
    wire [8:0]    b_lim1   = f_big ? MB9 : f_lo;
    wire [12:0]   tp13     = {{L{1'b0}}, tp};
    wire          tp_lt    = tp13 < {4'd0, b_lim1};
    wire          tp_eq    = tp13 == {4'd0, b_lim1};
    wire [8:0]    beats    = tp_lt ? tp13[8:0] : b_lim1;
    // the burst ends the body: all words left fit under both limits
    wire          body_end = !f_hnz && f_lo <= MB9 && {4'd0, f_lo} <= tp13;
    // words left after a burst of MAX_BURST (only needed when f_big) or of tp
    // words (only when tp_lt, so tp < MAX_BURST <= 256)
    wire [9:0]    f_mb     = {1'b0, f_lo} - {1'b0, MB9};
    wire [9:0]    f_mt     = {1'b0, f_lo} - {1'b0, tp13[8:0]};
    wire          f_h1nz   = |f_hi1;
    wire          f_bor    = tp_lt ? f_mt[9] : f_mb[9];      // borrow from f_hi
    wire [8:0]    f_lo_n   = tp_lt ? f_mt[8:0] : f_mb[8:0];
    wire          f_hnz_n  = f_bor ? f_h1nz : f_hnz;
    wire          f_big_n  = f_hnz_n || f_lo_n >= MB9;
    wire [11:0]   b_off    = c_off + ({3'd0, b_lim1} << L);   // used below the boundary only
    wire          b_cross  = tp_lt || tp_eq;                  // the burst ends at the boundary
    wire [12:0]   b_lim13  = {4'd0, b_lim1};
    wire [TPW-1:0] tp_m    = tp - b_lim13[TPW-1:0];

    // narrow piece: the largest power of two that is naturally aligned
    // at the current address and does not pass the end of the phase
    function [2:0] piece_log2(input [7:0] lft, input [5:0] lo);
        integer k;
        reg [2:0] al, sl;
        begin
            al = L[2:0];                         // alignment: lowest set address bit
            for (k = L - 1; k >= 0; k = k - 1)
                if (lo[k])
                    al = k[2:0];
            sl = 3'd0;                           // size: floor(log2(lft)), at most L
            for (k = 1; k <= L; k = k + 1)
                if (lft >= (8'd1 << k))
                    sl = k[2:0];
            piece_log2 = (al < sl) ? al : sl;
        end
    endfunction

    wire [5:0]  cur_lo   = c_off[5:0] & WMASK[5:0];
    wire [2:0]  nsize    = piece_log2(rem, cur_lo);
    wire [7:0]  nbytes_p = 8'd1 << nsize;
    wire        n_end    = rem == nbytes_p;                    // last piece of the phase
    wire [12:0] off_nx   = {1'b0, c_off} + {5'd0, nbytes_p};    // never past the boundary
    wire [6:0]  lo_next  = {1'b0, cur_lo} + nbytes_p[6:0];
    wire        no_tail  = tail == 7'd0;
    wire        last_p   = (phase == PH_BODY) ? (body_end && no_tail) :
                           (phase == PH_TAIL) ? n_end : (n_end && !has_body && no_tail);
    wire        wlast_p  = !narrow || lo_next[L] || last_p;
    wire [BL:0]   p_beats  = narrow ? {{BL{1'b0}}, 1'b1} : beats[BL:0];
    wire [BL-1:0] p_len    = narrow ? {BL{1'b0}} : beats[BL-1:0] - 1'b1;

    // burst descriptors, in AR order: {fake, beats-1, narrow, size, lane, word last, command last}
    localparam integer BW = 1 + BL + 1 + 3 + 6 + 1 + 1;
    wire [BW-1:0] bd_in = {p1_fake, p_len, narrow, nsize, cur_lo, wlast_p, last_p};

    // piece register between P1a and P1b
    reg                  pc_v, pc_fake;
    reg  [ADDR_BITS-1:0] pc_addr;
    reg  [BL:0]          pc_beats;
    reg  [BL-1:0]        pc_len;
    reg  [2:0]           pc_size;
    reg  [3:0]           pc_cache, pc_qos;
    reg  [2:0]           pc_prot;
    reg  [BW-1:0]        pc_bd;
    wire                 pc_fire;
    wire                 p1_adv = p1_busy && (!pc_v || pc_fire);

    assign p1_load = p0_v && (!p1_busy || (p1_adv && last_p));

    // words from the first body word to the boundary, for a new command
    // the next page number and word-count decrement, computed from registers
    // only: kept as nets so synthesis does not fold the late enables below
    // into their carry chains
    // A command of at most 4095 bytes needs only the first successor
    // page, even when the outer transfers are rounded to whole beats.
    (* keep = "true" *) wire [HI_W-1:0] c_pg2 = (LB > 12) ? c_pg1 + 1'b1 : {HI_W{1'b0}};
    (* keep = "true" *) wire [22:0]     f_hi2   = (f_hi1 - 1'b1) & HMASK;

    wire [TPW-1:0] tp_ld0 = PAGE_W - {1'b0, p0_cur[11:L]} - {{(TPW - 1){1'b0}}, p0_head != 8'd0};
    wire [TPW-1:0] tp_ld  = (tp_ld0 == {TPW{1'b0}}) ? PAGE_W : tp_ld0;

    always @(posedge clk) begin
        if (!rst_n) begin
            p1_busy <= 1'b0;
            pc_v    <= 1'b0;
        end else begin
            if (p1_load)
                p1_busy <= 1'b1;
            else if (p1_adv && last_p)
                p1_busy <= 1'b0;
            if (p1_adv)
                pc_v <= 1'b1;
            else if (pc_fire)
                pc_v <= 1'b0;
        end
    end

    always @(posedge clk) begin
        if (p1_load) begin
            phase    <= (p0_head != 8'd0) ? PH_HEAD : PH_BODY;
            c_off    <= p0_cur[11:0];
            c_pg     <= p0_cur[ADDR_BITS-1:12];
            c_pg1    <= p0_cur[ADDR_BITS-1:12] + 1'b1;
            f_lo     <= p0_full[8:0];
            f_hi1    <= (p0_full[31:9] - 1'b1) & HMASK;
            f_hnz    <= p0_full[31:9] != 23'd0;
            f_big    <= p0_full >= MB32;
            tp       <= tp_ld;
            rem      <= p0_head;
            tail     <= p0_tail;
            has_body <= p0_full != 32'd0;
            p1_fake  <= p0_fake;
            p1_cache <= p0_cache;
            p1_prot  <= p0_prot;
            p1_qos   <= p0_qos;
        end else if (p1_adv) begin
            if (narrow ? off_nx[12] : b_cross) begin           // reached the next page
                c_pg  <= c_pg1;
                if (LB > 12)
                    c_pg1 <= c_pg2;
            end
            if (narrow) begin
                c_off <= off_nx[11:0];
                rem   <= rem - nbytes_p;
                if (n_end && phase == PH_HEAD) begin
                    phase <= has_body ? PH_BODY : PH_TAIL;
                    rem   <= {1'b0, tail};
                end
            end else begin
                c_off <= b_cross ? 12'd0 : b_off;
                f_lo  <= f_lo_n;
                f_hnz <= f_hnz_n;
                f_big <= f_big_n;
                if (f_bor)
                    f_hi1 <= f_hi2;
                tp <= b_cross ? PAGE_W : tp_m;
                if (body_end) begin
                    phase <= PH_TAIL;
                    rem   <= {1'b0, tail};
                end
            end
        end
        if (p1_adv) begin
            pc_fake  <= p1_fake;
            pc_addr  <= {c_pg, c_off};
            pc_beats <= p_beats;
            pc_len   <= p_len;
            pc_size  <= narrow ? nsize : L[2:0];
            pc_cache <= p1_cache;
            pc_prot  <= p1_prot;
            pc_qos   <= p1_qos;
            pc_bd    <= bd_in;
        end
    end

    // ------------------------------------------------------------------
    // P1b: issue the piece on AR when a burst slot and buffer credits for
    // all its beats are free (a fake piece only needs its descriptor slot)
    // ------------------------------------------------------------------
    reg  [INFL_W-1:0]  infl;
    reg  [BUF_LOG2:0]  credits;
    wire               bd_full;
    wire               r_fire = m_axi_rvalid && m_axi_rready;
    wire               d_pop;
    wire               ar_free = !m_axi_arvalid || m_axi_arready;
    wire [31:0]        pc_beats32 = {{(31 - BL){1'b0}}, pc_beats};
    wire [31:0]        pc_len32   = {{(32 - BL){1'b0}}, pc_len};
    wire               axi_ok  = ar_free && {{(32 - INFL_W){1'b0}}, infl} < RD_OUTSTANDING &&
                                 {{(31 - BUF_LOG2){1'b0}}, credits} >= pc_beats32;
    assign             pc_fire = pc_v && !bd_full && (pc_fake || axi_ok);
    wire               ar_fire = pc_fire && !pc_fake;
    wire [BUF_LOG2+BL+1:0] pc_beats_x = {{(BUF_LOG2 + 1){1'b0}}, pc_beats};

    always @(posedge clk) begin
        if (!rst_n) begin
            m_axi_arvalid <= 1'b0;
            infl          <= {INFL_W{1'b0}};
            credits       <= BUF_BEATS;
        end else begin
            if (ar_fire)
                m_axi_arvalid <= 1'b1;
            else if (m_axi_arready)
                m_axi_arvalid <= 1'b0;
            infl    <= infl + {{(INFL_W - 1){1'b0}}, ar_fire} - {{(INFL_W - 1){1'b0}}, r_fire && m_axi_rlast};
            credits <= credits - (ar_fire ? pc_beats_x[BUF_LOG2:0] : {(BUF_LOG2 + 1){1'b0}})
                               + {{BUF_LOG2{1'b0}}, d_pop};
        end
    end

    always @(posedge clk) begin
        if (ar_fire) begin
            m_axi_araddr  <= pc_addr;
            m_axi_arlen   <= pc_len32[7:0];
            m_axi_arsize  <= pc_size;
            m_axi_arcache <= pc_cache;
            m_axi_arprot  <= pc_prot;
            m_axi_arqos   <= pc_qos;
        end
    end

    assign m_axi_arburst = 2'b01;       // INCR
    assign m_axi_arlock  = 1'b0;

    wire [BW-1:0] bd_q;
    wire          bd_v, bd_pop;
    localparam integer BD_LOG2 = $clog2(RD_OUTSTANDING + 2);
    axidmaz_fifo #(.WIDTH(BW), .DEPTH_LOG2(BD_LOG2)) u_bd (
        .clk(clk), .rst_n(rst_n), .push(pc_fire), .din(pc_bd), .full(bd_full),
        .pop(bd_pop), .dout(bd_q), .dout_valid(bd_v));

    // read data buffer: space is reserved before AR, so it never fills
    wire [DW+1:0] d_q;
    wire          d_v, d_full;
    assign m_axi_rready = !d_full;
    axidmaz_fifo #(.WIDTH(DW + 2), .DEPTH_LOG2(BUF_LOG2)) u_data (
        .clk(clk), .rst_n(rst_n), .push(r_fire), .din({m_axi_rresp, m_axi_rdata}), .full(d_full),
        .pop(d_pop), .dout(d_q), .dout_valid(d_v));

    // ------------------------------------------------------------------
    // Beat builder
    // ------------------------------------------------------------------
    wire       b_fake, b_narrow, b_wlast, b_clast;
    wire [BL-1:0] b_beats_m1;
    wire [2:0] b_size;
    wire [5:0] b_lane;
    assign {b_fake, b_beats_m1, b_narrow, b_size, b_lane, b_wlast, b_clast} = bd_q;

    wire [1:0]  i_port;
    wire [3:0]  i_queue, i_gen;
    wire [23:0] i_tag;
    wire [LB-1:0] i_len_n;
    wire        i_join;
    wire [7:0]  i_tid;
    wire        i_le1, i_le2, i_upper;
    wire [L-1:0] i_lane;
    generate
        if (DRE != 0) begin : g_dre_info
            assign {i_port, i_queue, i_gen, i_tag, i_len_n, i_join, i_tid, i_lane} = info_q;
            assign {i_le1, i_le2, i_upper} = 3'd0;
        end else begin : g_aligned_info
            assign {i_port, i_queue, i_gen, i_tag, i_len_n, i_join, i_tid, i_le1, i_le2, i_upper} = info_q;
            assign i_lane = {L{1'b0}};
        end
    endgenerate
    wire [LB+31:0] i_len_x = {32'd0, i_len_n};
    wire [31:0] i_len = i_len_x[31:0];

    wire planned_end, consumed_end, result_overflow;

    generate
        if (DRE != 0) begin : g_dre
            localparam integer KEYS = DRE_INTERLEAVE != 0 ? 32 : 1;
            localparam integer KW = DRE_INTERLEAVE != 0 ? 5 : 1;
            localparam integer CW = CMD_LOG2 + 1;      // commands ending in one beat
            localparam integer PW_CARRY = DW - 8 + L + 24 + 1 + CW;
            localparam [L:0] BUS_BYTES = {1'b1, {L{1'b0}}};

            reg  [BL-1:0] burst_beat;
            reg           first;
            reg  [31:0]   remaining, moved, burst_offset;
            reg  [31:0]   error_offset;
            reg  [1:0]    response;

            wire        burst_last = burst_beat == b_beats_m1;
            wire        finish = b_clast && burst_last;
            wire [31:0] bytes_left = first ? i_len : remaining;
            wire [31:0] offset = first ? 32'd0 : moved;
            wire [31:0] first_byte = (burst_beat == 0) ? offset : burst_offset;
            wire [1:0]  rresp = d_q[DW +: 2];
            wire        had_error = !first && response[1];
            wire        transfer_error = !b_fake && rresp[1];
            wire        new_error = transfer_error && !had_error;
            wire [1:0]  result_resp = new_error ? rresp : (had_error ? response : AXDZ_MV_RESP_OKAY);
            wire [31:0] result_offset = (new_error ? first_byte :
                                         (had_error ? error_offset : 32'd0)) & LMASK;

            // Native narrow transfers already touch only payload bytes. On
            // an overfetch, clip the first and last full-width transfers.
            wire [L-1:0] lane = b_narrow ? b_lane[L-1:0] : first ? i_lane : {L{1'b0}};
            wire [L:0] transfer_bytes = b_narrow ? ({{L{1'b0}}, 1'b1} << b_size)
                                                : BUS_BYTES - {1'b0, lane};
            // Only the last full-width transfer can extend beyond the
            // end of the command. Its length fits in the beat counter.
            wire [L:0] nbytes = (finish && !b_narrow) ? bytes_left[L:0] : transfer_bytes;
            wire [31:0] nbytes32 = {{(31-L){1'b0}}, nbytes};

            // Keep only partial output words. The data RAM has one read
            // and one write port and needs no reset. A held tail of an END
            // command drains before examining the next raw transfer.
            reg [KEYS-1:0] carry_valid;
            (* ram_style = "distributed" *) reg [PW_CARRY-1:0] carry [0:KEYS-1];
            reg tail_valid;
            reg [4:0] tail_key;
            wire [4:0] input_key = {i_port[0], i_queue};
            wire [4:0] beat_key = tail_valid ? tail_key : input_key;
            wire [KW-1:0] carry_key = DRE_INTERLEAVE != 0 ? beat_key[KW-1:0] : {KW{1'b0}};
            wire [DW-9:0] carry_data;
            wire [L-1:0]  carry_bytes;
            wire [23:0]   carry_tag;
            wire          carry_err;
            wire [CW-1:0] carry_ends;
            assign {carry_data, carry_bytes, carry_tag, carry_err, carry_ends} = carry[carry_key];

            wire          have_prefix = carry_valid[carry_key];
            wire [L-1:0]  prefix = have_prefix ? carry_bytes : {L{1'b0}};
            wire [CW-1:0] prefix_ends = have_prefix ? carry_ends : {CW{1'b0}};
            wire [L:0]    combined = {1'b0, prefix} + nbytes;
            wire          wraps = combined > BUS_BYTES;
            wire          end_segment = finish && !i_join;
            wire          full_beat = combined[L];
            wire          emit = full_beat || end_segment;
            wire          o_free = !out_valid || out_ready;
            wire          step = !tail_valid && bd_v && info_v && (b_fake || d_v) && o_free;
            wire          emit_beat = step && emit;
            wire          emit_tail = tail_valid && o_free;
            wire          save = step && (!emit || wraps);

            // A single byte rotation places the fragment after the prefix.
            // If it wraps, the low lanes are already positioned for the
            // next beat. A transfer has one ERR bit, shared by its pieces.
            wire [DW-1:0] source = b_fake ? {DW{1'b0}} : d_q[DW-1:0];
            wire [L-1:0] rotate = prefix - lane;
            wire [2*DW-1:0] shifted = {source, source} << {rotate, 3'b000};
            wire [DW-1:0] rotated = shifted[2*DW-1:DW];
            wire [DW-1:0] joined;
            genvar byte_lane;
            for (byte_lane = 0; byte_lane < DWB - 1; byte_lane = byte_lane + 1) begin : g_byte
                assign joined[8*byte_lane +: 8] = prefix > byte_lane[L-1:0] ?
                       carry_data[8*byte_lane +: 8] : rotated[8*byte_lane +: 8];
            end
            assign joined[DW-1:DW-8] = rotated[DW-1:DW-8];
            wire unused_shift = &{1'b0, shifted[DW-1:0]};
            wire [23:0] beat_tag = have_prefix ? carry_tag : i_tag;
            wire        bad_fragment = b_fake || transfer_error;
            wire        beat_err = (have_prefix && carry_err) || bad_fragment;
            wire [CW-1:0] ends = prefix_ends + {{(CW-1){1'b0}}, finish};
            wire [CW-1:0] wrapped_ends = {{(CW-1){1'b0}}, finish};
            wire [6:0] emitted_bytes = full_beat ? {{(6-L){1'b0}}, BUS_BYTES} :
                                                  {{(6-L){1'b0}}, combined};

            assign d_pop = step && !b_fake;
            assign bd_pop = step && burst_last;
            assign info_pop = step && finish;
            assign planned_end = info_pop;
            assign consumed_end = step && bytes_left == nbytes32;

            always @(posedge clk) begin
                if (save)
                    carry[carry_key] <= {wraps ? rotated[DW-9:0] : joined[DW-9:0], combined[L-1:0],
                                         wraps ? i_tag : beat_tag, wraps ? bad_fragment : beat_err,
                                         wraps ? wrapped_ends : ends};
            end

            reg [CW-1:0] out_ends;
            always @(posedge clk) begin
                if (!rst_n) begin
                    burst_beat <= {BL{1'b0}};
                    first <= 1'b1;
                    carry_valid <= {KEYS{1'b0}};
                    out_valid <= 1'b0;
                    tail_valid <= 1'b0;
                end else begin
                    if (step) begin
                        burst_beat <= burst_last ? {BL{1'b0}} : burst_beat + 1'b1;
                        first <= finish;
                        carry_valid[carry_key] <= save;
                        tail_valid <= wraps && end_segment;
                    end else if (emit_tail) begin
                        carry_valid[carry_key] <= 1'b0;
                        tail_valid <= 1'b0;
                    end
                    if (emit_beat || emit_tail)
                        out_valid <= 1'b1;
                    else if (out_ready)
                        out_valid <= 1'b0;
                end
            end

            always @(posedge clk) begin
                if (step) begin
                    remaining <= (bytes_left - nbytes32) & LMASK;
                    moved <= (offset + nbytes32) & LMASK;
                    burst_offset <= first_byte & LMASK;
                    error_offset <= result_offset;
                    response <= result_resp;
                    if (wraps && end_segment)
                        tail_key <= input_key;
                end
                if (emit_beat || emit_tail) begin
                    out_data <= emit_tail ? {8'd0, carry_data} : joined;
                    out_beat <= {emit_tail ? carry_tag : beat_tag, 7'd0,
                                 emit_tail ? carry_err : beat_err,
                                 emit_tail || (end_segment && !wraps),
                                 emit_tail ? {{(7-L){1'b0}}, carry_bytes} : emitted_bytes};
                    out_port <= {1'b0, beat_key[4]};
                    out_queue <= beat_key[3:0];
                    out_ends <= emit_tail ? carry_ends : wraps ? prefix_ends : ends;
                end
            end

            // A beat can hold the last byte of several commands. Keep
            // results in command order and release only the per-port
            // endings that have crossed the output handshake.
            wire [111:0] result = ({110'd0, result_resp} << AXDZ_MV_RESULT_RESP_LSB)
                               | ({111'd0, b_fake} << AXDZ_MV_RESULT_WINDOW_LSB)
                               | ({108'd0, i_queue} << AXDZ_MV_RESULT_QUEUE_LSB)
                               | ({108'd0, i_gen} << AXDZ_MV_RESULT_GEN_LSB)
                               | ({88'd0, i_tag} << AXDZ_MV_RESULT_TAG_LSB)
                               | ({104'd0, i_tid} << AXDZ_MV_RESULT_TID_LSB)
                               | ({80'd0, i_len} << AXDZ_MV_RESULT_BYTES_LSB)
                               | ({80'd0, result_offset} << AXDZ_MV_RESULT_ERR_OFFSET_LSB);
            wire result_full, result_valid, result_port;
            axidmaz_fifo #(.WIDTH(113), .DEPTH_LOG2(CMD_LOG2)) u_res (
                .clk(clk), .rst_n(rst_n), .push(info_pop), .din({i_port[0], result}), .full(result_full),
                .pop(res_fire), .dout({result_port, res_data}), .dout_valid(result_valid));

            reg [CW-1:0] eligible [0:KEYS-1];
            wire [4:0] result_id = {result_port, res_data[AXDZ_MV_RESULT_QUEUE_LSB +: 4]};
            wire [4:0] out_id = {out_port[0], out_queue};
            wire [KW-1:0] result_key = DRE_INTERLEAVE != 0 ? result_id[KW-1:0] : {KW{1'b0}};
            wire [KW-1:0] out_key = DRE_INTERLEAVE != 0 ? out_id[KW-1:0] : {KW{1'b0}};
            wire       arrive = out_valid && out_ready && out_ends != 0;
            wire       same_key = result_key == out_key;
            integer k;
            always @(posedge clk) begin
                if (!rst_n) begin
                    for (k = 0; k < KEYS; k = k + 1)
                        eligible[k] <= {CW{1'b0}};
                end else begin
                    if (arrive)
                        eligible[out_key] <= eligible[out_key] + out_ends
                                             - {{(CW-1){1'b0}}, res_fire && same_key};
                    if (res_fire && !(arrive && same_key))
                        eligible[result_key] <= eligible[result_key] - 1'b1;
                end
            end
            assign res_valid = result_valid && eligible[result_key] != 0;
            assign result_overflow = info_pop && result_full;
            wire unused_keys = &{1'b0, result_id, out_id};
`ifndef SYNTHESIS
            always @(posedge clk)
                if (rst_n && step && (nbytes == 0 || nbytes > transfer_bytes))
                    $error("rd_mover: DRE fragment outside the planned transfer");
`endif
        end else begin : g_aligned
            reg  [BL-1:0] bcnt;                 // beats taken from the current descriptor
            reg  [DW-1:0] acc;                  // output word being merged from narrow pieces
            reg         acc_err;
            reg         fresh;                  // next step starts a command
            reg  [31:0] cleft_r, coff_r;        // bytes of the command not yet emitted / emitted
            reg         err_seen_r, win_r;
            reg  [1:0]  resp_r;
            reg  [31:0] eoff_r;
            reg  [31:0] boff_r;                 // offset of the current burst's first byte
            reg         lw_r;                   // the next word ends the command (when not fresh)
            reg         out_res;                // the beat in the output register ends a command
            reg  [111:0] out_rword;

            wire [31:0] cleft = fresh ? i_len : cleft_r;
            wire [31:0] coff  = fresh ? 32'd0 : coff_r;
            wire        err_seen = !fresh && err_seen_r;

            wire [1:0]    d_resp = d_q[DW +: 2];
            wire [DW-1:0] d_data = b_fake ? {DW{1'b0}} : d_q[DW-1:0];
            wire          emit   = !b_narrow || b_wlast;
            wire          o_free = !out_valid || out_ready;
            wire          tail_pending, tail_err, extra_half, half_err;
            wire [6:0]    tail_bytes, half_bytes;
            wire [DW/2-1:0] tail_data;
            wire [DW-1:0] half_data;
            wire          step   = bd_v && info_v && (b_fake || d_v) && (!emit || o_free) && !tail_pending;
            wire          last_w = i_upper ? (b_clast && bcnt == b_beats_m1) : (fresh ? i_le1 : lw_r);
            wire          first_w;
            wire          emit_beat = step && emit && (!i_upper || !first_w || last_w);
            wire          emit_tail = tail_pending && o_free;

            assign d_pop    = step && !b_fake;
            assign bd_pop   = step && bcnt == b_beats_m1;
            assign info_pop = step && emit && last_w;

            // merge a narrow piece into the word on its byte lanes
            reg [DW-1:0] lane_m;
            integer bi;
            always @(*) begin
                for (bi = 0; bi < DWB; bi = bi + 1)
                    lane_m[8*bi +: 8] = (bi >= {26'd0, b_lane} && bi < {26'd0, b_lane} + (32'd1 << b_size))
                                      ? 8'hFF : 8'h00;
            end
            wire [DW-1:0] word   = b_narrow ? ((acc & ~lane_m) | (d_data & lane_m)) : d_data;
            wire          b_err  = b_fake || d_resp[1];
            if (L == 6) begin : g_upper_half
                // Carry only one half-word between physical words. The final
                // upper half may need its own beat after the last AXI transfer.
                reg [255:0] carry;
                reg         carry_err, pending, lo_err, hi_err, first_phys;
                reg [6:0]   pending_bytes;
                wire [6:0]  upper_bytes = last_w ? cleft[6:0] : (first_w ? 7'd32 : 7'd64);
                wire        lo = lo_err || (b_err && (!b_narrow || !b_lane[5]));
                wire        hi = hi_err || (b_err && (!b_narrow || b_lane[5]));
                assign extra_half = last_w && !first_w && upper_bytes > 7'd32;
                assign half_bytes = first_w ? upper_bytes :
                                    (upper_bytes > 7'd32 ? 7'd64 : 7'd32 + upper_bytes);
                assign half_data = {word[255:0], first_w ? word[511:256] : carry};
                assign half_err = first_w ? hi : carry_err || lo;
                assign tail_pending = pending;
                assign tail_data = carry;
                assign tail_bytes = pending_bytes;
                assign tail_err = carry_err;
                assign first_w = first_phys;

                always @(posedge clk) begin
                    if (!rst_n) begin
                        pending <= 1'b0;
                        lo_err  <= 1'b0;
                        hi_err  <= 1'b0;
                        first_phys <= 1'b1;
                    end else begin
                        if (step && emit)
                            first_phys <= last_w;
                        if (emit_tail)
                            pending <= 1'b0;
                        if (step && i_upper) begin
                            lo_err <= !emit && lo;
                            hi_err <= !emit && hi;
                            if (emit) begin
                                carry     <= word[511:256];
                                carry_err <= hi;
                                if (extra_half) begin
                                    pending       <= 1'b1;
                                    pending_bytes <= upper_bytes - 7'd32;
                                end
                            end
                        end
                    end
                end
            end else begin : g_direct
                assign {tail_pending, tail_err, extra_half, half_err} = 4'd0;
                assign first_w = 1'b0;
                assign {tail_bytes, half_bytes} = 14'd0;
                assign tail_data = {(DW/2){1'b0}};
                assign half_data = {DW{1'b0}};
            end
            wire          new_err = !b_fake && d_resp[1] && !err_seen;
            wire [1:0]    resp_n  = new_err ? d_resp : (err_seen ? resp_r : AXDZ_MV_RESP_OKAY);
            // ERR_OFFSET: the first byte of the burst that returned the first error
            wire [5:0]    lane_off = b_lane & {!(i_upper && first_w), 5'b11111};
            wire [31:0]   boff    = (bcnt == {BL{1'b0}}) ? coff + {26'd0, b_narrow ? lane_off : 6'd0} : boff_r;
            wire [31:0]   eoff_n  = new_err ? boff : (err_seen ? eoff_r : 32'd0);
            wire          win_n   = (!fresh && win_r) || b_fake;
            wire [6:0]    nb      = i_upper ? half_bytes : (last_w ? cleft[6:0] : DWB[6:0]);
            // Only nonfinal updates feed another physical word of this command.
            wire [31:0]   word_bytes = i_upper && first_w ? 32'd32 : DWB;

            wire [111:0] rword = ({110'd0, resp_n}       << AXDZ_MV_RESULT_RESP_LSB)
                               | ({111'd0, win_n}        << AXDZ_MV_RESULT_WINDOW_LSB)
                               | ({108'd0, i_queue}      << AXDZ_MV_RESULT_QUEUE_LSB)
                               | ({108'd0, i_gen}        << AXDZ_MV_RESULT_GEN_LSB)
                               | ({88'd0, i_tag}         << AXDZ_MV_RESULT_TAG_LSB)
                               | ({104'd0, i_tid}        << AXDZ_MV_RESULT_TID_LSB)
                               | ({80'd0, i_len}         << AXDZ_MV_RESULT_BYTES_LSB)
                               | ({80'd0, eoff_n & LMASK} << AXDZ_MV_RESULT_ERR_OFFSET_LSB);

            wire out_fire = out_valid && out_ready;

            always @(posedge clk) begin
                if (!rst_n) begin
                    out_valid  <= 1'b0;
                    out_res    <= 1'b0;
                    bcnt       <= {BL{1'b0}};
                    fresh      <= 1'b1;
                    acc_err    <= 1'b0;
                    err_seen_r <= 1'b0;
                    win_r      <= 1'b0;
                end else begin
                    if (emit_beat || emit_tail)
                        out_valid <= 1'b1;
                    else if (out_ready)
                        out_valid <= 1'b0;
                    if (step) begin
                        bcnt <= (bcnt == b_beats_m1) ? {BL{1'b0}} : bcnt + 1'b1;
                        if (emit) begin
                            acc_err <= 1'b0;
                            fresh   <= last_w;
                        end else begin
                            acc_err <= acc_err || b_err;
                            fresh   <= 1'b0;
                        end
                        err_seen_r <= !(emit && last_w) && (err_seen || new_err);
                        win_r      <= !(emit && last_w) && win_n;
                    end
                    if (emit_beat || emit_tail)
                        out_res <= emit_tail || (last_w && !(i_upper && extra_half));
                end
            end

            always @(posedge clk) begin
                if (step) begin
                    acc     <= emit ? {DW{1'b0}} : word;
                    resp_r  <= resp_n;
                    eoff_r  <= eoff_n & LMASK;
                    boff_r  <= boff & LMASK;
                    cleft_r <= (cleft - (emit ? word_bytes : 32'd0)) & LMASK;
                    lw_r    <= emit ? (fresh ? i_le2 : cleft_r <= 2 * DWB) : last_w;
                    coff_r  <= (coff + (emit ? word_bytes : 32'd0)) & LMASK;
                    if (emit_beat) begin
                        out_data  <= i_upper ? half_data : word;
                        out_beat  <= ({33'd0, nb}               << AXDZ_MV_BEAT_NBYTES_LSB)
                                   | ({39'd0, last_w && !i_join && !(i_upper && extra_half)} << AXDZ_MV_BEAT_END_LSB)
                                   | ({39'd0, i_upper ? half_err : (acc_err || b_err)} << AXDZ_MV_BEAT_ERR_LSB)
                                   | ({16'd0, i_tag}             << AXDZ_MV_BEAT_TAG_LSB);
                        out_port  <= i_port;
                        out_queue <= i_queue;
                        out_rword <= rword;
                    end
                end
                if (emit_tail) begin
                    out_data[DW/2-1:0] <= tail_data;
                    out_beat[AXDZ_MV_BEAT_NBYTES_LSB +: 7] <= tail_bytes;
                    out_beat[AXDZ_MV_BEAT_END_LSB] <= 1'b1;
                    out_beat[AXDZ_MV_BEAT_ERR_LSB] <= tail_err;
                end
            end

            // results, in acceptance order (commands complete in order)
            wire res_full;
            axidmaz_fifo #(.WIDTH(112), .DEPTH_LOG2(CMD_LOG2)) u_res (
                .clk(clk), .rst_n(rst_n), .push(out_fire && out_res), .din(out_rword), .full(res_full),
                .pop(res_fire), .dout(res_data), .dout_valid(res_valid));

            assign planned_end = bd_pop && b_clast;
            assign consumed_end = step && emit && last_w;
            assign result_overflow = out_fire && out_res && res_full;
        end
    endgenerate

    // ------------------------------------------------------------------
    // Simulation checks: illegal commands, buffer and result overflow
    // ------------------------------------------------------------------
    wire unused_ok = &{1'b0, a_dn[ADDR_BITS], ovf_s[32], mid_s[32], pc_beats_x, b_lim13, pc_len32[31:8], beats,
                       b_wlast, b_lane, i_port, i_le1, i_le2, i_upper, i_lane, c_le1, c_le2, c_upper,
                       q_len_x[LB+31:32], q_len_m1_x[LB+31:32], i_len_x[LB+31:32]};

`ifndef SYNTHESIS
    wire [31:0] align = (c_class == AXDZ_MV_CLASS_PAYLOAD) ? DWB : ((DWB < 32) ? DWB : 32);
    always @(posedge clk) begin
        if (rst_n && cmd_fire) begin
            if (c_op != AXDZ_MV_OP_MOVE)
                $error("rd_mover: OP is not MOVE");
            if (c_port != AXDZ_MV_PORT_STREAM && c_port != AXDZ_MV_PORT_CONTROL)
                $error("rd_mover: PORT is not STREAM or CONTROL");
            if (c_trunc)
                $error("rd_mover: TRUNC on a read");
            if (c_len_w == 32'd0)
                $error("rd_mover: LEN is 0");
            if ((c_len_w & ~LMASK) != 32'd0)
                $error("rd_mover: LEN at or above 2**LEN_BITS");
            if ({1'b0, c_addr} + {33'd0, c_len_w} > (65'd1 << ADDR_BITS))
                $error("rd_mover: ADDR + LEN exceeds the address width");
            if (DRE == 0 && c_addr[31:0] % align != 0)
                $error("rd_mover: ADDR not aligned for an aligned-only build (movers.md section 10)");
            if (DRE == 0 && c_join && c_len_w % DWB != 0)
                $error("rd_mover: JOIN length not a multiple of the bus width needs DRE");
            if (DRE != 0 && DRE_INTERLEAVE == 0 && (|chains) && !chains[{c_port[0], c_queue}])
                $error("rd_mover: only the open JOIN chain may submit commands with DRE_INTERLEAVE=0");
        end
        if (rst_n && r_fire && d_full)
            $error("rd_mover: read data buffer overflow");
        if (rst_n && result_overflow)
            $error("rd_mover: result buffer overflow");
        if (rst_n && planned_end != consumed_end)
            $error("rd_mover: planned command end and beat count disagree");
    end
`endif

endmodule
