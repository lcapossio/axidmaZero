// axidmaZero - AXI4 write mover (docs/movers.md sections 5, 6, 7, 8, 9)
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Executes write MOVE commands: consumes source beats from the command's
// port until LEN bytes, the end of an END beat or the queue's flush,
// writes them from ADDR upward with full-width bursts (greedy within
// MAX_BURST and 4 KiB, exact WSTRB, no read-modify-write), checks the
// address windows on LEN, and returns one result per command, in
// acceptance order, once every B response of its bursts has arrived.
//
//   command -> accept (TID) -> S0a: sums -> S0b: window check -> engine:
//           one source beat per clock -> W buffer; a burst closes at
//           MAX_BURST, at the 4 KiB boundary or at the command's end
//           -> AW queue -> AW (W follows) ; B -> result
//
// Bandwidth: one source beat and one W beat per clock, with no bubble
// between bursts or commands. An AW issues only once all its W beats are
// buffered, so W never waits for the source (movers.md section 6), and at
// most WR_OUTSTANDING bursts are in flight.
//
// Source ports. One source input carries every port: the mover drives
// src_port / src_queue (its current command's PORT and QUEUE) and the
// integration muxes that port's beats onto src_*. src_drop qualifies a
// source handshake: the command ended at LEN with TRUNC inside a segment,
// so the port drops the rest of that segment, the rest of this beat
// included, and sends the drop report (section 5). A DRE command that
// ends midway through a beat without TRUNC leaves it at the source and
// remembers the consumed prefix. src_partial tells each STREAM port
// whether a held beat has such a prefix for flush resynchronisation.
//
// Sharing: a STREAM command waits for its source. A frontend that shares
// this mover between sources issues a STREAM command only once its source
// holds LEN bytes or an END (the CHUNK rule of section 10).
//
// LEN_BITS bounds the commands the integration issues: the length, beat,
// burst and offset state then keeps LEN_BITS bits (the upper ones are
// constant 0).
//
// Aligned, 512-bit half-word queue and DRE commands share the same
// window checks, burst engine and AXI response retirement.

`timescale 1ns/1ps

module axidmaz_wr_mover #(
    parameter integer DW_LOG2        = 3,      // bus bytes, log2 (MM_BYTES_LOG2)
    parameter integer ADDR_BITS      = 32,
    parameter integer MAX_BURST      = 16,     // beats per full-width burst
    parameter integer WR_OUTSTANDING = 4,      // bursts in flight
    parameter integer BUF_LOG2       = 6,      // W data buffer, beats, log2
    parameter integer CMD_LOG2       = 4,      // outstanding commands, log2
    parameter integer NUM_WINDOWS    = 0,
    parameter integer DRE            = 0,
    parameter integer AXI_IDS        = 1,
    parameter integer LEN_BITS       = 32,     // every command LEN below 2**LEN_BITS (8..32)
    parameter integer DRE_SOURCE_SPLIT = 1,    // 0 when sources continue only on beat boundaries
    parameter integer DRE_SPLIT_QUEUE = -1,    // -1 for any source, else only this STREAM queue
    // derived, do not override
    parameter integer DW             = 8 << DW_LOG2,
    parameter integer DWB            = 1 << DW_LOG2,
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

    // source beats (section 3) of the port src_port / src_queue selects
    input  wire                  src_valid,
    output wire                  src_ready,
    output wire                  src_ready_ctl, // ready when the selected source is CONTROL
    input  wire [DW-1:0]         src_data,
    input  wire [39:0]           src_beat,
    output wire [1:0]            src_port,
    output wire [3:0]            src_queue,
    output wire                  src_drop,      // with the handshake: drop the rest of the segment
    output wire [15:0]           src_partial,   // per STREAM queue: a held source beat was partly consumed

    // flush, one per queue (section 9): stops that queue's STREAM commands
    input  wire [15:0]           flush,

    // no command outstanding (global reset step 3)
    output wire                  idle,

    // address windows (abi.md section 6); none enabled = no checking
    input  wire [NW-1:0]         win_en,
    input  wire [64*NW-1:0]      win_base,
    input  wire [64*NW-1:0]      win_limit,     // inclusive
    input  wire [NW-1:0]         win_write,
    input  wire [NW-1:0]         win_queue,
    input  wire [NW-1:0]         win_payload,

    // AXI4 write master (one ID)
    output reg  [ADDR_BITS-1:0]  m_axi_awaddr,
    output reg  [7:0]            m_axi_awlen,
    output wire [2:0]            m_axi_awsize,
    output wire [1:0]            m_axi_awburst,
    output wire                  m_axi_awlock,
    output reg  [3:0]            m_axi_awcache,
    output reg  [2:0]            m_axi_awprot,
    output reg  [3:0]            m_axi_awqos,
    output reg                   m_axi_awvalid,
    input  wire                  m_axi_awready,
    output reg  [DW-1:0]         m_axi_wdata,
    output reg  [DWB-1:0]        m_axi_wstrb,
    output reg                   m_axi_wlast,
    output reg                   m_axi_wvalid,
    input  wire                  m_axi_wready,
    input  wire [1:0]            m_axi_bresp,
    input  wire                  m_axi_bvalid,
    output wire                  m_axi_bready
);

`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer L      = DW_LOG2;
    localparam integer INFL_W = $clog2(WR_OUTSTANDING + 1) + 1;
    localparam integer BT_LOG2 = (WR_OUTSTANDING > 2) ? $clog2(WR_OUTSTANDING) : 1;
    // lengths, byte offsets, beat and burst counts are below 2**LB
    localparam integer LB     = LEN_BITS;
    localparam [31:0]  LMASK  = (LB >= 32) ? 32'hFFFF_FFFF : ((32'd1 << LB) - 32'd1);
    localparam         FIXED_SPLIT = DRE != 0 && DRE_SOURCE_SPLIT != 0 && DRE_SPLIT_QUEUE >= 0;

    // ------------------------------------------------------------------
    // Build parameter checks (docs/architecture.md section 8)
    // ------------------------------------------------------------------
    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6 (32..512-bit bus)")
        `AXDZ_CHECK(bad_addr, ADDR_BITS < 32 || ADDR_BITS > 64, "ADDR_BITS must be 32..64")
        `AXDZ_CHECK(bad_burst, MAX_BURST < 1 || MAX_BURST > 256 || (MAX_BURST << DW_LOG2) > 4096,
                    "MAX_BURST must be 1..256 beats and at most 4 KiB")
        `AXDZ_CHECK(bad_outst, WR_OUTSTANDING < 1 || WR_OUTSTANDING > 64, "WR_OUTSTANDING must be 1..64")
        `AXDZ_CHECK(bad_buf, (1 << BUF_LOG2) < MAX_BURST || BUF_LOG2 < 1 || BUF_LOG2 > 12,
                    "the W data buffer must hold one burst (2**BUF_LOG2 >= MAX_BURST), BUF_LOG2 1..12")
        `AXDZ_CHECK(bad_cmds, CMD_LOG2 < 1 || (1 << CMD_LOG2) > AXDZ_MV_MAX_CMDS,
                    "2**CMD_LOG2 outstanding commands must be 2..max_cmds")
        `AXDZ_CHECK(bad_windows, NUM_WINDOWS < 0 || NUM_WINDOWS > 16, "NUM_WINDOWS must be 0..16")
        `AXDZ_CHECK(bad_dre, DRE != 0 && DRE != 1, "DRE must be 0 or 1")
        `AXDZ_CHECK(bad_source_split, DRE_SOURCE_SPLIT != 0 && DRE_SOURCE_SPLIT != 1,
                    "DRE_SOURCE_SPLIT must be 0 or 1")
        `AXDZ_CHECK(bad_split_queue, DRE_SPLIT_QUEUE < -1 || DRE_SPLIT_QUEUE > 15,
                    "DRE_SPLIT_QUEUE must be -1 or 0..15")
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
    wire [63:0] c_addr  = cmd_data[AXDZ_MV_CMD_ADDR_LSB +: 64];

    // ------------------------------------------------------------------
    // Accept: TID, outstanding count
    // ------------------------------------------------------------------
    reg  [CMD_LOG2:0] outst;            // accepted, result not yet accepted
    reg  [7:0]        tid;
    wire              cq_full;
    wire              res_fire = res_valid && res_ready;

    assign cmd_ready = !outst[CMD_LOG2] && !cq_full;
    wire   cmd_fire  = cmd_valid && cmd_ready;
    assign idle      = outst == 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            outst <= {(CMD_LOG2 + 1){1'b0}};
            tid   <= 8'd0;
        end else begin
            outst <= outst + {{CMD_LOG2{1'b0}}, cmd_fire} - {{CMD_LOG2{1'b0}}, res_fire};
            if (cmd_fire)
                tid <= tid + 8'd1;
        end
    end

    localparam integer CW = ADDR_BITS + LB + 2 + 4 + 4 + 24 + 1 + 1 + 4 + 3 + 4 + 8;
    wire [CW-1:0] cq_in = {c_addr[ADDR_BITS-1:0], c_len_w[LB-1:0], c_port, c_queue, c_gen, c_tag, c_trunc,
                           c_class, c_cache, c_prot, c_qos, tid};
    wire [CW-1:0] cq_q;
    wire          cq_v, cq_pop;
    axidmaz_fifo #(.WIDTH(CW), .DEPTH_LOG2(1)) u_cmd (
        .clk(clk), .rst_n(rst_n), .push(cmd_fire), .din(cq_in), .full(cq_full),
        .pop(cq_pop), .dout(cq_q), .dout_valid(cq_v));

    // ------------------------------------------------------------------
    // S0a: the sums
    // ------------------------------------------------------------------
    // command metadata that rides along to the result: {PORT, QUEUE, GEN, TAG, TRUNC, TID}
    localparam integer MW = 2 + 4 + 4 + 24 + 1 + 8;
    wire [ADDR_BITS-1:0] q_addr;
    wire [LB-1:0]        q_len_n;
    wire [1:0]           q_port;
    wire [3:0]           q_queue, q_gen, q_cache, q_qos;
    wire [23:0]          q_tag;
    wire                 q_trunc, q_class;
    wire [2:0]           q_prot;
    wire [7:0]           q_tid;
    assign {q_addr, q_len_n, q_port, q_queue, q_gen, q_tag, q_trunc, q_class, q_cache, q_prot, q_qos, q_tid} = cq_q;
    wire [LB+31:0]       q_len_x = {32'd0, q_len_n};
    wire [31:0]          q_len   = q_len_x[31:0];

    localparam integer   HI_W  = ADDR_BITS - 12;
    localparam integer   WO_W  = 12 - L;                          // word offset in a 4 KiB page
    localparam [31:0]    DWB32 = DWB;
    localparam [6:0]     DWB7  = DWB32[6:0];
    localparam [32:0]    WM33  = DWB - 1;

    reg                  sa_v;
    reg  [ADDR_BITS-1:0] sa_addr;
    reg  [ADDR_BITS:0]   sa_hi;         // last byte of [ADDR, ADDR + LEN)
    reg  [HI_W-1:0]      sa_pg1;        // page number + 1
    reg  [31:0]          sa_words;      // beats to LEN: ceil(LEN / DWB)
    reg  [LB-1:0]        sa_len;
    reg  [6:0]           sa_lastb;      // bytes of the beat that reaches LEN
    reg  [MW-1:0]        sa_meta;
    reg                  sa_class;
    reg  [3:0]           sa_cache, sa_qos;
    reg  [2:0]           sa_prot;
    wire                 sa_adv;

    assign cq_pop = cq_v && (!sa_v || sa_adv);

    wire [32:0] q_wsum = {1'b0, q_len} + WM33;
    wire [32:0] q_wsh  = q_wsum >> L;               // below 2**31

    always @(posedge clk) begin
        if (!rst_n)
            sa_v <= 1'b0;
        else if (cq_pop)
            sa_v <= 1'b1;
        else if (sa_adv)
            sa_v <= 1'b0;
    end

    always @(posedge clk) begin
        if (cq_pop) begin
            sa_addr  <= q_addr;
            sa_hi    <= {1'b0, q_addr} + {{(ADDR_BITS - 31){1'b0}}, q_len - 32'd1};
            sa_pg1   <= q_addr[ADDR_BITS-1:12] + 1'b1;
            sa_words <= q_wsh[31:0] & LMASK;
            sa_len   <= q_len_n;
            sa_lastb <= ((q_len[6:0] & WM33[6:0]) == 7'd0) ? DWB7 : (q_len[6:0] & WM33[6:0]);
            sa_meta  <= {q_port, q_queue, q_gen, q_tag, q_trunc, q_tid};
            sa_class <= q_class;
            sa_cache <= q_cache;
            sa_prot  <= q_prot;
            sa_qos   <= q_qos;
        end
    end

    // ------------------------------------------------------------------
    // S0b: window check on [ADDR, ADDR + LEN), LEN being the maximum
    // ------------------------------------------------------------------
    wire [64:0] ex_lo, ex_hi;
    generate
        if (ADDR_BITS < 64) begin : g_ext
            assign ex_lo = {{(65 - ADDR_BITS){1'b0}}, sa_addr};
            assign ex_hi = {{(64 - ADDR_BITS){1'b0}}, sa_hi};
        end else begin : g_noext
            assign ex_lo = {1'b0, sa_addr};
            assign ex_hi = sa_hi;
        end
    endgenerate
    wire [NW-1:0] hit;
    genvar gw;
    generate
        for (gw = 0; gw < NW; gw = gw + 1) begin : g_win
            wire [64:0] base  = {1'b0, win_base[64*gw +: 64]};
            wire [64:0] limit = {1'b0, win_limit[64*gw +: 64]};
            wire        use_w = win_en[gw] && win_write[gw] && (sa_class ? win_queue[gw] : win_payload[gw]);
            assign hit[gw] = use_w && base <= ex_lo && ex_hi <= limit;
        end
    endgenerate
    wire checking = (NUM_WINDOWS > 0) && (|win_en);

    reg                  s0_v;
    reg  [ADDR_BITS-1:0] s0_addr;
    reg  [HI_W-1:0]      s0_pg1;
    reg  [31:0]          s0_words;
    reg  [LB-1:0]        s0_len;
    reg  [6:0]           s0_lastb;
    reg                  s0_le1;        // the first beat reaches LEN
    reg                  s0_bad;        // window violation: consume, write nothing
    reg  [MW-1:0]        s0_meta;
    reg  [3:0]           s0_cache, s0_qos;
    reg  [2:0]           s0_prot;
    wire                 e_load;

    assign sa_adv = sa_v && (!s0_v || e_load);

    always @(posedge clk) begin
        if (!rst_n)
            s0_v <= 1'b0;
        else if (sa_adv)
            s0_v <= 1'b1;
        else if (e_load)
            s0_v <= 1'b0;
    end

    always @(posedge clk) begin
        if (sa_adv) begin
            s0_addr  <= sa_addr;
            s0_pg1   <= sa_pg1;
            s0_words <= sa_words;
            s0_len   <= sa_len;
            s0_lastb <= sa_lastb;
            s0_le1   <= sa_words == 32'd1;
            s0_bad   <= checking && !(|hit);
            s0_meta  <= sa_meta;
            s0_cache <= sa_cache;
            s0_prot  <= sa_prot;
            s0_qos   <= sa_qos;
        end
    end

    // ------------------------------------------------------------------
    // Engine: one source beat per clock. Count accepted bytes separately
    // from AXI words when a 512-bit queue command starts in the upper half.
    // ------------------------------------------------------------------
    // an open burst holds fewer than MAX_BURST words: BL bits for its word
    // count, AWLEN and the W beat count
    localparam integer    BL       = (MAX_BURST <= 2) ? 1 : $clog2(MAX_BURST);
    localparam [31:0]     MB32     = MAX_BURST - 1;
    localparam [BL-1:0]   MBM1     = MB32[BL-1:0];
    localparam [WO_W-1:0] WO_LAST  = {WO_W{1'b1}};

    reg                  busy;
    reg  [1:0]           e_port;
    reg  [3:0]           e_queue, e_gen;
    reg  [23:0]          e_tag;
    reg                  e_trunc, e_bad;
    reg                  e_upper;
    reg  [7:0]           e_tid;
    reg  [3:0]           e_cache, e_qos;
    reg  [2:0]           e_prot;
    reg  [31:0]          wleft;         // beats still allowed before LEN
    reg                  lastw;         // the next beat reaches LEN
    reg  [6:0]           lastb;
    reg  [DWB-1:0]       lmask;         // lastw ? the first lastb lanes : all lanes
    reg  [31:0]          pcnt;          // beats consumed
    reg                  in_err;
    reg  [WO_W-1:0]      woff;          // word offset of the next word in its page
    reg  [HI_W-1:0]      c_pg, c_pg1;   // page number, and page number + 1
    reg  [BL-1:0]        bw;            // words in the open burst
    reg  [ADDR_BITS-1:0] b_addr;        // open burst: first word address
    reg  [31:0]          b_off;         // open burst: offset from ADDR of its first byte
    reg  [31:0]          nbur, nbur1;   // bursts closed, and that + 1
    reg                  has_bur;
    reg                  epar;          // parity of the bursty commands, for B attribution
    wire                 w_full, aw_full;

    wire        e_stream = e_port == AXDZ_MV_PORT_STREAM;
    wire        fl       = e_stream && flush[e_queue];
    wire [6:0]  s_nb     = src_beat[AXDZ_MV_BEAT_NBYTES_LSB +: 7];
    wire        s_end    = src_beat[AXDZ_MV_BEAT_END_LSB];
    wire        s_err    = src_beat[AXDZ_MV_BEAT_ERR_LSB];

    wire        pending_tail, carry_valid, source_high, tail_end, tail_drop;
    wire        pop, over, endf, ends_pop, fin_fl, defer_fin, push;
    wire [6:0]  take, tail_take;
    wire [31:0] word_off, command_bytes;
    wire        can_take = busy && !fl && !w_full && !aw_full && !pending_tail;
    // CONTROL uses whole source beats when only the RX stream can split.
    // Keep its ready path independent of the selected beat's size.
    assign src_ready_ctl = FIXED_SPLIT ? busy && !w_full && !aw_full && !pending_tail : src_ready;
    assign src_port  = e_port;
    assign src_queue = e_queue;
    assign fin_fl = busy && fl && !aw_full && !pending_tail && (!carry_valid || !w_full);
    reg  [DWB-1:0] th_s0, th_lb;    // the first s0_lastb, lastb lanes
    integer ti;
    always @(*) begin
        for (ti = 0; ti < DWB; ti = ti + 1) begin
            th_s0[ti] = ti < s0_lastb;
            th_lb[ti] = ti < lastb;
        end
    end
    wire        write_tail = pending_tail && !w_full && !aw_full;
    wire        fin      = (ends_pop && !defer_fin) || fin_fl || write_tail;
    wire        bw_zero  = bw == {BL{1'b0}};
    wire        close_p  = push && (bw == MBM1 || woff == WO_LAST || fin);
    wire        close_n  = fin && !push && !bw_zero;             // ends with an open burst, no word
    wire        close    = close_p || close_n;

    // the burst being closed
    wire [ADDR_BITS-1:0] cur_addr = {c_pg, woff, {L{1'b0}}};
    // A close with an empty burst implies a word was pushed. Select
    // its address without putting the DRE push decision in the data mux.
    wire                 burst_start = bw_zero && (DRE != 0 || push);
    wire [ADDR_BITS-1:0] k_addr   = burst_start ? cur_addr : b_addr;
    wire [31:0]          k_off    = (burst_start ? word_off : b_off) & LMASK;
    wire [BL-1:0]        k_len    = push ? bw : bw - 1'b1;

    // next page number, from registers only, kept off the late enables
    // Commands shorter than 4 KiB need only the first successor page.
    (* keep = "true" *) wire [HI_W-1:0] c_pg2 = (LB > 12) ? c_pg1 + 1'b1 : {HI_W{1'b0}};

    wire [MW-1:0] s0_m = s0_meta;
    wire [L-1:0]  s0_skip;
    wire [6:0]    src_last_sum = s0_lastb + {{(7-L){1'b0}}, s0_skip};
    wire          src_extra = FIXED_SPLIT && src_last_sum > DWB7;
    // In the packet-core DRE build, start the next command after the
    // current one retires from this engine. That keeps the shifted
    // final-beat decision off the command setup pipeline and its enables.
    assign e_load = s0_v && (!busy || ((DRE == 0 || (DRE_SOURCE_SPLIT != 0 && !FIXED_SPLIT)) && fin));

    always @(posedge clk) begin
        if (!rst_n) begin
            busy    <= 1'b0;
            epar    <= 1'b0;
            e_port  <= AXDZ_MV_PORT_STREAM;     // a defined source select while idle
            e_queue <= 4'd0;
        end else begin
            if (e_load) begin
                busy    <= 1'b1;
                e_port  <= s0_m[MW-1 -: 2];
                e_queue <= s0_m[MW-3 -: 4];
            end else if (fin) begin
                busy    <= 1'b0;
            end
            if (fin && (has_bur || close))
                epar <= !epar;
        end
    end

    always @(posedge clk) begin
        if (e_load) begin
            {e_gen, e_tag, e_trunc, e_tid} <= s0_m[MW-7:0];
            e_bad   <= s0_bad;
            e_upper <= L == 6 && s0_addr[L-1];
            e_cache <= s0_cache;
            e_prot  <= s0_prot;
            e_qos   <= s0_qos;
            wleft   <= s0_words + {31'd0, src_extra};
            lastw   <= s0_le1 && !src_extra;
            lastb   <= FIXED_SPLIT ? src_last_sum - (src_extra ? DWB7 : 7'd0) : s0_lastb;
            lmask   <= s0_le1 ? th_s0 : {DWB{1'b1}};
            pcnt    <= 32'd0;
            in_err  <= 1'b0;
            woff    <= s0_addr[11:L];
            c_pg    <= s0_addr[ADDR_BITS-1:12];
            c_pg1   <= s0_pg1;
            bw      <= {BL{1'b0}};
            nbur    <= 32'd0;
            nbur1   <= 32'd1;
            has_bur <= 1'b0;
        end else begin
            if (pop) begin
                wleft  <= (wleft - 32'd1) & LMASK;
                lastw  <= wleft == 32'd2;
                lmask  <= (wleft == 32'd2) ? th_lb : {DWB{1'b1}};
                pcnt   <= (pcnt + 32'd1) & LMASK;
                in_err <= in_err || s_err;
            end
            if (push) begin
                woff <= woff + 1'b1;
                if (woff == WO_LAST) begin
                    c_pg  <= c_pg1;
                    if (LB > 12)
                        c_pg1 <= c_pg2;
                end
            end
            if (burst_start) begin
                b_addr <= cur_addr;
                b_off  <= word_off & LMASK;
            end
            if (close) begin
                bw      <= {BL{1'b0}};
                nbur    <= nbur1;
                nbur1   <= (nbur1 + 32'd1) & LMASK;
                has_bur <= 1'b1;
            end else if (push) begin
                bw <= bw + 1'b1;
            end
        end
    end

    // W data buffer: {WSTRB, WDATA}. The strobes are the first take lanes:
    // take = min(s_nb, lastb) on the beat that reaches LEN, else s_nb, so
    // they are the source beat's lanes masked by lmask, kept in a register
    // (for Fmax: the beat comes from a RAM)
    reg [DWB-1:0] strb;
    integer si;
    always @(*) begin
        for (si = 0; si < DWB; si = si + 1)
            strb[si] = si < s_nb && lmask[si];
    end

    wire [DW+DWB-1:0] d_in, d_q;
    wire              d_v, d_pop;
    generate
        if (!FIXED_SPLIT) begin : g_no_setup_skip
            assign s0_skip = {L{1'b0}};
        end
        if (DRE == 0) begin : g_aligned_source
            assign src_ready = can_take;
            assign src_partial = 16'd0;
            assign pop = src_valid && can_take;
            assign over = lastw && s_nb > lastb;
            assign take = over ? lastb : s_nb;
            assign endf = s_end && !over;
            assign ends_pop = pop && (lastw || s_end);
            assign defer_fin = ends_pop && e_upper && !e_bad && source_high;
            assign push = !e_bad && ((pop && (s_nb != 7'd0 || carry_valid)) ||
                                     write_tail || (fin_fl && carry_valid));
            assign src_drop = e_trunc && lastw && !endf;
            assign word_off = (pcnt << L) - ((e_upper && pcnt != 32'd0) ? 32'd32 : 32'd0);
            assign command_bytes = pcnt & LMASK;
        end
        if (DRE != 0) begin : g_dre
            localparam [L:0] BUS_BYTES = {1'b1, {L{1'b0}}};

            wire [L-1:0] skip;
            wire reaches_limit;
            assign pop = can_take && src_valid;
            assign endf = s_end && !over;
            assign ends_pop = pop && (reaches_limit || s_end);
            assign src_drop = e_trunc && reaches_limit && !endf;

            if (DRE_SOURCE_SPLIT != 0) begin : g_source_split
                wire [6:0] skip7 = {{(7-L){1'b0}}, skip};
                wire keep_source = over && !e_trunc;
                wire [L-1:0] next_skip;
                assign src_ready = can_take && !keep_source;

                if (FIXED_SPLIT) begin : g_physical_source
                    // Include the parked prefix in the command's source
                    // lane count. Later beats use the normal lastw/lastb
                    // decision. Subtract the prefix from the result bytes.
                    reg [31:0] bytes_before;
                    reg saw_pop;
                    wire [6:0] physical_take = over ? lastb : s_nb;
                    assign reaches_limit = lastw;
                    assign over = lastw && s_nb > lastb;
                    assign take = physical_take - skip7;
                    assign next_skip = lastb[L-1:0];
                    assign command_bytes = (((pop || saw_pop) ? bytes_before : 32'd0) +
                                            (pop ? {25'd0, physical_take} : 32'd0)) & LMASK;
                    always @(posedge clk) begin
                        if (e_load) begin
                            bytes_before <= (32'd0 - {{(32-L){1'b0}}, s0_skip}) & LMASK;
                            saw_pop <= 1'b0;
                        end else if (pop) begin
                            bytes_before <= (bytes_before + DWB32) & LMASK;
                            saw_pop <= 1'b1;
                        end
                    end
                end else begin : g_logical_source
                    reg [31:0] left, taken;
                    wire [6:0] available = s_nb - skip7;
                    wire [31:0] available32 = {25'd0, available};
                    assign reaches_limit = left <= available32;
                    assign over = left < available32;
                    assign take = reaches_limit ? left[6:0] : available;
                    assign next_skip = skip + take[L-1:0];
                    assign command_bytes = (taken + (pop ? {25'd0, take} : 32'd0)) & LMASK;
                    always @(posedge clk) begin
                        if (e_load) begin
                            left <= {{(32-LB){1'b0}}, s0_len};
                            taken <= 32'd0;
                        end else if (pop) begin
                            left <= (left - {25'd0, take}) & LMASK;
                            taken <= command_bytes;
                        end
                    end
                end

                // The source retains a beat until the final byte or a
                // TRUNC handshake. The mover stores only the offset.
                if (DRE_SPLIT_QUEUE >= 0) begin : g_one_offset
                    wire selected = e_stream && e_queue == DRE_SPLIT_QUEUE[3:0];
                    wire selected_s0 = s0_m[MW-1 -: 2] == AXDZ_MV_PORT_STREAM &&
                                       s0_m[MW-3 -: 4] == DRE_SPLIT_QUEUE[3:0];
                    reg live;
                    reg [L-1:0] offset;
                    assign skip = selected && live ? offset : {L{1'b0}};
                    assign s0_skip = selected_s0 && live && !flush[DRE_SPLIT_QUEUE] ? offset : {L{1'b0}};
                    assign src_partial = {15'd0, live} << DRE_SPLIT_QUEUE;
                    always @(posedge clk) begin
                        if (!rst_n || flush[DRE_SPLIT_QUEUE])
                            live <= 1'b0;
                        else if (pop && selected)
                            live <= keep_source;
                        if (pop && selected && keep_source)
                            offset <= next_skip;
                    end
`ifndef SYNTHESIS
                    always @(posedge clk)
                        if (rst_n && pop && keep_source && !selected)
                            $error("wr_mover: split on a source other than DRE_SPLIT_QUEUE");
`endif
                end else begin : g_offsets
                    (* ram_style = "distributed" *) reg [L-1:0] src_offset [0:31];
                    reg [31:0] offset_live;
                    wire [4:0] key = {e_port[0], e_queue};
                    assign skip = offset_live[key] ? src_offset[key] : {L{1'b0}};
                    assign src_partial = offset_live[15:0];
                    integer q;
                    always @(posedge clk) begin
                        if (pop && keep_source)
                            src_offset[key] <= next_skip;
                        if (!rst_n)
                            offset_live <= 32'd0;
                        else begin
                            if (pop)
                                offset_live[key] <= keep_source;
                            for (q = 0; q < 16; q = q + 1)
                                if (flush[q])
                                    offset_live[q] <= 1'b0;
                        end
                    end
                end
            end else begin : g_whole_source
                // The packet RX port caps the final source beat. All
                // continuing pieces are a whole number of beats.
                assign skip = {L{1'b0}};
                assign reaches_limit = lastw;
                assign over = lastw && s_nb > lastb;
                assign take = over ? lastb : s_nb;
                assign src_ready = can_take;
                assign src_partial = 16'd0;
                assign command_bytes = ((pcnt << L) + (pop ? {25'd0, take} : 32'd0)) & LMASK;
`ifndef SYNTHESIS
                always @(posedge clk)
                    if (rst_n && ends_pop && over && !e_trunc)
                        $error("wr_mover: continuing source beat requires DRE_SOURCE_SPLIT=1");
`endif
            end

            // A destination word can contain parts of consecutive source
            // beats. Its occupied lanes are a single contiguous span.
            reg [DW-9:0] partial_data;
            reg [L-1:0] first_lane, fill;
            reg buffered, tail_valid, saved_end, saved_drop;
            reg [31:0] address_offset;
            wire [L:0] combined = {1'b0, fill} + take[L:0];
            wire [6:0] room = DWB7 - {{(7-L){1'b0}}, fill};
            wire [6:0] source_threshold = room + {{(7-L){1'b0}}, skip};
            wire full_word = FIXED_SPLIT ? s_nb >= source_threshold && (!lastw || lastb >= source_threshold) :
                             combined[L];
            wire wraps = FIXED_SPLIT ? s_nb > source_threshold && (!lastw || lastb > source_threshold) :
                         DRE_SOURCE_SPLIT != 0 ? combined > BUS_BYTES :
                         s_nb > room && (!lastw || lastb > room);
            wire word_has_bytes = buffered || (DRE_SOURCE_SPLIT != 0 && !FIXED_SPLIT ? take != 0 : s_nb != 0);
            // In the packet core a non-final source beat is full. A
            // nonempty final beat always writes the pending word.
            wire source_push = pop && word_has_bytes && (DRE_SOURCE_SPLIT == 0 || full_word || ends_pop);

            assign carry_valid = buffered;
            assign source_high = 1'b0;
            assign pending_tail = tail_valid;
            assign tail_end = saved_end;
            assign tail_drop = saved_drop;
            assign tail_take = 7'd0;    // byte count is already saved on ends_pop
            assign defer_fin = ends_pop && !e_bad && wraps;
            assign push = !e_bad && (source_push || write_tail || (fin_fl && buffered));
            assign word_off = address_offset;

            wire [L-1:0] rotate = fill - skip;
            wire [2*DW-1:0] shifted = {src_data, src_data} << {rotate, 3'b000};
            wire [DW-1:0] rotated = shifted[2*DW-1:DW];
            wire [DW-1:0] merged;
            wire [DWB-1:0] mask;
            wire [L:0] strobe_end = pop ? combined : {1'b0, fill};
            genvar k;
            for (k = 0; k < DWB - 1; k = k + 1) begin : g_byte
                assign merged[8*k +: 8] = k[L-1:0] < fill ?
                       partial_data[8*k +: 8] : rotated[8*k +: 8];
                assign mask[k] = k[L-1:0] >= first_lane && k[L:0] < strobe_end;
            end
            assign merged[DW-1:DW-8] = rotated[DW-1:DW-8];
            assign mask[DWB-1] = strobe_end[L];
            assign d_in = {mask, merged};

            always @(posedge clk) begin
                if (e_load) begin
                    address_offset <= 32'd0;
                    first_lane <= s0_addr[L-1:0];
                    fill <= s0_addr[L-1:0];
                    buffered <= 1'b0;
                end else begin
                    if (pop && !e_bad) begin
                        partial_data <= full_word ? rotated[DW-9:0] : merged[DW-9:0];
                        fill <= combined[L-1:0];
                        buffered <= full_word ? wraps : word_has_bytes;
                    end
                    if (push) begin
                        first_lane <= {L{1'b0}};
                        address_offset <= (address_offset + DWB32 - {{(32-L){1'b0}}, first_lane}) & LMASK;
                    end
                end
                if (!rst_n || write_tail)
                    tail_valid <= 1'b0;
                else if (defer_fin) begin
                    tail_valid <= 1'b1;
                    saved_end <= endf;
                    saved_drop <= src_drop;
                end
            end

            wire unused_dre = &{1'b0, shifted[DW-1:0]};
        end else if (L == 6) begin : g_upper_half
            // The upper half of each source beat belongs in the next
            // memory word. A carry from an accepted beat survives flush.
            reg [255:0] carry;
            reg [31:0]  carry_strb;
            reg         pending, end_saved, drop_saved;
            reg [6:0]   take_saved;
            assign carry_valid = |carry_strb;
            assign source_high = strb[32];
            assign pending_tail = pending;
            assign tail_end  = end_saved;
            assign tail_drop = drop_saved;
            assign tail_take = take_saved;
            assign d_in = e_upper ? {pop ? strb[31:0] : 32'd0, carry_strb, src_data[255:0], carry} :
                                     {strb, src_data};

            always @(posedge clk) begin
                if (e_load)
                    carry_strb <= 32'd0;
                else if (pop && e_upper && !e_bad)
                    carry_strb <= strb[63:32];
                if (pop && e_upper && !e_bad)
                    carry <= src_data[511:256];
                if (!rst_n || write_tail)
                    pending <= 1'b0;
                else if (defer_fin) begin
                    pending    <= 1'b1;
                    end_saved  <= endf;
                    drop_saved <= src_drop;
                    take_saved <= take;
                end
            end
        end else begin : g_direct
            assign d_in = {strb, src_data};
            assign {carry_valid, pending_tail, tail_end, tail_drop} = 4'd0;
            assign source_high = 1'b0;
            assign tail_take = 7'd0;
        end
    endgenerate
    axidmaz_fifo #(.WIDTH(DW + DWB), .DEPTH_LOG2(BUF_LOG2)) u_wdata (
        .clk(clk), .rst_n(rst_n), .push(push), .din(d_in), .full(w_full),
        .pop(d_pop), .dout(d_q), .dout_valid(d_v));

    // closed bursts: {addr, AWLEN, offset, cache, prot, qos, parity}
    localparam integer AQW = ADDR_BITS + BL + LB + 4 + 3 + 4 + 1;
    wire [AQW-1:0] aq_q;
    wire           aq_v, aq_pop;
    axidmaz_fifo #(.WIDTH(AQW), .DEPTH_LOG2(2)) u_aw (
        .clk(clk), .rst_n(rst_n), .push(close),
        .din({k_addr, k_len, k_off[LB-1:0], e_cache & 4'b1110, e_prot, e_qos, epar}), .full(aw_full),
        .pop(aq_pop), .dout(aq_q), .dout_valid(aq_v));

    // ------------------------------------------------------------------
    // Command end: the result entry, and the burst count for B attribution
    // ------------------------------------------------------------------
    reg          f_v, f_end, f_err, f_fl, f_drop, f_bad, f_bur;
    reg  [31:0]  f_pcnt;
    reg  [6:0]   f_take;
    reg  [MW-1:0] f_meta;

    always @(posedge clk) begin
        if (!rst_n)
            f_v <= 1'b0;
        else
            f_v <= fin;
    end

    always @(posedge clk) begin
        if (ends_pop || fin_fl)
            f_pcnt <= command_bytes;
        if (fin) begin
            f_take <= write_tail ? tail_take : (ends_pop ? take : 7'd0);
            f_end  <= write_tail ? tail_end : (ends_pop && endf);
            f_err  <= in_err || (pop && s_err);
            f_fl   <= fin_fl;
            f_drop <= write_tail ? tail_drop : (ends_pop && src_drop);
            f_bad  <= e_bad;
            f_bur  <= has_bur || close;
            f_meta <= {e_port, e_queue, e_gen, e_tag, e_trunc, e_tid};
        end
    end

    wire [1:0]  f_port;
    wire [3:0]  f_queue, f_gen;
    wire [23:0] f_tag;
    wire        f_trunc;
    wire [7:0]  f_tid;
    assign {f_port, f_queue, f_gen, f_tag, f_trunc, f_tid} = f_meta;
    wire [31:0] f_bytes = (DRE != 0) ? f_pcnt : ((f_pcnt << L) + {25'd0, f_take}) & LMASK;

    // result entries without RESP / ERR_OFFSET, plus "has bursts"
    wire [111:0] f_word = ({111'd0, f_bad}   << AXDZ_MV_RESULT_WINDOW_LSB)
                        | ({111'd0, f_end}   << AXDZ_MV_RESULT_END_LSB)
                        | ({111'd0, f_err}   << AXDZ_MV_RESULT_IN_ERR_LSB)
                        | ({111'd0, f_fl}    << AXDZ_MV_RESULT_FLUSHED_LSB)
                        | ({111'd0, f_drop}  << AXDZ_MV_RESULT_DROP_LSB)
                        | ({108'd0, f_queue} << AXDZ_MV_RESULT_QUEUE_LSB)
                        | ({108'd0, f_gen}   << AXDZ_MV_RESULT_GEN_LSB)
                        | ({88'd0, f_tag}    << AXDZ_MV_RESULT_TAG_LSB)
                        | ({104'd0, f_tid}   << AXDZ_MV_RESULT_TID_LSB)
                        | ({80'd0, f_bytes}  << AXDZ_MV_RESULT_BYTES_LSB);

    wire [112:0] r_q;
    wire         r_v, r_pop, r_full;
    axidmaz_fifo #(.WIDTH(113), .DEPTH_LOG2(CMD_LOG2)) u_ret (
        .clk(clk), .rst_n(rst_n), .push(f_v), .din({f_bur, f_word}), .full(r_full),
        .pop(r_pop), .dout(r_q), .dout_valid(r_v));

    wire [LB-1:0] nb_q;
    wire        nb_v, nb_pop, nb_full;
    wire [31:0] nb_in = close ? nbur1 : nbur;
    // distributed RAM: its head feeds the B-count compare directly
    axidmaz_fifo #(.WIDTH(LB), .DEPTH_LOG2(CMD_LOG2), .LUTRAM(1)) u_nbur (
        .clk(clk), .rst_n(rst_n), .push(fin && (has_bur || close)), .din(nb_in[LB-1:0]),
        .full(nb_full), .pop(nb_pop), .dout(nb_q), .dout_valid(nb_v));

    // ------------------------------------------------------------------
    // AW: a closed burst issues when a burst slot is free; W follows
    // ------------------------------------------------------------------
    wire [ADDR_BITS-1:0] a_addr;
    wire [BL-1:0]        a_len;
    wire [31:0]          a_len32 = {{(32 - BL){1'b0}}, a_len};
    wire [LB-1:0]        a_off;
    wire [3:0]           a_cache, a_qos;
    wire [2:0]           a_prot;
    wire                 a_par;
    assign {a_addr, a_len, a_off, a_cache, a_prot, a_qos, a_par} = aq_q;

    reg  [INFL_W-1:0] infl;
    wire              wl_full, bt_full;
    wire              b_fire = m_axi_bvalid && m_axi_bready;
    wire              aw_free = !m_axi_awvalid || m_axi_awready;
    assign aq_pop = aq_v && aw_free && !wl_full && !bt_full &&
                    {{(32 - INFL_W){1'b0}}, infl} < WR_OUTSTANDING;

    always @(posedge clk) begin
        if (!rst_n) begin
            m_axi_awvalid <= 1'b0;
            infl          <= {INFL_W{1'b0}};
        end else begin
            if (aq_pop)
                m_axi_awvalid <= 1'b1;
            else if (m_axi_awready)
                m_axi_awvalid <= 1'b0;
            infl <= infl + {{(INFL_W - 1){1'b0}}, aq_pop} - {{(INFL_W - 1){1'b0}}, b_fire};
        end
    end

    always @(posedge clk) begin
        if (aq_pop) begin
            m_axi_awaddr  <= a_addr;
            m_axi_awlen   <= a_len32[7:0];
            m_axi_awcache <= a_cache;
            m_axi_awprot  <= a_prot;
            m_axi_awqos   <= a_qos;
        end
    end

    assign m_axi_awsize  = L[2:0];
    assign m_axi_awburst = 2'b01;       // INCR
    assign m_axi_awlock  = 1'b0;

    // W: the beats of each issued burst, from the data buffer
    wire [BL-1:0] wl_q;
    wire       wl_v, wl_pop;
    axidmaz_fifo #(.WIDTH(BL), .DEPTH_LOG2(BT_LOG2)) u_wlen (
        .clk(clk), .rst_n(rst_n), .push(aq_pop), .din(a_len), .full(wl_full),
        .pop(wl_pop), .dout(wl_q), .dout_valid(wl_v));

    reg  [BL-1:0] wcnt;
    wire       w_step = wl_v && d_v && (!m_axi_wvalid || m_axi_wready);
    wire       w_last = wcnt == wl_q;
    assign d_pop  = w_step;
    assign wl_pop = w_step && w_last;

    always @(posedge clk) begin
        if (!rst_n) begin
            m_axi_wvalid <= 1'b0;
            wcnt         <= {BL{1'b0}};
        end else begin
            if (w_step)
                m_axi_wvalid <= 1'b1;
            else if (m_axi_wready)
                m_axi_wvalid <= 1'b0;
            if (w_step)
                wcnt <= w_last ? {BL{1'b0}} : wcnt + 1'b1;
        end
    end

    always @(posedge clk) begin
        if (w_step) begin
            m_axi_wdata <= d_q[DW-1:0];
            m_axi_wstrb <= d_q[DW +: DWB];
            m_axi_wlast <= w_last;
        end
    end

    // ------------------------------------------------------------------
    // B: responses come back in AW order. Each bursty command's B count is
    // known at its end; the parity tag holds back the next command's
    // responses until that count is in (a few clocks, never a port).
    // ------------------------------------------------------------------
    wire [LB:0] bt_q;
    wire        bt_v;
    reg         cur_par;
    reg  [LB-1:0] b_cnt;
    reg         acc_err;
    reg  [1:0]  acc_resp;
    reg  [LB-1:0] acc_off;
    wire        dn_full;
    axidmaz_fifo #(.WIDTH(LB + 1), .DEPTH_LOG2(BT_LOG2)) u_btag (
        .clk(clk), .rst_n(rst_n), .push(aq_pop), .din({a_par, a_off}), .full(bt_full),
        .pop(b_fire), .dout(bt_q), .dout_valid(bt_v));

    assign m_axi_bready = bt_v && bt_q[LB] == cur_par && !dn_full;
    wire   b_close = nb_v && b_cnt == nb_q;
    assign nb_pop  = b_close;

    always @(posedge clk) begin
        if (!rst_n) begin
            cur_par <= 1'b0;
            b_cnt   <= {LB{1'b0}};
            acc_err <= 1'b0;
        end else if (b_close) begin
            cur_par <= !cur_par;
            b_cnt   <= {LB{1'b0}};
            acc_err <= 1'b0;
        end else if (b_fire) begin
            b_cnt <= b_cnt + 1'b1;
            if (m_axi_bresp[1])
                acc_err <= 1'b1;
        end
    end

    always @(posedge clk) begin
        if (b_fire && !acc_err && m_axi_bresp[1]) begin
            acc_resp <= m_axi_bresp;
            acc_off  <= bt_q[LB-1:0];
        end
    end

    wire [LB+1:0] dn_q;
    wire        dn_v, dn_pop;
    axidmaz_fifo #(.WIDTH(LB + 2), .DEPTH_LOG2(CMD_LOG2)) u_done (
        .clk(clk), .rst_n(rst_n), .push(b_close),
        .din(acc_err ? {acc_resp, acc_off} : {AXDZ_MV_RESP_OKAY, {LB{1'b0}}}), .full(dn_full),
        .pop(dn_pop), .dout(dn_q), .dout_valid(dn_v));
    wire [LB+31:0] dn_off_x = {32'd0, dn_q[LB-1:0]};

    // results, in acceptance order: a command with bursts waits for its B's
    wire r_bur = r_q[112];
    assign res_valid = r_v && (!r_bur || dn_v);
    assign res_data  = r_q[111:0]
                     | (r_bur ? (({110'd0, dn_q[LB+1:LB]}    << AXDZ_MV_RESULT_RESP_LSB)
                               | ({80'd0, dn_off_x[31:0]} << AXDZ_MV_RESULT_ERR_OFFSET_LSB)) : 112'd0);
    assign r_pop  = res_fire;
    assign dn_pop = res_fire && r_bur;

    // ------------------------------------------------------------------
    // Simulation checks: illegal commands and beats, buffer overflow
    // ------------------------------------------------------------------
    wire unused_ok = &{1'b0, q_wsh[32], a_len32[31:8], s0_addr[L-1:0], f_port, f_trunc, c_join, c_ovf, e_upper,
                       q_len_x[LB+31:32], dn_off_x[LB+31:32], nb_in, k_off, lastw, source_high, s0_len};

`ifndef SYNTHESIS
    wire [31:0] align = (c_class == AXDZ_MV_CLASS_PAYLOAD) ? DWB : ((DWB < 32) ? DWB : 32);
    reg  [31:0] midb;                   // {PORT[0], QUEUE}: the last command ended inside a beat
    integer     sq;
    reg         strb_bad;
    always @(*) begin
        strb_bad = 1'b0;
        for (sq = 0; sq < DWB; sq = sq + 1)
            if (strb[sq] != (sq < take))
                strb_bad = 1'b1;
    end
    always @(posedge clk)
        if (DRE == 0 && rst_n && pop && !e_bad && strb_bad)
            $error("wr_mover: lane mask and take disagree");
    integer     fq;
    always @(posedge clk) begin
        if (!rst_n) begin
            midb <= 32'd0;
        end else begin
            if (cmd_fire) begin
                if (c_op != AXDZ_MV_OP_MOVE)
                    $error("wr_mover: OP is not MOVE");
                if (c_port != AXDZ_MV_PORT_STREAM && c_port != AXDZ_MV_PORT_CONTROL)
                    $error("wr_mover: PORT is not STREAM or CONTROL");
                if (c_ovf || c_join)
                    $error("wr_mover: OVERFETCH or JOIN on a write");
                if (c_trunc && c_port != AXDZ_MV_PORT_STREAM)
                    $error("wr_mover: TRUNC on CONTROL");
                if (c_len_w == 32'd0)
                    $error("wr_mover: LEN is 0");
                if ((c_len_w & ~LMASK) != 32'd0)
                    $error("wr_mover: LEN at or above 2**LEN_BITS");
                if ({1'b0, c_addr} + {33'd0, c_len_w} > (65'd1 << ADDR_BITS))
                    $error("wr_mover: ADDR + LEN exceeds the address width");
                if (DRE == 0 && c_addr[31:0] % align != 0)
                    $error("wr_mover: ADDR not aligned for an aligned-only build (movers.md section 10)");
            end
            if (pop) begin
                if (s_nb > DWB7)
                    $error("wr_mover: source beat NBYTES above the bus width");
                if (!s_end && s_nb != DWB7)
                    $error("wr_mover: partial source beat without END (beats are dense)");
                if (DRE == 0 && midb[{e_port[0], e_queue}])
                    $error("wr_mover: command would start inside a source beat (needs DRE, movers.md section 10)");
            end
            if (ends_pop)
                midb[{e_port[0], e_queue}] <= over && !e_trunc;
            for (fq = 0; fq < 16; fq = fq + 1)
                if (flush[fq])
                    midb[fq] <= 1'b0;   // resynchronisation drops the rest of the beat
            if (f_v && r_full)
                $error("wr_mover: result entry overflow");
            if (fin && (has_bur || close) && nb_full)
                $error("wr_mover: burst count overflow");
            if (b_close && dn_full)
                $error("wr_mover: completion overflow");
        end
    end
`endif

endmodule
