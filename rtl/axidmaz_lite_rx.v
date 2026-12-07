// axidmaZero - lite RX engine
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// 8- or 32-bit AXI4-Stream to memory, cut-through (docs/abi_lite.md sections
// 8 to 10, 12 and 13). Three parts:
//
//   - Submission: one prepared submission `nd` (ring tier: bytes 0..7 of
//     slot `fseq`, fetched ahead of the packet; direct tier: the snapshot
//     from the channel block), validated before use. It is discarded when
//     the channel leaves RUNNING before a packet takes it (the ring tier
//     fetches it again after ENABLE).
//   - Capture: a packet is admitted with its first byte. Bytes are packed
//     little-endian into words pushed into a FIFO of RX_FIFO_WORDS words;
//     bytes past the capacity are taken and discarded (TRUNCATED), TUSER
//     is ORed over every byte taken (BAD). At TLAST, or when STOP cuts the
//     packet (ABORTED, the tail then drains under RESYNC), a summary is
//     handed to the writer. A pipelined ring can admit one more packet
//     while the writer drains the previous packet. Its summary bounds
//     the writer to the previous packet's words until ownership switches.
//   - Writer: INCR bursts from the FIFO, each offered once all of its
//     words are buffered (or the packet has ended); a burst ends at a
//     MAX_BURST-word aligned address, so none crosses 4 KiB, and the
//     final word's WSTRB covers only the packet's bytes. Then the ring
//     tier writes RESULT and completes on an OKAY response; the direct
//     tier completes at once. With OUTSTANDING > 1 the next burst may
//     start once the previous one's beats are sent, without its B; the
//     packet finishes (RESULT, completion) only after every payload B.
//     In the ring tier its summary then waits in a pending slot, so the
//     next packet is admitted meanwhile; RESULT is offered once the
//     packet's payload B's are all in, and the writer moves on without
//     waiting for its B. The responses complete the entries in order
//     (the oldest RESULT awaiting its B is entry DONE).
//
// No submission: a packet is held off (TREADY low) or, with cfg_drop,
// taken and dropped whole (drop_inc at its first byte). A RUNNING channel
// that holds off or drops a packet for want of a submission starts a
// starvation episode (nores, once) that ends at the next admission or
// when the channel leaves RUNNING.
//
// Faults: payload-write and RESULT-write responses first, then the
// descriptor-fetch response, then validation. After a fault no
// submission is prepared, no packet is admitted, no burst or RESULT
// write starts; outstanding transactions finish and a packet being
// captured drains under RESYNC. RESYNC is outside the channel reset: an
// accepted RESET during a dropped packet's tail turns it into RESYNC.
//
// Reset is synchronous, active low.

`timescale 1ns / 1ps

module axidmaz_lite_rx #(
    parameter integer RING             = 1,
    parameter integer RING_LOG2        = 8,
    parameter integer DESC_STRIDE_LOG2 = 6,
    parameter integer RX_CAP_MAX       = 2048,
    parameter integer MAX_BURST        = 16,
    parameter integer RX_FIFO_WORDS    = 2 * MAX_BURST,
    parameter integer RX_DROP          = 0,
    parameter integer OUTSTANDING      = 1,
    parameter integer ST_BYTES_LOG2    = 0,
    parameter integer PACKET_PREFETCH  = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // channel
    input  wire        run,
    input  wire        flt_st,
    input  wire        ch_rst,
    input  wire        cfg_drop,
    input  wire [31:0] ring_base,
    input  wire [15:0] prod,
    input  wire [15:0] done_seq,
    input  wire        d_sub,
    input  wire [31:0] d_addr,
    input  wire [16:0] d_len,
    input  wire        d_len_rsv,

    output reg         cpl,
    output reg         cpl_force,
    output reg  [15:0] cpl_bytes,
    output reg         cpl_bad,
    output reg         cpl_trunc,
    output reg         cpl_abort,
    output reg         flt,
    output reg  [7:0]  flt_cls,
    output reg  [15:0] flt_seq,
    output reg  [1:0]  flt_resp,
    output wire        quiet,
    output wire        mem_quiet,
    output wire        stream_quiet,
    output reg         resync,
    output reg         nores,
    output reg         drop_inc,

    // memory
    output reg         rq,
    output wire [31:0] rq_addr,
    input  wire        rq_ack,
    input  wire        r_beat,
    input  wire [31:0] r_data,
    input  wire [1:0]  r_resp,
    input  wire        r_last,
    output reg         wq,
    output wire [31:0] wq_addr,
    output wire [7:0]  wq_len,
    input  wire        wq_ack,
    output wire        w_valid,
    output wire [31:0] w_data,
    output wire [3:0]  w_strb,
    output wire        w_last,
    input  wire        w_ready,
    input  wire        b_done,
    input  wire [1:0]  b_resp,

    // stream
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire [(8 << ST_BYTES_LOG2)-1:0] s_axis_tdata,
    input  wire [(1 << ST_BYTES_LOG2)-1:0] s_axis_tkeep,
    input  wire        s_axis_tlast,
    input  wire        s_axis_tuser
);

`include "axidmazero_lite.vh"
`include "axidmaz_check.vh"

    localparam integer BL  = $clog2(MAX_BURST);
    localparam integer FL  = $clog2(RX_FIFO_WORDS);
    localparam integer RL  = (RING != 0) ? RING_LOG2 : 1;
    localparam integer CW  = (FL > BL) ? FL : BL;              // count compare width - 1
    localparam integer CB  = $clog2(RX_CAP_MAX + 1);
    localparam [31:0]  MB32 = MAX_BURST;
    localparam [BL:0]  MB   = MB32[BL:0];
    localparam [31:0]  FD32 = RX_FIFO_WORDS;
    localparam [31:0]  CAP32 = RX_CAP_MAX;

    generate
        `AXDZ_CHECK(bad_burst, MAX_BURST != 4 && MAX_BURST != 8 && MAX_BURST != 16 && MAX_BURST != 32,
                    "MAX_BURST must be 4, 8, 16 or 32")
        `AXDZ_CHECK(bad_fifo, RX_FIFO_WORDS != MAX_BURST && RX_FIFO_WORDS != 2 * MAX_BURST,
                    "RX_FIFO_WORDS must be MAX_BURST or 2 * MAX_BURST")
        `AXDZ_CHECK(bad_cap, RX_CAP_MAX < 4 || RX_CAP_MAX > 65532 || RX_CAP_MAX % 4 != 0,
                    "RX_CAP_MAX must be a multiple of 4, 4..65532")
    endgenerate

    reg  err;
    wire halt = err || flt_st;
    wire halt_new;                        // halt or a fault of this clock: no new work

    // ------------------------------------------------------------------
    // Submission
    // ------------------------------------------------------------------
    localparam [1:0] D_IDLE = 2'd0, D_DESC = 2'd1, D_VAL = 2'd2;

    reg  [1:0]  dst;
    reg  [15:0] fseq;                     // ring: next descriptor
    reg         d_pend;                   // direct: a submission waits
    reg  [31:0] d_a, d_c;                 // BUFFER_ADDR / CONTROL being prepared
    reg         d_bad;
    reg         legacy_nd_v;
    reg  [29:0] legacy_nd_addr;
    reg  [CB-1:2] legacy_nd_cap;
    reg         legacy_nd_force;

    // Keep fetched submissions in order. A speculative error is recorded
    // with its descriptor and faults once earlier packets have retired.
    localparam integer RD_PREF = (PACKET_PREFETCH != 0) ? 8 : 0;
    localparam integer DQP = (RD_PREF == 0) ? 1 : $clog2(RD_PREF);
    localparam [DQP:0] DQN = {1'b1, {DQP{1'b0}}};
    reg [DQP:0] dq_cnt;
    reg [DQP-1:0] dq_put, dq_take;
    reg [15:0] dfetch, daddr_seq;
    reg [1:0] d_rd_resp;
    reg [30+CB-2:0] dq_payload [0:(1<<DQP)-1];
    reg [9:0] dq_error [0:(1<<DQP)-1];
    wire nd_v = (RD_PREF != 0) ? (dq_cnt != 0) : legacy_nd_v;
    wire [29:0] nd_addr;
    wire [CB-1:2] nd_cap;
    wire nd_force;
    assign {nd_addr, nd_cap, nd_force} = (RD_PREF != 0) ? dq_payload[dq_take] :
                                            {legacy_nd_addr, legacy_nd_cap, legacy_nd_force};
    wire [9:0] nd_error = dq_error[dq_take];
    wire       nd_invalid = RD_PREF != 0 && nd_v && nd_error[7:0] != 0;

    wire [15:0] aseq = (RING != 0) ? fseq : done_seq;

    wire [15:0] v_len = d_c[15:0];
    wire        v_rsv = (RING != 0) ? d_c[31:17] != 15'd0 : d_c[17];
    wire [32:0] v_end = {1'b0, d_a} + {17'd0, v_len};
    wire        v_big;
    generate
        if (RX_CAP_MAX < 65532) begin : g_big
            assign v_big = v_len > CAP32[15:0];
        end else begin : g_nobig
            assign v_big = 1'b0;
        end
    endgenerate
    wire        v_mal = v_rsv || v_len == 16'd0;
    wire        v_uns = d_a[1:0] != 2'b00 || v_len[1:0] != 2'b00 || v_big;
    wire        v_bnd = v_end[32] && v_end[31:0] != 32'd0;
    wire [7:0]  v_cls = v_mal ? AXDZ_LITE_ERRCLASS_DESC_MALFORMED :
                        v_uns ? AXDZ_LITE_ERRCLASS_DESC_UNSUPPORTED :
                                AXDZ_LITE_ERRCLASS_BOUNDS;

    // registered verdict: D_VAL waits one clock (v_w) so the compare is off the fault path
    reg         v_bad_q;
    reg  [7:0]  v_cls_q;
    reg         v_w;
    always @(posedge clk) begin
        v_bad_q <= v_mal || v_uns || v_bnd;
        v_cls_q <= v_cls;
    end

    wire [RL-1:0] active_desc_slot = (RD_PREF != 0) ? daddr_seq[RL-1:0] : fseq[RL-1:0];
    wire [RL+DESC_STRIDE_LOG2-1:0] f_off = {active_desc_slot, {DESC_STRIDE_LOG2{1'b0}}};
    assign rq_addr = ring_base | {{(32-RL-DESC_STRIDE_LOG2){1'b0}}, f_off};

    wire no_sub = !nd_v && ((RING != 0) ? (fseq == prod && dst == D_IDLE) : !(d_pend || d_sub));

    // ------------------------------------------------------------------
    // FIFO
    // ------------------------------------------------------------------
    reg  [31:0] fifo [0:RX_FIFO_WORDS-1];
    reg  [FL-1:0] f_wp, f_rp;
    reg  [FL:0] fcnt;
    wire        f_full = fcnt == FD32[FL:0];
    wire        f_push;
    wire [31:0] f_din;
    wire        f_pop;

    always @(posedge clk)
        if (f_push)
            fifo[f_wp] <= f_din;

    // ------------------------------------------------------------------
    // Capture
    // ------------------------------------------------------------------
    reg         c_act;                    // a packet is admitted and open
    reg         drop_act;                 // dropping a packet whole
    reg  [CB-1:0] c_cnt;                  // bytes kept
    reg  [CB-1:2] c_cap;                  // capacity in words, after validation
    reg         c_bad, c_trunc, c_force;
    reg         ep;                       // starvation episode

    // summary handed to the writer
    reg         s_v;
    reg  [CB-1:0] s_bytes;
    reg         s_bad, s_trunc, s_abort, s_force;
    reg  [FL:0] s_words;                  // previous packet's unread FIFO words

    // One admission can wait for the writer. If it ends first, the
    // capture registers hold its summary until the writer switches.
    reg         next_v, next_end, next_abort;
    reg  [29:0] next_addr;
    reg  [15:0] next_seq;

    // writer context
    localparam [1:0] W_IDLE = 2'd0, W_PAY = 2'd1, W_RES = 2'd2;
    reg  [1:0]  wst;
    reg  [29:0] w_addr;
    reg  [15:0] w_seq;
    reg  [BL:0] w_nb;                     // beats of the current burst
    reg  [BL:0] w_left;                   // W beats still to send
    reg         w_sent;
    reg  [2:0]  w_bo;                     // PIPE: payload bursts without their B
    localparam integer PIPE = (OUTSTANDING > 1) ? 1 : 0;
    wire        w_dry = (PIPE != 0) ? w_bo == 3'd0 : 1'b1;
    // PIPE, ring tier: the pending packet (summary in r_*), the payload
    // B's it still awaits, and this engine's writes in AW order (1 =
    // RESULT) with the force bits of the RESULTs awaiting their B
    localparam integer RQ = (RING != 0) ? PIPE : 0;
    localparam integer QL = (OUTSTANDING == 4) ? 2 : 1;
    localparam [31:0]  O32 = OUTSTANDING;
    localparam [2:0]   QN = O32[2:0];
    reg         pd_v;
    reg  [2:0]  pd_left;
    reg  [OUTSTANDING-1:0] kq, fq;
    reg  [QL-1:0] k_wp, k_rp, q_wp, q_rp;
    reg  [2:0]  q_cnt;
    reg         rp_fail;
    wire        b_res  = (RQ != 0) ? kq[k_rp] : (wst == W_RES);   // this B is a RESULT's
    wire        q_dry  = (RQ != 0) ? q_cnt == 3'd0 : 1'b1;

    wire discard  = resync || drop_act;
    wire w_free   = (!s_v && fcnt == {(FL+1){1'b0}} && wst != W_PAY) ||
                    (RQ != 0 && s_v && !next_v && !f_full);
    wire admit_ok = !c_act && !discard && run && !halt_new && nd_v && !nd_invalid && w_free;
    wire drop_ok  = RX_DROP != 0 && !c_act && !discard && !admit_ok && !err && cfg_drop && (!run || no_sub);
    wire want     = run && !halt && !c_act && !discard && s_axis_tvalid && no_sub;
    wire cap_rdy  = c_act && run && !halt && !f_full;

    assign s_axis_tready = discard || cap_rdy || admit_ok || drop_ok;

    wire take   = s_axis_tvalid && s_axis_tready;
    wire admit  = take && admit_ok;
    wire k_on   = take && (admit_ok || cap_rdy);
    wire k_bad  = !admit && c_bad;
    wire k_tr   = !admit && c_trunc;
    wire k_end  = k_on && s_axis_tlast;
    wire cut    = c_act && !run && !halt;    // STOP takes no stream beat
    wire keep;
    wire [CB-1:0] k_nxt;

    generate
        if (ST_BYTES_LOG2 == 0) begin : g_byte_stream
            reg [31:0] acc;
            // Select the first byte after the count increment, off the
            // carry chain driven by the incoming TREADY handshake.
            wire keep_c = c_cnt != {c_cap, 2'b00};
            wire [CB-1:0] cnt_c = c_cnt + {{(CB-1){1'b0}}, keep_c};
            assign keep = admit || keep_c;
            assign k_nxt = admit ? {{(CB-1){1'b0}}, 1'b1} : cnt_c;
            wire [1:0] lane = admit ? 2'd0 : c_cnt[1:0];
            wire [31:0] nxt;
            assign nxt[7:0]   = (lane == 2'd0) ? s_axis_tdata : acc[7:0];
            assign nxt[15:8]  = (lane == 2'd1) ? s_axis_tdata : acc[15:8];
            assign nxt[23:16] = (lane == 2'd2) ? s_axis_tdata : acc[23:16];
            assign nxt[31:24] = (lane == 2'd3) ? s_axis_tdata : acc[31:24];

            assign f_push = (k_on && keep && (lane == 2'd3 || s_axis_tlast)) ||
                            (cut && c_cnt[1:0] != 2'b00);
            assign f_din = run ? nxt : acc;
            always @(posedge clk) begin
                if (!rst_n || ch_rst)
                    acc <= 32'd0;
                else if (k_on)
                    acc <= nxt;
            end
            // Byte-wide integrations predate the TKEEP port, and
            // every accepted beat carries one byte in this mode.
            wire unused_legacy_keep = s_axis_tkeep;
        end else begin : g_word_stream
            wire [2:0] beat_bytes = {2'd0, s_axis_tkeep[0]} + {2'd0, s_axis_tkeep[1]} +
                                    {2'd0, s_axis_tkeep[2]} + {2'd0, s_axis_tkeep[3]};
            // Capacity is word-aligned. The partial final beat can be
            // kept whole, and no partially accumulated word waits at STOP.
            wire [CB-3:0] words = c_cnt[CB-1:2];
            wire [CB-3:0] next_words = words + 1'b1;
            wire room = words != c_cap;
            wire [CB-1:0] cnt_c = !room ? c_cnt :
                                   beat_bytes[2] ? {next_words, 2'b00} : {words, beat_bytes[1:0]};
            assign keep = admit || room;
            assign k_nxt = admit ? {{(CB-3){1'b0}}, beat_bytes} : cnt_c;
            assign f_push = k_on && keep;
            assign f_din = s_axis_tdata;
`ifndef SYNTHESIS
            always @(posedge clk) begin
                if (rst_n && take) begin
                    if (!s_axis_tlast && s_axis_tkeep !== 4'hf)
                        $error("lite_rx: nonfinal word has partial TKEEP");
                    if (s_axis_tlast && s_axis_tkeep !== 4'h1 && s_axis_tkeep !== 4'h3 &&
                        s_axis_tkeep !== 4'h7 && s_axis_tkeep !== 4'hf)
                        $error("lite_rx: final TKEEP must have 1 to 4 consecutive low bytes");
                end
            end
`endif
        end
    endgenerate
    // Keep the late packet boundary checks off the occupancy arithmetic.
    wire [FL:0] fcnt_next = (f_push == f_pop) ? fcnt :
                           f_push ? fcnt + 1'b1 : fcnt - 1'b1;

    // ------------------------------------------------------------------
    // Writer
    // ------------------------------------------------------------------
    wire [BL:0] to_bnd = MB - {1'b0, w_addr[BL-1:0]};
    wire [FL:0] w_words = (RQ != 0 && s_v) ? s_words : fcnt;
    wire [CW:0] fcnt_x = {{(CW-FL){1'b0}}, w_words};
    wire [CW:0] bnd_x  = {{(CW-BL){1'b0}}, to_bnd};
    wire        f_burst = fcnt_x >= bnd_x;
    wire [BL:0] nb     = f_burst ? to_bnd : fcnt_x[BL:0];
    // RQ: the pending packet's RESULT is offered first
    wire        w_pres = RQ != 0 && !halt_new && wst == W_IDLE && pd_v && pd_left == 3'd0 && q_cnt != QN;
    wire        w_go   = !halt_new && wst == W_IDLE && (f_burst || (s_v && w_words != {(FL+1){1'b0}})) && !w_pres;
    wire        w_fin  = !halt_new && wst == W_IDLE && s_v && w_words == {(FL+1){1'b0}} &&
                         ((RQ != 0) ? !pd_v : w_dry);
    wire        defer_capture = RQ != 0 && (next_v || (admit && s_v)) && !w_fin;
    wire        done_capture = k_end || cut;
    wire        publish_capture = (done_capture && !defer_capture) || (RQ != 0 && w_fin && next_end);

    reg  [15:0] r_seq;
    reg  [31:0] r_word;
    reg         r_force;

    wire [7:0]  s_cls = s_abort ? AXDZ_LITE_ERRCLASS_ABORTED :
                        s_trunc ? AXDZ_LITE_ERRCLASS_TRUNCATED :
                        s_bad   ? AXDZ_LITE_ERRCLASS_BAD_FRAME : AXDZ_LITE_ERRCLASS_NONE;

    wire [RL+DESC_STRIDE_LOG2-1:0] r_off = {r_seq[RL-1:0], {DESC_STRIDE_LOG2{1'b0}}};
    wire        in_res  = wst == W_RES;
    wire [3:0]  l_strb  = (s_bytes[1:0] == 2'd1) ? 4'h1 : (s_bytes[1:0] == 2'd2) ? 4'h3 :
                          (s_bytes[1:0] == 2'd3) ? 4'h7 : 4'hF;
    assign wq_addr = in_res ? (ring_base | {{(32-RL-DESC_STRIDE_LOG2){1'b0}}, r_off} | 32'd12)
                            : {w_addr, 2'b00};
    assign wq_len  = in_res ? 8'd0 : {{(7-BL){1'b0}}, w_nb} - 8'd1;
    assign w_valid = in_res ? !w_sent : (wst == W_PAY && w_left != {(BL+1){1'b0}});
    assign w_data  = in_res ? r_word : fifo[f_rp];
    assign w_strb  = (!in_res && s_v && w_words == {{FL{1'b0}}, 1'b1}) ? l_strb : 4'hF;
    assign w_last  = in_res || w_left == {{BL{1'b0}}, 1'b1};
    assign f_pop   = wst == W_PAY && w_valid && w_ready;
    // Pipelined writes can leave W_PAY as soon as the address and the
    // last data beat have both transferred. The B response retires
    // separately, so the next request need not wait for an empty cycle.
    wire w_pay_done = (!wq || wq_ack) && (w_left == {(BL+1){1'b0}} || (f_pop && w_last));

    // faults
    wire wr_err = b_done && b_resp[1];
    wire head_err = nd_invalid && run && !halt && done_seq == fseq;
    // STOP discards queued submissions, but a descriptor read already
    // offered on AXI can still fail. Retain that error through the drain.
    wire prefetch_rd_fault_pending = RD_PREF != 0 && d_bad && !halt;
    wire stop_rd_err = prefetch_rd_fault_pending && !run && dst == D_IDLE && done_seq == fseq;
    wire rd_err = (RD_PREF != 0) ? ((head_err && nd_error[9]) || stop_rd_err)
                  : (dst == D_DESC && r_beat && r_resp[1] && !d_bad);
    wire va_err = (RD_PREF != 0) ? (head_err && !nd_error[9])
                  : (dst == D_VAL && v_w && !halt && run && v_bad_q);
    assign halt_new = halt || wr_err || rd_err || va_err;
    wire dq_push = RD_PREF != 0 && dst == D_VAL && v_w && run && !halt_new;

    // ------------------------------------------------------------------
    // Sequential
    // ------------------------------------------------------------------
    // A RESET keeps a tail being discarded (or a drop, also one starting
    // on that clock) as RESYNC, unless its TLAST is taken on that clock.
    always @(posedge clk) begin
        if (!rst_n)
            resync <= 1'b0;
        else if (ch_rst)
            resync <= ((resync || c_act || drop_act) && !(take && s_axis_tlast)) ||
                      (drop_ok && take && !s_axis_tlast);
        else if (discard && take && s_axis_tlast)
            resync <= 1'b0;
        else if ((c_act && halt) || cut)
            resync <= 1'b1;
    end

    always @(posedge clk) begin
        if (!rst_n || ch_rst) begin
            err       <= 1'b0;
            dst       <= D_IDLE;
            fseq      <= 16'd0;
            d_pend    <= 1'b0;
            d_a       <= 32'd0;
            d_c       <= 32'd0;
            d_bad     <= 1'b0;
            d_rd_resp <= 2'd0;
            dfetch    <= 16'd0;
            daddr_seq <= 16'd0;
            dq_put    <= {DQP{1'b0}};
            dq_take   <= {DQP{1'b0}};
            dq_cnt    <= {(DQP+1){1'b0}};
            v_w       <= 1'b0;
            rq        <= 1'b0;
            legacy_nd_v      <= 1'b0;
            legacy_nd_addr   <= 30'd0;
            legacy_nd_cap    <= {(CB-2){1'b0}};
            legacy_nd_force  <= 1'b0;
            f_wp      <= {FL{1'b0}};
            f_rp      <= {FL{1'b0}};
            fcnt      <= {(FL+1){1'b0}};
            c_act     <= 1'b0;
            drop_act  <= 1'b0;
            c_cnt     <= {CB{1'b0}};
            c_cap     <= {(CB-2){1'b0}};
            c_bad     <= 1'b0;
            c_trunc   <= 1'b0;
            c_force   <= 1'b0;
            ep        <= 1'b0;
            s_v       <= 1'b0;
            s_bytes   <= {CB{1'b0}};
            s_bad     <= 1'b0;
            s_trunc   <= 1'b0;
            s_abort   <= 1'b0;
            s_force   <= 1'b0;
            s_words   <= {(FL+1){1'b0}};
            next_v    <= 1'b0;
            next_end  <= 1'b0;
            next_abort <= 1'b0;
            next_addr <= 30'd0;
            next_seq  <= 16'd0;
            wst       <= W_IDLE;
            w_bo      <= 3'd0;
            pd_v      <= 1'b0;
            pd_left   <= 3'd0;
            kq        <= {OUTSTANDING{1'b0}};
            fq        <= {OUTSTANDING{1'b0}};
            k_wp      <= {QL{1'b0}};
            k_rp      <= {QL{1'b0}};
            q_wp      <= {QL{1'b0}};
            q_rp      <= {QL{1'b0}};
            q_cnt     <= 3'd0;
            rp_fail   <= 1'b0;
            w_addr    <= 30'd0;
            w_seq     <= 16'd0;
            w_nb      <= {(BL+1){1'b0}};
            w_left    <= {(BL+1){1'b0}};
            w_sent    <= 1'b0;
            wq        <= 1'b0;
            r_seq     <= 16'd0;
            r_word    <= 32'd0;
            r_force   <= 1'b0;
            cpl       <= 1'b0;
            cpl_force <= 1'b0;
            cpl_bytes <= 16'd0;
            cpl_bad   <= 1'b0;
            cpl_trunc <= 1'b0;
            cpl_abort <= 1'b0;
            flt       <= 1'b0;
            flt_cls   <= 8'd0;
            flt_seq   <= 16'd0;
            flt_resp  <= 2'd0;
            nores     <= 1'b0;
            drop_inc  <= 1'b0;
        end else begin
            cpl      <= 1'b0;
            flt      <= 1'b0;
            nores    <= 1'b0;
            drop_inc <= 1'b0;

            if (RING == 0 && d_sub)
                d_pend <= 1'b1;

            // submission
            if (RD_PREF != 0) begin
                if (!run) begin
                    dfetch  <= fseq;
                    dq_cnt  <= {(DQP+1){1'b0}};
                    dq_put  <= {DQP{1'b0}};
                    dq_take <= {DQP{1'b0}};
                end else begin
                    if (dq_push != admit)
                        dq_cnt <= dq_push ? dq_cnt + 1'b1 : dq_cnt - 1'b1;
                    if (admit)
                        dq_take <= dq_take + 1'b1;
                    if (dq_push) begin
                        dfetch <= dfetch + 16'd1;
                        dq_put <= dq_put + 1'b1;
                        dq_payload[dq_put] <= {d_a[31:2], v_len[CB-1:2], d_c[16]};
                        dq_error[dq_put] <= d_bad ? {d_rd_resp, AXDZ_LITE_ERRCLASS_AXI_RD_DESC}
                                          : (v_bad_q ? {2'b0, v_cls_q} : 10'd0);
                    end
                end
                case (dst)
                D_IDLE: if (run && !halt_new && !d_bad && dq_cnt != DQN && dfetch != prod) begin
                    daddr_seq <= dfetch;
                    rq <= 1'b1;
                    d_bad <= 1'b0;
                    dst <= D_DESC;
                end
                D_DESC: begin
                    if (rq_ack)
                        rq <= 1'b0;
                    if (r_beat) begin
                        if (r_resp[1] && !d_bad) begin
                            d_bad <= 1'b1;
                            d_rd_resp <= r_resp;
                        end
                        if (r_last) begin
                            d_c <= r_data;
                            dst <= (!run || halt_new) ? D_IDLE : D_VAL;
                        end else
                            d_a <= r_data;
                    end
                end
                D_VAL: begin
                    if (v_w || !run || halt_new) begin
                        v_w <= 1'b0;
                        dst <= D_IDLE;
                    end else
                        v_w <= 1'b1;
                end
                default: dst <= D_IDLE;
                endcase
            end else begin
            case (dst)
            D_IDLE: begin
                if (run && !halt_new && !nd_v) begin
                    if (RING != 0) begin
                        if (fseq != prod) begin
                            rq    <= 1'b1;
                            d_bad <= 1'b0;
                            dst   <= D_DESC;
                        end
                    end else if (d_pend) begin
                        d_a <= d_addr;
                        d_c <= {14'd0, d_len_rsv, d_len};
                        dst <= D_VAL;
                    end
                end
            end
            D_DESC: begin
                if (rq_ack)
                    rq <= 1'b0;
                if (r_beat) begin
                    if (r_resp[1])
                        d_bad <= 1'b1;
                    if (r_last) begin
                        d_c <= r_data;
                        dst <= (d_bad || r_resp[1]) ? D_IDLE : D_VAL;
                    end else begin
                        d_a <= r_data;
                    end
                end
            end
            D_VAL: begin
                v_w <= !v_w;
                if (v_w)
                    dst <= D_IDLE;
                if (v_w && !halt && run && !va_err) begin
                    legacy_nd_v     <= 1'b1;
                    legacy_nd_addr  <= d_a[31:2];
                    legacy_nd_cap   <= v_len[CB-1:2];
                    legacy_nd_force <= d_c[16];
                end
            end
            default: dst <= D_IDLE;
            endcase
            end
            if (!run)
                legacy_nd_v <= 1'b0;                            // discarded; prepared again after ENABLE

            // capture
            if (k_on) begin
                c_cnt <= k_nxt;
                c_bad <= k_bad || s_axis_tuser;
                c_trunc <= k_tr || !keep;
            end
            if (admit) begin
                c_act   <= 1'b1;
                c_cap   <= nd_cap;
                c_force <= nd_force;
                if (defer_capture) begin
                    next_v    <= 1'b1;
                    next_addr <= nd_addr;
                    next_seq  <= aseq;
                end else begin
                    w_addr <= nd_addr;
                    w_seq  <= aseq;
                end
                legacy_nd_v    <= 1'b0;
                ep      <= 1'b0;
                if (RING != 0)
                    fseq <= fseq + 16'd1;
                else
                    d_pend <= 1'b0;
            end
            if (RQ != 0 && w_fin && next_v) begin
                w_addr   <= next_addr;
                w_seq    <= next_seq;
                next_v   <= 1'b0;
                next_end <= 1'b0;
            end
            if (done_capture) begin
                c_act   <= 1'b0;
                if (defer_capture) begin
                    next_end   <= 1'b1;
                    next_abort <= !k_end;
                end
            end else if (c_act && halt) begin
                c_act <= 1'b0;                           // abandoned; the tail drains under RESYNC
            end

            if (drop_ok && take) begin
                drop_inc <= 1'b1;
                drop_act <= !s_axis_tlast;
            end else if (drop_act && take && s_axis_tlast) begin
                drop_act <= 1'b0;
            end

            if (!run)
                ep <= 1'b0;
            else if (want && !ep) begin
                ep    <= 1'b1;
                nores <= 1'b1;
            end

            // FIFO pointers
            if (f_push)
                f_wp <= f_wp + 1'b1;
            if (f_pop)
                f_rp <= f_rp + 1'b1;
            fcnt <= fcnt_next;

            // writer
            case (wst)
            W_IDLE: begin
                if (w_pres) begin
                    pd_v        <= 1'b0;
                    wq          <= 1'b1;
                    w_sent      <= 1'b0;
                    wst         <= W_RES;
                    fq[q_wp]    <= r_force;
                    q_wp        <= q_wp + 1'b1;
                end else if (w_go) begin
                    wq     <= 1'b1;
                    w_nb   <= nb;
                    w_left <= nb;
                    wst    <= W_PAY;
                end else if (w_fin) begin
                    s_v <= 1'b0;
                    if (RING != 0) begin
                        r_seq   <= w_seq;
                        r_word  <= {5'd0, s_abort, s_trunc, s_bad, s_cls, {(16-CB){1'b0}}, s_bytes};
                        r_force <= s_force;
                        if (RQ != 0) begin
                            pd_v    <= 1'b1;             // RESULT after its payload B's
                            pd_left <= w_bo - {2'd0, b_done && !b_res};
                        end else begin
                            wq      <= 1'b1;
                            w_sent  <= 1'b0;
                            wst     <= W_RES;
                        end
                    end else begin
                        cpl       <= 1'b1;
                        cpl_force <= s_force;
                        cpl_bytes <= {{(16-CB){1'b0}}, s_bytes};
                        cpl_bad   <= s_bad;
                        cpl_trunc <= s_trunc;
                        cpl_abort <= s_abort;
                    end
                end
            end
            W_PAY: begin
                if (wq_ack) begin
                    wq     <= 1'b0;
                    w_addr <= w_addr + {{(29-BL){1'b0}}, w_nb};
                end
                if (f_pop)
                    w_left <= w_left - 1'b1;
                if (PIPE != 0 ? w_pay_done : b_done)
                    wst <= W_IDLE;
            end
            W_RES: begin
                if (wq_ack)
                    wq <= 1'b0;
                if (w_valid && w_ready)
                    w_sent <= 1'b1;
                if (RQ != 0) begin
                    if (!wq && w_sent)
                        wst <= W_IDLE;                   // the B is taken below
                end else if (b_done) begin
                    wst <= W_IDLE;
                    if (!b_resp[1]) begin
                        cpl       <= 1'b1;
                        cpl_force <= r_force;
                        cpl_bytes <= r_word[15:0];
                        cpl_bad   <= r_word[24];
                        cpl_trunc <= r_word[25];
                        cpl_abort <= r_word[26];
                    end
                end
            end
            default: wst <= W_IDLE;
            endcase
            if (RQ != 0 && s_v && f_pop)
                s_words <= s_words - 1'b1;
            if (publish_capture) begin
                s_v     <= 1'b1;
                s_words <= fcnt_next;
                s_bytes <= k_end ? k_nxt : c_cnt;
                s_bad   <= k_end ? (k_bad || s_axis_tuser) : c_bad;
                s_trunc <= k_end ? (k_tr || !keep) : c_trunc;
                s_abort <= (RQ != 0 && next_end) ? next_abort : !k_end;
                s_force <= admit ? nd_force : c_force;
            end
            if (PIPE != 0)
                w_bo <= w_bo + {2'd0, wq_ack && !in_res} - {2'd0, b_done && !b_res};
            if (RQ != 0) begin
                if (wq_ack) begin
                    kq[k_wp] <= in_res;
                    k_wp     <= k_wp + 1'b1;
                end
                if (b_done) begin
                    k_rp <= k_rp + 1'b1;
                    if (!b_res && pd_v && pd_left != 3'd0 && !w_fin)
                        pd_left <= pd_left - 3'd1;
                    if (b_res) begin
                        q_rp <= q_rp + 1'b1;
                        if (b_resp[1])
                            rp_fail <= 1'b1;
                        else if (!rp_fail) begin
                            cpl       <= 1'b1;
                            cpl_force <= fq[q_rp];
                        end
                    end
                end
                q_cnt <= q_cnt + {2'd0, w_pres} - {2'd0, b_done && b_res};
            end

            // faults: write response, then descriptor read, then validation
            if (wr_err || rd_err || va_err) begin
                err <= 1'b1;
                flt <= !halt;
                if (wr_err) begin
                    flt_cls  <= b_res ? AXDZ_LITE_ERRCLASS_AXI_WR_RESULT : AXDZ_LITE_ERRCLASS_AXI_WR_PAYLOAD;
                    flt_seq  <= (RQ == 0) ? (in_res ? r_seq : w_seq) :
                                b_res ? done_seq + {15'd0, cpl} :         // cpl: DONE advances next clock
                                (pd_v && pd_left != 3'd0) ? r_seq : w_seq;
                    flt_resp <= b_resp;
                end else if (rd_err) begin
                    flt_cls  <= AXDZ_LITE_ERRCLASS_AXI_RD_DESC;
                    flt_seq  <= stop_rd_err ? daddr_seq : aseq;
                    flt_resp <= stop_rd_err ? d_rd_resp : ((RD_PREF != 0) ? nd_error[9:8] : r_resp);
                end else begin
                    flt_cls  <= (RD_PREF != 0) ? nd_error[7:0] : v_cls_q;
                    flt_seq  <= aseq;
                    flt_resp <= 2'd0;
                end
            end
        end
    end

    wire fetching = dst != D_IDLE;
    wire work     = c_act || s_v || pd_v || fcnt != {(FL+1){1'b0}};
    assign mem_quiet    = !fetching && !prefetch_rd_fault_pending && wst == W_IDLE && w_dry && q_dry && (halt || !work);
    assign stream_quiet = !c_act && !discard;
    assign quiet        = !fetching && !prefetch_rd_fault_pending && wst == W_IDLE && w_dry && q_dry && !work;

    wire unused_ok = &{1'b0, r_word[31:27], r_word[23:16]};

endmodule
