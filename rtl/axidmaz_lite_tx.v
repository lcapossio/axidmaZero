// axidmaZero - lite TX engine
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Memory to an 8- or 32-bit AXI4-Stream, store-and-forward (docs/abi_lite.md
// sections 8 to 11 and 13). Two independent sides:
//
//   - Reader: takes the next submission (ring tier: fetches bytes 0..7 of
//     slot `fseq`; direct tier: the snapshot from the channel block),
//     validates it, then reads the payload in INCR bursts into a free
//     packet buffer slot. Bursts end at MAX_BURST-word aligned addresses,
//     so none crosses 4 KiB. The submission is admitted when its first
//     payload burst is requested; a descriptor fetched while the channel
//     has left RUNNING is discarded and fetched again after ENABLE. With
//     OUTSTANDING > 1 the next burst is requested once the previous
//     request is accepted (the memory master bounds the bursts in
//     flight); the slot is full, or abandoned, once none is in flight.
//     In the ring tier (FA) the next descriptor is requested as soon as
//     one is admitted, ahead of that one's payload, so its beats return
//     first; it waits in the descriptor registers until a slot is free.
//     A packet's payload may then be requested while the previous one's
//     beats still arrive; a queue of the requests in flight tells the R
//     beats apart, and a slot is full at its packet's last beat.
//   - Streamer: sends full slots in order, one byte per clock, TLAST on
//     byte LEN. With TX_USER the entry's TLAST_TUSER flag (CONTROL / LEN bit
//     17) drives TUSER on the TLAST beat; TUSER is low on every other
//     beat, and always low without TX_USER (bit 17 is then reserved). After the last handshake the ring tier writes RESULT
//     (= BYTES) and completes on an OKAY response; the direct tier
//     completes at once. With OUTSTANDING > 1 (ring tier) the streamer
//     moves on once the RESULT write is offered; up to OUTSTANDING of
//     them await their responses, which complete them in order (the
//     oldest is entry DONE).
//
// Faults: the reader reports descriptor-fetch, payload-read and
// validation errors, the streamer RESULT-write errors; the write response
// wins on a shared clock. After a fault (this engine's or the channel's
// FAULT state) no submission is taken, no burst or RESULT write starts,
// outstanding bursts finish, a packet already on the stream finishes
// and the slots are abandoned. A channel RESET (accepted only when this
// engine is quiet) returns everything to reset.
//
// Reset is synchronous, active low.

`timescale 1ns / 1ps

module axidmaz_lite_tx #(
    parameter integer RING             = 1,
    parameter integer RING_LOG2        = 8,
    parameter integer DESC_STRIDE_LOG2 = 6,
    parameter integer TX_SLOTS         = 2,
    parameter integer MAX_LEN          = 1518,
    parameter integer MAX_BURST        = 16,
    parameter integer OUTSTANDING      = 1,
    parameter integer ST_BYTES_LOG2    = 0,
    parameter integer PACKET_PREFETCH  = 0,
    parameter integer TX_USER          = 0
) (
    input  wire        clk,
    input  wire        rst_n,

    // channel
    input  wire        run,
    input  wire        flt_st,
    input  wire        ch_rst,
    input  wire [31:0] ring_base,
    input  wire [15:0] prod,
    input  wire [15:0] done_seq,
    input  wire        d_sub,
    input  wire [31:0] d_addr,
    input  wire [16:0] d_len,
    input  wire        d_len_rsv,
    input  wire        d_tlast_tuser,

    output reg         cpl,
    output reg         cpl_force,
    output reg  [15:0] cpl_bytes,
    output reg         flt,
    output reg  [7:0]  flt_cls,
    output reg  [15:0] flt_seq,
    output reg  [1:0]  flt_resp,
    output wire        quiet,
    output wire        mem_quiet,
    output wire        stream_quiet,

    // memory
    output reg         rq,
    output wire [31:0] rq_addr,
    output wire [7:0]  rq_len,
    input  wire        rq_ack,
    input  wire        r_beat,
    input  wire [31:0] r_data,
    input  wire [1:0]  r_resp,
    input  wire        r_last,
    output reg         wq,
    output wire [31:0] wq_addr,
    input  wire        wq_ack,
    output wire        w_valid,
    output wire [31:0] w_data,
    input  wire        w_ready,
    input  wire        b_done,
    input  wire [1:0]  b_resp,

    // stream
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire [(8 << ST_BYTES_LOG2)-1:0] m_axis_tdata,
    output wire [(1 << ST_BYTES_LOG2)-1:0] m_axis_tkeep,
    output wire        m_axis_tlast,
    output wire        m_axis_tuser
);

`include "axidmazero_lite.vh"
`include "axidmaz_check.vh"

    localparam integer BL    = $clog2(MAX_BURST);
    localparam integer MAXW  = (MAX_LEN + 3) / 4;                 // words per packet
    localparam integer IW    = (MAXW <= 1) ? 1 : $clog2(MAXW);    // word index bits
    localparam integer SW    = (TX_SLOTS > 1) ? 1 : 0;
    localparam integer AW    = IW + SW;
    localparam integer RL    = (RING != 0) ? RING_LOG2 : 1;
    localparam integer LW    = (IW > BL) ? IW : BL;               // p_left bits - 1
    localparam integer LB    = $clog2(MAX_LEN + 1);
    localparam integer TU    = (TX_USER != 0) ? 1 : 0;
    localparam integer CW    = LB + 1 + TU;                       // {[TLAST_TUSER,] FORCE_IRQ, LEN}
    localparam [31:0]  MB32  = MAX_BURST;
    localparam [BL:0]  MB    = MB32[BL:0];
    localparam integer PIPE  = (OUTSTANDING > 1) ? 1 : 0;
    localparam integer FA    = (RING != 0) ? PIPE : 0;     // descriptor fetched ahead of the payload
    // Share the existing two-slot packet RAM among several short packets.
    localparam integer PACKED = PACKET_PREFETCH;
    localparam integer NSLOT  = (PACKED != 0) ? 16 : 2;
    localparam integer SIDW   = $clog2(NSLOT);
    localparam integer SPW    = SIDW + PACKED;
    localparam integer QL    = (OUTSTANDING == 4) ? 2 : 1;
    localparam [31:0]  O32   = OUTSTANDING;
    localparam [2:0]   QN    = O32[2:0];

    generate
        `AXDZ_CHECK(bad_slots, TX_SLOTS < 1 || TX_SLOTS > 2, "TX_SLOTS must be 1 or 2")
        `AXDZ_CHECK(bad_burst, MAX_BURST != 4 && MAX_BURST != 8 && MAX_BURST != 16 && MAX_BURST != 32,
                    "MAX_BURST must be 4, 8, 16 or 32")
        `AXDZ_CHECK(bad_len, MAX_LEN < 1 || MAX_LEN > 65535, "MAX_LEN must be 1..65535")
        `AXDZ_CHECK(bad_user, TX_USER != 0 && TX_USER != 1, "TX_USER must be 0 or 1")
    endgenerate

    // ------------------------------------------------------------------
    // Reader
    // ------------------------------------------------------------------
    localparam [1:0] R_IDLE = 2'd0, R_DESC = 2'd1, R_VAL = 2'd2, R_PAY = 2'd3;

    reg  [1:0]  rst_q;                    // reader state
    reg         err;                      // this engine faulted
    reg  [15:0] fseq;                     // ring: next descriptor to fetch
    reg         d_pend;                   // direct: a submission waits
    reg  [31:0] a_addr;                   // descriptor BUFFER_ADDR / CONTROL
    reg  [31:0] a_ctl;
    reg         a_bad;                    // a descriptor beat failed
    reg         rq_desc;                  // the request is a descriptor fetch
    reg  [29:0] p_addr;                   // payload word address
    reg  [LW:0] p_left;                   // payload words not yet requested
    reg  [IW-1:0] p_idx;                  // next buffer word
    reg         p_bad;
    reg  [15:0] p_seq;
    reg  [CW-1:0] p_ctl;                  // {[TLAST_TUSER,] FORCE_IRQ, validated LEN}
    reg  [BL:0] p_bb;                     // beats of the requested burst
    reg  [SPW-1:0] ws;                       // slot being filled
    reg  [2:0]  p_out;                    // PIPE, direct: payload bursts requested, last beat not yet
    reg         p_nreq;                   // PIPE, direct: no payload burst requested yet
    // FA: the next descriptor is fetched before the current payload, and a
    // packet's payload may be requested while the previous one's beats
    // arrive. Requests are queued in order (kq_d descriptor, kq_l last
    // burst of a packet) to tell the R beats apart; ws is the slot being
    // requested, wb the slot the beats fill, fp the slots admitted and
    // not yet filled.
    reg         a_v;                      // FA: a fetched descriptor waits in a_addr/a_ctl
    reg         d_out;                    // FA: a descriptor fetch is in flight
    reg         d_drop;                   // FA: ... and its descriptor is dropped (STOP)
    reg  [NSLOT-1:0] fp;
    reg  [SPW-1:0] wb;
    reg  [OUTSTANDING-1:0] kq_d, kq_l;
    reg  [QL-1:0] kq_wp, kq_rp;
    reg  [2:0]  kq_cnt;

    reg  [NSLOT-1:0] sf;                       // slot full
    reg  [CW-1:0] s_ctl [0:NSLOT-1];
    reg  [15:0] s_seq  [0:NSLOT-1];

    wire halt = err || flt_st;
    wire [15:0] aseq = (RING != 0) ? fseq : done_seq;

    // validation (docs/abi_lite.md section 11)
    wire [15:0] v_len   = a_ctl[15:0];
    // ring: CONTROL as fetched. Direct: {d_len_rsv, d_len} at 17:0, or with
    // TX_USER {d_len_rsv, d_tlast_tuser, d_len} at 18:0. TLAST_TUSER (bit 17) is a
    // flag with TX_USER and a reserved bit without (the build is then the
    // same as before TX_USER existed).
    wire [CW-1:0] v_ctl;
    generate
        if (TU != 0) begin : g_vctl_user
            assign v_ctl = {a_ctl[17], a_ctl[16], v_len[LB-1:0]};
        end else begin : g_vctl
            assign v_ctl = {a_ctl[16], v_len[LB-1:0]};
        end
    endgenerate
    wire        v_rsv   = (RING != 0) ? ((TU != 0) ? a_ctl[31:18] != 14'd0 : a_ctl[31:17] != 15'd0)
                                      : ((TU != 0) ? a_ctl[18] : a_ctl[17]);
    wire [16:0] v_round = {1'b0, v_len} + 17'd3;
    // BOUNDS: the buffer, rounded up to whole words, must not pass 2^32.
    // For a word-aligned address that is the same as the unrounded end not
    // passing it (2^32 is word-aligned), and an unaligned one is
    // UNSUPPORTED first, so the end uses LEN as is, off the round-up chain.
    wire [32:0] v_end   = {1'b0, a_addr} + {17'd0, v_len};
    wire        v_mal   = v_rsv || v_len == 16'd0;
    localparam [31:0] ML32 = MAX_LEN;
    wire        v_long;
    generate
        if (MAX_LEN < 65535) begin : g_long
            assign v_long = v_len > ML32[15:0];
        end else begin : g_nolong
            assign v_long = 1'b0;
        end
    endgenerate
    wire        v_uns   = a_addr[1:0] != 2'b00 || v_long;
    wire        v_bnd   = v_end[32] && v_end[31:0] != 32'd0;
    wire [7:0]  v_cls   = v_mal ? AXDZ_LITE_ERRCLASS_DESC_MALFORMED :
                          v_uns ? AXDZ_LITE_ERRCLASS_DESC_UNSUPPORTED :
                                  AXDZ_LITE_ERRCLASS_BOUNDS;

    // registered verdict: R_VAL waits one clock (v_w) so the compare is off the fault path
    reg         v_bad_q;
    reg  [7:0]  v_cls_q;
    reg         v_w;
    always @(posedge clk) begin
        v_bad_q <= v_mal || v_uns || v_bnd;
        v_cls_q <= v_cls;
    end

    // next burst: up to the MAX_BURST-word boundary, at most p_left words
    wire [BL:0] to_bnd  = MB - {1'b0, p_addr[BL-1:0]};
    wire [BL:0] bb      = ({{(LW-BL){1'b0}}, to_bnd} >= p_left) ? p_left[BL:0] : to_bnd;
    wire [LW:0] pay_w   = {{(LW-IW){1'b0}}, v_round[IW+2:2]};
    // PIPE: the first burst, requested from R_VAL (from the descriptor)
    wire [BL:0] to_bnd0 = MB - {1'b0, a_addr[BL+1:2]};
    wire [BL:0] bb0     = ({{(LW-BL){1'b0}}, to_bnd0} >= pay_w) ? pay_w[BL:0] : to_bnd0;

    // PIPE: the admission arithmetic a clock early. R_VAL admits only on
    // its second clock (v_w), and a_addr, a_ctl and fseq hold through R_VAL
    // (no descriptor fetch is in flight then, and fseq moves only on the
    // admitting clock), so the values registered on its first clock are the
    // ones the second would compute. The ring-tier fetch-ahead check
    // compares fseq + 1, registered the same way, with the live PROD.
    reg  [LW:0] pay_q, left0_q;
    reg  [BL:0] bb0_q;
    reg  [15:0] fp1_q;
    always @(posedge clk) begin
        pay_q   <= pay_w;
        bb0_q   <= bb0;
        left0_q <= pay_w - {{(LW-BL){1'b0}}, bb0};
        fp1_q   <= fseq + 16'd1;
    end
    wire [LW:0] pay_a   = (PIPE != 0) ? pay_q : pay_w;
    wire [BL:0] bb0_a   = (PIPE != 0) ? bb0_q : bb0;
    wire [LW:0] left0_a = (PIPE != 0) ? left0_q : pay_w - {{(LW-BL){1'b0}}, bb0};
    wire        f_more  = (PIPE != 0) ? fp1_q != prod : fseq + 16'd1 != prod;

    wire [RL+DESC_STRIDE_LOG2-1:0] slot_off = {fseq[RL-1:0], {DESC_STRIDE_LOG2{1'b0}}};
    assign rq_addr = rq_desc ? (ring_base | {{(32-RL-DESC_STRIDE_LOG2){1'b0}}, slot_off})
                             : {p_addr, 2'b00};
    assign rq_len  = rq_desc ? 8'd1 : {{(7-BL){1'b0}}, p_bb} - 8'd1;

    // declared ahead of their first use; assigned further down
    wire       halt_new;
    reg  [SPW-1:0] rs;                       // slot being sent
    wire       prime;

    wire slot_free = !sf[ws[SIDW-1:0]];
    wire take      = !halt_new && run && slot_free &&
                     ((RING != 0) ? fseq != prod : d_pend);

    // read-side faults (validation, descriptor and payload responses)
    reg        rf;
    reg [7:0]  rf_cls;
    reg [15:0] rf_seq;
    reg [1:0]  rf_resp;
    wire       r_err = r_resp[1];
    // R beats: payload or descriptor (FA: by the oldest queued request)
    wire       kq_desc   = kq_d[kq_rp];
    wire       kq_last   = kq_l[kq_rp];
    wire       pay_beat  = r_beat && ((FA != 0) ? !kq_desc : rst_q == R_PAY);
    wire       desc_beat = r_beat && ((FA != 0) ? kq_desc : rst_q == R_DESC);
    wire       packed_room;
    // The wrap bit distinguishes full from empty. The three pointers
    // move as the last burst is requested, its data returns, and the
    // packet leaves the stream, respectively.
    wire [SPW-1:0] packet_slots_in_use = ws - rs;
    // FA: slot ws is free to admit into.
    wire       slot_ok = (PACKED != 0 ? !packet_slots_in_use[SPW-1]
                         : !sf[ws[SIDW-1:0]] && !fp[ws[SIDW-1:0]]) && packed_room;
    wire [15:0] packed_fill_seq, packed_send_seq;

    always @(*) begin
        rf      = 1'b0;
        rf_cls  = v_cls_q;
        rf_seq  = aseq;
        rf_resp = 2'd0;
        if (desc_beat && r_err && !a_bad) begin
            rf      = 1'b1;
            rf_cls  = AXDZ_LITE_ERRCLASS_AXI_RD_DESC;
            rf_seq  = aseq + {15'd0, FA != 0 && d_drop};   // a dropped fetch: fseq was rolled back
            rf_resp = r_resp;
        end else if (pay_beat && r_err && !p_bad) begin
            rf      = 1'b1;
            rf_cls  = AXDZ_LITE_ERRCLASS_AXI_RD_PAYLOAD;
            rf_seq  = (PACKED != 0) ? packed_fill_seq : ((FA != 0) ? s_seq[wb[SIDW-1:0]] : p_seq);
            rf_resp = r_resp;
        end else if (rst_q == R_VAL && v_w && !halt && run && v_bad_q) begin
            rf      = 1'b1;
        end
    end

    // new work stops on a fault of this clock too (wr_err: streamer below)
    wire       wr_err;
    assign     halt_new = halt || wr_err || rf;
    wire       p_first  = (PIPE != 0) ? p_nreq : p_idx == {IW{1'b0}};   // not admitted yet
    wire       p_dry    = p_out == 3'd0;                 // PIPE: no payload burst in flight

    // packet buffer
    reg  [31:0] buf_mem [0:(1<<AW)-1];
    wire        buf_we   = pay_beat;
    wire [AW-1:0] buf_wa;
    reg  [AW-1:0] buf_ra;
    reg         buf_re;
    reg  [31:0] buf_q;

    generate
        if (PACKED != 0) begin : g_pack_ram
            localparam [AW:0] CAPACITY = {1'b1, {AW{1'b0}}};
            reg [AW-1:0] fill_addr;
            localparam [31:0] MAX_READ_WORDS = (MAXW < MAX_BURST) ? MAXW : MAX_BURST;
            localparam [AW:0] USED_LIMIT = CAPACITY - MAX_READ_WORDS[AW:0];
            localparam integer BB_HI = (AW < BL) ? AW : BL;
            reg [AW:0] reserve_end, released;
            // Reserve each accepted read burst. The next packet can start
            // filling while the streamer releases words of older packets.
            wire [AW:0] used_words = reserve_end - released;
            wire [AW:0] burst_words = {{(AW-BB_HI){1'b0}}, p_bb[BB_HI:0]};
            reg [15:0] fill_seq, send_seq;
            assign packed_fill_seq = fill_seq;
            assign packed_send_seq = send_seq;
            assign packed_room = used_words <= USED_LIMIT;
            assign buf_wa = fill_addr;
            always @(posedge clk) begin
                if (!rst_n || ch_rst) begin
                    fill_addr   <= {AW{1'b0}};
                    reserve_end <= {(AW+1){1'b0}};
                    released    <= {(AW+1){1'b0}};
                    fill_seq    <= 16'd0;
                    send_seq    <= 16'd0;
                end else begin
                    if (pay_beat)
                        fill_addr <= fill_addr + 1'b1;
                    if (hs)
                        released <= released + 1'b1;
                    if (rq_ack && !rq_desc)
                        reserve_end <= reserve_end + burst_words;
                    if (pay_beat && r_last && kq_last)
                        fill_seq <= fill_seq + 16'd1;
                    if (hs && last_b)
                        send_seq <= send_seq + 16'd1;
                end
            end
            `ifndef SYNTHESIS
            always @(posedge clk) if (rst_n && !ch_rst) begin
                if (used_words > CAPACITY)
                    $error("lite_tx: packed RAM reservation exceeds capacity");
                // Packed readiness uses pointer distance. An abandoned
                // packet can advance wb only while the streamer is halted.
                if (pay_beat && r_last && kq_last && (p_bad || r_err) && !halt_new)
                    $error("lite_tx: abandoned packed packet did not halt TX");
            end
            `endif
        end else if (SW != 0) begin : g_wa2
            assign packed_room = 1'b1;
            assign packed_fill_seq = 16'd0;
            assign packed_send_seq = 16'd0;
            assign buf_wa = {(FA != 0) ? wb[0] : ws[0], p_idx};
        end else begin : g_wa1
            assign packed_room = 1'b1;
            assign packed_fill_seq = 16'd0;
            assign packed_send_seq = 16'd0;
            assign buf_wa = p_idx;
        end
    endgenerate

    always @(posedge clk) begin
        if (buf_we)
            buf_mem[buf_wa] <= r_data;
        if (buf_re)
            buf_q <= buf_mem[buf_ra];
    end

    // ------------------------------------------------------------------
    // Streamer
    // ------------------------------------------------------------------
    localparam [1:0] S_IDLE = 2'd0, S_PRIME = 2'd1, S_SEND = 2'd2, S_RES = 2'd3;

    reg  [1:0]  st;
    reg  [LB-1:0] s_cnt;                  // bytes left
    reg  [LB-1:0] res_len;
    reg  [15:0] res_seq;
    reg         res_force;
    reg         w_sent;                   // RESULT beat taken
    // PIPE, ring tier: RESULT writes awaiting their B, oldest at rp_rp (entry DONE)
    localparam integer RQ  = (RING != 0) ? PIPE : 0;
    reg  [OUTSTANDING-1:0] rp_force;
    reg  [QL-1:0] rp_wp, rp_rp;
    reg  [2:0]  rp_cnt;
    reg         rp_fail;                  // a RESULT write failed: no later one completes
    wire        rp_room = (RQ != 0) ? rp_cnt != QN : 1'b1;
    wire        rp_dry  = (RQ != 0) ? rp_cnt == 3'd0 : 1'b1;

    wire send     = st == S_SEND;
    wire hs       = send && m_axis_tready;
    wire last_b, word_end;
    localparam [31:0] STREAM_BYTES = 32'd1 << ST_BYTES_LOG2;
    assign m_axis_tvalid = send;
    assign m_axis_tlast  = last_b;
    generate
        if (ST_BYTES_LOG2 == 0) begin : g_byte_stream
            reg [1:0] s_bi;
            assign last_b = s_cnt == {{(LB-1){1'b0}}, 1'b1};
            assign word_end = s_bi == 2'd3;
            assign m_axis_tdata = buf_q[8*s_bi +: 8];
            assign m_axis_tkeep = 1'b1;

            always @(posedge clk) begin
                if (!rst_n || ch_rst || prime)
                    s_bi <= 2'd0;
                else if (hs)
                    s_bi <= s_bi + 2'd1;
            end
        end else begin : g_word_stream
            wire [31:0] remaining = {{(32-LB){1'b0}}, s_cnt};
            wire [1:0] tail = remaining[1:0];
            assign last_b = remaining <= STREAM_BYTES;
            assign word_end = 1'b1;
            assign m_axis_tdata = buf_q;
            assign m_axis_tkeep = !last_b || tail == 2'd0 ? 4'hf :
                                   {1'b0, &tail, tail[1], 1'b1};
        end
    endgenerate

    wire [RL+DESC_STRIDE_LOG2-1:0] res_off = {res_seq[RL-1:0], {DESC_STRIDE_LOG2{1'b0}}};
    assign wq_addr = ring_base | {{(32-RL-DESC_STRIDE_LOG2){1'b0}}, res_off} | 32'd12;
    assign w_valid = st == S_RES && !w_sent;
    assign w_data  = {{(32-LB){1'b0}}, res_len};

    // A pipelined ring can prime the next packet on the edge that issues
    // the previous RESULT. Its response still retires in FIFO order.
    wire res_issued = (!wq || wq_ack) && (w_sent || (w_valid && w_ready));
    wire slot_ready = (PACKED != 0) ? (wb != rs) : sf[rs[SIDW-1:0]];
    wire slot_empty = (PACKED != 0) ? (wb == rs) : !(|sf);
    assign prime = slot_ready && !halt_new && rp_room &&
                 (st == S_IDLE || (RQ != 0 && st == S_RES && res_issued));

    wire [AW-1:0] s_base;                 // first word of slot rs
    generate
        if (SW != 0) begin : g_ra2
            assign s_base = {rs[0], {IW{1'b0}}};
        end else begin : g_ra1
            assign s_base = {AW{1'b0}};
        end
    endgenerate

    assign wr_err = (RQ != 0 || st == S_RES) && b_done && b_resp[1];

    always @(*) begin
        buf_re = 1'b0;
        if (st == S_PRIME)
            buf_re = 1'b1;
        else if (hs && word_end && !last_b)
            buf_re = 1'b1;
    end

    // ------------------------------------------------------------------
    // Sequential
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!rst_n || ch_rst) begin
            rst_q     <= R_IDLE;
            err       <= 1'b0;
            fseq      <= 16'd0;
            d_pend    <= 1'b0;
            a_addr    <= 32'd0;
            a_ctl     <= 32'd0;
            a_bad     <= 1'b0;
            rq        <= 1'b0;
            rq_desc   <= 1'b0;
            p_addr    <= 30'd0;
            p_left    <= {(LW+1){1'b0}};
            p_idx     <= {IW{1'b0}};
            p_bad     <= 1'b0;
            p_seq     <= 16'd0;
            p_ctl     <= {CW{1'b0}};
            p_bb      <= {(BL+1){1'b0}};
            p_out     <= 3'd0;
            p_nreq    <= 1'b0;
            a_v       <= 1'b0;
            d_out     <= 1'b0;
            d_drop    <= 1'b0;
            fp        <= {NSLOT{1'b0}};
            wb        <= {SPW{1'b0}};
            kq_d      <= {OUTSTANDING{1'b0}};
            kq_l      <= {OUTSTANDING{1'b0}};
            kq_wp     <= {QL{1'b0}};
            kq_rp     <= {QL{1'b0}};
            kq_cnt    <= 3'd0;
            v_w       <= 1'b0;
            ws        <= {SPW{1'b0}};
            sf        <= {NSLOT{1'b0}};
            st        <= S_IDLE;
            rs        <= {SPW{1'b0}};
            s_cnt     <= {LB{1'b0}};
            buf_ra    <= {AW{1'b0}};
            res_len   <= {LB{1'b0}};
            res_seq   <= 16'd0;
            res_force <= 1'b0;
            wq        <= 1'b0;
            w_sent    <= 1'b0;
            rp_force  <= {OUTSTANDING{1'b0}};
            rp_wp     <= {QL{1'b0}};
            rp_rp     <= {QL{1'b0}};
            rp_cnt    <= 3'd0;
            rp_fail   <= 1'b0;
            cpl       <= 1'b0;
            cpl_force <= 1'b0;
            cpl_bytes <= 16'd0;
            flt       <= 1'b0;
            flt_cls   <= 8'd0;
            flt_seq   <= 16'd0;
            flt_resp  <= 2'd0;
        end else begin
            cpl <= 1'b0;
            flt <= 1'b0;

            if (RING == 0 && d_sub)
                d_pend <= 1'b1;

            // reader
            if (FA != 0) begin
            case (rst_q)
            R_IDLE: begin
                if (rq_ack) begin
                    rq      <= 1'b0;                     // the descriptor fetch is taken
                    rq_desc <= 1'b0;
                end
                if (a_v) begin
                    rst_q <= R_VAL;
                end else if (!rq && !d_out && !halt_new && run && fseq != prod) begin
                    rq      <= 1'b1;
                    rq_desc <= 1'b1;
                    a_bad   <= 1'b0;
                    d_out   <= 1'b1;
                end
            end
            R_VAL: begin
                v_w <= !v_w;
                if (!v_w) begin
                    // verdict settles into v_bad_q
                end else if (halt_new || !run) begin
                    a_v   <= 1'b0;                       // discarded (fetched again) or faulted
                    rst_q <= R_IDLE;
                end else if (slot_ok) begin
                    // admission; the next descriptor is requested first, then the payload
                    p_addr    <= a_addr[31:2];
                    p_seq     <= fseq;
                    p_ctl     <= v_ctl;
                    s_ctl[ws[SIDW-1:0]] <= v_ctl;
                    s_seq[ws[SIDW-1:0]] <= fseq;
                    fp[ws[SIDW-1:0]]    <= 1'b1;
                    a_v       <= 1'b0;
                    fseq      <= fseq + 16'd1;
                    rq        <= 1'b1;
                    rst_q     <= R_PAY;
                    if (f_more) begin
                        rq_desc <= 1'b1;
                        a_bad   <= 1'b0;
                        d_out   <= 1'b1;
                        p_left  <= pay_a;
                    end else begin
                        p_bb    <= bb0_a;
                        p_left  <= left0_a;
                    end
                end
            end
            R_PAY: begin
                if (rq_ack) begin
                    if (rq_desc) begin
                        rq_desc <= 1'b0;
                        if (halt_new) begin
                            rq    <= 1'b0;                 // abandoned
                            rst_q <= R_IDLE;
                        end else if (!run) begin
                            // STOP before the first payload request: not admitted after
                            // all; it stays pending and the fetched-ahead one is dropped
                            rq     <= 1'b0;
                            fseq   <= fseq - 16'd1;
                            fp[ws[SIDW-1:0]] <= 1'b0;
                            d_drop <= 1'b1;
                            rst_q  <= R_IDLE;
                        end else begin
                            p_bb   <= bb;                  // the first payload burst follows
                            p_left <= p_left - {{(LW-BL){1'b0}}, bb};
                        end
                    end else begin
                        rq     <= 1'b0;
                        p_addr <= p_addr + {{(29-BL){1'b0}}, p_bb};
                        if (p_left == {(LW+1){1'b0}}) begin
                            if (SW != 0)
                                ws <= ws + 1'b1;
                            rst_q <= R_IDLE;
                        end
                    end
                end else if (!rq) begin
                    if (halt_new) begin
                        rst_q <= R_IDLE;                 // abandoned
                    end else if (packed_room) begin
                        rq     <= 1'b1;
                        p_bb   <= bb;
                        p_left <= p_left - {{(LW-BL){1'b0}}, bb};
                    end
                end
            end
            default: rst_q <= R_IDLE;
            endcase
            end else begin
            case (rst_q)
            R_IDLE: begin
                if (take) begin
                    if (RING != 0) begin
                        rq      <= 1'b1;
                        rq_desc <= 1'b1;
                        a_bad   <= 1'b0;
                        rst_q   <= R_DESC;
                    end else begin
                        a_addr  <= d_addr;
                        a_ctl   <= (TU != 0) ? {13'd0, d_len_rsv, d_tlast_tuser, d_len}
                                             : {14'd0, d_len_rsv, d_len};
                        rst_q   <= R_VAL;
                    end
                end
            end
            R_DESC: begin
                if (rq_ack)
                    rq <= 1'b0;
                if (desc_beat) begin
                    if (r_err)
                        a_bad <= 1'b1;
                    if (r_last) begin
                        a_ctl   <= r_data;
                        rq_desc <= 1'b0;
                        rst_q   <= (a_bad || r_err) ? R_IDLE : R_VAL;
                    end else begin
                        a_addr <= r_data;
                    end
                end
            end
            R_VAL: begin
                v_w <= !v_w;
                if (!v_w) begin
                    // verdict settles into v_bad_q
                end else if (halt || !run || rf) begin
                    rst_q <= R_IDLE;                     // discarded or faulted
                end else begin
                    // admitted when the first payload burst is requested
                    p_addr <= a_addr[31:2];
                    p_left <= pay_a;
                    p_idx  <= {IW{1'b0}};
                    p_bad  <= 1'b0;
                    p_seq  <= aseq;
                    p_ctl  <= v_ctl;
                    p_nreq <= 1'b1;
                    rst_q  <= R_PAY;
                    if (PIPE != 0 && !wr_err) begin
                        // admission: the first burst is requested now (R_PAY's
                        // first request, a clock early)
                        if (RING != 0)
                            fseq <= fseq + 16'd1;
                        else
                            d_pend <= 1'b0;
                        rq     <= 1'b1;
                        p_nreq <= 1'b0;
                        p_bb   <= bb0_a;
                        p_left <= left0_a;
                    end
                end
            end
            R_PAY: begin
                if (PIPE == 0) begin
                    if (!rq && p_bb == {(BL+1){1'b0}}) begin
                        // between bursts: request the next one or finish
                        if (p_bad || halt_new) begin
                            rst_q <= R_IDLE;                 // abandoned
                        end else if (p_left == {(LW+1){1'b0}}) begin
                            sf[ws[SIDW-1:0]]    <= 1'b1;
                            s_ctl[ws[SIDW-1:0]] <= p_ctl;
                            s_seq[ws[SIDW-1:0]] <= p_seq;
                            if (SW != 0)
                                ws <= ws + 1'b1;
                            rst_q <= R_IDLE;
                        end else if (p_first && !run) begin
                            rst_q <= R_IDLE;             // STOP before admission: stays pending
                        end else begin
                            if (p_first) begin           // admission
                                if (RING != 0)
                                    fseq <= fseq + 16'd1;
                                else
                                    d_pend <= 1'b0;
                            end
                            rq     <= 1'b1;
                            p_bb   <= bb;
                            p_left <= p_left - {{(LW-BL){1'b0}}, bb};
                        end
                    end else begin
                        if (rq_ack) begin
                            rq     <= 1'b0;
                            p_addr <= p_addr + {{(29-BL){1'b0}}, p_bb};
                        end
                        if (r_beat) begin
                            p_idx <= p_idx + 1'b1;
                            if (r_err)
                                p_bad <= 1'b1;
                            if (r_last)
                                p_bb <= {(BL+1){1'b0}};
                        end
                    end
                end else begin
                    if (!rq) begin
                        // between requests: request the next one or finish
                        if (p_bad || halt_new) begin
                            if (p_dry)
                                rst_q <= R_IDLE;         // abandoned
                        end else if (p_left == {(LW+1){1'b0}}) begin
                            if (p_dry) begin
                                sf[ws[SIDW-1:0]]    <= 1'b1;
                                s_ctl[ws[SIDW-1:0]] <= p_ctl;
                                s_seq[ws[SIDW-1:0]] <= p_seq;
                                if (SW != 0)
                                    ws <= ws + 1'b1;
                                rst_q <= R_IDLE;
                            end
                        end else if (p_first && !run) begin
                            rst_q <= R_IDLE;             // STOP before admission: stays pending
                        end else begin
                            if (p_first) begin           // admission
                                if (RING != 0)
                                    fseq <= fseq + 16'd1;
                                else
                                    d_pend <= 1'b0;
                            end
                            rq     <= 1'b1;
                            p_nreq <= 1'b0;
                            p_bb   <= bb;
                            p_left <= p_left - {{(LW-BL){1'b0}}, bb};
                        end
                    end
                    // beats are counted below
                    if (rq_ack) begin
                        rq     <= 1'b0;
                        p_addr <= p_addr + {{(29-BL){1'b0}}, p_bb};
                    end
                end
            end
            default: rst_q <= R_IDLE;
            endcase
            end

            // PIPE: payload beats
            if (PIPE != 0) begin
                if (pay_beat) begin
                    p_idx <= p_idx + 1'b1;
                    if (r_err)
                        p_bad <= 1'b1;
                end
                if (FA == 0)
                    p_out <= p_out + {2'd0, rq_ack && !rq_desc} - {2'd0, pay_beat && r_last};
            end
            // FA: requests queued at their ack, retired at their last beat
            if (FA != 0) begin
                if (rq_ack) begin
                    kq_d[kq_wp] <= rq_desc;
                    kq_l[kq_wp] <= p_left == {(LW+1){1'b0}};
                    kq_wp       <= kq_wp + 1'b1;
                end
                if (r_beat && r_last)
                    kq_rp <= kq_rp + 1'b1;
                kq_cnt <= kq_cnt + {2'd0, rq_ack} - {2'd0, r_beat && r_last};
                if (desc_beat) begin
                    if (r_err)
                        a_bad <= 1'b1;
                    if (r_last) begin
                        a_ctl  <= r_data;
                        d_out  <= 1'b0;
                        d_drop <= 1'b0;
                        if (!a_bad && !r_err && !d_drop)
                            a_v <= 1'b1;             // a failed fetch faults (rf)
                    end else begin
                        a_addr <= r_data;
                    end
                end
                // a packet's last beat: its slot is full, or abandoned
                if (pay_beat && r_last && kq_last) begin
                    fp[wb[SIDW-1:0]] <= 1'b0;
                    if (!p_bad && !r_err && !halt_new)
                        sf[wb[SIDW-1:0]] <= 1'b1;
                    if (SW != 0)
                        wb <= wb + 1'b1;
                    p_idx <= {IW{1'b0}};
                    p_bad <= 1'b0;
                end
            end

            // streamer
            case (st)
            S_IDLE: begin end
            S_PRIME: begin
                buf_ra <= buf_ra + 1'b1;
                st     <= halt_new ? S_IDLE : S_SEND;
            end
            S_SEND: begin
                if (hs) begin
                    s_cnt <= s_cnt - STREAM_BYTES[LB-1:0];
                    if (buf_re)
                        buf_ra <= buf_ra + 1'b1;
                    if (last_b) begin
                        sf[rs[SIDW-1:0]]    <= 1'b0;
                        if (SW != 0)
                            rs <= rs + 1'b1;
                        res_len   <= s_ctl[rs[SIDW-1:0]][LB-1:0];
                        res_seq   <= (PACKED != 0) ? packed_send_seq : s_seq[rs[SIDW-1:0]];
                        res_force <= s_ctl[rs[SIDW-1:0]][LB];
                        if (RING == 0) begin
                            cpl       <= !halt_new;
                            cpl_force <= s_ctl[rs[SIDW-1:0]][LB];
                            cpl_bytes <= {{(16-LB){1'b0}}, s_ctl[rs[SIDW-1:0]][LB-1:0]};
                            st        <= S_IDLE;
                        end else if (halt_new) begin
                            st <= S_IDLE;                // no RESULT after a fault
                        end else begin
                            wq     <= 1'b1;
                            w_sent <= 1'b0;
                            st     <= S_RES;
                            if (RQ != 0) begin
                                rp_force[rp_wp] <= s_ctl[rs[SIDW-1:0]][LB];
                                rp_wp           <= rp_wp + 1'b1;
                            end
                        end
                    end
                end
            end
            S_RES: begin
                if (RQ != 0) begin
                    // offered: the response is taken below
                    if (wq_ack)
                        wq <= 1'b0;
                    if (w_valid && w_ready)
                        w_sent <= 1'b1;
                    if (res_issued)
                        st <= S_IDLE;
                end else if (b_done) begin
                    st <= S_IDLE;
                    if (!b_resp[1]) begin
                        cpl       <= 1'b1;
                        cpl_force <= res_force;
                        cpl_bytes <= {{(16-LB){1'b0}}, res_len};
                    end
                end else begin
                    if (wq_ack)
                        wq <= 1'b0;
                    if (w_valid && w_ready)
                        w_sent <= 1'b1;
                end
            end
            default: st <= S_IDLE;
            endcase
            if (prime) begin
                if (PACKED == 0)
                    buf_ra <= s_base;
                s_cnt  <= s_ctl[rs[SIDW-1:0]][LB-1:0];
                st     <= S_PRIME;
            end
            if (RQ != 0) begin
                rp_cnt <= rp_cnt + {2'd0, st == S_SEND && hs && last_b && !halt_new}
                                 - {2'd0, b_done};
                if (b_done) begin
                    rp_rp <= rp_rp + 1'b1;
                    if (b_resp[1])
                        rp_fail <= 1'b1;
                    else if (!rp_fail) begin
                        cpl       <= 1'b1;
                        cpl_force <= rp_force[rp_rp];
                    end
                end
            end

            // faults: the write response wins
            if (wr_err) begin
                err      <= 1'b1;
                flt      <= !halt;
                flt_cls  <= AXDZ_LITE_ERRCLASS_AXI_WR_RESULT;
                flt_seq  <= (RQ != 0) ? done_seq + {15'd0, cpl} : res_seq;   // cpl: DONE advances next clock
                flt_resp <= b_resp;
            end else if (rf) begin
                err      <= 1'b1;
                flt      <= !halt;
                flt_cls  <= rf_cls;
                flt_seq  <= rf_seq;
                flt_resp <= rf_resp;
            end
        end
    end

    wire rd_idle = rst_q == R_IDLE && ((FA != 0) ? (kq_cnt == 3'd0 && !rq && !a_v) : 1'b1);
    assign stream_quiet = st != S_SEND && st != S_PRIME;
    assign mem_quiet    = rd_idle && st != S_RES && rp_dry && (halt || (slot_empty && st == S_IDLE));
    assign quiet        = rd_idle && slot_empty && st == S_IDLE && rp_dry;

    wire unused_ok = &{1'b0, v_round};

`ifndef SYNTHESIS
    // PIPE admission: R_VAL is entered with v_w low, and on its second
    // clock the values registered on the first equal the live ones
    always @(posedge clk) begin
        if (rst_n && rst_q != R_VAL && v_w)
            $error("lite_tx: v_w set outside R_VAL");
        if (rst_n && PIPE != 0 && rst_q == R_VAL && v_w &&
            (pay_q != pay_w || bb0_q != bb0 || left0_q != pay_w - {{(LW-BL){1'b0}}, bb0} ||
             fp1_q != fseq + 16'd1))
            $error("lite_tx: admission values moved during R_VAL");
    end
`endif

    // TX_USER: the TLAST_TUSER flag of the packet being sent, taken with its
    // length at prime; TUSER on its TLAST beat only. Without TX_USER the
    // output is tied low and nothing else is built.
    generate
        if (TU != 0) begin : g_tuser
            reg s_user;
            always @(posedge clk)
                if (!rst_n || ch_rst)
                    s_user <= 1'b0;
                else if (prime)
                    s_user <= s_ctl[rs[SIDW-1:0]][CW-1];
            assign m_axis_tuser = send && last_b && s_user;
        end else begin : g_no_tuser
            assign m_axis_tuser = 1'b0;
        end
    endgenerate

endmodule
