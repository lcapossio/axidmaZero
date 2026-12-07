// axidmaZero - RX packet port: admission, input cut, packer, byte FIFO
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One per PKT_RX queue (docs/architecture.md section 9, RX payload path),
// between the AXI4-Stream input and the write mover's STREAM source. The
// reference is model/axidmazero_model/rxcpl.py (RxInputPacket) and
// rxin.py (admission and counters).
//
//   s_axis -> ingress (admit / cut / drop) -> packer (axidmaz_pkt_in) -> FIFO -> src_*
//                  \-> info (one per placed packet)     \-> END positions
//
// Ingress, per packet, at its first offered beat (abi.md sections 9, 12):
//   - PLACE when the queue is RUNNING (and no global reset), the scheduler
//     has an entry with a CQ credit (adm_res) and room for one more
//     packet (adm_room): adm_take pulses with the beat's handshake and
//     the packet takes adm_budget bytes at most, the RX offset included.
//   - With adm_nores (no SQ entry or no CQ credit): DRAIN drops the
//     whole packet (DROP_NORES if RUNNING), otherwise the beat is held
//     (NORES_CYCLES while RUNNING, each clock; also each beat of a
//     dropped packet while RUNNING). Without adm_res or adm_room but not
//     adm_nores the beat is held and nothing counts: the queue has
//     resources, its own pipeline is full or its offer is refreshing.
//   - A held beat can become PLACE; a dropped packet stays dropped.
// A placed packet is cut at its input, so every byte taken goes to the
// FIFO and pieces never need TRUNC:
//   - at the budget: the beat that reaches it (exactly or beyond) goes
//     to the packer with its TKEEP trimmed and TLAST set, so END is on a
//     beat with bytes; the rest of the packet is dropped up to its TLAST
//     (the tail; truncated if it held bytes beyond the budget);
//   - when the queue leaves RUNNING (STOP, FAULT) or a global reset
//     starts: an empty TLAST beat ends the packet in the packer, and the
//     input resynchronises (drops up to the next TLAST).
// A truncated tail ends with the packet's TLAST, or is cut the same way.
// A packet dropped for want of resources that is still on the input when
// the queue leaves RUNNING becomes resynchronisation (no more DROP_NORES
// or NORES_CYCLES for it).
// The tail and resynchronisation are taken while RUNNING, or with DRAIN;
// otherwise held. Resynchronisation survives a queue RESET; only rst_n
// (core reset, end of a global reset) clears it.
//
// info: one record per placed packet when its input is over (TLAST taken,
// or the cut): bytes seen (offset excluded, saturating), the error flag
// of any beat, truncated, cut. Its FIFO is as deep as the packets the
// scheduler may hold (adm_room counts them), so it never fills.
//
// The FIFO holds packer beats (DW data, NBYTES, END, ERR). push_pos counts
// the bytes pushed (offset included, modulo 2^POS_W) and each END beat
// pushes its position (push_pos after it) to the END FIFO: the scheduler
// knows how many bytes of a packet the FIFO holds and whether its END is
// there (movers.md section 10, CHUNK rule), and whether that END beat
// holds no bytes (end_empty: a cut, or a null TLAST beat, after a full
// word left the packer), so a piece must still consume it. drain pops
// beats without the mover (cancelled or faulted packets after their
// issued pieces); skip pops them up to and including the next END beat
// (skip_end on that clock: the rest of a packet whose entry failed).
//
// busy (folded into MEM_QUIESCENT): a packet placing or dropping its
// truncated tail, beats in the packer or the FIFO. in_packet and
// buf_empty are Q_STATUS.STREAM_QUIESCENT (inverted) and BUF_EMPTY.

`timescale 1ns/1ps

module axidmaz_rx_port #(
    parameter integer ST_LOG2   = 0,       // stream bytes, log2
    parameter integer DW_LOG2   = 3,       // mover bus bytes, log2
    parameter integer RX_OFFSET = 0,       // CAPS0.RX_OFFSET built
    parameter integer BUF_LOG2  = 7,       // FIFO beats, log2
    parameter integer PKT_LOG2  = 3,       // packets the scheduler holds, log2
    parameter [31:0]  MAX_LEN   = 32'hffffffff,  // largest buffer LEN the queue accepts
    parameter integer POS_W     = 32,      // byte position width (axidmaz_rxq)
    parameter integer REG_BEATS = 0,       // register the byte FIFO output
    // derived, do not override
    parameter integer STB       = 1 << ST_LOG2,
    parameter integer DW        = 8 << DW_LOG2
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // AXI4-Stream input (TUSER = input error, e.g. emacZero terror)
    input  wire                  s_axis_tvalid,
    output wire                  s_axis_tready,
    input  wire [8*STB-1:0]      s_axis_tdata,
    input  wire [STB-1:0]        s_axis_tkeep,
    input  wire                  s_axis_tlast,
    input  wire                  s_axis_tuser,

    // queue
    input  wire [2:0]            state,
    input  wire                  cancel,        // global reset
    input  wire                  cfg_drain,
    input  wire [6:0]            cfg_rx_offset,

    // admission (axidmaz_rx_sched)
    input  wire                  adm_res,       // an SQ entry and a CQ credit
    input  wire                  adm_room,      // room for one more packet
    input  wire [31:0]           adm_budget,    // bytes of the buffer, offset included
    input  wire [31:0]           adm_space,     // adm_budget less the offset
    input  wire                  adm_nores,     // no SQ entry or no CQ credit (else adm_res may follow)
    output wire                  adm_take,      // pulse: a packet placed to the entry

    // packet records
    output wire                  inf_valid,
    input  wire                  inf_ready,
    output wire [31:0]           inf_seen,
    output wire                  inf_bad,
    output wire                  inf_trunc,
    output wire                  inf_cut,

    // FIFO byte accounting
    output reg  [POS_W-1:0]      push_pos,
    output wire                  end_valid,
    input  wire                  end_ready,
    output wire [POS_W-1:0]      end_pos,
    output wire                  end_empty,     // the END beat holds no bytes

    // write mover source (movers.md section 3)
    output wire                  src_valid,
    input  wire                  src_ready,
    output wire [DW-1:0]         src_data,
    output wire [39:0]           src_beat,
    input  wire                  drain,
    input  wire                  skip,          // pop up to and including the next END beat
    input  wire                  pay_out,       // a payload command outstanding (none while skip)
    output wire                  skip_end,      // skip pops the END beat this clock

    // counters (pulses) and status
    output reg                   cnt_drop_nores,
    output reg                   cnt_nores_cycle,
    output wire                  resync,
    output wire                  in_packet,     // the input is inside a packet (placed, dropped or resync)
    output wire                  buf_empty,     // no bytes in the packer or the FIFO
    output wire                  busy
);

`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer DWB = 1 << DW_LOG2;
    localparam integer FW  = DW + 9;            // data, NBYTES[6:0], END, ERR

    generate
        `AXDZ_CHECK(bad_buf, BUF_LOG2 < 2 || BUF_LOG2 > 16, "BUF_LOG2 must be 2..16")
        `AXDZ_CHECK(bad_pkt, PKT_LOG2 < 1 || PKT_LOG2 > 8, "PKT_LOG2 must be 1..8")
    endgenerate

    // adm_space is at most the scheduler's budget bound (MAX_LEN, plus the
    // RX offset when built): the room left is kept at that width
    localparam [63:0]  BMAX64 = {32'd0, MAX_LEN} + ((RX_OFFSET != 0) ? 64'd127 : 64'd0);
    localparam integer BB     = (BMAX64 >= 64'hffffffff) ? 32 : $clog2(BMAX64 + 64'd1);

    wire run = state == AXDZ_QSTATE_RUNNING[2:0] && !cancel;

    // valid bytes of the stream beat (contiguous TKEEP)
    reg [6:0] t_k;
    integer ki;
    always @(*) begin
        t_k = 7'd0;
        for (ki = 0; ki < STB; ki = ki + 1)
            if (s_axis_tkeep[ki])
                t_k = ki[6:0] + 7'd1;
    end

    // ------------------------------------------------------------------
    // Ingress
    // ------------------------------------------------------------------
    reg         ip;                 // placing a packet
    reg         tl;                 // dropping a truncated packet's tail
    reg         rs;                 // resynchronising
    reg         nd, nd_nores;       // dropping a packet not placed (no resources counted)
    reg  [31:0] seen;
    reg         over;               // the packet held bytes beyond its room
    reg         smax;               // its room is 2**32 - 1 (seen saturates there)
    reg         bad;

    wire        idle    = !ip && !tl && !rs && !nd;
    wire        first   = idle && run && adm_res && adm_room;     // PLACE on this beat
    wire        placing = (ip && run) || first;
    wire        cut_ip  = ip && !run;                             // inject an empty TLAST
    wire        cut_tl  = tl && !run;
    wire        cut_nd  = nd && !run;                             // becomes resynchronisation

    wire        c_bad    = first ? 1'b0 : bad;
    wire        c_smax   = first ? (BB == 32 && adm_space == 32'hFFFF_FFFF) : smax;
    reg  [BB-1:0] room_r;                                         // budget - placed, for Fmax
    wire [BB-1:0] room   = first ? adm_space[BB-1:0] : room_r;
    wire [31:0] room32   = {{(32 - BB){1'b0}}, room};
    // the room compares for both sources, first selecting after them (for
    // Fmax: first comes from the admission offer and the CQ credit); a
    // beat holds at most 64 bytes, so a room of 128 or more is never
    // reached
    wire [31:0] room_f32 = {{(32 - BB){1'b0}}, adm_space[BB-1:0]};
    wire [31:0] room_i32 = {{(32 - BB){1'b0}}, room_r};
    wire        small_f  = room_f32[31:7] == 25'd0;
    wire        small_i  = room_i32[31:7] == 25'd0;
    wire        fill_f   = small_f && t_k >= room_f32[6:0];
    wire        fill_i   = small_i && t_k >= room_i32[6:0];
    wire        trim_f   = small_f && t_k > room_f32[6:0];
    wire        trim_i   = small_i && t_k > room_i32[6:0];
    wire        fill     = first ? fill_f : fill_i;               // reaches the budget: END here
    wire        trim     = first ? trim_f : trim_i;
    wire [6:0]  k_put    = trim ? room32[6:0] : t_k;
    wire [31:0] k_put32  = {25'd0, k_put};
    // A placed beat accepted while idle is the first beat; a placed or
    // discarded tail beat has an active packet. Use this ingress state to
    // select the count without waiting for CQ credit.
    wire [32:0] seen_n = {1'b0, seen} + {26'd0, t_k};
    (* keep = "true" *) wire [31:0] seen_more = seen_n[32] ? 32'hFFFF_FFFF : seen_n[31:0];
    wire [31:0] seen_s = idle ? {25'd0, t_k} : seen_more;

    // packer input
    reg  [STB-1:0] keep_put;
    integer pi;
    always @(*) begin
        for (pi = 0; pi < STB; pi = pi + 1)
            keep_put[pi] = pi < k_put;
    end
    wire        p_valid = cut_ip || (placing && s_axis_tvalid);
    wire        p_ready;
    wire [STB-1:0] p_keep = cut_ip ? {STB{1'b0}} : keep_put;
    wire        p_last  = cut_ip || s_axis_tlast || fill;
    wire        p_user  = !cut_ip && s_axis_tuser;
    wire        p_take  = p_valid && p_ready;

    // dropped input: a tail or resynchronisation (RUNNING or DRAIN), a
    // packet not placed (dropped from its first beat on)
    wire        no_res  = idle && (!run || adm_nores);              // not while the offer refreshes
    wire        drop_ok = (tl || rs) ? (run || cfg_drain) : (nd || (no_res && cfg_drain));
    wire        dropping_in = !cut_ip && !cut_tl && !cut_nd && !placing && (tl || rs || nd || no_res);
    wire        d_take  = dropping_in && drop_ok && s_axis_tvalid;

    assign s_axis_tready = (placing && !cut_ip && p_ready) || (dropping_in && drop_ok);
    assign adm_take      = first && p_take;

    // info records
    wire        i_push_place = placing && !cut_ip && p_take && s_axis_tlast;     // ends on TLAST (trimmed or not)
    wire        i_push_tail  = tl && run && d_take && s_axis_tlast;
    wire        i_push_cut   = (cut_ip && p_take) || cut_tl;
    wire        i_push       = i_push_place || i_push_tail || i_push_cut;
    wire [31:0] i_seen       = (i_push_place || i_push_tail) ? seen_s : seen;
    wire        i_bad        = (i_push_place || i_push_tail) ? (c_bad || s_axis_tuser) : bad;
    // truncated: bytes beyond the packet's room (budget less the offset),
    // as counted by the saturating seen: a tail beat with bytes is beyond
    wire        i_trunc      = i_push_place ? trim : ((over || (i_push_tail && t_k != 7'd0)) && !smax);
    wire        i_full;

    always @(posedge clk) begin
        if (!rst_n) begin
            ip              <= 1'b0;
            tl              <= 1'b0;
            rs              <= 1'b0;
            nd              <= 1'b0;
            nd_nores        <= 1'b0;
            room_r          <= {BB{1'b0}};
            over            <= 1'b0;
            smax            <= 1'b0;
            seen            <= 32'd0;
            bad             <= 1'b0;
            cnt_drop_nores  <= 1'b0;
            cnt_nores_cycle <= 1'b0;
        end else begin
            cnt_drop_nores  <= 1'b0;
            cnt_nores_cycle <= 1'b0;
            if (cut_ip) begin
                if (p_take) begin
                    ip <= 1'b0;
                    rs <= 1'b1;
                end
            end else if (cut_tl) begin
                tl <= 1'b0;
                rs <= 1'b1;
            end else if (cut_nd) begin
                nd       <= 1'b0;
                nd_nores <= 1'b0;
                rs       <= 1'b1;
            end else if (placing) begin
                if (p_take) begin
                    room_r <= room - k_put32[BB-1:0];
                    over   <= trim;
                    smax   <= c_smax;
                    seen   <= seen_s;
                    bad    <= c_bad || s_axis_tuser;
                    ip     <= !p_last;
                    tl     <= fill && !s_axis_tlast;
                end
            end else if (d_take) begin
                if (tl) begin
                    seen <= seen_s;
                    over <= over || t_k != 7'd0;
                    bad  <= bad || s_axis_tuser;
                    if (s_axis_tlast)
                        tl <= 1'b0;
                end else if (rs) begin
                    if (s_axis_tlast)
                        rs <= 1'b0;
                end else begin
                    // a packet not placed: dropped whole
                    nd       <= !s_axis_tlast;
                    if (!nd)
                        nd_nores <= run;
                    if (!nd && run)
                        cnt_drop_nores <= 1'b1;
                    if ((nd ? nd_nores : run) && run)
                        cnt_nores_cycle <= 1'b1;
                end
            end else if (no_res && run && s_axis_tvalid && !cfg_drain) begin
                cnt_nores_cycle <= 1'b1;            // held for want of resources
            end
        end
    end

    axidmaz_fifo #(.WIDTH(35), .DEPTH_LOG2(PKT_LOG2)) u_info (
        .clk(clk), .rst_n(rst_n), .push(i_push),
        .din({cut_ip || cut_tl, i_trunc, i_bad, i_seen}), .full(i_full),
        .pop(inf_valid && inf_ready), .dout({inf_cut, inf_trunc, inf_bad, inf_seen}),
        .dout_valid(inf_valid));

    // ------------------------------------------------------------------
    // Packer
    // ------------------------------------------------------------------
    wire          k_valid, k_ready;
    wire [DW-1:0] k_data;
    wire [39:0]   k_beat;
    wire          k_drop_valid, k_dropping, k_resync;
    wire [39:0]   k_drop_data;

    axidmaz_pkt_in #(.ST_LOG2(ST_LOG2), .DW_LOG2(DW_LOG2), .RX_OFFSET(RX_OFFSET)) u_pack (
        .clk(clk), .rst_n(rst_n),
        .s_axis_tvalid(p_valid), .s_axis_tready(p_ready), .s_axis_tdata(s_axis_tdata),
        .s_axis_tkeep(p_keep), .s_axis_tlast(p_last), .s_axis_tuser(p_user),
        .rx_offset(cfg_rx_offset), .flush(1'b0), .src_partial(1'b0), .accept_drop(1'b0),
        .src_valid(k_valid), .src_ready(k_ready), .src_data(k_data), .src_beat(k_beat),
        .src_drop(1'b0),
        .drop_valid(k_drop_valid), .drop_ready(1'b1), .drop_data(k_drop_data),
        .dropping(k_dropping), .resync(k_resync));

    // ------------------------------------------------------------------
    // Byte FIFO and END positions
    // ------------------------------------------------------------------
    reg  [BUF_LOG2:0] f_cnt;
    wire              f_full = f_cnt[BUF_LOG2];
    wire              f_push = k_valid && !f_full;
    wire [6:0]        k_nb   = k_beat[AXDZ_MV_BEAT_NBYTES_LSB +: 7];
    wire              k_end  = k_beat[AXDZ_MV_BEAT_END_LSB];
    wire              k_err  = k_beat[AXDZ_MV_BEAT_ERR_LSB];
    wire [POS_W-1:0]  pos_n  = push_pos + {{(POS_W - 7){1'b0}}, k_nb};
    assign k_ready = !f_full;

    wire          q_valid, raw_valid, raw_pop;
    wire [FW-1:0] q_word, raw_word;
    wire          q_end = q_word[DW + 7];
    wire          f_pop = q_valid && (drain || skip || src_ready);
    assign skip_end     = skip && q_valid && q_end;
    wire          e_full, f_full_q;

    axidmaz_fifo #(.WIDTH(FW), .DEPTH_LOG2(BUF_LOG2)) u_beats (
        .clk(clk), .rst_n(rst_n), .push(f_push), .din({k_err, k_end, k_nb, k_data}), .full(f_full_q),
        .pop(raw_pop), .dout(raw_word), .dout_valid(raw_valid));

    generate
        if (REG_BEATS != 0) begin : g_beat_pipe
            // Keep the FIFO and its output register in the same
            // occupancy count. Skip and drain consume the same head
            // beat as the mover, so they also see the registered data.
            reg valid;
            reg [FW-1:0] word;
            wire free = !valid || f_pop;
            assign raw_pop = raw_valid && free;
            assign q_valid = valid;
            assign q_word = word;
            always @(posedge clk) begin
                if (!rst_n)
                    valid <= 1'b0;
                else if (free)
                    valid <= raw_valid;
                if (raw_pop)
                    word <= raw_word;
            end
        end else begin : g_beat_direct
            assign raw_pop = f_pop;
            assign q_valid = raw_valid;
            assign q_word = raw_word;
        end
    endgenerate

    axidmaz_fifo #(.WIDTH(POS_W + 1), .DEPTH_LOG2(PKT_LOG2)) u_ends (
        .clk(clk), .rst_n(rst_n), .push(f_push && k_end), .din({k_nb == 7'd0, pos_n}), .full(e_full),
        .pop(end_valid && end_ready), .dout({end_empty, end_pos}), .dout_valid(end_valid));

    // packets between the packer's input and the FIFO (TLAST taken, END not pushed)
    reg [2:0] in_pack;
    always @(posedge clk) begin
        if (!rst_n) begin
            push_pos <= {POS_W{1'b0}};
            f_cnt    <= {(BUF_LOG2 + 1){1'b0}};
            in_pack  <= 3'd0;
        end else begin
            if (f_push)
                push_pos <= pos_n;
            f_cnt   <= f_cnt + {{BUF_LOG2{1'b0}}, f_push} - {{BUF_LOG2{1'b0}}, f_pop};
            in_pack <= in_pack + {2'd0, p_take && p_last} - {2'd0, f_push && k_end};
        end
    end

    // The mover takes stream beats only for an outstanding payload
    // command, and skip has none: pay_out (a register) stands for !skip
    // here, keeping skip's logic out of the mover's path.
    assign src_valid = q_valid && !drain && pay_out;
    assign src_data  = q_word[DW-1:0];
    assign src_beat  = ({33'd0, q_word[DW +: 7]} << AXDZ_MV_BEAT_NBYTES_LSB)
                     | ({39'd0, q_word[DW + 7]}  << AXDZ_MV_BEAT_END_LSB)
                     | ({39'd0, q_word[DW + 8]}  << AXDZ_MV_BEAT_ERR_LSB);

    assign resync    = rs;
    assign in_packet = !idle;
    assign buf_empty = !ip && in_pack == 3'd0 && f_cnt == {(BUF_LOG2 + 1){1'b0}};
    assign busy   = ip || tl || in_pack != 3'd0 || f_cnt != {(BUF_LOG2 + 1){1'b0}};

    wire unused = &{1'b0, room32, k_put32, adm_budget, f_full_q, k_drop_valid, k_drop_data, k_dropping, k_resync, DWB[0]};

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && i_push && i_full)
            $error("rx_port: packet record with the info FIFO full (adm_room broken)");
        if (rst_n && f_push && k_end && e_full)
            $error("rx_port: END position with its FIFO full (adm_room broken)");
        if (rst_n && adm_take && !adm_room)
            $error("rx_port: admission without room");
    end
    generate if (BB < 32) begin : g_room_chk
        always @(posedge clk)
            if (rst_n && adm_take && {32'd0, adm_space} > BMAX64)
                $error("rx_port: room beyond the budget bound");
    end endgenerate
`endif

endmodule
