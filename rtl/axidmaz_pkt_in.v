// axidmaZero - packet input port: AXI4-Stream to write mover source beats
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The input side of a packet stream adapter (docs/movers.md section 11),
// one per PKT_RX queue:
//
//   s_axis -> packer (A) -> hold (H) -> output beat (O) -> write mover source
//                                                      \-> drop (TRUNC tail, resync)
//
// Packer: stream beats (contiguous TKEEP from lane 0, partial only with
// TLAST) fill a DW-wide word, from byte rx_offset in a segment's first
// word, whose bytes below the offset are zero. A word that fills inside a
// segment waits in H for the next stream beat, so that a TLAST beat with
// no valid bytes folds its END and ERR onto it (the adapter holds one
// beat). A segment with no bytes becomes one END beat holding only the
// offset. ERR goes on the word that holds the flagged stream beat. The
// packer takes one stream beat per clock; when a segment's last word is
// still filling behind a held word, it waits one clock.
//
// Drops: the write mover's src_drop on a handshake starts a TRUNC drop of
// the rest of the segment; the queue's flush starts resynchronisation when
// the mover stopped inside a segment. Either way the port gives the mover
// no beat until the END beat has been dropped, and takes dropped beats
// only while accept_drop is set (abi.md section 12: RUNNING, or DRAIN);
// otherwise the stream is held. A TRUNC drop sends one drop report at its
// END beat, or at once with FLUSHED when flush comes first, after which
// the port keeps dropping as a resynchronisation. SEG_BYTES counts every
// byte of the segment that left the packer, consumed or dropped, RX offset
// excluded, saturating; ERR covers the same beats. Resynchronisation and
// buffered input are cleared only by rst_n (GLOBAL_CTRL.RESET).

`timescale 1ns/1ps

module axidmaz_pkt_in #(
    parameter integer ST_LOG2   = 0,       // stream bytes, log2 (ST_BYTES_LOG2)
    parameter integer DW_LOG2   = 3,       // mover bus bytes, log2
    parameter integer RX_OFFSET = 0,       // CAPS0.RX_OFFSET built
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

    // queue controls
    input  wire [6:0]            rx_offset,     // Q_CFG.RX_OFFSET bytes, used with RX_OFFSET
    input  wire                  flush,
    input  wire                  src_partial,   // DRE consumed part of the held source beat
    input  wire                  accept_drop,   // dropped beats are taken, else held

    // write mover source port (movers.md section 3)
    output wire                  src_valid,
    input  wire                  src_ready,
    output wire [DW-1:0]         src_data,
    output wire [39:0]           src_beat,
    input  wire                  src_drop,

    // drop reports (movers.md section 5)
    output wire                  drop_valid,
    input  wire                  drop_ready,
    output wire [39:0]           drop_data,

    // status: dropping a segment tail; resynchronising (Q_STATUS.RESYNC)
    output wire                  dropping,
    output wire                  resync
);

`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer DWB   = 1 << DW_LOG2;
    localparam integer SLOTS = DWB / STB;
    localparam [31:0]  DWB32 = DWB;
    localparam [6:0]   DWB7  = DWB32[6:0];
    localparam [31:0]  STB32 = STB;
    localparam [6:0]   STB7  = STB32[6:0];

    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6 (32..512-bit bus)")
        `AXDZ_CHECK(bad_st, ST_LOG2 < 0 || ST_LOG2 > DW_LOG2, "ST_LOG2 must be 0..DW_LOG2 (stream not wider than the bus)")
        `AXDZ_CHECK(bad_off, RX_OFFSET != 0 && ST_LOG2 > 1, "RX_OFFSET needs an 8- or 16-bit stream (abi.md CAPS0.RX_OFFSET)")
        `AXDZ_CHECK(bad_words, AXDZ_MV_BEAT_WIDTH != 40 || AXDZ_MV_DROP_WIDTH != 40, "mover word widths changed: update the ports")
    endgenerate

    wire [6:0] off = (RX_OFFSET != 0) ? rx_offset : 7'd0;

    // ------------------------------------------------------------------
    // Stream beat: valid bytes from the contiguous TKEEP
    // ------------------------------------------------------------------
    reg [6:0] t_k;
    integer ki;
    always @(*) begin
        t_k = 7'd0;
        for (ki = 0; ki < STB; ki = ki + 1)
            if (s_axis_tkeep[ki])
                t_k = ki[6:0] + 7'd1;
    end
    wire t_empty_last = s_axis_tlast && t_k == 7'd0;

    // ------------------------------------------------------------------
    // Packer: A (filling), H (full, END not yet known), O (output beat)
    // ------------------------------------------------------------------
    reg  [DW-1:0] h_data, o_data;
    reg           a_new;                // A is at a segment start (empty, offset not placed)
    reg  [6:0]    a_pos, a_pay;         // bytes in A: all, and payload (offset excluded)
    reg  [6:0]    h_pay, o_pay, o_nb;
    reg           a_err, h_err, o_err;
    reg           h_v, o_v, o_end;

    // the output beat is taken by the mover, or by the drop
    reg           drp, owed;            // dropping; a TRUNC drop report is owed
    wire          rep_full;
    wire          o_take = o_v && !rep_full && (drp ? accept_drop : src_ready);
    wire          o_free = !o_v || o_take;

    // the stream beat merged into A
    wire [6:0]    p_pos = a_new ? off : a_pos;
    wire [6:0]    q_pay = (a_new ? 7'd0 : a_pay) + t_k;   // payload bytes with this beat
    wire [6:0]    n_pos = p_pos + t_k;
    wire [DW-1:0] m_data;

    // H leaves with the next stream beat: as an END beat when that beat folds
    wire h_fold = t_empty_last;
    wire h_push = h_v && s_axis_tvalid && o_free;
    // a stream beat is taken unless it must go to O and O is busy; behind
    // H, a TLAST beat with data waits until H has left
    wire take_t = s_axis_tvalid &&
                  (h_v ? (o_free && (h_fold || !s_axis_tlast)) : (!s_axis_tlast || o_free));
    assign s_axis_tready = take_t;

    generate
        if (DW_LOG2 == 6) begin : g_wide_pack
            // A truncated packet can generate TLAST from RX buffer room.
            // The selected slot is still unwritten. It can capture a valid
            // beat before acceptance, because the accepted beat bypasses
            // that register and the word advances only on a handshake.
            genvar slot;
            for (slot = 0; slot < SLOTS; slot = slot + 1) begin : g_slot
                localparam [31:0] POS = slot * STB;
                reg [8*STB-1:0] data;
                wire select_slot = p_pos == POS[6:0];
                wire zero_prefix = RX_OFFSET != 0 && a_new && POS[6:0] < off;
                always @(posedge clk) begin
                    if (!rst_n || zero_prefix)
                        data <= {(8*STB){1'b0}};
                    else if (s_axis_tvalid && select_slot)
                        data <= s_axis_tdata;
                end
                assign m_data[slot*8*STB +: 8*STB] = select_slot ? s_axis_tdata
                                                    : zero_prefix ? {(8*STB){1'b0}} : data;
            end
        end else begin : g_pack
            reg [DW-1:0] a_data, merged;
            integer si;
            always @(*) begin
                merged = a_data;
                for (si = 0; si < SLOTS; si = si + 1)
                    if (si * STB == {25'd0, p_pos})
                        merged[si*8*STB +: 8*STB] = s_axis_tdata;
            end
            assign m_data = merged;
            always @(posedge clk) begin
                if (!rst_n || (take_t && s_axis_tlast))
                    a_data <= {DW{1'b0}};
                else if (take_t && n_pos != DWB7)
                    a_data <= m_data;
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            a_new  <= 1'b1;
            a_pos  <= 7'd0;
            a_pay  <= 7'd0;
            a_err  <= 1'b0;
            h_v    <= 1'b0;
            o_v    <= 1'b0;
        end else begin
            if (o_take)
                o_v <= 1'b0;
            if (h_push) begin
                o_v    <= 1'b1;
                o_data <= h_data;
                o_nb   <= DWB7;
                o_pay  <= h_pay;
                o_err  <= h_err || (h_fold && s_axis_tuser);
                o_end  <= h_fold;
                h_v    <= 1'b0;
            end
            if (take_t) begin
                if (h_v) begin
                    if (h_fold) begin
                        a_new  <= 1'b1;         // folded onto H: A starts the next segment
                    end else if (n_pos == DWB7) begin
                        h_v    <= 1'b1;         // STB = DWB: straight to H again
                        h_data <= m_data;
                        h_pay  <= q_pay;
                        h_err  <= s_axis_tuser;
                    end else begin
                        a_pos  <= n_pos;
                        a_pay  <= q_pay;
                        a_err  <= s_axis_tuser;
                    end
                end else if (s_axis_tlast) begin
                    o_v    <= 1'b1;             // the segment's last word, END
                    o_data <= m_data;
                    o_nb   <= n_pos;
                    o_pay  <= q_pay;
                    o_err  <= (!a_new && a_err) || s_axis_tuser;
                    o_end  <= 1'b1;
                    a_new  <= 1'b1;
                    a_pos  <= 7'd0;
                    a_pay  <= 7'd0;
                    a_err  <= 1'b0;
                end else if (n_pos == DWB7) begin
                    h_v    <= 1'b1;
                    h_data <= m_data;
                    h_pay  <= q_pay;
                    h_err  <= (!a_new && a_err) || s_axis_tuser;
                    a_new  <= 1'b0;
                    a_pos  <= 7'd0;
                    a_pay  <= 7'd0;
                    a_err  <= 1'b0;
                end else begin
                    a_new  <= 1'b0;
                    a_pos  <= n_pos;
                    a_pay  <= q_pay;
                    a_err  <= (!a_new && a_err) || s_axis_tuser;
                end
            end
        end
    end

    // ------------------------------------------------------------------
    // Mover side and drops
    // ------------------------------------------------------------------
    assign src_valid = o_v && !drp && !rep_full;
    assign src_data  = o_data;
    assign src_beat  = ({33'd0, o_nb}  << AXDZ_MV_BEAT_NBYTES_LSB)
                     | ({39'd0, o_end} << AXDZ_MV_BEAT_END_LSB)
                     | ({39'd0, o_err} << AXDZ_MV_BEAT_ERR_LSB);

    reg  [31:0] seg_bytes;              // bytes of the segment that left O, offset excluded
    reg         seg_err, in_seg;        // in_seg: the last beat to leave O was not END
    wire [32:0] seg_n   = {1'b0, seg_bytes} + {26'd0, o_pay};
    wire [31:0] seg_s   = seg_n[32] ? 32'hFFFF_FFFF : seg_n[31:0];
    wire        mv_take = o_take && !drp;
    wire        trunc   = mv_take && src_drop;
    wire        in_nxt  = o_take ? !o_end : in_seg;

    // a drop report: at the END beat of a truncated segment, or early on flush
    wire        rep_end   = o_take && o_end && (trunc || (drp && owed));
    wire        rep_early = drp && owed && flush && !rep_full && !(o_take && o_end);
    wire        rep_push  = rep_end || rep_early;
    wire [33:0] rep_din   = {rep_early,                                 // FLUSHED
                             seg_err || (o_take && o_err),              // ERR
                             o_take ? seg_s : seg_bytes};               // SEG_BYTES

    always @(posedge clk) begin
        if (!rst_n) begin
            drp       <= 1'b0;
            owed      <= 1'b0;
            seg_bytes <= 32'd0;
            seg_err   <= 1'b0;
            in_seg    <= 1'b0;
        end else begin
            if (o_take) begin
                seg_bytes <= o_end ? 32'd0 : seg_s;
                seg_err   <= !o_end && (seg_err || o_err);
                in_seg    <= !o_end;
            end
            if (drp) begin
                if (o_take && o_end) begin
                    drp  <= 1'b0;
                    owed <= 1'b0;
                end else if (rep_early) begin
                    owed <= 1'b0;                               // the port keeps dropping
                end
            end else if (trunc && !o_end) begin
                drp  <= 1'b1;
                owed <= 1'b1;
            end else if (flush && (in_nxt || src_partial)) begin
                drp  <= 1'b1;                                   // resynchronisation
                owed <= 1'b0;
            end
        end
    end

    wire [33:0] rep_q;
    axidmaz_fifo #(.WIDTH(34), .DEPTH_LOG2(1)) u_rep (
        .clk(clk), .rst_n(rst_n), .push(rep_push), .din(rep_din), .full(rep_full),
        .pop(drop_valid && drop_ready), .dout(rep_q), .dout_valid(drop_valid));

    assign drop_data = ({8'd0, rep_q[31:0]} << AXDZ_MV_DROP_SEG_BYTES_LSB)
                     | ({39'd0, rep_q[32]}  << AXDZ_MV_DROP_ERR_LSB)
                     | ({39'd0, rep_q[33]}  << AXDZ_MV_DROP_FLUSHED_LSB);
    assign dropping  = drp;
    assign resync    = drp && !owed;

`ifndef SYNTHESIS
    localparam [STB-1:0] KEEP1 = 1;
    wire [STB-1:0] keep_inc = s_axis_tkeep + KEEP1;     // contiguous from lane 0: 2^k - 1
    always @(posedge clk) begin
        if (rst_n && s_axis_tvalid && s_axis_tready) begin
            if ((s_axis_tkeep & keep_inc) != {STB{1'b0}})
                $error("pkt_in: TKEEP not contiguous from lane 0");
            if (!s_axis_tlast && t_k != STB7)
                $error("pkt_in: partial stream beat without TLAST");
        end
        if (rst_n && RX_OFFSET != 0 && ((rx_offset & (STB7 - 7'd1)) != 7'd0 || rx_offset >= DWB7))
            $error("pkt_in: RX offset must be a multiple of the stream width and below the bus width");
    end
`endif

endmodule
