// axidmaZero - packet output port: read mover beats to AXI4-Stream
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The output side of a packet stream adapter (docs/movers.md section 11),
// one per PKT_TX queue:
//
//   read mover beats -> W (word being sent) -> s_axis pieces
//                    \-> N (next word, so the mover never waits a clock)
//
// Each dense mover beat leaves as ceil(NBYTES / ST) stream beats from lane
// 0, TKEEP contiguous, the last one partial when NBYTES is not a multiple
// of the stream width. TLAST goes on the last stream beat of a beat that
// carries END; TAG and TAG.EOP are not looked at (gathered segments arrive
// joined). TUSER is the beat's ERR on each of its stream beats: without TX
// store-and-forward the data of a failed read still goes out, and a
// downstream frame store may drop on TUSER. The port sends one stream beat
// per clock and takes the next mover beat while sending the last piece.
//
// discard (global reset, movers.md section 9 step 1): the port takes and
// drops every mover beat, whatever the sink does, and offers nothing; the
// beat being sent is dropped too. rst_n resets the stream interface.

`timescale 1ns/1ps

module axidmaz_pkt_out #(
    parameter integer ST_LOG2 = 0,         // stream bytes, log2 (ST_BYTES_LOG2)
    parameter integer DW_LOG2 = 3,         // mover bus bytes, log2
    // derived, do not override
    parameter integer STB     = 1 << ST_LOG2,
    parameter integer DW      = 8 << DW_LOG2
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // read mover output port (movers.md section 3), already selected
    input  wire                  snk_valid,
    output wire                  snk_ready,
    input  wire [DW-1:0]         snk_data,
    input  wire [39:0]           snk_beat,

    input  wire                  discard,

    // AXI4-Stream output (TUSER = the beat came from a failed read)
    output wire                  m_axis_tvalid,
    input  wire                  m_axis_tready,
    output wire [8*STB-1:0]      m_axis_tdata,
    output wire [STB-1:0]        m_axis_tkeep,
    output wire                  m_axis_tlast,
    output wire                  m_axis_tuser
);

`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer DWB    = 1 << DW_LOG2;
    localparam integer SLOTS  = DWB / STB;
    localparam integer SL_W   = (SLOTS > 1) ? $clog2(SLOTS) : 1;
    localparam [31:0]  STB32  = STB;
    localparam [6:0]   STB7   = STB32[6:0];
    localparam [31:0]  DWB32  = DWB;
    localparam [6:0]   DWB7   = DWB32[6:0];

    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6 (32..512-bit bus)")
        `AXDZ_CHECK(bad_st, ST_LOG2 < 0 || ST_LOG2 > DW_LOG2, "ST_LOG2 must be 0..DW_LOG2 (stream not wider than the bus)")
        `AXDZ_CHECK(bad_words, AXDZ_MV_BEAT_WIDTH != 40, "mover word widths changed: update the ports")
    endgenerate

    wire [6:0] k_nb  = snk_beat[AXDZ_MV_BEAT_NBYTES_LSB +: 7];
    wire       k_end = snk_beat[AXDZ_MV_BEAT_END_LSB];
    wire       k_err = snk_beat[AXDZ_MV_BEAT_ERR_LSB];

    // ------------------------------------------------------------------
    // W: the word being sent, piece by piece; N: the next word
    // ------------------------------------------------------------------
    reg  [DW-1:0]  w_data, n_data;
    reg  [6:0]     w_left, n_nb;        // bytes not yet sent; next word's bytes
    reg  [SL_W-1:0] w_slot;             // piece being sent
    reg            w_v, w_end, w_err;
    reg            n_v, n_end, n_err;

    wire           w_last = w_left <= STB7;                     // the word's last piece
    wire           p_take = w_v && (m_axis_tready || discard);
    wire           w_free = !w_v || (p_take && w_last);
    assign         snk_ready = !n_v;                            // registered: N is a skid slot

    wire           k_take = snk_valid && snk_ready;

    always @(posedge clk) begin
        if (!rst_n) begin
            w_v <= 1'b0;
            n_v <= 1'b0;
        end else begin
            if (p_take && !w_last) begin
                w_left <= w_left - STB7;                        // the next piece
                w_slot <= w_slot + 1'b1;
            end
            if (w_free) begin
                // W takes N, else the mover beat straight away
                w_v    <= n_v || k_take;
                w_data <= n_v ? n_data : snk_data;
                w_left <= n_v ? n_nb   : k_nb;
                w_end  <= n_v ? n_end  : k_end;
                w_err  <= n_v ? n_err  : k_err;
                w_slot <= {SL_W{1'b0}};
                n_v    <= 1'b0;                                 // no take while N is full
            end else if (k_take) begin
                n_v    <= 1'b1;                                 // W busy: the beat waits in N
                n_data <= snk_data;
                n_nb   <= k_nb;
                n_end  <= k_end;
                n_err  <= k_err;
            end
        end
    end

    // ------------------------------------------------------------------
    // Stream beat
    // ------------------------------------------------------------------
    reg [8*STB-1:0] p_data;
    integer si;
    always @(*) begin
        p_data = w_data[8*STB-1:0];
        for (si = 0; si < SLOTS; si = si + 1)
            if (w_slot == si[SL_W-1:0])
                p_data = w_data[si*8*STB +: 8*STB];
    end

    reg [STB-1:0] p_keep;
    integer ki;
    always @(*) begin
        for (ki = 0; ki < STB; ki = ki + 1)
            p_keep[ki] = w_left > ki[6:0];
    end

    assign m_axis_tvalid = w_v && !discard;
    assign m_axis_tdata  = p_data;
    assign m_axis_tkeep  = p_keep;
    assign m_axis_tlast  = w_end && w_last;
    assign m_axis_tuser  = w_err;

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && k_take && (k_nb == 7'd0 || k_nb > DWB7 || (!k_end && k_nb != DWB7)))
            $error("pkt_out: mover beat not dense (NBYTES %0d, END %0d)", k_nb, k_end);
    end
`endif

endmodule
