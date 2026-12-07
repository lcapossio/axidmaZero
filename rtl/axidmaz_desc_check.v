// axidmaZero - packet SQ entry validation
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Validates packet SQ entries in SQ order (docs/abi.md section 9,
// "Validation, in order"; the model's desc.validate_pkt_sq), one entry per
// clock, two clocks of latency, no backpressure. The first failing rule
// decides the class:
//
//   1. reserved CONTROL bits, a wrong opcode, LENGTH = 0: DESC_MALFORMED
//   2. TX: DST_ADDR != 0; RX: SRC_ADDR, METADATA, SOP or EOP set, or
//      LENGTH <= RX_OFFSET: DESC_MALFORMED
//   3. address + LENGTH beyond P_ADDR_BITS: BOUNDS
//   4. without DRE, an address off the memory width, or a LENGTH off it in
//      a TX entry without EOP or an RX entry of a SPILL queue; a TX LENGTH
//      above MAX_LEN: DESC_UNSUPPORTED
//   5. TX gather: without gather every entry needs SOP and EOP
//      (DESC_UNSUPPORTED); a continuation without an open packet or SOP
//      inside one, or METADATA differing from the SOP entry's
//      (DESC_MALFORMED); a segment count reaching min(MAX_GATHER, SQ
//      entries, CQ entries) without EOP, or packet bytes above
//      min(MAX_LEN, MAX_PACKET) (DESC_UNSUPPORTED).
//
// Rules 1 to 4 depend on the entry alone and are evaluated in the first
// clock; rule 5 needs the open-packet state and is evaluated in the
// second. Without gather no packet is ever open (every accepted entry has
// SOP and EOP), so the packet state is not built and rule 5 reduces to
// LENGTH above min(MAX_LEN, MAX_PACKET). A rejected entry leaves the packet state as it was; the fetcher
// halts after it (the classes are faults), so nothing younger is judged.
// clear forgets an open packet: the queue reached QUIESCENT or DISABLED,
// and a packet cut by STOP is never continued (its fetched segments
// complete ABORTED, a later continuation is DESC_MALFORMED).
//
// DRE is the byte shifter actually built in the movers, not merely
// advertised: without it the movers cannot take an unaligned command.
//
// Configuration inputs are constant outside DISABLED; the limits derived
// from them are registered.
//
// out_end marks the end of a unit the scheduler takes whole: a TX entry
// with EOP, any RX entry, or a rejected entry.

`timescale 1ns/1ps

module axidmaz_desc_check #(
    parameter integer   QTYPE         = 0,         // PKT_TX or PKT_RX
    parameter integer   P_ADDR_BITS   = 32,        // payload address width
    parameter integer   MM_BYTES_LOG2 = 3,         // payload width
    parameter [31:0]    MAX_LEN       = 32'd1518,
    parameter integer   MAX_GATHER    = 1,         // 1 = no gather
    parameter integer   RING_LOG2_MAX = 4,
    parameter integer   DRE           = 0,
    parameter integer   META          = 1,         // CAPS0.TX_METADATA: gather segments repeat METADATA
    parameter integer   SPACED_INPUT  = 0,         // at least two clocks between accepted inputs
    parameter integer   SHARED_INPUT  = 0          // direction varies, active address in SRC_ADDR
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         clear,                     // forget an open packet

    input  wire [31:0]  cfg_max_packet,            // 0 = MAX_LEN
    input  wire [4:0]   cfg_sq_log2,
    input  wire [4:0]   cfg_cq_log2,
    input  wire         cfg_rx_spill,              // RX_POLICY = SPILL
    input  wire [2:0]   cfg_rx_offset,

    input  wire         in_valid,
    input  wire         in_rx,
    input  wire [255:0] in_entry,

    output reg          out_valid,
    output reg          out_rx,
    output wire [255:0] out_entry,
    output reg  [7:0]   out_class,
    output reg          out_end
);

`include "axidmazero_abi.vh"
`include "axidmaz_check.vh"

    localparam [31:0] QT_TX  = {28'd0, AXDZ_QTYPE_PKT_TX};
    localparam [31:0] QT_RX  = {28'd0, AXDZ_QTYPE_PKT_RX};
    localparam        IS_TX  = (QTYPE == QT_TX);
    localparam        GATHER = MAX_GATHER > 1;
    localparam [31:0] MMB_M1 = (32'd1 << MM_BYTES_LOG2) - 32'd1;
    localparam [31:0] MG32   = MAX_GATHER;
    localparam [7:0]  MAXG   = MG32[7:0];
    localparam integer PA   = P_ADDR_BITS;
    localparam integer LW   = (MAX_LEN > 0) ? $clog2({1'b0, MAX_LEN} + 33'd1) : 1;

    generate
        `AXDZ_CHECK(bad_qtype, QTYPE != QT_TX && QTYPE != QT_RX, "QTYPE must be PKT_TX or PKT_RX")
        `AXDZ_CHECK(bad_paddr, P_ADDR_BITS < 32 || P_ADDR_BITS > 64, "P_ADDR_BITS must be 32..64")
        `AXDZ_CHECK(bad_mm, MM_BYTES_LOG2 < 2 || MM_BYTES_LOG2 > 6, "MM_BYTES_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_len, MAX_LEN == 0, "MAX_LEN must be 1..2^32-1")
        `AXDZ_CHECK(bad_gather, MAX_GATHER < 1 || MAX_GATHER > 255, "MAX_GATHER must be 1..255")
        `AXDZ_CHECK(bad_ring, RING_LOG2_MAX < AXDZ_RING_LOG2_MIN || RING_LOG2_MAX > AXDZ_RING_LOG2_MAX, "RING_LOG2_MAX must be 4..16")
        `AXDZ_CHECK(bad_dre, DRE != 0 && DRE != 1, "DRE must be 0 or 1")
    endgenerate

    // ------------------------------------------------------------------
    // Entry fields
    // ------------------------------------------------------------------
    wire [63:0] e_src  = in_entry[AXDZ_PKT_SQ_SRC_ADDR_OFF*8 +: 64];
    wire [63:0] e_dst  = in_entry[AXDZ_PKT_SQ_DST_ADDR_OFF*8 +: 64];
    wire [31:0] e_len  = in_entry[AXDZ_PKT_SQ_LENGTH_OFF*8 +: 32];
    wire [31:0] e_ctrl = in_entry[AXDZ_PKT_SQ_CONTROL_OFF*8 +: 32];
    wire [31:0] e_meta = in_entry[AXDZ_PKT_SQ_METADATA_OFF*8 +: 32];
    wire        e_sop  = e_ctrl[AXDZ_PKT_SQ_CONTROL_SOP_LSB];
    wire        e_eop  = e_ctrl[AXDZ_PKT_SQ_CONTROL_EOP_LSB];
    wire        e_tx   = SHARED_INPUT != 0 ? !in_rx : IS_TX;
    // The shared assembler places the active address and the opposite
    // address's zero-test in a common layout for both directions.
    wire [63:0] e_addr = (SHARED_INPUT != 0 || IS_TX) ? e_src : e_dst;
    wire [63:0] e_other = (SHARED_INPUT != 0 || IS_TX) ? e_dst : e_src;

    // ------------------------------------------------------------------
    // Clock 1: rules 1 to 4, and the no-gather part of rule 5
    // ------------------------------------------------------------------
    wire mal1 = (e_ctrl & AXDZ_PKT_SQ_CONTROL_RESERVED) != 32'd0
             || e_ctrl[AXDZ_PKT_SQ_CONTROL_OPCODE_LSB +: AXDZ_PKT_SQ_CONTROL_OPCODE_WIDTH] != AXDZ_OPCODE_PKT
             || e_len == 32'd0;
    wire mal2 = e_other != 64'd0 ||
                (!e_tx && (e_meta != 32'd0 || e_sop || e_eop || e_len <= {29'd0, cfg_rx_offset}));

    // address .. address + LENGTH - 1 inside PA bits (LENGTH >= 1 here):
    // no address bit at or above PA, and the sum of the low part and
    // LENGTH at most 2^PA
    wire [64:0] lo_sum   = {1'b0, (PA == 64) ? e_addr : (e_addr & ((64'd1 << PA) - 64'd1))} + {33'd0, e_len};
    wire        hi_zero  = (PA == 64) || ((e_addr >> PA) == 64'd0);
    wire        lo_carry = lo_sum[PA];
    wire        lo_rest  = (lo_sum & ((65'd1 << PA) - 65'd1)) != 65'd0;
    wire        bounds   = !hi_zero || (lo_carry && lo_rest);

    // LENGTH above MAX_LEN (TX); none can be at MAX_LEN = 2^32-1, where the
    // compare is left out (Verilator 5.020 flags it as constant, CMPCONST)
    wire        len_over;
    generate
        if ((SHARED_INPUT != 0 || IS_TX) && MAX_LEN != 32'hFFFF_FFFF) begin : g_len_over
            assign len_over = e_tx && e_len > MAX_LEN;
        end else begin : g_no_len_over
            assign len_over = 1'b0;
        end
    endgenerate

    wire        cont     = e_tx ? !e_eop : cfg_rx_spill;
    wire        unsup4   = (DRE == 0 && ((e_addr[31:0] & MMB_M1) != 32'd0 || (cont && (e_len & MMB_M1) != 32'd0)))
                        || len_over;
    wire        unsup5a  = e_tx && !GATHER && !(e_sop && e_eop);

    reg         s_valid;
    reg         s_rx;
    reg [255:0] s_entry;
    reg [7:0]   s_class;                // NONE: rule 5 decides
    reg         s_sop, s_eop;
    reg [LW-1:0] s_len;
    reg [31:0]   s_meta;

    generate
        if (SPACED_INPUT != 0) begin : g_reuse_entry
            // The first-stage entry remains valid through the second-stage
            // result's sampling edge when inputs are at least two clocks apart.
            assign out_entry = s_entry;
        end else begin : g_copy_entry
            reg [255:0] entry_q;
            always @(posedge clk)
                if (s_valid)
                    entry_q <= s_entry;
            assign out_entry = entry_q;
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            s_valid <= 1'b0;
        end else begin
            s_valid <= in_valid;
        end
        if (in_valid) begin
            s_rx    <= !e_tx;
            s_entry <= in_entry;
            s_class <= mal1 || mal2 ? AXDZ_ERRCLASS_DESC_MALFORMED
                     : bounds        ? AXDZ_ERRCLASS_BOUNDS
                     : unsup4 || unsup5a ? AXDZ_ERRCLASS_DESC_UNSUPPORTED
                     : AXDZ_ERRCLASS_NONE;
            s_sop   <= e_sop;
            s_eop   <= e_eop;
            // The full-width check above rejects LENGTH > MAX_LEN before
            // the second stage uses these low bits to budget packet bytes.
            s_len   <= e_len[LW-1:0];
            s_meta  <= e_meta;
        end
    end

    // ------------------------------------------------------------------
    // Limits from the configuration (constant outside DISABLED)
    // ------------------------------------------------------------------
    reg [LW-1:0] limit;                 // min(MAX_LEN, MAX_PACKET)
    reg [7:0]  seg_limit;               // min(MAX_GATHER, SQ entries, CQ entries)
    wire [16:0] sq_n = 17'd1 << cfg_sq_log2;
    wire [16:0] cq_n = 17'd1 << cfg_cq_log2;
    always @(posedge clk) begin
        limit     <= (cfg_max_packet != 32'd0 && cfg_max_packet < MAX_LEN)
                   ? cfg_max_packet[LW-1:0] : MAX_LEN[LW-1:0];
        seg_limit <= ({9'd0, MAXG} <= sq_n && {9'd0, MAXG} <= cq_n) ? MAXG
                   : (sq_n <= cq_n) ? sq_n[7:0] : cq_n[7:0];
    end

    // ------------------------------------------------------------------
    // Clock 2: rule 5 against the open packet
    // ------------------------------------------------------------------
    reg         in_pkt;                 // a packet is open (SOP seen, no EOP yet)
    reg [7:0]   segs;                   // its segments so far
    reg [LW-1:0] room;                  // bytes it may still take
    reg [31:0]  g_meta;                 // its METADATA

    wire [7:0]  segs_n  = s_sop ? 8'd1 : segs + 8'd1;
    wire [LW:0] room_n  = {1'b0, (s_sop || !GATHER) ? limit : room} - {1'b0, s_len};
    wire [7:0]  cls5    = (GATHER && in_pkt == s_sop)            ? AXDZ_ERRCLASS_DESC_MALFORMED
                        : (GATHER && META != 0 && !s_sop && s_meta != g_meta) ? AXDZ_ERRCLASS_DESC_MALFORMED
                        : (GATHER && segs_n == seg_limit && !s_eop) ? AXDZ_ERRCLASS_DESC_UNSUPPORTED
                        : room_n[LW]                             ? AXDZ_ERRCLASS_DESC_UNSUPPORTED
                        : AXDZ_ERRCLASS_NONE;
    wire        s_tx    = SHARED_INPUT != 0 ? !s_rx : IS_TX;
    wire [7:0]  cls     = (s_class != AXDZ_ERRCLASS_NONE || !s_tx) ? s_class : cls5;
    wire        accept  = s_valid && s_tx && cls == AXDZ_ERRCLASS_NONE;

    always @(posedge clk) begin
        if (!rst_n) begin
            out_valid <= 1'b0;
            in_pkt    <= 1'b0;
            segs      <= 8'd0;
            room      <= {LW{1'b0}};
            g_meta    <= 32'd0;
        end else begin
            out_valid <= s_valid;
            if (accept && GATHER) begin
                in_pkt <= !s_eop;
                segs   <= segs_n;
                room   <= room_n[LW-1:0];
                if (s_sop && META != 0)
                    g_meta <= s_meta;
            end
            if (clear)
                in_pkt <= 1'b0;
        end
        if (s_valid) begin
            out_rx    <= s_rx;
            out_class <= cls;
            // without gather a TX entry lacking SOP or EOP is rejected
            out_end   <= !s_tx || !GATHER || s_eop || cls != AXDZ_ERRCLASS_NONE;
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && clear && ((in_valid && (SHARED_INPUT == 0 || e_tx)) ||
                              (s_valid && (SHARED_INPUT == 0 || s_tx))))
            $error("desc_check: clear with an entry in flight");
        if (rst_n && SPACED_INPUT != 0 && in_valid && s_valid)
            $error("desc_check: adjacent inputs in spaced mode");
    end
`endif

endmodule
