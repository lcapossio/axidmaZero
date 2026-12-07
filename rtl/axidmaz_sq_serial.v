// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// axidmaZero - shared packet SQ assembly on the serial descriptor bus
// SPDX-License-Identifier: Apache-2.0

`timescale 1ns/1ps

module axidmaz_sq_serial #(
    parameter [31:0] MAX_LEN       = 32'd1518,
    parameter integer MAX_GATHER   = 16,
    parameter integer RING_LOG2_MAX = 10,
    parameter integer DRE          = 0,
    parameter integer META         = 0
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire         beat_valid,
    input  wire         beat_rx,
    input  wire [31:0]  beat_data,
    input  wire         beat_error,
    output wire [1:0]   arrive,
    output wire         entry_error,
    input  wire [1:0]   check_request,
    input  wire         tx_clear,
    input  wire [31:0]  tx_max_packet,
    input  wire [4:0]   tx_sq_log2,
    input  wire [4:0]   tx_cq_log2,
    input  wire         rx_spill,
    input  wire [2:0]   rx_offset,
    output wire [1:0]   checked_valid,
    output wire [255:0] checked_entry,
    output wire [7:0]   checked_class,
    output wire         checked_end
);

`include "axidmazero_abi.vh"

    reg [2:0] word_index;
    reg       error_seen;
    reg [31:0] addr, length, cookie, control;
    reg       high_nonzero, other_nonzero;

    // Commands contain whole 32-byte entries, including at 4 KiB splits.
    // Only one queue can deliver a beat. Keep consuming a failed entry
    // so its owner can retire its AXI obligation and report the error.
    wire last_word = word_index == 3'd7;
    assign arrive = {2{beat_valid && last_word}} & {beat_rx, !beat_rx};
    assign entry_error = error_seen || beat_error;

    // Use the same address register for SRC on TX and DST on RX.
    // Validation needs only a nonzero flag for each forbidden address.
    wire [255:0] entry = {beat_data, control, cookie, length,
                          63'd0, other_nonzero, 31'd0, high_nonzero, addr};

    always @(posedge clk) begin
        if (!rst_n) begin
            word_index <= 3'd0;
            error_seen <= 1'b0;
        end else if (beat_valid) begin
            word_index <= word_index + 1'b1;
            error_seen <= !last_word && entry_error;
            case (word_index)
                3'd0, 3'd2: begin
                    if (word_index[1] == beat_rx)
                        addr <= beat_data;
                    else
                        other_nonzero <= |beat_data;
                end
                3'd1, 3'd3: begin
                    if (word_index[1] == beat_rx)
                        high_nonzero <= |beat_data;
                    else
                        other_nonzero <= other_nonzero || (|beat_data);
                end
                3'd4: length <= beat_data;
                3'd5: cookie <= beat_data;
                3'd6: control <= (beat_data & ~AXDZ_PKT_SQ_CONTROL_RESERVED)
                                 | ((|(beat_data & AXDZ_PKT_SQ_CONTROL_RESERVED)) ? 32'h10 : 32'd0);
                default: ;
            endcase
        end
    end

    wire valid, owner_rx;
    assign checked_valid = {2{valid}} & {owner_rx, !owner_rx};

    axidmaz_desc_check #(
        .QTYPE({28'd0, AXDZ_QTYPE_PKT_TX}), .P_ADDR_BITS(32), .MM_BYTES_LOG2(2),
        .MAX_LEN(MAX_LEN), .MAX_GATHER(MAX_GATHER), .RING_LOG2_MAX(RING_LOG2_MAX),
        .DRE(DRE), .META(META), .SPACED_INPUT(1), .SHARED_INPUT(1)
    ) u_check (
        .clk(clk), .rst_n(rst_n), .clear(tx_clear),
        .cfg_max_packet(tx_max_packet), .cfg_sq_log2(tx_sq_log2), .cfg_cq_log2(tx_cq_log2),
        .cfg_rx_spill(rx_spill), .cfg_rx_offset(rx_offset),
        .in_valid(|check_request), .in_rx(beat_rx), .in_entry(entry),
        .out_valid(valid), .out_rx(owner_rx), .out_entry(checked_entry),
        .out_class(checked_class), .out_end(checked_end)
    );

`ifndef SYNTHESIS
    reg entry_owner;
    always @(posedge clk) if (rst_n && beat_valid) begin
        if (word_index == 3'd0)
            entry_owner <= beat_rx;
        else if (entry_owner != beat_rx)
            $error("sq_serial: descriptor beats interleaved across queues");
        if ((check_request & ~arrive) != 2'd0 || (entry_error && |check_request))
            $error("sq_serial: invalid validation request");
    end
`endif
endmodule
