// axidmaZero - synchronous first-word-fall-through FIFO
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Storage is a plain array written on one port and read synchronously on
// the other; an output register makes the head word visible (first word
// fall through). LUTRAM selects the RAM: 1 distributed, 0 whichever
// synthesis picks, -1 (default) distributed up to 32 words (a shallow,
// wide FIFO would otherwise take block RAMs for a few hundred bits),
// whichever synthesis picks beyond. One push and one pop per clock sustained. A pushed word is
// visible at the output two clocks later when the FIFO was empty.
// Capacity is 2**DEPTH_LOG2 words, at least two. Push when full or pop when empty is a
// caller error (asserted in simulation).

`timescale 1ns/1ps

`include "axidmaz_check.vh"

module axidmaz_fifo #(
    parameter integer WIDTH      = 8,
    parameter integer DEPTH_LOG2 = 4,
    parameter integer LUTRAM     = -1     // 1: distributed RAM, 0: any, -1: distributed up to 32 words
) (
    input  wire                  clk,
    input  wire                  rst_n,

    input  wire                  push,
    input  wire [WIDTH-1:0]      din,
    output wire                  full,

    input  wire                  pop,
    output reg  [WIDTH-1:0]      dout,
    output reg                   dout_valid
);

    localparam integer DEPTH = 1 << DEPTH_LOG2;

    generate
        `AXDZ_CHECK(bad_depth, DEPTH_LOG2 < 1, "axidmaz_fifo: DEPTH_LOG2 must be at least 1")
        `AXDZ_CHECK(bad_width, WIDTH < 1, "axidmaz_fifo: WIDTH must be at least 1")
    endgenerate

    reg [DEPTH_LOG2-1:0] wptr, rptr;
    // Count the output register and the array together. The top bit is
    // the full flag and an internal transfer leaves occupancy unchanged.
    reg [DEPTH_LOG2:0]   occupied;
    assign full = occupied[DEPTH_LOG2];
    wire ram_valid = |occupied[DEPTH_LOG2:1] || (occupied[0] && !dout_valid);
    wire take = ram_valid && (!dout_valid || pop);

    generate
        if (LUTRAM > 0 || (LUTRAM < 0 && DEPTH_LOG2 <= 5)) begin : g_lut
            (* ram_style = "distributed" *) reg [WIDTH-1:0] mem [0:DEPTH-1];
            always @(posedge clk) begin
                if (push)
                    mem[wptr] <= din;
                if (take)
                    dout <= mem[rptr];
            end
        end else begin : g_any
            reg [WIDTH-1:0] mem [0:DEPTH-1];
            always @(posedge clk) begin
                if (push)
                    mem[wptr] <= din;
                if (take)
                    dout <= mem[rptr];
            end
        end
    endgenerate

    always @(posedge clk) begin
        if (!rst_n) begin
            wptr       <= {DEPTH_LOG2{1'b0}};
            rptr       <= {DEPTH_LOG2{1'b0}};
            occupied   <= {(DEPTH_LOG2 + 1){1'b0}};
            dout_valid <= 1'b0;
        end else begin
            if (push)
                wptr <= wptr + 1'b1;
            if (take)
                rptr <= rptr + 1'b1;
            if (push != pop)
                occupied <= occupied + {{DEPTH_LOG2{pop}}, 1'b1};
            if (take)
                dout_valid <= 1'b1;
            else if (pop)
                dout_valid <= 1'b0;
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && push && full)
            $error("axidmaz_fifo: push while full");
        if (rst_n && pop && !dout_valid)
            $error("axidmaz_fifo: pop while empty");
    end
`endif

endmodule
