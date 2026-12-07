// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// axidmaZero - shared storage of validated packet SQ entries
// SPDX-License-Identifier: Apache-2.0

`timescale 1ns/1ps

module axidmaz_sq_store #(
    parameter integer DEPTH_LOG2 = 4
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [1:0]   push,
    input  wire [138:0] din,     // {class, flags, metadata, cookie, length, address}
    output wire [1:0]   full,
    input  wire [1:0]   pop,
    output wire [1:0]   valid,
    output wire [277:0] dout
);

    localparam integer DEPTH = 1 << DEPTH_LOG2;
    reg [DEPTH_LOG2-1:0] wr_ptr [0:1];
    reg [DEPTH_LOG2-1:0] rd_ptr [0:1];
    reg [DEPTH_LOG2:0] occupied [0:1];
    reg [DEPTH_LOG2:0] unread [0:1];
    reg [138:0] head [0:1];
    reg [1:0] head_valid;
    reg       returning, return_rx, prefer_rx;
    wire [1:0] arrival = {2{returning}} & {return_rx, !return_rx};
    wire [1:0] refill;
    wire       read_go = |refill;
    wire       read_rx = refill[1] && (prefer_rx || !refill[0]);
    wire [1:0] grant = {2{read_go}} & {read_rx, !read_rx};
    wire [DEPTH_LOG2:0] wr_addr = {push[1], wr_ptr[push[1]]};
    wire [DEPTH_LOG2:0] rd_addr = {read_rx, rd_ptr[read_rx]};

    // The staging heads let the two schedulers consume concurrently.
    // Their rings occupy separate halves of one 64-bit, two-port RAM.
    // Keep the remaining fields in a narrow companion RAM so this store
    // needs only one wide block RAM rather than a nearly empty second one.
    (* ram_style = "block" *) reg [63:0] payload [0:2*DEPTH-1];
    (* ram_style = "distributed" *) reg [74:0] side [0:2*DEPTH-1];
    reg [63:0] mem_payload;
    reg [74:0] mem_side;
    wire [138:0] mem_out = {mem_side[74:32], mem_payload[63:32], mem_side[31:0], mem_payload[31:0]};

    always @(posedge clk) begin
        if (|push) begin
            payload[wr_addr] <= {din[95:64], din[31:0]};
            side[wr_addr] <= {din[138:96], din[63:32]};
        end
        if (read_go) begin
            mem_payload <= payload[rd_addr];
            mem_side <= side[rd_addr];
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            returning <= 1'b0;
            return_rx <= 1'b0;
            prefer_rx <= 1'b0;
        end else begin
            returning <= read_go;
            if (read_go) begin
                return_rx <= read_rx;
                prefer_rx <= !read_rx;
            end
        end
    end

    genvar q;
    generate for (q = 0; q < 2; q = q + 1) begin : g_queue
        assign full[q] = occupied[q][DEPTH_LOG2];
        assign valid[q] = head_valid[q] || arrival[q];
        assign dout[139*q +: 139] = arrival[q] ? mem_out : head[q];
        assign refill[q] = unread[q] != 0 && (!valid[q] || pop[q]);

        always @(posedge clk) begin
            if (!rst_n) begin
                wr_ptr[q] <= {DEPTH_LOG2{1'b0}};
                rd_ptr[q] <= {DEPTH_LOG2{1'b0}};
                occupied[q] <= {(DEPTH_LOG2+1){1'b0}};
                unread[q] <= {(DEPTH_LOG2+1){1'b0}};
                head_valid[q] <= 1'b0;
            end else begin
                if (push[q])
                    wr_ptr[q] <= wr_ptr[q] + 1'b1;
                if (grant[q])
                    rd_ptr[q] <= rd_ptr[q] + 1'b1;
                if (push[q] != pop[q])
                    occupied[q] <= occupied[q] + {{DEPTH_LOG2{pop[q]}}, 1'b1};
                if (push[q] != grant[q])
                    unread[q] <= unread[q] + {{DEPTH_LOG2{grant[q]}}, 1'b1};
                if (pop[q] || arrival[q])
                    head_valid[q] <= arrival[q] && !pop[q];
            end
            if (arrival[q] && !pop[q])
                head[q] <= mem_out;
        end

`ifndef SYNTHESIS
        always @(posedge clk) if (rst_n) begin
            if ((push[q] && full[q]) || (pop[q] && !valid[q]))
                $error("sq_store: overflow or underflow");
            if (arrival[q] && head_valid[q])
                $error("sq_store: refill would overwrite the queue head");
        end
`endif
    end endgenerate

`ifndef SYNTHESIS
    always @(posedge clk) if (rst_n && (&push))
        $error("sq_store: more than one validation result per clock");
`endif
endmodule
