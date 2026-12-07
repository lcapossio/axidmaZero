// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// axidmaZero - aligned descriptor AXI transfers
// SPDX-License-Identifier: Apache-2.0
//
// Internal split-master engine for 32-bit queue memory without windows or
// detailed fault addresses. Every command transfers whole 32-byte records.
// Each direction has an independent instance, with one burst in flight and
// one command owner held through all its bursts. No payload shifter, buffer,
// byte-lane planner or separate owner queue is needed here.

`timescale 1ns/1ps

module axidmaz_q_mover #(
    parameter integer WRITE = 0,
    parameter integer BATCH_LOG2 = 3
) (
    input  wire         clk,
    input  wire         rst_n,

    input  wire [1:0]   cmd_valid,
    output wire [1:0]   cmd_ready,
    input  wire [159:0] cmd_tx,
    input  wire [159:0] cmd_rx,
    output wire [1:0]   res_valid,
    output wire [1:0]   res_resp,
    output wire [1:0]   res_kind,
    output wire         idle,

    output wire [31:0]  axaddr,
    output wire [7:0]   axlen,
    output reg  [3:0]   axcache,
    output reg  [2:0]   axprot,
    output reg  [3:0]   axqos,
    output wire         axvalid,
    input  wire         axready,

    // Select the queue that can transfer data. step is a data handshake.
    output wire [1:0]   lane,
    input  wire         step,
    output wire         last,
    output wire [3:0]   word_index,  // low three bits index a 32-byte record
    output wire         command_last,
    input  wire [1:0]   rresp,
    input  wire         rlast,
    input  wire         bvalid,
    output wire         bready,
    input  wire [1:0]   bresp
);

`include "axidmazero_mover.vh"

    localparam integer CW = (BATCH_LOG2 > 0) ? BATCH_LOG2 + 1 : 2;

    reg active, addr_pending, data_pending;
    reg owner, next_rx;
    reg [26:0] addr;
    reg [CW-1:0] remaining;
    reg burst_two;
    reg [3:0] beats_left;
    reg result;
    reg [1:0] resp, kind;

    wire pick_rx = cmd_valid[1] && (next_rx || !cmd_valid[0]);
    wire [159:0] cmd = pick_rx ? cmd_rx : cmd_tx;
    wire accept = !active && |cmd_valid;
    wire [26:0] cmd_addr = cmd[AXDZ_MV_CMD_ADDR_LSB + 5 +: 27];
    wire [CW-1:0] cmd_n = cmd[AXDZ_MV_CMD_LEN_LSB + 5 +: CW];
    wire first_two = cmd_n > 1 && cmd_addr[6:0] != 7'h7f;
    wire [1:0] burst_n = {burst_two, !burst_two};
    wire [CW-1:0] step_n = {{(CW-2){1'b0}}, burst_n};
    wire [CW-1:0] left_n = remaining - step_n;
    wire [26:0] addr_n = addr + {25'd0, burst_n};
    wire next_two = left_n > 1 && addr_n[6:0] != 7'h7f;

    wire data_live = active && data_pending && ((WRITE != 0) || !addr_pending);
    wire data_end = step && last;
    wire burst_end = (WRITE != 0) ? bvalid && bready : data_end;

    assign cmd_ready = {2{accept}} & {pick_rx, !pick_rx};
    assign res_valid = {2{result}} & {owner, !owner};
    assign res_resp = resp;
    assign res_kind = kind;
    assign idle = !active && !result;

    assign axaddr = {addr, 5'd0};
    assign axlen = {4'd0, burst_two, 3'b111};
    assign axvalid = active && addr_pending;
    assign lane = {2{data_live}} & {owner, !owner};
    assign last = beats_left == 4'd0;
    assign word_index = ~beats_left;
    assign command_last = last && remaining == step_n;
    // AW and W run independently, even if the slave accepts W first.
    assign bready = (WRITE != 0) && active && !addr_pending && !data_pending;

    always @(posedge clk) begin
        if (!rst_n) begin
            active       <= 1'b0;
            addr_pending <= 1'b0;
            data_pending <= 1'b0;
            owner        <= 1'b0;
            next_rx      <= 1'b0;
            addr         <= 27'd0;
            remaining    <= {CW{1'b0}};
            burst_two    <= 1'b0;
            beats_left   <= 4'd0;
            axcache      <= 4'd0;
            axprot       <= 3'd0;
            axqos        <= 4'd0;
            result       <= 1'b0;
            resp         <= AXDZ_MV_RESP_OKAY;
            kind         <= 2'd0;
        end else begin
            result <= 1'b0;
            if (accept) begin
                active       <= 1'b1;
                addr_pending <= 1'b1;
                data_pending <= 1'b1;
                owner        <= pick_rx;
                next_rx      <= !pick_rx;
                addr         <= cmd_addr;
                remaining    <= cmd_n;
                burst_two    <= first_two;
                beats_left   <= {first_two, 3'b111};
                axcache      <= cmd[AXDZ_MV_CMD_CACHE_LSB +: 4];
                axprot       <= cmd[AXDZ_MV_CMD_PROT_LSB +: 3];
                axqos        <= cmd[AXDZ_MV_CMD_QOS_LSB +: 4];
                kind         <= cmd[AXDZ_MV_CMD_TAG_LSB +: 2];
                resp         <= AXDZ_MV_RESP_OKAY;
            end else begin
                if (axvalid && axready)
                    addr_pending <= 1'b0;
                if (step) begin
                    beats_left <= beats_left - 1'b1;
                    if (last)
                        data_pending <= 1'b0;
                end
                if (resp == AXDZ_MV_RESP_OKAY) begin
                    if (WRITE != 0 && burst_end && bresp[1])
                        resp <= bresp;
                    else if (WRITE == 0 && step && rresp[1])
                        resp <= rresp;
                end
                if (burst_end) begin
                    if (left_n == 0) begin
                        active <= 1'b0;
                        result <= 1'b1;
                    end else begin
                        addr         <= addr_n;
                        remaining    <= left_n;
                        burst_two    <= next_two;
                        beats_left   <= {next_two, 3'b111};
                        addr_pending <= 1'b1;
                        data_pending <= 1'b1;
                    end
                end
            end
        end
    end

    wire unused = &{1'b0, cmd, rlast};

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (rst_n && accept &&
            (cmd[AXDZ_MV_CMD_ADDR_LSB +: 5] != 0 ||
             cmd[AXDZ_MV_CMD_LEN_LSB +: 32] != {{(27-CW){1'b0}}, cmd_n, 5'd0} || cmd_n == 0 ||
             cmd[AXDZ_MV_CMD_OP_LSB +: 2] != AXDZ_MV_OP_MOVE ||
             cmd[AXDZ_MV_CMD_PORT_LSB +: 2] != AXDZ_MV_PORT_CONTROL))
            $error("q_mover: expected a whole aligned queue record transfer");
        if (rst_n && WRITE == 0 && step && rlast != last)
            $error("q_mover: AXI read end and burst length disagree");
    end
`endif

endmodule
