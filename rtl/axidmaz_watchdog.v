// axidmaZero - queue watchdog
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One queue's watchdog (docs/abi.md section 12, WATCHDOG_US). It counts
// microsecond ticks while the queue is RUNNING or STOPPING with work in
// hand and makes no progress; fire (one clock) raises the WATCHDOG fault.
//
//   - run: the queue is RUNNING or STOPPING. work: it has something to
//     finish (the queue block decides: posted TX entries, an admitted RX
//     packet, a command or result outstanding, ...). An idle queue never
//     fires.
//   - progress: an entry completed, a stream boundary (TLAST) seen, or an
//     AXI command of the queue retired. Discarded stream beats are not
//     progress. Progress, or no run or no work, restarts the count.
//   - tick: one clock per microsecond (the core's prescaler).
//   - limit: WATCHDOG_US; 0 is off. The count fires on the tick after it
//     reached limit, so at least limit microseconds passed without
//     progress (a tick may come right after the last progress).
//   - After firing it stays quiet until progress, no run or no work: one
//     fault per stall (the queue leaves RUNNING/STOPPING anyway).
//   - clear (accepted queue reset, global reset) restarts the count.
//   - For Fmax the count restarts from idle registered (one clock late,
//     a microsecond count cannot tell); fire still checks it live, so
//     it never fires on a clock with progress.
// Reset is synchronous, active low.

`timescale 1ns/1ps

module axidmaz_watchdog (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        run,
    input  wire        work,
    input  wire        progress,
    input  wire        tick,
    input  wire [31:0] limit,
    output reg         fire
);

    reg  [31:0] cnt;
    reg         fired;
    wire        idle_now = !run || !work || progress || clear;
    reg         idle_q;
    wire        idle = idle_q || clear;

    always @(posedge clk) begin
        if (!rst_n) begin
            cnt    <= 32'd0;
            fired  <= 1'b0;
            fire   <= 1'b0;
            idle_q <= 1'b1;
        end else begin
            fire   <= 1'b0;
            idle_q <= idle_now;
            if (idle) begin
                cnt   <= 32'd0;
                fired <= 1'b0;
            end else if (tick && !fired && limit != 32'd0) begin
                if (cnt >= limit) begin         // (limit may be lowered while counting)
                    if (!idle_now) begin
                        fire  <= 1'b1;
                        fired <= 1'b1;
                    end
                end else begin
                    cnt <= cnt + 32'd1;
                end
            end
        end
    end

endmodule
