// axidmaZero - queue snapshot counters
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One queue's statistics (docs/abi.md section 7, Counters; CAPS0.COUNTERS):
// AXDZ_CNT_COUNT live counters of COUNTER_BITS bits, a snapshot copy that
// CNT_SNAPSHOT latches all at once, and the read side of the snapshot at
// queue offsets 0x100..0x14F (LO at +0, HI at +4, bits above
// COUNTER_BITS read 0).
//
//   - inc[i] adds 1 to counter i at the clock edge; BYTES (index 1) adds
//     inc_bytes instead when inc[1] is set, and FAULTS (index 6)
//     inc_faults (a queue can report several faults on one clock). Which core events drive each
//     input is the core top's business (abi.md gives the meanings).
//   - A counter wraps at 2^COUNTER_BITS.
//   - snapshot latches the live values as they stand before this clock's
//     increments, so an event is in exactly one of two snapshots.
//   - clear zeroes the live and snapshot counters; the core top drives it
//     on an accepted queue RESET and on global reset (abi.md section 7).
//   - COUNTER_BITS = 0: no counters (no CAPS0.COUNTERS); every read
//     returns 0 and snapshot is ignored, as abi.md requires.
//
// rd_off is the queue register offset minus 0x100; rd_data is
// combinational and 0 outside 0x00..0x4F.

`timescale 1ns/1ps

module axidmaz_counters #(
    parameter integer COUNTER_BITS = 64,     // 0, or 32..64
    parameter integer BYTES_W      = 32      // width of inc_bytes
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 clear,

    input  wire [9:0]           inc,         // one per counter, in abi.md order
    input  wire [BYTES_W-1:0]   inc_bytes,   // added to BYTES when inc[1]
    input  wire [2:0]           inc_faults,  // added to FAULTS when inc[6]

    input  wire                 snapshot,    // CNT_SNAPSHOT bit 0 written with 1

    input  wire [6:0]           rd_off,
    output wire [31:0]          rd_data
);

`include "axidmazero_abi.vh"
`include "axidmaz_check.vh"

    localparam integer N  = AXDZ_CNT_COUNT;
    localparam integer CB = (COUNTER_BITS == 0) ? 1 : COUNTER_BITS;

    generate
        `AXDZ_CHECK(bad_bits, COUNTER_BITS != 0 && (COUNTER_BITS < 32 || COUNTER_BITS > 64),
                    "COUNTER_BITS must be 0 or 32..64")
        `AXDZ_CHECK(bad_bytes, BYTES_W < 1 || BYTES_W > COUNTER_BITS && COUNTER_BITS != 0,
                    "BYTES_W must be 1..COUNTER_BITS")
        `AXDZ_CHECK(bad_count, N != 10, "axidmaz_counters: the inc port assumes 10 counters")
    endgenerate

    wire [3:0] idx = rd_off[6:3];
    wire       hi  = rd_off[2];
    wire       unused_lo = &{1'b0, rd_off[1:0]};      // word reads

    generate
        if (COUNTER_BITS == 0) begin : g_none
            assign rd_data = 32'd0;
            wire unused_ok = &{1'b0, clk, rst_n, clear, inc, inc_bytes, inc_faults, snapshot, idx, hi};
        end else begin : g_cnt
            // The increments are registered (for Fmax: the event logic and
            // the wide adders get a clock each) and land in live a clock
            // late; the snapshot takes live plus the pending increment, the
            // same sum, so it latches the counts of the unregistered form.
            // Only snapshots are readable.
            reg  [CB-1:0] live [0:N-1];
            reg  [CB-1:0] snap [0:N-1];
            reg  [9:0]          inc_r;
            reg  [BYTES_W-1:0]  bytes_r;
            reg  [2:0]          faults_r;
            wire [63+BYTES_W:0] bytes_x = {64'd0, bytes_r};
            wire [CB-1:0] add_b = bytes_x[CB-1:0];
            reg  [CB-1:0] nxt [0:N-1];
            integer i, k;

            always @* begin
                for (k = 0; k < N; k = k + 1)
                    nxt[k] = live[k] + (!inc_r[k] ? {CB{1'b0}}
                                      : (k == 1) ? add_b
                                      : (k == 6) ? {{(CB-3){1'b0}}, faults_r}
                                      : {{(CB-1){1'b0}}, 1'b1});
            end

            always @(posedge clk) begin
                if (!rst_n || clear) begin
                    inc_r    <= 10'd0;
                    bytes_r  <= {BYTES_W{1'b0}};
                    faults_r <= 3'd0;
                    for (i = 0; i < N; i = i + 1) begin
                        live[i] <= {CB{1'b0}};
                        snap[i] <= {CB{1'b0}};
                    end
                end else begin
                    inc_r    <= inc;
                    bytes_r  <= inc_bytes;
                    faults_r <= inc_faults;
                    for (i = 0; i < N; i = i + 1) begin
                        live[i] <= nxt[i];
                        if (snapshot)
                            snap[i] <= nxt[i];
                    end
                end
            end

            reg  [63:0] sel;
            always @* begin
                sel = 64'd0;
                if (idx < N[3:0])
                    sel[CB-1:0] = snap[idx];
            end
            assign rd_data = hi ? sel[63:32] : sel[31:0];
            wire unused_ok = &{1'b0, bytes_x[63+BYTES_W:CB]};
        end
    endgenerate

endmodule
