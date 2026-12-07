// axidmaZero - TX packet buffer
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Sits between the read mover's STREAM output and the TX stream adapter
// (axidmaz_pkt_out), one per PKT_TX queue (docs/architecture.md section 9):
//
//   rsv (scheduler) -> room            packet info: metadata, END seen, error
//   snk (read mover beats) -> beat FIFO -> src (pkt_out)
//                                      -> done (packet left, or dropped)
//
//   - Reservation: the scheduler reserves a packet's beats (rsv_beats,
//     ceil(packet bytes / bus bytes): mover beats are dense) before it
//     issues the packet's reads, and only then. snk is therefore always
//     ready, and the read mover's output never waits for the MAC
//     (asserted in simulation: no beat without a reservation). A beat's
//     room is returned on the clock after it leaves the FIFO (pop_q,
//     which keeps the drop logic off the room adder).
//   - rsv_undo withdraws the youngest reservation, for a packet none of
//     whose reads were issued (a FAULT before the first command: abi.md
//     section 12 issues no payload work for it). The scheduler holds at
//     most one such reservation and never undoes one on the clock of a
//     new reservation.
//   - Packets leave in reservation order. rsv_meta (the SOP entry's
//     METADATA) is shown on src_meta while the packet is at the head.
//   - SAF = 1 (CAPS0.TX_SAF): a packet starts only once its END beat is
//     stored. A packet with a beat marked ERR is dropped instead, beat by
//     beat, once every earlier packet has left the stream, so that done
//     reports packets in order. SAF = 0: beats go out as they arrive and
//     ERR travels on the beats.
//   - flush (held by the core while a queue FAULT aborts the packets not
//     yet on the stream, abi.md section 12): every packet not yet offered
//     is dropped, in order, once it is stored and every earlier packet
//     has left the stream (reserved reads are always issued, so it is
//     stored). A packet offered once is never withdrawn: it finishes.
//   - done: one pulse per packet, in order: out_last (the stream's TLAST
//     handshake, from the core) for a packet sent, or a drop (done_drop:
//     SAF error, or flush).
//   - discard (global reset, movers.md section 9 step 1): nothing is
//     offered or dropped, no done is reported, no reservation is taken;
//     beats of started reads are still taken (their room is reserved) and
//     rst_n empties the buffer.
//   - A packet starts only once the stream adapter has sent the previous
//     packet's TLAST (out_last, from the core), so a packet is committed
//     only when it goes onto the stream itself, never while it would wait
//     inside the adapter behind another one (abi.md section 12: a FAULT
//     aborts a packet not yet on the stream). The cost is one idle clock
//     between packets on the stream, inside a MAC's inter-frame gap.
//   - idle: nothing reserved, stored or on the stream.
//
// The beat FIFO holds 2^BUF_LOG2 beats (block RAM at packet sizes); the
// packet FIFO 2^PKT_LOG2 packets (distributed RAM).

`timescale 1ns/1ps

module axidmaz_tx_buf #(
    parameter integer DW_LOG2  = 3,         // mover bus bytes, log2
    parameter integer BUF_LOG2 = 8,         // beats held, log2
    parameter integer PKT_LOG2 = 3,         // packets held, log2
    parameter integer SAF      = 0,         // 1: CAPS0.TX_SAF
    // derived, do not override
    parameter integer DW       = 8 << DW_LOG2
) (
    input  wire                  clk,
    input  wire                  rst_n,

    // reservation (TX scheduler)
    input  wire                  rsv_valid,
    output wire                  rsv_ready,
    input  wire [BUF_LOG2:0]     rsv_beats,
    input  wire [31:0]           rsv_meta,
    input  wire                  rsv_undo,

    // read mover STREAM output (movers.md section 3), already selected
    input  wire                  snk_valid,
    output wire                  snk_ready,
    input  wire [DW-1:0]         snk_data,
    input  wire [39:0]           snk_beat,

    // to the stream adapter
    output wire                  src_valid,
    input  wire                  src_ready,
    output wire [DW-1:0]         src_data,
    output wire [39:0]           src_beat,
    output wire [31:0]           src_meta,

    input  wire                  out_last,  // TLAST handshake on the stream
    output wire                  done,
    output wire                  done_drop,

    input  wire                  flush,
    input  wire                  discard,
    output wire                  idle
);

`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer DEPTH = 1 << BUF_LOG2;
    localparam integer NPKT  = 1 << PKT_LOG2;
    localparam integer FW    = DW + 9;      // data, NBYTES[6:0], END, ERR

    generate
        `AXDZ_CHECK(bad_dw, DW_LOG2 < 2 || DW_LOG2 > 6, "DW_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_buf, BUF_LOG2 < 1 || BUF_LOG2 > 16, "BUF_LOG2 must be 1..16")
        `AXDZ_CHECK(bad_pkt, PKT_LOG2 < 1 || PKT_LOG2 > BUF_LOG2, "PKT_LOG2 must be 1..BUF_LOG2")
        `AXDZ_CHECK(bad_saf, SAF != 0 && SAF != 1, "SAF must be 0 or 1")
    endgenerate

    // ---- packet FIFO: pw reserved, pe END stored, ph at the head ----
    reg  [PKT_LOG2:0]   pw, pe, ph;
    reg  [31:0]         meta_mem [0:NPKT-1];
    reg                 err_mem  [0:NPKT-1];
    reg  [BUF_LOG2:0]   room;               // beats not reserved
    reg  [BUF_LOG2:0]   last_beats;         // beats of the youngest reservation
    reg                 err_acc;            // an ERR beat in the packet being stored
    reg                 pop_q;              // a beat left last clock: its room returns now

    wire [PKT_LOG2:0]   held     = pw - ph;
    wire                pkt_full = held[PKT_LOG2];
    wire                rsv_hs   = rsv_valid && rsv_ready;
    // room without this clock's reservation; rsv_hs (late: the room
    // compare) only selects. rsv_undo never comes with a reservation.
    wire [BUF_LOG2:0]   room_ret = room + (rsv_undo ? last_beats : {(BUF_LOG2+1){1'b0}})
                                        + {{BUF_LOG2{1'b0}}, pop_q};

    assign rsv_ready = !pkt_full && room >= rsv_beats && !discard;
    assign snk_ready = 1'b1;

    wire          s_end = snk_beat[AXDZ_MV_BEAT_END_LSB];
    wire          s_err = snk_beat[AXDZ_MV_BEAT_ERR_LSB];

    always @(posedge clk) begin
        if (rsv_hs)
            meta_mem[pw[PKT_LOG2-1:0]] <= rsv_meta;
        if (snk_valid && s_end)
            err_mem[pe[PKT_LOG2-1:0]] <= err_acc || s_err;
    end

    // ---- beat FIFO ----
    wire          pop;
    wire [FW-1:0] q;
    wire          q_valid;
    wire          q_full;

    axidmaz_fifo #(.WIDTH(FW), .DEPTH_LOG2(BUF_LOG2)) u_beats (
        .clk(clk), .rst_n(rst_n),
        .push(snk_valid), .din({s_err, s_end, snk_beat[AXDZ_MV_BEAT_NBYTES_LSB +: 7], snk_data}), .full(q_full),
        .pop(pop), .dout(q), .dout_valid(q_valid));

    wire          q_err = q[FW-1];
    wire          q_end = q[FW-2];

    // ---- head ----
    reg               mid;                  // the head packet has been offered
    reg               drop;                 // dropping the head packet (SAF)
    reg               handed;               // END given to the adapter, TLAST not yet seen

    wire          head_cpl = ph != pe;
    wire          head_err = err_mem[ph[PKT_LOG2-1:0]];
    wire          bad      = SAF != 0 && head_err;
    wire          start_ok = (SAF == 0 || head_cpl) && !handed;
    wire          send     = q_valid && !discard && !drop && (mid || (start_ok && !bad && !flush));
    wire          drop_go  = q_valid && !drop && !mid && head_cpl && (bad || flush) && !handed;
    wire          drop_pop = q_valid && !discard && (drop || drop_go);
    wire          sent     = send && src_ready;

    assign pop = sent || drop_pop;

    assign src_valid = send;
    assign src_data  = q[DW-1:0];
    assign src_beat  = ({33'd0, q[DW +: 7]} << AXDZ_MV_BEAT_NBYTES_LSB)
                     | ({39'd0, q_end} << AXDZ_MV_BEAT_END_LSB)
                     | ({39'd0, q_err} << AXDZ_MV_BEAT_ERR_LSB);
    assign src_meta  = meta_mem[ph[PKT_LOG2-1:0]];

    wire          drop_done = drop_pop && q_end;
    assign done      = out_last || drop_done;
    assign done_drop = drop_done;

    assign idle = room == DEPTH[BUF_LOG2:0] - {{BUF_LOG2{1'b0}}, pop_q} && !handed
                  && held == {(PKT_LOG2+1){1'b0}};

    always @(posedge clk) begin
        if (!rst_n) begin
            pw      <= {(PKT_LOG2+1){1'b0}};
            pe      <= {(PKT_LOG2+1){1'b0}};
            ph      <= {(PKT_LOG2+1){1'b0}};
            room    <= DEPTH[BUF_LOG2:0];
            pop_q   <= 1'b0;
            last_beats <= {(BUF_LOG2+1){1'b0}};
            err_acc <= 1'b0;
            mid     <= 1'b0;
            drop    <= 1'b0;
            handed  <= 1'b0;
        end else begin
            if (rsv_hs) begin
                pw         <= pw + 1'b1;
                last_beats <= rsv_beats;
            end else if (rsv_undo) begin
                pw         <= pw - 1'b1;
            end
            room <= rsv_hs ? room_ret - rsv_beats : room_ret;
            pop_q <= pop;
            if (snk_valid) begin
                err_acc <= !s_end && (err_acc || s_err);
                if (s_end)
                    pe <= pe + 1'b1;
            end
            if (sent && q_end)
                mid <= 1'b0;
            else if (send)
                mid <= 1'b1;
            if (pop && q_end)
                ph <= ph + 1'b1;
            if (drop_go)
                drop <= !q_end;
            else if (drop_done)
                drop <= 1'b0;
            if (sent && q_end)
                handed <= 1'b1;
            else if (out_last)
                handed <= 1'b0;
        end
    end

`ifndef SYNTHESIS
    // every beat has a reservation: beats owed to reserved packets
    localparam integer OW = BUF_LOG2 + 17;
    reg [OW-1:0] owed;
    reg          undone;                    // the youngest reservation was withdrawn
    always @(posedge clk) begin
        if (!rst_n)
            undone <= 1'b0;
        else if (rsv_hs || rsv_undo)
            undone <= rsv_undo && !rsv_hs;
        if (rst_n && rsv_undo && undone)
            $error("tx_buf: rsv_undo twice for one reservation");
        if (!rst_n)
            owed <= {OW{1'b0}};
        else
            owed <= owed + (rsv_hs ? {{(OW-BUF_LOG2-1){1'b0}}, rsv_beats} : {OW{1'b0}})
                         - (rsv_undo && !rsv_hs ? {{(OW-BUF_LOG2-1){1'b0}}, last_beats} : {OW{1'b0}})
                         - {{(OW-1){1'b0}}, snk_valid};
        if (rst_n && snk_valid && (owed == {OW{1'b0}} || q_full) && !(rsv_hs && rsv_beats != 0))
            $error("tx_buf: a beat without a reservation");
        if (rst_n && out_last && !handed)
            $error("tx_buf: TLAST on the stream with no packet given to it");
        if (rst_n && rsv_undo && (rsv_hs || held == 0 || owed < {{(OW-BUF_LOG2-1){1'b0}}, last_beats}))
            $error("tx_buf: rsv_undo with no untouched reservation, or with a new one");
        if (rst_n && rsv_hs && rsv_beats == 0)
            $error("tx_buf: a packet of no beats");
    end
`endif

endmodule
