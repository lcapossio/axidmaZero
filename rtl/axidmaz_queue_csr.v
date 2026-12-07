// axidmaZero - queue register block and queue state machine
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// One per queue: the registers of a queue block (docs/abi.md section 7,
// queue q at 0x1000 + q * 0x400) and the queue state machine of section 12.
// The CSR decoder drives a plain register port: rd_data is combinational
// from rd_addr, a write takes effect at the edge with wr_en, and writes
// come at most every other clock (an AXI4-Lite write takes two; asserted
// in simulation). Offsets are the low 10 bits inside the queue block.
//
//   - Shadow configuration (RWS: Q_CFG, the ring and status addresses,
//     RING_SIZE, EPOCH, MAX_PACKET, Q_ATTR) is writable only in DISABLED,
//     with byte strobes. Since it cannot change in any other state, the
//     registers themselves are the configuration CONFIGURE latches; the
//     cfg_* outputs are only meaningful outside DISABLED.
//   - Command and doorbell registers (Q_CMD, SQ_PRODUCER, CQ_CONSUMER,
//     IRQ_ARM) act only on a full-word write. An illegal command sets
//     CMD_ERR and changes nothing. CONFIGURE checks the configuration as
//     the model's queue.config_valid does.
//   - Doorbells are counters (section 5). An advance past the ring size,
//     or backwards, is ignored and faults the queue with SEQ_ILLEGAL; in
//     FAULT it only pulses seq_fault, for the core's fault record; in
//     DISABLED doorbells are ignored. The SQ check is against the fetch
//     consumer, the CQ check against cq_issued, the CQ producer of the
//     latest status write issued, both kept by the frontend: software
//     may consume up to a producer it reads in the status record, which
//     can be in memory before cq_producer (confirmed by the write's
//     result) moves. For Fmax a doorbell is checked over two clocks: the
//     differences are registered at the write, the decision and its effect
//     come one clock later (the state then rules: a doorbell to a queue
//     that has just been disabled is ignored). CONFIGURE uses the check
//     of the configuration registered one clock earlier, which the write
//     spacing makes current.
//   - Every sequence restarts at 0 when the queue enters DISABLED (RESET,
//     or force_disable at the end of a global reset); q_reset pulses then,
//     and the frontend restarts its SQ fetch consumer and CQ producer.
//   - IRQ causes (section 11): CQ is raised once per IRQ_ARM, when the
//     confirmed CQ producer differs from the armed value and the armed
//     value is not ahead of it within cq_issued (software armed with a
//     producer it read in memory before the confirmation). Moderation may
//     only delay a CQ notification, so this block notifies at once
//     whatever MOD_* hold (stored, not acted on yet). FAULT, CMD_ERR,
//     STOPPED and EVENT are set by their events. irq = any cause whose
//     IRQ_MASK bit is set. Q_STATUS.CMD_ERR is IRQ_STATUS.CMD_ERR.
//   - A fault from the frontend (fault, fault_class) moves a RUNNING or
//     STOPPING queue to FAULT; the first fault sets FAULT_CLASS, a later
//     one changes nothing. STOPPING reaches QUIESCENT once mem_quiescent
//     and, for an output queue, stream_quiescent.
//
// Same-clock priority: force_disable, then a fault, then a command; a
// legal command and a fault together end in FAULT, as if the command came
// first. Reset is synchronous, active low.

`timescale 1ns/1ps

module axidmaz_queue_csr #(
    parameter integer   QTYPE         = 0,         // qtype (Q_INFO.TYPE), fixed
    parameter integer   RING_LOG2_MAX = 4,         // Q_INFO.LOG2_MAX
    parameter integer   Q_ADDR_BITS   = 32,        // queue-traffic address width
    parameter integer   ST_BYTES_LOG2 = 0,         // packet stream width (RX_OFFSET rule)
    parameter integer   MM_BYTES_LOG2 = 3,         // payload width (RX_OFFSET rule)
    parameter [31:0]    CAPS0         = 32'h0,
    parameter integer   COMPACT_ADDR  = 0,        // 32-bit datapath, high words are config shadows only
    parameter integer   SHARED_ADDR_READ = 0,     // the management CSR reads the address words
    parameter integer   SHARED_DOORBELL  = 0,     // the core shares the legality checker
    parameter integer   SHARED_REGION_CHECK = 0   // management checks ring sizes and address ranges
) (
    input  wire        clk,
    input  wire        rst_n,

    // register port (offset inside the queue block)
    input  wire        wr_en,
    input  wire [9:0]  wr_addr,
    input  wire [31:0] wr_data,
    input  wire [3:0]  wr_strb,
    input  wire [9:0]  rd_addr,
    output reg  [31:0] rd_data,
    input  wire        shared_bell_legal,  // common AXI-Lite doorbell checker

    // configuration and state, to the frontend
    output reg  [2:0]  state,
    output wire [63:0] cfg_sq_base,
    output wire [63:0] cfg_cq_base,
    output wire [63:0] cfg_status_addr,
    output reg  [4:0]  cfg_sq_log2,
    output reg  [4:0]  cfg_cq_log2,
    output reg  [31:0] cfg_epoch,
    output reg  [31:0] cfg_max_packet,
    output wire        cfg_nonhalt,
    output reg  [1:0]  cfg_rx_policy,
    output reg         cfg_drain,
    output reg  [2:0]  cfg_rx_offset,
    output reg  [3:0]  cfg_q_cache,
    output reg  [2:0]  cfg_q_prot,
    output reg  [3:0]  cfg_p_cache,
    output reg  [2:0]  cfg_p_prot,
    output reg  [3:0]  cfg_qos,
    output reg  [31:0] sq_producer,
    output reg  [31:0] cq_consumer,
    output reg         q_reset,         // pulse: the queue entered DISABLED

    // from the frontend and the stream port
    input  wire [31:0] sq_consumer,     // SQ fetch consumer
    input  wire [31:0] cq_producer,     // CQ producer confirmed (status write returned)
    input  wire [31:0] cq_issued,       // CQ producer of the latest status write issued
    input  wire        mem_quiescent,
    input  wire        stream_quiescent,
    input  wire        buf_empty,
    input  wire        resync,
    input  wire        fault,           // pulse: a fault-class error
    input  wire [7:0]  fault_class,
    input  wire        event_in,        // pulse: non-ownership event (frame queues)
    input  wire        force_disable,   // pulse: global reset done, go to DISABLED

    output reg         seq_fault,       // pulse: illegal doorbell advance (fault record)
    output wire        bell_fault,      // this clock's edge enters FAULT for a doorbell
    output wire        notify,          // pulse: a CQ notification is raised
    output wire [31:0] q_status,        // Q_STATUS (status record)
    output wire        irq              // an enabled interrupt cause is pending
);

`include "axidmazero_abi.vh"
`include "axidmaz_check.vh"

    localparam [31:0] QT32    = QTYPE;
    localparam [3:0]  QT      = QT32[3:0];
    localparam [31:0] RLX     = RING_LOG2_MAX;
    localparam [31:0] RLN     = AXDZ_RING_LOG2_MIN;
    localparam        IS_RX   = (QT == AXDZ_QTYPE_PKT_RX);
    localparam        IS_OUT  = (QT == AXDZ_QTYPE_PKT_TX) || (QT == AXDZ_QTYPE_FRAME_RD);
    localparam        IS_PKT  = (QT == AXDZ_QTYPE_PKT_TX) || (QT == AXDZ_QTYPE_PKT_RX);
    // log2 of the SQ and CQ entry sizes
    localparam [31:0] SQ_ENT  = IS_PKT ? $clog2(AXDZ_PKT_SQ_SIZE) : $clog2(AXDZ_FRAME_SQ_SIZE);
    localparam [31:0] CQ_ENT  = IS_PKT ? $clog2(AXDZ_PKT_CQ_SIZE) : $clog2(AXDZ_FRAME_CQ_SIZE);
    localparam [6:0]  STB_M1  = (7'd1 << ST_BYTES_LOG2) - 7'd1;
    localparam [6:0]  MMB     = 7'd1 << MM_BYTES_LOG2;
    localparam        C_NONHALT = CAPS0[AXDZ_CAP_NONHALT_BIT];
    localparam        C_SPILL   = CAPS0[AXDZ_CAP_RX_SPILL_BIT];
    localparam        C_OFFSET  = CAPS0[AXDZ_CAP_RX_OFFSET_BIT];
    // optional registers (abi.md section 4): without the capability they
    // read 0, ignore writes and keep their reset value, so synthesis
    // removes them; EPOCH and MAX_PACKET then stay 0 and Q_ATTR at its
    // reset attributes
    localparam        C_MOD     = CAPS0[AXDZ_CAP_MODERATION_BIT];
    localparam        C_EPOCH   = CAPS0[AXDZ_CAP_EPOCH_ECHO_BIT];
    localparam        C_MAXP    = CAPS0[AXDZ_CAP_MAX_PACKET_RW_BIT];
    localparam        C_ATTR    = CAPS0[AXDZ_CAP_AXI_ATTR_RW_BIT];

    generate
        `AXDZ_CHECK(bad_qtype, QTYPE < 0 || QTYPE > 3, "QTYPE must be a qtype (0..3)")
        `AXDZ_CHECK(bad_ring, RING_LOG2_MAX < AXDZ_RING_LOG2_MIN || RING_LOG2_MAX > AXDZ_RING_LOG2_MAX, "RING_LOG2_MAX must be 4..16")
        `AXDZ_CHECK(bad_qaddr, Q_ADDR_BITS < 32 || Q_ADDR_BITS > 64, "Q_ADDR_BITS must be 32..64")
        `AXDZ_CHECK(bad_compact, COMPACT_ADDR != 0 && Q_ADDR_BITS != 32, "compact address shadows require 32-bit addresses")
        `AXDZ_CHECK(bad_shared_addr, SHARED_ADDR_READ != 0 && COMPACT_ADDR == 0,
                    "shared address readback requires compact address shadows")
        `AXDZ_CHECK(bad_shared_regions, SHARED_REGION_CHECK != 0 && (SHARED_ADDR_READ == 0 || !IS_PKT),
                    "shared region check requires the packet queue address bank")
        `AXDZ_CHECK(bad_mm, MM_BYTES_LOG2 < 2 || MM_BYTES_LOG2 > 6, "MM_BYTES_LOG2 must be 2..6")
        `AXDZ_CHECK(bad_st, ST_BYTES_LOG2 < 0 || ST_BYTES_LOG2 > 6, "ST_BYTES_LOG2 must be 0..6")
        `AXDZ_CHECK(bad_caps, (CAPS0 & ~AXDZ_CAPS0_DEFINED) != 0, "CAPS0 sets undefined bits")
    endgenerate

    // ------------------------------------------------------------------
    // CONFIGURE check (model queue.config_valid): rings and the status
    // record aligned and inside the queue address width, ring sizes in
    // range, Q_CFG fields legal for this build. RX fields are ignored by
    // other queue types.
    // ------------------------------------------------------------------
    localparam [63:0] IN_W  = (Q_ADDR_BITS == 64) ? ~64'd0 : ((64'd1 << Q_ADDR_BITS) - 64'd1);
    localparam [31:0] SR_K  = $clog2(AXDZ_STATUS_RECORD_BYTES);

    // base .. base + 2^k - 1 inside the address width, without an adder:
    // no base bit at or above the width, and not every bit from k up to
    // the width set while a bit below k is set
    function fits(input [63:0] base, input [4:0] k);
        reg [63:0] low;
        begin
            low  = (64'd1 << k) - 64'd1;
            fits = (base & ~IN_W) == 64'd0 && !(&(base | low | ~IN_W) && |(base & low));
        end
    endfunction

    // fits(base, log2 + ent) for every legal ring log2, bit log2 of the
    // result: constant spans, no shifter on the 64-bit base
    function [31:0] fits_log2(input [63:0] base, input [4:0] ent);
        integer l;
        begin
            fits_log2 = 32'd0;
            for (l = 0; l < 32; l = l + 1)
                if (l >= RLN && l <= RLX)
                    fits_log2[l] = fits(base, l[4:0] + ent);
        end
    endfunction

    wire sq_log2_ok = cfg_sq_log2 >= RLN[4:0] && cfg_sq_log2 <= RLX[4:0];
    wire cq_log2_ok = cfg_cq_log2 >= RLN[4:0] && cfg_cq_log2 <= RLX[4:0];
    wire [31:0] sq_fits = fits_log2(cfg_sq_base, SQ_ENT[4:0]);
    wire [31:0] cq_fits = fits_log2(cfg_cq_base, CQ_ENT[4:0]);
    wire addr_hi_clear;
    // spans are only looked at with the sizes in range (at most 2^23 bytes)
    wire regions_ok = cfg_sq_base[5:0] == 6'd0 && cfg_cq_base[5:0] == 6'd0
                   && cfg_status_addr[5:0] == 6'd0
                   && addr_hi_clear && sq_fits[cfg_sq_log2] && cq_fits[cfg_cq_log2]
                   && fits(cfg_status_addr, SR_K[4:0]);
    wire rx_ok = !IS_RX
              || ((cfg_rx_policy == 2'd0 || (cfg_rx_policy == 2'd1 && C_SPILL))
                  && (cfg_rx_offset == 3'd0
                      || (C_OFFSET && ({4'd0, cfg_rx_offset} & STB_M1) == 7'd0
                          && {4'd0, cfg_rx_offset} < MMB)));
    // Keep the shadow bit for readback and CONFIGURE validation. Strip
    // the optional halt gate from the datapath when the build omits it.
    reg  nonhalt_shadow;
    assign cfg_nonhalt = C_NONHALT && nonhalt_shadow;
    wire region_check = SHARED_REGION_CHECK != 0 || (sq_log2_ok && cq_log2_ok && regions_ok);
    wire cfg_now = region_check && rx_ok && (!nonhalt_shadow || C_NONHALT);
    reg  cfg_ok;                        // cfg_now one clock ago

    // ------------------------------------------------------------------
    // Register writes
    // ------------------------------------------------------------------
    wire [9:0] wa      = {wr_addr[9:2], 2'b00};
    wire       wr_full = (wr_strb == 4'hF);
    wire       shadow  = wr_en && (state == AXDZ_QSTATE_DISABLED[2:0]);
    wire       cmd_wr  = wr_en && wr_full && wa == AXDZ_QREG_Q_CMD[9:0];
    wire       sq_wr   = wr_en && wr_full && wa == AXDZ_QREG_SQ_PRODUCER[9:0];
    wire       cq_wr   = wr_en && wr_full && wa == AXDZ_QREG_CQ_CONSUMER[9:0];
    wire       arm_wr  = wr_en && wr_full && wa == AXDZ_QREG_IRQ_ARM[9:0];
    wire       w1c_wr  = wr_en && wr_strb[0] && wa == AXDZ_QREG_IRQ_STATUS[9:0];

    function [31:0] merge(input [31:0] old, input [31:0] data, input [3:0] strb);
        merge = {strb[3] ? data[31:24] : old[31:24], strb[2] ? data[23:16] : old[23:16],
                 strb[1] ? data[15:8]  : old[15:8],  strb[0] ? data[7:0]   : old[7:0]};
    endfunction

    // Q_CFG and the other packed RWS words, as stored
    wire [31:0] q_cfg_word =
        ({31'd0, nonhalt_shadow} << AXDZ_Q_CFG_NONHALT_LSB)
      | ({30'd0, cfg_rx_policy} << AXDZ_Q_CFG_RX_POLICY_LSB)
      | ({31'd0, cfg_drain}     << AXDZ_Q_CFG_DRAIN_LSB)
      | ({29'd0, cfg_rx_offset} << AXDZ_Q_CFG_RX_OFFSET_LSB);
    wire [31:0] ring_word =
        ({27'd0, cfg_sq_log2} << AXDZ_RING_SIZE_SQ_LOG2_LSB)
      | ({27'd0, cfg_cq_log2} << AXDZ_RING_SIZE_CQ_LOG2_LSB);
    wire [31:0] attr_word =
        ({28'd0, cfg_q_cache} << AXDZ_Q_ATTR_Q_CACHE_LSB)
      | ({29'd0, cfg_q_prot}  << AXDZ_Q_ATTR_Q_PROT_LSB)
      | ({28'd0, cfg_p_cache} << AXDZ_Q_ATTR_P_CACHE_LSB)
      | ({29'd0, cfg_p_prot}  << AXDZ_Q_ATTR_P_PROT_LSB)
      | ({28'd0, cfg_qos}     << AXDZ_Q_ATTR_QOS_LSB);
    wire [31:0] q_cfg_new = merge(q_cfg_word, wr_data, wr_strb);
    wire [31:0] ring_new  = merge(ring_word, wr_data, wr_strb);
    wire [31:0] attr_new  = merge(attr_word, wr_data, wr_strb);
    wire [31:0] mask_new  = merge({27'd0, irq_mask}, wr_data, wr_strb);

    reg [31:0] sq_addr_lo, cq_addr_lo, status_addr_lo;
    wire [31:0] sq_hi_read, cq_hi_read, status_hi_read;
    assign cfg_sq_base[31:0] = sq_addr_lo;
    assign cfg_cq_base[31:0] = cq_addr_lo;
    assign cfg_status_addr[31:0] = status_addr_lo;

    generate
        if (COMPACT_ADDR != 0) begin : g_addr_shadow
            // The high words must retain writes for readback and reject
            // CONFIGURE if nonzero. The live address path only needs the
            // low words. Store the three high words in byte-wide LUTRAM.
            // A nonzero flag per byte also hides unwritten RAM after reset.
            wire [9:0] ra = {rd_addr[9:2], 2'b00};
            wire [1:0] wr_slot = wa == AXDZ_QREG_SQ_BASE_HI[9:0] ? 2'd0
                               : wa == AXDZ_QREG_CQ_BASE_HI[9:0] ? 2'd1
                               : wa == AXDZ_QREG_STATUS_ADDR_HI[9:0] ? 2'd2 : 2'd3;
            wire [1:0] rd_slot = ra == AXDZ_QREG_SQ_BASE_HI[9:0] ? 2'd0
                               : ra == AXDZ_QREG_CQ_BASE_HI[9:0] ? 2'd1 : 2'd2;
            wire [31:0] hi_word;
            wire [3:0] any_nonzero;
            genvar byte_lane;
            for (byte_lane = 0; byte_lane < 4; byte_lane = byte_lane + 1) begin : g_byte
                reg [3:0] nonzero;
                wire write_byte = shadow && wr_slot != 2'd3 && wr_strb[byte_lane];
                wire [7:0] byte_data = wr_data[8*byte_lane +: 8];

                always @(posedge clk) begin
                    if (!rst_n)
                        nonzero <= 4'd0;
                    else if (write_byte)
                        nonzero[wr_slot] <= |byte_data;
                end

                if (SHARED_ADDR_READ == 0) begin : g_read
                    (* ram_style = "distributed" *) reg [7:0] words [0:3];
                    always @(posedge clk) if (rst_n && write_byte)
                        words[wr_slot] <= byte_data;
                    assign hi_word[8*byte_lane +: 8] = nonzero[rd_slot] ? words[rd_slot] : 8'd0;
                end else begin : g_shared_read
                    assign hi_word[8*byte_lane +: 8] = 8'd0;
                end
                assign any_nonzero[byte_lane] = |nonzero;
            end
            assign addr_hi_clear = ~|any_nonzero;
            assign {cfg_sq_base[63:32], cfg_cq_base[63:32], cfg_status_addr[63:32]} = 96'd0;
            assign {sq_hi_read, cq_hi_read, status_hi_read} = {3{hi_word}};
        end else begin : g_addr_full
            reg [31:0] sq_addr_hi, cq_addr_hi, status_addr_hi;
            always @(posedge clk) begin
                if (!rst_n) begin
                    sq_addr_hi <= 32'd0;
                    cq_addr_hi <= 32'd0;
                    status_addr_hi <= 32'd0;
                end else if (shadow) begin
                    case (wa)
                        AXDZ_QREG_SQ_BASE_HI[9:0]: sq_addr_hi <= merge(sq_addr_hi, wr_data, wr_strb);
                        AXDZ_QREG_CQ_BASE_HI[9:0]: cq_addr_hi <= merge(cq_addr_hi, wr_data, wr_strb);
                        AXDZ_QREG_STATUS_ADDR_HI[9:0]: status_addr_hi <= merge(status_addr_hi, wr_data, wr_strb);
                        default: ;
                    endcase
                end
            end
            assign addr_hi_clear = 1'b1;
            assign {cfg_sq_base[63:32], cfg_cq_base[63:32], cfg_status_addr[63:32]} =
                {sq_addr_hi, cq_addr_hi, status_addr_hi};
            assign {sq_hi_read, cq_hi_read, status_hi_read} = {sq_addr_hi, cq_addr_hi, status_addr_hi};
        end
    endgenerate

    // ------------------------------------------------------------------
    // Doorbells (seq.sq_producer_legal / cq_consumer_legal)
    // ------------------------------------------------------------------
    // At the write: the advance, and the room it may take. Occupancies stay
    // at most 2^RING_LOG2_MAX (ring sizes, live states only), so the room
    // fits OW bits: SQ entries minus the SQ occupancy, or the CQ entries up
    // to the latest status write issued that are not yet consumed. Of the
    // advance only its low OW bits are kept, and whether any above is set.
    localparam integer OW = RING_LOG2_MAX + 1;
    wire [OW-1:0] sq_entries = {{(OW-1){1'b0}}, 1'b1} << cfg_sq_log2;
    wire [31:0] sq_occ     = sq_producer - sq_consumer;
    wire [31:0] cq_avail   = cq_issued - cq_consumer;
    wire [31:0] adv        = wr_data - (sq_wr ? sq_producer : cq_consumer);
    reg         db_sq, db_cq;           // a doorbell write one clock ago
    reg  [31:0] db_val;
    reg         db_far;                 // the advance is at least 2^OW
    reg  [OW-1:0] db_adv, db_room;
    // one clock later: legal if the advance fits the room
    wire        db_legal   = SHARED_DOORBELL != 0 ? shared_bell_legal : !db_far && db_adv <= db_room;
    wire        live       = state != AXDZ_QSTATE_DISABLED[2:0];
    wire        bad_bell   = live && (db_sq || db_cq) && !db_legal;
    // On the core port, captured WDATA remains stable through the next
    // clock. The AXI-Lite B handshake cannot release it any earlier.
    wire [31:0] doorbell_value = SHARED_DOORBELL != 0 ? wr_data : db_val;

    // ------------------------------------------------------------------
    // State machine
    // ------------------------------------------------------------------
    reg  [7:0]  fclass;
    reg         cmd_err, armed;
    reg  [31:0] arm_val;
    reg         irq_cq, irq_fault, irq_stopped, irq_event;
    reg  [4:0]  irq_mask;
    reg  [31:0] mod_count, mod_idle, mod_age;

    wire s_dis  = state == AXDZ_QSTATE_DISABLED[2:0];
    wire s_cfg  = state == AXDZ_QSTATE_CONFIGURED[2:0];
    wire s_run  = state == AXDZ_QSTATE_RUNNING[2:0];
    wire s_stp  = state == AXDZ_QSTATE_STOPPING[2:0];
    wire s_qui  = state == AXDZ_QSTATE_QUIESCENT[2:0];
    wire s_flt  = state == AXDZ_QSTATE_FAULT[2:0];

    wire [31:0] cmd = wr_data;
    wire c_nop  = cmd == {28'd0, AXDZ_QCMD_NOP};
    wire c_conf = cmd == {28'd0, AXDZ_QCMD_CONFIGURE} && s_dis && cfg_ok;
    wire c_en   = cmd == {28'd0, AXDZ_QCMD_ENABLE} && (s_cfg || s_qui);
    wire c_stop = cmd == {28'd0, AXDZ_QCMD_STOP} && s_run;
    // a fault from CONFIGURED or QUIESCENT owes nothing (abi.md section
    // 12): memory-quiescent at once, though the frontends still pulse
    // their fault bookkeeping for a few clocks
    reg  flt_idle;
    wire mem_q  = mem_quiescent || (s_flt && flt_idle);
    wire c_rst  = cmd == {28'd0, AXDZ_QCMD_RESET} && (s_cfg || s_qui || (s_flt && mem_q));
    wire c_ok   = c_nop || c_conf || c_en || c_stop || c_rst;

    // a fault-class error that moves the queue: from the frontend while
    // RUNNING or STOPPING, or an illegal doorbell in any live state but FAULT
    wire f_front = fault && (s_run || s_stp);
    wire f_bell  = bad_bell && !s_flt;
    wire f_any   = f_front || f_bell;
    wire stopped = s_stp && mem_quiescent && (!IS_OUT || stream_quiescent);
    wire to_dis  = force_disable || (cmd_wr && c_rst && !f_any);
    // CQ fires unless the armed value is in [cq_producer, cq_issued]. One
    // status write is outstanding at a time, so cq_issued - cq_producer is
    // at most the ring, below 2^OW: the interval crosses at most one
    // multiple of 2^OW, and a high-part equality with low-part bounds
    // replaces the 32-bit differences.
    wire [OW-1:0]    a_lo = arm_val[OW-1:0];
    wire [OW-1:0]    p_lo = cq_producer[OW-1:0];
    wire [OW-1:0]    i_lo = cq_issued[OW-1:0];
    wire             a_hp = arm_val[31:OW] == cq_producer[31:OW];
    wire             a_hi = arm_val[31:OW] == cq_issued[31:OW];
    wire             arm_in = (i_lo >= p_lo) ? (a_hp && a_lo >= p_lo && a_lo <= i_lo)
                                             : ((a_hp && a_lo >= p_lo) || (a_hi && a_lo <= i_lo));
    wire cq_fire = armed && !arm_in;

    always @(posedge clk) begin
        if (!rst_n) begin
            state           <= AXDZ_QSTATE_DISABLED[2:0];
            sq_addr_lo      <= 32'd0;
            cq_addr_lo      <= 32'd0;
            status_addr_lo  <= 32'd0;
            {cfg_cq_log2, cfg_sq_log2} <= {AXDZ_QREG_RING_SIZE_RESET_VALUE[AXDZ_RING_SIZE_CQ_LOG2_LSB +: 5],
                                           AXDZ_QREG_RING_SIZE_RESET_VALUE[AXDZ_RING_SIZE_SQ_LOG2_LSB +: 5]};
            cfg_epoch       <= AXDZ_QREG_EPOCH_RESET_VALUE;
            cfg_max_packet  <= AXDZ_QREG_MAX_PACKET_RESET_VALUE;
            nonhalt_shadow  <= AXDZ_QREG_Q_CFG_RESET_VALUE[AXDZ_Q_CFG_NONHALT_LSB];
            cfg_rx_policy   <= AXDZ_QREG_Q_CFG_RESET_VALUE[AXDZ_Q_CFG_RX_POLICY_LSB +: 2];
            cfg_drain       <= AXDZ_QREG_Q_CFG_RESET_VALUE[AXDZ_Q_CFG_DRAIN_LSB];
            cfg_rx_offset   <= AXDZ_QREG_Q_CFG_RESET_VALUE[AXDZ_Q_CFG_RX_OFFSET_LSB +: 3];
            cfg_q_cache     <= AXDZ_QREG_Q_ATTR_RESET_VALUE[AXDZ_Q_ATTR_Q_CACHE_LSB +: 4];
            cfg_q_prot      <= AXDZ_QREG_Q_ATTR_RESET_VALUE[AXDZ_Q_ATTR_Q_PROT_LSB +: 3];
            cfg_p_cache     <= AXDZ_QREG_Q_ATTR_RESET_VALUE[AXDZ_Q_ATTR_P_CACHE_LSB +: 4];
            cfg_p_prot      <= AXDZ_QREG_Q_ATTR_RESET_VALUE[AXDZ_Q_ATTR_P_PROT_LSB +: 3];
            cfg_qos         <= AXDZ_QREG_Q_ATTR_RESET_VALUE[AXDZ_Q_ATTR_QOS_LSB +: 4];
            sq_producer     <= 32'd0;
            cq_consumer     <= 32'd0;
            q_reset         <= 1'b0;
            seq_fault       <= 1'b0;
            cfg_ok          <= 1'b0;
            db_sq           <= 1'b0;
            db_cq           <= 1'b0;
            db_val          <= 32'd0;
            db_far          <= 1'b0;
            db_adv          <= {OW{1'b0}};
            db_room         <= {OW{1'b0}};
            fclass          <= 8'd0;
            cmd_err         <= 1'b0;
            flt_idle        <= 1'b0;
            armed           <= 1'b0;
            arm_val         <= 32'd0;
            irq_cq          <= 1'b0;
            irq_fault       <= 1'b0;
            irq_stopped     <= 1'b0;
            irq_event       <= 1'b0;
            irq_mask        <= AXDZ_QREG_IRQ_MASK_RESET_VALUE[4:0];
            mod_count       <= AXDZ_QREG_MOD_COUNT_RESET_VALUE;
            mod_idle        <= AXDZ_QREG_MOD_IDLE_US_RESET_VALUE;
            mod_age         <= AXDZ_QREG_MOD_AGE_US_RESET_VALUE;
        end else begin
            q_reset   <= to_dis;
            seq_fault <= bad_bell;
            cfg_ok    <= cfg_now;
            db_sq     <= sq_wr;
            db_cq     <= cq_wr;
            db_val    <= wr_data;
            if (sq_wr || cq_wr) begin
                db_far  <= adv[31:OW] != {(32-OW){1'b0}};
                db_adv  <= adv[OW-1:0];
                db_room <= sq_wr ? sq_entries - sq_occ[OW-1:0] : cq_avail[OW-1:0];
            end

            // shadow configuration, DISABLED only
            if (shadow) begin
                case (wa)
                    AXDZ_QREG_Q_CFG[9:0]: begin
                        nonhalt_shadow <= q_cfg_new[AXDZ_Q_CFG_NONHALT_LSB];
                        cfg_rx_policy <= q_cfg_new[AXDZ_Q_CFG_RX_POLICY_LSB +: 2];
                        cfg_drain     <= q_cfg_new[AXDZ_Q_CFG_DRAIN_LSB];
                        cfg_rx_offset <= q_cfg_new[AXDZ_Q_CFG_RX_OFFSET_LSB +: 3];
                    end
                    AXDZ_QREG_SQ_BASE_LO[9:0]:     sq_addr_lo     <= merge(sq_addr_lo, wr_data, wr_strb);
                    AXDZ_QREG_CQ_BASE_LO[9:0]:     cq_addr_lo     <= merge(cq_addr_lo, wr_data, wr_strb);
                    AXDZ_QREG_STATUS_ADDR_LO[9:0]: status_addr_lo <= merge(status_addr_lo, wr_data, wr_strb);
                    AXDZ_QREG_RING_SIZE[9:0]: begin
                        cfg_sq_log2 <= ring_new[AXDZ_RING_SIZE_SQ_LOG2_LSB +: 5];
                        cfg_cq_log2 <= ring_new[AXDZ_RING_SIZE_CQ_LOG2_LSB +: 5];
                    end
                    AXDZ_QREG_EPOCH[9:0]:
                        if (C_EPOCH) cfg_epoch <= merge(cfg_epoch, wr_data, wr_strb);
                    AXDZ_QREG_MAX_PACKET[9:0]:
                        if (C_MAXP) cfg_max_packet <= merge(cfg_max_packet, wr_data, wr_strb);
                    AXDZ_QREG_Q_ATTR[9:0]: if (C_ATTR) begin
                        cfg_q_cache <= attr_new[AXDZ_Q_ATTR_Q_CACHE_LSB +: 4];
                        cfg_q_prot  <= attr_new[AXDZ_Q_ATTR_Q_PROT_LSB +: 3];
                        cfg_p_cache <= attr_new[AXDZ_Q_ATTR_P_CACHE_LSB +: 4];
                        cfg_p_prot  <= attr_new[AXDZ_Q_ATTR_P_PROT_LSB +: 3];
                        cfg_qos     <= attr_new[AXDZ_Q_ATTR_QOS_LSB +: 4];
                    end
                    default: ;
                endcase
            end

            // ordinary storage registers, any state
            if (wr_en) begin
                case (wa)
                    AXDZ_QREG_IRQ_MASK[9:0]:   irq_mask  <= mask_new[4:0];
                    AXDZ_QREG_MOD_COUNT[9:0]:  if (C_MOD) mod_count <= merge(mod_count, wr_data, wr_strb);
                    AXDZ_QREG_MOD_IDLE_US[9:0]: if (C_MOD) mod_idle <= merge(mod_idle, wr_data, wr_strb);
                    AXDZ_QREG_MOD_AGE_US[9:0]: if (C_MOD) mod_age   <= merge(mod_age, wr_data, wr_strb);
                    default: ;
                endcase
            end

            // doorbells: a legal value is taken in every live state
            if (live && db_sq && db_legal)
                sq_producer <= doorbell_value;
            if (live && db_cq && db_legal)
                cq_consumer <= doorbell_value;

            // state
            if (force_disable) begin
                state <= AXDZ_QSTATE_DISABLED[2:0];
            end else if (f_any) begin
                state     <= AXDZ_QSTATE_FAULT[2:0];
                flt_idle  <= s_cfg || s_qui;
                fclass    <= f_front ? fault_class : AXDZ_ERRCLASS_SEQ_ILLEGAL;
                irq_fault <= 1'b1;
            end else if (cmd_wr && c_ok && !c_nop) begin
                if (c_conf) state <= AXDZ_QSTATE_CONFIGURED[2:0];
                if (c_en)   state <= AXDZ_QSTATE_RUNNING[2:0];
                if (c_stop) state <= AXDZ_QSTATE_STOPPING[2:0];
                if (c_rst)  state <= AXDZ_QSTATE_DISABLED[2:0];
            end else if (stopped) begin
                state <= AXDZ_QSTATE_QUIESCENT[2:0];
            end
            if (to_dis) begin
                sq_producer <= 32'd0;
                cq_consumer <= 32'd0;
            end

            // interrupt causes: an event sets, a W1C write of 1 clears; set wins
            if (w1c_wr) begin
                if (wr_data[AXDZ_IRQ_STATUS_CQ_LSB])      irq_cq      <= 1'b0;
                if (wr_data[AXDZ_IRQ_STATUS_FAULT_LSB])   irq_fault   <= 1'b0;
                if (wr_data[AXDZ_IRQ_STATUS_CMD_ERR_LSB]) cmd_err     <= 1'b0;
                if (wr_data[AXDZ_IRQ_STATUS_STOPPED_LSB]) irq_stopped <= 1'b0;
                if (wr_data[AXDZ_IRQ_STATUS_EVENT_LSB])   irq_event   <= 1'b0;
            end
            if (f_any)
                irq_fault <= 1'b1;
            if (stopped && !force_disable && !f_any)   // no command but NOP is legal in STOPPING
                irq_stopped <= 1'b1;
            if (cmd_wr && !c_ok)
                cmd_err <= 1'b1;
            if (event_in)
                irq_event <= 1'b1;
            if (cq_fire) begin
                irq_cq <= 1'b1;
                armed  <= 1'b0;
            end
            if (arm_wr) begin
                armed   <= 1'b1;
                arm_val <= wr_data;
            end
            if (to_dis)
                armed <= 1'b0;
        end
    end

    assign bell_fault = f_bell;
    assign notify     = cq_fire;
    assign irq = |({irq_event, irq_stopped, cmd_err, irq_fault, irq_cq} & irq_mask);

    // ------------------------------------------------------------------
    // Register reads
    // ------------------------------------------------------------------
    wire [31:0] q_info = ({28'd0, QT} << AXDZ_Q_INFO_TYPE_LSB)
                       | ({27'd0, RLX[4:0]} << AXDZ_Q_INFO_LOG2_MAX_LSB);
    assign q_status =
        ({29'd0, state}            << AXDZ_Q_STATUS_STATE_LSB)
      | ({31'd0, mem_q}            << AXDZ_Q_STATUS_MEM_QUIESCENT_LSB)
      | ({31'd0, stream_quiescent} << AXDZ_Q_STATUS_STREAM_QUIESCENT_LSB)
      | ({31'd0, buf_empty}        << AXDZ_Q_STATUS_BUF_EMPTY_LSB)
      | ({31'd0, armed}            << AXDZ_Q_STATUS_ARMED_LSB)
      | ({31'd0, cmd_err}          << AXDZ_Q_STATUS_CMD_ERR_LSB)
      | ({31'd0, resync}           << AXDZ_Q_STATUS_RESYNC_LSB)
      | ({24'd0, fclass}           << AXDZ_Q_STATUS_FAULT_CLASS_LSB);
    wire [31:0] irq_status =
        ({31'd0, irq_cq}      << AXDZ_IRQ_STATUS_CQ_LSB)
      | ({31'd0, irq_fault}   << AXDZ_IRQ_STATUS_FAULT_LSB)
      | ({31'd0, cmd_err}     << AXDZ_IRQ_STATUS_CMD_ERR_LSB)
      | ({31'd0, irq_stopped} << AXDZ_IRQ_STATUS_STOPPED_LSB)
      | ({31'd0, irq_event}   << AXDZ_IRQ_STATUS_EVENT_LSB);

    always @(*) begin
        case ({rd_addr[9:2], 2'b00})
            AXDZ_QREG_Q_INFO[9:0]:         rd_data = q_info;
            AXDZ_QREG_Q_STATUS[9:0]:       rd_data = q_status;
            AXDZ_QREG_Q_CFG[9:0]:          rd_data = q_cfg_word;
            AXDZ_QREG_SQ_BASE_LO[9:0]:     rd_data = SHARED_ADDR_READ != 0 ? 32'd0 : cfg_sq_base[31:0];
            AXDZ_QREG_SQ_BASE_HI[9:0]:     rd_data = sq_hi_read;
            AXDZ_QREG_CQ_BASE_LO[9:0]:     rd_data = SHARED_ADDR_READ != 0 ? 32'd0 : cfg_cq_base[31:0];
            AXDZ_QREG_CQ_BASE_HI[9:0]:     rd_data = cq_hi_read;
            AXDZ_QREG_STATUS_ADDR_LO[9:0]: rd_data = SHARED_ADDR_READ != 0 ? 32'd0 : cfg_status_addr[31:0];
            AXDZ_QREG_STATUS_ADDR_HI[9:0]: rd_data = status_hi_read;
            AXDZ_QREG_RING_SIZE[9:0]:      rd_data = ring_word;
            AXDZ_QREG_EPOCH[9:0]:          rd_data = cfg_epoch;         // 0 without C_EPOCH
            AXDZ_QREG_MAX_PACKET[9:0]:     rd_data = cfg_max_packet;    // 0 without C_MAXP
            AXDZ_QREG_Q_ATTR[9:0]:         rd_data = C_ATTR ? attr_word : 32'd0;
            AXDZ_QREG_SQ_PRODUCER[9:0]:    rd_data = sq_producer;
            AXDZ_QREG_SQ_CONSUMER[9:0]:    rd_data = sq_consumer;
            AXDZ_QREG_CQ_PRODUCER[9:0]:    rd_data = cq_producer;
            AXDZ_QREG_CQ_CONSUMER[9:0]:    rd_data = cq_consumer;
            AXDZ_QREG_IRQ_STATUS[9:0]:     rd_data = irq_status;
            AXDZ_QREG_IRQ_MASK[9:0]:       rd_data = {27'd0, irq_mask};
            AXDZ_QREG_MOD_COUNT[9:0]:      rd_data = C_MOD ? mod_count : 32'd0;
            AXDZ_QREG_MOD_IDLE_US[9:0]:    rd_data = C_MOD ? mod_idle : 32'd0;
            AXDZ_QREG_MOD_AGE_US[9:0]:     rd_data = C_MOD ? mod_age : 32'd0;
            default:                       rd_data = 32'd0;     // Q_CMD, IRQ_ARM, counters, reserved
        endcase
    end

`ifndef SYNTHESIS
    reg wr_prev;                        // 0 from the first clock in reset
    wire [31:0] st_span = cq_issued - cq_producer;
    always @(posedge clk) begin
        if (rst_n && st_span > (32'd1 << RLX))
            $error("queue_csr: cq_issued more than a ring ahead of cq_producer");
        if (rst_n && fault && (s_dis || s_cfg || s_qui))
            $error("queue_csr: frontend fault outside RUNNING, STOPPING and FAULT");
        if (rst_n && wr_en && wr_prev)
            $error("queue_csr: writes on two clocks in a row");
        if (rst_n && SHARED_DOORBELL != 0 && (db_sq || db_cq) &&
            (shared_bell_legal !== (!db_far && db_adv <= db_room) || wr_data !== db_val))
            $error("queue_csr: shared doorbell check or write data disagrees with local state");
        wr_prev <= rst_n && wr_en;
    end
`endif

    // unimplemented bits of the packed words read back 0
    wire unused_ok = &{1'b0, wr_addr[1:0], rd_addr[1:0], q_cfg_new, ring_new, attr_new, mask_new,
                       sq_occ[31:OW], cq_avail[31:OW]};

endmodule
