// axidmaZero - command arbiter in front of one mover
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// Lets N frontends share one mover's command and result ports (docs/
// movers.md sections 2 and 7). In a merged build: the SQ fetchers and the
// TX payload reads on the read mover, the CQ publishers and the RX payload
// writes on the write mover. The merged AXI master itself is wiring: the
// read mover owns AR/R, the write mover AW/W/B.
//
//   - Arbitration per command: requesters with their PRIO bit set (queue
//     traffic, which is bounded by the payload work it serves) win over
//     the others; round robin inside each class, from the requester after
//     the last one of that class granted (one mask per class, so
//     grants of the other class never skip anyone). A requester whose
//     command is waiting is granted within (its class size - 1) commands
//     of its class.
//   - A chain of a CHAIN requester stays together: after its command with
//     JOIN set, only it is granted, whatever its class, until it gives the
//     command without JOIN. With DRE, a JOIN command's result waits for
//     the beat it shares with the next command (movers.md section 7), and
//     every later result waits behind it; other commands taken in between
//     could use up the mover's credits and leave the chain's next command
//     no room (a deadlock). A frontend issues a chain whole (section 4),
//     so the others wait for one chain at most. A chain counts as one
//     grant in the bound above. Set CHAIN for the requesters that send
//     JOIN chains to a DRE mover; without DRE a JOIN command never waits
//     for the next one, and with CHAIN 0 the lock is not built.
//   - Commands pass a two-entry skid register, so rq_cmd_ready depends
//     only on registered state and the valids (no path from the mover's
//     cmd_ready into the frontends). One command per clock while the
//     mover takes them.
//   - Results come back in command order (movers.md section 7): the
//     requester of each command the mover took is queued and the result
//     goes to the oldest one. RESULT.READY of that requester is passed
//     through, so a requester that holds it low holds every result behind
//     it, as one frontend holding its own results would.
//   - Commands and results pass unchanged (TID, GEN, TAG).
//   - rq_res_addr (ADDR_BITS > 0): the address of the result's first
//     failing byte, the command's ADDR plus the result's ERR_OFFSET
//     (ADDR itself when the result is OKAY or a window violation), for
//     the core's FAULT_ADDR (abi.md section 12). The requester queue
//     keeps each command's low ADDR_BITS address bits; ADDR_BITS = 0
//     keeps none and rq_res_addr reads 0.
//   - idle: no command held here and no result owed.
//
// CMD_LOG2 must be the mover's: the requester queue holds one entry per
// command the mover can have outstanding (asserted in simulation).

`timescale 1ns/1ps

module axidmaz_cmd_arb #(
    parameter integer N        = 2,         // requesters, 1..32
    parameter [31:0]  PRIO     = 32'd0,     // bit i: requester i is in the high class
    parameter integer CMD_LOG2 = 4,         // the mover's outstanding commands, log2
    parameter [31:0]  CHAIN    = 32'd0,     // bit i: requester i's JOIN chains keep the grant
    parameter integer ADDR_BITS = 0,        // command address bits kept for rq_res_addr (0, or 32..64)
    // derived, do not override
    parameter integer IW       = (N > 1) ? $clog2(N) : 1
) (
    input  wire              clk,
    input  wire              rst_n,

    // frontends: requester i on bit i / slice i
    input  wire [N-1:0]      rq_cmd_valid,
    output wire [N-1:0]      rq_cmd_ready,
    input  wire [160*N-1:0]  rq_cmd_data,
    output wire [N-1:0]      rq_res_valid,
    input  wire [N-1:0]      rq_res_ready,
    output wire [111:0]      rq_res_data,
    output wire [63:0]       rq_res_addr,   // first failing byte of the result (ADDR_BITS > 0)

    // mover
    output reg               m_cmd_valid,
    input  wire              m_cmd_ready,
    output reg  [159:0]      m_cmd_data,
    input  wire              m_res_valid,
    output wire              m_res_ready,
    input  wire [111:0]      m_res_data,

    output wire              idle
);

`include "axidmazero_mover.vh"
`include "axidmaz_check.vh"

    localparam integer CW = 160;
    localparam integer D  = 1 << CMD_LOG2;

    generate
        `AXDZ_CHECK(bad_n, N < 1 || N > 32, "N must be 1..32 requesters")
        `AXDZ_CHECK(bad_prio, N < 32 && (PRIO >> N) != 32'd0, "PRIO must have a bit per requester only")
        `AXDZ_CHECK(bad_chain, N < 32 && (CHAIN >> N) != 32'd0, "CHAIN must have a bit per requester only")
        `AXDZ_CHECK(bad_cmds, CMD_LOG2 < 1 || D > AXDZ_MV_MAX_CMDS,
                    "2**CMD_LOG2 outstanding commands must be 2..max_cmds")
        `AXDZ_CHECK(bad_abits, ADDR_BITS != 0 && (ADDR_BITS < 32 || ADDR_BITS > 64),
                    "ADDR_BITS must be 0 or 32..64")
        `AXDZ_CHECK(bad_words, AXDZ_MV_CMD_WIDTH != CW || AXDZ_MV_RESULT_WIDTH != 112,
                    "mover word widths changed: update the ports")
    endgenerate

    // ---- arbitration ----
    localparam [N-1:0] HI = PRIO[N-1:0];
    localparam [N-1:0] CH = CHAIN[N-1:0];

    // lock: every requester, or only the requester of an open chain (its
    // class then follows from its own valid)
    reg  [N-1:0] lock;

    wire [N-1:0] req    = rq_cmd_valid & lock;
    wire [N-1:0] hi_req = req & HI;
    wire         use_hi = |hi_req;
    wire [N-1:0] elig   = use_hi ? hi_req : req;

    // each class's mask: the requesters after the last one of the class
    // granted; the grant is the lowest eligible requester inside the
    // mask, else the lowest eligible one (lowest set bit: the carry
    // chain), and the command is an AND-OR of the one-hot grant
    reg  [N-1:0]  mask_hi, mask_lo;
    wire [N-1:0]  mask   = use_hi ? mask_hi : mask_lo;
    wire [N-1:0]  in_m   = elig & mask;
    wire [N-1:0]  cand   = (|in_m) ? in_m : elig;
    wire [N-1:0]  gnt    = cand & (~cand + 1'b1);
    wire [N-1:0]  above  = ~(gnt | (gnt - 1'b1));
    wire          found  = |elig;

    reg  [IW-1:0] pick;
    reg  [CW-1:0] in_data;
    reg           chain_open;           // the grant opens or continues a chain
    integer       k;

    always @* begin
        pick       = {IW{1'b0}};
        in_data    = {CW{1'b0}};
        chain_open = 1'b0;
        for (k = 0; k < N; k = k + 1) begin
            pick       = pick | ({IW{gnt[k]}} & k[IW-1:0]);
            in_data    = in_data | ({CW{gnt[k]}} & rq_cmd_data[k*CW +: CW]);
            chain_open = chain_open | (gnt[k] & CH[k] & rq_cmd_data[k*CW + AXDZ_MV_CMD_JOIN_LSB]);
        end
    end

    // ---- skid register ----
    reg           s_valid;
    reg  [CW-1:0] s_data;
    reg  [IW-1:0] s_id, o_id;

    wire          in_ready = !s_valid;
    wire          acc      = found && in_ready;
    wire          m_hs     = m_cmd_valid && m_cmd_ready;

    assign rq_cmd_ready = in_ready ? gnt : {N{1'b0}};

    // (the data registers load whenever they are free; what they hold
    // with VALID low does not matter)
    always @(posedge clk) begin
        if (!m_cmd_valid || m_cmd_ready) begin
            m_cmd_data <= s_valid ? s_data : in_data;
            o_id       <= s_valid ? s_id : pick;
        end else if (!s_valid) begin
            s_data <= in_data;
            s_id   <= pick;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            m_cmd_valid <= 1'b0;
            s_valid     <= 1'b0;
            mask_hi     <= {N{1'b0}};
            mask_lo     <= {N{1'b0}};
            lock        <= {N{1'b1}};
        end else begin
            if (!m_cmd_valid || m_cmd_ready) begin
                m_cmd_valid <= s_valid || acc;
                s_valid     <= 1'b0;
            end else if (acc) begin
                s_valid     <= 1'b1;
            end
            if (acc && use_hi)
                mask_hi <= above;
            if (acc && !use_hi)
                mask_lo <= above;
            if (acc)
                lock <= chain_open ? gnt : {N{1'b1}};
        end
    end

    // ---- requester queue: who gets the next result ----
    reg  [IW-1:0]       rq_mem [0:D-1];
    reg  [CMD_LOG2-1:0] rq_w, rq_r;
    reg  [CMD_LOG2:0]   rq_n;

    wire [IW-1:0] head = rq_mem[rq_r];
    wire          owed = rq_n != {(CMD_LOG2+1){1'b0}};
    wire          r_hs = m_res_valid && m_res_ready;

    always @(posedge clk) begin
        if (m_hs)
            rq_mem[rq_w] <= o_id;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            rq_w <= {CMD_LOG2{1'b0}};
            rq_r <= {CMD_LOG2{1'b0}};
            rq_n <= {(CMD_LOG2+1){1'b0}};
        end else begin
            if (m_hs)
                rq_w <= rq_w + 1'b1;
            if (r_hs)
                rq_r <= rq_r + 1'b1;
            rq_n <= rq_n + {{CMD_LOG2{1'b0}}, m_hs} - {{CMD_LOG2{1'b0}}, r_hs};
        end
    end

    genvar g;
    generate
        for (g = 0; g < N; g = g + 1) begin : g_res
            assign rq_res_valid[g] = m_res_valid && owed && head == g;
        end
    endgenerate
    assign m_res_ready = owed && rq_res_ready[head];
    assign rq_res_data = m_res_data;

    // ---- command addresses, beside the requester queue ----
    generate
        if (ADDR_BITS > 0) begin : g_addr
            reg  [ADDR_BITS-1:0] a_mem [0:D-1];
            reg  [63:0]          base;
            always @(posedge clk)
                if (m_hs)
                    a_mem[rq_w] <= m_cmd_data[AXDZ_MV_CMD_ADDR_LSB +: ADDR_BITS];
            always @* begin
                base                = 64'd0;
                base[ADDR_BITS-1:0] = a_mem[rq_r];
            end
            assign rq_res_addr = base + {32'd0, m_res_data[AXDZ_MV_RESULT_ERR_OFFSET_LSB +: 32]};
        end else begin : g_no_addr
            assign rq_res_addr = 64'd0;
        end
    endgenerate

    assign idle = !m_cmd_valid && !s_valid && !owed;

    always @(posedge clk) begin
        if (rst_n && m_hs && rq_n == D[CMD_LOG2:0] && !r_hs)
            $error("cmd_arb: more commands outstanding than CMD_LOG2 allows (it must be the mover's)");
        if (rst_n && m_res_valid && !owed)
            $error("cmd_arb: a result without a command");
    end

endmodule
