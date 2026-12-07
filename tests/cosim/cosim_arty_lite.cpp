// axidmaZero - co-simulation of the Arty lite hardware test
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The board test (fpga/arty_a7/host/hwtest_lite.c, the lite C driver
// inside it) against the Verilated harness core
// (fpga/arty_a7/rtl/axidmaz_arty_lite_core.v), before any bitstream. This
// file stands in for what the board has around the harness: the fcapz
// bridge (AXI4 single and burst transfers on the host port, bursts of at
// most 16 beats inside 4 KiB, as hw_test_lite.py issues them) and the
// DP83848 (MDIO registers; MII TX looped to RX while BMCR.LOOPBACK is
// set, as the PHY does; 25 MHz MII clocks).
//
//     cosim_lite_arty <seed> [tests]   built and run by scripts/run_cosim.py
//
// The test runs twice without a reset in between, as hw_test_lite.py
// --loops does: the second run adopts the channels the first left, and
// takes the slow-bus path of the board (ops.slow_bus).

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>

#include "Vaxidmaz_arty_lite_core.h"
#include "verilated.h"
#include "hwtest_lite.h"

double sc_time_stamp() { return 0; }

namespace {

std::unique_ptr<Vaxidmaz_arty_lite_core> top;
uint64_t cycles;
const uint64_t CYCLE_LIMIT = 400000000ull;
volatile int32_t bus_abort;

// --- DP83848 model -----------------------------------------------------------
// Clause 22 MDIO at address 1: the master drives on MDC falling edges and
// samples on rising ones; the PHY drives read data after a falling edge.
struct Phy {
    uint16_t regs[32] = {};
    bool mdc_d = false;
    int ones = 0, nbits = 0;
    uint32_t hdr = 0;                // ST, OP, PHYAD, REGAD as they arrive
    bool in_frame = false, reading = false, writing = false;
    int out_left = 0;                // read: TA and data bits still to drive
    uint32_t out = 0;
    int wbits = 0;
    uint32_t wdata = 0;
    bool mdio_drive = true;          // the line as the PHY leaves it (pulled up)
    uint64_t reads = 0, writes = 0;

    Phy()
    {
        regs[0] = 0x3100;            // BMCR: 100M, autoneg, full duplex
        regs[1] = 0x7849;
        regs[2] = 0x2000;            // PHYIDR1
        regs[3] = 0x5C90;
    }
    bool loopback() const { return regs[0] & 0x4000; }

    void edge(bool mdc, bool line)
    {
        if (mdc && !mdc_d) {         // rising: sample
            int b = line ? 1 : 0;
            if (writing) {
                wdata = (wdata << 1) | b;
                if (++wbits == 18) {             // TA + 16 data
                    uint32_t reg = hdr & 31;
                    if (((hdr >> 5) & 31) == 1) regs[reg] = (uint16_t)wdata;
                    writes++;
                    writing = false;
                    in_frame = false;
                    ones = 0;
                }
            } else if (reading) {
                // the master's samples of our bits; nothing to collect
            } else if (!in_frame) {
                if (b) ones++;
                else if (ones >= 32) { in_frame = true; hdr = 0; nbits = 1; }   // ST's 0
                else ones = 0;
            } else {
                hdr = (hdr << 1) | b;
                if (++nbits == 14) {     // ST(2) OP(2) PHYAD(5) REGAD(5)
                    uint32_t op = (hdr >> 10) & 3, st = hdr >> 12;
                    bool me = ((hdr >> 5) & 31) == 1;
                    if (st == 1 && op == 2) {        // read
                        reading = true;
                        out = regs[hdr & 31];
                        out_left = 18;               // TA (Z, 0), 16 data
                        if (me) reads++;
                        rd_me = me;
                    } else if (st == 1 && op == 1) {
                        writing = true;
                        wbits = 0;
                        wdata = 0;
                    } else {
                        in_frame = false;
                        ones = 0;
                    }
                }
            }
        }
        if (!mdc && mdc_d && reading) {  // falling: drive the next bit
            if (out_left == 0) {
                reading = false;
                in_frame = false;
                ones = 0;
                mdio_drive = true;
            } else {
                int k = --out_left;      // 17: TA Z, 16: TA 0, 15..0 data
                if (!rd_me) mdio_drive = true;
                else if (k == 17) mdio_drive = true;
                else if (k == 16) mdio_drive = false;
                else mdio_drive = (out >> k) & 1;
            }
        }
        mdc_d = mdc;
    }
    bool rd_me = false;
} phy;

// --- clock ---------------------------------------------------------------------

void eval_inputs()
{
    // MII: 25 MHz from the 100 MHz clock, both directions; PHY loopback
    bool mii_clk = (cycles >> 1) & 1;
    top->mii_tx_clk = mii_clk;
    top->mii_rx_clk = mii_clk;
    bool lb = phy.loopback();
    top->mii_rxd = lb ? top->mii_txd : 0;
    top->mii_rx_dv = lb && top->mii_tx_en;
    top->mii_crs = lb && top->mii_tx_en;
    top->mii_rx_er = 0;
    top->mii_col = 0;
    bool line = top->mdio_oe ? (bool)top->mdio_o : phy.mdio_drive;
    top->mdio_i = line;
}

void tick()
{
    eval_inputs();
    top->clk = 0;
    top->eval();
    eval_inputs();
    top->clk = 1;
    top->eval();
    cycles++;
    bool line = top->mdio_oe ? (bool)top->mdio_o : phy.mdio_drive;
    phy.edge(top->mdc, line);
    if (cycles >= CYCLE_LIMIT) {
        std::fprintf(stderr, "FAIL cycle limit\n");
        top->final();
        top.reset();             // before the context goes at exit
        std::exit(1);
    }
}

void ticks(uint64_t n) { while (n--) tick(); }

// --- host port: the bridge's AXI4 transfers ------------------------------------

uint32_t axi_write(uint32_t addr, const uint32_t *d, uint32_t n)
{
    top->s_axi_awaddr = addr;
    top->s_axi_awlen = n - 1;
    top->s_axi_awvalid = 1;
    while (true) { eval_inputs(); top->clk = 0; top->eval(); bool hs = top->s_axi_awready; tick(); if (hs) break; }
    top->s_axi_awvalid = 0;
    for (uint32_t i = 0; i < n; i++) {
        top->s_axi_wdata = d[i];
        top->s_axi_wstrb = 0xF;
        top->s_axi_wlast = i + 1 == n;
        top->s_axi_wvalid = 1;
        while (true) { eval_inputs(); top->clk = 0; top->eval(); bool hs = top->s_axi_wready; tick(); if (hs) break; }
    }
    top->s_axi_wvalid = 0;
    top->s_axi_bready = 1;
    uint32_t resp;
    while (true) {
        eval_inputs(); top->clk = 0; top->eval();
        bool hs = top->s_axi_bvalid;
        resp = top->s_axi_bresp;
        tick();
        if (hs) break;
    }
    top->s_axi_bready = 0;
    return resp;
}

uint32_t axi_read(uint32_t addr, uint32_t *d, uint32_t n)
{
    top->s_axi_araddr = addr;
    top->s_axi_arlen = n - 1;
    top->s_axi_arvalid = 1;
    while (true) { eval_inputs(); top->clk = 0; top->eval(); bool hs = top->s_axi_arready; tick(); if (hs) break; }
    top->s_axi_arvalid = 0;
    top->s_axi_rready = 1;
    uint32_t worst = 0;
    for (uint32_t i = 0; i < n;) {
        eval_inputs(); top->clk = 0; top->eval();
        bool hs = top->s_axi_rvalid;
        if (hs) {
            d[i] = top->s_axi_rdata;
            if (top->s_axi_rresp > worst) worst = top->s_axi_rresp;
            if ((bool)top->s_axi_rlast != (i + 1 == n)) {
                std::fprintf(stderr, "FAIL host RLAST on beat %u of %u\n", i, n);
                std::exit(1);
            }
            i++;
        }
        tick();
    }
    top->s_axi_rready = 0;
    return worst;
}

void bus_error(const char *what, uint32_t addr, uint32_t resp)
{
    std::fprintf(stderr, "bus error: %s %#x resp %u\n", what, addr, resp);
    bus_abort = 1;
}

extern "C" {
uint32_t op_rd32(uint32_t addr)
{
    uint32_t v;
    if (uint32_t r = axi_read(addr, &v, 1)) bus_error("read", addr, r);
    return v;
}
void op_wr32(uint32_t addr, uint32_t val)
{
    if (uint32_t r = axi_write(addr, &val, 1)) bus_error("write", addr, r);
}
// bursts of at most 16 beats that stay inside 4 KiB, as the bridge's
void op_rd_block(uint32_t addr, uint32_t *buf, uint32_t words)
{
    while (words) {
        uint32_t n = 16 - ((addr >> 2) & 15);
        if (n > words) n = words;
        if (uint32_t r = axi_read(addr, buf, n)) bus_error("burst read", addr, r);
        addr += 4 * n; buf += n; words -= n;
    }
}
void op_wr_block(uint32_t addr, const uint32_t *buf, uint32_t words)
{
    while (words) {
        uint32_t n = 16 - ((addr >> 2) & 15);
        if (n > words) n = words;
        if (uint32_t r = axi_write(addr, buf, n)) bus_error("burst write", addr, r);
        addr += 4 * n; buf += n; words -= n;
    }
}
// the PHY model needs no real time: long waits are cut to 50 us
void op_delay_us(uint32_t us) { ticks(100ull * (us < 50 ? us : 50)); }
void op_log(const char *line) { std::printf("%s\n", line); std::fflush(stdout); }
}

}  // namespace

int main(int argc, char **argv)
{
    uint32_t seed = argc > 1 ? (uint32_t)std::strtoul(argv[1], nullptr, 0) : 1;
    uint32_t sel = argc > 2 ? (uint32_t)std::strtoul(argv[2], nullptr, 0) : HW_T_ALL;
    Verilated::commandArgs(argc, argv);
    top = std::make_unique<Vaxidmaz_arty_lite_core>();
    std::printf("axidmaZero Arty lite hardware test, co-simulation, seed %u\n", seed);
    top->rst_n = 0;
    ticks(32);
    top->rst_n = 1;
    ticks(4);
    axdz_hw_ops_t ops = {op_rd32, op_wr32, op_rd_block, op_wr_block, op_delay_us, op_log, &bus_abort, 0};
    uint32_t rc = axdz_hwtest_lite_run(&ops, sel, seed);
    if (rc == 0) {
        std::printf("--- again, as over JTAG (slow bus), from where the first run left the core\n");
        ops.slow_bus = 1;
        rc = axdz_hwtest_lite_run(&ops, sel, seed + 1);
    }
    std::printf("MDIO: %llu reads, %llu writes at the PHY\n", (unsigned long long)phy.reads,
                (unsigned long long)phy.writes);
    top->final();
    top.reset();
    if (rc) {
        std::printf("FAIL (test %#x) at cycle %llu\n", rc, (unsigned long long)cycles);
        return 1;
    }
    std::printf("ALL PASS (%llu cycles)\n", (unsigned long long)cycles);
    return 0;
}
