// axidmaZero - C driver co-simulation harness, lite personality
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The real lite driver (sw/baremetal/src/axidmazero_lite.c, built as C)
// against the Verilated lite core (axidmaz_lite_core), either tier:
//   - MMIO is an AXI4-Lite master on s_axil; the delay hook advances the
//     clock, so the driver's bounded waits are simulated time.
//   - DMA addresses are synthetic, not host pointers (DMA_BASE: inside 32
//     bits, or above 4 GiB for a core built with ADDR_BITS above 32, whose
//     channels then work in DMA_BASE's ADDR_HI window), and map to device
//     memory behind an AXI4 slave with random ready, data and write
//     response delays. A write lands in
//     device memory when its response is given.
//   - The CPU and device views of DMA memory are separate: cache clean
//     copies 64-byte CPU lines to the device, invalidate copies device
//     lines back, so a missing maintenance call reads or sends stale data.
//   - Streams: a random-ready sink on the TX channel, a random-gap source
//     on the RX channel that can pause inside a packet.
//   - Built with COSIM_EMAC, the top is cosim_lite_emac_top.v: the streams
//     go through emacZero's MAC in MII loopback, the MAC's CSRs sit at
//     MAC_BASE and MII rx_er can be forced during chosen frames.
// Usage: cosim_lite [seed]. Exit status 0 when every test passes.

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <random>
#include <vector>

#ifdef COSIM_EMAC
#include "Vaxidmaz_cosim_lite_emac.h"
typedef Vaxidmaz_cosim_lite_emac Top;
#else
#include "Vaxidmaz_lite_core.h"
typedef Vaxidmaz_lite_core Top;
#endif
#include "verilated.h"

#include "axidmazero.h"
#include "axidmazero_lite.h"

#ifndef COSIM_CLK_HZ
#error "build with -DCOSIM_CLK_HZ=<the core's CLK_HZ>"
#endif

double sc_time_stamp() { return 0; }

namespace {

const uintptr_t CSR_BASE = 0x40000000u;        // CPU address of the CSR window
#ifndef COSIM_DMA_BASE
#define COSIM_DMA_BASE 0x80000000ull
#endif
#ifndef COSIM_ADDR_BITS
#define COSIM_ADDR_BITS 32u                    // the core's ADDR_BITS
#endif
const uint64_t DMA_BASE = COSIM_DMA_BASE;      // device address of cpu_mem[0]
const uint32_t WINDOW = (uint32_t)(DMA_BASE >> 32);
const size_t MEM_BYTES = 4u << 20;
const uint32_t LINE = 64;                      // cache line
const uint64_t CYCLE_LIMIT = 200000000ull;
#ifdef COSIM_EMAC
const uintptr_t MAC_BASE = 0x40010000u;        // CPU address of the MAC's CSRs
const uint32_t MAC_WINDOW = 256;
#endif

Top *top;
uint64_t cycles;
std::mt19937 rng;
alignas(4096) uint8_t cpu_mem[MEM_BYTES];
uint8_t dev_mem[MEM_BYTES];
size_t heap_top;
const char *cur_test = "";

[[noreturn]] void fail(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    std::fprintf(stderr, "FAIL [%s] cycle %llu: ", cur_test, (unsigned long long)cycles);
    std::vfprintf(stderr, fmt, ap);
    std::fprintf(stderr, "\n");
    va_end(ap);
    std::exit(1);
}

#define CHECK(cond, ...) do { if (!(cond)) fail(__VA_ARGS__); } while (0)

bool chance(double p) { return std::uniform_real_distribution<double>(0.0, 1.0)(rng) < p; }
uint32_t urand(uint32_t lo, uint32_t hi) { return std::uniform_int_distribution<uint32_t>(lo, hi)(rng); }

// --- device memory and the AXI4 slave ---------------------------------------

bool dev_range(uint64_t a, uint64_t n) { return a >= DMA_BASE && a - DMA_BASE + n <= MEM_BYTES; }

// Accesses in [err_lo, err_hi) answer err_resp (error injection).
uint64_t err_lo, err_hi;
uint32_t err_resp = 2;               // SLVERR; 3 DECERR
bool err_hit(uint64_t a, uint64_t n) { return a < err_hi && a + n > err_lo; }

struct Burst { uint64_t addr; uint32_t len; uint32_t beat; uint32_t delay; };
std::deque<Burst> ar_q, aw_q;
struct WBeat { uint32_t data; uint8_t strb; bool last; };
std::deque<WBeat> w_q;
struct BResp { uint64_t addr; std::vector<WBeat> beats; uint32_t delay; bool err; };
std::deque<BResp> b_q;
double p_ready = 0.7, p_rvalid = 0.8;
uint32_t max_delay = 12, min_delay = 0;
uint32_t lat_delay;                 // throughput: fixed burst latency (argv[2])
uint32_t max_burst;                  // LITE_LIMITS.MAX_BURST, checked on AR and AW
bool r_held, b_held;                 // a response on offer is held until accepted
// a request or beat offered and not taken: VALID and its payload hold until the handshake
struct Stall { bool on; uint64_t addr; uint32_t len, data, strb; bool last; } ar_st, aw_st, w_st, tx_st;
uint32_t r_data, r_resp, b_resp;
bool r_last;
uint64_t rd_err_beats, wr_err_bursts;
#ifndef COSIM_LITE_OUTSTANDING
#define COSIM_LITE_OUTSTANDING 1u
#endif
size_t max_rd_inflight, max_wr_inflight;    // most bursts seen in flight
// long stalls: each channel (AR, AW, W ready; R, B first offer) starts a
// hold of hold_max/4..hold_max cycles with chance p_hold per cycle. A
// response already on offer stays on offer.
enum { H_AR, H_AW, H_W, H_R, H_B, H_N };
double p_hold = 0;
uint32_t hold_max = 0;
uint32_t hold[H_N];

void axi_drive()
{
    for (uint32_t &h : hold) {
        if (h)
            h--;
        else if (p_hold > 0 && chance(p_hold))
            h = urand(hold_max / 4, hold_max);
    }
    top->m_axi_arready = !hold[H_AR] && chance(p_ready);
    top->m_axi_awready = !hold[H_AW] && chance(p_ready);
    top->m_axi_wready = !hold[H_W] && chance(p_ready);
    if (!r_held && !hold[H_R] && !ar_q.empty() && ar_q.front().delay == 0 && chance(p_rvalid)) {
        const Burst &b = ar_q.front();
        uint64_t a = b.addr + 4ull * b.beat;
        bool err = !dev_range(a, 4) || err_hit(a, 4);
        r_data = 0xDEADBEEFu;
        if (!err)
            std::memcpy(&r_data, dev_mem + (a - DMA_BASE), 4);
        r_resp = err ? err_resp : 0;
        r_last = b.beat == b.len;
        r_held = true;
    }
    top->m_axi_rvalid = r_held;
    top->m_axi_rdata = r_data;
    top->m_axi_rresp = r_resp;
    top->m_axi_rlast = r_last;
    if (!b_held && !hold[H_B] && !b_q.empty() && b_q.front().delay == 0 && chance(p_rvalid)) {
        b_resp = b_q.front().err ? err_resp : 0;
        b_held = true;
    }
    top->m_axi_bvalid = b_held;
    top->m_axi_bresp = b_resp;
}

void axi_edge(bool ar, bool aw, bool w, bool r, bool b, uint64_t araddr, uint32_t arlen, uint64_t awaddr,
              uint32_t awlen, uint32_t wdata, uint8_t wstrb, bool wlast)
{
    if (r) r_held = false;
    if (b) b_held = false;
    for (auto &x : ar_q) if (x.delay) x.delay--;
    for (auto &x : b_q) if (x.delay) x.delay--;
    if (r) {
        rd_err_beats += r_resp != 0;
        Burst &f = ar_q.front();
        if (f.beat++ == f.len)
            ar_q.pop_front();
    }
    // docs/abi_lite.md section 14: OUTSTANDING read and write bursts in flight at most
    // (a write is in flight from AW to B; its W beats may come first)
    if (ar)
        CHECK(ar_q.size() < COSIM_LITE_OUTSTANDING, "more than %u read bursts in flight", COSIM_LITE_OUTSTANDING);
    if (aw) {
        size_t wr = b_q.size() - (b ? 1u : 0u) + aw_q.size();
        CHECK(wr < COSIM_LITE_OUTSTANDING, "more than %u write bursts in flight", COSIM_LITE_OUTSTANDING);
        max_wr_inflight = std::max<size_t>(max_wr_inflight, wr + 1);
    }
    if (ar)
        max_rd_inflight = std::max<size_t>(max_rd_inflight, ar_q.size() + 1);
    if (b) {
        BResp &f = b_q.front();
        wr_err_bursts += f.err;
        if (!f.err)
            for (size_t i = 0; i < f.beats.size(); i++)
                for (int k = 0; k < 4; k++)
                    if (f.beats[i].strb >> k & 1)
                        dev_mem[f.addr + 4 * i + k - DMA_BASE] = (uint8_t)(f.beats[i].data >> (8 * k));
        b_q.pop_front();
    }
    if (ar)
        ar_q.push_back({araddr, arlen, 0, urand(min_delay, max_delay)});
    if (aw)
        aw_q.push_back({awaddr, awlen, 0, 0});
    if (w)
        w_q.push_back({wdata, wstrb, wlast});
    // a write burst is complete once its address and all its beats are in
    while (!aw_q.empty() && w_q.size() >= aw_q.front().len + 1u) {
        Burst a = aw_q.front();
        aw_q.pop_front();
        BResp br{a.addr, {}, urand(min_delay, max_delay), false};
        for (uint32_t i = 0; i <= a.len; i++) {
            br.beats.push_back(w_q.front());
            CHECK(w_q.front().last == (i == a.len), "WLAST on beat %u of a %u-beat burst", i, a.len + 1);
            CHECK(w_q.front().strb != 0, "empty WSTRB");
            w_q.pop_front();
        }
        uint64_t n = 4ull * (a.len + 1);
        br.err = !dev_range(a.addr, n) || err_hit(a.addr, n);
        b_q.push_back(br);
    }
}

// --- streams -----------------------------------------------------------------

struct Packet { std::vector<uint8_t> data; int err_at; };
std::deque<std::vector<uint8_t>> tx_out;   // packets the sink received
std::vector<uint8_t> tx_cur;
double p_sink = 0.8, p_src = 0.8;
bool sink_hold_last;                 // the TX sink refuses a beat with TLAST

std::deque<Packet> rx_in;            // packets for the source, front in progress
size_t rx_pos;
size_t hold_at = SIZE_MAX;           // the source pauses before this byte of the front packet
bool src_held;
uint64_t rx_taken;                   // packets fully handed to the core
uint64_t tx_beats, rx_beats;         // stream handshakes, for throughput

#ifdef COSIM_EMAC
// MII rx_er is forced during the frames bad_frame() names: frame f's
// error starts er_at clocks after its TX_EN rises and lasts one MII clock
std::function<bool(uint64_t)> bad_frame;
uint64_t mii_frames;
bool mii_tx_en_d;
uint32_t er_at, er_left;

void stream_drive()
{
    if ((cycles & 1) == 0) top->mii_clk ^= 1;
    top->rx_er_inject = er_left && er_at == 0;
}

void mii_edge()
{
    bool en = top->mii_tx_en;
    if (en && !mii_tx_en_d) {
        er_left = bad_frame && bad_frame(mii_frames) ? 4 : 0;
        er_at = urand(80, 500);      // inside the shortest frame (64 bytes after a 16-nibble preamble)
        mii_frames++;
    } else if (er_left) {
        if (er_at) er_at--;
        else er_left--;
    }
    mii_tx_en_d = en;
}
#else
void stream_drive()
{
    top->m_axis_tready = chance(p_sink) && !(sink_hold_last && top->m_axis_tlast);
    if (!src_held && !rx_in.empty() && rx_pos != hold_at && chance(p_src)) {
        const Packet &p = rx_in.front();
        top->s_axis_tdata = p.data[rx_pos];
        top->s_axis_tlast = rx_pos + 1 == p.data.size();
        top->s_axis_tuser = p.err_at == (int)rx_pos;
        src_held = true;
    }
    top->s_axis_tvalid = src_held;
}
#endif

void stream_edge(bool tx, uint8_t tdata, bool tlast, bool rx)
{
    tx_beats += tx;
    rx_beats += rx;
    if (tx) {
        tx_cur.push_back(tdata);
        if (tlast) {
            tx_out.push_back(tx_cur);
            tx_cur.clear();
        }
    }
    if (rx) {
        src_held = false;
        if (++rx_pos == rx_in.front().data.size()) {
            rx_in.pop_front();
            rx_pos = 0;
            hold_at = SIZE_MAX;
            rx_taken++;
        }
    }
}

// --- clock and AXI4-Lite master ---------------------------------------------

struct Lite {
    bool aw, w, b, ar, r;            // channel still owed
    uint32_t rdata;
    uint32_t bresp, rresp;
} lite;

void tick()
{
    stream_drive();
    axi_drive();
    top->s_axil_awvalid = lite.aw;
    top->s_axil_wvalid = lite.w;
    top->s_axil_bready = lite.b;
    top->s_axil_arvalid = lite.ar;
    top->s_axil_rready = lite.r;
    top->clk = 0;
    top->eval();

    // handshakes at this rising edge
    bool ar = top->m_axi_arvalid && top->m_axi_arready, aw = top->m_axi_awvalid && top->m_axi_awready;
    bool w = top->m_axi_wvalid && top->m_axi_wready, r = top->m_axi_rvalid && top->m_axi_rready;
    bool b = top->m_axi_bvalid && top->m_axi_bready;
    uint64_t araddr = top->m_axi_araddr, awaddr = top->m_axi_awaddr;
    uint32_t arlen = top->m_axi_arlen, awlen = top->m_axi_awlen, wdata = top->m_axi_wdata;
    uint8_t wstrb = top->m_axi_wstrb;
    bool wlast = top->m_axi_wlast;
    // docs/abi_lite.md section 10: INCR bursts of 4-byte beats, fixed attributes
    if (ar) {
        CHECK(top->m_axi_arburst == 1 && top->m_axi_arsize == 2 && (araddr & 3) == 0 && arlen + 1 <= max_burst,
              "AR addr %#llx size %u len %u burst %u", (unsigned long long)araddr, top->m_axi_arsize, arlen,
              top->m_axi_arburst);
        CHECK(top->m_axi_arcache == 2 && top->m_axi_arprot == 0 && top->m_axi_arlock == 0 && top->m_axi_arqos == 0,
              "AR attributes");
        CHECK((araddr >> 12) == ((araddr + 4ull * arlen) >> 12), "read burst %#llx+%u crosses 4 KiB",
              (unsigned long long)araddr, arlen);
    }
    if (aw) {
        CHECK(top->m_axi_awburst == 1 && top->m_axi_awsize == 2 && (awaddr & 3) == 0 && awlen + 1 <= max_burst,
              "AW addr %#llx size %u len %u burst %u", (unsigned long long)awaddr, top->m_axi_awsize, awlen,
              top->m_axi_awburst);
        CHECK(top->m_axi_awcache == 2 && top->m_axi_awprot == 0 && top->m_axi_awlock == 0 && top->m_axi_awqos == 0,
              "AW attributes");
        CHECK((awaddr >> 12) == ((awaddr + 4ull * awlen) >> 12), "write burst %#llx+%u crosses 4 KiB",
              (unsigned long long)awaddr, awlen);
    }
    auto hold = [](Stall &st, bool valid, bool ready, Stall now, const char *what) {
        if (st.on)
            CHECK(valid && now.addr == st.addr && now.len == st.len && now.data == st.data && now.strb == st.strb
                  && now.last == st.last, "%s withdrawn or changed while stalled", what);
        now.on = valid && !ready;
        st = now;
    };
    hold(ar_st, top->m_axi_arvalid, top->m_axi_arready, {false, araddr, arlen, 0, 0, false}, "AR");
    hold(aw_st, top->m_axi_awvalid, top->m_axi_awready, {false, awaddr, awlen, 0, 0, false}, "AW");
    hold(w_st, top->m_axi_wvalid, top->m_axi_wready, {false, 0, 0, wdata, wstrb, wlast}, "W");
    hold(tx_st, top->m_axis_tvalid, top->m_axis_tready,
         {false, 0, 0, top->m_axis_tdata, 0, (bool)top->m_axis_tlast}, "TX stream beat");
    bool txh = top->m_axis_tvalid && top->m_axis_tready, rxh = top->s_axis_tvalid && top->s_axis_tready;
#ifdef COSIM_EMAC
    rxh = false;                     // the MAC feeds the RX stream; the harness only watches it
#endif
    uint8_t tdata = top->m_axis_tdata;
    bool tlast = top->m_axis_tlast;
    bool law = lite.aw && top->s_axil_awready, lw = lite.w && top->s_axil_wready;
    bool lb = lite.b && top->s_axil_bvalid, lar = lite.ar && top->s_axil_arready;
    bool lr = lite.r && top->s_axil_rvalid;
    if (lb) lite.bresp = top->s_axil_bresp;
    if (lr) { lite.rdata = top->s_axil_rdata; lite.rresp = top->s_axil_rresp; }

    top->clk = 1;
    top->eval();
    cycles++;
    CHECK(cycles < CYCLE_LIMIT, "cycle limit");
    if ((cycles & 0xFFFFFFull) == 0)
        std::printf("  [heartbeat] cycle %llu, test %s\n", (unsigned long long)cycles, cur_test), std::fflush(stdout);

    axi_edge(ar, aw, w, r, b, araddr, arlen, awaddr, awlen, wdata, wstrb, wlast);
    stream_edge(txh, tdata, tlast, rxh);
#ifdef COSIM_EMAC
    mii_edge();
#endif
    if (law) lite.aw = false;
    if (lw) lite.w = false;
    if (lb) lite.b = false;
    if (lar) lite.ar = false;
    if (lr) lite.r = false;
}

uint32_t csr_off(uintptr_t addr)
{
#ifdef COSIM_EMAC
    top->lite_mac = addr >= MAC_BASE && addr - MAC_BASE < MAC_WINDOW;
    if (top->lite_mac) {
        CHECK((addr & 3) == 0, "unaligned MAC access %#llx", (unsigned long long)addr);
        return (uint32_t)(addr - MAC_BASE);
    }
#endif
    CHECK(addr >= CSR_BASE && addr - CSR_BASE < AXDZ_LITE_CSR_WINDOW_BYTES && (addr & 3) == 0,
          "MMIO outside the CSR window: %#llx", (unsigned long long)addr);
    return (uint32_t)(addr - CSR_BASE);
}

void ticks(uint64_t n) { while (n--) tick(); }

void reset_core()
{
    top->rst_n = 0;
    lite = Lite{};
    ar_q.clear(); aw_q.clear(); w_q.clear(); b_q.clear();
    r_held = b_held = false;
    ar_st = aw_st = w_st = tx_st = Stall{};
    rx_in.clear(); rx_pos = 0; src_held = false; hold_at = SIZE_MAX; rx_taken = 0;
    tx_out.clear(); tx_cur.clear();
    rd_err_beats = wr_err_bursts = 0;
    ticks(32);                       // long enough for the MII-side reset synchronizers too
    top->rst_n = 1;
    ticks(4);
}

}  // namespace

// --- platform hooks (cosim_platform.h) --------------------------------------

extern "C" {

void cosim_mmio_write32(uintptr_t addr, uint32_t val)
{
    top->s_axil_awaddr = csr_off(addr);
    top->s_axil_wdata = val;
    top->s_axil_wstrb = 0xF;
    lite.aw = lite.w = lite.b = true;
    uint32_t n = 0;
    while (lite.b) {
        tick();
        CHECK(++n < 1000, "AXI-Lite write %#x hangs", csr_off(addr));
    }
    CHECK(lite.bresp == 0, "AXI-Lite write %#x BRESP %u", csr_off(addr), lite.bresp);
}

uint32_t cosim_mmio_read32(uintptr_t addr)
{
    top->s_axil_araddr = csr_off(addr);
    lite.ar = lite.r = true;
    uint32_t n = 0;
    while (lite.r) {
        tick();
        CHECK(++n < 1000, "AXI-Lite read %#x hangs", csr_off(addr));
    }
    CHECK(lite.rresp == 0, "AXI-Lite read %#x RRESP %u", csr_off(addr), lite.rresp);
    return lite.rdata;
}

uint64_t cosim_virt_to_dma(const void *ptr)
{
    const uint8_t *p = static_cast<const uint8_t *>(ptr);
    CHECK(p >= cpu_mem && p < cpu_mem + MEM_BYTES, "VIRT_TO_DMA of a pointer outside DMA memory");
    return DMA_BASE + (uint64_t)(p - cpu_mem);
}

static void line_span(const void *ptr, size_t len, size_t *lo, size_t *hi)
{
    uint64_t a = cosim_virt_to_dma(ptr) - DMA_BASE;
    CHECK(a + len <= MEM_BYTES, "cache maintenance past DMA memory");
    *lo = a & ~(size_t)(LINE - 1);
    *hi = (a + len + LINE - 1) & ~(size_t)(LINE - 1);
}

void cosim_cache_clean(const void *ptr, size_t len)
{
    size_t lo, hi;
    line_span(ptr, len, &lo, &hi);
    std::memcpy(dev_mem + lo, cpu_mem + lo, hi - lo);
}

void cosim_cache_invalidate(const void *ptr, size_t len)
{
    size_t lo, hi;
    line_span(ptr, len, &lo, &hi);
    std::memcpy(cpu_mem + lo, dev_mem + lo, hi - lo);
}

void axdz_platform_delay_us(uint32_t us)
{
    ticks((uint64_t)us * (COSIM_CLK_HZ / 1000000u));
}

}  // extern "C"

namespace {

// --- test helpers --------------------------------------------------------------

void *dma_alloc(size_t n, size_t align)
{
    heap_top = (heap_top + align - 1) & ~(align - 1);
    CHECK(heap_top + n <= MEM_BYTES, "DMA memory exhausted");
    void *p = cpu_mem + heap_top;
    heap_top += n;
    return p;
}

axdz_lite_dev_t dev;

void wr(uint32_t off, uint32_t v) { cosim_mmio_write32(CSR_BASE + off, v); }
uint32_t rd(uint32_t off) { return cosim_mmio_read32(CSR_BASE + off); }
uint32_t creg(const axdz_lite_chan_t &ch, uint32_t off) { return rd(AXDZ_LITE_CHAN_OFFSET(ch.index) + off); }

void begin(const char *name)
{
    cur_test = name;
    std::printf("--- %s\n", name);
    std::fflush(stdout);
    reset_core();
    heap_top = 0;
    std::memset(cpu_mem, 0, MEM_BYTES);
    std::memset(dev_mem, 0, MEM_BYTES);
    err_lo = err_hi = 0;
    err_resp = 2;
    p_ready = 0.7;
    p_rvalid = 0.8;
    max_delay = 12;
    p_hold = 0;
    hold_max = 0;
    for (uint32_t &h : hold) h = 0;
    p_sink = p_src = 0.8;
    sink_hold_last = false;
    CHECK(axdz_lite_probe(&dev, CSR_BASE) == AXDZ_OK, "probe");
    max_burst = dev.max_burst;
}

void pass() { std::printf("PASS %s (%llu cycles)\n", cur_test, (unsigned long long)cycles); std::fflush(stdout); }

// On a timeout the state of both channels (and dump_app's) is printed.
std::function<void()> dump_app;
template <class F> void wait_until(const char *what, F done, uint64_t limit_us = 20000)
{
    for (uint64_t us = 0; !done(); us++) {
        if (us >= limit_us) {
            for (uint32_t c = 0; c < 2; c++)
                std::fprintf(stderr, "  channel %u: STATUS %#x DONE %u ERROR_INFO %#x\n", c,
                             rd(AXDZ_LITE_CHAN_OFFSET(c) + AXDZ_LITE_CREG_STATUS),
                             rd(AXDZ_LITE_CHAN_OFFSET(c) + AXDZ_LITE_CREG_DONE),
                             rd(AXDZ_LITE_CHAN_OFFSET(c) + AXDZ_LITE_CREG_ERROR_INFO));
            std::fprintf(stderr, "  RX source: %zu packets queued, at byte %zu, %llu taken\n", rx_in.size(), rx_pos,
                         (unsigned long long)rx_taken);
            if (dump_app) dump_app();
            fail("timeout waiting for %s", what);
        }
        axdz_platform_delay_us(1);
    }
}

uint32_t ring_entries() { return dev.ring ? 1u << dev.ring_log2 : 1u; }

void setup(axdz_lite_chan_t &ch, uint32_t index, uint32_t cfg = 0, void **keep = nullptr)
{
    void *ring = nullptr;
    if (dev.ring) {
        ring = keep && *keep ? *keep : dma_alloc(axdz_lite_ring_bytes(&dev), axdz_lite_ring_bytes(&dev));
        if (keep) *keep = ring;
    }
    if (ch.dev == nullptr) {
        CHECK(axdz_lite_chan_init(&ch, &dev, index) == AXDZ_OK, "chan_init %u", index);
        // direct tier: DMA memory's window (the ring tier takes the ring's)
        if (!dev.ring)
            CHECK(axdz_lite_set_window(&ch, WINDOW) == AXDZ_OK, "set_window %u", index);
    }
    int rc = axdz_lite_configure(&ch, ring, cfg);
    CHECK(rc == AXDZ_OK, "configure channel %u: %d", index, rc);
    rc = axdz_lite_enable(&ch);
    CHECK(rc == AXDZ_OK, "enable channel %u: %d", index, rc);
}

const uint32_t ID_TAG = 0xD5000000u;
const uint8_t GUARD = 0xA5;
const uint32_t RES_FLAGS = AXDZ_LITE_DESC_RESULT_BAD_MASK | AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK
                           | AXDZ_LITE_DESC_RESULT_ABORTED_MASK;

void check_refused_after_reset(axdz_lite_chan_t &ch, void *ring, uint8_t *buf, uint32_t len);

// TX client: one buffer per ring slot, buffers 8 KiB apart, odd ones
// starting 600 bytes before a 4 KiB boundary (packets cross it).
struct TxApp {
    axdz_lite_chan_t ch{};
    void *ring = nullptr;
    std::vector<uint8_t *> bufs;
    std::deque<std::vector<uint8_t>> inflight;   // submitted, in order
    std::deque<std::vector<uint8_t>> on_wire;    // completed or in flight, not yet seen by the sink
    std::vector<uint32_t> fixed;                 // lengths sent first
    uint32_t min_n = 1, max_n = 0;
    std::function<void(std::vector<uint8_t> &)> shape;
    uint64_t total = 0, issued = 0, completed = 0, seen = 0, reclaimed_posted = 0;
    uint32_t next_cookie = 0;

    void start(uint64_t n, uint32_t cfg = 0)
    {
        if (max_n == 0) max_n = dev.max_len;
        setup(ch, AXDZ_LITE_CHAN_TX, cfg, &ring);
        if (bufs.empty()) {
            uint8_t *area = (uint8_t *)dma_alloc(8192u * ring_entries(), 4096);
            for (uint32_t i = 0; i < ring_entries(); i++)
                bufs.push_back(area + 8192u * i + (i & 1 ? 4096u - 600u : 0u));
        }
        total += n;
    }
    void submit_more()
    {
        bool any = false;
        while (issued < total && axdz_lite_space(&ch) != 0) {
            uint32_t n = issued < fixed.size() ? fixed[issued] : urand(min_n, max_n);
            std::vector<uint8_t> d(n);
            for (uint32_t i = 0; i < n; i++) d[i] = (uint8_t)(issued * 7 + i * 13);
            if (shape) shape(d);
            uint8_t *b = bufs[ch.prod % ring_entries()];
            std::memcpy(b, d.data(), n);
            std::memset(b + n, 0xEE, 3);           // padding the core reads and never sends
            AXDZ_CACHE_CLEAN(b, (n + 3u) & ~3u);
            int rc = axdz_lite_submit(&ch, b, n, 0, next_cookie);
            CHECK(rc == AXDZ_OK, "TX submit %u bytes: %d", n, rc);
            next_cookie++;
            inflight.push_back(d);
            on_wire.push_back(d);
            issued++;
            any = true;
        }
        if (any) axdz_lite_doorbell(&ch);
    }
    void pump()
    {
        submit_more();
        drain();
    }
    void drain()
    {
        axdz_lite_cpl_t c;
        while (axdz_lite_poll(&ch, &c) == AXDZ_OK) {
            CHECK(!inflight.empty(), "TX completion without a submission");
            // section 10: a TX entry completes after its last byte's handshake;
            // packets without TLAST yet must all be younger than this one
            CHECK(on_wire.size() - tx_out.size() < inflight.size(), "TX entry %u completed before its TLAST",
                  c.seq);
            CHECK(c.cookie == (uint32_t)(next_cookie - inflight.size()), "TX cookie %u", c.cookie);
            CHECK(c.bytes == inflight.front().size() && c.cls == AXDZ_LITE_ERRCLASS_NONE && c.flags == 0,
                  "TX result: %u bytes (want %zu) class %#x flags %#x", c.bytes, inflight.front().size(), c.cls,
                  c.flags);
            inflight.pop_front();
            completed++;
        }
        while (!tx_out.empty()) {
            CHECK(!on_wire.empty(), "TX sink got a packet nobody sent (%zu bytes)", tx_out.front().size());
#ifdef COSIM_EMAC
            tx_out.pop_front();              // the MAC's TX is checked on the RX side
#else
            CHECK(tx_out.front() == on_wire.front(), "TX packet %llu differs (%zu bytes, want %zu)",
                  (unsigned long long)seen, tx_out.front().size(), on_wire.front().size());
            tx_out.pop_front();
#endif
            on_wire.pop_front();
            seen++;
        }
    }
    bool finished() const { return completed == total && issued == total; }
    // after a RESET: the entries come back without results (counted as done;
    // the caller drops what the sink may or may not have seen of them)
    uint64_t reclaim()
    {
        axdz_lite_cpl_t c;
        uint64_t n = 0;
        while (axdz_lite_reclaim(&ch, &c) == AXDZ_OK) {
            CHECK(!inflight.empty(), "TX reclaim without a submission");
            CHECK(c.cookie == (uint32_t)(next_cookie - inflight.size()), "TX reclaim cookie %u", c.cookie);
            inflight.pop_front();
            reclaimed_posted += c.posted;
            completed++;
            n++;
        }
        CHECK(inflight.empty(), "TX: %zu entries neither completed nor reclaimed", inflight.size());
        check_refused_after_reset(ch, ring, bufs[0], 60);
        return n;
    }
};

// RX client: one area per ring slot (4 KiB, 4 KiB aligned), the buffer
// 64 bytes in (buf_off: elsewhere, at least 64), guard bytes around it.
// Packets carry ID_TAG | index in their first 4 bytes.
struct RxApp {
    axdz_lite_chan_t ch{};
    void *ring = nullptr;
    std::vector<uint8_t *> areas;
    uint32_t area_bytes = 4096;
    std::function<uint32_t()> buf_off;
    struct Sub { uint8_t *buf; uint32_t cap; uint8_t *area; };
    std::deque<Sub> subs;                        // submitted, in order
    std::vector<Packet> sent;                    // every packet offered on the stream, by index
    uint64_t next_idx = 0, placed = 0, truncated = 0, bad = 0, aborted = 0, lost = 0, crossed = 0;
    double p_small = 0.1;                        // a small capacity, to truncate
    std::deque<uint32_t> fixed_caps;             // capacities posted first
    bool allow_loss = false;                     // packets may vanish (drops, cuts, resets)
    uint32_t cfg = 0;

    void start() { setup(ch, AXDZ_LITE_CHAN_RX, cfg, &ring); alloc(); }
    void alloc()
    {
        if (!areas.empty()) return;
        uint8_t *a = (uint8_t *)dma_alloc(area_bytes * ring_entries(), 4096);
        for (uint32_t i = 0; i < ring_entries(); i++) areas.push_back(a + area_bytes * i);
    }
    void post_all()
    {
        bool any = false;
        while (axdz_lite_space(&ch) != 0) {
            uint8_t *area = areas[ch.prod % ring_entries()];
            uint32_t cap = chance(p_small) ? 4u * urand(1, 64) : dev.rx_cap_max;
            if (!fixed_caps.empty()) {
                cap = fixed_caps.front();
                fixed_caps.pop_front();
            }
            uint32_t off = buf_off ? buf_off() : 64u;
            CHECK(off >= 64 && (off & 3) == 0 && off + cap + 64 <= area_bytes, "RX buffer offset %u", off);
            std::memset(area, GUARD, area_bytes);
            AXDZ_CACHE_CLEAN(area, area_bytes);
            int rc = axdz_lite_submit(&ch, area + off, cap, 0, (uint32_t)subs.size());
            CHECK(rc == AXDZ_OK, "RX submit cap %u: %d", cap, rc);
            subs.push_back({area + off, cap, area});
            any = true;
        }
        if (any) axdz_lite_doorbell(&ch);
    }
    void check(const axdz_lite_cpl_t &c)
    {
        CHECK(!subs.empty(), "RX completion without a submission");
        Sub s = subs.front();
        subs.pop_front();
        CHECK(c.addr == cosim_virt_to_dma(s.buf), "RX completion for the wrong buffer");
        AXDZ_CACHE_INVALIDATE(s.area, area_bytes);
        bool ab = (c.flags & AXDZ_LITE_DESC_RESULT_ABORTED_MASK) != 0;
        CHECK(c.bytes <= s.cap, "RX %u bytes in a %u-byte buffer", c.bytes, s.cap);
        crossed += c.bytes != 0 && (c.addr >> 12) != ((c.addr + c.bytes - 1u) >> 12);
        for (uint32_t i = 0; i < 64; i++)
            CHECK(s.buf[-64 + (int)i] == GUARD, "RX guard before the buffer overwritten");
        for (uint32_t i = c.bytes; i < s.cap + 64 && s.buf + i < s.area + area_bytes; i++)
            CHECK(s.buf[i] == GUARD, "RX byte %u past BYTES %u overwritten", i, c.bytes);
        if (ab) {
            aborted++;
            CHECK(c.cls == AXDZ_LITE_ERRCLASS_ABORTED, "ABORTED with class %#x", c.cls);
        }
        if (c.bytes < 4) {
            CHECK(ab && allow_loss, "RX entry of %u bytes", c.bytes);
            return;                          // a cut before the tag: the packet is unknown
        }
        uint32_t tag;
        std::memcpy(&tag, s.buf, 4);
        CHECK((tag & 0xFF000000u) == ID_TAG, "RX tag %#x", tag);
        uint64_t idx = tag & 0xFFFFFFu;
        CHECK(idx >= next_idx && idx < sent.size(), "RX packet %llu, expected %llu", (unsigned long long)idx,
              (unsigned long long)next_idx);
        if (idx != next_idx) {
            CHECK(allow_loss, "RX packet %llu, expected %llu", (unsigned long long)idx, (unsigned long long)next_idx);
            lost += idx - next_idx;
        }
        const Packet &p = sent[idx];
        uint32_t n = (uint32_t)p.data.size();
        uint32_t want = n < s.cap ? n : s.cap;
        CHECK(std::memcmp(s.buf, p.data.data(), c.bytes) == 0, "RX packet %llu data differs",
              (unsigned long long)idx);
        if (ab) {
            CHECK(allow_loss && c.bytes <= want, "RX packet %llu cut at %u of %u", (unsigned long long)idx, c.bytes,
                  want);
        } else {
            bool tr = n > s.cap, b = p.err_at >= 0;
            uint32_t flags = (tr ? AXDZ_LITE_DESC_RESULT_TRUNCATED_MASK : 0) | (b ? AXDZ_LITE_DESC_RESULT_BAD_MASK : 0);
            uint32_t cls = tr ? AXDZ_LITE_ERRCLASS_TRUNCATED : b ? AXDZ_LITE_ERRCLASS_BAD_FRAME : AXDZ_LITE_ERRCLASS_NONE;
            CHECK(c.bytes == want && c.flags == flags && c.cls == cls,
                  "RX packet %llu: %u bytes flags %#x class %#x, want %u %#x %#x", (unsigned long long)idx, c.bytes,
                  c.flags, c.cls, want, flags, cls);
            truncated += tr;
            bad += b;
        }
        placed++;
        next_idx = idx + 1;
    }
    void drain()
    {
        axdz_lite_cpl_t c;
        while (axdz_lite_poll(&ch, &c) == AXDZ_OK)
            check(c);
    }
    void pump()
    {
        drain();
        post_all();
    }
    // after a RESET: the entries come back without results
    void reclaim()
    {
        axdz_lite_cpl_t c;
        while (axdz_lite_reclaim(&ch, &c) == AXDZ_OK) {
            CHECK(!subs.empty() && c.addr == cosim_virt_to_dma(subs.front().buf), "RX reclaim order");
            subs.pop_front();
        }
        CHECK(subs.empty(), "RX: %zu entries neither completed nor reclaimed", subs.size());
        alloc();
        check_refused_after_reset(ch, ring, areas[0] + 64, 64);
    }
};

// RESET, consuming the completions that land before it (AXDZ_E_PENDING)
template <class App> int reset_chan(App &a, uint32_t timeout_us)
{
    int rc;
    while ((rc = axdz_lite_reset(&a.ch, timeout_us)) == AXDZ_E_PENDING)
        a.drain();
    if (rc == AXDZ_OK) {
        // DONE is 0 now, which is no completion (it would read as one
        // after consumed 0xFFFF): nothing until the next configure
        axdz_lite_cpl_t c;
        CHECK(axdz_lite_poll(&a.ch, &c) == AXDZ_E_EMPTY, "poll after RESET");
    }
    return rc;
}

// After a RESET and its reclaim, until the next configure: a submission is
// refused and the old ring is not touched (the caller may have reused it)
void check_refused_after_reset(axdz_lite_chan_t &ch, void *ring, uint8_t *buf, uint32_t len)
{
    std::vector<uint8_t> before;
    if (dev.ring) before.assign((uint8_t *)ring, (uint8_t *)ring + axdz_lite_ring_bytes(&dev));
    uint32_t prod = ch.prod;
    CHECK(axdz_lite_submit(&ch, buf, len, 0, 0) == AXDZ_E_STATE, "submit after RESET");
    CHECK(ch.prod == prod, "submit after RESET queued an entry");
    if (dev.ring)
        CHECK(std::memcmp(before.data(), ring, before.size()) == 0, "submit after RESET wrote the old ring");
    axdz_lite_cpl_t c;
    CHECK(axdz_lite_poll(&ch, &c) == AXDZ_E_EMPTY, "poll after RESET and reclaim");
    // what a RESET leaves at the sequence wrap (65535 consumed, one entry
    // posted in QUIESCENT, never enabled): DONE 0 is one past consumed
    axdz_lite_chan_t saved = ch;
    ch.consumed = ch.done_seen = 0xFFFFu;
    ch.posted = ch.prod = 0u;
    CHECK(creg(ch, AXDZ_LITE_CREG_DONE) == 0u, "DONE after RESET");
    CHECK(axdz_lite_poll(&ch, &c) == AXDZ_E_EMPTY, "poll after a RESET at the sequence wrap");
    ch = saved;
}

#ifndef COSIM_EMAC
// Packets for the RX source: ID-tagged, 4..max bytes, some with TUSER.
// Every eleventh packet has TUSER on a random byte (bad = false: none).
struct Feeder {
    RxApp *rx;
    uint64_t total = 0;
    uint32_t max_n = 0;
    bool bad = true;
    std::deque<std::pair<uint32_t, int>> fixed;  // {length, err_at} sent first
    void more(uint64_t n) { total += n; }
    void pump()
    {
        uint32_t hi = max_n ? max_n : dev.rx_cap_max + 64;
        while (rx->sent.size() < total && rx_in.size() < 3) {
            uint32_t n = chance(0.3) ? urand(4, 80) : urand(4, hi);
            int err_at = bad && rx->sent.size() % 11 == 5 ? (int)urand(0, n - 1) : -1;
            if (!fixed.empty()) {
                n = fixed.front().first;
                err_at = fixed.front().second;
                fixed.pop_front();
            }
            Packet p{std::vector<uint8_t>(n), err_at};
            for (uint32_t i = 0; i < n; i++) p.data[i] = (uint8_t)(rx->sent.size() * 3 + i * 29);
            uint32_t tag = ID_TAG | (uint32_t)rx->sent.size();
            std::memcpy(p.data.data(), &tag, 4);
            rx->sent.push_back(p);
            rx_in.push_back(p);
        }
    }
    bool drained() const { return rx->sent.size() == total && rx_in.empty(); }
};
#endif

// --- tests ----------------------------------------------------------------------

bool irq_line() { return top->irq; }

void test_probe()
{
    begin("probe");
    CHECK(axdz_lite_detect(CSR_BASE) == AXDZ_PERSONALITY_LITE, "detect");
    axdz_dev_t full;
    CHECK(axdz_probe(&full, CSR_BASE) == AXDZ_E_ABI, "the full driver must refuse a lite core");
    CHECK(dev.version >> 16
              == ((AXDZ_LITE_ABI_MAJOR << 8)
                  | (dev.addr_bits > 32u ? AXDZ_LITE_ABI_MINOR_ADDR_HI
                     : dev.tx_user       ? AXDZ_LITE_ABI_MINOR_TX_USER
                                         : AXDZ_LITE_ABI_MINOR)),
          "VERSION %#x", dev.version);
    CHECK(dev.addr_bits == COSIM_ADDR_BITS, "ADDR_BITS %u", dev.addr_bits);
    CHECK(dev.caps0 == AXDZ_LITE_CAPS0, "CAPS0 %#x", dev.caps0);
    CHECK(dev.clk_hz == COSIM_CLK_HZ, "CLK_HZ %u", dev.clk_hz);
    std::printf("  %s tier, ring 2^%u x %u B, TX slots %u, MAX_LEN %u, RX cap %u, burst %u, FIFO %u, drop %u\n",
                dev.ring ? "ring" : "direct", dev.ring_log2, dev.ring ? 1u << dev.stride_log2 : 0u, dev.tx_slots,
                dev.max_len, dev.rx_cap_max, dev.max_burst, dev.rx_fifo_words, dev.rx_drop);
    // every channel DISABLED, both quiet
    axdz_lite_chan_t ch;
    for (uint32_t i = 0; i < 2; i++) {
        CHECK(axdz_lite_chan_init(&ch, &dev, i) == AXDZ_OK, "chan_init");
        uint32_t st = creg(ch, AXDZ_LITE_CREG_STATUS);
        CHECK((st & AXDZ_LITE_STATUS_STATE_MASK) == AXDZ_LITE_QSTATE_DISABLED
              && (st & AXDZ_LITE_STATUS_MEM_QUIET_MASK) && (st & AXDZ_LITE_STATUS_STREAM_QUIET_MASK),
              "channel %u STATUS %#x", i, st);
    }
    CHECK(rd(AXDZ_LITE_REG_GLOBAL_STATUS) == AXDZ_LITE_GLOBAL_STATUS_ALL_DISABLED_MASK, "GLOBAL_STATUS");
    pass();
}

// The channel's 4 GiB window (ADDR_HI, docs/abi_lite.md section 10): where
// the driver takes it from, the entries it refuses outside it, and the
// register it programs, cleared by RESET.
void test_windows()
{
    begin("windows");
    const uint64_t buf = cosim_virt_to_dma(cpu_mem);
    const uint64_t other = buf ^ ((uint64_t)1 << 32);     // the same low bits, another window
    const bool wide = dev.addr_bits > 32u;
    const uint32_t high = wide && dev.addr_bits < 64u ? 1u << (dev.addr_bits - 32u) : 0u;
    for (uint32_t i = 0; i < 2; i++) {
        axdz_lite_chan_t ch;
        CHECK(axdz_lite_chan_init(&ch, &dev, i) == AXDZ_OK, "chan_init");
        CHECK(ch.window == 0, "window after chan_init");
        if (WINDOW != 0)
            CHECK(axdz_lite_check(&ch, buf, 64) == AXDZ_E_INVAL, "a buffer outside window 0 accepted");
        CHECK(axdz_lite_check(&ch, other, 64) == (((other >> 32) == 0) ? AXDZ_OK : AXDZ_E_INVAL),
              "window 0 check of %#llx", (unsigned long long)other);
        void *ring = nullptr;
        if (dev.ring) {
            CHECK(axdz_lite_set_window(&ch, WINDOW) == AXDZ_E_INVAL, "set_window in the ring tier");
            ring = dma_alloc(axdz_lite_ring_bytes(&dev), axdz_lite_ring_bytes(&dev));
        } else {
            CHECK(axdz_lite_set_window(&ch, 1u) == (wide ? AXDZ_OK : AXDZ_E_INVAL), "set_window(1)");
            if (high)
                CHECK(axdz_lite_set_window(&ch, high) == AXDZ_E_INVAL, "set_window above ADDR_BITS");
            CHECK(axdz_lite_set_window(&ch, WINDOW) == AXDZ_OK, "set_window(DMA_BASE's)");
        }
        CHECK(creg(ch, AXDZ_LITE_CREG_ADDR_HI) == 0, "ADDR_HI before configure");
        CHECK(axdz_lite_configure(&ch, ring, 0) == AXDZ_OK, "configure");
        CHECK(ch.window == WINDOW, "window %#x after configure", ch.window);
        CHECK(creg(ch, AXDZ_LITE_CREG_ADDR_HI) == WINDOW, "ADDR_HI %#x after configure",
              creg(ch, AXDZ_LITE_CREG_ADDR_HI));
        CHECK(axdz_lite_check(&ch, buf, 64) == AXDZ_OK, "a buffer in the window refused");
        if (wide)
            CHECK(axdz_lite_check(&ch, other, 64) == AXDZ_E_INVAL, "a buffer outside the window accepted");
        if (!dev.ring)
            CHECK(axdz_lite_set_window(&ch, WINDOW) == AXDZ_E_STATE, "set_window while CONFIGURED");
        CHECK(axdz_lite_reset(&ch, 1000) == AXDZ_OK, "reset");
        CHECK(creg(ch, AXDZ_LITE_CREG_ADDR_HI) == 0, "ADDR_HI after RESET");
        CHECK(ch.window == WINDOW, "the driver's window survives RESET");
    }
    pass();
}

#ifndef COSIM_EMAC
void test_tx()
{
    begin("tx");
    TxApp tx;
    tx.fixed = {1, 2, 3, 4, 5, 63, 64, 65, 600, 601, 1024, dev.max_len - 1, dev.max_len};
    p_sink = 0.6;
    tx.start(dev.ring ? 300 : 80);
    wait_until("TX packets", [&] { tx.pump(); return tx.finished() && tx.seen == tx.total; }, 100000);
#ifndef COSIM_EMAC
    // section 10: completion waits for the last byte's handshake; hold it back
    sink_hold_last = true;
    uint32_t done0 = creg(tx.ch, AXDZ_LITE_CREG_DONE);
    tx.total += 1;
    wait_until("the last byte on offer", [&] { tx.submit_more(); return top->m_axis_tvalid && top->m_axis_tlast; });
    ticks(300);
    CHECK(creg(tx.ch, AXDZ_LITE_CREG_DONE) == done0, "TX completed before its TLAST handshake");
    sink_hold_last = false;
    wait_until("TX after the release", [&] { tx.pump(); return tx.finished() && tx.seen == tx.total; });
#endif
    CHECK(rd_err_beats == 0 && wr_err_bursts == 0, "error responses");
    pass();
}

void test_rx()
{
    begin("rx");
    RxApp rx;
    // capacity boundaries: one short (partial last WSTRB), exact, one over,
    // TUSER only in the discarded tail (BAD and TRUNCATED), TUSER on the
    // last byte of an exact fit
    rx.fixed_caps = {64, 64, 64, 64, 68};
    rx.start();
    Feeder f{&rx};
    f.fixed = {{63, -1}, {64, -1}, {65, -1}, {70, 68}, {68, 67}};
    f.more(dev.ring ? 300 : 80);
    p_src = 0.7;
    wait_until("RX packets", [&] { f.pump(); rx.pump(); return f.drained() && rx.next_idx == f.total; }, 100000);
    CHECK(rx.placed == f.total && rx.truncated > 0 && rx.bad > 0, "RX placed %llu truncated %llu bad %llu",
          (unsigned long long)rx.placed, (unsigned long long)rx.truncated, (unsigned long long)rx.bad);
    std::printf("  %llu packets, %llu truncated, %llu bad\n", (unsigned long long)rx.placed,
                (unsigned long long)rx.truncated, (unsigned long long)rx.bad);
    pass();
}

// Both channels at once; RX is stopped, reset and reconfigured three times
// under traffic while TX keeps going (the AMD core resets both channels).
void test_rx_reset_under_traffic()
{
    begin("rx_reset_under_traffic");
    TxApp tx;
    RxApp rx;
    rx.allow_loss = true;
    rx.start();
    rx.post_all();
    Feeder f{&rx};
    tx.start(dev.ring ? 400 : 120);
    f.more(dev.ring ? 400 : 120);
    uint64_t resets = 0;
    wait_until("both channels", [&] {
        tx.pump();
        f.pump();
        rx.pump();
        if (resets < 3 && rx.sent.size() > (resets + 1) * f.total / 4) {
            int rc = axdz_lite_stop(&rx.ch, 2000);
            CHECK(rc == AXDZ_OK, "RX stop: %d", rc);
            rx.pump();
            CHECK(reset_chan(rx, 2000) == AXDZ_OK, "RX reset");
            rx.reclaim();
            rx.start();
            resets++;
        }
        return tx.finished() && tx.seen == tx.total && f.drained() && resets == 3 && rx.next_idx == f.total;
    }, 400000);
    std::printf("  TX %llu packets; RX %llu placed, %llu aborted, %llu lost over %llu resets\n",
                (unsigned long long)tx.completed, (unsigned long long)rx.placed, (unsigned long long)rx.aborted,
                (unsigned long long)rx.lost, (unsigned long long)resets);
    CHECK(rx.placed + rx.lost == f.total, "RX packets unaccounted for");
    pass();
}

// No submission: packets are held off (or dropped whole with DROP_NORES),
// NORES is raised once per episode, then posting buffers recovers.
void test_rx_starvation()
{
    begin("rx_starvation");
    RxApp rx;
    rx.p_small = 0;
    bool drop = dev.rx_drop != 0;
    rx.cfg = drop ? AXDZ_LITE_CFG_DROP_NORES_MASK : 0;
    rx.allow_loss = drop;
    rx.start();
    Feeder f{&rx};
    f.max_n = 300;
    f.bad = false;
    f.more(4);
    for (int i = 0; i < 5000; i++) { f.pump(); tick(); }
    uint32_t irq = creg(rx.ch, AXDZ_LITE_CREG_IRQ_STATUS);
    CHECK(irq & AXDZ_LITE_IRQ_STATUS_NORES_MASK, "NORES not raised (IRQ_STATUS %#x)", irq);
    if (drop) {
        CHECK(f.drained() && creg(rx.ch, AXDZ_LITE_CREG_DROP_NORES) == 4, "4 packets dropped (DROP_NORES %u)",
              creg(rx.ch, AXDZ_LITE_CREG_DROP_NORES));
    } else {
        CHECK(rx_taken == 0 && rx_pos == 0, "a packet was taken without a submission");
    }
    // a cleared cause stays clear while the episode lasts, including a
    // further packet dropped for want of a buffer
    axdz_lite_irq_ack(&rx.ch);
    if (drop) {
        f.more(1);
        for (int i = 0; i < 5000 && !f.drained(); i++) { f.pump(); tick(); }
        CHECK(f.drained() && creg(rx.ch, AXDZ_LITE_CREG_DROP_NORES) == 5, "fifth packet not dropped (DROP_NORES %u)",
              creg(rx.ch, AXDZ_LITE_CREG_DROP_NORES));
    }
    ticks(500);
    CHECK(!(creg(rx.ch, AXDZ_LITE_CREG_IRQ_STATUS) & AXDZ_LITE_IRQ_STATUS_NORES_MASK), "NORES raised twice");
    // with drops on, a packet that arrives while no buffer is posted (the
    // direct tier between a completion and the next submission) is dropped
    // too: every packet is either placed or counted
    f.more(20);
    auto drops = [&] { return drop ? creg(rx.ch, AXDZ_LITE_CREG_DROP_NORES) - 5u : 0u; };
    wait_until("RX recovery", [&] {
        f.pump();
        rx.pump();
        return f.drained() && rx.placed + drops() == (drop ? 20u : 24u);
    });
    ticks(500);
    rx.pump();
    CHECK(rx.placed + drops() == (drop ? 20u : 24u) && rx.lost <= drops() + (drop ? 5u : 0u), "RX placed %llu dropped %u lost %llu",
          (unsigned long long)rx.placed, drops(), (unsigned long long)rx.lost);
    CHECK(rx.placed > 0, "nothing placed after the starvation");
    pass();
}

// STOP while a packet is half taken: its prefix completes ABORTED, the
// tail is discarded under RESYNC, the next packet is whole.
void test_rx_stop_mid_packet()
{
    begin("rx_stop_mid_packet");
    RxApp rx;
    rx.p_small = 0;
    rx.allow_loss = true;
    rx.start();
    rx.post_all();
    Feeder f{&rx};
    f.max_n = 1000;
    f.bad = false;
    f.fixed = {{1000, -1}};
    f.more(1);
    f.pump();
    const size_t cut = 333;
    hold_at = cut;
    wait_until("the prefix", [&] { return rx_pos == cut; });
    ticks(200);                          // every byte taken is in the burst buffer or written
    CHECK(axdz_lite_stop(&rx.ch, 2000) == AXDZ_OK, "RX stop");
    uint32_t st = creg(rx.ch, AXDZ_LITE_CREG_STATUS);
    CHECK(st & AXDZ_LITE_STATUS_RESYNC_MASK, "RESYNC not set after the cut (STATUS %#x)", st);
    axdz_lite_cpl_t c;
    CHECK(axdz_lite_poll(&rx.ch, &c) == AXDZ_OK, "no result for the cut packet");
    rx.check(c);
    CHECK(rx.aborted == 1 && c.bytes == cut, "cut packet: %u bytes, flags %#x", c.bytes, c.flags);
    hold_at = SIZE_MAX;                  // the tail arrives and is discarded
    wait_until("the tail", [&] { return rx_in.empty(); });
    CHECK(!(creg(rx.ch, AXDZ_LITE_CREG_STATUS) & AXDZ_LITE_STATUS_RESYNC_MASK), "RESYNC still set");
    CHECK(axdz_lite_enable(&rx.ch) == AXDZ_OK, "RX enable");
    f.more(10);
    wait_until("RX after the cut", [&] { f.pump(); rx.pump(); return f.drained() && rx.next_idx == f.total; });
    CHECK(rx.placed == 11 && rx.lost == 0, "RX placed %llu lost %llu", (unsigned long long)rx.placed,
          (unsigned long long)rx.lost);

    // again, but the channel is reset, reconfigured and enabled with new
    // submissions while the tail is still held back: the old tail must
    // not become a packet
    f.fixed = {{1000, -1}};
    f.more(1);
    f.pump();
    hold_at = 150;
    wait_until("the second prefix", [&] { return rx_pos == 150; });
    ticks(200);
    CHECK(axdz_lite_stop(&rx.ch, 2000) == AXDZ_OK, "RX stop");
    // the cut entry's completion is not consumed yet: RESET would erase it
    int rc = axdz_lite_reset(&rx.ch, 2000);
    CHECK(rc == AXDZ_E_PENDING && axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_QUIESCENT,
          "RESET with a completion unconsumed: %d, state %u", rc, axdz_lite_state(&rx.ch));
    rx.drain();
    CHECK(rx.aborted == 2, "second cut not ABORTED");
    CHECK(axdz_lite_reset(&rx.ch, 2000) == AXDZ_OK, "RX reset");
    rx.reclaim();
    CHECK(creg(rx.ch, AXDZ_LITE_CREG_STATUS) & AXDZ_LITE_STATUS_RESYNC_MASK, "RESET cleared RESYNC");
    rx.start();
    rx.post_all();
    ticks(500);
    CHECK(creg(rx.ch, AXDZ_LITE_CREG_DONE) == 0, "a completion before the tail");
    hold_at = SIZE_MAX;
    f.more(10);
    wait_until("RX after the reset", [&] { f.pump(); rx.pump(); return f.drained() && rx.next_idx == f.total; });
    CHECK(rx.placed == 22 && rx.lost == 0, "RX placed %llu lost %llu", (unsigned long long)rx.placed,
          (unsigned long long)rx.lost);
    pass();
}

// 16-bit sequences wrap on both channels: small packets fast to just
// before 65536, then, under random backpressure, a COUNT interrupt armed
// before the wrap must fire on the COUNT-th completion after it, not
// before and not late. Completions are consumed as they land (the arm
// stays where it was set).
void test_seq_wrap()
{
    begin("seq_wrap");
    TxApp tx;
    RxApp rx;
    rx.p_small = 0;
    tx.min_n = 1;
    tx.max_n = 8;
    const uint32_t pre = 65536 - 8;
    p_sink = p_src = 1.0;
    p_ready = 1.0;
    p_rvalid = 1.0;
    max_delay = 1;
    rx.start();
    rx.post_all();
    Feeder f{&rx};
    f.max_n = 8;
    f.bad = false;
    tx.start(pre);
    f.more(pre);
    wait_until("both channels to the wrap", [&] {
        tx.pump();
        f.pump();
        rx.pump();
        return tx.finished() && tx.seen == tx.total && f.drained() && rx.next_idx == f.total;
    }, 4000000);
    CHECK(tx.ch.consumed == pre && rx.ch.consumed == pre, "consumed TX %u RX %u", tx.ch.consumed,
          rx.ch.consumed);
    p_sink = p_src = 0.6;
    p_ready = 0.7;
    p_rvalid = 0.8;
    max_delay = 12;
    const uint32_t count = 16;
    axdz_lite_irq_global(&dev, 1);
    for (int which = 0; which < 2; which++) {
        axdz_lite_chan_t &ch = which ? rx.ch : tx.ch;
        uint32_t arm = ch.consumed, pend = which ? AXDZ_LITE_IRQ_PENDING_RX_MASK : AXDZ_LITE_IRQ_PENDING_TX_MASK;
        axdz_lite_irq_mask(&ch, AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK);
        axdz_lite_irq_coal(&ch, count, 255);
        axdz_lite_irq_arm(&ch);
        ticks(10);
        CHECK(!irq_line(), "%s: IRQ armed at the current DONE", which ? "RX" : "TX");
        const char *nm = which ? "RX" : "TX";
        auto pump = [&] {
            if (which) {
                f.pump();
                rx.pump();
            } else {
                tx.pump();
            }
        };
        auto idle = [&] {
            return which ? f.drained() && rx.next_idx == f.total : tx.finished() && tx.seen == tx.total;
        };
        auto done = [&] { return (creg(ch, AXDZ_LITE_CREG_DONE) - arm) & 0xFFFFu; };
        // COUNT-1 completions: no notification (the line is level and stays
        // up once raised, so sampling it between steps catches an early one)
        if (which)
            f.more(count - 1);
        else
            tx.total += count - 1;
        wait_until("COUNT-1 completions", [&] {
            CHECK(!irq_line(), "%s: COMPLETE after fewer than %u completions", nm, count);
            pump();
            return idle() && done() == count - 1;
        });
        ticks(500);
        CHECK(!irq_line(), "%s: COMPLETE after %u of %u completions", nm, done(), count);
        // the COUNT-th held at its last byte, so it cannot complete: still none
        if (which) {
            f.fixed = {{64, -1}};
            hold_at = 63;
            f.more(1);
            wait_until("the last RX byte held", [&] { pump(); return rx_pos == 63; });
        } else {
            sink_hold_last = true;
            tx.total += 1;
            wait_until("the last TX byte on offer", [&] {
                tx.submit_more();
                return top->m_axis_tvalid && top->m_axis_tlast;
            });
        }
        ticks(500);
        CHECK(!irq_line() && done() == count - 1, "%s: COMPLETE before the COUNT-th completion", nm);
        hold_at = SIZE_MAX;
        sink_hold_last = false;
        // released: COMPLETE within a few cycles of DONE reaching COUNT
        for (uint64_t t = 0;; t++) {
            CHECK(t < 100000, "%s: no COMPLETE across the wrap", nm);
            pump();
            tick();
            bool line = irq_line();          // first: DONE read after it is no smaller
            uint32_t d = done();
            if (d == count) {
                for (int k = 0; k < 50 && !irq_line(); k++)
                    tick();
                CHECK(irq_line(), "%s: COMPLETE late", nm);
                break;
            }
            CHECK(!line, "%s: COMPLETE at %u of %u completions", nm, d, count);
        }
        CHECK(axdz_lite_irq_pending(&dev) == pend, "IRQ_PENDING %#x", axdz_lite_irq_pending(&dev));
        if (which)
            f.more(40 - count);
        else
            tx.total += 40 - count;
        CHECK(((arm + count) & 0xFFFFu) < arm, "the arm window did not cross the wrap");
        axdz_lite_irq_ack(&ch);
        axdz_lite_irq_mask(&ch, 0);
        if (which)
            wait_until("RX after the wrap", [&] { f.pump(); rx.pump(); return f.drained() && rx.next_idx == f.total; });
        else
            wait_until("TX after the wrap", [&] { tx.pump(); return tx.finished() && tx.seen == tx.total; });
    }
    axdz_lite_irq_global(&dev, 0);
    pass();
}

// Steady-state stream throughput with an always-ready memory and stream,
// 1514- and 60-byte packets: TX alone, RX alone, both at once. Measured
// after 3 packets of warm-up, in stream bytes per clock. Gigabit Ethernet
// at 125 MHz needs len / (len + 24) (FCS, preamble and gap on the wire):
// 0.984 at 1514 bytes, 0.714 at 60.
void test_throughput()
{
    begin("throughput");
    p_ready = p_rvalid = 1.0;
    min_delay = max_delay = lat_delay;
    p_sink = p_src = 1.0;
    for (uint32_t len : {1514u, 60u}) {
        const uint32_t warm = 3, meas = len < 256 ? 200 : 20, n = warm + meas + 4;
        double rate[3][2] = {};
        uint64_t starved[3][2] = {};
        for (int mode = 0; mode < 3; mode++) {      // 0 TX, 1 RX, 2 both
            bool use_tx = mode != 1, use_rx = mode != 0;
            TxApp tx;
            RxApp rx;
            Feeder f{&rx};
            tx.min_n = tx.max_n = len;
            rx.p_small = 0;
            f.bad = false;
            if (use_rx) {
                rx.start();
                rx.post_all();
                for (uint32_t i = 0; i < n; i++) f.fixed.push_back({len, -1});
                f.more(n);
            }
            if (use_tx)
                tx.start(n);
            uint64_t b0[2] = {tx_beats, rx_beats}, c0[2] = {0, 0}, c1[2] = {0, 0}, bs[2] = {0, 0};
            uint32_t prod0 = 0;                     // the channel starts at 0; the first buffers count
            uint64_t taken0 = rx_taken;
            auto step = [&] {
                // starved, judged before anything is refilled: every TX
                // packet posted has left the stream, or every RX buffer
                // posted has taken a packet, or the RX source ran dry
                // (prod counts in 16 bits; a window is far shorter)
                if (c0[0] && !c1[0] && tx.issued == tx.seen + tx_out.size()) starved[mode][0]++;
                if (c0[1] && !c1[1] && ((uint16_t)(rx.ch.prod - prod0) <= rx_taken - taken0 || rx_in.empty()))
                    starved[mode][1]++;
                // both kept supplied until both windows close, so each
                // window of the "both" mode has the other direction running
                if (use_tx && tx.total - tx.issued < 64)
                    tx.total += 64;
                if (use_rx && f.total - rx.sent.size() < 64) {
                    for (int i = 0; i < 64; i++) f.fixed.push_back({len, -1});
                    f.more(64);
                }
                if (use_tx) tx.pump();
                if (use_rx) { f.pump(); rx.pump(); }
                uint64_t got[2] = {tx_beats - b0[0], rx_beats - b0[1]};
                for (int k = 0; k < 2; k++) {
                    if (c0[k] == 0 && got[k] >= warm * len) { c0[k] = cycles; bs[k] = got[k]; }
                    if (c1[k] == 0 && got[k] >= (warm + meas) * len) {
                        c1[k] = cycles;
                        rate[mode][k] = (double)(got[k] - bs[k]) / (double)(c1[k] - c0[k]);
                    }
                }
                return (!use_tx || c1[0]) && (!use_rx || c1[1]);
            };
            wait_until("the throughput window", step, 200000);
            wait_until("the rest", [&] {
                if (use_tx) tx.pump();
                if (use_rx) { f.pump(); rx.pump(); }
                return (!use_tx || (tx.finished() && tx.seen == tx.total)) &&
                       (!use_rx || (f.drained() && rx.next_idx == f.total));
            });
            if (use_tx) {
                CHECK(axdz_lite_stop(&tx.ch, 2000) == AXDZ_OK, "TX stop");
                CHECK(reset_chan(tx, 2000) == AXDZ_OK, "TX reset");
            }
            if (use_rx) {
                CHECK(axdz_lite_stop(&rx.ch, 2000) == AXDZ_OK, "RX stop");
                rx.drain();
                CHECK(reset_chan(rx, 2000) == AXDZ_OK, "RX reset");
                rx.reclaim();
            }
        }
        std::printf("  %4u-byte packets, bytes/clock: TX alone %.3f, RX alone %.3f, both %.3f / %.3f"
                    " (1 Gb/s at 125 MHz: %.3f); starved pumps %llu %llu %llu %llu\n",
                    len, rate[0][0], rate[1][1], rate[2][0], rate[2][1], (double)len / (len + 24),
                    (unsigned long long)starved[0][0], (unsigned long long)starved[1][1],
                    (unsigned long long)starved[2][0], (unsigned long long)starved[2][1]);
        // regression floors, ring tier (the direct tier is bound by its one
        // slot and software): TX at line rate; RX at line rate for short
        // packets, and for long ones only with a FIFO deeper than a burst
        // (one burst deep, capture stalls at each burst start)
        if (dev.ring && lat_delay == 0) {
            double line = (double)len / (len + 24);
            double rx_min = len < 256 || dev.rx_fifo_words > dev.max_burst ? line : 0.93;
            CHECK(rate[0][0] >= line && rate[2][0] >= line, "%u-byte TX below line rate", len);
            CHECK(rate[1][1] >= rx_min && rate[2][1] >= rx_min, "%u-byte RX below %.3f", len, rx_min);
        }
    }
    min_delay = 0;
    pass();
}

// RX buffers straddling a 4 KiB boundary at varied offsets: bursts must
// not cross it (the memory model checks every burst), data and guards
// intact.
void test_rx_page_cross()
{
    begin("rx_page_cross");
    RxApp rx;
    rx.area_bytes = 8192;
    rx.buf_off = [] { return 4096u - 4u * urand(1, 512); };
    rx.start();
    Feeder f{&rx};
    f.more(dev.ring ? 200 : 60);
    wait_until("RX across pages", [&] { f.pump(); rx.pump(); return f.drained() && rx.next_idx == f.total; },
               100000);
    CHECK(rx.placed == f.total, "RX placed %llu of %llu", (unsigned long long)rx.placed,
          (unsigned long long)f.total);
    std::printf("  %llu packets, %llu written across a 4 KiB boundary\n", (unsigned long long)rx.placed,
                (unsigned long long)rx.crossed);
    CHECK(rx.crossed > 0, "no packet crossed a page");
    pass();
}

// Long stalls (hundreds to thousands of cycles) on every AXI channel and
// long response delays, both channels at once; then RX STOP with a payload
// write's response held back: the channel must not report quiet, and a
// RESET must be refused, until the response is in.
void test_long_stalls()
{
    begin("long_stalls");
    TxApp tx;
    RxApp rx;
    rx.start();
    rx.post_all();
    Feeder f{&rx};
    p_hold = 0.002;
    hold_max = 2000;
    max_delay = 400;
    tx.start(dev.ring ? 120 : 40);
    f.more(dev.ring ? 120 : 40);
    wait_until("both channels under long stalls", [&] {
        tx.pump();
        f.pump();
        rx.pump();
        return tx.finished() && tx.seen == tx.total && f.drained() && rx.next_idx == f.total;
    }, 2000000);
    CHECK(rd_err_beats == 0 && wr_err_bursts == 0, "error responses");
    std::printf("  TX %llu, RX %llu packets under stalls\n", (unsigned long long)tx.completed,
                (unsigned long long)rx.placed);

    p_hold = 0;
    max_delay = 12;
    rx.allow_loss = true;
    hold[H_B] = 1000000;                 // write responses held until released
    f.fixed = {{1500, -1}};
    f.more(1);
    wait_until("an RX write waiting for its response", [&] { f.pump(); return !b_q.empty(); });
    ticks(100);
    uint32_t st = creg(rx.ch, AXDZ_LITE_CREG_STATUS);
    CHECK(!(st & AXDZ_LITE_STATUS_MEM_QUIET_MASK), "MEM_QUIET with a write response outstanding (STATUS %#x)", st);
    int rc = axdz_lite_stop(&rx.ch, 5);
    CHECK(rc != AXDZ_OK && axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_STOPPING,
          "STOP finished with a write response outstanding: %d, state %u", rc, axdz_lite_state(&rx.ch));
    // RESET straight to the command register, past the driver's check
    wr(AXDZ_LITE_CHAN_OFFSET(rx.ch.index) + AXDZ_LITE_CREG_CMD, AXDZ_LITE_QCMD_RESET);
    st = creg(rx.ch, AXDZ_LITE_CREG_STATUS);
    CHECK((st & AXDZ_LITE_STATUS_STATE_MASK) == AXDZ_LITE_QSTATE_STOPPING && (st & AXDZ_LITE_STATUS_CMD_ERR_MASK),
          "RESET while STOPPING taken (STATUS %#x)", st);
    CHECK(axdz_lite_reset(&rx.ch, 5) == AXDZ_E_STATE, "driver RESET while STOPPING");
    axdz_lite_irq_ack(&rx.ch);
    ticks(2000);
    CHECK(!b_q.empty() && axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_STOPPING, "quiet before the response");
    hold[H_B] = 0;
    rc = axdz_lite_stop(&rx.ch, 2000);
    CHECK(rc == AXDZ_OK && b_q.empty(), "STOP after the response: %d", rc);
    rx.drain();
    CHECK(reset_chan(rx, 2000) == AXDZ_OK, "RX reset");
    rx.reclaim();
    rx.start();
    rx.post_all();
    f.more(10);
    wait_until("RX after the held response", [&] {
        f.pump();
        rx.pump();
        return f.drained() && rx.next_idx == f.total;
    });
    CHECK(rd_err_beats == 0 && wr_err_bursts == 0, "error responses");
    pass();
}

void test_interrupts()
{
    begin("interrupts");
    TxApp tx;
    tx.max_n = 200;
    tx.start(0);
    axdz_lite_irq_mask(&tx.ch, AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK | AXDZ_LITE_IRQ_STATUS_STOPPED_MASK);
    axdz_lite_irq_global(&dev, 1);
    uint32_t batch = dev.ring ? 4 : 1;
    // count: the batch-th completion notifies, not an earlier one
    axdz_lite_irq_coal(&tx.ch, batch, 255);
    axdz_lite_irq_arm(&tx.ch);
    CHECK(!irq_line(), "IRQ before any completion");
    for (uint32_t k = 0; k < batch; k++) {
        tx.total++;
        tx.submit_more();
        wait_until("a TX completion", [&] { return (creg(tx.ch, AXDZ_LITE_CREG_DONE) & 0xFFFF) == k + 1; });
        if (k + 1 < batch)
            CHECK(!irq_line(), "IRQ after %u of %u completions", k + 1, batch);
    }
    wait_until("COMPLETE", [&] { return irq_line(); }, 100);
    CHECK(axdz_lite_irq_pending(&dev) == AXDZ_LITE_IRQ_PENDING_TX_MASK, "IRQ_PENDING %#x", axdz_lite_irq_pending(&dev));
    // service: consume, clear, arm
    tx.pump();
    CHECK(tx.completed == batch, "completions %llu", (unsigned long long)tx.completed);
    CHECK(axdz_lite_irq_ack(&tx.ch) & AXDZ_LITE_IRQ_STATUS_COMPLETE_MASK, "COMPLETE not set");
    axdz_lite_irq_arm(&tx.ch);
    ticks(10);
    CHECK(!irq_line(), "IRQ after the service");
    // age: one completion notifies after AGE_US
    axdz_lite_irq_coal(&tx.ch, 255, 20);
    tx.total++;
    tx.submit_more();
    wait_until("a TX completion", [&] { return (creg(tx.ch, AXDZ_LITE_CREG_DONE) & 0xFFFF) == batch + 1; });
    uint64_t t0 = cycles;
    wait_until("the age notification", [&] { return irq_line(); }, 100);
    uint64_t waited = (cycles - t0) / (COSIM_CLK_HZ / 1000000u);
    CHECK(waited >= 15 && waited <= 25, "age notification after %llu us", (unsigned long long)waited);
    tx.pump();
    axdz_lite_irq_ack(&tx.ch);
    // FORCE_IRQ bypasses moderation
    axdz_lite_irq_coal(&tx.ch, 255, 255);
    axdz_lite_irq_arm(&tx.ch);
    {
        uint8_t *b = tx.bufs[tx.ch.prod % ring_entries()];
        std::memset(b, 0x5A, 64);
        AXDZ_CACHE_CLEAN(b, 64);
        CHECK(axdz_lite_submit(&tx.ch, b, 60, AXDZ_LITE_SUBMIT_FORCE_IRQ, tx.next_cookie++) == AXDZ_OK, "submit");
        axdz_lite_doorbell(&tx.ch);
        tx.inflight.push_back(std::vector<uint8_t>(60, 0x5A));
        tx.on_wire.push_back(std::vector<uint8_t>(60, 0x5A));
        tx.total++;
        tx.issued++;
    }
    wait_until("FORCE_IRQ", [&] { return irq_line(); }, 200);
    tx.pump();
    axdz_lite_irq_ack(&tx.ch);
    // arming with a stale sequence notifies at once
    wr(AXDZ_LITE_CHAN_OFFSET(tx.ch.index) + AXDZ_LITE_CREG_IRQ_ARM, (tx.ch.consumed - 1u) & 0xFFFFu);
    ticks(4);
    CHECK(irq_line(), "stale IRQ_ARM did not notify");
    axdz_lite_irq_ack(&tx.ch);
    // STOPPED
    CHECK(axdz_lite_stop(&tx.ch, 1000) == AXDZ_OK, "stop");
    CHECK(irq_line() && (axdz_lite_irq_ack(&tx.ch) & AXDZ_LITE_IRQ_STATUS_STOPPED_MASK), "STOPPED");
    ticks(4);
    CHECK(!irq_line(), "IRQ after the last cause");
    axdz_lite_irq_global(&dev, 0);
    CHECK(tx.seen == tx.total, "TX sink saw %llu of %llu", (unsigned long long)tx.seen, (unsigned long long)tx.total);
    pass();
}

// Faults stop one channel; the other keeps going. TX: a zero-length
// entry (bypassing the driver's check) faults DESC_MALFORMED. RX: a payload
// write answered SLVERR faults AXI_WR_PAYLOAD. Each recovers on its own:
// consume to DONE, RESET, reclaim, reconfigure.
void test_faults()
{
    begin("faults");
    TxApp tx;
    RxApp rx;
    rx.allow_loss = true;
    rx.start();
    rx.post_all();
    Feeder f{&rx};
    tx.start(60);
    f.more(dev.ring ? 200 : 80);
    CHECK(axdz_lite_submit(&tx.ch, tx.bufs[0], 0, 0, 0) == AXDZ_E_INVAL, "the driver must refuse a zero length");
    CHECK(axdz_lite_submit(&tx.ch, tx.bufs[0] + 2, 10, 0, 0) == AXDZ_E_INVAL, "the driver must refuse misalignment");
    wait_until("TX first half", [&] { tx.pump(); f.pump(); rx.pump(); return tx.finished(); }, 100000);

    // a zero-length TX entry
    uint32_t bad_seq = tx.ch.prod;
    if (dev.ring) {
        // a valid entry through the driver, its LEN zeroed before the doorbell
        CHECK(axdz_lite_submit(&tx.ch, tx.bufs[bad_seq % ring_entries()], 8, 0, tx.next_cookie++) == AXDZ_OK,
              "submit");
        tx.inflight.push_back({});
        tx.issued++;
        tx.total++;
        uint8_t *slot = (uint8_t *)tx.ring + ((size_t)(bad_seq % ring_entries()) << dev.stride_log2);
        uint32_t zero = 0;
        std::memcpy(slot + AXDZ_LITE_DESC_OFF_CONTROL, &zero, 4);
        axdz_lite_doorbell(&tx.ch);
    } else {
        // LEN 0 straight to the register, behind the driver's back
        wr(AXDZ_LITE_CHAN_OFFSET(0) + AXDZ_LITE_CREG_ADDR, (uint32_t)cosim_virt_to_dma(tx.bufs[0]));
        wr(AXDZ_LITE_CHAN_OFFSET(0) + AXDZ_LITE_CREG_LEN, 0);
    }
    wait_until("TX FAULT", [&] { f.pump(); rx.pump(); return axdz_lite_state(&tx.ch) == AXDZ_LITE_QSTATE_FAULT; });
    axdz_lite_error_t e;
    axdz_lite_error(&tx.ch, &e);
    CHECK(e.valid && e.seq_valid && e.cls == AXDZ_LITE_ERRCLASS_DESC_MALFORMED && e.seq == bad_seq,
          "TX error: valid %u seq_valid %u class %#x seq %u (want %u)", e.valid, e.seq_valid, e.cls, e.seq, bad_seq);
    CHECK(creg(tx.ch, AXDZ_LITE_CREG_IRQ_STATUS) & AXDZ_LITE_IRQ_STATUS_FAULT_MASK, "FAULT cause");
    CHECK(rd(AXDZ_LITE_REG_GLOBAL_STATUS) & AXDZ_LITE_GLOBAL_STATUS_ANY_FAULT_MASK, "ANY_FAULT");
    tx.pump();
    CHECK(reset_chan(tx, 2000) == AXDZ_OK, "TX reset");
    uint64_t back = tx.reclaim();
    CHECK(back == (dev.ring ? 1u : 0u), "TX reclaimed %llu", (unsigned long long)back);
    std::printf("  TX: %llu entries reclaimed after DESC_MALFORMED\n", (unsigned long long)back);
    tx_out.clear();
    tx.on_wire.clear();
    tx.start(40);
    wait_until("TX after recovery", [&] { tx.pump(); f.pump(); rx.pump(); return tx.finished(); }, 100000);
    CHECK(axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_RUNNING, "RX disturbed by the TX fault");

    // an RX payload write answered SLVERR
    uint8_t *victim = rx.areas[(rx.ch.prod + 1) % ring_entries()] + 64;
    err_lo = cosim_virt_to_dma(victim);
    err_hi = err_lo + 4;
    f.more(20);                          // packets to fault on, whatever the TX phases took
    wait_until("RX FAULT", [&] {
        tx.pump(); f.pump();
        axdz_lite_cpl_t c;
        while (axdz_lite_poll(&rx.ch, &c) == AXDZ_OK) rx.check(c);
        if (axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_FAULT) return true;
        rx.post_all();
        return false;
    }, 100000);
    axdz_lite_error(&rx.ch, &e);
    CHECK(e.valid && e.cls == AXDZ_LITE_ERRCLASS_AXI_WR_PAYLOAD && e.resp == 2, "RX error class %#x resp %u", e.cls,
          e.resp);
    // TX keeps going while RX is held in FAULT
    uint64_t done0 = tx.completed;
    tx.total += 30;
    wait_until("TX while RX is in FAULT", [&] { tx.pump(); return tx.finished(); }, 100000);
    CHECK(tx.completed == done0 + 30 && axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_FAULT,
          "TX %llu of 30 with RX in FAULT, RX state %u", (unsigned long long)(tx.completed - done0),
          axdz_lite_state(&rx.ch));
    rx.pump();
    CHECK(reset_chan(rx, 4000) == AXDZ_OK, "RX reset from FAULT");
    rx.reclaim();
    err_lo = err_hi = 0;
    rx.start();
    tx.total += 30;
    wait_until("both after recovery", [&] {
        tx.pump(); f.pump(); rx.pump();
        return tx.finished() && f.drained() && rx.next_idx == f.total;
    }, 200000);
    CHECK(axdz_lite_state(&tx.ch) == AXDZ_LITE_QSTATE_RUNNING, "TX disturbed by the RX fault");
    std::printf("  RX: %llu placed, %llu lost\n", (unsigned long long)rx.placed, (unsigned long long)rx.lost);
    if (!dev.ring) {
        pass();
        return;
    }

    // ring: a TX RESULT write answered SLVERR. The packet was sent, it never
    // completes, and the entry comes back as posted (no automatic resend).
    uint32_t rseq = tx.ch.prod;
    uint8_t *rslot = (uint8_t *)tx.ring + ((size_t)(rseq % ring_entries()) << dev.stride_log2);
    err_lo = cosim_virt_to_dma(rslot + AXDZ_LITE_DESC_OFF_RESULT);
    err_hi = err_lo + 4;
    uint64_t seen0 = tx.seen;
    tx.total += 3;
    wait_until("TX RESULT fault", [&] {
        tx.pump(); f.pump(); rx.pump();
        return axdz_lite_state(&tx.ch) == AXDZ_LITE_QSTATE_FAULT;
    });
    axdz_lite_error(&tx.ch, &e);
    CHECK(e.cls == AXDZ_LITE_ERRCLASS_AXI_WR_RESULT && e.seq_valid && e.seq == rseq && e.resp == 2,
          "TX error class %#x seq %u (want %u) resp %u", e.cls, e.seq, rseq, e.resp);
    CHECK(reset_chan(tx, 4000) == AXDZ_OK, "TX reset after the RESULT fault");
    tx.pump();
    CHECK(tx.seen > seen0, "the packet whose RESULT failed was not sent");
    tx.reclaimed_posted = 0;
    back = tx.reclaim();
    CHECK(back == 3 && tx.reclaimed_posted >= 1, "TX reclaimed %llu (%llu posted)", (unsigned long long)back,
          (unsigned long long)tx.reclaimed_posted);
    err_lo = err_hi = 0;
    tx_out.clear();
    tx.on_wire.clear();
    tx.start(20);

    // ring: an RX descriptor fetch answered DECERR
    uint32_t dslot = (rx.ch.consumed + 3) % ring_entries();
    err_lo = cosim_virt_to_dma((uint8_t *)rx.ring + ((size_t)dslot << dev.stride_log2));
    err_hi = err_lo + 8;
    err_resp = 3;
    f.more(40);
    wait_until("RX descriptor fault", [&] {
        tx.pump(); f.pump();
        axdz_lite_cpl_t c;
        while (axdz_lite_poll(&rx.ch, &c) == AXDZ_OK) rx.check(c);
        if (axdz_lite_state(&rx.ch) == AXDZ_LITE_QSTATE_FAULT) return true;
        rx.post_all();
        return false;
    }, 100000);
    axdz_lite_error(&rx.ch, &e);
    CHECK(e.cls == AXDZ_LITE_ERRCLASS_AXI_RD_DESC && e.seq_valid && e.seq % ring_entries() == dslot && e.resp == 3,
          "RX error class %#x seq %u resp %u", e.cls, e.seq, e.resp);
    rx.pump();
    CHECK(reset_chan(rx, 4000) == AXDZ_OK, "RX reset after the descriptor fault");
    rx.reclaim();
    err_lo = err_hi = 0;
    err_resp = 2;
    rx.start();
    dump_app = [&] {
        std::fprintf(stderr, "  TX issued %llu completed %llu seen %llu total %llu; RX next %llu sent %zu of %llu\n",
                     (unsigned long long)tx.issued, (unsigned long long)tx.completed, (unsigned long long)tx.seen,
                     (unsigned long long)tx.total, (unsigned long long)rx.next_idx, rx.sent.size(),
                     (unsigned long long)f.total);
    };
    wait_until("both after the last recovery", [&] {
        tx.pump(); f.pump(); rx.pump();
        return tx.finished() && tx.on_wire.empty() && f.drained() && rx.next_idx == f.total;
    }, 200000);
    dump_app = nullptr;
    std::printf("  ring: RESULT write and descriptor fetch faults recovered\n");
    pass();
}
#endif

#ifdef COSIM_EMAC
// emacZero registers (emacZero/docs/registers.md)
const uint32_t MAC_CTRL = 0x04, MAC_TX_FRAME = 0x28, MAC_RX_FRAME = 0x30, MAC_RX_ERR = 0x38;
const uint32_t MAC_CTRL_TX_EN = 1u << 0, MAC_CTRL_RX_EN = 1u << 1, MAC_CTRL_PROMISC = 1u << 2,
               MAC_CTRL_100M = 1u << 3, MAC_CTRL_FULL_DUPLEX = 1u << 5, MAC_CTRL_PASSTHROUGH = 1u << 8;
const uint32_t ETH_MIN = 60, ETH_MAX = 1514;   // frame bytes without the FCS

void mac_wr(uint32_t off, uint32_t v) { cosim_mmio_write32(MAC_BASE + off, v); }
uint32_t mac_rd(uint32_t off) { return cosim_mmio_read32(MAC_BASE + off); }

// The TX channel sends frames through the MAC, the MII loopback brings them
// back and the RX channel receives them: padded to 60 bytes, FCS stripped.
// Every ninth frame has MII rx_er forced on the wire; with PASSTHROUGH the
// MAC still delivers it, with terror, and the RX result must carry BAD.
void test_emac_loopback()
{
    begin("emac_loopback");
    const uint64_t N = 120;
    mac_wr(MAC_CTRL, MAC_CTRL_TX_EN | MAC_CTRL_RX_EN | MAC_CTRL_PROMISC | MAC_CTRL_100M | MAC_CTRL_FULL_DUPLEX
                         | MAC_CTRL_PASSTHROUGH);
    auto is_bad = [](uint64_t f) { return f % 9 == 4; };
    bad_frame = is_bad;
    mii_frames = 0;
    RxApp rx;
    rx.p_small = 0;                      // whole frames compared (truncation is the core variant's)
    rx.start();
    rx.post_all();
    TxApp tx;
    tx.fixed = {14, 59, 60, 61, 64, 65, 600, 1024, 1513, ETH_MAX};
    tx.min_n = 14;
    tx.max_n = ETH_MAX;
    // the frame carries its index where RxApp looks for it and a local
    // experimental EtherType (no length field, no pause or VLAN frame)
    tx.shape = [&](std::vector<uint8_t> &d) {
        uint32_t tag = ID_TAG | (uint32_t)rx.sent.size();
        std::memcpy(d.data(), &tag, 4);
        d[12] = 0x88;
        d[13] = 0xB5;
        Packet p{d, is_bad(rx.sent.size()) ? 0 : -1};
        if (p.data.size() < ETH_MIN) p.data.resize(ETH_MIN, 0);
        rx.sent.push_back(p);
    };
    tx.start(N);
    wait_until("loopback frames", [&] { tx.pump(); rx.pump(); return tx.finished() && rx.next_idx == N; }, 400000);
    uint64_t want_bad = 0;
    for (uint64_t f = 0; f < N; f++) want_bad += is_bad(f);
    CHECK(rx.placed == N && rx.truncated == 0 && rx.bad == want_bad, "RX placed %llu bad %llu, expected %llu bad",
          (unsigned long long)rx.placed, (unsigned long long)rx.bad, (unsigned long long)want_bad);
    CHECK(mii_frames == N, "%llu frames on the wire", (unsigned long long)mii_frames);
    CHECK(mac_rd(MAC_TX_FRAME) == N && mac_rd(MAC_RX_FRAME) == N, "MAC TX_FRAME %u RX_FRAME %u",
          mac_rd(MAC_TX_FRAME), mac_rd(MAC_RX_FRAME));
    CHECK(mac_rd(MAC_RX_ERR) == want_bad, "MAC RX_ERR %u", mac_rd(MAC_RX_ERR));
    std::printf("  %llu frames, %llu bad\n", (unsigned long long)rx.placed, (unsigned long long)rx.bad);
    bad_frame = nullptr;
    pass();
}
#endif

}  // namespace

int main(int argc, char **argv)
{
    uint32_t seed = argc > 1 ? (uint32_t)std::strtoul(argv[1], nullptr, 0) : 1u;
    lat_delay = argc > 2 ? (uint32_t)std::strtoul(argv[2], nullptr, 0) : 0u;
    rng.seed(seed);
    std::printf("axidmaZero lite C driver co-simulation, seed %u, CLK_HZ %u\n", seed, (unsigned)COSIM_CLK_HZ);
    Verilated::commandArgs(argc, argv);
    top = new Top;
    test_probe();
    test_windows();
#ifdef COSIM_EMAC
    test_emac_loopback();
#else
    test_tx();
    test_rx();
    test_rx_starvation();
    test_rx_stop_mid_packet();
    test_seq_wrap();
    test_throughput();
    test_rx_page_cross();
    test_long_stalls();
    test_interrupts();
    test_faults();
    test_rx_reset_under_traffic();
#endif
    top->final();
    delete top;
    if (COSIM_LITE_OUTSTANDING > 1)
        std::printf("bursts in flight, most seen: read %zu, write %zu (limit %u)\n", max_rd_inflight,
                    max_wr_inflight, COSIM_LITE_OUTSTANDING);
    std::printf("ALL PASS (%llu cycles)\n", (unsigned long long)cycles);
    return 0;
}
