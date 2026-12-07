// axidmaZero - C driver co-simulation harness
// Author: Leonardo Capossio - bard0 design - hello@bard0.com
// Copyright (c) 2026 Leonardo Capossio
// SPDX-License-Identifier: Apache-2.0
//
// The real bare-metal driver (sw/baremetal/src/axidmazero.c, built as C)
// against the Verilated stage-1 core (axidmaz_core), docs/architecture.md
// section 14:
//   - MMIO is an AXI4-Lite master on s_axil; the delay hook advances the
//     clock, so the driver's bounded waits are simulated time.
//   - DMA addresses are synthetic, above 4 GiB (DMA_BASE), and map to
//     device memory behind an AXI4 slave with random ready, data and write
//     response delays. A write lands in device memory when its response is
//     given, so the publication order is what the CPU can observe.
//   - The CPU and device views of DMA memory are separate: cache clean
//     copies 64-byte CPU lines to the device, invalidate copies device
//     lines back, so a missing maintenance call reads or sends stale data.
//   - Streams: a random-ready sink on queue 0's m_axis, a random-gap
//     source on queue 1's s_axis; both drop their packet on stream_rst.
//   - The interrupt line is sampled between clocks, never inside eval.
//   - Built with COSIM_EMAC, the top is cosim_emac_top.v instead: the
//     streams go through emacZero's MAC in MII loopback (TX frames come
//     back on RX), the MAC's CSRs sit at MAC_BASE and MII rx_er can be
//     forced during chosen frames (BAD_FRAME end to end).
// Usage: cosim [seed [latency]]; latency (clocks per read burst and write
// response) applies to the throughput and RX-fault recovery measurements.
// Exit status 0 when every test passes.

#include <algorithm>
#include <array>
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
#include "Vaxidmaz_cosim_emac.h"
typedef Vaxidmaz_cosim_emac Top;
#else
#include "Vaxidmaz_core.h"
typedef Vaxidmaz_core Top;
#endif
#include "verilated.h"

#include "axidmazero.h"

#ifndef COSIM_CLK_HZ
#error "build with -DCOSIM_CLK_HZ=<the core's CLK_HZ>"
#endif

double sc_time_stamp() { return 0; }

namespace {

const uintptr_t CSR_BASE = 0x40000000u;        // CPU address of the CSR window
#ifndef COSIM_DMA_BASE
#define COSIM_DMA_BASE 0x120000000ull          // above 4 GiB (40-bit builds)
#endif
#ifndef COSIM_BEAT_LOG2
#define COSIM_BEAT_LOG2 3                      // memory beat, log2 bytes (MM_BYTES_LOG2)
#endif
#ifndef COSIM_MAX_LEN
#define COSIM_MAX_LEN 1518u
#endif
const uint64_t DMA_BASE = COSIM_DMA_BASE;      // device address of cpu_mem[0]
const uint32_t BL = COSIM_BEAT_LOG2, BEAT = 1u << BL;
const uint64_t BM = BEAT - 1;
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

// Accesses in [err_lo, err_hi) answer SLVERR (error injection).
uint64_t err_lo, err_hi;
bool err_hit(uint64_t a, uint64_t n) { return a < err_hi && a + n > err_lo; }

struct Burst { uint64_t addr; uint32_t len; uint32_t beat; uint32_t delay; uint32_t size; };
std::deque<Burst> ar_q, aw_q;
using AxiData = std::array<uint8_t, BEAT>;
struct WBeat { AxiData data; uint64_t strb; bool last; };
std::deque<WBeat> w_q;
struct BResp { uint64_t addr; std::vector<WBeat> beats; uint32_t delay; bool err; };
std::deque<BResp> b_q;
size_t peak_ar, peak_aw;
double p_ready = 0.7, p_rvalid = 0.8;
uint32_t max_delay = 12, min_delay = 0;
uint32_t lat_delay;                 // fixed burst latency for measurements (argv[2])
// a response on offer is held, payload and all, until it is accepted
bool r_held, b_held;
AxiData r_data;
uint32_t r_resp, b_resp;
bool r_last;
const uint8_t POISON = 0xDE;         // byte lanes a narrow read does not carry

void axi_drive()
{
    top->m_axi_arready = chance(p_ready);
    top->m_axi_awready = chance(p_ready);
    top->m_axi_wready = chance(p_ready);
    if (!r_held && !ar_q.empty() && ar_q.front().delay == 0 && chance(p_rvalid)) {
        // full-width beats, or one narrow beat: only its bytes are read
        // (and can fail); the other lanes carry poison
        const Burst &b = ar_q.front();
        uint32_t n = 1u << b.size;
        uint64_t a = b.size == BL ? (b.addr & ~BM) + (uint64_t)BEAT * b.beat : b.addr & ~(uint64_t)(n - 1);
        bool err = !dev_range(a, n) || err_hit(a, n);
        r_data.fill(POISON);
        if (!err)
            std::memcpy(r_data.data() + (a & BM), dev_mem + (a - DMA_BASE), n);
        r_resp = err ? 2 : 0;
        r_last = b.beat == b.len;
        r_held = true;
    }
    top->m_axi_rvalid = r_held;
    std::memcpy(&top->m_axi_rdata, r_data.data(), BEAT);
    top->m_axi_rresp = r_resp;
    top->m_axi_rlast = r_last;
    if (!b_held && !b_q.empty() && b_q.front().delay == 0 && chance(p_rvalid)) {
        b_resp = b_q.front().err ? 2 : 0;
        b_held = true;
    }
    top->m_axi_bvalid = b_held;
    top->m_axi_bresp = b_resp;
}

void axi_edge(bool ar, bool aw, bool w, bool r, bool b, uint64_t araddr, uint32_t arlen, uint32_t arsize,
              uint64_t awaddr, uint32_t awlen, const WBeat &write)
{
    if (r) r_held = false;
    if (b) b_held = false;
    for (auto &x : ar_q) if (x.delay) x.delay--;
    for (auto &x : b_q) if (x.delay) x.delay--;
    if (r) {
        Burst &f = ar_q.front();
        if (f.beat++ == f.len)
            ar_q.pop_front();
    }
    if (b) {
        BResp &f = b_q.front();
        if (!f.err)
            for (size_t i = 0; i < f.beats.size(); i++)
                for (uint32_t k = 0; k < BEAT; k++)
                    if (f.beats[i].strb >> k & 1)
                        dev_mem[(f.addr & ~BM) + BEAT * i + k - DMA_BASE] = f.beats[i].data[k];
        b_q.pop_front();
    }
    if (ar)
        ar_q.push_back({araddr, arlen, 0, urand(min_delay, max_delay), arsize});
    if (aw)
        aw_q.push_back({awaddr, awlen, 0, 0, BL});
    if (w)
        w_q.push_back(write);
    // a write burst is complete once its address and all its beats are in
    while (!aw_q.empty() && w_q.size() >= aw_q.front().len + 1u) {
        Burst a = aw_q.front();
        aw_q.pop_front();
        BResp br{a.addr, {}, urand(min_delay, max_delay), false};
        for (uint32_t i = 0; i <= a.len; i++) {
            br.beats.push_back(w_q.front());
            CHECK(w_q.front().last == (i == a.len), "WLAST on beat %u of a %u-beat burst", i, a.len + 1);
            w_q.pop_front();
        }
        uint64_t n = (uint64_t)BEAT * (a.len + 1);
        br.err = !dev_range(a.addr & ~BM, n) || err_hit(a.addr & ~BM, n);
        b_q.push_back(br);
    }
    if (ar) peak_ar = std::max(peak_ar, ar_q.size());
    if (aw) peak_aw = std::max(peak_aw, aw_q.size() + b_q.size());
}

// --- streams -----------------------------------------------------------------

struct Packet { std::vector<uint8_t> data; int err_at; bool user; };
std::deque<Packet> tx_out;           // packets the sink received
std::vector<uint8_t> tx_cur;
bool tx_cur_user;
double p_sink = 0.8, p_src = 0.8;

std::deque<Packet> rx_in;            // packets for the source, front in progress
size_t rx_pos;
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
    top->m_axis_tready = chance(p_sink);
    if (!src_held && !rx_in.empty() && !top->stream_rst && chance(p_src)) {
        const Packet &p = rx_in.front();
        bool empty = p.data.empty();
        top->s_axis_tdata = empty ? 0 : p.data[rx_pos];
        top->s_axis_tkeep = empty ? 0 : 1;
        top->s_axis_tlast = empty || rx_pos + 1 == p.data.size();
        top->s_axis_tuser = p.err_at == (int)rx_pos;
        src_held = true;
    }
    top->s_axis_tvalid = src_held;
}
#endif

void stream_edge(bool tx, uint8_t tdata, bool tlast, bool tuser, bool rx, bool srst)
{
    tx_beats += tx;
    rx_beats += rx;
    if (tx) {
        tx_cur.push_back(tdata);
        tx_cur_user |= tuser;
        if (tlast) {
            tx_out.push_back({tx_cur, -1, tx_cur_user});
            tx_cur.clear();
            tx_cur_user = false;
        }
    }
    if (rx) {
        src_held = false;
        const Packet &p = rx_in.front();
        if (p.data.empty() || ++rx_pos == p.data.size()) {
            rx_in.pop_front();
            rx_pos = 0;
            rx_taken++;
        }
    }
    if (srst) {
        // the stream peers reset with the core's stream interfaces
        tx_cur.clear();
        tx_cur_user = false;
        if (rx_pos != 0 || src_held) {
            if (rx_pos != 0) {
                rx_in.pop_front();
                rx_pos = 0;
            }
            src_held = false;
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
    uint32_t arlen = top->m_axi_arlen, awlen = top->m_axi_awlen, arsize = top->m_axi_arsize;
    WBeat write;
    if (w) {
        std::memcpy(write.data.data(), &top->m_axi_wdata, BEAT);
        write.strb = top->m_axi_wstrb;
        write.last = top->m_axi_wlast;
    }
    // full-width INCR bursts, or a naturally aligned narrow single beat (exact-length reads)
    if (ar) CHECK(top->m_axi_arburst == 1 && (top->m_axi_arsize == BL || (top->m_axi_arsize < BL && top->m_axi_arlen == 0
                  && (top->m_axi_araddr & ((1u << top->m_axi_arsize) - 1)) == 0)),
                  "AR addr %#llx size %u len %u burst %u", (unsigned long long)top->m_axi_araddr, top->m_axi_arsize,
                  top->m_axi_arlen, top->m_axi_arburst);
    if (aw) {
        CHECK(top->m_axi_awsize == BL && top->m_axi_awburst == 1, "AW size/burst");
        CHECK((top->m_axi_awcache & 1) == 0, "bufferable write (AWCACHE %u)", top->m_axi_awcache);
        uint64_t end = (awaddr & ~BM) + (uint64_t)BEAT * (awlen + 1) - 1;
        CHECK((awaddr >> 12) == (end >> 12), "write burst %#llx+%u crosses 4 KiB", (unsigned long long)awaddr, awlen);
    }
    if (ar) {
        uint64_t end = (araddr & ~BM) + (uint64_t)BEAT * (arlen + 1) - 1;
        CHECK((araddr >> 12) == (end >> 12), "read burst %#llx+%u crosses 4 KiB", (unsigned long long)araddr, arlen);
    }
    bool txh = top->m_axis_tvalid && top->m_axis_tready, rxh = top->s_axis_tvalid && top->s_axis_tready;
#ifdef COSIM_EMAC
    rxh = false;                     // the MAC feeds the RX stream; the harness only watches it
#endif
    uint8_t tdata = top->m_axis_tdata;
    bool tlast = top->m_axis_tlast, tuser = top->m_axis_tuser, srst = top->stream_rst;
    if (txh) CHECK(top->m_axis_tkeep == 1, "TX TKEEP %u", top->m_axis_tkeep);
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

    axi_edge(ar, aw, w, r, b, araddr, arlen, arsize, awaddr, awlen, write);
    stream_edge(txh, tdata, tlast, tuser, rxh, srst);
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
    CHECK(addr >= CSR_BASE && addr - CSR_BASE < AXDZ_CSR_WINDOW_BYTES && (addr & 3) == 0,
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
    rx_in.clear(); rx_pos = 0; src_held = false;
    tx_out.clear(); tx_cur.clear();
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

axdz_dev_t dev;
const axdz_queue_t *dbg_q[2];      // the queues set up, for timeout reports

void wr(uint32_t off, uint32_t v) { cosim_mmio_write32(CSR_BASE + off, v); }
uint32_t rd(uint32_t off) { return cosim_mmio_read32(CSR_BASE + off); }
uint32_t qoff(const axdz_queue_t &q, uint32_t off) { return AXDZ_QUEUE_OFFSET(q.index) + off; }

void begin(const char *name)
{
    cur_test = name;
    std::printf("--- %s\n", name);
    std::fflush(stdout);
    reset_core();
    heap_top = 0;
    peak_ar = peak_aw = 0;
    std::memset(cpu_mem, 0, MEM_BYTES);
    std::memset(dev_mem, 0, MEM_BYTES);
    err_lo = err_hi = 0;
    p_sink = p_src = 0.8;
    CHECK(axdz_probe(&dev, CSR_BASE) == AXDZ_OK, "probe");
}

void pass() { std::printf("PASS %s (%llu cycles)\n", cur_test, (unsigned long long)cycles); std::fflush(stdout); }

struct Rings { void *sq, *cq, *st; };

void setup(axdz_queue_t &q, uint32_t index, uint32_t log2, uint32_t epoch, uint32_t q_cfg, Rings *keep = nullptr)
{
    Rings r;
    if (keep && keep->sq) {
        r = *keep;
    } else {
        r.sq = dma_alloc(AXDZ_PKT_SQ_SIZE << log2, 4096);
        r.cq = dma_alloc(AXDZ_PKT_CQ_SIZE << log2, 4096);
        r.st = dma_alloc(AXDZ_STATUS_RECORD_BYTES, LINE);
        if (keep) *keep = r;
    }
    if (q.dev == nullptr)
        CHECK(axdz_queue_init(&q, &dev, index) == AXDZ_OK, "queue_init %u", index);
    if (!(dev.caps0 & AXDZ_CAP_EPOCH_ECHO)) epoch = 0;   // no EPOCH register
    axdz_queue_cfg_t cfg{r.sq, r.cq, r.st, log2, log2, epoch, 0, q_cfg};
    dbg_q[index & 1] = &q;
    int rc = axdz_queue_configure(&q, &cfg);
    CHECK(rc == AXDZ_OK, "configure queue %u: %d", index, rc);
    rc = axdz_queue_enable(&q);
    CHECK(rc == AXDZ_OK, "enable queue %u: %d", index, rc);
}

const uint32_t PKT_CTRL_TX = AXDZ_OPCODE_PKT | AXDZ_PKT_SQ_CONTROL_SOP_MASK | AXDZ_PKT_SQ_CONTROL_EOP_MASK;
const uint32_t SOF_EOF = AXDZ_CQ_STATUS_SOF_MASK | AXDZ_CQ_STATUS_EOF_MASK;
const uint32_t ID_TAG = 0xD5000000u;
const uint8_t GUARD = 0xA5;

// EPOCH as echoed: 0 without CAPS0.EPOCH_ECHO
uint32_t echo(uint32_t e) { return (dev.caps0 & AXDZ_CAP_EPOCH_ECHO) ? e : 0u; }

uint32_t sclass(uint32_t s) { return (s & AXDZ_CQ_STATUS_CLASS_MASK) >> AXDZ_CQ_STATUS_CLASS_LSB; }

// TX client: one buffer per SQ slot. Odd slots start near a 4 KiB
// boundary so some packets cross it.
struct TxApp {
    axdz_queue_t q{};
    uint32_t log2 = 4, epoch = 0x7100;
    uint32_t min_n = 1, max_n = 0;                // random lengths; max_n 0: MAX_LEN
    std::function<void(std::vector<uint8_t> &)> shape;   // edits each packet before it is sent
    uint8_t *pool = nullptr;
    std::vector<std::vector<uint8_t>> inflight;   // by SQ slot
    std::deque<std::vector<uint8_t>> expect;      // sent, not yet seen on the sink
    uint64_t total = 0, sent = 0, done = 0, sink_seen = 0;
    std::vector<uint32_t> fixed{1, 2, 7, 8, 9, 15, 16, 17, 60, 64, 65, 600, 601, 1024,
                                COSIM_MAX_LEN - 1, COSIM_MAX_LEN};

    static const uint32_t SLOT = ((COSIM_MAX_LEN + 4095u) / 4096u + 1u) * 4096u;
    uint8_t *buf(uint32_t slot)
    {
        uint32_t offset = slot & 1 ? (4096u - 600u) & ~BM : 0u;
        if (dev.caps0 & AXDZ_CAP_DRE)
            offset += slot & BM;
        return pool + slot * SLOT + offset;
    }

    void start(uint64_t n, Rings *keep = nullptr)
    {
        if (!pool) pool = static_cast<uint8_t *>(dma_alloc(SLOT << log2, 4096));
        setup(q, 0, log2, epoch, 0, keep);
        inflight.assign(1u << log2, {});
        total = n;
        sent = done = 0;
    }

    uint32_t next_len()
    {
        if (min_n == max_n) return min_n;         // one fixed length (throughput)
        if (sent < fixed.size()) return fixed[sent];
        return chance(0.4) ? urand(min_n, 128) : urand(min_n, max_n ? max_n : dev.max_len);
    }

    void pump()
    {
        bool posted = false;
        while (sent < total && axdz_sq_space(&q)) {
            uint32_t slot = axdz_ring_slot(q.sq_producer, log2), n = next_len();
            std::vector<uint8_t> d(n);
            for (auto &x : d) x = (uint8_t)urand(0, 255);
            if (shape) shape(d);
            std::memcpy(buf(slot), d.data(), n);
            AXDZ_CACHE_CLEAN(buf(slot), n);
            axdz_pkt_sq_t e{AXDZ_VIRT_TO_DMA(buf(slot)), 0, n, (uint32_t)sent ^ 0x5A5A0000u, PKT_CTRL_TX, 0};
            CHECK(axdz_pkt_submit(&q, &e) == AXDZ_OK, "TX submit");
            inflight[slot] = d;
            expect.push_back(d);
            sent++;
            posted = true;
        }
        if (posted) axdz_doorbell(&q);
        axdz_pkt_cq_t c;
        uint32_t got = 0;
        int rc;
        while ((rc = axdz_pkt_poll(&q, &c)) == AXDZ_OK) {
            uint32_t seq = q.cq_consumer - 1, slot = axdz_ring_slot(seq, log2);
            uint32_t n = (uint32_t)inflight[slot].size();
            CHECK(c.cookie == ((uint32_t)done ^ 0x5A5A0000u), "TX CQ %u cookie %#x", seq, c.cookie);
            CHECK(c.sq_seq == seq && c.cq_seq == seq, "TX CQ %u sequences %u/%u", seq, c.sq_seq, c.cq_seq);
            CHECK(c.status == SOF_EOF, "TX CQ %u status %#x", seq, c.status);
            CHECK(c.actual_bytes == n && c.packet_bytes == n, "TX CQ %u bytes %u/%u, sent %u", seq,
                  c.actual_bytes, c.packet_bytes, n);
            CHECK(c.epoch == echo(epoch) && c.metadata == 0, "TX CQ %u epoch %#x metadata %#x", seq, c.epoch, c.metadata);
            // the CQ entry follows the packet on the stream
            CHECK(!tx_out.empty(), "TX CQ %u published before its packet left the stream", seq);
            Packet p = tx_out.front();
            tx_out.pop_front();
            CHECK(p.data == expect.front(), "TX packet %llu differs (%zu bytes, sent %zu)",
                  (unsigned long long)done, p.data.size(), expect.front().size());
            CHECK(!p.user, "TX packet %llu with TUSER", (unsigned long long)done);
            expect.pop_front();
            done++;
            got++;
        }
        CHECK(rc == AXDZ_E_EMPTY, "TX poll %d", rc);
        if (got) axdz_cq_release(&q, got);
    }

    bool finished() const { return done == total; }
};

// RX client: one slot per SQ entry with guard bytes around the buffer.
struct RxApp {
    axdz_queue_t q{};
    uint32_t log2 = 4, epoch = 0x8100, off = 2;
    uint8_t *pool = nullptr;
    std::vector<uint32_t> cap;           // by SQ slot
    std::vector<Packet> sent;            // every packet given to the source
    uint64_t next_idx = 0;               // next packet a buffer may hold
    uint64_t posted_total = 0, placed = 0, truncated = 0, bad = 0, aborted = 0, empty_pk = 0;
    bool lossy = false;                  // a STOP or reset may cut or lose packets
    double p_small = 0.15;               // chance of a small buffer (truncation)
    uint64_t want = 0;                   // packets to place

    static const uint32_t PAD = 64;
    static const uint32_t SLOT = ((COSIM_MAX_LEN + 2 * PAD + 2047) / 2048) * 2048;
    uint8_t *slot_mem(uint32_t s) { return pool + s * SLOT; }
    uint8_t *buf(uint32_t s)
    {
        return slot_mem(s) + PAD + ((dev.caps0 & AXDZ_CAP_DRE) ? (s & BM) : 0u);
    }

    void start(uint32_t q_cfg_extra = 0, Rings *keep = nullptr)
    {
        if (!pool) pool = static_cast<uint8_t *>(dma_alloc(SLOT << log2, 4096));
        if (!(dev.caps0 & AXDZ_CAP_RX_OFFSET)) off = 0;
        setup(q, 1, log2, epoch, (off << AXDZ_Q_CFG_RX_OFFSET_LSB) | q_cfg_extra, keep);
        cap.assign(1u << log2, 0);
    }

    void send(uint32_t n, int err_at = -1)
    {
        Packet p;
        p.data.resize(n);
        for (auto &x : p.data) x = (uint8_t)urand(0, 255);
        if (n >= 4) {
            uint32_t tag = ID_TAG | (uint32_t)sent.size();
            std::memcpy(p.data.data(), &tag, 4);
        }
        p.err_at = err_at;
        p.user = false;
        sent.push_back(p);
        rx_in.push_back(p);
    }

    void send_random()
    {
        double r = std::uniform_real_distribution<double>(0, 1)(rng);
        uint32_t n = r < 0.02 ? 0 : r < 0.4 ? urand(4, 64) : r < 0.92 ? urand(4, dev.max_len)
                                                                     : urand(dev.max_len + 1, dev.max_len + 200);
        int err = chance(0.1) && n ? (int)urand(0, n - 1) : -1;
        send(n, err);
    }

    void post_all()
    {
        bool any = false;
        while (axdz_sq_space(&q)) {
            uint32_t s = axdz_ring_slot(q.sq_producer, log2);
            uint32_t c = chance(p_small) ? urand(off + 1, off + 300) & ~7u : SLOT - 2 * PAD;
            if (c <= off) c = 8;
            std::memset(slot_mem(s), GUARD, SLOT);
            AXDZ_CACHE_CLEAN(slot_mem(s), SLOT);
            axdz_pkt_sq_t e{0, AXDZ_VIRT_TO_DMA(buf(s)), c, (uint32_t)posted_total ^ 0xC0DE0000u, AXDZ_OPCODE_PKT, 0};
            CHECK(axdz_pkt_submit(&q, &e) == AXDZ_OK, "RX submit");
            cap[s] = c;
            posted_total++;
            any = true;
        }
        if (any) axdz_doorbell(&q);
    }

    int match(uint32_t seq, const uint8_t *b, uint32_t actual)
    {
        uint64_t idx;
        if (actual >= 4) {
            uint32_t tag;
            std::memcpy(&tag, b, 4);
            CHECK((tag & 0xFF000000u) == ID_TAG, "RX CQ %u: buffer starts %#x, no packet tag", seq, tag);
            idx = tag & 0xFFFFFFu;
        } else {
            // 0..3 bytes: the next packet that starts with them (only empty
            // packets are short, unless a STOP cut a packet)
            idx = next_idx;
            while (idx < sent.size() && !(sent[idx].data.size() >= actual
                                           && std::memcmp(sent[idx].data.data(), b, actual) == 0
                                           && (actual || sent[idx].data.empty() || lossy)))
                idx++;
        }
        CHECK(idx < sent.size() && idx >= next_idx, "RX CQ %u: packet %llu out of order (next %llu)", seq,
              (unsigned long long)idx, (unsigned long long)next_idx);
        CHECK(lossy || idx == next_idx, "RX CQ %u: packets %llu..%llu lost", seq, (unsigned long long)next_idx,
              (unsigned long long)idx - 1);
        next_idx = idx + 1;
        return (int)idx;
    }

    void pump(bool refill = true)
    {
        axdz_pkt_cq_t c;
        uint32_t got = 0;
        int rc;
        while ((rc = axdz_pkt_poll(&q, &c)) == AXDZ_OK) {
            uint32_t seq = q.cq_consumer - 1, s = axdz_ring_slot(seq, log2);
            CHECK(c.sq_seq == seq && c.cq_seq == seq, "RX CQ %u sequences %u/%u", seq, c.sq_seq, c.cq_seq);
            CHECK(c.epoch == echo(epoch) && c.metadata == 0, "RX CQ %u epoch %#x", seq, c.epoch);
            CHECK((c.status & SOF_EOF) == SOF_EOF, "RX CQ %u status %#x", seq, c.status);
            CHECK(!(c.status & AXDZ_CQ_STATUS_ERROR_MASK), "RX CQ %u ERROR, class %#x", seq, sclass(c.status));
            got++;
            bool ab = c.status & AXDZ_CQ_STATUS_ABORTED_MASK, tr = c.status & AXDZ_CQ_STATUS_TRUNCATED_MASK;
            bool bf = c.status & AXDZ_CQ_STATUS_BAD_FRAME_MASK;
            CHECK(!ab || lossy, "RX CQ %u ABORTED without STOP", seq);
            AXDZ_CACHE_INVALIDATE(slot_mem(s), SLOT);
            const uint8_t *b = buf(s);
            if (ab && !tr) {
                CHECK(c.actual_bytes == 0 && c.packet_bytes == 0, "RX CQ %u retired unused with bytes", seq);
                aborted++;
                continue;
            }
            uint32_t a = c.actual_bytes, limit = cap[s] - off;
            CHECK(a <= limit, "RX CQ %u: %u bytes in a %u-byte buffer", seq, a, cap[s]);
            for (uint32_t i = 0; i < off; i++) CHECK(b[i] == 0, "RX CQ %u: offset byte %u = %#x", seq, i, b[i]);
            int idx = match(seq, b + off, a);
            const Packet &p = sent[idx];
            uint32_t n = (uint32_t)p.data.size(), room = limit < dev.max_len ? limit : dev.max_len;
            if (ab) {
                aborted++;
                CHECK(a <= n && a <= c.packet_bytes && c.packet_bytes <= n, "RX CQ %u cut %u/%u of %u", seq, a,
                      c.packet_bytes, n);
            } else {
                CHECK(c.packet_bytes == n, "RX CQ %u: PACKET_BYTES %u, packet %d has %u", seq, c.packet_bytes, idx, n);
                CHECK(a == (n < room ? n : room), "RX CQ %u: ACTUAL_BYTES %u, packet %u room %u", seq, a, n, room);
                CHECK(tr == (n > room), "RX CQ %u: TRUNCATED %d, packet %u room %u", seq, tr, n, room);
                CHECK(bf == (p.err_at >= 0 || n == 0), "RX CQ %u: BAD_FRAME %d err_at %d", seq, bf, p.err_at);
                placed++;
                truncated += tr;
                bad += bf && n;
                empty_pk += n == 0;
            }
            CHECK(std::memcmp(b + off, p.data.data(), a) == 0, "RX CQ %u: data differs from packet %d", seq, idx);
            for (const uint8_t *end = slot_mem(s) + SLOT, *guard = b + off + a; guard < end; guard++)
                CHECK(*guard == GUARD, "RX CQ %u: guard byte after the data written (%#x)", seq, *guard);
            for (const uint8_t *guard = slot_mem(s); guard < b; guard++)
                CHECK(*guard == GUARD, "RX CQ %u: guard byte before the buffer written", seq);
        }
        CHECK(rc == AXDZ_E_EMPTY, "RX poll %d", rc);
        if (got) axdz_cq_release(&q, got);
        if (refill) post_all();
    }
};

uint64_t counter(const axdz_queue_t &q, uint32_t off)
{
    return (uint64_t)rd(qoff(q, off)) | (uint64_t)rd(qoff(q, off + 4)) << 32;
}

template <class F> void wait_until(const char *what, F done, uint64_t limit_us = 20000)
{
    for (uint64_t t = 0; !done(); t++) {
        if (t >= limit_us) {
            for (uint32_t q = 0; q < dev.num_queues; q++) {
                uint32_t b = AXDZ_QUEUE_OFFSET(q);
                std::fprintf(stderr, "queue %u: Q_STATUS %#x SQ_PRODUCER %u SQ_CONSUMER %u CQ_PRODUCER %u CQ_CONSUMER %u\n",
                             q, rd(b + AXDZ_QREG_Q_STATUS), rd(b + AXDZ_QREG_SQ_PRODUCER), rd(b + AXDZ_QREG_SQ_CONSUMER),
                             rd(b + AXDZ_QREG_CQ_PRODUCER), rd(b + AXDZ_QREG_CQ_CONSUMER));
                if (const axdz_queue_t *d = dbg_q[q])
                    std::fprintf(stderr, "  driver: sq_producer %u sq_posted %u sq_released %u cq_consumer %u "
                                 "cq_released %u cq_seen %u\n", d->sq_producer, d->sq_posted, d->sq_released,
                                 d->cq_consumer, d->cq_released, d->cq_seen);
            }
            wr(AXDZ_REG_SNAPSHOT, 1);
            std::fprintf(stderr, "FAULT_INFO %#x FAULT_SEQ %u\n", rd(AXDZ_REG_FAULT_INFO), rd(AXDZ_REG_FAULT_SEQ));
            fail("timeout waiting for %s", what);
        }
        axdz_platform_delay_us(1);
    }
}

// --- tests ----------------------------------------------------------------------

void test_probe()
{
    begin("probe");
    dbg_q[0] = dbg_q[1] = nullptr;
    CHECK(dev.num_queues == 2, "NUM_QUEUES %u", dev.num_queues);
    CHECK(dev.max_len == COSIM_MAX_LEN, "MAX_LEN %u", dev.max_len);
    CHECK((dev.version >> 16) == (AXDZ_VERSION_WORD >> 16), "VERSION %#x", dev.version);
    uint32_t want = AXDZ_CAP_RX_OFFSET | AXDZ_CAP_TX_SAF | AXDZ_CAP_COUNTERS | AXDZ_CAP_WATCHDOG
                    | AXDZ_CAP_FAULT_DETAIL | AXDZ_CAP_AXI_ATTR_RW | AXDZ_CAP_MAX_PACKET_RW
                    | AXDZ_CAP_TX_METADATA | AXDZ_CAP_EPOCH_ECHO;
#ifdef COSIM_CAPS0
    want = COSIM_CAPS0;
#endif
    CHECK(dev.caps0 == want, "CAPS0 %#x, expected %#x", dev.caps0, want);
    CHECK(dev.ring_log2_max == 10, "RING_INFO.LOG2_MAX %u", dev.ring_log2_max);
    CHECK((rd(AXDZ_REG_BUS_INFO) & AXDZ_BUS_INFO_P_ADDR_BITS_MASK) >> AXDZ_BUS_INFO_P_ADDR_BITS_LSB == 40,
          "P_ADDR_BITS");
    CHECK(rd(AXDZ_REG_CLK_HZ) == COSIM_CLK_HZ, "CLK_HZ %u", rd(AXDZ_REG_CLK_HZ));
    axdz_queue_t t{}, r{}, bad{};
    CHECK(axdz_queue_init(&t, &dev, 0) == AXDZ_OK && t.type == AXDZ_QTYPE_PKT_TX, "queue 0 type %u", t.type);
    CHECK(axdz_queue_init(&r, &dev, 1) == AXDZ_OK && r.type == AXDZ_QTYPE_PKT_RX, "queue 1 type %u", r.type);
    CHECK(axdz_queue_init(&bad, &dev, 2) == AXDZ_E_INVAL, "queue 2 accepted");
    CHECK(axdz_queue_state(&t) == AXDZ_QSTATE_DISABLED && axdz_queue_state(&r) == AXDZ_QSTATE_DISABLED, "reset state");
    // a misaligned ring and an oversized ring are refused before any write
    void *sq = dma_alloc(AXDZ_PKT_SQ_SIZE << 4, 4096), *cq = dma_alloc(AXDZ_PKT_CQ_SIZE << 4, 4096);
    void *st = dma_alloc(64, 64);
    axdz_queue_cfg_t c{static_cast<uint8_t *>(sq) + 32, cq, st, 4, 4, 0, 0, 0};
    CHECK(axdz_queue_configure(&t, &c) == AXDZ_E_INVAL, "misaligned SQ accepted");
    c = {sq, cq, st, 11, 4, 0, 0, 0};
    CHECK(axdz_queue_configure(&t, &c) == AXDZ_E_INVAL, "SQ beyond LOG2_MAX accepted");
    // A Q_CFG the hardware rejects: CMD_ERR, still DISABLED.
    uint32_t invalid_rx_policy = dev.caps0 & AXDZ_CAP_RX_SPILL ? 2u : 1u;
    c = {sq, cq, st, 4, 4, 0, 0, invalid_rx_policy << AXDZ_Q_CFG_RX_POLICY_LSB};
    CHECK(axdz_queue_configure(&r, &c) == AXDZ_E_INVAL, "illegal RX_POLICY accepted");
    CHECK(axdz_queue_state(&r) == AXDZ_QSTATE_DISABLED, "rejected CONFIGURE left the queue %u", axdz_queue_state(&r));
    CHECK(!(rd(qoff(r, AXDZ_QREG_Q_STATUS)) & AXDZ_Q_STATUS_CMD_ERR_MASK), "CMD_ERR left set");
    pass();
}

void test_tx()
{
    begin("tx");
    TxApp tx;
    tx.start(400);
    wait_until("TX packets", [&] { tx.pump(); return tx.finished(); }, 100000);
    CHECK(tx_out.empty() && tx.expect.empty(), "TX packets left over");
    uint32_t lo_n = tx.q.sq_producer;
    CHECK(rd(qoff(tx.q, AXDZ_QREG_SQ_CONSUMER)) == lo_n, "SQ_CONSUMER %u", rd(qoff(tx.q, AXDZ_QREG_SQ_CONSUMER)));
    wr(qoff(tx.q, AXDZ_QREG_CNT_SNAPSHOT), 1);
    CHECK(counter(tx.q, AXDZ_CNT_PACKETS) == 400, "PACKETS %llu", (unsigned long long)counter(tx.q, AXDZ_CNT_PACKETS));
    CHECK(counter(tx.q, AXDZ_CNT_SQ_FETCHES) == 400, "SQ_FETCHES");
    CHECK(axdz_queue_stop(&tx.q, 1000) == AXDZ_OK, "TX stop");
    CHECK(axdz_queue_reset(&tx.q, 1000) == AXDZ_OK, "TX reset");
    pass();
}

void test_rx()
{
    begin("rx");
    RxApp rx;
    rx.start();
    for (int i = 0; i < 300; i++) rx.send_random();
    rx.send(1, -1);   // shortest packets
    rx.send(dev.max_len, -1);
    rx.post_all();
    wait_until("RX packets", [&] { rx.pump(); return rx.next_idx == rx.sent.size(); });
    CHECK(rx.truncated && rx.bad && rx.placed == rx.sent.size(), "RX coverage: placed %llu truncated %llu bad %llu",
          (unsigned long long)rx.placed, (unsigned long long)rx.truncated, (unsigned long long)rx.bad);
    std::printf("  placed %llu, truncated %llu, bad %llu, empty %llu\n", (unsigned long long)rx.placed,
                (unsigned long long)rx.truncated, (unsigned long long)rx.bad, (unsigned long long)rx.empty_pk);
    volatile axdz_status_record_t *s = rx.q.status;
    AXDZ_CACHE_INVALIDATE((void *)s, 64);
    CHECK(s->cq_producer == rx.q.cq_consumer && s->epoch == rx.epoch, "status record %u/%#x", s->cq_producer, s->epoch);
    pass();
}

void test_rx_spill()
{
    begin("rx_spill");
    p_ready = p_rvalid = p_sink = p_src = 1.0;
    min_delay = max_delay = lat_delay;
    const uint32_t len = 1514, first_cap = 741, packets = 64;
    RxApp rx;
    rx.log2 = 5;
    rx.start(1u << AXDZ_Q_CFG_RX_POLICY_LSB);
    for (uint32_t i = 0; i < packets; ++i)
        rx.send(len);
    TxApp tx;
    tx.min_n = tx.max_n = len;
    tx.start(packets);

    const uint32_t first_data = first_cap - rx.off;
    const uint64_t start_bytes = rx_beats;
    uint64_t first_cycle = 0, first_bytes = 0;
    double rate = 0.0;
    wait_until("RX spill and concurrent TX", [&] {
        tx.pump();
        uint32_t accepted = 0;
        axdz_pkt_cq_t c;
        int rc;
        while ((rc = axdz_pkt_poll(&rx.q, &c)) == AXDZ_OK) {
            const uint32_t seq = rx.q.cq_consumer - 1;
            const uint32_t slot = axdz_ring_slot(seq, rx.log2);
            const bool first = !(seq & 1);
            const uint32_t offset = first ? rx.off : 0, n = first ? first_data : len - first_data;
            const auto &packet = rx.sent[seq / 2].data;
            const uint8_t *dst = rx.buf(slot);
            CHECK(c.sq_seq == seq && c.cq_seq == seq && c.cookie == seq && c.epoch == echo(rx.epoch),
                  "spill CQ %u identity", seq);
            CHECK(c.status == (first ? AXDZ_CQ_STATUS_SOF_MASK : AXDZ_CQ_STATUS_EOF_MASK) &&
                  c.actual_bytes == n && c.packet_bytes == (first ? 0u : len), "spill CQ %u status %#x", seq, c.status);
            AXDZ_CACHE_INVALIDATE(rx.slot_mem(slot), RxApp::SLOT);
            for (uint32_t i = 0; i < offset; ++i)
                CHECK(dst[i] == 0, "spill RX prefix");
            CHECK(std::memcmp(dst + offset, packet.data() + (first ? 0 : first_data), n) == 0,
                  "spill buffer %u data", seq);
            CHECK(dst[-1] == GUARD && dst[offset + n] == GUARD, "spill buffer %u guards", seq);
            ++accepted;
        }
        CHECK(rc == AXDZ_E_EMPTY, "spill RX poll %d", rc);
        if (accepted) axdz_cq_release(&rx.q, accepted);
        uint32_t seq = rx.q.sq_producer;
        while (seq < packets * 2 && axdz_sq_space(&rx.q)) {
            const uint32_t slot = axdz_ring_slot(seq, rx.log2);
            const uint32_t cap = seq & 1 ? len - first_data + 13 : first_cap;
            std::memset(rx.slot_mem(slot), GUARD, RxApp::SLOT);
            AXDZ_CACHE_CLEAN(rx.slot_mem(slot), RxApp::SLOT);
            axdz_pkt_sq_t e{0, AXDZ_VIRT_TO_DMA(rx.buf(slot)), cap, seq, AXDZ_OPCODE_PKT, 0};
            CHECK(axdz_pkt_submit(&rx.q, &e) == AXDZ_OK, "spill RX submit");
            ++seq;
        }
        if (seq != rx.q.sq_posted) axdz_doorbell(&rx.q);
        const uint64_t received = rx_beats - start_bytes;
        if (!first_cycle && received >= 4 * len) {
            first_cycle = cycles;
            first_bytes = received;
        }
        if (!rate && received >= 36 * len)
            rate = (double)(received - first_bytes) / (double)(cycles - first_cycle);
        return rx.q.cq_consumer == packets * 2 && tx.finished();
    });
    std::printf("  %u-byte packets across two buffers, RX %.3f bytes/clock with concurrent TX (%u cycles latency)\n",
                len, rate, lat_delay);
    p_ready = 0.7;
    p_rvalid = 0.8;
    min_delay = 0;
    max_delay = 12;
    p_sink = p_src = 0.8;
    pass();
}

// Both queues at once; RX is stopped, reset and reconfigured (new epoch)
// twice under traffic while TX keeps going.
void test_rx_stop_under_traffic()
{
    begin("rx_stop_under_traffic");
    TxApp tx;
    RxApp rx;
    Rings rr{};
    tx.start(600);
    rx.start(0, &rr);
    for (int round = 0; round < 3; round++) {
        for (int i = 0; i < 80; i++) rx.send_random();
        rx.post_all();
        uint64_t target = rx.sent.size() - 30;
        wait_until("RX packets", [&] { tx.pump(); rx.pump(); return rx.next_idx >= target; });
        if (round == 2) break;
        // STOP with packets still arriving: the entry in progress is cut
        rx.lossy = true;
        int rc;
        wait_until("RX QUIESCENT", [&] {
            rc = axdz_queue_stop(&rx.q, 5);
            rx.pump(false);
            tx.pump();
            return rc != AXDZ_E_TIMEOUT;
        });
        CHECK(rc == AXDZ_OK, "RX stop %d", rc);
        rx.pump(false);
        CHECK(axdz_queue_reset(&rx.q, 100) == AXDZ_OK, "RX reset");
        CHECK(axdz_queue_state(&tx.q) == AXDZ_QSTATE_RUNNING, "TX left RUNNING");
        rx.epoch++;
        rx.start(0, &rr);
    }
    wait_until("TX packets", [&] { tx.pump(); rx.pump(); return tx.finished(); });
    CHECK(rx.aborted > 0, "no entry was cut by STOP");
    std::printf("  TX %llu packets, RX placed %llu, aborted %llu\n", (unsigned long long)tx.done,
                (unsigned long long)rx.placed, (unsigned long long)rx.aborted);
    pass();
}

// Steady-state stream throughput, the lite core's method (cosim_lite.cpp
// test_throughput): always-ready memory and stream, 1514- and 60-byte
// packets, TX alone, RX alone, both at once, measured after 3 packets of
// warm-up in stream bytes per clock. Gigabit Ethernet at 125 MHz needs
// len / (len + 24): 0.984 at 1514 bytes, 0.714 at 60. "starved" counts
// pumps inside the window that found the core with nothing to do, judged
// before refilling (the harness, not the core, would then be the limit). A latency argument adds a
// fixed delay to every read burst and write response (DDR-like).
void test_throughput()
{
    begin("throughput");
    p_ready = p_rvalid = 1.0;
    min_delay = max_delay = lat_delay;
    p_sink = p_src = 1.0;
    std::vector<uint32_t> lengths{1514u, 60u};
    if (dev.max_len > 1518)
        lengths.push_back(dev.max_len);
    for (uint32_t len : lengths) {
        const uint32_t warm = 3, meas = len < 256 ? 200 : 20;
        double rate[3][2] = {};
        uint64_t starved[3][2] = {};
        for (int mode = 0; mode < 3; mode++) {      // 0 TX, 1 RX, 2 both
            bool use_tx = mode != 1, use_rx = mode != 0;
            TxApp tx;
            RxApp rx;
            tx.min_n = tx.max_n = len;
            rx.p_small = 0;
            if (use_rx) {
                rx.start();
                for (int i = 0; i < 64; i++) rx.send(len);
                rx.post_all();
            }
            if (use_tx)
                tx.start(64);
            uint64_t rx0 = 0, taken0 = rx_taken;    // RX buffers posted and packets taken since the start
            uint64_t b0[2] = {tx_beats, rx_beats}, c0[2] = {0, 0}, c1[2] = {0, 0}, bs[2] = {0, 0};
            auto step = [&] {
                // starved, judged before anything is refilled: every TX
                // packet posted has left the stream, or every RX buffer
                // posted has taken a packet, or the RX source ran dry
                bool open_tx = c0[0] && !c1[0], open_rx = c0[1] && !c1[1];
                if (open_tx && tx.sent - tx.done == tx_out.size()) starved[mode][0]++;
                if (open_rx && (rx.posted_total - rx0 <= rx_taken - taken0 || rx_in.empty())) starved[mode][1]++;
                // both kept supplied until both windows close
                if (use_tx && tx.total - tx.sent < 64) tx.total += 64;
                if (use_rx && rx_in.size() < 64) for (int i = 0; i < 64; i++) rx.send(len);
                if (use_tx) tx.pump();
                if (use_rx) rx.pump();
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
            if (use_tx) {
                tx.total = tx.sent;
                wait_until("TX drain", [&] { tx.pump(); if (use_rx) rx.pump(); return tx.finished(); });
                CHECK(axdz_queue_stop(&tx.q, 1000) == AXDZ_OK, "TX stop");
                CHECK(axdz_queue_reset(&tx.q, 1000) == AXDZ_OK, "TX reset");
            }
            if (use_rx) {
                wait_until("RX drain", [&] { rx.pump(); return rx.next_idx == rx.sent.size(); });
                rx.lossy = true;            // the buffers still posted retire unused
                int rc;
                wait_until("RX QUIESCENT", [&] { rc = axdz_queue_stop(&rx.q, 5); rx.pump(false); return rc != AXDZ_E_TIMEOUT; });
                CHECK(rc == AXDZ_OK, "RX stop %d", rc);
                rx.pump(false);
                CHECK(axdz_queue_reset(&rx.q, 100) == AXDZ_OK, "RX reset");
            }
        }
        const double line_rate = (double)len / (len + 24);
        std::printf("  %4u-byte packets, bytes/clock: TX alone %.3f, RX alone %.3f, both %.3f / %.3f"
                    " (1 Gb/s at 125 MHz: %.3f); starved pumps %llu %llu %llu %llu\n",
                    len, rate[0][0], rate[1][1], rate[2][0], rate[2][1], line_rate,
                    (unsigned long long)starved[0][0], (unsigned long long)starved[1][1],
                    (unsigned long long)starved[2][0], (unsigned long long)starved[2][1]);
        if (dev.max_len > 1518 && lat_delay <= 32)
            CHECK(std::min({rate[0][0], rate[1][1], rate[2][0], rate[2][1]}) >= line_rate,
                  "%u-byte traffic below the 1 Gb/s line-rate target", len);
    }
    std::printf("  Peak outstanding AXI bursts: reads %zu, writes %zu (memory latency %u cycles)\n",
                peak_ar, peak_aw, lat_delay);
#ifdef COSIM_RD_OUTSTANDING
    CHECK(peak_ar <= COSIM_RD_OUTSTANDING && peak_aw <= COSIM_WR_OUTSTANDING, "AXI burst credit overflow");
    if (dev.max_len > 1518 && lat_delay == 32)
        CHECK(peak_ar == COSIM_RD_OUTSTANDING && peak_aw == COSIM_WR_OUTSTANDING, "AXI burst credits were not used");
#endif
    p_ready = 0.7;
    p_rvalid = 0.8;
    min_delay = 0;
    max_delay = 12;
    p_sink = p_src = 0.8;
    pass();
}

// No buffers with DRAIN: packets are dropped and counted, then posting
// buffers recovers.
void test_rx_starvation()
{
    begin("rx_starvation");
    RxApp rx;
    rx.start(AXDZ_Q_CFG_DRAIN_MASK);
    for (int i = 0; i < 6; i++) rx.send(urand(64, 600));
    wait_until("drops", [&] { return rx_in.empty(); });
    wr(qoff(rx.q, AXDZ_QREG_CNT_SNAPSHOT), 1);
    CHECK(counter(rx.q, AXDZ_CNT_DROP_NORES) == 6, "DROP_NORES %llu",
          (unsigned long long)counter(rx.q, AXDZ_CNT_DROP_NORES));
    rx.next_idx = rx.sent.size();
    rx.post_all();
    // with DRAIN a packet that starts before a buffer is fetched is dropped too
    wait_until("buffers fetched", [&] { return rd(qoff(rx.q, AXDZ_QREG_SQ_CONSUMER)) == rx.q.sq_producer; });
    axdz_platform_delay_us(1);
    for (int i = 0; i < 40; i++) rx.send(urand(4, dev.max_len));
    wait_until("recovery", [&] { rx.pump(); return rx.next_idx == rx.sent.size(); });
    CHECK(rx.placed == 40, "placed %llu after starvation", (unsigned long long)rx.placed);
    pass();
}

void test_interrupts()
{
    begin("interrupts");
    TxApp tx;
    tx.start(0);
    axdz_queue_irq_mask(&tx.q, AXDZ_IRQ_STATUS_CQ_MASK);
    axdz_irq_global(&dev, 1);
    axdz_irq_arm(&tx.q);
    ticks(50);
    CHECK(!top->irq, "IRQ with nothing completed");
    tx.total = 1;
    tx.pump();
    wait_until("CQ interrupt", [&] { return top->irq != 0; });
    CHECK(axdz_irq_pending(&dev) == 1u, "IRQ_PENDING %#x", axdz_irq_pending(&dev));
    uint32_t c = axdz_queue_irq_ack(&tx.q);
    CHECK(c == AXDZ_IRQ_STATUS_CQ_MASK, "IRQ_STATUS %#x", c);
    ticks(4);
    CHECK(!top->irq, "IRQ still high after the acknowledge");
    // one interrupt per arm: a second completion without IRQ_ARM stays quiet
    tx.total = 2;
    tx.pump();
    wait_until("second completion", [&] { tx.pump(); return tx.finished(); });
    ticks(50);
    CHECK(!top->irq, "CQ interrupt without arming");
    // arming behind the producer notifies at once
    tx.total = 3;
    tx.pump();
    wait_until("third CQ", [&] {
        AXDZ_CACHE_INVALIDATE((void *)tx.q.status, 64);
        return tx.q.status->cq_producer == 3;
    });
    axdz_irq_arm(&tx.q);
    ticks(10);
    CHECK(top->irq, "IRQ_ARM behind the producer did not notify");
    axdz_queue_irq_ack(&tx.q);
    tx.pump();
    axdz_irq_global(&dev, 0);
    pass();
}

// A zero-length TX descriptor faults the queue (DESC_MALFORMED, no memory
// write); the driver recovers it per queue: consume, RESET, reconfigure.
void test_fault_recovery()
{
    begin("fault_recovery");
    TxApp tx;
    Rings tr{};
    tx.start(20, &tr);
    wait_until("TX traffic", [&] { tx.pump(); return tx.finished(); });
    axdz_queue_irq_mask(&tx.q, AXDZ_IRQ_STATUS_FAULT_MASK);
    axdz_pkt_sq_t e{AXDZ_VIRT_TO_DMA(tx.buf(0)), 0, 0, 0xBAD, PKT_CTRL_TX, 0};
    CHECK(axdz_pkt_submit(&tx.q, &e) == AXDZ_OK, "submit");
    axdz_doorbell(&tx.q);
    axdz_pkt_cq_t c;
    int rc;
    wait_until("ERROR entry", [&] { return (rc = axdz_pkt_poll(&tx.q, &c)) != AXDZ_E_EMPTY; });
    CHECK(rc == AXDZ_OK && c.cookie == 0xBAD && (c.status & AXDZ_CQ_STATUS_ERROR_MASK)
              && sclass(c.status) == AXDZ_ERRCLASS_DESC_MALFORMED, "fault entry status %#x", c.status);
    axdz_cq_release(&tx.q, 1);
    CHECK(axdz_queue_state(&tx.q) == AXDZ_QSTATE_FAULT, "state %u", axdz_queue_state(&tx.q));
    CHECK(axdz_queue_irq_ack(&tx.q) & AXDZ_IRQ_STATUS_FAULT_MASK, "no FAULT cause");
    CHECK(axdz_pkt_submit(&tx.q, &e) == AXDZ_OK && (axdz_doorbell(&tx.q), true), "post in FAULT");
    CHECK(axdz_queue_enable(&tx.q) == AXDZ_E_FAULT, "ENABLE in FAULT");
    CHECK(axdz_queue_reset(&tx.q, 1000) == AXDZ_OK, "reset from FAULT");
    tx.epoch++;
    tx.start(60, &tr);
    wait_until("TX after recovery", [&] { tx.pump(); return tx.finished(); });
    // the fault record names it
    wr(AXDZ_REG_SNAPSHOT, 1);
    uint32_t fi = rd(AXDZ_REG_FAULT_INFO);
    CHECK((fi & AXDZ_FAULT_INFO_VALID_MASK) && (fi & AXDZ_FAULT_INFO_CLASS_MASK) >> AXDZ_FAULT_INFO_CLASS_LSB
              == AXDZ_ERRCLASS_DESC_MALFORMED, "FAULT_INFO %#x", fi);
    pass();
}

// Fail one RX payload write with TX continuously supplied. Measure from
// the driver's first observation of FAULT to its first verified RX packet
// after a queue-local reset, and count TX bytes throughout that interval.
void test_rx_fault_under_traffic()
{
    begin("rx_fault_under_traffic");
    p_ready = p_rvalid = p_sink = p_src = 1.0;
    min_delay = max_delay = lat_delay;

    TxApp tx;
    RxApp rx;
    Rings rr{};
    tx.min_n = tx.max_n = 60;
    rx.p_small = 0;
    tx.start(1024);
    rx.start(0, &rr);
    for (int i = 0; i < 32; i++)
        rx.send(60);
    rx.post_all();
    wait_until("warm up both queues", [&] {
        tx.pump();
        rx.pump();
        return tx.done >= 4 && rx.placed >= 4;
    });
    const uint64_t reference_cycle = cycles;
    const uint64_t reference_tx = tx_beats;
    wait_until("unfaulted bidirectional traffic", [&] {
        tx.pump();
        rx.pump();
        return tx.done >= 12 && rx.placed == rx.sent.size();
    });
    const double reference_rate = (double)(tx_beats - reference_tx) / (double)(cycles - reference_cycle);

    // The fault address range covers only the RX payload pool. Only one
    // packet is offered before reset, so earlier RX completions are clean.
    err_lo = AXDZ_VIRT_TO_DMA(rx.pool);
    err_hi = err_lo + (RxApp::SLOT << rx.log2);
    const uint64_t injection_cycle = cycles;
    rx.send(60);
    wait_until("RX payload fault", [&] {
        tx.pump();
        return axdz_queue_state(&rx.q) == AXDZ_QSTATE_FAULT;
    });
    const uint64_t fault_cycle = cycles;
    const uint64_t fault_tx = tx_beats;
    err_lo = err_hi = 0;

    axdz_pkt_cq_t c{};
    wait_until("published RX fault completion", [&] {
        tx.pump();
        int rc = axdz_pkt_poll(&rx.q, &c);
        CHECK(rc == AXDZ_OK || rc == AXDZ_E_EMPTY, "RX fault poll %d", rc);
        return rc == AXDZ_OK;
    });
    CHECK((c.status & AXDZ_CQ_STATUS_ERROR_MASK) && sclass(c.status) == AXDZ_ERRCLASS_AXI_WR_PAYLOAD,
          "RX fault completion status %#x", c.status);
    axdz_cq_release(&rx.q, 1);
    wait_until("RX reset from FAULT", [&] {
        tx.pump();
        int rc = axdz_queue_reset(&rx.q, 0);
        CHECK(rc == AXDZ_OK || rc == AXDZ_E_TIMEOUT, "RX reset %d", rc);
        return rc == AXDZ_OK;
    });
    CHECK(axdz_queue_state(&tx.q) == AXDZ_QSTATE_RUNNING, "TX left RUNNING on RX reset");
    CHECK(rx_in.empty() && !src_held && rx_pos == 0, "fault packet did not finish at the source");

    rx.next_idx = rx.sent.size();  // the failed packet was accounted by its error completion
    rx.epoch++;
    rx.start(0, &rr);
    rx.post_all();
    const uint64_t target = rx.placed + 1;
    rx.send(60);
    wait_until("verified RX packet after recovery", [&] {
        tx.pump();
        rx.pump();
        return rx.placed == target;
    });
    const uint64_t recovery_clocks = cycles - fault_cycle;
    const uint64_t tx_during_recovery = tx_beats - fault_tx;
    CHECK(tx_during_recovery != 0, "TX did not progress during RX recovery");
    CHECK(axdz_queue_state(&tx.q) == AXDZ_QSTATE_RUNNING, "TX left RUNNING during recovery");
    wait_until("verified TX through recovery", [&] {
        tx.pump();
        return tx.finished();
    });
    std::printf("  RECOVERY delay=%u detect_clocks=%llu recover_clocks=%llu tx_bytes=%llu "
                "tx_bytes_per_clock=%.3f reference_tx_bytes_per_clock=%.3f\n",
                lat_delay, (unsigned long long)(fault_cycle - injection_cycle),
                (unsigned long long)recovery_clocks, (unsigned long long)tx_during_recovery,
                (double)tx_during_recovery / (double)recovery_clocks, reference_rate);
    p_ready = p_rvalid = p_sink = p_src = 0.8;
    min_delay = 0;
    max_delay = 12;
    pass();
}

// GLOBAL_CTRL.RESET with traffic on both queues: every queue DISABLED,
// then new lifetimes on both.
void test_global_reset()
{
    begin("global_reset");
    TxApp tx;
    RxApp rx;
    tx.start(1000000);
    rx.start();
    for (int i = 0; i < 60; i++) rx.send_random();
    rx.post_all();
    wait_until("traffic on both queues", [&] { tx.pump(); rx.pump(); return tx.done >= 40 && rx.placed >= 20; });
    rx.lossy = true;
    CHECK(axdz_global_reset(&dev, 1000) == AXDZ_OK, "global reset");
    CHECK(axdz_queue_state(&tx.q) == AXDZ_QSTATE_DISABLED && axdz_queue_state(&rx.q) == AXDZ_QSTATE_DISABLED,
          "not DISABLED after the global reset");
    CHECK(rd(AXDZ_REG_GLOBAL_STATUS) & AXDZ_GLOBAL_STATUS_ALL_DISABLED_MASK, "ALL_DISABLED");
    // rule (b): everything is back with software; start new lifetimes
    tx_out.clear();
    tx.expect.clear();
    tx.q.dev = nullptr;
    rx.q.dev = nullptr;
    tx.epoch++;
    rx.epoch++;
    tx.start(100);
    rx.start();
    // the source dropped the packet it was in (stream_rst); the rest are
    // still queued and the new lifetime takes them, in order
    rx.next_idx = rx.sent.size() - rx_in.size();
    rx.lossy = false;
    for (int i = 0; i < 60; i++) rx.send_random();
    rx.post_all();
    wait_until("both queues", [&] { tx.pump(); rx.pump(); return tx.finished() && rx.next_idx == rx.sent.size(); });
    pass();
}

#ifdef COSIM_EMAC
// emacZero registers (emacZero/docs/registers.md)
const uint32_t MAC_CTRL = 0x04, MAC_TX_FRAME = 0x28, MAC_RX_FRAME = 0x30, MAC_RX_ERR = 0x38, MAC_RX_ERR_ALIGN = 0x4C;
const uint32_t MAC_CTRL_TX_EN = 1u << 0, MAC_CTRL_RX_EN = 1u << 1, MAC_CTRL_PROMISC = 1u << 2,
               MAC_CTRL_100M = 1u << 3, MAC_CTRL_FULL_DUPLEX = 1u << 5, MAC_CTRL_PASSTHROUGH = 1u << 8;
const uint32_t ETH_MIN = 60, ETH_MAX = 1514;   // frame bytes without the FCS

void mac_wr(uint32_t off, uint32_t v) { cosim_mmio_write32(MAC_BASE + off, v); }
uint32_t mac_rd(uint32_t off) { return cosim_mmio_read32(MAC_BASE + off); }

// Queue 0 sends frames through the MAC, the MII loopback brings them back
// and queue 1 receives them: padded to 60 bytes, FCS stripped. Every ninth
// frame has MII rx_er forced on the wire; with PASSTHROUGH the MAC still
// delivers it, with terror, and the RX entry must carry BAD_FRAME.
void test_emac_loopback()
{
    begin("emac_loopback");
    const uint64_t N = 150;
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
        Packet p{d, is_bad(rx.sent.size()) ? 0 : -1, false};
        if (p.data.size() < ETH_MIN) p.data.resize(ETH_MIN, 0);
        rx.sent.push_back(p);
    };
    tx.start(N);
    wait_until("loopback frames", [&] { tx.pump(); rx.pump(); return tx.finished() && rx.next_idx == N; }, 200000);
    uint64_t want_bad = 0;
    for (uint64_t f = 0; f < N; f++) want_bad += is_bad(f);
    CHECK(rx.placed == N && rx.truncated == 0 && rx.bad == want_bad, "RX placed %llu bad %llu, expected %llu bad",
          (unsigned long long)rx.placed, (unsigned long long)rx.bad, (unsigned long long)want_bad);
    CHECK(mii_frames == N, "%llu frames on the wire", (unsigned long long)mii_frames);
    CHECK(mac_rd(MAC_TX_FRAME) == N && mac_rd(MAC_RX_FRAME) == N, "MAC TX_FRAME %u RX_FRAME %u",
          mac_rd(MAC_TX_FRAME), mac_rd(MAC_RX_FRAME));
    CHECK(mac_rd(MAC_RX_ERR) == want_bad && mac_rd(MAC_RX_ERR_ALIGN) == want_bad, "MAC RX_ERR %u RX_ERR_ALIGN %u",
          mac_rd(MAC_RX_ERR), mac_rd(MAC_RX_ERR_ALIGN));
    std::printf("  %llu frames, %llu truncated, %llu bad\n", (unsigned long long)rx.placed,
                (unsigned long long)rx.truncated, (unsigned long long)rx.bad);
    bad_frame = nullptr;
    pass();
}
#endif

}  // namespace

int main(int argc, char **argv)
{
    uint32_t seed = argc > 1 ? (uint32_t)std::strtoul(argv[1], nullptr, 0) : 1u;
    rng.seed(seed);
    lat_delay = argc > 2 ? (uint32_t)std::strtoul(argv[2], nullptr, 0) : 0u;
    std::printf("axidmaZero C driver co-simulation, seed %u, CLK_HZ %u\n", seed, (unsigned)COSIM_CLK_HZ);
    Verilated::commandArgs(argc, argv);
    top = new Top;
#ifndef COSIM_THROUGHPUT_ONLY
    test_probe();
#endif
#ifdef COSIM_EMAC
    test_emac_loopback();
    test_interrupts();
#elif defined(COSIM_THROUGHPUT_ONLY)
    test_throughput();
#else
    test_tx();
    test_rx();
    if (dev.caps0 & AXDZ_CAP_RX_SPILL)
        test_rx_spill();
    test_rx_starvation();
    test_interrupts();
    test_fault_recovery();
    test_rx_fault_under_traffic();
    test_rx_stop_under_traffic();
    test_global_reset();
    test_throughput();
#endif
    top->final();
    delete top;
    std::printf("ALL PASS (%llu cycles)\n", (unsigned long long)cycles);
    return 0;
}
