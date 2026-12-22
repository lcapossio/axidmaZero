# axidmaZero - lite personality reference model (docs/abi_lite.md)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Executable form of the lite ABI rules: build parameters, descriptor
validation, ring ownership, AXI burst planning, RX results, completion
moderation and the channel register / state machine. The RTL benches of
rtl/axidmaz_lite_core.v use it as their scoreboard."""

from __future__ import annotations

from dataclasses import dataclass, field

from .lite_abi import LiteABI, load_lite_abi

SEQ_MASK = 0xFFFF
ADDR_END = 1 << 32
WORD = 4


# ---------------------------------------------------------------------------
# Build parameters (section 14)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class LiteParams:
    descriptor_ring: int = 1
    ring_log2: int = 8
    stride_log2: int = 6
    tx_slots: int | None = None        # None: 2 in the ring tier, 1 in the direct tier
    max_len: int = 1518
    rx_cap_max: int = 2048
    max_burst: int = 16
    rx_fifo_words: int | None = None   # None: 2 * max_burst
    rx_drop: int = 0
    outstanding: int = 1               # AXI read / write bursts in flight
    clk_hz: int = 125_000_000
    impl_rev: int = 0
    st_bytes_log2: int = 0
    packet_prefetch: int = 0
    tx_user: int = 0                   # CONTROL.TLAST_TUSER drives TX TUSER[0] on TLAST
    addr_bits: int = 32                # above 32: each channel's ADDR_HI holds bits addr_bits-1:32

    @property
    def slots(self) -> int:
        return self.tx_slots if self.tx_slots is not None else (2 if self.descriptor_ring else 1)

    @property
    def fifo_words(self) -> int:
        return self.rx_fifo_words if self.rx_fifo_words is not None else 2 * self.max_burst

    @property
    def entries(self) -> int:
        return 1 << self.ring_log2

    def problems(self, abi: LiteABI | None = None) -> list[str]:
        """Reasons the build is illegal (empty when legal)."""
        abi = abi or load_lite_abi()
        m, out = abi.meta, []
        if self.descriptor_ring not in (0, 1):
            out.append("DESCRIPTOR_RING must be 0 or 1")
        if self.descriptor_ring:
            if not m["ring_log2_min"] <= self.ring_log2 <= m["ring_log2_max"]:
                out.append(f"RING_LOG2 must be {m['ring_log2_min']}..{m['ring_log2_max']}")
            if self.stride_log2 not in (4, 6):
                out.append("DESC_STRIDE_LOG2 must be 4 or 6")
            if self.slots not in (1, 2):
                out.append("TX_SLOTS must be 1 or 2 in the ring tier")
        elif self.slots != 1:
            out.append("TX_SLOTS must be 1 in the direct tier")
        if not 1 <= self.max_len <= 65535:
            out.append("MAX_LEN must be 1..65535")
        if self.rx_cap_max % WORD or not WORD <= self.rx_cap_max <= 65532:
            out.append("RX_CAP_MAX must be a multiple of 4, 4..65532")
        if self.max_burst not in (4, 8, 16, 32):
            out.append("MAX_BURST must be 4, 8, 16 or 32")
        if self.fifo_words not in (self.max_burst, 2 * self.max_burst):
            out.append("RX_FIFO_WORDS must be MAX_BURST or 2 * MAX_BURST")
        if self.rx_drop not in (0, 1):
            out.append("RX_DROP must be 0 or 1")
        if self.outstanding not in (1, 2, 4):
            out.append("OUTSTANDING must be 1, 2 or 4")
        if self.clk_hz <= 0 or self.clk_hz % 1_000_000 or self.clk_hz > 1_000_000_000:
            out.append("CLK_HZ must be a multiple of 1000000, up to 10^9")
        if not 0 <= self.impl_rev <= 0xFFFF:
            out.append("IMPL_REV must be 0..65535")
        if self.st_bytes_log2 not in (0, 2):
            out.append("ST_BYTES_LOG2 must be 0 or 2")
        if self.packet_prefetch not in (0, 1) or (
            self.packet_prefetch and (not self.descriptor_ring or self.slots != 2
                                      or self.st_bytes_log2 != 2 or self.outstanding == 1)
        ):
            out.append("PACKET_PREFETCH needs a 32-bit ring build with two TX slots and multiple outstanding bursts")
        if self.tx_user not in (0, 1):
            out.append("TX_USER must be 0 or 1")
        if not m["addr_bits"] <= self.addr_bits <= m["addr_bits_max"]:
            out.append(f"ADDR_BITS must be {m['addr_bits']} to {m['addr_bits_max']}")
        return out

    @property
    def addr_hi_mask(self) -> int:
        """The ADDR_HI bits built (0 without ADDR_HI)."""
        return (1 << (self.addr_bits - 32)) - 1

    def version_word(self, abi: LiteABI | None = None) -> int:
        abi = abi or load_lite_abi()
        if self.addr_bits > 32:
            minor = abi.meta["abi_minor_addr_hi"]
        elif self.tx_user:
            minor = abi.meta["abi_minor_tx_user"]
        elif self.st_bytes_log2 == 2:
            minor = abi.meta["abi_minor_stream32"]
        else:
            minor = abi.meta["abi_minor"]
        reg = abi.mreg("VERSION")
        return (reg.field("ABI_MAJOR").put(abi.meta["abi_major"]) |
                reg.field("ABI_MINOR").put(minor) | reg.field("IMPL_REV").put(self.impl_rev))

    def bus_info(self, abi: LiteABI | None = None) -> int:
        abi = abi or load_lite_abi()
        reg = abi.mreg("BUS_INFO")
        q, pa = reg.field("Q_ADDR_BITS"), reg.field("P_ADDR_BITS")
        return ((reg.reset & ~(q.mask | pa.mask)) | q.put(self.addr_bits) | pa.put(self.addr_bits)
                | reg.field("ST_BYTES_LOG2").put(self.st_bytes_log2))

    def lite_info(self, abi: LiteABI | None = None) -> int:
        abi = abi or load_lite_abi()
        r = abi.mreg("LITE_INFO")
        ring = self.descriptor_ring
        vals = {"DESCRIPTOR_RING": ring, "RX_CUT_THROUGH": 1, "COUNT_AGE_IRQ": 1, "RX_DROP": self.rx_drop,
                "DESC_REV": abi.meta["desc_rev"] if ring else 0, "RING_LOG2": self.ring_log2 if ring else 0,
                "STRIDE_LOG2": self.stride_log2 if ring else 0, "SEQ_BITS": abi.meta["seq_bits"],
                "TX_SLOTS": self.slots, "DIRECT_DEPTH": 0 if ring else 1, "TX_USER": self.tx_user,
                "ADDR_HI": int(self.addr_bits > 32)}
        return sum(r.field(k).put(v) for k, v in vals.items())

    def lite_limits(self, abi: LiteABI | None = None) -> int:
        abi = abi or load_lite_abi()
        r = abi.mreg("LITE_LIMITS")
        return (r.field("MAX_BURST").put(self.max_burst) | r.field("RX_FIFO_WORDS").put(self.fifo_words)
                | r.field("RX_CAP_MAX").put(self.rx_cap_max))

    def rtl_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_lite_core for this build."""
        return ({"DESCRIPTOR_RING": self.descriptor_ring, "RING_LOG2": self.ring_log2,
                "DESC_STRIDE_LOG2": self.stride_log2, "TX_SLOTS": self.slots, "MAX_LEN": self.max_len,
                "RX_CAP_MAX": self.rx_cap_max, "MAX_BURST": self.max_burst, "RX_FIFO_WORDS": self.fifo_words,
                "RX_DROP": self.rx_drop, "CLK_HZ": self.clk_hz, "IMPL_REV": self.impl_rev}
        # left out at its default, so wrappers without the parameter still take the dict
                | ({"OUTSTANDING": self.outstanding} if self.outstanding != 1 else {})
                | ({"ST_BYTES_LOG2": self.st_bytes_log2} if self.st_bytes_log2 else {})
                | ({"PACKET_PREFETCH": self.packet_prefetch} if self.packet_prefetch else {})
                | ({"TX_USER": self.tx_user} if self.tx_user else {})
                | ({"ADDR_BITS": self.addr_bits} if self.addr_bits != 32 else {}))

    def ring_span(self) -> int:
        return self.entries << self.stride_log2


# ---------------------------------------------------------------------------
# Sequences, ring ownership (section 8)
# ---------------------------------------------------------------------------

def diff16(a: int, b: int) -> int:
    return (a - b) & SEQ_MASK


def prod_legal(new: int, prod: int, done: int, entries: int) -> bool:
    """A PROD write is legal when bits 31:16 are 0 and the ring cannot
    overflow; rewriting the current value is a no-op (legal)."""
    if new < 0 or new >> 16:
        return False
    occ = diff16(prod, done)
    if occ > entries:
        raise ValueError("invariant broken: occupancy exceeds the ring")
    return diff16(new, prod) <= entries - occ


def slot_addr(ring_base: int, seq: int, p: LiteParams) -> int:
    return ring_base + ((seq & (p.entries - 1)) << p.stride_log2)


def ring_base_legal(base: int, p: LiteParams) -> bool:
    span = p.ring_span()
    return base % span == 0 and base + span <= ADDR_END


# ---------------------------------------------------------------------------
# Descriptor validation (sections 9, 11, 12)
# ---------------------------------------------------------------------------

def validate(kind: str, addr: int, control: int, p: LiteParams, abi: LiteABI | None = None) -> str | None:
    """Class of the fatal error of a ring descriptor or direct submission
    (CONTROL / LEN word), or None when it is valid. Order of the checks:
    malformed, unsupported, bounds. TLAST_TUSER is legal only on TX in a
    TX_USER build."""
    abi = abi or load_lite_abi()
    length = abi.field_of(abi.control, "LEN").get(control)
    tlast_tuser = abi.field_of(abi.control, "TLAST_TUSER").get(control)
    if control & abi.control_reserved or length == 0 or (tlast_tuser and not (kind == "TX" and p.tx_user)):
        return "DESC_MALFORMED"
    if addr % WORD:
        return "DESC_UNSUPPORTED"
    if kind == "TX":
        if length > p.max_len:
            return "DESC_UNSUPPORTED"
    elif kind == "RX":
        if length % WORD or length > p.rx_cap_max:
            return "DESC_UNSUPPORTED"
    else:
        raise ValueError(kind)
    if addr + round_up(length) > ADDR_END:
        return "BOUNDS"
    return None


def round_up(n: int) -> int:
    return (n + WORD - 1) // WORD * WORD


# ---------------------------------------------------------------------------
# AXI bursts (sections 11, 12): INCR, 4-byte beats, <= MAX_BURST, never
# across a 4 KiB boundary
# ---------------------------------------------------------------------------

def bursts(addr: int, nbytes: int, max_burst: int) -> list[tuple[int, int]]:
    """(address, beats) of the bursts covering round_up(nbytes) bytes. A
    burst ends at the next max_burst-word aligned address (so none crosses
    a 4 KiB page) or at the end of the data."""
    out, words = [], round_up(nbytes) // WORD
    while words:
        n = min(words, max_burst - (addr // WORD) % max_burst)
        out.append((addr, n))
        addr, words = addr + n * WORD, words - n
    return out


def last_strobe(nbytes: int) -> int:
    """WSTRB of the last beat of an RX packet of nbytes (> 0) bytes."""
    r = nbytes % WORD
    return 0xF if r == 0 else (1 << r) - 1


# ---------------------------------------------------------------------------
# RX results (section 12)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Result:
    nbytes: int
    bad: bool = False
    truncated: bool = False
    aborted: bool = False

    @property
    def cls(self) -> str:
        if self.aborted:
            return "ABORTED"
        if self.truncated:
            return "TRUNCATED"
        if self.bad:
            return "BAD_FRAME"
        return "NONE"

    def word(self, abi: LiteABI | None = None) -> int:
        abi = abi or load_lite_abi()
        f = abi.field_of
        return (f(abi.result, "BYTES").put(self.nbytes)
                | f(abi.result, "CLASS").put(abi.enums["errclass"][self.cls])
                | f(abi.result, "BAD").put(int(self.bad))
                | f(abi.result, "TRUNCATED").put(int(self.truncated))
                | f(abi.result, "ABORTED").put(int(self.aborted)))


def rx_packet(capacity: int, data: bytes, errs: list[bool] | None = None,
              cut: int | None = None) -> tuple[Result, bytes]:
    """Result and written bytes of an RX packet of `data` (TLAST on the
    last byte) into a buffer of `capacity` bytes. errs[i] is TUSER[0] of
    byte i. cut = bytes taken up to and including the STOP clock, when
    STOP cut the packet before its TLAST (cut < len(data)); the tail after
    the cut is discarded under RESYNC and does not change the result."""
    errs = errs if errs is not None else [False] * len(data)
    if len(errs) != len(data) or not data:
        raise ValueError("one error flag per byte, non-empty packet")
    taken = len(data) if cut is None else cut
    if cut is not None and not 0 <= cut < len(data):
        raise ValueError("a cut lies before TLAST")
    written = min(taken, capacity)
    res = Result(nbytes=written, bad=any(errs[:taken]), truncated=taken > capacity, aborted=cut is not None)
    return res, bytes(data[:written])


def tx_result(length: int) -> Result:
    return Result(nbytes=length)


def tx_tuser(control: int, p: LiteParams, abi: LiteABI | None = None) -> list[bool]:
    """TUSER[0] per stream beat of a valid TX entry (section 11): low on
    every beat but the TLAST one, which carries CONTROL.TLAST_TUSER in a
    TX_USER build (always low without TX_USER)."""
    abi = abi or load_lite_abi()
    length = abi.field_of(abi.control, "LEN").get(control)
    beats = -(-length // (1 << p.st_bytes_log2))
    flag = bool(p.tx_user and abi.field_of(abi.control, "TLAST_TUSER").get(control))
    return [False] * (beats - 1) + [flag]


# ---------------------------------------------------------------------------
# Completion moderation (section 10), stepped once per clock
# ---------------------------------------------------------------------------

@dataclass
class Moderation:
    armed: bool = False
    n: int = 0
    t: int = 0
    timing: bool = False                 # t runs: armed and n >= 1

    def arm(self, x: int, done: int) -> bool:
        """IRQ_ARM(x) against DONE (with this clock's completions already
        counted). True when COMPLETE is raised at once (channel stays
        disarmed)."""
        if x != done:
            self.armed = False
            return True
        self.armed, self.n, self.t, self.timing = True, 0, 0, False
        return False

    def step(self, completions: int, force: bool, tick: bool, count: int, age_us: int) -> bool:
        """One clock: `completions` entries completed (`force` if one had
        FORCE_IRQ), `tick` is the 1 us strobe. True when COMPLETE is
        raised (which disarms)."""
        if not self.armed:
            return False
        if self.timing and tick:
            self.t = min(self.t + 1, 255)
        if completions:
            self.n = min(self.n + completions, 255)
            self.timing = True
        fire = self.n >= 1 and (force or self.n >= max(count, 1) or self.t >= age_us)
        if fire:
            self.armed = False
        return fire


# ---------------------------------------------------------------------------
# Channel registers and state machine (sections 6, 7, 9, 13)
# ---------------------------------------------------------------------------

@dataclass
class Channel:
    kind: str                           # "TX" or "RX"
    p: LiteParams = field(default_factory=LiteParams)
    state: str = "DISABLED"
    ring_base: int = 0
    ring_base_l: int = 0
    cfg: int = 0
    cfg_l: int = 0
    prod: int = 0
    done: int = 0
    irq_status: int = 0
    irq_mask: int = 0
    coal: int = 0x00000001
    error_info: int = 0
    error_seq: int = 0
    addr_hi: int = 0                    # ADDR_HI: bits above 31 of every access of the channel
    addr: int = 0                       # direct tier: staging ADDR
    snap_addr: int = 0                  # ADDR snapshotted by the accepted LEN
    len_w: int = 0
    busy: bool = False
    done_valid: bool = False
    result: Result | None = None
    mod: Moderation = field(default_factory=Moderation)
    abi: LiteABI = field(default_factory=load_lite_abi)

    # -- helpers ------------------------------------------------------------
    def _cause(self, name: str) -> None:
        self.irq_status |= self.abi.creg("IRQ_STATUS").field(name).mask

    def _cmd_err(self) -> None:
        self._cause("CMD_ERR")

    @property
    def ring(self) -> bool:
        return bool(self.p.descriptor_ring)

    def reset_regs(self) -> None:
        """Accepted channel RESET: every channel register to its reset value
        (RESYNC is the stream side's and is not held here)."""
        fresh = Channel(self.kind, self.p, abi=self.abi)
        for k, v in vars(fresh).items():
            if k not in ("kind", "p", "abi"):
                setattr(self, k, v)

    # -- register writes (full-word unless noted) -----------------------------
    def write_cmd(self, value: int, mem_quiet: bool = True, stream_quiet: bool = True) -> None:
        q = self.abi.enums["qcmd"]
        s = self.state
        if value == q["NOP"]:
            return
        if value == q["CONFIGURE"] and s == "DISABLED":
            if self.ring and not ring_base_legal(self.ring_base, self.p):
                self._cmd_err()
                return
            self.ring_base_l, self.cfg_l, self.state = self.ring_base, self.cfg, "CONFIGURED"
        elif value == q["ENABLE"] and s in ("CONFIGURED", "QUIESCENT"):
            self.state = "RUNNING"
        elif value == q["STOP"] and s == "RUNNING":
            self.state = "STOPPING"
        elif value == q["RESET"] and (s in ("CONFIGURED", "QUIESCENT") or
                                      (s == "FAULT" and mem_quiet and (stream_quiet or self.kind == "RX"))):
            self.reset_regs()
        else:
            self._cmd_err()

    def write_rws(self, name: str, value: int) -> None:
        if self.state != "DISABLED":
            return
        if name == "RING_BASE" and self.ring:
            self.ring_base = value & 0xFFFFFFFF
        elif name == "CFG" and self.p.rx_drop and self.kind == "RX":
            self.cfg = value & 1
        elif name == "ADDR_HI":
            self.addr_hi = value & self.p.addr_hi_mask

    def bus_addr(self, addr32: int) -> int:
        """The AXI address of a 32-bit channel address (ring, descriptor,
        buffer or RESULT): ADDR_HI on top."""
        return (self.addr_hi << 32) | (addr32 & 0xFFFFFFFF)

    def submit_ok(self) -> bool:
        return self.state in ("CONFIGURED", "RUNNING", "QUIESCENT")

    def write_prod(self, value: int) -> bool:
        """Ring doorbell. True when the value is accepted (it may fault)."""
        if not self.ring:
            return False
        if not self.submit_ok():
            self._cmd_err()
            return False
        if not prod_legal(value, self.prod, self.done, self.p.entries):
            self.fault("SEQ_ILLEGAL", seq=None)
            return False
        self.prod = value
        return True

    def write_len(self, value: int) -> bool:
        """Direct submission. True when accepted (validation happens at
        execution and may fault)."""
        if self.ring:
            return False
        if not self.submit_ok() or self.busy:
            self._cmd_err()
            return False
        self.len_w, self.busy, self.done_valid, self.result = value, True, False, None
        self.snap_addr = self.addr
        return True

    def write_arm(self, value: int) -> None:
        if value >> 16:
            self._cmd_err()
            return
        if self.mod.arm(value, self.done):
            self._cause("COMPLETE")

    def write_irq_status(self, value: int) -> None:
        self.irq_status &= ~value

    # -- hardware events ------------------------------------------------------
    def complete(self, res: Result) -> None:
        """An entry completed (its RESULT write confirmed, or the direct
        result registers updated). Moderation is stepped separately
        (Moderation.step), once per clock."""
        if not self.ring:
            self.result, self.done_valid, self.busy = res, True, False
        self.done = (self.done + 1) & SEQ_MASK

    def stopped(self) -> None:
        if self.state != "STOPPING":
            raise ValueError("not STOPPING")
        self.state = "QUIESCENT"
        self._cause("STOPPED")

    def fault(self, cls: str, seq: int | None, resp: int = 0) -> None:
        if self.state == "FAULT":
            return
        if self.state == "DISABLED":
            raise ValueError("no fault in DISABLED")
        r = self.abi.creg("ERROR_INFO")
        self.error_info = (r.field("VALID").put(1) | r.field("SEQ_VALID").put(int(seq is not None))
                           | r.field("RESP").put(resp)
                           | r.field("CLASS").put(self.abi.enums["errclass"][cls]))
        self.error_seq = seq & SEQ_MASK if seq is not None else 0
        self.state = "FAULT"
        self._cause("FAULT")

    # -- register reads -------------------------------------------------------
    def status_word(self, mem_quiet: bool = True, stream_quiet: bool = True, resync: bool = False) -> int:
        f = self.abi.creg("STATUS").field
        cause = self.abi.creg("IRQ_STATUS").field
        res = self.result if (not self.ring and self.done_valid) else None
        w = (f("STATE").put(self.abi.enums["qstate"][self.state]) | f("MEM_QUIET").put(int(mem_quiet))
             | f("STREAM_QUIET").put(int(stream_quiet)) | f("ARMED").put(int(self.mod.armed))
             | f("CMD_ERR").put(int(bool(self.irq_status & cause("CMD_ERR").mask)))
             | f("RESYNC").put(int(resync and self.kind == "RX"))
             | f("FAULT_CLASS").put(self.abi.creg("ERROR_INFO").field("CLASS").get(self.error_info)))
        if not self.ring:
            w |= f("BUSY").put(int(self.busy)) | f("DONE_VALID").put(int(self.done_valid))
            if res is not None:
                w |= (f("BAD").put(int(res.bad)) | f("TRUNCATED").put(int(res.truncated))
                      | f("ABORTED").put(int(res.aborted))
                      | f("RESULT_CLASS").put(self.abi.enums["errclass"][res.cls]))
        return w

    def irq_pending(self) -> bool:
        return bool(self.irq_status & self.irq_mask)
