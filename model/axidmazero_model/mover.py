# axidmaZero - internal mover contract model (docs/movers.md)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Executable form of the frontend/mover contract.

- ``load_mover`` reads abi/axidmazero_mover.toml (packed word layouts).
- ``check_cmd`` is the legal-command table plus the build-profile rules.
- ``plan_read`` / ``plan_write`` are the deterministic burst split.
- ``ReadMover`` / ``WriteMover`` execute commands against a byte memory and
  produce the beats, AXI transfers and results the RTL must match.
- ``check_results`` / ``check_beats`` are scoreboard checks on any trace.
"""

from __future__ import annotations

import tomllib
from dataclasses import dataclass
from pathlib import Path

from .abi import Enum, Field

MOVER_PATH = Path(__file__).resolve().parents[2] / "abi" / "axidmazero_mover.toml"
PAGE = 4096


# ---------------------------------------------------------------------------
# Specification
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Packed:
    """A packed bit vector with named fields (bit 0 = LSB)."""

    name: str
    desc: str
    width: int
    fields: tuple[Field, ...]

    def __post_init__(self) -> None:
        used = 0
        for f in self.fields:
            if f.width < 1 or f.lsb + f.width > self.width:
                raise ValueError(f"{self.name}.{f.name} does not fit in {self.width} bits")
            if used & f.mask:
                raise ValueError(f"{self.name}.{f.name} overlaps another field")
            used |= f.mask

    @property
    def used_mask(self) -> int:
        m = 0
        for f in self.fields:
            m |= f.mask
        return m

    def field(self, name: str) -> Field:
        for f in self.fields:
            if f.name == name:
                return f
        raise KeyError(f"{self.name} has no field {name}")

    def pack(self, values: dict[str, int]) -> int:
        word = 0
        for name, value in values.items():
            word |= self.field(name).put(value)
        return word

    def unpack(self, word: int) -> dict[str, int]:
        if word < 0 or word >> self.width:
            raise ValueError(f"{self.name}: word wider than {self.width} bits")
        if word & ~self.used_mask:
            raise ValueError(f"{self.name}: unlisted bits set ({word & ~self.used_mask:#x})")
        return {f.name: f.get(word) for f in self.fields}


def _packed(name: str, raw: dict, width: int | None = None) -> Packed:
    fields = tuple(Field(f["name"], f["lsb"], f["width"], f.get("desc", "")) for f in raw["fields"])
    if width is None:
        width = raw.get("width", max(f.lsb + f.width for f in fields))
    return Packed(name, raw.get("desc", ""), width, fields)


class MoverSpec:
    """Parsed abi/axidmazero_mover.toml."""

    def __init__(self, raw: dict):
        self.raw = raw
        self.meta = raw["meta"]
        self.prefix = self.meta["prefix"]
        self.rev = self.meta["rev"]
        self.max_cmds = self.meta["max_cmds"]
        self.enums: dict[str, Enum] = {}
        for name, e in raw["enums"].items():
            values = {v["name"]: v["value"] for v in e["values"]}
            extra = {v["name"]: {"desc": v.get("desc", "")} for v in e["values"]}
            self.enums[name] = Enum(name, e["desc"], values, extra)
        self.packed = {n: _packed(n, p) for n, p in raw["packed"].items()}
        self.tags = {n: _packed(n, t, self.packed["cmd"].field("TAG").width) for n, t in raw["tags"].items()}
        self.cmd, self.result, self.beat = self.packed["cmd"], self.packed["result"], self.packed["beat"]
        self.drop = self.packed["drop"]
        if self.max_cmds >= 1 << self.result.field("TID").width:
            raise ValueError("max_cmds must be below the TID range")
        for f in ("QUEUE", "GEN", "TAG"):
            if self.cmd.field(f).width != self.result.field(f).width:
                raise ValueError(f"CMD.{f} and RESULT.{f} differ in width")

    def op(self, name: str) -> int:
        return self.enums["op"][name]


_cached: MoverSpec | None = None


def load_mover(path: Path | None = None) -> MoverSpec:
    global _cached
    if path is None and _cached is not None:
        return _cached
    with open(path or MOVER_PATH, "rb") as fh:
        spec = MoverSpec(tomllib.load(fh))
    if path is None:
        _cached = spec
    return spec


# ---------------------------------------------------------------------------
# Build parameters and command legality
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class MoverBuild:
    dw_bytes: int = 8          # AXI data width in bytes (4..64)
    max_burst: int = 16        # beats per full-width burst (1..256)
    addr_bits: int = 32        # master address width
    dre: bool = False          # CAPS0.DRE: byte-granular addresses

    def __post_init__(self) -> None:
        if self.dw_bytes not in (4, 8, 16, 32, 64):
            raise ValueError("dw_bytes must be a power of two in 4..64")
        if not 1 <= self.max_burst <= 256:
            raise ValueError("max_burst must be 1..256")


def check_cmd(cmd: dict[str, int], mover: str, build: MoverBuild, spec: MoverSpec | None = None) -> str | None:
    """Return why ``cmd`` is illegal for this mover and build, or None."""
    spec = spec or load_mover()
    full = {f.name: 0 for f in spec.cmd.fields} | cmd
    spec.cmd.pack(full)                      # every field fits its width
    op, port, cls = full["OP"], full["PORT"], full["CLASS"]
    e = spec.enums
    if port not in (e["port"]["STREAM"], e["port"]["CONTROL"]):
        return "PORT"
    if cls not in e["class"].values.values():
        return "CLASS"
    if mover not in ("read", "write"):
        raise ValueError(mover)
    if op != spec.op("MOVE"):
        return "OP"
    if mover == "read" and full["TRUNC"]:
        return "TRUNC on read"
    if mover == "write":
        if full["OVERFETCH"] or full["JOIN"]:
            return "OVERFETCH/JOIN on write"
        if full["TRUNC"] and port != e["port"]["STREAM"]:
            return "TRUNC on CONTROL"
    if full["LEN"] == 0:
        return "LEN"
    if full["ADDR"] + full["LEN"] > 1 << build.addr_bits:
        return "address width"
    if not build.dre:
        align = build.dw_bytes if cls == e["class"]["PAYLOAD"] else min(build.dw_bytes, 32)
        if full["ADDR"] % align:
            return "alignment"
        if full["JOIN"] and full["LEN"] % build.dw_bytes:
            return "JOIN length"
    return None


# ---------------------------------------------------------------------------
# Burst planning
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Xfer:
    """One AXI burst: AxADDR, beats (AxLEN + 1), bytes per beat (2**AxSIZE)."""

    addr: int
    beats: int
    size: int

    @property
    def end(self) -> int:
        return self.addr + self.beats * self.size


def _full_bursts(start: int, end: int, build: MoverBuild) -> list[Xfer]:
    """Greedy full-width bursts over word-aligned [start, end)."""
    dw, out = build.dw_bytes, []
    a = start
    while a < end:
        to_page = (PAGE - a % PAGE) // dw
        beats = min(build.max_burst, (end - a) // dw, to_page)
        out.append(Xfer(a, beats, dw))
        a += beats * dw
    return out


def _narrow(a: int, b: int, dw: int) -> list[Xfer]:
    """Naturally aligned power-of-two single-beat reads covering [a, b)."""
    out = []
    while a < b:
        size = dw
        while size > 1 and (a % size or a + size > b):
            size //= 2
        out.append(Xfer(a, 1, size))
        a += size
    return out


def _down(x: int, dw: int) -> int:
    return x - x % dw


def _up(x: int, dw: int) -> int:
    return _down(x + dw - 1, dw)


def plan_write(addr: int, nbytes: int, build: MoverBuild) -> list[Xfer]:
    if nbytes == 0:
        return []
    return _full_bursts(_down(addr, build.dw_bytes), _up(addr + nbytes, build.dw_bytes), build)


def plan_read(addr: int, nbytes: int, build: MoverBuild, overfetch: bool = False) -> list[Xfer]:
    dw, end = build.dw_bytes, addr + nbytes
    if overfetch:
        return _full_bursts(_down(addr, dw), _up(end, dw), build)
    mid_a, mid_b = _up(addr, dw), _down(end, dw)
    if mid_a >= mid_b:
        return _narrow(addr, end, dw)
    return _narrow(addr, mid_a, dw) + _full_bursts(mid_a, mid_b, build) + _narrow(mid_b, end, dw)


def write_strobes(x: Xfer, addr: int, nbytes: int) -> list[int]:
    """WSTRB per beat of a write burst for the byte range [addr, addr + nbytes)."""
    out = []
    for i in range(x.beats):
        base, s = x.addr + i * x.size, 0
        for lane in range(x.size):
            if addr <= base + lane < addr + nbytes:
                s |= 1 << lane
        out.append(s)
    return out


def check_plan(plan: list[Xfer], addr: int, nbytes: int, build: MoverBuild, write: bool,
               overfetch: bool = False) -> list[str]:
    """Invariants of section 6 (independent of the greedy construction)."""
    errs, dw = [], build.dw_bytes
    pos = plan[0].addr if plan else addr
    for x in plan:
        if x.addr != pos:
            errs.append(f"gap or overlap at {x.addr:#x}")
        if x.size not in (1, 2, 4, 8, 16, 32, 64) or x.size > dw or x.addr % x.size:
            errs.append(f"bad size/alignment {x}")
        if x.size < dw and (write or overfetch or x.beats != 1):
            errs.append(f"narrow transfer not allowed {x}")
        if x.beats > build.max_burst:
            errs.append(f"burst too long {x}")
        if x.addr // PAGE != (x.end - 1) // PAGE:
            errs.append(f"4 KiB crossing {x}")
        pos = x.end
    if plan:
        lo, hi = plan[0].addr, plan[-1].end
        if write or overfetch:
            want = (_down(addr, dw), _up(addr + nbytes, dw))
        else:
            want = (addr, addr + nbytes)
        if (lo, hi) != want:
            errs.append(f"covers [{lo:#x}, {hi:#x}) instead of [{want[0]:#x}, {want[1]:#x})")
    elif nbytes:
        errs.append("empty plan")
    return errs


# ---------------------------------------------------------------------------
# Address windows
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Window:
    base: int
    limit: int                 # inclusive
    read: bool = True
    write: bool = True
    queue: bool = True
    payload: bool = True


def window_ok(windows: list[Window], addr: int, nbytes: int, write: bool, queue_class: bool) -> bool:
    """abi.md section 6: no enabled window means checking is off."""
    if not windows:
        return True
    for w in windows:
        if not (w.write if write else w.read):
            continue
        if not (w.queue if queue_class else w.payload):
            continue
        if w.base <= addr and addr + nbytes - 1 <= w.limit:
            return True
    return False


# ---------------------------------------------------------------------------
# Executors
# ---------------------------------------------------------------------------

@dataclass
class Beat:
    data: bytes
    end: bool = False
    err: bool = False
    tag: int = 0


def _resp_of(x: Xfer, errors: dict[int, str]) -> str:
    for a in range(x.addr, x.end):
        if a in errors:
            return errors[a]
    return "OKAY"


class _Mover:
    """Common executor state.

    With ``auto_accept`` (the default) the frontend accepts every result as
    soon as it is valid. Without it, results returned by ``run`` stay
    outstanding (section 7) until ``accept`` is called, so credit limits and
    memory quiescence can be checked against a slow frontend.
    """

    def __init__(self, build: MoverBuild, windows: list[Window] | None = None,
                 errors: dict[int, str] | None = None, spec: MoverSpec | None = None,
                 auto_accept: bool = True):
        self.spec = spec or load_mover()
        self.build = build
        self.windows = windows or []
        self.errors = errors or {}         # byte address -> "SLVERR" / "DECERR"
        self.tid = 0
        self.xfers: list[Xfer] = []
        self.auto_accept = auto_accept
        self.unaccepted: list[dict[str, int]] = []      # valid results, handshake pending

    def accept(self) -> list[dict[str, int]]:
        """Result handshake for every valid result (and, on a write mover,
        every sent drop report)."""
        out, self.unaccepted = self.unaccepted, []
        return out

    def _in_flight(self) -> list[int]:
        """Queues of accepted commands whose result is not valid yet."""
        return []

    @property
    def outstanding(self) -> int:
        return len(self._in_flight()) + len(self.unaccepted)

    def _admit(self) -> None:
        if self.outstanding >= self.spec.max_cmds:
            raise RuntimeError("max_cmds commands outstanding: the mover does not accept another")

    def _issue(self, results: list[dict[str, int]]) -> list[dict[str, int]]:
        if not self.auto_accept:
            self.unaccepted += results
        return results

    def quiescent(self, queue: int) -> bool:
        """Section 9: this mover's part of the queue's memory quiescence
        (see ``queue_mem_quiescent`` for the whole condition)."""
        return queue not in self._in_flight() and all(r["QUEUE"] != queue for r in self.unaccepted)

    def reset_complete(self) -> None:
        """Global reset step 3: reset the mover once every obligation has
        retired. TID restarts at 0 and the ports' state is cleared."""
        if not global_reset_ready([self]):
            raise RuntimeError("movers reset before every obligation retired")
        self.tid = 0
        self._reset_ports()

    def _reset_ports(self) -> None:
        pass

    def _next_tid(self) -> int:
        tid = self.tid
        self.tid = (tid + 1) % (1 << self.spec.result.field("TID").width)
        return tid

    def _result(self, cmd: dict[str, int], tid: int | None = None, **kw) -> dict[str, int]:
        r = {f.name: 0 for f in self.spec.result.fields}
        r.update(QUEUE=cmd.get("QUEUE", 0), GEN=cmd.get("GEN", 0), TAG=cmd.get("TAG", 0),
                 TID=self._next_tid() if tid is None else tid)
        resp = kw.pop("resp", "OKAY")
        r["RESP"] = self.spec.enums["resp"][resp]
        r.update(kw)
        return r

    def _run_xfers(self, plan: list[Xfer], addr: int) -> tuple[str, int, list[tuple[int, int]]]:
        """Issue a plan; return first error, its offset and the failed byte spans."""
        resp, off, failed = "OKAY", 0, []
        for x in plan:
            self.xfers.append(x)
            r = _resp_of(x, self.errors)
            if r != "OKAY":
                failed.append((x.addr, x.end))
                if resp == "OKAY":
                    resp, off = r, max(x.addr, addr) - addr
        return resp, off, failed


class ReadMover(_Mover):
    """Reads ``memory`` (bytes-like indexed by address) into per-port beats.

    ``run`` returns the results that became ready, in command order. A
    ``JOIN`` command whose last byte waits in a partial beat for the next
    command of its chain is held until that beat is emitted (section 7).

    A port in ``stalled`` accepts no beat (a sink applying backpressure):
    its beats wait in a backlog, and a command whose last byte is there is
    not AXI-complete. ``drain`` releases the port and delivers the backlog.
    During a global reset, ``drain(key, discard=True)`` latches the port in
    discard mode: the backlog and every later beat (chain tails included)
    go to ``discarded``, whatever the sink does, until ``reset_complete``
    (section 9).
    """

    def __init__(self, memory, build: MoverBuild, **kw):
        super().__init__(build, **kw)
        self.memory = memory
        self.ports: dict[tuple[int, int], list[Beat]] = {}
        self.stalled: set[tuple[int, int]] = set()
        self.discarding: set[tuple[int, int]] = set()
        self.discarded: dict[tuple[int, int], list[Beat]] = {}
        self._backlog: dict[tuple[int, int], list[tuple[Beat, list[list]]]] = {}
        self._last: dict[tuple[int, int], Beat] = {}          # last beat put on each port
        self._pending: dict[tuple[int, int], tuple[bytearray, bool, int]] = {}
        self._order: list[list] = []                          # [result, ready], command order
        self._held: dict[tuple[int, int], list[list]] = {}    # chain results waiting for a beat

    @property
    def open_chains(self) -> list[tuple[int, int]]:
        """Ports with an unfinished JOIN chain (must be empty when idle)."""
        return list(self._pending)

    def _in_flight(self) -> list[int]:
        return [e[0]["QUEUE"] for e in self._order]

    def quiescent(self, queue: int) -> bool:
        return super().quiescent(queue) and all(k[1] != queue for k in self._pending)

    def run(self, cmd: dict[str, int]) -> list[dict[str, int]]:
        bad = check_cmd(cmd, "read", self.build, self.spec)
        if bad:
            raise ValueError(f"illegal read command: {bad}")
        self._admit()
        addr, n = cmd["ADDR"], cmd["LEN"]
        queue_class = cmd.get("CLASS", 0) == self.spec.enums["class"]["QUEUE"]
        dw = self.build.dw_bytes
        overfetch = bool(cmd.get("OVERFETCH"))
        if overfetch and not window_ok(self.windows, _down(addr, dw), _up(addr + n, dw) - _down(addr, dw),
                                       False, queue_class):
            overfetch = False                       # section 8: fall back to exact reads
        window = window_ok(self.windows, addr, n, False, queue_class)
        if window:
            plan = plan_read(addr, n, self.build, overfetch)
            resp, off, failed = self._run_xfers(plan, addr)
            data = bytes(self.memory[addr:addr + n])
            errs = [any(a <= addr + i < b for a, b in failed) for i in range(n)]
        else:
            resp, off, data, errs = "OKAY", 0, bytes(n), [True] * n
        entry = [self._result(cmd, resp=resp, ERR_OFFSET=off, BYTES=n, WINDOW=0 if window else 1), False]
        self._order.append(entry)
        self._emit(cmd, data, errs, entry)
        return self._retire()

    def _retire(self) -> list[dict[str, int]]:
        out = []
        while self._order and self._order[0][1]:
            out.append(self._order.pop(0)[0])
        return self._issue(out)

    def drain(self, key: tuple[int, int], discard: bool = False) -> list[dict[str, int]]:
        """The port accepts again: deliver its backlog, or, when a global
        reset has reset the stream interface, latch discard mode and discard
        it. Returns the results that became ready."""
        self.stalled.discard(key)
        if discard:
            self.discarding.add(key)
        for beat, entries in self._backlog.pop(key, []):
            self._sink(key).append(beat)
            for e in entries:
                e[1] = True
        return self._retire()

    def _reset_ports(self) -> None:
        """The ports leave discard mode (``stalled`` is the sink's, not ours)."""
        self.discarding.clear()
        self._backlog.clear()
        self._last.clear()

    def _sink(self, key: tuple[int, int]) -> list[Beat]:
        if key in self.discarding:
            return self.discarded.setdefault(key, [])
        return self.ports.setdefault(key, [])

    def _emit(self, cmd: dict[str, int], data: bytes, errs: list[bool], entry: list) -> None:
        key = (cmd.get("PORT", 0), cmd.get("QUEUE", 0))
        self.ports.setdefault(key, [])
        held = self._held.setdefault(key, [])
        backlog = self._backlog.setdefault(key, [])
        buf, err, tag = self._pending.get(key, (bytearray(), False, cmd.get("TAG", 0)))
        dw = self.build.dw_bytes

        def put(beat: Beat, done: list[list] | None = None) -> None:
            entries = held + (done or [])           # their last bytes are in this beat
            held.clear()
            self._last[key] = beat
            if key not in self.discarding and (key in self.stalled or backlog):
                backlog.append((beat, entries))     # AXI-complete once the port takes it
                return
            self._sink(key).append(beat)
            for e in entries:
                e[1] = True

        def last_beat_done(end: bool) -> None:
            """The command's last byte is in the beat already put."""
            if end:
                self._last[key].end = True
            if backlog:
                backlog[-1][1].append(entry)
            else:
                entry[1] = True

        for b, e in zip(data, errs):
            if not buf:
                tag, err = cmd.get("TAG", 0), False
            buf.append(b)
            err = err or e
            if len(buf) == dw:
                put(Beat(bytes(buf), False, err, tag))
                buf = bytearray()
        if cmd.get("JOIN"):
            self._pending[key] = (buf, err, tag)
            if buf:
                held.append(entry)
            else:
                last_beat_done(False)
            return
        self._pending.pop(key, None)
        if buf:
            put(Beat(bytes(buf), True, err, tag), [entry])
        else:
            last_beat_done(True)


class WriteMover(_Mover):
    """Consumes per-port source beats and writes ``memory`` (a bytearray).

    The source list of a port stands for the stream adapter's beats, so the
    port's drops (``TRUNC`` tails, resynchronisation after a flush) are
    modelled here too. ``drops`` holds the drop reports per port. Commands of
    different ports may finish in any order, but their results retire in
    acceptance order (section 7), and the TID is assigned at acceptance.
    """

    def __init__(self, memory: bytearray, build: MoverBuild, **kw):
        super().__init__(build, **kw)
        self.memory = memory
        self.sources: dict[tuple[int, int], list[Beat]] = {}
        self._pos: dict[tuple[int, int], tuple[int, int]] = {}    # (beat index, byte offset)
        self._active: dict[tuple[int, int], tuple[dict, bytearray, bool]] = {}
        self._order: list[list] = []                                # [cmd, TID, result or None]
        self._dropping: dict[tuple[int, int], bool] = {}           # port -> drop report still owed
        self.drops: dict[tuple[int, int], list[dict[str, int]]] = {}
        self._drops_unaccepted: dict[tuple[int, int], int] = {}
        self.flush: set[int] = set()

    def _in_flight(self) -> list[int]:
        return [e[0].get("QUEUE", 0) for e in self._order]

    def accept(self) -> list[dict[str, int]]:
        self._drops_unaccepted.clear()
        return super().accept()

    def quiescent(self, queue: int) -> bool:
        owed = any(k[1] == queue and v for k, v in self._dropping.items())
        unsent = any(k[1] == queue and n for k, n in self._drops_unaccepted.items())
        return super().quiescent(queue) and not owed and not unsent

    def _reset_ports(self) -> None:
        """Resynchronisation and buffered input are cleared; sent drop
        reports stay in ``drops`` as a log."""
        self.sources.clear()
        self._pos.clear()
        self._active.clear()
        self._dropping.clear()
        self.flush.clear()

    def feed(self, port: int, queue: int, beats: list[Beat]) -> None:
        self.sources.setdefault((port, queue), []).extend(beats)
        self.service()

    def service(self) -> None:
        """Run the ports, which work independently of commands: start
        resynchronisation on every flushed STREAM port that stopped inside a
        segment (section 9), and advance every drop."""
        stream = self.spec.enums["port"]["STREAM"]
        for key in list(self.sources):
            if key[0] == stream and key[1] in self.flush and key not in self._dropping \
                    and self._mid_segment(key):
                self._dropping[key] = False
        for key in list(self._dropping):
            self._advance_drop(key)

    def _mid_segment(self, key: tuple[int, int]) -> bool:
        src, (bi, off) = self.sources.get(key, []), self._pos.get(key, (0, 0))
        return off != 0 or (bi > 0 and not src[bi - 1].end)

    def _segment(self, key: tuple[int, int], last: int) -> tuple[int, bool]:
        """Bytes and ERR of the segment holding source beat ``last``, up to it."""
        src, first = self.sources[key], last
        while first > 0 and not src[first - 1].end:
            first -= 1
        seg = src[first:last + 1]
        cap = (1 << self.spec.drop.field("SEG_BYTES").width) - 1
        return min(sum(len(b.data) for b in seg), cap), any(b.err for b in seg)

    def _report(self, key: tuple[int, int], last: int, flushed: bool) -> None:
        nbytes, err = self._segment(key, last)
        self.drops.setdefault(key, []).append({"SEG_BYTES": nbytes, "ERR": int(err), "FLUSHED": int(flushed)})
        if not self.auto_accept:
            self._drops_unaccepted[key] = self._drops_unaccepted.get(key, 0) + 1

    def _advance_drop(self, key: tuple[int, int]) -> None:
        src = self.sources.setdefault(key, [])
        bi, owed = self._pos.get(key, (0, 0))[0], self._dropping[key]
        while bi < len(src):
            if src[bi].end:
                if owed:
                    self._report(key, bi, False)
                self._pos[key] = (bi + 1, 0)
                del self._dropping[key]
                return
            bi += 1
        self._pos[key] = (bi, 0)                    # every beat before bi is dropped
        if owed and key[1] in self.flush:
            self._report(key, bi - 1, True)         # early report; the port keeps dropping
            self._dropping[key] = False

    def _start_drop(self, key: tuple[int, int], owed: bool) -> None:
        self._dropping[key] = owed
        self._advance_drop(key)

    def run(self, cmd: dict[str, int]) -> list[dict[str, int]]:
        """Execute one command; return the results that became valid, in
        acceptance order. A finished command's result waits behind every
        older outstanding one. A command that waits for source data (or for
        its port to finish a drop) stays in ``_active``; call ``run`` again
        with the same command to resume it."""
        bad = check_cmd(cmd, "write", self.build, self.spec)
        if bad:
            raise ValueError(f"illegal write command: {bad}")
        key = (cmd.get("PORT", 0), cmd.get("QUEUE", 0))
        src = self.sources.setdefault(key, [])
        if key in self._active and self._active[key][0] is not cmd:
            raise ValueError("a different command is waiting on this port")
        if key not in self._active:
            self._admit()
            self._order.append([cmd, self._next_tid(), None])
        _, got, in_err = self._active.pop(key, (cmd, bytearray(), False))
        if key in self._dropping:
            self._advance_drop(key)
        stream = cmd.get("PORT", 0) == self.spec.enums["port"]["STREAM"]
        if stream and cmd.get("QUEUE", 0) in self.flush:
            # section 9: stop at the beat boundary (a waiting command is at one);
            # a command that has not started consumes nothing
            if key not in self._dropping and self._mid_segment(key):
                self._start_drop(key, False)
            return self._finish(cmd, got, end=False, in_err=in_err, flushed=True, drop=False)
        if key in self._dropping:
            self._active[key] = (cmd, got, in_err)
            return []                               # the port is still dropping
        bi, off = self._pos.get(key, (0, 0))
        if off and not got and not self.build.dre:
            raise ValueError("write MOVE would start mid-beat: needs DRE (section 10)")
        limit, end = cmd["LEN"], False
        while len(got) < limit:
            if bi == len(src):
                self._pos[key] = (bi, off)
                self._active[key] = (cmd, got, in_err)
                return []                           # waiting for the source
            beat = src[bi]
            take = min(len(beat.data) - off, limit - len(got))
            got += beat.data[off:off + take]
            in_err = in_err or beat.err
            off += take
            if off == len(beat.data):
                bi, off = bi + 1, 0
                if beat.end:
                    end = True
                    break
        self._pos[key] = (bi, off)
        drop = bool(cmd.get("TRUNC")) and not end
        if drop:
            self._start_drop(key, True)
        return self._finish(cmd, got, end=end, in_err=in_err, flushed=False, drop=drop)

    def _finish(self, cmd: dict[str, int], got: bytearray, end: bool, in_err: bool, flushed: bool,
                drop: bool) -> list[dict[str, int]]:
        entry = next(e for e in self._order if e[0] is cmd and e[2] is None)
        flags = dict(BYTES=len(got), END=int(end), IN_ERR=int(in_err), FLUSHED=int(flushed), DROP=int(drop))
        addr = cmd["ADDR"]
        queue_class = cmd.get("CLASS", 0) == self.spec.enums["class"]["QUEUE"]
        if not window_ok(self.windows, addr, cmd["LEN"], True, queue_class):
            entry[2] = self._result(cmd, tid=entry[1], WINDOW=1, **flags)
        else:
            resp, eoff, _ = self._run_xfers(plan_write(addr, len(got), self.build), addr)
            self.memory[addr:addr + len(got)] = got
            entry[2] = self._result(cmd, tid=entry[1], resp=resp, ERR_OFFSET=eoff, **flags)
        out = []
        while self._order and self._order[0][2] is not None:
            out.append(self._order.pop(0)[2])
        return self._issue(out)


# ---------------------------------------------------------------------------
# Scoreboard checks
# ---------------------------------------------------------------------------

def check_results(cmds: list[dict[str, int]], results: list[dict[str, int]], mover: str,
                  first_tid: int = 0, gens: dict[int, int] | None = None,
                  spec: MoverSpec | None = None) -> list[str]:
    """Section 7: one result per command, in order, echoes, TID sequence, GEN."""
    spec = spec or load_mover()
    errs = []
    if len(results) != len(cmds):
        errs.append(f"{len(results)} results for {len(cmds)} commands")
    tid_mod = 1 << spec.result.field("TID").width
    okay = spec.enums["resp"]["OKAY"]
    for i, (c, r) in enumerate(zip(cmds, results)):
        for f in ("QUEUE", "GEN", "TAG"):
            if r[f] != c.get(f, 0):
                errs.append(f"result {i}: {f} {r[f]} != command {c.get(f, 0)}")
        if r["TID"] != (first_tid + i) % tid_mod:
            errs.append(f"result {i}: TID {r['TID']} out of sequence")
        if gens is not None and r["GEN"] != gens.get(r["QUEUE"], 0):
            errs.append(f"result {i}: stale GEN {r['GEN']} for queue {r['QUEUE']}")
        if r["WINDOW"] and (r["RESP"] != okay):
            errs.append(f"result {i}: WINDOW with an AXI response")
        if r["RESP"] == okay and r["ERR_OFFSET"]:
            errs.append(f"result {i}: ERR_OFFSET without an error")
        if mover == "read":
            if r["BYTES"] != c["LEN"]:
                errs.append(f"result {i}: read BYTES {r['BYTES']} != LEN {c['LEN']}")
            if r["END"] or r["IN_ERR"] or r["FLUSHED"] or r["DROP"]:
                errs.append(f"result {i}: write-only flag on a read result")
        else:
            if r["BYTES"] > c["LEN"]:
                errs.append(f"result {i}: wrote {r['BYTES']} > LEN {c['LEN']}")
            if r["BYTES"] < c["LEN"] and not (r["END"] or r["FLUSHED"]):
                errs.append(f"result {i}: short write without END or FLUSHED")
            if r["END"] and r["FLUSHED"]:
                errs.append(f"result {i}: END and FLUSHED together")
            if r["FLUSHED"] and c.get("PORT", 0) != spec.enums["port"]["STREAM"]:
                errs.append(f"result {i}: FLUSHED on a CONTROL command")
            if r["DROP"] and (not c.get("TRUNC") or r["END"] or r["FLUSHED"] or r["BYTES"] != c["LEN"]):
                errs.append(f"result {i}: DROP without a TRUNC command ending at LEN inside a segment")
            if c.get("TRUNC") and not (r["DROP"] or r["END"] or r["FLUSHED"]):
                errs.append(f"result {i}: TRUNC command ended without END, FLUSHED or DROP")
        if r["RESP"] != okay and r["ERR_OFFSET"] >= max(r["BYTES"], 1):
            errs.append(f"result {i}: ERR_OFFSET beyond the transfer")
    return errs


def check_beats(beats: list[Beat], dw_bytes: int, source: bool = False) -> list[str]:
    """Section 3: dense beats; only END beats partial; empty beat only alone."""
    errs, seg_open = [], False
    for i, b in enumerate(beats):
        n = len(b.data)
        if n > dw_bytes:
            errs.append(f"beat {i}: {n} bytes > DW/8")
        if not b.end and n != dw_bytes:
            errs.append(f"beat {i}: partial beat without END")
        if n == 0 and (not b.end or seg_open):
            errs.append(f"beat {i}: empty beat {'after data' if seg_open else 'without END'}")
        if source and b.tag:
            errs.append(f"beat {i}: source beat with a TAG")
        seg_open = not b.end
    return errs


def queue_mem_quiescent(queue: int, movers: list[_Mover], frontend_owed: int) -> bool:
    """Section 9: the frontends owe no command for the queue (``frontend_owed``
    counts payload, SQ, CQ and status commands still to issue) and every
    mover is quiescent for it."""
    return frontend_owed == 0 and all(m.quiescent(queue) for m in movers)


def global_reset_ready(movers: list[_Mover]) -> bool:
    """Section 9, global reset: the movers may be reset only when every
    accepted command has retired, every JOIN chain is closed and every owed
    drop report has been sent and accepted. A stalled read port blocks it
    until ``ReadMover.drain(key, discard=True)``."""
    def idle(m: _Mover) -> bool:
        queues = {q for q in m._in_flight()} | {r["QUEUE"] for r in m.unaccepted}
        queues |= {k[1] for k in getattr(m, "_pending", ())} | {k[1] for k in getattr(m, "_dropping", ())}
        queues |= {k[1] for k in getattr(m, "_drops_unaccepted", ())}
        return all(m.quiescent(q) for q in queues)
    return all(idle(m) for m in movers)


def tid_ok(outstanding: int, spec: MoverSpec | None = None) -> bool:
    """A mover may accept a command only while fewer than max_cmds are outstanding
    (accepted, result not yet accepted by the frontend)."""
    spec = spec or load_mover()
    return outstanding < spec.max_cmds


__all__ = ["Beat", "MoverBuild", "MoverSpec", "Packed", "ReadMover", "Window", "WriteMover", "Xfer",
           "check_beats", "check_cmd", "check_plan", "check_results", "load_mover", "plan_read",
           "plan_write", "global_reset_ready", "queue_mem_quiescent", "tid_ok", "window_ok", "write_strobes"]
