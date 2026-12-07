# axidmaZero - cocotb tests for rtl/axidmaz_queue_csr.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Queue register block and state machine (docs/abi.md sections 5, 7, 11
and 12) against a reference built on the model: queue.QueueFsm for the
states, queue.config_valid for CONFIGURE and the seq doorbell rules. The
reference adds what the model leaves to the registers: byte strobes,
shadow writes only in DISABLED, the interrupt causes and arming, and the
sequences restarting at 0 in DISABLED. Every clock the bench compares
every output and the register read back at a random offset."""

import copy
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.queue import QueueConfig, QueueFsm, config_valid  # noqa: E402
from axidmazero_model.seq import MASK32, cq_arm_fires, cq_consumer_legal, diff, sq_producer_legal  # noqa: E402

ABI = load_abi()
QREGS = {r.name: r for r in ABI.queue_regs}
OFF = {r.name: r.offset for r in ABI.queue_regs}
STATE = ABI.enums["qstate"]
QCMD = ABI.enums["qcmd"]
QTYPE = ABI.enums["qtype"]
ERRC = ABI.enums["errclass"]
FAULT_CLASSES = [n for n in ERRC.values if ERRC.extra.get(n, {}).get("fault")]
CAPS = ABI.caps
HEARTBEAT_NS = 10_000
SHADOWS = ("Q_CFG", "SQ_BASE_LO", "SQ_BASE_HI", "CQ_BASE_LO", "CQ_BASE_HI", "STATUS_ADDR_LO",
           "STATUS_ADDR_HI", "RING_SIZE", "EPOCH", "MAX_PACKET", "Q_ATTR")
STORAGE = ("IRQ_MASK", "MOD_COUNT", "MOD_IDLE_US", "MOD_AGE_US")
IRQ_BITS = ("CQ", "FAULT", "CMD_ERR", "STOPPED", "EVENT")


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


def implemented(name):
    """Bits a register stores (fields, or all 32 bits without fields)."""
    r = QREGS["IRQ_STATUS" if name == "IRQ_MASK" else name]     # IRQ_MASK has IRQ_STATUS's layout
    return sum(f.mask for f in r.fields) if r.fields else MASK32


def strobe_merge(old, data, strb):
    m = sum(0xFF << 8 * i for i in range(4) if strb >> i & 1)
    return (old & ~m) | (data & m)


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.qtype = QTYPE.name_of(g("QTYPE"))
        self.log2_max, self.qab = g("RING_LOG2_MAX"), g("Q_ADDR_BITS")
        self.compact_addr = bool(g("COMPACT_ADDR"))
        self.st_bytes, self.mm_bytes = 1 << g("ST_BYTES_LOG2"), 1 << g("MM_BYTES_LOG2")
        caps0 = g("CAPS0")
        self.caps = frozenset(n for n, b in CAPS.items() if caps0 >> b & 1)
        self.out = self.qtype in QueueFsm.STREAM_OUT
        self.pkt = self.qtype.startswith("PKT")


class Ref:
    """What the registers must hold after each clock."""

    def __init__(self, p):
        self.p = p
        self.fsm = QueueFsm(p.qtype, ABI)
        self.regs = {n: QREGS[n].reset if self.present(n) else 0 for n in SHADOWS + STORAGE}
        self.sq_prod = self.cq_cons = 0
        self.armed, self.arm_val = False, 0
        self.irq = dict.fromkeys(IRQ_BITS, False)
        self.seq_fault = self.q_reset = False
        self.bell = None                    # doorbell write of the last clock: (register, value, legal)

    def present(self, name):
        """Without its capability a register reads 0 and ignores writes (abi.md section 4)."""
        return QREGS[name].cap is None or QREGS[name].cap in self.p.caps

    def attr(self):
        """Q_ATTR in effect: fixed at its reset value without AXI_ATTR_RW."""
        return self.regs["Q_ATTR"] if self.present("Q_ATTR") else QREGS["Q_ATTR"].reset

    def field(self, reg, name):
        return QREGS[reg].field(name).get(self.regs[reg])

    def addr(self, lo):
        return self.regs[lo] | self.regs[lo.replace("_LO", "_HI")] << 32

    def config(self):
        return QueueConfig(
            sq_base=self.addr("SQ_BASE_LO"), cq_base=self.addr("CQ_BASE_LO"),
            status_addr=self.addr("STATUS_ADDR_LO"), sq_log2=self.field("RING_SIZE", "SQ_LOG2"),
            cq_log2=self.field("RING_SIZE", "CQ_LOG2"), qtype=self.p.qtype,
            nonhalt=bool(self.field("Q_CFG", "NONHALT")), rx_policy=self.field("Q_CFG", "RX_POLICY"),
            drain=bool(self.field("Q_CFG", "DRAIN")), rx_offset=self.field("Q_CFG", "RX_OFFSET"))

    def cfg_ok(self):
        return config_valid(self.config(), self.p.qab, self.p.log2_max, ABI, self.p.caps,
                            self.p.st_bytes, self.p.mm_bytes)

    def edge(self, w, i):
        """One clock: w = register write (addr, data, strb) or None, i = inputs."""
        fsm, st = self.fsm, self.fsm.state
        live = st != "DISABLED"
        full = w is not None and w[2] == 0xF
        name = next((n for n, o in OFF.items() if w is not None and o == w[0] & 0x3FC), None)
        data = w[1] if w is not None else 0
        bad_bell = False
        cmd = None
        if full and name == "Q_CMD":
            cmd = QCMD.name_of(data) if data in QCMD.values.values() else "ILLEGAL"
        # a doorbell is judged with the counters of its write and acts one clock later
        if self.bell is not None and live:
            reg, value, legal = self.bell
            if not legal:
                bad_bell = True
            elif reg == "SQ_PRODUCER":
                self.sq_prod = value
            else:
                self.cq_cons = value
        self.bell = None
        if full and name == "SQ_PRODUCER":
            self.bell = (name, data, sq_producer_legal(data, self.sq_prod, i["sq_consumer"],
                                                       1 << self.field("RING_SIZE", "SQ_LOG2")))
        if full and name == "CQ_CONSUMER":
            self.bell = (name, data, cq_consumer_legal(data, self.cq_cons, i["cq_issued"]))
        if w is not None and name in SHADOWS and st == "DISABLED" and self.present(name):
            self.regs[name] = strobe_merge(self.regs[name], data, w[2]) & implemented(name)
        if w is not None and name in STORAGE and self.present(name):
            self.regs[name] = strobe_merge(self.regs[name], data, w[2]) & implemented(name)

        # a legal command, judged on the state before this clock
        cmd_ok = None
        if cmd is not None:
            probe = copy.deepcopy(fsm)
            cmd_ok = probe.command(cmd, mem_quiescent=i["mem_quiescent"], config_ok=self.cfg_ok())
        f_front = i["fault"] is not None and st in ("RUNNING", "STOPPING")
        f_bell = bad_bell and st != "FAULT"
        stopped = False
        to_dis = False
        if i["force_disable"]:
            fsm.state = "DISABLED"
            to_dis = True
        elif f_front or f_bell:
            fsm.fault(i["fault"] if f_front else "SEQ_ILLEGAL")
        elif cmd is not None and cmd_ok and cmd != "NOP":
            fsm.command(cmd, mem_quiescent=i["mem_quiescent"], config_ok=self.cfg_ok())
            to_dis = cmd == "RESET"
        elif st == "STOPPING":
            fsm.step(mem_quiescent=i["mem_quiescent"], stream_boundary=i["stream_quiescent"])
            stopped = fsm.state == "QUIESCENT"
        if cmd is not None and not cmd_ok:
            fsm.cmd_err = True
        if to_dis:
            self.sq_prod = self.cq_cons = 0

        # interrupt causes: W1C first, then this clock's events
        if w is not None and name == "IRQ_STATUS" and w[2] & 1:
            for b in IRQ_BITS:
                if data >> QREGS["IRQ_STATUS"].field(b).lsb & 1:
                    self.irq[b] = False
                    if b == "CMD_ERR":
                        fsm.cmd_err = False
        if f_front or f_bell:
            self.irq["FAULT"] = True
        if stopped:
            self.irq["STOPPED"] = True
        if i["event"]:
            self.irq["EVENT"] = True
        if self.armed and cq_arm_fires(self.arm_val, i["cq_producer"], i["cq_issued"]):
            self.irq["CQ"] = True
            self.armed = False
        if full and name == "IRQ_ARM":
            self.armed, self.arm_val = True, data
        if to_dis:
            self.armed = False
        self.irq["CMD_ERR"] = fsm.cmd_err
        self.seq_fault, self.q_reset = bad_bell, to_dis

    def irq_word(self):
        return sum(QREGS["IRQ_STATUS"].field(b).put(int(v)) for b, v in self.irq.items())

    def read(self, offset, i):
        name = next((n for n, o in OFF.items() if o == offset & 0x3FC), None)
        f = self.fsm
        if name == "Q_INFO":
            return QREGS[name].field("TYPE").put(QTYPE[self.p.qtype]) | QREGS[name].field("LOG2_MAX").put(self.p.log2_max)
        if name == "Q_STATUS":
            r = QREGS[name]
            return (r.field("STATE").put(STATE[f.state]) | r.field("MEM_QUIESCENT").put(int(f.mem_quiescent(bool(i["mem_quiescent"]))))
                    | r.field("STREAM_QUIESCENT").put(i["stream_quiescent"]) | r.field("BUF_EMPTY").put(i["buf_empty"])
                    | r.field("ARMED").put(int(self.armed)) | r.field("CMD_ERR").put(int(f.cmd_err))
                    | r.field("RESYNC").put(i["resync"])
                    | r.field("FAULT_CLASS").put(ERRC[f.fault_class] if f.fault_class else 0))
        if name in SHADOWS or name in STORAGE:
            return self.regs[name]
        return {"SQ_PRODUCER": self.sq_prod, "SQ_CONSUMER": i["sq_consumer"], "CQ_PRODUCER": i["cq_producer"],
                "CQ_CONSUMER": self.cq_cons, "IRQ_STATUS": self.irq_word()}.get(name, 0)

    def irq_out(self):
        return bool(self.irq_word() & self.regs["IRQ_MASK"])


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


INPUTS = ("wr_en", "wr_addr", "wr_data", "wr_strb", "rd_addr", "sq_consumer", "cq_producer", "cq_issued",
          "mem_quiescent", "stream_quiescent", "buf_empty", "resync", "fault", "fault_class",
          "event_in", "force_disable")


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for n in INPUTS:
        getattr(dut, n).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    p = Params(dut)
    return p, Ref(p)


class Bench:
    """Drives one clock at a time and checks the result against the reference."""

    def __init__(self, dut, p, ref, rng):
        self.dut, self.p, self.ref, self.rng = dut, p, ref, rng
        self.i = {"sq_consumer": 0, "cq_producer": 0, "cq_issued": 0, "mem_quiescent": 1, "stream_quiescent": 1,
                  "buf_empty": 1, "resync": 0, "fault": None, "event": 0, "force_disable": 0}
        self.seen = {}
        self.wrote = False                  # a write on the last clock (writes come every other clock)

    def count(self, what):
        self.seen[what] = self.seen.get(what, 0) + 1

    async def clock(self, w=None, rd=None, **inputs):
        if w is not None and self.wrote:
            await self.clock()
            if self.ref.fsm.state not in ("RUNNING", "STOPPING", "FAULT"):
                inputs["fault"] = None          # the frontend faults only a working queue
        self.wrote = w is not None
        d, i = self.dut, dict(self.i, fault=None, event=0, force_disable=0)
        i.update(inputs)
        rd = self.rng.choice(list(OFF.values()) + [0x3FC, 0x070]) if rd is None else rd
        d.wr_en.value = int(w is not None)
        if w is not None:
            d.wr_addr.value, d.wr_data.value, d.wr_strb.value = w
        d.rd_addr.value = rd
        d.sq_consumer.value, d.cq_producer.value = i["sq_consumer"], i["cq_producer"]
        d.cq_issued.value = i["cq_issued"]
        for n in ("mem_quiescent", "stream_quiescent", "buf_empty", "resync"):
            getattr(d, n).value = i[n]
        d.fault.value = int(i["fault"] is not None)
        d.fault_class.value = ERRC[i["fault"]] if i["fault"] else 0
        d.event_in.value, d.force_disable.value = i["event"], i["force_disable"]
        before = self.ref.fsm.state
        await RisingEdge(d.clk)
        self.ref.edge(w, i)
        await ReadOnly()
        r = self.ref
        self.count(f"{before}->{r.fsm.state}")
        got = {"state": int(d.state.value), "irq": int(d.irq.value), "seq_fault": int(d.seq_fault.value),
               "q_reset": int(d.q_reset.value), "sq_producer": int(d.sq_producer.value),
               "cq_consumer": int(d.cq_consumer.value), "rd": int(d.rd_data.value)}
        exp = {"state": STATE[r.fsm.state], "irq": int(r.irq_out()), "seq_fault": int(r.seq_fault),
               "q_reset": int(r.q_reset), "sq_producer": r.sq_prod, "cq_consumer": r.cq_cons,
               "rd": r.read(rd, i)}
        assert got == exp, f"after {w} in {before}: {got} != {exp} (read offset {rd:#x})"
        if r.fsm.state != "DISABLED":
            cfg = r.config()
            assert (int(d.cfg_sq_base.value), int(d.cfg_cq_base.value), int(d.cfg_status_addr.value),
                    int(d.cfg_sq_log2.value), int(d.cfg_cq_log2.value), int(d.cfg_epoch.value)) == \
                (cfg.sq_base, cfg.cq_base, cfg.status_addr, cfg.sq_log2, cfg.cq_log2, r.regs["EPOCH"]), \
                "configuration outputs differ from the registers"
            qa = QREGS["Q_ATTR"]
            assert (int(d.cfg_max_packet.value), int(d.cfg_q_cache.value), int(d.cfg_q_prot.value),
                    int(d.cfg_p_cache.value), int(d.cfg_p_prot.value), int(d.cfg_qos.value)) ==                 (r.regs["MAX_PACKET"], *(qa.field(f).get(r.attr()) for f in ("Q_CACHE", "Q_PROT", "P_CACHE", "P_PROT", "QOS"))),                 "packet limit or AXI attributes differ from the registers"
        await Timer(1, unit="ns")
        self.i.update({k: v for k, v in i.items() if k not in ("fault", "event", "force_disable")})
        if r.q_reset:
            self.i["sq_consumer"] = self.i["cq_producer"] = self.i["cq_issued"] = 0   # the frontend restarts
        return r.fsm.state

    def near_wrap(self):
        """Move every sequence a little below the 32-bit wrap. 4 GiB of
        doorbells cannot run in simulation, so the RTL's registers are set
        directly, between clocks with no doorbell pending."""
        assert self.ref.bell is None
        v = -self.rng.randint(1, 3 << self.ref.field("RING_SIZE", "SQ_LOG2")) & MASK32
        self.dut.sq_producer.value = v
        self.dut.cq_consumer.value = v
        self.ref.sq_prod = self.ref.cq_cons = v
        self.i["sq_consumer"] = self.i["cq_producer"] = self.i["cq_issued"] = v

    def frontend(self):
        """Advance the fetch consumer and the CQ producer as a frontend would."""
        rng, i, r = self.rng, self.i, self.ref
        st = r.fsm.state
        if st in ("RUNNING", "STOPPING") and diff(r.sq_prod, i["sq_consumer"]) and rng.random() < 0.3:
            i["sq_consumer"] = (i["sq_consumer"] + rng.randint(1, diff(r.sq_prod, i["sq_consumer"]))) & MASK32
        # a status write is issued (cq_issued moves, software may see it),
        # then its response confirms it (cq_producer catches up)
        if i["cq_producer"] != i["cq_issued"]:
            if rng.random() < 0.3:
                i["cq_producer"] = i["cq_issued"]
                self.count("confirmed")
        else:
            room = (1 << r.field("RING_SIZE", "CQ_LOG2")) - diff(i["cq_issued"], r.cq_cons)
            todo = diff(i["sq_consumer"], i["cq_issued"])
            if st in ("RUNNING", "STOPPING", "FAULT") and min(room, todo) > 0 and rng.random() < 0.3:
                i["cq_issued"] = (i["cq_issued"] + rng.randint(1, min(room, todo))) & MASK32
        i["mem_quiescent"] = int(rng.random() < 0.6)
        i["stream_quiescent"] = int(rng.random() < 0.6)
        i["buf_empty"], i["resync"] = rng.getrandbits(1), rng.getrandbits(1)


def valid_config(p, rng, ref):
    """Shadow writes for a configuration CONFIGURE accepts (mostly)."""
    lim = 1 << p.qab
    sq_log2, cq_log2 = rng.randint(4, p.log2_max), rng.randint(4, p.log2_max)
    ent = 5 if p.pkt else 7
    def base(nbytes):
        top = rng.random() < 0.2
        return (lim - nbytes) if top else rng.randrange(0, (lim - nbytes) // 64) * 64
    writes = []
    for lo, nbytes in (("SQ_BASE_LO", (1 << sq_log2) << ent), ("CQ_BASE_LO", (1 << cq_log2) << ent),
                       ("STATUS_ADDR_LO", 64)):
        a = base(nbytes)
        writes += [(OFF[lo], a & MASK32, 0xF), (OFF[lo.replace("_LO", "_HI")], a >> 32, 0xF)]
    q = QREGS["Q_CFG"]
    cfg = q.field("DRAIN").put(rng.getrandbits(1))
    if "NONHALT" in p.caps:
        cfg |= q.field("NONHALT").put(rng.getrandbits(1))
    if p.qtype == "PKT_RX":
        if "RX_SPILL" in p.caps:
            cfg |= q.field("RX_POLICY").put(rng.getrandbits(1))
        if "RX_OFFSET" in p.caps:
            cfg |= q.field("RX_OFFSET").put(rng.choice([o for o in range(0, min(8, p.mm_bytes), p.st_bytes)]))
    rs = QREGS["RING_SIZE"]
    writes += [(OFF["Q_CFG"], cfg, 0xF), (OFF["RING_SIZE"], rs.field("SQ_LOG2").put(sq_log2) | rs.field("CQ_LOG2").put(cq_log2), 0xF),
               (OFF["EPOCH"], rng.getrandbits(32), 0xF), (OFF["MAX_PACKET"], rng.getrandbits(16), 0xF),
               (OFF["Q_ATTR"], rng.getrandbits(32), 0xF)]
    return writes


def bad_configs(p, rng):
    """Shadow writes that each break a configuration (some only on builds
    without the capability)."""
    q, rs = QREGS["Q_CFG"], QREGS["RING_SIZE"]
    lim = 1 << p.qab
    choices = [
        (OFF["SQ_BASE_LO"], rng.choice([1, 32, 0x3F]), 0x1),                          # misaligned
        (OFF["CQ_BASE_LO"], rng.choice([1, 32, 0x3F]), 0x1),
        (OFF["STATUS_ADDR_LO"], 0x20, 0x1),
        (OFF["RING_SIZE"], rs.field("SQ_LOG2").put(rng.choice([0, 3, p.log2_max + 1, 31])), 0x1),
        (OFF["RING_SIZE"], rs.field("CQ_LOG2").put(rng.choice([2, p.log2_max + 1])), 0x2),
        (OFF["Q_CFG"], q.field("NONHALT").put(1), 0x1),
        (OFF["Q_CFG"], q.field("RX_POLICY").put(1), 0x1),
        (OFF["Q_CFG"], q.field("RX_POLICY").put(rng.choice([2, 3])), 0x1),
        (OFF["Q_CFG"], q.field("RX_OFFSET").put(rng.randint(1, 7)), 0x2),
        (OFF["Q_CFG"], q.field("RX_OFFSET").put(rng.randint(p.mm_bytes, 7) if p.mm_bytes < 8 else 7), 0x2),
    ]
    if p.qab < 64:
        hi = (lim - 64) >> 32 if rng.random() < 0.5 else (lim >> 32)
        choices.append((OFF["CQ_BASE_HI"], hi | (1 << (p.qab - 32)), 0xF))             # past the address width
    else:
        choices.append((OFF["CQ_BASE_HI"], 0xFFFFFFFF, 0xF))
        choices.append((OFF["CQ_BASE_LO"], 0xFFFFFFC0, 0xF))
    # a ring starting in the last 64 bytes of the address space runs past its top
    top = lim - 64
    choices.append([(OFF["SQ_BASE_LO"], top & MASK32, 0xF), (OFF["SQ_BASE_HI"], top >> 32, 0xF)])
    return choices


async def configure(b, rng, extra=()):
    for w in valid_config(b.p, rng, b.ref) + list(extra):
        await b.clock(w)
    await b.clock((OFF["Q_CMD"], QCMD["CONFIGURE"], 0xF))


@cocotb.test()
async def reset_values(dut):
    """Every register reads its reset value; Q_INFO reports the build."""
    p, ref = await setup(dut)
    b = Bench(dut, p, ref, random.Random(seed()))
    for off in sorted(set(OFF.values())) + [0x3FC, 0x070, 0x084, 0x100]:
        await b.clock(rd=off)
    if p.compact_addr:
        offsets = [OFF[name] for name in SHADOWS if name.endswith("_HI")]
        for off in offsets:
            await b.clock((off, 0xDEADBEEF, 0x5), rd=off)
            await b.clock(rd=off)
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 2)
        dut.rst_n.value = 1
        await Timer(1, unit="ns")
        b = Bench(dut, p, Ref(p), b.rng)
        for off in offsets:
            await b.clock((off, 0x12345678, 0xA), rd=off)
            await b.clock(rd=off)


@cocotb.test()
async def optional_registers(dut):
    """Each byte strobe of a write in DISABLED reaches a present optional
    register and is ignored by an absent one (abi.md section 4); the
    configuration taken then holds what the registers read."""
    p, ref = await setup(dut)
    rng = random.Random(seed() + 3)
    b = Bench(dut, p, ref, rng)
    names = [n for n in SHADOWS + STORAGE if QREGS[n].cap]
    for strb in range(1, 16):
        await configure(b, rng, [(OFF[n], rng.getrandbits(32), strb) for n in names])
        assert ref.fsm.state == "CONFIGURED"
        for n in names:
            await b.clock(rd=OFF[n])
        await b.clock((OFF["Q_CMD"], QCMD["RESET"], 0xF))


@cocotb.test()
async def configure_check(dut):
    """CONFIGURE takes exactly the configurations queue.config_valid takes:
    valid ones with rings and status record up to the top of the address
    width, then one broken field at a time; shadows ignore writes outside
    DISABLED."""
    p, ref = await setup(dut)
    rng = random.Random(seed() + 1)
    b = Bench(dut, p, ref, rng)
    ok = bad = 0
    for n in range(120):
        bad_list = bad_configs(p, rng)
        pick = bad_list[n // 2 % len(bad_list)]
        extra = (pick if isinstance(pick, list) else [pick]) if n % 2 else []
        await configure(b, rng, extra)
        if ref.fsm.state == "CONFIGURED":
            ok += 1
            for name in SHADOWS:                         # read-only now
                await b.clock((OFF[name], rng.getrandbits(32), rng.randint(1, 15)))
            await b.clock((OFF["Q_CMD"], QCMD["RESET"], 0xF))
        else:
            bad += 1
            assert ref.fsm.cmd_err
            await b.clock((OFF["IRQ_STATUS"], QREGS["IRQ_STATUS"].field("CMD_ERR").mask, 0xF))
    dut._log.info(f"{ok} configurations accepted, {bad} refused")
    assert ok >= 40 and bad >= 20
    if p.compact_addr:
        for name in ("SQ_BASE_HI", "CQ_BASE_HI", "STATUS_ADDR_HI"):
            await configure(b, rng, [(OFF[name], 0x00550000, 0x4)])
            assert ref.fsm.state == "DISABLED"
            await b.clock((OFF[name], 0, 0x4), rd=OFF[name])
            await b.clock()
            await b.clock((OFF["Q_CMD"], QCMD["CONFIGURE"], 0xF))
            assert ref.fsm.state == "CONFIGURED"
            await b.clock((OFF["Q_CMD"], QCMD["RESET"], 0xF))


def random_write(p, rng, ref, i):
    """A register write of any kind, legal or not."""
    k = rng.random()
    sq_n = 1 << ref.field("RING_SIZE", "SQ_LOG2")
    if k < 0.18:
        cmd = rng.choice(["CONFIGURE", "ENABLE", "ENABLE", "STOP", "STOP", "RESET", "NOP"])
        value = QCMD[cmd] if rng.random() < 0.92 else rng.choice([5, 15, 0x101, 0x80000002])
        return (OFF["Q_CMD"], value, 0xF if rng.random() < 0.95 else rng.randint(1, 14))
    if k < 0.40:
        space = sq_n - diff(ref.sq_prod, i["sq_consumer"])
        if rng.random() < 0.96:
            v = ref.sq_prod + rng.randint(0, max(0, space))
        else:
            v = rng.choice([ref.sq_prod - 1, ref.sq_prod + space + 1, ref.sq_prod + rng.getrandbits(31),
                            ref.sq_prod + (1 << rng.randint(17, 31))])      # low bits fit, high ones do not
        return (OFF["SQ_PRODUCER"], v & MASK32, 0xF if rng.random() < 0.95 else rng.randint(1, 14))
    if k < 0.55:
        avail = diff(i["cq_issued"], ref.cq_cons)
        if rng.random() < 0.96:
            v = ref.cq_cons + rng.randint(0, avail)
        else:
            v = rng.choice([ref.cq_cons - 1, ref.cq_cons + avail + 1, ref.cq_cons + (1 << rng.randint(17, 31))])
        return (OFF["CQ_CONSUMER"], v & MASK32, 0xF if rng.random() < 0.95 else rng.randint(1, 14))
    if k < 0.65:
        v = rng.choice([ref.cq_cons, ref.cq_cons, i["cq_producer"], i["cq_issued"]])
        return (OFF["IRQ_ARM"], v, 0xF if rng.random() < 0.95 else rng.randint(1, 14))
    if k < 0.72:
        return (OFF["IRQ_STATUS"], rng.getrandbits(5), rng.randint(0, 15))
    if k < 0.78:
        return (OFF[rng.choice(STORAGE)], rng.getrandbits(32), rng.randint(0, 15))
    if k < 0.95:
        return rng.choice(valid_config(p, rng, ref))
    return (rng.choice([0x038, 0x05C, 0x080, 0x100, 0x3FC]), rng.getrandbits(32), rng.randint(0, 15))


@cocotb.test()
async def random_walk(dut):
    """Random register writes (commands, doorbells legal and illegal,
    arming, W1C, strobes) against a random frontend (fetch and CQ progress,
    quiescence, faults, events, global resets), compared every clock. Half
    the configurations start their sequences just below the 32-bit wrap;
    faults also arrive in FAULT, where the first one must stand."""
    p, ref = await setup(dut)
    rng = random.Random(seed() + 2)
    b = Bench(dut, p, ref, rng)
    for _ in range(25_000):
        b.frontend()
        st = ref.fsm.state
        rate = {"RUNNING": 0.01, "STOPPING": 0.04, "FAULT": 0.03}.get(st, 0.0)
        fault = rng.choice(FAULT_CLASSES) if rng.random() < rate else None
        w = None
        if st == "FAULT" and rng.random() < 0.04:
            w = (OFF["Q_CMD"], QCMD["RESET"], 0xF)          # recover (once memory-quiescent)
        elif rng.random() < 0.5:
            w = random_write(p, rng, ref, b.i)
        elif st == "DISABLED" and rng.random() < 0.3:
            await configure(b, rng)
            if ref.fsm.state == "CONFIGURED" and rng.random() < 0.5:
                b.near_wrap()
            continue
        if w is not None and w[0] == OFF["IRQ_STATUS"] and w[2] & 1 and w[1] & 0x1:
            b.count("w1c_cq")
        if fault and st == "FAULT":
            b.count("fault_in_fault" if ref.irq["FAULT"] else "fault_in_fault_cleared")
        seqs = (ref.sq_prod, ref.cq_cons)
        new = await b.clock(w, fault=fault, event=int(rng.random() < 0.02),
                            force_disable=int(rng.random() < 0.001))
        if not ref.q_reset:
            if ref.sq_prod < seqs[0]:
                b.count("sq_wrap")              # a legal advance across 2^32
            if ref.cq_cons < seqs[1]:
                b.count("cq_wrap")
        if ref.seq_fault:
            b.count("seq_fault")
        if ref.irq["CQ"]:
            b.count("cq_irq")
        if fault and new == "FAULT" and st != "FAULT":
            b.count("front_fault")
    seen = b.seen
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(seen.items())))
    for t in ("DISABLED->CONFIGURED", "CONFIGURED->RUNNING", "RUNNING->STOPPING", "STOPPING->QUIESCENT",
              "QUIESCENT->RUNNING", "QUIESCENT->DISABLED", "CONFIGURED->DISABLED", "RUNNING->FAULT",
              "STOPPING->FAULT", "CONFIGURED->FAULT", "QUIESCENT->FAULT", "FAULT->DISABLED",
              "seq_fault", "cq_irq", "front_fault", "fault_in_fault", "fault_in_fault_cleared",
              "sq_wrap", "cq_wrap"):
        assert seen.get(t, 0) > 0, f"never seen: {t}"
