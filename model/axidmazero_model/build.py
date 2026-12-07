# axidmaZero - build parameters and profiles (docs/architecture.md section 8)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Synthesis/simulation-time parameters of a core, their legal ranges and
the CAPS0 consistency rules. The RTL checks the same rules at elaboration
(rtl/axidmaz_mgmt_csr.v); PROFILES are the reference builds."""

from __future__ import annotations

from dataclasses import dataclass, field, replace

from .abi import ABI, load_abi

# facilities ABI 0.4 always had, optional from ABI 0.5 (abi.md section 4):
# every build has them unless it leaves them out explicitly
ABI04_OPTIONAL = frozenset({"WATCHDOG", "FAULT_DETAIL", "AXI_ATTR_RW", "MAX_PACKET_RW",
                            "TX_METADATA", "EPOCH_ECHO"})


@dataclass(frozen=True)
class BuildParams:
    # advertised to software (management registers)
    num_queues: int = 2            # QUEUE_INFO
    num_vectors: int = 1
    max_gather: int = 1
    num_windows: int = 0
    q_addr_bits: int = 32          # BUS_INFO
    p_addr_bits: int = 32
    mm_bytes_log2: int = 3
    st_bytes_log2: int = 0
    ring_log2_max: int = 4         # RING_INFO
    max_len: int = 1518            # MAX_LEN
    counter_bits: int = 0          # COUNTER_INFO
    has_frame: bool = False        # DESC_INFO frame revisions, FORMATS, FRAME_MAX_*
    formats: int = 0
    frame_max_line_bytes: int = 0
    frame_max_lines: int = 0
    clk_hz: int = 100_000_000
    ts_freq: int = 0
    caps: frozenset[str] = ABI04_OPTIONAL
    # implementation only (not visible to software)
    max_burst: int = 16            # beats per payload burst
    rd_outstanding: int = 1        # AXI read bursts in flight per master
    wr_outstanding: int = 1
    axi_ids: int = 1
    tx_buf_packets: int = 1        # TX packet buffer: maximum packets it holds
    # internal depths (area against latency tolerance; not software visible)
    ent_log2: int = 4              # SQ entries buffered per queue (at least MAX_GATHER)
    fetch_log2: int = 3            # SQ entries per fetch, at most ent_log2
    cpl_log2: int = 4              # completions buffered per queue
    batch_log2: int = 3            # CQ entries per write, at most cpl_log2
    out_log2: int = 2              # CQ/status writes outstanding per queue
    cmd_log2: int = 4              # mover commands at least (twice the bursts in flight)
    tx_pkts_log2: int = 5          # TX buffer packet records at most (the scheduler holds twice)
    rx_pkt_log2: int = 3           # RX packets in the input FIFO
    rx_buf_bytes: int = 2048       # RX input FIFO at least (and 4 pieces)
    chunk: int = 256               # RX payload piece (movers.md section 10)

    def caps0(self, abi: ABI | None = None) -> int:
        abi = abi or load_abi()
        return sum(1 << abi.caps[c] for c in self.caps)

    def csr_parameters(self, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_mgmt_csr for this build."""
        return {
            "NUM_QUEUES": self.num_queues, "NUM_VECTORS": self.num_vectors,
            "MAX_GATHER": self.max_gather, "NUM_WINDOWS": self.num_windows,
            "Q_ADDR_BITS": self.q_addr_bits, "P_ADDR_BITS": self.p_addr_bits,
            "MM_BYTES_LOG2": self.mm_bytes_log2, "ST_BYTES_LOG2": self.st_bytes_log2,
            "RING_LOG2_MAX": self.ring_log2_max, "MAX_LEN": self.max_len,
            "COUNTER_BITS": self.counter_bits, "CAPS0": self.caps0(abi),
            "HAS_FRAME": int(self.has_frame), "FORMATS": self.formats,
            "FRAME_MAX_LINE_BYTES": self.frame_max_line_bytes, "FRAME_MAX_LINES": self.frame_max_lines,
            "CLK_HZ": self.clk_hz, "TS_FREQ": self.ts_freq,
        }

    def rd_len_bits(self) -> int:
        """LEN_BITS of the read mover: its commands are a TX SQ entry (at
        most MAX_LEN, rule 4) or an SQ fetch (at most 2^FETCH_LOG2 entries);
        frame queues are not bounded this way and keep 32."""
        if self.has_frame:
            return 32
        abi = load_abi()
        return max(8, max(self.max_len, abi.pkt_sq.nbytes << self.fetch_log2).bit_length())

    def wr_len_bits(self) -> int:
        """LEN_BITS of the write mover: its commands are an RX piece (at most
        CHUNK), a CQ write (at most 2^BATCH_LOG2 entries) or the status
        record; frame queues keep 32."""
        if self.has_frame:
            return 32
        abi = load_abi()
        return max(8, max(self.chunk, abi.status_record.nbytes, abi.pkt_cq.nbytes << self.batch_log2).bit_length())

    def rd_mover_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_rd_mover on the merged master (queue and
        payload traffic share it, so it takes the wider address). The data
        buffer holds two bursts; twice the bursts in flight in commands, at
        most max_cmds. A DRE gather needs enough credits to fill one
        dense beat or finish the chain. Each mover uses one AXI ID."""
        from .mover import load_mover
        burst_log2 = (self.max_burst - 1).bit_length()
        max_cmds_log2 = load_mover().max_cmds.bit_length() - 1     # max_cmds is a power of two
        dre = "DRE" in self.caps
        join_log2 = (min(1 << self.mm_bytes_log2, self.max_gather) - 1).bit_length() if dre else 0
        return {"DW_LOG2": self.mm_bytes_log2, "ADDR_BITS": max(self.q_addr_bits, self.p_addr_bits),
                "MAX_BURST": self.max_burst, "RD_OUTSTANDING": self.rd_outstanding,
                "BUF_LOG2": max(burst_log2 + 1, 1),
                "CMD_LOG2": min(max(self.cmd_log2, self.rd_outstanding.bit_length() + 1, join_log2), max_cmds_log2),
                "NUM_WINDOWS": self.num_windows, "DRE": int(dre), "AXI_IDS": 1, "LEN_BITS": self.rd_len_bits()}

    def wr_mover_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_wr_mover on the merged master, chosen as for
        the read mover: a W buffer of two bursts, twice the bursts in flight
        in commands (at most max_cmds) and one AXI ID."""
        from .mover import load_mover
        burst_log2 = (self.max_burst - 1).bit_length()
        max_cmds_log2 = load_mover().max_cmds.bit_length() - 1
        return {"DW_LOG2": self.mm_bytes_log2, "ADDR_BITS": max(self.q_addr_bits, self.p_addr_bits),
                "MAX_BURST": self.max_burst, "WR_OUTSTANDING": self.wr_outstanding,
                "BUF_LOG2": max(burst_log2 + 1, 1),
                "CMD_LOG2": min(max(self.cmd_log2, self.wr_outstanding.bit_length() + 1), max_cmds_log2),
                "NUM_WINDOWS": self.num_windows, "DRE": int("DRE" in self.caps), "AXI_IDS": 1,
                "LEN_BITS": self.wr_len_bits()}

    def pkt_in_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_pkt_in, the packet RX stream port (one per
        PKT_RX queue): stream and bus widths, RX offset when built."""
        return {"ST_LOG2": self.st_bytes_log2, "DW_LOG2": self.mm_bytes_log2,
                "RX_OFFSET": int("RX_OFFSET" in self.caps)}

    def pkt_out_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_pkt_out, the packet TX stream port (one per
        PKT_TX queue): stream and bus widths."""
        return {"ST_LOG2": self.st_bytes_log2, "DW_LOG2": self.mm_bytes_log2}

    def tx_buf_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_tx_buf, the TX packet buffer (one per PKT_TX
        queue, architecture.md section 9): tx_buf_packets maximum packets
        in mover beats, rounded up to a power of two; up to 2^tx_pkts_log2
        packets held; SAF with CAPS0.TX_SAF."""
        beats = self.tx_buf_packets * -(-self.max_len // (1 << self.mm_bytes_log2))
        buf_log2 = max(1, (beats - 1).bit_length())
        return {"DW_LOG2": self.mm_bytes_log2, "BUF_LOG2": buf_log2, "PKT_LOG2": min(buf_log2, self.tx_pkts_log2),
                "SAF": int("TX_SAF" in self.caps)}

    def tx_sched_parameters(self, queue: int = 0) -> dict[str, int]:
        """Parameters of axidmaz_tx_sched, the scheduler of one PKT_TX queue:
        its TX buffer's beats, a packet ring twice the buffer's packets (the
        TAG CTX holds 8 bits), a segment ring for two gathered packets or
        one entry per ring packet, at most 256 entries."""
        buf = self.tx_buf_parameters()
        pkt_log2 = buf["PKT_LOG2"] + 1
        seg_log2 = min(8, max(pkt_log2, (2 * self.max_gather - 1).bit_length()))
        return {"QUEUE": queue, "P_ADDR_BITS": self.p_addr_bits, "DW_LOG2": self.mm_bytes_log2,
                "BUF_LOG2": buf["BUF_LOG2"], "MAX_GATHER": self.max_gather, "SEG_LOG2": seg_log2,
                "PKT_LOG2": pkt_log2}

    def queue_csr_parameters(self, qtype: str, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_queue_csr, the register block and state
        machine of one queue of type qtype."""
        abi = abi or load_abi()
        return {"QTYPE": abi.enums["qtype"][qtype], "RING_LOG2_MAX": self.ring_log2_max,
                "Q_ADDR_BITS": self.q_addr_bits, "ST_BYTES_LOG2": self.st_bytes_log2,
                "MM_BYTES_LOG2": self.mm_bytes_log2, "CAPS0": self.caps0(abi)}

    def desc_check_parameters(self, qtype: str, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_desc_check, the SQ entry validation of one
        packet queue of type qtype. DRE matches the associated movers."""
        abi = abi or load_abi()
        return {"QTYPE": abi.enums["qtype"][qtype], "P_ADDR_BITS": self.p_addr_bits,
                "MM_BYTES_LOG2": self.mm_bytes_log2, "MAX_LEN": self.max_len,
                "MAX_GATHER": self.max_gather, "RING_LOG2_MAX": self.ring_log2_max, "DRE": int("DRE" in self.caps),
                "META": int("TX_METADATA" in self.caps)}

    def sq_fetch_parameters(self, qtype: str, queue: int = 0, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_sq_fetch, the SQ fetch of one packet queue:
        the validation's parameters, the queue index, and an entry buffer
        that holds a whole gathered packet (at least 2^ent_log2 entries),
        fetched 2^fetch_log2 entries at a time."""
        ent_log2 = max(self.ent_log2, (self.max_gather - 1).bit_length())
        return self.desc_check_parameters(qtype, abi) | {
            "QUEUE": queue, "Q_ADDR_BITS": self.q_addr_bits, "ENT_LOG2": ent_log2, "FETCH_LOG2": self.fetch_log2}

    def cq_pub_parameters(self, queue: int = 0) -> dict[str, int]:
        """Parameters of axidmaz_cq_pub, the CQ and status publication of
        one packet queue: 2^cpl_log2 completions buffered, CQ writes of up
        to 2^batch_log2 entries, 2^out_log2 writes outstanding."""
        return {"QUEUE": queue, "Q_ADDR_BITS": self.q_addr_bits, "MM_BYTES_LOG2": self.mm_bytes_log2,
                "CPL_LOG2": self.cpl_log2, "BATCH_LOG2": self.batch_log2, "OUT_LOG2": self.out_log2}

    def txq_parameters(self, queue: int = 0, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_txq, one PKT_TX queue block: its blocks'
        parameters (the TX buffer's PKT_LOG2 as BPKT_LOG2)."""
        abi = abi or load_abi()
        fetch = self.sq_fetch_parameters("PKT_TX", queue, abi)
        buf = self.tx_buf_parameters()
        sched = self.tx_sched_parameters(queue)
        pub = self.cq_pub_parameters(queue)
        return {"QUEUE": queue, "Q_ADDR_BITS": self.q_addr_bits, "P_ADDR_BITS": self.p_addr_bits,
                "MM_BYTES_LOG2": self.mm_bytes_log2, "ST_BYTES_LOG2": self.st_bytes_log2,
                "MAX_LEN": self.max_len, "MAX_GATHER": self.max_gather, "RING_LOG2_MAX": self.ring_log2_max,
                "CAPS0": self.caps0(abi), "ENT_LOG2": fetch["ENT_LOG2"], "FETCH_LOG2": fetch["FETCH_LOG2"],
                "BUF_LOG2": buf["BUF_LOG2"], "BPKT_LOG2": buf["PKT_LOG2"], "SAF": buf["SAF"],
                "SEG_LOG2": sched["SEG_LOG2"], "PKT_LOG2": sched["PKT_LOG2"],
                "CPL_LOG2": pub["CPL_LOG2"], "BATCH_LOG2": pub["BATCH_LOG2"], "OUT_LOG2": pub["OUT_LOG2"]}

    def rxq_parameters(self, queue: int = 1, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_rxq, one PKT_RX queue block: its blocks'
        parameters, payload pieces of CHUNK bytes (movers.md section 10),
        an input FIFO of at least rx_buf_bytes and 4 pieces in mover beats
        (RBUF_LOG2) holding up to 2^rx_pkt_log2 packets (RPKT_LOG2)."""
        abi = abi or load_abi()
        fetch = self.sq_fetch_parameters("PKT_RX", queue, abi)
        pub = self.cq_pub_parameters(queue)
        chunk = self.chunk
        rbuf_log2 = (max(self.rx_buf_bytes, 4 * chunk) // (1 << self.mm_bytes_log2) - 1).bit_length()
        return {"QUEUE": queue, "Q_ADDR_BITS": self.q_addr_bits, "P_ADDR_BITS": self.p_addr_bits,
                "MM_BYTES_LOG2": self.mm_bytes_log2, "ST_BYTES_LOG2": self.st_bytes_log2,
                "MAX_LEN": self.max_len, "RING_LOG2_MAX": self.ring_log2_max, "CAPS0": self.caps0(abi),
                "ENT_LOG2": fetch["ENT_LOG2"], "FETCH_LOG2": fetch["FETCH_LOG2"],
                "RBUF_LOG2": rbuf_log2, "RPKT_LOG2": self.rx_pkt_log2, "CHUNK": chunk,
                "CPL_LOG2": pub["CPL_LOG2"], "BATCH_LOG2": pub["BATCH_LOG2"], "OUT_LOG2": pub["OUT_LOG2"]}

    def core_parameters(self, abi: ABI | None = None) -> dict[str, int]:
        """Parameters of axidmaz_core, the two-queue packet core (queue 0
        PKT_TX, queue 1 PKT_RX): the management parameters, both queue
        blocks' (their shared ones from the TX block) and both movers'."""
        abi = abi or load_abi()
        tx, rx = self.txq_parameters(0, abi), self.rxq_parameters(1, abi)
        rd, wr = self.rd_mover_parameters(), self.wr_mover_parameters()
        return self.csr_parameters(abi) | {
            k: tx[k] for k in ("ENT_LOG2", "FETCH_LOG2", "CPL_LOG2", "BATCH_LOG2", "OUT_LOG2", "BUF_LOG2",
                               "BPKT_LOG2", "SAF", "SEG_LOG2", "PKT_LOG2")} | {
            k: rx[k] for k in ("RBUF_LOG2", "RPKT_LOG2", "CHUNK")} | {
            "MAX_BURST": rd["MAX_BURST"], "RD_OUTSTANDING": rd["RD_OUTSTANDING"], "RD_BUF_LOG2": rd["BUF_LOG2"],
            "RD_CMD_LOG2": rd["CMD_LOG2"], "RD_LEN_BITS": rd["LEN_BITS"], "WR_OUTSTANDING": wr["WR_OUTSTANDING"],
            "WR_BUF_LOG2": wr["BUF_LOG2"], "WR_CMD_LOG2": wr["CMD_LOG2"], "WR_LEN_BITS": wr["LEN_BITS"]}

    def counters_parameters(self) -> dict[str, int]:
        """Parameters of axidmaz_counters, one queue's snapshot counters
        (COUNTER_BITS 0 builds none); BYTES adds a 32-bit amount."""
        return {"COUNTER_BITS": self.counter_bits, "BYTES_W": 32}

    def cmd_arb_parameters(self, mover: str = "rd") -> dict[str, int]:
        """Parameters of axidmaz_cmd_arb in front of the read (rd) or write
        (wr) mover: one queue requester per queue (SQ fetch or CQ
        publication) in the high class, then one payload requester;
        CMD_LOG2 is the mover's. The payload requester's JOIN chains keep
        the grant on a DRE read mover (CHAIN), where a JOIN command's
        result waits for the next command."""
        m = self.rd_mover_parameters() if mover == "rd" else self.wr_mover_parameters()
        chain = 1 << self.num_queues if mover == "rd" and "DRE" in self.caps else 0
        return {"N": self.num_queues + 1, "PRIO": (1 << self.num_queues) - 1, "CMD_LOG2": m["CMD_LOG2"],
                "CHAIN": chain}

    def discovery_regs(self, abi: ABI | None = None) -> dict[str, int]:
        """Reset values of the read-only management registers of this build
        (abi.md section 5), as a test reads them back."""
        abi = abi or load_abi()
        frame = self.has_frame

        def word(reg: str, **fields: int) -> int:
            r = abi.mreg(reg)
            return sum(r.field(k).put(v) for k, v in fields.items())

        return {
            "ID": abi.meta["id"], "VERSION": abi.version_word(),
            "CAPS0": self.caps0(abi), "CAPS1": 0,
            "QUEUE_INFO": word("QUEUE_INFO", NUM_QUEUES=self.num_queues, NUM_VECTORS=self.num_vectors,
                               MAX_GATHER=self.max_gather, NUM_WINDOWS=self.num_windows),
            "BUS_INFO": word("BUS_INFO", Q_ADDR_BITS=self.q_addr_bits, P_ADDR_BITS=self.p_addr_bits,
                             MM_BYTES_LOG2=self.mm_bytes_log2, ST_BYTES_LOG2=self.st_bytes_log2),
            "RING_INFO": word("RING_INFO", LOG2_MIN=abi.meta["ring_log2_min"], LOG2_MAX=self.ring_log2_max,
                              SQ_LOG2_BYTES=abi.pkt_sq.nbytes.bit_length() - 1,
                              CQ_LOG2_BYTES=abi.pkt_cq.nbytes.bit_length() - 1),
            "MAX_LEN": self.max_len,
            "DESC_INFO": word("DESC_INFO", PKT_SQ_REV=abi.pkt_sq.rev, PKT_CQ_REV=abi.pkt_cq.rev,
                              FRAME_SQ_REV=abi.frame_sq.rev if frame else 0,
                              FRAME_CQ_REV=abi.frame_cq.rev if frame else 0),
            "CLK_HZ": self.clk_hz, "TS_FREQ": self.ts_freq,
            "FORMATS": self.formats if frame else 0,
            "FRAME_MAX_LINE_BYTES": self.frame_max_line_bytes if frame else 0,
            "FRAME_MAX_LINES": self.frame_max_lines if frame else 0,
            "COUNTER_INFO": word("COUNTER_INFO", COUNTER_BITS=self.counter_bits),
        }

    def counter_ffs(self, abi: ABI | None = None) -> int:
        """Flip-flops of one queue's counters: live and snapshot copies."""
        abi = abi or load_abi()
        return 2 * len(abi.counters["names"]) * self.counter_bits


def build_errors(p: BuildParams, abi: ABI | None = None) -> list[str]:
    """Why this build is illegal (empty if it is legal)."""
    abi = abi or load_abi()
    c = p.caps
    err = []

    def need(ok: bool, why: str) -> None:
        if not ok:
            err.append(why)

    unknown = sorted(c - set(abi.caps))
    need(not unknown, f"unknown capabilities {unknown}")
    need(1 <= p.num_queues <= 16, "NUM_QUEUES must be 1..16")
    need(1 <= p.num_vectors <= 16, "NUM_VECTORS must be 1..16 (4-bit IRQ_ROUTE fields)")
    need(1 <= p.max_gather <= 255, "MAX_GATHER must be 1..255")
    need(0 <= p.num_windows <= 16, "NUM_WINDOWS must be 0..16 (window block below the queues)")
    need(32 <= p.q_addr_bits <= 64 and 32 <= p.p_addr_bits <= 64, "address widths must be 32..64")
    need(2 <= p.mm_bytes_log2 <= 6, "MM_BYTES_LOG2 must be 2..6 (32..512-bit payload bus)")
    need(0 <= p.st_bytes_log2 <= 6, "ST_BYTES_LOG2 must be 0..6 (8..512-bit packet stream)")
    lo, hi = abi.meta["ring_log2_min"], abi.meta["ring_log2_max"]
    need(lo <= p.ring_log2_max <= hi, f"RING_LOG2_MAX must be {lo}..{hi}")
    need(1 <= p.max_len <= 0xFFFF_FFFF, "MAX_LEN must be 1..2^32-1")
    need((p.counter_bits == 0) == ("COUNTERS" not in c), "CAPS0.COUNTERS if and only if COUNTER_BITS != 0")
    need(p.counter_bits == 0 or 32 <= p.counter_bits <= 64, "COUNTER_BITS must be 0 or 32..64")
    need((p.max_gather > 1) == ("TX_GATHER" in c), "CAPS0.TX_GATHER if and only if MAX_GATHER > 1")
    need((p.num_windows > 0) == ("ADDR_WINDOWS" in c), "CAPS0.ADDR_WINDOWS if and only if NUM_WINDOWS > 0")
    need("RX_OFFSET" not in c or p.st_bytes_log2 <= 1, "CAPS0.RX_OFFSET needs an 8- or 16-bit packet stream")
    frame = bool(c & {"FRAME_WRITE", "FRAME_READ"})
    need(frame == p.has_frame, "HAS_FRAME if and only if CAPS0.FRAME_WRITE or FRAME_READ")
    u32 = range(1 << 32)
    need(all(v in u32 for v in (p.formats, p.frame_max_line_bytes, p.frame_max_lines, p.clk_hz, p.ts_freq)),
         "FORMATS, FRAME_MAX_*, CLK_HZ and TS_FREQ are unsigned 32-bit")
    need(not p.has_frame or (p.formats and p.frame_max_line_bytes and p.frame_max_lines),
         "a frame build needs FORMATS and FRAME_MAX_* non-zero")
    need(not p.has_frame or p.frame_max_lines <= 1 << 16,
         "FRAME_MAX_LINES must be at most 65536 (16-bit line tag)")
    fmt = abi.enums["format"]
    defined = sum(1 << fmt.extra[n]["bit"] for n in fmt.values)
    need(not p.has_frame or not p.formats & ~defined, "FORMATS sets undefined bits")
    need(not c & {"PAGE_LIST", "TIMESTAMP"} or p.has_frame, "PAGE_LIST and TIMESTAMP need frame queues")
    need("FRAME_REPEAT" not in c or "FRAME_READ" in c, "FRAME_REPEAT needs FRAME_READ")
    need((p.ts_freq != 0) == ("TIMESTAMP" in c), "CAPS0.TIMESTAMP if and only if TS_FREQ != 0")
    need(p.clk_hz > 0, "CLK_HZ must be non-zero")
    need(1 <= p.max_burst <= 256 and p.max_burst << p.mm_bytes_log2 <= 4096,
         "MAX_BURST must be 1..256 beats and at most 4 KiB")
    need(1 <= p.rd_outstanding <= 64 and 1 <= p.wr_outstanding <= 64,
         "RD_OUTSTANDING and WR_OUTSTANDING must be 1..64")
    need(p.axi_ids >= 1, "AXI IDs must be at least 1")
    need(1 <= p.tx_buf_packets <= 4, "TX_BUF_PACKETS must be 1..4")
    need(p.tx_buf_packets * -(-p.max_len >> p.mm_bytes_log2) <= 1 << 16,
         "the TX packet buffer must be at most 65536 beats")
    need(1 <= p.ent_log2 <= 8 and 0 <= p.fetch_log2 <= p.ent_log2, "ENT_LOG2 1..8, FETCH_LOG2 0..ENT_LOG2")
    need(1 <= p.cpl_log2 <= 8 and 0 <= p.batch_log2 <= p.cpl_log2 and 1 <= p.out_log2 <= 6,
         "CPL_LOG2 1..8, BATCH_LOG2 0..CPL_LOG2, OUT_LOG2 1..6")
    need(1 <= p.cmd_log2 <= 7, "CMD_LOG2 must be 1..7")
    need(1 <= p.tx_pkts_log2 <= 7 and 1 <= p.rx_pkt_log2 <= 8, "TX_PKTS_LOG2 1..7, RX_PKT_LOG2 1..8")
    need(p.chunk >= 1 << p.mm_bytes_log2 and p.chunk % (1 << p.mm_bytes_log2) == 0 and p.chunk <= 65536,
         "CHUNK must be a multiple of the bus width, at most 64 KiB")
    need(1 << p.mm_bytes_log2 <= p.rx_buf_bytes and max(p.rx_buf_bytes, 4 * p.chunk) >> p.mm_bytes_log2 <= 1 << 16,
         "RX_BUF_BYTES must hold a beat; the RX FIFO (and 4 chunks) at most 65536 beats")
    return err


PROFILES: dict[str, BuildParams] = {
    # smallest useful core: one TX and one RX queue, nothing optional (not
    # even the facilities ABI 0.5 made optional), four-deep internal buffers
    "minimal": BuildParams(mm_bytes_log2=2, ent_log2=2, fetch_log2=1, cpl_log2=2, batch_log2=1, out_log2=1,
                           cmd_log2=2, tx_pkts_log2=1, rx_pkt_log2=2, caps=frozenset()),
    # emacZero at 1G (stage 1 is this without moderation and gather)
    "ethernet": BuildParams(
        mm_bytes_log2=3, ring_log2_max=10, max_gather=16, counter_bits=64,
        caps=ABI04_OPTIONAL | {"TX_GATHER", "RX_OFFSET", "TX_SAF", "MODERATION", "COUNTERS"},
        max_burst=32, rd_outstanding=4, wr_outstanding=4),
    # bandwidth first: wide buses, 64-bit addresses, deep pipelining
    "performance": BuildParams(
        num_queues=8, num_vectors=8, max_gather=32, q_addr_bits=64, p_addr_bits=64,
        mm_bytes_log2=5, st_bytes_log2=3, ring_log2_max=16, max_len=9018, counter_bits=64,
        caps=ABI04_OPTIONAL | {"DRE", "TX_GATHER", "RX_SPILL", "SPLIT_MASTER", "IRQ_ROUTING", "NONHALT",
                               "MODERATION", "TX_SAF", "COUNTERS"},
        max_burst=128, rd_outstanding=16, wr_outstanding=16, axi_ids=4, tx_buf_packets=2),
    # frame write and read (stage 4/5), 4K-class lines
    "video": BuildParams(
        num_queues=4, num_vectors=2, q_addr_bits=40, p_addr_bits=40, mm_bytes_log2=4,
        st_bytes_log2=2, ring_log2_max=6, max_len=9018, counter_bits=32, has_frame=True,
        formats=0x310, frame_max_line_bytes=16384, frame_max_lines=4320, ts_freq=100_000_000,
        caps=ABI04_OPTIONAL | {"DRE", "FRAME_WRITE", "FRAME_READ", "FRAME_REPEAT", "TIMESTAMP",
                               "MODERATION", "COUNTERS"},
        max_burst=64, rd_outstanding=8, wr_outstanding=8),
}

# stage 1 (bare-metal Arty with emacZero): the ethernet profile without
# TX gather and moderation, one burst in flight per direction. Built by
# axidmaz_core; kept out of PROFILES, which are the reference builds.
STAGE1 = BuildParams(
    mm_bytes_log2=3, ring_log2_max=10, counter_bits=64,
    caps=ABI04_OPTIONAL | {"RX_OFFSET", "TX_SAF", "COUNTERS"}, max_burst=32)

# Two-queue packet builds using the same ABI.
STAGE2_NONHALT = replace(STAGE1, caps=STAGE1.caps | {"NONHALT"})
STAGE2_JUMBO = replace(STAGE2_NONHALT, max_len=9018, rd_outstanding=4, wr_outstanding=4)
STAGE2_WINDOWS = replace(STAGE2_NONHALT, num_windows=2, caps=STAGE2_NONHALT.caps | {"ADDR_WINDOWS"})
STAGE2_SPLIT = replace(STAGE2_NONHALT, caps=STAGE2_NONHALT.caps | {"SPLIT_MASTER"})
STAGE2_ROUTED = replace(STAGE2_NONHALT, num_vectors=2, caps=STAGE2_NONHALT.caps | {"IRQ_ROUTING"})
STAGE2_DRE = replace(STAGE2_NONHALT, max_gather=16, caps=STAGE2_NONHALT.caps | {"DRE", "TX_GATHER"})
STAGE2_SPILL = replace(STAGE2_DRE, caps=STAGE2_DRE.caps | {"RX_SPILL"})

# Aligned 32-bit AXI and 8-bit packet streams, with separate descriptor AXI.
# The compact variant keeps both SG directions and the 16-entry TX gather
# limit, with smaller queues and only the capabilities needed for packet DMA.
STAGE2_SG_32 = replace(STAGE2_SPILL, mm_bytes_log2=2, max_burst=16,
                       caps=(STAGE2_SPILL.caps - {"DRE", "RX_OFFSET"}) | {"SPLIT_MASTER"})
STAGE2_SG_32_COMPACT = replace(
    STAGE2_SG_32, counter_bits=0, caps=frozenset({"TX_GATHER", "RX_SPILL", "TX_SAF", "SPLIT_MASTER"}),
    cpl_log2=3, cmd_log2=3, tx_pkts_log2=3, rx_pkt_log2=2,
)
# Overlap payload bursts and successive TX packets. Four TX buffer packet
# slots cover the matched workload while the byte buffer holds two full frames.
STAGE2_SG_32_TUNED = replace(STAGE2_SG_32_COMPACT, rd_outstanding=2, wr_outstanding=2,
                            tx_buf_packets=2, tx_pkts_log2=2)
