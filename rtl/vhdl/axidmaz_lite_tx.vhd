-- axidmaZero - lite TX engine
-- Author: Leonardo Capossio - bard0 design - hello@bard0.com
-- Copyright (c) 2026 Leonardo Capossio
-- SPDX-License-Identifier: Apache-2.0
--
-- VHDL-2008 translation of rtl/axidmaz_lite_tx.v, which stays the
-- reference; tests/vhdl proves the two equivalent. Same ports, generics,
-- register and memory names and generate labels. See the Verilog for the
-- design notes.
--
-- Memory to an 8- or 32-bit AXI4-Stream, store-and-forward (docs/abi_lite.md
-- sections 8 to 11 and 13). The reader takes the next submission (ring
-- tier: fetches bytes 0..7 of slot fseq; direct tier: the snapshot from the
-- channel block), validates it and reads the payload in INCR bursts into a
-- free packet buffer slot; the streamer sends full slots in order, then the
-- ring tier writes RESULT and completes on its response. With TX_USER the
-- entry's TLAST_TUSER flag drives TUSER on the TLAST beat.
--
-- Reset is synchronous, active low. The Verilog's simulation-only invariant
-- checks (`ifndef SYNTHESIS) are translated as asserts between
-- translate_off and translate_on.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.axidmaz_pkg.all;
use work.axidmazero_lite_pkg.all;

entity axidmaz_lite_tx is
    generic (
        RING             : integer := 1;
        RING_LOG2        : integer := 8;
        DESC_STRIDE_LOG2 : integer := 6;
        TX_SLOTS         : integer := 2;
        MAX_LEN          : integer := 1518;
        MAX_BURST        : integer := 16;
        OUTSTANDING      : integer := 1;
        ST_BYTES_LOG2    : integer := 0;
        PACKET_PREFETCH  : integer := 0;
        TX_USER          : integer := 0
    );
    port (
        clk           : in  std_logic;
        rst_n         : in  std_logic;

        -- channel
        run           : in  std_logic;
        flt_st        : in  std_logic;
        ch_rst        : in  std_logic;
        ring_base     : in  std_logic_vector(31 downto 0);
        prod          : in  std_logic_vector(15 downto 0);
        done_seq      : in  std_logic_vector(15 downto 0);
        d_sub         : in  std_logic;
        d_addr        : in  std_logic_vector(31 downto 0);
        d_len         : in  std_logic_vector(16 downto 0);
        d_len_rsv     : in  std_logic;
        d_tlast_tuser : in  std_logic;

        cpl           : out std_logic;
        cpl_force     : out std_logic;
        cpl_bytes     : out std_logic_vector(15 downto 0);
        flt           : out std_logic;
        flt_cls       : out std_logic_vector(7 downto 0);
        flt_seq       : out std_logic_vector(15 downto 0);
        flt_resp      : out std_logic_vector(1 downto 0);
        quiet         : out std_logic;
        mem_quiet     : out std_logic;
        stream_quiet  : out std_logic;

        -- memory
        rq            : out std_logic;
        rq_addr       : out std_logic_vector(31 downto 0);
        rq_len        : out std_logic_vector(7 downto 0);
        rq_ack        : in  std_logic;
        r_beat        : in  std_logic;
        r_data        : in  std_logic_vector(31 downto 0);
        r_resp        : in  std_logic_vector(1 downto 0);
        r_last        : in  std_logic;
        wq            : out std_logic;
        wq_addr       : out std_logic_vector(31 downto 0);
        wq_ack        : in  std_logic;
        w_valid       : out std_logic;
        w_data        : out std_logic_vector(31 downto 0);
        w_ready       : in  std_logic;
        b_done        : in  std_logic;
        b_resp        : in  std_logic_vector(1 downto 0);

        -- stream
        m_axis_tvalid : out std_logic;
        m_axis_tready : in  std_logic;
        m_axis_tdata  : out std_logic_vector((8 * 2**ST_BYTES_LOG2)-1 downto 0);
        m_axis_tkeep  : out std_logic_vector((2**ST_BYTES_LOG2)-1 downto 0);
        m_axis_tlast  : out std_logic;
        m_axis_tuser  : out std_logic
    );
end entity axidmaz_lite_tx;

architecture rtl of axidmaz_lite_tx is

    constant BL     : integer := clog2(MAX_BURST);
    constant MAXW   : integer := (MAX_LEN + 3) / 4;                 -- words per packet
    constant IW     : integer := maximum(1, clog2(MAXW));          -- word index bits
    constant SW     : integer := boolean'pos(TX_SLOTS > 1);
    constant AW     : integer := IW + SW;
    constant RL     : integer := sel_int(RING /= 0, RING_LOG2, 1);
    constant LW     : integer := maximum(IW, BL);                   -- p_left bits - 1
    constant LB     : integer := clog2(MAX_LEN + 1);
    constant TU     : integer := boolean'pos(TX_USER /= 0);
    constant CW     : integer := LB + 1 + TU;                       -- {[TLAST_TUSER,] FORCE_IRQ, LEN}
    constant MB     : unsigned(BL downto 0) := to_unsigned(MAX_BURST mod 2**(BL+1), BL+1);
    constant PIPE   : integer := boolean'pos(OUTSTANDING > 1);
    constant FA     : integer := sel_int(RING /= 0, PIPE, 0);      -- descriptor fetched ahead of the payload
    -- Share the existing two-slot packet RAM among several short packets.
    constant PACKED : integer := PACKET_PREFETCH;
    constant NSLOT  : integer := sel_int(PACKED /= 0, 16, 2);
    constant SIDW   : integer := clog2(NSLOT);
    constant SPW    : integer := SIDW + PACKED;
    constant QL     : integer := 1 + boolean'pos(OUTSTANDING = 4);
    constant QN     : unsigned(2 downto 0) := to_unsigned(OUTSTANDING mod 8, 3);
    constant SDW    : integer := RL + DESC_STRIDE_LOG2;             -- slot_off / res_off bits

    -- ------------------------------------------------------------------
    -- Reader
    -- ------------------------------------------------------------------
    constant R_IDLE : std_logic_vector(1 downto 0) := "00";
    constant R_DESC : std_logic_vector(1 downto 0) := "01";
    constant R_VAL  : std_logic_vector(1 downto 0) := "10";
    constant R_PAY  : std_logic_vector(1 downto 0) := "11";

    signal rst_q    : std_logic_vector(1 downto 0);                -- reader state
    signal err      : std_logic;                                   -- this engine faulted
    signal fseq     : unsigned(15 downto 0);                       -- ring: next descriptor to fetch
    signal d_pend   : std_logic;                                   -- direct: a submission waits
    signal a_addr   : std_logic_vector(31 downto 0);               -- descriptor BUFFER_ADDR / CONTROL
    signal a_ctl    : std_logic_vector(31 downto 0);
    signal a_bad    : std_logic;                                   -- a descriptor beat failed
    signal rq_desc  : std_logic;                                   -- the request is a descriptor fetch
    signal p_addr   : unsigned(29 downto 0);                       -- payload word address
    signal p_left   : unsigned(LW downto 0);                       -- payload words not yet requested
    signal p_idx    : unsigned(IW-1 downto 0);                     -- next buffer word
    signal p_bad    : std_logic;
    signal p_seq    : unsigned(15 downto 0);
    signal p_ctl    : std_logic_vector(CW-1 downto 0);             -- {[TLAST_TUSER,] FORCE_IRQ, validated LEN}
    signal p_bb     : unsigned(BL downto 0);                       -- beats of the requested burst
    signal ws       : unsigned(SPW-1 downto 0);                    -- slot being filled
    signal p_out    : unsigned(2 downto 0);                        -- PIPE, direct: payload bursts requested, last beat not yet
    signal p_nreq   : std_logic;                                   -- PIPE, direct: no payload burst requested yet
    -- FA: see the Verilog
    signal a_v      : std_logic;                                   -- FA: a fetched descriptor waits in a_addr/a_ctl
    signal d_out    : std_logic;                                   -- FA: a descriptor fetch is in flight
    signal d_drop   : std_logic;                                   -- FA: ... and its descriptor is dropped (STOP)
    signal fp       : std_logic_vector(NSLOT-1 downto 0);
    signal wb       : unsigned(SPW-1 downto 0);
    signal kq_d, kq_l   : std_logic_vector(OUTSTANDING-1 downto 0);
    signal kq_wp, kq_rp : unsigned(QL-1 downto 0);
    signal kq_cnt   : unsigned(2 downto 0);

    type ctl_mem_t is array (0 to NSLOT-1) of std_logic_vector(CW-1 downto 0);
    type seq_mem_t is array (0 to NSLOT-1) of unsigned(15 downto 0);
    signal sf       : std_logic_vector(NSLOT-1 downto 0);          -- slot full
    signal s_ctl    : ctl_mem_t;
    signal s_seq    : seq_mem_t;
    -- s_ctl[rs[SIDW-1:0]], read once as a whole entry: GHDL splits a RAM
    -- whose reads each take only some bits, and split it no longer pairs
    -- with the Verilog s_ctl by name
    signal s_ctl_rs : std_logic_vector(CW-1 downto 0);

    signal halt     : std_logic;
    signal aseq     : unsigned(15 downto 0);

    -- validation (docs/abi_lite.md section 11)
    signal v_len    : std_logic_vector(15 downto 0);
    signal v_ctl    : std_logic_vector(CW-1 downto 0);
    signal v_rsv    : std_logic;
    signal v_round  : unsigned(16 downto 0);
    signal v_end    : unsigned(32 downto 0);
    signal v_mal    : std_logic;
    signal v_long   : std_logic;
    signal v_uns    : std_logic;
    signal v_bnd    : std_logic;
    signal v_cls    : std_logic_vector(7 downto 0);

    -- registered verdict: R_VAL waits one clock (v_w) so the compare is off the fault path
    signal v_bad_q  : std_logic;
    signal v_cls_q  : std_logic_vector(7 downto 0);
    signal v_w      : std_logic;

    -- next burst: up to the MAX_BURST-word boundary, at most p_left words
    signal to_bnd   : unsigned(BL downto 0);
    signal bb       : unsigned(BL downto 0);
    signal pay_w    : unsigned(LW downto 0);
    -- PIPE: the first burst, requested from R_VAL (from the descriptor)
    signal to_bnd0  : unsigned(BL downto 0);
    signal bb0      : unsigned(BL downto 0);

    -- PIPE: the admission arithmetic a clock early (see the Verilog)
    signal pay_q, left0_q : unsigned(LW downto 0);
    signal bb0_q    : unsigned(BL downto 0);
    signal fp1_q    : unsigned(15 downto 0);
    signal pay_a    : unsigned(LW downto 0);
    signal bb0_a    : unsigned(BL downto 0);
    signal left0_a  : unsigned(LW downto 0);
    signal f_more   : std_logic;

    signal slot_off : std_logic_vector(SDW-1 downto 0);

    signal slot_free : std_logic;
    signal t_have    : std_logic;                             -- ring: fseq != prod; direct: d_pend
    signal take      : std_logic;

    -- read-side faults (validation, descriptor and payload responses)
    signal rf       : std_logic;
    signal rf_cls   : std_logic_vector(7 downto 0);
    signal rf_seq   : unsigned(15 downto 0);
    signal rf_resp  : std_logic_vector(1 downto 0);
    signal r_err    : std_logic;
    -- R beats: payload or descriptor (FA: by the oldest queued request)
    signal kq_desc   : std_logic;
    signal kq_last   : std_logic;
    signal pay_beat  : std_logic;
    signal desc_beat : std_logic;
    signal packed_room : std_logic;
    -- The wrap bit distinguishes full from empty (see the Verilog).
    signal packet_slots_in_use : unsigned(SPW-1 downto 0);
    -- FA: slot ws is free to admit into.
    signal slot_ok  : std_logic;
    signal packed_fill_seq, packed_send_seq : unsigned(15 downto 0);

    -- new work stops on a fault of this clock too (wr_err: streamer below)
    signal wr_err   : std_logic;
    signal halt_new : std_logic;
    signal p_first  : std_logic;                                   -- not admitted yet
    signal p_dry    : std_logic;                                   -- PIPE: no payload burst in flight

    -- packet buffer
    type buf_mem_t is array (0 to 2**AW-1) of std_logic_vector(31 downto 0);
    signal buf_mem  : buf_mem_t;
    signal buf_we   : std_logic;
    signal buf_wa   : unsigned(AW-1 downto 0);
    signal buf_ra   : unsigned(AW-1 downto 0);
    signal buf_re   : std_logic;
    signal buf_q    : std_logic_vector(31 downto 0);

    -- ------------------------------------------------------------------
    -- Streamer
    -- ------------------------------------------------------------------
    constant S_IDLE  : std_logic_vector(1 downto 0) := "00";
    constant S_PRIME : std_logic_vector(1 downto 0) := "01";
    constant S_SEND  : std_logic_vector(1 downto 0) := "10";
    constant S_RES   : std_logic_vector(1 downto 0) := "11";

    signal st       : std_logic_vector(1 downto 0);
    signal rs       : unsigned(SPW-1 downto 0);                    -- slot being sent
    signal s_cnt    : unsigned(LB-1 downto 0);                     -- bytes left
    signal res_len  : unsigned(LB-1 downto 0);
    signal res_seq  : unsigned(15 downto 0);
    signal res_force : std_logic;
    signal w_sent   : std_logic;                                   -- RESULT beat taken
    -- PIPE, ring tier: RESULT writes awaiting their B, oldest at rp_rp (entry DONE)
    -- Verilog RQ; renamed because VHDL is case-insensitive and rq is a port
    constant RQP    : integer := sel_int(RING /= 0, PIPE, 0);
    signal rp_force : std_logic_vector(OUTSTANDING-1 downto 0);
    signal rp_wp, rp_rp : unsigned(QL-1 downto 0);
    signal rp_cnt   : unsigned(2 downto 0);
    signal rp_fail  : std_logic;                                   -- a RESULT write failed: no later one completes
    signal rp_room  : std_logic;
    signal rp_dry   : std_logic;

    signal send     : std_logic;
    signal hs       : std_logic;
    signal last_b, word_end : std_logic;
    constant STREAM_BYTES : integer := 2**ST_BYTES_LOG2;

    signal res_off  : std_logic_vector(SDW-1 downto 0);
    -- A pipelined ring can prime the next packet on the edge that issues
    -- the previous RESULT. Its response still retires in FIFO order.
    signal res_issued : std_logic;
    signal slot_ready : std_logic;
    signal slot_empty : std_logic;
    signal prime    : std_logic;

    signal s_base   : unsigned(AW-1 downto 0);                     -- first word of slot rs

    signal rd_fa_idle : std_logic;                             -- FA: nothing queued or waiting
    signal rd_idle  : std_logic;

begin

    assert not (TX_SLOTS < 1 or TX_SLOTS > 2)
        report "TX_SLOTS must be 1 or 2" severity failure;
    assert not (MAX_BURST /= 4 and MAX_BURST /= 8 and MAX_BURST /= 16 and MAX_BURST /= 32)
        report "MAX_BURST must be 4, 8, 16 or 32" severity failure;
    assert not (MAX_LEN < 1 or MAX_LEN > 65535)
        report "MAX_LEN must be 1..65535" severity failure;
    assert not (TX_USER /= 0 and TX_USER /= 1)
        report "TX_USER must be 0 or 1" severity failure;

    -- ------------------------------------------------------------------
    -- Reader
    -- ------------------------------------------------------------------
    halt <= err or flt_st;
    aseq <= fseq when RING /= 0 else unsigned(done_seq);

    -- validation (docs/abi_lite.md section 11)
    v_len <= a_ctl(15 downto 0);
    -- ring: CONTROL as fetched. Direct: {d_len_rsv, d_len} at 17:0, or with
    -- TX_USER {d_len_rsv, d_tlast_tuser, d_len} at 18:0.
    g_vctl_user : if TU /= 0 generate
        v_ctl <= a_ctl(17) & a_ctl(16) & v_len(LB-1 downto 0);
    end generate g_vctl_user;
    g_vctl : if TU = 0 generate
        v_ctl <= a_ctl(16) & v_len(LB-1 downto 0);
    end generate g_vctl;
    -- reductions, not /= 0: an unknown reserved bit gives X, as in the Verilog
    v_rsv   <= (or a_ctl(31 downto 18)) when RING /= 0 and TU /= 0 else
               (or a_ctl(31 downto 17)) when RING /= 0 else
               a_ctl(18) when TU /= 0 else
               a_ctl(17);
    v_round <= ('0' & unsigned(v_len)) + 3;
    -- BOUNDS: the buffer, rounded up to whole words, must not pass 2^32
    -- (see the Verilog for why the end uses LEN unrounded).
    v_end   <= ('0' & unsigned(a_addr)) + resize(unsigned(v_len), 33);
    v_mal   <= v_rsv or b2sl(unsigned(v_len) = 0);
    g_long : if MAX_LEN < 65535 generate
        v_long <= b2sl(unsigned(v_len) > to_unsigned(MAX_LEN, 16));
    end generate g_long;
    g_nolong : if not (MAX_LEN < 65535) generate
        v_long <= '0';
    end generate g_nolong;
    v_uns   <= b2sl(a_addr(1 downto 0) /= "00") or v_long;
    v_bnd   <= v_end(32) and b2sl(v_end(31 downto 0) /= 0);
    v_cls   <= AXDZ_LITE_ERRCLASS_DESC_MALFORMED when v_mal = '1' else
               AXDZ_LITE_ERRCLASS_DESC_UNSUPPORTED when v_uns = '1' else
               AXDZ_LITE_ERRCLASS_BOUNDS;

    process (clk) is
    begin
        if rising_edge(clk) then
            v_bad_q <= v_mal or v_uns or v_bnd;
            v_cls_q <= v_cls;
        end if;
    end process;

    -- next burst: up to the MAX_BURST-word boundary, at most p_left words
    to_bnd  <= MB - ('0' & p_addr(BL-1 downto 0));
    bb      <= p_left(BL downto 0) when resize(to_bnd, LW+1) >= p_left else to_bnd;
    pay_w   <= resize(v_round(IW+2 downto 2), LW+1);
    -- PIPE: the first burst, requested from R_VAL (from the descriptor)
    to_bnd0 <= MB - ('0' & unsigned(a_addr(BL+1 downto 2)));
    bb0     <= pay_w(BL downto 0) when resize(to_bnd0, LW+1) >= pay_w else to_bnd0;

    -- PIPE: the admission arithmetic a clock early. R_VAL admits only on
    -- its second clock (v_w); see the Verilog.
    process (clk) is
    begin
        if rising_edge(clk) then
            pay_q   <= pay_w;
            bb0_q   <= bb0;
            left0_q <= pay_w - resize(bb0, LW+1);
            fp1_q   <= fseq + 1;
        end if;
    end process;
    pay_a   <= pay_q when PIPE /= 0 else pay_w;
    bb0_a   <= bb0_q when PIPE /= 0 else bb0;
    left0_a <= left0_q when PIPE /= 0 else pay_w - resize(bb0, LW+1);
    f_more  <= b2sl(fp1_q /= unsigned(prod)) when PIPE /= 0 else b2sl(fseq + 1 /= unsigned(prod));

    slot_off <= std_logic_vector(unsigned'(fseq(RL-1 downto 0) & to_unsigned(0, DESC_STRIDE_LOG2)));
    rq_addr  <= ring_base or std_logic_vector(resize(unsigned(slot_off), 32)) when rq_desc = '1' else
                std_logic_vector(p_addr) & "00";
    rq_len   <= x"01" when rq_desc = '1' else std_logic_vector(resize(p_bb, 8) - 1);

    slot_free <= not sf(to_integer(ws(SIDW-1 downto 0)));
    t_have    <= b2sl(fseq /= unsigned(prod)) when RING /= 0 else d_pend;
    take      <= not halt_new and run and slot_free and t_have;

    r_err     <= r_resp(1);
    -- R beats: payload or descriptor (FA: by the oldest queued request)
    kq_desc   <= kq_d(to_integer(kq_rp));
    kq_last   <= kq_l(to_integer(kq_rp));
    pay_beat  <= r_beat and not kq_desc when FA /= 0 else r_beat and b2sl(rst_q = R_PAY);
    desc_beat <= r_beat and kq_desc when FA /= 0 else r_beat and b2sl(rst_q = R_DESC);
    -- The wrap bit distinguishes full from empty. The three pointers
    -- move as the last burst is requested, its data returns, and the
    -- packet leaves the stream, respectively.
    packet_slots_in_use <= ws - rs;
    -- FA: slot ws is free to admit into.
    slot_ok <= (not packet_slots_in_use(SPW-1) and packed_room) when PACKED /= 0 else
               (not sf(to_integer(ws(SIDW-1 downto 0))) and not fp(to_integer(ws(SIDW-1 downto 0)))
                and packed_room);

    process (all) is
    begin
        rf      <= '0';
        rf_cls  <= v_cls_q;
        rf_seq  <= aseq;
        rf_resp <= "00";
        if desc_beat = '1' and r_err = '1' and a_bad = '0' then
            rf      <= '1';
            rf_cls  <= AXDZ_LITE_ERRCLASS_AXI_RD_DESC;
            rf_seq  <= aseq + u1(b2sl(FA /= 0) and d_drop);   -- a dropped fetch: fseq was rolled back
            rf_resp <= r_resp;
        elsif pay_beat = '1' and r_err = '1' and p_bad = '0' then
            rf      <= '1';
            rf_cls  <= AXDZ_LITE_ERRCLASS_AXI_RD_PAYLOAD;
            if PACKED /= 0 then
                rf_seq <= packed_fill_seq;
            elsif FA /= 0 then
                rf_seq <= s_seq(to_integer(wb(SIDW-1 downto 0)));
            else
                rf_seq <= p_seq;
            end if;
            rf_resp <= r_resp;
        elsif rst_q = R_VAL and v_w = '1' and halt = '0' and run = '1' and v_bad_q = '1' then
            rf      <= '1';
        end if;
    end process;

    -- new work stops on a fault of this clock too (wr_err: streamer below)
    halt_new <= halt or wr_err or rf;
    p_first  <= p_nreq when PIPE /= 0 else b2sl(p_idx = 0);   -- not admitted yet
    p_dry    <= b2sl(p_out = 0);                              -- PIPE: no payload burst in flight

    -- packet buffer
    buf_we <= pay_beat;

    g_pack_ram : if PACKED /= 0 generate
        constant CAPACITY       : unsigned(AW downto 0) := shift_left(to_unsigned(1, AW+1), AW);
        constant MAX_READ_WORDS : integer := minimum(MAXW, MAX_BURST);
        constant USED_LIMIT     : unsigned(AW downto 0) :=
            CAPACITY - to_unsigned(MAX_READ_WORDS mod 2**(AW+1), AW+1);
        constant BB_HI          : integer := minimum(AW, BL);
        signal fill_addr            : unsigned(AW-1 downto 0);
        signal reserve_end, released : unsigned(AW downto 0);
        signal used_words, burst_words : unsigned(AW downto 0);
        signal fill_seq, send_seq   : unsigned(15 downto 0);
    begin
        -- Reserve each accepted read burst. The next packet can start
        -- filling while the streamer releases words of older packets.
        used_words  <= reserve_end - released;
        burst_words <= resize(p_bb(BB_HI downto 0), AW+1);
        packed_fill_seq <= fill_seq;
        packed_send_seq <= send_seq;
        packed_room <= b2sl(used_words <= USED_LIMIT);
        buf_wa <= fill_addr;
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' or ch_rst = '1' then
                    fill_addr   <= (others => '0');
                    reserve_end <= (others => '0');
                    released    <= (others => '0');
                    fill_seq    <= (others => '0');
                    send_seq    <= (others => '0');
                else
                    if pay_beat = '1' then
                        fill_addr <= fill_addr + 1;
                    end if;
                    if hs = '1' then
                        released <= released + 1;
                    end if;
                    if rq_ack = '1' and rq_desc = '0' then
                        reserve_end <= reserve_end + burst_words;
                    end if;
                    if pay_beat = '1' and r_last = '1' and kq_last = '1' then
                        fill_seq <= fill_seq + 1;
                    end if;
                    if hs = '1' and last_b = '1' then
                        send_seq <= send_seq + 1;
                    end if;
                end if;
            end if;
        end process;
        -- pragma translate_off
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '1' and ch_rst = '0' then
                    assert not (used_words > CAPACITY)   -- silent on unknowns, as the Verilog
                        report "lite_tx: packed RAM reservation exceeds capacity" severity error;
                    -- Packed readiness uses pointer distance. An abandoned
                    -- packet can advance wb only while the streamer is halted.
                    assert not (pay_beat = '1' and r_last = '1' and kq_last = '1' and
                                (p_bad = '1' or r_err = '1') and halt_new = '0')
                        report "lite_tx: abandoned packed packet did not halt TX" severity error;
                end if;
            end if;
        end process;
        -- pragma translate_on
    end generate g_pack_ram;
    g_wa2 : if PACKED = 0 and SW /= 0 generate
        packed_room     <= '1';
        packed_fill_seq <= (others => '0');
        packed_send_seq <= (others => '0');
        buf_wa <= wb(0) & p_idx when FA /= 0 else ws(0) & p_idx;
    end generate g_wa2;
    g_wa1 : if PACKED = 0 and SW = 0 generate
        packed_room     <= '1';
        packed_fill_seq <= (others => '0');
        packed_send_seq <= (others => '0');
        buf_wa <= p_idx;
    end generate g_wa1;

    process (clk) is
    begin
        if rising_edge(clk) then
            if buf_we = '1' then
                buf_mem(to_integer(buf_wa)) <= r_data;
            end if;
            if buf_re = '1' then
                buf_q <= buf_mem(to_integer(buf_ra));
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Streamer
    -- ------------------------------------------------------------------
    s_ctl_rs <= s_ctl(to_integer(rs(SIDW-1 downto 0)));

    rp_room <= b2sl(rp_cnt /= QN) when RQP /= 0 else '1';
    rp_dry  <= b2sl(rp_cnt = 0) when RQP /= 0 else '1';

    send <= b2sl(st = S_SEND);
    hs   <= send and m_axis_tready;
    m_axis_tvalid <= send;
    m_axis_tlast  <= last_b;

    g_byte_stream : if ST_BYTES_LOG2 = 0 generate
        signal s_bi : unsigned(1 downto 0);
    begin
        last_b   <= b2sl(s_cnt = 1);
        word_end <= b2sl(s_bi = 3);
        with s_bi select m_axis_tdata <=
            buf_q(7 downto 0)   when "00",
            buf_q(15 downto 8)  when "01",
            buf_q(23 downto 16) when "10",
            buf_q(31 downto 24) when others;
        m_axis_tkeep <= "1";

        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' or ch_rst = '1' or prime = '1' then
                    s_bi <= "00";
                elsif hs = '1' then
                    s_bi <= s_bi + 1;
                end if;
            end if;
        end process;
    end generate g_byte_stream;
    g_word_stream : if ST_BYTES_LOG2 /= 0 generate
        signal remaining : unsigned(31 downto 0);
        signal tail      : unsigned(1 downto 0);
    begin
        remaining <= resize(s_cnt, 32);
        tail      <= remaining(1 downto 0);
        last_b    <= b2sl(remaining <= to_unsigned(STREAM_BYTES, 32));
        word_end  <= '1';
        m_axis_tdata <= buf_q;
        m_axis_tkeep <= x"F" when last_b = '0' or tail = 0 else
                        '0' & (tail(1) and tail(0)) & tail(1) & '1';
    end generate g_word_stream;

    res_off <= std_logic_vector(unsigned'(res_seq(RL-1 downto 0) & to_unsigned(0, DESC_STRIDE_LOG2)));
    wq_addr <= ring_base or std_logic_vector(resize(unsigned(res_off), 32)) or x"0000000C";
    w_valid <= b2sl(st = S_RES) and not w_sent;
    w_data  <= std_logic_vector(resize(res_len, 32));

    res_issued <= (not wq or wq_ack) and (w_sent or (w_valid and w_ready));
    slot_ready <= b2sl(wb /= rs) when PACKED /= 0 else sf(to_integer(rs(SIDW-1 downto 0)));
    slot_empty <= b2sl(wb = rs) when PACKED /= 0 else b2sl(unsigned(sf) = 0);
    prime <= slot_ready and not halt_new and rp_room and
             (b2sl(st = S_IDLE) or (b2sl(RQP /= 0 and st = S_RES) and res_issued));

    g_ra2 : if SW /= 0 generate
        s_base <= unsigned'(rs(0 downto 0) & to_unsigned(0, IW));
    end generate g_ra2;
    g_ra1 : if SW = 0 generate
        s_base <= (others => '0');
    end generate g_ra1;

    wr_err <= b2sl(RQP /= 0 or st = S_RES) and b_done and b_resp(1);

    process (all) is
    begin
        buf_re <= '0';
        if st = S_PRIME then
            buf_re <= '1';
        elsif hs = '1' and word_end = '1' and last_b = '0' then
            buf_re <= '1';
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Sequential
    -- ------------------------------------------------------------------
    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' or ch_rst = '1' then
                rst_q     <= R_IDLE;
                err       <= '0';
                fseq      <= (others => '0');
                d_pend    <= '0';
                a_addr    <= (others => '0');
                a_ctl     <= (others => '0');
                a_bad     <= '0';
                rq        <= '0';
                rq_desc   <= '0';
                p_addr    <= (others => '0');
                p_left    <= (others => '0');
                p_idx     <= (others => '0');
                p_bad     <= '0';
                p_seq     <= (others => '0');
                p_ctl     <= (others => '0');
                p_bb      <= (others => '0');
                p_out     <= (others => '0');
                p_nreq    <= '0';
                a_v       <= '0';
                d_out     <= '0';
                d_drop    <= '0';
                fp        <= (others => '0');
                wb        <= (others => '0');
                kq_d      <= (others => '0');
                kq_l      <= (others => '0');
                kq_wp     <= (others => '0');
                kq_rp     <= (others => '0');
                kq_cnt    <= (others => '0');
                v_w       <= '0';
                ws        <= (others => '0');
                sf        <= (others => '0');
                st        <= S_IDLE;
                rs        <= (others => '0');
                s_cnt     <= (others => '0');
                buf_ra    <= (others => '0');
                res_len   <= (others => '0');
                res_seq   <= (others => '0');
                res_force <= '0';
                wq        <= '0';
                w_sent    <= '0';
                rp_force  <= (others => '0');
                rp_wp     <= (others => '0');
                rp_rp     <= (others => '0');
                rp_cnt    <= (others => '0');
                rp_fail   <= '0';
                cpl       <= '0';
                cpl_force <= '0';
                cpl_bytes <= (others => '0');
                flt       <= '0';
                flt_cls   <= (others => '0');
                flt_seq   <= (others => '0');
                flt_resp  <= (others => '0');
            else
                cpl <= '0';
                flt <= '0';

                if RING = 0 and d_sub = '1' then
                    d_pend <= '1';
                end if;

                -- reader. An if/elsif chain where the Verilog has a case: GHDL
                -- infers the s_ctl / s_seq RAMs only from writes outside a
                -- case, and as RAMs they pair with the Verilog memories.
                if FA /= 0 then
                    if rst_q = R_IDLE then
                        if rq_ack = '1' then
                            rq      <= '0';                  -- the descriptor fetch is taken
                            rq_desc <= '0';
                        end if;
                        if a_v = '1' then
                            rst_q <= R_VAL;
                        elsif rq = '0' and d_out = '0' and halt_new = '0' and run = '1'
                              and fseq /= unsigned(prod) then
                            rq      <= '1';
                            rq_desc <= '1';
                            a_bad   <= '0';
                            d_out   <= '1';
                        end if;
                    elsif rst_q = R_VAL then
                        v_w <= not v_w;
                        if v_w = '0' then
                            null;                            -- verdict settles into v_bad_q
                        elsif halt_new = '1' or run = '0' then
                            a_v   <= '0';                    -- discarded (fetched again) or faulted
                            rst_q <= R_IDLE;
                        elsif slot_ok = '1' then
                            -- admission; the next descriptor is requested first, then the payload
                            p_addr <= unsigned(a_addr(31 downto 2));
                            p_seq  <= fseq;
                            p_ctl  <= v_ctl;
                            s_ctl(to_integer(ws(SIDW-1 downto 0))) <= v_ctl;
                            s_seq(to_integer(ws(SIDW-1 downto 0))) <= fseq;
                            fp(to_integer(ws(SIDW-1 downto 0)))    <= '1';
                            a_v    <= '0';
                            fseq   <= fseq + 1;
                            rq     <= '1';
                            rst_q  <= R_PAY;
                            if f_more = '1' then
                                rq_desc <= '1';
                                a_bad   <= '0';
                                d_out   <= '1';
                                p_left  <= pay_a;
                            else
                                p_bb    <= bb0_a;
                                p_left  <= left0_a;
                            end if;
                        end if;
                    elsif rst_q = R_PAY then
                        if rq_ack = '1' then
                            if rq_desc = '1' then
                                rq_desc <= '0';
                                if halt_new = '1' then
                                    rq    <= '0';            -- abandoned
                                    rst_q <= R_IDLE;
                                elsif run = '0' then
                                    -- STOP before the first payload request: not admitted after
                                    -- all; it stays pending and the fetched-ahead one is dropped
                                    rq     <= '0';
                                    fseq   <= fseq - 1;
                                    fp(to_integer(ws(SIDW-1 downto 0))) <= '0';
                                    d_drop <= '1';
                                    rst_q  <= R_IDLE;
                                else
                                    p_bb   <= bb;            -- the first payload burst follows
                                    p_left <= p_left - resize(bb, LW+1);
                                end if;
                            else
                                rq     <= '0';
                                p_addr <= p_addr + resize(p_bb, 30);
                                if p_left = 0 then
                                    if SW /= 0 then
                                        ws <= ws + 1;
                                    end if;
                                    rst_q <= R_IDLE;
                                end if;
                            end if;
                        elsif rq = '0' then
                            if halt_new = '1' then
                                rst_q <= R_IDLE;             -- abandoned
                            elsif packed_room = '1' then
                                rq     <= '1';
                                p_bb   <= bb;
                                p_left <= p_left - resize(bb, LW+1);
                            end if;
                        end if;
                    else
                        rst_q <= R_IDLE;
                    end if;
                else
                    if rst_q = R_IDLE then
                        if take = '1' then
                            if RING /= 0 then
                                rq      <= '1';
                                rq_desc <= '1';
                                a_bad   <= '0';
                                rst_q   <= R_DESC;
                            else
                                a_addr  <= d_addr;
                                if TU /= 0 then
                                    a_ctl <= "0000000000000" & d_len_rsv & d_tlast_tuser & d_len;
                                else
                                    a_ctl <= "00000000000000" & d_len_rsv & d_len;
                                end if;
                                rst_q   <= R_VAL;
                            end if;
                        end if;
                    elsif rst_q = R_DESC then
                        if rq_ack = '1' then
                            rq <= '0';
                        end if;
                        if desc_beat = '1' then
                            if r_err = '1' then
                                a_bad <= '1';
                            end if;
                            if r_last = '1' then
                                a_ctl   <= r_data;
                                rq_desc <= '0';
                                if (a_bad or r_err) = '1' then
                                    rst_q <= R_IDLE;
                                else
                                    rst_q <= R_VAL;
                                end if;
                            else
                                a_addr <= r_data;
                            end if;
                        end if;
                    elsif rst_q = R_VAL then
                        v_w <= not v_w;
                        if v_w = '0' then
                            null;                            -- verdict settles into v_bad_q
                        elsif halt = '1' or run = '0' or rf = '1' then
                            rst_q <= R_IDLE;                 -- discarded or faulted
                        else
                            -- admitted when the first payload burst is requested
                            p_addr <= unsigned(a_addr(31 downto 2));
                            p_left <= pay_a;
                            p_idx  <= (others => '0');
                            p_bad  <= '0';
                            p_seq  <= aseq;
                            p_ctl  <= v_ctl;
                            p_nreq <= '1';
                            rst_q  <= R_PAY;
                            if PIPE /= 0 and wr_err = '0' then
                                -- admission: the first burst is requested now (R_PAY's
                                -- first request, a clock early)
                                if RING /= 0 then
                                    fseq <= fseq + 1;
                                else
                                    d_pend <= '0';
                                end if;
                                rq     <= '1';
                                p_nreq <= '0';
                                p_bb   <= bb0_a;
                                p_left <= left0_a;
                            end if;
                        end if;
                    elsif rst_q = R_PAY then
                        if PIPE = 0 then
                            if rq = '0' and p_bb = 0 then
                                -- between bursts: request the next one or finish
                                if (p_bad or halt_new) = '1' then
                                    rst_q <= R_IDLE;         -- abandoned
                                elsif p_left = 0 then
                                    sf(to_integer(ws(SIDW-1 downto 0)))    <= '1';
                                    s_ctl(to_integer(ws(SIDW-1 downto 0))) <= p_ctl;
                                    s_seq(to_integer(ws(SIDW-1 downto 0))) <= p_seq;
                                    if SW /= 0 then
                                        ws <= ws + 1;
                                    end if;
                                    rst_q <= R_IDLE;
                                elsif p_first = '1' and run = '0' then
                                    rst_q <= R_IDLE;         -- STOP before admission: stays pending
                                else
                                    if p_first = '1' then    -- admission
                                        if RING /= 0 then
                                            fseq <= fseq + 1;
                                        else
                                            d_pend <= '0';
                                        end if;
                                    end if;
                                    rq     <= '1';
                                    p_bb   <= bb;
                                    p_left <= p_left - resize(bb, LW+1);
                                end if;
                            else
                                if rq_ack = '1' then
                                    rq     <= '0';
                                    p_addr <= p_addr + resize(p_bb, 30);
                                end if;
                                if r_beat = '1' then
                                    p_idx <= p_idx + 1;
                                    if r_err = '1' then
                                        p_bad <= '1';
                                    end if;
                                    if r_last = '1' then
                                        p_bb <= (others => '0');
                                    end if;
                                end if;
                            end if;
                        else
                            if rq = '0' then
                                -- between requests: request the next one or finish
                                if (p_bad or halt_new) = '1' then
                                    if p_dry = '1' then
                                        rst_q <= R_IDLE;     -- abandoned
                                    end if;
                                elsif p_left = 0 then
                                    if p_dry = '1' then
                                        sf(to_integer(ws(SIDW-1 downto 0)))    <= '1';
                                        s_ctl(to_integer(ws(SIDW-1 downto 0))) <= p_ctl;
                                        s_seq(to_integer(ws(SIDW-1 downto 0))) <= p_seq;
                                        if SW /= 0 then
                                            ws <= ws + 1;
                                        end if;
                                        rst_q <= R_IDLE;
                                    end if;
                                elsif p_first = '1' and run = '0' then
                                    rst_q <= R_IDLE;         -- STOP before admission: stays pending
                                else
                                    if p_first = '1' then    -- admission
                                        if RING /= 0 then
                                            fseq <= fseq + 1;
                                        else
                                            d_pend <= '0';
                                        end if;
                                    end if;
                                    rq     <= '1';
                                    p_nreq <= '0';
                                    p_bb   <= bb;
                                    p_left <= p_left - resize(bb, LW+1);
                                end if;
                            end if;
                            -- beats are counted below
                            if rq_ack = '1' then
                                rq     <= '0';
                                p_addr <= p_addr + resize(p_bb, 30);
                            end if;
                        end if;
                    else
                        rst_q <= R_IDLE;
                    end if;
                end if;

                -- PIPE: payload beats
                if PIPE /= 0 then
                    if pay_beat = '1' then
                        p_idx <= p_idx + 1;
                        if r_err = '1' then
                            p_bad <= '1';
                        end if;
                    end if;
                    if FA = 0 then
                        p_out <= p_out + u1(rq_ack and not rq_desc) - u1(pay_beat and r_last);
                    end if;
                end if;
                -- FA: requests queued at their ack, retired at their last beat
                if FA /= 0 then
                    if rq_ack = '1' then
                        kq_d(to_integer(kq_wp)) <= rq_desc;
                        kq_l(to_integer(kq_wp)) <= b2sl(p_left = 0);
                        kq_wp <= kq_wp + 1;
                    end if;
                    if (r_beat and r_last) = '1' then
                        kq_rp <= kq_rp + 1;
                    end if;
                    kq_cnt <= kq_cnt + u1(rq_ack) - u1(r_beat and r_last);
                    if desc_beat = '1' then
                        if r_err = '1' then
                            a_bad <= '1';
                        end if;
                        if r_last = '1' then
                            a_ctl  <= r_data;
                            d_out  <= '0';
                            d_drop <= '0';
                            if a_bad = '0' and r_err = '0' and d_drop = '0' then
                                a_v <= '1';                      -- a failed fetch faults (rf)
                            end if;
                        else
                            a_addr <= r_data;
                        end if;
                    end if;
                    -- a packet's last beat: its slot is full, or abandoned
                    if (pay_beat and r_last and kq_last) = '1' then
                        fp(to_integer(wb(SIDW-1 downto 0))) <= '0';
                        if p_bad = '0' and r_err = '0' and halt_new = '0' then
                            sf(to_integer(wb(SIDW-1 downto 0))) <= '1';
                        end if;
                        if SW /= 0 then
                            wb <= wb + 1;
                        end if;
                        p_idx <= (others => '0');
                        p_bad <= '0';
                    end if;
                end if;

                -- streamer
                case st is
                    when S_IDLE =>
                        null;
                    when S_PRIME =>
                        buf_ra <= buf_ra + 1;
                        if halt_new = '1' then
                            st <= S_IDLE;
                        else
                            st <= S_SEND;
                        end if;
                    when S_SEND =>
                        if hs = '1' then
                            s_cnt <= s_cnt - to_unsigned(STREAM_BYTES mod 2**LB, LB);
                            if buf_re = '1' then
                                buf_ra <= buf_ra + 1;
                            end if;
                            if last_b = '1' then
                                sf(to_integer(rs(SIDW-1 downto 0))) <= '0';
                                if SW /= 0 then
                                    rs <= rs + 1;
                                end if;
                                res_len <= unsigned(s_ctl_rs(LB-1 downto 0));
                                if PACKED /= 0 then
                                    res_seq <= packed_send_seq;
                                else
                                    res_seq <= s_seq(to_integer(rs(SIDW-1 downto 0)));
                                end if;
                                res_force <= s_ctl_rs(LB);
                                if RING = 0 then
                                    cpl       <= not halt_new;
                                    cpl_force <= s_ctl_rs(LB);
                                    cpl_bytes <= std_logic_vector(resize(
                                        unsigned(s_ctl_rs(LB-1 downto 0)), 16));
                                    st        <= S_IDLE;
                                elsif halt_new = '1' then
                                    st <= S_IDLE;                -- no RESULT after a fault
                                else
                                    wq     <= '1';
                                    w_sent <= '0';
                                    st     <= S_RES;
                                    if RQP /= 0 then
                                        rp_force(to_integer(rp_wp)) <= s_ctl_rs(LB);
                                        rp_wp <= rp_wp + 1;
                                    end if;
                                end if;
                            end if;
                        end if;
                    when S_RES =>
                        if RQP /= 0 then
                            -- offered: the response is taken below
                            if wq_ack = '1' then
                                wq <= '0';
                            end if;
                            if (w_valid and w_ready) = '1' then
                                w_sent <= '1';
                            end if;
                            if res_issued = '1' then
                                st <= S_IDLE;
                            end if;
                        elsif b_done = '1' then
                            st <= S_IDLE;
                            if b_resp(1) = '0' then
                                cpl       <= '1';
                                cpl_force <= res_force;
                                cpl_bytes <= std_logic_vector(resize(res_len, 16));
                            end if;
                        else
                            if wq_ack = '1' then
                                wq <= '0';
                            end if;
                            if (w_valid and w_ready) = '1' then
                                w_sent <= '1';
                            end if;
                        end if;
                    when others =>
                        st <= S_IDLE;
                end case;
                if prime = '1' then
                    if PACKED = 0 then
                        buf_ra <= s_base;
                    end if;
                    s_cnt <= unsigned(s_ctl_rs(LB-1 downto 0));
                    st    <= S_PRIME;
                end if;
                if RQP /= 0 then
                    rp_cnt <= rp_cnt + u1(b2sl(st = S_SEND) and hs and last_b and not halt_new)
                                     - u1(b_done);
                    if b_done = '1' then
                        rp_rp <= rp_rp + 1;
                        if b_resp(1) = '1' then
                            rp_fail <= '1';
                        elsif rp_fail = '0' then
                            cpl       <= '1';
                            cpl_force <= rp_force(to_integer(rp_rp));
                        end if;
                    end if;
                end if;

                -- faults: the write response wins
                if wr_err = '1' then
                    err      <= '1';
                    flt      <= not halt;
                    flt_cls  <= AXDZ_LITE_ERRCLASS_AXI_WR_RESULT;
                    if RQP /= 0 then
                        flt_seq <= std_logic_vector(unsigned(done_seq) + u1(cpl));   -- cpl: DONE advances next clock
                    else
                        flt_seq <= std_logic_vector(res_seq);
                    end if;
                    flt_resp <= b_resp;
                elsif rf = '1' then
                    err      <= '1';
                    flt      <= not halt;
                    flt_cls  <= rf_cls;
                    flt_seq  <= std_logic_vector(rf_seq);
                    flt_resp <= rf_resp;
                end if;
            end if;
        end if;
    end process;

    rd_fa_idle   <= b2sl(kq_cnt = 0 and rq = '0' and a_v = '0') when FA /= 0 else '1';
    rd_idle      <= b2sl(rst_q = R_IDLE) and rd_fa_idle;
    stream_quiet <= b2sl(st /= S_SEND and st /= S_PRIME);
    mem_quiet    <= rd_idle and b2sl(st /= S_RES) and rp_dry and
                    (halt or (slot_empty and b2sl(st = S_IDLE)));
    quiet        <= rd_idle and slot_empty and b2sl(st = S_IDLE) and rp_dry;

    -- pragma translate_off
    -- PIPE admission: R_VAL is entered with v_w low, and on its second
    -- clock the values registered on the first equal the live ones
    process (clk) is
    begin
        if rising_edge(clk) then
            -- a difference counts only where a bit definitely differs: the
            -- Verilog's != is X on unknown bits, and its $error stays silent
            assert not (rst_n = '1' and (or (rst_q xor R_VAL)) = '1' and v_w = '1')
                report "lite_tx: v_w set outside R_VAL" severity error;
            assert not (rst_n = '1' and PIPE /= 0 and rst_q = R_VAL and v_w = '1' and
                        ((or std_logic_vector(pay_q xor pay_w)) = '1' or
                         (or std_logic_vector(bb0_q xor bb0)) = '1' or
                         (or std_logic_vector(left0_q xor (pay_w - resize(bb0, LW+1)))) = '1' or
                         (or std_logic_vector(fp1_q xor (fseq + 1))) = '1'))
                report "lite_tx: admission values moved during R_VAL" severity error;
        end if;
    end process;
    -- pragma translate_on

    -- TX_USER: the TLAST_TUSER flag of the packet being sent, taken with its
    -- length at prime; TUSER on its TLAST beat only. Without TX_USER the
    -- output is tied low and nothing else is built.
    g_tuser : if TU /= 0 generate
        signal s_user : std_logic;
    begin
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' or ch_rst = '1' then
                    s_user <= '0';
                elsif prime = '1' then
                    s_user <= s_ctl_rs(CW-1);
                end if;
            end if;
        end process;
        m_axis_tuser <= send and last_b and s_user;
    end generate g_tuser;
    g_no_tuser : if TU = 0 generate
        m_axis_tuser <= '0';
    end generate g_no_tuser;

end architecture rtl;
