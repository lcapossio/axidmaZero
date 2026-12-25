-- axidmaZero - lite channel registers and channel state machine
-- Author: Leonardo Capossio - bard0 design - hello@bard0.com
-- Copyright (c) 2026 Leonardo Capossio
-- SPDX-License-Identifier: Apache-2.0
--
-- VHDL-2008 translation of rtl/axidmaz_lite_chan.v, which stays the
-- reference; tests/vhdl proves the two equivalent. Same ports, generics,
-- register names and generate labels. See the Verilog for the design notes.
--
-- One per lite channel (docs/abi_lite.md sections 6, 7, 9, 10, 13): the
-- channel registers, the state machine, the completion sequence DONE, the
-- interrupt causes with count/age moderation, and the first-fault record.
-- rd_data is combinational from rd_addr; a write takes effect at the edge
-- with wr_en. Reset is synchronous, active low. The Verilog's simulation-only
-- invariant checks (`ifndef SYNTHESIS) are translated as asserts between
-- translate_off and translate_on.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.axidmaz_pkg.all;
use work.axidmazero_lite_pkg.all;

entity axidmaz_lite_chan is
    generic (
        IS_RX            : integer := 0;
        RING             : integer := 1;     -- DESCRIPTOR_RING
        RING_LOG2        : integer := 8;
        DESC_STRIDE_LOG2 : integer := 6;
        RX_DROP          : integer := 0;
        TX_USER          : integer := 0;     -- TX: LEN.TLAST_TUSER is built
        ADDR_BITS        : integer := 32     -- above 32: ADDR_HI holds bits ADDR_BITS-1:32
    );
    port (
        clk           : in  std_logic;
        rst_n         : in  std_logic;

        -- register port
        wr_en         : in  std_logic;
        wr_addr       : in  std_logic_vector(5 downto 0);
        wr_data       : in  std_logic_vector(31 downto 0);
        wr_strb       : in  std_logic_vector(3 downto 0);
        cmd_rst       : in  std_logic;       -- this wr_en is a full-strobe RESET to CMD
        rd_addr       : in  std_logic_vector(5 downto 0);
        rd_data       : out std_logic_vector(31 downto 0);

        tick          : in  std_logic;       -- 1 us strobe

        -- to the engine
        run           : out std_logic;       -- RUNNING
        flt_st        : out std_logic;       -- FAULT, or SEQ_ILLEGAL being taken
        ch_rst        : out std_logic;       -- accepted RESET (one clock)
        ring_base     : out std_logic_vector(31 downto 0);
        addr_hi       : out std_logic_vector(sel_int(ADDR_BITS > 32, ADDR_BITS - 33, 0) downto 0);  -- ADDR_HI (0 when ADDR_BITS = 32)
        prod          : out std_logic_vector(15 downto 0);
        cfg_drop      : out std_logic;       -- RX: CFG.DROP_NORES, outside DISABLED and FAULT
        done_seq      : out std_logic_vector(15 downto 0);  -- DONE
        d_sub         : out std_logic;       -- direct: transfer submitted
        d_addr        : out std_logic_vector(31 downto 0);
        d_len         : out std_logic_vector(16 downto 0);  -- {FORCE_IRQ, LEN}
        d_len_rsv     : out std_logic;       -- reserved LEN bits were set
        d_tlast_tuser : out std_logic;       -- TX with TX_USER: LEN.TLAST_TUSER

        -- from the engine
        cpl           : in  std_logic;       -- an entry completed
        cpl_force     : in  std_logic;       -- ... with FORCE_IRQ
        cpl_bytes     : in  std_logic_vector(15 downto 0);  -- direct result
        cpl_bad       : in  std_logic;
        cpl_trunc     : in  std_logic;
        cpl_abort     : in  std_logic;
        flt           : in  std_logic;       -- fatal error
        flt_cls       : in  std_logic_vector(7 downto 0);
        flt_seq_v     : in  std_logic;
        flt_seq       : in  std_logic_vector(15 downto 0);
        flt_resp      : in  std_logic_vector(1 downto 0);
        quiet         : in  std_logic;       -- nothing admitted left, MEM_QUIET, TX at a packet boundary
        mem_quiet     : in  std_logic;
        stream_quiet  : in  std_logic;
        resync        : in  std_logic;
        nores         : in  std_logic;       -- RX: a starvation episode started
        drop_inc      : in  std_logic;       -- RX: a packet dropped for want of a submission

        pending       : out std_logic;       -- IRQ_STATUS & IRQ_MASK != 0
        is_fault      : out std_logic;
        is_disabled   : out std_logic
    );
end entity axidmaz_lite_chan;

architecture rtl of axidmaz_lite_chan is

    constant S_DIS  : std_logic_vector(2 downto 0) := AXDZ_LITE_QSTATE_DISABLED(2 downto 0);
    constant S_CFG  : std_logic_vector(2 downto 0) := AXDZ_LITE_QSTATE_CONFIGURED(2 downto 0);
    constant S_RUN  : std_logic_vector(2 downto 0) := AXDZ_LITE_QSTATE_RUNNING(2 downto 0);
    constant S_STOP : std_logic_vector(2 downto 0) := AXDZ_LITE_QSTATE_STOPPING(2 downto 0);
    constant S_QUI  : std_logic_vector(2 downto 0) := AXDZ_LITE_QSTATE_QUIESCENT(2 downto 0);
    constant S_FLT  : std_logic_vector(2 downto 0) := AXDZ_LITE_QSTATE_FAULT(2 downto 0);

    -- 1 << (RING ? RING_LOG2 : 4), 17 bits
    function entries_f return unsigned is
    begin
        if RING /= 0 then
            return shift_left(to_unsigned(1, 17), RING_LOG2);
        end if;
        return shift_left(to_unsigned(1, 17), 4);
    end function;

    constant ENTRIES  : unsigned(16 downto 0) := entries_f;
    constant IS_RX_B  : boolean := IS_RX /= 0;
    constant RING_B   : boolean := RING /= 0;
    constant HAS_DROP : boolean := (IS_RX /= 0) and (RX_DROP /= 0);
    constant HAS_TXU  : boolean := (IS_RX = 0) and (TX_USER /= 0);

    signal state     : std_logic_vector(2 downto 0);
    signal ahi_rd    : std_logic_vector(31 downto 0);  -- ADDR_HI read value
    signal done      : unsigned(15 downto 0);
    signal irq_st, irq_mask : std_logic_vector(4 downto 0);
    signal coal      : std_logic_vector(15 downto 0);
    signal e_cls     : std_logic_vector(7 downto 0);
    signal e_resp    : std_logic_vector(1 downto 0);
    signal e_valid, e_seq_v : std_logic;
    signal e_seq     : std_logic_vector(15 downto 0);
    signal cfg_d     : std_logic;
    signal drops     : unsigned(31 downto 0);
    signal armed, timing : std_logic;
    signal m_n, m_t  : unsigned(7 downto 0);
    signal m_p1      : unsigned(7 downto 0);   -- m_t + 1, kept in step with m_t
    signal addr_r    : std_logic_vector(31 downto 0);  -- direct ADDR staging
    signal busy, d_valid : std_logic;
    signal r_bytes   : std_logic_vector(15 downto 0);
    signal r_bad, r_trunc, r_abort : std_logic;
    signal si_q      : std_logic;

    signal full, w_cmd, w_base, w_prod, w_ist, w_msk, w_arm, w_coal, w_cfg : std_logic;
    signal c_nop, c_conf, c_en, c_stop, c_rst : std_logic;
    signal cfg_ok    : std_logic;
    signal ok_conf, ok_en, ok_stop, rst_ok, ok_rst, bad_cmd : std_logic;
    signal sub_ok    : std_logic;
    signal adv, occ_w : unsigned(15 downto 0);
    signal prod_legal, w_sub, bad_sub, seq_illegal, len_ok : std_logic;
    signal live, take_flt : std_logic;
    signal done_nx   : unsigned(15 downto 0);
    signal arm_bad, arm_ok, arm_now : std_logic;
    signal n_inc     : std_logic;
    signal n_p, n_nx : unsigned(7 downto 0);
    signal t_inc     : std_logic;
    signal t_nx      : unsigned(7 downto 0);
    signal th_w, th_r : unsigned(7 downto 0);
    signal n_ge_r, n_ge_w, t_ge_r, t_ge_w, n_ge, t_ge : std_logic;
    signal mod_fire, c_complete : std_logic;
    signal set       : std_logic_vector(4 downto 0);
    signal r_cls, st_rcls, st_ecls : std_logic_vector(7 downto 0);
    signal status_w  : std_logic_vector(31 downto 0);

    function cmd_word(q : std_logic_vector(3 downto 0)) return std_logic_vector is
    begin
        return x"0000000" & q;
    end function;

begin

    assert not (ADDR_BITS < 32 or ADDR_BITS > AXDZ_LITE_ADDR_BITS_MAX)
        report "ADDR_BITS must be 32 to 64" severity failure;
    assert not (RING /= 0 and (RING_LOG2 < AXDZ_LITE_RING_LOG2_MIN or RING_LOG2 > AXDZ_LITE_RING_LOG2_MAX))
        report "RING_LOG2 out of the lite ring range" severity failure;
    -- the PROD legality check below relies on 2 * ENTRIES < 2^16 (the
    -- 16-bit PROD and DONE): a full ring plus an advance of ENTRIES must
    -- not wrap back into range
    assert not (RING /= 0 and RING_LOG2 > 14)
        report "RING_LOG2 above 14 breaks the 16-bit PROD legality check" severity failure;

    done_seq    <= std_logic_vector(done);
    run         <= b2sl(state = S_RUN);
    cfg_drop    <= b2sl(HAS_DROP and cfg_d = '1' and state /= S_DIS and state /= S_FLT);
    pending     <= or (irq_st and irq_mask);
    is_fault    <= b2sl(state = S_FLT);
    is_disabled <= b2sl(state = S_DIS);

    full   <= b2sl(wr_strb = x"F");
    w_cmd  <= wr_en and full and b2sl(wr_addr = AXDZ_LITE_CREG_CMD(5 downto 0));
    w_base <= wr_en and b2sl(wr_addr = AXDZ_LITE_CREG_RING_BASE(5 downto 0));          -- = ADDR
    w_prod <= wr_en and full and b2sl(wr_addr = AXDZ_LITE_CREG_PROD(5 downto 0));      -- = LEN
    w_ist  <= wr_en and b2sl(wr_addr = AXDZ_LITE_CREG_IRQ_STATUS(5 downto 0));
    w_msk  <= wr_en and b2sl(wr_addr = AXDZ_LITE_CREG_IRQ_MASK(5 downto 0));
    w_arm  <= wr_en and full and b2sl(wr_addr = AXDZ_LITE_CREG_IRQ_ARM(5 downto 0));
    w_coal <= wr_en and b2sl(wr_addr = AXDZ_LITE_CREG_IRQ_COAL(5 downto 0));
    w_cfg  <= wr_en and b2sl(wr_addr = AXDZ_LITE_CREG_CFG(5 downto 0));

    -- commands
    c_nop  <= b2sl(wr_data = cmd_word(AXDZ_LITE_QCMD_NOP));
    c_conf <= b2sl(wr_data = cmd_word(AXDZ_LITE_QCMD_CONFIGURE));
    c_en   <= b2sl(wr_data = cmd_word(AXDZ_LITE_QCMD_ENABLE));
    c_stop <= b2sl(wr_data = cmd_word(AXDZ_LITE_QCMD_STOP));
    c_rst  <= b2sl(wr_data = cmd_word(AXDZ_LITE_QCMD_RESET));

    -- CONFIGURE: the ring base must be aligned to the ring span (an aligned
    -- ring cannot cross the end of the 32-bit space)
    g_base : if RING /= 0 generate
        -- declared here, not for the whole architecture: a direct build
        -- never evaluates the sum (the Verilog leaves its localparam unused)
        constant SPAN_LOG2 : integer := RING_LOG2 + DESC_STRIDE_LOG2;
    begin
        cfg_ok <= b2sl(unsigned(ring_base(SPAN_LOG2-1 downto 0)) = 0);
    end generate g_base;
    g_nobase : if RING = 0 generate
        cfg_ok <= '1';
    end generate g_nobase;

    ok_conf <= c_conf and b2sl(state = S_DIS) and cfg_ok;
    ok_en   <= c_en and b2sl(state = S_CFG or state = S_QUI);
    ok_stop <= c_stop and b2sl(state = S_RUN);
    rst_ok  <= b2sl(state = S_CFG or state = S_QUI or
                    (state = S_FLT and mem_quiet = '1' and (IS_RX_B or stream_quiet = '1')));
    ok_rst  <= c_rst and rst_ok;
    bad_cmd <= w_cmd and not (c_nop or ok_conf or ok_en or ok_stop or ok_rst);

    -- = w_cmd && ok_rst, with the command decode from the core's capture stage
    ch_rst <= cmd_rst and rst_ok;

    -- submissions: see the Verilog for the PROD legality argument (both
    -- subtractions mod 2^16, compared at 17 bits against ENTRIES)
    sub_ok      <= b2sl(state = S_CFG or state = S_RUN or state = S_QUI);
    adv         <= unsigned(wr_data(15 downto 0)) - unsigned(prod);
    occ_w       <= unsigned(wr_data(15 downto 0)) - done;
    prod_legal  <= b2sl(unsigned(wr_data(31 downto 16)) = 0 and ('0' & adv) <= ENTRIES
                        and ('0' & occ_w) <= ENTRIES);
    w_sub       <= w_prod and sub_ok;
    bad_sub     <= w_prod and (not sub_ok or (b2sl(not RING_B) and busy));
    seq_illegal <= b2sl(RING_B) and w_sub and not prod_legal;
    len_ok      <= b2sl(not RING_B) and w_sub and not busy;

    -- faults: SEQ_ILLEGAL is taken one clock late (si_q), when the engine's
    -- registered fault of the same clock arrives, so the engine fault wins
    live     <= b2sl(state = S_CFG or state = S_RUN or state = S_STOP or state = S_QUI);
    take_flt <= live and (flt or si_q);
    -- the engines halt on the clock SEQ_ILLEGAL is pending, not one later
    flt_st   <= b2sl(state = S_FLT) or si_q;

    -- completions and moderation
    done_nx <= done + u1(cpl);
    arm_bad <= w_arm and (or wr_data(31 downto 16));
    arm_ok  <= w_arm and not arm_bad;
    arm_now <= arm_ok and b2sl(unsigned(wr_data(15 downto 0)) = done_nx);
    n_inc   <= cpl and b2sl(m_n /= x"FF");
    n_p     <= m_n + 1;
    n_nx    <= n_p when n_inc = '1' else m_n;
    -- the increment comes from m_p1, so the t_ge compares see a mux, not
    -- an 8-bit increment
    t_inc   <= timing and tick and b2sl(m_t /= x"FF");
    t_nx    <= m_p1 when t_inc = '1' else m_t;
    -- Against the IRQ_COAL value of this clock, including a write on it.
    th_w    <= x"01" when unsigned(wr_data(7 downto 0)) = 0 else unsigned(wr_data(7 downto 0));
    th_r    <= x"01" when unsigned(coal(7 downto 0)) = 0 else unsigned(coal(7 downto 0));
    n_ge_r  <= b2sl(n_p >= th_r) when n_inc = '1' else b2sl(m_n >= th_r);
    n_ge_w  <= b2sl(n_p >= th_w) when n_inc = '1' else b2sl(m_n >= th_w);
    t_ge_r  <= b2sl(m_p1 >= unsigned(coal(15 downto 8))) when t_inc = '1'
               else b2sl(m_t >= unsigned(coal(15 downto 8)));
    t_ge_w  <= b2sl(m_p1 >= unsigned(wr_data(15 downto 8))) when t_inc = '1'
               else b2sl(m_t >= unsigned(wr_data(15 downto 8)));
    n_ge    <= n_ge_w when (w_coal and wr_strb(0)) = '1' else n_ge_r;
    t_ge    <= t_ge_w when (w_coal and wr_strb(1)) = '1' else t_ge_r;
    -- n_nx != 0: the count is not 0, or this clock's completion makes it 1
    mod_fire   <= armed and not arm_ok and (b2sl(m_n /= 0) or cpl) and
                  ((cpl and cpl_force) or n_ge or t_ge);
    c_complete <= mod_fire or (arm_ok and not arm_now);

    set <= (b2sl(IS_RX_B) and nores)
         & (b2sl(state = S_STOP) and quiet and not take_flt)
         & (bad_cmd or bad_sub or arm_bad or (w_cmd and c_conf and b2sl(state = S_DIS) and not cfg_ok))
         & take_flt
         & c_complete;

    -- Moderation counters, without a reset: they only matter while armed,
    -- and the only way to become armed is an accepted IRQ_ARM write, which
    -- sets them on the same clock. Kept off the channel reset's fanout.
    process (clk) is
    begin
        if rising_edge(clk) then
            if arm_ok = '1' then
                m_n  <= x"00";
                m_t  <= x"00";
                m_p1 <= x"01";
            elsif armed = '1' then
                m_n  <= n_nx;
                m_t  <= t_nx;
                m_p1 <= t_nx + 1;
            end if;
        end if;
    end process;

    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' or ch_rst = '1' then
                state     <= S_DIS;
                done      <= (others => '0');
                prod      <= (others => '0');
                irq_st    <= (others => '0');
                irq_mask  <= (others => '0');
                coal      <= AXDZ_LITE_CREG_IRQ_COAL_RESET_VALUE(15 downto 0);
                e_valid   <= '0';
                e_seq_v   <= '0';
                e_cls     <= (others => '0');
                e_resp    <= (others => '0');
                e_seq     <= (others => '0');
                ring_base <= (others => '0');
                cfg_d     <= '0';
                drops     <= (others => '0');
                armed     <= '0';
                timing    <= '0';
                addr_r    <= (others => '0');
                d_sub     <= '0';
                d_addr    <= (others => '0');
                d_len     <= (others => '0');
                d_len_rsv <= '0';
                busy      <= '0';
                d_valid   <= '0';
                r_bytes   <= (others => '0');
                r_bad     <= '0';
                r_trunc   <= '0';
                r_abort   <= '0';
                si_q      <= '0';
            else
                d_sub <= '0';
                si_q  <= seq_illegal;

                -- state
                if take_flt = '1' then
                    state <= S_FLT;
                elsif (w_cmd and ok_conf) = '1' then
                    state <= S_CFG;
                elsif (w_cmd and ok_en) = '1' then
                    state <= S_RUN;
                elsif (w_cmd and ok_stop) = '1' then
                    state <= S_STOP;
                elsif state = S_STOP and quiet = '1' then
                    state <= S_QUI;
                end if;

                if (take_flt and flt) = '1' then
                    e_valid <= '1';
                    e_seq_v <= flt_seq_v;
                    if flt_seq_v = '1' then
                        e_seq <= flt_seq;
                    else
                        e_seq <= (others => '0');
                    end if;
                    e_cls   <= flt_cls;
                    e_resp  <= flt_resp;
                elsif take_flt = '1' then
                    e_valid <= '1';
                    e_seq_v <= '0';
                    e_seq   <= (others => '0');
                    e_cls   <= AXDZ_LITE_ERRCLASS_SEQ_ILLEGAL;
                    e_resp  <= "00";
                end if;

                -- configuration (RWS: DISABLED only)
                if w_base = '1' and (not RING_B or state = S_DIS) then
                    for i in 0 to 3 loop
                        if wr_strb(i) = '1' then
                            if RING_B then
                                ring_base(8*i+7 downto 8*i) <= wr_data(8*i+7 downto 8*i);
                            else
                                addr_r(8*i+7 downto 8*i) <= wr_data(8*i+7 downto 8*i);
                            end if;
                        end if;
                    end loop;
                end if;
                if w_cfg = '1' and HAS_DROP and state = S_DIS and wr_strb(0) = '1' then
                    cfg_d <= wr_data(0);
                end if;

                -- submissions
                if RING_B and (w_sub and prod_legal) = '1' then
                    prod <= wr_data(15 downto 0);
                end if;
                if len_ok = '1' then
                    d_sub     <= '1';
                    d_addr    <= addr_r;
                    d_len     <= wr_data(16 downto 0);
                    -- reductions, so an unknown reserved bit gives X as in the Verilog
                    if HAS_TXU then
                        d_len_rsv <= or wr_data(31 downto 18);
                    else
                        d_len_rsv <= or wr_data(31 downto 17);
                    end if;
                    busy      <= '1';
                    d_valid   <= '0';
                    r_bytes   <= (others => '0');
                    r_bad     <= '0';
                    r_trunc   <= '0';
                    r_abort   <= '0';
                end if;

                -- completions
                done <= done_nx;
                if cpl = '1' and not RING_B then
                    busy    <= '0';
                    d_valid <= '1';
                    r_bytes <= cpl_bytes;
                    r_bad   <= cpl_bad;
                    r_trunc <= cpl_trunc;
                    r_abort <= cpl_abort;
                end if;
                if drop_inc = '1' and HAS_DROP and drops /= x"FFFFFFFF" then
                    drops <= drops + 1;
                end if;

                -- moderation
                if arm_ok = '1' then
                    armed  <= arm_now;
                    timing <= '0';
                elsif armed = '1' then
                    if cpl = '1' then
                        timing <= '1';
                    end if;
                    if mod_fire = '1' then
                        armed <= '0';
                    end if;
                end if;

                -- causes: a set wins over a W1C clear of the same clock
                if (w_ist and wr_strb(0)) = '1' then
                    irq_st <= (irq_st and not wr_data(4 downto 0)) or set;
                else
                    irq_st <= irq_st or set;
                end if;
                if (w_msk and wr_strb(0)) = '1' then
                    irq_mask <= wr_data(4 downto 0);
                end if;
                if w_coal = '1' then
                    if wr_strb(0) = '1' then
                        coal(7 downto 0) <= wr_data(7 downto 0);
                    end if;
                    if wr_strb(1) = '1' then
                        coal(15 downto 8) <= wr_data(15 downto 8);
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- read mux
    r_cls <= AXDZ_LITE_ERRCLASS_ABORTED   when r_abort = '1' else
             AXDZ_LITE_ERRCLASS_TRUNCATED when r_trunc = '1' else
             AXDZ_LITE_ERRCLASS_BAD_FRAME when r_bad = '1' else
             AXDZ_LITE_ERRCLASS_NONE;
    st_rcls  <= r_cls when (not RING_B and d_valid = '1') else x"00";
    st_ecls  <= e_cls when e_valid = '1' else x"00";
    status_w <= st_rcls
              & st_ecls
              & '0'
              & (b2sl(not RING_B) and d_valid and r_abort)
              & (b2sl(not RING_B) and d_valid and r_trunc)
              & (b2sl(not RING_B) and d_valid and r_bad)
              & (b2sl(not RING_B) and d_valid)
              & (b2sl(not RING_B) and busy)
              & (resync and b2sl(IS_RX_B))
              & irq_st(2)
              & armed & '0' & stream_quiet & mem_quiet & '0' & state;

    process (all) is
    begin
        if rd_addr = AXDZ_LITE_CREG_STATUS(5 downto 0) then
            rd_data <= status_w;
        elsif rd_addr = AXDZ_LITE_CREG_RING_BASE(5 downto 0) then
            if RING_B then
                rd_data <= ring_base;
            else
                rd_data <= addr_r;
            end if;
        elsif rd_addr = AXDZ_LITE_CREG_PROD(5 downto 0) then
            if RING_B then
                rd_data <= x"0000" & prod;
            elsif HAS_TXU then
                rd_data <= "00000000000000" & d_tlast_tuser & d_len;
            else
                rd_data <= "000000000000000" & d_len;
            end if;
        elsif rd_addr = AXDZ_LITE_CREG_DONE(5 downto 0) then
            rd_data <= x"0000" & std_logic_vector(done);
        elsif rd_addr = AXDZ_LITE_CREG_IRQ_STATUS(5 downto 0) then
            rd_data <= (31 downto 5 => '0') & irq_st;
        elsif rd_addr = AXDZ_LITE_CREG_IRQ_MASK(5 downto 0) then
            rd_data <= (31 downto 5 => '0') & irq_mask;
        elsif rd_addr = AXDZ_LITE_CREG_IRQ_COAL(5 downto 0) then
            rd_data <= x"0000" & coal;
        elsif rd_addr = AXDZ_LITE_CREG_ERROR_INFO(5 downto 0) then
            rd_data <= x"00" & e_cls & "000000" & e_resp & "000000" & e_seq_v & e_valid;
        elsif rd_addr = AXDZ_LITE_CREG_ERROR_SEQ(5 downto 0) then
            rd_data <= x"0000" & e_seq;
        elsif rd_addr = AXDZ_LITE_CREG_DROP_NORES(5 downto 0) then
            if HAS_DROP then
                rd_data <= std_logic_vector(drops);
            else
                rd_data <= (others => '0');
            end if;
        elsif rd_addr = AXDZ_LITE_CREG_CFG(5 downto 0) then
            rd_data <= (31 downto 1 => '0') & (b2sl(HAS_DROP) and cfg_d);
        elsif rd_addr = AXDZ_LITE_CREG_RESULT_BYTES(5 downto 0) then
            if RING_B then
                rd_data <= (others => '0');
            else
                rd_data <= x"0000" & r_bytes;
            end if;
        elsif rd_addr = AXDZ_LITE_CREG_ADDR_HI(5 downto 0) then
            rd_data <= ahi_rd;                 -- 0 without ADDR_HI
        else
            rd_data <= (others => '0');
        end if;
    end process;

    -- pragma translate_off
    -- invariants the timing restructure relies on
    b_inv : block is
        signal arm_seen : std_logic;       -- an accepted IRQ_ARM since rst_n
    begin
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' then
                    arm_seen <= '0';
                elsif arm_ok = '1' then
                    arm_seen <= '1';
                end if;
                if rst_n = '1' then
                    assert not (RING /= 0 and unsigned(prod) - done > ENTRIES(15 downto 0))
                        report "lite_chan: occupancy PROD - DONE above ENTRIES" severity error;
                    assert not (RING /= 0 and cpl = '1' and unsigned(prod) = done)
                        report "lite_chan: completion with an empty ring" severity error;
                    -- definite mismatches only: the Verilog's != is X on unknowns
                    assert (cmd_rst xor (w_cmd and c_rst)) /= '1'
                        report "lite_chan: cmd_rst disagrees with the CMD decode" severity error;
                    assert not (armed = '1' and arm_seen /= '1')
                        report "lite_chan: armed without an IRQ_ARM (moderation counters unset)"
                        severity error;
                    assert not (armed = '1' and (or std_logic_vector(m_p1 xor (m_t + 1))) = '1')
                        report "lite_chan: m_p1 is not m_t + 1" severity error;
                end if;
            end if;
        end process;
    end block b_inv;
    -- pragma translate_on

    -- ADDR_HI: RWS in both tiers, so the window cannot move under work the
    -- channel has admitted (DISABLED only; an accepted RESET clears it).
    -- Only bits below ADDR_BITS - 32 are built.
    g_addr_hi : if ADDR_BITS > 32 generate
        constant AMASK : std_logic_vector(31 downto 0) :=
            std_logic_vector(shift_right(to_unsigned(0, 32) - 1, 64 - ADDR_BITS));
        signal ahi   : std_logic_vector(31 downto 0);
        signal bm    : std_logic_vector(31 downto 0);
        signal w_ahi : std_logic;
    begin
        w_ahi <= wr_en and b2sl(wr_addr = AXDZ_LITE_CREG_ADDR_HI(5 downto 0));
        g_bm : for i in 0 to 3 generate
            bm(8*i+7 downto 8*i) <= (others => wr_strb(i));
        end generate g_bm;
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' or ch_rst = '1' then
                    ahi <= (others => '0');
                elsif w_ahi = '1' and state = S_DIS then
                    ahi <= ((ahi and not bm) or (wr_data and bm)) and AMASK;
                end if;
            end if;
        end process;
        addr_hi <= ahi(ADDR_BITS-33 downto 0);
        ahi_rd  <= ahi;
    end generate g_addr_hi;
    g_no_addr_hi : if ADDR_BITS <= 32 generate
        addr_hi <= (others => '0');
        ahi_rd  <= (others => '0');
    end generate g_no_addr_hi;

    -- LEN.TLAST_TUSER: a register only on a TX channel with TX_USER
    g_tlast_tuser : if HAS_TXU generate
        signal tlast_tuser_r : std_logic;
    begin
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' or ch_rst = '1' then
                    tlast_tuser_r <= '0';
                elsif len_ok = '1' then
                    tlast_tuser_r <= wr_data(17);
                end if;
            end if;
        end process;
        d_tlast_tuser <= tlast_tuser_r;
    end generate g_tlast_tuser;
    g_no_tlast_tuser : if not HAS_TXU generate
        d_tlast_tuser <= '0';
    end generate g_no_tlast_tuser;

end architecture rtl;
