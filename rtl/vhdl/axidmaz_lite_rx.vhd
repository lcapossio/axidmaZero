-- axidmaZero - lite RX engine
-- Author: Leonardo Capossio - bard0 design - hello@bard0.com
-- Copyright (c) 2026 Leonardo Capossio
-- SPDX-License-Identifier: Apache-2.0
--
-- VHDL-2008 translation of rtl/axidmaz_lite_rx.v, which stays the
-- reference; tests/vhdl proves the two equivalent. Same ports, generics,
-- register and memory names and generate labels. See the Verilog for the
-- design notes.
--
-- 8- or 32-bit AXI4-Stream to memory, cut-through (docs/abi_lite.md sections
-- 8 to 10, 12 and 13): a prepared submission (ring descriptor or direct
-- snapshot), capture into a FIFO of RX_FIFO_WORDS words, and a writer that
-- issues INCR bursts and, in the ring tier, the RESULT write. Reset is
-- synchronous, active low. The Verilog's simulation-only TKEEP checks
-- (`ifndef SYNTHESIS) are translated as asserts between translate_off and
-- translate_on.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.axidmaz_pkg.all;
use work.axidmazero_lite_pkg.all;

entity axidmaz_lite_rx is
    generic (
        RING             : integer := 1;
        RING_LOG2        : integer := 8;
        DESC_STRIDE_LOG2 : integer := 6;
        RX_CAP_MAX       : integer := 2048;
        MAX_BURST        : integer := 16;
        RX_FIFO_WORDS    : integer := 2 * MAX_BURST;
        RX_DROP          : integer := 0;
        OUTSTANDING      : integer := 1;
        ST_BYTES_LOG2    : integer := 0;
        PACKET_PREFETCH  : integer := 0
    );
    port (
        clk           : in  std_logic;
        rst_n         : in  std_logic;

        -- channel
        run           : in  std_logic;
        flt_st        : in  std_logic;
        ch_rst        : in  std_logic;
        cfg_drop      : in  std_logic;
        ring_base     : in  std_logic_vector(31 downto 0);
        prod          : in  std_logic_vector(15 downto 0);
        done_seq      : in  std_logic_vector(15 downto 0);
        d_sub         : in  std_logic;
        d_addr        : in  std_logic_vector(31 downto 0);
        d_len         : in  std_logic_vector(16 downto 0);
        d_len_rsv     : in  std_logic;

        cpl           : out std_logic;
        cpl_force     : out std_logic;
        cpl_bytes     : out std_logic_vector(15 downto 0);
        cpl_bad       : out std_logic;
        cpl_trunc     : out std_logic;
        cpl_abort     : out std_logic;
        flt           : out std_logic;
        flt_cls       : out std_logic_vector(7 downto 0);
        flt_seq       : out std_logic_vector(15 downto 0);
        flt_resp      : out std_logic_vector(1 downto 0);
        quiet         : out std_logic;
        mem_quiet     : out std_logic;
        stream_quiet  : out std_logic;
        resync        : out std_logic;
        nores         : out std_logic;
        drop_inc      : out std_logic;

        -- memory
        rq            : out std_logic;
        rq_addr       : out std_logic_vector(31 downto 0);
        rq_ack        : in  std_logic;
        r_beat        : in  std_logic;
        r_data        : in  std_logic_vector(31 downto 0);
        r_resp        : in  std_logic_vector(1 downto 0);
        r_last        : in  std_logic;
        wq            : out std_logic;
        wq_addr       : out std_logic_vector(31 downto 0);
        wq_len        : out std_logic_vector(7 downto 0);
        wq_ack        : in  std_logic;
        w_valid       : out std_logic;
        w_data        : out std_logic_vector(31 downto 0);
        w_strb        : out std_logic_vector(3 downto 0);
        w_last        : out std_logic;
        w_ready       : in  std_logic;
        b_done        : in  std_logic;
        b_resp        : in  std_logic_vector(1 downto 0);

        -- stream
        s_axis_tvalid : in  std_logic;
        s_axis_tready : out std_logic;
        s_axis_tdata  : in  std_logic_vector((8 * 2**ST_BYTES_LOG2)-1 downto 0);
        -- may be left open: byte-wide RX ignores it (docs/abi_lite.md section 12)
        s_axis_tkeep  : in  std_logic_vector((2**ST_BYTES_LOG2)-1 downto 0) := (others => '1');
        s_axis_tlast  : in  std_logic;
        s_axis_tuser  : in  std_logic
    );
end entity axidmaz_lite_rx;

architecture rtl of axidmaz_lite_rx is

    -- Verilog $clog2
    function clog2(n : natural) return natural is
        variable r : natural := 0;
    begin
        while 2**r < n loop
            r := r + 1;
        end loop;
        return r;
    end function;

    -- Verilog c ? a : b on integers, for constants
    function pick(c : boolean; a, b : integer) return integer is
    begin
        if c then
            return a;
        end if;
        return b;
    end function;

    constant BL  : integer := clog2(MAX_BURST);
    constant FL  : integer := clog2(RX_FIFO_WORDS);
    constant RL  : integer := pick(RING /= 0, RING_LOG2, 1);
    constant CW  : integer := pick(FL > BL, FL, BL);          -- count compare width - 1
    constant CB  : integer := clog2(RX_CAP_MAX + 1);
    constant MB  : unsigned(BL downto 0) := to_unsigned(MAX_BURST, BL + 1);
    constant DSL : integer := DESC_STRIDE_LOG2;

    signal err      : std_logic;
    signal halt     : std_logic;
    signal halt_new : std_logic;          -- halt or a fault of this clock: no new work

    -- ------------------------------------------------------------------
    -- Submission
    -- ------------------------------------------------------------------
    constant D_IDLE : std_logic_vector(1 downto 0) := "00";
    constant D_DESC : std_logic_vector(1 downto 0) := "01";
    constant D_VAL  : std_logic_vector(1 downto 0) := "10";

    signal dst             : std_logic_vector(1 downto 0);
    signal fseq            : unsigned(15 downto 0);    -- ring: next descriptor
    signal d_pend          : std_logic;                -- direct: a submission waits
    signal d_a, d_c        : std_logic_vector(31 downto 0);  -- BUFFER_ADDR / CONTROL being prepared
    signal d_bad           : std_logic;
    signal legacy_nd_v     : std_logic;
    signal legacy_nd_addr  : std_logic_vector(29 downto 0);
    signal legacy_nd_cap   : unsigned(CB-1 downto 2);
    signal legacy_nd_force : std_logic;

    -- Keep fetched submissions in order. A speculative error is recorded
    -- with its descriptor and faults once earlier packets have retired.
    constant RD_PREF : integer := pick(PACKET_PREFETCH /= 0, 8, 0);
    constant DQP     : integer := pick(RD_PREF = 0, 1, clog2(RD_PREF));
    constant DQN     : unsigned(DQP downto 0) := to_unsigned(2**DQP, DQP + 1);
    signal dq_cnt            : unsigned(DQP downto 0);
    signal dq_put, dq_take   : unsigned(DQP-1 downto 0);
    signal dfetch, daddr_seq : unsigned(15 downto 0);
    signal d_rd_resp         : std_logic_vector(1 downto 0);
    type dq_payload_t is array (0 to 2**DQP-1) of std_logic_vector(30+CB-2 downto 0);
    type dq_error_t is array (0 to 2**DQP-1) of std_logic_vector(9 downto 0);
    signal dq_payload : dq_payload_t;
    signal dq_error   : dq_error_t;
    signal dq_err_in  : std_logic_vector(9 downto 0);   -- the dq_error word written on dq_push
    signal nd_v       : std_logic;
    signal nd_pl      : std_logic_vector(30+CB-2 downto 0);   -- {nd_addr, nd_cap, nd_force}
    signal nd_addr    : std_logic_vector(29 downto 0);
    signal nd_cap     : unsigned(CB-1 downto 2);
    signal nd_force   : std_logic;
    signal nd_error   : std_logic_vector(9 downto 0);
    signal nd_invalid : std_logic;

    signal aseq  : unsigned(15 downto 0);

    signal v_len : unsigned(15 downto 0);
    signal v_rsv : std_logic;
    signal v_end : unsigned(32 downto 0);
    signal v_big : std_logic;
    signal v_mal, v_uns, v_bnd : std_logic;
    signal v_cls : std_logic_vector(7 downto 0);

    -- registered verdict: D_VAL waits one clock (v_w) so the compare is off the fault path
    signal v_bad_q : std_logic;
    signal v_cls_q : std_logic_vector(7 downto 0);
    signal v_w     : std_logic;

    signal active_desc_slot : std_logic_vector(RL-1 downto 0);
    signal f_off            : std_logic_vector(RL+DSL-1 downto 0);

    signal no_sub : std_logic;

    -- ------------------------------------------------------------------
    -- FIFO
    -- ------------------------------------------------------------------
    type fifo_t is array (0 to RX_FIFO_WORDS-1) of std_logic_vector(31 downto 0);
    signal fifo       : fifo_t;
    signal f_wp, f_rp : unsigned(FL-1 downto 0);
    signal fcnt       : unsigned(FL downto 0);
    signal f_full     : std_logic;
    signal f_push     : std_logic;
    signal f_din      : std_logic_vector(31 downto 0);
    signal f_pop      : std_logic;

    -- ------------------------------------------------------------------
    -- Capture
    -- ------------------------------------------------------------------
    signal c_act    : std_logic;                -- a packet is admitted and open
    signal drop_act : std_logic;                -- dropping a packet whole
    signal c_cnt    : unsigned(CB-1 downto 0);  -- bytes kept
    signal c_cap    : unsigned(CB-1 downto 2);  -- capacity in words, after validation
    signal c_bad, c_trunc, c_force : std_logic;
    signal ep       : std_logic;                -- starvation episode

    -- summary handed to the writer
    signal s_v      : std_logic;
    signal s_bytes  : unsigned(CB-1 downto 0);
    signal s_bad, s_trunc, s_abort, s_force : std_logic;
    signal s_words  : unsigned(FL downto 0);    -- previous packet's unread FIFO words

    -- One admission can wait for the writer. If it ends first, the
    -- capture registers hold its summary until the writer switches.
    signal next_v, next_end, next_abort : std_logic;
    signal next_addr : std_logic_vector(29 downto 0);
    signal next_seq  : unsigned(15 downto 0);

    -- writer context
    constant W_IDLE : std_logic_vector(1 downto 0) := "00";
    constant W_PAY  : std_logic_vector(1 downto 0) := "01";
    constant W_RES  : std_logic_vector(1 downto 0) := "10";
    signal wst      : std_logic_vector(1 downto 0);
    signal w_addr   : unsigned(29 downto 0);
    signal w_seq    : unsigned(15 downto 0);
    signal w_nb     : unsigned(BL downto 0);    -- beats of the current burst
    signal w_left   : unsigned(BL downto 0);    -- W beats still to send
    signal w_sent   : std_logic;
    signal w_bo     : unsigned(2 downto 0);     -- PIPE: payload bursts without their B
    constant PIPE   : integer := pick(OUTSTANDING > 1, 1, 0);
    signal w_dry    : std_logic;
    -- PIPE, ring tier: the pending packet (summary in r_*), the payload
    -- B's it still awaits, and this engine's writes in AW order (1 =
    -- RESULT) with the force bits of the RESULTs awaiting their B
    constant RQP    : integer := pick(RING /= 0, PIPE, 0);
    constant QL     : integer := pick(OUTSTANDING = 4, 2, 1);
    constant QN     : unsigned(2 downto 0) := to_unsigned(OUTSTANDING, 3);
    signal pd_v     : std_logic;
    signal pd_left  : unsigned(2 downto 0);
    signal kq, fq   : std_logic_vector(OUTSTANDING-1 downto 0);
    signal k_wp, k_rp, q_wp, q_rp : unsigned(QL-1 downto 0);
    signal q_cnt    : unsigned(2 downto 0);
    signal rp_fail  : std_logic;
    signal b_res    : std_logic;                -- this B is a RESULT's
    signal q_dry    : std_logic;

    signal discard, w_free, admit_ok, drop_ok, want, cap_rdy : std_logic;
    signal take, admit, k_on, k_bad, k_tr, k_end, cut : std_logic;
    signal keep     : std_logic;
    signal k_nxt    : unsigned(CB-1 downto 0);
    signal fcnt_next : unsigned(FL downto 0);

    -- ------------------------------------------------------------------
    -- Writer
    -- ------------------------------------------------------------------
    signal to_bnd   : unsigned(BL downto 0);
    signal w_words  : unsigned(FL downto 0);
    signal fcnt_x   : unsigned(CW downto 0);
    signal bnd_x    : unsigned(CW downto 0);
    signal f_burst  : std_logic;
    signal nb       : unsigned(BL downto 0);
    signal w_pres, w_go, w_fin : std_logic;
    signal defer_capture, done_capture, publish_capture : std_logic;

    signal r_seq    : unsigned(15 downto 0);
    signal r_word   : std_logic_vector(31 downto 0);
    signal r_force  : std_logic;

    signal s_cls    : std_logic_vector(7 downto 0);
    signal r_off    : std_logic_vector(RL+DSL-1 downto 0);
    signal in_res   : std_logic;
    signal l_strb   : std_logic_vector(3 downto 0);
    signal w_pay_done : std_logic;

    -- faults
    signal wr_err, head_err, prefetch_rd_fault_pending, stop_rd_err : std_logic;
    signal rd_err, va_err, dq_push : std_logic;

    signal fetching, has_work : std_logic;

begin

    assert not (MAX_BURST /= 4 and MAX_BURST /= 8 and MAX_BURST /= 16 and MAX_BURST /= 32)
        report "MAX_BURST must be 4, 8, 16 or 32" severity failure;
    assert not (RX_FIFO_WORDS /= MAX_BURST and RX_FIFO_WORDS /= 2 * MAX_BURST)
        report "RX_FIFO_WORDS must be MAX_BURST or 2 * MAX_BURST" severity failure;
    assert not (RX_CAP_MAX < 4 or RX_CAP_MAX > 65532 or RX_CAP_MAX mod 4 /= 0)
        report "RX_CAP_MAX must be a multiple of 4, 4..65532" severity failure;

    halt <= err or flt_st;

    -- ------------------------------------------------------------------
    -- Submission
    -- ------------------------------------------------------------------
    nd_v  <= b2sl(dq_cnt /= 0) when RD_PREF /= 0 else legacy_nd_v;
    nd_pl <= dq_payload(to_integer(dq_take)) when RD_PREF /= 0
             else legacy_nd_addr & std_logic_vector(legacy_nd_cap) & legacy_nd_force;
    nd_addr  <= nd_pl(30+CB-2 downto CB-1);
    nd_cap   <= unsigned(nd_pl(CB-2 downto 1));
    nd_force <= nd_pl(0);
    nd_error   <= dq_error(to_integer(dq_take));
    nd_invalid <= b2sl(RD_PREF /= 0) and nd_v and b2sl(nd_error(7 downto 0) /= x"00");

    -- one write of dq_error, so GHDL infers it as a memory like dq_payload
    dq_err_in <= d_rd_resp & AXDZ_LITE_ERRCLASS_AXI_RD_DESC when d_bad = '1' else
                 "00" & v_cls_q when v_bad_q = '1' else
                 (others => '0');

    aseq <= fseq when RING /= 0 else unsigned(done_seq);

    v_len <= unsigned(d_c(15 downto 0));
    -- a reduction, not /= 0: an unknown reserved bit gives X, as in the Verilog
    v_rsv <= (or d_c(31 downto 17)) when RING /= 0 else d_c(17);
    v_end <= ('0' & unsigned(d_a)) + resize(v_len, 33);

    g_big : if RX_CAP_MAX < 65532 generate
        v_big <= b2sl(v_len > to_unsigned(RX_CAP_MAX, 16));
    end generate g_big;
    g_nobig : if not (RX_CAP_MAX < 65532) generate
        v_big <= '0';
    end generate g_nobig;

    v_mal <= v_rsv or b2sl(v_len = 0);
    v_uns <= b2sl(d_a(1 downto 0) /= "00") or b2sl(v_len(1 downto 0) /= "00") or v_big;
    v_bnd <= v_end(32) and b2sl(v_end(31 downto 0) /= 0);
    v_cls <= AXDZ_LITE_ERRCLASS_DESC_MALFORMED   when v_mal = '1' else
             AXDZ_LITE_ERRCLASS_DESC_UNSUPPORTED when v_uns = '1' else
             AXDZ_LITE_ERRCLASS_BOUNDS;

    process (clk) is
    begin
        if rising_edge(clk) then
            v_bad_q <= v_mal or v_uns or v_bnd;
            v_cls_q <= v_cls;
        end if;
    end process;

    active_desc_slot <= std_logic_vector(daddr_seq(RL-1 downto 0)) when RD_PREF /= 0
                        else std_logic_vector(fseq(RL-1 downto 0));
    f_off   <= active_desc_slot & (DSL-1 downto 0 => '0');
    rq_addr <= ring_base or std_logic_vector(resize(unsigned(f_off), 32));

    no_sub <= not nd_v and ((b2sl(RING /= 0) and b2sl(fseq = unsigned(prod)) and b2sl(dst = D_IDLE)) or
                            (b2sl(RING = 0) and not (d_pend or d_sub)));

    -- ------------------------------------------------------------------
    -- FIFO
    -- ------------------------------------------------------------------
    f_full <= b2sl(fcnt = to_unsigned(RX_FIFO_WORDS, FL + 1));

    process (clk) is
    begin
        if rising_edge(clk) then
            if f_push = '1' then
                fifo(to_integer(f_wp)) <= f_din;
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Capture
    -- ------------------------------------------------------------------
    discard  <= resync or drop_act;
    w_free   <= (not s_v and b2sl(fcnt = 0) and b2sl(wst /= W_PAY)) or
                (b2sl(RQP /= 0) and s_v and not next_v and not f_full);
    admit_ok <= not c_act and not discard and run and not halt_new and nd_v and not nd_invalid and w_free;
    drop_ok  <= b2sl(RX_DROP /= 0) and not c_act and not discard and not admit_ok and not err and cfg_drop and
                (not run or no_sub);
    want     <= run and not halt and not c_act and not discard and s_axis_tvalid and no_sub;
    cap_rdy  <= c_act and run and not halt and not f_full;

    s_axis_tready <= discard or cap_rdy or admit_ok or drop_ok;

    take   <= s_axis_tvalid and s_axis_tready;
    admit  <= take and admit_ok;
    k_on   <= take and (admit_ok or cap_rdy);
    k_bad  <= not admit and c_bad;
    k_tr   <= not admit and c_trunc;
    k_end  <= k_on and s_axis_tlast;
    cut    <= c_act and not run and not halt;    -- STOP takes no stream beat

    g_byte_stream : if ST_BYTES_LOG2 = 0 generate
        signal acc    : std_logic_vector(31 downto 0);
        signal keep_c : std_logic;
        signal cnt_c  : unsigned(CB-1 downto 0);
        signal lane   : std_logic_vector(1 downto 0);
        signal nxt    : std_logic_vector(31 downto 0);
        signal unused_legacy_keep : std_logic;
    begin
        -- Select the first byte after the count increment, off the
        -- carry chain driven by the incoming TREADY handshake.
        keep_c <= b2sl(c_cnt /= (c_cap & "00"));
        cnt_c  <= c_cnt + u1(keep_c);
        keep   <= admit or keep_c;
        k_nxt  <= to_unsigned(1, CB) when admit = '1' else cnt_c;
        lane   <= "00" when admit = '1' else std_logic_vector(c_cnt(1 downto 0));
        nxt(7 downto 0)   <= s_axis_tdata when lane = "00" else acc(7 downto 0);
        nxt(15 downto 8)  <= s_axis_tdata when lane = "01" else acc(15 downto 8);
        nxt(23 downto 16) <= s_axis_tdata when lane = "10" else acc(23 downto 16);
        nxt(31 downto 24) <= s_axis_tdata when lane = "11" else acc(31 downto 24);

        f_push <= (k_on and keep and (b2sl(lane = "11") or s_axis_tlast)) or
                  (cut and b2sl(c_cnt(1 downto 0) /= "00"));
        f_din  <= nxt when run = '1' else acc;
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' or ch_rst = '1' then
                    acc <= (others => '0');
                elsif k_on = '1' then
                    acc <= nxt;
                end if;
            end if;
        end process;
        -- Byte-wide integrations predate the TKEEP port, and
        -- every accepted beat carries one byte in this mode.
        unused_legacy_keep <= s_axis_tkeep(0);
    end generate g_byte_stream;

    g_word_stream : if ST_BYTES_LOG2 /= 0 generate
        signal beat_bytes : unsigned(2 downto 0);
        signal words, next_words : unsigned(CB-3 downto 0);
        signal room  : std_logic;
        signal cnt_c : unsigned(CB-1 downto 0);
    begin
        beat_bytes <= resize(u1(s_axis_tkeep(0)), 3) + u1(s_axis_tkeep(1)) +
                      u1(s_axis_tkeep(2)) + u1(s_axis_tkeep(3));
        -- Capacity is word-aligned. The partial final beat can be
        -- kept whole, and no partially accumulated word waits at STOP.
        words      <= c_cnt(CB-1 downto 2);
        next_words <= words + 1;
        room       <= b2sl(words /= c_cap);
        cnt_c      <= c_cnt when room = '0' else
                      (next_words & "00") when beat_bytes(2) = '1' else
                      (words & beat_bytes(1 downto 0));
        keep   <= admit or room;
        k_nxt  <= resize(beat_bytes, CB) when admit = '1' else cnt_c;
        f_push <= k_on and keep;
        f_din  <= s_axis_tdata;
        -- pragma translate_off
        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '1' and take = '1' then
                    assert not (s_axis_tlast = '0' and s_axis_tkeep /= "1111")
                        report "lite_rx: nonfinal word has partial TKEEP" severity error;
                    assert not (s_axis_tlast = '1' and s_axis_tkeep /= "0001" and
                                s_axis_tkeep /= "0011" and s_axis_tkeep /= "0111" and
                                s_axis_tkeep /= "1111")
                        report "lite_rx: final TKEEP must have 1 to 4 consecutive low bytes"
                        severity error;
                end if;
            end if;
        end process;
        -- pragma translate_on
    end generate g_word_stream;

    -- Keep the late packet boundary checks off the occupancy arithmetic.
    fcnt_next <= fcnt when f_push = f_pop else
                 fcnt + 1 when f_push = '1' else
                 fcnt - 1;

    -- ------------------------------------------------------------------
    -- Writer
    -- ------------------------------------------------------------------
    w_dry <= b2sl(w_bo = 0) when PIPE /= 0 else '1';
    q_dry <= b2sl(q_cnt = 0) when RQP /= 0 else '1';

    process (all) is
    begin
        if RQP /= 0 then
            b_res <= kq(to_integer(k_rp));
        else
            b_res <= b2sl(wst = W_RES);
        end if;
    end process;

    to_bnd  <= MB - ('0' & w_addr(BL-1 downto 0));
    w_words <= s_words when (RQP /= 0 and s_v = '1') else fcnt;
    fcnt_x  <= resize(w_words, CW + 1);
    bnd_x   <= resize(to_bnd, CW + 1);
    f_burst <= b2sl(fcnt_x >= bnd_x);
    nb      <= to_bnd when f_burst = '1' else fcnt_x(BL downto 0);
    -- RQP: the pending packet's RESULT is offered first
    w_pres  <= b2sl(RQP /= 0) and not halt_new and b2sl(wst = W_IDLE) and pd_v and b2sl(pd_left = 0) and
               b2sl(q_cnt /= QN);
    w_go    <= not halt_new and b2sl(wst = W_IDLE) and (f_burst or (s_v and b2sl(w_words /= 0))) and
               not w_pres;
    w_fin   <= not halt_new and b2sl(wst = W_IDLE) and s_v and b2sl(w_words = 0) and
               ((b2sl(RQP /= 0) and not pd_v) or (b2sl(RQP = 0) and w_dry));
    defer_capture   <= b2sl(RQP /= 0) and (next_v or (admit and s_v)) and not w_fin;
    done_capture    <= k_end or cut;
    publish_capture <= (done_capture and not defer_capture) or (b2sl(RQP /= 0) and w_fin and next_end);

    s_cls <= AXDZ_LITE_ERRCLASS_ABORTED   when s_abort = '1' else
             AXDZ_LITE_ERRCLASS_TRUNCATED when s_trunc = '1' else
             AXDZ_LITE_ERRCLASS_BAD_FRAME when s_bad = '1' else
             AXDZ_LITE_ERRCLASS_NONE;

    r_off   <= std_logic_vector(r_seq(RL-1 downto 0)) & (DSL-1 downto 0 => '0');
    in_res  <= b2sl(wst = W_RES);
    l_strb  <= x"1" when s_bytes(1 downto 0) = "01" else
               x"3" when s_bytes(1 downto 0) = "10" else
               x"7" when s_bytes(1 downto 0) = "11" else
               x"F";
    wq_addr <= (ring_base or std_logic_vector(resize(unsigned(r_off), 32)) or x"0000000C") when in_res = '1'
               else std_logic_vector(w_addr) & "00";
    wq_len  <= x"00" when in_res = '1' else std_logic_vector(resize(w_nb, 8) - 1);
    w_valid <= not w_sent when in_res = '1' else (b2sl(wst = W_PAY) and b2sl(w_left /= 0));
    w_data  <= r_word when in_res = '1' else fifo(to_integer(f_rp));
    w_strb  <= l_strb when (in_res = '0' and s_v = '1' and w_words = 1) else x"F";
    w_last  <= in_res or b2sl(w_left = 1);
    f_pop   <= b2sl(wst = W_PAY) and w_valid and w_ready;
    -- Pipelined writes can leave W_PAY as soon as the address and the
    -- last data beat have both transferred. The B response retires
    -- separately, so the next request need not wait for an empty cycle.
    w_pay_done <= (not wq or wq_ack) and (b2sl(w_left = 0) or (f_pop and w_last));

    -- faults
    wr_err   <= b_done and b_resp(1);
    head_err <= nd_invalid and run and not halt and b2sl(unsigned(done_seq) = fseq);
    -- STOP discards queued submissions, but a descriptor read already
    -- offered on AXI can still fail. Retain that error through the drain.
    prefetch_rd_fault_pending <= b2sl(RD_PREF /= 0) and d_bad and not halt;
    stop_rd_err <= prefetch_rd_fault_pending and not run and b2sl(dst = D_IDLE) and
                   b2sl(unsigned(done_seq) = fseq);
    rd_err   <= ((head_err and nd_error(9)) or stop_rd_err) when RD_PREF /= 0
                else (b2sl(dst = D_DESC) and r_beat and r_resp(1) and not d_bad);
    va_err   <= (head_err and not nd_error(9)) when RD_PREF /= 0
                else (b2sl(dst = D_VAL) and v_w and not halt and run and v_bad_q);
    halt_new <= halt or wr_err or rd_err or va_err;
    dq_push  <= b2sl(RD_PREF /= 0) and b2sl(dst = D_VAL) and v_w and run and not halt_new;

    -- ------------------------------------------------------------------
    -- Sequential
    -- ------------------------------------------------------------------
    -- A RESET keeps a tail being discarded (or a drop, also one starting
    -- on that clock) as RESYNC, unless its TLAST is taken on that clock.
    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                resync <= '0';
            elsif ch_rst = '1' then
                resync <= ((resync or c_act or drop_act) and not (take and s_axis_tlast)) or
                          (drop_ok and take and not s_axis_tlast);
            elsif (discard and take and s_axis_tlast) = '1' then
                resync <= '0';
            elsif ((c_act and halt) or cut) = '1' then
                resync <= '1';
            end if;
        end if;
    end process;

    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' or ch_rst = '1' then
                err       <= '0';
                dst       <= D_IDLE;
                fseq      <= (others => '0');
                d_pend    <= '0';
                d_a       <= (others => '0');
                d_c       <= (others => '0');
                d_bad     <= '0';
                d_rd_resp <= "00";
                dfetch    <= (others => '0');
                daddr_seq <= (others => '0');
                dq_put    <= (others => '0');
                dq_take   <= (others => '0');
                dq_cnt    <= (others => '0');
                v_w       <= '0';
                rq        <= '0';
                legacy_nd_v      <= '0';
                legacy_nd_addr   <= (others => '0');
                legacy_nd_cap    <= (others => '0');
                legacy_nd_force  <= '0';
                f_wp      <= (others => '0');
                f_rp      <= (others => '0');
                fcnt      <= (others => '0');
                c_act     <= '0';
                drop_act  <= '0';
                c_cnt     <= (others => '0');
                c_cap     <= (others => '0');
                c_bad     <= '0';
                c_trunc   <= '0';
                c_force   <= '0';
                ep        <= '0';
                s_v       <= '0';
                s_bytes   <= (others => '0');
                s_bad     <= '0';
                s_trunc   <= '0';
                s_abort   <= '0';
                s_force   <= '0';
                s_words   <= (others => '0');
                next_v    <= '0';
                next_end  <= '0';
                next_abort <= '0';
                next_addr <= (others => '0');
                next_seq  <= (others => '0');
                wst       <= W_IDLE;
                w_bo      <= (others => '0');
                pd_v      <= '0';
                pd_left   <= (others => '0');
                kq        <= (others => '0');
                fq        <= (others => '0');
                k_wp      <= (others => '0');
                k_rp      <= (others => '0');
                q_wp      <= (others => '0');
                q_rp      <= (others => '0');
                q_cnt     <= (others => '0');
                rp_fail   <= '0';
                w_addr    <= (others => '0');
                w_seq     <= (others => '0');
                w_nb      <= (others => '0');
                w_left    <= (others => '0');
                w_sent    <= '0';
                wq        <= '0';
                r_seq     <= (others => '0');
                r_word    <= (others => '0');
                r_force   <= '0';
                cpl       <= '0';
                cpl_force <= '0';
                cpl_bytes <= (others => '0');
                cpl_bad   <= '0';
                cpl_trunc <= '0';
                cpl_abort <= '0';
                flt       <= '0';
                flt_cls   <= (others => '0');
                flt_seq   <= (others => '0');
                flt_resp  <= "00";
                nores     <= '0';
                drop_inc  <= '0';
            else
                cpl      <= '0';
                flt      <= '0';
                nores    <= '0';
                drop_inc <= '0';

                if RING = 0 and d_sub = '1' then
                    d_pend <= '1';
                end if;

                -- submission
                if RD_PREF /= 0 then
                    if run = '0' then
                        dfetch  <= fseq;
                        dq_cnt  <= (others => '0');
                        dq_put  <= (others => '0');
                        dq_take <= (others => '0');
                    else
                        if dq_push /= admit then
                            if dq_push = '1' then
                                dq_cnt <= dq_cnt + 1;
                            else
                                dq_cnt <= dq_cnt - 1;
                            end if;
                        end if;
                        if admit = '1' then
                            dq_take <= dq_take + 1;
                        end if;
                        if dq_push = '1' then
                            dfetch <= dfetch + 1;
                            dq_put <= dq_put + 1;
                            dq_payload(to_integer(dq_put)) <= d_a(31 downto 2) &
                                                              std_logic_vector(v_len(CB-1 downto 2)) & d_c(16);
                            dq_error(to_integer(dq_put))   <= dq_err_in;
                        end if;
                    end if;
                    case dst is
                        when D_IDLE =>
                            if run = '1' and halt_new = '0' and d_bad = '0' and dq_cnt /= DQN and
                               dfetch /= unsigned(prod) then
                                daddr_seq <= dfetch;
                                rq    <= '1';
                                d_bad <= '0';
                                dst   <= D_DESC;
                            end if;
                        when D_DESC =>
                            if rq_ack = '1' then
                                rq <= '0';
                            end if;
                            if r_beat = '1' then
                                if r_resp(1) = '1' and d_bad = '0' then
                                    d_bad     <= '1';
                                    d_rd_resp <= r_resp;
                                end if;
                                if r_last = '1' then
                                    d_c <= r_data;
                                    if run = '0' or halt_new = '1' then
                                        dst <= D_IDLE;
                                    else
                                        dst <= D_VAL;
                                    end if;
                                else
                                    d_a <= r_data;
                                end if;
                            end if;
                        when D_VAL =>
                            if v_w = '1' or run = '0' or halt_new = '1' then
                                v_w <= '0';
                                dst <= D_IDLE;
                            else
                                v_w <= '1';
                            end if;
                        when others =>
                            dst <= D_IDLE;
                    end case;
                else
                    case dst is
                        when D_IDLE =>
                            if run = '1' and halt_new = '0' and nd_v = '0' then
                                if RING /= 0 then
                                    if fseq /= unsigned(prod) then
                                        rq    <= '1';
                                        d_bad <= '0';
                                        dst   <= D_DESC;
                                    end if;
                                elsif d_pend = '1' then
                                    d_a <= d_addr;
                                    d_c <= (31 downto 18 => '0') & d_len_rsv & d_len;
                                    dst <= D_VAL;
                                end if;
                            end if;
                        when D_DESC =>
                            if rq_ack = '1' then
                                rq <= '0';
                            end if;
                            if r_beat = '1' then
                                if r_resp(1) = '1' then
                                    d_bad <= '1';
                                end if;
                                if r_last = '1' then
                                    d_c <= r_data;
                                    if d_bad = '1' or r_resp(1) = '1' then
                                        dst <= D_IDLE;
                                    else
                                        dst <= D_VAL;
                                    end if;
                                else
                                    d_a <= r_data;
                                end if;
                            end if;
                        when D_VAL =>
                            v_w <= not v_w;
                            if v_w = '1' then
                                dst <= D_IDLE;
                            end if;
                            if v_w = '1' and halt = '0' and run = '1' and va_err = '0' then
                                legacy_nd_v     <= '1';
                                legacy_nd_addr  <= d_a(31 downto 2);
                                legacy_nd_cap   <= v_len(CB-1 downto 2);
                                legacy_nd_force <= d_c(16);
                            end if;
                        when others =>
                            dst <= D_IDLE;
                    end case;
                end if;
                if run = '0' then
                    legacy_nd_v <= '0';                    -- discarded; prepared again after ENABLE
                end if;

                -- capture
                if k_on = '1' then
                    c_cnt   <= k_nxt;
                    c_bad   <= k_bad or s_axis_tuser;
                    c_trunc <= k_tr or not keep;
                end if;
                if admit = '1' then
                    c_act   <= '1';
                    c_cap   <= nd_cap;
                    c_force <= nd_force;
                    if defer_capture = '1' then
                        next_v    <= '1';
                        next_addr <= nd_addr;
                        next_seq  <= aseq;
                    else
                        w_addr <= unsigned(nd_addr);
                        w_seq  <= aseq;
                    end if;
                    legacy_nd_v <= '0';
                    ep          <= '0';
                    if RING /= 0 then
                        fseq <= fseq + 1;
                    else
                        d_pend <= '0';
                    end if;
                end if;
                if RQP /= 0 and w_fin = '1' and next_v = '1' then
                    w_addr   <= unsigned(next_addr);
                    w_seq    <= next_seq;
                    next_v   <= '0';
                    next_end <= '0';
                end if;
                if done_capture = '1' then
                    c_act <= '0';
                    if defer_capture = '1' then
                        next_end   <= '1';
                        next_abort <= not k_end;
                    end if;
                elsif c_act = '1' and halt = '1' then
                    c_act <= '0';                          -- abandoned; the tail drains under RESYNC
                end if;

                if drop_ok = '1' and take = '1' then
                    drop_inc <= '1';
                    drop_act <= not s_axis_tlast;
                elsif drop_act = '1' and take = '1' and s_axis_tlast = '1' then
                    drop_act <= '0';
                end if;

                if run = '0' then
                    ep <= '0';
                elsif want = '1' and ep = '0' then
                    ep    <= '1';
                    nores <= '1';
                end if;

                -- FIFO pointers
                if f_push = '1' then
                    f_wp <= f_wp + 1;
                end if;
                if f_pop = '1' then
                    f_rp <= f_rp + 1;
                end if;
                fcnt <= fcnt_next;

                -- writer
                case wst is
                    when W_IDLE =>
                        if w_pres = '1' then
                            pd_v   <= '0';
                            wq     <= '1';
                            w_sent <= '0';
                            wst    <= W_RES;
                            -- w_pres is 0 unless RQP != 0; the guard keeps the
                            -- indexed write out of the OUTSTANDING = 1 netlist
                            if RQP /= 0 then
                                fq(to_integer(q_wp)) <= r_force;
                            end if;
                            q_wp   <= q_wp + 1;
                        elsif w_go = '1' then
                            wq     <= '1';
                            w_nb   <= nb;
                            w_left <= nb;
                            wst    <= W_PAY;
                        elsif w_fin = '1' then
                            s_v <= '0';
                            if RING /= 0 then
                                r_seq   <= w_seq;
                                r_word  <= "00000" & s_abort & s_trunc & s_bad & s_cls &
                                           std_logic_vector(resize(s_bytes, 16));
                                r_force <= s_force;
                                if RQP /= 0 then
                                    pd_v    <= '1';                -- RESULT after its payload B's
                                    pd_left <= w_bo - u1(b_done and not b_res);
                                else
                                    wq      <= '1';
                                    w_sent  <= '0';
                                    wst     <= W_RES;
                                end if;
                            else
                                cpl       <= '1';
                                cpl_force <= s_force;
                                cpl_bytes <= std_logic_vector(resize(s_bytes, 16));
                                cpl_bad   <= s_bad;
                                cpl_trunc <= s_trunc;
                                cpl_abort <= s_abort;
                            end if;
                        end if;
                    when W_PAY =>
                        if wq_ack = '1' then
                            wq     <= '0';
                            w_addr <= w_addr + resize(w_nb, 30);
                        end if;
                        if f_pop = '1' then
                            w_left <= w_left - 1;
                        end if;
                        if PIPE /= 0 then
                            if w_pay_done = '1' then
                                wst <= W_IDLE;
                            end if;
                        elsif b_done = '1' then
                            wst <= W_IDLE;
                        end if;
                    when W_RES =>
                        if wq_ack = '1' then
                            wq <= '0';
                        end if;
                        if w_valid = '1' and w_ready = '1' then
                            w_sent <= '1';
                        end if;
                        if RQP /= 0 then
                            if wq = '0' and w_sent = '1' then
                                wst <= W_IDLE;             -- the B is taken below
                            end if;
                        elsif b_done = '1' then
                            wst <= W_IDLE;
                            if b_resp(1) = '0' then
                                cpl       <= '1';
                                cpl_force <= r_force;
                                cpl_bytes <= r_word(15 downto 0);
                                cpl_bad   <= r_word(24);
                                cpl_trunc <= r_word(25);
                                cpl_abort <= r_word(26);
                            end if;
                        end if;
                    when others =>
                        wst <= W_IDLE;
                end case;
                if RQP /= 0 and s_v = '1' and f_pop = '1' then
                    s_words <= s_words - 1;
                end if;
                if publish_capture = '1' then
                    s_v     <= '1';
                    s_words <= fcnt_next;
                    if k_end = '1' then
                        s_bytes <= k_nxt;
                        s_bad   <= k_bad or s_axis_tuser;
                        s_trunc <= k_tr or not keep;
                    else
                        s_bytes <= c_cnt;
                        s_bad   <= c_bad;
                        s_trunc <= c_trunc;
                    end if;
                    if RQP /= 0 and next_end = '1' then
                        s_abort <= next_abort;
                    else
                        s_abort <= not k_end;
                    end if;
                    if admit = '1' then
                        s_force <= nd_force;
                    else
                        s_force <= c_force;
                    end if;
                end if;
                if PIPE /= 0 then
                    w_bo <= w_bo + u1(wq_ack and not in_res) - u1(b_done and not b_res);
                end if;
                if RQP /= 0 then
                    if wq_ack = '1' then
                        kq(to_integer(k_wp)) <= in_res;
                        k_wp <= k_wp + 1;
                    end if;
                    if b_done = '1' then
                        k_rp <= k_rp + 1;
                        if b_res = '0' and pd_v = '1' and pd_left /= 0 and w_fin = '0' then
                            pd_left <= pd_left - 1;
                        end if;
                        if b_res = '1' then
                            q_rp <= q_rp + 1;
                            if b_resp(1) = '1' then
                                rp_fail <= '1';
                            elsif rp_fail = '0' then
                                cpl       <= '1';
                                cpl_force <= fq(to_integer(q_rp));
                            end if;
                        end if;
                    end if;
                    q_cnt <= q_cnt + u1(w_pres) - u1(b_done and b_res);
                end if;

                -- faults: write response, then descriptor read, then validation
                if (wr_err or rd_err or va_err) = '1' then
                    err <= '1';
                    flt <= not halt;
                    if wr_err = '1' then
                        if b_res = '1' then
                            flt_cls <= AXDZ_LITE_ERRCLASS_AXI_WR_RESULT;
                        else
                            flt_cls <= AXDZ_LITE_ERRCLASS_AXI_WR_PAYLOAD;
                        end if;
                        if RQP = 0 then
                            if in_res = '1' then
                                flt_seq <= std_logic_vector(r_seq);
                            else
                                flt_seq <= std_logic_vector(w_seq);
                            end if;
                        elsif b_res = '1' then
                            flt_seq <= std_logic_vector(unsigned(done_seq) + u1(cpl));  -- cpl: DONE advances next clock
                        elsif pd_v = '1' and pd_left /= 0 then
                            flt_seq <= std_logic_vector(r_seq);
                        else
                            flt_seq <= std_logic_vector(w_seq);
                        end if;
                        flt_resp <= b_resp;
                    elsif rd_err = '1' then
                        flt_cls <= AXDZ_LITE_ERRCLASS_AXI_RD_DESC;
                        if stop_rd_err = '1' then
                            flt_seq  <= std_logic_vector(daddr_seq);
                            flt_resp <= d_rd_resp;
                        else
                            flt_seq  <= std_logic_vector(aseq);
                            if RD_PREF /= 0 then
                                flt_resp <= nd_error(9 downto 8);
                            else
                                flt_resp <= r_resp;
                            end if;
                        end if;
                    else
                        if RD_PREF /= 0 then
                            flt_cls <= nd_error(7 downto 0);
                        else
                            flt_cls <= v_cls_q;
                        end if;
                        flt_seq  <= std_logic_vector(aseq);
                        flt_resp <= "00";
                    end if;
                end if;
            end if;
        end if;
    end process;

    fetching     <= b2sl(dst /= D_IDLE);
    has_work     <= c_act or s_v or pd_v or b2sl(fcnt /= 0);
    mem_quiet    <= not fetching and not prefetch_rd_fault_pending and b2sl(wst = W_IDLE) and w_dry and q_dry and
                    (halt or not has_work);
    stream_quiet <= not c_act and not discard;
    quiet        <= not fetching and not prefetch_rd_fault_pending and b2sl(wst = W_IDLE) and w_dry and q_dry and
                    not has_work;

end architecture rtl;
