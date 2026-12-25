-- axidmaZero - lite memory master arbiter
-- Author: Leonardo Capossio - bard0 design - hello@bard0.com
-- Copyright (c) 2026 Leonardo Capossio
-- SPDX-License-Identifier: Apache-2.0
--
-- VHDL-2008 translation of rtl/axidmaz_lite_mem.v, which stays the
-- reference; tests/vhdl proves the two equivalent. Same ports, generics,
-- register names and generate labels. See the Verilog for the design notes.
--
-- Merges the TX (requester 0) and RX (requester 1) engines onto one AXI4
-- master with 32-bit data and ADDR_BITS-bit addresses: OUTSTANDING read
-- bursts and OUTSTANDING write bursts in flight (1, 2 or 4).
--
-- Reset is synchronous, active low.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.axidmaz_pkg.all;

entity axidmaz_lite_mem is
    generic (
        OUTSTANDING : integer := 1;
        ADDR_BITS   : integer := 32           -- each requester's address, ADDR_HI above bit 31
    );
    port (
        clk           : in  std_logic;
        rst_n         : in  std_logic;

        -- read requesters (0 TX, 1 RX)
        rq            : in  std_logic_vector(1 downto 0);
        rq_addr       : in  std_logic_vector(2*ADDR_BITS-1 downto 0);  -- {RX, TX}
        rq_len        : in  std_logic_vector(15 downto 0);  -- beats - 1, {RX, TX}
        rq_ack        : out std_logic_vector(1 downto 0);
        r_beat        : out std_logic_vector(1 downto 0);   -- an R beat for this requester
        r_data        : out std_logic_vector(31 downto 0);
        r_resp        : out std_logic_vector(1 downto 0);
        r_last        : out std_logic;

        -- write requesters
        wq            : in  std_logic_vector(1 downto 0);
        wq_addr       : in  std_logic_vector(2*ADDR_BITS-1 downto 0);
        wq_len        : in  std_logic_vector(15 downto 0);
        wq_ack        : out std_logic_vector(1 downto 0);
        w_valid       : in  std_logic_vector(1 downto 0);
        w_data        : in  std_logic_vector(63 downto 0);
        w_strb        : in  std_logic_vector(7 downto 0);
        w_last        : in  std_logic_vector(1 downto 0);
        w_ready       : out std_logic_vector(1 downto 0);
        b_done        : out std_logic_vector(1 downto 0);   -- the B response for this requester
        b_resp        : out std_logic_vector(1 downto 0);

        m_axi_araddr  : out std_logic_vector(ADDR_BITS-1 downto 0);
        m_axi_arlen   : out std_logic_vector(7 downto 0);
        m_axi_arsize  : out std_logic_vector(2 downto 0);
        m_axi_arburst : out std_logic_vector(1 downto 0);
        m_axi_arlock  : out std_logic;
        m_axi_arcache : out std_logic_vector(3 downto 0);
        m_axi_arprot  : out std_logic_vector(2 downto 0);
        m_axi_arqos   : out std_logic_vector(3 downto 0);
        m_axi_arvalid : out std_logic;
        m_axi_arready : in  std_logic;
        m_axi_rdata   : in  std_logic_vector(31 downto 0);
        m_axi_rresp   : in  std_logic_vector(1 downto 0);
        m_axi_rlast   : in  std_logic;
        m_axi_rvalid  : in  std_logic;
        m_axi_rready  : out std_logic;

        m_axi_awaddr  : out std_logic_vector(ADDR_BITS-1 downto 0);
        m_axi_awlen   : out std_logic_vector(7 downto 0);
        m_axi_awsize  : out std_logic_vector(2 downto 0);
        m_axi_awburst : out std_logic_vector(1 downto 0);
        m_axi_awlock  : out std_logic;
        m_axi_awcache : out std_logic_vector(3 downto 0);
        m_axi_awprot  : out std_logic_vector(2 downto 0);
        m_axi_awqos   : out std_logic_vector(3 downto 0);
        m_axi_awvalid : out std_logic;
        m_axi_awready : in  std_logic;
        m_axi_wdata   : out std_logic_vector(31 downto 0);
        m_axi_wstrb   : out std_logic_vector(3 downto 0);
        m_axi_wlast   : out std_logic;
        m_axi_wvalid  : out std_logic;
        m_axi_wready  : in  std_logic;
        m_axi_bresp   : in  std_logic_vector(1 downto 0);
        m_axi_bvalid  : in  std_logic;
        m_axi_bready  : out std_logic
    );
end entity axidmaz_lite_mem;

architecture rtl of axidmaz_lite_mem is
begin

    assert OUTSTANDING = 1 or OUTSTANDING = 2 or OUTSTANDING = 4
        report "OUTSTANDING must be 1, 2 or 4" severity failure;

    g_one : if OUTSTANDING = 1 generate
        -- read direction
        signal r_busy, r_own, r_sent, r_pri : std_logic;
        signal r_pick : std_logic;
        -- write direction
        signal w_busy, w_own, w_sent, w_pri : std_logic;
        signal w_pick : std_logic;
    begin
        r_pick <= rq(1) and (r_pri or not rq(0));

        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' then
                    r_busy <= '0';
                    r_own  <= '0';
                    r_sent <= '0';
                    r_pri  <= '0';
                elsif r_busy = '0' then
                    if (rq(1) or rq(0)) = '1' then
                        r_busy <= '1';
                        r_own  <= r_pick;
                    end if;
                else
                    if m_axi_arvalid = '1' and m_axi_arready = '1' then
                        r_sent <= '1';
                    end if;
                    if m_axi_rvalid = '1' and m_axi_rlast = '1' then
                        r_busy <= '0';
                        r_sent <= '0';
                        r_pri  <= not r_own;
                    end if;
                end if;
            end if;
        end process;

        m_axi_arvalid <= r_busy and not r_sent and sel2(rq, r_own);
        m_axi_araddr  <= rq_addr(2*ADDR_BITS-1 downto ADDR_BITS) when r_own = '1' else rq_addr(ADDR_BITS-1 downto 0);
        m_axi_arlen   <= rq_len(15 downto 8) when r_own = '1' else rq_len(7 downto 0);
        rq_ack        <= (m_axi_arvalid and m_axi_arready and r_own)
                       & (m_axi_arvalid and m_axi_arready and not r_own);
        r_beat        <= (m_axi_rvalid and r_own) & (m_axi_rvalid and not r_own);
        r_data        <= m_axi_rdata;
        r_resp        <= m_axi_rresp;
        r_last        <= m_axi_rlast;
        m_axi_rready  <= '1';

        w_pick <= wq(1) and (w_pri or not wq(0));

        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' then
                    w_busy <= '0';
                    w_own  <= '0';
                    w_sent <= '0';
                    w_pri  <= '0';
                elsif w_busy = '0' then
                    if (wq(1) or wq(0)) = '1' then
                        w_busy <= '1';
                        w_own  <= w_pick;
                    end if;
                else
                    if m_axi_awvalid = '1' and m_axi_awready = '1' then
                        w_sent <= '1';
                    end if;
                    if m_axi_bvalid = '1' then
                        w_busy <= '0';
                        w_sent <= '0';
                        w_pri  <= not w_own;
                    end if;
                end if;
            end if;
        end process;

        m_axi_awvalid <= w_busy and not w_sent and sel2(wq, w_own);
        m_axi_awaddr  <= wq_addr(2*ADDR_BITS-1 downto ADDR_BITS) when w_own = '1' else wq_addr(ADDR_BITS-1 downto 0);
        m_axi_awlen   <= wq_len(15 downto 8) when w_own = '1' else wq_len(7 downto 0);
        wq_ack        <= (m_axi_awvalid and m_axi_awready and w_own)
                       & (m_axi_awvalid and m_axi_awready and not w_own);
        m_axi_wvalid  <= w_busy and sel2(w_valid, w_own);
        m_axi_wdata   <= w_data(63 downto 32) when w_own = '1' else w_data(31 downto 0);
        m_axi_wstrb   <= w_strb(7 downto 4) when w_own = '1' else w_strb(3 downto 0);
        m_axi_wlast   <= sel2(w_last, w_own);
        w_ready       <= (w_busy and m_axi_wready and w_own) & (w_busy and m_axi_wready and not w_own);
        b_done        <= (m_axi_bvalid and w_own) & (m_axi_bvalid and not w_own);
        b_resp        <= m_axi_bresp;
        m_axi_bready  <= '1';
    end generate g_one;

    g_pipe : if OUTSTANDING /= 1 generate
        constant QL : integer := 1 + boolean'pos(OUTSTANDING = 4);   -- queue index bits
        constant QN : unsigned(QL downto 0) := to_unsigned(OUTSTANDING, QL + 1);

        -- read direction: a_pend/a_own the granted request until its AR
        -- handshake; r_q the owners of the bursts in flight, oldest at r_rp
        signal a_pend, a_own, r_pri : std_logic;
        signal r_q        : std_logic_vector(OUTSTANDING-1 downto 0);
        signal r_wp, r_rp : unsigned(QL-1 downto 0);
        signal r_cnt      : unsigned(QL downto 0);
        signal r_pick, r_new, r_own, ar_hs, r_end, r_head : std_logic;

        -- write direction: w_q the owners in grant order; w_bp the oldest
        -- without its B, w_dp the oldest whose WLAST has not passed
        signal g_pend, g_own, w_pri : std_logic;
        signal w_q              : std_logic_vector(OUTSTANDING-1 downto 0);
        signal w_wp, w_dp, w_bp : unsigned(QL-1 downto 0);
        signal w_cnt, d_cnt     : unsigned(QL downto 0);
        signal w_pick, aw_hs, w_end, w_grant, d_own, d_have : std_logic;
        -- b_own = w_q[w_bp], kept in a register (see the Verilog)
        signal b_own   : std_logic;
        signal w_bp_nx : unsigned(QL-1 downto 0);
    begin
        r_pick <= rq(1) and (r_pri or not rq(0));
        r_new  <= not a_pend and (rq(1) or rq(0)) and b2sl(r_cnt /= QN);   -- AR offered on the request's first clock
        r_own  <= a_own when a_pend = '1' else r_pick;
        ar_hs  <= m_axi_arvalid and m_axi_arready;
        r_end  <= m_axi_rvalid and m_axi_rlast;
        r_head <= r_q(to_integer(r_rp));

        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' then
                    a_pend <= '0';
                    a_own  <= '0';
                    r_pri  <= '0';
                    r_q    <= (others => '0');
                    r_wp   <= (others => '0');
                    r_rp   <= (others => '0');
                    r_cnt  <= (others => '0');
                else
                    if a_pend = '0' then
                        if r_new = '1' then
                            r_pri <= not r_pick;
                            if ar_hs = '1' then
                                r_q(to_integer(r_wp)) <= r_pick;
                                r_wp <= r_wp + 1;
                            else
                                a_pend <= '1';              -- held until accepted
                                a_own  <= r_pick;
                            end if;
                        end if;
                    elsif ar_hs = '1' then
                        a_pend <= '0';
                        r_q(to_integer(r_wp)) <= a_own;
                        r_wp <= r_wp + 1;
                    end if;
                    if r_end = '1' then
                        r_rp <= r_rp + 1;
                    end if;
                    r_cnt <= r_cnt + u1(ar_hs) - u1(r_end);
                end if;
            end if;
        end process;

        m_axi_arvalid <= sel2(rq, a_own) when a_pend = '1' else r_new;
        m_axi_araddr  <= rq_addr(2*ADDR_BITS-1 downto ADDR_BITS) when r_own = '1' else rq_addr(ADDR_BITS-1 downto 0);
        m_axi_arlen   <= rq_len(15 downto 8) when r_own = '1' else rq_len(7 downto 0);
        rq_ack        <= (ar_hs and r_own) & (ar_hs and not r_own);
        r_beat        <= (m_axi_rvalid and r_head) & (m_axi_rvalid and not r_head);
        r_data        <= m_axi_rdata;
        r_resp        <= m_axi_rresp;
        r_last        <= m_axi_rlast;
        m_axi_rready  <= '1';

        w_pick  <= wq(1) and (w_pri or not wq(0));
        aw_hs   <= m_axi_awvalid and m_axi_awready;
        w_end   <= m_axi_wvalid and m_axi_wready and m_axi_wlast;
        w_grant <= not g_pend and (wq(1) or wq(0)) and b2sl(w_cnt /= QN);
        d_own   <= w_q(to_integer(w_dp));
        d_have  <= b2sl(d_cnt /= 0);
        -- Next clock's head is the entry w_bp moves to, or the owner granted
        -- into that entry on this clock.
        w_bp_nx <= w_bp + 1 when m_axi_bvalid = '1' else w_bp;

        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' then
                    b_own <= '0';
                elsif w_grant = '1' and w_wp = w_bp_nx then
                    b_own <= w_pick;
                else
                    b_own <= w_q(to_integer(w_bp_nx));
                end if;
            end if;
        end process;

        process (clk) is
        begin
            if rising_edge(clk) then
                if rst_n = '0' then
                    g_pend <= '0';
                    g_own  <= '0';
                    w_pri  <= '0';
                    w_q    <= (others => '0');
                    w_wp   <= (others => '0');
                    w_dp   <= (others => '0');
                    w_bp   <= (others => '0');
                    w_cnt  <= (others => '0');
                    d_cnt  <= (others => '0');
                else
                    if w_grant = '1' then
                        g_pend <= '1';
                        g_own  <= w_pick;
                        w_pri  <= not w_pick;
                        w_q(to_integer(w_wp)) <= w_pick;
                        w_wp   <= w_wp + 1;
                    elsif aw_hs = '1' then
                        g_pend <= '0';
                    end if;
                    if w_end = '1' then
                        w_dp <= w_dp + 1;
                    end if;
                    if m_axi_bvalid = '1' then
                        w_bp <= w_bp + 1;
                    end if;
                    w_cnt <= w_cnt + u1(w_grant) - u1(m_axi_bvalid);
                    d_cnt <= d_cnt + u1(w_grant) - u1(w_end);
                end if;
            end if;
        end process;

        m_axi_awvalid <= g_pend and sel2(wq, g_own);
        m_axi_awaddr  <= wq_addr(2*ADDR_BITS-1 downto ADDR_BITS) when g_own = '1' else wq_addr(ADDR_BITS-1 downto 0);
        m_axi_awlen   <= wq_len(15 downto 8) when g_own = '1' else wq_len(7 downto 0);
        wq_ack        <= (aw_hs and g_own) & (aw_hs and not g_own);
        m_axi_wvalid  <= d_have and sel2(w_valid, d_own);
        m_axi_wdata   <= w_data(63 downto 32) when d_own = '1' else w_data(31 downto 0);
        m_axi_wstrb   <= w_strb(7 downto 4) when d_own = '1' else w_strb(3 downto 0);
        m_axi_wlast   <= sel2(w_last, d_own);
        w_ready       <= (d_have and m_axi_wready and d_own) & (d_have and m_axi_wready and not d_own);
        b_done        <= (m_axi_bvalid and b_own) & (m_axi_bvalid and not b_own);
        b_resp        <= m_axi_bresp;
        m_axi_bready  <= '1';

        -- pragma translate_off
        process (clk) is
        begin
            if rising_edge(clk) then
                assert rst_n = '0' or b_own = w_q(to_integer(w_bp))
                    report "lite_mem: b_own is not w_q[w_bp]" severity error;
            end if;
        end process;
        -- pragma translate_on
    end generate g_pipe;

    m_axi_arsize  <= "010";
    m_axi_arburst <= "01";
    m_axi_arlock  <= '0';
    m_axi_arcache <= "0010";
    m_axi_arprot  <= "000";
    m_axi_arqos   <= "0000";
    m_axi_awsize  <= "010";
    m_axi_awburst <= "01";
    m_axi_awlock  <= '0';
    m_axi_awcache <= "0010";
    m_axi_awprot  <= "000";
    m_axi_awqos   <= "0000";

end architecture rtl;
