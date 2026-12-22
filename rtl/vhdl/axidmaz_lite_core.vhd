-- axidmaZero - lite core top
-- Author: Leonardo Capossio - bard0 design - hello@bard0.com
-- Copyright (c) 2026 Leonardo Capossio
-- SPDX-License-Identifier: Apache-2.0
--
-- VHDL-2008 translation of rtl/axidmaz_lite_core.v, which stays the
-- reference; tests/vhdl proves the two equivalent. Same ports, generics,
-- register and instance names. See the Verilog for the design notes.
--
-- The lite personality (docs/abi_lite.md): one TX and one RX channel, one
-- merged AXI4 memory master (32-bit data; 32-bit addresses, or ADDR_BITS
-- up to 64 with each channel's ADDR_HI above bit 31), 8- or 32-bit packet
-- streams, one AXI4-Lite CSR slave and one interrupt output.
-- CLK_HZ and IMPL_REV, 32- and 16-bit vector parameters in the Verilog,
-- are integer generics here. Reset is synchronous, active low. The
-- Verilog's simulation-only check (`ifndef SYNTHESIS) is translated as an
-- assert between translate_off and translate_on.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.axidmaz_pkg.all;
use work.axidmazero_lite_pkg.all;

entity axidmaz_lite_core is
    generic (
        DESCRIPTOR_RING  : integer := 1;
        RING_LOG2        : integer := 8;
        DESC_STRIDE_LOG2 : integer := 6;
        TX_SLOTS         : integer := 0;
        MAX_LEN          : integer := 1518;
        RX_CAP_MAX       : integer := 2048;
        MAX_BURST        : integer := 16;
        RX_FIFO_WORDS    : integer := 0;
        RX_DROP          : integer := 0;
        OUTSTANDING      : integer := 1;
        CLK_HZ           : integer := 125000000;
        IMPL_REV         : integer := 0;
        ST_BYTES_LOG2    : integer := 0;
        PACKET_PREFETCH  : integer := 0;
        TX_USER          : integer := 0;
        ADDR_BITS        : integer := 32     -- 33..64: per-channel ADDR_HI supplies the bits above 31
    );
    port (
        clk            : in  std_logic;
        rst_n          : in  std_logic;

        s_axil_awaddr  : in  std_logic_vector(15 downto 0);
        s_axil_awvalid : in  std_logic;
        s_axil_awready : out std_logic;
        s_axil_wdata   : in  std_logic_vector(31 downto 0);
        s_axil_wstrb   : in  std_logic_vector(3 downto 0);
        s_axil_wvalid  : in  std_logic;
        s_axil_wready  : out std_logic;
        s_axil_bresp   : out std_logic_vector(1 downto 0);
        s_axil_bvalid  : out std_logic;
        s_axil_bready  : in  std_logic;
        s_axil_araddr  : in  std_logic_vector(15 downto 0);
        s_axil_arvalid : in  std_logic;
        s_axil_arready : out std_logic;
        s_axil_rdata   : out std_logic_vector(31 downto 0);
        s_axil_rresp   : out std_logic_vector(1 downto 0);
        s_axil_rvalid  : out std_logic;
        s_axil_rready  : in  std_logic;

        irq            : out std_logic;

        m_axis_tvalid  : out std_logic;
        m_axis_tready  : in  std_logic;
        m_axis_tdata   : out std_logic_vector((8 * 2**ST_BYTES_LOG2)-1 downto 0);
        m_axis_tlast   : out std_logic;

        s_axis_tvalid  : in  std_logic;
        s_axis_tready  : out std_logic;
        s_axis_tdata   : in  std_logic_vector((8 * 2**ST_BYTES_LOG2)-1 downto 0);
        s_axis_tlast   : in  std_logic;
        s_axis_tuser   : in  std_logic;

        m_axi_araddr   : out std_logic_vector(ADDR_BITS-1 downto 0);
        m_axi_arlen    : out std_logic_vector(7 downto 0);
        m_axi_arsize   : out std_logic_vector(2 downto 0);
        m_axi_arburst  : out std_logic_vector(1 downto 0);
        m_axi_arlock   : out std_logic;
        m_axi_arcache  : out std_logic_vector(3 downto 0);
        m_axi_arprot   : out std_logic_vector(2 downto 0);
        m_axi_arqos    : out std_logic_vector(3 downto 0);
        m_axi_arvalid  : out std_logic;
        m_axi_arready  : in  std_logic;
        m_axi_rdata    : in  std_logic_vector(31 downto 0);
        m_axi_rresp    : in  std_logic_vector(1 downto 0);
        m_axi_rlast    : in  std_logic;
        m_axi_rvalid   : in  std_logic;
        m_axi_rready   : out std_logic;

        m_axi_awaddr   : out std_logic_vector(ADDR_BITS-1 downto 0);
        m_axi_awlen    : out std_logic_vector(7 downto 0);
        m_axi_awsize   : out std_logic_vector(2 downto 0);
        m_axi_awburst  : out std_logic_vector(1 downto 0);
        m_axi_awlock   : out std_logic;
        m_axi_awcache  : out std_logic_vector(3 downto 0);
        m_axi_awprot   : out std_logic_vector(2 downto 0);
        m_axi_awqos    : out std_logic_vector(3 downto 0);
        m_axi_awvalid  : out std_logic;
        m_axi_awready  : in  std_logic;
        m_axi_wdata    : out std_logic_vector(31 downto 0);
        m_axi_wstrb    : out std_logic_vector(3 downto 0);
        m_axi_wlast    : out std_logic;
        m_axi_wvalid   : out std_logic;
        m_axi_wready   : in  std_logic;
        m_axi_bresp    : in  std_logic_vector(1 downto 0);
        m_axi_bvalid   : in  std_logic;
        m_axi_bready   : out std_logic;

        m_axis_tkeep   : out std_logic_vector((2**ST_BYTES_LOG2)-1 downto 0);
        -- may be left open: byte-wide RX ignores it (docs/abi_lite.md section 12)
        s_axis_tkeep   : in  std_logic_vector((2**ST_BYTES_LOG2)-1 downto 0) := (others => '1');
        m_axis_tuser   : out std_logic
    );
end entity axidmaz_lite_core;

architecture rtl of axidmaz_lite_core is

    constant RING  : integer := DESCRIPTOR_RING;
    constant SLOTS : integer := sel_int(TX_SLOTS /= 0, TX_SLOTS, sel_int(RING /= 0, 2, 1));
    constant FIFOW : integer := sel_int(RX_FIFO_WORDS /= 0, RX_FIFO_WORDS, 2 * MAX_BURST);
    constant AHW   : integer := sel_int(ADDR_BITS > 32, ADDR_BITS - 32, 1);

    -- v << lsb in 32 bits, as the Verilog [31:0] localparams compute it
    function shl32(v, lsb : natural) return unsigned is
    begin
        return shift_left(to_unsigned(v, 32), lsb);
    end function;

    -- ------------------------------------------------------------------
    -- Discovery words
    -- ------------------------------------------------------------------
    constant P_RING  : natural := RING;
    constant P_DROP  : natural := RX_DROP;
    constant P_RL    : natural := sel_int(RING /= 0, RING_LOG2, 0);
    constant P_SL    : natural := sel_int(RING /= 0, DESC_STRIDE_LOG2, 0);
    constant P_REV   : natural := sel_int(RING /= 0, AXDZ_LITE_DESC_REV, 0);
    constant P_SLOTS : natural := SLOTS;
    constant P_DD    : natural := sel_int(RING /= 0, 0, 1);
    constant P_SEQ   : natural := AXDZ_LITE_SEQ_BITS;
    constant P_TXU   : natural := TX_USER;
    constant P_AHI   : natural := sel_int(ADDR_BITS > 32, 1, 0);
    constant LITE_INFO : std_logic_vector(31 downto 0) := std_logic_vector(
        shl32(P_RING,  AXDZ_LITE_LITE_INFO_DESCRIPTOR_RING_LSB) or
        shl32(1,       AXDZ_LITE_LITE_INFO_RX_CUT_THROUGH_LSB) or
        shl32(1,       AXDZ_LITE_LITE_INFO_COUNT_AGE_IRQ_LSB) or
        shl32(P_DROP,  AXDZ_LITE_LITE_INFO_RX_DROP_LSB) or
        shl32(P_REV,   AXDZ_LITE_LITE_INFO_DESC_REV_LSB) or
        shl32(P_RL,    AXDZ_LITE_LITE_INFO_RING_LOG2_LSB) or
        shl32(P_SL,    AXDZ_LITE_LITE_INFO_STRIDE_LOG2_LSB) or
        shl32(P_SEQ,   AXDZ_LITE_LITE_INFO_SEQ_BITS_LSB) or
        shl32(P_SLOTS, AXDZ_LITE_LITE_INFO_TX_SLOTS_LSB) or
        shl32(P_DD,    AXDZ_LITE_LITE_INFO_DIRECT_DEPTH_LSB) or
        shl32(P_TXU,   AXDZ_LITE_LITE_INFO_TX_USER_LSB) or
        shl32(P_AHI,   AXDZ_LITE_LITE_INFO_ADDR_HI_LSB));
    constant LITE_LIMITS : std_logic_vector(31 downto 0) :=
        std_logic_vector(to_unsigned(RX_CAP_MAX mod 65536, 16)) &
        std_logic_vector(to_unsigned(FIFOW mod 256, 8)) &
        std_logic_vector(to_unsigned(MAX_BURST mod 256, 8));
    constant P_ML : std_logic_vector(31 downto 0) := std_logic_vector(to_unsigned(MAX_LEN, 32));
    -- ADDR_HI builds report their own minor, the features then read from
    -- LITE_INFO and BUS_INFO; 32-bit builds keep 0.6 / 0.7 / 0.8
    constant ABI_MINOR : natural := sel_int(ADDR_BITS > 32, AXDZ_LITE_ABI_MINOR_ADDR_HI,
                                    sel_int(TX_USER /= 0, AXDZ_LITE_ABI_MINOR_TX_USER,
                                    sel_int(ST_BYTES_LOG2 = 2, AXDZ_LITE_ABI_MINOR_STREAM32,
                                            AXDZ_LITE_ABI_MINOR)));
    constant VERSION : std_logic_vector(31 downto 0) := std_logic_vector(
        shl32(AXDZ_LITE_ABI_MAJOR, AXDZ_LITE_VERSION_ABI_MAJOR_LSB) or
        shl32(ABI_MINOR, AXDZ_LITE_VERSION_ABI_MINOR_LSB) or
        (x"0000" & to_unsigned(IMPL_REV, 16)));
    -- the address fields reset to 32: masked out, not OR-ed over
    constant AB_MASK : std_logic_vector(31 downto 0) := std_logic_vector(
        shl32(2 ** AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_WIDTH - 1, AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_LSB) or
        shl32(2 ** AXDZ_LITE_BUS_INFO_P_ADDR_BITS_WIDTH - 1, AXDZ_LITE_BUS_INFO_P_ADDR_BITS_LSB));
    constant BUS_INFO : std_logic_vector(31 downto 0) :=
        (AXDZ_LITE_REG_BUS_INFO_RESET_VALUE and not AB_MASK) or
        std_logic_vector(shl32(ADDR_BITS, AXDZ_LITE_BUS_INFO_Q_ADDR_BITS_LSB)) or
        std_logic_vector(shl32(ADDR_BITS, AXDZ_LITE_BUS_INFO_P_ADDR_BITS_LSB)) or
        std_logic_vector(shl32(ST_BYTES_LOG2, AXDZ_LITE_BUS_INFO_ST_BYTES_LOG2_LSB));
    constant CLK_HZ_W : std_logic_vector(31 downto 0) := std_logic_vector(to_unsigned(CLK_HZ, 32));

    -- ------------------------------------------------------------------
    -- CSR slave
    -- ------------------------------------------------------------------
    constant CH_BASE : std_logic_vector(31 downto 0) :=
        std_logic_vector(to_unsigned(AXDZ_LITE_CHAN_BASE, 32));

    signal aw_held, w_held : std_logic;
    signal wr_en    : std_logic;
    signal wr_addr  : std_logic_vector(15 downto 0);
    signal wr_data  : std_logic_vector(31 downto 0);
    signal wr_strb  : std_logic_vector(3 downto 0);
    signal irq_en   : std_logic;

    signal aw_fire, w_fire, wr_go : std_logic;
    signal cap_addr : std_logic_vector(15 downto 2);
    signal cap_data : std_logic_vector(31 downto 0);
    signal cap_strb : std_logic_vector(3 downto 0);
    signal cap_rst  : std_logic;
    signal rst_cmd  : std_logic_vector(1 downto 0);

    signal wr_ch    : std_logic;
    signal ch_wr    : std_logic_vector(1 downto 0);

    signal rd_pend  : std_logic;
    signal ar_addr  : std_logic_vector(15 downto 0);

    signal tx_rd, rx_rd : std_logic_vector(31 downto 0);
    signal tx_pend, rx_pend, tx_fault, rx_fault, tx_dis, rx_dis : std_logic;

    signal rd_mux   : std_logic_vector(31 downto 0);

    -- ------------------------------------------------------------------
    -- 1 us tick
    -- ------------------------------------------------------------------
    constant US_DIV : natural := CLK_HZ / 1000000;
    constant US_W   : natural := clog2(US_DIV + 1);
    signal us_cnt   : unsigned(US_W-1 downto 0);
    signal tick     : std_logic;

    -- ------------------------------------------------------------------
    -- Channels and engines
    -- ------------------------------------------------------------------
    signal ch_wr_addr, ch_rd_addr : std_logic_vector(5 downto 0);

    signal tx_run, tx_flt_st, tx_ch_rst, tx_d_sub, tx_d_rsv, tx_d_tlu, tx_cfg_drop : std_logic;
    signal tx_base, tx_d_addr : std_logic_vector(31 downto 0);
    signal tx_ahi, rx_ahi     : std_logic_vector(AHW-1 downto 0);  -- ADDR_HI of each channel
    signal tx_prod, tx_done   : std_logic_vector(15 downto 0);
    signal tx_d_len           : std_logic_vector(16 downto 0);
    signal tx_cpl, tx_cpl_force, tx_flt, tx_quiet, tx_mq, tx_sq : std_logic;
    signal tx_cpl_bytes, tx_flt_seq : std_logic_vector(15 downto 0);
    signal tx_flt_cls         : std_logic_vector(7 downto 0);
    signal tx_flt_resp        : std_logic_vector(1 downto 0);

    signal rx_run, rx_flt_st, rx_ch_rst, rx_d_sub, rx_d_rsv, rx_d_tlu, rx_cfg_drop : std_logic;
    signal rx_base, rx_d_addr : std_logic_vector(31 downto 0);
    signal rx_prod, rx_done   : std_logic_vector(15 downto 0);
    signal rx_d_len           : std_logic_vector(16 downto 0);
    signal rx_cpl, rx_cpl_force, rx_cpl_bad, rx_cpl_trunc, rx_cpl_abort : std_logic;
    signal rx_flt, rx_quiet, rx_mq, rx_sq, rx_resync, rx_nores, rx_drop_inc : std_logic;
    signal rx_cpl_bytes, rx_flt_seq : std_logic_vector(15 downto 0);
    signal rx_flt_cls         : std_logic_vector(7 downto 0);
    signal rx_flt_resp        : std_logic_vector(1 downto 0);

    signal rq, rq_ack, r_beat, wq, wq_ack, w_valid, w_ready, b_done, w_last : std_logic_vector(1 downto 0);
    signal tx_rq_addr, rx_rq_addr, tx_wq_addr, rx_wq_addr, tx_w_data, rx_w_data : std_logic_vector(31 downto 0);
    signal tx_rq_len, rx_wq_len : std_logic_vector(7 downto 0);
    signal rx_w_strb : std_logic_vector(3 downto 0);
    signal r_data    : std_logic_vector(31 downto 0);
    signal r_resp, b_resp : std_logic_vector(1 downto 0);
    signal r_last    : std_logic;

    signal mem_rq_addr, mem_wq_addr : std_logic_vector(2*ADDR_BITS-1 downto 0);
    signal mem_w_data : std_logic_vector(63 downto 0);
    signal mem_rq_len, mem_wq_len : std_logic_vector(15 downto 0);
    signal mem_w_strb : std_logic_vector(7 downto 0);

begin

    assert not (ST_BYTES_LOG2 /= 0 and ST_BYTES_LOG2 /= 2)
        report "ST_BYTES_LOG2 must be 0 or 2" severity failure;
    assert not ((PACKET_PREFETCH /= 0 and PACKET_PREFETCH /= 1) or
                (PACKET_PREFETCH /= 0 and (RING /= 1 or SLOTS /= 2 or ST_BYTES_LOG2 /= 2 or OUTSTANDING = 1)))
        report "PACKET_PREFETCH needs a 32-bit ring build with two TX slots and multiple outstanding bursts"
        severity failure;
    assert not (RING /= 0 and RING /= 1)
        report "DESCRIPTOR_RING must be 0 or 1" severity failure;
    assert not (RING = 0 and SLOTS /= 1)
        report "TX_SLOTS must be 1 in the direct tier" severity failure;
    assert not (RING /= 0 and DESC_STRIDE_LOG2 /= 4 and DESC_STRIDE_LOG2 /= 6)
        report "DESC_STRIDE_LOG2 must be 4 or 6" severity failure;
    assert not (RX_DROP /= 0 and RX_DROP /= 1)
        report "RX_DROP must be 0 or 1" severity failure;
    assert not (TX_USER /= 0 and TX_USER /= 1)
        report "TX_USER must be 0 or 1" severity failure;
    assert not (ADDR_BITS < 32 or ADDR_BITS > AXDZ_LITE_ADDR_BITS_MAX)
        report "ADDR_BITS must be 32 to 64" severity failure;
    assert not (CLK_HZ < 1000000 or CLK_HZ > 1000000000 or CLK_HZ mod 1000000 /= 0)
        report "CLK_HZ must be a multiple of 1000000, up to 10^9" severity failure;

    -- ------------------------------------------------------------------
    -- CSR slave
    -- ------------------------------------------------------------------
    s_axil_awready <= not aw_held and not s_axil_bvalid;
    s_axil_wready  <= not w_held and not s_axil_bvalid;
    s_axil_bresp   <= "00";

    aw_fire <= s_axil_awvalid and s_axil_awready;
    w_fire  <= s_axil_wvalid and s_axil_wready;
    wr_go   <= (aw_held or aw_fire) and (w_held or w_fire);

    -- the write being captured on a wr_go clock
    cap_addr <= wr_addr(15 downto 2) when aw_held = '1' else s_axil_awaddr(15 downto 2);
    cap_data <= wr_data when w_held = '1' else s_axil_wdata;
    cap_strb <= wr_strb when w_held = '1' else s_axil_wstrb;

    -- a RESET command to a channel, decoded at capture
    cap_rst <= b2sl(cap_addr(15 downto 7) = CH_BASE(15 downto 7) and
                    cap_addr(5 downto 2) = AXDZ_LITE_CREG_CMD(5 downto 2) and
                    cap_strb = x"F" and cap_data = x"0000000" & AXDZ_LITE_QCMD_RESET);

    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                rst_cmd <= "00";
            else
                rst_cmd <= (1 downto 0 => wr_go and cap_rst) and (cap_addr(6) & not cap_addr(6));
            end if;
        end if;
    end process;

    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                aw_held       <= '0';
                w_held        <= '0';
                s_axil_bvalid <= '0';
                wr_en         <= '0';
                wr_addr       <= (others => '0');
                wr_data       <= (others => '0');
                wr_strb       <= (others => '0');
                irq_en        <= '0';
            else
                wr_en <= '0';
                if (s_axil_bvalid and s_axil_bready) = '1' then
                    s_axil_bvalid <= '0';
                end if;
                if aw_fire = '1' then
                    wr_addr <= s_axil_awaddr;
                end if;
                if w_fire = '1' then
                    wr_data <= s_axil_wdata;
                    wr_strb <= s_axil_wstrb;
                end if;
                if wr_go = '1' then
                    aw_held       <= '0';
                    w_held        <= '0';
                    s_axil_bvalid <= '1';
                    wr_en         <= '1';
                else
                    if aw_fire = '1' then
                        aw_held <= '1';
                    end if;
                    if w_fire = '1' then
                        w_held <= '1';
                    end if;
                end if;
                if wr_en = '1' and wr_addr(15 downto 2) & "00" = AXDZ_LITE_REG_GLOBAL_CTRL and wr_strb = x"F" then
                    irq_en <= wr_data(AXDZ_LITE_GLOBAL_CTRL_IRQ_EN_LSB);
                end if;
            end if;
        end if;
    end process;

    wr_ch <= b2sl(wr_addr(15 downto 7) = CH_BASE(15 downto 7));
    ch_wr <= (1 downto 0 => wr_en and wr_ch) and (wr_addr(6) & not wr_addr(6));

    s_axil_arready <= not rd_pend and not s_axil_rvalid;
    s_axil_rresp   <= "00";

    process (all) is
        variable a : std_logic_vector(15 downto 0);
    begin
        a := ar_addr(15 downto 2) & "00";
        if ar_addr(15 downto 7) = CH_BASE(15 downto 7) then
            if ar_addr(6) = '1' then
                rd_mux <= rx_rd;
            else
                rd_mux <= tx_rd;
            end if;
        elsif a = AXDZ_LITE_REG_ID then
            rd_mux <= AXDZ_LITE_ID;
        elsif a = AXDZ_LITE_REG_VERSION then
            rd_mux <= VERSION;
        elsif a = AXDZ_LITE_REG_CAPS0 then
            rd_mux <= AXDZ_LITE_CAPS0;
        elsif a = AXDZ_LITE_REG_QUEUE_INFO then
            rd_mux <= AXDZ_LITE_REG_QUEUE_INFO_RESET_VALUE;
        elsif a = AXDZ_LITE_REG_BUS_INFO then
            rd_mux <= BUS_INFO;
        elsif a = AXDZ_LITE_REG_MAX_LEN then
            rd_mux <= P_ML;
        elsif a = AXDZ_LITE_REG_CLK_HZ then
            rd_mux <= CLK_HZ_W;
        elsif a = AXDZ_LITE_REG_LITE_INFO then
            rd_mux <= LITE_INFO;
        elsif a = AXDZ_LITE_REG_GLOBAL_CTRL then
            rd_mux <= (31 downto 1 => '0') & irq_en;
        elsif a = AXDZ_LITE_REG_GLOBAL_STATUS then
            rd_mux <= (31 downto 3 => '0') & (tx_dis and rx_dis) & (tx_fault or rx_fault) & '0';
        elsif a = AXDZ_LITE_REG_IRQ_PENDING then
            rd_mux <= (31 downto 2 => '0') & rx_pend & tx_pend;
        elsif a = AXDZ_LITE_REG_LITE_LIMITS then
            rd_mux <= LITE_LIMITS;
        else
            rd_mux <= (others => '0');
        end if;
    end process;

    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                rd_pend       <= '0';
                ar_addr       <= (others => '0');
                s_axil_rvalid <= '0';
                s_axil_rdata  <= (others => '0');
            else
                if (s_axil_arvalid and s_axil_arready) = '1' then
                    rd_pend <= '1';
                    ar_addr <= s_axil_araddr;
                end if;
                if rd_pend = '1' then
                    rd_pend       <= '0';
                    s_axil_rvalid <= '1';
                    s_axil_rdata  <= rd_mux;
                elsif s_axil_rready = '1' then
                    s_axil_rvalid <= '0';
                end if;
            end if;
        end if;
    end process;

    irq <= irq_en and (tx_pend or rx_pend);

    -- ------------------------------------------------------------------
    -- 1 us tick
    -- ------------------------------------------------------------------
    process (clk) is
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                us_cnt <= (others => '0');
                tick   <= '0';
            elsif us_cnt = to_unsigned(US_DIV, US_W) - 1 then
                us_cnt <= (others => '0');
                tick   <= '1';
            else
                us_cnt <= us_cnt + 1;
                tick   <= '0';
            end if;
        end if;
    end process;

    -- ------------------------------------------------------------------
    -- Channels and engines
    -- ------------------------------------------------------------------
    ch_wr_addr <= wr_addr(5 downto 2) & "00";
    ch_rd_addr <= ar_addr(5 downto 2) & "00";

    u_tx_chan : entity work.axidmaz_lite_chan
        generic map (IS_RX => 0, RING => RING, RING_LOG2 => RING_LOG2,
                     DESC_STRIDE_LOG2 => DESC_STRIDE_LOG2, RX_DROP => 0, TX_USER => TX_USER,
                     ADDR_BITS => ADDR_BITS)
        port map (
            clk => clk, rst_n => rst_n,
            wr_en => ch_wr(0), wr_addr => ch_wr_addr, wr_data => wr_data, wr_strb => wr_strb,
            cmd_rst => rst_cmd(0),
            rd_addr => ch_rd_addr, rd_data => tx_rd, tick => tick,
            run => tx_run, flt_st => tx_flt_st, ch_rst => tx_ch_rst, ring_base => tx_base, addr_hi => tx_ahi,
            prod => tx_prod,
            cfg_drop => tx_cfg_drop, done_seq => tx_done,
            d_sub => tx_d_sub, d_addr => tx_d_addr, d_len => tx_d_len, d_len_rsv => tx_d_rsv,
            d_tlast_tuser => tx_d_tlu,
            cpl => tx_cpl, cpl_force => tx_cpl_force, cpl_bytes => tx_cpl_bytes,
            cpl_bad => '0', cpl_trunc => '0', cpl_abort => '0',
            flt => tx_flt, flt_cls => tx_flt_cls, flt_seq_v => '1', flt_seq => tx_flt_seq,
            flt_resp => tx_flt_resp,
            quiet => tx_quiet, mem_quiet => tx_mq, stream_quiet => tx_sq, resync => '0',
            nores => '0', drop_inc => '0',
            pending => tx_pend, is_fault => tx_fault, is_disabled => tx_dis);

    u_rx_chan : entity work.axidmaz_lite_chan
        generic map (IS_RX => 1, RING => RING, RING_LOG2 => RING_LOG2,
                     DESC_STRIDE_LOG2 => DESC_STRIDE_LOG2, RX_DROP => RX_DROP, TX_USER => 0,
                     ADDR_BITS => ADDR_BITS)
        port map (
            clk => clk, rst_n => rst_n,
            wr_en => ch_wr(1), wr_addr => ch_wr_addr, wr_data => wr_data, wr_strb => wr_strb,
            cmd_rst => rst_cmd(1),
            rd_addr => ch_rd_addr, rd_data => rx_rd, tick => tick,
            run => rx_run, flt_st => rx_flt_st, ch_rst => rx_ch_rst, ring_base => rx_base, addr_hi => rx_ahi,
            prod => rx_prod,
            cfg_drop => rx_cfg_drop, done_seq => rx_done,
            d_sub => rx_d_sub, d_addr => rx_d_addr, d_len => rx_d_len, d_len_rsv => rx_d_rsv,
            d_tlast_tuser => rx_d_tlu,
            cpl => rx_cpl, cpl_force => rx_cpl_force, cpl_bytes => rx_cpl_bytes,
            cpl_bad => rx_cpl_bad, cpl_trunc => rx_cpl_trunc, cpl_abort => rx_cpl_abort,
            flt => rx_flt, flt_cls => rx_flt_cls, flt_seq_v => '1', flt_seq => rx_flt_seq,
            flt_resp => rx_flt_resp,
            quiet => rx_quiet, mem_quiet => rx_mq, stream_quiet => rx_sq, resync => rx_resync,
            nores => rx_nores, drop_inc => rx_drop_inc,
            pending => rx_pend, is_fault => rx_fault, is_disabled => rx_dis);

    u_tx : entity work.axidmaz_lite_tx
        generic map (RING => RING, RING_LOG2 => RING_LOG2, DESC_STRIDE_LOG2 => DESC_STRIDE_LOG2,
                     TX_SLOTS => SLOTS, MAX_LEN => MAX_LEN, MAX_BURST => MAX_BURST,
                     OUTSTANDING => OUTSTANDING, ST_BYTES_LOG2 => ST_BYTES_LOG2,
                     PACKET_PREFETCH => PACKET_PREFETCH, TX_USER => TX_USER)
        port map (
            clk => clk, rst_n => rst_n,
            run => tx_run, flt_st => tx_flt_st, ch_rst => tx_ch_rst, ring_base => tx_base, prod => tx_prod,
            done_seq => tx_done, d_sub => tx_d_sub, d_addr => tx_d_addr, d_len => tx_d_len,
            d_len_rsv => tx_d_rsv, d_tlast_tuser => tx_d_tlu,
            cpl => tx_cpl, cpl_force => tx_cpl_force, cpl_bytes => tx_cpl_bytes,
            flt => tx_flt, flt_cls => tx_flt_cls, flt_seq => tx_flt_seq, flt_resp => tx_flt_resp,
            quiet => tx_quiet, mem_quiet => tx_mq, stream_quiet => tx_sq,
            rq => rq(0), rq_addr => tx_rq_addr, rq_len => tx_rq_len, rq_ack => rq_ack(0),
            r_beat => r_beat(0), r_data => r_data, r_resp => r_resp, r_last => r_last,
            wq => wq(0), wq_addr => tx_wq_addr, wq_ack => wq_ack(0), w_valid => w_valid(0),
            w_data => tx_w_data, w_ready => w_ready(0), b_done => b_done(0), b_resp => b_resp,
            m_axis_tvalid => m_axis_tvalid, m_axis_tready => m_axis_tready,
            m_axis_tdata => m_axis_tdata, m_axis_tkeep => m_axis_tkeep, m_axis_tlast => m_axis_tlast,
            m_axis_tuser => m_axis_tuser);
    w_last(0) <= '1';

    u_rx : entity work.axidmaz_lite_rx
        generic map (RING => RING, RING_LOG2 => RING_LOG2, DESC_STRIDE_LOG2 => DESC_STRIDE_LOG2,
                     RX_CAP_MAX => RX_CAP_MAX, MAX_BURST => MAX_BURST, RX_FIFO_WORDS => FIFOW,
                     RX_DROP => RX_DROP, OUTSTANDING => OUTSTANDING, ST_BYTES_LOG2 => ST_BYTES_LOG2,
                     PACKET_PREFETCH => PACKET_PREFETCH)
        port map (
            clk => clk, rst_n => rst_n,
            run => rx_run, flt_st => rx_flt_st, ch_rst => rx_ch_rst, cfg_drop => rx_cfg_drop,
            ring_base => rx_base, prod => rx_prod, done_seq => rx_done,
            d_sub => rx_d_sub, d_addr => rx_d_addr, d_len => rx_d_len, d_len_rsv => rx_d_rsv,
            cpl => rx_cpl, cpl_force => rx_cpl_force, cpl_bytes => rx_cpl_bytes, cpl_bad => rx_cpl_bad,
            cpl_trunc => rx_cpl_trunc, cpl_abort => rx_cpl_abort,
            flt => rx_flt, flt_cls => rx_flt_cls, flt_seq => rx_flt_seq, flt_resp => rx_flt_resp,
            quiet => rx_quiet, mem_quiet => rx_mq, stream_quiet => rx_sq, resync => rx_resync,
            nores => rx_nores, drop_inc => rx_drop_inc,
            rq => rq(1), rq_addr => rx_rq_addr, rq_ack => rq_ack(1),
            r_beat => r_beat(1), r_data => r_data, r_resp => r_resp, r_last => r_last,
            wq => wq(1), wq_addr => rx_wq_addr, wq_len => rx_wq_len, wq_ack => wq_ack(1),
            w_valid => w_valid(1), w_data => rx_w_data, w_strb => rx_w_strb, w_last => w_last(1),
            w_ready => w_ready(1), b_done => b_done(1), b_resp => b_resp,
            s_axis_tvalid => s_axis_tvalid, s_axis_tready => s_axis_tready, s_axis_tdata => s_axis_tdata,
            s_axis_tkeep => s_axis_tkeep, s_axis_tlast => s_axis_tlast, s_axis_tuser => s_axis_tuser);

    -- ADDR_HI goes on top of each engine's 32-bit address; the engines and
    -- their BOUNDS check stay 32-bit, so a buffer never leaves its window
    g_addr_hi : if ADDR_BITS > 32 generate
        mem_rq_addr <= rx_ahi & rx_rq_addr & tx_ahi & tx_rq_addr;
        mem_wq_addr <= rx_ahi & rx_wq_addr & tx_ahi & tx_wq_addr;
    end generate g_addr_hi;
    g_addr32 : if ADDR_BITS <= 32 generate
        mem_rq_addr <= rx_rq_addr & tx_rq_addr;
        mem_wq_addr <= rx_wq_addr & tx_wq_addr;
    end generate g_addr32;
    mem_rq_len  <= x"01" & tx_rq_len;
    mem_wq_len  <= rx_wq_len & x"00";
    mem_w_data  <= rx_w_data & tx_w_data;
    mem_w_strb  <= rx_w_strb & x"F";

    u_mem : entity work.axidmaz_lite_mem
        generic map (OUTSTANDING => OUTSTANDING, ADDR_BITS => ADDR_BITS)
        port map (
            clk => clk, rst_n => rst_n,
            rq => rq, rq_addr => mem_rq_addr, rq_len => mem_rq_len, rq_ack => rq_ack,
            r_beat => r_beat, r_data => r_data, r_resp => r_resp, r_last => r_last,
            wq => wq, wq_addr => mem_wq_addr, wq_len => mem_wq_len, wq_ack => wq_ack,
            w_valid => w_valid, w_data => mem_w_data, w_strb => mem_w_strb, w_last => w_last,
            w_ready => w_ready, b_done => b_done, b_resp => b_resp,
            m_axi_araddr => m_axi_araddr, m_axi_arlen => m_axi_arlen, m_axi_arsize => m_axi_arsize,
            m_axi_arburst => m_axi_arburst, m_axi_arlock => m_axi_arlock, m_axi_arcache => m_axi_arcache,
            m_axi_arprot => m_axi_arprot, m_axi_arqos => m_axi_arqos, m_axi_arvalid => m_axi_arvalid,
            m_axi_arready => m_axi_arready, m_axi_rdata => m_axi_rdata, m_axi_rresp => m_axi_rresp,
            m_axi_rlast => m_axi_rlast, m_axi_rvalid => m_axi_rvalid, m_axi_rready => m_axi_rready,
            m_axi_awaddr => m_axi_awaddr, m_axi_awlen => m_axi_awlen, m_axi_awsize => m_axi_awsize,
            m_axi_awburst => m_axi_awburst, m_axi_awlock => m_axi_awlock, m_axi_awcache => m_axi_awcache,
            m_axi_awprot => m_axi_awprot, m_axi_awqos => m_axi_awqos, m_axi_awvalid => m_axi_awvalid,
            m_axi_awready => m_axi_awready, m_axi_wdata => m_axi_wdata, m_axi_wstrb => m_axi_wstrb,
            m_axi_wlast => m_axi_wlast, m_axi_wvalid => m_axi_wvalid, m_axi_wready => m_axi_wready,
            m_axi_bresp => m_axi_bresp, m_axi_bvalid => m_axi_bvalid, m_axi_bready => m_axi_bready);

    -- pragma translate_off
    -- wr_addr / wr_data / wr_strb serve both capture and commit: no new
    -- AW or W may be accepted on the commit clock
    process (clk) is
    begin
        if rising_edge(clk) then
            assert not (rst_n = '1' and wr_en = '1' and (aw_fire = '1' or w_fire = '1'))
                report "lite_core: CSR handshake on the commit clock" severity error;
        end if;
    end process;
    -- pragma translate_on

end architecture rtl;
