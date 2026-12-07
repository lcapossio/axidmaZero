# axidmaZero - Arty A7-100T VexRiscv shell with axidmaZero + emacZero
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# Run through fpga/arty_a7_vex/build.py, from the repository root:
#   vivado -mode batch -source fpga/arty_a7_vex/scripts/build_vex.tcl \
#          -tclargs <output dir> <generated header dir> <jobs> <impl 0|1> <lite 0|1> <jumbo 0|1>
#
# lite 1 puts the lite core in place of the stage-1 core
# (axidmaz_arty_eth_lite.v, one interrupt, 32-bit DMA master); the address
# map and interrupt lines stay the same.
#
# The block design is the emacz_zephyr VexRiscv shell
# (hardware/scripts/build_arty_a7_vex.py, emacz_zephyr dd8a3bc) with the
# AMD AXI DMA, its stream statistics block and the CPU liveness GPIOs
# replaced by axidmaz_arty_eth (axidmaZero + emacZero, one module):
#   VexRiscv-full (I$ 32 KiB, write-through D$), 1 KiB boot ROM at 0 that
#   jumps to DDR at 0x9000_0000, machine timer, UART, AXI INTC, MIG DDR3,
#   fcapz JTAG-to-AXI (host loader) and a CPU-only reset GPIO.
# Address map (CPU data bus and fcapz):
#   0x0200_0000  machine timer        0x4001_0000  GPIO (buttons)
#   0x4002_0000  CPU reset GPIO       0x4120_0000  INTC
#   0x41E0_0000  axidmaZero (64 KiB)  0x4060_0000  UART
#   0x44A0_0000  emacZero (4 KiB)     0x8004_0000  scratch BRAM (32 KiB)
#   0x9000_0000  DDR3 (256 MiB); the DMA master sees DDR only
# INTC lines (level unless noted): 0 UART, 1 GPIO (edge), 2 axidmaZero,
# 3 unused, 4 emacZero.

lassign $argv outdir gen jobs impl lite jumbo
set part xc7a100tcsg324-1
set top  arty_a7_100t_axdz
set root [pwd]
set_param general.maxThreads $jobs
file mkdir $outdir
cd $outdir

create_project $top . -part $part -force
set_property target_language Verilog [current_project]
set_property simulator_language Verilog [current_project]
set_property verilog_define {XILINX_7SERIES XILINX_XPM} [current_fileset]

if {$lite} {
    set core_rtl {lite_chan lite_tx lite_rx lite_mem lite_core}
    set eth_mod  axidmaz_arty_eth_lite
    set eth_vh   axidmaz_arty_lite_params.vh
} else {
    set core_rtl {fifo queue_csr desc_check sq_fetch tx_sched tx_buf pkt_out pkt_in rx_port rx_sched cq_pub txq rxq
                  cmd_arb rd_mover wr_mover watchdog counters mgmt_csr q_mover sq_serial sq_store core}
    set eth_mod  axidmaz_arty_eth
    set eth_vh   axidmaz_arty_params.vh
}
foreach s $core_rtl { read_verilog [file join $root rtl axidmaz_$s.v] }
set fh [open [file join $root emacZero rtl eth_mac_sys.f] r]
foreach line [split [read $fh] "\n"] {
    set line [string trim $line]
    if {$line ne "" && [string index $line 0] ne "#"} { read_verilog [file join $root emacZero $line] }
}
close $fh
foreach f [list VexRiscvAxi4.v vexriscv_full_axi_wrapper.v boot_bram_rv32.v riscv_mtimer.v clock_root_100m.v \
           $eth_mod.v] {
    read_verilog [file join $root fpga arty_a7_vex rtl $f]
}
foreach f {reset_sync.v dpram.v fcapz_async_fifo.v trig_compare.v jtag_reg_iface.v jtag_pipe_iface.v
           jtag_burst_read.v fcapz_regbus_mux.v fcapz_ejtagaxi.v fcapz_ejtagaxi_xilinx7.v
           jtag_tap/jtag_tap_xilinx7.v} {
    read_verilog [file join $root fcapz rtl $f]
}
# module references only see include files that are part of the project
# (creating the dma_eth reference logs a syntax CRITICAL WARNING on
# axidmaz_arty_params.vh: the port scan parses the parameter-list fragment
# on its own; synthesis includes it where it belongs, see the parameter
# bindings in the log)
add_files -norecurse [concat [glob [file join $root rtl *.vh]] [glob [file join $gen *.vh]] \
    [list [file join [pwd] $eth_vh] [file join $root emacZero rtl version.vh] \
          [file join $root fcapz rtl fcapz_version.vh]]]
set_property file_type {Verilog Header} [get_files *.vh]
set_property include_dirs [list [pwd] $gen [file join $root rtl] [file join $root emacZero rtl] \
    [file join $root fcapz rtl]] [current_fileset]
read_xdc [file join $root fpga arty_a7_vex xdc arty_a7_100t.xdc]

create_bd_design $top

# -------- top-level ports (match the XDC) --------
create_bd_port -dir I -type clk -freq_hz 100000000 CLK100MHZ
create_bd_port -dir I -type rst BTN0
set_property -dict [list CONFIG.POLARITY ACTIVE_HIGH] [get_bd_ports BTN0]
create_bd_port -dir O UART_TXD
create_bd_port -dir O -from 3 -to 0 ETH_TXD
create_bd_port -dir O ETH_TX_EN
create_bd_port -dir I ETH_TX_CLK
create_bd_port -dir I -from 3 -to 0 ETH_RXD
create_bd_port -dir I ETH_RX_DV
create_bd_port -dir I ETH_RXERR
create_bd_port -dir I ETH_RX_CLK
create_bd_port -dir I ETH_CRS
create_bd_port -dir I ETH_COL
create_bd_port -dir O ETH_MDC
create_bd_port -dir IO ETH_MDIO
create_bd_port -dir O ETH_REF_CLK
create_bd_port -dir O ETH_RSTN
create_bd_port -dir O -from 13 -to 0 ddr3_addr
create_bd_port -dir O -from 2 -to 0 ddr3_ba
create_bd_port -dir O ddr3_cas_n
create_bd_port -dir O -from 0 -to 0 ddr3_ck_n
create_bd_port -dir O -from 0 -to 0 ddr3_ck_p
create_bd_port -dir O -from 0 -to 0 ddr3_cke
create_bd_port -dir O -from 0 -to 0 ddr3_cs_n
create_bd_port -dir O -from 1 -to 0 ddr3_dm
create_bd_port -dir IO -from 15 -to 0 ddr3_dq
create_bd_port -dir IO -from 1 -to 0 ddr3_dqs_n
create_bd_port -dir IO -from 1 -to 0 ddr3_dqs_p
create_bd_port -dir O -from 0 -to 0 ddr3_odt
create_bd_port -dir O ddr3_ras_n
create_bd_port -dir O ddr3_reset_n
create_bd_port -dir O ddr3_we_n

# -------- cells --------
create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst
create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 mig_rst
create_bd_cell -type module -reference clock_root_100m clock_root
create_bd_cell -type module -reference vexriscv_full_axi_wrapper cpu
create_bd_cell -type module -reference boot_bram_rv32 bootrom
create_bd_cell -type module -reference riscv_mtimer mtimer
create_bd_cell -type module -reference $eth_mod dma_eth
if {$jumbo eq "1"} {
    set_property CONFIG.DMA_LOOPBACK 1 [get_bd_cells dma_eth]
}
create_bd_cell -type module -reference fcapz_ejtagaxi_xilinx7 fcapz_axi

# instruction fetch: boot ROM + DDR (SmartConnect adapts the read-only master)
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 ibus_ic
set_property -dict [list CONFIG.NUM_SI 1 CONFIG.NUM_MI 2 CONFIG.NUM_CLKS 1] [get_bd_cells ibus_ic]
# data bus and fcapz -> peripherals + DDR
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_interconnect:2.1 ctrl_axi_ic
set_property -dict [list CONFIG.NUM_SI 2 CONFIG.NUM_MI 10] [get_bd_cells ctrl_axi_ic]
# R-channel slice on the CPU data bus: breaks the xbar R mux -> D$ ->
# I$ tag RAM address path (emacz_zephyr timing fix)
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_register_slice:2.1 dbus_r_slice
set_property -dict [list CONFIG.REG_AW {0} CONFIG.REG_AR {0} CONFIG.REG_W {0} CONFIG.REG_R {1} CONFIG.REG_B {0}] \
    [get_bd_cells dbus_r_slice]
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_register_slice:2.1 fcapz_axi_slice
# DDR: the DMA master, the data bus and instruction fetch into MIG; the
# SmartConnect also crosses into MIG's ui_clk
create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 ddr_axi_ic
set_property -dict [list CONFIG.NUM_SI 3 CONFIG.NUM_MI 1 CONFIG.NUM_CLKS 2] [get_bd_cells ddr_axi_ic]

create_bd_cell -type ip -vlnv xilinx.com:ip:axi_bram_ctrl:4.1 bram_ctrl_cpu
set_property -dict [list CONFIG.SINGLE_PORT_BRAM 1 CONFIG.DATA_WIDTH 32] [get_bd_cells bram_ctrl_cpu]
create_bd_cell -type ip -vlnv xilinx.com:ip:blk_mem_gen:8.4 bram
set_property -dict [list CONFIG.Memory_Type True_Dual_Port_RAM CONFIG.Use_Byte_Write_Enable true CONFIG.Byte_Size 8 \
    CONFIG.Write_Depth_A 8192 CONFIG.Enable_32bit_Address true] [get_bd_cells bram]

create_bd_cell -type ip -vlnv xilinx.com:ip:mig_7series:4.2 mig_ddr
set_property -dict [list CONFIG.XML_INPUT_FILE [file join $root fpga arty_a7_vex mig arty_a7_100t_mig.prj] \
    CONFIG.RESET_BOARD_INTERFACE Custom CONFIG.MIG_DONT_TOUCH_PARAM Custom] [get_bd_cells mig_ddr]

create_bd_cell -type ip -vlnv xilinx.com:ip:axi_uartlite:2.0 uart
set_property -dict [list CONFIG.C_BAUDRATE 115200 CONFIG.C_DATA_BITS 8] [get_bd_cells uart]
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 gpio
set_property -dict [list CONFIG.C_GPIO_WIDTH 2 CONFIG.C_ALL_INPUTS 1 CONFIG.C_INTERRUPT_PRESENT 1] [get_bd_cells gpio]
# C_KIND_OF_INTR: 1 = edge per line; only the GPIO (line 1) is edge
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_intc:4.1 intc
set_property -dict [list CONFIG.C_KIND_OF_INTR 0x00000002] [get_bd_cells intc]
# CPU-only reset for the host loader; held from configuration (bit 0 = 1)
# so the CPU cannot fetch from DDR before an image is there
create_bd_cell -type ip -vlnv xilinx.com:ip:axi_gpio:2.0 cpu_reset_gpio
set_property -dict [list CONFIG.C_GPIO_WIDTH 1 CONFIG.C_ALL_INPUTS 0 CONFIG.C_ALL_OUTPUTS 1 \
    CONFIG.C_DOUT_DEFAULT 0x00000001] [get_bd_cells cpu_reset_gpio]
create_bd_cell -type ip -vlnv xilinx.com:ip:util_vector_logic:2.0 host_reset_inv
set_property -dict [list CONFIG.C_SIZE 1 CONFIG.C_OPERATION not] [get_bd_cells host_reset_inv]
create_bd_cell -type ip -vlnv xilinx.com:ip:util_vector_logic:2.0 cpu_reset_and
set_property -dict [list CONFIG.C_SIZE 1 CONFIG.C_OPERATION and] [get_bd_cells cpu_reset_and]
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 irq_concat
set_property -dict [list CONFIG.NUM_PORTS 5] [get_bd_cells irq_concat]
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 const0
set_property -dict [list CONFIG.CONST_WIDTH 1 CONFIG.CONST_VAL 0] [get_bd_cells const0]
create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 const1
set_property -dict [list CONFIG.CONST_WIDTH 1 CONFIG.CONST_VAL 1] [get_bd_cells const1]

# -------- clocks: clk100 for the SoC, clk25 for the PHY, ui_clk for MIG --------
set clk100 [get_bd_pins clock_root/clk100]
connect_bd_net [get_bd_ports CLK100MHZ] [get_bd_pins clock_root/clk_in]
connect_bd_net $clk100 [get_bd_pins mig_ddr/sys_clk_i]
connect_bd_net [get_bd_pins mig_ddr/ui_addn_clk_0] [get_bd_pins mig_ddr/clk_ref_i]
connect_bd_net $clk100 [get_bd_pins rst/slowest_sync_clk]
connect_bd_net [get_bd_pins mig_ddr/ui_clk] [get_bd_pins mig_rst/slowest_sync_clk]
foreach p {cpu/aclk bootrom/aclk mtimer/aclk ibus_ic/aclk ddr_axi_ic/aclk bram_ctrl_cpu/s_axi_aclk
           uart/s_axi_aclk gpio/s_axi_aclk intc/s_axi_aclk cpu_reset_gpio/s_axi_aclk dma_eth/clk
           fcapz_axi/axi_clk fcapz_axi_slice/aclk dbus_r_slice/aclk} {
    connect_bd_net $clk100 [get_bd_pins $p]
}
connect_bd_net [get_bd_pins clock_root/clk25] [get_bd_pins dma_eth/phy_ref_clk_25]
connect_bd_net [get_bd_pins mig_ddr/ui_clk] [get_bd_pins ddr_axi_ic/aclk1]
foreach p [get_bd_pins ctrl_axi_ic/*ACLK] { connect_bd_net $clk100 $p }

# -------- resets: the SoC leaves reset after MIG calibration --------
connect_bd_net [get_bd_ports BTN0] [get_bd_pins rst/ext_reset_in]
connect_bd_net [get_bd_ports BTN0] [get_bd_pins mig_rst/ext_reset_in]
connect_bd_net [get_bd_ports BTN0] [get_bd_pins mig_ddr/sys_rst]
connect_bd_net [get_bd_pins const1/dout] [get_bd_pins rst/aux_reset_in]
connect_bd_net [get_bd_pins const1/dout] [get_bd_pins mig_rst/aux_reset_in]
connect_bd_net [get_bd_pins mig_ddr/init_calib_complete] [get_bd_pins rst/dcm_locked]
connect_bd_net [get_bd_pins mig_ddr/mmcm_locked] [get_bd_pins mig_rst/dcm_locked]
set aresetn [get_bd_pins rst/peripheral_aresetn]
connect_bd_net [get_bd_pins cpu_reset_gpio/gpio_io_o] [get_bd_pins host_reset_inv/Op1]
connect_bd_net $aresetn [get_bd_pins cpu_reset_and/Op1]
connect_bd_net [get_bd_pins host_reset_inv/Res] [get_bd_pins cpu_reset_and/Op2]
connect_bd_net [get_bd_pins cpu_reset_and/Res] [get_bd_pins cpu/aresetn]
foreach p {bootrom/aresetn mtimer/aresetn ibus_ic/aresetn ddr_axi_ic/aresetn bram_ctrl_cpu/s_axi_aresetn
           uart/s_axi_aresetn gpio/s_axi_aresetn intc/s_axi_aresetn cpu_reset_gpio/s_axi_aresetn dma_eth/rst_n
           fcapz_axi_slice/aresetn dbus_r_slice/aresetn} {
    connect_bd_net $aresetn [get_bd_pins $p]
}
foreach p [get_bd_pins ctrl_axi_ic/*ARESETN] { connect_bd_net $aresetn $p }
connect_bd_net [get_bd_pins rst/peripheral_reset] [get_bd_pins fcapz_axi/axi_rst]
connect_bd_net [get_bd_pins mig_rst/peripheral_aresetn] [get_bd_pins mig_ddr/aresetn]

# -------- AXI --------
connect_bd_intf_net [get_bd_intf_pins cpu/M_AXI_IBUS] [get_bd_intf_pins ibus_ic/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins ibus_ic/M00_AXI] [get_bd_intf_pins bootrom/S_AXI]
connect_bd_intf_net [get_bd_intf_pins ibus_ic/M01_AXI] [get_bd_intf_pins ddr_axi_ic/S02_AXI]
connect_bd_intf_net [get_bd_intf_pins cpu/M_AXI_DBUS] [get_bd_intf_pins dbus_r_slice/S_AXI]
connect_bd_intf_net [get_bd_intf_pins dbus_r_slice/M_AXI] [get_bd_intf_pins ctrl_axi_ic/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins fcapz_axi/M_AXI] [get_bd_intf_pins fcapz_axi_slice/S_AXI]
connect_bd_intf_net [get_bd_intf_pins fcapz_axi_slice/M_AXI] [get_bd_intf_pins ctrl_axi_ic/S01_AXI]
connect_bd_intf_net [get_bd_intf_pins dma_eth/M_AXI] [get_bd_intf_pins ddr_axi_ic/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M00_AXI] [get_bd_intf_pins uart/S_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M01_AXI] [get_bd_intf_pins mtimer/S_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M02_AXI] [get_bd_intf_pins gpio/S_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M03_AXI] [get_bd_intf_pins dma_eth/S_AXI_MAC]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M04_AXI] [get_bd_intf_pins dma_eth/S_AXI_DMA]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M05_AXI] [get_bd_intf_pins bram_ctrl_cpu/S_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M06_AXI] [get_bd_intf_pins cpu_reset_gpio/S_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M07_AXI] [get_bd_intf_pins ddr_axi_ic/S01_AXI]
connect_bd_intf_net [get_bd_intf_pins ctrl_axi_ic/M08_AXI] [get_bd_intf_pins intc/s_axi]
# M09 is unused (kept so the interconnect has a spare port for a debug block)
connect_bd_intf_net [get_bd_intf_pins ddr_axi_ic/M00_AXI] [get_bd_intf_pins mig_ddr/S_AXI]
connect_bd_intf_net [get_bd_intf_pins bram_ctrl_cpu/BRAM_PORTA] [get_bd_intf_pins bram/BRAM_PORTA]

# -------- interrupts --------
connect_bd_net [get_bd_pins uart/interrupt] [get_bd_pins irq_concat/In0]
connect_bd_net [get_bd_pins gpio/ip2intc_irpt] [get_bd_pins irq_concat/In1]
connect_bd_net [get_bd_pins dma_eth/irq_dma] [get_bd_pins irq_concat/In2]
connect_bd_net [get_bd_pins const0/dout] [get_bd_pins irq_concat/In3]
connect_bd_net [get_bd_pins dma_eth/irq_mac] [get_bd_pins irq_concat/In4]
connect_bd_net [get_bd_pins irq_concat/dout] [get_bd_pins intc/intr]
connect_bd_net [get_bd_pins intc/irq] [get_bd_pins cpu/externalInterrupt]
connect_bd_net [get_bd_pins mtimer/timer_irq] [get_bd_pins cpu/timerInterrupt]

# -------- pins --------
foreach {pin port} {eth_txd ETH_TXD eth_tx_en ETH_TX_EN eth_mdc ETH_MDC eth_ref_clk ETH_REF_CLK eth_rstn ETH_RSTN} {
    connect_bd_net [get_bd_pins dma_eth/$pin] [get_bd_ports $port]
}
foreach {pin port} {eth_tx_clk ETH_TX_CLK eth_rxd ETH_RXD eth_rx_dv ETH_RX_DV eth_rxerr ETH_RXERR
                    eth_rx_clk ETH_RX_CLK eth_crs ETH_CRS eth_col ETH_COL} {
    connect_bd_net [get_bd_ports $port] [get_bd_pins dma_eth/$pin]
}
connect_bd_net [get_bd_pins dma_eth/eth_mdio] [get_bd_ports ETH_MDIO]
connect_bd_net [get_bd_pins uart/tx] [get_bd_ports UART_TXD]
foreach p {addr ba cas_n ck_n ck_p cke cs_n dm dq dqs_n dqs_p odt ras_n reset_n we_n} {
    connect_bd_net [get_bd_pins mig_ddr/ddr3_$p] [get_bd_ports ddr3_$p]
}

# -------- address map --------
proc map_seg {space seg offset range} {
    set as [get_bd_addr_spaces -quiet $space]
    set ss [get_bd_addr_segs -quiet $seg]
    if {[llength $as] != 1 || [llength $ss] != 1} {
        puts "AXDZ_ERROR cannot map $seg into $space"
        exit 1
    }
    assign_bd_address -target_address_space $as -offset $offset -range $range $ss
}
map_seg cpu/M_AXI_IBUS bootrom/S_AXI/reg0 0x00000000 0x00000400
map_seg cpu/M_AXI_IBUS mig_ddr/memmap/memaddr 0x90000000 0x10000000
foreach space {cpu/M_AXI_DBUS fcapz_axi/m_axi} {
    map_seg $space uart/S_AXI/Reg 0x40600000 0x00010000
    map_seg $space mtimer/S_AXI/reg0 0x02000000 0x00010000
    map_seg $space gpio/S_AXI/Reg 0x40010000 0x00010000
    map_seg $space dma_eth/S_AXI_MAC/reg0 0x44A00000 0x00001000
    map_seg $space dma_eth/S_AXI_DMA/reg0 0x41E00000 0x00010000
    map_seg $space bram_ctrl_cpu/S_AXI/Mem0 0x80040000 0x00008000
    map_seg $space cpu_reset_gpio/S_AXI/Reg 0x40020000 0x00010000
    map_seg $space intc/S_AXI/Reg 0x41200000 0x00010000
    map_seg $space mig_ddr/memmap/memaddr 0x90000000 0x10000000
}
map_seg dma_eth/M_AXI mig_ddr/memmap/memaddr 0x90000000 0x10000000

validate_bd_design
save_bd_design
set bd [get_files $top.bd]
set_property synth_checkpoint_mode None $bd
generate_target all $bd
add_files -norecurse [make_wrapper -files $bd -top]
set_property top ${top}_wrapper [current_fileset]
update_compile_order -fileset sources_1
puts "AXDZ_RESULT bd=ok"

if {$impl} {
    file mkdir reports
    synth_design -top ${top}_wrapper -part $part
    report_utilization -file reports/utilization_synth.rpt
    # Start with the default implementation.
    opt_design
    place_design
    phys_opt_design
    route_design
    set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
    set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
    if {$jumbo eq "1" && ($wns < 0 || $whs < 0)} {
        phys_opt_design -directive Explore
        set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
        set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
    }
    write_checkpoint -force ${top}_routed.dcp
    report_utilization -file reports/utilization_route.rpt
    report_utilization -hierarchical -hierarchical_depth 4 -file reports/utilization_hier.rpt
    report_timing_summary -file reports/timing.rpt
    puts "AXDZ_RESULT wns=$wns whs=$whs"
    if {$wns < 0 || $whs < 0} {
        puts "AXDZ_RESULT timing=FAIL"
        exit 1
    }
    write_bitstream -force ${top}.bit
    puts "AXDZ_RESULT bitstream=[pwd]/${top}.bit"
}
