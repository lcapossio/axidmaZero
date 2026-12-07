# axidmaZero - Arty A7-100T Ethernet constraints (lite hardware test)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# The DP83848J in MII mode, read after arty_a7.xdc by build_arty_lite.tcl.
# The PHY gets its 25 MHz reference from the FPGA (ETH_REF_CLK) and drives
# both MII clocks.

set_property -dict {PACKAGE_PIN H14 IOSTANDARD LVCMOS33} [get_ports {ETH_TXD[0]}]
set_property -dict {PACKAGE_PIN J14 IOSTANDARD LVCMOS33} [get_ports {ETH_TXD[1]}]
set_property -dict {PACKAGE_PIN J13 IOSTANDARD LVCMOS33} [get_ports {ETH_TXD[2]}]
set_property -dict {PACKAGE_PIN H17 IOSTANDARD LVCMOS33} [get_ports {ETH_TXD[3]}]
set_property -dict {PACKAGE_PIN H15 IOSTANDARD LVCMOS33} [get_ports ETH_TX_EN]
set_property -dict {PACKAGE_PIN H16 IOSTANDARD LVCMOS33} [get_ports ETH_TX_CLK]
set_property -dict {PACKAGE_PIN D18 IOSTANDARD LVCMOS33} [get_ports {ETH_RXD[0]}]
set_property -dict {PACKAGE_PIN E17 IOSTANDARD LVCMOS33} [get_ports {ETH_RXD[1]}]
set_property -dict {PACKAGE_PIN E18 IOSTANDARD LVCMOS33} [get_ports {ETH_RXD[2]}]
set_property -dict {PACKAGE_PIN G17 IOSTANDARD LVCMOS33} [get_ports {ETH_RXD[3]}]
set_property -dict {PACKAGE_PIN G16 IOSTANDARD LVCMOS33} [get_ports ETH_RX_DV]
set_property -dict {PACKAGE_PIN C17 IOSTANDARD LVCMOS33} [get_ports ETH_RXERR]
set_property -dict {PACKAGE_PIN F15 IOSTANDARD LVCMOS33} [get_ports ETH_RX_CLK]
set_property -dict {PACKAGE_PIN G14 IOSTANDARD LVCMOS33} [get_ports ETH_CRS]
set_property -dict {PACKAGE_PIN D17 IOSTANDARD LVCMOS33} [get_ports ETH_COL]
set_property -dict {PACKAGE_PIN K13 IOSTANDARD LVCMOS33} [get_ports ETH_MDIO]
set_property -dict {PACKAGE_PIN F16 IOSTANDARD LVCMOS33} [get_ports ETH_MDC]
set_property -dict {PACKAGE_PIN G18 IOSTANDARD LVCMOS33} [get_ports ETH_REF_CLK]
set_property -dict {PACKAGE_PIN C16 IOSTANDARD LVCMOS33} [get_ports ETH_RSTN]

# MII clocks from the PHY, 25 MHz at 100 Mb/s
create_clock -period 40.000 -name eth_rx_clk [get_ports ETH_RX_CLK]
create_clock -period 40.000 -name eth_tx_clk [get_ports ETH_TX_CLK]

# DP83848 MII timing: RX data 10 ns setup / 10 ns hold around RX_CLK; TX
# data sampled by the PHY up to 25 ns after its TX_CLK edge (budget 10 ns)
set_input_delay  -clock eth_rx_clk -min 10.0 [get_ports {ETH_RXD[*] ETH_RX_DV ETH_RXERR}]
set_input_delay  -clock eth_rx_clk -max 30.0 [get_ports {ETH_RXD[*] ETH_RX_DV ETH_RXERR}]
set_output_delay -clock eth_tx_clk -min 0.0  [get_ports {ETH_TXD[*] ETH_TX_EN}]
set_output_delay -clock eth_tx_clk -max 10.0 [get_ports {ETH_TXD[*] ETH_TX_EN}]

# CRS and COL are asynchronous to every clock; MDIO, the PHY reset and the
# reference clock (a divided fabric register) are slow or untimed
set_false_path -from [get_ports {ETH_CRS ETH_COL}]
set_false_path -from [get_ports ETH_MDIO]
set_false_path -to   [get_ports {ETH_MDIO ETH_MDC ETH_RSTN ETH_REF_CLK}]

# emacZero crosses between the system and MII domains with gray-coded
# FIFOs and reset synchronizers
set_clock_groups -asynchronous -group [get_clocks -include_generated_clocks sys_clk] -group [get_clocks eth_rx_clk] \
    -group [get_clocks eth_tx_clk] -group [get_clocks tck_bscan]
set_false_path -quiet -to [get_pins -quiet -hierarchical -filter {NAME =~ *mii_if*rx_rst_n_s1_reg/CLR}]
set_false_path -quiet -to [get_pins -quiet -hierarchical -filter {NAME =~ *mii_if*tx_rst_n_s1_reg/CLR}]
