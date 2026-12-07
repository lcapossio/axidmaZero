# axidmaZero - DE25-Nano lite core hardware test build (Quartus Pro)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# Run through fpga/de25_nano/build.py, from the repository root:
#   quartus_sh -t fpga/de25_nano/scripts/build_de25_lite.tcl \
#       <fcapz dir> <generated header dir> <output dir> <descriptor ring 0|1> <outstanding 1|2|4>

lassign $quartus(args) fcapz gen outdir ring outst
set top  axidmaz_de25_lite_top
set name axidmaz_de25_lite
set root [pwd]

file mkdir $outdir
project_new -overwrite -revision $name $outdir/$name

set_global_assignment -name FAMILY "Agilex 5"
set_global_assignment -name DEVICE A5EB013BB23BE4SR1
set_global_assignment -name TOP_LEVEL_ENTITY $top
set_global_assignment -name PROJECT_OUTPUT_DIRECTORY $outdir
set_global_assignment -name SEARCH_PATH $gen
set_global_assignment -name SEARCH_PATH $root/rtl
set_global_assignment -name SEARCH_PATH $root/emacZero/rtl
set_global_assignment -name SEARCH_PATH $fcapz/rtl
set_parameter -name DESCRIPTOR_RING $ring
set_parameter -name OUTSTANDING $outst

# pins (Terasic DE25-Nano user manual, as in fcapz/examples/de25_nano)
set_location_assignment PIN_V16 -to CLOCK1_50
set_instance_assignment -name IO_STANDARD "3.3-V LVCMOS" -to CLOCK1_50
set_location_assignment PIN_C8  -to KEY[0]
set_location_assignment PIN_C11 -to KEY[1]
set_instance_assignment -name IO_STANDARD "3.3-V LVCMOS" -to KEY[0]
set_instance_assignment -name IO_STANDARD "3.3-V LVCMOS" -to KEY[1]
set leds {DF35 DJ32 DN22 DP23 DN25 DP25 DJ27 DP30}
for {set i 0} {$i < 8} {incr i} {
    set_location_assignment PIN_[lindex $leds $i] -to LEDR[$i]
    set_instance_assignment -name IO_STANDARD "1.1 V" -to LEDR[$i]
}

# emacZero's flat file list, paths relative to its root
set emac_src {}
set f [open $root/emacZero/rtl/eth_mac_sys.f r]
foreach line [split [read $f] "\n"] {
    set line [string trim $line]
    if {$line ne "" && [string index $line 0] ne "#"} { lappend emac_src $root/emacZero/$line }
}
close $f

foreach src [concat [list \
    $root/rtl/axidmaz_lite_chan.v \
    $root/rtl/axidmaz_lite_tx.v \
    $root/rtl/axidmaz_lite_rx.v \
    $root/rtl/axidmaz_lite_mem.v \
    $root/rtl/axidmaz_lite_core.v \
    $root/fpga/arty_a7/rtl/axidmaz_arty_lite_core.v \
    $root/fpga/de25_nano/rtl/axidmaz_de25_lite_top.v \
    $fcapz/rtl/jtag_tap/jtag_tap_intel.v \
    $fcapz/rtl/fcapz_async_fifo.v \
    $fcapz/rtl/fcapz_ejtagaxi.v \
    $fcapz/rtl/fcapz_ejtagaxi_intel.v \
] $emac_src] {
    set_global_assignment -name VERILOG_FILE $src
}
set_global_assignment -name SDC_FILE $root/fpga/de25_nano/constraints/de25_nano.sdc

load_package flow
execute_flow -compile
project_close
puts "AXDZ_RESULT sof=$outdir/$name.sof"
