# axidmaZero - Arty A7-100T lite core hardware test build (Vivado, non-project mode)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# Run through fpga/arty_a7/build.py --only bit-lite, from the repository root:
#   vivado -mode batch -source fpga/arty_a7/scripts/build_arty_lite.tcl \
#          -tclargs <fcapz dir> <generated header dir> <output dir> <jobs> <descriptor ring 0|1> <clock MHz 100|125|135> [<outstanding 1|2|4>] [<core verilog|vhdl>]
# vhdl builds the VHDL translation of the lite core (rtl/vhdl/) in place of
# the Verilog one; the rest of the harness stays Verilog.

lassign $argv fcapz gen outdir jobs ring mhz outst lang
if {$outst eq ""} { set outst 1 }
if {$lang eq ""} { set lang verilog }
set part xc7a100tcsg324-1
set top  axidmaz_arty_lite_top
set_param general.maxThreads $jobs
file mkdir $outdir

# emacZero's flat file list, paths relative to its root
set emac emacZero
set emac_src {}
set f [open $emac/rtl/eth_mac_sys.f r]
foreach line [split [read $f] "\n"] {
    set line [string trim $line]
    if {$line ne "" && [string index $line 0] ne "#"} {
        lappend emac_src $emac/$line
    }
}
close $f

set_property include_dirs [list $gen rtl $emac/rtl $fcapz/rtl] [current_fileset]
if {$lang eq "vhdl"} {
    read_vhdl -vhdl2008 [list \
        $gen/axidmazero_lite_pkg.vhd \
        rtl/vhdl/axidmaz_pkg.vhd \
        rtl/vhdl/axidmaz_lite_chan.vhd \
        rtl/vhdl/axidmaz_lite_tx.vhd \
        rtl/vhdl/axidmaz_lite_rx.vhd \
        rtl/vhdl/axidmaz_lite_mem.vhd \
        rtl/vhdl/axidmaz_lite_core.vhd \
    ]
} else {
    read_verilog [list \
        rtl/axidmaz_lite_chan.v \
        rtl/axidmaz_lite_tx.v \
        rtl/axidmaz_lite_rx.v \
        rtl/axidmaz_lite_mem.v \
        rtl/axidmaz_lite_core.v \
    ]
}
read_verilog [concat [list \
    fpga/arty_a7/rtl/axidmaz_arty_lite_core.v \
    fpga/arty_a7/rtl/axidmaz_arty_lite_top.v \
    $fcapz/rtl/jtag_tap/jtag_tap_xilinx7.v \
    $fcapz/rtl/fcapz_async_fifo.v \
    $fcapz/rtl/fcapz_ejtagaxi.v \
    $fcapz/rtl/fcapz_ejtagaxi_xilinx7.v \
] $emac_src]
read_xdc fpga/arty_a7/constraints/arty_a7.xdc
read_xdc fpga/arty_a7/constraints/arty_a7_eth.xdc

# The VHDL core checks its generics with asserts of severity failure (the
# Verilog's AXDZ_CHECK); Vivado acts on them only with -assert.
set assert_opt [expr {$lang eq "vhdl" ? "-assert" : ""}]
synth_design -top $top -part $part -flatten_hierarchy rebuilt -generic DESCRIPTOR_RING=$ring -generic CLK_MHZ=$mhz -generic OUTSTANDING=$outst {*}$assert_opt
report_utilization -file $outdir/utilization_synth.rpt
opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $outdir/post_route.dcp
report_utilization -file $outdir/utilization_route.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $outdir/utilization_hier.rpt
report_timing_summary -file $outdir/timing.rpt
report_timing -setup -max_paths 30 -nworst 1 -file $outdir/timing_paths.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
puts "AXDZ_RESULT wns=$wns whs=$whs"
if {$wns < 0 || $whs < 0} {
    puts "AXDZ_RESULT timing=FAIL"
    exit 1
}
write_bitstream -force $outdir/$top.bit
puts "AXDZ_RESULT bitstream=$outdir/$top.bit"
