# axidmaZero - Arty A7-100T hardware test build (Vivado, non-project mode)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# Run through fpga/arty_a7/build.py, from the repository root:
#   vivado -mode batch -source fpga/arty_a7/scripts/build_arty.tcl \
#          -tclargs <fcapz dir> <generated header dir> <output dir> <jobs>

lassign $argv fcapz gen outdir jobs
set part xc7a100tcsg324-1
set top  axidmaz_arty_top
set_param general.maxThreads $jobs
file mkdir $outdir

set_property include_dirs [list $gen rtl $fcapz/rtl] [current_fileset]
read_verilog [list \
    rtl/axidmaz_mgmt_csr.v \
    fpga/arty_a7/rtl/axidmaz_arty_core.v \
    fpga/arty_a7/rtl/axidmaz_arty_top.v \
    $fcapz/rtl/jtag_tap/jtag_tap_xilinx7.v \
    $fcapz/rtl/fcapz_async_fifo.v \
    $fcapz/rtl/fcapz_ejtagaxi.v \
    $fcapz/rtl/fcapz_ejtagaxi_xilinx7.v \
]
read_xdc fpga/arty_a7/constraints/arty_a7.xdc

synth_design -top $top -part $part -flatten_hierarchy rebuilt
report_utilization -file $outdir/utilization_synth.rpt
opt_design
place_design
phys_opt_design
route_design
write_checkpoint -force $outdir/post_route.dcp
report_utilization -file $outdir/utilization_route.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $outdir/utilization_hier.rpt
report_timing_summary -file $outdir/timing.rpt

set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
puts "AXDZ_RESULT wns=$wns whs=$whs"
if {$wns < 0 || $whs < 0} {
    puts "AXDZ_RESULT timing=FAIL"
    exit 1
}
write_bitstream -force $outdir/$top.bit
puts "AXDZ_RESULT bitstream=$outdir/$top.bit"
