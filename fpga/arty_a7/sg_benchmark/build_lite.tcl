# axidmaZero - matched-burst Arty BRAM benchmark
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0


set out [file normalize build/arty_sg/lite]
set src [file join [file dirname [info script]] lite]
set part xc7a100tcsg324-1
set top lite_arty_bram_top
set_param general.maxThreads 4
set_property include_dirs [list build/gen rtl fcapz/rtl $out/../shared] [current_fileset]
read_verilog [concat [list rtl/axidmaz_lite_chan.v rtl/axidmaz_lite_core.v rtl/axidmaz_lite_mem.v rtl/axidmaz_lite_tx.v rtl/axidmaz_lite_rx.v] [list $src/$top.v $src/arty_full_test_ram.v $src/lite_stress_engine.v $src/lite_fixture_axi_split.v \
    fcapz/rtl/jtag_tap/jtag_tap_xilinx7.v fcapz/rtl/fcapz_async_fifo.v \
    fcapz/rtl/fcapz_ejtagaxi.v fcapz/rtl/fcapz_ejtagaxi_xilinx7.v]]
read_xdc fpga/arty_a7/constraints/arty_a7.xdc
synth_design -top $top -part $part -flatten_hierarchy rebuilt
opt_design
place_design -directive Explore
phys_opt_design -directive AggressiveExplore
route_design -directive Explore
set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
puts "AXDZ_RESULT wns=$wns whs=$whs"
if {$wns < 0 || $whs < 0} {
    phys_opt_design -directive Explore
    set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
    set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
    report_timing_summary -file $out/timing.rpt
    puts "AXDZ_RESULT post_opt wns=$wns whs=$whs"
    if {$wns < 0 || $whs < 0} { error "BRAM stress harness timing failed" }
}
report_route_status -file $out/route.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $out/hier.rpt
report_utilization -file $out/util.rpt
report_timing_summary -file $out/timing.rpt
set_property BITSTREAM.CONFIG.USERID 0x4c495439 [current_design]
write_bitstream -force $out/$top.bit
puts "AXDZ_RESULT bitstream=$out/$top.bit"
