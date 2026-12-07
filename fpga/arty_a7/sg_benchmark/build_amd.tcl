# axidmaZero - matched-burst Arty BRAM benchmark
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0


set out [file normalize build/arty_sg/amd]
set src [file join [file dirname [info script]] amd]
set part xc7a100tcsg324-1
set top amd_arty_bram_top
set_param general.maxThreads 4
create_project -force amd_arty $out/project -part $part
set_property target_language Verilog [current_project]
source $src/amd_sg.tcl
set ip [make_amd_sg]
set_property generate_synth_checkpoint false [get_files -all *axi_dma_0.xci]
generate_target synthesis $ip
set_property include_dirs [list build/gen rtl fcapz/rtl $out/../shared] [current_fileset]
add_files -norecurse [list $src/$top.v $src/arty_full_test_ram.v $src/amd_stress_engine.v \
    fcapz/rtl/jtag_tap/jtag_tap_xilinx7.v fcapz/rtl/fcapz_async_fifo.v \
    fcapz/rtl/fcapz_ejtagaxi.v fcapz/rtl/fcapz_ejtagaxi_xilinx7.v]
add_files -fileset constrs_1 -norecurse fpga/arty_a7/constraints/arty_a7.xdc
set_property top $top [current_fileset]
update_compile_order -fileset sources_1
report_compile_order -used_in synthesis -file $out/compile_order.rpt
synth_design -top $top -part $part -flatten_hierarchy rebuilt
opt_design
place_design
phys_opt_design
route_design
report_route_status -file $out/route.rpt
report_utilization -file $out/util.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file $out/hier.rpt
report_timing_summary -file $out/timing.rpt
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
set_property BITSTREAM.CONFIG.USERID 0x414d4c33 [current_design]
write_bitstream -force $out/$top.bit
puts "AXDZ_RESULT bitstream=$out/$top.bit"
