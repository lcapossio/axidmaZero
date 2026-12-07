# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# Run from the repository root. Arguments: output directory, thread count,
# optional -mcdma, periods in ns.
lassign $argv out jobs
set periods [lrange $argv 2 end]
set mcdma [expr {[lindex $periods 0] eq "-mcdma"}]
if {$mcdma} {
    source tests/qor/amd_mcdma.tcl
    set periods [lrange $periods 1 end]
    set clocks {s_axi_lite_aclk s_axi_aclk}
} else {
    source tests/qor/amd_sg.tcl
    set clocks {s_axi_lite_aclk m_axi_sg_aclk m_axi_mm2s_aclk m_axi_s2mm_aclk}
}
set part xc7a100tcsg324-1
set_param general.maxThreads $jobs
file mkdir $out
create_project -force amd_sg $out -part $part
set_property target_language Verilog [current_project]
set ip [expr {$mcdma ? [make_amd_mcdma] : [make_amd_sg]}]
report_property $ip CONFIG.* -file $out/config.txt
generate_target synthesis $ip
synth_design -top axi_dma_0 -part $part -mode out_of_context
write_checkpoint -force $out/synth.dcp
close_design
foreach period $periods {
    open_checkpoint $out/synth.dcp
    create_clock -name clk -period $period [get_ports $clocks]
    opt_design
    place_design
    route_design
    report_utilization -file $out/${period}_util.rpt
    report_timing_summary -file $out/${period}_timing.rpt
    set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
    puts "AMD_OOC period=$period wns=$wns"
    close_design
}
