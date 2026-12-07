# axidmaZero - out-of-context resource/Fmax run of one block on Agilex 5 (Quartus Pro)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# Run through fpga/de25_nano/build.py --ooc, from the repository root:
#   quartus_sh -t fpga/de25_nano/scripts/ooc_de25.tcl <generated header dir> <output dir> <top> <period ns> NAME=VALUE ...
# Every port but clk is a virtual pin (no I/O timing, as in the Vivado
# out-of-context runs); clk gets the period.

set args $quartus(args)
lassign $args gen outdir top period
set generics [lrange $args 4 end]
set root [pwd]

file mkdir $outdir
project_new -overwrite -revision $top $outdir/$top
set_global_assignment -name FAMILY "Agilex 5"
set_global_assignment -name DEVICE A5EB013BB23BE4SR1
set_global_assignment -name TOP_LEVEL_ENTITY $top
set_global_assignment -name PROJECT_OUTPUT_DIRECTORY $outdir
set_global_assignment -name SEARCH_PATH $gen
set_global_assignment -name SEARCH_PATH $root/rtl
foreach g $generics {
    lassign [split $g =] k v
    set_parameter -name $k $v
}
foreach src [glob $root/rtl/axidmaz_lite_*.v] {
    set_global_assignment -name VERILOG_FILE $src
}
set_instance_assignment -name VIRTUAL_PIN ON -to *
set_instance_assignment -name VIRTUAL_PIN OFF -to clk

set sdc [file join $outdir ooc.sdc]
set f [open $sdc w]
puts $f "create_clock -name clk -period $period \[get_ports clk\]"
puts $f "derive_clock_uncertainty"
close $f
set_global_assignment -name SDC_FILE $sdc

load_package flow
execute_flow -compile
project_close
