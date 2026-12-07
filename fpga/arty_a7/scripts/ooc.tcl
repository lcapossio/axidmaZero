# axidmaZero - out-of-context resource and Fmax runs of the RTL blocks
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# One synthesis + place + route per (block, reference profile), clock
# constrained tighter than the block can run, so that
# Fmax = 1000 / (period - WNS). build.py reads the utilization reports.
# Run through fpga/arty_a7/build.py, from the repository root:
#   vivado -mode batch -source fpga/arty_a7/scripts/ooc.tcl \
#          -tclargs <runs.tcl> <generated header dir> <output dir> <jobs> ?phys-opt?

lassign $argv runs gen outdir jobs phys_opt
set part xc7a100tcsg324-1
set_param general.maxThreads $jobs
file mkdir $outdir
source $runs         ;# sets RUNS: list of {top profile period generics}, generics = NAME=VALUE ...

foreach run $RUNS {
    lassign $run top name period generics
    close_project -quiet
    create_project -in_memory -part $part
    set_property include_dirs [list $gen rtl] [current_fileset]
    read_verilog [glob rtl/*.v]
    set gargs [list]
    foreach g $generics { lappend gargs -generic $g }
    synth_design -top $top -part $part -mode out_of_context {*}$gargs
    create_clock -name clk -period $period [get_ports clk]
    opt_design
    place_design
    if {$phys_opt eq "1"} {
        phys_opt_design -directive AggressiveExplore
        route_design -directive Explore
    } else {
        route_design
    }
    set tag ${top}_${name}
    report_utilization -file $outdir/${tag}_util.rpt
    report_utilization -hierarchical -hierarchical_depth 3 -file $outdir/${tag}_hier.rpt
    report_timing_summary -file $outdir/${tag}_timing.rpt
    # the worst path to each of the 1000 worst endpoints, one line each
    report_timing -setup -max_paths 1000 -nworst 1 -unique_pins -path_type summary -file $outdir/${tag}_paths.rpt
    # the 10 worst in full, logic levels and nets
    report_timing -setup -max_paths 10 -nworst 1 -path_type full -file $outdir/${tag}_detail.rpt
    set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
    puts "AXDZ_OOC top=$top profile=$name period=$period wns=$wns util=$outdir/${tag}_util.rpt"
}
