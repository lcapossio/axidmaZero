# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# Run from the repository root, with generated ABI and parameter headers.
lassign $argv out target gen
set root [pwd]
create_project -force sg_sim $out -part xc7a100tcsg324-1
set_property target_language Verilog [current_project]
set sim [get_filesets sim_1]
set_property include_dirs [list $root/build/gen $gen $root/rtl] $sim
if {$target eq "amd"} {
    source tests/qor/amd_sg.tcl
    generate_target simulation [make_amd_sg]
} elseif {$target eq "mcdma"} {
    source tests/qor/amd_mcdma.tcl
    generate_target simulation [make_amd_mcdma]
    set_property verilog_define {MCDMA_BENCH} $sim
} else {
    add_files -fileset sim_1 -norecurse [glob rtl/*.v]
    set_property verilog_define [expr {$target eq "lite" ? "LITE_BENCH" : "AXDZ_BENCH"}] $sim
}
add_files -fileset sim_1 -norecurse [glob tests/qor/*.sv]
set_property top sg_bench $sim
set_property xsim.simulate.runtime all $sim
launch_simulation -simset sim_1 -mode behavioral -scripts_only
