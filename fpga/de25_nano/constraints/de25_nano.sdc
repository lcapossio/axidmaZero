# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# axidmaZero - DE25-Nano lite harness timing
# SPDX-License-Identifier: Apache-2.0

create_clock -name clk_50mhz -period 20.000 [get_ports {CLOCK1_50}]

# The virtual JTAG instance has its own TCK domain (constrained by Quartus);
# the fcapz bridge crosses it through its own synchronisers and async FIFOs.
derive_clock_uncertainty

# KEY[0] goes through a two-flop synchroniser; LEDR are static indicators
set_false_path -from [get_ports {KEY[*]}]
set_false_path -to [get_ports {LEDR[*]}]
