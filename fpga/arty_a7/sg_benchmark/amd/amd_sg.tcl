# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# AXI DMA 7.1 benchmark configuration for aligned Ethernet packet buffers.
proc make_amd_sg {} {
    create_ip -name axi_dma -vendor xilinx.com -library ip -version 7.1 -module_name axi_dma_0
    set ip [get_ips axi_dma_0]
    set_property -dict [list CONFIG.c_include_sg 1 CONFIG.c_include_mm2s 1 CONFIG.c_include_s2mm 1 \
        CONFIG.c_m_axi_mm2s_data_width 32 CONFIG.c_m_axi_s2mm_data_width 32 \
        CONFIG.c_m_axis_mm2s_tdata_width 32 CONFIG.c_s_axis_s2mm_tdata_width 32 \
        CONFIG.c_include_mm2s_dre 0 CONFIG.c_include_s2mm_dre 0 \
        CONFIG.c_include_mm2s_sf 1 CONFIG.c_include_s2mm_sf 1 \
        CONFIG.c_mm2s_burst_size 32 CONFIG.c_s2mm_burst_size 32 \
        CONFIG.c_sg_include_stscntrl_strm 0 CONFIG.c_sg_length_width 11 CONFIG.c_addr_width 32 \
        CONFIG.c_prmry_is_aclk_async 0 CONFIG.c_single_interface 0 CONFIG.c_enable_multi_channel 0] $ip
    foreach {property expect} {
        c_include_sg 1
        c_m_axi_mm2s_data_width 32 c_m_axi_s2mm_data_width 32
        c_m_axis_mm2s_tdata_width 32 c_s_axis_s2mm_tdata_width 32
        c_mm2s_burst_size 32 c_s2mm_burst_size 32
    } {
        set actual [get_property CONFIG.$property $ip]
        if {$actual ne $expect} { error "AMD $property=$actual, expected $expect" }
        puts "AXDZ_AMD_CONFIG $property=$actual"
    }
    return $ip
}
