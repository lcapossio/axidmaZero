# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# Match the two-queue Full core: one channel per direction, synchronous clocks.
proc make_amd_mcdma {} {
    create_ip -name axi_mcdma -vendor xilinx.com -library ip -version 1.2 -module_name axi_dma_0
    set ip [get_ips axi_dma_0]
    set_property -dict {
        CONFIG.c_num_mm2s_channels 1 CONFIG.c_num_s2mm_channels 1
        CONFIG.c_m_axi_mm2s_data_width 32 CONFIG.c_m_axi_s2mm_data_width 32
        CONFIG.c_m_axis_mm2s_tdata_width 8 CONFIG.c_s_axis_s2mm_tdata_width 8
        CONFIG.c_include_mm2s_dre 0 CONFIG.c_include_s2mm_dre 0
        CONFIG.c_include_mm2s_sf 1 CONFIG.c_include_s2mm_sf 1
        CONFIG.c_mm2s_burst_size 16 CONFIG.c_s2mm_burst_size 16
        CONFIG.c_sg_include_stscntrl_strm 0 CONFIG.c_sg_length_width 11 CONFIG.c_addr_width 32
        CONFIG.c_prmry_is_aclk_async 0 CONFIG.c_single_interface 0
        CONFIG.C_ETHERNET_DMA 1
    } $ip
    return $ip
}
