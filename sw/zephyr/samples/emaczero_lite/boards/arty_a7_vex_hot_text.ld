/*
 * axidmaZero - hot functions of the emaczero_lite sample on the Arty Vex shell
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * The functions the VexRiscv spends its time in under UDP RX, linked
 * together at the start of .text (EMACZ_APP_HOT_TEXT). The 32 KiB I-cache
 * is direct-mapped, so code from all over the image evicts itself; packed
 * into 14 KiB, these cannot evict each other, though interrupt handlers
 * and the functions left out still can. Functions not found are skipped
 * silently and a list made for older code moves the rest around, which can
 * cost as well as gain: after large changes, check an image with
 * emacz_zephyr's scripts/read_pc_samples.py hot-check and regenerate it.
 *
 * Generated from an app/perf/pc_sample.conf profile of the sample (RX flood
 * at 90 Mbit/s offered), saved with read_pc_samples.py read --save, then:
 *   read_pc_samples.py hot-ld --elf zephyr.elf --budget 30720 rx.json
 * RX only by choice: lists from the RX and TX profiles together (20 and
 * 27 KiB) measured 2-5 Mbit/s lower on RX, and on TX from 1.2 lower to
 * 0.4 higher.
 */
/* 80 functions, 14288 bytes, 100% of the samples */
__emz_hot_text_start = .;
*(.text.memcpy)
*(.text.emz_rx_refill)
*(.text.z_impl_k_mutex_lock)
*(.text.net_pkt_cursor_operate)
*(.text.emz_get_stats)
*(.text.net_if_ipv4_is_addr_bcast_raw)
*(.text.queue_insert)
*(.text.z_impl_k_mutex_unlock)
*(.text.ethernet_recv)
*(.text.net_if_ipv4_addr_lookup_raw)
*(.text.net_conn_input)
*(.text.net_ipv4_input)
*(.text.zsock_recv_dgram)
*(.text.processing_data)
*(.text.sys_clock_cycle_get_32)
*(.text.pkt_cursor_update)
*(.text.z_impl_k_queue_get)
*(.text.ipv4_is_broadcast_address)
*(.text.memset)
*(.text.net_pkt_get_contiguous_len)
*(.text.net_context_packet_received)
*(.text.net_buf_alloc_len)
*(.text.udp_sink_thread_fn)
*(.text.net_recv_data)
*(.text.net_pkt_unref)
*(.text.z_impl_zsock_recvfrom)
*(.text.pkt_cursor_jump)
*(.text.zvfs_get_fd_obj_and_vtable)
*(.text.net_pkt_remaining_data)
*(.text.pkt_alloc)
*(.text.z_impl_k_sem_give)
*(.text.emz_rx_thread)
*(.text.calc_chksum)
*(.text.net_buf_unref)
*(.text.net_pkt_get_data)
*(.text.need_calc_checksum)
*(.text.emz_rx_lend_destroy)
*(.text.memcmp)
*(.text.k_mem_slab_alloc)
*(.text.net_buf_pool_get)
*(.text.atomic_get)
*(.text.z_pend_curr)
*(.text.net_buf_alloc_with_data)
*(.text.k_mem_slab_free)
*(.text.net_pkt_append_buffer)
*(.text.ethernet_ip_recv)
*(.text.zsock_received_cb)
*(.text.sys_timepoint_calc)
*(.text.net_if_recv_data)
*(.text.net_udp_input)
*(.text.sys_timepoint_timeout)
*(.text.z_impl_k_condvar_signal)
*(.text.net_buf_simple_max_len)
*(.text.sink_publish)
*(.text.z_reschedule_irqlock)
*(.text.net_pkt_rx_alloc_on_iface)
*(.text.net_pkt_cursor_init)
*(.text.net_pkt_set_data)
*(.text.sock_recvfrom_vmeth)
*(.text.emz_get_capabilities)
*(.text.z_reschedule)
*(.text.k_is_in_isr)
*(.text.net_pkt_skip)
*(.text.z_thread_prio_set)
*(.text.net_if_get_by_iface)
*(.text.net_calc_chksum_ipv4)
*(.text.net_buf_simple_pull)
*(.text.net_ipv4_broadcast_address)
*(.text.fixed_data_alloc)
*(.text.net_context_get_option)
*(.text.str_out)
*(.text.update_perf_stats)
*(.text.z_impl_k_poll)
*(.text.k_queue_append)
*(.text.z_impl_atomic_cas)
*(.text.net_if_need_calc_rx_checksum)
*(.text.fixed_data_unref)
*(.text.net_buf_simple_init_with_data)
*(.text.net_rx_priority2tc)
*(.text.z_tick_sleep)
__emz_hot_text_end = .;
