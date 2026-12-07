# axidmaZero - emacz_zephyr's network test app on the lite DMA
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# The app of emacz_zephyr (app/src: UDP sink, TX benchmark, provisioning,
# perf stats) built with the emacZero driver of this module
# (drivers/ethernet/eth_emaczero_lite.c) on the lite DMA driver, for the
# Arty VexRiscv shell built with fpga/arty_a7_vex/build.py --lite, or for
# Cortex-R5 #0 of the ZCU106 shell of fpga/zcu106 (-b zcu106_r5; see
# fpga/zcu106/README.md, it also needs Zephyr's CMSIS module).
#   west build -b arty_a7_vex sw/zephyr/samples/emaczero_lite -- \
#     -DEMACZ_ZEPHYR_DIR=<emacz_zephyr checkout>

cmake_minimum_required(VERSION 3.20.0)

if(NOT EMACZ_ZEPHYR_DIR)
  message(FATAL_ERROR "set EMACZ_ZEPHYR_DIR to an emacz_zephyr checkout (board, SoC, app sources)")
endif()

# emacz_zephyr: the arty_a7_vex board, the SoC and the app's Kconfig;
# axidmaZero: the lite DMA and the emacZero lite drivers
get_filename_component(AXDZ_ROOT ${CMAKE_CURRENT_LIST_DIR}/../../../.. ABSOLUTE)
list(APPEND ZEPHYR_EXTRA_MODULES ${EMACZ_ZEPHYR_DIR} ${AXDZ_ROOT})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(axidmazero_emaczero_lite)

target_sources(app PRIVATE ${EMACZ_ZEPHYR_DIR}/app/src/main.c ${EMACZ_ZEPHYR_DIR}/app/src/provision.c)
target_sources_ifdef(CONFIG_EMACZ_APP_PC_SAMPLE app PRIVATE ${EMACZ_ZEPHYR_DIR}/app/src/pc_sample.c)
target_include_directories(app PRIVATE ${EMACZ_ZEPHYR_DIR}/app/src)
# main.c sizes its stats from the original driver's RX buffer count
target_compile_definitions(app PRIVATE
  CONFIG_ETH_EMACZERO_RX_BUFFER_COUNT=CONFIG_ETH_EMACZERO_LITE_RX_BUFFER_COUNT)

# Profiled hot functions packed at the start of .text (EMACZ_APP_HOT_TEXT);
# -DEMZ_LITE_HOT_LD=<file> packs another read_pc_samples.py hot-ld list
# (relative to this directory). Snippets sort by key, then path: the keys
# keep the hot list ahead of the text pad below.
if(EMZ_LITE_HOT_LD)
  get_filename_component(hot_text ${EMZ_LITE_HOT_LD} ABSOLUTE BASE_DIR ${CMAKE_CURRENT_LIST_DIR})
  if(NOT EXISTS ${hot_text})
    message(FATAL_ERROR "EMZ_LITE_HOT_LD: no file ${hot_text}")
  endif()
else()
  set(hot_text ${CMAKE_CURRENT_LIST_DIR}/boards/${BOARD}_hot_text.ld)
endif()
if(CONFIG_EMACZ_APP_HOT_TEXT AND EXISTS ${hot_text})
  zephyr_linker_sources(TEXT_SECTIONS SORT_KEY 0_hot ${hot_text})
endif()

# Layout probes, to measure how much RX depends on where code and data land
# in the CPU's direct-mapped caches:
#   -DEMZ_LITE_TEXT_PAD=<bytes>  shifts the code after the hot functions
#                                (pad at the start of .text)
#   -DEMZ_LITE_DATA_PAD=<bytes>  shifts .bss, the kernel objects and the
#                                network pools (pad at the end of .data)
foreach(kind TEXT DATA)
  if(EMZ_LITE_${kind}_PAD)
    set(pad_ld ${CMAKE_CURRENT_BINARY_DIR}/${kind}_pad.ld)
    file(WRITE ${pad_ld} ". += ${EMZ_LITE_${kind}_PAD};")
    if(kind STREQUAL TEXT)
      zephyr_linker_sources(TEXT_SECTIONS SORT_KEY 1_pad ${pad_ld})
    else()
      zephyr_linker_sources(RWDATA ${pad_ld})
    endif()
  endif()
endforeach()
