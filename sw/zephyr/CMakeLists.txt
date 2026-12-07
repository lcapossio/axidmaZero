# axidmaZero - Zephyr module build
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
#
# The lite core's DMA API driver: drivers/dma/dma_axidmazero_lite.c around
# the bare-metal lite driver (sw/baremetal/src/axidmazero_lite.c), built
# unchanged with the Zephyr platform hooks (axdz_zephyr_platform.h), and
# the emacZero Ethernet driver adapted to it
# (drivers/ethernet/eth_emaczero_lite.c, ETH_EMACZERO_LITE). The
# lite ABI header is generated from abi/axidmazero_lite.toml into the
# build directory (needs Python 3.11, as every Zephyr build has).

zephyr_include_directories(include)

if(CONFIG_DMA_AXIDMAZERO_LITE OR CONFIG_AXIDMAZERO_QUEUE_SERVICE)
  get_filename_component(AXDZ_ROOT ${CMAKE_CURRENT_LIST_DIR}/../.. ABSOLUTE)
  set(AXDZ_GEN ${CMAKE_CURRENT_BINARY_DIR}/gen)
  execute_process(
    COMMAND ${PYTHON_EXECUTABLE} ${AXDZ_ROOT}/scripts/gen_abi.py --headers-only --out ${AXDZ_GEN}
    RESULT_VARIABLE axdz_gen_rc
    OUTPUT_QUIET)
  if(NOT axdz_gen_rc EQUAL 0)
    message(FATAL_ERROR "axidmaZero: scripts/gen_abi.py failed (${axdz_gen_rc})")
  endif()
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
               ${AXDZ_ROOT}/abi/axidmazero_abi.toml ${AXDZ_ROOT}/abi/axidmazero_lite.toml
               ${AXDZ_ROOT}/scripts/gen_abi.py)
endif()

if(CONFIG_DMA_AXIDMAZERO_LITE)
  zephyr_library()
  zephyr_library_sources(
    drivers/dma/dma_axidmazero_lite.c
    ${AXDZ_ROOT}/sw/baremetal/src/axidmazero_lite.c)
  zephyr_library_include_directories(
    ${CMAKE_CURRENT_LIST_DIR}/drivers/dma
    ${AXDZ_ROOT}/sw/baremetal/include
    ${AXDZ_GEN})
  zephyr_library_compile_definitions(AXDZ_PLATFORM_HEADER="axdz_zephyr_platform.h")

  # <ethernet/eth_stats.h> lives in the Zephyr tree's drivers directory
  zephyr_library_sources_ifdef(CONFIG_ETH_EMACZERO_LITE drivers/ethernet/eth_emaczero_lite.c)
  zephyr_library_include_directories(${ZEPHYR_BASE}/drivers)
endif()

if(CONFIG_AXIDMAZERO_QUEUE_SERVICE)
  zephyr_include_directories(${AXDZ_ROOT}/sw/baremetal/include ${AXDZ_GEN} drivers/dma)
  zephyr_library_named(axidmazero_queue)
  zephyr_library_sources(
    drivers/dma/axidmazero_queue.c
    ${AXDZ_ROOT}/sw/baremetal/src/axidmazero.c)
  zephyr_library_include_directories(drivers/dma)
  zephyr_library_compile_definitions(
    AXDZ_PLATFORM_HEADER="axdz_zephyr_platform.h" AXDZ_ZEPHYR_QUEUE_SERVICE)
endif()
