# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(axidmazero_full_queue_test)

if(CONFIG_BOARD_NATIVE_SIM)
  # Run the unmodified service and C driver against an MMIO model.
  get_filename_component(ROOT ${CMAKE_CURRENT_LIST_DIR}/../../../.. ABSOLUTE)
  set(GEN ${CMAKE_CURRENT_BINARY_DIR}/axdz_gen)
  execute_process(
    COMMAND ${PYTHON_EXECUTABLE} ${ROOT}/scripts/gen_abi.py --headers-only --out ${GEN}
    RESULT_VARIABLE GEN_RC)
  if(NOT GEN_RC EQUAL 0)
    message(FATAL_ERROR "axidmaZero ABI header generation failed")
  endif()
  target_sources(app PRIVATE src/native.c
    ${ROOT}/sw/baremetal/src/axidmazero.c
    ${ROOT}/sw/zephyr/drivers/dma/axidmazero_queue.c)
  target_include_directories(app PRIVATE src ${GEN}
    ${ROOT}/sw/baremetal/include ${ROOT}/sw/zephyr/include)
  target_compile_definitions(app PRIVATE AXDZ_PLATFORM_HEADER="test_platform.h")
else()
  target_sources(app PRIVATE src/link.c)
endif()
