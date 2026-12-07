# axidmaZero - Zephyr build check of the lite DMA driver
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(axidmazero_lite_build_only)

target_sources(app PRIVATE src/main.c)
