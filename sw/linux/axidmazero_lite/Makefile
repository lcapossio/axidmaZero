# SPDX-License-Identifier: GPL-2.0-only OR Apache-2.0
# Copyright (c) 2026 Leonardo Capossio
# axidmaZero - lite dmaengine provider, out-of-tree module build
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
#
#   make KDIR=<configured kernel tree> [ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu-]
#
# The lite ABI header is generated from abi/axidmazero_lite.toml into
# build/linux_gen (Python 3.11) before Kbuild runs.

KDIR ?= /lib/modules/$(shell uname -r)/build
PYTHON ?= python3
ROOT := $(abspath $(CURDIR)/../../..)

all: gen
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

gen:
	$(PYTHON) $(ROOT)/scripts/gen_abi.py --headers-only --out $(ROOT)/build/linux_gen > /dev/null

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean

.PHONY: all gen clean
