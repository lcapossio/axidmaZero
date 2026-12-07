/*
 * axidmaZero - Arty A7 VexRiscv self-test: memory layout
 * Author: Leonardo Capossio - bard0 design - hello@bard0.com
 * Copyright (c) 2026 Leonardo Capossio
 * SPDX-License-Identifier: Apache-2.0
 *
 * Everything in the cached DDR window (0x9000_0000 - 0x97FF_FFFF): the
 * program, then the DMA rings and buffers (.dma, not loaded), then the
 * stack.
 */
OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY
{
    ddr (rwx) : ORIGIN = 0x90000000, LENGTH = 0x08000000
}

SECTIONS
{
    .text : { KEEP(*(.text.start)) *(.text .text.*) } > ddr
    .rodata : { *(.rodata .rodata.* .srodata .srodata.*) } > ddr
    .data : {
        *(.data .data.*)
        __global_pointer$ = . + 0x800;
        *(.sdata .sdata.*)
    } > ddr
    .bss (NOLOAD) : ALIGN(4) {
        __bss_start = .;
        *(.sbss .sbss.* .bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > ddr
    .dma (NOLOAD) : ALIGN(4096) { *(.dma) } > ddr
    . = ALIGN(16) + 0x10000;
    __stack_top = .;
}

/* the boot ROM jumps to the start of DDR */
ASSERT(_start == ORIGIN(ddr), "_start is not at 0x90000000")
