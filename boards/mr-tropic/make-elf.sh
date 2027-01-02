#!/bin/sh
# SPDX-License-Identifier: MIT
# make-elf.sh <px4.bin> <px4.elf>: one file to run: the firmware as it is, our ROM functions, and empty flash where PX4
# keeps its settings. Needs arm-none-eabi-gcc.
set -e
here=$(cd "$(dirname "$0")" && pwd)
image=$(cd "$(dirname "$1")" && pwd)/$(basename "$1")
work=$(mktemp -d)
trap 'rm -f "$work/image.S" "$work/all.ld"; rmdir "$work"' EXIT
cat > "$work/image.S" <<S
.section .image, "a"
.incbin "$image"
.section .settings, "a"
.fill 0x40000, 1, 0xff
S
cat > "$work/all.ld" <<L
PHDRS { rom PT_LOAD FLAGS(5); flash PT_LOAD FLAGS(5); settings PT_LOAD FLAGS(6); }
SECTIONS {
	.rom 0x00200000 : { KEEP(*(.table)) *(.text*) *(.rodata*) } :rom
	.image 0x70020000 : { KEEP(*(.image)) } :flash
	.settings 0x703c0000 : { KEEP(*(.settings)) } :settings
	/DISCARD/ : { *(.ARM.*) *(.comment) }
}
L
arm-none-eabi-gcc -mcpu=cortex-m7 -mthumb -Os -Wall -Wextra -Werror -ffreestanding -nostdlib \
	-fno-tree-loop-distribute-patterns -Wl,--build-id=none -Wl,-e,0x70022000 -T "$work/all.ld" \
	"$here/../nxp-imxrt/rom/rom.c" "$work/image.S" -o "$2"
