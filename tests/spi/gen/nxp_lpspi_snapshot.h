/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef SPI_SNAPSHOT_H
#define SPI_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "nxp,lpspi";
enum { VERSION = 1 };
static const SpiField fields[] = {
	{"regs[n]", 1, 0xf},
	{"regs[n]", 1, 0x700},
	{"regs[n]", 1, 0x3f03},
	{"regs[n]", 1, 0x3},
	{"regs[n]", 1, 0x6},
	{"regs[n]", 1, 0x4000f07},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xf000f},
	{"regs[n]", 1, 0xfb000fff},
	{"tx.count", 1, 0xffffffff},
	{"tx.words[at]", 0, 0xffffffff},
	{"tx.commands[at]", 0, 0x1},
	{"rx.count", 1, 0xffffffff},
	{"rx.words[at]", 0, 0xffffffff},
};

#endif
