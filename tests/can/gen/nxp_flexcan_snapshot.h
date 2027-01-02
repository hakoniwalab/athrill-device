/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef CAN_SNAPSHOT_H
#define CAN_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "nxp,imx-flexcan";
enum { VERSION = 1 };
static const CanField fields[] = {
	{"regs[n]", 1, 0xd4ef3b7f},
	{"regs[n]", 1, 0xffffdcff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0x22002},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xcfff5800},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0xffffffff},
	{"regs[n]", 1, 0x801b9f00},
	{"regs[n]", 1, 0x3ff77ce7},
	{"rximr[at]", 1, 0xffffffff},
	{"ram[at]", 1, 0xffffffff},
	{"timer", 1, 0xffff},
	{"timer_from", 1, 0xffffffffffffffff},
	{"locked", 1, 0x0},
	{"serviced", 1, 0xffffffffffffffff},
	{"holds", 1, 0x0},
	{"held[at]", 0, 0xffffffff},
	{"tec", 1, 0xff},
	{"rec", 1, 0xff},
	{"synced", 1, 0x0},
	{"sync_at", 1, 0xffffffffffffffff},
	{"sending", 1, 0x0},
	{"started", 0, 0x1},
	{"cancelled", 0, 0x1},
	{"request", 0, 0xffffffffffffffff},
	{"end", 0, 0xffffffffffffffff},
	{"from", 0, 0x0},
	{"frame[at]", 0, 0x0},
	{"owner", 0, 0x1},
	{"aborting", 0, 0x1},
	{"stamp", 0, 0xffff},
};

#endif
