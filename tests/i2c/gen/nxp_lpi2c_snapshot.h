/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef I2C_SNAPSHOT_H
#define I2C_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "nxp,lpi2c";
enum { VERSION = 1 };
static const I2cField fields[] = {
	{"regs[n]", 1, 0xf},
	{"regs[n]", 1, 0x1700},
	{"regs[n]", 1, 0x7f03},
	{"regs[n]", 1, 0x3},
	{"regs[n]", 1, 0x6},
	{"regs[n]", 1, 0x707},
	{"regs[n]", 1, 0xf0f0fff},
	{"regs[n]", 1, 0xfff00},
	{"regs[n]", 1, 0xff00ff},
	{"regs[n]", 1, 0x3f3f3f3f},
	{"regs[n]", 1, 0x3f3f3f3f},
	{"regs[n]", 1, 0x30003},
	{"tx.count", 1, 0x0},
	{"tx.words[at]", 0, 0x7ff},
	{"rx.count", 1, 0x0},
	{"rx.words[at]", 0, 0xff},
	{"step", 1, 0x0},
	{"due", 0, 0xffffffffffffffff},
	{"word", 0, 0x7ff},
	{"left", 1, 0x0},
	{"discard", 0, 0x1},
	{"started", 1, 0x0},
	{"reading", 0, 0x1},
	{"answered", 0, 0x0},
	{"address", 0, 0x7f},
};

#endif
