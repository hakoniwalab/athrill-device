/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef ADC_SNAPSHOT_H
#define ADC_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "nxp,imx-adc";
enum { VERSION = 1 };
static const AdcField fields[] = {
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x9f},
	{"regs[n]", 1, 0x1c7ff},
	{"regs[n]", 1, 0x2d},
	{"regs[n]", 1, 0xfff0fff},
	{"regs[n]", 1, 0xf},
	{"failed", 1, 0x1},
	{"done", 1, 0x1},
	{"data", 1, 0xfff},
	{"busy", 1, 0x0},
	{"due", 0, 0xffffffffffffffff},
};

#endif
