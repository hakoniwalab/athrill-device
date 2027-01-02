/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef PRESSURE_SNAPSHOT_H
#define PRESSURE_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "bosch,bmp388";
enum { VERSION = 1 };
static const PressureField fields[] = {
	{"regs[n]", 1, 0x33},
	{"regs[n]", 1, 0x3f},
	{"regs[n]", 1, 0x1f},
	{"pointer", 1, 0xff},
	{"address_next", 1, 0x1},
	{"ready", 1, 0x60},
	{"error", 1, 0x6},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"measuring", 1, 0x0},
	{"ready_at", 0, 0xffffffffffffffff},
	{"measured", 0, 0xff},
	{"measured", 0, 0xff},
	{"measured", 0, 0xff},
	{"measured", 0, 0xff},
	{"measured", 0, 0xff},
	{"measured", 0, 0xff},
};

#endif
