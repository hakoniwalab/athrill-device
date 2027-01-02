/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef BMI088_GYRO_SNAPSHOT_H
#define BMI088_GYRO_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "bosch,bmi088-gyro";
enum { VERSION = 1 };
static const StateField fields[] = {
	{"regs[n]", 1, 0x0},
	{"regs[n]", 1, 0x0},
	{"regs[n]", 1, 0x0},
	{"regs[n]", 1, 0x40},
	{"regs[n]", 1, 0xf},
	{"regs[n]", 1, 0x4},
	{"regs[n]", 1, 0x88},
	{"regs[n]", 1, 0x7f},
	{"regs[n]", 1, 0x0},
	{"error", 1, 0x0},
	{"next", 1, 0x0},
	{"count", 1, 0x0},
	{"frames[at]", 0, 0xff},
	{"lost", 1, 0x1},
	{"phase", 1, 0x0},
	{"reading", 1, 0x1},
	{"address", 1, 0x7f},
	{"spi", 1, 0x0},
	{"pos", 1, 0x0},
	{"ended", 1, 0x0},
	{"taken", 1, 0x0},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"shown", 1, 0xff},
	{"told[n]", 1, 0xffffffffffffffff},
	{"line", 1, 0x1},
	{"anchor", 1, 0xffffffffffffffff},
	{"initialized", 1, 0x1},
	{"reached", 1, 0xffffffffffffffff},
	{"x1[k]", 1, 0x0},
	{"x2[k]", 1, 0x0},
	{"y1[k]", 1, 0x0},
	{"y2[k]", 1, 0x0},
	{"x1[k]", 1, 0x0},
	{"x2[k]", 1, 0x0},
	{"y1[k]", 1, 0x0},
	{"y2[k]", 1, 0x0},
	{"x1[k]", 1, 0x0},
	{"x2[k]", 1, 0x0},
	{"y1[k]", 1, 0x0},
	{"y2[k]", 1, 0x0},
};

#endif
