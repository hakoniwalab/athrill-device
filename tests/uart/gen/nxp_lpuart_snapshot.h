/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#include "../uart_world.h"

extern const AthrillDeviceModelOps athrill_device_nxp_lpuart_model;

static const uint32 global_often[] = {0x0, 0x2};
static const uint32 baud_often[] = {0xf000000, 0xf000001, 0xf000002, 0x2, 0xf002002, 0x1f000001};
static const uint32 stat_often[] = {0x0, 0x80000, 0x100000, 0x180000};
static const uint32 ctrl_often[] = {0x0, 0xc0000, 0x2c0000, 0xac0000, 0x4c0000, 0x1c0000, 0x80c0000, 0xc0080, 0xc00a0, 0xc0090, 0xc0012, 0xc0013, 0xc0802, 0xc0100};
static const uint32 data_often[] = {0x61};
static const uint32 modir_often[] = {0x0, 0x1, 0x8, 0x9};
static const uint32 fifo_often[] = {0x0, 0x88, 0x388, 0x4088, 0x8088, 0x30088};
static const uint32 water_often[] = {0x0, 0x1, 0x10000, 0x20001, 0x30003};

static const Register registers[] = {
	{"verid", 0x0, 32, 0x0, NULL, 0},
	{"param", 0x4, 32, 0x0, NULL, 0},
	{"global", 0x8, 32, 0x2, global_often, COUNT(global_often)},
	{"pincfg", 0xc, 32, 0x3, NULL, 0},
	{"baud", 0x10, 32, 0xffafffff, baud_often, COUNT(baud_often)},
	{"stat", 0x14, 32, 0x3e180000, stat_often, COUNT(stat_often)},
	{"ctrl", 0x18, 32, 0xffffcfff, ctrl_often, COUNT(ctrl_often)},
	{"data", 0x1c, 32, 0x3ff, data_often, COUNT(data_often)},
	{"match", 0x20, 32, 0x3ff03ff, NULL, 0},
	{"modir", 0x24, 32, 0x7033f, modir_often, COUNT(modir_often)},
	{"fifo", 0x28, 32, 0x3df88, fifo_often, COUNT(fifo_often)},
	{"water", 0x2c, 32, 0x30003, water_often, COUNT(water_often)},
};

static const Write start[] = {
	{0x10, 4, 0xf000002},
	{0x28, 4, 0x88},
	{0x18, 4, 0x2c0000},
};

static const Config configs[] = {
	{1, 0, 0, 0, 0, 0, 0, 0},
	{0, 1, 0, 1, 0, 0, 0, 0},
	{0, 1, 0, 0, 0, 0, 0, 0},
	{1, 1, 0, 0, 0, 0, 0, 0},
	{0, 1, 0, 0, 0, 0, 1, 0},
	{0, 1, 0, 0, 0, 0, 0, 1},
	{0, 1, 0, 0, 0, 0, 0, 2},
	{0, 1, 0, 0, 0, 0, 0, 3},
	{0, 0, 0, 0, 0, 0, 0, 0},
};

static const Field fields[] = {
	{"global", ATHRILL_STATE_TYPE_U32, 0x2, 0x2, NULL, 0, 0, 0, 0x0, 0, 1},
	{"pincfg", ATHRILL_STATE_TYPE_U32, 0x3, 0x3, NULL, 0, 0, 0, 0x0, 0, 0},
	{"baud", ATHRILL_STATE_TYPE_U32, 0xffafffff, 0xffafffff, NULL, 0, 0, 0, 0x0, 0, 1},
	{"stat", ATHRILL_STATE_TYPE_U32, 0x3e100000, 0x3e100000, NULL, 0, 0, 0, 0x0, 0, 1},
	{"ctrl", ATHRILL_STATE_TYPE_U32, 0xffffcfff, 0xffffcfff, NULL, 0, 0, 0, 0x0, 0, 1},
	{"match", ATHRILL_STATE_TYPE_U32, 0x3ff03ff, 0x3ff03ff, NULL, 0, 0, 0, 0x0, 0, 1},
	{"modir", ATHRILL_STATE_TYPE_U32, 0x7033f, 0x7033f, NULL, 0, 0, 0, 0x0, 0, 1},
	{"fifo_setup", ATHRILL_STATE_TYPE_U32, 0x31f88, 0x31f88, NULL, 0, 0, 0, 0x0, 0, 1},
	{"water", ATHRILL_STATE_TYPE_U32, 0x30003, 0x30003, NULL, 0, 0, 0, 0x0, 0, 1},
	{"head", ATHRILL_STATE_TYPE_U32, 0x3, 0x0, "Where the queue begins in its ring is not seen from outside.", 0, 0, 0, 0x0, 0, 0},
	{"count", ATHRILL_STATE_TYPE_U32, 0x4, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"fifo", ATHRILL_STATE_TYPE_U16, 0x3ff, 0x0, NULL, 0, 11, 0, 0x0, 0, 0},
	{"overrun", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"timeout_armed", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, "This part has no timeout. It tells of a quiet line instead, which is quiet_due.", 0, 0, 0, 0x0, 0, 0},
	{"timeout_clock", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, "The same.", 0, 0, 0, 0x0, 0, 0},
	{"quiet_due", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"tx_head", ATHRILL_STATE_TYPE_U32, 0x3, 0x0, "The same for what waits to be sent.", 0, 0, 0, 0x0, 0, 0},
	{"tx_count", ATHRILL_STATE_TYPE_U32, 0x4, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"tx", ATHRILL_STATE_TYPE_U16, 0x3ff, 0x0, NULL, 0, 18, 0, 0x0, 0, 0},
	{"on_line", ATHRILL_STATE_TYPE_U16, 0x3ff, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"tx_due", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"since", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"next_input", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"arrival_end", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"arrival", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"waiting_count", ATHRILL_STATE_TYPE_U32, 0x400, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"waiting", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 26, 0, 0x0, 0, 0},
	{"cts", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"irq_level", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"rts", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
};

const Part part = {
	&athrill_device_nxp_lpuart_model, registers, COUNT(registers), start, COUNT(start),
	configs, COUNT(configs), fields, COUNT(fields),
	0x4000, 0x1c, 0x1c, NULL
};
