/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#include "../uart_world.h"

extern const AthrillDeviceModelOps athrill_device_pl011_uart_model;
void athrill_device_pl011_release_console(void *instance);

static const uint32 dr_often[] = {0x61};
static const uint32 ibrd_often[] = {0x0, 0x1, 0x2};
static const uint32 fbrd_often[] = {0x0, 0x1, 0x20};
static const uint32 lcr_h_often[] = {0x0, 0x10, 0x60, 0x70, 0x76, 0x7e};
static const uint32 cr_often[] = {0x0, 0x1, 0x101, 0x201, 0x301, 0xb01, 0x4301, 0x8301, 0xc301};
static const uint32 ifls_often[] = {0x0, 0x12, 0x24};
static const uint32 imsc_often[] = {0x0, 0x10, 0x20, 0x40, 0x7ff};

static const Register registers[] = {
	{"dr", 0x0, 32, 0xff, dr_often, COUNT(dr_often)},
	{"rsr", 0x4, 32, 0x8, NULL, 0},
	{"fr", 0x18, 32, 0x0, NULL, 0},
	{"ilpr", 0x20, 32, 0xff, NULL, 0},
	{"ibrd", 0x24, 32, 0xffff, ibrd_often, COUNT(ibrd_often)},
	{"fbrd", 0x28, 32, 0x3f, fbrd_often, COUNT(fbrd_often)},
	{"lcr_h", 0x2c, 32, 0xff, lcr_h_often, COUNT(lcr_h_often)},
	{"cr", 0x30, 32, 0xff87, cr_often, COUNT(cr_often)},
	{"ifls", 0x34, 32, 0x3f, ifls_often, COUNT(ifls_often)},
	{"imsc", 0x38, 32, 0x7ff, imsc_often, COUNT(imsc_often)},
	{"ris", 0x3c, 32, 0x0, NULL, 0},
	{"mis", 0x40, 32, 0x0, NULL, 0},
	{"icr", 0x44, 32, 0x7ff, NULL, 0},
	{"dmacr", 0x48, 32, 0x7, NULL, 0},
	{"periph_id0", 0xfe0, 32, 0x0, NULL, 0},
	{"periph_id1", 0xfe4, 32, 0x0, NULL, 0},
	{"periph_id2", 0xfe8, 32, 0x0, NULL, 0},
	{"periph_id3", 0xfec, 32, 0x0, NULL, 0},
	{"cell_id0", 0xff0, 32, 0x0, NULL, 0},
	{"cell_id1", 0xff4, 32, 0x0, NULL, 0},
	{"cell_id2", 0xff8, 32, 0x0, NULL, 0},
	{"cell_id3", 0xffc, 32, 0x0, NULL, 0},
};

static const Write start[] = {
	{0x24, 4, 0x1},
	{0x28, 4, 0x0},
	{0x2c, 4, 0x70},
	{0x30, 4, 0x301},
	{0x38, 4, 0x7ff},
};

static const Config configs[] = {
	{1, 0, 0, 0, 0, 0, 0, 0},
	{1, 0, 0, 0, 1, 0, 0, 0},
	{1, 0, 0, 0, 1, 1, 0, 0},
	{1, 0, 1, 0, 0, 0, 0, 0},
	{1, 1, 0, 0, 0, 0, 0, 0},
	{1, 1, 0, 0, 0, 0, 0, 1},
	{1, 1, 0, 0, 0, 0, 0, 2},
	{1, 1, 0, 0, 0, 0, 0, 3},
};

static const Field fields[] = {
	{"irq_level", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"ilpr", ATHRILL_STATE_TYPE_U32, 0xff, 0xff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"ibrd", ATHRILL_STATE_TYPE_U32, 0xffff, 0xffff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"fbrd", ATHRILL_STATE_TYPE_U32, 0x3f, 0x3f, NULL, 0, 0, 0, 0x0, 0, 0},
	{"lcr_h", ATHRILL_STATE_TYPE_U32, 0xff, 0xff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"cr", ATHRILL_STATE_TYPE_U32, 0xff87, 0xff87, NULL, 0, 0, 0, 0x0, 0, 1},
	{"ifls", ATHRILL_STATE_TYPE_U32, 0x3f, 0x3f, NULL, 0, 0, 0, 0x0, 0, 0},
	{"imsc", ATHRILL_STATE_TYPE_U32, 0x7ff, 0x7ff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"ris", ATHRILL_STATE_TYPE_U32, 0x7ff, 0x7ff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"dmacr", ATHRILL_STATE_TYPE_U32, 0x7, 0x7, NULL, 0, 0, 0, 0x0, 0, 0},
	{"rsr", ATHRILL_STATE_TYPE_U32, 0x8, 0x8, NULL, 0, 0, 0, 0x0, 0, 0},
	{"head", ATHRILL_STATE_TYPE_U32, 0x1f, 0x0, "Where the queue begins in its ring is not seen from outside.", 0, 0, 0, 0x0, 0, 0},
	{"count", ATHRILL_STATE_TYPE_U32, 0x20, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"fifo", ATHRILL_STATE_TYPE_U16, 0x8ff, 0x0, NULL, 0, 13, 0, 0x0, 0, 0},
	{"overrun", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"timeout_armed", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"timeout_clock", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"receiver_started", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"since", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"next_terminal", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"terminal_pending", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"terminal_byte", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"reading", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"position", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"beginning", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"typing", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"next_character", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"sent", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 0, 64, 0x0, 0, 0},
	{"flow.baud", ATHRILL_STATE_TYPE_U32, 0xffffffff, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"flow.rts", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"cts", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"tx_head", ATHRILL_STATE_TYPE_U32, 0x1f, 0x0, "The same for what waits to be sent.", 0, 0, 0, 0x0, 0, 0},
	{"tx_count", ATHRILL_STATE_TYPE_U32, 0x20, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"tx", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 33, 0, 0x0, 0, 0},
	{"tx_due", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"bus_receiving", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"bus_warned", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, "It only keeps a warning from being printed twice.", 0, 0, 0, 0x0, 0, 0},
};

const Part part = {
	&athrill_device_pl011_uart_model, registers, COUNT(registers), start, COUNT(start),
	configs, COUNT(configs), fields, COUNT(fields),
	0x1000, 0x0, 0x0, athrill_device_pl011_release_console
};
