/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#include "../uart_world.h"

extern const AthrillDeviceModelOps athrill_device_am1808_uart_model;

static const uint32 ier_often[] = {0x0, 0x1, 0x2, 0x4, 0x8, 0xf};
static const uint32 fcr_often[] = {0x0, 0x1, 0x3, 0x5, 0x9, 0x49, 0x89, 0xc9};
static const uint32 lcr_often[] = {0x0, 0x3, 0x7, 0xb, 0x1b, 0x1f, 0x80, 0x83};
static const uint32 mcr_often[] = {0x0, 0x2, 0x10, 0x12, 0x1e, 0x20, 0x22, 0x32};
static const uint32 dll_often[] = {0x0, 0x1, 0x2, 0x4};
static const uint32 dlh_often[] = {0x0, 0x1};
static const uint32 dll_direct_often[] = {0x0, 0x1, 0x2, 0x4};
static const uint32 dlh_direct_often[] = {0x0, 0x1};
static const uint32 pwremu_mgmt_often[] = {0x0, 0x2000, 0x4000, 0x6000, 0x6001};

static const Register registers[] = {
	{"dll_direct", 0x20, 32, 0xff, dll_direct_often, COUNT(dll_direct_often)},
	{"dlh_direct", 0x24, 32, 0xff, dlh_direct_often, COUNT(dlh_direct_often)},
	{"revid1", 0x28, 32, 0x0, NULL, 0},
	{"pwremu_mgmt", 0x30, 16, 0x6001, pwremu_mgmt_often, COUNT(pwremu_mgmt_often)},
	{"mdr", 0x34, 8, 0x1, NULL, 0},
	{"rbr", 0x0, 8, 0x0, NULL, 0},
	{"thr", 0x0, 8, 0xff, NULL, 0},
	{"dll", 0x0, 8, 0xff, dll_often, COUNT(dll_often)},
	{"ier", 0x4, 8, 0xf, ier_often, COUNT(ier_often)},
	{"dlh", 0x4, 8, 0xff, dlh_often, COUNT(dlh_often)},
	{"iir", 0x8, 8, 0x0, NULL, 0},
	{"fcr", 0x8, 8, 0xcf, fcr_often, COUNT(fcr_often)},
	{"lcr", 0xc, 8, 0xff, lcr_often, COUNT(lcr_often)},
	{"mcr", 0x10, 8, 0x3e, mcr_often, COUNT(mcr_often)},
	{"lsr", 0x14, 8, 0x0, NULL, 0},
	{"msr", 0x18, 8, 0x0, NULL, 0},
	{"scratch", 0x1c, 8, 0xff, NULL, 0},
};

static const Write start[] = {
	{0x30, 2, 0x6001},
	{0x20, 4, 0x2},
	{0xc, 1, 0x3},
	{0x4, 1, 0xf},
	{0x8, 1, 0x49},
};

static const Config configs[] = {
	{0, 1, 0, 0, 0, 0, 0, 0},
	{0, 1, 0, 0, 0, 0, 1, 0},
	{0, 1, 0, 0, 0, 0, 0, 1},
	{0, 0, 0, 0, 0, 0, 0, 0},
	{1, 0, 0, 0, 0, 0, 0, 0},
	{1, 1, 0, 0, 0, 0, 1, 0},
	{1, 0, 0, 1, 0, 0, 0, 0},
	{0, 1, 0, 1, 0, 0, 1, 0},
	{0, 0, 0, 1, 0, 0, 0, 0},
	{0, 1, 0, 0, 0, 0, 0, 2},
	{0, 1, 0, 0, 0, 0, 0, 3},
};

static const Field fields[] = {
	{"power", ATHRILL_STATE_TYPE_U16, 0x6001, 0x6001, NULL, 0, 0, 0, 0x0, 0, 0},
	{"mdr", ATHRILL_STATE_TYPE_U8, 0x1, 0x1, NULL, 0, 0, 0, 0x0, 0, 0},
	{"tx_due", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"rx_due", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"since", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"next_input", ATHRILL_STATE_TYPE_U64, UINT64_MAX, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"cts", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"irq_level", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"empty_interrupt", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"timeout", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"overrun", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"ier", ATHRILL_STATE_TYPE_U8, 0xf, 0xf, NULL, 0, 0, 0, 0x0, 0, 0},
	{"fcr", ATHRILL_STATE_TYPE_U8, 0xff, 0xc9, NULL, 0, 0, 0, 0x0, 0, 0},
	{"lcr", ATHRILL_STATE_TYPE_U8, 0xff, 0xff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"mcr", ATHRILL_STATE_TYPE_U8, 0xff, 0x3f, NULL, 0, 0, 0, 0x0, 0, 0},
	{"msr", ATHRILL_STATE_TYPE_U8, 0xff, 0xff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"scratch", ATHRILL_STATE_TYPE_U8, 0xff, 0xff, NULL, 0, 0, 0, 0x0, 0, 0},
	{"shift", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"divisor", ATHRILL_STATE_TYPE_U16, 0xffff, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"rts", ATHRILL_STATE_TYPE_BOOL, 0x1, 0x0, NULL, 0, 0, 0, 0x0, 0, 0},
	{"rx.count", ATHRILL_STATE_TYPE_U32, 0x10, 0x0, NULL, 13, 0, 0, 0x1, 1, 0},
	{"tx.count", ATHRILL_STATE_TYPE_U32, 0x10, 0x0, NULL, 13, 0, 0, 0x1, 1, 0},
	{"rx.bytes", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 21, 0, 0x0, 0, 0},
	{"tx.bytes", ATHRILL_STATE_TYPE_U8, 0xff, 0x0, NULL, 0, 22, 0, 0x0, 0, 0},
};

const Part part = {
	&athrill_device_am1808_uart_model, registers, COUNT(registers), start, COUNT(start),
	configs, COUNT(configs), fields, COUNT(fields),
	0x1000, 0x0, 0x0, NULL
};
