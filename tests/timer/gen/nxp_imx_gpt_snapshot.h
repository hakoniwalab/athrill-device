/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
extern const AthrillDeviceModelOps athrill_device_nxp_imx_gpt_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_imx_gpt_model;
enum { WINDOW = 0x4000, LEAST = 0x28 };
static const uint32 offsets[] = {0x0U, 0x4U, 0x8U, 0xcU, 0x10U, 0x14U, 0x18U, 0x1cU, 0x20U, 0x24U};
static const Config configs[] = {
	{600000000U, 16000000U},
	{25000000U, 16000000U},
};

static const char type[] = "nxp,imx-gpt";
enum { VERSION = 1, CONTROL = 0, CLEAR = 2, DIVIDER = 1, COUNTER = 7, PHASE = 8, ENABLE = 2, STATUS = 6 };
static const char *const names[] = {"cr", "pr", "ir", "ocr1", "ocr2", "ocr3", "status", "count", "phase", "last"};
static const uint64 limits[] = {0x1fff07ffU, 0xffffU, 0x3fU, 0xffffffffU, 0xffffffffU, 0xffffffffU, 0x27U, 0xffffffffU, 0xfffU, 0xffffffffffffffffU};
static const uint32 masks[] = {0x1fff07ffU, 0xffffU, 0x3fU, 0xffffffffU, 0xffffffffU, 0xffffffffU, 0x27U};
static const uint64 holes[] = {0x800U, 0x0U, 0x0U, 0x0U, 0x0U, 0x0U, 0x8U, 0x0U, 0x0U, 0x0U};
static const uint64 origin = 0x100000000U;
static const Action start[] = {
	{4, 0xa004U},
	{16, 0x5U},
	{20, 0x2U},
	{24, 0x7U},
	{12, 0x27U},
	{0, 0x10000243U},
	{INPUTS, 0x11U},
};
static const Action resume[] = {
	{8, 0x2U},
	{INPUTS, 0x2U},
	{INPUTS, 0x1U},
	{8, 0x1U},
	{INPUTS, 0xaU},
	{8, 0xffffffffU},
	{4, 0xfU},
	{INPUTS, 0x12U},
};
static const uint64 images[][COUNT(names)] = {
	{0x10000243U, 0xa004U, 0x27U, 0x5U, 0x2U, 0x7U, 0x2U, 0x3U, 0x2U, 0x100000011U},
	{0x10000243U, 0xa004U, 0x27U, 0x5U, 0x2U, 0x7U, 0x2U, 0x3U, 0x2U, 0x100000011U},
};
