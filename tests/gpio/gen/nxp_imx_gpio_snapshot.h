/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
extern const AthrillDeviceModelOps athrill_device_nxp_imx_gpio_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_imx_gpio_model;
enum { PINS = 32, WINDOW = 0x4000, LEAST = 0x90 };
static const uint32 offsets[] = {0x0U, 0x4U, 0x8U, 0xcU, 0x10U, 0x14U, 0x18U, 0x1cU, 0x84U, 0x88U, 0x8cU};
static const uint32 combined[] = {0x42000000U, 0x42004000U, 0x42008000U, 0x4200c000U};
static const Config configs[] = {
	{2, 0x80008001U},
	{1, 0x10002U},
};

static const char type[] = "nxp,imx-gpio";
enum { VERSION = 1 };
static const char *const names[] = {"icr1", "icr2", "edge_sel", "inputs", "outputs", "latch", "pending", "enabled"};
static const uint32 limits[] = {0xffffffffU, 0xffffffffU, 0xffffffffU, 0xffffffffU, 0xffffffffU, 0xffffffffU, 0xffffffffU, 0xffffffffU};
static const uint32 images[][COUNT(names)] = {
	{0xaaaaaaaaU, 0xffffffffU, 0x80010001U, 0x80008001U, 0xff00ffU, 0xd5545554U, 0x7fff0054U, 0x80010001U},
	{0xaaaaaaaaU, 0xffffffffU, 0x80010001U, 0x10002U, 0xff00ffU, 0xd5545554U, 0xffff0054U, 0x80010001U},
};

static const Write start[] = {
	{0xc, 0xaaaaaaaaU},
	{0x10, 0xffffffffU},
	{0x1c, 0x80010001U},
	{0x0, 0x55555555U},
	{0x4, 0xff00ffU},
	{0x14, 0x80010001U},
	{0x8c, 0x80010001U},
	{0x18, 0x1U},
};

static const Write resume[] = {
	{0x4, 0x0U},
	{0x84, 0x80000000U},
	{0x4, 0xffffffffU},
	{0x18, 0xffffffffU},
	{0x8c, 0x80010001U},
};
