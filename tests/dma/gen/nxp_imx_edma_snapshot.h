/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef DMA_SNAPSHOT_H
#define DMA_SNAPSHOT_H

#include "athrill_device_if.h"

static const char kind[] = "nxp,imx-edma";
enum { VERSION = 1, ACTIVE_CHANNEL = 31 };
static const DmaField fields[] = {
	{"cr", 1, 0x532},
	{"es", 1, 0xdfff},
	{"erq", 1, 0xffffffff},
	{"eei", 1, 0xffffffff},
	{"irq_bits", 1, 0xffffffff},
	{"err", 1, 0xffffffff},
	{"ears", 1, 0xffffffff},
	{"channel", 1, 0xffffffff},
	{"left", 1, 0xffffffff},
	{"from", 1, 0xffffffff},
	{"to", 1, 0xffffffff},
	{"dchpri[n]", 32, 0xcf},
	{"tcd[n][w]", 32, 0xffffffff},
	{"tcd[n][w]", 32, 0x707ffff},
	{"tcd[n][w]", 32, 0xffffffff},
	{"tcd[n][w]", 32, 0xffffffff},
	{"tcd[n][w]", 32, 0xffffffff},
	{"tcd[n][w]", 32, 0xffffffff},
	{"tcd[n][w]", 32, 0xffffffff},
	{"tcd[n][w]", 32, 0xffffdfff},
	{"chcfg[n]", 32, 0x8000007f},
	{"requested[n]", 4, 0xffffffff},
};

#endif
