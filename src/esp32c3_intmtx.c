/*
 * ESP32-C3 interrupt matrix and software interrupts.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_esp32c3_intmtx.h"

#include <string.h>

enum {
	SOFTWARE_FIRST = 50, SOFTWARE_END = 54,
	STATUS_LOW = 0xf8, STATUS_HIGH = 0xfc, GATE = 0x100, ENABLE = 0x104,
	TYPE = 0x108, CLEAR = 0x10c, EIP = 0x110, PRIORITY = 0x114,
	THRESHOLD = 0x194, DATE = 0x7fc
};

void athrill_esp32c3_intmtx_reset(AthrillEsp32c3Intmtx *c)
{
	memset(c, 0, sizeof(*c));
	c->gate = 1;
	c->date = 0x2007210;
}

static void prioritize(AthrillEsp32c3Intmtx *c)
{
	uint32_t waiting = c->ena & ((c->edge & c->seen) | (~c->edge & c->level));
	uint8_t best = 0;
	c->eip = 0;
	c->chosen = 0;
	for (unsigned i = 1; i < 32; i++) {
		uint32_t bit = 1U << i;
		if (!(waiting & bit) || !c->pri[i] || c->pri[i] < c->thresh) {
			continue;
		}
		c->eip |= bit;
		if (c->pri[i] > best) {
			best = c->pri[i];
			c->chosen = i;
		}
	}
}

static uint32_t levels(const AthrillEsp32c3Intmtx *c)
{
	uint32_t level = 0;
	for (unsigned s = 0; s < ATHRILL_ESP32C3_INTMTX_SOURCES; s++) {
		if (c->src & (UINT64_C(1) << s)) {
			level |= 1U << c->map[s];
		}
	}
	return level & ~1U;
}

/* A rise belongs to the combined input, even when a mapping changes. */
static void route(AthrillEsp32c3Intmtx *c)
{
	uint32_t level = levels(c);
	uint32_t rising = level & ~c->level;
	c->seen |= rising & c->ena & c->edge & ~c->clear;
	c->level = level;
	prioritize(c);
}

static void set_level(AthrillEsp32c3Intmtx *c, uint32_t source, int asserted)
{
	uint64_t bit = UINT64_C(1) << source;
	if (!!(c->src & bit) == !!asserted) {
		return;
	}
	c->src ^= bit;
	route(c);
}

void athrill_esp32c3_intmtx_set_source(AthrillEsp32c3Intmtx *c, uint32_t source, int asserted)
{
	if (source >= ATHRILL_ESP32C3_INTMTX_SOURCES || (source >= SOFTWARE_FIRST && source < SOFTWARE_END)) {
		return;
	}
	set_level(c, source, asserted);
}

static int valid(uint32_t window, uint32_t offset, uint32_t size)
{
	return size == 4 && offset % 4 == 0 &&
		((window == 0 && offset < 0x800) || (window == 1 && offset < 16));
}

int athrill_esp32c3_intmtx_read(AthrillEsp32c3Intmtx *c, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t *value)
{
	if (!valid(window, offset, size)) {
		return -1;
	}
	if (window == 1) {
		*value = (c->src >> (SOFTWARE_FIRST + offset / 4)) & 1U;
	} else if (offset < STATUS_LOW) {
		*value = c->map[offset / 4];
	} else if (offset >= PRIORITY && offset < THRESHOLD) {
		*value = c->pri[(offset - PRIORITY) / 4];
	} else {
		switch (offset) {
		case STATUS_LOW:
			*value = (uint32_t)c->src;
			break;
		case STATUS_HIGH:
			*value = (uint32_t)(c->src >> 32);
			break;
		case GATE:
			*value = c->gate;
			break;
		case ENABLE:
			*value = c->ena;
			break;
		case TYPE:
			*value = c->edge;
			break;
		case CLEAR:
			*value = c->clear;
			break;
		case EIP:
			*value = c->eip;
			break;
		case THRESHOLD:
			*value = c->thresh;
			break;
		case DATE:
			*value = c->date;
			break;
		default:
			*value = 0;
			break;
		}
	}
	return 0;
}

int athrill_esp32c3_intmtx_write(AthrillEsp32c3Intmtx *c, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t value)
{
	if (!valid(window, offset, size)) {
		return -1;
	}
	if (window == 1) {
		set_level(c, SOFTWARE_FIRST + offset / 4, value & 1U);
		return 0;
	}
	if (offset < STATUS_LOW) {
		c->map[offset / 4] = value & 31U;
		route(c);
		return 0;
	}
	if (offset >= PRIORITY && offset < THRESHOLD) {
		c->pri[(offset - PRIORITY) / 4] = value & 15U;
	} else {
		switch (offset) {
		case GATE:
			c->gate = value & 1U;
			return 0;
		case ENABLE:
			c->ena = value & ~1U;
			break;
		case TYPE:
			c->edge = value;
			break;
		case CLEAR:
			c->clear = value;
			c->seen &= ~value;
			break;
		case THRESHOLD:
			c->thresh = value & 15U;
			break;
		case DATE:
			c->date = value & 0xfffffffU;
			return 0;
		default:
			return 0;
		}
	}
	prioritize(c);
	return 0;
}

uint32_t athrill_esp32c3_intmtx_chosen(const AthrillEsp32c3Intmtx *c)
{
	return c->chosen;
}

void athrill_esp32c3_intmtx_fields(AthrillEsp32c3Intmtx *c, const AthrillStateIo *io)
{
	ATHRILL_STATE_VALUE(io, c, src, ATHRILL_STATE_TYPE_U64, 8, (UINT64_C(1) << 62) - 1);
	for (unsigned s = 0; s < ATHRILL_ESP32C3_INTMTX_SOURCES; s++) {
		ATHRILL_STATE_U8(io, c, map[s], 31);
	}
	ATHRILL_STATE_U32(io, c, ena, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, edge, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, clear, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, seen, UINT32_MAX);
	for (unsigned i = 0; i < 32; i++) {
		ATHRILL_STATE_U8(io, c, pri[i], 15);
	}
	ATHRILL_STATE_U8(io, c, thresh, 15);
	ATHRILL_STATE_U8(io, c, gate, 1);
	ATHRILL_STATE_U32(io, c, date, 0xfffffffU);
	if (io->mode == ATHRILL_STATE_LOAD) {
		/* Restoring a high input must preserve the saved edge latch. */
		c->level = levels(c);
		prioritize(c);
	}
}
