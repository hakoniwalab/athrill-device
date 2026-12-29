/* AM1808 ARM interrupt controller, SPRUH82C 11.2-11.4.
 * SPDX-License-Identifier: MIT
 */
#include "athrill_aintc.h"

#include <string.h>

#define NONE 0x80000000U
#define OVERRIDE 0x80000000U
#define NO_LIMIT 0x100U
#define HOLD 0x10U

void athrill_aintc_reset(AthrillAintc *c)
{
	memset(c, 0, sizeof(*c));
	c->pending[0] = NONE;
	c->pending[1] = NONE;
	for (unsigned i = 0; i < 3; i++) {
		c->nesting[i] = NO_LIMIT;
	}
}

/* The AM1808 inputs are positive pulses. Clearing their latch while the
 * source is still high must not manufacture a second rising edge. */
static void prioritize(AthrillAintc *c)
{
	c->pending[0] = NONE;
	c->pending[1] = NONE;
	for (uint32_t i = 0; i < ATHRILL_AINTC_LINES; i++) {
		if (!(c->raw[i / 32] & c->enabled[i / 32] & (1U << (i % 32)))) {
			continue;
		}
		unsigned host = c->channel[i] >= 2;
		uint32_t old = c->pending[host];
		if (old == NONE || c->channel[i] < c->channel[old]) {
			c->pending[host] = i;
		}
	}
}

void athrill_aintc_set_line(AthrillAintc *c, uint32_t line, int asserted)
{
	if (line >= ATHRILL_AINTC_LINES) {
		return;
	}
	uint32_t word = line / 32;
	uint32_t bit = 1U << (line % 32);
	if (!asserted) {
		c->levels[word] &= ~bit;
	} else if (!(c->levels[word] & bit)) {
		c->levels[word] |= bit;
		c->raw[word] |= bit;
		prioritize(c);
	}
}

static int output(const AthrillAintc *c, unsigned host)
{
	uint32_t index = c->pending[host];
	if (!c->global_enable || !(c->host_enable & (1U << host)) || index == NONE) {
		return 0;
	}
	uint32_t channel = c->channel[index];
	return channel < (c->nesting[host] & 0x1ffU) &&
		channel < (c->nesting[2] & 0x1ffU);
}

int athrill_aintc_fiq(const AthrillAintc *c)
{
	return output(c, 0);
}

int athrill_aintc_irq(const AthrillAintc *c)
{
	return output(c, 1);
}

static uint32_t global_index(const AthrillAintc *c)
{
	return c->pending[0] != NONE ? c->pending[0] : c->pending[1];
}

static uint32_t vector(const AthrillAintc *c, uint32_t index)
{
	if (index == NONE) {
		return c->vector_null;
	}
	return c->vector_base + ((index * 4U) << (c->vector_size & 31U));
}

/* SPRUH82C 11.3.6-7. The two priority registers share a snapshot.
 * Reading the priority identifies the interrupt being serviced. */
static uint32_t priority(AthrillAintc *c, unsigned host, int address)
{
	if (c->held[host]) {
		return address ? c->held_vector[host] : c->held_index[host];
	}
	uint32_t index = c->pending[host];
	uint32_t entry = vector(c, index);
	if (c->control & HOLD) {
		c->held[host] = 1;
		c->held_index[host] = index;
		c->held_vector[host] = entry;
	}
	unsigned mode = (c->control >> 2) & 3U;
	unsigned slot = mode == 2 ? 2 : host;
	if ((mode == 1 || mode == 2) && index != NONE && !(c->nesting[slot] & OVERRIDE) &&
	    c->channel[index] < c->nesting[slot]) {
		c->nesting[slot] = c->channel[index];
	}
	return address ? entry : index;
}

static uint32_t read_word(AthrillAintc *c, uint32_t offset)
{
	unsigned word = (offset & 15U) / 4;
	switch (offset) {
	case 0x000:
		return 0x4e82a900U;
	case 0x004:
		return c->control;
	case 0x010:
		return c->global_enable;
	case 0x01c:
		return c->nesting[2] & 0x1ffU;
	case 0x050:
		return c->vector_base;
	case 0x054:
		return c->vector_size;
	case 0x058:
		return c->vector_null;
	case 0x080:
		return global_index(c);
	case 0x084:
		return vector(c, global_index(c));
	case 0x900:
	case 0x904:
		return priority(c, word, 0);
	case 0x1100:
	case 0x1104:
		return c->nesting[word] & 0x1ffU;
	case 0x1500:
		return c->host_enable;
	case 0x1600:
	case 0x1604:
		return priority(c, word, 1);
	default:
		break;
	}
	switch (offset & ~15U) {
	case 0x200:
		return c->raw[word];
	case 0x280:
		return c->raw[word] & c->enabled[word];
	case 0x300:
	case 0x380:
		return c->enabled[word];
	default:
		return 0;
	}
}

static int valid(uint32_t offset, uint32_t size)
{
	return (size == 1 || size == 2 || size == 4) && (offset & 3U) + size <= 4;
}

uint32_t athrill_aintc_read(AthrillAintc *c, uint32_t offset, uint32_t size)
{
	if (!valid(offset, size)) {
		return 0;
	}
	uint32_t value = 0;
	if (offset >= 0x400 && offset < 0x468) {
		for (unsigned i = 0; i < size && offset + i < 0x400 + ATHRILL_AINTC_LINES; i++) {
			value |= (uint32_t)c->channel[offset - 0x400 + i] << (8 * i);
		}
		return value;
	}
	return (read_word(c, offset & ~3U) >> (8 * (offset & 3U))) & (UINT32_MAX >> (32 - size * 8));
}

static void set_nesting(AthrillAintc *c, unsigned slot, uint32_t value)
{
	unsigned mode = (c->control >> 2) & 3U;
	if (!(value & OVERRIDE) && ((slot == 2 && mode == 2) || (slot != 2 && mode == 1))) {
		uint32_t index = slot == 2 ? global_index(c) :
			(c->held[slot] ? c->held_index[slot] : c->pending[slot]);
		c->nesting[slot] = index == NONE ? NO_LIMIT : c->channel[index];
	} else {
		c->nesting[slot] = value & (OVERRIDE | 0x1ffU);
	}
}

/* Without a software override, acknowledgement ends automatic nesting.
 * The interrupt handler saves and restores overrides for nested service. */
static void acknowledge(AthrillAintc *c, unsigned word, uint32_t mask)
{
	unsigned mode = (c->control >> 2) & 3U;
	if (mode != 1 && mode != 2) {
		return;
	}
	for (unsigned host = 0; host < 2; host++) {
		unsigned slot = mode == 2 ? 2 : host;
		uint32_t index = c->held[host] ? c->held_index[host] : c->pending[host];
		if (index != NONE && index / 32 == word && (mask & (1U << (index % 32))) &&
		    c->nesting[slot] == c->channel[index]) {
			c->nesting[slot] = NO_LIMIT;
		}
	}
}

static void write_status(AthrillAintc *c, uint32_t offset, uint32_t value)
{
	unsigned word = (offset & 15U) / 4;
	if (offset >= 0x20 && offset <= 0x2c) {
		unsigned index = value & 127U;
		if (index >= ATHRILL_AINTC_LINES) {
			return;
		}
		word = index / 32;
		value = 1U << (index % 32);
		offset = 0x200 + (offset - 0x20) * 32;
	}
	if (word == 3) {
		value &= 31U;
	}
	switch (offset & ~15U) {
	case 0x200:
		c->raw[word] |= value;
		break;
	case 0x280:
		acknowledge(c, word, value);
		c->raw[word] &= ~value;
		break;
	case 0x300:
		c->enabled[word] |= value;
		break;
	case 0x380:
		c->enabled[word] &= ~value;
		break;
	default:
		return;
	}
	prioritize(c);
}

static void write_word(AthrillAintc *c, uint32_t offset, uint32_t value)
{
	unsigned host = value & 1U;
	switch (offset) {
	case 0x004:
		if ((c->control ^ value) & 0xcU) {
			for (unsigned i = 0; i < 3; i++) {
				if (!(c->nesting[i] & OVERRIDE)) {
					c->nesting[i] = NO_LIMIT;
				}
			}
		}
		c->control = value & 0x1cU;
		if (!(value & HOLD)) {
			c->held[0] = c->held[1] = 0;
		}
		break;
	case 0x010:
		c->global_enable = value & 1U;
		break;
	case 0x01c:
		set_nesting(c, 2, value);
		break;
	case 0x034:
	case 0x038:
		c->held[host] = 0;
		if (offset == 0x34) {
			c->host_enable |= 1U << host;
		} else {
			c->host_enable &= ~(1U << host);
		}
		break;
	case 0x050:
		c->vector_base = value;
		break;
	case 0x054:
		c->vector_size = value & 255U;
		break;
	case 0x058:
		c->vector_null = value;
		break;
	case 0x900:
	case 0x904:
	case 0x1600:
	case 0x1604:
		c->held[(offset & 4U) / 4] = 0;
		break;
	case 0x1100:
	case 0x1104:
		set_nesting(c, (offset & 4U) / 4, value);
		break;
	case 0x1500:
		c->host_enable = value & 3U;
		for (unsigned i = 0; i < 2; i++) {
			if (value & (1U << i)) {
				c->held[i] = 0;
			}
		}
		break;
	default:
		write_status(c, offset, value);
		break;
	}
}

void athrill_aintc_write(AthrillAintc *c, uint32_t offset, uint32_t size, uint32_t value)
{
	if (!valid(offset, size)) {
		return;
	}
	if (offset >= 0x400 && offset < 0x468) {
		for (unsigned i = 0; i < size && offset + i < 0x400 + ATHRILL_AINTC_LINES; i++) {
			c->channel[offset - 0x400 + i] = (value >> (8 * i)) & 31U;
		}
		prioritize(c);
		return;
	}
	unsigned shift = 8 * (offset & 3U);
	uint32_t mask = (UINT32_MAX >> (32 - size * 8)) << shift;
	offset &= ~3U;
	value = (value << shift) & mask;
	if (size != 4 && (offset == 4 || offset == 0x10 || (offset >= 0x50 && offset <= 0x58) ||
	    offset == 0x1500)) {
		value |= read_word(c, offset) & ~mask;
	}
	write_word(c, offset, value);
}

void athrill_aintc_fields(AthrillAintc *c, const AthrillStateIo *io)
{
	for (unsigned i = 0; i < 4; i++) {
		ATHRILL_STATE_U32(io, c, raw[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, c, enabled[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, c, levels[i], UINT32_MAX);
	}
	for (unsigned i = 0; i < ATHRILL_AINTC_LINES; i++) {
		ATHRILL_STATE_U8(io, c, channel[i], UINT8_MAX);
	}
	ATHRILL_STATE_U32(io, c, control, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, global_enable, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, host_enable, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, vector_base, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, vector_size, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, vector_null, UINT32_MAX);
	for (unsigned i = 0; i < 3; i++) {
		ATHRILL_STATE_U32(io, c, nesting[i], UINT32_MAX);
	}
	for (unsigned i = 0; i < 2; i++) {
		if (ATHRILL_STATE_U8(io, c, held[i], 1U)) {
			uint32_t index = ATHRILL_STATE_U32(io, c, held_index[i], NONE);
			if (index >= ATHRILL_AINTC_LINES && index != NONE) {
				io->refuse(io->context, "invalid AINTC index");
			}
			ATHRILL_STATE_U32(io, c, held_vector[i], UINT32_MAX);
		}
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		prioritize(c);
	}
}
