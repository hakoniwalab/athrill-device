/* SPDX-License-Identifier: MIT */
/* An SD host whose registers follow the SDHCI: commands, a buffer of one block, simple DMA and ADMA2 from memory. */
/* Shaped by one part so far. */
#ifndef ATHRILL_SDHCI_IMPL_H
#define ATHRILL_SDHCI_IMPL_H

#include "athrill_part.h"
#include "athrill_protocol_sd.h"

#include <stdlib.h>
#include <string.h>

enum { ATHRILL_SDHCI_REGS = 64, ATHRILL_SDHCI_BLOCK = 4096, ATHRILL_SDHCI_DESCRIPTORS = 65536 };

typedef struct {
	uint32 window, minimum_region;
	uint32 least, most;		/* bytes of the shortest access and of the longest block */
	uint32 idle;			/* PRESENT without a card and a transfer */
	uint32 detect;			/* 1: the controller sees the card only if the node says detect-cd */
	uint32 boundary_bytes;		/* simple DMA stops at each multiple of this, shifted by the field boundary. 0: never */
	uint32 ready_each;		/* 1: the port says ready after each access, not once for each block */
	uint32 bad_fetch;		/* ADMA_ERROR for a descriptor that is not there or not valid */
	uint32 sdma, block, argument, command, mode, response, data, present, control, clock, status, enable, signal, auto_error,
		adma_error, adma;
	uint32 size, boundary, blocks;
	uint32 by_dma, count, auto12, auto23, reads, multi;
	uint32 answer, index_check, with_data, type, index;
	uint32 busy, writing, reading, can_write, can_read, card_in;
	uint32 dma_kind, adma2, little_endian;
	uint32 reset_all, reset_command, reset_data, clock_on, clock_stable;
	uint32 complete, ended, dma_irq, write_ready, read_ready, summary, no_answer, wrong_index, no_data, auto_fail, dma_fail, errors;
	uint32 auto_timeout, bad_move, bad_length;
	uint32 valid, last, tells, action, moves, links, length;
	uint32 reset[ATHRILL_SDHCI_REGS], keep[ATHRILL_SDHCI_REGS], refuse[ATHRILL_SDHCI_REGS];
} AthrillSdhciLayout;

/* What a transfer began with, and how far it is. The registers can be written while it waits. */
typedef struct {
	uint32 mode, index, argument, size;
	uint32 remaining;		/* blocks, with this one. 1 if it has no end */
	uint32 position;		/* bytes of this block that have passed */
	std_bool paused;		/* simple DMA waits for an address */
	uint8 buffer[ATHRILL_SDHCI_BLOCK];
} AthrillSdhciTransfer;

typedef struct {
	const AthrillSdhciLayout *layout;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine line;
	AthrillSdProtocol *card;
	uint64 base;
	std_bool sees_card, irq_told;
	uint32 regs[ATHRILL_SDHCI_REGS];
	std_bool active;
	AthrillSdhciTransfer transfer;
} AthrillSdhci;

static inline uint32 athrill_sdhci_field(uint32 word, uint32 mask)
{
	return mask ? (word & mask) / (mask & (0U - mask)) : 0U;
}

static inline uint32 athrill_sdhci_value(const AthrillSdhci *s, uint32 offset)
{
	return s->regs[offset / 4U];
}

static inline uint32 athrill_sdhci_status(const AthrillSdhci *s)
{
	uint32 status = athrill_sdhci_value(s, s->layout->status);
	return status | ((status & s->layout->errors) ? s->layout->summary : 0U);
}

/* An event that is not enabled is lost. */
static inline void athrill_sdhci_raise(AthrillSdhci *s, uint32 bits)
{
	s->regs[s->layout->status / 4U] |= bits & athrill_sdhci_value(s, s->layout->enable);
}

/* At the end of each access, when all of its effects are there. */
static inline void athrill_sdhci_tell(AthrillSdhci *s)
{
	std_bool level = (athrill_sdhci_status(s) & athrill_sdhci_value(s, s->layout->signal)) != 0U;
	if (level == s->irq_told) {
		return;
	}
	s->irq_told = level;
	if (level && s->ops->irq_is_active) {
		s->resources->request_tick(s->context);
	}
	(void)s->ops->irq_set(s->target, s->line, level);
}

static inline void athrill_sdhci_drop(AthrillSdhci *s)
{
	s->active = FALSE;
	s->transfer.position = 0;
	s->transfer.paused = FALSE;
}

static inline void athrill_sdhci_fail(AthrillSdhci *s, uint32 error)
{
	athrill_sdhci_drop(s);
	athrill_sdhci_raise(s, error);
}

static inline void athrill_sdhci_bad_dma(AthrillSdhci *s, uint32 why)
{
	s->regs[s->layout->adma_error / 4U] = why;
	athrill_sdhci_fail(s, s->layout->dma_fail);
}

static inline std_bool athrill_sdhci_is_open(const AthrillSdhciLayout *l, uint32 mode)
{
	return (mode & l->multi) && !(mode & l->count);
}

static inline std_bool athrill_sdhci_by_table(const AthrillSdhci *s)
{
	return (athrill_sdhci_value(s, s->layout->control) & s->layout->dma_kind) == s->layout->adma2;
}

static inline AthrillSdDataDirection athrill_sdhci_direction(const AthrillSdhciLayout *l, uint32 mode)
{
	return (mode & l->reads) ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
}

static inline std_bool athrill_sdhci_at_end(const AthrillSdhci *s)
{
	return s->transfer.remaining == 0U && !athrill_sdhci_is_open(s->layout, s->transfer.mode);
}

static inline uint32 athrill_sdhci_present(const AthrillSdhci *s)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 mode = s->transfer.mode;
	uint32 present = l->idle | (s->card && s->sees_card ? l->card_in : 0U);
	if (s->active) {
		present |= l->busy | ((mode & l->reads) ? l->reading : l->writing);
		if (!(mode & l->by_dma)) {
			present |= (mode & l->reads) ? l->can_read : l->can_write;
		}
	}
	return present;
}

/* The card gives bits 127 to 96 first. The registers begin with bits 39 to 8. */
static inline void athrill_sdhci_answer(AthrillSdhci *s, const AthrillSdResponse *answer)
{
	uint32 *r = &s->regs[s->layout->response / 4U];
	const uint32 *w = answer->words;
	if (answer->kind == ATHRILL_SD_RESPONSE_SHORT) {
		r[0] = w[0];
		return;
	}
	for (uint32 i = 0; i < 4U; i++) {
		r[i] = (w[3U - i] >> 8) | (i < 3U ? w[2U - i] << 24 : 0U);
	}
}

static inline std_bool athrill_sdhci_automatic(AthrillSdhci *s, uint32 index, uint32 argument)
{
	AthrillSdResponse answer;
	if (athrill_sd_command(s->card, index, argument, &answer) || answer.kind != ATHRILL_SD_RESPONSE_SHORT) {
		s->regs[s->layout->auto_error / 4U] |= s->layout->auto_timeout;
		athrill_sdhci_raise(s, s->layout->auto_fail);
		return FALSE;
	}
	if (index == 12U) {
		s->regs[s->layout->response / 4U + 3U] = answer.words[0];
	}
	return TRUE;
}

static inline void athrill_sdhci_finish(AthrillSdhci *s)
{
	athrill_sdhci_drop(s);
	if (!(s->transfer.mode & s->layout->auto12) || athrill_sdhci_automatic(s, 12U, 0U)) {
		athrill_sdhci_raise(s, s->layout->ended);
	}
}

/* The card needs a command of its own for each block after the first. */
static inline std_bool athrill_sdhci_open_block(AthrillSdhci *s)
{
	AthrillSdhciTransfer *t = &s->transfer;
	AthrillSdDataDirection direction = athrill_sdhci_direction(s->layout, t->mode);
	AthrillSdResponse answer;
	if ((athrill_sd_pending(s->card) == ATHRILL_SD_DATA_NONE &&
	     (athrill_sd_command(s->card, t->index, t->argument, &answer) || answer.data != direction)) ||
	    (direction == ATHRILL_SD_DATA_READ && athrill_sd_read(s->card, t->buffer, t->size))) {
		athrill_sdhci_fail(s, s->layout->no_data);
		return FALSE;
	}
	return TRUE;
}

static inline void athrill_sdhci_close_block(AthrillSdhci *s)
{
	const AthrillSdhciLayout *l = s->layout;
	AthrillSdhciTransfer *t = &s->transfer;
	if ((!(t->mode & l->reads) && athrill_sd_write(s->card, t->buffer, t->size)) || athrill_sd_transfer_done(s->card)) {
		athrill_sdhci_fail(s, l->no_data);
		return;
	}
	t->position = 0;
	t->argument++;
	if (!athrill_sdhci_is_open(l, t->mode)) {
		t->remaining--;
		if (t->mode & l->count) {
			uint32 *block = &s->regs[l->block / 4U];
			*block = (*block & ~l->blocks) | t->remaining * (l->blocks & (0U - l->blocks));
		}
	}
}

static inline void athrill_sdhci_port_ready(AthrillSdhci *s)
{
	if (athrill_sdhci_at_end(s)) {
		athrill_sdhci_finish(s);
	} else if (athrill_sdhci_open_block(s)) {
		athrill_sdhci_raise(s, (s->transfer.mode & s->layout->reads) ? s->layout->read_ready : s->layout->write_ready);
	}
}

static inline uint32 athrill_sdhci_port(AthrillSdhci *s, std_bool reads, uint32 size, uint32 value)
{
	const AthrillSdhciLayout *l = s->layout;
	AthrillSdhciTransfer *t = &s->transfer;
	uint32 result = 0;
	if (!s->active || (t->mode & l->by_dma) || ((t->mode & l->reads) != 0U) != reads) {
		return 0;
	}
	for (uint32 i = 0; i < size && t->position < t->size; i++, t->position++) {
		if (reads) {
			result |= (uint32)t->buffer[t->position] << (8U * i);
		} else {
			t->buffer[t->position] = (uint8)(value >> (8U * i));
		}
	}
	if (t->position < t->size) {
		if (l->ready_each) {
			athrill_sdhci_raise(s, reads ? l->read_ready : l->write_ready);
		}
		return result;
	}
	athrill_sdhci_close_block(s);
	if (s->active) {
		athrill_sdhci_port_ready(s);
	}
	return result;
}

/* A descriptor or a boundary can cut a block anywhere. FALSE: the transfer is over. */
static inline std_bool athrill_sdhci_move(AthrillSdhci *s, uint32 address, uint32 length)
{
	AthrillSdhciTransfer *t = &s->transfer;
	if (length && length - 1U > UINT32_MAX - address) {
		athrill_sdhci_bad_dma(s, s->layout->bad_move);
		return FALSE;
	}
	while (length) {
		uint32 n = t->size - t->position < length ? t->size - t->position : length;
		if (t->position == 0U && !athrill_sdhci_open_block(s)) {
			return FALSE;
		}
		uint8 *bytes = t->buffer + t->position;
		if ((t->mode & s->layout->reads) ? s->ops->memory_write(s->target, address, bytes, n) :
		    s->ops->memory_read(s->target, address, bytes, n)) {
			athrill_sdhci_bad_dma(s, s->layout->bad_move);
			return FALSE;
		}
		address += n;
		length -= n;
		t->position += n;
		if (t->position == t->size) {
			athrill_sdhci_close_block(s);
			if (!s->active) {
				return FALSE;
			}
		}
	}
	return TRUE;
}

static inline uint32 athrill_sdhci_left(const AthrillSdhciTransfer *t)
{
	return t->remaining * t->size - t->position;
}

static inline void athrill_sdhci_simple(AthrillSdhci *s)
{
	const AthrillSdhciLayout *l = s->layout;
	AthrillSdhciTransfer *t = &s->transfer;
	uint32 address = athrill_sdhci_value(s, l->sdma);
	uint32 length = athrill_sdhci_left(t);
	if (l->boundary_bytes) {
		uint32 boundary = l->boundary_bytes << athrill_sdhci_field(athrill_sdhci_value(s, l->block), l->boundary);
		uint32 most = boundary - (address & (boundary - 1U));
		if (length > most || athrill_sdhci_is_open(l, t->mode)) {
			length = most;
		}
	}
	if (!athrill_sdhci_move(s, address, length)) {
		return;
	}
	s->regs[l->sdma / 4U] = address + length;
	if (athrill_sdhci_at_end(s)) {
		athrill_sdhci_finish(s);
	} else {
		t->paused = TRUE;
		athrill_sdhci_raise(s, l->dma_irq);
	}
}

/* One descriptor: attributes and length, then an address. FALSE: the transfer is over. */
static inline std_bool athrill_sdhci_descriptor(AthrillSdhci *s, uint32 *attributes)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 *table = &s->regs[l->adma / 4U];
	uint8 b[8];
	if (s->ops->memory_read(s->target, *table, b, sizeof(b)) || !(b[0] & l->valid)) {
		athrill_sdhci_bad_dma(s, l->bad_fetch);
		return FALSE;
	}
	uint32 word = (uint32)b[0] | (uint32)b[1] << 8 | (uint32)b[2] << 16 | (uint32)b[3] << 24;
	uint32 address = (uint32)b[4] | (uint32)b[5] << 8 | (uint32)b[6] << 16 | (uint32)b[7] << 24;
	uint32 length = athrill_sdhci_field(word, l->length);
	*attributes = word;
	*table = ((word & l->action) == l->links ? address : *table + (uint32)sizeof(b)) & l->keep[l->adma / 4U];
	if ((word & l->action) != l->moves) {
		return TRUE;
	}
	length = length ? length : athrill_sdhci_field(l->length, l->length) + 1U;
	if (!athrill_sdhci_is_open(l, s->transfer.mode) && length > athrill_sdhci_left(&s->transfer)) {
		athrill_sdhci_bad_dma(s, l->bad_move | l->bad_length);
		return FALSE;
	}
	return athrill_sdhci_move(s, address, length);
}

static inline void athrill_sdhci_table(AthrillSdhci *s)
{
	const AthrillSdhciLayout *l = s->layout;
	for (uint32 i = 0; i < ATHRILL_SDHCI_DESCRIPTORS; i++) {
		uint32 attributes;
		if (!athrill_sdhci_descriptor(s, &attributes)) {
			return;
		}
		if (attributes & l->tells) {
			athrill_sdhci_raise(s, l->dma_irq);
		}
		if (attributes & l->last) {
			if (athrill_sdhci_at_end(s)) {
				athrill_sdhci_finish(s);
			} else if (!athrill_sdhci_is_open(l, s->transfer.mode)) {
				athrill_sdhci_bad_dma(s, l->bad_length);
			}
			return;		/* an open one waits for its CMD12 */
		}
	}
	athrill_sdhci_bad_dma(s, l->bad_fetch);
}

static inline void athrill_sdhci_begin(AthrillSdhci *s, uint32 index, AthrillSdDataDirection direction)
{
	const AthrillSdhciLayout *l = s->layout;
	AthrillSdhciTransfer *t = &s->transfer;
	uint32 block = athrill_sdhci_value(s, l->block);
	t->mode = athrill_sdhci_value(s, l->mode) & (l->by_dma | l->count | l->auto12 | l->auto23 | l->reads | l->multi);
	t->index = index;
	t->argument = athrill_sdhci_value(s, l->argument);
	t->size = athrill_sdhci_field(block, l->size);
	t->remaining = (t->mode & l->count) ? athrill_sdhci_field(block, l->blocks) : 1U;
	s->active = TRUE;
	s->regs[l->adma_error / 4U] = 0;
	if (t->remaining == 0U) {
		athrill_sdhci_drop(s);
		athrill_sdhci_raise(s, l->ended);
	} else if (t->size == 0U || t->size > l->most || direction != athrill_sdhci_direction(l, t->mode)) {
		athrill_sdhci_fail(s, l->no_data);
	} else if (!(t->mode & l->by_dma)) {
		athrill_sdhci_port_ready(s);
	} else if (athrill_sdhci_by_table(s)) {
		athrill_sdhci_table(s);
	} else {
		athrill_sdhci_simple(s);
	}
}

/* Without a boundary, simple DMA that has no end would never stop. The mode can come with the command. */
static inline std_bool athrill_sdhci_endless(const AthrillSdhci *s, uint32 command)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 mode = l->mode == l->command ? command : athrill_sdhci_value(s, l->mode);
	return (command & l->with_data) && (mode & l->by_dma) && athrill_sdhci_is_open(l, mode) && !l->boundary_bytes &&
		!athrill_sdhci_by_table(s);
}

static inline void athrill_sdhci_command(AthrillSdhci *s)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 command = athrill_sdhci_value(s, l->command);
	uint32 index = athrill_sdhci_field(command, l->index);
	uint32 kind = athrill_sdhci_field(command, l->answer);	/* 0: none, 1: long, 2: short, 3: short and busy after it */
	AthrillSdResponse answer;
	if (index == 12U && (command & l->type) == l->type) {
		athrill_sdhci_drop(s);
	}
	if (s->active) {
		athrill_sdhci_raise(s, l->wrong_index);
		return;
	}
	if (s->card && (command & l->with_data) && (athrill_sdhci_value(s, l->mode) & l->auto23) &&
	    !athrill_sdhci_automatic(s, 23U, athrill_sdhci_value(s, l->sdma))) {
		return;
	}
	if (!s->card || athrill_sd_command(s->card, index, athrill_sdhci_value(s, l->argument), &answer) ||
	    (kind && answer.kind == ATHRILL_SD_RESPONSE_NONE)) {
		athrill_sdhci_raise(s, l->no_answer);
		return;
	}
	if ((kind && (kind == 1U) != (answer.kind == ATHRILL_SD_RESPONSE_LONG)) ||
	    ((command & l->index_check) && !answer.has_index)) {
		athrill_sdhci_raise(s, l->wrong_index);
		return;
	}
	if (kind) {
		athrill_sdhci_answer(s, &answer);
	}
	athrill_sdhci_raise(s, l->complete);
	if (command & l->with_data) {
		athrill_sdhci_begin(s, index, answer.data);
	} else if (kind == 3U) {
		athrill_sdhci_raise(s, l->ended);	/* the card is free at once */
	}
}

static inline void athrill_sdhci_clear(AthrillSdhci *s, uint32 which)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 *status = &s->regs[l->status / 4U];
	if (which & l->reset_all) {
		memcpy(s->regs, l->reset, sizeof(s->regs));
		athrill_sdhci_drop(s);
		return;
	}
	if (which & l->reset_command) {
		*status &= ~l->complete;
	}
	if (which & l->reset_data) {
		athrill_sdhci_drop(s);
		*status &= ~(l->ended | l->dma_irq | l->write_ready | l->read_ready);
	}
}

/* value: the whole word after the write. lanes: the bits that the access has. */
static inline sint32 athrill_sdhci_store(AthrillSdhci *s, uint32 offset, uint32 lanes, uint32 value)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 *reg = &s->regs[offset / 4U];
	uint32 written = value & lanes;
	uint32 merged = ((*reg & ~lanes) | written) & l->keep[offset / 4U];
	if ((written & l->refuse[offset / 4U]) || (offset == l->control && (merged & l->little_endian) != l->little_endian) ||
	    (offset == l->command && (lanes & l->index) && athrill_sdhci_endless(s, merged))) {
		return -1;
	}
	if (offset == l->status) {
		*reg &= ~written;
	} else if (offset == l->clock) {
		*reg = (merged & ~l->clock_stable) | ((merged & l->clock_on) ? l->clock_stable : 0U);
		athrill_sdhci_clear(s, written);
	} else if ((offset - l->response) / 4U >= 4U && offset != l->auto_error && offset != l->adma_error && l->keep[offset / 4U]) {
		*reg = merged;
		if (offset == l->sdma && s->transfer.paused) {
			athrill_sdhci_simple(s);
		} else if (offset == l->command && (lanes & l->index)) {
			athrill_sdhci_command(s);
		}
	}
	return 0;
}

static inline std_bool athrill_sdhci_access(const AthrillSdhci *s, uint64 address, uint32 size)
{
	return (size == 1U || size == 2U || size == 4U) && size >= s->layout->least && address >= s->base &&
		address - s->base < s->layout->window && address % size == 0U;
}

static inline sint32 athrill_sdhci_read(AthrillSdhci *s, uint64 address, uint32 size, uint64 *result)
{
	if (!result || !athrill_sdhci_access(s, address, size)) {
		return -1;
	}
	uint32 offset = (uint32)(address - s->base) & ~3U;
	uint32 word = 0;
	if (offset == s->layout->data) {
		*result = athrill_sdhci_port(s, TRUE, size, 0);
		athrill_sdhci_tell(s);
		return 0;
	}
	if (offset == s->layout->present) {
		word = athrill_sdhci_present(s);
	} else if (offset == s->layout->status) {
		word = athrill_sdhci_status(s);
	} else if (offset / 4U < ATHRILL_SDHCI_REGS) {
		word = s->regs[offset / 4U];
	}
	*result = (word >> (address % 4U * 8U)) & (UINT32_MAX >> (32U - size * 8U));
	return 0;
}

static inline sint32 athrill_sdhci_write(AthrillSdhci *s, uint64 address, uint32 size, uint64 data)
{
	if (!athrill_sdhci_access(s, address, size)) {
		return -1;
	}
	uint32 offset = (uint32)(address - s->base) & ~3U;
	uint32 shift = (uint32)(address % 4U) * 8U;
	if (offset == s->layout->data) {
		(void)athrill_sdhci_port(s, FALSE, size, (uint32)data);
	} else if (offset / 4U < ATHRILL_SDHCI_REGS &&
		   athrill_sdhci_store(s, offset, (UINT32_MAX >> (32U - size * 8U)) << shift, (uint32)data << shift)) {
		return -1;
	}
	athrill_sdhci_tell(s);
	return 0;
}

/* Only while the line is high: again for a handler that came back without taking the cause away. */
static inline sint32 athrill_sdhci_tick(AthrillSdhci *s, uint64 cycle, AthrillDeviceTickResult *result)
{
	(void)cycle;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (s->irq_told && s->ops->irq_is_active) {
		if (!s->ops->irq_is_active(s->target, s->line)) {
			(void)s->ops->irq_set(s->target, s->line, TRUE);
		}
		result->next_event_interval = 1U;
	}
	return 0;
}

static inline sint32 athrill_sdhci_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillSdhciLayout *layout)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	AthrillSdhci *s = calloc(1U, size);
	if (!s || !ops || !ops->irq_set || !ops->memory_read || !ops->memory_write || layout->most > ATHRILL_SDHCI_BLOCK ||
	    athrill_part_region(args->node, "SD host", layout->minimum_region, &s->base)) {
		free(s);
		return -1;
	}
	s->layout = layout;
	s->ops = ops;
	s->target = args->target;
	s->sees_card = !layout->detect || athrill_part_has(args->node, "detect-cd");
	*instance = s;
	return 0;
}

static inline void athrill_sdhci_destroy(AthrillSdhci *s)
{
	athrill_sd_protocol_destroy(s->card);
	free(s);
}

static inline sint32 athrill_sdhci_connect(AthrillSdhci *s, const AthrillDeviceConnectArgs *args)
{
	if (args->resources->struct_size < offsetof(AthrillDeviceResourceOps, pci_function_provide) ||
	    !args->resources->get_sd_card || (s->ops->irq_is_active && !args->resources->request_tick) ||
	    args->resources->get_interrupt(args->context, NULL, 0U, &s->line)) {
		return -1;
	}
	s->resources = args->resources;
	s->context = args->context;
	return 0;
}

static inline sint32 athrill_sdhci_reset(AthrillSdhci *s)
{
	const void *ops;
	void *card;
	athrill_sdhci_clear(s, s->layout->reset_all);
	athrill_sdhci_tell(s);
	athrill_sd_protocol_destroy(s->card);
	s->card = NULL;
	return s->resources->get_sd_card(s->context, &ops, &card) ? 0 : athrill_sd_protocol_create(ops, card, &s->card);
}

/* A block that was read has left the card already. What was written of one is not there yet. */
static inline void athrill_sdhci_state_transfer(AthrillSdhci *s, const AthrillStateIo *io)
{
	const AthrillSdhciLayout *l = s->layout;
	AthrillSdhciTransfer *t = &s->transfer;
	uint32 mode = ATHRILL_STATE_U32(io, t, mode, UINT32_MAX);
	ATHRILL_STATE_U32(io, t, index, 63U);
	ATHRILL_STATE_U32(io, t, argument, UINT32_MAX);
	uint32 size = ATHRILL_STATE_U32(io, t, size, l->most);
	uint32 remaining = ATHRILL_STATE_U32(io, t, remaining, UINT16_MAX);
	uint32 position = ATHRILL_STATE_U32(io, t, position, UINT32_MAX);
	std_bool paused = ATHRILL_STATE_BOOL(io, t, paused);
	std_bool dma = (mode & l->by_dma) != 0U;
	std_bool open = athrill_sdhci_is_open(l, mode);
	AthrillSdDataDirection direction = athrill_sdhci_direction(l, mode);
	std_bool under_way = !dma || position != 0U;

	if (!s->card || position >= size || remaining == 0U || (!(mode & l->count) && remaining != 1U) ||
	    (mode & ~(l->by_dma | l->count | l->auto12 | l->auto23 | l->reads | l->multi)) ||
	    (paused && (!dma || !l->boundary_bytes)) || (dma && !paused && !open)) {
		io->refuse(io->context, "Impossible transfer");
		return;
	}
	if (direction == ATHRILL_SD_DATA_WRITE) {
		size = position;
		position = 0;
	}
	io->bytes(io->context, "buffer", &t->buffer[position], under_way ? size - position : 0U);
	if (io->mode == ATHRILL_STATE_LOAD) {
		athrill_sd_protocol_resume(s->card, under_way ? direction : ATHRILL_SD_DATA_NONE,
			under_way && direction == ATHRILL_SD_DATA_READ);
	}
}

static inline void athrill_sdhci_state_arrays(AthrillSdhci *s, const AthrillStateIo *io)
{
	const AthrillSdhciLayout *l = s->layout;
	uint32 kept[ATHRILL_SDHCI_REGS] = {0};
	for (uint32 n = 0; n < ATHRILL_SDHCI_REGS; n++) {
		if (l->keep[n]) {
			kept[n] = ATHRILL_STATE_U32(io, s, regs[n], UINT32_MAX);
			athrill_part_check_bits(io, kept[n], l->keep[n], "Invalid register");
		}
	}
	if ((kept[l->control / 4U] & l->little_endian) != l->little_endian) {
		io->refuse(io->context, "Invalid byte order");
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		athrill_sdhci_drop(s);
	}
	if (ATHRILL_STATE_BOOL(io, s, active)) {
		athrill_sdhci_state_transfer(s, io);
	}
}

/* The other side keeps the level that it was told. */
static inline void athrill_sdhci_loaded(AthrillSdhci *s)
{
	s->irq_told = (athrill_sdhci_status(s) & athrill_sdhci_value(s, s->layout->signal)) != 0U;
}

#endif
