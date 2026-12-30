/*
 * The Raspberry Pi's DMA controller (brcm,bcm2835-dma, the same up to the
 * BCM2711 for its channels 0 to 10), as documented in Broadcom's "BCM2711 ARM
 * Peripherals", chapter 4.
 *
 * A channel works through a list of control blocks in the memory. It moves 32
 * bits at a time, as long as the peripheral of the block (PERMAP) asks for it,
 * or at once when the block does not wait for one. A move takes no time.
 *
 *   reg          the channels from 0 on, 0x100 bytes each, and if it is large
 *                enough the interrupts of all (0xFE0) and the enables (0xFF0)
 *   interrupts   one for each channel, in their order; channels that name the
 *                same line share it
 *   #dma-cells = <1>    a requester's number, as in PERMAP
 *
 * The bus addresses are the GPU's: a peripheral is at 0x7Ennnnnn, which is the
 * 16 MB in which this controller is, and the memory is there four times, at
 * 0x00000000, 0x40000000 and so on.
 *
 * Left out: 2D blocks (one ends the channel with an error, and a message
 * tells), the waits, priorities and bursts, which have no effect here, and the
 * BCM2711's 40-bit channels.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHANNELS 15U
#define CHANNEL_SIZE 0x100U
#define DMA_CS 0x00U
#define DMA_CONBLK_AD 0x04U
#define DMA_TI 0x08U
#define DMA_NEXTCONBK 0x1CU
#define DMA_DEBUG 0x20U
#define DMA_INT_STATUS 0xFE0U
#define DMA_ENABLE 0xFF0U

#define CS_ACTIVE (1U << 0)
#define CS_END (1U << 1)
#define CS_INT (1U << 2)
#define CS_DREQ (1U << 3)
#define CS_PAUSED (1U << 4)
#define CS_ERROR (1U << 8)
#define CS_KEPT 0x30FF0000U		/* priorities and the ways to wait */
#define CS_ABORT (1U << 30)
#define CS_RESET (1U << 31)

#define TI_INTEN (1U << 0)
#define TI_TDMODE (1U << 1)
#define TI_DEST_INC (1U << 4)
#define TI_DEST_DREQ (1U << 6)
#define TI_DEST_IGNORE (1U << 7)
#define TI_SRC_INC (1U << 8)
#define TI_SRC_DREQ (1U << 10)
#define TI_SRC_IGNORE (1U << 11)
#define TI_PERMAP(ti) (((ti) >> 16) & 31U)
#define LENGTH_MASK 0x3FFFFFFFU

#define DEBUG_READ_ERROR (1U << 2)

#define PERIPHERALS_BUS 0x7E000000U
#define PERIPHERALS_MASK 0xFF000000U
#define MEMORY_MASK 0x3FFFFFFFU

/* A control block in the memory, and the registers from TI on */
typedef struct {
	uint32 ti;
	uint32 source;
	uint32 destination;
	uint32 length;
	uint32 stride;
	uint32 next;
} ControlBlock;

typedef struct {
	uint32 cs;			/* ACTIVE, END, INT, ERROR and what is kept */
	uint32 block_address;
	ControlBlock block;
	std_bool loaded;		/* `block` is what is at block_address */
	uint32 debug;
	AthrillDeviceIrqLine irq;
} Channel;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint64 base;
	uint64 size;
	uint32 channel_count;		/* with an interrupt */
	Channel channels[CHANNELS];
	uint32 enable;
	uint32 requested;		/* the peripherals that ask, a bit each */
	uint32 irq_levels;		/* of the channels */
	std_bool working;
	std_bool told_2d;
} Bcm2835Dma;

/* The channels that share the line of one, and what they want */
static void update_irq(Bcm2835Dma *d, uint32 changed)
{
	const Channel *c = &d->channels[changed];
	std_bool was = FALSE;
	std_bool level = FALSE;
	uint32 i;

	if (changed >= d->channel_count) {
		return;
	}
	for (i = 0U; i < d->channel_count; i++) {
		if (d->channels[i].irq.value == c->irq.value) {
			was |= ((d->irq_levels >> i) & 1U) != 0U;
			level |= (d->channels[i].cs & CS_INT) != 0U;
		}
	}
	d->irq_levels = (d->irq_levels & ~(1U << changed)) | (((c->cs & CS_INT) != 0U) ? (1U << changed) : 0U);
	if (was != level) {
		(void)d->target_ops->irq_set(d->target, c->irq, level);
	}
}

/* The physical address of one on the GPU's bus */
static uint64 physical(const Bcm2835Dma *d, uint32 address)
{
	if ((address & PERIPHERALS_MASK) == PERIPHERALS_BUS) {
		return (d->base & ~(uint64)~PERIPHERALS_MASK) | (address & ~PERIPHERALS_MASK);
	}
	return address & MEMORY_MASK;
}

static void stop_with_error(Bcm2835Dma *d, uint32 channel)
{
	Channel *c = &d->channels[channel];

	c->cs = (c->cs & ~CS_ACTIVE) | CS_ERROR;
	c->debug |= DEBUG_READ_ERROR;
	fprintf(stderr, "WARNING: %s: the channel %u cannot move from 0x%08x to 0x%08x (block at 0x%08x)\n",
		d->node->path, channel, c->block.source, c->block.destination, c->block_address);
}

static std_bool load_block(Bcm2835Dma *d, uint32 channel)
{
	Channel *c = &d->channels[channel];

	if (d->target_ops->memory_read(d->target, physical(d, c->block_address), &c->block, sizeof(c->block)) != 0) {
		return FALSE;
	}
	c->block.length &= LENGTH_MASK;
	if ((c->block.ti & TI_TDMODE) != 0U) {
		if (!d->told_2d) {
			d->told_2d = TRUE;
			fprintf(stderr, "WARNING: %s: a 2D transfer, which this model does not have\n", d->node->path);
		}
		return FALSE;
	}
	c->loaded = TRUE;
	return TRUE;
}

/* The block may go on: its peripheral asks, or it waits for none. */
static std_bool is_requested(const Bcm2835Dma *d, const ControlBlock *block)
{
	if ((block->ti & (TI_SRC_DREQ | TI_DEST_DREQ)) == 0U) {
		return TRUE;
	}
	return ((d->requested >> TI_PERMAP(block->ti)) & 1U) != 0U;
}

/* 32 bits, or what is left; a peripheral's register is always accessed with 32 bits. */
static std_bool move(Bcm2835Dma *d, ControlBlock *block)
{
	uint32 part = (block->length < 4U) ? block->length : 4U;
	uint32 data = 0U;

	if (((block->ti & TI_SRC_IGNORE) == 0U) &&
	    (d->target_ops->memory_read(d->target, physical(d, block->source), &data,
		((block->ti & TI_SRC_INC) != 0U) ? part : 4U) != 0)) {
		return FALSE;
	}
	/* Before the write: it may reach a peripheral that asks for the next move. */
	block->length -= part;
	if ((block->ti & TI_SRC_INC) != 0U) {
		block->source += part;
	}
	if (((block->ti & TI_DEST_IGNORE) == 0U) &&
	    (d->target_ops->memory_write(d->target, physical(d, block->destination), &data,
		((block->ti & TI_DEST_INC) != 0U) ? part : 4U) != 0)) {
		return FALSE;
	}
	if ((block->ti & TI_DEST_INC) != 0U) {
		block->destination += part;
	}
	return TRUE;
}

/* To the next block; without one the channel is done. */
static void end_block(Bcm2835Dma *d, uint32 channel)
{
	Channel *c = &d->channels[channel];

	c->cs |= CS_END;
	if ((c->block.ti & TI_INTEN) != 0U) {
		c->cs |= CS_INT;
	}
	c->block_address = c->block.next;
	c->loaded = FALSE;
	if (c->block_address == 0U) {
		c->cs &= ~CS_ACTIVE;
	}
	update_irq(d, channel);
}

/* Works on a channel as long as it can; TRUE when it did something. */
static std_bool work_on(Bcm2835Dma *d, uint32 channel)
{
	Channel *c = &d->channels[channel];
	std_bool moved = FALSE;

	while (((c->cs & CS_ACTIVE) != 0U) && ((d->enable & (1U << channel)) != 0U)) {
		if (!c->loaded && !load_block(d, channel)) {
			stop_with_error(d, channel);
			return moved;
		}
		if (c->block.length == 0U) {
			end_block(d, channel);
			moved = TRUE;
		} else if (!is_requested(d, &c->block)) {
			return moved;
		} else if (!move(d, &c->block)) {
			stop_with_error(d, channel);
			return moved;
		} else {
			moved = TRUE;
		}
	}
	return moved;
}

/* A move can change the requests, also those of a channel before. */
static void work(Bcm2835Dma *d)
{
	std_bool moved = TRUE;
	uint32 i;

	if (d->working) {
		return;
	}
	d->working = TRUE;
	while (moved) {
		moved = FALSE;
		for (i = 0U; i < CHANNELS; i++) {
			moved |= work_on(d, i);
		}
	}
	d->working = FALSE;
}

/* The line of a peripheral */
static sint32 dma_request(void *instance, const AthrillDeviceDmaRequestLine *line, std_bool asserted)
{
	Bcm2835Dma *d = instance;
	uint32 bit;

	if ((line == NULL) || (line->cell_count < 1U)) {
		return -1;
	}
	bit = 1U << (line->cells[0] & 31U);
	if (asserted) {
		d->requested |= bit;
		work(d);
	} else {
		d->requested &= ~bit;
	}
	return 0;
}

static const AthrillDeviceDmaProviderOps dma_provider = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceDmaProviderOps), dma_request
};

static void reset_channel(Channel *c)
{
	c->cs = 0U;
	c->block_address = 0U;
	memset(&c->block, 0, sizeof(c->block));
	c->loaded = FALSE;
	c->debug = 0U;
}

static void write_cs(Bcm2835Dma *d, uint32 channel, uint32 value)
{
	Channel *c = &d->channels[channel];

	if ((value & CS_RESET) != 0U) {
		reset_channel(c);
		update_irq(d, channel);
		return;
	}
	c->cs &= ~((value & (CS_END | CS_INT)) | CS_KEPT | CS_ACTIVE);
	c->cs |= value & CS_KEPT;
	if (((value & CS_ABORT) != 0U) && c->loaded) {
		c->block_address = c->block.next;
		c->loaded = FALSE;
	}
	if (((value & CS_ACTIVE) != 0U) && (c->block_address != 0U)) {
		c->cs |= CS_ACTIVE;
	}
	update_irq(d, channel);
	work(d);
}

static uint32 read_cs(const Bcm2835Dma *d, const Channel *c)
{
	uint32 value = c->cs;

	if ((value & CS_ACTIVE) == 0U) {
		return value | CS_PAUSED;
	}
	return is_requested(d, &c->block) ? (value | CS_DREQ) : value;
}

static uint32 read_channel(const Bcm2835Dma *d, uint32 channel, uint32 offset)
{
	const Channel *c = &d->channels[channel];

	switch (offset) {
	case DMA_CS:
		return read_cs(d, c);
	case DMA_CONBLK_AD:
		return c->block_address;
	case DMA_DEBUG:
		return c->debug;
	default:
		break;
	}
	if ((offset >= DMA_TI) && (offset <= DMA_NEXTCONBK)) {
		const uint32 registers[] = { c->block.ti, c->block.source, c->block.destination,
			c->block.length, c->block.stride, c->block.next };

		return registers[(offset - DMA_TI) / 4U];
	}
	return 0U;
}

/* The registers of the block are only for reading, but for the next block's address. */
static void write_channel(Bcm2835Dma *d, uint32 channel, uint32 offset, uint32 value)
{
	Channel *c = &d->channels[channel];

	switch (offset) {
	case DMA_CS:
		write_cs(d, channel, value);
		break;
	case DMA_CONBLK_AD:
		c->block_address = value;
		c->loaded = FALSE;
		break;
	case DMA_NEXTCONBK:
		c->block.next = value;
		break;
	case DMA_DEBUG:
		c->debug &= ~value;
		c->cs &= (c->debug == 0U) ? ~CS_ERROR : ~0U;
		break;
	default:
		break;
	}
}

static std_bool access_is_valid(const Bcm2835Dma *d, uint64 address, uint32 size)
{
	return (address >= d->base) && (address < (d->base + d->size)) && (size == 4U) && ((address & 3U) == 0U);
}

static sint32 dma_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Bcm2835Dma *d = instance;
	uint32 offset;
	uint32 i;

	if (!access_is_valid(d, address, size)) {
		return -1;
	}
	offset = (uint32)(address - d->base);
	*value = 0U;
	if ((offset / CHANNEL_SIZE) < CHANNELS) {
		*value = read_channel(d, offset / CHANNEL_SIZE, offset % CHANNEL_SIZE);
	} else if (offset == DMA_ENABLE) {
		*value = d->enable;
	} else if (offset == DMA_INT_STATUS) {
		for (i = 0U; i < CHANNELS; i++) {
			*value |= ((d->channels[i].cs & CS_INT) != 0U) ? (1U << i) : 0U;
		}
	}
	return 0;
}

static sint32 dma_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Dma *d = instance;
	uint32 offset;

	if (!access_is_valid(d, address, size)) {
		return -1;
	}
	offset = (uint32)(address - d->base);
	if ((offset / CHANNEL_SIZE) < CHANNELS) {
		write_channel(d, offset / CHANNEL_SIZE, offset % CHANNEL_SIZE, (uint32)value);
	} else if (offset == DMA_ENABLE) {
		d->enable = (uint32)value;
		work(d);
	}
	return 0;
}

static const AthrillDeviceMmioOps dma_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), dma_mmio_read, dma_mmio_write
};

static sint32 dma_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Bcm2835Dma *d;

	if ((ops == NULL) || (ops->memory_read == NULL) || (ops->memory_write == NULL) || (ops->irq_set == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	d = calloc(1U, sizeof(*d));
	if (d == NULL) {
		return -1;
	}
	d->node = node;
	d->target_ops = ops;
	d->target = args->target;
	if ((node->ops->get_reg(node->context, 0U, &d->base, &d->size) != 0) || (d->size < (CHANNELS * CHANNEL_SIZE))) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(d);
		return -1;
	}
	*instance = d;
	return 0;
}

static sint32 dma_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Dma *d = instance;
	uint32 i;

	for (i = 0U; (i < CHANNELS) && (args->resources->get_interrupt(args->context, NULL, i, &d->channels[i].irq) == 0); i++) {
		d->channel_count = i + 1U;
	}
	if (d->channel_count == 0U) {
		fprintf(stderr, "%s: interrupts is missing\n", d->node->path);
		return -1;
	}
	return args->resources->dma_provide(args->context, &dma_provider, d);
}

/* The requests stay: they are the peripherals'. */
static sint32 dma_reset(void *instance)
{
	Bcm2835Dma *d = instance;
	uint32 i;

	d->enable = (1U << CHANNELS) - 1U;
	for (i = 0U; i < CHANNELS; i++) {
		reset_channel(&d->channels[i]);
		update_irq(d, i);
	}
	return 0;
}

static sint32 dma_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

/* A block is saved as it was read: the memory may have changed since, and part of it is done. */
static void channel_fields(Channel *c, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, c, cs, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block_address, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block.ti, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block.source, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block.destination, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block.length, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block.stride, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, block.next, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, c, loaded);
	ATHRILL_STATE_U32(io, c, debug, UINT32_MAX);
}

static void dma_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Dma *d = instance;
	uint32 i;

	for (i = 0U; i < CHANNELS; i++) {
		channel_fields(&d->channels[i], io);
	}
	ATHRILL_STATE_U32(io, d, enable, UINT32_MAX);
	ATHRILL_STATE_U32(io, d, requested, UINT32_MAX);
	ATHRILL_STATE_U32(io, d, irq_levels, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, d, told_2d);
}

static const AthrillDeviceStateOps dma_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-dma", 1, NULL, dma_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_dma_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-dma", "1", NULL,
	dma_create, free, &dma_mmio, NULL, NULL, NULL,
	dma_connect, dma_reset, dma_tick, NULL, NULL, &dma_state
};
