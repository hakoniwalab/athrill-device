/*
 * DesignWare AXI DMA (snps,axi-dma-1.01a).
 * Sources: Zephyr dma_dw_axi.c and Kendryte dmac.h and dmac.c (Apache-2.0),
 * and "RP1 Peripherals" version 1.02a, chapter 9.
 *
 * A channel moves a block from its registers or follows a list in memory.
 * A peripheral can change the requests during a move. The next move uses
 * the new levels, even when the same channel is still working.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHANNELS 8U
#define WINDOW 0x100U
#define COMPVER 0x08U
#define CFG 0x10U
#define CHEN 0x18U
#define INTSTATUS 0x30U
#define STATUS_ENABLE 0x40U
#define SIGNAL_ENABLE 0x48U
#define RESET 0x58U
#define COMMON_MASK 0x10FU
#define DMA_EN 1U
#define INT_EN 2U

#define SAR 0x00U
#define DAR 0x08U
#define BLOCK_TS 0x10U
#define CTL 0x18U
#define CH_CFG 0x20U
#define LLP 0x28U
#define STATUS 0x30U
#define CH_STATUS_ENABLE 0x80U
#define CH_INTSTATUS 0x88U
#define CH_SIGNAL_ENABLE 0x90U
#define CH_INTCLEAR 0x98U

#define ITEMS_MASK 0x3FFFFFU
#define LLP_MASK (UINT64_MAX << 6)
#define SINC (1U << 4)
#define DINC (1U << 6)
#define IOC_BLKTFR (UINT64_C(1) << 58)
#define LLI_LAST (UINT64_C(1) << 62)
#define LLI_VALID (UINT64_C(1) << 63)
#define SRC_WIDTH(ctl) (((ctl) >> 8) & 7U)
#define DST_WIDTH(ctl) (((ctl) >> 11) & 7U)
#define TT_FC(cfg) (((cfg) >> 32) & 7U)
#define SRC_PER(cfg) (((cfg) >> 4) & 63U)
#define DST_PER(cfg) (((cfg) >> 11) & 63U)

#define BLOCK_DONE (1U << 0)
#define TRANSFER_DONE (1U << 1)
#define SRC_ERROR (1U << 5)
#define DST_ERROR (1U << 6)
#define LIST_ERROR (1U << 9)
#define EVENTS (BLOCK_DONE | TRANSFER_DONE | SRC_ERROR | DST_ERROR | LIST_ERROR)

#define WARN_RELOAD 1U
#define WARN_SHADOW 2U
#define WARN_FLOW 4U
#define WARN_HANDSHAKE 8U
#define WARN_WIDTH 16U

typedef struct {
	uint64 sar;
	uint64 dar;
	uint64 ctl;
	uint64 cfg;
	uint64 llp;
	uint32 block_ts;
	uint32 status;
	uint32 status_enable;
	uint32 intstatus;
	uint32 signal_enable;
	uint32 bytes_done;
	std_bool enabled;
	std_bool suspended;
	std_bool loaded;
} Channel;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint64 base;
	uint64 size;
	uint32 channel_count;
	AthrillDeviceIrqLine irq;
	Channel channels[CHANNELS];
	uint32 common_cfg;
	uint32 common_status_enable;
	uint32 common_signal_enable;
	uint64 requested;
	std_bool irq_level;
	uint32 warnings;
	std_bool working;
} DwAxiDmac;

static uint32 interrupt_status(const DwAxiDmac *d)
{
	uint32 status = 0U;

	for (uint32 i = 0U; i < d->channel_count; i++) {
		const Channel *c = &d->channels[i];

		if ((c->intstatus & c->signal_enable) != 0U) {
			status |= 1U << i;
		}
	}
	return status;
}

static std_bool irq_level(const DwAxiDmac *d)
{
	return (d->common_cfg & INT_EN) != 0U && interrupt_status(d) != 0U;
}

static void update_irq(DwAxiDmac *d)
{
	std_bool level = irq_level(d);

	if (level != d->irq_level) {
		d->irq_level = level;
		(void)d->target_ops->irq_set(d->target, d->irq, level);
	}
}

static void stop(Channel *c)
{
	c->enabled = FALSE;
	c->loaded = FALSE;
	c->bytes_done = 0U;
}

static void raise_event(DwAxiDmac *d, Channel *c, uint32 event)
{
	c->intstatus |= event & c->status_enable;
	update_irq(d);
}

static std_bool linked(const Channel *c)
{
	return (c->cfg & 3U) == 3U || (c->cfg & 12U) == 12U;
}

static uint32 block_bytes(const Channel *c)
{
	return (c->block_ts + 1U) << SRC_WIDTH(c->ctl);
}

static uint32 unsupported_cfg(uint64 cfg)
{
	uint32 warnings = 0U;
	uint32 flow = TT_FC(cfg);

	for (uint32 shift = 0U; shift <= 2U; shift += 2U) {
		uint32 mode = (cfg >> shift) & 3U;

		if (mode == 1U) {
			warnings |= WARN_RELOAD;
		} else if (mode == 2U) {
			warnings |= WARN_SHADOW;
		}
	}
	if (flow > 2U) {
		warnings |= WARN_FLOW;
	}
	if ((flow == 1U && ((cfg >> 36) & 1U)) || (flow == 2U && ((cfg >> 35) & 1U))) {
		warnings |= WARN_HANDSHAKE;
	}
	return warnings;
}

static std_bool bad_width(uint64 ctl)
{
	return SRC_WIDTH(ctl) > 4U || DST_WIDTH(ctl) > 4U;
}

static void warn(DwAxiDmac *d, uint32 warnings)
{
	static const char *const messages[] = {
		"MULTBLK 1", "MULTBLK 2", "TT_FC 3 to 7", "software handshaking", "width above 16 bytes"
	};

	for (uint32 i = 0U; i < sizeof(messages) / sizeof(messages[0]); i++) {
		if ((warnings & ~d->warnings & (1U << i)) != 0U) {
			fprintf(stderr, "WARNING: %s: unsupported DMA %s\n", d->node->path, messages[i]);
		}
	}
	d->warnings |= warnings;
}

static std_bool load_item(DwAxiDmac *d, Channel *c)
{
	uint64 item[8];

	if (d->target_ops->memory_read(d->target, c->llp, item, sizeof(item)) != 0 ||
	    (item[4] & LLI_VALID) == 0U) {
		fprintf(stderr, "WARNING: %s: cannot load DMA item at 0x%016" PRIx64 "\n", d->node->path, c->llp);
		stop(c);
		raise_event(d, c, LIST_ERROR);
		return FALSE;
	}
	c->sar = item[0];
	c->dar = item[1];
	c->block_ts = item[2] & ITEMS_MASK;
	c->llp = item[3] & LLP_MASK;
	c->ctl = item[4];
	return TRUE;
}

static std_bool begin_block(DwAxiDmac *d, Channel *c)
{
	uint32 warnings = unsupported_cfg(c->cfg);

	if (warnings == 0U && linked(c) && !load_item(d, c)) {
		return FALSE;
	}
	if (warnings == 0U && bad_width(c->ctl)) {
		warnings |= WARN_WIDTH;
	}
	if (warnings != 0U) {
		warn(d, warnings);
		stop(c);
		raise_event(d, c, SRC_ERROR);
		return FALSE;
	}
	c->loaded = TRUE;
	c->status = 0U;
	return TRUE;
}

static std_bool is_requested(const DwAxiDmac *d, const Channel *c)
{
	uint32 flow = TT_FC(c->cfg);
	uint32 line = flow == 1U ? DST_PER(c->cfg) : SRC_PER(c->cfg);

	return flow == 0U || ((d->requested >> line) & 1U) != 0U;
}

static uint32 move(DwAxiDmac *d, Channel *c)
{
	uint8 data[16];
	uint32 width = TT_FC(c->cfg) == 1U ? DST_WIDTH(c->ctl) : SRC_WIDTH(c->ctl);
	uint32 size = 1U << width;
	uint32 left = block_bytes(c) - c->bytes_done;

	if (size > left) {
		size = left;
	}
	if (d->target_ops->memory_read(d->target, c->sar, data, size) != 0) {
		return SRC_ERROR;
	}
	if (d->target_ops->memory_write(d->target, c->dar, data, size) != 0) {
		return DST_ERROR;
	}
	if ((c->ctl & SINC) == 0U) {
		c->sar += size;
	}
	if ((c->ctl & DINC) == 0U) {
		c->dar += size;
	}
	c->bytes_done += size;
	c->status = (c->bytes_done >> SRC_WIDTH(c->ctl)) & ITEMS_MASK;
	return 0U;
}

static void end_block(DwAxiDmac *d, Channel *c)
{
	uint32 events = (c->ctl & IOC_BLKTFR) != 0U ? BLOCK_DONE : 0U;

	c->loaded = FALSE;
	c->bytes_done = 0U;
	if (!linked(c) || (c->ctl & LLI_LAST) != 0U) {
		stop(c);
		events |= TRANSFER_DONE;
	}
	/* The interrupt can suspend the channel before the next item is read. */
	raise_event(d, c, events);
}

static std_bool work_on(DwAxiDmac *d, Channel *c)
{
	std_bool moved = FALSE;

	while (c->enabled && !c->suspended && (d->common_cfg & DMA_EN) != 0U) {
		if (!c->loaded && !begin_block(d, c)) {
			break;
		}
		if (!is_requested(d, c)) {
			break;
		}
		uint32 error = move(d, c);

		if (error != 0U) {
			fprintf(stderr, "WARNING: %s: cannot move from 0x%016" PRIx64 " to 0x%016" PRIx64 "\n",
				d->node->path, c->sar, c->dar);
			stop(c);
			raise_event(d, c, error);
			break;
		}
		moved = TRUE;
		if (c->bytes_done == block_bytes(c)) {
			end_block(d, c);
		}
	}
	return moved;
}

/* A move can wake a channel whose turn has already passed. */
static void work(DwAxiDmac *d)
{
	std_bool moved = TRUE;

	if (d->working) {
		return;
	}
	d->working = TRUE;
	while (moved) {
		moved = FALSE;
		for (uint32 i = 0U; i < d->channel_count; i++) {
			moved |= work_on(d, &d->channels[i]);
		}
	}
	d->working = FALSE;
}

static sint32 dma_request(void *instance, const AthrillDeviceDmaRequestLine *line, std_bool asserted)
{
	DwAxiDmac *d = instance;
	uint64 bit;

	if (line == NULL || line->cell_count != 1U || line->cells[0] >= 64U) {
		return -1;
	}
	bit = UINT64_C(1) << line->cells[0];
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

/* Request lines belong to the peripherals. Warnings are once per instance. */
static sint32 dma_reset(void *instance)
{
	DwAxiDmac *d = instance;

	memset(d->channels, 0, sizeof(d->channels));
	d->common_cfg = 0U;
	d->common_status_enable = 0U;
	d->common_signal_enable = 0U;
	update_irq(d);
	return 0;
}

static uint32 read_chen(const DwAxiDmac *d)
{
	uint32 value = 0U;

	for (uint32 i = 0U; i < d->channel_count; i++) {
		const Channel *c = &d->channels[i];

		if (c->enabled) {
			value |= 1U << i;
		}
		if (c->suspended) {
			value |= 1U << (16U + i);
		}
	}
	return value;
}

static void write_chen(DwAxiDmac *d, uint64 value)
{
	for (uint32 i = 0U; i < d->channel_count; i++) {
		Channel *c = &d->channels[i];
		uint64 bit = UINT64_C(1) << i;

		if ((value & (bit << 8)) != 0U) {
			if ((value & bit) == 0U) {
				stop(c);
			} else if (!c->enabled) {
				c->enabled = TRUE;
				c->status = 0U;
			}
		}
		if ((value & (bit << 24)) != 0U) {
			c->suspended = (value & (bit << 16)) != 0U;
		}
		if ((value & (bit << 40)) != 0U && (value & (bit << 32)) != 0U) {
			stop(c);
		}
	}
	work(d);
}

static uint64 read_common(const DwAxiDmac *d, uint32 offset)
{
	switch (offset) {
	case COMPVER:
		return 0x3130322AU;
	case CFG:
		return d->common_cfg;
	case CHEN:
		return read_chen(d);
	case INTSTATUS:
		return interrupt_status(d);
	case STATUS_ENABLE:
		return d->common_status_enable;
	case SIGNAL_ENABLE:
		return d->common_signal_enable;
	default:
		return 0U;
	}
}

static void write_common(DwAxiDmac *d, uint32 offset, uint64 value)
{
	switch (offset) {
	case CFG:
		d->common_cfg = value & (DMA_EN | INT_EN);
		update_irq(d);
		work(d);
		break;
	case CHEN:
		write_chen(d, value);
		break;
	case STATUS_ENABLE:
		d->common_status_enable = value & COMMON_MASK;
		break;
	case SIGNAL_ENABLE:
		d->common_signal_enable = value & COMMON_MASK;
		break;
	case RESET:
		if ((value & 1U) != 0U) {
			dma_reset(d);
		}
		break;
	default:
		break;
	}
}

static uint64 read_channel(const Channel *c, uint32 offset)
{
	switch (offset) {
	case SAR:
		return c->sar;
	case DAR:
		return c->dar;
	case BLOCK_TS:
		return c->block_ts;
	case CTL:
		return c->ctl;
	case CH_CFG:
		return c->cfg;
	case LLP:
		return c->llp;
	case STATUS:
		return c->status;
	case CH_STATUS_ENABLE:
		return c->status_enable;
	case CH_INTSTATUS:
		return c->intstatus;
	case CH_SIGNAL_ENABLE:
		return c->signal_enable;
	default:
		return 0U;
	}
}

static void write_channel(DwAxiDmac *d, Channel *c, uint32 offset, uint64 value)
{
	if (c->enabled && offset <= LLP) {
		return;
	}
	switch (offset) {
	case SAR:
		c->sar = value;
		break;
	case DAR:
		c->dar = value;
		break;
	case BLOCK_TS:
		c->block_ts = value & ITEMS_MASK;
		break;
	case CTL:
		c->ctl = value;
		break;
	case CH_CFG:
		c->cfg = value;
		break;
	case LLP:
		c->llp = value & LLP_MASK;
		break;
	case CH_STATUS_ENABLE:
		c->status_enable = (uint32)value;
		break;
	case CH_SIGNAL_ENABLE:
		c->signal_enable = (uint32)value;
		update_irq(d);
		break;
	case CH_INTCLEAR:
		c->intstatus &= ~(uint32)value;
		update_irq(d);
		break;
	default:
		break;
	}
}

static std_bool valid_access(const DwAxiDmac *d, uint64 address, uint32 size)
{
	return (size == 4U || size == 8U) && (address & (size - 1U)) == 0U &&
		address >= d->base && address - d->base <= d->size - size;
}

static uint64 read_register(const DwAxiDmac *d, uint64 offset)
{
	uint64 window = offset / WINDOW;

	if (window == 0U) {
		return read_common(d, offset);
	}
	if (window <= d->channel_count) {
		return read_channel(&d->channels[window - 1U], offset % WINDOW);
	}
	return 0U;
}

static sint32 dma_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const DwAxiDmac *d = instance;
	uint64 offset;

	if (!valid_access(d, address, size)) {
		return -1;
	}
	offset = address - d->base;
	*value = read_register(d, offset & ~UINT64_C(7));
	if (size == 4U) {
		*value = (uint32)(*value >> ((offset & 4U) * 8U));
	}
	return 0;
}

static sint32 dma_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	DwAxiDmac *d = instance;
	uint64 offset;
	uint64 window;

	if (!valid_access(d, address, size)) {
		return -1;
	}
	offset = address - d->base;
	window = offset / WINDOW;
	if (size == 4U) {
		uint32 shift = (offset & 4U) * 8U;
		uint64 mask = (uint64)UINT32_MAX << shift;

		offset &= ~UINT64_C(7);
		value = (read_register(d, offset) & ~mask) | ((uint64)(uint32)value << shift);
	}
	if (window == 0U) {
		write_common(d, offset, value);
	} else if (window <= d->channel_count) {
		write_channel(d, &d->channels[window - 1U], offset % WINDOW, value);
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
	uint32 count;
	uint32 cells;
	uint64 base;
	uint64 size;
	DwAxiDmac *d;

	if (ops == NULL || ops->memory_read == NULL || ops->memory_write == NULL || ops->irq_set == NULL ||
	    node->ops->struct_size < sizeof(AthrillDeviceNodeOps) || node->ops->get_reg == NULL ||
	    node->ops->get_u32 == NULL) {
		return -1;
	}
	if (node->ops->get_u32(node->context, "dma-channels", 0U, &count) != 0 || count == 0U || count > CHANNELS ||
	    node->ops->get_u32(node->context, "#dma-cells", 0U, &cells) != 0 || cells != 1U ||
	    node->ops->get_reg(node->context, 0U, &base, &size) != 0 || size < WINDOW * (1U + count)) {
		fprintf(stderr, "%s: invalid dma-channels, #dma-cells or reg\n", node->path);
		return -1;
	}
	d = calloc(1U, sizeof(*d));
	if (d == NULL) {
		return -1;
	}
	d->node = node;
	d->target_ops = ops;
	d->target = args->target;
	d->base = base;
	d->size = size;
	d->channel_count = count;
	*instance = d;
	return 0;
}

static sint32 dma_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	DwAxiDmac *d = instance;
	AthrillDeviceIrqLine extra;

	if (args->resources->get_interrupt == NULL || args->resources->dma_provide == NULL ||
	    args->resources->get_interrupt(args->context, NULL, 0U, &d->irq) != 0 ||
	    args->resources->get_interrupt(args->context, NULL, 1U, &extra) == 0) {
		return -1;
	}
	return args->resources->dma_provide(args->context, &dma_provider, d);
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

static std_bool valid_channel(const Channel *c)
{
	if ((c->llp & ~LLP_MASK) != 0U || (c->intstatus & ~EVENTS) != 0U) {
		return FALSE;
	}
	if (!c->loaded) {
		return c->bytes_done == 0U;
	}
	if (!c->enabled || unsupported_cfg(c->cfg) != 0U || bad_width(c->ctl) ||
	    (linked(c) && (c->ctl & LLI_VALID) == 0U)) {
		return FALSE;
	}
	uint32 width = TT_FC(c->cfg) == 1U ? DST_WIDTH(c->ctl) : SRC_WIDTH(c->ctl);

	return c->bytes_done < block_bytes(c) && (c->bytes_done & ((1U << width) - 1U)) == 0U &&
		c->status == (c->bytes_done >> SRC_WIDTH(c->ctl));
}

static void channel_fields(Channel *c, Channel *check, const AthrillStateIo *io)
{
	check->sar = ATHRILL_STATE_U64(io, c, sar);
	check->dar = ATHRILL_STATE_U64(io, c, dar);
	check->ctl = ATHRILL_STATE_U64(io, c, ctl);
	check->cfg = ATHRILL_STATE_U64(io, c, cfg);
	check->llp = ATHRILL_STATE_U64(io, c, llp);
	check->block_ts = ATHRILL_STATE_U32(io, c, block_ts, ITEMS_MASK);
	check->status = ATHRILL_STATE_U32(io, c, status, ITEMS_MASK);
	check->status_enable = ATHRILL_STATE_U32(io, c, status_enable, UINT32_MAX);
	check->intstatus = ATHRILL_STATE_U32(io, c, intstatus, EVENTS);
	check->signal_enable = ATHRILL_STATE_U32(io, c, signal_enable, UINT32_MAX);
	check->bytes_done = ATHRILL_STATE_U32(io, c, bytes_done, (ITEMS_MASK << 4) | 15U);
	check->enabled = ATHRILL_STATE_BOOL(io, c, enabled);
	check->suspended = ATHRILL_STATE_BOOL(io, c, suspended);
	check->loaded = ATHRILL_STATE_BOOL(io, c, loaded);
	if (io->mode == ATHRILL_STATE_CHECK && !valid_channel(check)) {
		io->refuse(io->context, "invalid DMA channel");
	}
}

static void dma_fields(void *instance, const AthrillStateIo *io)
{
	DwAxiDmac *d = instance;
	DwAxiDmac check = {0};

	check.channel_count = d->channel_count;
	for (uint32 i = 0U; i < d->channel_count; i++) {
		channel_fields(&d->channels[i], &check.channels[i], io);
	}
	check.common_cfg = ATHRILL_STATE_U32(io, d, common_cfg, DMA_EN | INT_EN);
	check.common_status_enable = ATHRILL_STATE_U32(io, d, common_status_enable, COMMON_MASK);
	check.common_signal_enable = ATHRILL_STATE_U32(io, d, common_signal_enable, COMMON_MASK);
	ATHRILL_STATE_U64(io, d, requested);
	check.irq_level = ATHRILL_STATE_BOOL(io, d, irq_level);
	ATHRILL_STATE_U32(io, d, warnings, 31U);
	if (io->mode == ATHRILL_STATE_CHECK) {
		if (((check.common_status_enable | check.common_signal_enable) & ~COMMON_MASK) != 0U) {
			io->refuse(io->context, "invalid common DMA enables");
		}
		if (check.irq_level != irq_level(&check)) {
			io->refuse(io->context, "invalid DMA interrupt level");
		}
	}
}

static const AthrillDeviceStateOps dma_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "snps,axi-dma-1.01a", 1, NULL, dma_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_dw_axi_dmac_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "dw-axi-dmac", "1", NULL,
	dma_create, free, &dma_mmio, NULL, NULL, NULL,
	dma_connect, dma_reset, dma_tick, NULL, NULL, &dma_state
};
