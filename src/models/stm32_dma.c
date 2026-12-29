/*
 * The STM32F7/H7 DMA controllers (st,stm32-dma-v1; RM0410 chapter 8, RM0433
 * chapter 15): one model per Devicetree node (DMA1, DMA2), driven by request
 * lines (ABI 1.14).
 *
 * Ported from athrill-target-stm32's stm32_dma.c (targets/stm32/peripheral):
 * the registers, the interrupt status flags, NDTR, circular reload, half
 * transfer and transfer complete, and the transfer of each item through
 * the DMA protocol (src/protocol_dma.c) are unchanged. What changed:
 *
 * - The base and the stream interrupts come from the Devicetree (reg,
 *   interrupts in stream order), not from F7/H7 tables.
 * - The peripheral side. Before, the stream found its peripheral by the
 *   peripheral address and exchanged data with it through bridges. Now the
 *   model is the DMA provider of the dmas tuples that name it (cells:
 *   stream, channel, ...): a requester raises its request on (stream,
 *   channel), and while stream s is enabled, its CHSEL equals the channel
 *   and that request is raised, the stream moves one item per request, and
 *   reads or writes the peripheral register at PAR on the bus
 *   (target memory_read/memory_write), as the hardware does. The
 *   peripheral model lowers or keeps its request as that access changes
 *   its state. A request router (the H7 DMAMUX) passes on channel 0, and
 *   CHSEL (reserved on H7) reads 0 there.
 * - Service: whenever a request rises or a stream is enabled, the streams
 *   move items in stream order until none can move (a request that
 *   changes during a move is served by the same loop, not by recursion).
 *   At most SERVICE_LIMIT items per call: a request a peripheral never
 *   lowers on a circular stream would otherwise not end.
 * - SxNDTR, SxPAR, SxM0AR and SxM1AR writes are ignored while EN=1
 *   (RM0410 8.5.6-8.5.8; RM0433 15.5.6-15.5.8).
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_protocol_dma.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DMA_SIZE	0x400U

#define DMA_LISR	0x00U
#define DMA_HISR	0x04U
#define DMA_LIFCR	0x08U
#define DMA_HIFCR	0x0CU
#define DMA_STREAM0	0x10U
#define DMA_STREAM_SIZE	0x18U
#define STREAMS		8U
#define CHANNELS	16U
#define SERVICE_LIMIT	0x40000U

#define SxCR		0U
#define SxNDTR		1U
#define SxPAR		2U
#define SxM0AR		3U
#define SxM1AR		4U
#define SxFCR		5U

#define CR_EN		(1U << 0)
#define CR_TEIE		(1U << 2)
#define CR_HTIE		(1U << 3)
#define CR_TCIE		(1U << 4)
#define CR_DIR_SHIFT	6U
#define CR_CIRC		(1U << 8)
#define CR_PINC		(1U << 9)
#define CR_MINC		(1U << 10)
#define CR_PSIZE_SHIFT	11U
#define CR_MSIZE_SHIFT	13U
#define CR_CHSEL_SHIFT	25U
#define DIR_P2M		0U
#define DIR_M2P		1U

#define FLAG_TE		(1U << 3)
#define FLAG_HT		(1U << 4)
#define FLAG_TC		(1U << 5)

typedef struct DmaType DmaType;

typedef struct {
	DmaType *controller;
	uint32 stream;
} DmaEndpoint;

struct DmaType {
	uint32 base;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	AthrillDeviceIrqLine irq[STREAMS];
	uint32 isr[2];		/* LISR, HISR */
	uint32 stream[STREAMS][6];
	uint32 ndtr_start[STREAMS];	/* NDTR when the stream was enabled (circular reload) */
	uint32 transferred[STREAMS];
	AthrillChannel *channel[STREAMS];
	AthrillDmaProtocol *protocol[STREAMS];
	DmaEndpoint endpoint[STREAMS];
	/* request lines: bit c of requested[s] is the request on channel c of stream s */
	uint32 requested[STREAMS];
	std_bool servicing;
	std_bool moving[STREAMS];	/* an item is on its way */
	std_bool stopped[STREAMS];	/* ... and EN was cleared meanwhile */
	std_bool bus_error[STREAMS];	/* an access of the item being moved failed */
};

static uint64 clock_now(const DmaType *d)
{
	return d->target_ops->time_now(d->target);
}

static void raise(DmaType *d, uint32 s)
{
	(void)d->target_ops->irq_set(d->target, d->irq[s], TRUE);
}

/* The bit position of stream s's flags in LISR/HISR. */
static uint32 flag_shift(uint32 s)
{
	static const uint32 shifts[4] = { 0U, 6U, 16U, 22U };

	return shifts[s % 4U];
}

static uint32 unit(uint32 cr, uint32 shift)
{
	return 1U << ((cr >> shift) & 3U);	/* bytes: 1, 2, 4 */
}

/* One access of the item width; non-zero when the bus refused it (an
 * address nothing answers): the item's transfer error (#113). */
static sint32 bus_read(DmaType *d, uint32 addr, uint32 size, uint32 *value)
{
	uint8 v8 = 0U;
	uint16 v16 = 0U;
	uint32 v32 = 0U;
	sint32 result;

	if (size == 1U) {
		result = d->target_ops->memory_read(d->target, addr, &v8, 1U);
		*value = v8;
	}
	else if (size == 2U) {
		result = d->target_ops->memory_read(d->target, addr, &v16, 2U);
		*value = v16;
	}
	else {
		result = d->target_ops->memory_read(d->target, addr, &v32, 4U);
		*value = v32;
	}
	return result;
}

static sint32 bus_write(DmaType *d, uint32 addr, uint32 size, uint32 value)
{
	uint8 v8 = (uint8)value;
	uint16 v16 = (uint16)value;

	if (size == 1U) {
		return d->target_ops->memory_write(d->target, addr, &v8, 1U);
	}
	if (size == 2U) {
		return d->target_ops->memory_write(d->target, addr, &v16, 2U);
	}
	return d->target_ops->memory_write(d->target, addr, &value, 4U);
}

/* The result of an endpoint's bus access: a failure marks the stream. */
static sint32 bus_result(DmaEndpoint *endpoint, sint32 result)
{
	if (result != 0) {
		endpoint->controller->bus_error[endpoint->stream] = TRUE;
		return -1;
	}
	return 0;
}

static sint32 endpoint_memory_read(void *context, uint64 address, uint8 width,
	uint64 *value)
{
	DmaEndpoint *endpoint = context;
	uint32 data = 0U;
	sint32 result;

	if (value == NULL || address > 0xFFFFFFFFU) {
		return -1;
	}
	result = bus_read(endpoint->controller, (uint32)address, width, &data);
	*value = data;
	return bus_result(endpoint, result);
}

static sint32 endpoint_memory_write(void *context, uint64 address, uint8 width,
	uint64 value)
{
	DmaEndpoint *endpoint = context;

	if (address > 0xFFFFFFFFU) {
		return -1;
	}
	return bus_result(endpoint, bus_write(endpoint->controller, (uint32)address, width, (uint32)value));
}

/* The peripheral side: the register at PAR on the bus. */
static sint32 endpoint_peripheral_read(void *context, uint32 request,
	uint8 width, uint64 *value)
{
	DmaEndpoint *endpoint = context;
	DmaType *d = endpoint->controller;
	uint32 *st = d->stream[endpoint->stream];
	uint32 data = 0U;
	sint32 result;

	if (value == NULL || request != ((st[SxCR] >> CR_CHSEL_SHIFT) & 7U)) {
		return -1;
	}
	result = bus_read(d, st[SxPAR], width, &data);
	*value = data;
	return bus_result(endpoint, result);
}

static sint32 endpoint_peripheral_write(void *context, uint32 request,
	uint8 width, uint64 value)
{
	DmaEndpoint *endpoint = context;
	DmaType *d = endpoint->controller;
	uint32 *st = d->stream[endpoint->stream];

	if (request != ((st[SxCR] >> CR_CHSEL_SHIFT) & 7U)) {
		return -1;
	}
	return bus_result(endpoint, bus_write(d, st[SxPAR], width, (uint32)value));
}

static const AthrillDmaEndpointOps endpoint_ops = {
	.memory_read = endpoint_memory_read,
	.memory_write = endpoint_memory_write,
	.peripheral_read = endpoint_peripheral_read,
	.peripheral_write = endpoint_peripheral_write,
};

static void stream_destroy(DmaType *d, uint32 s)
{
	if (d->protocol[s] != NULL) {
		athrill_dma_protocol_destroy(d->protocol[s]);
		d->protocol[s] = NULL;
	}
	if (d->channel[s] != NULL) {
		athrill_channel_destroy(d->channel[s]);
		d->channel[s] = NULL;
	}
}

static void stream_notify(void *context, AthrillChannelNotification notification,
	std_bool asserted, uint64 time)
{
	DmaEndpoint *endpoint = context;
	DmaType *d = endpoint->controller;
	uint32 s = endpoint->stream;
	uint32 *st = d->stream[s];
	uint32 flags;

	(void)time;
	if (!asserted || notification != ATHRILL_CHANNEL_NOTIFY_COMPLETE) {
		return;
	}
	flags = FLAG_TC;
	d->isr[s / 4U] |= flags << flag_shift(s);
	if ((st[SxCR] & CR_CIRC) != 0U) {
		st[SxNDTR] = d->ndtr_start[s];
		d->transferred[s] = 0U;
	}
	else {
		st[SxNDTR] = 0U;
		st[SxCR] &= ~CR_EN;
	}
	if ((st[SxCR] & CR_TCIE) != 0U) {
		raise(d, s);
	}
}

static std_bool stream_allocate(DmaType *d, uint32 s, AthrillChannelConfig *config)
{
	config->capacity = 1U;
	config->threshold = 1U;
	config->burst = 1U;
	config->selection.kind = ATHRILL_CHANNEL_SELECT_REQUEST;
	config->count_kind = ATHRILL_CHANNEL_COUNT_FIXED;
	config->notifications = ATHRILL_CHANNEL_NOTIFY_COMPLETE;
	config->notify = stream_notify;
	config->notify_context = &d->endpoint[s];
	d->endpoint[s].controller = d;
	d->endpoint[s].stream = s;
	if (athrill_channel_create(config, &d->channel[s]) != 0 ||
	    athrill_dma_protocol_create(d->channel[s], &endpoint_ops,
		&d->endpoint[s], &d->protocol[s]) != 0) {
		stream_destroy(d, s);
		return FALSE;
	}
	return TRUE;
}

static void stream_stop(DmaType *d, uint32 s)
{
	if (d->protocol[s] != NULL) {
		(void)athrill_dma_stop(d->protocol[s], clock_now(d));
	}
	stream_destroy(d, s);
}

static std_bool stream_create(DmaType *d, uint32 s)
{
	uint32 *st = d->stream[s];
	AthrillChannelConfig config;

	stream_destroy(d, s);
	memset(&config, 0, sizeof(config));
	config.peripheral_width = (uint8)unit(st[SxCR], CR_PSIZE_SHIFT);
	config.memory_width = (uint8)unit(st[SxCR], CR_MSIZE_SHIFT);
	if (config.peripheral_width > 4U || config.memory_width > 4U ||
	    st[SxNDTR] == 0U) {
		return FALSE;
	}
	config.selection.value = (st[SxCR] >> CR_CHSEL_SHIFT) & 7U;
	config.count = st[SxNDTR];
	config.circular = (st[SxCR] & CR_CIRC) != 0U;
	config.directions = (((st[SxCR] >> CR_DIR_SHIFT) & 3U) == DIR_M2P) ?
		ATHRILL_CHANNEL_ALLOW_TO_CHILD : ATHRILL_CHANNEL_ALLOW_TO_OWNER;
	if (!stream_allocate(d, s, &config)) {
		return FALSE;
	}
	if (athrill_dma_start(d->protocol[s], st[SxM0AR],
		(st[SxCR] & CR_MINC) != 0U, clock_now(d)) != 0) {
		stream_destroy(d, s);
		return FALSE;
	}
	d->transferred[s] = 0U;
	return TRUE;
}

/* HTIF at the item that reaches half of the start count (RM0410 8.3.14,
 * RM0433 15.3.15): item n/2, at least the first. A one-item transfer sets
 * it with the item, as the chip: NuttX's H7 serial driver frees its TX
 * buffer on a TX DMA callback only when the stream flags carry bit 4 (it
 * tests DMA_SCR_TCIE against them), so a one-byte transfer without HTIF was
 * resent for ever (MAVLink output stopped on the Pixhawk 6C). */
static void stream_half(DmaType *d, uint32 s, uint32 moved)
{
	uint32 *st = d->stream[s];
	uint32 half = d->ndtr_start[s] / 2U;

	if (half == 0U) {
		half = 1U;
	}
	if (moved == half) {
		d->isr[s / 4U] |= FLAG_HT << flag_shift(s);
		if ((st[SxCR] & CR_HTIE) != 0U) {
			raise(d, s);
		}
	}
}

/* A transfer error (RM0410 8.3.19, RM0433 15.3.20): an access of
 * the item failed. TEIF is set instead of any completion, the hardware
 * clears EN, and TEIE raises the stream's interrupt (#113). A direct-mode
 * error (DMEIF) does not arise here: the bus is never busy, a DMA access
 * is granted at once. */
static void stream_error(DmaType *d, uint32 s)
{
	uint32 *st = d->stream[s];

	d->isr[s / 4U] |= FLAG_TE << flag_shift(s);
	st[SxCR] &= ~CR_EN;
	stream_stop(d, s);
	if ((st[SxCR] & CR_TEIE) != 0U) {
		raise(d, s);
	}
}

/* One item of stream s. */
static std_bool stream_move(DmaType *d, uint32 s)
{
	uint32 request = (d->stream[s][SxCR] >> CR_CHSEL_SHIFT) & 7U;
	uint32 moved;
	sint32 result;

	if (d->protocol[s] == NULL) {
		return FALSE;
	}
	moved = ++d->transferred[s];
	d->bus_error[s] = FALSE;
	d->moving[s] = TRUE;
	/* counted before the request: a last item's complete may reload a
	 * circular count */
	result = athrill_dma_request(d->protocol[s], request, clock_now(d));
	d->moving[s] = FALSE;
	if (result == 1) {
		d->stream[s][SxNDTR] = (uint32)athrill_dma_remaining(d->protocol[s]);
		stream_half(d, s, moved);
	}
	else {
		d->transferred[s]--;
		if (d->bus_error[s]) {
			stream_error(d, s);
		}
	}
	if (d->stopped[s]) {
		d->stopped[s] = FALSE;
		stream_stop(d, s);
	}
	return result == 1;
}

/* Stream s may move an item: enabled, and its selected request is raised. */
static std_bool stream_requested(const DmaType *d, uint32 s)
{
	uint32 cr = d->stream[s][SxCR];

	return ((cr & CR_EN) != 0U) && (d->protocol[s] != NULL) &&
		((d->requested[s] >> ((cr >> CR_CHSEL_SHIFT) & 7U)) & 1U) != 0U;
}

/* Move items in stream order until no stream can (see the file comment). */
static void service(DmaType *d)
{
	uint32 moved = 0U;
	std_bool progress = TRUE;
	uint32 s;

	if (d->servicing) {
		return;		/* the running loop sees the change */
	}
	d->servicing = TRUE;
	while (progress && moved < SERVICE_LIMIT) {
		progress = FALSE;
		for (s = 0U; s < STREAMS; s++) {
			if (stream_requested(d, s) && stream_move(d, s)) {
				progress = TRUE;
				moved++;
			}
		}
	}
	d->servicing = FALSE;
}

/* A requester's line: cells stream, channel (ABI 1.14). */
static sint32 dma_request(void *instance, const AthrillDeviceDmaRequestLine *line,
	std_bool asserted)
{
	DmaType *d = instance;
	uint32 s, c;

	if (line == NULL || line->cell_count < 2U || line->cells[0] >= STREAMS ||
	    line->cells[1] >= CHANNELS) {
		return -1;
	}
	s = line->cells[0];
	c = line->cells[1];
	if (asserted) {
		d->requested[s] |= 1U << c;
		service(d);
	}
	else {
		d->requested[s] &= ~(1U << c);
	}
	return 0;
}

static const AthrillDeviceDmaProviderOps dma_provider = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceDmaProviderOps), dma_request
};

static sint32 dma_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	DmaType *d = instance;
	uint32 offset, shift;

	if (address < d->base || address >= (uint64)d->base + DMA_SIZE ||
	    (size != 1U && size != 2U && size != 4U) || result == NULL) {
		return -1;
	}
	offset = ((uint32)address - d->base) & ~3U;
	shift = 8U * ((uint32)address & 3U);
	*result = 0U;
	if (offset <= DMA_HISR) {
		*result = d->isr[offset / 4U] >> shift;
	}
	else if ((offset >= DMA_STREAM0) && (offset < (DMA_STREAM0 + (STREAMS * DMA_STREAM_SIZE)))) {
		uint32 s = (offset - DMA_STREAM0) / DMA_STREAM_SIZE;
		uint32 r = ((offset - DMA_STREAM0) % DMA_STREAM_SIZE) / 4U;

		*result = d->stream[s][r] >> shift;
	}
	return 0;
}

static sint32 dma_write(void *instance, uint64 address, uint32 size, uint64 input)
{
	DmaType *d = instance;
	uint32 offset, shift, mask, value;

	if (address < d->base || address >= (uint64)d->base + DMA_SIZE ||
	    (size != 1U && size != 2U && size != 4U)) {
		return -1;
	}
	offset = ((uint32)address - d->base) & ~3U;
	shift = 8U * ((uint32)address & 3U);
	mask = ((size >= 4U) ? 0xFFFFFFFFU : ((1U << (8U * size)) - 1U)) << shift;
	value = ((uint32)input << shift) & mask;
	if ((offset == DMA_LIFCR) || (offset == DMA_HIFCR)) {
		d->isr[(offset - DMA_LIFCR) / 4U] &= ~value;
		return 0;
	}
	if ((offset >= DMA_STREAM0) && (offset < (DMA_STREAM0 + (STREAMS * DMA_STREAM_SIZE)))) {
		uint32 s = (offset - DMA_STREAM0) / DMA_STREAM_SIZE;
		uint32 r = ((offset - DMA_STREAM0) % DMA_STREAM_SIZE) / 4U;
		uint32 was = d->stream[s][SxCR];

		/* The transfer registers are write-protected while the stream is enabled. */
		if (((was & CR_EN) != 0U) &&
		    ((r == SxNDTR) || (r == SxPAR) || (r == SxM0AR) ||
		     (r == SxM1AR))) {
			return 0;
		}
		d->stream[s][r] = (d->stream[s][r] & ~mask) | value;
		if (r == SxNDTR) {
			d->stream[s][r] &= 0xFFFFU;
		}
		if (d->moving[s] && (r == SxCR)) {
			/* The stream's own item wrote this. The item ends first (RM0410
			 * 8.3.15), and a stop stays a stop. */
			if ((was & CR_EN) == 0U) {
				d->stream[s][SxCR] &= ~CR_EN;
			}
			else if ((d->stream[s][SxCR] & CR_EN) == 0U) {
				d->stopped[s] = TRUE;
			}
			return 0;
		}
		if ((r == SxCR) && ((was & CR_EN) != 0U) &&
		    ((d->stream[s][SxCR] & CR_EN) == 0U)) {
			stream_stop(d, s);
		}
		if ((r == SxCR) && ((was & CR_EN) == 0U) && ((d->stream[s][SxCR] & CR_EN) != 0U)) {
			d->ndtr_start[s] = d->stream[s][SxNDTR];
			if (!stream_create(d, s)) {
				d->stream[s][SxCR] &= ~CR_EN;
			}
			else {
				service(d);
			}
		}
	}
	return 0;
}

static const AthrillDeviceMmioOps dma_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), dma_read, dma_write
};

static sint32 dma_validate(const AthrillDeviceNode *node, char *error, uint32 error_size)
{
	uint32 size;

	if (node->ops->get_u32(node->context, "reg", 1U, &size) != 0 || size != DMA_SIZE) {
		if (error != NULL && error_size != 0U) {
			(void)snprintf(error, error_size, "DMA register window must be 0x%x bytes",
				DMA_SIZE);
		}
		return -1;
	}
	return 0;
}

static sint32 dma_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	DmaType *d = calloc(1U, sizeof(*d));
	uint32 i;

	if (d == NULL || args->target_ops == NULL ||
	    args->target_ops->time_now == NULL || args->target_ops->irq_set == NULL ||
	    args->target_ops->memory_read == NULL || args->target_ops->memory_write == NULL ||
	    args->node->ops->get_u32(args->node->context, "reg", 0U, &d->base) != 0) {
		free(d);
		return -1;
	}
	d->target_ops = args->target_ops;
	d->target = args->target;
	*instance = d;
	return 0;
}

static void dma_destroy(void *instance)
{
	DmaType *d = instance;
	uint32 i;

	for (i = 0U; i < STREAMS; i++) {
		stream_destroy(d, i);
	}
	free(d);
}

static sint32 dma_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	DmaType *d = instance;
	uint32 s;

	/* one interrupt per stream, in stream order (Devicetree interrupts) */
	for (s = 0U; s < STREAMS; s++) {
		if (args->resources->get_interrupt(args->context, NULL, s, &d->irq[s]) != 0) {
			return -1;
		}
	}
	return args->resources->dma_provide(args->context, &dma_provider, d);
}

static sint32 dma_reset(void *instance)
{
	DmaType *d = instance;
	uint32 s, r;

	d->isr[0] = 0U;
	d->isr[1] = 0U;
	for (s = 0U; s < STREAMS; s++) {
		stream_destroy(d, s);
		for (r = 0U; r < 6U; r++) {
			d->stream[s][r] = 0U;
		}
		d->stream[s][SxFCR] = 0x21U;
		d->ndtr_start[s] = 0U;
		d->transferred[s] = 0U;
		d->requested[s] = 0U;
		d->bus_error[s] = FALSE;
	}
	d->servicing = FALSE;
	return 0;
}

static void stream_state(DmaType *d, uint32 s, const AthrillStateIo *io)
{
	AthrillDmaState state = {0};
	if (io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE) {
		athrill_dma_get_state(d->protocol[s], &state);
	}
	uint32 count = ATHRILL_STATE_U32(io, d, ndtr_start[s], UINT32_MAX);
	uint8 peripheral = ATHRILL_STATE_U8(io, &state, peripheral_width, 4U);
	uint8 memory = ATHRILL_STATE_U8(io, &state, memory_width, 4U);
	ATHRILL_STATE_U32(io, &state, selection, UINT32_MAX);
	uint32 directions = ATHRILL_STATE_U32(io, &state, directions, ATHRILL_CHANNEL_ALLOW_TO_OWNER);
	ATHRILL_STATE_BOOL(io, &state, circular);
	ATHRILL_STATE_BOOL(io, &state, memory_increment);
	if (peripheral != memory) {
		if (ATHRILL_STATE_U8(io, &state, packed_bytes, 3U)) {
			ATHRILL_STATE_U32(io, &state, packed, UINT32_MAX);
		}
	}
	if (!count || !peripheral || peripheral == 3U || !memory || memory == 3U || !directions) {
		io->refuse(io->context, "invalid DMA channel configuration");
		return;
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		AthrillChannelConfig config = {0};
		config.peripheral_width = peripheral;
		config.memory_width = memory;
		config.selection.value = state.selection;
		config.count = count;
		config.circular = state.circular;
		config.directions = directions;
		if (!stream_allocate(d, s, &config)) {
			io->refuse(io->context, "cannot allocate DMA stream");
			return;
		}
		athrill_dma_restore(d->protocol[s], &state);
	}
}

static void dma_fields(void *instance, const AthrillStateIo *io)
{
	DmaType *d = instance;
	for (uint32 i = 0; i < 2U; i++) {
		ATHRILL_STATE_U32(io, d, isr[i], UINT32_MAX);
	}
	for (uint32 s = 0; s < STREAMS; s++) {
		uint32 cr = ATHRILL_STATE_U32(io, d, stream[s][SxCR], UINT32_MAX);
		for (uint32 r = SxNDTR; r <= SxFCR; r++) {
			ATHRILL_STATE_U32(io, d, stream[s][r], UINT32_MAX);
		}
		ATHRILL_STATE_U32(io, d, requested[s], UINT32_MAX);
		if (io->mode == ATHRILL_STATE_LOAD) {
			stream_destroy(d, s);
		}
		if (cr & CR_EN) {
			stream_state(d, s, io);
		}
	}
}

static void dma_loaded(void *instance)
{
	DmaType *d = instance;
	for (uint32 s = 0; s < STREAMS; s++) {
		if (d->protocol[s] != NULL) {
			uint32 remaining = d->stream[s][SxNDTR];
			d->transferred[s] = remaining ? d->ndtr_start[s] - remaining : 0U;
			athrill_dma_loaded(d->protocol[s], d->stream[s][SxM0AR], remaining);
		}
	}
}

static const AthrillDeviceStateOps dma_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "st,stm32-dma-v1", 1, NULL, dma_fields, dma_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_stm32_dma_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "stm32-dma", "1", dma_validate,
	dma_create, dma_destroy, &dma_mmio, NULL, NULL, NULL,
	dma_connect, dma_reset, NULL, NULL, NULL, &dma_state
};
