/* AM1808 EDMA3 channel controller. SPRUH82C 17.2, 17.4.2.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"

#include <stdlib.h>
#include <string.h>

enum { CHANNELS = 32, QUICK = 8, SETS = 128, REGIONS = 4, DEPTH = 16 };
enum { HARDWARE, MANUAL, CHAIN, QDMA };
enum { OPT, SRC, COUNTS, DST, BIDX, LINK, CIDX, CCNT };
enum {
	SAM = 1, DAM = 2, AB = 4, STATIC = 8, EARLY = 1 << 11,
	TCINTEN = 1 << 20, ITCINTEN = 1 << 21, TCCHEN = 1 << 22, ITCCHEN = 1 << 23
};

typedef struct {
	uint32 word[8];
} ParameterSet;

typedef struct {
	uint8 entry[DEPTH], direct;
	std_bool bypass;
	unsigned head, count, watermark;
} Queue;

typedef struct {
	ParameterSet sets[SETS];
	uint32 mapping[QUICK], queue_number[5], threshold, priority;
	Queue queues[2];
	uint32 pending[4], enabled, secondary, missed, lines;
	uint32 quick_enabled, quick_secondary, quick_missed;
	uint32 access[REGIONS], quick_access[REGIONS];
	uint32 interrupt_enable, interrupt_pending, error;
	std_bool draining;
} Controller;

typedef struct {
	Am1808Device device;
	AthrillDeviceIrqLine completion[REGIONS], error;
	unsigned regions, queue_count;
	Controller state;
} Edma;

static void pulse(Edma *e, AthrillDeviceIrqLine line)
{
	e->device.target_ops->irq_set(e->device.target, line, TRUE);
	e->device.target_ops->irq_set(e->device.target, line, FALSE);
}

static void evaluate(Edma *e, uint32 previous, unsigned region)
{
	Controller *c = &e->state;
	uint32 active = c->interrupt_enable & c->interrupt_pending;
	for (unsigned i = 0; i < e->regions; i++) {
		if ((active & c->access[i]) && (i == region || !(previous & c->access[i]))) {
			pulse(e, e->completion[i]);
		}
	}
}

static void report_error(Edma *e, uint32 *reg, uint32 bits)
{
	Controller *c = &e->state;
	std_bool first = !(c->missed | c->quick_missed | c->error);
	*reg |= bits;
	if (first) {
		pulse(e, e->error);
	}
}

static void post(Edma *e, unsigned type, uint32 bits)
{
	Controller *c = &e->state;
	uint32 *missed = type == QDMA ? &c->quick_missed : &c->missed;
	uint32 repeated = bits & c->pending[type];
	if (repeated) {
		report_error(e, missed, repeated);
	}
	c->pending[type] |= bits;
}

static void quick_trigger(Edma *e, unsigned set, unsigned word)
{
	Controller *c = &e->state;
	for (unsigned i = 0; i < QUICK; i++) {
		uint32 map = c->mapping[i];
		if ((c->quick_enabled & (1U << i)) && (map >> 5) == set &&
		    (word == 8 || ((map >> 2) & 7) == word)) {
			post(e, QDMA, 1U << i);
		}
	}
}

static void complete(Edma *e, uint32 options, std_bool final)
{
	Controller *c = &e->state;
	unsigned code = (options >> 12) & 63;
	if (code >= CHANNELS) {
		return;
	}
	uint32 bit = 1U << code;
	if (options & (final ? TCINTEN : ITCINTEN)) {
		uint32 previous = c->interrupt_enable & c->interrupt_pending;
		c->interrupt_pending |= bit;
		evaluate(e, previous, REGIONS);
	}
	if (options & (final ? TCCHEN : ITCCHEN)) {
		post(e, CHAIN, bit);
	}
}

static void reload(Edma *e, unsigned set)
{
	Controller *c = &e->state;
	ParameterSet *p = &c->sets[set];
	unsigned link = p->word[LINK] & 0xffff;
	unsigned next = (link & 0x3fff) >> 5;
	if (link == 0xffff || (link & 31) || next >= SETS) {
		*p = (ParameterSet){0};
		p->word[LINK] = 0xffff;
	} else {
		*p = c->sets[next];
	}
	quick_trigger(e, set, 8);
}

static void advance(Edma *e, unsigned set, std_bool final)
{
	uint32 *p = e->state.sets[set].word;
	if (p[OPT] & STATIC) {
		return;
	}
	if (final) {
		reload(e, set);
		return;
	}
	/* A-sync advances from the last array, AB-sync from the first. */
	std_bool next_frame = (p[OPT] & AB) || (p[COUNTS] >> 16) == 1;
	uint32 index = p[next_frame ? CIDX : BIDX];
	p[SRC] += (int16_t)index;
	p[DST] += (int16_t)(index >> 16);
	if (next_frame) {
		p[CCNT]--;
		if (!(p[OPT] & AB)) {
			p[COUNTS] = (p[COUNTS] & 0xffff) | (p[LINK] & 0xffff0000);
		}
	} else {
		p[COUNTS] -= 1U << 16;
	}
}

static std_bool copy_array(Edma *e, uint32 source, uint32 destination, unsigned length, uint32 options)
{
	const AthrillDeviceTargetOps *ops = e->device.target_ops;
	unsigned width = 1U << ((options >> 8) & 7);
	for (unsigned offset = 0; offset < length;) {
		unsigned from = (options & SAM) ? offset % width : offset;
		unsigned to = (options & DAM) ? offset % width : offset;
		unsigned size = 4;
		while (size > length - offset || ((source + from) | (destination + to)) % size ||
		       ((options & (SAM | DAM)) && size > width)) {
			size /= 2;
		}
		uint8 data[4];
		if (ops->memory_read(e->device.target, source + from, data, size) != 0 ||
		    ops->memory_write(e->device.target, destination + to, data, size) != 0) {
			return FALSE;
		}
		offset += size;
	}
	return TRUE;
}

static void transfer(Edma *e, unsigned event)
{
	Controller *c = &e->state;
	unsigned channel = event & 31;
	std_bool quick = (event >> 6) == QDMA;
	unsigned set = quick ? c->mapping[channel] >> 5 : channel;
	uint32 bit = 1U << channel;
	uint32 *secondary = quick ? &c->quick_secondary : &c->secondary;
	ParameterSet request = c->sets[set];
	const uint32 *p = request.word;
	unsigned bytes = p[COUNTS] & 0xffff;
	unsigned arrays = p[COUNTS] >> 16;
	unsigned frames = p[CCNT];
	std_bool empty = !bytes || !arrays || !frames;
	std_bool final = empty || (frames == 1 && ((p[OPT] & AB) || arrays == 1));
	advance(e, set, final);
	if (!(bytes | arrays | frames)) {
		report_error(e, quick ? &c->quick_missed : &c->missed, bit);
	} else {
		*secondary &= ~bit;
	}
	if (empty || (p[OPT] & EARLY)) {
		complete(e, p[OPT], final);
	}
	if (empty) {
		return;
	}
	uint32 source = p[SRC], destination = p[DST];
	unsigned count = (p[OPT] & AB) ? arrays : 1;
	for (unsigned i = 0; i < count; i++) {
		if (!copy_array(e, source, destination, bytes, p[OPT])) {
			return;
		}
		source += (int16_t)p[BIDX];
		destination += (int16_t)(p[BIDX] >> 16);
	}
	if (!(p[OPT] & EARLY)) {
		complete(e, p[OPT], final);
	}
}

static void enqueue(Edma *e, unsigned type, unsigned channel)
{
	Controller *c = &e->state;
	unsigned index = type == QDMA ? 4 : channel / 8;
	unsigned number = (c->queue_number[index] >> (4 * (channel % 8))) & 7;
	if (number >= e->queue_count) {
		return;
	}
	Queue *q = &c->queues[number];
	if (q->count == DEPTH) {
		return;
	}
	uint32 bit = 1U << channel;
	c->pending[type] &= ~bit;
	if (type == QDMA) {
		c->quick_secondary |= bit;
	} else {
		c->secondary |= bit;
	}
	/* SPRUH82C 17.2.10.1. An idle transfer controller takes the first
	 * request directly, leaving the queue history and watermark alone. */
	uint8 event = (type << 6) | channel;
	if (!q->count && !q->bypass) {
		q->direct = event;
		q->bypass = TRUE;
		return;
	}
	q->entry[(q->head + q->count) % DEPTH] = event;
	q->count++;
	if (q->count > q->watermark) {
		q->watermark = q->count;
	}
	if (q->count >= ((c->threshold >> (number * 8)) & 31)) {
		report_error(e, &c->error, 1U << number);
	}
}

static void arbitrate(Edma *e)
{
	/* SPRUH82C 17.2.13.2. The queue entry encodings differ from the priority. */
	static const unsigned order[] = { HARDWARE, CHAIN, MANUAL };
	Controller *c = &e->state;
	for (unsigned channel = 0; channel < CHANNELS; channel++) {
		uint32 bit = 1U << channel;
		if (c->secondary & bit) {
			continue;
		}
		for (unsigned i = 0; i < 3; i++) {
			unsigned type = order[i];
			if ((c->pending[type] & bit) && (type != HARDWARE || (c->enabled & bit))) {
				enqueue(e, type, channel);
				break;
			}
		}
	}
	for (unsigned channel = 0; channel < QUICK; channel++) {
		if (c->pending[QDMA] & ~c->quick_secondary & (1U << channel)) {
			enqueue(e, QDMA, channel);
		}
	}
}

static void drain(Edma *e)
{
	Controller *c = &e->state;
	/* A peripheral MMIO operation can post another event synchronously. */
	if (c->draining) {
		return;
	}
	c->draining = TRUE;
	for (unsigned transfers = 0; ; transfers++) {
		arbitrate(e);
		Queue *q = &c->queues[0];
		if (!q->count && !q->bypass) {
			q = &c->queues[1];
		}
		if (!q->count && !q->bypass) {
			break;
		}
		/* A circular chain with no external pacing must yield to the CPU. */
		if (transfers == 65536) {
			report_error(e, &c->error, 1U << 16);
			break;
		}
		if (q->bypass) {
			q->bypass = FALSE;
			transfer(e, q->direct);
		} else {
			unsigned event = q->entry[q->head];
			q->head = (q->head + 1) % DEPTH;
			q->count--;
			transfer(e, event);
		}
	}
	c->draining = FALSE;
}

static sint32 request(void *instance, const AthrillDeviceDmaRequestLine *line, std_bool asserted)
{
	Edma *e = instance;
	Controller *c = &e->state;
	if (!line || !line->cell_count || line->cells[0] >= CHANNELS) {
		return -1;
	}
	uint32 bit = 1U << line->cells[0];
	if (!asserted) {
		c->lines &= ~bit;
	} else if (!(c->lines & bit)) {
		c->lines |= bit;
		post(e, HARDWARE, bit);
		drain(e);
	}
	return 0;
}

static const AthrillDeviceDmaProviderOps provider = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(provider), request
};

static uint32 channel_read(const Controller *c, unsigned reg)
{
	switch (reg) {
	case 0x00:
		return c->pending[HARDWARE];
	case 0x10:
		return c->pending[MANUAL];
	case 0x18:
		return c->pending[CHAIN];
	case 0x20:
		return c->enabled;
	case 0x38:
		return c->secondary;
	case 0x50:
		return c->interrupt_enable;
	case 0x68:
		return c->interrupt_pending;
	case 0x80:
		return c->pending[QDMA];
	case 0x84:
		return c->quick_enabled;
	case 0x90:
		return c->quick_secondary;
	default:
		return 0;
	}
}

static void channel_write(Edma *e, unsigned reg, unsigned region, uint32 bits)
{
	Controller *c = &e->state;
	switch (reg) {
	case 0x08:
		c->pending[HARDWARE] &= ~bits;
		break;
	case 0x10:
		post(e, MANUAL, bits);
		break;
	case 0x28:
		c->enabled &= ~bits;
		break;
	case 0x30:
		c->enabled |= bits;
		break;
	case 0x40:
		c->secondary &= ~bits;
		break;
	case 0x58:
		c->interrupt_enable &= ~bits;
		break;
	case 0x60: {
		uint32 previous = c->interrupt_enable & c->interrupt_pending;
		c->interrupt_enable |= bits;
		evaluate(e, previous, REGIONS);
		break;
	}
	case 0x70:
		c->interrupt_pending &= ~bits;
		break;
	case 0x78:
		if (bits & 1) {
			evaluate(e, region == REGIONS ? 0 : UINT32_MAX, region);
		}
		break;
	case 0x88:
		c->quick_enabled &= ~bits;
		break;
	case 0x8c:
		c->quick_enabled |= bits;
		break;
	case 0x94:
		c->quick_secondary &= ~bits;
		c->pending[QDMA] &= ~bits;
		break;
	}
}

static uint32 access_mask(const Controller *c, unsigned reg, unsigned region)
{
	if (reg == 0x78) {
		return 1;
	}
	if (reg >= 0x80) {
		return region == REGIONS ? 0xff : c->quick_access[region];
	}
	return region == REGIONS ? UINT32_MAX : c->access[region];
}

static uint32 *configuration(Controller *c, unsigned offset, uint32 *mask)
{
	*mask = UINT32_MAX;
	if (offset >= 0x200 && offset < 0x220) {
		*mask = 0xffc;
		return &c->mapping[(offset - 0x200) / 4];
	}
	if ((offset >= 0x240 && offset < 0x250) || offset == 0x260) {
		*mask = 0x77777777;
		return &c->queue_number[offset == 0x260 ? 4 : (offset - 0x240) / 4];
	}
	if (offset >= 0x340 && offset < 0x360 && !(offset & 4)) {
		return &c->access[(offset - 0x340) / 8];
	}
	if (offset >= 0x380 && offset < 0x390) {
		*mask = 0xff;
		return &c->quick_access[(offset - 0x380) / 4];
	}
	if (offset == 0x620) {
		*mask = 0x1f1f;
		return &c->threshold;
	}
	if (offset == 0x284) {
		*mask = 0x77;
		return &c->priority;
	}
	return NULL;
}

static uint32 global_read(Edma *e, unsigned offset)
{
	Controller *c = &e->state;
	uint32 mask;
	uint32 *config = configuration(c, offset, &mask);
	if (config) {
		return *config;
	}
	if (offset >= 0x400 && offset < 0x400 + 64 * e->queue_count) {
		return c->queues[(offset - 0x400) / 64].entry[(offset / 4) % DEPTH];
	}
	if (offset >= 0x600 && offset < 0x600 + 4 * e->queue_count) {
		unsigned index = (offset - 0x600) / 4;
		Queue *q = &c->queues[index];
		return q->head | (q->count << 8) | (q->watermark << 16) |
			(((c->error >> index) & 1) << 24);
	}
	switch (offset) {
	case 0:
		return 0x40015300;
	case 4:
		return 0x203344 | ((e->queue_count - 1) << 16);
	case 0x300:
		return c->missed;
	case 0x310:
		return c->quick_missed;
	case 0x318:
		return c->error;
	case 0x640:
		return (c->queues[0].count ? 1U << 16 : 0) | (c->queues[1].count ? 1U << 17 : 0) |
			(c->draining ? 0x14 : 0);
	default:
		return 0;
	}
}

static void global_write(Edma *e, unsigned offset, uint64 address, uint32 size, uint32 value)
{
	Controller *c = &e->state;
	uint32 mask;
	uint32 *config = configuration(c, offset, &mask);
	if (config) {
		if (e->queue_count == 1 && offset >= 0x240 && offset <= 0x260) {
			return;
		}
		*config = am1808_merge(*config, address, size, value) & mask;
		return;
	}
	uint32 bits = am1808_merge(0, address, size, value);
	switch (offset) {
	case 0x308:
		c->missed &= ~bits;
		break;
	case 0x314:
		c->quick_missed &= ~bits;
		break;
	case 0x31c:
		c->error &= ~bits;
		for (unsigned i = 0; i < e->queue_count; i++) {
			if (bits & (1U << i)) {
				c->queues[i].watermark = 0;
			}
		}
		break;
	case 0x320:
		if ((bits & 1) && (c->missed | c->quick_missed | c->error)) {
			pulse(e, e->error);
		}
		break;
	}
}

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Edma *e = instance;
	Controller *c = &e->state;
	if (!value || !am1808_access(&e->device, address, size, 0x8000)) {
		return -1;
	}
	unsigned offset = (address - e->device.base) & ~3U;
	uint32 word = 0;
	if (offset < 0x1000) {
		word = global_read(e, offset);
	} else if (offset < 0x1100 || (offset >= 0x2000 && offset < 0x2800)) {
		unsigned region = offset < 0x2000 ? REGIONS : (offset - 0x2000) / 0x200;
		unsigned reg = offset & 0x1ff;
		word = channel_read(c, reg) & access_mask(c, reg, region);
	} else if (offset >= 0x4000 && offset < 0x5000) {
		word = c->sets[(offset - 0x4000) / 32].word[(offset / 4) % 8];
	}
	*value = am1808_extract(word, address, size);
	return 0;
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Edma *e = instance;
	Controller *c = &e->state;
	if (!am1808_access(&e->device, address, size, 0x8000)) {
		return -1;
	}
	unsigned offset = (address - e->device.base) & ~3U;
	if (offset < 0x1000) {
		global_write(e, offset, address, size, value);
	} else if (offset < 0x1100 || (offset >= 0x2000 && offset < 0x2800)) {
		unsigned region = offset < 0x2000 ? REGIONS : (offset - 0x2000) / 0x200;
		unsigned reg = offset & 0x1ff;
		uint32 bits = am1808_merge(0, address, size, value);
		channel_write(e, reg, region, bits & access_mask(c, reg, region));
	} else if (offset >= 0x4000 && offset < 0x5000) {
		unsigned set = (offset - 0x4000) / 32;
		unsigned word = (offset / 4) % 8;
		uint32 *field = &c->sets[set].word[word];
		*field = am1808_merge(*field, address, size, value);
		if (word == CCNT) {
			*field &= 0xffff;
		}
		if (size == 4 || (word != OPT && word != SRC && word != DST)) {
			quick_trigger(e, set, word);
		}
	}
	drain(e);
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Edma *e = calloc(1, sizeof(*e));
	if (!e || am1808_init(&e->device, args, 0x5000) != 0 ||
	    !args->target_ops->memory_read || !args->target_ops->memory_write) {
		free(e);
		return -1;
	}
	e->queue_count = e->device.base == 0x01e30000 ? 1 : 2;
	*instance = e;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Edma *e = instance;
	am1808_connect(&e->device, args);
	const AthrillDeviceResourceOps *r = args->resources;
	AthrillDeviceIrqLine lines[REGIONS + 1];
	unsigned count = 0;
	while (count <= REGIONS && r->get_interrupt(args->context, NULL, count, &lines[count]) == 0) {
		count++;
	}
	if (count < 2) {
		return -1;
	}
	e->regions = count - 1;
	memcpy(e->completion, lines, e->regions * sizeof(*lines));
	e->error = lines[e->regions];
	return r->dma_provide(args->context, &provider, e);
}

static sint32 reset(void *instance)
{
	Edma *e = instance;
	e->state = (Controller){ .threshold = e->queue_count == 2 ? 0x1010 : 0x10 };
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_register, write_register
};

static void check_event(const AthrillStateIo *io, uint8 event)
{
	if ((event >> 6) == QDMA && (event & 31) >= QUICK) {
		io->refuse(io->context, "invalid QDMA channel in queue");
	}
}

static void edma_fields(void *instance, const AthrillStateIo *io)
{
	Edma *e = instance;

	for (unsigned i = 0; i < SETS; i++) {
		for (unsigned j = 0; j <= CCNT; j++) {
			ATHRILL_STATE_U32(io, e, state.sets[i].word[j], j == CCNT ? 0xffff : UINT32_MAX);
		}
	}
	for (unsigned i = 0; i < QUICK; i++) {
		ATHRILL_STATE_U32(io, e, state.mapping[i], 0xffc);
	}
	for (unsigned i = 0; i < 5; i++) {
		ATHRILL_STATE_U32(io, e, state.queue_number[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, e, state.threshold, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.priority, UINT32_MAX);
	for (unsigned i = 0; i < e->queue_count; i++) {
		unsigned head = ATHRILL_STATE_U32(io, e, state.queues[i].head, DEPTH - 1);
		unsigned count = ATHRILL_STATE_U32(io, e, state.queues[i].count, DEPTH);
		ATHRILL_STATE_U32(io, e, state.queues[i].watermark, DEPTH);
		if (ATHRILL_STATE_BOOL(io, e, state.queues[i].bypass)) {
			check_event(io, ATHRILL_STATE_U8(io, e, state.queues[i].direct, UINT8_MAX));
		}
		/* QENTRY exposes the old entries too, even when the queue is empty. */
		for (unsigned j = 0; j < DEPTH; j++) {
			unsigned slot = (head + j) % DEPTH;
			uint8 event = ATHRILL_STATE_U8(io, e, state.queues[i].entry[slot], UINT8_MAX);
			if (j < count) {
				check_event(io, event);
			}
		}
	}
	for (unsigned i = 0; i <= QDMA; i++) {
		ATHRILL_STATE_U32(io, e, state.pending[i], i == QDMA ? 0xff : UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, e, state.enabled, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.secondary, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.missed, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.lines, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.quick_enabled, 0xff);
	ATHRILL_STATE_U32(io, e, state.quick_secondary, 0xff);
	ATHRILL_STATE_U32(io, e, state.quick_missed, 0xff);
	for (unsigned i = 0; i < REGIONS; i++) {
		ATHRILL_STATE_U32(io, e, state.access[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, e, state.quick_access[i], 0xff);
	}
	ATHRILL_STATE_U32(io, e, state.interrupt_enable, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.interrupt_pending, UINT32_MAX);
	ATHRILL_STATE_U32(io, e, state.error, UINT32_MAX);
}

static const AthrillDeviceStateOps edma_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,edma3-tpcc", 1, NULL, edma_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_edma_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "am1808-edma",
	.model_version = "1",
	.create = create,
	.destroy = free,
	.mmio = &mmio,
	.connect = connect,
	.reset = reset,
	.state = &edma_state
};
