/* docs/design/state/esp32-gdma.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { C3, S3 };
enum { READ, WRITE, RESET, TICK, TX, RX, POKE, BAD_LINE };
enum { IN, OUT };
enum { MAX_PAIRS = 5, MAX_CHANNELS = 10, RAM_SIZE = 1024, MAX_BYTES = 64 };
#define BASE 0x6003f000U
#define RAM 0x3fc88000U
#define SRC (RAM + 0x200)
#define DST (RAM + 0x300)
#define A(n) (RAM + 16U * (n))
#define OWNER 0x80000000U
#define EOF_BIT 0x40000000U
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))
#define WORD(offset) ACCESS(offset, 4)
#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) \
	X(L01) X(X01) X(P01) X(D01) X(P02) X(E01) X(M01) X(T01) X(G01) X(I01) X(T02)
PART_LINES(LINES);

static const AthrillDeviceModelOps *const models[] = {
	&athrill_device_esp32c3_gdma_model, &athrill_device_esp32s3_gdma_model
};

static uint32 pairs(unsigned config)
{
	return config == C3 ? 3 : 5;
}

static uint32 groups(unsigned config)
{
	return config == C3 ? 3 : 10;
}

static uint32 window(unsigned config)
{
	return config == C3 ? 0x400 : 0x410;
}

static uint64 rate(unsigned config)
{
	return config == C3 ? 160000000 : 240000000;
}

/* The same external memory travels with a restored machine. */
typedef struct {
	uint8 bytes[RAM_SIZE];
} Memory;

static void start_memory(Memory *memory)
{
	/* Give random starts usable lists, including a ring and an empty buffer. */
	for (uint32 n = 0; n < 12; n++) {
		uint32 size = n == 11 ? 0 : 2 + n;
		uint32 words[] = {OWNER | (n % 2 ? EOF_BIT : 0) | (size * 4097),
			(n % 2 ? SRC : DST) + 16 * n, n % 2 ? 0 : A(n + 1)};

		if (n == 11 || n == 9) {
			words[2] = A(n);
		}
		memcpy(memory->bytes + 16 * n, words, sizeof(words));
	}
	for (uint32 i = 0x200; i < 0x300; i++) {
		memory->bytes[i] = (uint8)i;
	}
}

static uint8 *place(Memory *memory, uint64 address, uint32 size)
{
	if (address >= 0x3c000000 && address < 0x3c000100) {
		address += DST - 0x3c000000;
	}
	if (address < RAM || address - RAM + size > RAM_SIZE) {
		return NULL;
	}
	return memory->bytes + (address - RAM);
}

static void compare_memory(const Memory *memory)
{
	for (uint32 i = 0; i < RAM_SIZE; i += 8) {
		uint64 word;

		memcpy(&word, memory->bytes + i, 8);
		part_output('m', word);
	}
}

static void poke(Memory *memory, uint32 address, uint32 value)
{
	uint8 *p = place(memory, address, 4);

	TEST_CHECK(p);
	memcpy(p, &value, 4);
}

static void transfer_bytes(uint8 *data, uint32 size)
{
	for (uint32 i = 0; i < size; i++) {
		part_output('b', data[i]);
	}
}

typedef struct {
	unsigned config;
	AthrillDeviceNode node;
	void *dma;
	const AthrillDeviceDmaProviderOps *provider;
	uint64 clock;
	Memory memory;
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	*base = BASE;
	*size = window(((World *)context)->config);
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	*size = 4;
	return !strcmp(name, "interrupts") || !strcmp(name, "#dma-cells") ||
	       !strcmp(name, "athrill,clock-frequencies") ? 0 : -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	*value = !strcmp(name, "#dma-cells") ? 1 : 80000000;
	return index ? -1 : 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)name;
	line->value = index;
	return index < groups(((World *)context)->config) ? 0 : -1;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	World *w = context;

	TEST_CHECK(instance == w->dma && ops->stream && !ops->request);
	w->provider = ops;
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(high ? 'i' : 'j', line.value);
	return 0;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static uint64 now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static uint64 frequency(void *context)
{
	return rate(((World *)context)->config);
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	uint8 *p = place(&((World *)context)->memory, address, size);

	if (!p) {
		return -1;
	}
	memcpy(data, p, size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	part_touch();
	uint8 *p = place(&((World *)context)->memory, address, size);

	if (!p) {
		return -1;
	}
	memcpy(p, data, size);
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency,
		.memory_read = memory_read, .memory_write = memory_write, .irq_set = irq_set, .end_batch = end_batch
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .dma_provide = provide, .request_tick = request_tick
	};
	World *w = calloc(1, sizeof(*w));
	const AthrillDeviceModelOps *model = models[config];

	(void)restoring;
	TEST_CHECK(w);
	w->config = config;
	start_memory(&w->memory);
	w->node = (AthrillDeviceNode){.path = "/dma", .matched_compatible = model->state->type, .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	TEST_CHECK(!model->create(&create, &w->dma));
	TEST_CHECK(!model->connect(w->dma, &connect));
	TEST_CHECK(!model->reset(w->dma));
	return w;
}

static void close_world(void *context)
{
	World *w = context;

	models[w->config]->destroy(w->dma);
	free(w);
}

static void *instance(void *context)
{
	return ((World *)context)->dma;
}

static void carry(void *from, void *to)
{
	((World *)to)->memory = ((World *)from)->memory;
}

static uint64 call(void *context, const PartEvent *event, uint64 clock)
{
	World *w = context;
	const AthrillDeviceModelOps *model = models[w->config];
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value = 0;
	AthrillDeviceTickResult tick = {0};

	w->clock = clock;
	switch (event->op) {
	case READ:
		if (model->mmio->read(w->dma, address, size, &value)) {
			value = UINT64_MAX;
		} else {
			compare_memory(&w->memory);
		}
		break;
	case WRITE:
		value = (uint64)model->mmio->write(w->dma, address, size, event->b);
		break;
	case RESET:
		value = (uint64)model->reset(w->dma);
		break;
	case TICK:
		TEST_CHECK(!model->tick(w->dma, clock, &tick));
		TEST_CHECK(tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		compare_memory(&w->memory);
		value = tick.next_event_interval;
		break;
	case POKE:
		poke(&w->memory, event->a, event->b);
		break;
	default: {
		AthrillDeviceDmaRequestLine line = {.cell_count = 1, .cells = {event->a}};
		uint8 data[MAX_BYTES];

		size = event->b & 0xff;
		TEST_CHECK(size <= MAX_BYTES);
		for (uint32 i = 0; i < size; i++) {
			data[i] = 0xa0 + i;
		}
		if (event->op == BAD_LINE) {
			line.cell_count = event->b >> 8;
		}
		value = (uint64)w->provider->stream(w->dma, event->a == UINT32_MAX ? NULL : &line,
			data, size, event->op == RX, (event->b & 0x100) != 0);
		if (event->op == TX && value != UINT64_MAX) {
			transfer_bytes(data, size);
		}
		break;
	}
	}
	if (value != UINT64_MAX && (event->op == TX || event->op == RX || event->op == WRITE)) {
		compare_memory(&w->memory);
	}
	return value;
}

/* F keeps a register image indexed by byte offset. Channel numbers are interleaved. */
typedef struct {
	uint32 desc, pos, bf0, bf1, next, eof;
	std_bool runs;
} Channel;

typedef struct {
	unsigned config;
	Memory memory;
	uint32 reg[0x410 / 4];
	Channel channel[MAX_CHANNELS];
	uint32 bfr[MAX_PAIRS];
	uint64 due[MAX_PAIRS];
	std_bool irq[MAX_CHANNELS];
} F;

#define base(config, c) (((config) == C3 ? 0x70U : 0U) + (c) * 0x60U)

#define link(config, c) (base(config, c) + ((config) == C3 ? 0x10U : 0x20U))

#define select_reg(config, c) (base(config, c) + ((config) == C3 ? 0x30U : 0x48U))

static uint32 raw(unsigned config, uint32 group)
{
	if (config == C3) {
		return group * 16;
	}
	return 8 + 192 * (group % 5) + 96 * (group / 5);
}

static uint32 mask(unsigned config, uint32 offset)
{
	if (config == C3) {
		if (offset == 0x40) {
			return 0x37;
		}
		if (offset == 0x44) {
			return 13;
		}
		if (offset == 0x48) {
			return UINT32_MAX;
		}
	} else {
		if (offset >= 0x3cc && offset <= 0x3f0) {
			return 127;
		}
		switch (offset) {
		case 0x3c0:
			return 0x37;
		case 0x3c4:
			return 0x70;
		case 0x3c8:
			return 0x17;
		case 0x404:
			return 1;
		case 0x40c:
			return UINT32_MAX;
		}
	}
	for (uint32 c = 0; c < 2 * pairs(config); c++) {
		if (offset == base(config, c)) {
			return c % 2 ? 63 : 31;
		}
		if (offset == base(config, c) + 4) {
			return config == C3 ? 0x1000 : c % 2 ? 0x7000 : 0x7fff;
		}
		if (offset == link(config, c)) {
			return c % 2 ? 0xfffff : 0x1fffff;
		}
		if (config == S3 && offset == base(config, c) + 0x3c) {
			return 0xf00;
		}
		if (offset == select_reg(config, c) - 4) {
			return 15;
		}
		if (offset == select_reg(config, c)) {
			return 63;
		}
	}
	return 0;
}

static void reset(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	memset(f->channel, 0, sizeof(f->channel));
	memset(f->bfr, 0, sizeof(f->bfr));
	memset(f->due, 0, sizeof(f->due));
	if (f->config == C3) {
		f->reg[0x48 / 4] = 0x2008250;
	} else {
		f->reg[0x3c4 / 4] = 0x20;
		f->reg[0x40c / 4] = 0x2101180;
	}
	for (uint32 c = 0; c < 2 * pairs(f->config); c++) {
		if (c % 2) {
			f->reg[base(f->config, c) / 4] = 8;
		} else {
			f->reg[link(f->config, c) / 4] = 1 << 20;
			if (f->config == S3) {
				f->reg[base(S3, c) / 4 + 1] = 12;
			}
		}
		f->reg[select_reg(f->config, c) / 4] = 63;
		if (f->config == S3) {
			f->reg[base(S3, c) / 4 + 15] = 0xf00;
			f->reg[0x3cc / 4 + c] = 14;
		}
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	start_memory(&f->memory);
	reset(f);
}

static uint32 int_mask(unsigned config, uint32 group)
{
	return config == C3 ? 0x1fff : group < 5 ? 0x3ff : 0xff;
}

static uint32 status(const F *f, uint32 group)
{
	uint32 i = raw(f->config, group) / 4;

	return f->reg[i] & f->reg[i + 2];
}

static void notify_part(F *f)
{

	L(I01);
	for (uint32 group = 0; group < groups(f->config); group++) {
		std_bool high = status(f, group) != 0;

		if (f->irq[group] != high) {
			f->irq[group] = high;
			part_output(high ? 'i' : 'j', group);
		}
	}
}

static uint32 read_reg(const F *f, uint32 offset)
{
	unsigned config = f->config;

	for (uint32 group = 0; group < groups(config); group++) {
		uint32 r = raw(config, group);

		if (offset == r || offset == r + 8) {
			L(Q01);
			return f->reg[offset / 4];
		}
		if (offset == r + 4) {
			L(Q01);
			return status(f, group);
		}
	}
	for (uint32 c = 0; c < 2 * pairs(config); c++) {
		const Channel *ch = &f->channel[c];
		uint32 l = link(config, c);

		if (offset == l) {
			L(Q01);
			return f->reg[l / 4] | (ch->runs ? 0 : 1U << (24 - c % 2));
		}
		if (offset == l - 8) {
			L(Q02);
			if (config == C3) {
				return c % 2 ? 0x7800002 : 0x7800003;
			}
			return c % 2 ? 0x780002a : 0xf00003a;
		}
		if (offset > l && offset <= l + 24) {
			uint32 values[] = {ch->desc % 0x40000, ch->eof, c % 2 ? f->bfr[c / 2] : 0,
				ch->next, ch->bf0, ch->bf1};

			L(Q02);
			return values[(offset - l) / 4 - 1];
		}
	}
	if (mask(config, offset)) {
		L(Q01);
		return f->reg[offset / 4];
	}
	L(Q02);
	return 0;
}

static uint32 *events(F *f, uint32 c)
{
	uint32 group = c / 2;

	if (f->config == S3 && c % 2) {
		group += 5;
	}
	return &f->reg[raw(f->config, group) / 4];
}

static void error(F *f, uint32 c)
{
	Channel *ch = &f->channel[c];

	L(X01);
	*events(f, c) |= f->config == C3 ? (c % 2 ? 64 : 32) : (c % 2 ? 4 : 8);
	ch->desc = 0;
	ch->runs = FALSE;
	ch->pos = 0;
}

static std_bool allowed(const F *f, uint32 address)
{
	if (f->config == C3) {
		return address >= 0x3fc80000 && address < 0x3fce0000;
	}
	return (address >= 0x3fc88000 && address < 0x3fd00000) ||
	       (address >= 0x3c000000 && address < 0x3e000000);
}

static uint32 word(const F *f, uint32 address)
{
	uint32 value;

	memcpy(&value, f->memory.bytes + (address - RAM), 4);
	return value;
}

static void take(F *f, uint32 c, uint32 address)
{
	Channel *ch = &f->channel[c];
	uint32 conf1 = f->reg[base(f->config, c) / 4 + 1];

	L(L01);
	ch->bf1 = ch->bf0;
	ch->bf0 = address;
	ch->runs = TRUE;
	ch->desc = address;
	ch->pos = 0;
	ch->next = 0;
	if (address < RAM || address > RAM + RAM_SIZE - 12) {
		error(f, c);
		return;
	}
	ch->next = word(f, address + 8);
	if ((conf1 & 4096 && !(word(f, address) & OWNER)) || !allowed(f, word(f, address + 4))) {
		error(f, c);
	}
}

static uint32 length(const F *f, uint32 c)
{
	return word(f, f->channel[c].desc) / 4096 % 4096;
}

static std_bool copy_enabled(const F *f, uint32 n)
{
	return (f->reg[base(f->config, 2 * n) / 4] & 16) != 0;
}

static void schedule(F *f, uint32 n, uint64 clock)
{
	if (!copy_enabled(f, n) || !f->channel[2 * n].runs || !f->channel[2 * n + 1].runs) {
		f->due[n] = 0;
	} else if (!f->due[n]) {
		uint32 bytes = length(f, 2 * n + 1);
		uint64 delta = ((bytes < 4 ? 4 : bytes) * rate(f->config) + 319999999) / 320000000;

		L(M01);
		f->due[n] = delta > UINT64_MAX - clock ? UINT64_MAX : clock + delta;
	}
}

static void write_reg(F *f, uint32 offset, uint32 value, uint64 clock)
{
	unsigned config = f->config;

	L(W01);
	for (uint32 group = 0; group < groups(config); group++) {
		uint32 r = raw(config, group);

		if (offset == r || offset == r + 12) {
			f->reg[r / 4] &= ~value;
		}
		if (offset == r + 8) {
			f->reg[offset / 4] = value & int_mask(config, group);
		}
	}
	if (mask(config, offset)) {
		f->reg[offset / 4] = value & mask(config, offset);
	}
	for (uint32 c = 0; c < 2 * pairs(config); c++) {
		Channel *ch = &f->channel[c];

		if (offset == base(config, c) && (value & 1)) {
			L(W02);
			ch->desc = ch->pos = 0;
			ch->runs = FALSE;
		}
		if (offset == link(config, c)) {
			uint32 stop = 1U << (21 - c % 2);

			L(W03);
			if (value & stop) {
				ch->runs = FALSE;
				ch->pos = ch->desc = 0;
			}
			if (value & (2 * stop)) {
				take(f, c, 0x3fc00000 + value % 0x100000);
			}
			if ((value & (4 * stop)) && !ch->runs && ch->desc) {
				ch->next = word(f, ch->desc + 8);
				if (ch->next) {
					take(f, c, ch->next);
				}
			}
		}
		if (offset == base(config, c) || offset == link(config, c)) {
			L(W04);
			schedule(f, c / 2, clock);
		}
	}
}

static void complete(F *f, uint32 c, std_bool last)
{
	Channel *ch = &f->channel[c];
	uint32 conf = f->reg[base(f->config, c) / 4];
	uint32 header = word(f, ch->desc);
	uint32 *raw_bits = events(f, c);

	if (c % 2) {
		L(D01);
		*raw_bits |= f->config == C3 ? 8 : 1;
		if (header & EOF_BIT) {
			*raw_bits |= f->config == C3 ? 16 : 2;
			f->bfr[c / 2] = ch->eof;
			ch->eof = ch->desc;
		}
		if ((conf & 6) == 4) {
			poke(&f->memory, ch->desc, header & ~OWNER);
		}
	} else {
		L(E01);
		uint32 updated = header % 4096 + 4096 * ch->pos;

		if (last) {
			updated |= EOF_BIT;
			ch->eof = ch->desc;
		}
		if (conf & 2) {
			updated |= header & OWNER;
		}
		poke(&f->memory, ch->desc, updated);
		*raw_bits |= last ? 3 : 1;
	}
	ch->next = word(f, ch->desc + 8);
	if (ch->next) {
		take(f, c, ch->next);
	} else {
		ch->runs = FALSE;
		ch->pos = 0;
		if (c % 2 && (header & EOF_BIT)) {
			*raw_bits |= f->config == C3 ? 256 : 8;
		}
	}
}

static uint32 transfer(F *f, uint32 c, uint8 *data, uint32 want, std_bool last, std_bool single)
{
	Channel *ch = &f->channel[c];
	uint32 count = 0;
	uint32 empty = 0;

	if (c % 2) {
		L(P01);
	} else {
		L(P02);
	}
	while (ch->runs && (count != want || single)) {
		uint32 capacity = c % 2 ? length(f, c) : word(f, ch->desc) % 4096;
		uint32 amount = capacity - ch->pos;

		if (amount > want - count) {
			amount = want - count;
		}
		if (amount) {
			uint8 *buffer = place(&f->memory, word(f, ch->desc + 4) + ch->pos, amount);

			if (!buffer) {
				error(f, c);
				break;
			}
			if (c % 2) {
				memcpy(data + count, buffer, amount);
			} else {
				memcpy(buffer, data + count, amount);
			}
			ch->pos += amount;
			count += amount;
			empty = 0;
		}
		if (ch->pos == capacity || (last && count == want)) {
			complete(f, c, last && count == want);
			if (!amount && ch->runs && ++empty == 4096) {
				L(G01);
				error(f, c);
			}
		}
		if (single) {
			break;
		}
	}
	if (c % 2 == 0 && count < want) {
		*events(f, c) |= f->config == C3 ? 128 : 16;
	}
	return count;
}

static uint32 first_due(const F *f)
{
	uint32 first = MAX_PAIRS;

	for (uint32 n = 0; n < pairs(f->config); n++) {
		if (f->due[n] && (first == MAX_PAIRS || f->due[n] < f->due[first])) {
			first = n;
		}
	}
	return first;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint32 n = first_due(f);

	return n == MAX_PAIRS ? PART_NO_CLOCK : f->due[n];
}

static void advance(F *f, uint64 clock)
{
	uint32 empty[MAX_PAIRS] = {0};

	L(T01);
	uint32 n = first_due(f);

	while (n != MAX_PAIRS && f->due[n] <= clock) {
		uint64 start = f->due[n];
		uint32 out = 2 * n + 1;
		uint8 bytes[4096];
		std_bool last = (word(f, f->channel[out].desc) & EOF_BIT) != 0;
		uint32 want = length(f, out) - f->channel[out].pos;
		uint32 got = transfer(f, out, bytes, want, FALSE, TRUE);

		if (got) {
			empty[n] = 0;
			transfer(f, 2 * n, bytes, got, last, FALSE);
		} else if (++empty[n] == 4096 && f->channel[out].runs) {
			L(G01);
			error(f, out);
		}
		f->due[n] = 0;
		schedule(f, n, start);
		if (start == UINT64_MAX && f->due[n] == start) {
			break;
		}
		n = first_due(f);
	}
	notify_part(f);
}

static uint64 stream(F *f, const PartEvent *event)
{
	uint32 p = event->a;
	uint32 size = event->b & 255;
	uint8 data[MAX_BYTES];
	uint32 moved = 0;

	if (event->op == BAD_LINE || p > 9 || (f->config == C3 && (p == 1 || p == 4 || p == 5 || p == 9))) {
		return UINT64_MAX;
	}
	for (uint32 i = 0; i < size; i++) {
		data[i] = 0xa0 + i;
	}
	uint32 direction = event->op == RX ? IN : OUT;

	for (uint32 n = 0; n < pairs(f->config); n++) {
		uint32 c = n * 2 + direction;

		if (f->channel[c].runs && !copy_enabled(f, n) && f->reg[select_reg(f->config, c) / 4] == p) {
			moved = transfer(f, c, data, size, direction == IN && (event->b & 256), FALSE);
			break;
		}
	}
	notify_part(f);
	if (direction == OUT) {
		transfer_bytes(data, size);
	}
	compare_memory(&f->memory);
	return moved;
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;

	(void)known;
	switch (event->op) {
	case RESET:
		reset(f);
		notify_part(f);
		return 0;
	case TICK:
		advance(f, clock);
		L(T02);
		compare_memory(&f->memory);
		return first_due(f) == MAX_PAIRS ? PART_NO_CLOCK : due(f) - clock;
	case POKE:
		poke(&f->memory, offset, event->b);
		return 0;
	case READ:
	case WRITE:
		break;
	default:
		return stream(f, event);
	}
	if (offset >= window(f->config) || offset % 4 || event->a >> 32 != 4) {
		L(A01);
		return UINT64_MAX;
	}
	L(A02);
	advance(f, clock);

	if (event->op == READ) {
		compare_memory(&f->memory);
		return read_reg(f, offset);
	}
	write_reg(f, offset, event->b, clock);
	notify_part(f);
	part_output('e', 0);
	compare_memory(&f->memory);
	return 0;
}

/* Map the register image to the order in which X is saved. */
static uint32 kept_offset(unsigned config, uint32 i)
{
	static const uint32 globals[][5] = {{0x44, 0x48, 0x40}, {0x3c8, 0x40c, 0x3c0, 0x3c4, 0x404}};
	uint32 first = config == C3 ? 3 : 5;
	uint32 words = config == C3 ? 5 : 7;

	if (i < first) {
		return globals[config][i];
	}
	i -= first;
	uint32 c = 2 * (i / words % pairs(config)) + (i / words >= pairs(config));
	uint32 regs[] = {base(config, c), base(config, c) + 4, link(config, c),
		select_reg(config, c) - 4, select_reg(config, c), base(config, c) + 0x3c, 0x3cc + 4 * c};

	return regs[i % words];
}

static uint32 kept_count(unsigned config)
{
	return config == C3 ? 33 : 75;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 i = 0; i < kept_count(f->config); i++) {
		part_x(to, "kept", f->reg[kept_offset(f->config, i) / 4]);
	}
	for (uint32 i = 0; i < groups(f->config); i++) {
		uint32 r = raw(f->config, i) / 4;

		part_x(to, "raw", f->reg[r]);
		part_x(to, "ena", f->reg[r + 2]);
		part_x(to, "irq", f->irq[i]);
	}
	for (uint32 i = 0; i < 2 * pairs(f->config); i++) {
		const Channel *ch = &f->channel[2 * (i % pairs(f->config)) + (i >= pairs(f->config))];

		part_x(to, "runs", ch->runs);
		part_x(to, "desc", ch->desc);
		part_x(to, "pos", ch->pos);
		part_x(to, "bf0", ch->bf0);
		part_x(to, "bf1", ch->bf1);
		part_x(to, "next", ch->next);
		part_x(to, "eof", ch->eof);
	}
	for (uint32 n = 0; n < pairs(f->config); n++) {
		part_x(to, "bfr", f->bfr[n]);
		part_x(to, "due", f->due[n]);
	}
}

static uint64 value(const PartX *saved, const char *name, uint32 index)
{
	char field[32];

	snprintf(field, sizeof(field), "%s[%u]", name, index);
	return part_value(saved, field);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	unsigned config = ((const F *)context)->config;
	uint32 first = config == C3 ? 3 : 5;
	uint32 words = config == C3 ? 5 : 7;

	(void)clock;
	for (uint32 i = 0; i < kept_count(config); i++) {
		PART_CHECK(!(value(saved, "kept", i) & ~mask(config, kept_offset(config, i))), "C01");
	}
	for (uint32 i = 0; i < groups(config); i++) {
		uint32 r = value(saved, "raw", i);
		uint32 e = value(saved, "ena", i);
		uint32 irq = value(saved, "irq", i);

		PART_CHECK(!((r | e) & ~int_mask(config, i)) && irq <= 1, "C01");
		PART_CHECK(irq == ((r & e) != 0), "C02");
	}
	for (uint32 i = 0; i < 2 * pairs(config); i++) {
		uint32 runs = value(saved, "runs", i);
		uint32 pos = value(saved, "pos", i);

		PART_CHECK(runs <= 1 && pos <= 4095, "C01");
		PART_CHECK(runs ? value(saved, "desc", i) != 0 : pos == 0, "C03");
	}
	for (uint32 n = 0; n < pairs(config); n++) {
		std_bool active = (value(saved, "kept", first + words * n) & 16) &&
			value(saved, "runs", n) && value(saved, "runs", n + pairs(config));

		PART_CHECK((value(saved, "due", n) > 0) == active, "C04");
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	unsigned config = f->config;
	static const uint32 conf[] = {0, 1, 2, 4, 6, 8, 16, 16, 16, 31};
	static const uint32 commands[] = {0, 1, 2, 2, 2, 2, 3, 4, 6, 7};
	static const uint32 buffers[] = {SRC, DST, SRC + 252, DST + 252, 0x3c000000, 0x3fc80000, 0, 0x3fd00000};
	static const uint32 sizes[] = {0, 1, 3, 4, 8, 16, 32, 4095};
	uint32 choice = part_random(random, 100);
	uint32 c = part_random(random, 2 * pairs(config));
	uint32 n = part_random(random, 12);
	uint32 p = part_random(random, 3);

	if (choice < 18) {
		uint32 which = part_random(random, 3);
		uint32 v;

		if (!which) {
			uint32 amount = PART_PICK(random, sizes);

			v = amount | (amount << 12);
			v |= part_random(random, 4) << 30;
		} else if (which == 1) {
			v = PART_PICK(random, buffers);
		} else {
			v = part_random(random, 3) ? A(n + 1) : 0;
		}
		/* Only word 2 of a descriptor in use can be edited. */
		for (uint32 i = 0; i < 2 * pairs(config); i++) {
			if (f->channel[i].runs && f->channel[i].desc == A(n) && which < 2) {
				which = 2;
				v = 0;
			}
		}
		return (PartEvent){POKE, A(n) + which * 4, v};
	}
	if (choice < 38) {
		uint32 command = PART_PICK(random, commands);
		uint32 address = part_random(random, 8) ? A(n) : RAM + RAM_SIZE;

		if (f->reg[select_reg(config, c) / 4] == 63 && !copy_enabled(f, c / 2)) {
			return (PartEvent){WRITE, WORD(select_reg(config, c)), 0};
		}
		return (PartEvent){WRITE, WORD(link(config, c)), (command << (21 - c % 2)) | (address & 0xfffff)};
	}
	if (choice < 48) {
		return (PartEvent){WRITE, WORD(base(config, c)), PART_PICK(random, conf)};
	}
	if (choice < 53) {
		return (PartEvent){WRITE, WORD(base(config, c) + 4), part_random(random, 2) << 12};
	}
	if (choice < 59) {
		return (PartEvent){WRITE, WORD(select_reg(config, c)), p};
	}
	if (choice < 77) {
		uint32 size = part_random(random, 33);
		uint32 last = part_random(random, 2);
		uint32 selected = f->reg[select_reg(config, c) / 4];

		if (selected < 3) {
			p = selected;
		}
		return (PartEvent){c % 2 ? TX : RX, p, size | (last << 8)};
	}
	if (choice < 86) {
		uint32 group = part_random(random, groups(config));
		uint32 offset = raw(config, group) + 4 * part_random(random, 4);

		return (PartEvent){WRITE, WORD(offset), part_random(random, 0x2000)};
	}
	if (choice < 92) {
		uint32 offset = part_random(random, window(config) / 4);

		return (PartEvent){READ, WORD(4 * offset), 0};
	}
	if (choice < 95) {
		return (PartEvent){WRITE, ACCESS(base(config, c), 2), 0};
	}
	return (PartEvent){choice == 99 ? RESET : TICK, 0, 0};
}

#define W(offset, v) {0, {WRITE, WORD(offset), v}, 0, NULL}
#define R(offset, v) {0, {READ, WORD(offset), 0}, v, NULL}
#define BAD(op, offset, size) {0, {op, ACCESS(offset, size), 0}, -1, NULL}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define T(wait, next) {wait, {TICK, 0, 0}, next, NULL}
#define P(address, v) {0, {POKE, address, v}, 0, NULL}
#define DESC(n, header, buffer, next) P(A(n), header), P(A(n) + 4, buffer), P(A(n) + 8, next)
#define SEND(size, moved) {0, {TX, 0, size}, moved, NULL}
#define RECEIVE(size, last, moved) {0, {RX, 0, size + 256 * (last)}, moved, NULL}
#define GO(config, c, n) W(link(config, c), (0x400000U >> ((c) % 2)) | (A(n) & 0xfffff))
#define SELECT(config, c) W(select_reg(config, c), 0)
#define COPY(config, n, in, out) W(base(config, 2 * (n)), 16), GO(config, 2 * (n), in), GO(config, 2 * (n) + 1, out)

static PartStep f01[2][5 * (0x410 / 4) + 21];

static uint32 registers(unsigned config)
{
	F f = {.config = config};
	PartStep *steps = f01[config];
	uint32 k = 0;

	reset(&f);
	steps[k++] = (PartStep)BAD(READ, -4, 4);
	steps[k++] = (PartStep)BAD(WRITE, window(config), 4);
	steps[k++] = (PartStep)BAD(READ, 1, 4);
	steps[k++] = (PartStep)BAD(WRITE, 2, 4);
	for (uint32 size = 0; size <= 8; size++) {
		if (size != 4) {
			steps[k++] = (PartStep)BAD(READ, 0, size);
			steps[k++] = (PartStep)BAD(WRITE, 0, size);
		}
	}
	for (uint32 offset = 0; offset < window(config); offset += 4) {
		steps[k++] = (PartStep)R(offset, read_reg(&f, offset));
		steps[k++] = (PartStep)W(offset, UINT32_MAX);
		write_reg(&f, offset, UINT32_MAX, 0);
		steps[k++] = (PartStep)R(offset, read_reg(&f, offset));
		if (mask(config, offset)) {
			steps[k++] = (PartStep)W(offset, 0);
			write_reg(&f, offset, 0, 0);
			steps[k++] = (PartStep)R(offset, read_reg(&f, offset));
		}
	}
	steps[k++] = (PartStep)Z;
	return k;
}

static const PartStep f02[] = {
	DESC(0, OWNER | EOF_BIT | 0x6006, SRC, 0), SELECT(C3, 1), GO(C3, 1, 0),
	SEND(6, 6), R(0, 0x118), W(12, UINT32_MAX), GO(C3, 1, 0),
	SEND(1, 1), R(0, 0), SEND(2, 2), R(0, 0), SEND(3, 3), R(0, 0x118),
	DESC(0, OWNER | EOF_BIT | 0x2002, SRC, A(1)), DESC(1, OWNER | 0x3003, SRC + 2, A(2)),
	DESC(2, OWNER | EOF_BIT | 0x4004, SRC + 5, 0), W(12, UINT32_MAX), GO(C3, 1, 0),
	SEND(9, 9), R(0, 0x118), R(0xe8, A(2)), R(0xec, A(0)), R(0xf8, A(1)), R(0xf0, 0),
	GO(C3, 1, 0), SEND(10, 9), SEND(1, 0)
};

static const PartStep f03[] = {
	SELECT(C3, 0), DESC(0, OWNER | 4, DST, 0), GO(C3, 0, 0), RECEIVE(4, 0, 4), R(0, 1),
	DESC(0, OWNER | 8, DST, 0), GO(C3, 0, 0), RECEIVE(2, 0, 2), RECEIVE(2, 1, 2), R(0, 3),
	DESC(0, OWNER | 2, DST, A(1)), DESC(1, OWNER | 6, DST + 2, 0), GO(C3, 0, 0),
	RECEIVE(5, 1, 5), R(0x88, A(1)), W(12, 3), GO(C3, 0, 0), RECEIVE(9, 1, 8), R(0, 0x81),
	RECEIVE(3, 1, 0), GO(C3, 0, 0), RECEIVE(8, 1, 8), R(0, 0x83)
};

static const PartStep f04[] = {
	SELECT(C3, 1), DESC(0, OWNER | 0x4004, SRC, 0), DESC(1, OWNER | EOF_BIT | 0x1001, SRC + 4, 0),
	GO(C3, 1, 0), SEND(1, 1), W(0xe0, 0x400000), SEND(3, 3), W(0xe0, 0x400000), SEND(1, 0),
	P(A(0) + 8, A(1)), W(0xe0, 0x400000), SEND(2, 1), R(0xe8, A(1)),
	GO(C3, 1, 0), SEND(2, 2), P(A(0) + 8, 0), W(0xe0, 0x400000), SEND(4, 2), R(0xf0, 0)
};

static const PartStep f05[] = {
	SELECT(C3, 0), SELECT(C3, 1), W(0x74, 0x1000), W(0xd4, 0x1000),
	DESC(0, 0x1001, SRC, 0), GO(C3, 0, 0), GO(C3, 1, 0), R(0, 0x60),
	DESC(0, OWNER | 0x1001, 0x3fc7ffff, 0), GO(C3, 0, 0), GO(C3, 1, 0),
	GO(C3, 0, 64), GO(C3, 1, 64), W(12, UINT32_MAX),
	DESC(0, OWNER | 0x1001, SRC, A(1)), DESC(1, 0x1001, DST, 0),
	GO(C3, 0, 0), GO(C3, 1, 0), SEND(2, 1), RECEIVE(2, 1, 1), R(0, 0xe9),
	P(A(0), OWNER | 0x1001), DESC(1, OWNER | 0x1001, 0x3fce0000, 0), GO(C3, 0, 0), GO(C3, 1, 0), SEND(2, 1), RECEIVE(2, 1, 1),
	P(A(0), OWNER | 0x1001), P(A(0) + 8, A(64)), GO(C3, 0, 0), GO(C3, 1, 0), SEND(2, 1), RECEIVE(2, 1, 1),
	DESC(0, OWNER | 0x8008, RAM + RAM_SIZE - 4, 0), GO(C3, 0, 0), GO(C3, 1, 0),
	SEND(8, 0), RECEIVE(8, 1, 0), R(0, 0xe9)
};

static const PartStep f05_s3[] = {
	SELECT(S3, 0), SELECT(S3, 1), DESC(0, OWNER | 0x4004, 0x3fc87fff, 0),
	GO(S3, 0, 0), GO(S3, 1, 0), R(8, 8), R(0x68, 4),
	P(A(0) + 4, 0x3c000000), GO(S3, 0, 0), RECEIVE(4, 1, 4), GO(S3, 1, 0), SEND(4, 4),
	P(A(0) + 4, 0x3e000000), GO(S3, 0, 0), GO(S3, 1, 0), R(8, 11), R(0x68, 15)
};

static const PartStep f06[] = {
	SELECT(C3, 0), SELECT(C3, 1), W(0xd0, 4), DESC(0, OWNER | 0x2002, SRC, 0),
	GO(C3, 1, 0), SEND(2, 2), W(0xd4, 0x1000), GO(C3, 1, 0), SEND(2, 0),
	W(0xd0, 6), P(A(0), OWNER | 0x2002), GO(C3, 1, 0), SEND(2, 2), GO(C3, 1, 0), SEND(2, 2),
	W(0x70, 2), W(0x74, 0x1000), GO(C3, 0, 0), RECEIVE(2, 1, 2), GO(C3, 0, 0),
	W(0x70, 0), RECEIVE(2, 1, 2), GO(C3, 0, 0), RECEIVE(2, 1, 0)
};

static const PartStep f07[] = {
	DESC(0, OWNER | 0x2002, SRC, 0), DESC(1, OWNER | 0x3003, SRC + 8, 0),
	SELECT(C3, 2), SELECT(C3, 3), GO(C3, 2, 1), GO(C3, 3, 1), SELECT(C3, 0), SELECT(C3, 1),
	GO(C3, 0, 0), GO(C3, 1, 0), SEND(4, 2), RECEIVE(4, 1, 2), SEND(4, 3), RECEIVE(4, 1, 3),
	SEND(1, 0), RECEIVE(1, 1, 0), {0, {TX, 2, 1}, 0, NULL}, {0, {TX, 63, 1}, -1, NULL},
	{0, {BAD_LINE, UINT32_MAX, 1}, -1, NULL}, {0, {BAD_LINE, 0, 1}, -1, NULL},
	{0, {BAD_LINE, 0, 513}, -1, NULL}
};

static const PartStep f08[] = {
	DESC(0, OWNER | 16, DST, 0), DESC(1, OWNER | 0x5005, SRC, A(2)),
	DESC(2, OWNER | EOF_BIT | 0x3003, SRC + 5, 0),
	SELECT(C3, 0), SELECT(C3, 1), COPY(C3, 0, 0, 1), SEND(1, 0), RECEIVE(1, 1, 0),
	T(2, 1), T(1, 2), R(0, 8), T(2, -1), R(0, 0x11b),
	Z, DESC(0, OWNER | 2, DST, A(3)), DESC(3, OWNER | 8, DST + 2, 0),
	DESC(1, OWNER | EOF_BIT | 0x7007, SRC, 0), COPY(C3, 0, 0, 1), T(4, -1), R(0, 0x11b),
	Z, DESC(0, OWNER | 2, DST, 0), COPY(C3, 0, 0, 1), T(4, -1), R(0, 0x199),
	Z, DESC(0, OWNER | 8, DST, 0), DESC(1, OWNER | 0x5005, SRC, 0),
	SELECT(C3, 1), GO(C3, 1, 1), SEND(2, 2), GO(C3, 0, 0), W(0x70, 16), T(0, 3),
	W(0x70, 0), T(0, -1), W(0x70, 16), T(3, -1), R(0, 8)
};

static const PartStep f09[] = {
	DESC(0, OWNER | 16, DST, 0), DESC(1, OWNER | 0x6006, SRC, 0), COPY(C3, 0, 0, 1),
	W(0xe0, 0x100000), T(3, -1), R(0xe4, 0), GO(C3, 1, 1), W(0x70, 17), T(0, -1),
	GO(C3, 0, 0), T(0, 3), Z, T(3, -1), R(0, 0), R(0xe0, 0x800000),
	SELECT(C3, 0), SELECT(C3, 1), GO(C3, 0, 0), GO(C3, 1, 1), SEND(1, 1), RECEIVE(1, 0, 1),
	W(0x80, 0x200000), W(0xd0, 1), SEND(1, 0), RECEIVE(1, 0, 0)
};

static const PartStep f10[] = {
	DESC(0, OWNER, SRC, A(0)), SELECT(C3, 0), SELECT(C3, 1), GO(C3, 1, 0), SEND(1, 0),
	R(0, 0x48), GO(C3, 0, 0), RECEIVE(1, 1, 0), R(0, 0xe9), Z,
	DESC(1, OWNER | 8, DST, 0), COPY(C3, 0, 1, 0), T(8192, -1), R(0, 0x48)
};

static const PartStep f12[] = {
	DESC(0, OWNER | 20, DST, 0), DESC(1, OWNER | 0x4004, SRC, A(2)),
	DESC(2, OWNER | 0x5005, SRC + 4, A(3)), DESC(3, OWNER | EOF_BIT | 0x1001, SRC + 9, 0),
	COPY(S3, 0, 0, 1), T(9, 1), T(5, -1), R(8, 3), R(0x68, 11),
	Z, COPY(S3, 0, 0, 1), T(100, -1), R(8, 3), R(0x68, 11),
	Z, COPY(S3, 0, 0, 1), {3, {READ, WORD(0x68), 0}, 1, NULL},
	{4, {WRITE, WORD(0x74), 1}, 0, NULL}, R(0x68, 0), T(3, -1), R(0x68, 11),
	/* Two copies due together. The higher pair reads what the lower one writes. */
	Z, DESC(0, OWNER | 4, DST, 0), DESC(1, OWNER | EOF_BIT | 0x4004, SRC + 8, 0),
	DESC(2, OWNER | 4, DST + 16, 0), DESC(3, OWNER | EOF_BIT | 0x4004, DST, 0),
	COPY(S3, 1, 2, 3), COPY(S3, 0, 0, 1), T(3, -1), R(8, 3), R(0xc8, 3),
	Z, COPY(S3, 0, 0, 1), T(3, -1)
};

static const PartStep f12_limit[] = {
	DESC(0, OWNER | 8, DST, 0), DESC(1, OWNER | EOF_BIT | 0x8008, SRC, 0),
	{UINT64_MAX - 1, {WRITE, WORD(0x70), 16}, 0, NULL},
	GO(C3, 0, 0), GO(C3, 1, 1), T(0, 1), T(1, -1), R(0, 0x11b)
};

static PartStep f11[2][320];

static uint32 interrupts(unsigned config)
{
	PartStep *steps = f11[config];
	uint32 k = 0;

	steps[k++] = (PartStep)P(A(0), OWNER | EOF_BIT | 0x3003);
	steps[k++] = (PartStep)P(A(0) + 4, SRC);
	steps[k++] = (PartStep)P(A(0) + 8, A(1));
	steps[k++] = (PartStep)P(A(1), OWNER | EOF_BIT | 0x1001);
	steps[k++] = (PartStep)P(A(1) + 4, SRC + 1);
	steps[k++] = (PartStep)P(A(1) + 8, 0);
	steps[k++] = (PartStep)P(A(2), OWNER | 2);
	steps[k++] = (PartStep)P(A(2) + 4, DST);
	steps[k++] = (PartStep)P(A(2) + 8, A(3));
	steps[k++] = (PartStep)P(A(3), OWNER | 2);
	steps[k++] = (PartStep)P(A(3) + 4, DST + 2);
	steps[k++] = (PartStep)P(A(3) + 8, 0);
	for (uint32 n = 0; n < pairs(config); n++) {
		uint32 in = 2 * n;
		uint32 out = in + 1;
		uint32 ir = raw(config, n);
		uint32 tx = raw(config, config == C3 ? n : n + 5);

		steps[k++] = (PartStep)W(ir + 8, UINT32_MAX);
		steps[k++] = (PartStep)W(tx + 8, UINT32_MAX);
		steps[k++] = (PartStep)SELECT(config, in);
		steps[k++] = (PartStep)SELECT(config, out);
		steps[k++] = (PartStep)GO(config, in, 2);
		steps[k++] = (PartStep)GO(config, out, 0);
		steps[k++] = (PartStep)R(link(config, in) + 16, A(3));
		steps[k++] = (PartStep)R(link(config, out) + 16, A(1));
		steps[k++] = (PartStep)RECEIVE(1, 0, 1);
		steps[k++] = (PartStep)SEND(1, 1);
		steps[k++] = (PartStep)SEND(2, 2);
		steps[k++] = (PartStep)RECEIVE(1, 1, 1);
		steps[k++] = (PartStep)SEND(1, 1);
		steps[k++] = (PartStep)R(link(config, in) + 8, A(2));
		steps[k++] = (PartStep)R(link(config, out) + 8, A(1));
		steps[k++] = (PartStep)R(link(config, out) + 12, A(0));
		steps[k++] = (PartStep)R(link(config, out) + 24, A(0));
		steps[k++] = (PartStep)GO(config, in, 2);
		steps[k++] = (PartStep)R(link(config, in) + 24, A(3));
		steps[k++] = (PartStep)RECEIVE(5, 1, 4);
		steps[k++] = (PartStep)GO(config, in, 64);
		steps[k++] = (PartStep)GO(config, out, 64);
		steps[k++] = (PartStep)R(ir, config == C3 ? 0x1fb : 0x1b);
		steps[k++] = (PartStep)R(tx, config == C3 ? 0x1fb : 15);
		steps[k++] = (PartStep)W(ir + 8, 0);
		steps[k++] = (PartStep)W(tx + 8, 0);
		for (uint32 bit = 1; bit <= int_mask(config, n); bit *= 2) {
			if (bit & (config == C3 ? 0x1fb : 0x1b)) {
				steps[k++] = (PartStep)W(ir + 8, bit);
				steps[k++] = (PartStep)R(ir + 4, bit);
				steps[k++] = (PartStep)W(ir + 12, bit);
			}
			if (config == S3 && bit < 16) {
				steps[k++] = (PartStep)W(tx + 8, bit);
				steps[k++] = (PartStep)R(tx + 4, bit);
				steps[k++] = (PartStep)W(tx, bit);
			}
		}
		steps[k++] = (PartStep)W(base(config, in), 16);
		steps[k++] = (PartStep)GO(config, in, 2);
		steps[k++] = (PartStep)GO(config, out, 0);
		steps[k++] = (PartStep)T(0, config == C3 ? 2 : 3);
		steps[k++] = (PartStep)Z;
	}
	TEST_CHECK(k <= PART_COUNT(f11[config]));
	return k;
}

static std_bool midway_in(const void *context, const PartEvent *event, uint64 clock)
{
	const F *f = context;

	(void)event;
	(void)clock;
	return f->channel[0].runs && f->channel[0].pos;
}

static std_bool midway_out(const void *context, const PartEvent *event, uint64 clock)
{
	const F *f = context;

	(void)event;
	(void)clock;
	return f->channel[1].runs && f->channel[1].pos;
}

static std_bool standing(const void *context, const PartEvent *event, uint64 clock)
{
	const F *f = context;

	(void)event;
	(void)clock;
	return !f->channel[1].runs && f->channel[1].desc;
}

static std_bool copying(const void *context, const PartEvent *event, uint64 clock)
{
	const F *f = context;

	(void)event;
	return f->due[0] > clock;
}

static std_bool high(const void *context, const PartEvent *event, uint64 clock)
{
	const F *f = context;

	(void)event;
	(void)clock;
	return f->irq[0];
}

static std_bool always(const void *context)
{
	return context != NULL;
}

static std_bool idle(const void *context)
{
	const F *f = context;

	return !f->channel[0].runs && !f->irq[0] && !f->due[0];
}

static std_bool running(const void *context)
{
	return ((const F *)context)->channel[0].runs;
}

static std_bool timed(const void *context)
{
	return ((const F *)context)->due[0] != 0;
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 2, 5, 20};
	static const char *const each[] = {
		"kept", "raw", "ena", "irq", "runs", "desc", "pos", "bf0", "bf1", "next", "eof", "bfr", "due", NULL
	};
	static const PartMoment moments[] = {
		{"Receiving", midway_in}, {"Sending", midway_out}, {"After a list", standing},
		{"Copy under way", copying}, {"Interrupt high", high}
	};
	static const PartBad bad[] = {
		{"C01", "kept[0]", 0x80000000, always}, {"C01", "pos[0]", 4096, always},
		{"C01", "raw[0]", 0x2000, always}, {"C01", "ena[0]", 0x2000, always},
		{"C02", "irq[0]", 1, idle},
		{"C03", "desc[0]", 0, running}, {"C03", "pos[0]", 1, idle},
		{"C04", "due[0]", 0, timed}, {"C04", "due[0]", 1, idle}
	};
	static const PartNeedless needless[] = {
		{"limit kept", "only individual bits are used"}, {"limit raw", "only interrupt bits are used"},
		{"limit ena", "only interrupt bits are used"}, {"limit pos", "a position beyond the buffer stops the channel"},
		{"refuse reserved GDMA register bits", "only individual bits are used"},
		{"refuse GDMA interrupt disagrees with status", "the controller could have the wrong level"},
		{"refuse inconsistent GDMA descriptor", "the target checks the address and the model checks the position"},
		{"refuse inconsistent GDMA deadline", "a copy could be lost or attempted on a stopped channel"}
	};
	const PartScript scripts[] = {
		{"F01 C3", C3, f01[C3], registers(C3), TRUE, FALSE},
		{"F01 S3", S3, f01[S3], registers(S3), TRUE, FALSE},
		PART_SCRIPT("F02", C3, f02), PART_SCRIPT("F03", C3, f03), PART_SCRIPT("F04", C3, f04),
		PART_SCRIPT("F05 C3", C3, f05), PART_SCRIPT("F05 S3", S3, f05_s3),
		PART_SCRIPT("F06", C3, f06), PART_SCRIPT("F07", C3, f07), PART_SCRIPT("F08", C3, f08),
		PART_SCRIPT("F09", C3, f09), PART_SCRIPT("F10", C3, f10),
		{"F11 C3", C3, f11[C3], interrupts(C3), FALSE, FALSE},
		{"F11 S3", S3, f11[S3], interrupts(S3), FALSE, FALSE},
		PART_SCRIPT("F12", S3, f12), PART_SLOW_SCRIPT("F12 last clock", C3, f12_limit)
	};
	const PartCheck check = {
		.name = "esp32-gdma", .state = models[C3]->state, .configs = 2, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless, .needless_count = PART_COUNT(needless),
		.runs = 10, .steps = 180
	};

	TEST_CHECK(models[C3]->state->fields == models[S3]->state->fields);
	return part_check_main(&check, argc, argv);
}
