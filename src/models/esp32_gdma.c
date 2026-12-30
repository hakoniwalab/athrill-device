/* ESP32-C3 and ESP32-S3 GDMA. See docs/design/state/esp32-gdma.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

enum { PAIRS = 5, CHANNELS = 2 * PAIRS, IN = 0, OUT = 1 };
enum { CONF0, CONF1, LINK, PRI, PERI, WEIGHT, SRAM_SIZE, WORDS };
enum { MISC, DATE, AHB_TEST, POWER, REJECT, GLOBALS };
enum { DONE, EOF_EVENT, ERROR, END };
enum { RST = 1, LOOP = 2, AUTO_WRBACK = 4, MEM_TRANS = 16, CHECK_OWNER = 0x1000 };
enum { STOP = 1, START = 2, RESTART = 4 };
enum { LIMIT = 4096, SIZE_MASK = 0xfff, ADDR_MASK = 0xfffff };
#define OWNER (1U << 31)
#define EOF_BIT (1U << 30)

typedef struct {
	uint32 offset, mask, reset;
} Register;

typedef struct {
	uint32 window, pairs, groups, first, fifo_offset, priority, peripherals;
	uint32 weight, sram_size;
	uint32 fifo[2], conf1[2], int_mask[2], bits[2][4];
	uint32 low, high, external_high;
	Register global[GLOBALS];
} Chip;

static const Chip c3 = {
	.window = 0x400, .pairs = 3, .groups = 3, .first = 0x70, .fifo_offset = 8, .priority = 0x2c,
	.peripherals = 0x1cd, .fifo = {0x07800003, 0x07800002}, .conf1 = {0x1000, 0x1000},
	.int_mask = {0x1fff, 0x1fff}, .bits = {{0, 1, 5, 7}, {3, 4, 6, 8}},
	.low = 0x3fc80000, .high = 0x3fcdffff,
	.global = {{0x44, 0xd, 0}, {0x48, UINT32_MAX, 0x2008250}, {0x40, 0x37, 0}}
};

static const Chip s3 = {
	.window = 0x410, .pairs = 5, .groups = 10, .first = 0, .fifo_offset = 0x18, .priority = 0x44,
	.weight = 0x3c, .sram_size = 0x3cc,
	.peripherals = 0x3ff, .fifo = {0x0f00003a, 0x0780002a}, .conf1 = {0x7fff, 0x7000},
	.int_mask = {0x3ff, 0xff}, .bits = {{0, 1, 3, 4}, {0, 1, 2, 3}},
	.low = 0x3fc88000, .high = 0x3fcfffff, .external_high = 0x3dffffff,
	.global = {{0x3c8, 0x17, 0}, {0x40c, UINT32_MAX, 0x2101180}, {0x3c0, 0x37, 0},
		{0x3c4, 0x70, 0x20}, {0x404, 1, 0}}
};

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size;
	uint32 ahb;
	AthrillClockRate rate;
	AthrillDeviceIrqLine irqs[CHANNELS];
	std_bool has_lines;

	uint32 kept[GLOBALS + CHANNELS * WORDS];
	uint32 raw[CHANNELS], ena[CHANNELS];
	std_bool irq[CHANNELS], runs[CHANNELS];
	uint32 desc[CHANNELS], pos[CHANNELS], bf0[CHANNELS], bf1[CHANNELS], next[CHANNELS], eof[CHANNELS];
	uint32 bfr[PAIRS];
	uint64 due[PAIRS];
} Esp32Gdma;

static uint32 index_of(uint32 channel, uint32 word)
{
	return GLOBALS + channel * WORDS + word;
}

static uint32 group(const Chip *chip, uint32 channel)
{
	return channel % chip->groups;
}

static Register setting(const Chip *chip, uint32 index)
{
	if (index < GLOBALS) {
		return chip->global[index];
	}
	uint32 c = (index - GLOBALS) / WORDS;
	uint32 d = c / chip->pairs;
	uint32 base = chip->first + 0xc0 * (c % chip->pairs) + 0x60 * d;

	switch ((index - GLOBALS) % WORDS) {
	case CONF0:
		return (Register){base, d == IN ? 0x1f : 0x3f, d == IN ? 0 : 8};
	case CONF1:
		return (Register){base + 4, chip->conf1[d], d == IN && (chip->conf1[d] & 0xfff) ? 12 : 0};
	case LINK:
		return (Register){base + chip->fifo_offset + 8, d == IN ? 0x1fffff : ADDR_MASK,
			d == IN ? 0x100000 : 0};
	case PRI:
		return (Register){base + chip->priority, 15, 0};
	case PERI:
		return (Register){base + chip->priority + 4, 63, 63};
	case WEIGHT:
		return (Register){base + chip->weight, chip->weight ? 0xf00 : 0, chip->weight ? 0xf00 : 0};
	default:
		return (Register){chip->sram_size + 8 * (c % chip->pairs) + 4 * d,
			chip->sram_size ? 0x7f : 0, chip->sram_size ? 14 : 0};
	}
}

static uint32 count(const Chip *chip)
{
	return GLOBALS + 2 * chip->pairs * WORDS;
}

static void raise_event(Esp32Gdma *g, uint32 c, uint32 event)
{
	g->raw[group(g->chip, c)] |= 1U << g->chip->bits[c / g->chip->pairs][event];
}

/* Publish the whole set of levels before a listener can read back the state. */
static void interrupt(Esp32Gdma *g)
{
	uint32 changed = 0;
	uint32 high_lines = 0;

	for (uint32 i = 0; i < g->chip->groups; i++) {
		std_bool high = (g->raw[i] & g->ena[i]) != 0;

		if (g->irq[i] != high) {
			g->irq[i] = high;
			changed |= 1U << i;
			high_lines |= (uint32)high << i;
		}
	}
	if (!g->has_lines) {
		return;
	}
	for (uint32 i = 0; i < g->chip->groups; i++) {
		std_bool level = (high_lines >> i) & 1U;

		if ((changed & (1U << i)) && g->irq[i] == level) {
			(void)g->ops->irq_set(g->target, g->irqs[i], level);
		}
	}
}

static void stop(Esp32Gdma *g, uint32 c, std_bool forget)
{
	g->runs[c] = FALSE;
	g->pos[c] = 0;
	if (forget) {
		g->desc[c] = 0;
	}
}

static void fail(Esp32Gdma *g, uint32 c)
{
	raise_event(g, c, ERROR);
	stop(g, c, TRUE);
}

static std_bool data_address(const Chip *chip, uint32 address)
{
	return (address >= chip->low && address <= chip->high) ||
	       (address >= 0x3c000000 && address <= chip->external_high);
}

static std_bool descriptor(Esp32Gdma *g, uint32 c, uint32 words[3])
{
	if (g->ops->memory_read(g->target, g->desc[c], words, 12) != 0) {
		fail(g, c);
		return FALSE;
	}
	return TRUE;
}

static void take(Esp32Gdma *g, uint32 c, uint32 address)
{
	uint32 words[3];

	g->bf1[c] = g->bf0[c];
	g->bf0[c] = address;
	g->desc[c] = address;
	g->runs[c] = TRUE;
	g->pos[c] = 0;
	g->next[c] = 0;
	if (descriptor(g, c, words)) {
		g->next[c] = words[2];
		if (!data_address(g->chip, words[1]) ||
		    ((g->kept[index_of(c, CONF1)] & CHECK_OWNER) && !(words[0] & OWNER))) {
			fail(g, c);
		}
	}
}

static void follow(Esp32Gdma *g, uint32 c)
{
	uint32 next;

	if (g->ops->memory_read(g->target, (uint64)g->desc[c] + 8, &next, 4) != 0) {
		fail(g, c);
		return;
	}
	g->next[c] = next;
	if (next) {
		take(g, c, next);
	} else {
		stop(g, c, FALSE);
	}
}

static std_bool write_header(Esp32Gdma *g, uint32 c, uint32 word)
{
	if (g->ops->memory_write(g->target, g->desc[c], &word, 4) != 0) {
		fail(g, c);
		return FALSE;
	}
	return TRUE;
}

static void finish(Esp32Gdma *g, uint32 c, uint32 header, std_bool last)
{
	uint32 conf = g->kept[index_of(c, CONF0)];
	std_bool out = c >= g->chip->pairs;
	std_bool eof = out ? (header & EOF_BIT) != 0 : last;

	if (!out) {
		uint32 word = (header & SIZE_MASK) | (g->pos[c] << 12) | (last ? EOF_BIT : 0);

		if (conf & LOOP) {
			word |= header & OWNER;
		}
		if (!write_header(g, c, word)) {
			return;
		}
	}
	raise_event(g, c, DONE);
	if (eof) {
		raise_event(g, c, EOF_EVENT);
		if (out) {
			g->bfr[c - g->chip->pairs] = g->eof[c];
		}
		g->eof[c] = g->desc[c];
	}
	if (out && (conf & AUTO_WRBACK) && !(conf & LOOP) && !write_header(g, c, header & ~OWNER)) {
		return;
	}
	follow(g, c);
	if (out && eof && !g->runs[c] && g->desc[c]) {
		raise_event(g, c, END);
	}
}

/* A copy reads just one out descriptor, even when it has a successor. */
static uint32 move(Esp32Gdma *g, uint32 c, uint8 *data, uint32 length, std_bool last, uint32 *out_header)
{
	std_bool out = c >= g->chip->pairs;
	uint32 moved = 0;
	uint32 empty = 0;

	while (g->runs[c] && moved < length) {
		uint32 words[3];

		if (!descriptor(g, c, words)) {
			break;
		}
		if (!data_address(g->chip, words[1])) {
			fail(g, c);
			break;
		}
		uint32 size = (words[0] >> (out ? 12 : 0)) & SIZE_MASK;

		if (g->pos[c] > size) {
			fail(g, c);
			break;
		}
		uint32 part = size - g->pos[c];

		if (part > length - moved) {
			part = length - moved;
		}
		if (part) {
			uint64 address = (uint64)words[1] + g->pos[c];
			sint32 result = out ? g->ops->memory_read(g->target, address, data + moved, part) :
				g->ops->memory_write(g->target, address, data + moved, part);

			if (result != 0) {
				fail(g, c);
				break;
			}
			g->pos[c] += part;
			moved += part;
			empty = 0;
		}
		if (g->pos[c] == size || (!out && last && moved == length)) {
			finish(g, c, words[0], last && moved == length);
			if (!part && ++empty == LIMIT && g->runs[c]) {
				fail(g, c);
			}
		}
		if (out_header) {
			*out_header = words[0];
			break;
		}
	}
	if (!out && moved < length && !g->runs[c]) {
		raise_event(g, c, END);
	}
	return moved;
}

static std_bool copying(const Esp32Gdma *g, uint32 n)
{
	return (g->kept[index_of(n, CONF0)] & MEM_TRANS) && g->runs[n] && g->runs[n + g->chip->pairs];
}

static void schedule(Esp32Gdma *g, uint32 n, uint64 start)
{
	if (!copying(g, n)) {
		g->due[n] = 0;
	} else if (!g->due[n]) {
		uint32 out = n + g->chip->pairs;
		uint32 words[3];

		if (descriptor(g, out, words)) {
			uint32 length = (words[0] >> 12) & SIZE_MASK;
			uint64 delay = athrill_clocks_until_counts_up(g->rate, length < 4 ? 4 : length, 4ULL * g->ahb, 0);

			g->due[n] = delay > UINT64_MAX - start ? UINT64_MAX : start + delay;
		}
	}
}

static uint32 earliest(const Esp32Gdma *g)
{
	uint32 n = g->chip->pairs;

	for (uint32 i = 0; i < g->chip->pairs; i++) {
		if (g->due[i] && (n == g->chip->pairs || g->due[i] < g->due[n])) {
			n = i;
		}
	}
	return n;
}

static void advance(Esp32Gdma *g, uint64 now)
{
	uint32 empty[PAIRS] = {0};
	uint8 data[SIZE_MASK];
	uint32 n = earliest(g);

	while (n < g->chip->pairs && g->due[n] <= now) {
		uint64 start = g->due[n];
		uint32 out = n + g->chip->pairs;
		uint32 header = 0;

		g->due[n] = 0;
		uint32 moved = move(g, out, data, sizeof(data), FALSE, &header);

		if (moved) {
			empty[n] = 0;
			move(g, n, data, moved, (header & EOF_BIT) != 0, NULL);
		} else if (++empty[n] == LIMIT && g->runs[out]) {
			fail(g, out);
		}
		schedule(g, n, start);
		/* At the last representable clock a saturated deadline cannot advance. */
		if (start == UINT64_MAX && g->due[n] == start) {
			break;
		}
		n = earliest(g);
	}
	interrupt(g);
}

static sint32 stream(void *instance, const AthrillDeviceDmaRequestLine *line, void *data,
	uint32 length, std_bool to_memory, std_bool last)
{
	Esp32Gdma *g = instance;

	if (!line || line->cell_count != 1 || line->cells[0] >= 10 ||
	    !(g->chip->peripherals & (1U << line->cells[0])) || (!data && length)) {
		return -1;
	}
	uint32 first = to_memory ? 0 : g->chip->pairs;

	for (uint32 n = 0; n < g->chip->pairs; n++) {
		uint32 c = first + n;

		if (g->runs[c] && g->kept[index_of(c, PERI)] == line->cells[0] &&
		    !(g->kept[index_of(n, CONF0)] & MEM_TRANS)) {
			uint32 moved = move(g, c, data, length, last, NULL);

			interrupt(g);
			return (sint32)moved;
		}
	}
	return 0;
}

static const AthrillDeviceDmaProviderOps provider = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(provider), NULL, stream
};

static void link(Esp32Gdma *g, uint32 c, uint32 value)
{
	uint32 command = value >> (c < g->chip->pairs ? 21 : 20);

	if (command & STOP) {
		stop(g, c, TRUE);
	}
	if (command & START) {
		take(g, c, 0x3fc00000 + (value & ADDR_MASK));
	}
	if ((command & RESTART) && !g->runs[c] && g->desc[c]) {
		follow(g, c);
	}
}

static uint32 status(const Esp32Gdma *g, uint32 c, uint32 offset)
{
	uint32 direction = c / g->chip->pairs;

	switch (offset) {
	case 0:
		return g->chip->fifo[direction];
	case 0xc:
		return g->desc[c] & 0x3ffff;
	case 0x10:
		return g->eof[c];
	case 0x14:
		return direction == OUT ? g->bfr[c - g->chip->pairs] : 0;
	case 0x18:
		return g->next[c];
	case 0x1c:
		return g->bf0[c];
	case 0x20:
		return g->bf1[c];
	default:
		return 0;
	}
}

static uint32 access_register(Esp32Gdma *g, uint32 offset, std_bool write, uint32 value, uint64 now)
{
	const Chip *chip = g->chip;

	for (uint32 i = 0; i < GLOBALS; i++) {
		const Register *reg = &chip->global[i];

		if (reg->mask && offset == reg->offset) {
			if (write) {
				g->kept[i] = value & reg->mask;
			}
			return g->kept[i];
		}
	}
	if (chip->sram_size && offset >= chip->sram_size && offset < chip->sram_size + 8 * chip->pairs) {
		uint32 word = (offset - chip->sram_size) / 4;
		uint32 i = index_of(word / 2 + (word % 2) * chip->pairs, SRAM_SIZE);

		if (write) {
			g->kept[i] = value & setting(chip, i).mask;
		}
		return g->kept[i];
	}
	uint32 relative = offset - chip->first;
	uint32 n = relative / 0xc0;
	uint32 d = relative % 0xc0 / 0x60;
	uint32 c = n + d * chip->pairs;
	uint32 local = relative % 0x60;
	std_bool shared = chip->groups == chip->pairs;
	std_bool irq = shared ? offset < 0x30 : local >= 8 && local < 0x18;

	if (shared && irq) {
		c = offset / 16;
		local = offset % 16 + 8;
	} else if (n >= chip->pairs) {
		return 0;
	}
	if (irq) {
		uint32 mask = chip->int_mask[c / chip->pairs];

		switch (local) {
		case 8:
		case 0x14:
			if (write) {
				g->raw[c] &= ~value;
			}
			return local == 8 ? g->raw[c] : 0;
		case 0xc:
			return g->raw[c] & g->ena[c];
		default:
			if (write) {
				g->ena[c] = value & mask;
			}
			return g->ena[c];
		}
	}
	for (uint32 word = 0; word < WORDS; word++) {
		uint32 i = index_of(c, word);
		Register reg = setting(chip, i);

		if (!reg.mask || reg.offset != offset) {
			continue;
		}
		if (write) {
			g->kept[i] = value & reg.mask;
			if (word == CONF0 && (value & RST)) {
				stop(g, c, TRUE);
			}
			if (word == LINK) {
				link(g, c, value);
			}
			if (word == LINK || word == CONF0) {
				schedule(g, n, now);
			}
		}
		if (word == LINK && !g->runs[c]) {
			return g->kept[i] | (1U << (24 - d));
		}
		return g->kept[i];
	}
	return status(g, c, local - chip->fifo_offset);
}

static std_bool valid(const Esp32Gdma *g, uint64 address, uint32 size)
{
	return size == 4 && !(address & 3) && address - g->base <= g->size - 4;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32Gdma *g = instance;

	if (!valid(g, address, size)) {
		return -1;
	}
	uint64 now = g->ops->time_now(g->target);
	uint64 offset = address - g->base;

	advance(g, now);

	*value = offset < g->chip->window ? access_register(g, offset, FALSE, 0, now) : 0;
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32Gdma *g = instance;

	if (!valid(g, address, size)) {
		return -1;
	}
	uint64 now = g->ops->time_now(g->target);
	advance(g, now);
	uint32 before = earliest(g);
	uint64 due = before == g->chip->pairs ? 0 : g->due[before];

	if (address - g->base < g->chip->window) {
		access_register(g, address - g->base, TRUE, value, now);
	}
	interrupt(g);
	g->ops->end_batch(g->target);
	uint32 after = earliest(g);

	if ((after == g->chip->pairs ? 0 : g->due[after]) != due) {
		g->resources->request_tick(g->context);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Esp32Gdma *g = instance;

	advance(g, now);
	uint32 n = earliest(g);

	result->next_event_interval = n == g->chip->pairs ? ATHRILL_DEVICE_NO_EVENT : g->due[n] - now;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static sint32 reset(void *instance)
{
	Esp32Gdma *g = instance;

	for (uint32 i = 0; i < count(g->chip); i++) {
		g->kept[i] = setting(g->chip, i).reset;
	}
	memset(g->raw, 0, sizeof(g->raw));
	memset(g->ena, 0, sizeof(g->ena));
	memset(g->runs, 0, sizeof(g->runs));
	memset(g->desc, 0, sizeof(g->desc));
	memset(g->pos, 0, sizeof(g->pos));
	memset(g->bf0, 0, sizeof(g->bf0));
	memset(g->bf1, 0, sizeof(g->bf1));
	memset(g->next, 0, sizeof(g->next));
	memset(g->eof, 0, sizeof(g->eof));
	memset(g->bfr, 0, sizeof(g->bfr));
	memset(g->due, 0, sizeof(g->due));
	interrupt(g);
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *chip)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const AthrillDeviceTargetOps *target = args->target_ops;
	const char *clocks = "athrill,clock-frequencies";
	const void *data;
	uint32 length, cells, ahb;
	uint64 base, size, extra, extra_size;

	if (!target || !target->time_now || !target->time_frequency_hz || !target->memory_read ||
	    !target->memory_write || !target->end_batch || !ops->get_reg || !ops->get_property || !ops->get_u32 ||
	    ops->get_reg(node->context, 0, &base, &size) != 0 || (base & 3) || size < chip->window ||
	    ops->get_reg(node->context, 1, &extra, &extra_size) == 0 ||
	    ops->get_property(node->context, "#dma-cells", &data, &length) != 0 || length != 4 ||
	    ops->get_u32(node->context, "#dma-cells", 0, &cells) != 0 || cells != 1 ||
	    ops->get_property(node->context, clocks, &data, &length) != 0 || length != 4 ||
	    ops->get_u32(node->context, clocks, 0, &ahb) != 0 || !ahb) {
		return -1;
	}
	uint64 hz = target->time_frequency_hz(args->target);
	std_bool lines = ops->get_property(node->context, "interrupts", &data, &length) == 0;

	if (!hz || (lines && (!length || !target->irq_set)) ||
	    ops->get_property(node->context, "interrupts-extended", &data, &length) == 0) {
		return -1;
	}
	Esp32Gdma *g = calloc(1, sizeof(*g));

	if (!g) {
		return -1;
	}
	g->chip = chip;
	g->ops = target;
	g->target = args->target;
	g->base = base;
	g->size = size;
	g->ahb = ahb;
	g->rate.hz = hz;
	g->has_lines = lines;
	*instance = g;
	return 0;
}

static sint32 create_c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &c3);
}

static sint32 create_s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &s3);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Esp32Gdma *g = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceIrqLine extra;

	if (ops->struct_size < offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(ops->request_tick) ||
	    !ops->request_tick || !ops->dma_provide || (g->has_lines && !ops->get_interrupt)) {
		return -1;
	}
	g->resources = ops;
	g->context = args->context;
	if (g->has_lines) {
		for (uint32 i = 0; i < g->chip->groups; i++) {
			if (ops->get_interrupt(args->context, NULL, i, &g->irqs[i]) != 0) {
				return -1;
			}
		}
		if (ops->get_interrupt(args->context, NULL, g->chip->groups, &extra) == 0) {
			return -1;
		}
	}
	return ops->dma_provide(args->context, &provider, g);
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32Gdma *g = instance;
	const Chip *chip = g->chip;
	Esp32Gdma saved = *g;

	for (uint32 i = 0; i < count(chip); i++) {
		uint32 mask = setting(chip, i).mask;

		if (!mask) {
			continue;
		}
		saved.kept[i] = ATHRILL_STATE_U32(io, g, kept[i], mask);
		if (saved.kept[i] & ~mask) {
			io->refuse(io->context, "reserved GDMA register bits");
		}
	}
	for (uint32 i = 0; i < chip->groups; i++) {
		uint32 mask = chip->int_mask[i / chip->pairs];
		uint32 raw = ATHRILL_STATE_U32(io, g, raw[i], mask);
		uint32 ena = ATHRILL_STATE_U32(io, g, ena[i], mask);
		std_bool irq = ATHRILL_STATE_BOOL(io, g, irq[i]);

		if (irq != ((raw & ena) != 0)) {
			io->refuse(io->context, "GDMA interrupt disagrees with status");
		}
	}
	for (uint32 c = 0; c < 2 * chip->pairs; c++) {
		saved.runs[c] = ATHRILL_STATE_BOOL(io, g, runs[c]);
		uint32 desc = ATHRILL_STATE_U32(io, g, desc[c], UINT32_MAX);
		uint32 pos = ATHRILL_STATE_U32(io, g, pos[c], SIZE_MASK);

		if (saved.runs[c] ? !desc : pos != 0) {
			io->refuse(io->context, "inconsistent GDMA descriptor");
		}
		ATHRILL_STATE_U32(io, g, bf0[c], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, bf1[c], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, next[c], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, eof[c], UINT32_MAX);
	}
	for (uint32 n = 0; n < chip->pairs; n++) {
		ATHRILL_STATE_U32(io, g, bfr[n], UINT32_MAX);
		uint64 due = ATHRILL_STATE_U64(io, g, due[n]);

		if ((due != 0) != copying(&saved, n)) {
			io->refuse(io->context, "inconsistent GDMA deadline");
		}
	}
}

static const AthrillDeviceStateOps state_c3 = {
	ATHRILL_STATE_ABI, sizeof(state_c3), "espressif,esp32c3-gdma", 1, NULL, fields, NULL, NULL
};

static const AthrillDeviceStateOps state_s3 = {
	ATHRILL_STATE_ABI, sizeof(state_s3), "espressif,esp32s3-gdma", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_gdma_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-gdma", "1", NULL,
	create_c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_c3
};

const AthrillDeviceModelOps athrill_device_esp32s3_gdma_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-gdma", "1", NULL,
	create_s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_s3
};
