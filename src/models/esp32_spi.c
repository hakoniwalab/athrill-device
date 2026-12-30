/* ESP32-C3 and ESP32-S3 SPI masters. See docs/design/state/esp32-spi.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"
#include "spi_bus.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	CMD, ADDR, CTRL, CLOCK, USER, USER1, USER2, MS_DLEN, MISC, DIN_MODE, DIN_NUM,
	DOUT_MODE, DMA_CONF, SLAVE, SLAVE1, CLK_GATE, DATE, KEPT
};

enum { ENA = 0x34, CLR = 0x38, RAW = 0x3c, ST = 0x40, SET = 0x44, W0 = 0x98, BUFFER = 64 };
enum {
	USR = 1 << 24, DOUTDIN = 1, QPI = 8, OPI = 16, HOLD = 64, SETUP = 128,
	MISO_HIGH = 1 << 24, MOSI_HIGH = 1 << 25, MOSI = 1 << 27, MISO = 1 << 28,
	DUMMY = 1 << 29, ADDRESS = 1 << 30, KEEP = 1 << 30, RX = 1 << 27, TX = 1 << 28,
	MODE = 1 << 26, SOFT_RESET = 1 << 27, SEGMENT = 1 << 28, DONE = 1 << 12, INT_MASK = 0x1fffff
};
#define COMMAND (1U << 31)

static const struct {
	uint32 offset, mask, reset;
} registers[KEPT] = {
	[CMD] = {0x00, 0x3ffff, 0},
	[ADDR] = {0x04, UINT32_MAX, 0},
	[CTRL] = {0x08, 0x063cc368, 0x003c0000},
	[CLOCK] = {0x0c, 0x803fffff, 0x80003043},
	[USER] = {0x10, 0xff02b3e9, 0x800000c0},
	[USER1] = {0x14, 0xffff00ff, 0xb8410007},
	[USER2] = {0x18, 0xf800ffff, 0x78000000},
	[MS_DLEN] = {0x1c, 0x3ffff, 0},
	[MISC] = {0x20, 0xe0801fff, 0x3e},
	[DIN_MODE] = {0x24, 0x100ff, 0},
	[DIN_NUM] = {0x28, 0xff, 0},
	[DOUT_MODE] = {0x2c, 0xf, 0},
	[DMA_CONF] = {0x30, 0x183c0000, 0},
	[SLAVE] = {0xe0, 0x17c00f0f, 0x02800000},
	[SLAVE1] = {0xe4, UINT32_MAX, 0},
	[CLK_GATE] = {0xe8, 7, 0},
	[DATE] = {0xf0, 0xfffffff, 0}
};

typedef struct {
	uint32 extra[KEPT], date, read_order, write_order;
	std_bool int_set;
} Chip;

static const Chip c3 = {
	.date = 0x02007220, .read_order = 1 << 25, .write_order = 1 << 26
};

static const Chip s3 = {
	.extra = {
		[CTRL] = 0x01810480, [USER] = 0x4010, [MISC] = 0x010f0000,
		[DIN_MODE] = 0xff00, [DIN_NUM] = 0xff00, [DOUT_MODE] = 0x1f0
	},
	.date = 0x02101190, .read_order = 3 << 23, .write_order = 3 << 25, .int_set = TRUE
};

typedef struct {
	const Chip *chip;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size;
	uint32 src[2];
	AthrillClockRate rate;
	AthrillDeviceIrqLine line;
	std_bool has_line;

	uint32 kept[KEPT], raw, ena;
	uint8 w[BUFFER];
	uint64 due;
	std_bool held, irq;
	SpiBus bus;
} Esp32Spi;

static uint32 mask(const Esp32Spi *s, uint32 index)
{
	return registers[index].mask | s->chip->extra[index];
}

static uint32 index_of(uint64 offset)
{
	for (uint32 i = 0; i < KEPT; i++) {
		if (registers[i].offset == offset) {
			return i;
		}
	}
	return KEPT;
}

static uint32 levels(const Esp32Spi *s)
{
	uint32 misc = s->kept[MISC];

	return s->due || (misc & KEEP) ? misc | ~0x3fU : UINT32_MAX;
}

static std_bool interrupt(Esp32Spi *s)
{
	std_bool high = (s->raw & s->ena) != 0;

	if (s->irq == high) {
		return FALSE;
	}
	s->irq = high;
	if (s->has_line) {
		s->bus.target_ops->irq_set(s->bus.target, s->line, high);
	}
	return TRUE;
}

static uint32 lanes(uint32 user, uint32 mode)
{
	if (user & OPI) {
		return 8;
	}
	if (user & QPI) {
		return 4;
	}
	if (mode & 4) {
		return 8;
	}
	if (mode & 2) {
		return 4;
	}
	return mode & 1 ? 2 : 1;
}

static uint32 cycles(uint32 bits, uint32 width)
{
	return (bits + width - 1) / width;
}

static uint32 length(const uint32 *r)
{
	uint32 user = r[USER];
	uint32 bits = r[MS_DLEN] + 1;
	uint32 count = 1;

	if (user & SETUP) {
		count += 1 + (r[USER1] >> 17 & 31);
	}
	if (user & HOLD) {
		count += 1 + (r[USER1] >> 22 & 31);
	}
	if (user & COMMAND) {
		count += cycles(1 + (r[USER2] >> 28), lanes(user, r[CTRL] >> 8));
	}
	if (user & ADDRESS) {
		count += cycles(1 + (r[USER1] >> 27), lanes(user, r[CTRL] >> 5));
	}
	if (user & DUMMY) {
		count += 1 + (r[USER1] & 255);
	}
	if (user & DOUTDIN) {
		if (user & (MOSI | MISO)) {
			count += bits;
		}
	} else {
		if (user & MOSI) {
			count += cycles(bits, lanes(user, user >> 12));
		}
		if (user & MISO) {
			count += cycles(bits, lanes(user, r[CTRL] >> 14));
		}
	}
	return count;
}

static uint64 clocks(const Esp32Spi *s)
{
	uint32 clock = s->kept[CLOCK];
	uint32 hz = s->src[s->kept[CLK_GATE] >> 2];
	uint64 counts = length(s->kept);

	/* Count source clocks to keep the fraction until the end of the transfer. */
	if (!(clock >> 31)) {
		counts *= 1 + (clock >> 12 & 63);
		counts *= 1 + (clock >> 18 & 15);
	}
	if (counts <= UINT64_MAX / s->rate.hz) {
		return athrill_clocks_of_counts_up(s->rate, counts, hz);
	}
	uint64 whole = s->rate.hz / hz;
	uint64 part = athrill_clocks_of_counts_up((AthrillClockRate){s->rate.hz % hz}, counts, hz);

	return whole > (UINT64_MAX - part) / counts ? UINT64_MAX : whole * counts + part;
}

static void start(Esp32Spi *s, uint64 now)
{
	s->held = (s->kept[CLK_GATE] & 3) != 3;
	if (!s->held) {
		uint64 delay = clocks(s);

		s->due = delay > UINT64_MAX - now ? UINT64_MAX : now + delay;
	}
}

static uint8 order(uint8 byte, std_bool reverse)
{
	if (reverse) {
		byte = (byte >> 4) | (byte << 4);
		byte = ((byte & 0xcc) >> 2) | ((byte & 0x33) << 2);
		byte = ((byte & 0xaa) >> 1) | ((byte & 0x55) << 1);
	}
	return byte;
}

static void prefix(SpiBus *bus, uint64 time, uint32 value, uint32 bits, std_bool address)
{
	for (uint32 i = 0; i < bits; i += 8) {
		uint8 byte = value >> (address ? 24 - i : i);

		if (bits - i < 8) {
			byte &= 0xffU << (8 - (bits - i));
		}
		spi_bus_exchange_at(bus, byte, time);
	}
}

static void header(SpiBus *bus, const uint32 *r, uint64 time)
{
	uint32 user = r[USER];

	if (user & COMMAND) {
		prefix(bus, time, r[USER2], 1 + (r[USER2] >> 28), FALSE);
	}
	if (user & ADDRESS) {
		prefix(bus, time, r[ADDR], 1 + (r[USER1] >> 27), TRUE);
	}
	if (user & DUMMY) {
		uint32 mode = user & MISO ? r[CTRL] >> 14 : user >> 12;
		uint32 bits = (1 + (r[USER1] & 255)) * lanes(user, mode);

		for (uint32 i = 0; i < bits; i += 8) {
			spi_bus_exchange_at(bus, 0, time);
		}
	}
}

static uint32 position(uint32 k, std_bool high)
{
	return high ? 32 + k % 32 : k % BUFFER;
}

static uint32 stream(Esp32Spi *s, uint8 *bytes, uint32 length, std_bool receive, std_bool last)
{
	if (!s->resources->dma_stream) {
		return 0;
	}
	sint32 moved = s->resources->dma_stream(s->context, receive ? "rx" : "tx", bytes, length, receive, last);

	return moved > 0 && (uint32)moved <= length ? (uint32)moved : 0;
}

static void data(Esp32Spi *s, const uint32 *r, uint64 time, std_bool send, std_bool receive)
{
	uint32 n = (r[MS_DLEN] + 1) / 8;
	uint32 user = r[USER];
	std_bool dma_tx = send && (r[DMA_CONF] & TX);
	std_bool dma_rx = receive && (r[DMA_CONF] & RX);
	std_bool empty = FALSE;
	std_bool full = FALSE;
	std_bool reverse_tx = (r[CTRL] & s->chip->write_order) != 0;
	std_bool reverse_rx = (r[CTRL] & s->chip->read_order) != 0;
	uint8 bytes[BUFFER], source[BUFFER];
	uint8 last = 0;

	/* A wrapped transmit must still see the bytes from before the first reply. */
	memcpy(source, s->w, sizeof(source));
	for (uint32 k = 0; k < n; k += BUFFER) {
		uint32 count = n - k < BUFFER ? n - k : BUFFER;

		if (dma_tx) {
			uint32 moved = empty ? 0 : stream(s, bytes, count, FALSE, FALSE);

			if (moved) {
				last = bytes[moved - 1];
			}
			if (moved < count) {
				memset(bytes + moved, last, count - moved);
				empty = TRUE;
			}
		}
		for (uint32 i = 0; i < count; i++) {
			uint8 out = 0;

			if (dma_tx) {
				out = bytes[i];
			} else if (send && (user & MOSI)) {
				out = source[position(k + i, user & MOSI_HIGH)];
			}
			uint8 in = spi_bus_exchange_at(&s->bus, order(out, reverse_tx), time);

			if (receive) {
				bytes[i] = order(in, reverse_rx);
			}
		}
		if (dma_rx && !full) {
			full = stream(s, bytes, count, TRUE, k + count == n) < count;
		} else if (receive && !dma_rx) {
			for (uint32 i = 0; i < count; i++) {
				s->w[position(k + i, user & MISO_HIGH)] = bytes[i];
			}
		}
	}
	s->raw |= (empty ? 2 : 0) | (full ? 1 : 0);
}

static std_bool advance(Esp32Spi *s, uint64 now)
{
	if (!s->due || s->due > now) {
		return FALSE;
	}
	uint64 time = s->due;
	uint32 r[KEPT];

	/* A chip or DMA listener can read the controller during the exchange. */
	memcpy(r, s->kept, sizeof(r));
	s->due = 0;
	header(&s->bus, r, time);
	uint32 user = r[USER];

	if (user & DOUTDIN) {
		if (user & (MOSI | MISO)) {
			data(s, r, time, TRUE, (user & MISO) != 0);
		}
	} else {
		if (user & MOSI) {
			data(s, r, time, TRUE, FALSE);
		}
		if (user & MISO) {
			data(s, r, time, FALSE, TRUE);
		}
	}
	s->raw |= DONE;
	spi_bus_select(&s->bus, levels(s), time);
	return interrupt(s);
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Esp32Spi *s = instance;

	advance(s, now);
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = s->due ? s->due - now : ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static std_bool valid(const Esp32Spi *s, uint64 address, uint32 size)
{
	return size == 4 && !(address & 3) && address >= s->base && address - s->base <= s->size - 4;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32Spi *s = instance;

	if (!value || !valid(s, address, size)) {
		return -1;
	}
	advance(s, s->bus.target_ops->time_now(s->bus.target));
	uint64 offset = address - s->base;
	uint32 index = index_of(offset);

	if (index == CMD) {
		*value = s->kept[CMD] | (s->held || s->due ? USR : 0);
	} else if (index < KEPT) {
		*value = s->kept[index];
	} else if (offset >= W0 && offset < W0 + BUFFER) {
		const uint8 *p = s->w + (offset - W0);

		*value = p[0] | (uint32)p[1] << 8 | (uint32)p[2] << 16 | (uint32)p[3] << 24;
	} else if (offset == RAW) {
		*value = s->raw;
	} else if (offset == ENA) {
		*value = s->ena;
	} else if (offset == ST) {
		*value = s->raw & s->ena;
	} else {
		*value = 0;
	}
	return 0;
}

static void command(Esp32Spi *s, uint64 now)
{
	static atomic_flag slave = ATOMIC_FLAG_INIT;
	static atomic_flag segmented = ATOMIC_FLAG_INIT;

	if (s->kept[SLAVE] & MODE) {
		if (!atomic_flag_test_and_set(&slave)) {
			fprintf(stderr, "esp32-spi: no slave mode support\n");
		}
		return;
	}
	if ((s->kept[SLAVE] & SEGMENT) && !atomic_flag_test_and_set(&segmented)) {
		fprintf(stderr, "esp32-spi: only the first segment is transferred\n");
	}
	start(s, now);
}

static void write_word(Esp32Spi *s, uint64 offset, uint32 value, uint64 now)
{
	uint32 index = index_of(offset);

	if (index < KEPT) {
		s->kept[index] = value & mask(s, index);
		if (index == SLAVE && (value & SOFT_RESET)) {
			s->held = FALSE;
			s->due = 0;
		} else if (index == CMD && (value & USR) && !s->held && !s->due) {
			command(s, now);
		} else if (index == CLK_GATE && s->held && (value & 3) == 3) {
			start(s, now);
		}
	} else if (offset >= W0 && offset < W0 + BUFFER) {
		for (uint32 i = 0; i < 4; i++) {
			s->w[offset - W0 + i] = value >> (8 * i);
		}
	} else if (offset == ENA) {
		s->ena = value & INT_MASK;
	} else if (offset == CLR) {
		s->raw &= ~value;
	} else if (offset == RAW && !s->chip->int_set) {
		s->raw = value & INT_MASK;
	} else if (offset == SET && s->chip->int_set) {
		s->raw |= value & INT_MASK;
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32Spi *s = instance;

	if (!valid(s, address, size)) {
		return -1;
	}
	uint64 now = s->bus.target_ops->time_now(s->bus.target);
	uint64 before = s->due;
	std_bool changed = advance(s, now);

	write_word(s, address - s->base, (uint32)value, now);
	spi_bus_select(&s->bus, levels(s), now);
	changed |= interrupt(s);
	if (changed && s->has_line) {
		s->bus.target_ops->end_batch(s->bus.target);
	}
	if (s->due != before) {
		s->resources->request_tick(s->context);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static std_bool valid_streams(const AthrillDeviceNode *node)
{
	const AthrillDeviceNodeOps *ops = node->ops;
	const void *data;
	uint32 length;
	std_bool tuples = ops->get_property(node->context, "dmas", &data, &length) == 0;
	std_bool names = ops->get_property(node->context, "dma-names", &data, &length) == 0;

	if (!tuples && !names) {
		return TRUE;
	}
	if (!tuples || !names || !length || !ops->get_string) {
		return FALSE;
	}
	std_bool tx = FALSE;
	std_bool rx = FALSE;
	const char *name;

	for (uint32 i = 0; ops->get_string(node->context, "dma-names", i, &name) == 0; i++) {
		if (!tx && !strcmp(name, "tx")) {
			tx = TRUE;
		} else if (!rx && !strcmp(name, "rx")) {
			rx = TRUE;
		} else {
			return FALSE;
		}
	}
	return tx || rx;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *chip)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const AthrillDeviceTargetOps *target = args->target_ops;
	const char *frequencies = "athrill,clock-frequencies";
	const void *data;
	uint32 length, src[2];
	uint64 base, size, extra, extra_size;

	if (!target || !target->time_now || !target->time_frequency_hz ||
	    !ops->get_reg || !ops->get_property || !ops->get_u32 ||
	    !valid_streams(node) || ops->get_reg(node->context, 0, &base, &size) != 0 || size < 0x100 || (base & 3) ||
	    ops->get_reg(node->context, 1, &extra, &extra_size) == 0 ||
	    ops->get_property(node->context, frequencies, &data, &length) != 0 || length != 8) {
		return -1;
	}
	for (uint32 i = 0; i < 2; i++) {
		if (ops->get_u32(node->context, frequencies, i, &src[i]) != 0 || !src[i]) {
			return -1;
		}
	}
	uint64 hz = target->time_frequency_hz(args->target);
	std_bool has_line = ops->get_property(node->context, "interrupts", &data, &length) == 0;

	if (!hz || (has_line && (!length || !target->irq_set || !target->end_batch)) ||
	    ops->get_property(node->context, "interrupts-extended", &data, &length) == 0) {
		return -1;
	}
	Esp32Spi *s = calloc(1, sizeof(*s));

	if (!s) {
		return -1;
	}
	s->chip = chip;
	s->bus.target_ops = target;
	s->bus.target = args->target;
	s->base = base;
	s->size = size;
	s->src[0] = src[0];
	s->src[1] = src[1];
	s->rate.hz = hz;
	s->has_line = has_line;
	*instance = s;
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
	Esp32Spi *s = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceIrqLine extra;

	if (!ops->request_tick || !ops->get_spi_peripheral || !ops->get_gpio || !ops->watch_gpio ||
	    (s->has_line && (!ops->get_interrupt || ops->get_interrupt(args->context, NULL, 0, &s->line) != 0 ||
	     ops->get_interrupt(args->context, NULL, 1, &extra) == 0))) {
		return -1;
	}
	s->resources = ops;
	s->context = args->context;
	return spi_bus_connect_master(&s->bus, args);
}

static void destroy(void *instance)
{
	Esp32Spi *s = instance;

	spi_bus_destroy(&s->bus);
	free(s);
}

static sint32 reset(void *instance)
{
	Esp32Spi *s = instance;

	for (uint32 i = 0; i < KEPT; i++) {
		s->kept[i] = registers[i].reset;
	}
	s->kept[DATE] = s->chip->date;
	memset(s->w, 0, sizeof(s->w));
	s->raw = 0;
	s->ena = 0;
	s->held = FALSE;
	s->due = 0;
	spi_bus_reset(&s->bus);
	interrupt(s);
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32Spi *s = instance;

	for (uint32 i = 0; i < KEPT; i++) {
		uint32 word = ATHRILL_STATE_U32(io, s, kept[i], mask(s, i));

		if (word & ~mask(s, i)) {
			io->refuse(io->context, "reserved SPI register bits");
		}
	}
	uint32 raw = ATHRILL_STATE_U32(io, s, raw, INT_MASK);
	uint32 ena = ATHRILL_STATE_U32(io, s, ena, INT_MASK);

	for (uint32 i = 0; i < BUFFER; i++) {
		ATHRILL_STATE_U8(io, s, w[i], UINT8_MAX);
	}
	uint64 due = ATHRILL_STATE_U64(io, s, due);
	std_bool held = ATHRILL_STATE_BOOL(io, s, held);
	std_bool irq = ATHRILL_STATE_BOOL(io, s, irq);

	if (irq != ((raw & ena) != 0)) {
		io->refuse(io->context, "SPI interrupt disagrees with status");
	}
	if (held && due) {
		io->refuse(io->context, "SPI transaction both held and running");
	}
	spi_bus_state(&s->bus, io);
}

static void loaded(void *instance)
{
	Esp32Spi *s = instance;

	spi_bus_loaded(&s->bus);
}

static const AthrillDeviceStateOps state_c3 = {
	ATHRILL_STATE_ABI, sizeof(state_c3), "espressif,esp32c3-spi", 1, NULL, fields, loaded, NULL
};

static const AthrillDeviceStateOps state_s3 = {
	ATHRILL_STATE_ABI, sizeof(state_s3), "espressif,esp32s3-spi", 1, NULL, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_spi_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-spi", "1", NULL,
	create_c3, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_c3
};

const AthrillDeviceModelOps athrill_device_esp32s3_spi_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-spi", "1", NULL,
	create_s3, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_s3
};
