/* docs/design/state/esp32-spi.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

#undef L
#define L(id) ((void)0)
#include "spi_bus_formula.h"
#undef L
#define L(id) part_line(LINE_##id)

#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) X(W05) \
	X(B01) X(B02) X(T01) X(I01) X(T02)
PART_LINES(LINES);

enum { C3, S3, GPIO, NO_IRQ, NO_DMA, CONFIGURATIONS };
enum { READ, WRITE, TICK, RESET, PIN, STREAMS };
enum { CMD, ADDR, CTRL, CLOCK, USER, USER1, USER2, DLEN, MISC, DMA = 12, ENA, CLR, RAW, ST, SET,
	W = 38, SLAVE = 56, GATE = 58, DATE = 60 };
#define BASE 0x60024000U
#define ACCESS(word, size) ((uint32)(4 * (word)) | (uint64)(size) << 32)
#define WORD(word) ACCESS(word, 4)
#define USR (1U << 24)
#define KEEP (1U << 30)
#define TX (1U << 28)
#define RX (1U << 27)
#define SEND (1U << 27)
#define GET (1U << 28)
#define DONE 4096U
#define LIMIT 4101U

static const AthrillDeviceModelOps *model(unsigned config)
{
	return config == S3 || config == GPIO ? &athrill_device_esp32s3_spi_model :
		&athrill_device_esp32c3_spi_model;
}

static uint32 rate(unsigned config)
{
	return config == S3 || config == GPIO ? 240000000 : 160000000;
}

/* Pack the long wire trace into words to fit the recorder, preserving every byte. */
typedef struct {
	uint64 bytes;
	uint32 count;
	char kind;
} Trace;

static void flush(Trace *trace)
{
	if (trace->count) {
		part_output(trace->kind, trace->bytes);
		part_output('n', trace->count);
		*trace = (Trace){0};
	}
}

static void record(Trace *trace, char kind, uint8 value)
{
	trace->kind = kind;
	trace->bytes = trace->bytes << 8 | value;
	trace->count++;
	if (trace->count == 8) {
		flush(trace);
	}
}

typedef struct {
	uint32 tx, rx, sent, received;
} Streams;

typedef struct World World;

typedef struct {
	World *world;
	unsigned number;
} Child;

struct World {
	Child children[6];
	unsigned config;
	void *spi;
	AthrillDeviceNode node;
	uint64 time;
	AthrillDeviceGpioEdge edge;
	void *pin;
	Streams dma;
	Trace trace;
	std_bool long_frame;
};

static uint64 now(void *context)
{
	part_touch();
	return ((World *)context)->time;
}

static uint64 frequency(void *context)
{
	return rate(((World *)context)->config);
}

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	*base = BASE;
	*size = 0x100;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;

	*data = context;
	if (!strcmp(name, "athrill,clock-frequencies")) {
		*size = 8;
	} else if (!strcmp(name, "interrupts") && w->config != NO_IRQ) {
		*size = 4;
	} else {
		return -1;
	}
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	*value = index ? 80000000 : 40000000;
	return index < 2 && !strcmp(name, "athrill,clock-frequencies") ? 0 : -1;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 7;
	return index ? -1 : 0;
}

static sint32 set_irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = context;
	uint64 value;

	TEST_CHECK(line.value == 7);
	TEST_CHECK(!model(w->config)->mmio->read(w->spi, BASE + 0x40, 4, &value));
	TEST_CHECK((value != 0) == high);
	flush(&w->trace);
	part_output('i', high);
	return 0;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void wake(void *context)
{
	(void)context;
	part_wake();
}

static void select_chip(void *instance, std_bool active)
{
	Child *child = instance;
	World *w = child->world;

	flush(&w->trace);
	spi_bus_told(active ? 's' : 'd', child->number, 0);
}

static uint8 exchange(void *instance, uint8 value)
{
	Child *child = instance;
	World *w = child->world;

	if (w->long_frame) {
		record(&w->trace, 'b', value);
	} else {
		spi_bus_told('b', child->number, value);
	}
	return spi_bus_reply(child->number, value);
}

static sint32 get_chip(void *context, uint32 number, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceSpiPeripheralOps chip = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), select_chip, exchange
	};
	World *w = context;

	if (number >= 6) {
		return -1;
	}
	w->children[number] = (Child){w, number};
	*ops = &chip;
	*instance = &w->children[number];
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	World *w = context;

	TEST_CHECK(!strcmp(name, "cs-gpios"));
	line->value = index;
	return w->config == GPIO && !index ? 0 : -1;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *pin)
{
	World *w = context;

	TEST_CHECK(!line.value && !w->edge);
	w->edge = edge;
	w->pin = pin;
	return 0;
}

static uint8 pattern(uint32 index)
{
	return (uint8)(index * 37 + index / 256 + 5);
}

static sint32 stream(void *context, const char *name, void *data, uint32 length, std_bool receive, std_bool last)
{
	World *w = context;
	Streams *dma = &w->dma;
	uint8 *bytes = data;
	uint32 left = receive ? dma->rx - dma->received : dma->tx - dma->sent;
	uint32 count = length < left ? length : left;
	uint64 value;

	TEST_CHECK(length && length <= 64 && !strcmp(name, receive ? "rx" : "tx"));
	TEST_CHECK(receive || !last);
	/* Re-entry at the due clock must not send any byte twice. */
	TEST_CHECK(!model(w->config)->mmio->read(w->spi, BASE, 4, &value));
	flush(&w->trace);
	if (receive) {
		for (uint32 i = 0; i < count; i++) {
			if (w->long_frame) {
				record(&w->trace, 'r', bytes[i]);
			} else {
				part_output('r', bytes[i]);
			}
		}
		flush(&w->trace);
		dma->received += count;
		part_output('l', last);
	} else {
		for (uint32 i = 0; i < count; i++) {
			bytes[i] = pattern(dma->sent++);
		}
		part_output('t', count);
	}
	return count;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency,
		.irq_set = set_irq, .end_batch = end_batch
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_spi_peripheral = get_chip,
		.get_gpio = get_gpio, .watch_gpio = watch, .request_tick = wake, .dma_stream = stream
	};
	static const AthrillDeviceResourceOps plain = {
		.struct_size = sizeof(plain), .get_interrupt = interrupt, .get_spi_peripheral = get_chip,
		.get_gpio = get_gpio, .watch_gpio = watch, .request_tick = wake
	};
	World *w = calloc(1, sizeof(*w));

	(void)restoring;
	TEST_CHECK(w);
	w->config = config;
	w->node = (AthrillDeviceNode){.path = "/spi", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {config == NO_DMA ? &plain : &resources, w};

	TEST_CHECK(!model(config)->create(&create, &w->spi));
	TEST_CHECK(!model(config)->connect(w->spi, &connect));
	TEST_CHECK(!model(config)->reset(w->spi));
	return w;
}

static void close_world(void *context)
{
	World *w = context;

	model(w->config)->destroy(w->spi);
	free(w);
}

static void *instance(void *context)
{
	return ((World *)context)->spi;
}

static void carry(void *from, void *to)
{
	World *a = from;
	World *b = to;

	b->time = a->time;
	b->dma = a->dma;
	b->long_frame = a->long_frame;
}

static uint64 apply(void *context, const PartEvent *event, uint64 time)
{
	World *w = context;
	const AthrillDeviceModelOps *ops = model(w->config);
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value, result;
	AthrillDeviceTickResult tick = {0};

	w->time = time;
	switch (event->op) {
	case READ:
		result = ops->mmio->read(w->spi, address, size, &value) ? UINT64_MAX : value;
		flush(&w->trace);
		return result;
	case WRITE:
		result = (uint64)ops->mmio->write(w->spi, address, size, event->b);
		flush(&w->trace);
		return result;
	case RESET:
		return (uint64)ops->reset(w->spi);
	case PIN:
		if (w->edge) {
			w->edge(w->pin, event->a);
		}
		return 0;
	case STREAMS:
		w->dma = (Streams){.tx = event->a, .rx = event->b};
		w->long_frame = event->a > 2048 || event->b > 2048;
		return 0;
	default:
		TEST_CHECK(!ops->tick(w->spi, time, &tick) && tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		flush(&w->trace);
		return tick.next_event_interval;
	}
}

/* F uses the word addresses of the manual, including the words of the buffer. */
typedef struct {
	unsigned config;
	uint32 reg[64];
	std_bool held, irq;
	uint64 due;
	BusF bus;
	Streams dma;
	Trace trace;
} F;

static std_bool octal(const F *f)
{
	return f->config == S3 || f->config == GPIO;
}

static uint32 writable(const F *f, unsigned word)
{
	switch (word) {
	case CMD:
	case DLEN:
		return 0x3ffff;
	case ADDR:
	case 57:
		return UINT32_MAX;
	case CTRL:
		return octal(f) ? 0x7bdc7e8 : 0x63cc368;
	case CLOCK:
		return 0x803fffff;
	case USER:
		return octal(f) ? 0xff02f3f9 : 0xff02b3e9;
	case USER1:
		return 0xffff00ff;
	case USER2:
		return 0xf800ffff;
	case MISC:
		return octal(f) ? 0xe18f1fff : 0xe0801fff;
	case 9:
		return octal(f) ? 0x1ffff : 0x100ff;
	case 10:
		return octal(f) ? 65535 : 255;
	case 11:
		return octal(f) ? 511 : 15;
	case DMA:
		return 0x183c0000;
	case SLAVE:
		return 0x17c00f0f;
	case GATE:
		return 7;
	case DATE:
		return 0xfffffff;
	default:
		return word >= W && word < W + 16 ? UINT32_MAX : 0;
	}
}

static void reset(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->reg[CTRL] = 0x3c0000;
	f->reg[CLOCK] = 0x80003043;
	f->reg[USER] = 0x800000c0;
	f->reg[USER1] = 0xb8410007;
	f->reg[USER2] = 0x78000000;
	f->reg[MISC] = 62;
	f->reg[SLAVE] = 0x2800000;
	f->reg[DATE] = octal(f) ? 0x2101190 : 0x2007220;
	f->held = FALSE;
	f->due = 0;
	for (unsigned i = 0; i < f->bus.count; i++) {
		spi_bus_want(&f->bus, i, FALSE);
	}
	if (f->irq && f->config != NO_IRQ) {
		part_output('i', 0);
	}
	f->irq = FALSE;
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	f->bus.count = 6;
	for (unsigned i = 0; i < 6; i++) {
		f->bus.chip[i].number = i;
		f->bus.chip[i].gpio = config == GPIO && i == 0;
	}
	reset(f);
}

static uint32 cs(const F *f)
{
	if (f->due || (f->reg[MISC] & KEEP)) {
		return f->reg[MISC] & 63;
	}
	return 63;
}

static std_bool irq(F *f)
{
	L(I01);
	std_bool level = (f->reg[RAW] & f->reg[ENA]) != 0;

	if (level != f->irq) {
		f->irq = level;
		if (f->config != NO_IRQ) {
			part_output('i', level);
			return TRUE;
		}
	}
	return FALSE;
}

static unsigned width(const F *f, unsigned part)
{
	uint32 user = f->reg[USER];
	uint32 mode = part == SEND ? user / 4096 : f->reg[CTRL] / (1U << part);

	if (user & 16) {
		return 8;
	}
	if (user & 8) {
		return 4;
	}
	return mode & 4 ? 8 : mode & 2 ? 4 : mode & 1 ? 2 : 1;
}

static uint32 count(const F *f, uint32 bits, unsigned part)
{
	uint32 lanes = width(f, part);

	return bits / lanes + (bits % lanes != 0);
}

static uint64 duration(const F *f)
{
	uint32 user = f->reg[USER];
	uint32 u1 = f->reg[USER1];
	uint32 bits = f->reg[DLEN] + 1;
	uint32 ticks = 1;

	if (user & 128) {
		ticks += u1 / 0x20000 % 32 + 1;
	}
	if (user & 64) {
		ticks += u1 / 0x400000 % 32 + 1;
	}
	if (user >> 31) {
		ticks += count(f, f->reg[USER2] / 0x10000000 + 1, 8);
	}
	if (user & (1U << 30)) {
		ticks += count(f, u1 / 0x8000000 + 1, 5);
	}
	if (user & (1U << 29)) {
		ticks += u1 % 256 + 1;
	}
	if (user & 1) {
		ticks += user & (SEND | GET) ? bits : 0;
	} else {
		ticks += user & SEND ? count(f, bits, SEND) : 0;
		ticks += user & GET ? count(f, bits, 14) : 0;
	}
	uint32 clock = f->reg[CLOCK];
	uint32 divisor = clock >> 31 ? 1 : (clock / 4096 % 64 + 1) * (clock / 262144 % 16 + 1);
	uint32 source = f->reg[GATE] & 4 ? 80000000 : 40000000;
	uint64 numerator = (uint64)ticks * rate(f->config) * divisor;

	return (numerator + source - 1) / source;
}

static void begin(F *f, uint64 t)
{
	L(B02);
	f->held = FALSE;
	f->due = t + duration(f);
	spi_bus_f_select(&f->bus, cs(f));
}

static uint8 byte(F *f, uint8 out)
{
	if (f->dma.tx <= 2048 && f->dma.rx <= 2048) {
		return spi_bus_f_exchange(&f->bus, out, f->due);
	}
	for (unsigned i = 0; i < f->bus.count; i++) {
		if (f->bus.chip[i].selected) {
			record(&f->trace, 'b', out);
			f->bus.chip[i].items++;
			f->bus.chip[i].done_at = f->due;
			return spi_bus_reply(i, out);
		}
	}
	return 255;
}

static uint8 reverse(uint8 b)
{
	uint8 result = 0;

	for (unsigned i = 0; i < 8; i++) {
		result = 2 * result + b % 2;
		b /= 2;
	}
	return result;
}

static uint32 slot(uint32 k, std_bool high)
{
	return high ? 32 + k % 32 : k % 64;
}

static uint8 get_byte(const F *f, unsigned index)
{
	return f->reg[W + index / 4] >> (8 * (index % 4));
}

static void put_byte(F *f, unsigned index, uint8 value)
{
	uint32 *word = &f->reg[W + index / 4];
	uint32 scale = 1U << (8 * (index % 4));

	*word = (*word & ~(255U * scale)) | (value * scale);
}

/* Each stream has a finite supply or capacity. The wire still gets all n bytes. */
static void payload(F *f, std_bool sending, std_bool receiving)
{
	uint32 user = f->reg[USER];
	uint32 n = (f->reg[DLEN] + 1) / 8;
	uint32 order = f->reg[CTRL] >> (octal(f) ? 23 : 25);
	std_bool tx = sending && (f->reg[DMA] & TX);
	std_bool rx = receiving && (f->reg[DMA] & RX);
	uint32 available = f->config == NO_DMA ? 0 : f->dma.tx - f->dma.sent;
	uint32 space = f->config == NO_DMA ? 0 : f->dma.rx - f->dma.received;
	uint8 replies[64];
	uint8 last = 0;

	for (uint32 k = 0; k < n; k++) {
		uint8 out = 0;

		if (tx) {
			if (!(k % 64) && k <= available && f->config != NO_DMA) {
				uint32 amount = n - k < 64 ? n - k : 64;

				flush(&f->trace);
				part_output('t', amount < available - k ? amount : available - k);
			}
			if (k < available) {
				last = pattern(f->dma.sent++);
			} else {
				f->reg[RAW] |= 2;
			}
			out = last;
		} else if (sending && (user & SEND)) {
			out = get_byte(f, slot(k, user & (1U << 25)));
		}
		uint8 in = byte(f, order & (octal(f) ? 12 : 2) ? reverse(out) : out);

		replies[k % 64] = order & (octal(f) ? 3 : 1) ? reverse(in) : in;
		if (rx && (k % 64 == 63 || k + 1 == n)) {
			flush(&f->trace);
			uint32 first = k - k % 64;

			if (first <= space && f->config != NO_DMA) {
				for (uint32 i = first; i <= k && i < space; i++) {
					if (f->dma.tx > 2048 || f->dma.rx > 2048) {
						record(&f->trace, 'r', replies[i % 64]);
					} else {
						part_output('r', replies[i % 64]);
					}
					f->dma.received++;
				}
				flush(&f->trace);
				part_output('l', k + 1 == n);
			}
			if (k >= space) {
				f->reg[RAW] |= 1;
			}
		}
	}
	if (receiving && !rx) {
		/* Only the last visit to each buffer position survives. */
		for (uint32 k = n > 64 ? n - 64 : 0; k < n; k++) {
			put_byte(f, slot(k, user & (1U << 24)), replies[k % 64]);
		}
	}
}

static void prefix(F *f, uint32 word, unsigned bits, std_bool address)
{
	for (unsigned i = 0; i < bits; i += 8) {
		uint8 value = word >> (address ? 24 - i : i);
		unsigned unused = bits - i < 8 ? 8 - (bits - i) : 0;

		byte(f, value >> unused << unused);
	}
}

static std_bool finish(F *f, uint64 time)
{
	if (!f->due || f->due > time) {
		return FALSE;
	}
	L(T01);
	uint32 user = f->reg[USER];

	if (user >> 31) {
		prefix(f, f->reg[USER2], 1 + (f->reg[USER2] >> 28), FALSE);
	}
	if (user & (1U << 30)) {
		prefix(f, f->reg[ADDR], 1 + (f->reg[USER1] >> 27), TRUE);
	}
	if (user & (1U << 29)) {
		uint32 bits = (f->reg[USER1] % 256 + 1) * width(f, user & GET ? 14 : SEND);

		for (uint32 k = 0; k < (bits + 7) / 8; k++) {
			byte(f, 0);
		}
	}
	if (user & 1) {
		if (user & (SEND | GET)) {
			payload(f, TRUE, (user & GET) != 0);
		}
	} else {
		if (user & SEND) {
			payload(f, TRUE, FALSE);
		}
		if (user & GET) {
			payload(f, FALSE, TRUE);
		}
	}
	flush(&f->trace);
	f->due = 0;
	f->reg[RAW] |= DONE;
	spi_bus_f_select(&f->bus, cs(f));
	return irq(f);
}

static uint64 due(const void *context)
{
	const F *f = context;

	return f->due ? f->due : PART_NO_CLOCK;
}

static uint32 read_word(const F *f, uint32 word)
{
	if (word == CMD) {
		L(Q02);
		return f->reg[CMD] + (f->held || f->due ? USR : 0);
	}
	if (word == ST) {
		L(Q01);
		return f->reg[RAW] & f->reg[ENA];
	}
	if (writable(f, word) || word == ENA || word == RAW) {
		L(Q01);
		return f->reg[word];
	}
	L(Q02);
	return 0;
}

static void write_word(F *f, uint32 word, uint32 v, uint64 time)
{
	L(W01);
	if (word == ENA) {
		f->reg[ENA] = v % 0x200000;
	} else if (word == CLR) {
		f->reg[RAW] &= ~v;
	} else if (word == RAW && !octal(f)) {
		f->reg[RAW] = v % 0x200000;
	} else if (word == SET && octal(f)) {
		f->reg[RAW] |= v % 0x200000;
	} else if (writable(f, word)) {
		f->reg[word] = v & writable(f, word);
	}
	if (word == SLAVE && (v & (1U << 27))) {
		L(W02);
		f->held = FALSE;
		f->due = 0;
	}
	if (word == CMD && (v & USR) && !f->held && !f->due) {
		L(W03);
		if (!(f->reg[SLAVE] & (1U << 26))) {
			L(B01);
			if (f->reg[GATE] % 4 == 3) {
				begin(f, time);
			} else {
				f->held = TRUE;
			}
		}
	}
	if (word == GATE && f->held && v % 4 == 3) {
		L(W04);
		begin(f, time);
	}
	L(W05);
	spi_bus_f_select(&f->bus, cs(f));

}

static uint64 formula(void *context, const PartEvent *event, uint64 time, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;

	(void)known;
	switch (event->op) {
	case TICK:
		finish(f, time);
		L(T02);
		return f->due ? f->due - time : PART_NO_CLOCK;
	case RESET:
		reset(f);
		return 0;
	case PIN:
		if (f->config == GPIO) {
			spi_bus_f_edge(&f->bus, 0, event->a);
		}
		return 0;
	case STREAMS:
		f->dma = (Streams){.tx = event->a, .rx = event->b};
		return 0;
	}
	if (event->a >> 32 != 4 || offset >= 0x100 || offset % 4) {
		L(A01);
		return UINT64_MAX;
	}
	L(A02);
	std_bool changed = finish(f, time);
	if (event->op == READ) {
		return read_word(f, offset / 4);
	}
	write_word(f, offset / 4, event->b, time);
	if (irq(f) || changed) {
		part_output('e', 0);
	}
	return 0;
}

static const uint32 kept[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 56, 57, 58, 60};

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (unsigned i = 0; i < PART_COUNT(kept); i++) {
		part_x(to, "kept", f->reg[kept[i]]);
	}
	part_x(to, "raw", f->reg[RAW]);
	part_x(to, "ena", f->reg[ENA]);
	for (unsigned i = 0; i < 64; i++) {
		part_x(to, "w", get_byte(f, i));
	}
	part_x(to, "due", f->due);
	part_x(to, "held", f->held);
	part_x(to, "irq", f->irq);
	spi_bus_f_x(&f->bus, to);
}

static uint64 indexed(const PartX *saved, const char *name, uint32 i)
{
	char field[32];

	snprintf(field, sizeof(field), "%s[%u]", name, i);
	return part_value(saved, field);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *original = context;
	F f = {.config = original->config};
	uint64 raw = part_value(saved, "raw");
	uint64 ena = part_value(saved, "ena");
	uint64 line = part_value(saved, "irq");
	uint64 held = part_value(saved, "held");

	(void)clock;
	for (uint32 i = 0; i < PART_COUNT(kept); i++) {
		uint64 value = indexed(saved, "kept", i);

		PART_CHECK(!(value & ~(uint64)writable(&f, kept[i])), "C01");
		f.reg[kept[i]] = value;
	}
	for (uint32 i = 0; i < 64; i++) {
		PART_CHECK(indexed(saved, "w", i) <= 255, "C01");
	}
	PART_CHECK(raw <= 0x1fffff && ena <= 0x1fffff && held <= 1 && line <= 1, "C01");
	PART_CHECK(line == ((raw & ena) != 0), "C02");
	f.due = part_value(saved, "due");
	PART_CHECK(!held || !f.due, "C03");
	for (uint32 i = 0; i < original->bus.count; i++) {
		uint64 selected = indexed(saved, "chips.selected", i);

		PART_CHECK(selected <= 1, "C01");
		PART_CHECK(selected == indexed(saved, "selected", i) && selected == indexed(saved, "open", i), "C04");
		if (!original->bus.chip[i].gpio) {
			PART_CHECK(selected == !(cs(&f) & (1U << i)), "C04");
		}
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 modes[] = {
		0, 1, GET, SEND, SEND | GET, SEND | GET | 1, GET | 1, SEND | 1, 0xe0000000,
		0xf80000c0, 0x1b000001, 0x18000018, 0x30000010, 0x38007000, 0xff02f3f9
	};
	static const uint32 lengths[] = {0, 6, 7, 8, 15, 23, 31, 63, 255, 511, 527, 759};
	static const uint32 clocks[] = {0x80000000, 0, 0x3000, 0x4000, 0x42000, 0x13000};
	static const uint32 offsets[] = {CMD, CTRL, USER, USER1, USER2, DMA, MISC, RAW, ST, ENA, CLR, SET,
		SLAVE, GATE, DATE, 40, 48, 19, 63};
	const F *f = context;
	uint32 choice = part_random(random, 100);
	uint32 value = part_random(random, UINT32_MAX);

	if (choice < 13) {
		return (PartEvent){WRITE, WORD(CMD), USR | (value & 0x80000f)};
	}
	if (choice < 25) {
		return (PartEvent){TICK, 0, 0};
	}
	if (choice < 32) {
		return (PartEvent){WRITE, WORD(USER), PART_PICK(random, modes)};
	}
	if (choice < 39) {
		return (PartEvent){WRITE, WORD(DLEN), PART_PICK(random, lengths)};
	}
	if (choice < 46) {
		return (PartEvent){WRITE, WORD(GATE), f->held ? 3 | (value & 4) : value & 7};
	}
	if (choice < 52) {
		return (PartEvent){WRITE, WORD(MISC), (value & KEEP) | (63 ^ (1U << (value % 6)))};
	}
	if (choice < 59) {
		return (PartEvent){WRITE, WORD(DMA), value & (TX | RX)};
	}
	if (choice < 63) {
		return (PartEvent){STREAMS, value % 80, value / 256 % 80};
	}
	if (choice < 68) {
		return (PartEvent){WRITE, WORD(CLOCK), PART_PICK(random, clocks)};
	}
	if (choice < 73) {
		return (PartEvent){WRITE, WORD(CTRL), value};
	}
	if (choice < 78) {
		return (PartEvent){WRITE, WORD(W + value % 16), value};
	}
	if (choice < 82) {
		return (PartEvent){WRITE, WORD(SLAVE), value & 0x1c000000};
	}
	if (choice < 85) {
		return (PartEvent){PIN, value & 1, 0};
	}
	if (choice < 88) {
		return (PartEvent){READ, ACCESS(value % 64, value % 8), 0};
	}
	if (choice < 90) {
		return (PartEvent){RESET, 0, 0};
	}
	uint32 word = PART_PICK(random, offsets);

	return (PartEvent){value & 1 ? WRITE : READ, WORD(word), value};
}

#define WRITE_REG(word, value) {0, {WRITE, WORD(word), value}, 0, NULL}
#define READ_REG(word, value) {0, {READ, WORD(word), 0}, value, ""}
#define START WRITE_REG(CMD, USR)
#define OPEN WRITE_REG(GATE, 3)
#define WAIT(delay, interval) {delay, {TICK, 0, 0}, interval, NULL}
#define END(delay) WAIT(delay, PART_NO_CLOCK)
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define EDGE(level) {0, {PIN, level, 0}, 0, NULL}
#define DMA_SIZE(out, in) {0, {STREAMS, out, in}, 0, ""}
#define INVALID(op, address, size) {0, {op, (uint32)(address) | (uint64)(size) << 32, 1}, -1, ""}
#define DATA(n) WRITE_REG(DLEN, 8 * (n) - 1)
#define BOTH WRITE_REG(USER, SEND | GET | 1)

static PartStep f01[2][3 * 64 + 12];
static PartStep f02[2][3 * 3 * 7];
static PartStep f08[2][6 * 6];

static void fill_scripts(unsigned config)
{
	static const uint32 sizes[] = {1, 4, 64};
	static const uint32 divisors[] = {40, 4, 1};
	static const uint32 clocks[] = {0x27000, 0x3000, 0x80000000};
	F f = {.config = config};
	PartStep *steps = f01[config];
	uint32 k = 0;

	reset(&f);
	steps[k++] = (PartStep)WRITE_REG(W, 1);
	steps[k++] = (PartStep)Z;
	steps[k++] = (PartStep)INVALID(READ, 0, 0);
	steps[k++] = (PartStep)INVALID(WRITE, 4, 1);
	steps[k++] = (PartStep)INVALID(READ, 8, 2);
	steps[k++] = (PartStep)INVALID(WRITE, 12, 3);
	steps[k++] = (PartStep)INVALID(READ, 0xfc, 8);
	steps[k++] = (PartStep)INVALID(WRITE, 1, 4);
	steps[k++] = (PartStep)INVALID(READ, 2, 4);
	steps[k++] = (PartStep)INVALID(WRITE, -4, 4);
	steps[k++] = (PartStep)INVALID(READ, 0x100, 4);
	steps[k++] = (PartStep)INVALID(WRITE, 0x1000, 4);
	for (uint32 i = 0; i < 64; i++) {
		steps[k++] = (PartStep)READ_REG(i, f.reg[i]);
	}
	for (uint32 i = 0; i < 64; i++) {
		steps[k++] = (PartStep)WRITE_REG(i, UINT32_MAX);
	}
	for (uint32 i = 0; i < 64; i++) {
		steps[k++] = (PartStep)READ_REG(i, PART_ANY);
	}
	TEST_CHECK(k == PART_COUNT(f01[config]));
	steps = f02[config];
	k = 0;
	for (uint32 i = 0; i < 3; i++) {
		for (uint32 j = 0; j < 3; j++) {
			uint32 delay = (8 * sizes[i] + 1) * divisors[j] * (config == C3 ? 4 : 6);

			steps[k++] = (PartStep)OPEN;
			steps[k++] = (PartStep)BOTH;
			steps[k++] = (PartStep)DATA(sizes[i]);
			steps[k++] = (PartStep)WRITE_REG(CLOCK, clocks[j]);
			steps[k++] = (PartStep)START;
			steps[k++] = (PartStep)WAIT(delay - 1, 1);
			steps[k++] = (PartStep)END(1);
		}
	}
	TEST_CHECK(k == PART_COUNT(f02[config]));
	steps = f08[config];
	k = 0;
	for (uint32 i = 0; i < 6; i++) {
		steps[k++] = (PartStep)OPEN;
		steps[k++] = (PartStep)WRITE_REG(MISC, 63 ^ (1U << i));
		steps[k++] = (PartStep)WRITE_REG(USER, GET);
		steps[k++] = (PartStep)DATA(1);
		steps[k++] = (PartStep)START;
		steps[k++] = (PartStep)END(config == C3 ? 36 : 54);
	}
}

static const PartStep f03[] = {
	OPEN, WRITE_REG(USER, 0xf0000000), WRITE_REG(USER1, 23U << 27 | 7),
	WRITE_REG(USER2, 0x7000000b), WRITE_REG(ADDR, 0x12345678), DATA(32), START,
	WAIT(1187, 1), END(1), READ_REG(W, 0xa5a5a5a5), READ_REG(W + 7, 0xa5a5a5a5)
};

static const PartStep f04[] = {
	OPEN, WRITE_REG(USER, SEND | GET), DATA(2), WRITE_REG(W, 0x403), START,
	{132, {TICK, 0, 0}, -1, "b3 b4 b0 b0 d0"}, READ_REG(W, 0xa5a5)
};

static const PartStep f05[] = {
	OPEN, WRITE_REG(USER, SEND | GET | 0x1000), WRITE_REG(CTRL, 0x4000), DATA(2),
	WRITE_REG(W, 1), START, END(68), WRITE_REG(USER, SEND | GET | 0x2000),
	WRITE_REG(CTRL, 0x8000), START, END(36), WRITE_REG(USER, SEND | GET | 8), START, END(36),
	WRITE_REG(USER, GET | 0x20000000), WRITE_REG(USER1, 2), START, END(32)
};

static const PartStep f05_s3[] = {
	OPEN, WRITE_REG(USER, 0xd8004010), WRITE_REG(USER1, 24U << 27), WRITE_REG(USER2, 8U << 28),
	DATA(2), START, END(66), WRITE_REG(USER, SEND | GET | 0x4000), WRITE_REG(CTRL, 0x10000),
	START, END(30), WRITE_REG(USER, 0xc0000000), WRITE_REG(CTRL, 0x480), START, END(42)
};

static const PartStep f06[] = {
	OPEN, WRITE_REG(USER, 0x1b000001), DATA(66), WRITE_REG(W, 0x1234),
	WRITE_REG(W + 8, 0x12345678), START, END(2116), READ_REG(W, 0x1234), READ_REG(W + 8, 0xb791f3dd),
	WRITE_REG(USER, SEND | GET | 1), START, END(2116), READ_REG(W, 0xa5a5b791)
};

static const PartStep f07[] = {
	OPEN, BOTH, DATA(1), WRITE_REG(W, 1), WRITE_REG(CTRL, 0x4000000), START,
	{36, {TICK, 0, 0}, -1, "b128 d0"}, READ_REG(W, 0x25),
	WRITE_REG(CTRL, 0x2000000), WRITE_REG(W, 1), START, END(36), READ_REG(W, 0x25),
	WRITE_REG(CTRL, 0x6000000), WRITE_REG(W, 1), START, END(36), READ_REG(W, 0xa4)
};

static const PartStep f07_s3[] = {
	OPEN, BOTH, DATA(1), WRITE_REG(W, 1), WRITE_REG(CTRL, 0x5000000), START,
	{54, {TICK, 0, 0}, -1, "b128 d0"}, READ_REG(W, 0xa4),
	WRITE_REG(CTRL, 0x1800000), WRITE_REG(W, 1), START, END(54), READ_REG(W, 0x25)
};

static const PartStep f08_gpio[] = {
	OPEN, WRITE_REG(USER, GET), DATA(1), START, END(54), READ_REG(W, 255),
	EDGE(0), START, END(54), READ_REG(W, 0xa5), WRITE_REG(MISC, 61), START, END(54),
	READ_REG(W, 0xa5), EDGE(1), START, END(54), READ_REG(W, 0x5a), WRITE_REG(MISC, 63),
	START, END(54), READ_REG(W, 255)
};

static const PartStep f09[] = {
	OPEN, BOTH, DATA(1), WRITE_REG(W, 2), WRITE_REG(MISC, KEEP | 62), START,
	{36, {TICK, 0, 0}, -1, "b2"}, START, {36, {TICK, 0, 0}, -1, "b167"},
	{0, {WRITE, WORD(MISC), 62}, 0, "d0"}
};

static const PartStep f10[] = {
	OPEN, BOTH, DATA(1), START, START, WAIT(35, 1), END(1), WRITE_REG(CLR, DONE),
	START, WRITE_REG(SLAVE, 1U << 27), END(36), READ_REG(RAW, 0), START, Z, END(36),
	READ_REG(RAW, 0), WRITE_REG(SLAVE, 1U << 26), START, READ_REG(CMD, 0),
	WRITE_REG(SLAVE, 1U << 28), OPEN, START, END(1000)
};

static const PartStep f11[] = {
	BOTH, DATA(1), START, START, END(100), READ_REG(CMD, USR),
	WRITE_REG(GATE, 1), END(100), WRITE_REG(GATE, 2), END(100),
	WRITE_REG(GATE, 7), WAIT(17, 1), END(1), READ_REG(CMD, 0), WRITE_REG(GATE, 0),
	START, WRITE_REG(SLAVE, 1U << 27), OPEN, END(100), READ_REG(CMD, 0)
};

static const PartStep f12[] = {
	OPEN, BOTH, DATA(1), WRITE_REG(ENA, DONE), START, READ_REG(CMD, USR),
	{100, {TICK, 0, 0}, -1, "b0 d0 i1"}, READ_REG(ST, DONE),
	{0, {WRITE, WORD(CLR), DONE}, 0, "i0 e0"}, START, {36, {READ, WORD(CMD), 0}, 0, "b165 d0 i1"},
	WRITE_REG(ENA, 0), WRITE_REG(ENA, DONE), Z, READ_REG(ST, 0),
	OPEN, BOTH, DATA(1), WRITE_REG(ENA, DONE), START,
	{36, {WRITE, WORD(CLR), DONE}, 0, "b0 d0 i1 i0 e0"}, READ_REG(RAW, 0),
	{0, {WRITE, WORD(RAW), DONE | 3}, 0, "i1 e0"}, READ_REG(RAW, DONE | 3),
	{0, {WRITE, WORD(RAW), 0}, 0, "i0 e0"}, READ_REG(RAW, 0), WRITE_REG(SET, 1), READ_REG(RAW, 0)
};

static const PartStep f12_s3[] = {
	WRITE_REG(ENA, 3), WRITE_REG(SET, 1), WRITE_REG(SET, 2), READ_REG(RAW, 3),
	WRITE_REG(CLR, 1), READ_REG(ST, 2), WRITE_REG(CLR, 2), READ_REG(ST, 0), READ_REG(SET, 0),
	WRITE_REG(RAW, 3), READ_REG(RAW, 0)
};

static const PartStep f13[] = {
	OPEN, DATA(3), WRITE_REG(USER, SEND), WRITE_REG(DMA, TX), DMA_SIZE(3, 0), START,
	{100, {TICK, 0, 0}, -1, "t3 b5 b42 b79 d0"}, READ_REG(RAW, DONE),
	WRITE_REG(USER, GET), WRITE_REG(DMA, RX), DMA_SIZE(0, 5), START,
	{100, {TICK, 0, 0}, -1, "b0 b0 b0 r165 r165 r165 l1 d0"},
	BOTH, WRITE_REG(DMA, TX | RX), DMA_SIZE(3, 3), START, END(100), READ_REG(RAW, DONE),
	DMA_SIZE(2, 1), START,
	{100, {TICK, 0, 0}, -1, "t2 b5 b42 b42 r160 l1 d0"}, READ_REG(RAW, DONE | 3),
	WRITE_REG(CLR, 3), DMA_SIZE(0, 3), START, END(100), READ_REG(RAW, DONE | 2),
	WRITE_REG(CLR, 3), DATA(64), DMA_SIZE(64, 64), START, END(4000), READ_REG(RAW, DONE),
	WRITE_REG(USER, SEND), DMA_SIZE(64, 0), START, END(4000), READ_REG(RAW, DONE),
	WRITE_REG(USER, GET), DMA_SIZE(0, 64), START, END(4000), READ_REG(RAW, DONE),
	BOTH, DATA(66), DMA_SIZE(64, 65), START, END(4000), READ_REG(RAW, DONE | 3),
	WRITE_REG(CLR, 3), WRITE_REG(USER, SEND | GET), DMA_SIZE(66, 66), START, END(8000),
	READ_REG(RAW, DONE)
};

static const PartStep f13_long[] = {
	OPEN, BOTH, DATA(LIMIT), WRITE_REG(DMA, TX | RX), DMA_SIZE(LIMIT, LIMIT),
	START, END(200000), READ_REG(RAW, DONE), READ_REG(W, 0),
	WRITE_REG(USER, SEND), DMA_SIZE(LIMIT, 0), START, END(200000), READ_REG(RAW, DONE),
	WRITE_REG(USER, GET), DMA_SIZE(0, LIMIT), START, END(200000), READ_REG(RAW, DONE)
};

static const PartStep f13_missing[] = {
	OPEN, BOTH, DATA(3), WRITE_REG(DMA, TX | RX), START, END(100), READ_REG(RAW, DONE | 3)
};

static const PartStep partial[] = {
	OPEN, WRITE_REG(USER, 0xf80000c0), WRITE_REG(USER1, 11U << 27 | 3U << 22 | 2U << 17 | 2),
	WRITE_REG(USER2, 0x9000abcd), WRITE_REG(ADDR, 0x12345678), WRITE_REG(DLEN, 12),
	WRITE_REG(W, 0xabcdefff), START,
	{236, {TICK, 0, 0}, -1, "b205 b128 b18 b48 b0 b255 b0 d0"}, READ_REG(W, 0xabcdefa5),
	WRITE_REG(USER, 0), START, END(4), WRITE_REG(CLOCK, 0x2000), WRITE_REG(GATE, 7),
	WRITE_REG(USER, SEND), DATA(1), START, END(54),
	WRITE_REG(USER, 1), START, {6, {TICK, 0, 0}, -1, "d0"},
	WRITE_REG(USER, SEND | GET | 1), WRITE_REG(DLEN, 6), START, END(48),
	WRITE_REG(USER, GET), WRITE_REG(CLOCK, 0x1000), WRITE_REG(GATE, 3), DATA(1), START, END(72),
	WRITE_REG(USER, 0x20001000), WRITE_REG(USER1, 4), START,
	{48, {TICK, 0, 0}, -1, "b0 b0 d0"}
};

static std_bool running(const void *context, const PartEvent *event, uint64 time)
{
	const F *f = context;

	(void)event;
	return f->due > time && f->bus.chip[0].selected;
}

static std_bool waiting(const void *context, const PartEvent *event, uint64 time)
{
	const F *f = context;

	(void)event;
	(void)time;
	return f->held;
}

static std_bool kept_open(const void *context, const PartEvent *event, uint64 time)
{
	const F *f = context;

	(void)event;
	(void)time;
	return !f->due && (f->reg[MISC] & KEEP) && f->bus.chip[0].items && f->bus.chip[0].selected;
}

static std_bool high(const void *context, const PartEvent *event, uint64 time)
{
	const F *f = context;

	(void)event;
	(void)time;
	return f->irq;
}

static std_bool unread(const void *context, const PartEvent *event, uint64 time)
{
	const F *f = context;

	(void)time;
	return event->op == TICK && (f->reg[RAW] & DONE) && (f->reg[USER] & GET) && f->reg[W];
}

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool low(const void *context)
{
	return !((const F *)context)->irq;
}

static std_bool timed(const void *context)
{
	return ((const F *)context)->due != 0;
}

static std_bool idle(const void *context)
{
	const F *f = context;

	return !f->bus.chip[0].gpio && !f->bus.chip[0].selected;
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 2, 5, 32, 100, 1000, 5000};
	static const char *const each[] = {"kept", "w", "chips.selected", "selected", "open", NULL};
	static const char *const checks[] = {
		"chip_count", "frame_items", "completed", "completion_time", SPI_BUS_AT_REST, NULL
	};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01 C3", C3, f01[C3]), PART_SCRIPT("F01 S3", S3, f01[S3]),
		PART_SCRIPT("F02 C3", C3, f02[C3]), PART_SCRIPT("F02 S3", S3, f02[S3]),
		PART_SCRIPT("F03", C3, f03), PART_SCRIPT("F04", C3, f04),
		PART_SCRIPT("F05", C3, f05), PART_SCRIPT("F05 S3", S3, f05_s3),
		PART_SCRIPT("F06", C3, f06), PART_SCRIPT("F07", C3, f07), PART_SCRIPT("F07 S3", S3, f07_s3),
		PART_SCRIPT("F08 C3", C3, f08[C3]), PART_SCRIPT("F08 S3", S3, f08[S3]),
		PART_SCRIPT("F08 GPIO", GPIO, f08_gpio), PART_SCRIPT("F09", C3, f09),
		PART_SCRIPT("F10", C3, f10), PART_SCRIPT("F11", C3, f11), PART_SCRIPT("F11 no IRQ", NO_IRQ, f11),
		PART_SCRIPT("F12", C3, f12), PART_SCRIPT("F12 S3", S3, f12_s3),
		PART_SCRIPT("F13", C3, f13), PART_SCRIPT("F13 missing", NO_DMA, f13_missing),
		PART_SLOW_SCRIPT("F13 long C3", C3, f13_long), PART_SLOW_SCRIPT("F13 long S3", S3, f13_long),
		PART_SCRIPT("Partial bytes", C3, partial)
	};
	static const PartMoment moments[] = {
		{"Transaction under way", running}, {"Waiting for the clock", waiting}, {"Frame kept open", kept_open},
		{"Interrupt high", high}, {"Result unread", unread}
	};
	static const PartBad bad[] = {
		{"C01", "kept[0]", USR, always}, {"C01", "w[0]", 256, always},
		{"C01", "raw", 0x200000, always}, {"C02", "irq", 1, low},
		{"C03", "held", 1, timed}, {"C04", "chips.selected[0]", 1, idle}
	};
	static const PartNeedless needless[] = {
		SPI_BUS_NEEDLESS,
		{"limit kept", "register fields bound all array indices"},
		{"limit raw", "only interrupt bits are tested"}, {"limit ena", "only interrupt bits are tested"},
		{"refuse reserved SPI register bits", "reserved bits affect only readback"},
		{"refuse SPI interrupt disagrees with status", "the line would disagree with the controller"},
		{"refuse SPI transaction both held and running", "a clock write could restart the transfer"}
	};
	const PartCheck check = {
		.name = "esp32-spi", .state = model(C3)->state, .configs = CONFIGURATIONS,
		.open = open_world, .close = close_world, .instance = instance, .model = apply, .carry = carry,
		.formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .checks = checks, .needless = needless, .needless_count = PART_COUNT(needless),
		.runs = 20, .steps = 150
	};

	TEST_CHECK(model(C3)->state->fields == model(S3)->state->fields);
	fill_scripts(C3);
	fill_scripts(S3);
	return part_check_main(&check, argc, argv);
}
