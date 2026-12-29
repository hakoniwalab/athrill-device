/* am1808-spi.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

#undef L
#define L(id) ((void)0)		/* the lines of the bus are those of spi-bus.md */
#include "spi_bus_formula.h"
#undef L
#define L(id) part_line(LINE_##id)

enum { TICK, READ, WRITE, READ_HALF, WRITE_HALF, READ_BYTE, WRITE_BYTE, RESET, PIN, SERVICE };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128, N9 = 256 };
enum {
	GCR0, GCR1, INT, LVL, FLG, FUN, DIR, DIN, OUT, SET, CLR, DAT0 = 14, DAT1, BUF, EMU, DELAY, DEF, FMT, VEC = 25, WORDS
};
enum {
	ENABLE = 1 << 24, LOOP = 1 << 16, DOWN = 1 << 8, MASTER = 3, DMA = 1 << 16, TX = 0x200, RX = 0x100, OVR = 0x40,
	ERR = 0x1f, HOLD = 1 << 28, WDEL = 1 << 26, LSB = 1 << 20, NO_TIMERS = 1 << 18
};
enum { NORMAL, SIX, GPIO, THIRDS };
enum { IDLE, SHIFT, HOLDING, GAP };

typedef struct {
	uint64 spi_hz, machine_hz, base;
	std_bool gpio;
	unsigned lines;		/* chip selects of its own */
} P;

static P parameters(unsigned config)
{
	return (P){config == THIRDS ? 3 : 1, config == THIRDS ? 2 : 1, config == SIX ? 0x01c41000 : 0x01f0e000,
		config == GPIO, config == SIX ? 0x3f : 0xff};
}

static unsigned size_of(unsigned op)
{
	return op == READ_BYTE || op == WRITE_BYTE ? 1 : op == READ_HALF || op == WRITE_HALF ? 2 : 4;
}

/* The controller, two chips, and a DMA that has so many words to move. It answers a request at once. */

typedef struct {
	P p;
	void *host;
	AthrillDeviceNode node;
	uint64 clock;
	unsigned words;
	AthrillDeviceGpioEdge edge[2];
	void *edge_context[2];
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_spi_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.machine_hz; }

static void stable_read(void *context)
{
	(void)context;
	part_output('e', 1);
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = world_of(context)->p.base;
	*size = 0x1000;
	return index ? -1 : 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (index || strcmp(name, "clock-frequency")) {
		return -1;
	}
	*value = (uint32)w->p.spi_hz;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)world_of(context);
	(void)name;
	line->value = 56;
	return index ? -1 : 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	(void)line;
	part_output('i', level != 0);
	return 0;
}

static void chip_select(void *instance, std_bool selected)
{
	spi_bus_told(selected ? 's' : 'd', *(const unsigned *)instance, 0);
}

static uint8 exchange_byte(void *instance, uint8 byte)
{
	unsigned number = *(const unsigned *)instance;
	spi_bus_told('b', number, byte);
	return spi_bus_reply(number, byte);
}

static sint32 get_chip(void *context, uint32 number, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const unsigned numbers[] = {0, 1};
	static const AthrillDeviceSpiPeripheralOps chip = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), chip_select, exchange_byte
	};
	(void)world_of(context);
	if (number > 1) {
		return -1;
	}
	*ops = &chip;
	*instance = (void *)&numbers[number];
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 number, AthrillDeviceGpioLine *line)
{
	(void)name;
	line->value = number;
	return world_of(context)->p.gpio ? 0 : -1;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	World *w = world_of(context);
	w->edge[line.value] = edge;
	w->edge_context[line.value] = instance;
	return 0;
}

static uint64 port(World *w, const PartEvent *e)
{
	uint64 value = 0;
	unsigned size = size_of(e->op);
	if (e->op == READ || e->op == READ_HALF || e->op == READ_BYTE) {
		return model->mmio->read(w->host, w->p.base + e->a, size, &value) ? (uint64)-1 : value;
	}
	return (uint64)(int64_t)model->mmio->write(w->host, w->p.base + e->a, size, e->b);
}

/* What the DMA does at the rising edge. The falling edge follows. */
static std_bool dma_word(unsigned *words, std_bool transmit, PartEvent *e)
{
	if (transmit && *words) {
		--*words;
		*e = (PartEvent){WRITE_HALF, 4 * DAT1, 0x3030 + *words};
		return TRUE;
	}
	*e = (PartEvent){READ_HALF, 4 * BUF, 0};
	return !transmit && *words;
}

static sint32 dma_request(void *context, const char *name, std_bool high)
{
	World *w = world_of(context);
	std_bool transmit = name[0] == 't';
	PartEvent e;
	part_output(transmit ? 't' : 'r', high != 0);
	if (high && dma_word(&w->words, transmit, &e)) {
		part_output('v', port(w, &e));
	}
	return 0;
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = frequency, .irq_set = irq_set, .stable_read = stable_read
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_spi_peripheral = get_chip,
		.get_gpio = get_gpio, .watch_gpio = watch_gpio, .dma_request = dma_request, .request_tick = request_tick
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->node = (AthrillDeviceNode){ .path = "/spi", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->host) || model->connect(w->host, &connect) || model->reset(w->host)) {
		part_fail("the model does not start");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->host);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->host; }

static void carry(void *from, void *to)
{
	((World *)to)->clock = ((World *)from)->clock;
	((World *)to)->words = ((World *)from)->words;
}

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	w->clock = T;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		model->tick(w->host, T, &result);
		PART_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE, "D08");
		return result.next_event_interval;
	}
	case RESET: return (uint64)(int64_t)model->reset(w->host);
	case PIN:
		if (w->edge[e->a]) {
			w->edge[e->a](w->edge_context[e->a], e->b != 0);
		}
		return 0;
	case SERVICE: w->words = (unsigned)e->a; return 0;
	default: return port(w, e);
	}
}

/* F, line by line */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(I01) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(B01) X(B02) X(B03) X(B04) X(M01) X(M02) X(E01) \
	X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(A01) X(A02) X(A03) X(R01) X(R02) \
	X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) X(Q08) X(Q09)
PART_LINES(LINES);

typedef struct {
	P p;
	BusF bus;
	unsigned known, words, phase, sent;
	uint32 r[WORDS], run, form, queued, reply;
	uint16 front, back;
	uint8 levels;
	std_bool waiting, back_full, irq, active[2], again[2];
	uint64 due, rest, T;
} F;

static void write_word(F *f, unsigned r, uint32 bits, uint32 v, std_bool data);
static uint32 read_word(F *f, unsigned r, std_bool data);

static unsigned scs(const F *f) { return f->known & N6 ? 0xff : f->p.lines; }
static unsigned pins(const F *f) { return 0xf00 | scs(f); }
static std_bool on(const F *f) { return (f->r[GCR1] & (ENABLE | DOWN | MASTER)) == (ENABLE | MASTER); }

static void irq(F *f)
{
	std_bool line = (f->r[FLG] & f->r[INT] & f->r[LVL]) != 0;
	if (line != f->irq) {
		L(I01);
		f->irq = line;
		part_output('i', line);
	}
}

/* M: one pulse, and one more if it was asked for meanwhile */
static void request(F *f, std_bool transmit)
{
	if (!on(f) || !(f->r[INT] & DMA)) {
		return;
	}
	L(M01);
	if (f->active[transmit]) {
		L(M02);
		f->again[transmit] = TRUE;
		return;
	}
	f->active[transmit] = TRUE;
	do {
		PartEvent e;
		f->again[transmit] = FALSE;
		part_output(transmit ? 't' : 'r', 1);
		if (dma_word(&f->words, transmit, &e)) {
			uint64 v = 0;
			if (transmit) {
				write_word(f, DAT1, (uint32)e.b, (f->r[DAT1] & 0xffff0000) | (uint32)e.b, TRUE);
				irq(f);
			} else {
				v = read_word(f, BUF, TRUE) & 0xffff;
				irq(f);
			}
			part_output('v', v);
		}
		part_output(transmit ? 't' : 'r', 0);
	} while (f->again[transmit]);
	f->active[transmit] = FALSE;
}

static void levels(F *f, uint32 value)
{
	L(E01);
	f->levels = (uint8)value;
	spi_bus_f_select(&f->bus, f->levels | ~f->r[FUN]);
}

static void stop(F *f)
{
	L(Z02);
	f->phase = IDLE;
	f->waiting = f->back_full = FALSE;
	f->front = f->back = 0;
	f->run = 0;
	f->r[DAT1] &= 0xffff0000;
	f->r[FLG] = 0;
	levels(f, f->r[DEF]);
	irq(f);
	part_wake();
}

static void reset(F *f)
{
	L(Z01);
	memset(f->r, 0, sizeof(f->r));
	f->r[DEF] = scs(f);
	stop(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters(config);
	f->bus.count = 2;
	f->bus.chip[1].number = 1;
	f->bus.chip[0].gpio = f->bus.chip[1].gpio = f->p.gpio;
	f->known = config == SIX ? N6 : 0;	/* the saved pins are the code's */
	reset(f);
	f->known = 0;
}

static void schedule(F *f, uint64 t, unsigned cycles)
{
	L(B03);
	uint64 parts = cycles * f->p.machine_hz + f->rest;
	f->due = t + parts / f->p.spi_hz;
	f->rest = parts % f->p.spi_hz;
	part_wake();
}

/* The bits of the wire that make byte i as the bus has it: the upper one is the shorter */
static unsigned piece(const F *f, unsigned i)
{
	unsigned n = f->form & 31;
	if (f->known & N9) {
		return n;
	}
	if (n <= 8) {
		return n;
	}
	return (i == 0) == ((f->form & LSB) != 0) ? 8 : n - 8;
}

static void begin(F *f, uint64 t)
{
	L(B01);
	std_bool held = (f->run & HOLD) != 0;
	f->run = f->queued;
	f->waiting = FALSE;
	f->form = f->r[FMT + (f->run >> 24 & 3)];
	f->reply = f->sent = 0;
	f->phase = SHIFT;
	unsigned setup = 0;
	uint8 to = (uint8)(f->run >> 16);
	if (!(f->r[GCR1] & LOOP)) {
		L(B02);
		unsigned c2t = f->r[DELAY] >> 24;
		if (c2t && ((to ^ f->levels) & f->r[FUN] & 255) && !(f->form & NO_TIMERS) && (!held || (f->known & N8))) {
			setup = c2t + 2;
		}
		levels(f, to);
	}
	schedule(f, t, setup + piece(f, 0) * ((f->form >> 8 & 255) + 1));
	L(B04);
	f->r[FLG] |= TX;
	irq(f);
	request(f, TRUE);
}

static void transmit(F *f)
{
	uint32 word = f->r[DAT1];
	if (!on(f) || f->waiting) {
		L(W03);
		return;
	}
	unsigned n = f->r[FMT + (word >> 24 & 3)] & 31;
	if (n < 2 || n > 16) {
		L(W04);
		f->r[FLG] |= 1;
		return;
	}
	L(W05);
	f->r[FLG] &= ~TX;
	f->queued = word;
	f->waiting = TRUE;
	if (f->phase == IDLE) {
		f->rest = f->p.spi_hz - 1;
		begin(f, f->T);
	}
}

static void take(F *f, uint16 word)
{
	if (!(f->r[FLG] & RX)) {
		L(A01);
		f->front = word;
		f->r[FLG] |= RX;
		request(f, FALSE);
	} else {
		L(A02);
		if (f->back_full) {
			L(A03);
			f->r[FLG] |= OVR;
		}
		f->back = word;
		f->back_full = TRUE;
	}
	irq(f);
}

static void make_room(F *f)
{
	L(R01);
	f->r[FLG] &= ~RX;
	if (f->back_full) {
		L(R02);
		f->back_full = FALSE;
		take(f, f->back);
	}
	irq(f);
}

static void byte(F *f, unsigned i, uint64 t)
{
	L(D02);
	unsigned n = f->form & 31, shift = n > 8 && !(f->form & LSB) ? 8 - 8 * i : 8 * i;
	uint32 data = f->run & ((1U << n) - 1);
	if (f->r[GCR1] & LOOP) {
		f->reply |= data & (255U << shift);
	} else {
		f->reply |= (uint32)spi_bus_f_exchange(&f->bus, (uint8)(data >> shift), t) << shift;
	}
}

static void release(F *f)
{
	if (!(f->run & HOLD)) {
		L(D05);
		levels(f, f->r[DEF]);
	}
}

static void next(F *f, uint64 t)
{
	L(D07);
	f->phase = IDLE;
	if (f->waiting) {
		begin(f, t);
	}
}

static void step(F *f, uint64 t)
{
	unsigned n = f->form & 31, bytes = (n + 7) / 8;
	std_bool wdel = (f->run & WDEL) != 0, bounded = !(f->run & HOLD);
	unsigned gap = wdel ? (f->form >> 24) + 2 : 0;
	std_bool low = (f->r[FUN] & ~(uint32)f->levels & 255) != 0;
	if (f->phase == SHIFT) {
		L(D01);
		if (f->known & N9) {
			while (f->sent < bytes) {
				byte(f, f->sent++, t);
			}
		} else {
			byte(f, f->sent++, t);
			if (f->sent < bytes) {
				schedule(f, t, piece(f, f->sent) * ((f->form >> 8 & 255) + 1));
				return;
			}
		}
		L(D03);
		unsigned hold = f->r[DELAY] >> 16 & 255;
		hold = hold && bounded && low && !(f->form & NO_TIMERS) ? hold + 1 : 0;
		if (f->known & N7) {
			hold += gap;
		}
		if (hold) {
			schedule(f, t, hold);
		}
		take(f, (uint16)(f->reply & ((1U << n) - 1)));
		if (hold) {
			f->phase = HOLDING;
			return;
		}
	}
	if (f->phase != GAP) {
		L(D04);
		release(f);
		if (!(f->known & N7) && !wdel && bounded && low) {
			gap = 2;
		}
		if (!(f->known & N7) && gap) {
			L(D06);
			f->phase = GAP;
			schedule(f, t, gap);
			return;
		}
	}
	next(f, t);
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->phase == IDLE ? PART_NO_CLOCK : f->due;
}

static uint32 view(const F *f)
{
	return (f->r[OUT] & f->r[DIR] & ~f->r[FUN]) | (f->levels & f->r[FUN] & 255);
}

static uint32 vector(F *f)
{
	uint32 pending = f->r[FLG] & f->r[INT] & f->r[LVL];
	L(Q08);
	if (pending & ERR) {
		if (f->known & N4) {
			f->r[FLG] &= ~ERR;
		}
		return 0x22;
	}
	if ((pending & OVR) && !((f->known & N3) && (pending & RX))) {
		L(Q09);
		f->r[FLG] &= ~OVR;
		return 0x26;
	}
	if (pending & RX) {
		make_room(f);
		return 0x24;
	}
	return pending & TX ? 0x28 : 0;
}

static uint32 read_word(F *f, unsigned r, std_bool data)
{
	uint32 v;
	switch (r) {
	case DIN: case SET: case CLR: L(Q02); return view(f);
	case DAT0: L(Q03); return f->r[DAT1] & 0xffff;
	case BUF:
		L(Q04);
		v = f->front | (f->r[FLG] & RX ? 0 : 1U << 31) | (f->r[FLG] & OVR ? 1U << 30 : 0) | (uint32)f->waiting << 29;
		if (data && (f->r[FLG] & RX)) {
			L(Q05);
			make_room(f);
		}
		return v;
	case EMU: L(Q06); return f->front;
	case VEC: return vector(f);
	default: L(Q01); return r < WORDS ? f->r[r] : 0;
	}
}

static void write_word(F *f, unsigned r, uint32 bits, uint32 v, std_bool data)
{
	uint32 mine = f->known & N5 ? 0xfff : f->r[DIR] & ~f->r[FUN] & pins(f);
	switch (r) {
	case GCR1:
		L(V01);
		f->r[r] = v & 0x1010103;
		if (!(v & ENABLE) || ((f->known & N2) && !on(f))) {
			stop(f);
		}
		break;
	case INT: {
		L(V02);
		std_bool rises = (v & ~f->r[r] & DMA) != 0;
		f->r[r] = v & 0x101035f;
		if (rises && !f->waiting) {
			request(f, TRUE);
		}
		break;
	}
	case LVL: L(V03); f->r[r] = v & 0x35f; break;
	case FLG:
		L(V04);
		f->r[r] &= ~(bits & (ERR | OVR));
		if (bits & RX) {
			make_room(f);
		}
		break;
	case FUN:
		L(V05);
		f->r[r] = v & pins(f);
		levels(f, f->levels);
		break;
	case DIR: case OUT: L(V06); f->r[r] = v & pins(f); break;
	case SET: L(V07); f->r[OUT] |= bits & mine; break;
	case CLR: L(V07); f->r[OUT] &= ~(bits & mine); break;
	case DELAY: L(V08); f->r[r] = v; break;
	case DEF:
		L(V09);
		f->r[r] = v & scs(f);
		if (f->phase == IDLE && !(f->run & HOLD)) {
			levels(f, f->r[r]);
		}
		break;
	case DAT0: case DAT1:
		L(W01);
		if (r == DAT0) {
			v = (f->r[DAT1] & 0xffff0000) | (v & 0xffff);
		}
		f->r[DAT1] = v & (0x17000000 | scs(f) << 16 | 0xffff);
		if (!(f->r[GCR1] & ENABLE) && !(f->known & N1)) {
			f->r[DAT1] &= 0xffff0000;
		}
		if (data) {
			L(W02);
			transmit(f);
		}
		break;
	default:
		if (r >= FMT && r < FMT + 4) {
			L(V10);
			f->r[r] = v & 0x3ff7ff1f;
		}
		break;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->T = T;
	switch (e->op) {
	case TICK:
		while (due(f) <= T) {
			step(f, f->due);
		}
		L(D08);
		return due(f) == PART_NO_CLOCK ? PART_NO_CLOCK : f->due - T;
	case RESET: reset(f); return 0;
	case PIN:
		if (f->p.gpio) {
			spi_bus_f_edge(&f->bus, (unsigned)e->a, e->b != 0);
		}
		return 0;
	case SERVICE: f->words = (unsigned)e->a; return 0;
	}
	unsigned size = size_of(e->op), r = (unsigned)e->a / 4, lane = e->a % 4, shift = 8 * lane;
	uint32 mask = UINT32_MAX >> (32 - size * 8);
	if (e->a >= 0x1000 || lane + size > 4) {
		return (uint64)-1;
	}
	if (e->op == READ || e->op == READ_HALF || e->op == READ_BYTE) {
		std_bool empty = r == BUF && !(f->r[FLG] & RX);
		uint32 v = read_word(f, r, lane < 2) >> shift & mask;
		irq(f);
		if (empty) {
			L(Q07);
			part_output('e', 1);
		}
		return v;
	}
	uint32 bits = ((uint32)e->b & mask) << shift;
	if (r == GCR0) {
		L(Z03);
		if ((bits | (f->r[GCR0] & ~(mask << shift))) & 1) {
			f->r[GCR0] = 1;
		} else {
			reset(f);
		}
	} else if (f->r[GCR0] && r < WORDS) {
		uint32 old = r == DAT0 ? f->r[DAT1] : f->r[r];
		write_word(f, r, bits, (old & ~(mask << shift)) | bits, lane < 2);
		irq(f);
	} else {
		L(Z04);
	}
	return 0;
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	std_bool busy = V("busy") != 0, releasing = V("releasing") != 0, full = V("full") != 0;
	uint64 flags = V("registers[4]");
	PART_CHECK((V("registers[1]") & (ENABLE | DOWN | MASTER)) == (ENABLE | MASTER) || (!busy && !releasing && !full), "C01");
	PART_CHECK(!V("backup_full") || (flags & RX), "C02");
	PART_CHECK(!full || (!(flags & TX) && (busy || releasing)), "C03");
	PART_CHECK(!busy || full || (flags & TX), "C03");
	PART_CHECK(!(busy && releasing), "C04");
	PART_CHECK((!busy && !releasing) || (V("due") >= T && V("rest") < f->p.spi_hz), "C05");
	PART_CHECK(!(flags & ~0x35fU) && V("registers[19]") <= 255 && !(V("registers[1]") & ~0x1010103U), "C06");
	PART_CHECK(V("irq_level") == ((flags & V("registers[2]") & V("registers[3]")) != 0), "C07");
	PART_CHECK(f->p.gpio || V("chips.selected") == !((V("selects") | ~V("registers[5]")) & 1), "C08");
#undef V
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
#define MEANT(name, when, value) do { if (when) { part_x(to, name, value); } else { part_x_any(to, name); } } while (0)
	MEANT("due", f->phase != IDLE, f->due);
	MEANT("rest", f->phase != IDLE, f->rest);
	for (unsigned i = 0; i < WORDS; i++) {
		part_x(to, "registers", f->r[i]);
	}
	part_x(to, "shift", f->run);
	MEANT("format", f->phase == SHIFT, f->form);
	MEANT("queued", f->waiting, f->queued);
	part_x(to, "receive", f->front);
	MEANT("backup", f->back_full, f->back);
	part_x(to, "selects", f->levels);
	part_x(to, "busy", f->phase == SHIFT);
	part_x(to, "full", f->waiting);
	part_x(to, "backup_full", f->back_full);
	part_x(to, "irq_level", f->irq);
	part_x(to, "releasing", f->phase == HOLDING);
	spi_bus_f_x(&f->bus, to);
}

/* The tests. b is chip << 8 | byte; chip 0 answers byte ^ a5, chip 1 byte ^ 5a. */
#define W(r, v) {0, {WRITE, 4 * (r), v}, 0, ""}
#define O(r, v, out) {0, {WRITE, 4 * (r), v}, 0, out}
#define R(r, v) {0, {READ, 4 * (r), 0}, v, ""}
#define A(r, v, out) {0, {READ, 4 * (r), 0}, v, out}
#define T(wait, next, out) {wait, {TICK, 0, 0}, next, out}
#define NO PART_NO_CLOCK
#define EMPTY(v) {0, {READ, 4 * BUF, 0}, 0x80000000 | (v), "e1"}
#define FORMAT(n, more) W(FMT, 0x300 | (n) | (more))
#define UP W(GCR1, ENABLE | MASTER)
#define PINS W(FUN, 0xe01)
#define BOTH W(FUN, 0xe03)
#define OPEN(n) W(GCR0, 1), PINS, FORMAT(n, 0), UP
#define CTRL(cs) ((cs) << 16)
#define C0 CTRL(0xfe)
#define C1 CTRL(0xfd)
#define ALL(bits) W(INT, bits), W(LVL, (bits) & 0x35f)

static const PartStep f01[] = {W(DELAY, 5), R(DELAY, 0), W(GCR0, 1), W(DAT1, C0 | 0x1234), R(DAT1, C0), EMPTY(0), R(FLG, 0),
	R(DEF, 0xff), {0, {WRITE_BYTE, 1, 1}, 0, ""}, R(GCR0, 1), W(GCR0, 0), R(DAT1, 0)};
static const PartStep f02[] = {OPEN(8), W(FMT + 2, 0x310), {0, {WRITE_HALF, 4 * DAT1 + 2, 0x2fe}, 0, ""}, T(5, NO, ""),
	O(DAT0, 0x1234, "s0"), T(32, 32, "b18"), T(32, 2, "b52 d0"), T(2, NO, ""), A(BUF, 0xb791, ""), EMPTY(0xb791)};
static const PartStep f03[] = {W(GCR0, 1), W(FUN, 1), W(DIR, 2), W(SET, 7), R(OUT, 2), R(DIN, 3), W(CLR, 2), R(OUT, 0), R(CLR, 1),
	W(OUT, 0xfff), R(OUT, 0xfff), R(SET, 3), W(CLR, 7), R(OUT, 0xffd)};
static const PartStep f04[] = {W(GCR0, 1), FORMAT(16, 0), UP, {0, {PIN, 0, 0}, 0, "s0"}, W(DAT0, 0x1234), T(32, 32, "b18"),
	{8, {PIN, 1, 0}, 0, "s1"}, {0, {PIN, 0, 1}, 0, "d0"}, T(24, NO, "b308"), R(BUF, 0xb76e), W(DAT0, 0x5678), W(GCR0, 0),
	{0, {PIN, 1, 1}, 0, "d1"}};
static const PartStep f05[] = {OPEN(8), O(DAT1, C0 | 0x12, "s0"), R(FLG, TX), W(DAT0, 0x34), R(FLG, 0), W(DAT0, 0x56), R(DAT0, 0x56),
	{0, {READ_HALF, 4 * BUF + 2, 0}, 0xa000, "e1"}, T(32, 2, "b18 d0"), T(2, 32, "s0"), R(FLG, TX | RX), T(32, 2, "b52 d0"),
	R(BUF, 0xb7), T(2, NO, ""), R(BUF, 0x91)};
static const PartStep f06[] = {OPEN(8), {0, {SERVICE, 0, 0}, 0, ""}, O(INT, DMA, "t1 t0"), O(DAT1, C0 | 1, "s0 t1 t0"), W(DAT0, 2),
	T(32, 2, "b1 r1 r0 d0"), T(2, 32, "s0 t1 t0"), T(32, 2, "b2 d0"), R(EMU, 0xa4), A(BUF, 0xa4, "r1 r0"), R(BUF, 0xa7), T(2, NO, ""),
	EMPTY(0xa7)};
static const PartStep f07[] = {OPEN(8), O(DAT1, C0 | HOLD | 1, "s0"), W(DAT0, 2), T(32, 32, "b1"), W(DAT0, 3), T(32, 32, "b2"),
	T(32, NO, "b3"), R(BUF, 0x400000a4), R(BUF, 0x400000a6), R(FLG, TX | OVR), W(FLG, OVR), EMPTY(0xa6), R(FLG, TX)};
static const PartStep f08[] = {OPEN(8), O(DAT1, C0 | HOLD | 1, "s0"), W(DAT0, 2), T(32, 32, "b1"), T(32, NO, "b2"), W(FLG, RX),
	R(BUF, 0xa7), W(FLG, RX), EMPTY(0xa7)};
static const PartStep f09[] = {OPEN(8), W(FMT + 1, 1), O(DAT1, C0 | HOLD | 1, "s0"), W(DAT0, 2), T(32, 32, "b1"), W(DAT0, 3),
	T(32, 32, "b2"), T(32, NO, "b3"), W(DAT1, C0 | HOLD | 1 << 24), R(FLG, TX | RX | OVR | 1), W(INT, 0x35f), O(LVL, 0x35f, "i1"),
	R(VEC, 0x22), R(VEC, 0x22), W(FLG, 0x1f), R(VEC, 0x26), R(VEC, 0x24), R(VEC, 0x24), R(VEC, 0x28), R(VEC, 0x28),
	O(LVL, 0x15f, "i0"), R(VEC, 0)};
static const PartStep f10[] = {W(GCR0, 1), PINS, FORMAT(5, 0), W(GCR1, ENABLE | LOOP | MASTER), W(DAT1, C0 | 0xffed), T(20, NO, ""),
	R(BUF, 13), R(DAT0, 0xffed), FORMAT(12, LSB), W(DAT0, 0xabcd), T(32, 16, ""), T(16, NO, ""), R(BUF, 0xbcd)};
static const PartStep f11[] = {OPEN(8), W(DELAY, 6 << 24 | 3 << 16), FORMAT(8, 4 << 24), O(DAT1, C0 | HOLD | WDEL | 1, "s0"),
	W(DAT1, C0 | WDEL | 2), T(40, 6, "b1"), T(6, 32, ""), T(32, 4, "b2"), T(4, 6, "d0"), T(6, NO, "")};
static const PartStep f12[] = {OPEN(8), W(DELAY, 6 << 24 | 3 << 16), FORMAT(8, NO_TIMERS), O(DAT1, C0 | 1, "s0"),
	T(32, 2, "b1 d0"), T(2, NO, "")};
static const PartStep f13[] = {OPEN(8), O(DAT1, C0 | HOLD | 1, "s0"), T(32, NO, "b1"), W(DEF, 0xfe), O(GCR1, 0, ""), R(DAT1, C0 | HOLD),
	O(DEF, 0xff, "d0"), O(DEF, 0xfe, "s0"), R(FMT, 0x308), O(FUN, 0, "d0")};
static const PartStep f14[] = {OPEN(8), W(INT, RX), O(DAT1, C0 | 1, "s0"), T(32, 2, "b1 d0"), O(LVL, RX, "i1"),
	{0, {READ_BYTE, 4 * BUF + 1, 0}, 0, "i0"}, W(FMT, 1), W(DAT0, 7), R(FLG, TX | 1), {0, {READ, 4 * 24, 0}, 0, ""},
	{0, {READ, 0x68, 0}, 0, ""}, W(0x68 / 4, 1), {0, {READ, 0x1000, 0}, -1, ""}, {0, {WRITE_HALF, 3, 0}, -1, ""}};
static const PartStep f15[] = {OPEN(8), {0, {SERVICE, 2, 0}, 0, ""}, O(DAT1, C0 | HOLD, "s0"), T(32, NO, "b0"), R(BUF, 0xa5),
	O(INT, DMA, "t1 v0 t0 t1 v0 t0"), T(32, 32, "b49 r1 r0 t1 t0"), T(32, NO, "b48")};
static const PartStep f16[] = {OPEN(8), O(DAT1, C0 | HOLD | 1, "s0"), W(DAT0, 2), T(32, 32, "b1"), T(32, NO, "b2"),
	W(DAT1, C0 | HOLD | 3), T(32, NO, "b3"), O(DAT1, C0 | 4, ""), T(32, 2, "b4 d0")};
static const PartStep f17[] = {W(GCR0, 1), PINS, FORMAT(12, LSB), UP, O(DAT1, C0 | 0xabcd, "s0"), T(32, 16, "b205"), T(16, 2, "b11 d0"),
	R(BUF, 0xe68), T(2, NO, ""), FORMAT(12, 0), O(DAT0, 0xabcd, "s0"), T(16, 32, "b11"), T(32, 2, "b205 d0")};
static const PartStep f18[] = {OPEN(8), O(DAT1, C0 | 1, "s0"), T(32, 2, "b1 d0"), T(2, NO, ""), W(GCR1, ENABLE | DOWN | MASTER),
	W(DAT0, 5), T(40, NO, ""), UP, R(BUF, 0xa4), R(DAT0, 5)};
static const PartStep f19[] = {W(GCR0, 1), W(FUN, 0xfff), W(DIR, 0xfff), W(OUT, 0xfff), W(DEF, 0xff), W(DAT1, 0xff << 16),
	R(FUN, 0xf3f), R(DIR, 0xf3f), R(OUT, 0xf3f), R(DEF, 0x3f), R(DAT1, 0x3f << 16)};
static const PartStep f20[] = {W(GCR0, 1), BOTH, FORMAT(8, 0), W(DELAY, 6 << 24), UP, O(DAT1, C0 | HOLD | 1, "s0"), W(DAT1, C1 | 2),
	T(40, 32, "b1 d0 s1"), T(32, 2, "b258 d1"), T(2, NO, "")};
static const PartStep f21[] = {OPEN(8), O(DAT1, C0 | HOLD | 1, "s0"), W(DAT0, 2), T(22, 21, "b1"), W(DAT0, 3), T(21, 21, "b2"), W(DAT0, 4),
	T(21, 22, "b3"), T(22, NO, "b4")};
static const PartStep f22[] = {OPEN(16), O(DAT1, C0 | 0x1234, "s0"), W(FMT, 0x308), W(DAT0, 0x56), W(DAT1, C1 | 0x78), T(32, 32, "b18"),
	T(32, 2, "b52 d0"), T(2, 32, "s0"), T(32, 2, "b86 d0"), R(DAT1, C1 | 0x78)};
static const PartStep f23[] = {OPEN(8), O(DAT1, C0 | HOLD | 1, "s0"), T(32, NO, "b1"), {0, {WRITE_HALF, 4 * DAT1 + 2, 0xff}, 0, ""},
	W(DEF, 0xfe), W(DEF, 0xff), O(DAT0, 2, "d0"), T(32, NO, ""), R(BUF, 0xa4), R(BUF, 0xff)};
static const PartStep f24[] = {OPEN(8), W(DELAY, 200 << 16), O(DAT1, C0 | 1, "s0"), T(32, 201, "b1"), W(DELAY, 0), W(DAT0, 2),
	T(100, 101, ""), T(101, 2, "d0"), T(2, 32, "s0"), T(32, 2, "b2 d0")};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", NORMAL, f01), PART_SCRIPT("F02", NORMAL, f02), PART_SCRIPT("F03", NORMAL, f03),
	PART_SCRIPT("F04", GPIO, f04), PART_SCRIPT("F05", NORMAL, f05), PART_SCRIPT("F06", NORMAL, f06),
	PART_SCRIPT("F07", NORMAL, f07), PART_SCRIPT("F08", NORMAL, f08), PART_SCRIPT("F09", NORMAL, f09),
	PART_SCRIPT("F10", NORMAL, f10), PART_SCRIPT("F11", NORMAL, f11), PART_SCRIPT("F12", NORMAL, f12),
	PART_SCRIPT("F13", NORMAL, f13), PART_SCRIPT("F14", NORMAL, f14), PART_SCRIPT("F15", NORMAL, f15),
	PART_SCRIPT("F16", NORMAL, f16), PART_SCRIPT("F17", NORMAL, f17), PART_SCRIPT("F18", NORMAL, f18),
	PART_SCRIPT("F19", SIX, f19), PART_SCRIPT("F20", NORMAL, f20), PART_SCRIPT("F21", THIRDS, f21),
	PART_SCRIPT("F22", NORMAL, f22), PART_SCRIPT("F23", NORMAL, f23), PART_SCRIPT("F24", NORMAL, f24)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->phase == SHIFT && f->waiting && (f->form & 31) == 16 && (f->r[FMT] & 31) == 8 && f->due > T)
AT(s02, f->waiting && (f->queued & 0xffff) != (f->r[DAT1] & 0xffff) && (f->queued ^ f->r[DAT1]) & 0xff0000)
AT(s03, f->phase == IDLE && (f->run & HOLD) && f->levels != f->r[DEF])
AT(s04, f->phase == HOLDING && f->waiting)
AT(s05, f->phase == HOLDING && f->due == T + 1)
AT(s06, f->back_full && (f->r[FLG] & RX) && !(f->r[FLG] & OVR))
AT(s07, (f->r[FLG] & OVR) && !(f->r[FLG] & RX))
AT(s08, on(f) && f->phase == IDLE && !(f->r[FLG] & TX) && !f->run)
AT(s09, f->p.spi_hz == 3 && f->phase == SHIFT && f->rest == 0)
AT(s10, f->p.spi_hz == 3 && f->phase == SHIFT && f->rest == 1)
AT(s11, f->p.gpio && f->bus.chip[1].selected && f->bus.chip[1].items)
AT(s12, f->phase == IDLE && (f->run & HOLD) && f->levels == f->r[DEF])
AT(s13, f->phase == SHIFT && (f->r[GCR1] & LOOP) && f->levels == 0xff)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09},
	{"S10", s10}, {"S11", s11}, {"S12", s12}, {"S13", s13}
};

#define ISSUE "hakoniwalab/athrill-device, not opened yet"
static const PartKnown known[] = {
	{"N1", ISSUE}, {"N2", ISSUE}, {"N3", ISSUE}, {"N4", ISSUE}, {"N5", ISSUE}, {"N6", ISSUE}, {"N7", ISSUE}, {"N8", ISSUE},
	{"N9", ISSUE}
};

static const PartNeedless needless[] = {SPI_BUS_NEEDLESS};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(off, !on(f))
WHEN(empty, !(f->r[FLG] & RX))
WHEN(shifting, f->phase == SHIFT && f->due > 5 && f->T > 5)
WHEN(waiting, f->waiting)
WHEN(quiet, !f->irq)
WHEN(native, !f->p.gpio && !f->bus.chip[0].selected)
static const PartBad bad[] = {
	{"C01", "busy", 1, off}, {"C02", "backup_full", 1, empty}, {"C03", "registers[4]", TX, waiting}, {"C04", "releasing", 1, shifting},
	{"C05", "due", 1, shifting}, {"C05", "rest", 3, shifting}, {"C06", "registers[4]", 0x400, always},
	{"C07", "irq_level", 1, quiet}, {"C08", "chips.selected", 1, native}
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 controls[] = {C0, C1, C0 | HOLD, C1 | HOLD, C0 | WDEL, CTRL(0xff), C0 | 1 << 24, C1 | HOLD | WDEL | 1 << 24,
		CTRL(0xfcU) | 2U << 24, C0 | 3U << 24};
	static const uint32 formats[] = {0x10, 0x310, 0x208, 5 | LSB | 0x100, 12 | 0x200, 16 | LSB | 0x3000300, 8 | NO_TIMERS | 0x200,
		0x5000308, 1, 9};
	static const unsigned reads[] = {GCR0, GCR1, INT, LVL, FLG, FUN, DIR, DIN, OUT, SET, CLR, DAT0, DAT1, EMU, DELAY, DEF, FMT, VEC, VEC,
		VEC, VEC, 11, 24};
	static const unsigned halves[] = {READ_HALF, READ_BYTE, WRITE_HALF, WRITE_BYTE};
	const F *f = context;
	unsigned k = part_random(random, 100), n = part_random(random, 256), m = part_random(random, 256);
	uint32 mode = ENABLE | MASTER | (n < 60 ? LOOP : 0);
	if (!f->r[GCR0]) {
		return (PartEvent){WRITE, 0, 1};
	}
	if (!on(f) && k < 60) {
		return (PartEvent){WRITE, 4 * GCR1, mode};
	}
	if (k < 26) {
		return (PartEvent){TICK, 0, 0};
	}
	if (k < 42) {
		return (PartEvent){WRITE, 4 * DAT1, PART_PICK(random, controls) | n << 8 | m};
	}
	if (k < 47) {
		return (PartEvent){WRITE, 4 * DAT0, n << 8 | m};
	}
	if (k < 57) {
		return (PartEvent){READ, 4 * BUF, 0};
	}
	if (k < 66) {
		return (PartEvent){READ, 4 * PART_PICK(random, reads), 0};
	}
	if (k < 70) {
		return (PartEvent){PART_PICK(random, halves), 4 * (n & 1 ? BUF : DAT1) + (m & 2), n << 8 | m};
	}
	if (k < 74) {
		return (PartEvent){WRITE, 4 * (FMT + (n & 3)), PART_PICK(random, formats)};
	}
	if (k < 77) {
		return (PartEvent){WRITE, 4 * DELAY, (n & 7) << 24 | (m & 7) << 16};
	}
	if (k < 80) {
		return (PartEvent){WRITE, 4 * (n & 1 ? FUN : n & 2 ? DIR : OUT), 0xe00 | m};
	}
	if (k < 82) {
		return (PartEvent){WRITE, 4 * (n & 1 ? SET : CLR), m};
	}
	if (k < 84) {
		return (PartEvent){WRITE, 4 * DEF, n & 1 ? 0xff : m};
	}
	if (k < 88) {
		return (PartEvent){WRITE, 4 * FLG, n | (m & 3) << 8};
	}
	if (k < 92) {
		return (PartEvent){WRITE, 4 * (n & 1 ? INT : LVL), (n & 2 ? DMA : 0) | (n & 4 ? 0x35f : m)};
	}
	if (k < 95) {
		return (PartEvent){SERVICE, n % 5, 0};
	}
	if (k < 98) {
		return (PartEvent){PIN, n & 1, m & 1};
	}
	if (k < 99) {
		return (PartEvent){WRITE, 4 * GCR1, n & 1 ? mode | DOWN : 0};
	}
	return n < 128 ? (PartEvent){RESET, 0, 0} : (PartEvent){WRITE, 0, 0};
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 2, 5, 16, 40, 64};
	static const PartStep begin_steps[] = {OPEN(8), W(FMT + 1, 0x3000210), W(DELAY, 3 << 24 | 2 << 16)};
	static const char *const each[] = {"registers", NULL};
	/* The registers without storage, and what only the bus's own owner reads */
	static const char *const checks[] = {"registers[7]", "registers[9]", "registers[10]", "registers[11]", "registers[12]",
		"registers[13]", "registers[14]", "registers[16]", "registers[17]", "registers[24]", "registers[25]", "chip_count",
		"frame_items", "completed", "completion_time", SPI_BUS_AT_REST, NULL};
	PartCheck check = {
		.name = "am1808-spi", .state = model->state, .configs = 4, .open = open_world, .close = close_world,
		.instance = instance, .model = apply, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin_steps, .begin_count = PART_COUNT(begin_steps), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .needless = needless, .needless_count = PART_COUNT(needless), .checks = checks, .runs = 40, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
