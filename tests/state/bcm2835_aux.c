/* docs/design/state/bcm2835-aux.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, INPUT, KEY, RESET };
enum { IRQ = 0, ENABLES = 4, IO = 0x40, IER = 0x44, IIR = 0x48, LCR = 0x4c, MCR = 0x50, LSR = 0x54, MSR = 0x58, SCRATCH = 0x5c, CNTL = 0x60, STAT = 0x64,
	BAUD = 0x68, END = 0x80 };
enum { RXON = 1, TXON = 2, DLAB = 0x80, DEPTH = 8 };
enum { N1 = 1, N2 = 2 };
#define BASE 0x3f215000U
#define UART_HZ 250000000U
#define LINE 29U

/* P: with a terminal that is asked for its keys, in clocks of 250 MHz. Without one, as an old target has none, in clocks of 1 GHz */
enum { TERMINAL, INPUT_ONLY, CONFIG_COUNT };
static const uint64 rates[CONFIG_COUNT] = {250000000U, 1000000000U};

/* What was typed into the terminal */
typedef struct {
	unsigned count;
	uint64 clock[32];
	uint8 byte[32];
} Typed;

static void type(Typed *q, uint8 byte, uint64 clock)
{
	if (q->count < PART_COUNT(q->byte)) {
		q->clock[q->count] = clock;
		q->byte[q->count++] = byte;
	}
}

static std_bool typed(Typed *q, uint64 since, uint8 *byte)
{
	while (q->count != 0U) {
		uint64 clock = q->clock[0];
		*byte = q->byte[0];
		q->count--;
		memmove(q->clock, q->clock + 1, sizeof(q->clock) - sizeof(q->clock[0]));
		memmove(q->byte, q->byte + 1, sizeof(q->byte) - 1U);
		if (clock >= since) {
			return TRUE;
		}
	}
	return FALSE;
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_aux_model;

typedef struct {
	void *uart;
	uint64 clock, rate;
	uint32 clock_frequency;
	Typed typed;
	AthrillDeviceTargetOps target;
	AthrillDeviceNode node;
	sint32 (*input)(void *, uint8);
} World;

static uint64 time_now(void *context) { part_touch(); return ((World *)context)->clock; }
static uint64 time_rate(void *context) { return ((World *)context)->rate; }

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_output(line.value == LINE ? 'i' : 'x', level);
	return 0;
}

static sint32 console_write(void *context, uint32 channel, uint8 byte)
{
	(void)context;
	part_output(channel == 0U ? 'c' : 'x', byte);
	return 0;
}

static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *byte)
{
	part_touch();
	return channel == 0U && typed(&((World *)context)->typed, since, byte);
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = END;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = ((World *)context)->clock_frequency;
	return index == 0U && strcmp(name, "clock-frequency") == 0 ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = LINE;
	return name == NULL && index == 0U ? 0 : -1;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*input)(void *, uint8), void *receiver)
{
	(void)receiver;
	((World *)context)->input = input;
	return channel == 0U ? 0 : -1;
}

static void wake(void *context)
{
	(void)context;
	part_wake();
}

static World *create_world(unsigned config, uint32 clock_frequency)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->rate = rates[config];
	w->clock_frequency = clock_frequency;
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = config == INPUT_ONLY ? 24 : ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target),
		.time_now = time_now, .time_frequency_hz = time_rate, .irq_set = irq_set, .console_write = console_write,
		.console_read = console_read, .end_batch = end_batch
	};
	w->node = (AthrillDeviceNode){ .path = "/aux", .ops = &node, .context = w };
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .console_listen = console_listen, .request_tick = wake
	};
	World *w = create_world(config, UART_HZ);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	(void)restoring;
	if (model->create(&create, &w->uart) != 0 || model->connect(w->uart, &connect) != 0 || model->reset(w->uart) != 0) {
		part_fail("the model does not start");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->uart);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->uart; }

static void carry(void *from, void *to)
{
	((World *)to)->typed = ((World *)from)->typed;
	((World *)to)->clock = ((World *)from)->clock;
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0, address = BASE + offset_of(e);
	AthrillDeviceTickResult result = {0, FALSE, ATHRILL_DEVICE_TICK_EVERY};
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->uart, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->uart, address, size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->uart, address, size_of(e), e->b);
	case INPUT:
		return (uint64)(int64_t)w->input(w->uart, (uint8)e->a);
	case KEY:
		type(&w->typed, (uint8)e->a, clock);
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->uart);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) \
	X(R01) X(R02) X(R03) X(T01) X(T02) X(T03) X(T04) X(I01) X(I02) X(C01)
PART_LINES(LINES);

typedef struct {
	uint8 byte[DEPTH];
	uint32 count;
} Queue;

typedef struct {
	uint32 enables, ier, lcr, mcr, cntl, baud, scratch;
	std_bool lost, irq;
	Queue rx, tx;
	uint64 since, rx_free, tx_end;
	/* P */
	uint64 rate;
	std_bool terminal;
	/* the world */
	Typed typed;
	uint64 clock;
} F;

static uint8 take(Queue *q)
{
	uint8 first = q->byte[0];
	memmove(q->byte, q->byte + 1, --q->count);
	return first;
}

static uint64 character(const F *f)
{
	uint64 bits = f->lcr & 1U ? 10U : 9U;
	L(C01);
	return (bits * 8U * (f->baud + 1U) * f->rate + UART_HZ - 1U) / UART_HZ;
}

static uint32 cause(const F *f)
{
	L(I01);
	return !(f->enables & 1U) ? 1U : (f->ier & 1U) && f->rx.count != 0U ? 4U : (f->ier & 2U) && f->tx.count == 0U ? 2U : 1U;
}

static void tell(F *f)
{
	std_bool level = cause(f) != 1U;
	L(I02);
	if (level != f->irq) {
		f->irq = level;
		part_output('i', level);
	}
	part_output('e', 0);
}

static uint64 receive(F *f, uint8 byte)
{
	if (!(f->enables & 1U) || !(f->cntl & RXON)) {
		L(R01);
		return UINT64_MAX;
	}
	if (f->rx.count == DEPTH) {
		L(R02);
		f->lost = TRUE;
		return UINT64_MAX;
	}
	L(R03);
	f->rx.byte[f->rx.count++] = byte;
	tell(f);
	return 0;
}

static uint32 read_register(F *f, uint32 offset, unsigned known)
{
	uint32 room = f->tx.count < DEPTH, empty = f->tx.count == 0U, value;
	switch (offset) {
	case IO:
		L(Q02);
		return f->lcr & DLAB ? f->baud & 0xffU : f->rx.count != 0U ? take(&f->rx) : 0U;
	case IER:
		L(Q03);
		return f->lcr & DLAB ? f->baud >> 8 : f->ier;
	case IIR:
		L(Q04);
		return 0xc0U | cause(f);
	case LSR:
		L(Q05);
		value = (f->rx.count != 0U) | (uint32)(f->lost != 0) << 1 | room << 5 | empty << 6;
		f->lost = FALSE;
		return value;
	case STAT:
		L(Q06);
		value = (f->rx.count != 0U) | room << 1 | (uint32)(f->lost != 0) << 4 | empty << 8 | empty << 9 | f->rx.count << 16 | f->tx.count << 24;
		return known & N1 ? value : value | 1U << 2 | empty << 3 | (1U - room) << 5;
	default:
		L(Q07);
		return offset == LCR ? f->lcr : offset == MCR ? f->mcr : offset == CNTL ? f->cntl : offset == BAUD ? f->baud
			: offset == SCRATCH && !(known & N2) ? f->scratch : 0U;
	}
}

static void write_register(F *f, uint32 offset, uint32 value)
{
	switch (offset) {
	case IO:
		if (f->lcr & DLAB) {
			L(W02);
			f->baud = (f->baud & 0xff00U) | (value & 0xffU);
		} else if (f->tx.count < DEPTH) {
			L(W03);
			f->tx_end = f->tx.count == 0U ? f->clock + character(f) : f->tx_end;
			f->tx.byte[f->tx.count++] = (uint8)value;
		}
		break;
	case IER:
		L(W04);
		if (f->lcr & DLAB) {
			f->baud = (f->baud & 0xffU) | (value & 0xffU) << 8;
		} else {
			f->ier = value & 3U;
		}
		break;
	case IIR:
		L(W05);
		f->rx.count = value & 2U ? 0U : f->rx.count;
		f->tx.count = value & 4U ? 0U : f->tx.count;
		break;
	default:
		L(W06);
		if (offset == LCR) {
			f->lcr = value & 0xc3U;
		} else if (offset == MCR) {
			f->mcr = value & 2U;
		} else if (offset == CNTL) {
			f->cntl = value & 0xffU;
		} else if (offset == BAUD) {
			f->baud = value & 0xffffU;
		} else if (offset == SCRATCH) {
			f->scratch = value & 0xffU;
		}
		break;
	}
}

static uint64 access(F *f, const PartEvent *e, unsigned known)
{
	uint64 offset = offset_of(e), value;
	uint32 size = size_of(e), written = size == 1U ? (uint8)e->b : (uint32)e->b;
	if (offset >= END || offset % 4U != 0U || (size != 1U && size != 4U)) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		if (offset <= ENABLES) {
			L(Q01);
			value = offset == IRQ ? cause(f) != 1U : f->enables;
		} else if (!(f->enables & 1U)) {
			L(A02);
			value = 0;
		} else {
			value = read_register(f, (uint32)offset, known);
		}
		if (offset == IO) {
			tell(f);
		}
		return size == 1U ? value & 0xffU : value;
	}
	if (offset == ENABLES) {
		L(W01);
		f->enables = written & 7U;
	} else if (f->enables & 1U) {
		write_register(f, (uint32)offset, written);
	} else {
		L(A02);
	}
	L(W07);
	tell(f);
	return 0;
}

static uint64 tick(F *f, uint64 clock)
{
	uint64 next = UINT64_MAX;
	uint8 byte;
	if (!(f->enables & 1U)) {
		L(T01);
		return next;
	}
	if ((f->cntl & TXON) && f->tx.count != 0U) {
		if (clock >= f->tx_end) {
			L(T02);
			part_output('c', take(&f->tx));
			f->tx_end = clock + character(f);
			tell(f);
		}
		next = f->tx.count != 0U ? f->tx_end - clock : next;
	}
	if ((f->cntl & RXON) && f->rx.count < DEPTH && f->terminal) {
		if (clock >= f->rx_free && typed(&f->typed, f->since, &byte)) {
			L(T03);
			(void)receive(f, byte);
			f->rx_free = clock + character(f);
		}
		if (clock < f->rx_free && f->rx_free - clock < next) {
			L(T04);
			next = f->rx_free - clock;
		}
	}
	return next;
}

static void reset(F *f)
{
	L(Z01);
	f->enables = f->ier = f->lcr = f->mcr = f->baud = f->scratch = f->rx.count = f->tx.count = 0;
	f->cntl = RXON | TXON;
	f->lost = FALSE;
	f->since = f->rx_free = f->clock;
	tell(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->rate = rates[config];
	f->terminal = config == TERMINAL;
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->clock = clock;
	switch (e->op) {
	case TICK: return tick(f, clock);
	case INPUT: return receive(f, (uint8)e->a);
	case KEY: type(&f->typed, (uint8)e->a, clock); return 0;
	case RESET: reset(f); return 0;
	default: return access(f, e, known);
	}
}

static void queue_x(PartX *to, const Queue *q)
{
	part_x(to, "count", q->count);
	for (uint32 i = 0; i < q->count; i++) {
		part_x(to, "bytes", q->byte[i]);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "asserted", f->irq);
	part_x(to, "enables", f->enables);
	part_x(to, "ier", f->ier);
	part_x(to, "lcr", f->lcr);
	part_x(to, "mcr", f->mcr);
	part_x(to, "cntl", f->cntl);
	part_x(to, "baud", f->baud);
	part_x(to, "overrun", f->lost);
	queue_x(to, &f->rx);
	queue_x(to, &f->tx);
	part_x(to, "since", f->since);
	if (f->rx_free > f->clock) {
		part_x(to, "next_rx", f->rx_free);
	} else {
		part_x_any(to, "next_rx");
	}
	if (f->tx.count != 0U) {
		part_x(to, "next_tx", f->tx_end);
	} else {
		part_x_any(to, "next_tx");
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	PART_CHECK(part_value(saved, "asserted") == (cause(f) != 1U), "C01");
	PART_CHECK(part_value(saved, "count[0]") <= DEPTH && part_value(saved, "count[1]") <= DEPTH, "C02");
	PART_CHECK(part_value(saved, "since") <= clock, "C03");
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = UINT64_MAX;
	if (!(f->enables & 1U)) {
		return PART_NO_CLOCK;
	}
	if ((f->cntl & TXON) && f->tx.count != 0U) {
		next = f->tx_end;
	}
	if ((f->cntl & RXON) && f->terminal && f->rx.count < DEPTH && f->rx_free > f->clock && f->rx_free < next) {
		next = f->rx_free;
	}
	return next == UINT64_MAX ? PART_NO_CLOCK : next < f->clock ? f->clock : next;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 offsets[] = {IRQ, ENABLES, IO, IER, IIR, LCR, MCR, LSR, MSR, SCRATCH, CNTL, STAT, BAUD, 8, 0x6c, END, 2, (uint32)-4};
	static const uint32 sizes[] = {4, 4, 4, 4, 1, 1, 2, 8}, lines[] = {3, 3, 2, 0x83, 0xff}, bauds[] = {0, 1, 20, 270, 0xffff};
	const F *f = context;
	uint32 what = part_random(random, 100);
	if (what < 6U || !(f->enables & 1U)) {
		return (PartEvent){WRITE, AT_SIZE(ENABLES, 4), what < 2U ? 0U : 1U};
	}
	if (what < 26U) {
		return (PartEvent){WRITE, AT_SIZE(IO, part_random(random, 5) ? 4 : 1), part_random(random, 0x200)};
	}
	if (what < 38U) {
		return (PartEvent){f->terminal && part_random(random, 4) ? KEY : INPUT, part_random(random, 256), 0};
	}
	if (what < 50U) {
		return (PartEvent){READ, AT_SIZE(IO, 4), 0};
	}
	if (what < 58U) {
		return (PartEvent){READ, AT_SIZE(part_random(random, 2) ? LSR : STAT, 4), 0};
	}
	if (what < 64U) {
		return (PartEvent){WRITE, AT_SIZE(IER, 4), part_random(random, 8)};
	}
	if (what < 68U) {
		return (PartEvent){WRITE, AT_SIZE(LCR, 4), PART_PICK(random, lines)};
	}
	if (what < 72U) {
		return (PartEvent){WRITE, AT_SIZE(CNTL, 4), part_random(random, 3) ? 3U : part_random(random, 4)};
	}
	if (what < 75U) {
		return (PartEvent){WRITE, AT_SIZE(BAUD, 4), PART_PICK(random, bauds)};
	}
	if (what < 77U) {
		return (PartEvent){WRITE, AT_SIZE(IIR, 4), part_random(random, 8)};
	}
	if (what < 97U) {
		uint32 offset = PART_PICK(random, offsets), size = PART_PICK(random, sizes);
		return (PartEvent){part_random(random, 3) ? READ : WRITE, AT_SIZE(offset, size), part_random(random, 0x20000)};
	}
	return (PartEvent){what == 97U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F11 in the document. A character of 10 bits with BAUD 270 has 21680 clocks of 250 MHz. */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result, outputs) {0, {READ, AT_SIZE(offset, 4), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 5}, -1, ""}
#define T(wait, result, outputs) {wait, {TICK, 0, 0}, (uint64)(result), outputs}
#define IN(byte, result, outputs) {0, {INPUT, byte, 0}, (uint64)(result), outputs}
#define TYPE(byte) {0, {KEY, byte, 0}, 0, ""}
#define ON W(ENABLES, 1, "e0"), W(LCR, 3, "e0"), W(BAUD, 270, "e0")

static const PartStep f01[] = {
	R(IRQ, 0, ""), R(ENABLES, 0, ""), R(IO, 0, "e0"), R(LSR, 0, ""), R(CNTL, 0, ""), W(BAUD, 5, "e0"), IN(1, -1, ""), T(0, -1, ""), W(ENABLES, 0xf9, "e0"),
	R(ENABLES, 1, ""), R(CNTL, 3, ""), R(BAUD, 0, ""), R(IIR, 0xc1, ""), R(LSR, 0x60, ""), R(STAT, 0x30e, ""), R(MSR, 0, ""), R(0x6c, 0, ""),
	BAD(READ, IO, 2), BAD(WRITE, IO, 8), BAD(READ, 0x41, 1), BAD(READ, END, 4), BAD(WRITE, END, 4), BAD(READ, -4, 4)
};
static const PartStep f02[] = {
	W(ENABLES, 7, "e0"), R(ENABLES, 7, ""), W(LCR, 0xff, "e0"), R(LCR, 0xc3, ""), W(IO, 0x10e, "e0"), W(IER, 1, "e0"), R(BAUD, 270, ""), R(IO, 14, "e0"),
	R(IER, 1, ""), {0, {READ, AT_SIZE(BAUD, 1), 0}, 14, ""}, W(BAUD, 0x12345, "e0"), R(BAUD, 0x2345, ""), {0, {WRITE, AT_SIZE(BAUD, 1), 0x1234}, 0, "e0"},
	R(BAUD, 0x34, ""), W(LCR, 3, "e0"), W(IER, 0xfd, "e0"), R(IER, 1, ""), W(MCR, 0xff, "e0"), R(MCR, 2, ""), W(CNTL, 0x1fc, "e0"), R(CNTL, 0xfc, ""),
	W(SCRATCH, 0x1a5, "e0"), R(SCRATCH, 0xa5, ""), {0, {RESET, 0, 0}, 0, "e0"}, R(ENABLES, 0, "")
};
static const PartStep f03[] = {	/* two characters, each with its time */
	ON, W(IO, 65, "e0"), T(0, 21680, ""), T(100, 21580, ""), W(IO, 0x142, "e0"), R(LSR, 0x20, ""), R(STAT, 0x02000006, ""), T(21579, 1, ""),
	T(1, 21680, "c65 e0"), T(21680, -1, "c66 e0"), R(LSR, 0x60, ""), W(LCR, 2, "e0"), W(IO, 67, "e0"), T(0, 19512, "")
};
static const PartStep f04[] = {	/* the queue is full, one too many, and its interrupt */
	ON, W(IER, 2, "i1 e0"), R(IIR, 0xc2, ""), R(IRQ, 1, ""), W(IO, 1, "i0 e0"), W(IO, 2, "e0"), W(IO, 3, "e0"), W(IO, 4, "e0"), W(IO, 5, "e0"),
	W(IO, 6, "e0"), W(IO, 7, "e0"), W(IO, 8, "e0"), R(LSR, 0, ""), R(STAT, 0x08000024, ""), W(IO, 9, "e0"), T(21680, 21680, "c1 e0"), T(21680, 21680, "c2 e0"),
	T(21680, 21680, "c3 e0"), T(21680, 21680, "c4 e0"), T(21680, 21680, "c5 e0"), T(21680, 21680, "c6 e0"), T(21680, 21680, "c7 e0"),
	T(21680, -1, "c8 i1 e0"), W(ENABLES, 0, "i0 e0"), R(IRQ, 0, "")
};
static const PartStep f05[] = {	/* characters come, one too many */
	ON, W(IER, 1, "e0"), IN(10, 0, "i1 e0"), IN(11, 0, "e0"), R(IIR, 0xc4, ""), R(STAT, 0x2030f, ""), R(IO, 10, "e0"), R(IO, 11, "i0 e0"), R(IO, 0, "e0"),
	IN(1, 0, "i1 e0"), IN(2, 0, "e0"), IN(3, 0, "e0"), IN(4, 0, "e0"), IN(5, 0, "e0"), IN(6, 0, "e0"), IN(7, 0, "e0"), IN(8, 0, "e0"), IN(9, -1, ""),
	R(STAT, 0x8031f, ""), R(LSR, 0x63, ""), R(LSR, 0x61, ""), R(IO, 1, "e0"), W(CNTL, 2, "e0"), IN(3, -1, ""), W(IIR, 2, "i0 e0"), R(LSR, 0x60, "")
};
static const PartStep f06[] = {	/* keys: one for each time of a character */
	ON, TYPE(97), TYPE(98), T(5, 21680, "e0"), T(100, 21580, ""), R(IO, 97, "e0"), T(21580, 21680, "e0"), R(IO, 98, "e0"), T(21680, -1, ""), TYPE(99),
	T(0, 21680, "e0")
};
static const PartStep f07[] = {	/* typed before the reset */
	ON, TYPE(97), {10, {RESET, 0, 0}, 0, "e0"}, TYPE(98), ON, T(0, 21680, "e0"), R(IO, 98, "e0"), T(21680, -1, "")
};
static const PartStep f08[] = {	/* TX off, and cleared */
	ON, W(IO, 65, "e0"), W(CNTL, 1, "e0"), T(30000, -1, ""), W(CNTL, 3, "e0"), T(0, -1, "c65 e0"), W(IO, 66, "e0"), W(IIR, 4, "e0"), T(30000, -1, ""),
	R(LSR, 0x60, ""), W(IO, 67, "e0"), W(ENABLES, 0, "e0"), T(30000, -1, ""), W(ENABLES, 1, "e0"), T(0, -1, "c67 e0")
};
static const PartStep f09[] = {	/* a full queue does not ask the terminal */
	ON, IN(1, 0, "e0"), IN(2, 0, "e0"), IN(3, 0, "e0"), IN(4, 0, "e0"), IN(5, 0, "e0"), IN(6, 0, "e0"), IN(7, 0, "e0"), IN(8, 0, "e0"), TYPE(9),
	T(0, -1, ""), R(IO, 1, "e0"), T(0, 21680, "e0"), W(IO, 65, "e0"), T(10, 21670, ""), R(LSR, 0x21, "")
};
static const PartStep f10[] = {	/* 1 GHz, and nobody is asked: 9 * 8 * 1 counts of 4 clocks */
	W(ENABLES, 1, "e0"), W(IO, 65, "e0"), TYPE(97), T(0, 288, ""), T(288, -1, "c65 e0"), IN(5, 0, "e0"), R(IO, 5, "e0")
};
static const PartStep f11[] = {	/* both interrupts: that of the receiver first */
	ON, W(IER, 3, "i1 e0"), IN(5, 0, "e0"), R(IIR, 0xc4, ""), R(IO, 5, "e0"), R(IIR, 0xc2, "")
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", TERMINAL, f01), PART_SCRIPT("F02", TERMINAL, f02), PART_SCRIPT("F03", TERMINAL, f03), PART_SCRIPT("F04", TERMINAL, f04),
	PART_SCRIPT("F05", TERMINAL, f05), PART_SCRIPT("F06", TERMINAL, f06), PART_SCRIPT("F07", TERMINAL, f07), PART_SCRIPT("F08", TERMINAL, f08),
	PART_SCRIPT("F09", TERMINAL, f09), PART_SCRIPT("F10", INPUT_ONLY, f10), PART_SCRIPT("F11", TERMINAL, f11)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->tx.count > 1U && f->tx_end > f->clock)
AT(s02, f->tx.count != 0U && f->rx.count != 0U)
AT(s03, f->rx.count == DEPTH && f->lost)
AT(s04, f->rx_free > f->clock && f->typed.count != 0U)
AT(s05, f->irq)
AT(s06, f->tx.count != 0U && !(f->cntl & TXON))
AT(s07, (f->lcr & DLAB) != 0U)
AT(s08, f->typed.count != 0U && f->typed.clock[0] < f->since)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};
static const PartKnown known[] = {{"N1", "draft 48"}, {"N2", "draft 48"}};

static std_bool quiet(const void *context) { return !((const F *)context)->irq; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {{"C01", "asserted", 1, quiet}, {"C02", "count", 9, any}, {"C03", "since", UINT64_MAX, any}};

static void more(void)
{
	World *w = create_world(TERMINAL, 0);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->uart) == 0) {
		part_fail("a clock of 0 Hz is taken");
	}
	free(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 288, 21680, 1000000};
	const PartCheck check = {
		.name = "bcm2835-aux", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .more = more
	};
	return part_check_main(&check, argc, argv);
}
