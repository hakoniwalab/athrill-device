/* docs/design/state/bcm2835-spi.md
 * SPDX-License-Identifier: MIT
 */
#include "stm32_spi_world.h"

enum { BASE = 0x3f204000, ROOM = 64 };
enum { CS = 0, FIFO = 4, CLK = 8, DLEN = 0xc, LTOH = 0x10, DC = 0x14, END = 0x18 };
enum { CLEAR_TX = 0x10, CLEAR_RX = 0x20, TA = 0x80, DMAEN = 0x100, INTD = 0x200, INTR = 0x400, REN = 0x1000 };
enum { DONE = 0x10000, RXD = 0x20000, TXD = 0x40000, RXR = 0x80000, RXF = 0x100000 };

/* P: the node has dmas, or not */
enum { WITH_DMA, NO_DMA, CONFIG_COUNT };

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_spi_model;
static const SpiDma no_dma = { .out = FIFO, .in = FIFO, .enables = CS };

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	return spi_open_node(model, "brcm,bcm2835-spi", BASE, no_dma, config == WITH_DMA);
}

/* The note goes to stderr. That it was made is seen in what is saved. */
static std_bool told(World *w)
{
	PartX *saved = part_save(w);
	if (saved == NULL) {	/* a broken state */
		return FALSE;
	}
	std_bool value = part_value(saved, "told_dma") != 0U;
	part_free(saved);
	return value;
}

static uint64 call_noted(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	std_bool watched = !w->dmas && e->op == WRITE, before = watched && told(w);
	uint64 result = call(world, e, clock);
	if (watched && !before && told(w)) {
		part_output('n', 1);
	}
	return result;
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(E01) \
	X(I01) X(R01) X(R02) X(R03)
PART_LINES(LINES);

typedef struct {
	uint8 byte[ROOM];
	uint32 count;
} Queue;

typedef struct {
	uint32 cs, clk, dlen, ltoh, dc;
	Queue tx, rx;
	uint32 out_left, in_left;
	std_bool irq, ask_t, ask_r, noted;
	BusF bus;
	/* P */
	std_bool dmas;
	/* the world */
	SpiDma dma;
	uint64 clock;
} F;

static void put(Queue *q, uint8 byte)
{
	if (q->count < ROOM) {
		q->byte[q->count++] = byte;
	}
}

static uint8 take(Queue *q)
{
	uint8 first = q->byte[0];
	if (q->count == 0U) {
		return 0;
	}
	memmove(q->byte, q->byte + 1, --q->count);
	return first;
}

static uint32 less(uint32 left, uint32 moved) { return left > moved ? left - moved : 0U; }

static uint32 status(const F *f)
{
	std_bool active = (f->cs & TA) != 0U;
	L(Q02);
	return f->cs | (active && f->tx.count == 0U ? DONE : 0U) | (f->rx.count > 0U ? RXD : 0U) | (f->tx.count < ROOM ? TXD : 0U)
		| (active && f->rx.count >= 48U ? RXR : 0U) | (f->rx.count == ROOM ? RXF : 0U);
}

static std_bool dma_on(const F *f) { return f->dmas && (f->cs & DMAEN); }

static std_bool wants_in(const F *f)
{
	return dma_on(f) && (f->cs & TA) && f->rx.count > 0U && (f->rx.count >= 4U || f->rx.count >= f->in_left);
}
static std_bool wants_out(const F *f) { return dma_on(f) && (f->cs & TA) && f->out_left > 0U && f->tx.count <= ROOM - 4U; }
static std_bool wants_irq(const F *f)
{
	return ((f->cs & INTD) && (status(f) & DONE)) || ((f->cs & INTR) && (status(f) & RXR));
}

static uint64 access(void *context, const PartEvent *e);

static void go(F *f)
{
	while ((f->cs & TA) && f->tx.count > 0U && f->rx.count < ROOM) {
		uint8 out = take(&f->tx);
		L(E01);
		put(&f->rx, (uint8)spi_frame(&f->bus, out, 1, 8, FALSE, f->clock));
	}
	L(I01);
	if (wants_irq(f) != f->irq) {
		f->irq = !f->irq;
		part_output('i', f->irq);
	}
	if (!f->dmas) {
		L(R01);
		return;
	}
	if (wants_in(f) != f->ask_r) {
		L(R02);
		f->ask_r = !f->ask_r;
		spi_dma_told(&f->dma, FALSE, f->ask_r, access, f);
	}
	if (wants_out(f) != f->ask_t) {
		L(R03);
		f->ask_t = !f->ask_t;
		spi_dma_told(&f->dma, TRUE, f->ask_t, access, f);
	}
}

static uint32 read_register(F *f, uint32 offset)
{
	uint32 value = 0;
	if (offset == CS) {
		return status(f);
	}
	if (offset != FIFO) {
		L(Q01);
		return offset == CLK ? f->clk : offset == DLEN ? f->dlen : offset == LTOH ? f->ltoh : f->dc;
	}
	if (!dma_on(f)) {
		L(Q03);
		value = take(&f->rx);
	} else {
		uint32 n = f->rx.count < 4U ? f->rx.count : 4U;
		L(Q04);
		for (uint32 i = 0; i < n; i++) {
			value |= (uint32)take(&f->rx) << (8U * i);
		}
		f->in_left = less(f->in_left, n);
	}
	go(f);
	return value;
}

static void write_register(F *f, uint32 offset, uint32 value)
{
	switch (offset) {
	case CS:
		if (value & CLEAR_TX) {
			L(W02);
			f->tx.count = 0;
		}
		if (value & CLEAR_RX) {
			L(W03);
			f->in_left = less(f->in_left, f->rx.count);
			f->rx.count = 0;
		}
		L(W01);
		f->cs = value & 0x3e03fcfU;
		if ((value & DMAEN) && !f->dmas && !f->noted) {
			L(W04);
			f->noted = TRUE;
		}
		go(f);
		break;
	case FIFO:
		if (!dma_on(f)) {
			L(W05);
			put(&f->tx, (uint8)value);
		} else {
			uint32 n = f->out_left < 4U ? f->out_left : 4U;
			L(W06);
			for (uint32 i = 0; i < n; i++) {
				put(&f->tx, (uint8)(value >> (8U * i)));
			}
			f->out_left -= n;
		}
		go(f);
		break;
	default:
		L(W07);
		if (offset == CLK) {
			f->clk = value & 0xffffU;
		} else if (offset == LTOH) {
			f->ltoh = value & 15U;
		} else if (offset == DC) {
			f->dc = value;
		} else {
			f->dlen = f->out_left = f->in_left = value & 0xffffU;
			go(f);
		}
		break;
	}
}

static uint64 access(void *context, const PartEvent *e)
{
	F *f = context;
	uint64 offset = offset_of(e);
	if (offset >= END || offset % 4U != 0U || size_of(e) != 4U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read_register(f, (uint32)offset);
	}
	write_register(f, (uint32)offset, (uint32)e->b);
	return 0;
}

static void reset(F *f)
{
	L(Z01);
	f->cs = REN;
	f->clk = f->dlen = f->tx.count = f->rx.count = f->out_left = f->in_left = 0;
	f->ltoh = 1;
	f->dc = 0x30201020;
	spi_bus_want(&f->bus, 0, FALSE);
	spi_bus_want(&f->bus, 1, FALSE);
	go(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->dmas = config == WITH_DMA;
	f->dma = no_dma;
	spi_bus_start(&f->bus);
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	std_bool noted = f->noted;
	uint64 result;
	(void)known;
	f->clock = clock;
	switch (e->op) {
	case TICK:
		return 0;
	case RESET:
		reset(f);
		return 0;
	case PIN:
		spi_bus_f_edge(&f->bus, (unsigned)e->a, e->b != 0U);
		return 0;
	case DMA:
		spi_dma_set(&f->dma, e);
		return 0;
	default:
		result = access(f, e);
		if (f->noted != noted) {
			part_output('n', 1);
		}
		return result;
	}
}

static void queue_x(PartX *to, const Queue *q)
{
	part_x(to, "count", q->count);
	for (uint32 i = 0; i < q->count; i++) {
		part_x(to, "data", q->byte[i]);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "irq_level", f->irq);
	part_x(to, "cs", f->cs);
	part_x(to, "clk", f->clk);
	part_x(to, "dlen", f->dlen);
	part_x(to, "ltoh", f->ltoh);
	part_x(to, "dc", f->dc);
	queue_x(to, &f->tx);
	queue_x(to, &f->rx);
	part_x(to, "told_dma", f->noted);
	part_x(to, "tx_left", f->out_left);
	part_x(to, "rx_left", f->in_left);
	part_x(to, "tx_request", f->ask_t);
	part_x(to, "rx_request", f->ask_r);
	spi_bus_f_x(&f->bus, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 cs = part_value(saved, "cs"), out = part_value(saved, "count[0]"), in = part_value(saved, "count[1]");
	(void)clock;
	PART_CHECK(!(cs & TA) || out == 0U || in == ROOM, "C01");
	PART_CHECK(part_value(saved, "irq_level") == (unsigned)wants_irq(f), "C02");
	PART_CHECK(part_value(saved, "tx_request") == (unsigned)wants_out(f) && part_value(saved, "rx_request") == (unsigned)wants_in(f), "C03");
	PART_CHECK(part_value(saved, "tx_left") <= part_value(saved, "dlen") && part_value(saved, "rx_left") <= part_value(saved, "dlen"), "C04");
	PART_CHECK((cs & ~0x3e03fcfULL) == 0U, "C05");
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 offsets[] = {CS, CS, FIFO, CLK, DLEN, LTOH, DC, END, 2, (uint32)-4}, sizes[] = {4, 4, 4, 4, 2, 1, 8};
	static const uint32 controls[] = {TA, TA, TA | INTD, TA | INTR, TA | INTD | INTR, TA | DMAEN, TA | DMAEN, TA | DMAEN | INTD, 0, DMAEN,
		TA | CLEAR_TX, TA | CLEAR_RX, TA | DMAEN | CLEAR_RX, CLEAR_TX | CLEAR_RX, 0xffffffff};
	static const uint32 lengths[] = {0, 1, 3, 4, 7, 16, 70, 200, 0xffff};
	const F *f = context;
	uint32 kind = part_random(r, 100);
	if (kind < 2U) {
		return (PartEvent){part_random(r, 3) == 0U ? RESET : TICK, 0, 0};
	}
	if (kind < 9U) {
		uint32 pin = part_random(r, 2);
		return (PartEvent){PIN, pin, part_random(r, 2)};
	}
	if (kind < 13U) {
		uint32 mode = part_random(r, 2);
		return (PartEvent){DMA, DMA_MODE(mode, 4U), part_random(r, 30)};
	}
	if (kind < 22U) {
		unsigned op = part_random(r, 2) ? READ : WRITE;
		uint32 offset = PART_PICK(r, offsets);
		uint32 size = PART_PICK(r, sizes);
		return (PartEvent){op, AT_SIZE(offset, size), part_random(r, UINT32_MAX)};
	}
	if (kind < 32U) {
		return (PartEvent){WRITE, AT_SIZE(CS, 4), PART_PICK(r, controls)};
	}
	if (kind < 40U) {
		return (PartEvent){WRITE, AT_SIZE(DLEN, 4), PART_PICK(r, lengths)};
	}
	if (kind < 48U) {
		return (PartEvent){READ, AT_SIZE(CS, 4), 0};
	}
	return (PartEvent){kind < 82U || f->rx.count == 0U ? WRITE : READ, AT_SIZE(FIFO, 4), part_random(r, UINT32_MAX)};
}

/* The table of the specification. Chip 0 answers x ^ 0xa5, chip 1 x ^ 0x5a. */

#define W(offset, value, outputs) {1, {WRITE, AT_SIZE(offset, 4), (uint32)(value)}, 0, outputs}
#define R(offset, value, outputs) {1, {READ, AT_SIZE(offset, 4), 0}, (uint32)(value), outputs}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define PIN_TO(chip, level, outputs) {1, {PIN, chip, level}, 0, outputs}
#define SET_DMA(mode, words) {0, {DMA, DMA_MODE(mode, 4), words}, 0, ""}
#define DO_RESET(outputs) {1, {RESET, 0, 0}, 0, outputs}

static const PartStep f01[] = {
	R(CS, REN | TXD, ""), R(FIFO, 0, ""), R(CLK, 0, ""), R(DLEN, 0, ""), R(LTOH, 1, ""), R(DC, 0x30201020, ""), {1, {TICK, 0, 0}, 0, ""},
	BAD(READ, CS, 2), BAD(WRITE, CS, 1), BAD(READ, 2, 4), BAD(READ, END, 4), BAD(WRITE, END, 4), BAD(READ, -4, 4), PIN_TO(1, 0, "s1"),
	W(CLK, 5, ""), DO_RESET("d1"), R(CLK, 0, "")
};
static const PartStep f02[] = {
	W(CLK, 0x12345, ""), R(CLK, 0x2345, ""), W(DLEN, 0x10007, ""), R(DLEN, 7, ""), W(LTOH, 0x1f, ""), R(LTOH, 15, ""), W(DC, 0x81020304, ""),
	R(DC, 0x81020304, ""), W(CS, 0xfffffe7f, ""), R(CS, 0x3e03e4f | TXD, "")
};
static const PartStep f03[] = {	/* two bytes with chip 0, then with chip 1, and with nobody */
	PIN_TO(0, 0, "s0"), W(CS, TA, ""), R(CS, TA | DONE | TXD, ""), W(FIFO, 0x112, "b18"), W(FIFO, 0x34, "b52"), R(CS, TA | DONE | RXD | TXD, ""),
	R(FIFO, 0x12 ^ 0xa5, ""), R(FIFO, 0x34 ^ 0xa5, ""), R(FIFO, 0, ""), R(CS, TA | DONE | TXD, ""), PIN_TO(0, 1, "d0"), PIN_TO(1, 0, "s1"),
	W(FIFO, 1, "b257"), R(FIFO, 1 ^ 0x5a, ""), PIN_TO(1, 1, "d1"), W(FIFO, 1, ""), R(FIFO, 0xff, "")
};
static const PartStep f04[] = {	/* written before TA, and cleared */
	PIN_TO(0, 0, "s0"), W(FIFO, 1, ""), W(FIFO, 2, ""), R(CS, REN | TXD, ""), W(CS, TA, "b1 b2"), W(CS, 0, ""), R(CS, RXD | TXD, ""), W(FIFO, 3, ""),
	W(CS, TA | CLEAR_TX, ""), R(FIFO, 1 ^ 0xa5, ""), W(CS, TA | CLEAR_RX, ""), R(CS, TA | DONE | TXD, ""), R(FIFO, 0, "")
};
static const PartStep f05[] = {	/* the interrupt of DONE */
	W(CS, TA | INTD, "i1"), W(CS, INTD, "i0"), W(FIFO, 1, ""), W(CS, TA | INTD, "i1"), W(CS, TA, "i0"), W(CS, TA | INTD, "i1"), DO_RESET("i0")
};
static const PartStep f07[] = {	/* a DMA moves 10 bytes in and out, the last word has 2 */
	PIN_TO(0, 0, "s0"), SET_DMA(MOVE, 9), W(DLEN, 10, ""), W(CS, TA | DMAEN | INTD, NULL), R(CS, TA | DMAEN | INTD | DONE | TXD, ""), R(DLEN, 10, "")
};
static const PartStep f08[] = {	/* the requests, with a DMA that does nothing */
	PIN_TO(0, 0, "s0"), SET_DMA(PASSIVE, 0), W(DLEN, 6, ""), W(CS, DMAEN, ""), W(CS, TA | DMAEN, "t1"), W(FIFO, 0x04030201, "b1 b2 b3 b4 r1"),
	W(FIFO, 0x08070605, "b5 b6 t0"), W(FIFO, 9, ""), R(FIFO, 0xa1a6a7a4, ""), R(FIFO, 0xa3a0, "r0"), R(FIFO, 0, ""), W(DLEN, 1, "t1"),
	W(FIFO, 0x99, "b153 r1 t0"), W(CS, TA | DMAEN | CLEAR_RX, "r0"), W(DLEN, 5, "t1"), W(CS, DMAEN, "t0")
};
static const PartStep f09[] = {	/* DMAEN without dmas: one note, and the FIFO takes single bytes */
	PIN_TO(0, 0, "s0"), W(DLEN, 4, ""), W(CS, TA | DMAEN, "n1"), W(CS, TA | DMAEN, ""), W(FIFO, 0x04030201, "b1"), R(FIFO, 0xa4, "")
};
/* Filled in by main() */
static PartStep f06[260], f10[90];

static const PartScript scripts[] = {
	PART_SCRIPT("F01", NO_DMA, f01), PART_SCRIPT("F02", WITH_DMA, f02), PART_SCRIPT("F03", NO_DMA, f03), PART_SCRIPT("F03 dma", WITH_DMA, f03),
	PART_SCRIPT("F04", NO_DMA, f04), PART_SCRIPT("F05", NO_DMA, f05), PART_SCRIPT("F07", WITH_DMA, f07), PART_SCRIPT("F08", WITH_DMA, f08),
	PART_SCRIPT("F09", NO_DMA, f09)
};

/* More than the FIFOs hold: 64 received, then 64 that wait, and one that is lost */
static size_t full(void)
{
	size_t n = 0;
	f06[n++] = (PartStep)W(CS, TA | INTR, "");
	for (uint32 i = 0; i < 64U; i++) {
		f06[n++] = (PartStep)W(FIFO, i, i == 47U ? "i1" : "");
	}
	f06[n++] = (PartStep)R(CS, TA | INTR | DONE | RXD | TXD | RXR | RXF, "");
	for (uint32 i = 0; i < 65U; i++) {
		f06[n++] = (PartStep)W(FIFO, i, "");
	}
	f06[n++] = (PartStep)R(CS, TA | INTR | RXD | RXR | RXF, "");
	f06[n++] = (PartStep)PIN_TO(0, 0, "s0");
	f06[n++] = (PartStep)R(FIFO, 0xff, "b0");
	f06[n++] = (PartStep)R(CS, TA | INTR | RXD | TXD | RXR | RXF, "");
	for (uint32 i = 1; i < 64U; i++) {
		f06[n++] = (PartStep)R(FIFO, 0xff, NULL);
	}
	f06[n++] = (PartStep)R(CS, TA | INTR | DONE | RXD | TXD | RXR | RXF, "");
	for (uint32 i = 0; i < 17U; i++) {
		f06[n++] = (PartStep)R(FIFO, i ^ 0xa5U, i == 16U ? "i0" : "");
	}
	f06[n++] = (PartStep)W(CS, 0, "");
	return n;
}

/* The DMA is slower than the bus: the request ends when there is no room for a word */
static size_t slow(void)
{
	size_t n = 0;
	f10[n++] = (PartStep)W(DLEN, 200, "");
	f10[n++] = (PartStep)W(CS, TA | DMAEN, "t1");
	for (uint32 i = 0; i < 32U; i++) {
		f10[n++] = (PartStep)W(FIFO, i, i == 0U ? "r1" : i == 31U ? "t0" : "");
	}
	f10[n++] = (PartStep)R(CS, TA | DMAEN | RXD | RXR | RXF, "");
	f10[n++] = (PartStep)W(FIFO, 5, "");		/* no room: lost, and counted */
	f10[n++] = (PartStep)R(FIFO, UINT32_MAX, "t1");
	for (uint32 i = 0; i < 30U; i++) {
		f10[n++] = (PartStep)R(FIFO, UINT32_MAX, "");
	}
	return n;
}

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, (f->cs & TA) && f->tx.count > 0U)
AT(s02, !(f->cs & TA) && f->tx.count > 0U && f->rx.count > 0U)
AT(s03, f->bus.chip[1].selected && f->rx.count > 0U && f->rx.count < 48U)
AT(s04, f->ask_t && !f->ask_r)
AT(s05, f->ask_r && f->out_left > 0U && f->out_left < f->dlen)
AT(s06, f->irq)
AT(s07, f->noted)
AT(s08, dma_on(f) && f->rx.count > 0U && f->in_left < f->rx.count)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};

static std_bool not_yet(const void *context) { const F *f = context; return !(f->cs & TA) && f->tx.count > 0U && f->rx.count < ROOM; }
static std_bool quiet(const void *context) { return !((const F *)context)->irq; }
static std_bool no_request(const void *context) { return !((const F *)context)->ask_t; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "cs", TA, not_yet}, {"C02", "irq_level", 1, quiet}, {"C03", "tx_request", 1, no_request}, {"C04", "tx_left", 0x10000, any},
	{"C05", "cs", CLEAR_TX, any}
};

static const PartNeedless needless[] = {SPI_BUS_NEEDLESS};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 9};
	static const char *const checks[] = {"chip_count", SPI_BUS_AT_REST, "frame_items", "completed", "completion_time", NULL};
	PartScript all[PART_COUNT(scripts) + 2];
	memcpy(all, scripts, sizeof(scripts));
	all[PART_COUNT(scripts)] = (PartScript){"F06", NO_DMA, f06, full(), FALSE, FALSE};
	all[PART_COUNT(scripts) + 1] = (PartScript){"F10", WITH_DMA, f10, slow(), FALSE, FALSE};
	const PartCheck check = {
		.name = "bcm2835-spi", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call_noted, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = all, .script_count = PART_COUNT(all),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .checks = checks,
		.needless = needless, .needless_count = PART_COUNT(needless)
	};
	return part_check_main(&check, argc, argv);
}
