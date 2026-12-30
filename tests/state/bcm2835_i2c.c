/* docs/design/state/bcm2835-i2c.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, ANSWER };	/* ANSWER: the chip that can refuse does it, or not */
enum { C = 0, S = 4, DLEN = 8, A = 0xc, FIFO = 0x10, DIV = 0x14, DEL = 0x18, CLKT = 0x1c, END = 0x20 };
enum { RD = 1, CLEAR = 0x30, ST = 0x80, INTD = 0x100, INTT = 0x200, INTR = 0x400, EN = 0x8000, WR = EN | ST, RE = EN | ST | RD };
enum { TA = 1, DONE = 2, TXW = 4, RXR = 8, TXD = 0x10, RXD = 0x20, TXE = 0x40, RXF = 0x80, ERR = 0x100, CLK = 0x200, EMPTY = TXD | TXE };
enum { N1 = 1, N2 = 2, N3 = 4 };
#define BASE 0x3f804000U
#define IRQ 53U

/* P: chips at 0x20 and 0x21, and one at 0x22 that takes only whole messages */
enum { SMALL = 0x20, OTHER = 0x21, WHOLE = 0x22, NOBODY = 0x50 };

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_i2c_model;

typedef struct {
	uint32 address;
	uint8 next;
	std_bool refuses;
} Chip;

typedef struct {
	void *i2c;
	Chip chips[2];
	uint64 size;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	if (line.value != IRQ) {
		part_fail("another interrupt");
	}
	part_output('i', high);
	return 0;
}

static std_bool chip_start(void *context, std_bool read)
{
	const Chip *c = context;
	part_output('s', c->address * 2U + (read ? 1U : 0U));
	return !c->refuses;
}

static void chip_write(void *context, uint8 data)
{
	(void)context;
	part_output('w', data);
}

static uint8 chip_read(void *context)
{
	Chip *c = context;
	part_output('r', c->address);
	return c->next++;
}

static void chip_stop(void *context) { part_output('p', ((const Chip *)context)->address); }

static sint32 chip_transfer(void *context, AthrillDeviceI2cMessage *messages, uint32 count)
{
	(void)context;
	(void)messages;
	(void)count;
	part_fail("a whole message");
	return -1;
}

/* A look into a table, also after a restore */
static sint32 get_chip(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceI2cPeripheralOps kinds[] = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(kinds[0]), NULL, chip_start, chip_write, chip_read, chip_stop},
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(kinds[0]), chip_transfer, NULL, NULL, NULL, NULL}
	};
	World *w = context;
	if (address < SMALL || address > WHOLE) {
		return -1;
	}
	*ops = &kinds[address == WHOLE];
	*instance = &w->chips[address == OTHER];
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = IRQ;
	return name == NULL && index == 0U ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->size;
	return index == 0U ? 0 : -1;
}

static World *create_world(uint64 size)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->size = size;
	w->chips[0] = (Chip){SMALL, 0x20, FALSE};
	w->chips[1] = (Chip){OTHER, 0x80, FALSE};
	w->node = (AthrillDeviceNode){ .path = "/i2c", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target), .irq_set = irq_set
	};
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .get_interrupt = get_interrupt, .get_i2c_peripheral = get_chip
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(END);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)config;
	(void)restoring;
	if (model->create(&create, &w->i2c) != 0 || model->connect(w->i2c, &connect) != 0 || model->reset(w->i2c) != 0) {
		part_fail("cannot create the I2C controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->i2c);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->i2c; }
static void carry(void *from, void *to) { memcpy(((World *)to)->chips, ((World *)from)->chips, sizeof(((World *)to)->chips)); }

#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = { .can_skip = FALSE };
	switch (e->op) {
	case TICK:
		if (model->tick(w->i2c, clock, &result) != 0 || !result.can_skip) {
			part_fail("the tick fails");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->i2c, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->i2c, BASE + offset_of(e), size_of(e), e->b);
	case ANSWER:
		w->chips[1].refuses = e->a != 0U;
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->i2c);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(B10) X(I01) X(D01)
PART_LINES(LINES);

enum { IDLE, WRITING, READING, WRITTEN };

typedef struct {
	uint32 c, flags, dlen, a, div, del, clkt;
	uint8 queue[16];
	uint32 count;
	unsigned bus;
	uint32 left;
	uint32 chip;		/* its address, 0: nobody */
	std_bool irq;
	Chip chips[2];
} F;

static uint8 take(F *f)
{
	uint8 first = f->queue[0];
	memmove(f->queue, f->queue + 1, --f->count);
	return first;
}

static uint32 status(const F *f)
{
	uint32 s = f->flags;
	L(Q02);
	s |= f->bus != IDLE ? TA : 0U;
	s |= f->bus == WRITING ? TXW : f->bus == READING ? RXR : 0U;
	if (f->c & RD) {
		s |= EMPTY | (f->count > 0U ? RXD : 0U) | (f->count == 16U ? RXF : 0U);
	} else {
		s |= (f->count < 16U ? TXD : 0U) | (f->count == 0U ? TXE : 0U);
	}
	return s;
}

static void interrupt(F *f)
{
	uint32 s = status(f);
	std_bool level = ((f->c & INTD) && (s & DONE)) || ((f->c & INTT) && (s & TXW)) || ((f->c & INTR) && (s & RXR));
	L(I01);
	if (level != f->irq) {
		f->irq = level;
		part_output('i', level);
	}
}

static void end(F *f)
{
	if (f->bus != IDLE && f->chip != 0U) {
		L(B01);
		part_output('p', f->chip);
	}
	f->bus = IDLE;
	f->chip = 0;
}

static void end_well(F *f)
{
	L(B02);
	end(f);
	f->flags |= DONE;
}

static void begin(F *f, unsigned known)
{
	std_bool read = (f->c & RD) != 0U;
	uint32 before = f->bus != IDLE ? f->chip : 0U;
	std_bool there = f->a == SMALL || f->a == OTHER;
	if (before != 0U && before != f->a && !((known & N2) && f->a == WHOLE && before == SMALL)) {
		L(B03);
		part_output('p', before);
		before = 0;
	}
	f->chip = 0;
	if (there) {
		const Chip *c = &f->chips[f->a == OTHER];
		L(B04);
		part_output('s', f->a * 2U + (read ? 1U : 0U));
		if (!c->refuses) {
			f->chip = f->a;
		} else if (before != 0U && !(known & N2)) {
			L(B05);
			part_output('p', before);
		}
	}
	f->left = f->dlen;
	f->bus = read ? READING : WRITING;
}

static void go(F *f, unsigned known)
{
	if (f->bus == WRITING && f->chip == 0U && (f->count > 0U || f->left == 0U)) {
		L(B06);
		if (f->count > 0U) {
			(void)take(f);
		}
		f->flags |= ERR;
		end_well(f);
	}
	while (f->bus == WRITING && f->left > 0U && f->count > 0U) {
		L(B07);
		part_output('w', take(f));
		f->left--;
	}
	if (f->bus == WRITING && f->left == 0U) {
		L(B08);
		f->bus = WRITTEN;
	}
	if (f->bus == READING && f->chip == 0U && !((known & N3) && f->count == 16U && f->left != 0U)) {
		L(B06);
		f->flags |= ERR;
		end_well(f);
	}
	while (f->bus == READING && f->chip != 0U && f->left > 0U && f->count < 16U) {
		L(B09);
		part_output('r', f->chip);
		f->queue[f->count++] = f->chips[f->chip == OTHER].next++;
		f->left--;
	}
	if (f->bus == READING && f->chip != 0U && f->left == 0U) {
		L(B10);
		end_well(f);
	}
	if (f->bus == WRITTEN && (f->c & INTD)) {
		L(B10);
		end_well(f);
	}
}

static void reset(F *f)
{
	L(Z01);
	end(f);
	f->c = f->flags = f->dlen = f->a = f->count = f->left = 0;
	f->div = 0x5dc;
	f->del = 0x300030;
	f->clkt = 0x40;
	interrupt(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	(void)config;
	f->chips[0] = (Chip){SMALL, 0x20, FALSE};
	f->chips[1] = (Chip){OTHER, 0x80, FALSE};
	reset(f);
}

static uint64 read_register(F *f, uint32 offset, unsigned known)
{
	uint64 value;
	switch (offset) {
	case C:
		L(Q01);
		return f->c;
	case S:
		if (f->bus == WRITTEN) {
			L(Q03);
			end_well(f);
		}
		return status(f);
	case DLEN:
		L(Q04);
		return f->bus != IDLE || ((f->flags & DONE) && !(known & N1)) ? f->left : f->dlen;
	case FIFO:
		L(Q05);
		value = (f->c & RD) && f->count > 0U ? take(f) : 0U;
		go(f, known);
		return value;
	default:
		L(Q01);
		return offset == A ? f->a : offset == DIV ? f->div : offset == DEL ? f->del : f->clkt;
	}
}

static void write_register(F *f, uint32 offset, uint32 value, unsigned known)
{
	switch (offset) {
	case C:
		L(W01);
		f->c = value & (EN | INTR | INTT | INTD | RD);
		if (value & CLEAR) {
			L(W02);
			f->count = 0;
		}
		if (!(value & EN)) {
			L(W03);
			end(f);
			break;
		}
		if (value & ST) {
			L(W04);
			begin(f, known);
		}
		go(f, known);
		break;
	case S:
		L(W05);
		f->flags &= ~value;
		break;
	case FIFO:
		L(W06);
		if (f->bus != READING && f->count < 16U) {
			f->queue[f->count++] = (uint8)value;
		}
		go(f, known);
		break;
	default:
		L(W07);
		if (offset == DLEN) {
			f->dlen = value & 0xffffU;
		} else if (offset == A) {
			f->a = value & 0x7fU;
		} else if (offset == DIV) {
			f->div = value & 0xffffU;
		} else if (offset == DEL) {
			f->del = value;
		} else {
			f->clkt = value & 0xffffU;
		}
		break;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e), value = 0;
	(void)clock;
	if (e->op == TICK) {
		L(D01);
		return UINT64_MAX;
	}
	if (e->op == RESET) {
		reset(f);
		return 0;
	}
	if (e->op == ANSWER) {
		f->chips[1].refuses = e->a != 0U;
		return 0;
	}
	if (size_of(e) != 4U || offset >= END || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		value = read_register(f, (uint32)offset, known);
	} else {
		write_register(f, (uint32)offset, (uint32)e->b, known);
	}
	interrupt(f);
	return value;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "irq_level", f->irq);
	part_x(to, "c", f->c);
	part_x(to, "flags", f->flags);
	part_x(to, "dlen", f->dlen);
	part_x(to, "address", f->a);
	part_x(to, "div", f->div);
	part_x(to, "del", f->del);
	part_x(to, "clkt", f->clkt);
	part_x(to, "count", f->count);
	for (uint32 i = 0; i < f->count; i++) {
		part_x(to, "fifo", f->queue[i]);
	}
	part_x(to, "bus", f->bus);
	if (f->bus != IDLE) {
		part_x(to, "remaining", f->left);
	} else {
		part_x_any(to, "remaining");
	}
	part_x(to, "chip_at", f->chip != 0U ? f->chip + 1U : 0U);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	uint64 bus = part_value(saved, "bus"), left = part_value(saved, "remaining"), count = part_value(saved, "count");
	uint64 chip = part_value(saved, "chip_at");
	const F *f = context;
	(void)clock;
	PART_CHECK(bus != WRITING || (count == 0U && (left != 0U || chip == 0U)), "C01");
	PART_CHECK(bus != READING || (count == 16U && left != 0U), "C02");
	PART_CHECK(bus != WRITTEN || (left == 0U && chip != 0U && !(part_value(saved, "c") & INTD)), "C03");
	PART_CHECK(bus != IDLE || chip == 0U, "C04");
	PART_CHECK(bus == IDLE || (part_value(saved, "c") & EN), "C05");
	PART_CHECK(part_value(saved, "irq_level") == (((f->c & INTD) && (status(f) & DONE)) || ((f->c & INTT) && bus == WRITING)
		|| ((f->c & INTR) && bus == READING)), "C06");
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 offsets[] = {C, S, S, DLEN, A, FIFO, FIFO, FIFO, DIV, DEL, CLKT, END, 2, (uint32)-4};
	static const uint32 controls[] = {WR, WR, RE, RE, WR | INTT, WR | INTD, RE | INTR | INTD, WR | CLEAR, RE | CLEAR, EN, EN | RD, EN | INTD, 0, 0xffffffff};
	static const uint32 addresses[] = {SMALL, SMALL, SMALL, OTHER, OTHER, WHOLE, NOBODY, 0}, lengths[] = {0, 1, 2, 3, 5, 17, 20, 40, 0xffff};
	uint32 what = part_random(random, 60);
	(void)context;
	if (what < 16U) {
		return (PartEvent){READ, AT_SIZE(PART_PICK(random, offsets), part_random(random, 12) ? 4 : 2), 0};
	}
	if (what < 27U) {
		return (PartEvent){WRITE, AT_SIZE(C, 4), PART_PICK(random, controls)};
	}
	if (what < 32U) {
		return (PartEvent){WRITE, AT_SIZE(DLEN, 4), PART_PICK(random, lengths)};
	}
	if (what < 36U) {
		return (PartEvent){WRITE, AT_SIZE(A, 4), PART_PICK(random, addresses)};
	}
	if (what < 50U) {
		return (PartEvent){WRITE, AT_SIZE(FIFO, 4), part_random(random, 0x200)};
	}
	if (what < 53U) {
		return (PartEvent){WRITE, AT_SIZE(S, 4), part_random(random, 3) ? DONE | ERR | CLK : DONE};
	}
	if (what < 56U) {
		return (PartEvent){WRITE, AT_SIZE(PART_PICK(random, offsets), part_random(random, 4) ? 4 : 1), part_random(random, 0x40000)};
	}
	if (what < 58U) {
		return (PartEvent){ANSWER, part_random(random, 2), 0};
	}
	return (PartEvent){what == 58U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F12 in the document */
#define W(offset, value, outputs) {1, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result, outputs) {1, {READ, AT_SIZE(offset, 4), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 5}, -1, ""}
#define REFUSES(yes) {0, {ANSWER, yes, 0}, 0, ""}

static const PartStep f01[] = {
	R(C, 0, ""), R(S, EMPTY, ""), R(DLEN, 0, ""), R(A, 0, ""), R(FIFO, 0, ""), R(DIV, 0x5dc, ""), R(DEL, 0x300030, ""), R(CLKT, 0x40, ""),
	{0, {TICK, 0, 0}, -1, ""}, BAD(READ, C, 2), BAD(WRITE, C, 1), BAD(READ, 2, 4), BAD(READ, END, 4), BAD(WRITE, END, 4), BAD(READ, -4, 4)
};
static const PartStep f02[] = {
	W(DIV, 0x11388, ""), R(DIV, 0x1388, ""), W(DEL, 0x81380400, ""), R(DEL, 0x81380400, ""), W(CLKT, 0x70001, ""), R(CLKT, 1, ""), W(A, 0xff, ""),
	R(A, 0x7f, ""), W(DLEN, 0x10005, ""), R(DLEN, 5, ""), W(C, 0xffffff7f, ""), R(C, 0x8701, ""), {0, {RESET, 0, 0}, 0, ""}, R(C, 0, ""),
	R(DIV, 0x5dc, "")
};
#define TO(chip, length) W(A, chip, ""), W(DLEN, length, "")
static const PartStep f03[] = {	/* a write, and its STOP when S is read */
	TO(SMALL, 3), W(C, WR, "s64"), R(C, EN, ""), R(S, TA | TXW | EMPTY, ""), W(FIFO, 0x161, "w97"), R(DLEN, 2, ""), W(FIFO, 2, "w2"), W(FIFO, 3, "w3"),
	R(DLEN, 0, ""), R(S, DONE | EMPTY, "p32"), R(S, DONE | EMPTY, ""), W(S, DONE, ""), R(S, EMPTY, ""), R(DLEN, 3, "")
};
static const PartStep f04[] = {	/* filled before, one too many. INTD: the STOP comes at once */
	TO(SMALL, 1), W(FIFO, 1, ""), W(FIFO, 2, ""), R(S, TXD, ""), W(C, WR | INTD, "s64 w1 p32 i1"), R(S, DONE | TXD, ""), W(S, DONE, "i0"),
	W(C, WR | CLEAR | INTT, "s64 i1"), R(S, TA | TXW | EMPTY, ""), W(FIFO, 9, "w9 i0"), W(C, EN | INTD, "p32 i1")
};
static const PartStep f05[] = {	/* a read of 2, and FIFO without a byte */
	TO(SMALL, 2), W(C, RE, "s65 r32 r32 p32"), R(S, DONE | RXD | EMPTY, ""), R(FIFO, 0x20, ""), R(FIFO, 0x21, ""), R(FIFO, 0, ""), R(S, DONE | EMPTY, "")
};
static const PartStep f06[] = {	/* a read of 18: the FIFO is full on the way */
	TO(SMALL, 18), W(C, RE | INTR | INTD, "s65 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 r32 i1"), R(DLEN, 2, ""),
	R(S, TA | RXR | RXD | RXF | EMPTY, ""), W(FIFO, 5, ""), R(FIFO, 0x20, "r32"), R(FIFO, 0x21, "r32 p32"), R(S, DONE | RXD | RXF | EMPTY, ""),
	W(S, DONE, "i0"), R(FIFO, 0x22, ""), W(C, EN | RD | CLEAR, ""), R(S, EMPTY, "")
};
static const PartStep f07[] = {	/* a repeated START, also to another chip */
	TO(SMALL, 1), W(C, WR, "s64"), W(FIFO, 7, "w7"), W(DLEN, 1, ""), W(C, RE, "s65 r32 p32"), R(FIFO, 0x20, ""), W(C, WR | CLEAR, "s64"),
	W(FIFO, 8, "w8"), W(A, OTHER, ""), W(C, RE | CLEAR, "p32 s67 r33 p33"), R(FIFO, 0x80, "")
};
static const PartStep f08[] = {	/* nobody is there: with the first byte, or at once for a read */
	TO(NOBODY, 2), W(C, WR, ""), R(S, TA | TXW | EMPTY, ""), W(FIFO, 1, ""), R(S, ERR | DONE | EMPTY, ""), W(S, ERR, ""), R(S, DONE | EMPTY, ""),
	W(C, RE, ""), R(S, ERR | DONE | EMPTY, ""), W(S, ERR | DONE, ""), W(DLEN, 0, ""), W(C, WR, ""), R(S, ERR | DONE | EMPTY, ""),
	TO(WHOLE, 1), W(S, ERR | DONE, ""), W(C, RE, ""), R(S, ERR | DONE | EMPTY, "")
};
static const PartStep f09[] = {	/* a chip refuses, also at a repeated START */
	REFUSES(1), TO(OTHER, 1), W(C, RE, "s67"), R(S, ERR | DONE | EMPTY, ""), REFUSES(0), W(C, WR, "s66"), W(FIFO, 1, "w1"), REFUSES(1),
	W(C, RE, "s67 p33"), R(S, ERR | DONE | EMPTY, "")
};
static const PartStep f10[] = {	/* DLEN after the end: what was not sent */
	TO(SMALL, 2), W(FIFO, 1, ""), W(FIFO, 2, ""), W(C, WR, "s64 w1 w2"), R(S, DONE | EMPTY, "p32"), R(DLEN, 0, ""), W(S, DONE, ""), R(DLEN, 2, "")
};
static const PartStep f11[] = {	/* switched off on the way, and no byte at all */
	TO(SMALL, 3), W(C, WR, "s64"), W(FIFO, 1, "w1"), W(C, 0, "p32"), R(S, EMPTY, ""), W(FIFO, 1, ""), R(S, TXD, ""), W(DLEN, 0, ""),
	W(C, WR, "s64"), R(S, DONE | TXD, "p32"), W(C, RE | CLEAR, "s65 p32"), {0, {RESET, 0, 0}, 0, ""}, W(A, SMALL, ""), W(DLEN, 2, ""), W(C, WR, "s64"),
	{0, {RESET, 0, 0}, 0, "p32"}
};
static const PartStep f12[] = {	/* 17 bytes into 16 places */
	W(FIFO, 1, ""), W(FIFO, 2, ""), W(FIFO, 3, ""), W(FIFO, 4, ""), W(FIFO, 5, ""), W(FIFO, 6, ""), W(FIFO, 7, ""), W(FIFO, 8, ""), W(FIFO, 9, ""),
	W(FIFO, 10, ""), W(FIFO, 11, ""), W(FIFO, 12, ""), W(FIFO, 13, ""), W(FIFO, 14, ""), W(FIFO, 15, ""), R(S, TXD, ""), W(FIFO, 16, ""), R(S, 0, ""),
	W(FIFO, 17, ""), R(FIFO, 0, ""), TO(SMALL, 20), W(C, WR, "s64 w1 w2 w3 w4 w5 w6 w7 w8 w9 w10 w11 w12 w13 w14 w15 w16"), R(DLEN, 4, "")
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05),
	PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08), PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10),
	PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", 0, f12)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->bus == WRITING && f->chip != 0U && f->left < f->dlen)
AT(s02, f->bus == WRITING && f->chip == 0U)
AT(s03, f->bus == READING)
AT(s04, f->bus == WRITTEN)
AT(s05, f->bus == IDLE && f->count > 0U && f->count < 16U)
AT(s06, f->irq)
AT(s07, (f->flags & ERR) != 0U)
AT(s08, f->bus != IDLE && f->chip != 0U && f->chip != f->a)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};
static const PartKnown known[] = {{"N1", "draft 47"}, {"N2", "draft 47"}, {"N3", "draft 47"}};

static std_bool reading(const void *context) { return ((const F *)context)->bus == READING; }
static std_bool writing(const void *context) { const F *f = context; return f->bus == WRITING && f->chip != 0U; }
static std_bool written(const void *context) { return ((const F *)context)->bus == WRITTEN; }
static std_bool idle(const void *context) { return ((const F *)context)->bus == IDLE; }
static const PartBad bad[] = {
	{"C01", "remaining", 0, writing}, {"C02", "remaining", 0, reading}, {"C03", "chip_at", 0, written}, {"C04", "chip_at", 0x21, idle},
	{"C05", "c", 0, writing}, {"C06", "irq_level", 1, idle}
};

static void more(void)
{
	World *w = create_world(END - 1U);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->i2c) == 0) {
		part_fail("a short window is taken");
	}
	free(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	const PartCheck check = {
		.name = "bcm2835-i2c", .state = model->state, .configs = 1, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .more = more
	};
	return part_check_main(&check, argc, argv);
}
