/* docs/design/state/aintc.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_aintc.h"

#include <stdio.h>
#include <stdlib.h>

enum { READ, WRITE, LINE, RESET };
enum { FIQ, IRQ, ALL, LINES = 101 };
enum {
	REVID = 0x000, CR = 0x004, GER = 0x010, GNLR = 0x01c,
	SISR = 0x020, SICR = 0x024, EISR = 0x028, EICR = 0x02c, HIEISR = 0x034, HIEICR = 0x038,
	VBR = 0x050, VSR = 0x054, VNR = 0x058, GPIR = 0x080, GPVR = 0x084,
	SRSR = 0x200, SECR = 0x280, ESR = 0x300, ECR = 0x380, CMR = 0x400,
	HIPIR = 0x900, HINLR = 0x1100, HIER = 0x1500, HIPVR = 0x1600
};
#define NONE 0x80000000U
#define OVERRIDE 0x80000000U

typedef struct {
	AthrillAintc controller;
	int last[2];
} World;

static void *open_world(unsigned config, std_bool restoring)
{
	(void)config;
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	athrill_aintc_reset(&w->controller);
	return w;
}

static void *instance(void *world) { return &((World *)world)->controller; }

static void fields(void *controller, const AthrillStateIo *io)
{
	athrill_aintc_fields(controller, io);
}

static const AthrillDeviceStateOps state = {
	.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(state), .type = "ti,cp-intc", .version = 1, .fields = fields
};

static void carry(void *from, void *to)
{
	World *old = from, *w = to;
	w->last[FIQ] = old->last[FIQ];
	w->last[IRQ] = old->last[IRQ];
}

static void output(int *last, unsigned h, int level)
{
	if (last[h] != level) {
		last[h] = level;
		part_output(h == FIQ ? 'f' : 'i', level);
	}
}

static uint64 model(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillAintc *c = &w->controller;
	uint32 value = 0;
	(void)clock;
	switch (e->op) {
	case READ: value = athrill_aintc_read(c, e->a, e->b); break;
	case WRITE: athrill_aintc_write(c, e->a, e->b >> 32, e->b); break;
	case LINE: athrill_aintc_set_line(c, e->a, e->b); break;
	case RESET: athrill_aintc_reset(c); break;
	}
	output(w->last, FIQ, athrill_aintc_fiq(c));
	output(w->last, IRQ, athrill_aintc_irq(c));
	return value;
}

#define IDS(X) X(A01) X(A02) X(A03) X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) \
	X(R08) X(R09) X(R10) X(R11) X(R12) X(R13) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) \
	X(W07) X(W08) X(W09) X(W10) X(W11) X(W12) X(W13) X(W14) X(W15) X(W16) X(E01)
PART_LINES(IDS);

typedef struct {
	uint8 raw[LINES], enabled[LINES], levels[LINES], channel[LINES];
	unsigned hold, mode, on, host_on, size;
	uint32 base, null, level[3];
	std_bool fixed[3], held[2];
	uint32 index[2], vector[2];
	int last[2];
} F;

static void reset(F *f)
{
	L(A01); *f = (F){ .level = {256, 256, 256}, .last = {f->last[FIQ], f->last[IRQ]} };
}

static void start(void *context, unsigned config)
{
	(void)config;
	*(F *)context = (F){0};
	reset(context);
}

static unsigned best(const F *f, unsigned h)
{
	unsigned first = NONE, priority = 32;
	for (unsigned n = 0; n < LINES; n++) {
		unsigned ch = f->channel[n];
		if (f->raw[n] && f->enabled[n] && (h == ALL || h == (ch >= 2)) && ch < priority) {
			first = n;
			priority = ch;
		}
	}
	return first;
}

static uint32 address(const F *f, unsigned n)
{
	return n == NONE ? f->null : f->base + ((4U * n) << (f->size & 31));
}

static unsigned slot(const F *f, unsigned h) { return f->mode == 2 ? ALL : h; }
static unsigned shown(const F *f, unsigned h) { return f->held[h] ? f->index[h] : best(f, h); }
static unsigned control(const F *f) { return f->hold << 4 | f->mode << 2; }

static int out(const F *f, unsigned h)
{
	unsigned n = best(f, h);
	return f->on && (f->host_on & (1U << h)) && n != NONE &&
		f->channel[n] < f->level[h] && f->channel[n] < f->level[ALL];
}

static uint32 bits(const uint8 *flags, unsigned first)
{
	uint32 value = 0;
	for (unsigned i = 0; i < 32 && first + i < LINES; i++) {
		value |= (uint32)flags[first + i] << i;
	}
	return value;
}

static uint32 read_word(F *f, unsigned r)
{
	switch (r) {
	case REVID: L(R01); return 0x4e82a900;
	case CR: L(R02); return control(f);
	case GER: L(R02); return f->on;
	case HIER: L(R02); return f->host_on;
	case GNLR: L(R03); return f->level[ALL];
	case HINLR: case HINLR + 4: L(R03); return f->level[(r - HINLR) / 4];
	case VBR: L(R04); return f->base;
	case VSR: L(R04); return f->size;
	case VNR: L(R04); return f->null;
	case GPIR: L(R05); return best(f, ALL);
	case GPVR: L(R05); return address(f, best(f, ALL));
	case HIPIR: case HIPIR + 4: case HIPVR: case HIPVR + 4: {
		unsigned h = (r / 4) % 2;
		if (f->held[h]) {
			L(R08); return r < HIPVR ? f->index[h] : f->vector[h];
		}
		L(R09);
		unsigned n = best(f, h), s = slot(f, h);
		uint32 v = address(f, n);
		if (f->hold) {
			L(R10); f->held[h] = TRUE; f->index[h] = n; f->vector[h] = v;
		}
		if ((f->mode == 1 || f->mode == 2) && n != NONE && !f->fixed[s]) {
			L(R11);
			if (f->channel[n] < f->level[s]) {
				f->level[s] = f->channel[n];
			}
		}
		return r < HIPVR ? n : v;
	}
	}
	if (r >= CMR && r <= CMR + 100) {
		L(R07);
		uint32 word = 0;
		for (unsigned i = 0; i < 4 && r - CMR + i < LINES; i++) {
			word |= (uint32)f->channel[r - CMR + i] << (8 * i);
		}
		return word;
	}
	unsigned first = (r % 16) * 8;
	switch (r - r % 16) {
	case SRSR: L(R06); return bits(f->raw, first);
	case SECR: L(R06); return bits(f->raw, first) & bits(f->enabled, first);
	case ESR: case ECR: L(R06); return bits(f->enabled, first);
	default: L(R12); return 0;
	}
}

static void nesting(F *f, unsigned s, uint32 v)
{
	if (v & OVERRIDE) {
		L(W04); f->level[s] = v & 511; f->fixed[s] = TRUE;
		return;
	}
	L(W05); f->fixed[s] = FALSE;
	if ((s == ALL && f->mode == 2) || (s != ALL && f->mode == 1)) {
		L(W06);
		unsigned n = s == ALL ? best(f, ALL) : shown(f, s);
		f->level[s] = n == NONE ? 256 : f->channel[n];
	} else {
		L(W07); f->level[s] = v & 511;
	}
}

static void end_service(F *f, unsigned first, uint32 mask)
{
	if (f->mode == 1 || f->mode == 2) {
		for (unsigned h = FIQ; h <= IRQ; h++) {
			unsigned n = shown(f, h), s = slot(f, h);
			if (n != NONE && n >= first && n < first + 32 && (mask & (1U << (n - first))) &&
					f->level[s] == f->channel[n]) {
				L(E01); f->level[s] = 256;
			}
		}
	}
}

static void status(F *f, unsigned r, uint32 v)
{
	unsigned first = (r % 16) * 8;
	if (r >= SISR && r <= EICR) {
		L(W13);
		first = v & 127;
		if (first >= LINES) {
			return;
		}
		v = 1;
		r = SRSR + (r - SISR) * 32;
	}
	switch (r - r % 16) {
	case SRSR: case SECR: L(W11); break;
	case ESR: case ECR: L(W12); break;
	default: L(W15); return;
	}
	if (r >= SECR && r < ESR) {
		end_service(f, first, v);
	}
	uint8 *flags = r < ESR ? f->raw : f->enabled;
	for (unsigned i = 0; i < 32 && first + i < LINES; i++) {
		if (v & (1U << i)) {
			flags[first + i] = r < SECR || (r >= ESR && r < ECR);
		}
	}
}

static void write_word(F *f, unsigned r, uint32 v)
{
	switch (r) {
	case CR:
		if (f->mode != ((v >> 2) & 3)) {
			L(W01);
			for (unsigned s = 0; s <= ALL; s++) {
				if (!f->fixed[s]) {
					f->level[s] = 256;
				}
			}
		}
		L(W02); f->hold = (v >> 4) & 1; f->mode = (v >> 2) & 3;
		if (!f->hold) {
			f->held[FIQ] = f->held[IRQ] = FALSE;
		}
		break;
	case GER: L(W03); f->on = v & 1; break;
	case VBR: L(W03); f->base = v; break;
	case VSR: L(W03); f->size = v & 255; break;
	case VNR: L(W03); f->null = v; break;
	case GNLR: nesting(f, ALL, v); break;
	case HINLR: case HINLR + 4: nesting(f, (r - HINLR) / 4, v); break;
	case HIEISR: case HIEICR: {
		L(W08);
		unsigned h = v & 1;
		f->host_on &= ~(1U << h);
		f->host_on |= (unsigned)(r == HIEISR) << h;
		f->held[h] = FALSE;
		break;
	}
	case HIER:
		L(W09); f->host_on = v & 3;
		for (unsigned h = FIQ; h <= IRQ; h++) {
			if (f->host_on & (1U << h)) {
				f->held[h] = FALSE;
			}
		}
		break;
	case HIPIR: case HIPIR + 4: case HIPVR: case HIPVR + 4:
		L(W10); f->held[(r / 4) % 2] = FALSE;
		break;
	default: status(f, r, v); break;
	}
}

static uint32 access_register(F *f, const PartEvent *e)
{
	unsigned a = e->a, r = a - a % 4, shift = 8 * (a % 4);
	unsigned size = e->op == READ ? e->b : e->b >> 32;
	uint32 mask = UINT32_MAX >> (32 - 8 * size);
	if (e->op == READ) {
		uint32 word = read_word(f, r);
		if (size < 4) {
			L(R13);
		}
		return (word >> shift) & mask;
	}
	uint32 v = e->b;
	if (r >= CMR && r <= CMR + 100) {
		L(W14);
		for (unsigned i = 0; i < size && a - CMR + i < LINES; i++) {
			f->channel[a - CMR + i] = (v >> (8 * i)) & 31;
		}
		return 0;
	}
	v = (v & mask) << shift;
	if (size < 4) {
		L(W16);
		if (r == CR || r == GER || r == VBR || r == VSR || r == VNR || r == HIER) {
			v |= read_word(f, r) & ~(mask << shift);
		}
	}
	write_word(f, r, v);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 result = 0;
	(void)clock;
	(void)known;
	if (e->op == RESET) {
		reset(f);
	} else if (e->op == LINE) {
		unsigned n = e->a;
		if (e->b && !f->levels[n]) {
			L(A02); f->raw[n] = 1;
		} else if (!e->b && f->levels[n]) {
			L(A03);
		}
		f->levels[n] = e->b;
	} else {
		result = access_register(f, e);
	}
	output(f->last, FIQ, out(f, FIQ));
	output(f->last, IRQ, out(f, IRQ));
	return result;
}

static uint64 due(const void *f)
{
	(void)f;
	return PART_NO_CLOCK;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < LINES; i += 32) {
		part_x(to, "raw", bits(f->raw, i));
		part_x(to, "enabled", bits(f->enabled, i));
		part_x(to, "levels", bits(f->levels, i));
	}
	for (unsigned n = 0; n < LINES; n++) {
		part_x(to, "channel", f->channel[n]);
	}
	part_x(to, "control", control(f));
	part_x(to, "global_enable", f->on);
	part_x(to, "host_enable", f->host_on);
	part_x(to, "vector_base", f->base);
	part_x(to, "vector_size", f->size);
	part_x(to, "vector_null", f->null);
	for (unsigned s = 0; s <= ALL; s++) {
		part_x(to, "nesting", f->level[s] | (f->fixed[s] ? OVERRIDE : 0));
	}
	for (unsigned h = FIQ; h <= IRQ; h++) {
		part_x(to, "held", f->held[h]);
		if (f->held[h]) {
			part_x(to, "held_index", f->index[h]);
			part_x(to, "held_vector", f->vector[h]);
		}
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	uint64 high = part_value(saved, "raw[3]") | part_value(saved, "enabled[3]") | part_value(saved, "levels[3]");
	PART_CHECK(high < 32, "C01");
	for (unsigned n = 0; n < LINES; n++) {
		char name[16];
		snprintf(name, sizeof(name), "channel[%u]", n);
		PART_CHECK(part_value(saved, name) < 32, "C01");
	}
	PART_CHECK((part_value(saved, "control") & 16) ||
		(!part_value(saved, "held[0]") && !part_value(saved, "held[1]")), "C02");
	unsigned count = part_value(saved, "held[0]") + part_value(saved, "held[1]");
	for (unsigned i = 0; i < count; i++) {
		uint64 n = part_value(saved, i ? "held_index[1]" : "held_index[0]");
		PART_CHECK(n == NONE || n < LINES, "range");
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned regs[] = {
		REVID, CR, GER, GNLR, HIEISR, HIEICR, VBR, VSR, VNR, GPIR, GPVR, HIER, HINLR, HINLR + 4,
		HIPIR, HIPIR + 4, HIPVR, HIPVR + 4, 0x468
	};
	static const unsigned status_regs[] = {SRSR, SECR, ESR, ECR};
	static const unsigned sizes[] = {1, 2, 4, 4, 4, 4};
	const F *f = context;
	unsigned kind = part_random(random, 32);
	unsigned n = part_random(random, part_random(random, 4) ? 8 : LINES);
	unsigned r = PART_PICK(random, regs), size = PART_PICK(random, sizes);
	uint32 v = part_random(random, UINT32_MAX);
	if (kind == 0) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind <= 5) {
		return (PartEvent){LINE, n, !f->levels[n]};
	}
	if (kind <= 12) {
		r = SISR + 4 * part_random(random, 4);
		v = n;
	} else if (kind <= 15) {
		r = PART_PICK(random, status_regs) + 4 * (n / 32);
		v = 1U << (n % 32);
	} else if (kind <= 19) {
		r = CMR + n;
		size = 1;
		v = part_random(random, part_random(random, 4) ? 6 : 32);
	} else if (kind <= 22) {
		r = part_random(random, 2) ? HIPIR : HIPVR;
		r += 4 * part_random(random, 2);
		return (PartEvent){READ, r, size};
	} else if (kind <= 25) {
		r = CR;
		v = 4 * (1 + part_random(random, 2));
		v |= 16 * part_random(random, 2);
	} else if (kind <= 27) {
		r = part_random(random, 2) ? GNLR : HINLR + 4 * part_random(random, 2);
		v = part_random(random, 8);
		v |= part_random(random, 2) ? OVERRIDE : 0;
	} else if (kind == 28) {
		r = f->on ? HIER : GER;
		v = 3;
	}
	if (size < 4 && r % 4 == 0) {
		r += size * part_random(random, 4 / size);
	}
	if (kind >= 29 || part_random(random, 4) == 0) {
		return (PartEvent){READ, r, size};
	}
	return (PartEvent){WRITE, r, (uint64)size << 32 | v};
}

#define R_(r, size, v, out) {0, {READ, r, size}, v, out}
#define W_(r, size, v, out) {0, {WRITE, r, (uint64)(size) << 32 | (v)}, 0, out}
#define R(r, v) R_(r, 4, v, "")
#define W(r, v) W_(r, 4, v, "")
#define PIN(n, level, out) {0, {LINE, n, level}, 0, out}
#define ON W(GER, 1), W(HIER, 3)
#define ZEROES(r) R(r, 0), R(r + 4, 0), R(r + 8, 0), R(r + 12, 0)
#define CHANNELS(r) W(r, 0x01010101), R(r, 0x01010101)
#define GROUP(r) CHANNELS(r), CHANNELS(r + 4), CHANNELS(r + 8), CHANNELS(r + 12)
#define CLEARED(n) W(EISR, n), PIN(n, 1, "f1"), W_(SICR, 4, n, "f0"), PIN(n, 1, ""), PIN(n, 0, "")

static const PartStep f01[] = {
	{0, {RESET, 0, 0}, 0, ""}, R(REVID, 0x4e82a900), R(CR, 0), R(GER, 0), R(GNLR, 256),
	R(SISR, 0), R(SICR, 0), R(EISR, 0), R(EICR, 0), R(HIEISR, 0), R(HIEICR, 0),
	R(VBR, 0), R(VSR, 0), R(VNR, 0), R(GPIR, NONE), R(GPVR, 0),
	ZEROES(SRSR), ZEROES(SECR), ZEROES(ESR), ZEROES(ECR),
	ZEROES(CMR), ZEROES(CMR + 16), ZEROES(CMR + 32), ZEROES(CMR + 48), ZEROES(CMR + 64), ZEROES(CMR + 80),
	R(CMR + 96, 0), R(CMR + 100, 0), R(HIPIR, NONE), R(HIPIR + 4, NONE),
	R(HINLR, 256), R(HINLR + 4, 256), R(HIER, 0), R(HIPVR, 0), R(HIPVR + 4, 0)
};

static const PartStep f02[] = {
	ON, W_(CMR + 53, 1, 2, ""), PIN(53, 1, ""), PIN(53, 0, ""),
	R(SRSR + 4, 1U << 21), R(SECR + 4, 0), R(GPIR, NONE),
	W_(EISR, 4, 53, "i1"), R(SECR + 4, 1U << 21), R(ESR + 4, 1U << 21), R(GPIR, 53)
};

static const PartStep f03[] = {
	ON, W_(CMR + 53, 1, 2, ""), W(EISR, 53), PIN(53, 1, "i1"), W_(SICR, 4, 53, "i0"),
	PIN(53, 1, ""), R(SRSR + 4, 0), PIN(53, 0, ""), PIN(53, 1, "i1"),
	{0, {RESET, 0, 0}, 0, "i0"}, R(SRSR + 4, 0), R(ESR + 4, 0), R(CMR + 52, 0),
	ON, CLEARED(0), CLEARED(64), CLEARED(100)
};

static const PartStep f04[] = {
	ON, W(CMR + 4, 0x05030305), W(ESR, 0xf0), W_(SRSR, 4, 0xf0, "i1"),
	R(GPIR, 5), W(SICR, 5), R(GPIR, 6), W(ECR, 0x40), R(GPIR, 4), W(SICR, 4), R(GPIR, 7),
	W_(SECR, 4, 0x80, "i0"), R(SRSR, 0x40), R(SECR, 0), R(ECR, 0xb0)
};

static const PartStep f05[] = {
	ON, W(CMR, 0x01000002), W(ESR, 9), W_(SRSR, 4, 9, "f1 i1"), R(GPIR, 3),
	R(HIPIR, 3), R(HIPIR + 4, 0), W_(GER, 4, 0, "f0 i0"), R(GPIR, 3)
};

static const PartStep f06[] = {
	W(VBR, 0x1000), W(VSR, 2), W(VNR, 0x1234), R(VBR, 0x1000), R(VSR, 2), R(VNR, 0x1234),
	R(GPVR, 0x1234), R(HIPVR, 0x1234), W(CMR + 4, 2), W(EISR, 4), W(SISR, 4),
	R(GPVR, 0x1040), R(HIPVR + 4, 0x1040), W(CR, 16), R(HIPVR + 4, 0x1040),
	W(VSR, 34), R(GPVR, 0x1040), W(VBR, 0xfffffff0), R(GPVR, 0x30), R(HIPVR + 4, 0x1040)
};

static const PartStep f07[] = {
	ON, W(CR, 16), W(VBR, 0x1000), W(CMR, 0x03070100), W(ESR, 14), W_(SRSR, 4, 6, "f1 i1"),
	R(HIPIR, 1), R(HIPIR + 4, 2), W(SISR, 3), R(GPIR, 1), R(HIPIR + 4, 2), R(HIPVR + 4, 0x1008),
	W(VBR, 0x2000), R(HIPVR + 4, 0x1008), R(HIPVR, 0x1004),
	W(HIPIR + 4, 0), R(HIPVR + 4, 0x200c), W(SICR, 3), R(HIPIR + 4, 3),
	W(HIPVR + 4, 0), R(HIPIR + 4, 2), W(SISR, 3), W(HIEISR, 1), R(HIPIR + 4, 3),
	W(SICR, 3), W_(HIEICR, 4, 1, "i0"), R(HIPIR + 4, 2), W(SISR, 3),
	W_(HIER, 4, 3, "i1"), R(HIPIR + 4, 3), W(SICR, 3), W(CR, 0), R(HIPIR + 4, 2),
	W(CR, 16), W(VNR, 0x1234), W_(SICR, 4, 2, "i0"), R(HIPIR + 4, NONE), W_(SISR, 4, 2, "i1"),
	R(HIPIR + 4, NONE), R(HIPVR + 4, 0x1234), R(HIPIR, 1), W(HIPIR + 4, 0), R(HIPIR + 4, 2)
};

static const PartStep f08[] = {
	ON, W(CR, 4), W(CMR, 0x03070700), W(ESR, 14), W_(SISR, 4, 1, "i1"),
	R_(HIPIR + 4, 1, 1, "i0"), R(HINLR + 4, 7), W(SISR, 2), R(HIPIR + 4, 1),
	W_(SICR, 4, 1, "i1"), R(HINLR + 4, 256), R_(HIPVR + 4, 4, 8, "i0"),
	W_(SISR, 4, 3, "i1"), R_(HIPIR + 4, 4, 3, "i0"), R(HINLR + 4, 3),
	W_(SECR, 4, 8, "i1"), W_(SECR, 4, 4, "i0"), R(HINLR + 4, 256)
};

static const PartStep f09[] = {
	ON, W(CR, 20), W(CMR, 0x03050100), W(ESR, 14), W_(SRSR, 4, 6, "f1 i1"),
	W(HINLR + 4, OVERRIDE | 7), R(HINLR + 4, 7), R(HIPIR + 4, 2), R(HINLR + 4, 7),
	W(SISR, 3), W_(HINLR + 4, 4, 0, ""), R(HINLR + 4, 5), W(HIPIR + 4, 0),
	W_(HINLR + 4, 4, 0, "i0"), R(HINLR + 4, 3), W(GNLR, 6), R(GNLR, 6),
	R_(HIPIR, 4, 1, "f0"), W(HINLR, 0), R(HINLR, 1), W_(HINLR, 4, OVERRIDE | 7, "f1"),
	W_(CR, 4, 8, "i1"), R(HINLR, 7), R(HINLR + 4, 256), R(GNLR, 256)
};

static const PartStep f10[] = {
	ON, W(CR, 8), W(CMR, 0x03050100), W(ESR, 14), W_(SISR, 4, 2, "i1"),
	R_(HIPVR + 4, 4, 8, "i0"), R(GNLR, 5), R(HINLR + 4, 256), W_(SISR, 4, 1, "f1"),
	R_(HIPIR, 4, 1, "f0"), R(GNLR, 1), R(HINLR, 256), W_(SICR, 4, 1, "i1"), R(GNLR, 256),
	W_(GNLR, 4, 0, "i0"), R(GNLR, 5), W_(SICR, 4, 2, ""), W(GNLR, 0), R(GNLR, 256)
};

static const PartStep f11[] = {
	W(VBR, 0x12345678), W_(VBR + 1, 1, 0xab, ""), W_(VBR + 2, 2, 0xcdef, ""),
	R(VBR, 0xcdefab78), R_(VBR + 1, 1, 0xab, ""), R_(VBR + 2, 2, 0xcdef, ""),
	W(CR, 16), W_(CR + 1, 1, 0, ""), R(CR, 16), W_(HIER, 1, 3, ""), W_(HIER + 2, 2, 0, ""), R(HIER, 3),
	W(CMR, 0x04030201), W_(CMR + 1, 1, 0xff, ""), W_(CMR + 2, 2, 0x2526, ""),
	R(CMR, 0x05061f01), R_(CMR + 2, 2, 0x0506, ""), W(CMR + 100, 0xffffffff), R(CMR + 100, 31),
	R_(CMR + 101, 1, 0, ""), W_(SISR + 1, 1, 0xff, ""), R(SRSR, 1),
	W_(ESR + 2, 2, 1, ""), R(ESR, 0x10000), W(HINLR, OVERRIDE | 3), W_(HINLR + 1, 1, 1, ""), R(HINLR, 256),
	GROUP(CMR), GROUP(CMR + 16), GROUP(CMR + 32), GROUP(CMR + 48), GROUP(CMR + 64), GROUP(CMR + 80),
	CHANNELS(CMR + 96), W(CMR + 100, 1), R(CMR + 100, 1),
	W(SRSR, 0xffffffff), W(SRSR + 4, 0xffffffff), W(SRSR + 8, 0xffffffff), W(SRSR + 12, 0xffffffff),
	W(ESR, 0xffffffff), W(ESR + 4, 0xffffffff), W(ESR + 8, 0xffffffff), W(ESR + 12, 0xffffffff),
	R(SRSR + 8, 0xffffffff), R(ESR + 8, 0xffffffff), R(SRSR + 12, 31), R(ESR + 12, 31), R(SECR + 12, 31)
};

static const PartStep f12[] = {
	ON, W(SISR, 101), W(SISR, 127), W(EISR, 101), W(EISR, 127), W(0x468, 0xffffffff),
	W(0x210, 0xffffffff), W(0x2c0, 0xffffffff), W(REVID, 0), R(REVID, 0x4e82a900),
	R(0x468, 0), R(0x210, 0), R(0x2c0, 0), R(GPIR, NONE), R(SRSR + 12, 0), R(ESR + 12, 0),
	W(EISR, 100), W_(SISR, 4, 100, "f1"), W(EICR, 101), W(SICR, 127), R(GPIR, 100),
	W_(EICR, 4, 100, "f0"), R(SRSR + 12, 16)
};

static const PartStep f13[] = {
	ON, W(HINLR + 4, 5), W(CMR, 0x00040506), W(ESR, 7), W(SISR, 0), W(SISR, 1),
	R(GPIR, 1), W_(SISR, 4, 2, "i1"), R(GPIR, 2), W_(GNLR, 4, 4, "i0"),
	W_(CR, 4, 12, "i1"), W_(HINLR + 4, 4, 4, "i0"), R(HINLR + 4, 4)
};

static std_bool cleared(const F *f)
{
	for (unsigned n = 0; n < LINES; n++) {
		if (f->levels[n] && !f->raw[n]) {
			return TRUE;
		}
	}
	return FALSE;
}

static std_bool waiting(const F *f)
{
	for (unsigned n = 0; n < LINES; n++) {
		if (f->raw[n] && !f->enabled[n]) {
			return TRUE;
		}
	}
	return FALSE;
}

static std_bool in_service(const F *f)
{
	if (f->mode != 1) {
		return FALSE;
	}
	for (unsigned h = FIQ; h <= IRQ; h++) {
		unsigned first = shown(f, h);
		if (first == NONE || f->fixed[h] || f->channel[first] != f->level[h]) {
			continue;
		}
		for (unsigned n = 0; n < LINES; n++) {
			if (n != first && f->raw[n] && f->enabled[n] && f->channel[n] == f->level[h]) {
				return TRUE;
			}
		}
	}
	return FALSE;
}

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 clock) \
	{ const F *f = context; (void)last; (void)clock; return (condition); }
AT(s01, cleared(f))
AT(s02, waiting(f))
AT(s03, f->held[IRQ] && f->index[IRQ] != NONE && best(f, IRQ) != NONE &&
	f->channel[best(f, IRQ)] < f->channel[f->index[IRQ]])
AT(s04, last->op == WRITE && last->a == VBR && f->held[IRQ] && f->vector[IRQ] != address(f, f->index[IRQ]))
AT(s05, in_service(f))
AT(s06, f->mode == 1 && f->fixed[IRQ] && best(f, IRQ) != NONE && !f->held[IRQ])
AT(s07, f->held[IRQ] && f->index[IRQ] == NONE)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static std_bool always(const void *f) { return f != NULL; }
static std_bool holding(const void *context)
{
	const F *f = context;
	return f->held[FIQ] || f->held[IRQ];
}

/* W06 looks up the held index on the next HINLR write in F09. */
static std_bool before_nesting(const void *context)
{
	const F *f = context;
	return f->mode == 1 && f->held[IRQ] && !f->held[FIQ] && f->fixed[IRQ];
}

static const PartBad bad[] = {
	{"C01", "raw[3]", 32, always}, {"C01", "enabled[3]", 32, always}, {"C01", "levels[3]", 32, always},
	{"C01", "channel[100]", 32, always}, {"C02", "control", 0, holding},
	{"range", "held_index[0]", 0x7fffffff, before_nesting}
};

static const PartNeedless needless[] = {
	{"limit held", "any nonzero byte holds one pair"},
	{"limit held_index", "the explicit index refusal covers every value above NONE"}
};

int main(int argc, char **argv)
{
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03),
		PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06),
		PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08), PART_SCRIPT("F09", 0, f09),
		PART_SCRIPT("F10", 0, f10), PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", 0, f12),
		PART_SCRIPT("F13", 0, f13)
	};
	static const char *const each[] = {
		"raw", "enabled", "levels", "channel", "nesting", "held", "held_index", "held_vector", NULL
	};
	static const uint32 waits[] = {0};
	static const PartStep begin[] = {ON, W(CMR, 0x03020100), W(ESR, 15), W(SRSR, 15)};
	static const PartCheck check = {
		.name = "aintc", .state = &state, .configs = 1, .open = open_world, .close = free, .instance = instance,
		.model = model, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {READ, REVID, 4}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .runs = 6, .steps = 160
	};
	return part_check_main(&check, argc, argv);
}
