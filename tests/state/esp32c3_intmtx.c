/*
 * docs/design/state/esp32c3-intmtx.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_esp32c3_intmtx.h"

#include <stdlib.h>

enum { RESET, SOURCE, READ, WRITE };
enum { M, S };
enum { SOURCES = 62, INTERRUPTS = 32 };

static void *open_controller(unsigned config, std_bool restoring)
{
	(void)config;
	(void)restoring;
	AthrillEsp32c3Intmtx *c = malloc(sizeof(*c));
	if (!c) {
		part_fail("no memory");
	}
	athrill_esp32c3_intmtx_reset(c);
	return c;
}

static void *instance(void *world)
{
	return world;
}

static void fields(void *controller, const AthrillStateIo *io)
{
	athrill_esp32c3_intmtx_fields(controller, io);
}

static const AthrillDeviceStateOps state = {
	.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(state), .type = "espressif,esp32c3-intmtx",
	.version = 1, .fields = fields
};

/* An access carries the window and offset in a, the size and value in b. */
static uint64 model(void *world, const PartEvent *e, uint64 clock)
{
	(void)clock;
	AthrillEsp32c3Intmtx *c = world;
	uint32 value = 0;
	int result = 0;
	switch (e->op) {
	case RESET:
		athrill_esp32c3_intmtx_reset(c);
		break;
	case SOURCE:
		athrill_esp32c3_intmtx_set_source(c, e->a, e->b);
		break;
	case READ:
		result = athrill_esp32c3_intmtx_read(c, e->a >> 32, e->a, e->b >> 32, &value);
		break;
	case WRITE:
		result = athrill_esp32c3_intmtx_write(c, e->a >> 32, e->a, e->b >> 32, e->b);
		break;
	}
	part_output('c', athrill_esp32c3_intmtx_chosen(c));
	part_output('e', c->eip);
	return result ? UINT64_MAX : value;
}

#define IDS(X) X(Z01) X(A01) X(L01) X(E01) X(Q01) X(Q02) X(Q03) X(Q04) \
	X(W01) X(W02) X(W03) X(W04) X(W05)
PART_LINES(IDS);

typedef struct {
	uint8 src[SOURCES], map[SOURCES];
	uint8 ena[INTERRUPTS], edge[INTERRUPTS], clear[INTERRUPTS], seen[INTERRUPTS];
	uint8 pri[INTERRUPTS], thresh, gate;
	uint32 date;
} F;

static void reset(F *f)
{
	L(Z01);
	*f = (F){ .gate = 1, .date = 0x2007210 };
}

static void start(void *context, unsigned config)
{
	(void)config;
	reset(context);
}

static uint32 bits(const uint8 *flags, unsigned count)
{
	uint32 value = 0;
	for (unsigned i = 0; i < count; i++) {
		value |= (uint32)flags[i] << i;
	}
	return value;
}

static uint32 levels(const F *f)
{
	uint32 level = 0;
	for (unsigned s = 0; s < SOURCES; s++) {
		if (f->src[s] && f->map[s] != 0) {
			level |= 1U << f->map[s];
		}
	}
	return level;
}

static void rises(F *f, uint32 before)
{
	L(E01);
	uint32 after = levels(f);
	for (unsigned i = 1; i < INTERRUPTS; i++) {
		if (!(before & (1U << i)) && (after & (1U << i)) && f->ena[i] && f->edge[i] && !f->clear[i]) {
			f->seen[i] = 1;
		}
	}
}

static uint32 pending(const F *f)
{
	uint32 level = levels(f);
	uint32 eip = 0;
	for (unsigned i = 1; i < INTERRUPTS; i++) {
		unsigned active = f->edge[i] ? f->seen[i] : (level >> i) & 1U;
		if (f->ena[i] && active && f->pri[i] > 0 && f->pri[i] >= f->thresh) {
			eip |= 1U << i;
		}
	}
	return eip;
}

static unsigned chosen(const F *f, uint32 eip)
{
	unsigned best = 0;
	for (unsigned i = 1; i < INTERRUPTS; i++) {
		if ((eip & (1U << i)) && (!best || f->pri[i] > f->pri[best])) {
			best = i;
		}
	}
	return best;
}

static uint32 read_reg(const F *f, unsigned window, unsigned d)
{
	if (window == S) {
		L(Q03);
		return f->src[50 + d / 4];
	}
	if (d / 4 < SOURCES) {
		L(Q01);
		return f->map[d / 4];
	}
	if (d == 0xf8 || d == 0xfc) {
		L(Q01);
		return d == 0xf8 ? bits(f->src, 32) : bits(f->src + 32, 30);
	}
	if (d >= 0x114 && d < 0x194) {
		L(Q02);
		return f->pri[(d - 0x114) / 4];
	}
	switch (d) {
	case 0x100:
		L(Q02);
		return f->gate;
	case 0x104:
		L(Q02);
		return bits(f->ena, 32);
	case 0x108:
		L(Q02);
		return bits(f->edge, 32);
	case 0x10c:
		L(Q02);
		return bits(f->clear, 32);
	case 0x110:
		L(Q02);
		return pending(f);
	case 0x194:
		L(Q02);
		return f->thresh;
	case 0x7fc:
		L(Q02);
		return f->date;
	default:
		L(Q04);
		return 0;
	}
}

static void write_reg(F *f, unsigned window, unsigned d, uint32 v)
{
	if (window == S) {
		L(W04);
		uint32 before = levels(f);
		f->src[50 + d / 4] = v % 2;
		rises(f, before);
		return;
	}
	if (d / 4 < SOURCES) {
		L(W01);
		uint32 before = levels(f);
		f->map[d / 4] = v % 32;
		rises(f, before);
		return;
	}
	if (d >= 0x114 && d < 0x194) {
		L(W02);
		f->pri[(d - 0x114) / 4] = v % 16;
		return;
	}
	switch (d) {
	case 0x100:
		L(W02);
		f->gate = v % 2;
		break;
	case 0x104:
		L(W02);
		for (unsigned i = 1; i < INTERRUPTS; i++) {
			f->ena[i] = (v >> i) % 2;
		}
		break;
	case 0x108:
		L(W02);
		for (unsigned i = 0; i < INTERRUPTS; i++) {
			f->edge[i] = (v >> i) % 2;
		}
		break;
	case 0x10c:
		L(W03);
		for (unsigned i = 0; i < INTERRUPTS; i++) {
			f->clear[i] = (v >> i) % 2;
			if (f->clear[i]) {
				f->seen[i] = 0;
			}
		}
		break;
	case 0x194:
		L(W02);
		f->thresh = v % 16;
		break;
	case 0x7fc:
		L(W02);
		f->date = v % 0x10000000;
		break;
	default:
		L(W05);
		break;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	(void)clock;
	(void)known;
	F *f = context;
	uint64 result = 0;
	unsigned window = e->a >> 32;
	unsigned d = e->a;
	if (e->op == RESET) {
		reset(f);
	} else if (e->op == SOURCE) {
		L(L01);
		uint32 before = levels(f);
		f->src[d] = e->b != 0;
		rises(f, before);
	} else if (e->b >> 32 != 4 || d % 4 || window > S || d >= (window == M ? 0x800U : 16U)) {
		L(A01);
		result = UINT64_MAX;
	} else if (e->op == READ) {
		result = read_reg(f, window, d);
	} else {
		write_reg(f, window, d, e->b);
	}
	uint32 eip = pending(f);
	part_output('c', chosen(f, eip));
	part_output('e', eip);
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "src", bits(f->src, 32) | (uint64)bits(f->src + 32, 30) << 32);
	for (unsigned s = 0; s < SOURCES; s++) {
		part_x(to, "map", f->map[s]);
	}
	part_x(to, "ena", bits(f->ena, 32));
	part_x(to, "edge", bits(f->edge, 32));
	part_x(to, "clear", bits(f->clear, 32));
	part_x(to, "seen", bits(f->seen, 32));
	for (unsigned i = 0; i < INTERRUPTS; i++) {
		part_x(to, "pri", f->pri[i]);
	}
	part_x(to, "thresh", f->thresh);
	part_x(to, "gate", f->gate);
	part_x(to, "date", f->date);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(!(part_value(saved, "clear") & part_value(saved, "seen")), "C01");
}

static std_bool clearing(const void *context)
{
	const F *f = context;
	return f->clear[3];
}

static uint64 due(const void *f)
{
	(void)f;
	return PART_NO_CLOCK;
}

/* The harness otherwise samples only some steps of a random run. */
static std_bool every_event(const void *f, const PartEvent *last, uint64 clock)
{
	(void)f;
	(void)last;
	(void)clock;
	return TRUE;
}

static PartEvent access_event(unsigned op, unsigned window, uint32 offset, uint32 size, uint32 value)
{
	return (PartEvent){op, (uint64)window << 32 | offset, (uint64)size << 32 | value};
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned registers[] = {0xf8, 0xfc, 0x100, 0x104, 0x108, 0x10c, 0x110, 0x194, 0x198, 0x7fc};
	const F *f = context;
	unsigned kind = part_random(random, 32);
	unsigned s = part_random(random, part_random(random, 3) ? 8 : SOURCES);
	unsigned window = M;
	unsigned offset = PART_PICK(random, registers);
	unsigned size = 4;
	uint32 value = part_random(random, UINT32_MAX);
	if (kind == 0) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind < 10) {
		if (s < 50 || s > 53) {
			return (PartEvent){SOURCE, s, !f->src[s]};
		}
		window = S;
		offset = 4 * (s - 50);
	} else if (kind < 17) {
		offset = 4 * s;
		value = part_random(random, 8);
	} else if (kind < 22) {
		offset = 0x114 + 4 * part_random(random, 8);
	} else if (kind < 25) {
		window = S;
		offset = 4 * part_random(random, 4);
	} else if (kind == 31) {
		size = part_random(random, 9);
		offset += part_random(random, 4);
	}
	unsigned op = part_random(random, 4) ? WRITE : READ;
	return access_event(op, window, offset, size, value);
}

#define ACCESS(op, window, d, size, v) {op, (uint64)(window) << 32 | (d), (uint64)(size) << 32 | (v)}
#define R(d, v) {0, ACCESS(READ, M, d, 4, 0), v, NULL}
#define W(d, v) {0, ACCESS(WRITE, M, d, 4, v), 0, NULL}
#define PIN(s, level) {0, {SOURCE, s, level}, 0, NULL}
#define SW(n, v) {0, ACCESS(WRITE, S, 4 * (n), 4, v), 0, NULL}
#define SR(n, v) {0, ACCESS(READ, S, 4 * (n), 4, 0), v, NULL}
#define IRQ(chosen, eip) {0, ACCESS(READ, M, 0x110, 4, 0), eip, "c" #chosen " e" #eip}
#define Z {0, {RESET, 0, 0}, 0, "c0 e0"}

/* F01 and F02 cover every word in both windows. */
static PartStep f01[2 * (0x800 + 16) + 64];
static PartStep f02[2 * (0x800 / 4 + 4)];
static PartStep f03[4 + 6 * SOURCES];

static void register_scripts(PartScript *scripts)
{
	static const unsigned sizes[] = {0, 1, 2, 3, 5, 8, UINT32_MAX};
	size_t reset_count = 0;
	size_t write_count = 0;
	f01[reset_count++] = (PartStep)Z;
	for (unsigned window = M; window <= S; window++) {
		unsigned end = window == M ? 0x800 : 16;
		for (unsigned d = 0; d < end; d++) {
			PartEvent read = access_event(READ, window, d, 4, 0);
			PartEvent write = access_event(WRITE, window, d, 4, UINT32_MAX);
			if (d % 4) {
				f01[reset_count++] = (PartStep){0, read, -1, NULL};
				f01[reset_count++] = (PartStep){0, write, -1, NULL};
				continue;
			}
			uint32 initial = d == 0x100 ? 1 : d == 0x7fc ? 0x2007210 : 0;
			f01[reset_count++] = (PartStep){0, read, initial, NULL};
			f02[write_count++] = (PartStep){0, write, 0, NULL};
			f02[write_count++] = (PartStep){0, read, PART_ANY, NULL};
		}
		for (unsigned op = READ; op <= WRITE; op++) {
			for (unsigned i = 0; i < PART_COUNT(sizes); i++) {
				PartEvent invalid = access_event(op, window, 0, sizes[i], UINT32_MAX);
				f01[reset_count++] = (PartStep){0, invalid, -1, NULL};
			}
			PartEvent outside = access_event(op, window, end, 4, UINT32_MAX);
			f01[reset_count++] = (PartStep){0, outside, -1, NULL};
			outside = access_event(op, window, UINT32_MAX - 3, 4, UINT32_MAX);
			f01[reset_count++] = (PartStep){0, outside, -1, NULL};
			outside = access_event(op, 2, 0, 4, UINT32_MAX);
			f01[reset_count++] = (PartStep){0, outside, -1, NULL};
		}
	}
	scripts[0] = (PartScript){"F01", 0, f01, reset_count, TRUE, FALSE};
	scripts[1] = (PartScript){"F02", 0, f02, write_count, TRUE, FALSE};
}

static void source_script(void)
{
	size_t n = 0;
	f03[n++] = (PartStep)W(0x104, 8);
	f03[n++] = (PartStep)W(0x120, 5);
	f03[n++] = (PartStep)W(0x194, 5);
	f03[n++] = (PartStep)W(0x100, 0);
	for (unsigned s = 0; s < SOURCES; s++) {
		unsigned status = s < 32 ? 0xf8 : 0xfc;
		f03[n++] = (PartStep)W(4 * s, 3);
		if (s >= 50 && s <= 53) {
			f03[n++] = (PartStep)SW(s - 50, 1);
			f03[n++] = (PartStep)SR(s - 50, 1);
		} else {
			f03[n++] = (PartStep)PIN(s, 1);
			f03[n++] = (PartStep)R(s * 4, 3);
		}
		f03[n++] = (PartStep)R(status, 1U << (s % 32));
		f03[n++] = (PartStep)IRQ(3, 8);
		if (s >= 50 && s <= 53) {
			f03[n++] = (PartStep)SW(s - 50, 0);
		} else {
			f03[n++] = (PartStep)PIN(s, 0);
		}
	}
}

static const PartStep f04[] = {
	W(0, 3), W(4, 3), W(0x104, 8), W(0x120, 2),
	PIN(0, 1), PIN(1, 1), PIN(0, 0), IRQ(3, 8), PIN(1, 0), IRQ(0, 0),
	W(0x108, 8), PIN(0, 1), W(0x10c, 8), W(0x10c, 0), PIN(1, 1), PIN(0, 0), IRQ(0, 0),
	PIN(1, 0), PIN(1, 1), IRQ(3, 8)
};

static const PartStep f05[] = {
	W(0, 3), W(4, 1), W(0x104, 10), PIN(0, 1), PIN(1, 1), IRQ(0, 0),
	W(0x120, 7), W(0x118, 6), IRQ(3, 10), W(0x118, 7), IRQ(1, 10),
	W(0x194, 7), IRQ(1, 10), W(0x120, 8), IRQ(3, 10), W(0x194, 8), IRQ(3, 8),
	W(0x194, 9), IRQ(0, 0), W(0x114, 15), W(0x194, 0), IRQ(3, 10)
};

static const PartStep f06[] = {
	W(0, 3), W(0x104, 8), W(0x120, 1), PIN(0, 1), IRQ(3, 8),
	W(0x10c, 8), IRQ(3, 8), PIN(0, 0), IRQ(0, 0), PIN(0, 1), IRQ(3, 8),
	W(0x108, 8), IRQ(0, 0), W(0x108, 0), IRQ(3, 8), Z, IRQ(0, 0)
};

static const PartStep f07[] = {
	W(0, 3), W(0x104, 8), W(0x108, 8), W(0x120, 1),
	PIN(0, 1), PIN(0, 0), IRQ(3, 8), W(0x10c, 8), IRQ(0, 0),
	PIN(0, 1), W(0x10c, 0), PIN(0, 1), IRQ(0, 0),
	PIN(0, 0), PIN(0, 1), IRQ(3, 8), W(0x10c, 8), W(0x10c, 0), PIN(0, 1), IRQ(0, 0),
	W(0x104, 0), PIN(0, 0), PIN(0, 1), W(0x104, 8), IRQ(0, 0),
	PIN(0, 0), PIN(0, 1), W(0x104, 0), IRQ(0, 0), W(0x104, 8), IRQ(3, 8)
};

static const PartStep f08[] = {
	W(0x104, 10), W(0x108, 2), W(0x118, 4), W(0x120, 5),
	W(0, 3), PIN(0, 1), IRQ(3, 8), W(0, 1), IRQ(1, 2), PIN(0, 0), IRQ(1, 2),
	W(0x10c, 2), W(0x10c, 0), W(0, 0), PIN(0, 1), IRQ(0, 0), W(0, 1), IRQ(1, 2)
};

static const PartStep f09[] = {
	W(200, 3), W(204, 3), W(208, 3), W(212, 3), W(0x104, 8), W(0x120, 1),
	SW(0, 1), SW(1, 3), SW(2, UINT32_MAX), SW(3, 1), R(0xfc, 0x3c0000), IRQ(3, 8),
	SW(0, 2), SW(1, 0), SW(2, 0), SR(0, 0), SR(3, 1), R(0xfc, 0x200000), IRQ(3, 8),
	SW(3, 0), IRQ(0, 0), W(0x108, 8), SW(1, 1), SW(1, 0), IRQ(3, 8)
};

static const PartStep f10[] = {
	W(0, 0), W(0x114, 15), W(0x104, UINT32_MAX), R(0x104, 0xfffffffe),
	W(0x108, 1), PIN(0, 1), R(0xf8, 1), IRQ(0, 0), W(0xf8, 0), W(0x110, 1), R(0xf8, 1), IRQ(0, 0)
};

int main(int argc, char **argv)
{
	PartScript scripts[] = {
		{0}, {0}, PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05),
		PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08),
		PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10)
	};
	register_scripts(scripts);
	source_script();
	static const PartStep begin[] = {
		W(0, 1), W(4, 2), W(8, 2), W(12, 3), W(0x104, 14), W(0x108, 4),
		W(0x118, 1), W(0x11c, 2), W(0x120, 3)
	};
	static const PartMoment moments[] = {{"each event", every_event}};
	static const PartBad bad[] = {{"C01", "seen", 8, clearing}};
	static const PartNeedless needless[] = {
		{"limit src", "only the first 62 bits are routed"},
		{"limit pri", "priorities are only compared"},
		{"limit thresh", "the threshold is only compared"},
		{"limit gate", "the gate is only read back"},
		{"limit date", "the date is only read back"}
	};
	static const char *const each[] = {"map", "pri", NULL};
	static const uint32 waits[] = {0};
	const PartCheck check = {
		.name = "esp32c3-intmtx", .state = &state, .configs = 1, .open = open_controller, .close = free,
		.instance = instance, .model = model, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = ACCESS(READ, M, 0x110, 4, 0), .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .runs = 6, .steps = 160
	};
	return part_check_main(&check, argc, argv);
}
