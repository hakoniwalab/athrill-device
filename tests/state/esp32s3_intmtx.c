/*
 * docs/design/state/esp32s3-intmtx.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_esp32s3_intmtx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { RESET, SOURCE, READ, WRITE };
enum { M, S };
enum { CORES = 2, SOURCES = 99, INTERRUPTS = 32, PROGRAM = 79 };

static void *open_matrix(unsigned config, std_bool restoring)
{
	(void)config;
	(void)restoring;
	AthrillEsp32s3Intmtx *m = malloc(sizeof(*m));
	if (!m) {
		part_fail("no memory");
	}
	athrill_esp32s3_intmtx_reset(m);
	return m;
}

static void *instance(void *world)
{
	return world;
}

static void fields(void *matrix, const AthrillStateIo *io)
{
	athrill_esp32s3_intmtx_fields(matrix, io);
}

static const AthrillDeviceStateOps state = {
	.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(state), .type = "espressif,esp32s3-intmtx",
	.version = 1, .fields = fields
};

/* An access carries the window and offset in a, the size and value in b. */
static uint64 model(void *world, const PartEvent *e, uint64 clock)
{
	(void)clock;
	AthrillEsp32s3Intmtx *m = world;
	uint32 value = 0;
	int result = 0;
	switch (e->op) {
	case RESET:
		athrill_esp32s3_intmtx_reset(m);
		break;
	case SOURCE:
		athrill_esp32s3_intmtx_set_source(m, e->a, e->b);
		break;
	case READ:
		result = athrill_esp32s3_intmtx_read(m, e->a >> 32, e->a, e->b >> 32, &value);
		break;
	case WRITE:
		result = athrill_esp32s3_intmtx_write(m, e->a >> 32, e->a, e->b >> 32, e->b);
		break;
	}
	part_output('p', athrill_esp32s3_intmtx_lines(m, 0));
	part_output('a', athrill_esp32s3_intmtx_lines(m, 1));
	return result ? UINT64_MAX : value;
}

#define IDS(X) X(Z01) X(A01) X(L01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) \
	X(W01) X(W02) X(W03) X(W04) X(O01)
PART_LINES(IDS);

typedef struct {
	uint8 src[SOURCES], map[CORES][SOURCES], gate[CORES];
	uint32 date[CORES];
} F;

static void reset(F *f)
{
	L(Z01);
	*f = (F){ .gate = {1, 1}, .date = {0x2012300, 0x2012300} };
	memset(f->map, 16, sizeof(f->map));
}

static void start(void *context, unsigned config)
{
	(void)config;
	reset(context);
}

static uint32 word(const F *f, unsigned n)
{
	uint32 value = 0;
	for (unsigned s = 32 * n; s < 32 * n + 32 && s < SOURCES; s++) {
		value |= (uint32)f->src[s] << (s % 32);
	}
	return value;
}

static uint32 lines(const F *f, unsigned core)
{
	static const uint8 inside[INTERRUPTS] = {[6] = 1, [7] = 1, [11] = 1, [15] = 1, [16] = 1, [29] = 1};
	uint32 value = 0;
	for (unsigned s = 0; s < SOURCES; s++) {
		if (f->src[s] && !inside[f->map[core][s]]) {
			value |= 1U << f->map[core][s];
		}
	}
	return value;
}

static uint32 read_reg(const F *f, unsigned window, unsigned offset)
{
	unsigned c = offset / 0x800;
	unsigned d = offset % 0x800;
	if (window == S) {
		L(Q04);
		return f->src[PROGRAM + d / 4];
	}
	if (d / 4 < SOURCES) {
		L(Q01);
		return f->map[c][d / 4];
	}
	if (d >= 0x18c && d < 0x19c) {
		L(Q02);
		return word(f, (d - 0x18c) / 4);
	}
	if (d == 0x19c || d == 0x7fc) {
		L(Q03);
		return d == 0x19c ? f->gate[c] : f->date[c];
	}
	L(Q05);
	return 0;
}

static void write_reg(F *f, unsigned window, unsigned offset, uint32 v)
{
	unsigned c = offset / 0x800;
	unsigned d = offset % 0x800;
	if (window == S) {
		L(W03);
		f->src[PROGRAM + d / 4] = v % 2;
	} else if (d / 4 < SOURCES) {
		L(W01);
		f->map[c][d / 4] = v % 32;
	} else if (d == 0x19c) {
		L(W02);
		f->gate[c] = v % 2;
	} else if (d == 0x7fc) {
		L(W02);
		f->date[c] = v % 0x10000000;
	} else {
		L(W04);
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
		f->src[d] = e->b != 0;
	} else if (e->b >> 32 != 4 || d % 4 || window > S || d >= (window == M ? 0x1000U : 16U)) {
		L(A01);
		result = UINT64_MAX;
	} else if (e->op == READ) {
		result = read_reg(f, window, d);
	} else {
		write_reg(f, window, d, e->b);
	}
	L(O01);
	part_output('p', lines(f, 0));
	part_output('a', lines(f, 1));
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < 4; i++) {
		part_x(to, "src", word(f, i));
	}
	for (unsigned c = 0; c < CORES; c++) {
		for (unsigned s = 0; s < SOURCES; s++) {
			part_x(to, "map", f->map[c][s]);
		}
		part_x(to, "gate", f->gate[c]);
		part_x(to, "date", f->date[c]);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)saved;
	(void)context;
	(void)clock;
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
	static const unsigned registers[] = {0x18c, 0x190, 0x194, 0x198, 0x19c, 0x1a0, 0x7f8, 0x7fc};
	const F *f = context;
	unsigned kind = part_random(random, 32);
	unsigned s = part_random(random, part_random(random, 3) ? 8 : SOURCES);
	unsigned core = part_random(random, CORES);
	unsigned window = M;
	unsigned offset = PART_PICK(random, registers) + 0x800 * core;
	unsigned size = 4;
	uint32 value = part_random(random, UINT32_MAX);
	if (kind == 0) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind < 12) {
		if (s < PROGRAM || s >= PROGRAM + 4) {
			return (PartEvent){SOURCE, s, !f->src[s]};
		}
		window = S;
		offset = 4 * (s - PROGRAM);
	} else if (kind < 22) {
		offset = 4 * s + 0x800 * core;
		value = part_random(random, INTERRUPTS);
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
#define PIN(s, level, out) {0, {SOURCE, s, level}, 0, out}
#define SW(n, v, out) {0, ACCESS(WRITE, S, 4 * (n), 4, v), 0, out}
#define SR(n, v) {0, ACCESS(READ, S, 4 * (n), 4, 0), v, NULL}
#define APP 0x800

/* F01 and F02 cover every word in both windows. */
static PartStep f01[2 * (0x1000 + 16) + 64];
static PartStep f02[2 * (0x1000 / 4 + 4)];
static PartStep f03[5 * SOURCES];
static PartStep f05[1 + 2 * INTERRUPTS];
static PartStep f09[2 * CORES * (SOURCES + 2)];

static uint32 after_reset(unsigned window, unsigned offset)
{
	unsigned d = offset % 0x800;
	if (window == S) {
		return 0;
	}
	return d < 4 * SOURCES ? 16 : d == 0x19c ? 1 : d == 0x7fc ? 0x2012300 : 0;
}

static void register_scripts(PartScript *scripts)
{
	static const unsigned sizes[] = {0, 1, 2, 3, 5, 8, UINT32_MAX};
	size_t reset_count = 0;
	size_t write_count = 0;
	f01[reset_count++] = (PartStep){0, {RESET, 0, 0}, 0, "p0 a0"};
	for (unsigned window = M; window <= S; window++) {
		unsigned end = window == M ? 0x1000 : 16;
		for (unsigned d = 0; d < end; d++) {
			PartEvent read = access_event(READ, window, d, 4, 0);
			PartEvent write = access_event(WRITE, window, d, 4, UINT32_MAX);
			if (d % 4) {
				f01[reset_count++] = (PartStep){0, read, -1, NULL};
				f01[reset_count++] = (PartStep){0, write, -1, NULL};
				continue;
			}
			f01[reset_count++] = (PartStep){0, read, after_reset(window, d), NULL};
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

static PartStep source_step(unsigned s, unsigned level, const char *outputs)
{
	if (s >= PROGRAM && s < PROGRAM + 4) {
		return (PartStep){0, access_event(WRITE, S, 4 * (s - PROGRAM), 4, level), 0, outputs};
	}
	return (PartStep){0, {SOURCE, s, level}, 0, outputs};
}

static void source_scripts(void)
{
	static char outputs[INTERRUPTS][16];
	size_t n = 0;
	for (unsigned s = 0; s < SOURCES; s++) {
		unsigned status = 0x18c + 4 * (s / 32);
		f03[n++] = (PartStep)W(APP + 4 * s, 3);
		f03[n++] = source_step(s, 1, "p0 a8");
		f03[n++] = (PartStep)R(status, 1U << (s % 32));
		f03[n++] = (PartStep)R(APP + status, 1U << (s % 32));
		f03[n++] = source_step(s, 0, "p0 a0");
	}
	n = 0;
	f05[n++] = (PartStep)PIN(7, 1, "p0 a0");
	for (unsigned i = 0; i < INTERRUPTS; i++) {
		std_bool inside = i == 6 || i == 7 || i == 11 || i == 15 || i == 16 || i == 29;
		snprintf(outputs[i], sizeof(outputs[i]), "p%u a0", inside ? 0U : 1U << i);
		f05[n++] = (PartStep){0, access_event(WRITE, M, 4 * 7, 4, i), 0, outputs[i]};
		f05[n++] = (PartStep)R(4 * 7, i);
	}
}

static void values_script(void)
{
	size_t n = 0;
	for (unsigned c = 0; c < CORES; c++) {
		for (unsigned s = 0; s < SOURCES; s++) {
			f09[n++] = (PartStep){0, access_event(WRITE, M, APP * c + 4 * s, 4, (s + c) % 15), 0, NULL};
		}
		f09[n++] = (PartStep){0, access_event(WRITE, M, APP * c + 0x19c, 4, 0), 0, NULL};
		f09[n++] = (PartStep){0, access_event(WRITE, M, APP * c + 0x7fc, 4, 5 + c), 0, NULL};
	}
	for (unsigned c = 0; c < CORES; c++) {
		for (unsigned s = 0; s < SOURCES; s++) {
			f09[n++] = (PartStep){0, access_event(READ, M, APP * c + 4 * s, 4, 0), (s + c) % 15, NULL};
		}
		f09[n++] = (PartStep){0, access_event(READ, M, APP * c + 0x19c, 4, 0), 0, NULL};
		f09[n++] = (PartStep){0, access_event(READ, M, APP * c + 0x7fc, 4, 0), 5 + c, NULL};
	}
}

static const PartStep f04[] = {
	W(0, 3), W(4, 3), PIN(0, 1, "p8 a0"), PIN(1, 1, "p8 a0"), PIN(0, 0, "p8 a0"), PIN(1, 0, "p0 a0")
};

static const PartStep f06[] = {
	W(4 * 98, 31), PIN(98, 1, "p2147483648 a0"), {0, ACCESS(WRITE, M, 4 * 98, 4, 0), 0, "p1 a0"},
	{0, ACCESS(WRITE, M, 4 * 98, 4, 16), 0, "p0 a0"}, {0, ACCESS(WRITE, M, 4 * 98, 4, 1), 0, "p2 a0"},
	PIN(98, 0, "p0 a0")
};

static const PartStep f07[] = {
	W(4 * 40, 2), W(APP + 4 * 40, 5), W(APP + 4 * 41, 5), PIN(40, 1, "p4 a32"), PIN(41, 1, "p4 a32"),
	PIN(40, 0, "p0 a32"), PIN(41, 0, "p0 a0")
};

static const PartStep f08[] = {
	W(4 * 79, 0), W(4 * 80, 1), W(APP + 4 * 81, 0), W(APP + 4 * 82, 1),
	SW(0, 1, "p1 a0"), SW(1, 3, "p3 a0"), SW(2, UINT32_MAX, "p3 a1"), SW(3, 1, "p3 a3"), R(0x194, 0x78000),
	SW(0, 2, "p2 a3"), SR(0, 0), SR(3, 1), SW(1, 0, "p0 a3"), SW(2, 0, "p0 a2"), SW(3, 0, "p0 a0"), R(0x194, 0)
};

int main(int argc, char **argv)
{
	PartScript scripts[] = {
		{0}, {0}, PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05),
		PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08),
		PART_SCRIPT("F09", 0, f09)
	};
	register_scripts(scripts);
	source_scripts();
	values_script();
	static const PartStep begin[] = {
		W(0, 1), W(4, 2), W(8, 2), W(12, 3), W(APP, 14), W(APP + 4, 10), W(APP + 8, 31)
	};
	static const PartMoment moments[] = {{"each event", every_event}};
	static const PartNeedless needless[] = {
		{"limit src", "only the first 99 bits are routed"},
		{"limit gate", "the gate is only read back"},
		{"limit date", "the date is only read back"}
	};
	static const char *const each[] = {"src", "map", "gate", "date", NULL};
	static const uint32 waits[] = {0};
	const PartCheck check = {
		.name = "esp32s3-intmtx", .state = &state, .configs = 1, .open = open_matrix, .close = free,
		.instance = instance, .model = model, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = ACCESS(READ, M, 0x18c, 4, 0), .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .runs = 6, .steps = 160
	};
	return part_check_main(&check, argc, argv);
}
