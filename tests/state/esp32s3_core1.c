/*
 * docs/design/state/esp32s3-core1.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_esp32s3_core1.h"

#include <stdlib.h>

enum { RESET, READ, WRITE };

static void *open_control(unsigned config, std_bool restoring)
{
	(void)config;
	(void)restoring;
	AthrillEsp32s3Core1 *c = malloc(sizeof(*c));
	if (!c) {
		part_fail("no memory");
	}
	athrill_esp32s3_core1_reset(c);
	return c;
}

static void *instance(void *world)
{
	return world;
}

static void fields(void *control, const AthrillStateIo *io)
{
	athrill_esp32s3_core1_fields(control, io);
}

static const AthrillDeviceStateOps state = {
	.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(state), .type = "espressif,esp32s3-core1",
	.version = 1, .fields = fields
};

/* An access carries the offset in a, the size and value in b. */
static uint64 model(void *world, const PartEvent *e, uint64 clock)
{
	(void)clock;
	AthrillEsp32s3Core1 *c = world;
	uint32 value = 0;
	int result = 0;
	if (e->op == RESET) {
		athrill_esp32s3_core1_reset(c);
	} else if (e->op == READ) {
		result = athrill_esp32s3_core1_read(c, e->a, e->b >> 32, &value);
	} else {
		result = athrill_esp32s3_core1_write(c, e->a, e->b >> 32, e->b);
	}
	part_output('m', athrill_esp32s3_core1_mode(c));
	return result ? UINT64_MAX : value;
}

#define IDS(X) X(Z01) X(A01) X(Q01) X(W01) X(O01)
PART_LINES(IDS);

typedef struct {
	uint32 control, message;
} F;

static void start(void *context, unsigned config)
{
	(void)config;
	L(Z01);
	*(F *)context = (F){4, 0};
}

static unsigned mode(const F *f)
{
	switch (f->control) {
	case 2:
		return ATHRILL_ESP32S3_CORE1_RUNS;
	case 0:
	case 1:
	case 3:
		return ATHRILL_ESP32S3_CORE1_STANDS;
	default:
		return ATHRILL_ESP32S3_CORE1_RESET;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	(void)clock;
	(void)known;
	F *f = context;
	uint64 result = 0;
	uint32 v = (uint32)e->b;
	if (e->op == RESET) {
		start(f, 0);
	} else if (e->b >> 32 != 4 || (e->a != 0 && e->a != 4)) {
		L(A01);
		result = UINT64_MAX;
	} else if (e->op == READ) {
		L(Q01);
		result = e->a ? f->message : f->control;
	} else {
		L(W01);
		if (e->a) {
			f->message = v;
		} else {
			f->control = v % 8;
		}
	}
	L(O01);
	part_output('m', mode(f));
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "control", f->control);
	part_x(to, "message", f->message);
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

static std_bool every_event(const void *f, const PartEvent *last, uint64 clock)
{
	(void)f;
	(void)last;
	(void)clock;
	return TRUE;
}

static PartEvent event(PartRandom *random, const void *context)
{
	(void)context;
	unsigned kind = part_random(random, 16);
	unsigned offset = 4 * part_random(random, 2);
	unsigned size = 4;
	uint32 value = part_random(random, 2) ? part_random(random, 8) : part_random(random, UINT32_MAX);
	if (kind == 0) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind == 1) {
		offset = part_random(random, 12);
		size = part_random(random, 9);
	}
	return (PartEvent){kind < 6 ? READ : WRITE, offset, (uint64)size << 32 | value};
}

#define R(d, size, result) {0, {READ, d, (uint64)(size) << 32}, result, NULL}
#define W(d, size, v, result) {0, {WRITE, d, (uint64)(size) << 32 | (v)}, result, NULL}
#define C(v, out) {0, {WRITE, 0, UINT64_C(4) << 32 | (v)}, 0, out}
#define Z {0, {RESET, 0, 0}, 0, "m2"}

static const PartStep f01[] = {
	Z, R(0, 4, 4), R(4, 4, 0), R(1, 4, -1), R(2, 4, -1), R(3, 4, -1), R(5, 4, -1), R(8, 4, -1),
	R(0, 0, -1), R(0, 1, -1), R(0, 2, -1), R(4, 8, -1), W(8, 4, 2, -1), W(0, 1, 2, -1), W(0, 2, 2, -1),
	W(4, 1, 2, -1), W(6, 2, 2, -1), R(0, 4, 4), R(4, 4, 0)
};
static const PartStep f02[] = {
	C(0, "m1"), C(1, "m1"), C(2, "m0"), C(3, "m1"), C(4, "m2"), C(5, "m2"), C(6, "m2"), C(7, "m2"), C(2, "m0"), Z
};
static const PartStep f03[] = {
	W(0, 4, UINT32_MAX, 0), R(0, 4, 7), W(4, 4, UINT32_MAX, 0), R(4, 4, UINT32_MAX), W(0, 4, 0xfffffff8, 0), R(0, 4, 0),
	W(4, 4, 0x40000400, 0), R(4, 4, 0x40000400), Z, R(0, 4, 4), R(4, 4, 0)
};

int main(int argc, char **argv)
{
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03)
	};
	static const PartMoment moments[] = {{"each event", every_event}};
	static const PartNeedless needless[] = {{"limit control", "only its bits are looked at"}};
	static const uint32 waits[] = {0};
	const PartCheck check = {
		.name = "esp32s3-core1", .state = &state, .configs = 1, .open = open_control, .close = free,
		.instance = instance, .model = model, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {READ, 0, UINT64_C(4) << 32}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments),
		.needless = needless, .needless_count = PART_COUNT(needless), .runs = 6, .steps = 160
	};
	return part_check_main(&check, argc, argv);
}
