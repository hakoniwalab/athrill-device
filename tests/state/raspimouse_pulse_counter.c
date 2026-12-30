/* docs/design/state/raspimouse-pulse-counter.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, START, WRITE, READ, STOP, LEVEL, RESET };
enum { HIGH = 0x10, LOW = 0x11 };

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_raspimouse_pulse_counter_model;

typedef struct {
	void *part;
	AthrillDeviceGpioEdge changed;
	void *whom;
	AthrillDeviceNode node;
} World;

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	memset(line, 0, sizeof(*line));
	return index == 0U && strcmp(name, "pulse-gpios") == 0 ? 0 : -1;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge changed, void *whom)
{
	World *w = context;
	(void)line;
	w->changed = changed;
	w->whom = whom;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_gpio = get_gpio, .watch_gpio = watch_gpio };
	World *w = calloc(1, sizeof(*w));
	(void)config;
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->node = (AthrillDeviceNode){ .path = "/counter", .context = w };
	AthrillDeviceCreateArgs create = {NULL, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->part) != 0 || model->connect(w->part, &connect) != 0 || model->reset(w->part) != 0) {
		part_fail("cannot create the counter");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->part);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->part; }

static uint64 tick(World *w, uint64 clock)
{
	AthrillDeviceTickResult result = {0};
	if (model->tick(w->part, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
		part_fail("a wrong tick");
	}
	return result.next_event_interval;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	switch (e->op) {
	case TICK: return tick(w, clock);
	case START: return (uint64)model->i2c->start(w->part, e->a != 0U);
	case WRITE: model->i2c->write_byte(w->part, (uint8)e->a); return 0;
	case READ: return model->i2c->read_byte(w->part);
	case STOP: model->i2c->stop(w->part); return 0;
	case LEVEL: w->changed(w->whom, e->a != 0U); return 0;
	default: return (uint64)(int64_t)model->reset(w->part);
	}
}

/* F */

#define LINES(X) X(Z01) X(S01) X(W01) X(W02) X(R01) X(E01) X(P01) X(U01)
PART_LINES(LINES);

typedef struct {
	uint32 count, reg;
	std_bool told;
} F;

static void start(void *context, unsigned config) { (void)context; (void)config; }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	(void)known;
	switch (e->op) {
	case TICK: L(U01); return ATHRILL_DEVICE_NO_EVENT;
	case START: L(S01); f->told = FALSE; return 1;
	case WRITE:
		if (!f->told) {
			L(W01);
			f->reg = (uint32)e->a;
			f->told = TRUE;
		} else {
			L(W02);
			f->count = f->reg == HIGH ? (uint32)e->a * 256U + f->count % 256U : f->reg == LOW ? f->count / 256U * 256U + (uint32)e->a : f->count;
		}
		return 0;
	case READ: L(R01); return f->reg == HIGH ? f->count / 256U : f->reg == LOW ? f->count % 256U : 0U;
	case STOP: L(E01); return 0;
	case LEVEL: L(P01); f->count = (f->count + (e->a != 0U)) % 65536U; return 0;
	default: L(Z01); f->count = f->reg = 0; f->told = FALSE; return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "count", f->count);
	part_x(to, "selected", f->reg);
	part_x(to, "number_received", f->told);
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }
static void conditions(const PartX *saved, const void *context, uint64 clock) { (void)saved; (void)context; (void)clock; }	/* It has none. */

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 bytes[] = {HIGH, LOW, HIGH, LOW, 0, 0xff, 0x12};
	uint32 what = part_random(random, 40);
	(void)context;
	if (what < 12U) {
		return (PartEvent){LEVEL, part_random(random, 3) != 0U, 0};
	}
	if (what < 18U) {
		return (PartEvent){START, part_random(random, 2), 0};
	}
	if (what < 28U) {
		return (PartEvent){WRITE, PART_PICK(random, bytes), 0};
	}
	return (PartEvent){what < 36U ? READ : what < 38U ? STOP : what == 38U ? TICK : RESET, 0, 0};
}

/* F01 to F04 of the document */
#define DO(op, value) {0, {op, value, 0}, 0, ""}
#define BEGIN(read) {0, {START, read, 0}, 1, ""}
#define PULSE DO(LEVEL, 1), DO(LEVEL, 0)
#define GET(number, value) BEGIN(0), DO(WRITE, number), BEGIN(1), {0, {READ, 0, 0}, value, ""}, DO(STOP, 0)
#define SET(number, value) BEGIN(0), DO(WRITE, number), DO(WRITE, value), DO(STOP, 0)
static const PartStep f01[] = {PULSE, PULSE, PULSE, GET(LOW, 3), GET(HIGH, 0), {0, {TICK, 0, 0}, -1, ""}};
static const PartStep f02[] = {SET(HIGH, 0xff), SET(LOW, 0xfe), PULSE, GET(HIGH, 0xff), GET(LOW, 0xff), PULSE, GET(HIGH, 0), GET(LOW, 0)};
static const PartStep f03[] = {SET(LOW, 7), SET(0x12, 9), GET(0x12, 0), GET(LOW, 7), BEGIN(1), {0, {READ, 0, 0}, 7, ""}};
static const PartStep f04[] = {SET(LOW, 7), DO(RESET, 0), GET(LOW, 0)};
static const PartScript scripts[] = {PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04)};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->told && last->op == WRITE && f->reg == LOW)
AT(s02, f->count > 255U && last->op == LEVEL && last->a)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	const PartCheck check = {
		.name = "raspimouse-pulse-counter", .state = model->state, .configs = 1, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits,
		.wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments)
	};
	return part_check_main(&check, argc, argv);
}
