/* docs/design/state/raspimouse-light-sensors.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, LEVEL, ASK, LIGHT, RESET };
enum { FIXED, SOURCE, CONFIG_COUNT };
enum { SENSORS = 4 };
#define FAILS UINT32_MAX
static const uint32 ambient[] = {100, 200, 300, 400}, reflection[] = {1000, 2000, 3000, 4000};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_raspimouse_light_sensors_model;

typedef struct {
	void *part;
	unsigned config;
	uint32 light[SENSORS];
	const AthrillDeviceAnalogInputOps *ops;
	void *given;
	AthrillDeviceGpioEdge changed[SENSORS];
	void *whom[SENSORS];
	unsigned lines;
	AthrillDeviceNode node;
} World;

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const World *w = context;
	std_bool has = strcmp(name, "athrill,ambient-microvolt") == 0;
	*value = 1;
	if (index < SENSORS && (has || strcmp(name, "athrill,reflection-microvolt") == 0)) {
		*value = has ? ambient[index] : reflection[index];
		return has || w->config == FIXED ? 0 : -1;
	}
	return strcmp(name, "value-source") == 0 && w->config == SOURCE ? 0 : -1;
}

static sint32 light(void *context, uint32 channel, uint32 *microvolts)
{
	const World *w = context;
	part_touch();
	part_output('s', channel);
	*microvolts = w->light[channel];
	return w->light[channel] == FAILS ? -1 : 0;
}

static sint32 get_analog_input(void *context, const char *name, const AthrillDeviceAnalogInputOps **ops, void **from)
{
	static const AthrillDeviceAnalogInputOps source = {ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(source), light};
	*ops = &source;
	*from = context;
	return strcmp(name, "value-source") == 0 ? 0 : -1;
}

static sint32 provide(void *context, const AthrillDeviceAnalogInputOps *ops, void *given)
{
	World *w = context;
	w->ops = ops;
	w->given = given;
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	memset(line, 0, sizeof(*line));
	return index < SENSORS && strcmp(name, "led-gpios") == 0 ? 0 : -1;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge changed, void *whom)
{
	World *w = context;
	(void)line;
	w->changed[w->lines] = changed;
	w->whom[w->lines++] = whom;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_gpio = get_gpio, .watch_gpio = watch_gpio, .analog_input_provide = provide, .get_analog_input = get_analog_input
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/light", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {NULL, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->part) != 0 || model->connect(w->part, &connect) != 0 || model->reset(w->part) != 0) {
		part_fail("cannot create the sensors");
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

static void carry(void *from, void *to) { memcpy(((World *)to)->light, ((World *)from)->light, sizeof(uint32[SENSORS])); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint32 microvolts = 0;
	switch (e->op) {
	case TICK: return tick(w, clock);
	case LEVEL: w->changed[e->a](w->whom[e->a], e->b != 0U); return 0;
	case ASK: return w->ops->analog_input(w->given, (uint32)e->a, &microvolts) == 0 ? microvolts : UINT64_MAX;
	case LIGHT: w->light[e->a] = (uint32)e->b; return 0;
	default: return (uint64)(int64_t)model->reset(w->part);
	}
}

/* F */

#define LINES(X) X(Z01) X(L01) X(V01) X(V02) X(V03) X(U01)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	uint32 light[SENSORS];
	std_bool led[SENSORS];
} F;

static void start(void *context, unsigned config) { ((F *)context)->config = config; }

static uint64 voltage(const F *f, uint64 c)
{
	if (c > 3U) {
		L(V01);
		return UINT64_MAX;
	}
	if (!f->led[c]) {
		L(V02);
		return ambient[c];
	}
	L(V03);
	if (f->config == FIXED) {
		return ambient[c] + reflection[c];
	}
	part_output('s', c);
	return f->light[c] == FAILS ? UINT64_MAX : ambient[c] + f->light[c];
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	(void)known;
	switch (e->op) {
	case TICK: L(U01); return ATHRILL_DEVICE_NO_EVENT;
	case LEVEL: L(L01); f->led[e->a] = e->b != 0U; return 0;
	case ASK: return voltage(f, e->a);
	case LIGHT: f->light[e->a] = (uint32)e->b; return 0;
	default: L(Z01); memset(f->led, 0, sizeof(f->led)); return 0;
	}
}

static void x(const void *context, PartX *to)
{
	for (unsigned i = 0; i < SENSORS; i++) {
		part_x(to, "sensors.led", ((const F *)context)->led[i]);
	}
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }
static void conditions(const PartX *saved, const void *context, uint64 clock) { (void)saved; (void)context; (void)clock; }	/* It has none. */

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 lights[] = {0, 5, 700000, 2500000, FAILS};
	uint32 what = part_random(random, 40), channel = part_random(random, SENSORS);
	(void)context;
	if (what < 12U) {
		return (PartEvent){LEVEL, channel, part_random(random, 3) != 0U};
	}
	if (what < 18U) {
		return (PartEvent){LIGHT, channel, PART_PICK(random, lights)};
	}
	return what < 38U ? (PartEvent){ASK, part_random(random, 20) ? channel : 4U, 0} : (PartEvent){what == 38U ? TICK : RESET, 0, 0};
}

/* F01 to F03 of the document */
#define LED(channel, on) {0, {LEVEL, channel, on}, 0, ""}
#define V(channel, microvolts, outputs) {0, {ASK, channel, 0}, microvolts, outputs}
#define SEES(channel, microvolts) {0, {LIGHT, channel, microvolts}, 0, ""}
static const PartStep f01[] = {
	V(0, 100, ""), LED(0, 1), V(0, 1100, ""), V(1, 200, ""), LED(0, 0), LED(1, 1), V(0, 100, ""), V(1, 2200, ""), LED(2, 1), V(2, 3300, ""), LED(3, 1), V(3, 4400, ""),
	LED(3, 0), V(3, 400, ""), V(4, -1, ""), {0, {TICK, 0, 0}, -1, ""}
};
static const PartStep f02[] = {SEES(1, 50), V(1, 200, ""), LED(1, 1), V(1, 250, "s1"), SEES(1, 70), V(1, 270, "s1"), SEES(1, FAILS), V(1, -1, "s1"), LED(1, 0), V(1, 200, "")};
static const PartStep f03[] = {LED(2, 1), V(2, 3300, ""), {0, {RESET, 0, 0}, 0, ""}, V(2, 300, "")};
static const PartScript scripts[] = {PART_SCRIPT("F01", FIXED, f01), PART_SCRIPT("F02", SOURCE, f02), PART_SCRIPT("F03", FIXED, f03)};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->led[0] + f->led[1] + f->led[2] + f->led[3] == 1)
static const PartMoment moments[] = {{"S01", s01}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"sensors.led", NULL};
	const PartCheck check = {
		.name = "raspimouse-light-sensors", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits,
		.wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments),
		.carry = carry, .each = each
	};
	return part_check_main(&check, argc, argv);
}
