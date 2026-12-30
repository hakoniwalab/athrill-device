/* docs/design/state/pwm-actuator.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif

enum { TICK, PULSE, NO_PULSE, FAIL, REFUSE, RESET };
enum { MOST = 16 };

/* P */
static const struct { uint64 hz; unsigned count; std_bool trace, sink; } parameters[] = {
	{1000000, 2, TRUE, TRUE}, {2500000, 2, FALSE, TRUE}, {1000000, MOST + 1, TRUE, TRUE}, {1000000, 2, TRUE, FALSE}
};
enum { TRACE, FRACTION, FULL, ALONE, CONFIG_COUNT };

/* What the timers and the source of values do next. It belongs to neither the model nor F. */
typedef struct {
	uint64 high[MOST + 1];
	std_bool off[MOST + 1];		/* 1: not enabled. 2: enabled, but without a length */
	unsigned failing;		/* the output whose timer refuses, from 1 */
	std_bool refuse;
} Outside;

static uint32 channel_of(unsigned config, unsigned index) { return config == FULL ? 100U + index : 3U - 2U * index; }

static void outside(Outside *o, const PartEvent *e)
{
	switch (e->op) {
	case PULSE:
		o->high[e->a] = e->b;
		o->off[e->a] = 0;
		break;
	case NO_PULSE:
		o->off[e->a] = (std_bool)e->b;
		break;
	case FAIL:
		o->failing = (unsigned)e->a;
		break;
	default:
		o->refuse = (std_bool)e->a;
	}
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_pwm_actuator_model;

typedef struct {
	void *map;
	AthrillDeviceNode node;
	unsigned config;
	std_bool restoring;
	Outside outside;
	char path[128];
	long offset;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 bits_of(float32 value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static std_bool restoring(void *context) { return ((World *)context)->restoring; }
static uint64 frequency(void *context) { return parameters[((World *)context)->config].hz; }

static sint32 host_value(void *context, const char *name, const char **value)
{
	World *w = context;
	*value = w->path;
	return parameters[w->config].trace && strcmp(name, "DEVICE_CONFIG_STM32_ACTUATOR_FILE") == 0 ? 0 : -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	*data = &source;
	*size = sizeof(source);
	return parameters[((World *)context)->config].sink && strcmp(name, "value-source") == 0 ? 0 : -1;
}

static sint32 sample(void *context, uint32 channel, AthrillDevicePwmSample *value)
{
	World *w = world_of(context);
	unsigned i = 0;
	while (channel_of(w->config, i) != channel) {
		i++;
	}
	part_output('s', channel);
	if (w->outside.failing == i + 1U) {
		return -1;
	}
	*value = (AthrillDevicePwmSample){w->outside.off[i] != 1, w->outside.off[i] == 2 ? 0U : 20000U, w->outside.high[i]};
	return 0;
}

static sint32 get_pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *channel)
{
	static const AthrillDevicePwmProviderOps ops = {.sample = sample};
	World *w = context;
	*channel = (AthrillDevicePwmChannel){&ops, w, channel_of(w->config, index)};
	return strcmp(name, "pwms") == 0 && index < parameters[w->config].count ? 0 : -1;
}

static sint32 output(void *context, const float32 *values, uint32 count)
{
	World *w = world_of(context);
	part_output('n', count);
	for (uint32 i = 0; i < count; i++) {
		part_output('v', bits_of(values[i]));
	}
	return w->outside.refuse ? -1 : 0;
}

static sint32 get_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {.struct_size = sizeof(ops), .actuator_output = output};
	(void)name;
	*source = (AthrillDeviceValueSource){&ops, context};
	return 0;
}

static void *open_world(unsigned config, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_property = get_property};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .restoring = restoring,
		.time_frequency_hz = frequency, .host_value = host_value
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = get_source, .get_pwm = get_pwm
	};
	static unsigned number;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->restoring = restore;
	(void)snprintf(w->path, sizeof(w->path), "%s/actuator-%ld-%u", TEST_TMP_DIR, (long)getpid(), number++);
	w->node = (AthrillDeviceNode){.path = "/actuator", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->map) != 0 || model->connect(w->map, &connect) != 0 || model->reset(w->map) != 0) {
		part_fail("cannot create the map");
	}
	w->restoring = FALSE;
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->map);
	if (parameters[w->config].trace) {
		(void)remove(w->path);
	}
	free(w);
}

static void *instance(void *world) { return ((World *)world)->map; }
static void carry(void *from, void *to) { ((World *)to)->outside = ((World *)from)->outside; }

/* The lines that are new in the file */
static void read_trace(World *w)
{
	unsigned index, channel;
	unsigned long long pulse;
	double command;
	FILE *file = fopen(w->path, "r");
	if (file == NULL || fseek(file, w->offset, SEEK_SET) != 0) {
		part_fail("the trace is not there");
	}
	while (fscanf(file, "output=%u channel=%u pulse_us=%llu command=%lf\n", &index, &channel, &pulse, &command) == 4) {
		part_output('o', index);
		part_output('c', channel);
		part_output('p', pulse);
		part_output('m', (uint64)llround(command * 1000000.0));
	}
	w->offset = ftell(file);
	(void)fclose(file);
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {.contract = ATHRILL_DEVICE_TICK_NONE};
	sint32 answer;
	switch (e->op) {
	case TICK:
		answer = model->tick(w->map, clock, &result);
		part_output('d', result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip &&
			result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
		if (parameters[w->config].trace) {
			read_trace(w);
		}
		return (uint64)(int64_t)answer;
	case RESET:
		return (uint64)(int64_t)model->reset(w->map);
	default:
		outside(&w->outside, e);
		return 0;
	}
}

/* F */

#define LINES(X) X(Z01) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08)
PART_LINES(LINES);

typedef struct {
	unsigned config, count;
	Outside outside;
	uint64 pulse[MOST];
	float32 command[MOST];
} F;

static void reset(F *f)
{
	L(Z01);
	for (unsigned i = 0; i < MOST; i++) {
		f->pulse[i] = UINT64_MAX;
		f->command[i] = 0;
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->count = parameters[config].count < MOST ? parameters[config].count : MOST;
	reset(f);
}

static float32 command_of(uint64 pulse)
{
	float32 value = ((float32)pulse - 1000.0F) / 1000.0F;
	return value > 1.0F ? 1.0F : value > 0.0F ? value : 0.0F;
}

static sint32 tick(F *f, unsigned *traced)
{
	uint64 hz = parameters[f->config].hz;
	std_bool changed = FALSE;
	for (unsigned i = 0; i < f->count; i++) {
		uint64 high = f->outside.high[i], pulse = 0;
		L(D02);
		part_output('s', channel_of(f->config, i));
		if (f->outside.failing == i + 1U) {
			return -1;
		}
		L(D03);
		if (!f->outside.off[i]) {
			pulse = high / hz * 1000000U + high % hz * 1000000U / hz;
		}
		L(D04);
		float32 command = command_of(pulse);
		if (pulse != f->pulse[i]) {
			L(D05);
			f->pulse[i] = pulse;
			*traced |= 1U << i;
		}
		if (command != f->command[i]) {
			L(D06);
			f->command[i] = command;
			changed = TRUE;
		}
	}
	if (changed && parameters[f->config].sink) {
		L(D07);
		part_output('n', f->count);
		for (unsigned i = 0; i < f->count; i++) {
			part_output('v', bits_of(f->command[i]));
		}
		return f->outside.refuse ? -1 : 0;
	}
	L(D08);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	unsigned traced = 0;
	(void)clock;
	(void)known;
	if (e->op == RESET) {
		reset(f);
		return 0;
	}
	if (e->op != TICK) {
		outside(&f->outside, e);
		return 0;
	}
	L(D01);
	sint32 result = tick(f, &traced);
	part_output('d', 1);
	/* The test reads the file after the tick */
	for (unsigned i = 0; parameters[f->config].trace && i < f->count; i++) {
		if (traced >> i & 1U) {
			part_output('o', i + 1U);
			part_output('c', channel_of(f->config, i));
			part_output('p', f->pulse[i]);
			part_output('m', (uint64)llround((double)f->command[i] * 1000000.0));
		}
	}
	return (uint64)(int64_t)result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < f->count; i++) {
		part_x(to, "pulses", f->pulse[i]);
		part_x(to, "commands", bits_of(f->command[i]));
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	for (unsigned i = 0; i < f->count; i++) {
		char name[16];
		(void)snprintf(name, sizeof(name), "pulses[%u]", i);
		uint64 pulse = part_value(saved, name);
		(void)snprintf(name, sizeof(name), "commands[%u]", i);
		PART_CHECK(part_value(saved, name) == bits_of(pulse == UINT64_MAX ? 0.0F : command_of(pulse)), "C01");
	}
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 pulses[] = {0, 1, 999, 1000, 1001, 1250, 1500, 1999, 2000, 2001, 3752, 3753, 5000};
	const F *f = context;
	uint32 index = part_random(r, f->count);
	switch (part_random(r, 20)) {
	case 0: {
		unsigned op = part_random(r, 6) ? FAIL : RESET;
		return (PartEvent){op, part_random(r, 2) ? 0 : index + 1U, 0};
	}
	case 1:
		return (PartEvent){REFUSE, part_random(r, 2), 0};
	case 2:
		return (PartEvent){NO_PULSE, index, part_random(r, 2) + 1U};
	case 3:
		return (PartEvent){FAIL, 0, 0};
	case 4: case 5: case 6: case 7: case 8: case 9:
		return (PartEvent){TICK, 0, 0};
	default:
		return (PartEvent){PULSE, index, part_random(r, 3) ? PART_PICK(r, pulses) : part_random(r, 10000)};
	}
}

/* The table of the specification. The time is what passes before the step. */

#define P(index, high) {0, {PULSE, index, high}, 0, ""}
#define OFF(index, how) {0, {NO_PULSE, index, how}, 0, ""}
#define FAILS(index) {0, {FAIL, index, 0}, 0, ""}
#define REFUSES(yes) {0, {REFUSE, yes, 0}, 0, ""}
#define T(result, outputs) {1, {TICK, 0, 0}, result, outputs}
#define CLEAR {0, {RESET, 0, 0}, 0, ""}
/* As float32: 0.25 1048576000, 0.5 1056964608, 1 1065353216 */

static const PartStep f01[] = {
	P(1, 1000), T(0, "s3 s1 d1 o1 c3 p0 m0 o2 c1 p1000 m0"), T(0, "s3 s1 d1"), CLEAR, T(0, "s3 s1 d1 o1 c3 p0 m0 o2 c1 p1000 m0")
};
static const PartStep f02[] = {
	P(0, 1500), P(1, 2000), T(0, "s3 s1 n2 v1056964608 v1065353216 d1 o1 c3 p1500 m500000 o2 c1 p2000 m1000000"),
	P(1, 2100), T(0, "s3 s1 d1 o2 c1 p2100 m1000000"), T(0, "s3 s1 d1"),
	P(0, 999), P(1, 1250), T(0, "s3 s1 n2 v0 v1048576000 d1 o1 c3 p999 m0 o2 c1 p1250 m250000")
};
static const PartStep f03[] = {
	P(0, 1500), P(1, 2000), T(0, NULL), OFF(0, 1), OFF(1, 2), T(0, "s3 s1 n2 v0 v0 d1 o1 c3 p0 m0 o2 c1 p0 m0")
};
static const PartStep f03_alone[] = {P(0, 1500), P(1, 2000), T(0, "s3 s1 d1 o1 c3 p1500 m500000 o2 c1 p2000 m1000000")};
static const PartStep f04[] = {
	P(0, 1250), FAILS(2), T(-1, "s3 s1 d1 o1 c3 p1250 m250000"), FAILS(0), T(0, "s3 s1 d1 o2 c1 p0 m0"),
	P(1, 1500), T(0, "s3 s1 n2 v1048576000 v1056964608 d1 o2 c1 p1500 m500000")
};
static const PartStep f05[] = {
	P(0, 3750), REFUSES(1), T(-1, "s3 s1 n2 v1056964608 v0 d1"), T(0, "s3 s1 d1"), P(1, 5000),
	T(-1, "s3 s1 n2 v1056964608 v1065353216 d1")
};
/* 1500.8 and 1501.2 us */
static const PartStep f06[] = {P(0, 3752), T(0, "s3 s1 n2 v1056964608 v0 d1"), P(0, 3753), T(0, "s3 s1 n2 v1056981385 v0 d1")};
#define SIXTEEN "s100 s101 s102 s103 s104 s105 s106 s107 s108 s109 s110 s111 s112 s113 s114 s115 "
#define ONE(i, high) P(i, high), T(0, NULL), T(0, SIXTEEN "d1")
static const PartStep f07[] = {
	T(0, NULL), T(0, SIXTEEN "d1"), ONE(15, 1750), ONE(0, 1750), ONE(1, 1750), ONE(2, 1750), ONE(3, 1750), ONE(4, 1750),
	ONE(5, 1750), ONE(6, 1750), ONE(7, 1750), ONE(8, 1750), ONE(9, 1750), ONE(10, 1750), ONE(11, 1750), ONE(12, 1750),
	ONE(13, 1750), ONE(14, 1750), P(16, 1900), T(0, SIXTEEN "d1")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", TRACE, f01), PART_SCRIPT("F02", TRACE, f02), PART_SCRIPT("F03", TRACE, f03),
	PART_SCRIPT("F03 no sink", ALONE, f03_alone), PART_SCRIPT("F04", TRACE, f04), PART_SCRIPT("F05", FRACTION, f05),
	PART_SCRIPT("F06", FRACTION, f06), PART_SCRIPT("F07", FULL, f07)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, last->op == TICK && f->pulse[1] > 2000 && f->pulse[1] != UINT64_MAX && f->command[0] == 0.5F)
AT(s02, last->op == TICK && f->outside.failing == 2 && f->pulse[1] == UINT64_MAX && f->command[0] != 0)
AT(s03, last->op == TICK && f->outside.refuse && f->command[0] != 0)

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}};

static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "commands[0]", 0x7fc00000, always}, {"C01", "commands[1]", 0xff800000, always}, {"C01", "pulses[0]", 1600, always}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 1000};
	static const char *const each[] = {"pulses", "commands", NULL};
	const PartCheck check = {
		.name = "pwm-actuator", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .runs = 3 * CONFIG_COUNT, .steps = 150
	};
	return part_check_main(&check, argc, argv);
}
