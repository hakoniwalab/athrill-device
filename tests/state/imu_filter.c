/* docs/design/state/imu-filter.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "imu_filter.h"

#include <stdio.h>
#include <stdlib.h>

#define LINES(X) X(D01) X(D02) X(D03) X(H01) X(H02) X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(P01) X(P02) X(P03) X(P04) \
	X(Q01) X(Q02)
PART_LINES(LINES);
#define IMU_LINE(id) L(id)
#include "imu_formula.h"

enum { READ, AIR, KEEP, CLEAR };

/* P. The rate is 1000 Hz: a step has 4 clocks of 4000 a second. A chip gives these when it sets a filter up. */
static const struct { uint8 order[2]; float32 cutoff[2]; unsigned stages; std_bool gyro, simple; } parameters[] = {
	{{1}, {250}, 1, FALSE, FALSE}, {{2}, {250}, 1, FALSE, FALSE}, {{3, 2}, {100, 40}, 2, TRUE, FALSE},
	{{2}, {600}, 1, TRUE, FALSE}, {{0, 2}, {100, 0}, 2, FALSE, FALSE}, {{2}, {250}, 1, FALSE, TRUE}
};
enum { FIRST, SECOND, CASCADE, TOO_FAST, NONE, SIMPLE, CONFIG_COUNT };
enum { STEP = 4, ALWAYS = 1U << 30 };

static void outside(Air *a, const PartEvent *e)
{
	if (e->op == AIR) {
		a->kind = (unsigned)e->a;
		a->at = e->b;
	} else {
		a->keep = e->a;
	}
}

static void told(const float32 *value)
{
	part_output('x', bits_of(value[0]));
	part_output('y', bits_of(value[1]));
	part_output('z', bits_of(value[2]));
}

/* The model and what is around it. The filter is part of a chip, so that the test gives it a state of its own. */

typedef struct {
	ImuFilterStream stream;
	unsigned config;
	Air air;
} World;

static void fields(void *instance, const AthrillStateIo *io) { imu_filter_state(instance, io); }
static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "test,imu-filter", 1, NULL, fields, NULL, NULL
};

static sint32 sample(void *context, AthrillDeviceSensorSample *value)
{
	part_touch();
	return air_latest(&((World *)context)->air, value);
}

static sint32 sample_at(void *context, uint64 time, AthrillDeviceSensorSample *value)
{
	part_touch();
	return air_history(&((World *)context)->air, time, value);
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->air = (Air){.keep = ALWAYS, .simple = parameters[config].simple};
	imu_filter_configure(&w->stream, 0, STEP, 1000.0F, parameters[config].order, parameters[config].cutoff,
		parameters[config].stages);
	return w;
}

static void *instance(void *world) { return &((World *)world)->stream; }
static void carry(void *from, void *to) { ((World *)to)->air = ((World *)from)->air; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	static const AthrillDeviceValueProviderOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.sensor_sample = sample, .sensor_sample_at = sample_at
	};
	static const AthrillDeviceValueProviderOps old = {.sensor_sample = sample};
	World *w = world;
	AthrillDeviceValueSource source = {parameters[w->config].simple ? &old : &ops, w};
	float32 value[3];
	w->air.now = clock;
	switch (e->op) {
	case READ:
		imu_filter_sample(&w->stream, &source, e->a < clock ? clock - e->a : 0U,
			parameters[w->config].gyro ? IMU_FILTER_GYRO : IMU_FILTER_ACCEL, value);
		told(value);
		break;
	case CLEAR:
		imu_filter_reset(&w->stream, clock);
		break;
	default:
		outside(&w->air, e);
	}
	return 0;
}

/* F is in imu_formula.h */

typedef struct {
	unsigned config;
	Air air;
	Filter filter;
} F;

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->air = (Air){.keep = ALWAYS, .simple = parameters[config].simple};
	filter_design(&f->filter, 0, STEP, 1000.0F, parameters[config].stages, parameters[config].order,
		parameters[config].cutoff);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	float32 value[3];
	f->air.now = clock;
	switch (e->op) {
	case READ:
		filter_read(&f->filter, &f->air, e->a < clock ? clock - e->a : 0U, parameters[f->config].gyro, value, known);
		told(value);
		break;
	case CLEAR:
		filter_clear(&f->filter);
		f->filter.begin = clock;
		break;
	default:
		outside(&f->air, e);
	}
	return 0;
}

static void x(const void *context, PartX *to) { filter_x(&((const F *)context)->filter, to); }

static uint64 saved_of(const PartX *saved, const char *member, unsigned index)
{
	char name[16];
	(void)snprintf(name, sizeof(name), "%s[%u]", member, index);
	return part_value(saved, name);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	std_bool primed = part_value(saved, "initialized") != 0U;
	PART_CHECK(primed ? part_value(saved, "reached") <= clock : part_value(saved, "reached") == 0U, "C01");
	for (unsigned i = 0; i < 3U * f->filter.count; i++) {
		PART_CHECK(primed || (saved_of(saved, "x1", i) | saved_of(saved, "x2", i) | saved_of(saved, "y1", i) |
			saved_of(saved, "y2", i)) == 0U, "C01");
		PART_CHECK(i < 3U || (saved_of(saved, "x1", i) == saved_of(saved, "y1", i - 3U) &&
			saved_of(saved, "x2", i) == saved_of(saved, "y2", i - 3U)), "C02");
	}
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 keeps[] = {0, 1, 3, 4, 9, 40, ALWAYS, ALWAYS, ALWAYS}, back[] = {0, 0, 0, 0, 0, 1, 4, 13};
	const F *f = context;
	switch (part_random(r, 16)) {
	case 0: {
		uint32 kind = part_random(r, AIR_KINDS);
		return (PartEvent){AIR, kind, f->air.now - (f->air.now < 9U ? 0U : part_random(r, 10))};
	}
	case 1: case 2:
		return (PartEvent){KEEP, PART_PICK(r, keeps), 0};
	case 3:
		return (PartEvent){part_random(r, 4) ? READ : CLEAR, 0, 0};
	default:
		return (PartEvent){READ, PART_PICK(r, back), 0};
	}
}

/* The table of the specification. The time is what passes before the step. The values are float32: 9.80665 is ONE. */

#define ONE "1092414540"
#define HALF "1084025932"	/* and with a minus 3231509580 */
#define T(wait, back, outputs) {wait, {READ, back, 0}, 0, outputs}
#define A(kind, at) {0, {AIR, kind, at}, 0, ""}
#define K(clocks) {0, {KEEP, clocks, 0}, 0, ""}

static const PartStep f01[] = {
	A(AIR_STEP, 4),
	T(0, 0, "h0 h0 x0 y0 z0"),
	T(4, 0, "h4 h4 x1084024842 y3223119882 z0"),
	T(3, 0, "x1084024842 y3223119882 z0"),
	T(1, 0, "h8 h8 x1092413450 y3231508490 z0"),
	T(0, 0, "x1092413450 y3231508490 z0"),
	T(0, 4, "h4 h0 h4 h4 x1084024842 y3223119882 z0")
};
static const PartStep f02[] = {
	A(AIR_STEP, 5),
	T(0, 0, NULL),
	K(3),
	T(8, 0, "h4 h8 h0 h4 h6 h5 h5 x1092413450 y3231508490 z0"),
	T(1, 0, "h9 h9 x1092413450 y3231508490 z0")
};
static const PartStep f03[] = {
	A(AIR_STEP, 5),
	T(0, 0, NULL),
	K(0),
	T(8, 0, "h4 h8 h8 l8 x1092413450 y3231508490 z0"),
	T(4, 0, "h12 h12 l12 x1092413450 y3231508490 z0"),
	K(ALWAYS),
	A(AIR_STEP, 12),
	T(0, 0, "h12 h0 h4 h4 h8 h12 x1084024842 y3223119882 z0")
};
static const PartStep f04[] = {
	A(AIR_STEP, 4),
	T(0, 0, NULL),
	T(4, 0, NULL),
	{4, {READ, 0, 0}, 0, NULL}
};
static const PartStep f05[] = {
	A(AIR_STEP, 4),
	T(4, 0, "h4 x1092413450 y3231508490 z0"),
	K(0),
	T(4, 0, "h8 l8 x1092413450 y3231508490 z0")
};
static const PartStep f06[] = {
	A(AIR_STEP, 4),
	T(4, 0, "l4 x1092413450 y3231508490 z0")
};
static const PartStep f07[] = {
	A(AIR_STEP, 4),
	{6, {CLEAR, 0, 0}, 0, ""},
	T(0, 0, "h6 h6 x1092413450 y3231508490 z0"),
	A(AIR_STEP, 8),
	T(4, 0, "h10 h10 x1092413450 y3231508490 z0")
};
static const PartStep f08[] = {
	A(AIR_STEP, 4),
	T(0, 0, NULL),
	T(4, 0, NULL),
	T(4, 0, NULL),
	T(4, 0, NULL),
	T(4, 0, NULL),
	T(4, 0, NULL)
};
static const PartStep f09[] = {
	{6, {CLEAR, 0, 0}, 0, ""},
	A(AIR_STEP, 6),
	T(0, 2, "h4 h6 x1092413450 y3231508490 z0"),
	T(0, 0, "x1092413450 y3231508490 z0")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", FIRST, f01),
	PART_SCRIPT("F02", FIRST, f02),
	PART_SCRIPT("F03", FIRST, f03),
	PART_SCRIPT("F04", SECOND, f04),
	PART_SCRIPT("F05", NONE, f05),
	PART_SCRIPT("F06", SIMPLE, f06),
	PART_SCRIPT("F07", FIRST, f07),
	PART_SCRIPT("F08", CASCADE, f08),
	PART_SCRIPT("F09", FIRST, f09)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, last->op == READ && f->filter.primed && f->filter.reached == 4 && f->config == FIRST)
AT(s02, last->op == CLEAR && f->filter.begin > 0)
AT(s03, last->op == READ && last->a > 0 && f->filter.primed)
AT(s04, last->op == READ && !f->filter.primed && f->filter.count > 0 && t > 0 && !f->air.simple)
AT(s05, last->op == READ && f->config == CASCADE && f->filter.reached >= 12)

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}};
static const PartKnown known[] = {{"N1", "#329"}};

static std_bool primed(const void *context) { return ((const F *)context)->filter.primed; }
static std_bool moved(const void *context) { return ((const F *)context)->filter.reached > 0U; }
static std_bool chained(const void *context)
{
	const F *f = context;
	return f->config == CASCADE && f->filter.primed;
}
static const PartBad bad[] = {
	{"C01", "initialized", 0, moved}, {"C01", "reached", UINT64_MAX, primed}, {"C02", "y1", 0x7fc00000, chained},
	{"C02", "y2", 0x7fc00000, chained}
};

/* Numbers that do not come from the formulas above: a step at a quarter of the rate worked out by hand, and how much a
 * Butterworth filter leaves of a sine */
static void near(const char *what, double value, double expected)
{
	if (fabs(value - expected) > 2e-4) {
		part_fail("%s: %f, expected %f", what, value, expected);
	}
}

static void numbers(void)
{
	static const float32 quarter = 250, slow = 100;
	static const double answers[] = {0.292893, 0.878680, 1.121320, 1.020815};
	const double pi = 3.14159265358979;
	Filter f;
	uint8 order = 2;
	filter_design(&f, 0, STEP, 1000.0F, 1, &order, &quarter);
	for (unsigned i = 0; i < PART_COUNT(answers); i++) {
		filter_step(&f, (const float32[3]){1, 0, 0});
		near("a step", f.section[0].y1[0], answers[i]);
	}
	for (order = 1; order <= 3U; order++) {
		for (unsigned bin = 0; bin <= 200U; bin += 25U) {	/* of 512 */
			double sum[2] = {0, 0}, part = tan(pi * bin / 512) / tan(pi * slow / 1000);
			filter_design(&f, 0, STEP, 1000.0F, 1, &order, &slow);
			for (unsigned n = 0; n < 2560U; n++) {
				double at = 2 * pi * bin * n / 512;
				filter_step(&f, (const float32[3]){(float32)cos(at), 0, 0});
				if (n >= 2048U) {
					sum[0] += f.section[f.count - 1U].y1[0] * cos(at) / 256;
					sum[1] += f.section[f.count - 1U].y1[0] * sin(at) / 256;
				}
			}
			near("a sine", hypot(sum[0], sum[1]) / (bin == 0U ? 2 : 1), 1 / sqrt(1 + pow(part, 2.0 * order)));
		}
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 1, 3, 4, 4, 4, 8, 100};
	const PartCheck check = {
		.name = "imu-filter", .state = &state, .configs = CONFIG_COUNT, .open = open_world, .close = free,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {READ, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.more = numbers, .runs = 10 * CONFIG_COUNT, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
