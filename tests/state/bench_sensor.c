/* docs/design/state/bench-sensor.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { SENSOR, GPS, OUTPUT, RESET, NOTHING };

/* P. The text of DEVICE_CONFIG_STM32_SENSOR_BENCH, or NULL */
static const struct { uint64 hz; const char *setting; } parameters[] = {
	{2000000, NULL}, {2000000, "1"}, {500000, "0x1"}, {216000000, "2x"}, {2000000, "0"}, {2000000, "yes"}
};
enum { MISSING, ON, SLOW, FAST, ZERO, TEXT, CONFIG_COUNT };

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bench_sensor_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	unsigned config;
	uint64 clock;
} World;

static uint64 time_now(void *context)
{
	part_touch();
	part_output('c', 0);
	return ((World *)context)->clock;
}

static uint64 frequency(void *context) { return parameters[((World *)context)->config].hz; }

static sint32 host_value(void *context, const char *name, const char **value)
{
	*value = parameters[((World *)context)->config].setting;
	return *value != NULL && strcmp(name, "DEVICE_CONFIG_STM32_SENSOR_BENCH") == 0 ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node)};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .host_value = host_value
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->node = (AthrillDeviceNode){.path = "/bench", .ops = &node, .context = w};
	w->config = config;
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	if (model->create(&create, &w->chip) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the source of values");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }

static uint64 bits_of(float32 value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

/* The model fills all of a sample, so the test gives it one that is full of something else. The result is one value of it,
 * all others are told. */
static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceSensorSample sample;
	AthrillDeviceGpsSample gps;
	const uint8 *bytes = (const uint8 *)&gps;
	static const float32 commands[2] = {0.5F, 1.0F};
	uint64 rest = 0;
	w->clock = clock;
	switch (e->op) {
	case SENSOR:
		memset(&sample, 0xa5, sizeof(sample));
		if (model->values->sensor_sample(w->chip, e->a ? &sample : NULL) != 0) {
			return UINT64_MAX;
		}
		for (unsigned i = 0; i < 3U; i++) {
			part_output('a', bits_of(sample.acceleration[i]));
			part_output('g', bits_of(sample.angular_velocity[i]));
			part_output('m', bits_of(sample.magnetic_field[i]));
		}
		part_output('p', bits_of(sample.pressure_hpa));
		part_output('t', bits_of(sample.temperature_c));
		return bits_of(sample.acceleration[0]);
	case GPS:
		memset(&gps, 0xa5, sizeof(gps));
		if (model->values->gps_sample(w->chip, e->a ? &gps : NULL) != 0) {
			for (unsigned i = 0; i < sizeof(gps); i++) {
				if (bytes[i] != 0xa5U) {
					part_fail("a refused call changes the sample");
				}
			}
			return UINT64_MAX;
		}
		part_output('n', (uint64)gps.latitude_deg_e7);
		part_output('e', (uint64)gps.longitude_deg_e7);
		part_output('h', (uint64)gps.altitude_mm);
		part_output('u', gps.horizontal_accuracy_cm);
		part_output('v', gps.vertical_accuracy_cm);
		part_output('f', gps.fix_type);
		part_output('s', gps.satellites);
		uint64 time = gps.time_usec;
		gps.time_usec = 0;
		gps.latitude_deg_e7 = gps.longitude_deg_e7 = gps.altitude_mm = 0;
		gps.horizontal_accuracy_cm = gps.vertical_accuracy_cm = 0;
		gps.fix_type = gps.satellites = 0;
		for (unsigned i = 0; i < sizeof(gps); i++) {
			rest |= bytes[i];
		}
		part_output('0', rest);
		return time;
	case OUTPUT:
		return (uint64)(int64_t)model->values->actuator_output(w->chip, e->a ? commands : NULL, (uint32)e->b);
	case RESET:
		return (uint64)(int64_t)model->reset(w->chip);
	default:
		return 0;	/* It has no tick */
	}
}

/* F */

#define LINES(X) X(Z01) X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(S07) X(R01) X(R02) X(R03) X(G01) X(G02) X(G03) X(G04) X(A01)
PART_LINES(LINES);

typedef struct {
	uint64 hz, seed;
	std_bool on;
} F;

static void reset(F *f)
{
	L(Z01);
	f->seed = 0x2545f4914f6cdd1dULL;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->hz = parameters[config].hz > 1000000U ? parameters[config].hz : 1000000U;
	f->on = config == ON || config == SLOW || config == FAST;
	reset(f);
}

static float32 draw(F *f)
{
	int64_t sum = 0;
	L(R01);
	for (unsigned i = 0; i < 12U; i++) {
		L(R02);
		f->seed ^= f->seed << 13;
		f->seed ^= f->seed >> 7;
		f->seed ^= f->seed << 17;
		sum += f->seed >> 48;
	}
	L(R03);
	return (float32)((sum - 393216) / 65536.0);
}

static uint64 sensor(F *f)
{
	float32 a[3] = {0, 0, -9.80665F}, g[3] = {0}, m[3] = {0.21F, 0, 0.43F}, pressure = 1013.25F;
	L(S02);
	if (!f->on) {
		L(S03);
	} else {
		L(S04);
		m[0] = 0.307F;
		m[1] = -0.040F;
		m[2] = 0.355F;
		for (unsigned i = 0; i < 3U; i++) {
			L(S05);
			a[i] += 0.02F * draw(f);
			L(S06);
			g[i] = 0.003F * draw(f);
			L(S07);
			m[i] += 0.003F * draw(f);
		}
		pressure = 1012.77F;
	}
	for (unsigned i = 0; i < 3U; i++) {
		part_output('a', bits_of(a[i]));
		part_output('g', bits_of(g[i]));
		part_output('m', bits_of(m[i]));
	}
	part_output('p', bits_of(pressure));
	part_output('t', bits_of(20.0F));
	return bits_of(a[0]);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	switch (e->op) {
	case SENSOR:
		L(S01);
		return e->a ? sensor(f) : UINT64_MAX;
	case GPS:
		L(G01);
		if (!e->a || !f->on) {
			return UINT64_MAX;
		}
		L(G02);
		part_output('c', 0);
		L(G03);
		part_output('n', 356812360);
		part_output('e', 1397671250);
		part_output('h', 40000);
		L(G04);
		part_output('u', 100);
		part_output('v', 150);
		part_output('f', 3);
		part_output('s', 12);
		part_output('0', 0);
		return clock / f->hz * 1000000U + clock % f->hz * 1000000U / f->hz + 1U;
	case OUTPUT:
		L(A01);
		return e->a ? 0 : UINT64_MAX;
	case RESET:
		reset(f);
		return 0;
	default:
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "noise_state", f->seed);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	PART_CHECK(part_value(saved, "noise_state") != 0U, "C01");
	PART_CHECK(f->on || part_value(saved, "noise_state") == 0x2545f4914f6cdd1dULL, "C02");
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static PartEvent event(PartRandom *r, const void *context)
{
	(void)context;
	switch (part_random(r, 20)) {
	case 0:
		return (PartEvent){RESET, 0, 0};
	case 1: case 2: case 3: case 4:
		return (PartEvent){GPS, part_random(r, 4) != 0U, 0};
	case 5: case 6: {
		uint32 output = part_random(r, 2);
		return (PartEvent){OUTPUT, output, part_random(r, 3)};
	}
	case 7:
		return (PartEvent){NOTHING, 0, 0};
	default:
		return (PartEvent){SENSOR, part_random(r, 8) != 0U, 0};
	}
}

/* The table of the specification. The time is what passes before the step. */

#define READ(value) {0, {SENSOR, 1, 0}, value, NULL}	/* the bits of A[0]. The others are compared with the code only */
#define FIX(wait, time) {wait, {GPS, 1, 0}, time, "c0 n356812360 e1397671250 h40000 u100 v150 f3 s12 00"}
#define NO(op) {0, {op, 0, 0}, -1, ""}
#define SET(count) {0, {OUTPUT, 1, count}, 0, ""}
#define CLEAR {0, {RESET, 0, 0}, 0, ""}
#define STILL "a0 g0 m1045891645 a0 g0 m0 a3239897098 g0 m1054615798 p1149063168 t1101004800"

static const PartStep f01[] = {
	{0, {SENSOR, 1, 0}, 0, STILL}, {0, {SENSOR, 1, 0}, 0, STILL}, {0, {GPS, 1, 0}, -1, ""}, NO(SENSOR), SET(2)
};
static const PartStep f02[] = {NO(SENSOR), NO(GPS), NO(OUTPUT), SET(0), READ(0xbd0b2199)};
static const PartStep f03[] = {READ(0xbd0b2199), SET(2), READ(0xbbc9b0a4), CLEAR, READ(0xbd0b2199)};
static const PartStep f04[] = {FIX(0, 1), FIX(5, 3), READ(0xbd0b2199)};
static const PartStep f05[] = {FIX(5, 6), READ(0xbd0b2199)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", MISSING, f01), PART_SCRIPT("F01 zero", ZERO, f01), PART_SCRIPT("F01 text", TEXT, f01),
	PART_SCRIPT("F02", ON, f02), PART_SCRIPT("F03", ON, f03), PART_SCRIPT("F04", ON, f04), PART_SCRIPT("F05", SLOW, f05)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->on && f->seed != 0x2545f4914f6cdd1dULL && last->op == SENSOR)
AT(s02, f->on && f->seed != 0x2545f4914f6cdd1dULL && last->op == GPS)

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}};

static std_bool off(const void *context) { return !((const F *)context)->on; }
static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {{"C01", "noise_state", 0, always}, {"C02", "noise_state", 5, off}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 7, 5000000};
	const PartCheck check = {
		.name = "bench-sensor", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {NOTHING, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 3 * CONFIG_COUNT, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
