/*
 * The Raspberry Pi Mouse's body (board/raspimouse/src/raspimouse_body.c) with
 * a world that only notes the speeds. Expected values are worked out from the
 * model's description: 400 steps a turn, a clock of 100 MHz, a world's step of
 * 1 ms = 100000 clocks.
 * SPDX-License-Identifier: MIT
 */
#include "raspimouse_world.h"
#include "athrill_physics.h"
#include "test_check.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define STEP_ANGLE (6.283185307179586 / 400.0)
#define MS 100000U
#define STEPS_MAX 4096U

extern const AthrillDevicePlugin athrill_device_plugin_v1;
const AthrillPhysicsModule *athrill_physics_module(void);

struct RaspimouseWorld {
	uint32 step_usec;
	uint32 steps;
	sint32 result;
	double speeds[STEPS_MAX][RASPIMOUSE_WHEELS];
	uint32 sensors;
	double distances[RASPIMOUSE_SENSORS];
};

static RaspimouseWorld world;
static std_bool has_world = TRUE;
static uint32 closed;
static const AthrillDeviceModelOps *m;
static void *dev;
static uint64 now = 12345U;		/* the board does not start at 0 */
static uint64 frequency = 100000000U;
static uint32 steps_per_turn = 400U;
static uint32 forward_levels[] = { 0U, 1U };
static uint32 level_count = 2U;
static const char *missing = "";
static uint32 table_distances[80];
static uint32 table_microvolts[80];
static uint32 distance_count;
static uint32 microvolt_count;
static const AthrillDeviceAnalogInputOps *offered;
static void *offered_instance;
static AthrillDeviceGpioEdge edges[5];
static void *owners[5];

enum { CLOCK_L, CLOCK_R, DIR_L, DIR_R, ENABLE };

RaspimouseWorld *raspimouse_world_open(const AthrillDeviceTargetOps *target_ops, void *target)
{
	(void)target_ops;
	(void)target;
	return has_world ? &world : NULL;
}
void raspimouse_world_close(RaspimouseWorld *w)
{
	(void)w;
	closed++;
}
uint32 raspimouse_world_step_usec(const RaspimouseWorld *w)
{
	return w->step_usec;
}
sint32 raspimouse_world_step(RaspimouseWorld *w, const double speeds[RASPIMOUSE_WHEELS])
{
	TEST_CHECK(w->steps < STEPS_MAX);
	memcpy(w->speeds[w->steps], speeds, sizeof(w->speeds[0]));
	w->steps++;
	return w->result;
}

/* The distances get 1 m longer with each step. */
sint32 raspimouse_world_distance(RaspimouseWorld *w, uint32 sensor, double *distance)
{
	TEST_CHECK(sensor < RASPIMOUSE_SENSORS);
	if (sensor >= w->sensors) {
		return -1;
	}
	*distance = w->distances[sensor] + (double)w->steps;
	return 0;
}

static uint64 time_now(void *t)
{
	(void)t;
	return now;
}
static uint64 time_frequency_hz(void *t)
{
	(void)t;
	return frequency;
}
static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	(void)key;
	(void)value;
	return -1;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	if (strcmp(name, "athrill,steps-per-turn") == 0) {
		*value = steps_per_turn;
		return (index == 0U) ? 0 : -1;
	}
	if (strcmp(name, "athrill,reflection-distance-micrometer") == 0) {
		*value = (index < distance_count) ? table_distances[index] : 0U;
		return (index < distance_count) ? 0 : -1;
	}
	if (strcmp(name, "athrill,reflection-microvolt") == 0) {
		*value = (index < microvolt_count) ? table_microvolts[index] : 0U;
		return (index < microvolt_count) ? 0 : -1;
	}
	TEST_CHECK(strcmp(name, "athrill,forward-levels") == 0);
	if (index >= level_count) {
		return -1;
	}
	*value = forward_levels[index];
	return 0;
}
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c;
	if (strcmp(property, missing) == 0) {
		return -1;
	}
	if (strcmp(property, "step-gpios") == 0) {
		line->value = CLOCK_L + index;
	} else if (strcmp(property, "dir-gpios") == 0) {
		line->value = DIR_L + index;
	} else {
		TEST_CHECK(strcmp(property, "enable-gpios") == 0 && index == 0U);
		line->value = ENABLE;
	}
	return 0;
}
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	edges[line.value] = callback;
	owners[line.value] = instance;
	return 0;
}

static sint32 analog_input_provide(void *c, const AthrillDeviceAnalogInputOps *ops, void *instance)
{
	(void)c;
	offered = ops;
	offered_instance = instance;
	return 0;
}

static AthrillDeviceNodeOps node_ops;
static AthrillDeviceTargetOps target_ops;
static AthrillDeviceResourceOps resources;
static AthrillDeviceNode node;

static sint32 create(void)
{
	AthrillDeviceCreateArgs args = { &target_ops, NULL, &node };
	return m->create(&args, &dev);
}
static sint32 connect(void)
{
	AthrillDeviceConnectArgs args = { &resources, NULL };
	return m->connect(dev, &args);
}
static void set(uint32 pin, std_bool level)
{
	edges[pin](owners[pin], level);
}
static uint64 tick(void)
{
	AthrillDeviceTickResult result;
	TEST_CHECK(m->tick(dev, now, &result) == 0);
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}
/* Edges on both clocks, or on one, every so many clocks; ticks only when asked for */
static void edges_at(uint32 pin, uint32 count, uint32 interval, std_bool ticks)
{
	uint32 i;
	for (i = 0U; i < count; i++) {
		uint64 edge = now + interval;
		while (ticks && now + tick() <= edge) {
			now += tick();
			(void)tick();
		}
		now = edge;
		set(pin, TRUE);
		set(pin, FALSE);
	}
}
static void run(uint32 clocks)
{
	uint64 end = now + clocks;
	while (now + tick() <= end) {
		now += tick();
	}
	(void)tick();
	now = end;
}
static double angle(uint32 wheel)
{
	double sum = 0.0;
	uint32 i;
	for (i = 0U; i < world.steps; i++) {
		sum += world.speeds[i][wheel] * 1e-3;
	}
	return sum;
}
static std_bool near(double a, double b)
{
	return fabs(a - b) < 1e-9;
}
static void restart(void)
{
	TEST_CHECK(m->reset(dev) == 0);
	world.steps = 0U;
	set(DIR_L, FALSE);
	set(DIR_R, TRUE);
	set(ENABLE, TRUE);
}

static void test_time(void)
{
	uint64 start = now;
	restart();
	TEST_CHECK(tick() == MS && world.steps == 0U);
	now = start + MS - 1U;
	TEST_CHECK(tick() == 1U && world.steps == 0U);
	now = start + MS;
	TEST_CHECK(tick() == MS && world.steps == 1U);
	TEST_CHECK(tick() == MS && world.steps == 1U);		/* once only */
	now = start + (5U * MS) + 7U;				/* a late tick */
	TEST_CHECK(tick() == MS - 7U && world.steps == 5U);
	TEST_CHECK(near(angle(0U), 0.0) && near(angle(1U), 0.0));
}

/*
 * 400 edges a second: a turn a second. The first step would take 10 ms; after
 * 2.5 ms, 3/4 of it are left for the second. n edges are n steps.
 */
static void test_constant_speed(void)
{
	uint32 i;
	restart();
	edges_at(CLOCK_L, 41U, 250000U, TRUE);
	run(MS * 10U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), 41.0 * STEP_ANGLE));
	TEST_CHECK(near(angle(RASPIMOUSE_RIGHT), 0.0));
	for (i = 0U; i < 2U; i++) {
		TEST_CHECK(near(world.speeds[i][0], 0.0));	/* until the first edge, after 2.5 ms */
	}
	TEST_CHECK(fabs(world.speeds[3][0] - (0.25 * 6.283185307179586)) < 1e-6);
	TEST_CHECK(fabs(world.speeds[6][0] - (1.75 * 6.283185307179586)) < 1e-6);
	for (i = 8U; i < 105U; i++) {
		TEST_CHECK(fabs(world.speeds[i][0] - 6.283185307179586) < 1e-6);
	}
	for (i = 105U; i < world.steps; i++) {
		TEST_CHECK(near(world.speeds[i][0], 0.0));
	}
	/* 10 edges in a step of the world */
	restart();
	edges_at(CLOCK_R, 101U, 10000U, TRUE);
	run(MS * 2U);
	TEST_CHECK(near(angle(RASPIMOUSE_RIGHT), 101.0 * STEP_ANGLE));
	TEST_CHECK(fabs(world.speeds[5][1] - (10.0 * STEP_ANGLE * 1000.0)) < 1e-6);
}

static void test_direction(void)
{
	restart();
	set(DIR_L, TRUE);			/* the left motor's forward is low, the right one's high */
	edges_at(CLOCK_L, 11U, 100000U, TRUE);
	run(MS * 3U);
	edges_at(CLOCK_R, 6U, 100000U, TRUE);
	run(MS * 3U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), -11.0 * STEP_ANGLE));
	TEST_CHECK(near(angle(RASPIMOUSE_RIGHT), 6.0 * STEP_ANGLE));
	set(DIR_R, FALSE);
	edges_at(CLOCK_R, 6U, 100000U, TRUE);
	run(MS * 3U);
	TEST_CHECK(near(angle(RASPIMOUSE_RIGHT), 0.0));
}

static void test_power(void)
{
	double before;
	restart();
	set(ENABLE, FALSE);
	edges_at(CLOCK_L, 11U, 100000U, TRUE);
	run(MS * 3U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), 0.0));
	set(ENABLE, TRUE);
	edges_at(CLOCK_L, 11U, 100000U, TRUE);
	now += 50000U;
	set(ENABLE, FALSE);			/* in the middle of the last step */
	run(MS * 3U);
	before = angle(RASPIMOUSE_LEFT);
	TEST_CHECK(near(before, 10.5 * STEP_ANGLE));
	set(ENABLE, TRUE);			/* what was left of the step is lost */
	set(ENABLE, TRUE);
	edges_at(CLOCK_L, 1U, 5000000U, TRUE);	/* long after the last one: 10 ms */
	run(MS * 5U);				/* the world's last step was 0.5 ms before */
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), before + (0.45 * STEP_ANGLE)));
	run(MS * 9U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), before + STEP_ANGLE));
}

/* The order in which the model hears of edges and of the time does not matter. */
static void test_order(void)
{
	static double with_ticks[64][RASPIMOUSE_WHEELS];
	uint32 count;
	restart();
	edges_at(CLOCK_L, 20U, 100000U, TRUE);		/* each edge at the end of a step */
	run(MS * 3U);
	count = world.steps;
	TEST_CHECK(count == 23U);
	memcpy(with_ticks, world.speeds, count * sizeof(with_ticks[0]));
	restart();
	edges_at(CLOCK_L, 20U, 100000U, FALSE);
	run(MS * 3U);
	TEST_CHECK(world.steps == count);
	TEST_CHECK(memcmp(with_ticks, world.speeds, count * sizeof(with_ticks[0])) == 0);
	/* the level twice the same is no edge */
	restart();
	set(CLOCK_L, TRUE);
	now += 1000U;
	set(CLOCK_L, TRUE);
	run(MS * 12U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), STEP_ANGLE));
}

/* After a pause, too, a step takes 10 ms; a reset takes the power away. */
static void test_pause_and_reset(void)
{
	restart();
	edges_at(CLOCK_L, 1U, 100000U, TRUE);
	run(MS * 100U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), STEP_ANGLE));
	edges_at(CLOCK_L, 1U, 100000U, TRUE);
	run(MS * 5U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), 1.5 * STEP_ANGLE));
	run(MS * 5U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), 2.0 * STEP_ANGLE));
	restart();
	run(MS * 2U);
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(world.steps == 2U);		/* the world does not start again */
	edges_at(CLOCK_L, 3U, 100000U, TRUE);
	run(MS * 12U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), 0.0));
}

/* A change of the rate loses no step. */
static void test_acceleration(void)
{
	restart();
	edges_at(CLOCK_L, 10U, 500000U, TRUE);
	edges_at(CLOCK_L, 40U, 25000U, TRUE);
	edges_at(CLOCK_L, 10U, 700000U, TRUE);
	set(DIR_L, TRUE);
	edges_at(CLOCK_L, 25U, 33333U, TRUE);
	run(MS * 11U);
	TEST_CHECK(near(angle(RASPIMOUSE_LEFT), 35.0 * STEP_ANGLE));
}

static void test_failures(void)
{
	AthrillDeviceTickResult result;
	restart();
	world.result = -1;
	now += 3U * MS;
	TEST_CHECK(m->tick(dev, now, &result) == -1);
	TEST_CHECK(world.steps == 1U);
	world.result = 0;
	TEST_CHECK(m->tick(dev, now, &result) == -1);
	TEST_CHECK(m->reset(dev) == 0 && tick() == MS);
	m->destroy(dev);
	TEST_CHECK(closed == 1U);

	has_world = FALSE;
	TEST_CHECK(create() == -1);
	has_world = TRUE;
	world.step_usec = 0U;
	TEST_CHECK(create() == -1 && closed == 2U);
	world.step_usec = 1000U;
	frequency = 100000001U;			/* 100000.001 clocks */
	TEST_CHECK(create() == -1 && closed == 3U);
	frequency = 100000000U;
	steps_per_turn = 0U;
	TEST_CHECK(create() == -1);
	steps_per_turn = 400U;
	level_count = 1U;
	TEST_CHECK(create() == -1);
	level_count = 2U;
	forward_levels[1] = 2U;
	TEST_CHECK(create() == -1);
	forward_levels[1] = 1U;
	TEST_CHECK(create() == 0);
	missing = "step-gpios";
	TEST_CHECK(connect() == -1);
	missing = "dir-gpios";
	TEST_CHECK(connect() == -1);
	missing = "enable-gpios";
	TEST_CHECK(connect() == -1);
	m->destroy(dev);
}

static uint32 volts(uint32 channel)
{
	uint32 microvolts = 0U;

	TEST_CHECK(offered->analog_input(offered_instance, channel, &microvolts) == 0);
	return microvolts;
}

static void test_reflections(void)
{
	uint32 microvolts;
	uint32 i;

	TEST_CHECK(offered == NULL);		/* no table, no inputs */
	table_distances[0] = 100000U;
	table_distances[1] = 200000U;
	table_distances[2] = 600000U;
	table_microvolts[0] = 3000000U;
	table_microvolts[1] = 1000000U;
	table_microvolts[2] = 200000U;
	distance_count = 3U;
	microvolt_count = 3U;
	world.sensors = 3U;
	TEST_CHECK(create() == -1);		/* a sensor is missing */
	world.sensors = 4U;
	microvolt_count = 2U;
	TEST_CHECK(create() == -1);
	microvolt_count = 4U;
	TEST_CHECK(create() == -1);
	microvolt_count = 3U;
	table_distances[1] = 100000U;
	TEST_CHECK(create() == -1);
	table_distances[1] = 200000U;
	missing = "";
	TEST_CHECK(create() == 0);
	resources.struct_size = 8U;		/* a runtime without analog inputs */
	TEST_CHECK(connect() == -1);
	resources.struct_size = sizeof(resources);
	TEST_CHECK(connect() == 0 && offered != NULL);
	restart();
	world.distances[RASPIMOUSE_SENSOR_LEFT] = 0.15;
	world.distances[RASPIMOUSE_SENSOR_LEFT_FRONT] = 0.5;
	world.distances[RASPIMOUSE_SENSOR_RIGHT_FRONT] = 0.05;
	world.distances[RASPIMOUSE_SENSOR_RIGHT] = INFINITY;
	TEST_CHECK(volts(0U) == 2000000U);
	TEST_CHECK(volts(1U) == 400000U);
	TEST_CHECK(volts(2U) == 3000000U);
	TEST_CHECK(volts(3U) == 200000U);
	TEST_CHECK(offered->analog_input(offered_instance, 4U, &microvolts) == -1);
	world.distances[0] = 0.1500000125;	/* 1999999.75 uV */
	TEST_CHECK(volts(0U) == 2000000U);
	/* The world is brought up to the time of the conversion first. */
	world.distances[0] = -0.85;
	now += MS - 1U;
	TEST_CHECK(volts(0U) == 3000000U && world.steps == 0U);
	now += 1U;
	TEST_CHECK(volts(0U) == 2000000U && world.steps == 1U);
	world.result = -1;
	now += MS;
	TEST_CHECK(offered->analog_input(offered_instance, 0U, &microvolts) == -1);
	world.result = 0;
	m->destroy(dev);

	for (i = 0U; i < 80U; i++) {
		table_distances[i] = i + 1U;
	}
	distance_count = 64U;
	microvolt_count = 64U;
	TEST_CHECK(create() == 0);
	m->destroy(dev);
	distance_count = 65U;
	microvolt_count = 65U;
	TEST_CHECK(create() == -1);
}

/*
 * athrill3 --physics: the world makes its steps when the conductor comes, with the
 * angles that they would have had without it, however long the cycle is.
 */
static void test_conductor(uint32 cycle_ms)
{
	static double alone[64][RASPIMOUSE_WHEELS];
	const AthrillPhysicsModule *physics = athrill_physics_module();
	AthrillSimTime boundary = { 0U };
	uint32 count;
	uint32 i;

	now = 0U;
	restart();
	edges_at(CLOCK_L, 30U, 70000U, TRUE);
	run(MS * 3U);
	count = world.steps;
	TEST_CHECK(count == 24U);
	memcpy(alone, world.speeds, count * sizeof(alone[0]));
	m->destroy(dev);

	TEST_CHECK(physics->open((uint64_t)cycle_ms * 1000000U) == 1);
	TEST_CHECK(physics->ready() == 0);		/* no mouse yet */
	TEST_CHECK(create() == 0 && connect() == 0);
	TEST_CHECK(physics->ready() == 1);
	now = 0U;
	restart();
	physics->work(boundary);
	TEST_CHECK(world.steps == 0U);
	for (i = 1U; i <= 24U; i++) {
		uint64 end = (uint64)i * MS;

		while (now < end) {			/* an edge each 0.7 ms, 30 of them */
			uint64 edge = ((now / 70000U) + 1U) * 70000U;

			if ((edge > end) || (edge > (30U * 70000U))) {
				now = end;
				break;
			}
			now = edge;
			(void)tick();
			set(CLOCK_L, TRUE);
			set(CLOCK_L, FALSE);
		}
		TEST_CHECK(tick() == MS);
		TEST_CHECK(world.steps == (((i - 1U) / cycle_ms) * cycle_ms));
		if ((i % cycle_ms) == 0U) {
			boundary.ns = (uint64_t)i * 1000000U;
			physics->work(boundary);
			TEST_CHECK(world.steps == i);
		}
	}
	TEST_CHECK(memcmp(alone, world.speeds, count * sizeof(alone[0])) == 0);
	physics->close();
}

int main(void)
{
	const AthrillDevicePlugin *plugin = &athrill_device_plugin_v1;
	TEST_CHECK(plugin->magic == ATHRILL_DEVICE_PLUGIN_MAGIC && plugin->model_count == 1U);
	TEST_CHECK(strcmp(plugin->models[0].compatibles[0], "athrill,raspimouse-body") == 0);
	m = plugin->models[0].ops;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.host_value = host_value;
	resources.struct_size = sizeof(resources);
	resources.get_gpio = get_gpio;
	resources.watch_gpio = watch_gpio;
	resources.analog_input_provide = analog_input_provide;
	node.path = "/body";
	node.ops = &node_ops;
	world.step_usec = 1000U;
	TEST_CHECK(create() == 0 && connect() == 0);
	test_time();
	test_constant_speed();
	test_direction();
	test_power();
	test_order();
	test_acceleration();
	test_pause_and_reset();
	test_failures();
	test_reflections();
	distance_count = 0U;
	microvolt_count = 0U;
	TEST_CHECK(create() == 0 && connect() == 0);
	test_conductor(1U);
	test_conductor(4U);
	m->destroy(dev);
	printf("raspimouse body: ok\n");
	return 0;
}
