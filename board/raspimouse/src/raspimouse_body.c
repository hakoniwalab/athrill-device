/*
 * The Raspberry Pi Mouse's body (athrill,raspimouse-body): the drivers of its
 * two stepper motors, and the world in which the wheels turn
 * (raspimouse_world.h), which goes on with the simulated time.
 *
 *   step-gpios = <&gpio 12 0>, <&gpio 13 0>   a motor's clock, left and right:
 *                                             a rising edge is a step
 *   dir-gpios = <&gpio 16 0>, <&gpio 6 0>     the direction
 *   enable-gpios = <&gpio 5 0>                high: the motors have power
 *   athrill,forward-levels = <0 1>            the direction's level for forward
 *   athrill,steps-per-turn = <400>
 *   athrill,reflection-distance-micrometer    optional: the voltages that the
 *   athrill,reflection-microvolt              light of the distance sensors'
 *                                             LEDs gives when an obstacle sends
 *                                             it back from these distances
 *
 * Each edge is one step. A motor takes for it as long as the last two edges lay
 * apart, so edges at a constant rate give a constant speed, but 10 ms at most:
 * slower, and after a pause, it steps and rests. What is left of a step when the
 * next edge comes is made with the next one.
 * Without power the wheels stand still; a real one could be turned by hand.
 *
 * The world makes a step when its time is over, with the angle that the motors
 * have turned in that time. Edges and the world's steps are taken in the order
 * of their times, whichever this model hears of first. A reset of the machine
 * leaves the mouse where it is in the world.
 *
 * With athrill3 --physics the conductor lets the world make its steps, while all
 * machines wait. The angles of the steps that are over by then are kept until it
 * comes, so no command is late; the distances are those of the last cycle's end.
 *
 * With the table of the reflections the node offers four analog inputs, those of
 * raspimouse_world.h, for athrill,raspimouse-light-sensors. Between two distances
 * of the table the voltage is on a straight line; before the first and behind the
 * last one it stays the same.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "raspimouse_world.h"
#include "athrill_clock_rate.h"
#include "hako_sensor_physics_module.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif

#define TWO_PI 6.283185307179586
#define SLOWEST_STEPS_HZ 100U
#define REFLECTIONS_MAX 64U

typedef struct {
	struct Body *body;
	std_bool clock_level;
	std_bool direction_level;
	std_bool forward_level;
	std_bool has_edge;		/* since the motors have power */
	uint64 edge;			/* the time of the last one */
	uint64 turned_to;		/* `turned` has the angle until here */
	uint64 step_end;		/* the motor stands still from here on */
	double rate;			/* rad in a clock until then */
	double turned;			/* rad since the world's last step */
} Motor;

typedef struct {
	double distance;		/* m */
	double microvolts;
} Reflection;

/* What the motors have done in a step of the world */
typedef struct {
	double speeds[RASPIMOUSE_WHEELS];
} WorldStep;

typedef struct Body {
	struct Body *next;		/* in `bodies` */
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	RaspimouseWorld *world;
	AthrillClockRate rate;
	uint64 world_clocks;		/* the length of the world's step */
	uint64 next_world_step;
	uint64 longest_step;		/* in clocks */
	double step_angle;
	std_bool enabled;
	std_bool failed;
	Motor motors[RASPIMOUSE_WHEELS];
	WorldStep *due;			/* athrill3 --physics: the steps that the world has still to make */
	uint32 due_count;
	uint32 due_room;
	uint32 reflection_count;
	Reflection reflections[REFLECTIONS_MAX];
} Body;

/* All mice of the process, for the conductor. Machines may be made in threads of their own. */
static Body *bodies;
#ifdef _WIN32
static SRWLOCK bodies_mutex = SRWLOCK_INIT;
#define bodies_lock() AcquireSRWLockExclusive(&bodies_mutex)
#define bodies_unlock() ReleaseSRWLockExclusive(&bodies_mutex)
#else
static pthread_mutex_t bodies_mutex = PTHREAD_MUTEX_INITIALIZER;
#define bodies_lock() pthread_mutex_lock(&bodies_mutex)
#define bodies_unlock() pthread_mutex_unlock(&bodies_mutex)
#endif

static void turn_until(Motor *m, uint64 now)
{
	uint64 end = (now < m->step_end) ? now : m->step_end;

	if (end > m->turned_to) {
		m->turned += m->rate * (double)(end - m->turned_to);
	}
	m->turned_to = now;
}

static void make_step(Body *b, const WorldStep *step)
{
	if (!b->failed && (raspimouse_world_step(b->world, step->speeds) != 0)) {
		b->failed = TRUE;
	}
}

static void keep_step(Body *b, const WorldStep *step)
{
	if (b->due_count == b->due_room) {
		WorldStep *due = realloc(b->due, (b->due_room + 16U) * sizeof(*due));

		if (due == NULL) {
			b->failed = TRUE;
			return;
		}
		b->due = due;
		b->due_room += 16U;
	}
	b->due[b->due_count] = *step;
	b->due_count++;
}

/* The steps of the world that are over: it makes them now, or when the conductor comes. */
static void world_until(Body *b, uint64 now)
{
	double seconds = (double)raspimouse_world_step_usec(b->world) * 1e-6;
	WorldStep step;
	uint32 i;

	while (!b->failed && (b->next_world_step <= now)) {
		for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
			turn_until(&b->motors[i], b->next_world_step);
			step.speeds[i] = b->motors[i].turned / seconds;
			b->motors[i].turned = 0.0;
		}
		if (hako_sensor_physics_cycle_usec() != 0U) {
			keep_step(b, &step);
		} else {
			make_step(b, &step);
		}
		b->next_world_step += b->world_clocks;
	}
}

/*
 * The conductor's cycle begins; all machines wait. The end does not matter: the motors have not turned yet.
 * This is the conductor's thread, in which the target's functions must not be called.
 */
uint32 hako_sensor_device_take_on(uint64 begin_usec, uint64 end_usec)
{
	uint32 count = 0U;
	Body *b;

	for (b = bodies; b != NULL; b = b->next) {
		uint32 i;

		count++;
		if (begin_usec == end_usec) {
			continue;
		}
		world_until(b, athrill_clock_at_usec_up(b->rate, begin_usec));
		for (i = 0U; i < b->due_count; i++) {
			make_step(b, &b->due[i]);
		}
		b->due_count = 0U;
	}
	return count;
}

static void motor_step(Motor *m, uint64 now)
{
	double angle = (m->direction_level == m->forward_level) ? m->body->step_angle : -m->body->step_angle;
	uint64 duration = now - m->edge;

	if (!m->has_edge || (duration == 0U) || (duration > m->body->longest_step)) {
		duration = m->body->longest_step;
	}
	if (m->step_end > now) {
		angle += m->rate * (double)(m->step_end - now);
	}
	m->rate = angle / (double)duration;
	m->step_end = now + duration;
	m->has_edge = TRUE;
	m->edge = now;
}

static void clock_changed(void *instance, std_bool level)
{
	Motor *m = instance;
	Body *b = m->body;
	std_bool rising = level && !m->clock_level;
	uint64 now;

	m->clock_level = level;
	if (!rising || !b->enabled) {
		return;
	}
	now = b->target_ops->time_now(b->target);
	world_until(b, now);
	turn_until(m, now);
	motor_step(m, now);
}

static void direction_changed(void *instance, std_bool level)
{
	Motor *m = instance;

	m->direction_level = level;
}

static void enable_changed(void *instance, std_bool level)
{
	Body *b = instance;
	uint64 now;
	uint32 i;

	if (level == b->enabled) {
		return;
	}
	b->enabled = level;
	now = b->target_ops->time_now(b->target);
	world_until(b, now);
	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		turn_until(&b->motors[i], now);
		b->motors[i].step_end = now;
		b->motors[i].has_edge = FALSE;
	}
}

static double reflection(const Body *b, double distance)
{
	const Reflection *table = b->reflections;
	uint32 i;

	if (distance <= table[0].distance) {
		return table[0].microvolts;
	}
	for (i = 1U; i < b->reflection_count; i++) {
		if (distance <= table[i].distance) {
			double part = (distance - table[i - 1U].distance) / (table[i].distance - table[i - 1U].distance);

			return table[i - 1U].microvolts + (part * (table[i].microvolts - table[i - 1U].microvolts));
		}
	}
	return table[b->reflection_count - 1U].microvolts;
}

static sint32 analog_input(void *instance, uint32 channel, uint32 *microvolts)
{
	Body *b = instance;
	double distance = 0.0;

	if (channel >= RASPIMOUSE_SENSORS) {
		return -1;
	}
	world_until(b, b->target_ops->time_now(b->target));
	if (b->failed || (raspimouse_world_distance(b->world, channel, &distance) != 0)) {
		return -1;
	}
	*microvolts = (uint32)floor(reflection(b, distance) + 0.5);
	return 0;
}

static const AthrillDeviceAnalogInputOps analog_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceAnalogInputOps), analog_input
};

/* The distances have to go up. */
static sint32 read_reflections(Body *b)
{
	const AthrillDeviceNode *node = b->node;
	uint32 distance = 0U;
	uint32 microvolts = 0U;
	uint32 i;

	for (i = 0U; node->ops->get_u32(node->context, "athrill,reflection-distance-micrometer", i, &distance) == 0; i++) {
		if ((i == REFLECTIONS_MAX) ||
		    (node->ops->get_u32(node->context, "athrill,reflection-microvolt", i, &microvolts) != 0)) {
			return -1;
		}
		b->reflections[i].distance = (double)distance * 1e-6;
		b->reflections[i].microvolts = (double)microvolts;
		if ((i != 0U) && (b->reflections[i].distance <= b->reflections[i - 1U].distance)) {
			return -1;
		}
	}
	b->reflection_count = i;
	return (node->ops->get_u32(node->context, "athrill,reflection-microvolt", i, &microvolts) != 0) ? 0 : -1;
}

static std_bool world_has_sensors(Body *b)
{
	double distance;
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_SENSORS; i++) {
		if (raspimouse_world_distance(b->world, i, &distance) != 0) {
			return FALSE;
		}
	}
	return TRUE;
}

static sint32 read_properties(Body *b)
{
	const AthrillDeviceNode *node = b->node;
	uint32 steps = 0U;
	uint32 level = 0U;
	uint32 i;

	if ((node->ops->get_u32(node->context, "athrill,steps-per-turn", 0U, &steps) != 0) || (steps == 0U)) {
		return -1;
	}
	b->step_angle = TWO_PI / (double)steps;
	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if ((node->ops->get_u32(node->context, "athrill,forward-levels", i, &level) != 0) || (level > 1U)) {
			return -1;
		}
		b->motors[i].forward_level = (level != 0U) ? TRUE : FALSE;
		b->motors[i].body = b;
	}
	return 0;
}

/* The world's steps have to end at a clock of the target. */
static sint32 find_world_clocks(Body *b)
{
	uint64_t rest = 0U;

	b->rate.hz = b->target_ops->time_frequency_hz(b->target);
	b->world_clocks = athrill_clocks_of_counts_rest(b->rate, raspimouse_world_step_usec(b->world),
		ATHRILL_USEC_PER_SECOND, &rest);
	b->longest_step = athrill_clocks_of_counts(b->rate, 1U, SLOWEST_STEPS_HZ);
	return ((b->world_clocks != 0U) && (rest == 0U)) ? 0 : -1;
}

static void add_body(Body *b)
{
	bodies_lock();
	b->next = bodies;
	bodies = b;
	bodies_unlock();
}

static void remove_body(const Body *b)
{
	Body **link = &bodies;

	bodies_lock();
	while ((*link != NULL) && (*link != b)) {
		link = &(*link)->next;
	}
	if (*link != NULL) {
		*link = b->next;
	}
	bodies_unlock();
}

static void body_destroy(void *instance)
{
	Body *b = instance;

	remove_body(b);
	free(b->due);
	if (b->world != NULL) {
		raspimouse_world_close(b->world);
	}
	free(b);
}

static sint32 body_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Body *b;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->time_frequency_hz == NULL) || (ops->host_value == NULL)) {
		return -1;
	}
	b = calloc(1U, sizeof(*b));
	if (b == NULL) {
		return -1;
	}
	b->target_ops = ops;
	b->target = args->target;
	b->node = args->node;
	if (read_properties(b) != 0) {
		fprintf(stderr, "%s: needs athrill,steps-per-turn and athrill,forward-levels of %u motors\n", args->node->path, RASPIMOUSE_WHEELS);
		body_destroy(b);
		return -1;
	}
	if (read_reflections(b) != 0) {
		fprintf(stderr, "%s: athrill,reflection-distance-micrometer has to go up, with as many athrill,reflection-microvolt, at most %u\n",
			args->node->path, REFLECTIONS_MAX);
		body_destroy(b);
		return -1;
	}
	b->world = raspimouse_world_open(ops, args->target);
	if (b->world == NULL) {
		body_destroy(b);
		return -1;
	}
	if (find_world_clocks(b) != 0) {
		fprintf(stderr, "%s: the world's step of %u us is not a whole number of clocks\n", args->node->path, raspimouse_world_step_usec(b->world));
		body_destroy(b);
		return -1;
	}
	if ((b->reflection_count != 0U) && !world_has_sensors(b)) {
		fprintf(stderr, "%s: the world does not have the %u distance sensors\n", args->node->path, RASPIMOUSE_SENSORS);
		body_destroy(b);
		return -1;
	}
	add_body(b);
	*instance = b;
	return 0;
}

static sint32 watch(const AthrillDeviceConnectArgs *args, const char *property, uint32 index,
	AthrillDeviceGpioEdge changed, void *instance)
{
	AthrillDeviceGpioLine line;

	if (args->resources->get_gpio(args->context, property, index, &line) != 0) {
		return -1;
	}
	return args->resources->watch_gpio(args->context, line, changed, instance);
}

static sint32 body_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Body *b = instance;
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if ((watch(args, "step-gpios", i, clock_changed, &b->motors[i]) != 0) ||
		    (watch(args, "dir-gpios", i, direction_changed, &b->motors[i]) != 0)) {
			fprintf(stderr, "%s: needs step-gpios and dir-gpios of %u motors\n", b->node->path, RASPIMOUSE_WHEELS);
			return -1;
		}
	}
	if (watch(args, "enable-gpios", 0U, enable_changed, b) != 0) {
		fprintf(stderr, "%s: needs enable-gpios\n", b->node->path);
		return -1;
	}
	if (b->reflection_count == 0U) {
		return 0;
	}
	if ((args->resources->struct_size < (offsetof(AthrillDeviceResourceOps, analog_input_provide) + sizeof(args->resources->analog_input_provide))) ||
	    (args->resources->analog_input_provide(args->context, &analog_ops, b) != 0)) {
		return -1;
	}
	return 0;
}

static sint32 body_reset(void *instance)
{
	Body *b = instance;
	uint64 now = b->target_ops->time_now(b->target);
	uint32 i;

	b->enabled = FALSE;
	b->failed = FALSE;
	b->next_world_step = now + b->world_clocks;
	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		Motor *m = &b->motors[i];

		m->clock_level = FALSE;
		m->direction_level = FALSE;
		m->has_edge = FALSE;
		m->turned_to = now;
		m->step_end = now;
		m->turned = 0.0;
	}
	return 0;
}

static sint32 body_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Body *b = instance;

	world_until(b, now);
	if (b->failed) {
		return -1;
	}
	result->next_event_interval = b->next_world_step - now;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static const AthrillDeviceModelOps body_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "raspimouse-body", "1", NULL,
	body_create, body_destroy, NULL, NULL, NULL, NULL,
	body_connect, body_reset, body_tick
};

static const char *const body_compatibles[] = { "athrill,raspimouse-body" };

static const AthrillDeviceModelRegistration body_models[] = {
	{ body_compatibles, 1U, &body_model }
};

#if defined(_WIN32)
__declspec(dllexport)
#elif defined(__GNUC__)
__attribute__((visibility("default")))
#endif
const uint32 athrill_device_plugin_multi_instance_v1 = 1U;

#if defined(_WIN32)
__declspec(dllexport)
#elif defined(__GNUC__)
__attribute__((visibility("default")))
#endif
const uint32 athrill_device_plugin_process_state_v1 = 1U;

#if defined(_WIN32)
__declspec(dllexport)
#elif defined(__GNUC__)
__attribute__((visibility("default")))
#endif
const AthrillDevicePlugin athrill_device_plugin_v1 = {
	ATHRILL_DEVICE_PLUGIN_MAGIC, ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDevicePlugin), "raspimouse", "1", body_models, 1U
};
