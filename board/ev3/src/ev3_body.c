/* SPDX-License-Identifier: MIT */
#include "ev3_body.h"
#include "ev3_motors.h"
#include "athrill_clock_rate.h"
#include "hako_sensor_physics_module.h"

#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif

enum { SENSOR_PORTS = 4 };

typedef struct {
	Ev3MotorCommandV1 commands[EV3_MOTOR_PORTS];
	uint64 end;
} WorldStep;

typedef struct Body {
	struct Body *next;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	Ev3World *world;
	AthrillClockRate rate;
	uint64 duration, deadline;
	Ev3Motor motors[EV3_MOTOR_PORTS];
	Ev3MotorKind kinds[EV3_MOTOR_PORTS];
	Ev3SensorKind sensors[SENSOR_PORTS];
	Ev3SensorValue values[SENSOR_PORTS];
	uint32 battery;
	WorldStep *pending;
	size_t count, capacity;
	std_bool failed;
} Body;

static Body *bodies;
#ifdef _WIN32
static SRWLOCK mutex = SRWLOCK_INIT;
#define lock() AcquireSRWLockExclusive(&mutex)
#define unlock() ReleaseSRWLockExclusive(&mutex)
#else
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
#define lock() pthread_mutex_lock(&mutex)
#define unlock() pthread_mutex_unlock(&mutex)
#endif

static Ev3MotorKind motor_kind(const void *instance, uint32 motor)
{
	const Body *body = instance;
	return motor < EV3_MOTOR_PORTS ? body->kinds[motor] : EV3_MOTOR_NONE;
}

static uint32 battery_mv(const void *instance)
{
	const Body *body = instance;
	return body->battery;
}

static Ev3SensorKind sensor(const void *instance, uint32 port, Ev3SensorValue *value)
{
	const Body *body = instance;
	if (!port || port > SENSOR_PORTS || !value) {
		return EV3_SENSOR_NONE;
	}
	*value = body->values[port - 1];
	return body->sensors[port - 1];
}

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

EXPORT const Ev3BodyValues ev3_body_values = { motor_kind, battery_mv, sensor };

static sint32 read_sensors(Body *body)
{
	for (uint32 i = 0; i < SENSOR_PORTS; i++) {
		if (body->sensors[i] != EV3_SENSOR_NONE &&
		    ev3_world_read_sensor(body->world, i, &body->values[i]) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 read_angle(Body *body, uint32 index, double *angle)
{
	double speed;
	*angle = 0;
	if (body->kinds[index] == EV3_MOTOR_NONE) {
		return 0;
	}
	return ev3_world_read_motor(body->world, index, angle, &speed);
}

static sint32 sample_world(Body *body, uint64 end)
{
	if (read_sensors(body) != 0) {
		return -1;
	}
	for (uint32 i = 0; i < EV3_MOTOR_PORTS; i++) {
		double angle;
		if (read_angle(body, i, &angle) != 0 ||
		    ev3_motor_schedule(&body->motors[i], end, body->duration, angle) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 queue_step(Body *body, const WorldStep *step)
{
	if (body->count == body->capacity) {
		size_t capacity = body->capacity + 16;
		WorldStep *pending = realloc(body->pending, capacity * sizeof(*pending));
		if (!pending) {
			return -1;
		}
		body->pending = pending;
		body->capacity = capacity;
	}
	body->pending[body->count++] = *step;
	return 0;
}

static sint32 finish_step(Body *body, std_bool boundary)
{
	WorldStep step = { .end = body->deadline };
	for (uint32 i = 0; i < EV3_MOTOR_PORTS; i++) {
		if (ev3_motor_command(&body->motors[i], step.end, body->duration, boundary, &step.commands[i]) != 0) {
			return -1;
		}
	}
	body->deadline += body->duration;
	if (hako_sensor_physics_cycle_usec()) {
		return queue_step(body, &step);
	}
	if (ev3_world_step(body->world, step.commands) != 0) {
		return -1;
	}
	return sample_world(body, step.end);
}

/* At the shared boundary the PWM history is stable. The conductor can
 * integrate up to that clock without calling the target or driving GPIO. */
uint32 hako_sensor_device_take_on(uint64 begin_usec, uint64 end_usec)
{
	uint32 count = 0;
	for (Body *body = bodies; body; body = body->next) {
		count++;
		if (begin_usec == end_usec || body->failed) {
			continue;
		}
		uint64 now = athrill_clock_at_usec_up(body->rate, begin_usec);
		while (body->deadline <= now && !body->failed) {
			body->failed = finish_step(body, TRUE) != 0;
		}
		for (size_t i = 0; i < body->count && !body->failed; i++) {
			body->failed = ev3_world_step(body->world, body->pending[i].commands) != 0;
		}
		if (body->count && !body->failed) {
			body->failed = sample_world(body, body->pending[body->count - 1].end) != 0;
		}
		body->count = 0;
	}
	return count;
}

static sint32 body_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Body *body = instance;
	if (body->failed) {
		return -1;
	}
	for (;;) {
		uint64 next = body->deadline;
		for (uint32 i = 0; i < EV3_MOTOR_PORTS; i++) {
			Ev3Motor *motor = &body->motors[i];
			if (ev3_motor_emit(motor, now) != 0) {
				return -1;
			}
			uint64 edge = ev3_motor_next(motor);
			if (edge < next) {
				next = edge;
			}
		}
		if (body->deadline > now) {
			result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
			result->can_skip = TRUE;
			result->next_event_interval = next - now;
			return 0;
		}
		if (finish_step(body, FALSE) != 0) {
			return -1;
		}
	}
}

static sint32 body_reset(void *instance)
{
	Body *body = instance;
	uint64 now = body->target_ops->time_now(body->target);
	body->deadline = now + body->duration;
	body->count = 0;
	body->failed = FALSE;
	for (uint32 i = 0; i < EV3_MOTOR_PORTS; i++) {
		double angle;
		if (read_angle(body, i, &angle) != 0 ||
		    ev3_motor_reset(&body->motors[i], now, angle) != 0) {
			return -1;
		}
	}
	return read_sensors(body);
}

static sint32 body_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Body *body = instance;
	for (uint32 i = 0; i < EV3_MOTOR_PORTS; i++) {
		if (ev3_motor_connect(&body->motors[i], args, body->node, i) != 0) {
			return -1;
		}
	}
	return 0;
}

static void body_destroy(void *instance)
{
	Body *body = instance;
	lock();
	Body **link = &bodies;
	while (*link && *link != body) {
		link = &(*link)->next;
	}
	if (*link) {
		*link = body->next;
	}
	unlock();
	free(body->pending);
	ev3_world_close(body->world);
	free(body);
}

static sint32 body_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	if (!ops || !ops->time_now || !ops->time_frequency_hz || !ops->host_value) {
		return -1;
	}
	Body *body = calloc(1, sizeof(*body));
	if (!body) {
		return -1;
	}
	body->target_ops = ops;
	body->target = args->target;
	body->node = args->node;
	body->world = ev3_world_open(ops, args->target);
	if (!body->world) {
		free(body);
		return -1;
	}
	body->rate.hz = ops->time_frequency_hz(args->target);
	uint64_t rest = 0;
	body->duration = athrill_clocks_of_counts_rest(body->rate, ev3_world_step_usec(body->world),
		ATHRILL_USEC_PER_SECOND, &rest);
	if (!body->duration || rest) {
		body_destroy(body);
		return -1;
	}
	body->battery = ev3_world_battery_mv(body->world);
	for (uint32 i = 0; i < SENSOR_PORTS; i++) {
		body->sensors[i] = ev3_world_sensor_kind(body->world, i);
	}
	for (uint32 i = 0; i < EV3_MOTOR_PORTS; i++) {
		body->kinds[i] = ev3_world_motor_kind(body->world, i);
		body->motors[i].present = body->kinds[i] != EV3_MOTOR_NONE;
		body->motors[i].target_ops = ops;
		body->motors[i].target = args->target;
	}
	lock();
	body->next = bodies;
	bodies = body;
	unlock();
	*instance = body;
	return 0;
}

static const AthrillDeviceModelOps model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps), .model_name = "ev3-body", .model_version = "1",
	.create = body_create, .destroy = body_destroy, .connect = body_connect,
	.reset = body_reset, .tick = body_tick
};

static const char *const compatibles[] = { "lego,ev3-body" };
static const AthrillDeviceModelRegistration models[] = { { compatibles, 1, &model } };

EXPORT const uint32 athrill_device_plugin_multi_instance_v1 = 1;
EXPORT const uint32 athrill_device_plugin_process_state_v1 = 1;
EXPORT const AthrillDevicePlugin athrill_device_plugin_v1 = {
	ATHRILL_DEVICE_PLUGIN_MAGIC, ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDevicePlugin), "ev3", "1", models, 1
};
