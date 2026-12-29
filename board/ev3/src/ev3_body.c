/* SPDX-License-Identifier: MIT */
#include "ev3_runtime.h"
#include "athrill_clock_rate.h"
#include "hako_sensor_physics_module.h"
#include "hako_step_worker.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif

typedef struct {
	Ev3Drive commands[EV3_PORTS];
	uint64 end;
} WorldStep;

typedef struct {
	struct Body *body;
	Ev3Drive commands[EV3_PORTS];
	AthrillDeviceEv3Sample sample;
	Ev3Wheel wheels[EV3_PORTS];
	sint32 result;
	char error[EV3_ERROR_SIZE];
} ParallelStep;

typedef struct Body {
	struct Body *next;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	Ev3Runtime runtime;
	AthrillClockRate rate;
	uint64 duration, deadline, origin;
	Ev3Motor motors[EV3_PORTS];
	AthrillDeviceEv3Sample *samples;
	uint64 sample_count;
	size_t sample_capacity;
	WorldStep *pending;
	size_t count, capacity;
	unsigned parallel;
	HakoStepWorker *worker;
	ParallelStep *steps;
	std_bool worker_failed;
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

static sint32 sample_at(void *instance, uint64 clock, AthrillDeviceEv3Sample *sample)
{
	const Body *body = instance;
	if (!body->sample_count || !sample) {
		return -1;
	}
	uint64 index = clock > body->origin ? (clock - body->origin) / body->duration : 0;
	if (index >= body->sample_count) {
		index = body->sample_count - 1;
	}
	if (body->sample_count - index > body->sample_capacity) {
		fprintf(stderr, "ev3-body: clock %llu is older than the retained sensor history\n",
			(unsigned long long)clock);
		return -1;
	}
	*sample = body->samples[index % body->sample_capacity];
	return 0;
}

static uint64 next_change(void *instance, uint64 clock)
{
	const Body *body = instance;
	if (clock < body->origin) {
		return body->origin;
	}
	uint64 remaining = body->duration - (clock - body->origin) % body->duration;
	return remaining <= UINT64_MAX - clock ? clock + remaining : ATHRILL_DEVICE_NO_EVENT;
}

static uint32 battery_mv(void *instance)
{
	const Body *body = instance;
	return body->runtime.config.battery_mv;
}

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

static const AthrillDeviceEv3InputOps input_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(input_ops),
	sample_at, next_change, battery_mv
};

static sint32 start_history(Body *body)
{
	/* A skipped UART can catch up until its watchdog expires. Keep that interval
	 * plus one conductor cycle and both endpoints, even for a fractional step. */
	uint64 step = hako_sensor_link_step_usec(body->runtime.link);
	uint64 cycle = hako_sensor_physics_cycle_usec();
	uint64 capacity = (EV3_WATCHDOG_MS * 1000 + cycle) / step + 2;
	if (capacity > SIZE_MAX / sizeof(*body->samples)) {
		return -1;
	}
	if (capacity != body->sample_capacity) {
		AthrillDeviceEv3Sample *samples = calloc(capacity, sizeof(*samples));
		if (!samples) {
			return -1;
		}
		free(body->samples);
		body->samples = samples;
		body->sample_capacity = capacity;
	}
	body->sample_count = 1;
	return ev3_runtime_reset(&body->runtime, &body->samples[0]);
}

static sint32 step_failed(const char *error)
{
	if (*error) {
		fprintf(stderr, "%s\n", error);
	}
	return -1;
}

static sint32 run_step(Body *body, const WorldStep *step)
{
	AthrillDeviceEv3Sample *sample = &body->samples[body->sample_count % body->sample_capacity];
	char error[EV3_ERROR_SIZE];
	if (ev3_runtime_step(&body->runtime, step->commands, sample, error) != 0) {
		return step_failed(error);
	}
	body->sample_count++;
	return 0;
}

static sint32 schedule_motors(Body *body, uint64 end, const Ev3Wheel wheels[])
{
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		if (ev3_motor_schedule(&body->motors[i], end, body->duration, wheels[i].angle) != 0) {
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

static int step_in_worker(void *context)
{
	ParallelStep *step = context;
	Body *body = step->body;
	Ev3Runtime *runtime = &body->runtime;
	/* Only the worker sees a failure before the CPU reaches its boundary. */
	if (body->worker_failed) {
		return -1;
	}
	step->result = ev3_runtime_step(runtime, step->commands, &step->sample, step->error);
	if (step->result != 0) {
		body->worker_failed = TRUE;
		return step->result;
	}
	memcpy(step->wheels, runtime->wheels, sizeof(step->wheels));
	return step->result;
}

static sint32 measure_commands(Body *body, std_bool boundary, Ev3Drive commands[])
{
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		if (ev3_motor_command(&body->motors[i], body->deadline, body->duration, boundary, &commands[i]) != 0) {
			return -1;
		}
	}
	body->deadline += body->duration;
	return 0;
}

static sint32 finish_parallel_step(Body *body)
{
	ParallelStep *step = &body->steps[(body->sample_count - 1) % body->parallel];
	if (hako_step_worker_wait(body->worker) != 0) {
		return step_failed(step->error);
	}
	/* The next ring slot can still hold the oldest readable sample. */
	body->samples[body->sample_count % body->sample_capacity] = step->sample;
	body->sample_count++;
	if (schedule_motors(body, body->deadline, step->wheels) != 0 ||
	    measure_commands(body, FALSE, step->commands) != 0) {
		return -1;
	}
	hako_step_worker_start(body->worker, step_in_worker, step);
	return 0;
}

static std_bool restoring(const Body *body)
{
	const AthrillDeviceTargetOps *ops = body->target_ops;
	return ops->struct_size >= offsetof(AthrillDeviceTargetOps, restoring) + sizeof(ops->restoring) &&
		ops->restoring && ops->restoring(body->target);
}

static sint32 finish_step(Body *body, std_bool boundary)
{
	WorldStep step = { .end = body->deadline };
	if (measure_commands(body, boundary, step.commands) != 0) {
		return -1;
	}
	if (hako_sensor_physics_cycle_usec()) {
		return queue_step(body, &step);
	}
	if (run_step(body, &step) != 0) {
		return -1;
	}
	return schedule_motors(body, step.end, body->runtime.wheels);
}

static std_bool incompatible_physics(const Body *body)
{
	if (body->parallel && hako_sensor_physics_cycle_usec()) {
		fprintf(stderr, "ev3-body: DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL %u cannot be used with --physics\n",
			body->parallel);
		return TRUE;
	}
	return FALSE;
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
		if (incompatible_physics(body)) {
			body->failed = TRUE;
			continue;
		}
		uint64 now = athrill_clock_at_usec_up(body->rate, begin_usec);
		while (body->deadline <= now && !body->failed) {
			body->failed = finish_step(body, TRUE) != 0;
		}
		for (size_t i = 0; i < body->count && !body->failed; i++) {
			body->failed = run_step(body, &body->pending[i]) != 0;
		}
		if (body->count && !body->failed) {
			body->failed = schedule_motors(body, body->pending[body->count - 1].end,
				body->runtime.wheels) != 0;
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
	if (incompatible_physics(body)) {
		body->failed = TRUE;
		return -1;
	}
	for (;;) {
		uint64 next = body->deadline;
		for (uint32 i = 0; i < EV3_PORTS; i++) {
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
		if (body->parallel) {
			body->failed = finish_parallel_step(body) != 0;
			if (body->failed) {
				return -1;
			}
		} else if (finish_step(body, FALSE) != 0) {
			return -1;
		}
	}
}

static sint32 create_worker(Body *body)
{
	body->worker_failed = FALSE;
	body->worker = hako_step_worker_create(body->parallel);
	if (!body->worker) {
		fprintf(stderr, "ev3-body: cannot create physics worker\n");
		return -1;
	}
	return 0;
}

static sint32 body_reset(void *instance)
{
	Body *body = instance;
	hako_step_worker_destroy(body->worker);
	body->worker = NULL;
	body->failed = TRUE;
	if (incompatible_physics(body)) {
		return -1;
	}
	uint64 now = body->target_ops->time_now(body->target);
	body->origin = now;
	body->deadline = now + body->duration;
	body->count = 0;
	if (start_history(body) != 0) {
		return -1;
	}
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		if (ev3_motor_reset(&body->motors[i], now, body->runtime.wheels[i].angle) != 0) {
			return -1;
		}
	}
	if (body->parallel && !restoring(body)) {
		if (create_worker(body) != 0) {
			return -1;
		}
		for (unsigned i = 0; i < body->parallel; i++) {
			ParallelStep *step = &body->steps[i];
			step->body = body;
			for (unsigned motor = 0; motor < EV3_PORTS; motor++) {
				step->commands[motor] = (Ev3Drive){ .coast = 1 };
			}
			hako_step_worker_start(body->worker, step_in_worker, step);
		}
	}
	body->failed = FALSE;
	return 0;
}

static sint32 body_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Body *body = instance;
	const AthrillDeviceResourceOps *resources = args->resources;
	if (!resources || resources->abi_minor < 35 ||
	    resources->struct_size < offsetof(AthrillDeviceResourceOps, ev3_input_provide) +
		sizeof(resources->ev3_input_provide) || !resources->ev3_input_provide) {
		fprintf(stderr, "ev3-body: host needs ev3_input_provide (ABI 1.35)\n");
		return -1;
	}
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		if (ev3_motor_connect(&body->motors[i], args, body->node, i) != 0) {
			return -1;
		}
	}
	body->origin = body->target_ops->time_now(body->target);
	if (start_history(body) != 0) {
		return -1;
	}
	return resources->ev3_input_provide(args->context, &input_ops, body);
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
	hako_step_worker_destroy(body->worker);
	free(body->steps);
	free(body->pending);
	free(body->samples);
	ev3_runtime_close(&body->runtime);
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
	const char *parallel = ev3_setting(args, "DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL");
	if (parallel) {
		char *end;
		unsigned long depth = strtoul(parallel, &end, 10);
		if (*parallel < '0' || *parallel > '9' || *end || depth > 8) {
			fprintf(stderr, "ev3-body: DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL: expected 0 to 8\n");
			body_destroy(body);
			return -1;
		}
		body->parallel = (unsigned)depth;
	}
	if (body->parallel) {
		body->steps = calloc(body->parallel, sizeof(*body->steps));
		if (!body->steps) {
			body_destroy(body);
			return -1;
		}
	}
	if (incompatible_physics(body) || ev3_runtime_open(&body->runtime, args) != 0 ||
	    (!restoring(body) && ev3_runtime_open_trace(&body->runtime, args) != 0)) {
		body_destroy(body);
		return -1;
	}
	body->rate.hz = ops->time_frequency_hz(args->target);
	uint64_t rest = 0;
	body->duration = athrill_clocks_of_counts_rest(body->rate, hako_sensor_link_step_usec(body->runtime.link),
		ATHRILL_USEC_PER_SECOND, &rest);
	if (!body->duration || rest) {
		body_destroy(body);
		return -1;
	}
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		body->motors[i].present = body->runtime.config.motors[i] != NO_MOTOR;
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

static void body_ask(void *instance, const AthrillStateIo *io)
{
	Body *body = instance;
#ifndef HAKO_SENSOR_DEVICE_SNAPSHOT
	io->refuse(io->context, "built with a Robot Runtime that cannot be saved");
#endif
	std_bool failed = body->failed;
	if (body->worker) {
		hako_step_worker_settle(body->worker);
		failed = failed || body->worker_failed;
	}
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		failed = failed || body->motors[i].failed;
	}
	if (failed) {
		io->refuse(io->context, "the robot's world has failed");
	}
}

/* The step after which sample n comes. The oldest result of the worker is that of the next sample. */
static ParallelStep *step_ahead(Body *body, uint64 sample_count, unsigned i)
{
	return &body->steps[(sample_count - 1 + i) % body->parallel];
}

static uint32 pending_fields(Body *body, const AthrillStateIo *io)
{
	uint64 step = hako_sensor_link_step_usec(body->runtime.link);
	uint64 cycle = hako_sensor_physics_cycle_usec();
	uint32 count = (uint32)body->count;
	count = athrill_state_u32(io->value(io->context, "count", ATHRILL_STATE_TYPE_U32, &count,
		cycle ? cycle / step + 1 : 0));
	if (io->mode == ATHRILL_STATE_LOAD) {
		body->count = 0;
	}
	for (uint32 i = 0; i < count; i++) {
		WorldStep loaded = { 0 };
		WorldStep *step = io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE ?
			&body->pending[i] : &loaded;
		for (unsigned motor = 0; motor < EV3_PORTS; motor++) {
			if (body->motors[motor].present) {
				ATHRILL_STATE_F64(io, step, commands[motor].duty);
				ATHRILL_STATE_F64(io, step, commands[motor].brake);
				ATHRILL_STATE_F64(io, step, commands[motor].coast);
			}
		}
		if (io->mode == ATHRILL_STATE_LOAD && queue_step(body, step) != 0) {
			io->refuse(io->context, "no memory");
			break;
		}
	}
	return count;
}

static void body_fields(void *instance, const AthrillStateIo *io)
{
	Body *body = instance;
	uint64 origin = ATHRILL_STATE_U64(io, body, origin);
	uint64 samples = ATHRILL_STATE_U64(io, body, sample_count);
	uint32 pending = pending_fields(body, io);
	uint64 deadline = origin + (samples + pending) * body->duration;
	if (io->mode == ATHRILL_STATE_LOAD) {
		body->deadline = deadline;
		for (uint32 i = 0; i < pending && i < body->count; i++) {
			body->pending[i].end = deadline - (pending - i) * body->duration;
		}
	}
	uint64 kept = samples < body->sample_capacity ? samples : body->sample_capacity;
	for (uint64 i = samples - kept; i != samples; i++) {
		ev3_sample_fields(&body->samples[i % body->sample_capacity], io);
	}
	for (unsigned i = 0; i < body->parallel; i++) {
		ParallelStep *step = step_ahead(body, samples, i);
		ev3_sample_fields(&step->sample, io);
		for (unsigned motor = 0; motor < EV3_PORTS; motor++) {
			if (body->motors[motor].present) {
				ATHRILL_STATE_F64(io, step, wheels[motor].angle);
			}
		}
	}
	for (uint32 i = 0; i < EV3_PORTS; i++) {
		if (body->motors[i].present) {
			ev3_motor_fields(&body->motors[i], deadline, body->duration, io);
		}
	}
	ev3_runtime_fields(&body->runtime, io);
}

static int already_made(void *context)
{
	(void)context;
	return 0;
}

static void body_loaded(void *instance)
{
	Body *body = instance;
	AthrillDeviceCreateArgs args = { body->target_ops, body->target, body->node };
	body->failed = ev3_runtime_open_trace(&body->runtime, &args) != 0 ||
		(body->parallel && create_worker(body) != 0);
	for (unsigned i = 0; i < body->parallel && !body->failed; i++) {
		ParallelStep *step = step_ahead(body, body->sample_count, i);
		step->body = body;
		hako_step_worker_start(body->worker, already_made, step);
	}
}

static void body_parts(void *instance, const AthrillStateParts *parts)
{
#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
	Body *body = instance;
	if (hako_sensor_physics_cycle_usec() == 0) {
		hako_sensor_link_state_parts(body->runtime.link, parts);
	}
#else
	(void)instance;
	(void)parts;
#endif
}

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
/* With --physics the conductor owns the world, and saves it after the machines. */
void hako_sensor_device_state(const AthrillStateParts *parts)
{
	if (bodies && bodies->next) {
		parts->refuse(parts->context, "runtime", "", "more than one robot");
	} else if (bodies) {
		hako_sensor_link_state_parts(bodies->runtime.link, parts);
	}
}
#endif

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "lego,ev3-body", 2, body_ask, body_fields, body_loaded, body_parts
};

static const AthrillDeviceModelOps model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps), .model_name = "ev3-body", .model_version = "1",
	.create = body_create, .destroy = body_destroy, .connect = body_connect,
	.reset = body_reset, .tick = body_tick, .state = &state
};

static const char *const compatibles[] = { "lego,ev3-body" };
static const AthrillDeviceModelRegistration models[] = { { compatibles, 1, &model } };

EXPORT const uint32 athrill_device_plugin_multi_instance_v1 = 1;
EXPORT const uint32 athrill_device_plugin_process_state_v1 = 1;
EXPORT const AthrillDevicePlugin athrill_device_plugin_v1 = {
	ATHRILL_DEVICE_PLUGIN_MAGIC, ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDevicePlugin), "ev3", "1", models, 1
};
