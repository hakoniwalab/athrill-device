/*
 * athrill3 --physics (include/athrill_physics.h) with the sensor device: the conductor takes a
 * small world on, and the device hands out its samples. The world counts: each step of 500 us
 * adds the command, so a sample tells which commands it was made with.
 *
 * Expected, from the interface and not from the code:
 * - every sample comes at its time, also when the cycle is longer or shorter than a step;
 * - with a cycle that is no longer than a step, all is as when the device takes the world on;
 * - with a longer one a command is late by less than a cycle, and never early;
 * - a machine that has ended does not stop the world, and its samples are not kept;
 * - a reset of the device neither repeats nor loses a sample; a vehicle made while the
 *   machines run starts with the next cycle;
 * - when the physics fails, the samples before are given, then the tick fails and says why.
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "athrill_physics.h"
#include "hako_sensor_device_link.h"
#include "hako_sensor_instance_model.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define MHZ		200ULL
#define STEP_USEC	500U
#define END_USEC	40000U
#define SAMPLES		(END_USEC / STEP_USEC)

extern const AthrillDevicePlugin athrill_device_plugin_v1;
const AthrillPhysicsModule *athrill_physics_module(void);

/* ---- the world ---- */

static struct {
	uint32_t steps;
	uint32_t fails_at;		/* this step fails; 0: none */
	float command;
	float sum;
	bool unread;
	bool made;
	bool conductor_steps;
} world;

bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	memset(&world, 0, sizeof(world));
	world.made = true;
	world.conductor_steps = config->conductor_steps;
	*handle = &world;
	return true;
}

bool hako_sensor_link_poll_events(HakoSensorLink *handle)
{
	(void)handle;
	return true;
}

static bool failed(void)
{
	return world.fails_at != 0U && world.steps + 1U >= world.fails_at;
}

bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec)
{
	(void)handle;
	TEST_CHECK(last_time_usec == (uint64_t)world.steps * STEP_USEC);
	TEST_CHECK(!world.unread);
	if (failed()) {
		return false;
	}
	world.steps++;
	world.sum += world.command;
	world.unread = true;
	return true;
}

bool hako_sensor_link_read(HakoSensorLink *handle, uint64_t last_time_usec, HakoSensorSample *sensor, HakoGpsSample *gps,
	bool *has_gps)
{
	(void)handle;
	(void)last_time_usec;
	(void)gps;
	if (!world.unread) {
		return false;
	}
	world.unread = false;
	memset(sensor, 0, sizeof(*sensor));
	sensor->time_usec = (uint64_t)world.steps * STEP_USEC;
	sensor->acc[0] = (float)world.steps;
	sensor->acc[1] = world.sum;
	*has_gps = false;
	return true;
}

HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason)
{
	(void)handle;
	*reason = failed() ? "test: the step failed" : NULL;
	return failed() ? HAKO_SENSOR_LINK_FAILED : HAKO_SENSOR_LINK_RUNNING;
}

bool hako_sensor_link_write_actuator(HakoSensorLink *handle, const HakoActuatorSample *actuator)
{
	(void)handle;
	world.command = actuator->controls[0];
	return true;
}

uint64_t hako_sensor_link_async_sample_period_usec(HakoSensorLink *handle)
{
	(void)handle;
	return 0U;
}

void hako_sensor_link_notify_time(HakoSensorLink *handle, uint64_t time_usec)
{
	(void)handle;
	(void)time_usec;
}

bool hako_sensor_link_read_motor_status(HakoSensorLink *handle, uint32_t index, HakoMotorStatusSample *status)
{
	(void)handle;
	(void)index;
	(void)status;
	return false;
}

bool hako_sensor_link_read_pose(HakoSensorLink *handle, HakoVehiclePoseSample *pose)
{
	(void)handle;
	(void)pose;
	return false;
}

bool hako_sensor_link_sensor_instance(HakoSensorLink *handle, const char *name, const char **type, uint32_t *index)
{
	(void)handle;
	(void)name;
	(void)type;
	(void)index;
	return false;
}

bool hako_sensor_link_read_instance(HakoSensorLink *handle, uint32_t index, HakoSensorSample *sensor, HakoGpsSample *gps,
	bool *has_gps)
{
	(void)handle;
	(void)index;
	(void)sensor;
	(void)gps;
	(void)has_gps;
	return false;
}

bool hako_sensor_link_instance_sample_period(HakoSensorLink *handle, uint32_t index, uint32_t kind, uint64_t period_ns)
{
	(void)handle;
	(void)index;
	(void)kind;
	(void)period_ns;
	return false;
}

bool hako_sensor_link_has_range_scan(const char *name)
{
	(void)name;
	return false;
}

int hako_sensor_link_read_range_scan(const char *name, uint64_t sequence, HakoRangeScan *scan,
	float *ranges, uint32_t capacity)
{
	(void)name;
	(void)sequence;
	(void)scan;
	(void)ranges;
	(void)capacity;
	return -1;
}

void hako_sensor_link_cleanup(HakoSensorLink *handle)
{
	(void)handle;
	world.made = false;
}

/* ---- the machine ---- */

static uint64 time_frequency(void *t)
{
	(void)t;
	return MHZ * 1000000U;
}

static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	if (strcmp(key, "HAKO_AIRCRAFT_CONFIG_PATH") != 0) {
		return -1;
	}
	*value = "world.json";
	return 0;
}

typedef struct {
	const AthrillDeviceModelOps *ops;
	void *instance;
	uint64 next_event;		/* in clocks */
	uint32 taken;			/* samples so far */
	float sample[SAMPLES + 1U][2];
	uint64 time_usec[SAMPLES + 1U];
} Machine;

static const AthrillDeviceModelOps *sensor_device_ops(void)
{
	uint32 i;
	for (i = 0U; i < athrill_device_plugin_v1.model_count; i++) {
		const AthrillDeviceModelRegistration *r = &athrill_device_plugin_v1.models[i];
		if (strcmp(r->compatibles[0], "hakoniwa,sensor-device") == 0) {
			return r->ops;
		}
	}
	return NULL;
}

static void make(Machine *machine)
{
	static const AthrillDeviceTargetOps target_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceTargetOps),
		.time_frequency_hz = time_frequency, .host_value = host_value,
	};
	AthrillDeviceNode node;
	AthrillDeviceCreateArgs args;

	memset(machine, 0, sizeof(*machine));
	memset(&node, 0, sizeof(node));
	machine->ops = sensor_device_ops();
	node.path = "/sensor";
	args.target_ops = &target_ops;
	args.target = NULL;
	args.node = &node;
	TEST_CHECK(machine->ops->create(&args, &machine->instance) == 0);
	TEST_CHECK(machine->ops->reset(machine->instance) == 0);
}

/* One tick, and the new sample if one came with it. Returns the tick's status. */
static sint32 tick(Machine *machine, uint64 now_usec)
{
	AthrillDeviceTickResult result;
	AthrillDeviceSensorSample sample;
	const uint64 now = now_usec * MHZ;

	if (now < machine->next_event) {
		return 0;
	}
	result.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (machine->ops->tick(machine->instance, now, &result) != 0) {
		return -1;
	}
	TEST_CHECK(result.next_event_interval != 0U && result.next_event_interval != ATHRILL_DEVICE_NO_EVENT);
	machine->next_event = now + result.next_event_interval;
	TEST_CHECK(hako_sensor_device_sensor_sample(machine->instance, &sample) == 0);
	if (sample.acceleration[0] >= 1.0F &&
	    (machine->taken == 0U || sample.acceleration[0] != machine->sample[machine->taken - 1U][0])) {
		TEST_CHECK(machine->taken < SAMPLES + 1U);
		machine->sample[machine->taken][0] = sample.acceleration[0];
		machine->sample[machine->taken][1] = sample.acceleration[1];
		machine->time_usec[machine->taken++] = now_usec;
	}
	return 0;
}

/* The firmware's command from this time on: every step has another one. */
static float command_at(uint64 usec)
{
	return (float)(1U + (usec / STEP_USEC) % 7U);
}

static void command(Machine *machine, uint64 usec)
{
	const float32 value = command_at(usec);

	TEST_CHECK(machine->ops->values->actuator_output(machine->instance, &value, 1U) == 0);
}

/* A run up to END_USEC in steps of 100 us; the commands come between the ticks. */
static void run(Machine *machine, uint64 cycle_usec)
{
	const AthrillPhysicsModule *physics = athrill_physics_module();
	uint64 now;

	if (cycle_usec != 0U) {
		TEST_CHECK(physics->open(cycle_usec * 1000U) != 0);
	}
	make(machine);
	TEST_CHECK(world.conductor_steps == (cycle_usec != 0U));
	command(machine, 0U);
	if (cycle_usec != 0U) {
		TEST_CHECK(physics->ready() != 0);
	}
	for (now = 0U; now < END_USEC; now += 100U) {
		if (cycle_usec != 0U && now % cycle_usec == 0U) {
			const AthrillSimTime begin = { now * 1000U };
			physics->work(begin);
		}
		TEST_CHECK(tick(machine, now) == 0);
		if (now % STEP_USEC == 200U) {
			command(machine, now + STEP_USEC);	/* for the next step */
		}
	}
	machine->ops->destroy(machine->instance);
	if (cycle_usec != 0U) {
		physics->close();
	}
}

static void on_time(const Machine *machine)
{
	uint32 i;

	TEST_CHECK(machine->taken == SAMPLES);
	for (i = 0U; i < SAMPLES; i++) {
		TEST_CHECK(machine->time_usec[i] == i * STEP_USEC);
		TEST_CHECK(machine->sample[i][0] == (float)(i + 1U));
	}
}

static void test_cycles(void)
{
	static Machine device;
	static Machine conductor;
	static const uint64 cycles[] = { 100U, 250U, 500U, 1000U, 1500U, 2000U, 10000U };
	uint32 c;
	uint32 i;

	run(&device, 0U);
	on_time(&device);
	for (c = 0U; c < sizeof(cycles) / sizeof(cycles[0]); c++) {
		run(&conductor, cycles[c]);
		on_time(&conductor);
		if (cycles[c] <= STEP_USEC) {
			TEST_CHECK(memcmp(conductor.sample, device.sample, sizeof(device.sample)) == 0);
			continue;
		}
		for (i = 1U; i < SAMPLES; i++) {
			/* the step from sample i - 1 to i has the command of its cycle's begin */
			const uint64 begin = (uint64)(i - 1U) * STEP_USEC / cycles[c] * cycles[c];
			TEST_CHECK(conductor.sample[i][1] - conductor.sample[i - 1U][1] == command_at(begin));
		}
	}
}

static void work(uint64 begin_usec)
{
	const AthrillSimTime begin = { begin_usec * 1000U };

	athrill_physics_module()->work(begin);
}

static void test_ended_machine(void)
{
	static Machine machine;
	uint32 i;

	TEST_CHECK(athrill_physics_module()->open(1000000U) != 0);
	TEST_CHECK(athrill_physics_module()->ready() == 0);	/* no vehicle */
	make(&machine);
	TEST_CHECK(athrill_physics_module()->ready() != 0);
	for (i = 0U; i < 100U; i++) {
		work(1000U * i);
	}
	TEST_CHECK(world.steps == 201U);	/* the first sample and two in each cycle */
	/* only what is not over yet is still there: the samples of 99.0, 99.5 and 100 ms */
	TEST_CHECK(tick(&machine, 100000U) == 0);
	TEST_CHECK(machine.taken == 1U && machine.sample[0][0] == 201.0F);
	machine.ops->destroy(machine.instance);
	work(100000U);				/* no vehicle any more: nothing to do */
	athrill_physics_module()->close();
}

static void test_reset_and_late(void)
{
	static Machine machine;
	uint64 now;

	TEST_CHECK(athrill_physics_module()->open(1000000U) != 0);
	make(&machine);
	/* made at 1.3 ms: the first sample is there with the cycle from 2 ms */
	TEST_CHECK(tick(&machine, 1300U) == 0);
	TEST_CHECK(machine.taken == 0U && machine.next_event == 2000U * MHZ);
	for (now = 2000U; now < 10000U; now += 100U) {
		if (now % 1000U == 0U) {
			work(now);
		}
		if (now == 5300U) {
			TEST_CHECK(machine.ops->reset(machine.instance) == 0);
		}
		TEST_CHECK(tick(&machine, now) == 0);
	}
	TEST_CHECK(machine.taken == 16U);
	TEST_CHECK(machine.time_usec[0] == 2000U && machine.sample[0][0] == 1.0F);
	TEST_CHECK(machine.time_usec[15] == 9500U && machine.sample[15][0] == 16.0F);
	machine.ops->destroy(machine.instance);
	athrill_physics_module()->close();
}

static void test_failure(void)
{
	static Machine machine;

	TEST_CHECK(athrill_physics_module()->open(1000000U) != 0);
	make(&machine);
	world.fails_at = 3U;
	work(0U);
	TEST_CHECK(tick(&machine, 0U) == 0 && machine.taken == 1U);
	TEST_CHECK(tick(&machine, 500U) != 0);	/* needs the sample of 1 ms next */
	machine.ops->destroy(machine.instance);
	athrill_physics_module()->close();
}

int main(void)
{
	test_cycles();
	test_ended_machine();
	test_reset_and_late();
	test_failure();
	puts("hako sensor physics: ok");
	return 0;
}
