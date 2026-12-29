/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "athrill_physics.h"
#include "hako_sensor_instance_model.h"
#include "hako_sensor_device_publish.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#include <unistd.h>

#define MHZ 200U
#define STEP 500U
#define END 12000U
#define TICKS (END / 100U)
#define MAX_WRITES 160U

extern const AthrillDevicePlugin athrill_device_plugin_v1;
const AthrillPhysicsModule *athrill_physics_module(void);
void athrill_physics_state(const AthrillStateParts *parts);

static bool checking;
static bool restoring_device;
static bool pending, empty, one, many, no_offset;
static char trace[] = "sensor-trace-XXXXXX";
static char flight[] = "flight-trace-XXXXXX";

typedef struct {
	uint32 steps;
	float command, sum;
	int unread;
	uint32 writes;
	HakoActuatorSample commands[MAX_WRITES];
} World;

bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	TEST_CHECK(config->restoring == restoring_device);
	*handle = calloc(1, sizeof(World));
	return *handle != NULL;
}

void hako_sensor_link_cleanup(HakoSensorLink *handle)
{
	free(handle);
}

bool hako_sensor_link_poll_events(HakoSensorLink *handle)
{
	TEST_CHECK(!checking && handle);
	return true;
}

bool hako_sensor_link_advance(HakoSensorLink *handle, uint64 last)
{
	World *w = handle;
	TEST_CHECK(!checking && !w->unread && last == w->steps * STEP);
	w->steps++;
	w->sum += w->command;
	w->unread = 1;
	return true;
}

bool hako_sensor_link_read(HakoSensorLink *handle, uint64 last, HakoSensorSample *sample, HakoGpsSample *gps,
	bool *has_gps)
{
	World *w = handle;
	TEST_CHECK(!checking && w->unread && last == (w->steps - 1U) * STEP);
	w->unread = 0;
	*sample = (HakoSensorSample){.time_usec = w->steps * STEP, .acc = {(float)w->steps, w->sum},
		.gyro = {w->command}, .mag = {2, 3, 4}, .temperature = 20, .abs_pressure = 1013};
	*has_gps = w->steps % 3U == 0U;
	if (*has_gps) {
		*gps = (HakoGpsSample){.time_usec = sample->time_usec, .lat = (int32_t)w->steps, .vn = -123,
			.fix_type = 3, .satellites_visible = 7};
	}
	return true;
}

bool hako_sensor_link_read_motor_status(HakoSensorLink *handle, uint32 index, HakoMotorStatusSample *status)
{
	World *w = handle;
	TEST_CHECK(!checking);
	if (index >= 2U) {
		return false;
	}
	*status = (HakoMotorStatusSample){.rpm = w->sum + index, .current_a = w->command,
		.voltage_v = 12, .duty = w->command / 10, .has_current = index == 0};
	return true;
}

bool hako_sensor_link_read_pose(HakoSensorLink *handle, HakoVehiclePoseSample *pose)
{
	World *w = handle;
	TEST_CHECK(!checking);
	*pose = (HakoVehiclePoseSample){w->sum, w->steps, -w->command, 1, 2, 3};
	return true;
}

bool hako_sensor_link_read_instance(HakoSensorLink *handle, uint32 index, HakoSensorSample *sample,
	HakoGpsSample *gps, bool *has_gps)
{
	World *w = handle;
	TEST_CHECK(!checking);
	if (index != 0U) {
		return false;
	}
	*sample = (HakoSensorSample){.time_usec = w->steps * STEP, .acc = {w->sum, w->command}};
	*has_gps = w->steps % 3U == 0U;
	if (*has_gps) {
		*gps = (HakoGpsSample){.time_usec = sample->time_usec, .lon = (int32_t)w->steps};
	}
	return true;
}

bool hako_sensor_link_write_actuator(HakoSensorLink *handle, const HakoActuatorSample *actuator)
{
	World *w = handle;
	TEST_CHECK(!checking && w->writes < MAX_WRITES);
	w->commands[w->writes++] = *actuator;
	w->command = actuator->controls[0];
	return true;
}

void hako_sensor_link_state_parts(HakoSensorLink *handle, const AthrillStateParts *parts)
{
	World *w = handle;
	TEST_CHECK(checking);
	const AthrillStateIo *io = parts->begin(parts->context, "link", "0", "counting", 1);
	if (io) {
		ATHRILL_STATE_U32(io, w, steps, UINT32_MAX);
		ATHRILL_STATE_F32(io, w, sum);
		ATHRILL_STATE_F32(io, w, command);
		ATHRILL_STATE_BOOL(io, w, unread);
		parts->end(parts->context);
	}
}

HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason)
{
	TEST_CHECK(!checking && handle && reason);
	return HAKO_SENSOR_LINK_RUNNING;
}

uint64 hako_sensor_link_async_sample_period_usec(HakoSensorLink *handle)
{
	TEST_CHECK(!checking && handle);
	return 0;
}

void hako_sensor_link_notify_time(HakoSensorLink *handle, uint64 time)
{
	TEST_CHECK(!checking && handle);
	(void)time;
}

bool hako_sensor_link_sensor_instance(HakoSensorLink *handle, const char *name, const char **type, uint32 *index)
{
	(void)handle;
	(void)name;
	(void)type;
	(void)index;
	return false;
}

bool hako_sensor_link_instance_sample_period(HakoSensorLink *handle, uint32 index, uint32 kind, uint64 period)
{
	(void)handle;
	(void)index;
	(void)kind;
	(void)period;
	return false;
}

bool hako_sensor_link_has_range_scan(const char *name)
{
	(void)name;
	return false;
}

int hako_sensor_link_read_range_scan(const char *name, uint64 sequence, HakoRangeScan *scan, float *ranges,
	uint32 capacity)
{
	(void)name;
	(void)sequence;
	(void)scan;
	(void)ranges;
	(void)capacity;
	return -1;
}

bool hako_sensor_publish_visual_state(const HakoVisualStateOutput *output, const HakoVehiclePoseSample *pose,
	const float *duty, uint32 count, uint32 sequence)
{
	(void)output;
	(void)pose;
	(void)duty;
	(void)count;
	(void)sequence;
	TEST_CHECK(false);
	return false;
}

bool hako_sensor_read_rotor_fault(const HakoVisualStateOutput *input, float *scale, uint32 max, uint32 *count)
{
	(void)input;
	(void)scale;
	(void)max;
	(void)count;
	TEST_CHECK(false);
	return false;
}

typedef struct {
	void *device;
	World *world;
	const AthrillDeviceModelOps *ops;
	const AthrillDeviceMotorStatusOps *motors;
	uint64 next;
} Machine;

static uint64 frequency(void *context)
{
	TEST_CHECK(!checking && context);
	return MHZ * 1000000U;
}

static std_bool restoring(void *context)
{
	TEST_CHECK(context);
	return restoring_device;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	TEST_CHECK(context);
	if (!strcmp(key, "HAKO_AIRCRAFT_CONFIG_PATH")) {
		*value = "world.json";
	} else if (!strcmp(key, "HAKO_SENSOR_DEVICE_TRACE_PATH")) {
		*value = trace;
	} else if (!strcmp(key, "HAKO_SENSOR_DEVICE_FLIGHT_TRACE_PATH")) {
		*value = flight;
	} else {
		return -1;
	}
	return 0;
}

static sint32 motor_status(void *context, const AthrillDeviceMotorStatusOps *ops, void *device)
{
	Machine *m = context;
	TEST_CHECK(!checking && device == m->device);
	m->motors = ops;
	return 0;
}

static sint32 fault(void *context, const AthrillDeviceEscFaultOps *ops, void *device)
{
	TEST_CHECK(!checking && context && ops && device);
	return 0;
}

static void start(Machine *m)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_frequency_hz = frequency, .host_value = host_value,
		.restoring = restoring
	};
	static const AthrillDeviceNode node = {.path = "/sensor"};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .motor_status_provide = motor_status, .esc_fault_provide = fault
	};
	AthrillDeviceCreateArgs create = {&target, m, &node};
	AthrillDeviceConnectArgs connect = {&resources, m};
	m->ops = athrill_device_plugin_v1.models[0].ops;
	TEST_CHECK(m->ops->state && !m->ops->create(&create, &m->device));
	TEST_CHECK(!m->ops->connect(m->device, &connect) && !m->ops->reset(m->device));
	m->world = hako_sensor_device_model_link(m->device);
	TEST_CHECK(m->world && m->motors);
}

typedef struct {
	StateBuffer device, link;
	AthrillStateIo io;
	unsigned visits;
} Snapshot;

static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type,
	uint32 version)
{
	Snapshot *s = context;
	TEST_CHECK(!strcmp(kind, "link") && !strcmp(name, "0") && !strcmp(type, "counting") && version == 1);
	s->visits++;
	return s->io.mode == ATHRILL_STATE_LOADED ? NULL : &s->io;
}

static void end(void *context)
{
	(void)context;
}

static uint64 (*read_value)(void *, const char *, AthrillStateType, void *, uint64);

static uint64 observe(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	uint64 bits = read_value(context, name, type, field, most);
	if (!strcmp(name, "has_pending")) {
		pending |= bits != 0;
	} else if (!strcmp(name, "ahead_count")) {
		empty |= bits == 0;
		one |= bits == 1;
		many |= bits > 1;
	} else if (!strcmp(name, "has_time_offset")) {
		no_offset |= bits == 0;
	}
	return bits;
}

static void visit(Machine *m, Snapshot *s, AthrillStateMode mode, uint64 cycle)
{
	AthrillStateIo io = state_io(&s->device, mode);
	s->io = state_io(&s->link, mode);
	AthrillStateParts parts = {ATHRILL_STATE_ABI, sizeof(parts), mode, s, begin, end};
	s->visits = 0;
	if (mode == ATHRILL_STATE_LOADED) {
		m->ops->state->loaded(m->device);
	} else {
		if (mode == ATHRILL_STATE_ASK) {
			m->ops->state->ask(m->device, &io);
			read_value = io.value;
			io.value = observe;
		}
		m->ops->state->fields(m->device, &io);
	}
	m->ops->state->parts(m->device, &parts);
	TEST_CHECK(s->visits == (cycle ? 0U : 1U));
	if (cycle) {
		athrill_physics_state(&parts);
	}
	TEST_CHECK(s->visits == 1);
	if (mode == ATHRILL_STATE_LOAD || mode == ATHRILL_STATE_CHECK) {
		TEST_CHECK(s->device.position == s->device.size && s->link.position == s->link.size);
	}
}

static void compare(const StateBuffer *a, const StateBuffer *b)
{
	TEST_CHECK(a->size == b->size && !memcmp(a->data, b->data, a->size));
}

static void release(Snapshot *s)
{
	free(s->device.data);
	free(s->link.data);
}

static void mark(const char *path)
{
	FILE *f = fopen(path, "w");
	TEST_CHECK(f && fputs("original", f) >= 0 && !fclose(f));
}

static void check_trace(const char *path, bool loaded)
{
	FILE *f = fopen(path, "r");
	char text[16] = {0};
	TEST_CHECK(f);
	TEST_CHECK(loaded ? fgetc(f) == EOF : fgets(text, sizeof(text), f) && !strcmp(text, "original"));
	TEST_CHECK(!fclose(f));
}

static void restore(Machine *m, Snapshot *s, uint64 cycle)
{
	mark(trace);
	mark(flight);
	restoring_device = true;
	start(m);
	checking = true;
	visit(m, s, ATHRILL_STATE_CHECK, cycle);
	visit(m, s, ATHRILL_STATE_LOAD, cycle);
	check_trace(trace, false);
	check_trace(flight, false);
	visit(m, s, ATHRILL_STATE_LOADED, cycle);
	restoring_device = false;
	check_trace(trace, true);
	check_trace(flight, true);
	Snapshot copy = {0};
	visit(m, &copy, ATHRILL_STATE_SAVE, cycle);
	compare(&s->device, &copy.device);
	compare(&s->link, &copy.link);
	release(&copy);
}

typedef struct {
	AthrillDeviceTickResult tick;
	AthrillDeviceSensorSample sample, instance, history;
	AthrillDeviceGpsSample gps, instance_gps;
	AthrillDeviceMotorStatus motors[2];
	uint64 next;
	uint32 steps;
	int has_gps, instance_has_gps, has_history;
} Reading;

static void tick(Machine *m, uint64 now, Reading *r)
{
	float command = (float)(1U + (now / STEP) % 7U);
	TEST_CHECK(!m->ops->values->actuator_output(m->device, &command, 1));
	TEST_CHECK(!m->ops->tick(m->device, now * MHZ, &r->tick));
	m->next = now * MHZ + r->tick.next_event_interval;
	r->next = m->next;
	r->steps = m->world->steps;
	TEST_CHECK(!m->ops->values->sensor_sample(m->device, &r->sample));
	TEST_CHECK(!hako_sensor_device_instance_sample(m->device, 0, &r->instance));
	r->has_history = !hako_sensor_device_instance_sample_at(m->device, 0, now * MHZ / 2, &r->history);
	r->has_gps = !m->ops->values->gps_sample(m->device, &r->gps);
	r->instance_has_gps = !hako_sensor_device_instance_gps_sample(m->device, 0, &r->instance_gps);
	TEST_CHECK(r->has_gps == r->instance_has_gps);
	for (uint32 i = 0; i < 2; ++i) {
		TEST_CHECK(!m->motors->motor_status(m->device, i, &r->motors[i]));
	}
}

/* Only one vehicle can own the conductor's cycle. Run A to the end before starting B. */
static void run(uint64 cycle, uint64 cut, bool after_work)
{
	const AthrillPhysicsModule *physics = athrill_physics_module();
	Machine a = {0}, b = {0};
	Snapshot s = {0};
	Reading expected[TICKS] = {0};
	HakoActuatorSample commands[MAX_WRITES];
	uint32 first = 0, writes;
	if (cycle) {
		TEST_CHECK(physics->open(cycle * 1000U));
	}
	start(&a);
	for (uint64 now = 0; now <= END; now += 100) {
		bool work = cycle && now < END && now % cycle == 0;
		if (work && (now != cut || after_work)) {
			physics->work((AthrillSimTime){now * 1000U});
		}
		if (now == cut) {
			checking = true;
			visit(&a, &s, ATHRILL_STATE_ASK, cycle);
			visit(&a, &s, ATHRILL_STATE_SAVE, cycle);
			checking = false;
			first = a.world->writes;
			b.next = a.next;
			if (work && !after_work) {
				physics->work((AthrillSimTime){now * 1000U});
			}
		}
		if (now < END) {
			tick(&a, now, &expected[now / 100]);
		}
	}
	writes = a.world->writes - first;
	memcpy(commands, &a.world->commands[first], writes * sizeof(*commands));
	a.ops->destroy(a.device);
	restore(&b, &s, cycle);
	checking = false;
	for (uint64 now = cut; now < END; now += 100) {
		if (cycle && now % cycle == 0 && (now != cut || !after_work)) {
			physics->work((AthrillSimTime){now * 1000U});
		}
		Reading actual = {0};
		tick(&b, now, &actual);
		TEST_CHECK(!memcmp(&expected[now / 100], &actual, sizeof(actual)));
	}
	TEST_CHECK(b.world->writes == writes);
	for (uint32 i = 0; i < writes; ++i) {
		const HakoActuatorSample *cmd = &b.world->commands[i];
		TEST_CHECK(cmd->time_usec == commands[i].time_usec && cmd->mode == commands[i].mode &&
			cmd->flags == commands[i].flags && !memcmp(cmd->controls, commands[i].controls, sizeof(cmd->controls)));
	}
	b.ops->destroy(b.device);
	release(&s);
	if (cycle) {
		physics->close();
	}
}

int main(void)
{
	static const uint64 cycles[] = {0, 100, 500, 1500, 10000};
	TEST_CHECK(!close(mkstemp(trace)) && !close(mkstemp(flight)));
	for (size_t i = 0; i < sizeof(cycles) / sizeof(cycles[0]); ++i) {
		uint64 cycle = cycles[i];
		for (uint64 cut = 0; cut <= END; cut += 100) {
			run(cycle, cut, false);
			if (cycle && cut < END && cut % cycle == 0) {
				run(cycle, cut, true);
			}
		}
	}
	TEST_CHECK(pending && empty && one && many && no_offset);
	TEST_CHECK(!unlink(trace) && !unlink(flight));
	return 0;
}
