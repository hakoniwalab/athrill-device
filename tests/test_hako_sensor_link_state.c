/*
 * #165: when the physics link can give no more samples, the Hakoniwa sensor
 * models end the run instead of waiting forever. Before, a failed physics step
 * made hako_sensor_link_read return false for good and wait_for_sample retried
 * it forever inside the device tick: the run hung, and looked like a very slow
 * simulation.
 *
 * Both linked models (hakoniwa,sensor-device in hako_sensor_device_model.c and
 * hakoniwa,sensor-registers in hako_sensor_registers_model.c) are built here
 * without ATHRILL_HAKONIWA_PASSIVE, against a scripted link (the fake below in
 * place of a real backend). Expected, from hako_sensor_device_link.h:
 * - FAILED or STOPPED after a read gives no sample: the tick returns -1 (the
 *   target ends the run on a failed device tick) and the output names the cause.
 * - The same when the link reports no running simulation (poll_events false).
 * - RUNNING: the tick keeps waiting, and returns 0 once a sample comes.
 * A regression hangs; alarm() (and the ctest TIMEOUT) turn that into a failure.
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "hako_sensor_device_link.h"
#include "hako_sensor_registers_model.h"
#include "test_check.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define BASE 0x20000000ULL
#define CPU_HZ 200000000ULL

extern const AthrillDevicePlugin athrill_device_plugin_v1;

/* ---- the scripted link ---- */

static struct {
	bool polling;			/* poll_events: the simulation runs */
	uint32_t empty_reads;		/* reads that give no sample before samples come */
	HakoSensorLinkState state;	/* after a read that gives none */
	const char *reason;
	uint64_t next_time_usec;	/* the next sample's time */
	bool ready;			/* advanced to a sample that was not read yet */
	uint32_t reads;
	uint32_t state_calls;
} fake;

static void fake_script(bool polling, uint32_t empty_reads, HakoSensorLinkState state,
	const char *reason)
{
	memset(&fake, 0, sizeof(fake));
	fake.polling = polling;
	fake.empty_reads = empty_reads;
	fake.state = state;
	fake.reason = reason;
	fake.next_time_usec = 1000000U;
}

bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	*handle = &fake;
	(void)config;
	return true;
}

bool hako_sensor_link_poll_events(HakoSensorLink *handle)
{
	(void)handle;
	return fake.polling;
}

bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec)
{
	(void)handle;
	(void)last_time_usec;
	fake.reads++;
	if (fake.empty_reads != 0U) {
		fake.empty_reads--;
		return false;
	}
	fake.ready = (fake.state == HAKO_SENSOR_LINK_RUNNING);
	return fake.ready;
}

/* No sample unless the model took the physics on before. */
bool hako_sensor_link_read(HakoSensorLink *handle, uint64_t last_time_usec, HakoSensorSample *sensor, HakoGpsSample *gps,
	bool *has_gps)
{
	(void)handle;
	(void)gps;
	if (!fake.ready) {
		return false;
	}
	fake.ready = false;
	memset(sensor, 0, sizeof(*sensor));
	sensor->time_usec = (fake.next_time_usec > last_time_usec) ? fake.next_time_usec
		: (last_time_usec + 1U);
	sensor->acc[2] = -9.80665F;
	fake.next_time_usec = sensor->time_usec + 4000U;
	*has_gps = false;
	return true;
}

HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason)
{
	(void)handle;
	fake.state_calls++;
	if (reason != NULL) {
		*reason = fake.reason;
	}
	return fake.state;
}

bool hako_sensor_link_write_actuator(HakoSensorLink *handle, const HakoActuatorSample *actuator)
{
	(void)handle;
	(void)actuator;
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
}

/* ---- the target ---- */

static uint64 now;

static uint64 time_now(void *t)
{
	(void)t;
	return now;
}

static uint64 time_frequency(void *t)
{
	(void)t;
	return CPU_HZ;
}

static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	(void)line;
	(void)asserted;
	return 0;
}

/* The PDU link's settings: the models take the linked path with these. */
static sint32 host_value(void *t, const char *key, const char **value)
{
	static const struct { const char *key; const char *value; } values[] = {
		{ "HAKO_SENSOR_DEVICE_ASSET", "athrill" },
		{ "HAKO_SENSOR_DEVICE_ROBOT", "Drone" },
		{ "HAKO_SENSOR_DEVICE_SENSOR_CHANNEL", "0" },
		{ "HAKO_SENSOR_DEVICE_GPS_CHANNEL", "1" },
		{ "HAKO_SENSOR_DEVICE_ACTUATOR_CHANNEL", "2" },
	};
	uint32 i;
	(void)t;
	for (i = 0U; i < sizeof(values) / sizeof(values[0]); i++) {
		if (strcmp(values[i].key, key) == 0) {
			*value = values[i].value;
			return 0;
		}
	}
	return -1;
}

static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	(void)c;
	(void)name;
	(void)data;
	(void)size;
	return -1;
}

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	if (index != 0U) {
		return -1;
	}
	*address = BASE;
	*size = 0x1000U;
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	get_property, NULL, NULL, NULL, get_reg
};

static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c;
	(void)name;
	(void)index;
	line->value = 5U;
	return 0;
}

static AthrillDeviceTargetOps target_ops;

/* ---- the models ---- */

typedef struct {
	const char *name;
	const char *compatible;
	const AthrillDeviceModelOps *ops;
	void *instance;
} Model;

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

static void model_create(Model *model)
{
	AthrillDeviceNode node;
	AthrillDeviceCreateArgs args;
	AthrillDeviceResourceOps resources;
	AthrillDeviceConnectArgs connect;

	memset(&node, 0, sizeof(node));
	node.path = "/soc/sensor@20000000";
	node.matched_compatible = model->compatible;
	node.ops = &node_ops;
	args.target_ops = &target_ops;
	args.target = NULL;
	args.node = &node;
	TEST_CHECK(model->ops->create(&args, &model->instance) == 0);
	if (model->ops->connect != NULL) {
		memset(&resources, 0, sizeof(resources));
		resources.struct_size = sizeof(resources);
		resources.get_interrupt = get_interrupt;
		connect.resources = &resources;
		connect.context = NULL;
		TEST_CHECK(model->ops->connect(model->instance, &connect) == 0);
	}
	TEST_CHECK(model->ops->reset(model->instance) == 0);
}

/* One device tick at time 0, its standard output kept in output. */
static sint32 tick_capturing(Model *model, char *output, size_t size)
{
	AthrillDeviceTickResult result;
	FILE *capture = tmpfile();
	int saved_stdout;
	sint32 status;
	size_t length;

	TEST_CHECK(capture != NULL && size > 0U);
	fflush(stdout);
	saved_stdout = dup(STDOUT_FILENO);
	TEST_CHECK(saved_stdout >= 0);
	TEST_CHECK(dup2(fileno(capture), STDOUT_FILENO) >= 0);
	now = 0U;
	result.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result.can_skip = TRUE;
	status = model->ops->tick(model->instance, now, &result);
	fflush(stdout);
	TEST_CHECK(dup2(saved_stdout, STDOUT_FILENO) >= 0);
	(void)close(saved_stdout);
	rewind(capture);
	length = fread(output, 1U, size - 1U, capture);
	output[length] = '\0';
	fclose(capture);
	return status;
}

static int checks;
static int failures;

static void expect(bool condition, const Model *model, const char *what, const char *output)
{
	checks++;
	if (!condition) {
		failures++;
		printf("FAIL %s: %s\n  output: %s\n", model->name, what, output);
	}
}

/* [#165] FAILED or STOPPED: the tick fails and the output names the cause. */
static void ends_run(Model *model, bool polling, HakoSensorLinkState state, const char *word,
	const char *reason)
{
	char output[1024];
	char wanted[256];
	sint32 status;

	model_create(model);
	fake_script(polling, 0U, state, reason);
	status = tick_capturing(model, output, sizeof(output));
	(void)snprintf(wanted, sizeof(wanted), "the link %s: %s", word, reason);
	expect(status == -1, model, "the tick fails", output);
	expect(strstr(output, "ERROR:") != NULL, model, "an ERROR line", output);
	expect(strstr(output, wanted) != NULL, model, wanted, output);
	expect(fake.state_calls >= 1U, model, "the link state is asked", output);
	expect(polling ? (fake.reads == 1U) : (fake.reads == 0U), model,
		"no read is retried after the link ended", output);
	model->ops->destroy(model->instance);
}

/* RUNNING: the tick keeps waiting through empty reads, then takes the samples. */
static void keeps_waiting(Model *model)
{
	char output[1024];
	sint32 status;

	model_create(model);
	fake_script(true, 3U, HAKO_SENSOR_LINK_RUNNING, NULL);
	status = tick_capturing(model, output, sizeof(output));
	expect(status == 0, model, "the tick succeeds once samples come", output);
	expect(fake.reads > 3U, model, "the empty reads are retried", output);
	expect(fake.state_calls == 3U, model, "the state is asked after each empty read", output);
	expect(strstr(output, "ERROR:") == NULL, model, "no error while the link runs", output);
	model->ops->destroy(model->instance);
}

int main(void)
{
	Model models[2];
	uint32 i;

#ifndef _WIN32
	(void)alarm(20U);	/* a hang (the bug) fails the test instead of the CI job */
#endif
	memset(&target_ops, 0, sizeof(target_ops));
	target_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target_ops.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.time_frequency_hz = time_frequency;
	target_ops.irq_set = irq_set;
	target_ops.host_value = host_value;

	models[0].name = "hakoniwa,sensor-device";
	models[0].compatible = "hakoniwa,sensor-device";
	models[0].ops = sensor_device_ops();
	models[1].name = "hakoniwa,sensor-registers";
	models[1].compatible = "hakoniwa,sensor-registers";
	models[1].ops = &hako_sensor_registers_model_ops;
	TEST_CHECK(models[0].ops != NULL);

	for (i = 0U; i < 2U; i++) {
		ends_run(&models[i], true, HAKO_SENSOR_LINK_FAILED, "failed",
			"test: the physics step failed");
		ends_run(&models[i], true, HAKO_SENSOR_LINK_STOPPED, "stopped",
			"test: the link was cleaned up");
		ends_run(&models[i], false, HAKO_SENSOR_LINK_FAILED, "failed",
			"test: failed while the simulation was not running");
		keeps_waiting(&models[i]);
	}
	printf("hako-sensor-link-state: %d checks, %d failures\n", checks, failures);
	return (failures == 0) ? 0 : 1;
}
