/* SPDX-License-Identifier: MIT */
/* athrill,acceleration-mm-per-s2 of the bench sensor: what the chips read, and a node that says it wrongly. */
#include "models.h"
#include "test_check.h"

#include <string.h>

typedef struct {
	uint32 cells[3];
	uint32 count;
} Property;

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	const Property *p = context;
	if (strcmp(name, "athrill,acceleration-mm-per-s2") || index >= p->count) {
		return -1;
	}
	*value = p->cells[index];
	return 0;
}

static uint64 frequency(void *context)
{
	(void)context;
	return 1000000;
}

static uint64 now(void *context)
{
	(void)context;
	return 0;
}

static sint32 setting(void *context, const char *key, const char **value)
{
	(void)context;
	(void)key;
	*value = "0";
	return 0;
}

static sint32 sample(Property p, AthrillDeviceSensorSample *s)
{
	static const AthrillDeviceNodeOps ops = {.get_u32 = number};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_frequency_hz = frequency, .time_now = now, .host_value = setting
	};
	const AthrillDeviceModelOps *model = &athrill_device_bench_sensor_model;
	AthrillDeviceNode node = {.ops = &ops, .context = &p};
	AthrillDeviceCreateArgs args = {&target, NULL, &node};
	void *device = NULL;
	if (model->create(&args, &device) != 0) {
		return -1;
	}
	TEST_CHECK(model->reset(device) == 0 && model->values->sensor_sample(device, s) == 0);
	model->destroy(device);
	return 0;
}

int main(void)
{
	AthrillDeviceSensorSample s;
	TEST_CHECK(sample((Property){{0}, 0}, &s) == 0);
	TEST_CHECK(s.acceleration[0] == 0.0F && s.acceleration[1] == 0.0F && s.acceleration[2] == -9.80665F);
	TEST_CHECK(sample((Property){{1500, (uint32)-4903, (uint32)-8493}, 3}, &s) == 0);
	TEST_CHECK(s.acceleration[0] == 1.5F && s.acceleration[1] == -4.903F && s.acceleration[2] == -8.493F);
	TEST_CHECK(s.angular_velocity[0] == 0.0F);
	TEST_CHECK(sample((Property){{1500, 0}, 2}, &s) == -1);
	return 0;
}
