/* SPDX-License-Identifier: MIT */
/* What the node of the bench sensor says, what the chips read then, and a node that says it wrongly. */
#include "models.h"
#include "test_check.h"

#include <math.h>
#include <string.h>

typedef struct {
	uint32 cells[3];
	uint32 count;
	const char *name;	/* NULL: the acceleration */
} Property;

static const char *bench = "0";

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	const Property *p = context;
	if (strcmp(name, p->name ? p->name : "athrill,acceleration-mm-per-s2") || index >= p->count) {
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
	*value = bench;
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

/* The value is in place of that of the sensor, with and without the noise of the bench. */
static void values(void)
{
	AthrillDeviceSensorSample s, usual;
	for (uint32 i = 0; i < 2U; i++) {
		bench = i ? "1" : "0";
		TEST_CHECK(sample((Property){{0}, 0, NULL}, &usual) == 0);
		TEST_CHECK(sample((Property){{100000, (uint32)-200000, 300000}, 3, "athrill,magnetic-field-microgauss"}, &s) == 0);
		TEST_CHECK(fabsf(s.magnetic_field[0] - 0.1F) < 0.02F && fabsf(s.magnetic_field[1] + 0.2F) < 0.02F &&
			fabsf(s.magnetic_field[2] - 0.3F) < 0.02F && s.pressure_hpa == usual.pressure_hpa);
		TEST_CHECK(s.acceleration[0] == usual.acceleration[0]);
		TEST_CHECK(sample((Property){{100000, 2}, 2, "athrill,magnetic-field-microgauss"}, &s) == -1);
		TEST_CHECK(sample((Property){{90000}, 1, "athrill,pressure-pa"}, &s) == 0 && s.pressure_hpa == 900.0F);
		TEST_CHECK(s.temperature_c == usual.temperature_c && s.magnetic_field[0] == usual.magnetic_field[0]);
		TEST_CHECK(sample((Property){{(uint32)-4500}, 1, "athrill,temperature-millicelsius"}, &s) == 0);
		TEST_CHECK(s.temperature_c == -4.5F && s.pressure_hpa == usual.pressure_hpa);
		TEST_CHECK(sample((Property){{100000}, 1, "athrill,pressure-noise-millipascal"}, &s) == 0);
		TEST_CHECK(i ? s.pressure_hpa != usual.pressure_hpa && fabsf(s.pressure_hpa - usual.pressure_hpa) < 6.0F
			: s.pressure_hpa == usual.pressure_hpa);
		TEST_CHECK(s.acceleration[0] == usual.acceleration[0] && s.magnetic_field[2] == usual.magnetic_field[2]);
	}
	bench = "0";
}

int main(void)
{
	values();
	AthrillDeviceSensorSample s;
	TEST_CHECK(sample((Property){{0}, 0, NULL}, &s) == 0);
	TEST_CHECK(s.acceleration[0] == 0.0F && s.acceleration[1] == 0.0F && s.acceleration[2] == -9.80665F);
	TEST_CHECK(sample((Property){{1500, (uint32)-4903, (uint32)-8493}, 3, NULL}, &s) == 0);
	TEST_CHECK(s.acceleration[0] == 1.5F && s.acceleration[1] == -4.903F && s.acceleration[2] == -8.493F);
	TEST_CHECK(s.angular_velocity[0] == 0.0F);
	TEST_CHECK(sample((Property){{1500, 0}, 2, NULL}, &s) == -1);
	return 0;
}
