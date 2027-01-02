/* SPDX-License-Identifier: MIT */
#ifndef PRESSURE_WORLD_H
#define PRESSURE_WORLD_H

#include "models.h"
#include "athrill_pressure_impl.h"
#include "../state_image.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	size_t offset;
	uint32 value;
} PressureSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic;
} PressureRegister;

enum {
	REG_ID, REG_REVISION, REG_ERROR, REG_STATUS, REG_DATA, REG_POWER, REG_TIMES, REG_RATE, REG_FILTER, REG_CHECKSUM,
	REG_COEFFICIENTS, REG_COMMAND
};

#include GLUE

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	uint64 now;		/* in us */
	uint32 asked;
	float32 pressure, temperature;
} PressureWorld;

static inline sint32 sample(void *context, AthrillDeviceSensorSample *value)
{
	PressureWorld *w = context;
	w->asked++;
	value->pressure_hpa = w->pressure;
	value->temperature_c = w->temperature;
	return 0;
}

static inline sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	*size = 4;
	return strcmp(name, "value-source") ? -1 : 0;
}

static inline sint32 source(void *context, const char *name, AthrillDeviceValueSource *found)
{
	static const AthrillDeviceValueProviderOps ops = {.struct_size = sizeof(ops), .sensor_sample = sample};
	*found = (AthrillDeviceValueSource){.ops = &ops, .instance = context};
	return strcmp(name, "value-source") ? -1 : 0;
}

static inline uint64 now(void *context) { return ((PressureWorld *)context)->now; }
static inline uint64 frequency(void *context) { (void)context; return 1000000; }

static inline void start_world(PressureWorld *w)
{
	static const AthrillDeviceNodeOps node_ops = {.get_property = property};
	static const AthrillDeviceTargetOps target = {.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency};
	static const AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_value_source = source};
	*w = (PressureWorld){.pressure = 950.0F, .temperature = 30.0F};
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance) && !model->connect(w->instance, &connect) && !model->reset(w->instance));
}

static inline void put(PressureWorld *w, uint32 at, uint8 value)
{
	TEST_CHECK(model->i2c->start(w->instance, FALSE));
	model->i2c->write_byte(w->instance, (uint8)at);
	model->i2c->write_byte(w->instance, value);
	model->i2c->stop(w->instance);
}

static inline uint8 get(PressureWorld *w, uint32 at)
{
	TEST_CHECK(model->i2c->start(w->instance, FALSE));
	model->i2c->write_byte(w->instance, (uint8)at);
	TEST_CHECK(model->i2c->start(w->instance, TRUE));
	uint8 value = model->i2c->read_byte(w->instance);
	model->i2c->stop(w->instance);
	return value;
}

static inline uint32 raw(PressureWorld *w, uint32 first)
{
	uint8 at = (uint8)(registers[REG_DATA].offset + first), b[3];
	AthrillDeviceI2cMessage messages[2] = {{.data = &at, .size = 1}, {.data = b, .size = 3, .read = TRUE, .stop = TRUE}};
	TEST_CHECK(!model->i2c->transfer(w->instance, messages, 2));
	return b[0] | (uint32)b[1] << 8 | (uint32)b[2] << 16;
}

/* The raw values are right if they give the pressure and the temperature back and one less does not. */
static inline void check_raw(PressureWorld *w, float32 pressure, float32 temperature)
{
	const AthrillPressureLayout *l = ((const AthrillPressure *)w->instance)->layout;
	uint32 t = raw(w, 3), p = raw(w, 0);
	long long want = llround((double)temperature * 65536.0), degrees = athrill_pressure_degrees(l, t);
	TEST_CHECK(degrees >= want && athrill_pressure_degrees(l, t - 1U) < want);
	want = llround((double)pressure * 10000.0);
	TEST_CHECK(athrill_pressure_pascals(l, degrees, p) >= want && athrill_pressure_pascals(l, degrees, p - 1U) < want);
}

#endif
