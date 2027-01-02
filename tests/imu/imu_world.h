/* SPDX-License-Identifier: MIT */
/* One IMU on SPI with a value source that does not move, a pin and a sink for the sample periods. */
#ifndef IMU_WORLD_H
#define IMU_WORLD_H

#include "models.h"
#include "athrill_imu_impl.h"
#include "../state_image.h"

#include <math.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct { uint8 at, reset, keep, ones; std_bool special, picky; } ImuRegister;	/* picky: some values cannot be set */
typedef struct { uint8 at, value; } ImuWrite;
typedef struct { uint32 sensor; uint8 at, value; uint32 mhz; } ImuRate;
typedef struct { uint32 sensor; uint8 at, value; float32 counts; } ImuScale;
typedef struct { uint8 at; uint16 item; } ImuShown;

#include GLUE

enum { HZ = 64000000 };

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	uint64 now, told[2];
	uint32 asked, pins;
	std_bool pin;
} ImuWorld;

static const float32 acceleration[3] = {0.5F * 9.80665F, -0.25F * 9.80665F, 0.125F * 9.80665F};
static const float32 angular_velocity[3] = {50.0F / 57.29577951F, -25.0F / 57.29577951F, 12.5F / 57.29577951F};

static inline sint32 imu_value(void *context, AthrillDeviceSensorSample *value)
{
	((ImuWorld *)context)->asked++;
	memcpy(value->acceleration, acceleration, sizeof(acceleration));
	memcpy(value->angular_velocity, angular_velocity, sizeof(angular_velocity));
	value->temperature_c = 30.0F;
	return 0;
}

static inline sint32 imu_value_at(void *context, uint64 time, AthrillDeviceSensorSample *value)
{
	TEST_CHECK(time <= ((ImuWorld *)context)->now);
	return imu_value(context, value);
}

static inline sint32 imu_property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	*size = 4;
	return strcmp(name, "value-source") ? -1 : 0;
}

static inline sint32 imu_source(void *context, const char *name, AthrillDeviceValueSource *found)
{
	static const AthrillDeviceValueProviderOps ops = {.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .sensor_sample = imu_value, .sensor_sample_at = imu_value_at};
	*found = (AthrillDeviceValueSource){.ops = &ops, .instance = context};
	return strcmp(name, "value-source") ? -1 : 0;
}

static inline sint32 imu_line(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = 3;
	return strcmp(name, "int-gpios") || index ? -1 : 0;
}

static inline sint32 imu_drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	ImuWorld *w = context;
	TEST_CHECK(line.value == 3U);
	w->pin = level;
	w->pins++;
	return 0;
}

static inline sint32 imu_period(void *context, uint32 sort, uint64 period)
{
	for (uint32 n = 0; n < COUNT(kinds); n++) {
		((ImuWorld *)context)->told[n] = kinds[n] == sort ? period : ((ImuWorld *)context)->told[n];
	}
	return 0;
}

static inline sint32 imu_periods(void *context, const char *name, const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	static const AthrillDeviceSamplePeriodOps sink = {ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(sink), imu_period};
	*ops = &sink;
	*instance = context;
	return strcmp(name, "value-source") ? -1 : 0;
}

static inline uint64 imu_now(void *context) { return ((ImuWorld *)context)->now; }
static inline uint64 imu_hz(void *context) { (void)context; return HZ; }

static inline void chip_select(ImuWorld *w, std_bool on) { model->spi->set_chip_select(w->instance, on); }
static inline uint8 byte(ImuWorld *w, uint8 out) { return model->spi->exchange_byte(w->instance, out); }

static inline void start_world(ImuWorld *w)
{
	static const AthrillDeviceNodeOps node_ops = {.get_property = imu_property};
	static const AthrillDeviceTargetOps target = {.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = imu_now, .time_frequency_hz = imu_hz};
	static const AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_value_source = imu_source,
		.get_gpio = imu_line, .gpio_drive = imu_drive, .get_sample_period = imu_periods};
	*w = (ImuWorld){.now = 1000};
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance) && !model->connect(w->instance, &connect) && !model->reset(w->instance));
	TEST_CHECK(byte(w, 0x80) == (SLEEPS ? 0xffU : 0U));
	chip_select(w, FALSE);
}

static inline void put(ImuWorld *w, uint32 at, uint8 value)
{
	chip_select(w, TRUE);
	TEST_CHECK(!byte(w, (uint8)at) && !byte(w, value));
	chip_select(w, FALSE);
}

static inline void command(ImuWorld *w, uint32 at)
{
	chip_select(w, TRUE);
	TEST_CHECK(!byte(w, (uint8)(0x80U | at)) && (!GAP || !byte(w, 0)));
}

static inline uint8 get(ImuWorld *w, uint32 at)
{
	command(w, at);
	uint8 value = byte(w, 0);
	chip_select(w, FALSE);
	return value;
}

/* It measures, stores, and the pin waits for MARK samples. */
static inline void set_up(ImuWorld *w)
{
	for (uint32 n = 0; n < COUNT(start); n++) {
		put(w, start[n].at, start[n].value);
	}
}

#endif
