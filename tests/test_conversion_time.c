/*
 * Conversion times of the IST8310 and the MS5611.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

#define CPU_HZ 1000000ULL	/* one clock is 1 us */

typedef struct {
	const AthrillDeviceModelOps *model;
	void *chip;
	AthrillDeviceNode node;
	uint64 now;
	AthrillDeviceSensorSample sample;
} Fixture;

static uint64 time_now(void *target)
{
	return ((Fixture *)target)->now;
}

static uint64 time_frequency(void *target)
{
	(void)target;
	return CPU_HZ;
}

static sint32 sensor_sample(void *instance, AthrillDeviceSensorSample *sample)
{
	*sample = ((Fixture *)instance)->sample;
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1U;
	(void)context;
	if (strcmp(name, "value-source") != 0) {
		return -1;
	}
	*data = &source;
	*size = sizeof(source);
	return 0;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	(void)context;
	(void)name;
	(void)index;
	(void)value;
	return -1;
}

static sint32 get_value_source(void *context, const char *property, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .sensor_sample = sensor_sample
	};
	(void)property;
	source->ops = &ops;
	source->instance = context;
	return 0;
}

static void setup(Fixture *f, const AthrillDeviceModelOps *model, const char *compatible)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = time_now, .time_frequency_hz = time_frequency
	};
	static const AthrillDeviceNodeOps node = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(node), .get_property = get_property, .get_string = get_string
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(resources), .get_value_source = get_value_source
	};
	AthrillDeviceCreateArgs create = { &target, f, &f->node };
	AthrillDeviceConnectArgs connect = { &resources, f };
	memset(f, 0, sizeof(*f));
	f->model = model;
	f->node.path = "/test/chip";
	f->node.matched_compatible = compatible;
	f->node.ops = &node;
	f->node.context = f;
	TEST_CHECK(model->create(&create, &f->chip) == 0);
	TEST_CHECK(model->connect(f->chip, &connect) == 0);
	TEST_CHECK(model->reset(f->chip) == 0);
}

static void send(Fixture *f, uint8 *bytes, uint32 count, uint8 *answer, uint32 size)
{
	AthrillDeviceI2cMessage messages[2] = {
		{ .data = bytes, .size = count, .read = FALSE, .stop = answer == NULL },
		{ .data = answer, .size = size, .read = TRUE, .stop = TRUE }
	};
	TEST_CHECK(f->model->i2c->transfer(f->chip, messages, answer == NULL ? 1U : 2U) == 0);
}

/* ---- IST8310 ---- */

static void ist_write(Fixture *f, uint8 address, uint8 value)
{
	uint8 bytes[2] = { address, value };
	send(f, bytes, 2U, NULL, 0U);
}

static uint8 ist_read(Fixture *f, uint8 address)
{
	uint8 value;
	send(f, &address, 1U, &value, 1U);
	return value;
}

static int16_t ist_x(Fixture *f)
{
	uint8 address = 0x03U;
	uint8 data[6];
	send(f, &address, 1U, data, sizeof(data));
	return (int16_t)(uint16)(data[0] | (uint16)data[1] << 8);
}

/* [ADV-CHIP-IST8310-002.T1] */
static void test_ist_time(void)
{
	static const struct {
		uint8 averaging;
		uint64 time;
	} cases[] = { { 0x00U, 5000U }, { 0x24U, 6000U } };
	Fixture f;
	uint32 i;
	setup(&f, &athrill_device_ist8310_model, "isentek,ist8310");
	for (i = 0U; i < 2U; i++) {
		ist_write(&f, 0x41U, cases[i].averaging);
		f.sample.magnetic_field[0] = (float32)(i + 1U);
		ist_write(&f, 0x0aU, 0x01U);
		f.sample.magnetic_field[0] = 9.0F;
		f.now += cases[i].time - 1U;
		TEST_CHECK(ist_read(&f, 0x02U) == 0U && ist_read(&f, 0x0aU) == 1U);
		TEST_CHECK(ist_x(&f) == (i == 0U ? 0 : 333));	/* still the one before */
		f.now += 1U;
		TEST_CHECK(ist_read(&f, 0x02U) == 1U && ist_read(&f, 0x0aU) == 0U);
		TEST_CHECK(ist_x(&f) == (i == 0U ? 333 : 667));
		f.now += 100000U;
		TEST_CHECK(ist_read(&f, 0x02U) == 0U);	/* one command, one measurement */
	}
	athrill_device_ist8310_model.destroy(f.chip);
}

/* [ADV-CHIP-IST8310-002.T2] */
static void test_ist_commands(void)
{
	Fixture f;
	uint8 address;
	setup(&f, &athrill_device_ist8310_model, "isentek,ist8310");
	f.sample.magnetic_field[0] = 1.0F;
	for (address = 0x03U; address <= 0x09U; address++) {	/* data and STAT2 */
		ist_write(&f, 0x0aU, 0x01U);
		f.now += 5000U;
		TEST_CHECK(ist_read(&f, 0x02U) == 1U);
		(void)ist_read(&f, address);
		TEST_CHECK(ist_read(&f, 0x02U) == 0U);
	}
	/* A second command takes the place of the first. */
	ist_write(&f, 0x0aU, 0x01U);
	f.now += 4000U;
	f.sample.magnetic_field[0] = 2.0F;
	ist_write(&f, 0x0aU, 0x01U);
	f.now += 4999U;
	TEST_CHECK(ist_read(&f, 0x02U) == 0U);
	f.now += 1U;
	TEST_CHECK(ist_read(&f, 0x02U) == 1U && ist_x(&f) == 667);
	/* A soft reset ends a measurement without a result. */
	ist_write(&f, 0x0aU, 0x01U);
	ist_write(&f, 0x0bU, 0x01U);
	f.now += 100000U;
	TEST_CHECK(ist_read(&f, 0x02U) == 0U && ist_x(&f) == 0);
	athrill_device_ist8310_model.destroy(f.chip);
}

/* ---- MS5611 ---- */

static void ms_command(Fixture *f, uint8 command)
{
	send(f, &command, 1U, NULL, 0U);
}

static uint32 ms_adc(Fixture *f)
{
	uint8 command = 0x00U;
	uint8 data[3];
	send(f, &command, 1U, data, sizeof(data));
	return (uint32)data[0] << 16 | (uint32)data[1] << 8 | data[2];
}

/* [ADV-CHIP-MS5611-002.T1] */
static void test_ms_time(void)
{
	static const uint64 times[5] = { 600U, 1170U, 2280U, 4540U, 9040U };
	Fixture f;
	uint32 i;
	setup(&f, &athrill_device_ms5611_model, "meas,ms5611");
	f.sample.pressure_hpa = 1000.0F;
	f.sample.temperature_c = 20.0F;
	TEST_CHECK(ms_adc(&f) == 0U);
	for (i = 0U; i < 10U; i++) {
		uint8 command = (uint8)((i < 5U ? 0x40U : 0x50U) + 2U * (i % 5U));
		ms_command(&f, command);
		TEST_CHECK(ms_adc(&f) == 0U);
		f.now += times[i % 5U] - 1U;
		TEST_CHECK(ms_adc(&f) == 0U);
		f.now += 1U;
		TEST_CHECK(ms_adc(&f) > 0x800000U);
		TEST_CHECK(ms_adc(&f) == 0U);
	}
	/* A command takes the place of a conversion under way, 1E ends it. */
	ms_command(&f, 0x40U);
	ms_command(&f, 0x48U);
	f.now += 9039U;
	TEST_CHECK(ms_adc(&f) == 0U);
	f.now += 1U;
	TEST_CHECK(ms_adc(&f) > 0x800000U);
	ms_command(&f, 0x40U);
	ms_command(&f, 0x1eU);
	f.now += 100000U;
	TEST_CHECK(ms_adc(&f) == 0U);
	athrill_device_ms5611_model.destroy(f.chip);
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 2);
	if (strcmp(argv[1], "ist8310-time") == 0) {
		test_ist_time();
	}
	else if (strcmp(argv[1], "ist8310-commands") == 0) {
		test_ist_commands();
	}
	else if (strcmp(argv[1], "ms5611-time") == 0) {
		test_ms_time();
	}
	else {
		return EXIT_FAILURE;
	}
	return EXIT_SUCCESS;
}
