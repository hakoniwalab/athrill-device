/*
 * Time-resolved IMU FIFO requirements, tested through each chip's SPI port.
 * The value source here is independent of the board/common history.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 8000000ULL
#define LATCH_CLOCKS 1000ULL
#define MAX_LATCHES 4096U
#define PI_F 3.14159265358979323846F
#define RAD_TO_DEG 57.29577951F

typedef enum {
	CHIP_BMI_ACCEL,
	CHIP_BMI_GYRO,
	CHIP_ICM42688,
	CHIP_ICM20689
} ChipKind;

typedef struct {
	AthrillDeviceSensorSample samples[MAX_LATCHES];
	uint64 count;
	uint64 sample_at_calls;
	std_bool constant;
} TestSource;

typedef struct {
	uint64 now;
	TestSource source;
	const AthrillDeviceValueProviderOps *value_ops;
	std_bool ideal_filters;
	uint32 period_count;
	uint32 period_kind[16];
	uint64 period_ns[16];
} Harness;

typedef struct {
	ChipKind kind;
	const char *name;
	const char *compatible;
	const AthrillDeviceModelOps *model;
	uint64 period_clocks;
	uint32 record_size;
	uint32 capacity;
	uint8 fifo_data;
	uint8 direct_data;
	uint32 value_offset;
	std_bool little_endian;
	float32 scale;
} ChipSpec;

typedef struct {
	const ChipSpec *spec;
	Harness harness;
	void *chip;
} Fixture;

static int failures;
static int checks;

static void check(int condition, const char *test, uint32 line,
	const char *detail)
{
	checks++;
	if (!condition) {
		failures++;
		printf("FAIL %s:%u: %s\n", test, line, detail);
	}
}

#define CHECK(test, condition, detail) check((condition), (test), __LINE__, (detail))

static float32 wave(uint64 time, std_bool acceleration)
{
	float32 seconds = (float32)time / (float32)CPU_HZ;
	float32 amplitude = acceleration ? 3.0F : 0.5F;
	return amplitude * sinf(2.0F * PI_F * 186.0F * seconds);
}

static void fill_source(TestSource *source, std_bool constant)
{
	uint32 i;
	memset(source, 0, sizeof(*source));
	source->count = MAX_LATCHES;
	source->constant = constant;
	for (i = 0U; i < MAX_LATCHES; i++) {
		uint64 time = (uint64)i * LATCH_CLOCKS;
		float32 acceleration = constant ? 2.25F : wave(time, TRUE);
		float32 angular = constant ? 0.375F : wave(time, FALSE);
		source->samples[i].acceleration[0] = acceleration;
		source->samples[i].angular_velocity[0] = angular;
		source->samples[i].temperature_c = 25.0F;
	}
}

static uint64 source_index(uint64 time)
{
	uint64 index = time / LATCH_CLOCKS;
	return index < MAX_LATCHES ? index : MAX_LATCHES - 1U;
}

static sint32 latest_sample(void *instance, AthrillDeviceSensorSample *sample)
{
	Harness *harness = instance;
	*sample = harness->source.samples[source_index(harness->now)];
	return 0;
}

static sint32 sample_at(void *instance, uint64 time,
	AthrillDeviceSensorSample *sample)
{
	Harness *harness = instance;
	harness->source.sample_at_calls++;
	if (time / LATCH_CLOCKS >= harness->source.count) {
		return -1;
	}
	*sample = harness->source.samples[source_index(time)];
	return 0;
}

static sint32 no_gps(void *instance, AthrillDeviceGpsSample *sample)
{
	(void)instance;
	(void)sample;
	return -1;
}

static sint32 no_actuator(void *instance, const float32 *values, uint32 count)
{
	(void)instance;
	(void)values;
	(void)count;
	return -1;
}

static const AthrillDeviceValueProviderOps history_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceValueProviderOps), latest_sample, no_gps,
	no_actuator, sample_at
};

static const AthrillDeviceValueProviderOps legacy_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, 23U,
	offsetof(AthrillDeviceValueProviderOps, sensor_sample_at),
	latest_sample, no_gps, no_actuator, NULL
};

static uint64 time_now(void *target)
{
	return ((Harness *)target)->now;
}

static uint64 time_frequency(void *target)
{
	(void)target;
	return CPU_HZ;
}

static sint32 get_property(void *context, const char *name,
	const void **data, uint32 *size)
{
	Harness *harness = context;
	static const uint32 phandle = 1U;
	if (strcmp(name, "athrill,ideal-filters") == 0) {
		if (!harness->ideal_filters) {
			return -1;
		}
		*data = NULL;
		*size = 0U;
		return 0;
	}
	if (strcmp(name, "value-source") != 0) {
		return -1;
	}
	*data = &phandle;
	*size = sizeof(phandle);
	return 0;
}

static sint32 get_string(void *context, const char *name, uint32 index,
	const char **value)
{
	(void)context;
	(void)name;
	(void)index;
	(void)value;
	return -1;
}

static sint32 get_value_source(void *context, const char *property,
	AthrillDeviceValueSource *source)
{
	Harness *harness = context;
	if (strcmp(property, "value-source") != 0) {
		return -1;
	}
	source->ops = harness->value_ops;
	source->instance = harness;
	return 0;
}

static sint32 get_gpio(void *context, const char *property, uint32 index,
	AthrillDeviceGpioLine *line)
{
	(void)context;
	(void)property;
	(void)index;
	line->value = 1U;
	return 0;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line,
	std_bool asserted)
{
	(void)context;
	(void)line;
	(void)asserted;
	return 0;
}

static sint32 sample_period(void *instance, uint32 kind, uint64 period_ns)
{
	Harness *harness = instance;
	if (harness->period_count >= 16U) {
		return -1;
	}
	harness->period_kind[harness->period_count] = kind;
	harness->period_ns[harness->period_count] = period_ns;
	harness->period_count++;
	return 0;
}

static const AthrillDeviceSamplePeriodOps period_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSamplePeriodOps), sample_period
};

static sint32 get_sample_period(void *context, const char *property,
	const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	if (strcmp(property, "value-source") != 0) {
		return -1;
	}
	*ops = &period_ops;
	*instance = context;
	return 0;
}

static const AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps),
	.time_now = time_now,
	.time_frequency_hz = time_frequency
};

static const AthrillDeviceNodeOps node_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceNodeOps),
	.get_property = get_property,
	.get_string = get_string
};

static const AthrillDeviceResourceOps resource_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceResourceOps),
	.get_gpio = get_gpio,
	.get_value_source = get_value_source,
	.gpio_drive = gpio_drive,
	.get_sample_period = get_sample_period
};

static const ChipSpec chips[] = {
	{ CHIP_BMI_ACCEL, "bmi055-accel", "bosch,bma280",
		&athrill_device_bmi055_model, 4000U, 6U, 31U, 0x3fU, 0x02U,
		0U, TRUE, 1024.0F / 9.80665F },
	{ CHIP_BMI_GYRO, "bmi055-gyro", "bosch,bmg160",
		&athrill_device_bmi055_model, 4000U, 6U, 99U, 0x3fU, 0x02U,
		0U, TRUE, 16.384F * RAD_TO_DEG },
	{ CHIP_ICM42688, "icm42688p", "invensense,icm42688",
		&athrill_device_icm42688p_model, 1000U, 16U, 128U, 0x30U, 0x25U,
		7U, TRUE, 16.4F * RAD_TO_DEG },
	{ CHIP_ICM20689, "icm20689", "invensense,icm20689",
		&athrill_device_icm20689_model, 1000U, 12U, 42U, 0x74U, 0x43U,
		6U, FALSE, 131.0F * RAD_TO_DEG }
};

static uint8 spi_exchange(Fixture *fixture, uint8 value)
{
	return fixture->spec->model->spi->exchange_byte(fixture->chip, value);
}

static void spi_write(Fixture *fixture, uint8 address, uint8 value)
{
	fixture->spec->model->spi->set_chip_select(fixture->chip, TRUE);
	(void)spi_exchange(fixture, address);
	(void)spi_exchange(fixture, value);
	fixture->spec->model->spi->set_chip_select(fixture->chip, FALSE);
}

static void spi_read(Fixture *fixture, uint8 address, uint8 *data,
	uint32 count)
{
	uint32 i;
	fixture->spec->model->spi->set_chip_select(fixture->chip, TRUE);
	(void)spi_exchange(fixture, (uint8)(0x80U | address));
	for (i = 0U; i < count; i++) {
		data[i] = spi_exchange(fixture, 0U);
	}
	fixture->spec->model->spi->set_chip_select(fixture->chip, FALSE);
}

static int setup_fixture(Fixture *fixture, const ChipSpec *spec,
	const AthrillDeviceValueProviderOps *ops, std_bool constant,
	std_bool ideal_filters)
{
	AthrillDeviceNode node;
	AthrillDeviceCreateArgs create_args;
	AthrillDeviceConnectArgs connect_args;
	memset(fixture, 0, sizeof(*fixture));
	fixture->spec = spec;
	fixture->harness.value_ops = ops;
	fixture->harness.ideal_filters = ideal_filters;
	fill_source(&fixture->harness.source, constant);
	memset(&node, 0, sizeof(node));
	node.path = "/test/imu";
	node.matched_compatible = spec->compatible;
	node.ops = &node_ops;
	node.context = &fixture->harness;
	memset(&create_args, 0, sizeof(create_args));
	create_args.target_ops = &target_ops;
	create_args.target = &fixture->harness;
	create_args.node = &node;
	memset(&connect_args, 0, sizeof(connect_args));
	connect_args.resources = &resource_ops;
	connect_args.context = &fixture->harness;
	if (spec->model->create(&create_args, &fixture->chip) != 0 ||
	    spec->model->connect(fixture->chip, &connect_args) != 0 ||
	    spec->model->reset(fixture->chip) != 0) {
		return -1;
	}
	return 0;
}

static void configure_sensor(Fixture *fixture)
{
	switch (fixture->spec->kind) {
	case CHIP_BMI_ACCEL:
		spi_write(fixture, 0x13U, 0x80U);
		break;
	case CHIP_BMI_GYRO:
		spi_write(fixture, 0x10U, 0x00U);
		break;
	case CHIP_ICM42688:
		spi_write(fixture, 0x4fU, 0x03U);
		spi_write(fixture, 0x50U, 0x03U);
		spi_write(fixture, 0x4eU, 0x0fU);
		break;
	case CHIP_ICM20689:
		spi_write(fixture, 0x6bU, 0x00U);
		spi_write(fixture, 0x1aU, 0x00U);
		spi_write(fixture, 0x23U, 0x78U);
		break;
	}
}

static void enable_fifo(Fixture *fixture)
{
	switch (fixture->spec->kind) {
	case CHIP_BMI_ACCEL:
	case CHIP_BMI_GYRO:
		/* Datasheet STREAM mode: new frames overwrite the oldest. */
		spi_write(fixture, 0x3eU, 0x80U);
		break;
	case CHIP_ICM42688:
		/* FIFO_CONFIG.STREAM-to-FIFO, then accel + gyro packets. */
		spi_write(fixture, 0x16U, 0x40U);
		spi_write(fixture, 0x5fU, 0x03U);
		break;
	case CHIP_ICM20689:
		/* CONFIG.FIFO_MODE remains zero: overwrite oldest on overflow. */
		spi_write(fixture, 0x6aU, 0x40U);
		break;
	}
}

static void configure_fifo(Fixture *fixture)
{
	configure_sensor(fixture);
	enable_fifo(fixture);
}

static int16_t decode_value(const ChipSpec *spec, const uint8 *record)
{
	uint32 offset = spec->value_offset;
	uint16 value = spec->little_endian ?
		(uint16)(record[offset] | ((uint16)record[offset + 1U] << 8)) :
		(uint16)(((uint16)record[offset] << 8) | record[offset + 1U]);
	int16_t signed_value = (int16_t)value;
	if (spec->kind == CHIP_BMI_ACCEL) {
		signed_value = (int16_t)(signed_value / 16);
	}
	return signed_value;
}

static int16_t expected_value(const ChipSpec *spec, uint64 time,
	std_bool constant)
{
	float32 physical;
	float32 scaled;
	if (spec->kind == CHIP_BMI_ACCEL) {
		physical = constant ? 2.25F : wave(time, TRUE);
	}
	else {
		physical = constant ? 0.375F : wave(time, FALSE);
	}
	scaled = physical * spec->scale;
	return (int16_t)(scaled < 0.0F ? scaled - 0.5F : scaled + 0.5F);
}

static void check_record(const ChipSpec *spec, const char *test,
	const uint8 *record, uint64 frame, std_bool constant)
{
	int16_t got;
	int16_t expected;
	got = decode_value(spec, record);
	expected = expected_value(spec, frame * spec->period_clocks,
		constant);
	CHECK(test, abs((int)got - (int)expected) <= 1,
		"FIFO value differs from the sine at its frame time");
}

/* ADV-FIFO-001, ADV-FIFO-005, ADV-FIFO-006, ADV-FIFO-007 */
static void test_bursts(const ChipSpec *spec)
{
	static const uint32 bursts[] = { 1U, 4U, 8U, 16U };
	Fixture fixture;
	uint64 frame = 1U;
	uint32 b;
	uint32 i;
	if (setup_fixture(&fixture, spec, &history_ops, FALSE, TRUE) != 0) {
		CHECK(spec->name, FALSE, "fixture setup");
		return;
	}
	configure_fifo(&fixture);
	fixture.harness.now = 29U * spec->period_clocks;
	CHECK(spec->name, fixture.harness.source.sample_at_calls == 0U,
		"chip queried history before FIFO read");
	for (b = 0U; b < sizeof(bursts) / sizeof(bursts[0]); b++) {
		uint8 records[16U * 20U];
		spi_read(&fixture, spec->fifo_data, records,
			bursts[b] * spec->record_size);
		for (i = 0U; i < bursts[b]; i++) {
			check_record(spec, spec->name,
				&records[i * spec->record_size], frame++, FALSE);
		}
	}
	CHECK(spec->name, fixture.harness.source.sample_at_calls == 29U,
		"one historical lookup is required per frame");
	spec->model->destroy(fixture.chip);
}

/* ADV-FIFO-002 */
static void test_overflow(const ChipSpec *spec)
{
	Fixture fixture;
	uint64 made = spec->capacity + 10U;
	uint64 frame = made - spec->capacity + 1U;
	uint32 i;
	if (setup_fixture(&fixture, spec, &history_ops, FALSE, TRUE) != 0) {
		CHECK(spec->name, FALSE, "overflow fixture setup");
		return;
	}
	configure_fifo(&fixture);
	fixture.harness.now = made * spec->period_clocks;
	{
		uint8 records[4U * 20U];
		spi_read(&fixture, spec->fifo_data, records,
			4U * spec->record_size);
		for (i = 0U; i < 4U; i++) {
			check_record(spec, spec->name,
				&records[i * spec->record_size], frame + i, FALSE);
		}
	}
	spec->model->destroy(fixture.chip);
}

/* ADV-FIFO-003 */
static void test_legacy_fallback(const ChipSpec *spec)
{
	Fixture fixture;
	uint64 latest = 8U;
	uint32 i;
	if (setup_fixture(&fixture, spec, &legacy_ops, FALSE, TRUE) != 0) {
		CHECK(spec->name, FALSE, "fallback fixture setup");
		return;
	}
	configure_fifo(&fixture);
	fixture.harness.now = latest * spec->period_clocks;
	{
		uint8 records[4U * 20U];
		spi_read(&fixture, spec->fifo_data, records,
			4U * spec->record_size);
		for (i = 0U; i < 4U; i++) {
			int16_t got;
			int16_t expected = expected_value(spec,
				latest * spec->period_clocks, FALSE);
			got = decode_value(spec,
				&records[i * spec->record_size]);
			CHECK(spec->name, abs((int)got - (int)expected) <= 1,
				"legacy source did not supply the latest sample");
		}
	}
	spec->model->destroy(fixture.chip);
}

/* ADV-FIFO-004, ADV-FIFO-006 */
static void test_constant_equivalence(const ChipSpec *spec)
{
	Fixture current;
	Fixture legacy;
	uint8 current_bytes[80];
	uint8 legacy_bytes[80];
	uint8 current_direct[2];
	uint8 legacy_direct[2];
	uint32 bytes = 4U * spec->record_size;
	if (setup_fixture(&current, spec, &history_ops, TRUE, TRUE) != 0 ||
	    setup_fixture(&legacy, spec, &legacy_ops, TRUE, TRUE) != 0) {
		CHECK(spec->name, FALSE, "constant fixture setup");
		return;
	}
	configure_fifo(&current);
	configure_fifo(&legacy);
	current.harness.now = 4U * spec->period_clocks;
	legacy.harness.now = current.harness.now;
	spi_read(&current, spec->fifo_data, current_bytes, bytes);
	spi_read(&legacy, spec->fifo_data, legacy_bytes, bytes);
	CHECK(spec->name, memcmp(current_bytes, legacy_bytes, bytes) == 0,
		"constant FIFO bytes changed from legacy behaviour");
	spi_read(&current, spec->direct_data, current_direct, 2U);
	spi_read(&legacy, spec->direct_data, legacy_direct, 2U);
	CHECK(spec->name, memcmp(current_direct, legacy_direct, 2U) == 0,
		"constant direct-register bytes changed");
	spec->model->destroy(current.chip);
	spec->model->destroy(legacy.chip);
}

static std_bool reported(const Harness *harness, uint32 kind,
	uint64 period_ns)
{
	uint32 i;
	for (i = 0U; i < harness->period_count; i++) {
		if (harness->period_kind[i] == kind &&
		    harness->period_ns[i] == period_ns) {
			return TRUE;
		}
	}
	return FALSE;
}

/* [ADV-SENSOR-HOST-003.T1] FIFO start and a programmed rate change are reported. */
static void test_period_reports(const ChipSpec *spec)
{
	Fixture fixture;
	uint32 initial_count;
	if (setup_fixture(&fixture, spec, &history_ops, FALSE, TRUE) != 0) {
		CHECK(spec->name, FALSE, "period-report fixture setup");
		return;
	}
	configure_fifo(&fixture);
	initial_count = fixture.harness.period_count;
	switch (spec->kind) {
	case CHIP_BMI_ACCEL:
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_ACCEL, 500000U),
			"BMI055 accelerometer did not report its FIFO period");
		spi_write(&fixture, 0x13U, 0x00U);
		spi_write(&fixture, 0x10U, 0x0eU);
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_ACCEL, 1000000U),
			"BMI055 accelerometer did not report a rate change");
		break;
	case CHIP_BMI_GYRO:
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_GYRO, 500000U),
			"BMI055 gyroscope did not report its FIFO period");
		spi_write(&fixture, 0x10U, 0x03U);
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_GYRO, 2500000U),
			"BMI055 gyroscope did not report a rate change");
		break;
	case CHIP_ICM42688:
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_GYRO, 125000U) &&
			reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_ACCEL, 125000U),
			"ICM-42688-P did not report both FIFO periods");
		spi_write(&fixture, 0x4fU, 0x06U);
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_GYRO, 1000000U),
			"ICM-42688-P did not report a rate change");
		break;
	case CHIP_ICM20689:
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_GYRO, 125000U) &&
			reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_ACCEL, 1000000U),
			"ICM-20689 did not report both FIFO periods");
		spi_write(&fixture, 0x1aU, 0x01U);
		CHECK(spec->name, reported(&fixture.harness,
			ATHRILL_DEVICE_SAMPLE_GYRO, 1000000U),
			"ICM-20689 did not report a rate change");
		break;
	}
	CHECK(spec->name, fixture.harness.period_count > initial_count,
		"rate change produced no new period report");
	spec->model->destroy(fixture.chip);
}

static uint64 change_rate(Fixture *fixture)
{
	switch (fixture->spec->kind) {
	case CHIP_BMI_ACCEL:
		spi_write(fixture, 0x13U, 0x00U);
		spi_write(fixture, 0x10U, 0x0eU);
		return 8000U;
	case CHIP_BMI_GYRO:
		spi_write(fixture, 0x10U, 0x03U);
		return 20000U;
	case CHIP_ICM42688:
		spi_write(fixture, 0x4fU, 0x06U);
		return 8000U;
	case CHIP_ICM20689:
		spi_write(fixture, 0x1aU, 0x01U);
		return 8000U;
	}
	return 0U;
}

static uint64 change_filter(Fixture *fixture)
{
	switch (fixture->spec->kind) {
	case CHIP_BMI_ACCEL:
		spi_write(fixture, 0x13U, 0x00U);
		break;
	case CHIP_BMI_GYRO:
		spi_write(fixture, 0x10U, 0x01U);
		break;
	case CHIP_ICM42688:
		spi_write(fixture, 0x52U, 0x17U);
		break;
	case CHIP_ICM20689:
		spi_write(fixture, 0x1aU, 0x07U);
		break;
	}
	return fixture->spec->period_clocks;
}

static uint64 apply_change(Fixture *fixture, std_bool filter)
{
	return filter ? change_filter(fixture) : change_rate(fixture);
}

static int setup_new_configuration(Fixture *fixture,
	const ChipSpec *spec, uint64 anchor, std_bool filter,
	std_bool constant)
{
	if (setup_fixture(fixture, spec, &history_ops, constant,
		filter ? FALSE : TRUE) != 0) {
		return -1;
	}
	fixture->harness.now = anchor;
	configure_sensor(fixture);
	(void)apply_change(fixture, filter);
	enable_fifo(fixture);
	return 0;
}

/* [ADV-FIFO-008.T1] Old packets retain the old period/filter and new packets use
 * the new configuration. An empty FIFO change is byte-identical to configuring
 * before the FIFO is enabled. */
static void test_configuration_change(const ChipSpec *spec,
	std_bool filter, std_bool constant)
{
	Fixture changed;
	Fixture old_reference;
	Fixture new_reference;
	Fixture empty_changed;
	uint8 old_bytes[4U * 20U];
	uint8 changed_bytes[7U * 20U];
	uint8 new_bytes[3U * 20U];
	uint8 empty_bytes[3U * 20U];
	uint64 change_time = 4U * spec->period_clocks;
	uint64 new_period;
	uint32 old_size = 4U * spec->record_size;
	uint32 new_size = 3U * spec->record_size;
	std_bool ideal = filter ? FALSE : TRUE;
	const char *test = filter ? "ADV-FIFO-008-filter" :
		"ADV-FIFO-008-rate";
	if (setup_fixture(&changed, spec, &history_ops, constant, ideal) != 0 ||
	    setup_fixture(&old_reference, spec, &history_ops, constant, ideal) != 0 ||
	    setup_new_configuration(&new_reference, spec, change_time,
		filter, constant) != 0 ||
	    setup_fixture(&empty_changed, spec, &history_ops, constant,
		ideal) != 0) {
		CHECK(test, FALSE, "configuration-change fixture setup");
		return;
	}
	configure_fifo(&changed);
	configure_fifo(&old_reference);
	changed.harness.now = change_time;
	old_reference.harness.now = change_time;
	spi_read(&old_reference, spec->fifo_data, old_bytes, old_size);
	new_period = apply_change(&changed, filter);

	empty_changed.harness.now = change_time;
	configure_fifo(&empty_changed);
	(void)apply_change(&empty_changed, filter);

	changed.harness.now += 3U * new_period;
	new_reference.harness.now += 3U * new_period;
	empty_changed.harness.now += 3U * new_period;
	spi_read(&changed, spec->fifo_data, changed_bytes,
		old_size + new_size);
	spi_read(&new_reference, spec->fifo_data, new_bytes, new_size);
	spi_read(&empty_changed, spec->fifo_data, empty_bytes, new_size);
	CHECK(test, memcmp(changed_bytes, old_bytes, old_size) == 0,
		"pre-change FIFO records changed value");
	CHECK(test, memcmp(&changed_bytes[old_size], new_bytes,
		new_size) == 0,
		"post-change FIFO records did not use the new configuration");
	CHECK(test, memcmp(empty_bytes, new_bytes, new_size) == 0,
		"empty-FIFO configuration change altered output bytes");
	spec->model->destroy(changed.chip);
	spec->model->destroy(old_reference.chip);
	spec->model->destroy(new_reference.chip);
	spec->model->destroy(empty_changed.chip);
}

/* [ADV-FIFO-008.T1] In each datasheet stream/overwrite path, new records
 * displace the oldest materialized records first. */
static void test_materialized_overflow(const ChipSpec *spec)
{
	Fixture changed;
	Fixture old_reference;
	Fixture new_reference;
	uint8 old_bytes[4U * 20U];
	uint8 new_bytes[20U];
	uint8 got[3U * 20U];
	uint64 change_time = 4U * spec->period_clocks;
	uint64 new_period;
	uint64 new_frames = spec->capacity - 2U;
	uint32 size = spec->record_size;
	if (setup_fixture(&changed, spec, &history_ops, FALSE, TRUE) != 0 ||
	    setup_fixture(&old_reference, spec, &history_ops, FALSE, TRUE) != 0 ||
	    setup_new_configuration(&new_reference, spec, change_time,
		FALSE, FALSE) != 0) {
		CHECK("ADV-FIFO-008-overflow", FALSE,
			"overflow fixture setup");
		return;
	}
	configure_fifo(&changed);
	configure_fifo(&old_reference);
	changed.harness.now = change_time;
	old_reference.harness.now = change_time;
	spi_read(&old_reference, spec->fifo_data, old_bytes, 4U * size);
	new_period = change_rate(&changed);
	changed.harness.now += new_frames * new_period;
	new_reference.harness.now += new_frames * new_period;
	spi_read(&changed, spec->fifo_data, got, 3U * size);
	spi_read(&new_reference, spec->fifo_data, new_bytes, size);
	CHECK("ADV-FIFO-008-overflow",
		memcmp(got, &old_bytes[2U * size], 2U * size) == 0,
		"overflow did not discard the oldest materialized records");
	CHECK("ADV-FIFO-008-overflow",
		memcmp(&got[2U * size], new_bytes, size) == 0,
		"new record after materialized overflow is incorrect");
	spec->model->destroy(changed.chip);
	spec->model->destroy(old_reference.chip);
	spec->model->destroy(new_reference.chip);
}

static int run_retime(const ChipSpec *spec)
{
	test_configuration_change(spec, FALSE, FALSE);
	test_configuration_change(spec, TRUE, FALSE);
	test_configuration_change(spec, FALSE, TRUE);
	test_materialized_overflow(spec);
	return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

/* A value beyond the full scale saturates to the largest code the chip can
 * report. The most negative code is the FIFO's "invalid sample" marker
 * (16-bit -32768; 20-bit -524288), which PX4 drops, so a saturated sample
 * stops at the next code (found 2026-12-21: exactly -16 g was dropped). */
static sint32 field20(const uint8 *record, uint32 offset, std_bool high_nibble)
{
	uint32 ext = record[17U];
	uint32 low = high_nibble ? (ext >> 4) : (ext & 0x0FU);
	sint32 value = (sint32)(((uint32)record[offset] << 12) |
		((uint32)record[offset + 1U] << 4) | low);
	return (value & 0x80000) != 0 ? value - 0x100000 : value;
}

static sint32 field16(const ChipSpec *spec, const uint8 *record, uint32 offset)
{
	uint16 value = spec->little_endian ?
		(uint16)(record[offset] | ((uint16)record[offset + 1U] << 8)) :
		(uint16)(((uint16)record[offset] << 8) | record[offset + 1U]);
	return (sint32)(int16_t)value;
}

static void test_saturation_avoids_invalid_marker(const ChipSpec *spec)
{
	static const float32 signs[] = { -1.0F, 1.0F };
	uint32 s;
	uint32 hires;
	uint32 i;
	if (spec->kind != CHIP_ICM42688) {
		return;
	}
	for (hires = 0U; hires < 2U; hires++) {
		for (s = 0U; s < 2U; s++) {
			Fixture fixture;
			uint8 record[20];
			uint32 size = hires != 0U ? 20U : 16U;
			if (setup_fixture(&fixture, spec, &history_ops, TRUE, TRUE) != 0) {
				CHECK("saturation", FALSE, "fixture setup");
				return;
			}
			for (i = 0U; i < MAX_LATCHES; i++) {
				fixture.harness.source.samples[i].acceleration[0] = signs[s] * 1000.0F;
				fixture.harness.source.samples[i].angular_velocity[0] = signs[s] * 100.0F;
			}
			configure_sensor(&fixture);
			spi_write(&fixture, 0x16U, 0x40U);
			spi_write(&fixture, 0x5fU, hires != 0U ? 0x13U : 0x03U);
			fixture.harness.now = 4U * spec->period_clocks;
			spi_read(&fixture, spec->fifo_data, record, size);
			if (hires != 0U) {
				sint32 acc = field20(record, 1U, TRUE);
				sint32 gyro = field20(record, 7U, FALSE);
				CHECK("saturation", record[0] == 0x78U, "20-bit record header");
				CHECK("saturation", acc == (s == 0U ? -524284 : 524284),
					"20-bit accel saturates at +-131071 x 4, never the -524288 marker");
				CHECK("saturation", gyro == (s == 0U ? -524286 : 524286),
					"20-bit gyro saturates at +-262143 x 2, never the -524288 marker");
			}
			else {
				sint32 acc = field16(spec, record, 1U);
				sint32 gyro = field16(spec, record, 7U);
				CHECK("saturation", acc == (s == 0U ? -32767 : 32767),
					"16-bit accel saturates at +-32767, never the -32768 marker");
				CHECK("saturation", gyro == (s == 0U ? -32767 : 32767),
					"16-bit gyro saturates at +-32767, never the -32768 marker");
			}
			spec->model->destroy(fixture.chip);
		}
	}
}

/* [ADV-CHIP-ICM42688-005.T1] Reading FIFO_COUNTH holds both bytes, also with a new record in between (#327). */
static void test_count_latch(const ChipSpec *spec, uint8 byte_order)
{
	Fixture fixture;
	uint8 data[2];
	uint32 count;
	uint32 records = 255U / spec->record_size;	/* one more goes over a byte */
	if (setup_fixture(&fixture, spec, &history_ops, TRUE, TRUE) != 0) {
		CHECK("count-latch", FALSE, "fixture setup");
		return;
	}
	configure_fifo(&fixture);
	spi_write(&fixture, 0x4CU, byte_order);
	fixture.harness.now += records * spec->period_clocks;
	spi_read(&fixture, 0x2EU, &data[0], 1U);
	fixture.harness.now += spec->period_clocks;
	spi_read(&fixture, 0x2FU, &data[1], 1U);
	count = byte_order != 0U ? ((uint32)data[0] << 8) | data[1] : data[0] | ((uint32)data[1] << 8);
	CHECK("count-latch", count == records * spec->record_size, "the bytes are of two counts");
	spi_read(&fixture, 0x2EU, data, 2U);
	count = byte_order != 0U ? ((uint32)data[0] << 8) | data[1] : data[0] | ((uint32)data[1] << 8);
	CHECK("count-latch", count == (records + 1U) * spec->record_size, "the next read gives the new count");
	fixture.spec->model->destroy(fixture.chip);
}

static int run_chip(const ChipSpec *spec)
{
	test_saturation_avoids_invalid_marker(spec);
	test_bursts(spec);
	test_overflow(spec);
	test_legacy_fallback(spec);
	test_constant_equivalence(spec);
	test_period_reports(spec);
	return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

static int run_count(const ChipSpec *spec)
{
	test_count_latch(spec, 0x00U);
	test_count_latch(spec, 0x20U);
	return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

/* ADV-CHIP-IIM42652-001/002: the IIM-42652 variant answers WHO_AM_I 0x6F and resets
 * INTF_CONFIG0 to 0x30 (DS-000440 Rev 1.0); the ICM-42688-P keeps 0x47. */
static int run_identity(void)
{
	static const ChipSpec iim = { CHIP_ICM42688, "iim42652", "invensense,iim42652",
		&athrill_device_iim42652_model, 1000U, 16U, 128U, 0x30U, 0x25U,
		7U, FALSE, 16.4F * RAD_TO_DEG };
	Fixture fixture;
	uint8 value;
	if (setup_fixture(&fixture, &chips[2], &history_ops, TRUE, FALSE) != 0) {
		check(0, "identity", __LINE__, "icm42688p setup");
		return EXIT_FAILURE;
	}
	spi_read(&fixture, 0x75U, &value, 1U);
	check(value == 0x47U, "identity", __LINE__, "ICM-42688-P WHO_AM_I 0x47");
	fixture.spec->model->destroy(fixture.chip);
	if (setup_fixture(&fixture, &iim, &history_ops, TRUE, FALSE) != 0) {
		check(0, "identity", __LINE__, "iim42652 setup");
		return EXIT_FAILURE;
	}
	spi_read(&fixture, 0x75U, &value, 1U);
	check(value == 0x6FU, "identity", __LINE__, "IIM-42652 WHO_AM_I 0x6F");
	spi_read(&fixture, 0x4CU, &value, 1U);
	check(value == 0x30U, "identity", __LINE__, "IIM-42652 INTF_CONFIG0 reset 0x30");
	fixture.spec->model->destroy(fixture.chip);
	return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

int main(int argc, char **argv)
{
	uint32 i;
	if (argc != 2 && argc != 3) {
		fprintf(stderr, "usage: %s CHIP [retime|count]\n", argv[0]);
		return 2;
	}
	if (strcmp(argv[1], "identity") == 0) {
		int result = run_identity();
		printf("identity: %d checks, %d failures\n", checks, failures);
		return result;
	}
	for (i = 0U; i < sizeof(chips) / sizeof(chips[0]); i++) {
		if (strcmp(argv[1], chips[i].name) == 0) {
			int result = argc == 3 && strcmp(argv[2], "retime") == 0 ?
				run_retime(&chips[i]) :
				argc == 3 && strcmp(argv[2], "count") == 0 && chips[i].kind == CHIP_ICM42688 ?
				run_count(&chips[i]) : run_chip(&chips[i]);
			printf("%s: %d checks, %d failures\n",
				chips[i].name, checks, failures);
			return result;
		}
	}
	fprintf(stderr, "unknown chip: %s\n", argv[1]);
	return 2;
}
