/* Issue 284: the conversions of the IST8310 and the MS5611. SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"
#include "repro.h"

#include <stdlib.h>
#include <string.h>

static AthrillDeviceSensorSample now_sample;
static sint32 latest(void *i, AthrillDeviceSensorSample *sample) { (void)i; *sample = now_sample; return 0; }
static sint32 sample_at(void *i, uint64 time, AthrillDeviceSensorSample *sample) { (void)time; return latest(i, sample); }
static const AthrillDeviceValueProviderOps value_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(AthrillDeviceValueProviderOps),
	.sensor_sample = latest, .sensor_sample_at = sample_at
};
static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1U;

	(void)c;
	if (strcmp(name, "value-source") != 0) {
		return -1;
	}
	*data = &source;
	*size = sizeof(source);
	return 0;
}
static sint32 get_string(void *c, const char *name, uint32 index, const char **value)
{
	(void)c; (void)name; (void)index; (void)value;
	return -1;
}
static sint32 get_value_source(void *c, const char *name, AthrillDeviceValueSource *source)
{
	(void)c; (void)name;
	source->ops = &value_ops;
	source->instance = &now_sample;
	return 0;
}
/* The clock stands still. */
static uint64 time_now(void *t) { (void)t; return 1000U; }
static uint64 time_frequency(void *t) { (void)t; return 8000000U; }

static void *make(const AthrillDeviceModelOps *model)
{
	static const AthrillDeviceTargetOps target_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target_ops),
		.time_now = time_now, .time_frequency_hz = time_frequency
	};
	static const AthrillDeviceNodeOps node_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(node_ops),
		.get_property = get_property, .get_string = get_string
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_value_source = get_value_source
	};
	static AthrillDeviceNode node = { .path = "/test/part", .ops = &node_ops };
	const AthrillDeviceCreateArgs args = { .target_ops = &target_ops, .node = &node };
	const AthrillDeviceConnectArgs connect = { .resources = &resources };
	void *chip = NULL;

	TEST_CHECK(model->create(&args, &chip) == 0 && model->connect(chip, &connect) == 0 && model->reset(chip) == 0);
	return chip;
}

static int ist8310(void)
{
	const AthrillDeviceI2cPeripheralOps *i2c = athrill_device_ist8310_model.i2c;
	void *chip = make(&athrill_device_ist8310_model);
	uint8 status;

	now_sample.magnetic_field[0] = 0.3F;
	(void)i2c->start(chip, FALSE);
	i2c->write_byte(chip, 0x0AU);		/* CNTL1: a single measurement */
	i2c->write_byte(chip, 0x01U);
	i2c->stop(chip);
	(void)i2c->start(chip, FALSE);
	i2c->write_byte(chip, 0x02U);
	(void)i2c->start(chip, TRUE);
	status = i2c->read_byte(chip);
	i2c->stop(chip);
	return repro_result((status & 1U) != 0U, "a measurement is commanded and no time passes: STAT1 0x%02x (data ready 0x01)", status);
}

static void command(void *chip, uint8 value)
{
	const AthrillDeviceSpiPeripheralOps *spi = athrill_device_ms5611_model.spi;

	spi->set_chip_select(chip, TRUE);
	(void)spi->exchange_byte(chip, value);
	spi->set_chip_select(chip, FALSE);
}
static uint32 adc(void *chip)
{
	const AthrillDeviceSpiPeripheralOps *spi = athrill_device_ms5611_model.spi;
	uint32 i, value = 0U;

	spi->set_chip_select(chip, TRUE);
	(void)spi->exchange_byte(chip, 0x00U);
	for (i = 0U; i < 3U; i++) {
		value = (value << 8) | spi->exchange_byte(chip, 0U);
	}
	spi->set_chip_select(chip, FALSE);
	return value;
}

static int ms5611(void)
{
	void *chip = make(&athrill_device_ms5611_model);
	uint32 value;

	now_sample.pressure_hpa = 1013.25F;
	now_sample.temperature_c = 20.0F;
	command(chip, 0x1EU);
	command(chip, 0x48U);			/* D1, OSR 4096: 9 ms */
	value = adc(chip);
	return repro_result(value != 0U, "a conversion is commanded and no time passes: the ADC reads %u (0 wanted)", value);
}

/* D1 after a reset at 40 degrees: a chip that measured 20 degrees before, and one that did not */
static int ms5611_reset(void)
{
	void *used = make(&athrill_device_ms5611_model), *fresh = make(&athrill_device_ms5611_model);
	uint32 a, b;

	now_sample.pressure_hpa = 1013.25F;
	now_sample.temperature_c = 20.0F;
	command(used, 0x58U);
	now_sample.temperature_c = 40.0F;
	command(used, 0x1EU);
	command(used, 0x48U);
	a = adc(used);
	command(fresh, 0x1EU);
	command(fresh, 0x48U);
	b = adc(fresh);
	return repro_result(abs((sint32)(a - b)) > 5000, "D1 after a reset at 40 degrees: %u if 20 degrees were measured before the reset, else %u", a, b);
}

static const ReproCase cases[] = { { "ist8310", ist8310 }, { "ms5611", ms5611 }, { "ms5611-reset", ms5611_reset } };
REPRO_MAIN(cases)
