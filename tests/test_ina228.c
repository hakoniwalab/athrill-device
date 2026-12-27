/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"

#include <math.h>
#include <string.h>

enum {
	CONFIG, ADC_CONFIG, SHUNT_CAL, SHUNT_TEMPCO, VSHUNT, VBUS, DIETEMP,
	CURRENT, POWER, ENERGY, CHARGE, DIAG_ALRT, SOVL, SUVL, BOVL, BUVL,
	TEMP_LIMIT, PWR_LIMIT, MANUFACTURER_ID = 0x3E, DEVICE_ID = 0x3F
};

static const AthrillDeviceModelOps *model = &athrill_device_ina228_model;
static uint64 now;
static uint64 frequency = 1000000U;

static uint64 time_now(void *target)
{
	(void)target;
	return now;
}

static uint64 time_frequency_hz(void *target)
{
	(void)target;
	return frequency;
}

static const AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps),
	.time_now = time_now,
	.time_frequency_hz = time_frequency_hz
};

enum { ADDRESS, SHUNT, BUS, LOAD, TEMPERATURE, SOURCE };

static struct {
	const char *name;
	uint32 value;
	std_bool present;
} properties[] = {
	{ "reg", 0x45, TRUE },
	{ "shunt-resistor-micro-ohms", 500, TRUE },
	{ "athrill,bus-microvolt", 16000000, TRUE },
	{ "athrill,current-microamp", 0, FALSE },
	{ "athrill,temperature-millicelsius", 0, FALSE },
	{ "value-source", 1, FALSE }
};

static void set_property(unsigned index, uint32 value)
{
	properties[index].value = value;
	properties[index].present = TRUE;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	for (unsigned i = 0; i < sizeof(properties) / sizeof(properties[0]); i++) {
		if (index == 0U && properties[i].present && strcmp(name, properties[i].name) == 0) {
			*value = properties[i].value;
			return 0;
		}
	}
	return -1;
}

static const char *wrong_size;	/* the property that has three bytes */

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static uint8 cell[4];
	uint32 value;
	if (get_u32(context, name, 0U, &value) != 0) {
		return -1;
	}
	for (unsigned i = 0; i < 4; i++) {
		cell[i] = (uint8)(value >> (24 - 8 * i));
	}
	*data = cell;
	*size = wrong_size != NULL && strcmp(name, wrong_size) == 0 ? 3U : sizeof(cell);
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceNodeOps),
	.get_property = get_property,
	.get_u32 = get_u32
};

static const AthrillDeviceNode node = {
	0U, "/i2c/power-monitor@45", "ti,ina228", &node_ops, NULL
};

static AthrillDeviceMotorStatus motors[16];
static uint32 motor_count;
static uint32 calls;
static std_bool has_status;
static std_bool missing_source;

static sint32 motor_status(void *instance, uint32 index, AthrillDeviceMotorStatus *status)
{
	TEST_CHECK(instance == motors);
	static uint32 next;
	TEST_CHECK(index == next);
	next = index >= motor_count || index == 15U ? 0U : index + 1U;
	calls++;
	if (index >= motor_count) {
		return -1;
	}
	*status = motors[index];
	return 0;
}

static const AthrillDeviceMotorStatusOps motor_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMotorStatusOps),
	motor_status
};

static sint32 get_motor_status(void *context, const char *property,
	const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	(void)context;
	if (strcmp(property, "value-source") != 0 || !properties[SOURCE].present ||
	    missing_source || !has_status) {
		return -1;
	}
	*ops = &motor_ops;
	*instance = motors;
	return 0;
}

static sint32 get_value_source(void *context, const char *property, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceValueProviderOps)
	};
	(void)context;
	if (strcmp(property, "value-source") != 0 || !properties[SOURCE].present || missing_source) {
		return -1;
	}
	source->ops = &ops;
	source->instance = motors;
	return 0;
}

static const AthrillDeviceResourceOps resources = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceResourceOps),
	.get_value_source = get_value_source,
	.get_motor_status = get_motor_status
};

static sint32 create(void **chip)
{
	AthrillDeviceCreateArgs args = { .target_ops = &target_ops, .node = &node };
	return model->create(&args, chip);
}

static void *create_chip(void)
{
	void *chip = NULL;
	TEST_CHECK(model->validate(&node, NULL, 0U) == 0);
	TEST_CHECK(create(&chip) == 0);
	TEST_CHECK(chip != NULL);
	return chip;
}

static void *open_chip(void)
{
	AthrillDeviceConnectArgs connect = { .resources = &resources };
	void *chip = create_chip();
	TEST_CHECK(model->connect(chip, &connect) == 0);
	TEST_CHECK(model->reset(chip) == 0);
	return chip;
}

static void select_register(void *chip, uint8 reg)
{
	TEST_CHECK(model->i2c->start(chip, FALSE));
	model->i2c->write_byte(chip, reg);
}

static void write_reg(void *chip, uint8 reg, uint16 value)
{
	select_register(chip, reg);
	model->i2c->write_byte(chip, (uint8)(value >> 8));
	model->i2c->write_byte(chip, (uint8)value);
	model->i2c->stop(chip);
}

static uint64 read_pointer(void *chip, unsigned size)
{
	uint64 value = 0;
	TEST_CHECK(model->i2c->start(chip, TRUE));
	for (unsigned i = 0; i < size; i++) {
		value = (value << 8) | model->i2c->read_byte(chip);
	}
	model->i2c->stop(chip);
	return value;
}

static uint64 read_reg(void *chip, uint8 reg, unsigned size)
{
	select_register(chip, reg);
	return read_pointer(chip, size);
}

static void check_reset(void *chip)
{
	static const struct {
		uint8 reg;
		uint8 size;
		uint16 value;
	} expected[] = {
		{ CONFIG, 2, 0 }, { ADC_CONFIG, 2, 0xFB68 }, { SHUNT_CAL, 2, 0x1000 },
		{ SHUNT_TEMPCO, 2, 0 }, { VSHUNT, 3, 0 }, { VBUS, 3, 0 },
		{ DIETEMP, 2, 0 }, { CURRENT, 3, 0 }, { POWER, 3, 0 },
		{ ENERGY, 5, 0 }, { CHARGE, 5, 0 }, { DIAG_ALRT, 2, 1 },
		{ SOVL, 2, 0x7FFF }, { SUVL, 2, 0x8000 }, { BOVL, 2, 0x7FFF },
		{ BUVL, 2, 0 }, { TEMP_LIMIT, 2, 0x7FFF }, { PWR_LIMIT, 2, 0xFFFF },
		{ MANUFACTURER_ID, 2, 0x5449 }, { DEVICE_ID, 2, 0x2281 }
	};
	for (unsigned i = 0; i < sizeof(expected) / sizeof(expected[0]); i++) {
		TEST_CHECK(read_reg(chip, expected[i].reg, expected[i].size) == expected[i].value);
		TEST_CHECK(read_pointer(chip, expected[i].size + 1U) ==
			((uint64)expected[i].value << 8 | 0xFF));
	}
}

/* [ADV-CHIP-INA228-001.T1] TI SLYS021A section 7.6.1 */
static void reset_values(void)
{
	set_property(LOAD, 1000000);
	void *chip = open_chip();
	TEST_CHECK(read_pointer(chip, 3) == 0x0000FF);
	check_reset(chip);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-001.T2] */
static void pointer(void)
{
	void *chip = open_chip();
	select_register(chip, DEVICE_ID);
	model->i2c->stop(chip);
	TEST_CHECK(read_pointer(chip, 1) == 0x22);
	TEST_CHECK(read_pointer(chip, 4) == 0x2281FFFF);
	now = 3156;
	/* 16 V is 81920 bus counts in bits 23-4. */
	uint8 reg = VBUS;
	uint8 result[5];
	AthrillDeviceI2cMessage messages[] = {
		{ &reg, 1, FALSE, FALSE },
		{ result, sizeof(result), TRUE, TRUE }
	};
	TEST_CHECK(model->i2c->transfer(chip, messages, 2) == 0);
	TEST_CHECK(memcmp(result, (uint8[]){ 0x14, 0x00, 0x00, 0xFF, 0xFF }, 5) == 0);
	TEST_CHECK(read_pointer(chip, 3) == 0x140000);
	write_reg(chip, 0x12, 0xABCD);
	TEST_CHECK(read_pointer(chip, 3) == 0x0000FF);
	TEST_CHECK(read_reg(chip, 0xFF, 3) == 0x0000FF);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-001.T3] */
static void writes(void)
{
	void *chip = open_chip();
	select_register(chip, SHUNT_CAL);
	model->i2c->write_byte(chip, 0x12);
	model->i2c->stop(chip);
	TEST_CHECK(read_pointer(chip, 2) == 0x1000);
	select_register(chip, SHUNT_CAL);
	model->i2c->write_byte(chip, 0x34);
	TEST_CHECK(read_pointer(chip, 2) == 0x1000);
	select_register(chip, SHUNT_CAL);
	model->i2c->write_byte(chip, 0x92);
	model->i2c->write_byte(chip, 0x34);
	TEST_CHECK(read_pointer(chip, 2) == 0x1234);
	uint8 data[] = { SHUNT_CAL, 0x56, 0x78, 0x9A, 0xBC };
	AthrillDeviceI2cMessage message = { data, sizeof(data), FALSE, TRUE };
	TEST_CHECK(model->i2c->transfer(chip, &message, 1) == 0);
	TEST_CHECK(read_pointer(chip, 2) == 0x5678);
	uint8 ordinary[] = { SHUNT_CAL, 0x12, 0x34 };
	AthrillDeviceI2cMessage write = { ordinary, sizeof(ordinary), FALSE, TRUE };
	TEST_CHECK(model->i2c->transfer(chip, &write, 1) == 0);
	TEST_CHECK(read_pointer(chip, 2) == 0x1234);

	write_reg(chip, CONFIG, 0x3FFF);
	TEST_CHECK(read_pointer(chip, 2) == 0x3FF0);
	write_reg(chip, SHUNT_TEMPCO, 0xFFFF);
	TEST_CHECK(read_pointer(chip, 2) == 0x3FFF);
	write_reg(chip, DIAG_ALRT, 0xAFFF);
	TEST_CHECK(read_pointer(chip, 2) == 0xA001);
	for (uint8 reg = SOVL; reg <= PWR_LIMIT; reg++) {
		write_reg(chip, reg, 0xABCD);
		TEST_CHECK(read_pointer(chip, 2) == (reg == BOVL || reg == BUVL ? 0x2BCD : 0xABCD));
	}
	for (uint8 reg = VSHUNT; reg <= CHARGE; reg++) {
		write_reg(chip, reg, 0xFFFF);
		TEST_CHECK(read_pointer(chip, reg == DIETEMP ? 2 : reg >= ENERGY ? 5 : 3) == 0);
	}
	write_reg(chip, MANUFACTURER_ID, 0);
	TEST_CHECK(read_pointer(chip, 2) == 0x5449);
	write_reg(chip, DEVICE_ID, 0);
	TEST_CHECK(read_pointer(chip, 2) == 0x2281);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-002.T1] */
static void table_8_4(void)
{
	set_property(SHUNT, 16200);
	set_property(LOAD, 6000000);
	set_property(BUS, 48000000);
	void *chip = open_chip();
	write_reg(chip, SHUNT_CAL, 4050);
	now = 3156;
	/* Table 8-4: 97.2 mV / 312.5 nV = 311040, 48 V / 195.3125 uV = 245760. */
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0x4BF000);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x3C0000);
	/* 25 C / 0.0078125 C = 3200. */
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0x0C80);
	/* 311040 x 4096 / 4050 gives 314572 whole counts. */
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x4CCCC0);
	/* 314572 x 245760 / 16384 = 4718580 using the unrounded register codes. */
	TEST_CHECK(read_reg(chip, POWER, 3) == 4718580);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-002.T2] */
static void signed_range(void)
{
	set_property(SHUNT, 10000);
	set_property(LOAD, (uint32)-1000000);
	set_property(TEMPERATURE, (uint32)-10000);
	set_property(BUS, 12000000);
	void *chip = open_chip();
	write_reg(chip, CONFIG, 0x0010);
	write_reg(chip, SHUNT_CAL, 0x4000);
	now = 3156;
	/* -10 mV / 78.125 nV = -128000. Four times the calibration gives -32000. */
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0xE0C000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0xF83000);
	/* -10 C gives -1280. The magnitude of the current gives 32000 x 61440 / 16384. */
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0xFB00);
	TEST_CHECK(read_reg(chip, POWER, 3) == 120000);
	model->destroy(chip);

	/* -125 uA through 1250 uOhm gives -156.25 nV, exactly -0.5 count. */
	set_property(LOAD, (uint32)-125);
	set_property(SHUNT, 1250);
	chip = open_chip();
	now += 3156;
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0xFFFFF0);
	model->destroy(chip);

	/* 293 uV and 292 uV are 1.50016 and 1.49504 counts. */
	set_property(BUS, 293);
	chip = open_chip();
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x20);
	model->destroy(chip);
	set_property(BUS, 292);
	chip = open_chip();
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x10);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-002.T3] */
static void limits(void)
{
	set_property(SHUNT, 1000000);
	set_property(LOAD, 1000000);
	void *chip = open_chip();
	write_reg(chip, SHUNT_CAL, 0);
	now = 3156;
	/* 1 V across the shunt saturates at +524287. Zero calibration gives zero current. */
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0x7FFFF0);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0);
	TEST_CHECK(read_reg(chip, POWER, 3) == 0);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	write_reg(chip, SHUNT_CAL, 1);
	now = 6312;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x7FFFF0);
	TEST_CHECK(read_reg(chip, POWER, 3) == 2621435); /* 524287 x 81920 / 16384 */
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x0203);
	TEST_CHECK(read_pointer(chip, 2) == 0x0201);
	write_reg(chip, CONFIG, 0x4000);
	TEST_CHECK(read_pointer(chip, 2) == 0);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	now = 9468;
	write_reg(chip, ADC_CONFIG, 0x8000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x0203);
	write_reg(chip, ADC_CONFIG, 0xFB68);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	model->destroy(chip);

	set_property(LOAD, (uint32)-1000000);
	chip = open_chip();
	write_reg(chip, SHUNT_CAL, 1);
	now += 3156;
	/* -1 V saturates at -524288. */
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0x800000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x800000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x0203);
	write_reg(chip, CONFIG, 0x8000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	model->destroy(chip);
}

static void use_motors(void)
{
	set_property(SOURCE, 1);
	has_status = TRUE;
	motor_count = 1;
	motors[0].voltage_v = 16.0F;
	motors[0].current_a = 1.0F;
	motors[0].has_current = TRUE;
}

/* [ADV-CHIP-INA228-003.T1] */
static void cycle_timing(void)
{
	use_motors();
	frequency = 480000000;
	const uint64 start = 1ULL << 60;
	now = start;
	void *chip = open_chip();
	/* FB68: three 1052 us conversions, 3156 us or 1514880 clocks. */
	now = start + 1514879;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0);
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0);
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0);
	TEST_CHECK(read_reg(chip, POWER, 3) == 0);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	TEST_CHECK(calls == 0);
	now++;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400); /* 1 A, 500 uOhm, 1600 counts */
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0x006400);
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0x0C80);
	TEST_CHECK(read_reg(chip, POWER, 3) == 8000); /* 1600 x 81920 / 16384 */
	TEST_CHECK(calls == 2);
	motors[0].voltage_v = 20.001F;
	motors[0].current_a = 2.0F;
	now = start + 3029759;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400);
	select_register(chip, VBUS);
	TEST_CHECK(model->i2c->start(chip, TRUE));
	TEST_CHECK(model->i2c->read_byte(chip) == 0x14);
	now++;
	/* A second conversion during the read must leave the first sample intact. */
	TEST_CHECK(model->i2c->read_byte(chip) == 0);
	motors[0].voltage_v = 12.0F;	/* after the access that took the sample */
	TEST_CHECK(model->i2c->read_byte(chip) == 0);
	TEST_CHECK(read_pointer(chip, 3) == 0x190050); /* 20.001 V gives 102405 counts */
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x00C800);
	TEST_CHECK(calls == 4);

	/* F923: 540 us x 3 x 64 = 103680 us or 49766400 clocks. */
	write_reg(chip, ADC_CONFIG, 0xF923);
	motors[0].voltage_v = 12.0F;
	now += 49766399;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x190050);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	TEST_CHECK(calls == 4);
	now++;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x0F0000); /* 12 V gives 61440 counts */
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	TEST_CHECK(calls == 6);
	now += 497664000000000ULL; /* Ten million cycles, one sample at the next access. */
	motors[0].voltage_v = 16.0F;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(calls == 8);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-003.T2] */
static void conversion_ready(void)
{
	void *chip = open_chip();
	now = 3156;
	write_reg(chip, DIAG_ALRT, 0x4000);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	select_register(chip, DIAG_ALRT);
	TEST_CHECK(model->i2c->start(chip, TRUE));	/* no byte read: the START alone clears the flag */
	TEST_CHECK(model->i2c->start(chip, TRUE));
	TEST_CHECK(model->i2c->read_byte(chip) == 0x40);
	TEST_CHECK(model->i2c->read_byte(chip) == 1);
	model->i2c->stop(chip);
	now = 6312;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x4003);
	TEST_CHECK(read_pointer(chip, 2) == 0x4001);
	now = 9468;
	write_reg(chip, ADC_CONFIG, 0x0000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x4003);
	now += 10000;
	write_reg(chip, DIAG_ALRT, 0x4002);
	TEST_CHECK(read_pointer(chip, 2) == 0x4001);
	write_reg(chip, ADC_CONFIG, 0xFB68);
	now += 3155;
	select_register(chip, ADC_CONFIG);
	model->i2c->write_byte(chip, 0xFB);
	model->i2c->write_byte(chip, 0x68);
	now++;
	model->i2c->stop(chip);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x4001);
	now += 3155;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x4003);
	now += 3156;
	write_reg(chip, ADC_CONFIG, 0xFB68);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 0x4001);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-003.T3] */
static void triggered(void)
{
	use_motors();
	void *chip = open_chip();
	/* 7000: three 50 us conversions, one shot. */
	write_reg(chip, ADC_CONFIG, 0x7000);
	now = 149;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0);
	now++;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	motors[0].voltage_v = 20.0F;
	now = 10000;
	TEST_CHECK(read_reg(chip, ADC_CONFIG, 2) == 0x7000);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	TEST_CHECK(calls == 2);
	write_reg(chip, ADC_CONFIG, 0x7000);
	now += 149;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	now++;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x190000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	TEST_CHECK(calls == 4);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-003.T4] */
static void enabled_inputs(void)
{
	use_motors();
	void *chip = open_chip();
	/* Bus only, then shunt only, then temperature only. Each takes 50 us. */
	write_reg(chip, ADC_CONFIG, 0x9000);
	now = 50;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0);
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0);
	write_reg(chip, ADC_CONFIG, 0xA000);
	motors[0].voltage_v = 20.0F;
	now = 100;
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0x006400);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, POWER, 3) == 0);
	write_reg(chip, ADC_CONFIG, 0xC000);
	motors[0].current_a = 2.0F;
	now = 150;
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0x0C80);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	write_reg(chip, ADC_CONFIG, 0x9000);
	now = 200;
	/* Bus only uses the previous 1600 current counts: 1600 x 102400 / 16384. */
	TEST_CHECK(read_reg(chip, POWER, 3) == 10000);
	/* Without a calibration there is no power, whatever CURRENT still holds. */
	write_reg(chip, SHUNT_CAL, 0);
	now = 250;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400);
	TEST_CHECK(read_reg(chip, POWER, 3) == 0);
	write_reg(chip, SHUNT_CAL, 0x1000);
	now = 300;
	TEST_CHECK(read_reg(chip, POWER, 3) == 10000);
	write_reg(chip, ADC_CONFIG, 0x8000);
	motors[0].voltage_v = 12.0F;
	now = 10000;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x190000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400);
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0x0C80);
	TEST_CHECK(read_reg(chip, POWER, 3) == 10000);
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	TEST_CHECK(calls == 12);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-003.T5] */
static void delay_reset(void)
{
	frequency = 1000001;
	set_property(LOAD, 1000000);
	void *chip = open_chip();
	now = 100;
	write_reg(chip, CONFIG, 0x0050);
	/* The running cycle keeps its deadline. The new range gives 6400 counts. */
	now = 3156;
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0);
	now++;
	TEST_CHECK(read_reg(chip, VSHUNT, 3) == 0x019000);
	write_reg(chip, ADC_CONFIG, 0xFB68);
	/* 2 ms and 3156 us round separately to 2001 and 3157 clocks. */
	now += 5157;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	now++;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	now += 3157;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	write_reg(chip, SHUNT_CAL, 0x1234);
	write_reg(chip, CONFIG, 0xFFFF);
	check_reset(chip);
	now += 3156;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0);
	now++;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x006400);
	select_register(chip, SHUNT_CAL);
	model->i2c->write_byte(chip, 0xAB);
	TEST_CHECK(model->reset(chip) == 0);
	TEST_CHECK(read_pointer(chip, 2) == 0);
	check_reset(chip);
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0);
	now++;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	model->destroy(chip);
}

/* The flag appears after exactly this many microseconds, at 1 MHz */
static void check_cycle(void *chip, uint16 adc_config, uint32 us)
{
	write_reg(chip, ADC_CONFIG, adc_config);
	now += us - 1U;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	now++;
	/* no new register pointer: the read itself has to notice the end */
	TEST_CHECK(read_pointer(chip, 2) == 3);
}

/* [ADV-CHIP-INA228-003.T6] */
static void settings(void)
{
	/* table 7-6 */
	static const uint32 times[] = { 50, 84, 150, 280, 540, 1052, 2074, 4120 };
	static const uint32 averages[] = { 1, 4, 16, 64, 128, 256, 512, 1024 };
	void *chip = open_chip();
	for (uint32 i = 0; i < 8; i++) {
		/* the other two times are set to 7 and must not count */
		check_cycle(chip, (uint16)(0x9000 | i << 9 | 7 << 6 | 7 << 3), times[i]);
		check_cycle(chip, (uint16)(0xA000 | 7 << 9 | i << 6 | 7 << 3), times[i]);
		check_cycle(chip, (uint16)(0xC000 | 7 << 9 | 7 << 6 | i << 3), times[i]);
		check_cycle(chip, (uint16)(0x9000 | i), 50 * averages[i]);
	}
	/* bus 84, shunt 280, temperature 2074 us */
	check_cycle(chip, 0xF000 | 1 << 9 | 3 << 6 | 6 << 3, 2438);
	model->destroy(chip);

	/* the longest cycle, 3 x 4120 us x 1024 at 480 MHz, does not fit in 32 bits */
	frequency = 480000000;
	chip = open_chip();
	write_reg(chip, ADC_CONFIG, 0xFFFF);
	now += 6075187199ULL;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 1);
	now++;
	TEST_CHECK(read_reg(chip, DIAG_ALRT, 2) == 3);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-004.T1] */
static void motor_inputs(void)
{
	use_motors();
	set_property(LOAD, 500000);
	motor_count = 3;
	motors[0].voltage_v = -1.0F;
	motors[0].current_a = 0.25F;
	motors[1].voltage_v = 12.0F;
	motors[1].current_a = 100.0F;
	motors[2].voltage_v = 20.0F;
	motors[2].current_a = 1.25F;
	motors[2].has_current = TRUE;
	void *chip = open_chip();
	now = 3156;
	/* 0.5 + 0.25 + 1.25 A gives 3200 counts. The first positive voltage is 12 V. */
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x00C800);
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x0F0000);
	TEST_CHECK(read_reg(chip, POWER, 3) == 12000); /* 3200 x 61440 / 16384 */
	TEST_CHECK(calls == 4);
	motors[0].voltage_v = INFINITY;
	motors[0].current_a = NAN;
	motors[1].voltage_v = NAN;
	motors[2].voltage_v = 0.0F;
	motors[2].current_a = -INFINITY;
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x003200); /* Fixed 0.5 A, 800 counts */
	TEST_CHECK(calls == 8);
	motor_count = 0;
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x003200);
	TEST_CHECK(calls == 9);
	motor_count = 16;
	for (unsigned i = 0; i < 16; i++) {
		motors[i].has_current = TRUE;
		motors[i].current_a = 0.125F;
		motors[i].voltage_v = 0.0F;
	}
	now += 3156;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x00FA00); /* 2.5 A, 4000 counts */
	TEST_CHECK(calls == 25);
	motors[0].voltage_v = 200.0F;
	motors[0].current_a = 1.0e30F;
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x7FFFF0);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x7FFFF0);
	TEST_CHECK(calls == 41);
	model->destroy(chip);

	/* Two 0.6 uA inputs round to 1 uA each. At 1 ohm, 2 uV gives 6.4 counts. */
	set_property(SHUNT, 1000000);
	set_property(LOAD, 0);
	motor_count = 2;
	motors[0].voltage_v = 0.0F;
	motors[0].current_a = 0.0000006F;
	motors[1].current_a = 0.0000006F;
	chip = open_chip();
	now += 3156;
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x000060);
	TEST_CHECK(calls == 44);
	model->destroy(chip);
}

/* [ADV-CHIP-INA228-004.T2] */
static void fixed_fallback(void)
{
	set_property(SOURCE, 1);
	set_property(LOAD, 500000);
	set_property(TEMPERATURE, 30000);
	void *chip = open_chip();
	now = 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x140000);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0x003200);
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0x0F00); /* 30 C gives 3840 counts */
	TEST_CHECK(calls == 0);
	model->destroy(chip);
	missing_source = TRUE;
	AthrillDeviceConnectArgs connect = { .resources = &resources };
	chip = create_chip();
	TEST_CHECK(model->connect(chip, &connect) == -1);
	model->destroy(chip);
}

static void check_refused(unsigned index, uint32 value)
{
	void *chip = NULL;
	set_property(index, value);
	TEST_CHECK(create(&chip) == -1);
}

static void check_missing(unsigned index)
{
	void *chip = NULL;
	properties[index].present = FALSE;
	TEST_CHECK(create(&chip) == -1);
	properties[index].present = TRUE;
}

/* [ADV-CHIP-INA228-004.T3] */
static void invalid_properties(void)
{
	for (uint32 address = 0x3F; address <= 0x50; address++) {
		set_property(ADDRESS, address);
		std_bool valid = model->validate(&node, NULL, 0U) == 0;
		TEST_CHECK(valid == (address >= 0x40 && address <= 0x4F));
	}
	properties[ADDRESS].present = FALSE;
	TEST_CHECK(model->validate(&node, NULL, 0U) == -1);
	set_property(ADDRESS, 0x45);
	check_missing(SHUNT);
	check_missing(BUS);
	set_property(LOAD, 0);
	set_property(TEMPERATURE, 25000);
	for (unsigned i = SHUNT; i <= TEMPERATURE; i++) {
		void *refused = NULL;
		wrong_size = properties[i].name;
		TEST_CHECK(create(&refused) == -1);
	}
	wrong_size = NULL;
	properties[LOAD].present = FALSE;
	check_refused(SHUNT, 0);
	check_refused(SHUNT, 1000001);
	set_property(SHUNT, 1);
	check_refused(BUS, 85000001);
	set_property(BUS, 0);
	check_refused(TEMPERATURE, (uint32)-40001);
	check_refused(TEMPERATURE, 125001);
	set_property(TEMPERATURE, (uint32)-40000);
	void *chip = open_chip();
	now = 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0);
	TEST_CHECK(read_reg(chip, CURRENT, 3) == 0);
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0xEC00); /* -40 C gives -5120 counts */
	model->destroy(chip);
	set_property(SHUNT, 1000000);
	set_property(BUS, 85000000);
	set_property(TEMPERATURE, 125000);
	chip = open_chip();
	now += 3156;
	TEST_CHECK(read_reg(chip, VBUS, 3) == 0x6A4000); /* 85 V gives 435200 counts */
	TEST_CHECK(read_reg(chip, DIETEMP, 2) == 0x3E80); /* 125 C gives 16000 counts */
	model->destroy(chip);
}

enum {
	I2C3 = 0x40005C00, CR1 = 0x00, CR2 = 0x04, ISR = 0x18,
	ICR = 0x1C, RXDR = 0x24, TXDR = 0x28,
	TXIS = 1U << 1, RXNE = 1U << 2, NACKF = 1U << 4,
	STOPF = 1U << 5, TC = 1U << 6, BUSY = 1U << 15,
	START = 1U << 13, READ = 1U << 10, AUTOEND = 1U << 25
};

static const AthrillDeviceModelOps *controller = &athrill_device_stm32_i2c_model;

static sint32 controller_reg(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "reg") != 0 || index > 1U) {
		return -1;
	}
	*value = index == 0U ? I2C3 : 0x400U;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)index;
	line->value = strcmp(name, "event") == 0 ? 72U : 73U;
	return 0;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool on)
{
	(void)target;
	(void)line;
	(void)on;
	return 0;
}

static std_bool irq_is_active(void *target, AthrillDeviceIrqLine line)
{
	(void)target;
	(void)line;
	return FALSE;
}

static void end_batch(void *target)
{
	(void)target;
}

static sint32 get_i2c_peripheral(void *context, uint16 address,
	const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	if (address != 0x45U) {
		return -1;
	}
	*ops = model->i2c;
	*instance = context;
	return 0;
}

static void *open_controller(void *chip)
{
	static const AthrillDeviceNodeOps ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
		NULL, controller_reg, NULL, NULL, NULL
	};
	static const AthrillDeviceNode dev = {
		0U, "/soc/i2c@40005c00", "st,stm32-i2c-v2", &ops, NULL
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceResourceOps),
		.get_interrupt = get_interrupt,
		.get_i2c_peripheral = get_i2c_peripheral
	};
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceTargetOps),
		.time_now = time_now,
		.time_frequency_hz = time_frequency_hz,
		.irq_set = irq_set,
		.irq_is_active = irq_is_active,
		.end_batch = end_batch
	};
	AthrillDeviceCreateArgs args = { .target_ops = &target, .node = &dev };
	AthrillDeviceConnectArgs connect = { .resources = &resources, .context = chip };
	void *bus = NULL;
	TEST_CHECK(controller->validate(&dev, NULL, 0U) == 0);
	TEST_CHECK(controller->create(&args, &bus) == 0);
	TEST_CHECK(controller->connect(bus, &connect) == 0);
	TEST_CHECK(controller->reset(bus) == 0);
	return bus;
}

static uint32 rd(void *bus, uint32 offset)
{
	uint64 value = 0U;
	TEST_CHECK(controller->mmio->read(bus, I2C3 + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(void *bus, uint32 offset, uint32 value)
{
	uint32 size = offset == TXDR ? 1U : 4U;
	TEST_CHECK(controller->mmio->write(bus, I2C3 + offset, size, value) == 0);
}

static void send(void *bus, uint8 byte)
{
	TEST_CHECK((rd(bus, ISR) & (TXIS | BUSY | NACKF)) == (TXIS | BUSY));
	wr(bus, TXDR, byte);
}

static void check_stop(void *bus)
{
	TEST_CHECK((rd(bus, ISR) & (STOPF | BUSY | NACKF | RXNE)) == STOPF);
	wr(bus, ICR, STOPF);
}

static void stm32_write(void *bus, uint8 reg, uint16 value)
{
	wr(bus, CR2, (0x45U << 1) | START | (3U << 16) | AUTOEND);
	send(bus, reg);
	send(bus, (uint8)(value >> 8));
	send(bus, (uint8)value);
	check_stop(bus);
}

static uint32 stm32_read(void *bus, uint8 reg, uint32 size)
{
	const uint32 start = (0x45U << 1) | START;
	wr(bus, CR2, start | (1U << 16));
	send(bus, reg);
	TEST_CHECK((rd(bus, ISR) & (TC | TXIS | BUSY | NACKF)) == (TC | BUSY));
	wr(bus, CR2, start | READ | (size << 16) | AUTOEND);
	uint32 value = 0;
	for (uint32 i = 0; i < size; i++) {
		TEST_CHECK((rd(bus, ISR) & (RXNE | NACKF)) == RXNE);
		value = (value << 8) | rd(bus, RXDR);
	}
	check_stop(bus);
	return value;
}

/* [ADV-CHIP-INA228-005.T1] */
static void stm32(void)
{
	set_property(LOAD, 6000000);
	void *chip = open_chip();
	void *bus = open_controller(chip);
	wr(bus, CR1, 0xD7);
	/* PX4 defaults: 327.68 A / 2^19 = 625 uA per count.
	 * Equation 2 with a 500 uOhm shunt gives 4096 at the wide range. */
	stm32_write(bus, CONFIG, 0x8000);
	stm32_write(bus, SHUNT_CAL, 0x1000);
	stm32_write(bus, CONFIG, 0x0000);
	stm32_write(bus, ADC_CONFIG, 0xF923);
	now = 103680;
	uint32 voltage = stm32_read(bus, VBUS, 3);
	uint32 current = stm32_read(bus, CURRENT, 3);
	uint32 temperature = stm32_read(bus, DIETEMP, 2);
	/* 16 V gives 81920 counts, 6 A gives 9600, 25 C gives 3200. */
	TEST_CHECK(voltage == 0x140000);
	TEST_CHECK(current == 0x025800);
	TEST_CHECK(temperature == 0x0C80);
	TEST_CHECK((voltage >> 4) * 0.0001953125 == 16.0);
	TEST_CHECK((current >> 4) * 0.000625 == 6.0);
	TEST_CHECK(temperature * 0.0078125 == 25.0);
	/* PX4 v1.17.0 uses 195 uV per count for the battery voltage. */
	TEST_CHECK(fabs((voltage >> 4) * 0.000195 - 15.9744) < 0.000001);
	controller->destroy(bus);
	model->destroy(chip);
}

int main(int argc, char **argv)
{
	static const struct {
		const char *name;
		void (*run)(void);
	} cases[] = {
		{ "reset-values", reset_values },
		{ "pointer", pointer },
		{ "writes", writes },
		{ "table-8-4", table_8_4 },
		{ "signed-range", signed_range },
		{ "limits", limits },
		{ "cycle-timing", cycle_timing },
		{ "conversion-ready", conversion_ready },
		{ "triggered", triggered },
		{ "enabled-inputs", enabled_inputs },
		{ "delay-reset", delay_reset },
		{ "settings", settings },
		{ "motors", motor_inputs },
		{ "fixed-fallback", fixed_fallback },
		{ "properties", invalid_properties },
		{ "stm32", stm32 },
	};
	TEST_CHECK(argc == 2);
	TEST_CHECK(model->tick == NULL);
	TEST_CHECK(model->i2c != NULL);
	TEST_CHECK(model->i2c->start && model->i2c->write_byte && model->i2c->read_byte);
	TEST_CHECK(model->i2c->stop && model->i2c->transfer);
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		if (strcmp(argv[1], cases[i].name) == 0) {
			cases[i].run();
			return 0;
		}
	}
	fprintf(stderr, "Unknown INA228 case: %s\n", argv[1]);
	return 1;
}
