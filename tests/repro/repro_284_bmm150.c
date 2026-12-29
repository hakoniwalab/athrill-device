/* Issue 284: the BMM150. SPDX-License-Identifier: MIT */
#define main bmm150_test_main
#include "../test_bmm150.c"
#undef main
#include "repro.h"

/* On, 10 Hz (100000 clocks), the same field on the three axes */
static void on(Fixture *f, float32 gauss)
{
	uint32 i;

	setup(f);
	TEST_CHECK(athrill_device_bmm150_model.reset(f->chip) == 0);
	for (i = 0U; i < 3U; i++) {
		f->harness.sample.magnetic_field[i] = gauss;
	}
	write_register(f, REG_POWER, 1U);
	write_register(f, REG_OP_MODE, 0U);
}
static sint32 axis(const uint8 *data)
{
	return (sint32)(int16_t)(uint16)(data[0] | (data[1] << 8)) >> 3;
}

/* A new measurement comes after the X axis of a burst has been read. */
static int burst(void)
{
	const AthrillDeviceI2cPeripheralOps *i2c = athrill_device_bmm150_model.i2c;
	Fixture f;
	uint8 data[4];
	uint32 i;

	on(&f, 0.1F);
	f.harness.now = 150000U;
	(void)i2c->start(f.chip, FALSE);
	i2c->write_byte(f.chip, REG_DATA);
	(void)i2c->start(f.chip, TRUE);
	for (i = 0U; i < 4U; i++) {
		if (i == 2U) {
			f.harness.now = 200000U;
			f.harness.sample.magnetic_field[0] = 0.2F;
			f.harness.sample.magnetic_field[1] = 0.2F;
		}
		data[i] = i2c->read_byte(f.chip);
	}
	i2c->stop(f.chip);
	return repro_result(axis(data) != axis(&data[2]), "X and Y are the same at all times; in one burst X reads %d, Y %d", axis(data), axis(&data[2]));
}

static int data_ready(void)
{
	Fixture f;
	uint8 first[8], second[8];

	on(&f, 0.1F);
	f.harness.now = 150000U;
	read_registers(&f, REG_DATA, first, 8U);
	read_registers(&f, REG_DATA, second, 8U);
	return repro_result((second[6] & 1U) != 0U, "one measurement, its data read twice: data ready %u, then %u", first[6] & 1U, second[6] & 1U);
}

static int forced(void)
{
	Fixture f;
	uint8 data[8];

	on(&f, 0.1F);
	write_register(&f, REG_OP_MODE, 1U << 1);
	f.harness.now = CPU_HZ;
	read_registers(&f, REG_DATA, data, 8U);
	return repro_result((data[6] & 1U) == 0U, "forced mode, 1 s later: data ready %u, X %d, operation mode 0x%02x", data[6] & 1U, axis(data),
		read_register(&f, REG_OP_MODE));
}

/* The model is built with -fsanitize=float-cast-overflow here. */
static int field(float32 gauss)
{
	Fixture f;
	uint8 data[8], status;

	on(&f, gauss);
	f.harness.now = 150000U;
	printf("REPRO field: %f gauss; now it is measured\n", (double)gauss);
	read_registers(&f, REG_DATA, data, 8U);
	status = read_register(&f, REG_STATUS);
	return repro_result(0, "status 0x%02x (overflow 0x40)", status);
}
static int large(void) { return field(1.0e10F); }
static int not_a_number(void) { return field(NAN); }

static const ReproCase cases[] = {
	{ "burst", burst }, { "data-ready", data_ready }, { "forced", forced }, { "large-field", large }, { "not-a-number", not_a_number },
};
REPRO_MAIN(cases)
