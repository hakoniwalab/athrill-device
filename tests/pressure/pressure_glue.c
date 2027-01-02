/* SPDX-License-Identifier: MIT */
/* What joins a part to the shared C: its registers and bits, its coefficients and times, its bus and its values. */
#include "pressure_world.h"

static void settings_test(PressureWorld *w)
{
	const AthrillPressureLayout *l = ((const AthrillPressure *)w->instance)->layout;
	AthrillPressureLayout whole = {0};
	for (uint32 i = 0; i < COUNT(settings); i++) {
		memcpy((uint8 *)&whole + settings[i].offset, &settings[i].value, sizeof(uint32));
	}
	for (uint32 i = 0; i < COUNT(registers); i++) {
		whole.reset[registers[i].offset] = registers[i].reset;
		whole.keep[registers[i].offset] = registers[i].keep;
		whole.refuse[registers[i].offset] = registers[i].refuse;
	}
	TEST_CHECK(!memcmp(&whole, l, sizeof(whole)));
}

static void describe(PressureWorld *w)
{
	static const sint32 values[] = {TEST_T1, TEST_T2, TEST_T3, TEST_P1, TEST_P2, TEST_P3, TEST_P4, TEST_P5, TEST_P6, TEST_P7,
		TEST_P8, TEST_P9, TEST_P10, TEST_P11};
	static const uint8 sizes[] = {2, 2, 1, 2, 2, 1, 1, 2, 2, 1, 1, 2, 1, 1};
	uint32 at = registers[REG_COEFFICIENTS].offset;
	for (uint32 i = 0; i < COUNT(values); i++) {
		for (uint32 n = 0; n < sizes[i]; n++) {
			TEST_CHECK(get(w, at++) == (uint8)((uint32)values[i] >> (8U * n)));
		}
	}
	TEST_CHECK(!get(w, at));
}

static void bits(PressureWorld *w, uint32 reg)
{
	const PressureRegister *r = &registers[reg];
	TEST_CHECK(r->dynamic || get(w, r->offset) == r->reset);
	for (uint32 b = 0; b < 8U; b++) {
		uint8 before = get(w, r->offset), bit = (uint8)(1U << b);
		put(w, r->offset, bit);
		if (!r->dynamic && reg != REG_COMMAND) {
			TEST_CHECK(get(w, r->offset) == (r->keep && !(bit & r->refuse) ? bit & r->keep : before));
		}
		TEST_CHECK(!model->reset(w->instance));
	}
}

static void wiring(PressureWorld *w)
{
	uint32 status = registers[REG_STATUS].offset, error = registers[REG_ERROR].offset, power = registers[REG_POWER].offset;
	uint32 both = TEST_PRESSURE_ON | TEST_TEMPERATURE_ON, one_time = TEST_MODE & (0U - TEST_MODE);
	uint32 second = (TEST_PRESSURE_TIMES & (0U - TEST_PRESSURE_TIMES)) | (TEST_TEMPERATURE_TIMES & (0U - TEST_TEMPERATURE_TIMES)) * 2U;
	w->asked = 0;
	TEST_CHECK(get(w, status) == TEST_COMMAND_READY && !get(w, error));
	put(w, registers[REG_TIMES].offset, (uint8)second);
	put(w, power, (uint8)(both | one_time));
	w->now += TEST_START_US + 6U * TEST_SAMPLE_US - 1U;
	TEST_CHECK(get(w, status) == TEST_COMMAND_READY && w->asked == 1U);
	w->now++;
	TEST_CHECK(get(w, status) == (TEST_COMMAND_READY | TEST_PRESSURE_READY | TEST_TEMPERATURE_READY) && get(w, power) == both);
	check_raw(w, 950.0F, 30.0F);
	TEST_CHECK(get(w, status) == TEST_COMMAND_READY);
	put(w, registers[REG_RATE].offset, 2);
	w->pressure = 700.0F;
	put(w, power, (uint8)(TEST_PRESSURE_ON | TEST_MODE));
	w->now += TEST_START_US + 2U * TEST_SAMPLE_US;
	TEST_CHECK(get(w, status) == (TEST_COMMAND_READY | TEST_PRESSURE_READY) && raw(w, 0) && get(w, status) == TEST_COMMAND_READY);
	w->now += 4U * TEST_PERIOD_US - 1U;
	TEST_CHECK(get(w, status) == TEST_COMMAND_READY);
	w->now++;
	TEST_CHECK(get(w, status) == (TEST_COMMAND_READY | TEST_PRESSURE_READY));
	put(w, registers[REG_COMMAND].offset, (uint8)~TEST_RESTART);
	TEST_CHECK(get(w, error) == TEST_COMMAND_ERROR);
	put(w, registers[REG_RATE].offset, TEST_MOST_RATE);
	TEST_CHECK(!get(w, error));
	put(w, registers[REG_RATE].offset, TEST_MOST_RATE + 1U);
	TEST_CHECK(get(w, error) == TEST_SETTING_ERROR);
	put(w, registers[REG_COMMAND].offset, TEST_RESTART);
	TEST_CHECK(!get(w, power) && !get(w, registers[REG_RATE].offset) && get(w, status) == TEST_COMMAND_READY);
	put(w, registers[REG_TIMES].offset, (uint8)((TEST_PRESSURE_TIMES & (0U - TEST_PRESSURE_TIMES)) * (TEST_MOST_TIMES + 1U)));
	put(w, power, (uint8)(both | one_time));
	TEST_CHECK(get(w, error) == TEST_SETTING_ERROR);
	put(w, registers[REG_TIMES].offset, (uint8)((TEST_TEMPERATURE_TIMES & (0U - TEST_TEMPERATURE_TIMES)) * TEST_MOST_TIMES));
	put(w, power, (uint8)(both | one_time));
	TEST_CHECK(!get(w, error));
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, 0, &result) && result.contract == ATHRILL_DEVICE_TICK_NONE && result.can_skip &&
		result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
}

int main(void)
{
	PressureWorld w;
	start_world(&w);
	settings_test(&w);
	describe(&w);
	for (uint32 reg = 0; reg < COUNT(registers); reg++) {
		bits(&w, reg);
	}
	wiring(&w);
	model->destroy(w.instance);
	return 0;
}
