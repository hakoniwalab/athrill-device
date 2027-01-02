/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and a measurement that was cut in two gives the same values. */
#include "pressure_world.h"

typedef StateField PressureField;

#include SNAPSHOT

static std_bool allowed(const StateImage *image)
{
	uint32 power = registers[REG_POWER].offset, rate = registers[REG_RATE].offset, at_power = 0, at_rate = 0;
	for (uint32 i = 0; i < COUNT(registers); i++) {		/* the registers come by address */
		at_power += registers[i].keep && registers[i].offset < power ? 1U : 0U;
		at_rate += registers[i].keep && registers[i].offset < rate ? 1U : 0U;
	}
	return !image->words[state_image_find(image, "measuring", 0)] ||
		((image->words[at_power] & TEST_MODE) && image->words[at_rate] <= TEST_MOST_RATE);
}

static void look(PressureWorld *w)
{
	uint32 asked = w->asked;
	state_image_fields(model, w->instance, fields, COUNT(fields), allowed);
	TEST_CHECK(asked == w->asked);
}

static void cut(uint32 mode, uint32 again)
{
	enum { LENGTH = TEST_START_US + 2 * TEST_SAMPLE_US };
	for (uint32 at = 0; at <= LENGTH; at += TEST_SAMPLE_US / 4U) {
		PressureWorld w, other;
		StateImage image = {0};
		start_world(&w);
		start_world(&other);
		put(&w, registers[REG_COMMAND].offset, 1);
		put(&w, registers[REG_POWER].offset, (uint8)(TEST_PRESSURE_ON | TEST_TEMPERATURE_ON | mode));
		w.now = at;
		look(&w);
		TEST_CHECK(model->i2c->start(w.instance, FALSE));
		model->i2c->write_byte(w.instance, (uint8)registers[REG_FILTER].offset);
		TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
		TEST_CHECK(state_image_pass(model, other.instance, &image, ATHRILL_STATE_LOAD) && !other.asked);
		other.asked = w.asked;
		PressureWorld *worlds[2] = {&w, &other};
		for (uint32 i = 0; i < 2U; i++) {
			PressureWorld *one = worlds[i];
			uint32 status = registers[REG_STATUS].offset;
			model->i2c->write_byte(one->instance, 0);	/* the value of the register that was named before */
			one->now = LENGTH - 1U;
			TEST_CHECK(get(one, status) == TEST_COMMAND_READY && get(one, registers[REG_ERROR].offset) == TEST_COMMAND_ERROR);
			one->now++;
			TEST_CHECK(get(one, status) == (TEST_COMMAND_READY | TEST_PRESSURE_READY | TEST_TEMPERATURE_READY));
			check_raw(one, 950.0F, 30.0F);
			one->now += TEST_PERIOD_US;
			TEST_CHECK(get(one, status) == (again ? TEST_COMMAND_READY | TEST_PRESSURE_READY | TEST_TEMPERATURE_READY
				: TEST_COMMAND_READY) && one->asked == (again ? 3U : 1U));
			look(one);
			model->destroy(one->instance);
		}
	}
}

int main(void)
{
	PressureWorld w;
	start_world(&w);
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	look(&w);
	model->destroy(w.instance);
	cut(TEST_MODE & (0U - TEST_MODE), FALSE);
	cut(TEST_MODE, TRUE);
	return 0;
}
