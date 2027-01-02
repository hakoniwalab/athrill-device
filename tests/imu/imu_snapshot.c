/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and an IMU that was cut at any byte goes on as one that was not. */
#include "imu_world.h"

#include SNAPSHOT

/* What needs more than its bits is not in fields: cut() and the test of the shared C look at it. */
static std_bool allowed(const StateImage *image)
{
	(void)image;
	return TRUE;
}

static void look(ImuWorld *w)
{
	uint32 asked = w->asked, pins = w->pins;
	state_image_fields(model, w->instance, fields, COUNT(fields), allowed);
	TEST_CHECK(asked == w->asked && pins == w->pins);
}

static void cut(uint32 first)
{
	enum { LENGTH = 1 + GAP + 2 * COUNT(sample) + 3 };
	for (uint32 at = 0; at <= LENGTH; at++) {
		ImuWorld w, other;
		StateImage image = {0}, end = {0}, other_end = {0};
		start_world(&w);
		start_world(&other);
		set_up(&w);
		w.now += 2U * (w.told[COUNT(kinds) - 1U] * (HZ / 1000000U) / 1000U) + 100U;
		chip_select(&w, TRUE);
		for (uint32 n = 0; n < at; n++) {
			(void)byte(&w, n ? 0 : (uint8)(0x80U | first));
		}
		TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
		TEST_CHECK(state_image_pass(model, other.instance, &image, ATHRILL_STATE_LOAD));
		other.now = w.now;
		for (uint32 n = at; n < LENGTH; n++) {
			uint8 out = n ? 0 : (uint8)(0x80U | first);
			TEST_CHECK(byte(&w, out) == byte(&other, out));
		}
		chip_select(&w, FALSE);
		chip_select(&other, FALSE);
		w.now += 2U * (w.told[COUNT(kinds) - 1U] * (HZ / 1000000U) / 1000U);
		other.now = w.now;
		for (uint32 n = 0; n < 7U; n++) {
			TEST_CHECK(get(&w, first) == get(&other, first));
		}
		TEST_CHECK(state_image_pass(model, w.instance, &end, ATHRILL_STATE_SAVE));
		TEST_CHECK(state_image_pass(model, other.instance, &other_end, ATHRILL_STATE_SAVE) && end.cursor == other_end.cursor);
		for (uint32 n = 0; n < end.cursor; n++) {
			TEST_CHECK(end.words[n] == other_end.words[n]);
		}
		model->destroy(w.instance);
		model->destroy(other.instance);
	}
}

int main(void)
{
	ImuWorld w;
	start_world(&w);
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	look(&w);
	set_up(&w);
	look(&w);
	model->destroy(w.instance);
	cut(FIFO);
	for (uint32 n = 0; n < COUNT(shown); n++) {
		cut(shown[n].at);
	}
	return 0;
}
