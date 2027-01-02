/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and a conversion that was cut in two ends as if it was not. */
#include "adc_world.h"
#include GLUE

typedef struct {
	const char *name;
	uint32 count;
	uint64 mask;
} AdcField;

#include SNAPSHOT

static uint32 kept(uint32 n)
{
	static uint32 offsets[COUNT(registers)];
	uint32 found = 0;
	for (uint32 offset = 0; offset < TEST_WINDOW; offset += 4U) {
		for (uint32 i = 0; i < COUNT(registers); i++) {
			if (registers[i].offset == offset && registers[i].keep) {
				offsets[found++] = offset;
			}
		}
	}
	return n < found ? offsets[n] : UINT32_MAX;
}

static std_bool allowed(const AthrillAdcLayout *l, const StateImage *image)
{
	uint32 at = 0, channel = 0;
	for (; kept(at) != UINT32_MAX; at++) {
		if (!athrill_adc_word_ok(l, kept(at), (uint32)image->words[at])) {
			return FALSE;
		}
		if (kept(at) == l->channel.offset) {
			channel = athrill_adc_number((uint32)image->words[at], l->channel.field);
		}
	}
	uint64 done = image->words[at + 1U], busy = image->words[at + 3U];
	return busy <= (l->calibrate.field ? 2U : 1U) && !(done && busy && l->start_clears) &&
		!(busy == 1U && (l->none >> channel & 1U));
}

/* Names and order, and every bit of each value. */
static void layout_test(AdcWorld *w, std_bool running)
{
	const AthrillAdcLayout *l = ((const AthrillAdc *)w->instance)->layout;
	StateImage image = {0};
	uint32 at = 0;
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_SAVE) && image.cursor == COUNT(fields) - !running);
	for (; at < image.cursor; at++) {
		uint64 old = image.words[at];
		TEST_CHECK(!strcmp(image.names[at], fields[at].name) && (fields[at].count || running));
		/* Without an end, the next value of a busy part is not there to be looked at. */
		for (uint32 b = 0; b < 64U && (running || strcmp(fields[at].name, "busy")); b++) {
			image.words[at] = old ^ 1ULL << b;
			std_bool fits = !strcmp(fields[at].name, "busy") ? b < 32U : !(image.words[at] & ~fields[at].mask);
			std_bool ok = fits && allowed(l, &image);
			TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK) == ok);
		}
		image.words[at] = old;
	}
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK));
}

/* Into another one that has done something else. */
static void carry(AdcWorld *w, AdcWorld *other)
{
	StateImage image = {0}, again = {0};
	uint32 told = other->calls + other->ticks;
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(state_image_pass(model, other->instance, &image, ATHRILL_STATE_LOAD) && told == other->calls + other->ticks);
	TEST_CHECK(state_image_pass(model, other->instance, &again, ATHRILL_STATE_SAVE) && again.cursor == image.cursor);
	for (uint32 n = 0; n < image.cursor; n++) {
		TEST_CHECK(again.words[n] == image.words[n]);
	}
	other->clock = w->clock;
	other->irq = w->irq;
}

int main(void)
{
	AdcWorld w, other;
	start_world(&w, model, regions[0]);
	start_world(&other, model, regions[0]);
	const AthrillAdcLayout *l = ((const AthrillAdc *)w.instance)->layout;
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	layout_test(&w, FALSE);
	convert(&w, model, l);
	w.clock += 3;
	layout_test(&w, TRUE);
	carry(&w, &other);
	uint64 left = tick(&w, model);
	TEST_CHECK(left && left != ATHRILL_DEVICE_NO_EVENT && tick(&other, model) == left);
	w.clock += left;
	TEST_CHECK(tick(&w, model) == 1U && w.irq);
	layout_test(&w, FALSE);
	other.clock += left - 1U;
	TEST_CHECK(tick(&other, model) == 1U && !other.irq);
	/* With a result that waits, over one that runs. */
	carry(&w, &other);
	TEST_CHECK(tick(&other, model) == 1U && other.irq);
	TEST_CHECK(get(&w, model, l->result) == get(&other, model, l->result) && w.irq == other.irq);
	model->destroy(w.instance);
	model->destroy(other.instance);
	return 0;
}
