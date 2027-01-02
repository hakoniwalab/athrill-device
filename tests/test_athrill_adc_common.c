/* SPDX-License-Identifier: MIT */
/* The shared converter with the other way to tell of a result: a start that rises, a mark that stays until software writes
 * a 1 to take it away, an interrupt enable of its own, a divider that is a number, and no calibration. */
#include "models.h"
#include "adc/adc_world.h"

enum { DIVIDER = 0x00, CONTROL = 0x04, RESULT = 0x08, RAW = 0x0c, ENABLE = 0x10, CLEAR = 0x14, BASE = 0x1000 };
enum { CHANNEL = 0xf, START = 0x100, MARK = 0x8000, WIDE = 0x20, LENGTH = (2 + 25) * 2 * 4 };

static const AthrillAdcLayout layout = {
	.minimum_region = 0x18, .window = 0x18, .result = RESULT, .inputs = 0xff, .full_scale = 0x200, .silent = 0xf100, .none = 0x800,
	.first = 2, .data_most = 4095,
	.start = {CONTROL, START}, .channel = {CONTROL, CHANNEL}, .done = {RAW, MARK}, .enable = {ENABLE, MARK}, .clear = {CLEAR, MARK},
	.divide = {DIVIDER, 0xff00, 2, {0}}, .samples = {.gives = {1}}, .bits = {CONTROL, WIDE, 0, {12, 8}},
	.conversion = {.gives = {25}},
	.reset = {[DIVIDER / 4] = 7}, .keep = {[CONTROL / 4] = CHANNEL | START | WIDE, [DIVIDER / 4] = 0xff00, [ENABLE / 4] = MARK}
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_adc_create(args, instance, sizeof(AthrillAdc), &layout);
}

static const AthrillDeviceMmioOps mmio = {.read = athrill_adc_read, .write = athrill_adc_write};
static AthrillDeviceModelOps part = {
	.create = create, .destroy = free, .mmio = &mmio, .connect = athrill_adc_connect, .reset = athrill_adc_reset,
	.tick = athrill_adc_tick
};
static const AthrillDeviceModelOps *const model = &part;

/* From one start to the other, this many clocks. */
static uint32 converted(AdcWorld *w, uint32 control, uint64 length)
{
	TEST_CHECK(!put(w, model, CONTROL, control & ~(uint32)START) && !put(w, model, CONTROL, control | START));
	TEST_CHECK(tick(w, model) == length);
	w->clock += length - 1U;
	TEST_CHECK(tick(w, model) == 1U && !get(w, model, RAW));
	w->clock++;
	TEST_CHECK(tick(w, model) == ATHRILL_DEVICE_NO_EVENT && get(w, model, RAW) == MARK);
	TEST_CHECK(!put(w, model, CLEAR, MARK) && !get(w, model, RAW));
	return get(w, model, RESULT);
}

int main(void)
{
	AdcWorld w, other;
	StateImage image = {0};
	part.state = athrill_device_nxp_imx_adc_model.state;	/* what is saved follows from the layout of the instance */
	start_world(&w, model, BASE);
	start_world(&other, model, BASE);
	/* What the reset value has outside the kept bits stays. */
	TEST_CHECK(get(&w, model, DIVIDER) == 7U && !put(&w, model, DIVIDER, 0) && get(&w, model, DIVIDER) == 7U);
	TEST_CHECK(converted(&w, 2, LENGTH) == 2048U && converted(&w, 2 | WIDE, LENGTH) == 128U);
	TEST_CHECK(converted(&w, 1, LENGTH) == 0U && converted(&w, 9, LENGTH) == 4095U && converted(&w, 12, LENGTH) == 0U);
	/* Beside the one with the full scale. */
	TEST_CHECK(converted(&w, 8, LENGTH) == 0U && converted(&w, 7, LENGTH) == 0U);
	TEST_CHECK(!put(&w, model, DIVIDER, 0x100) && converted(&w, 2, LENGTH) == 2048U);
	TEST_CHECK(!put(&w, model, DIVIDER, 0x300) && get(&w, model, DIVIDER) == 0x307U && converted(&w, 2, LENGTH / 2 * 3) == 2048U);
	TEST_CHECK(put(&w, model, CONTROL, 10) == -1);
	/* Channel 11 stands for no conversion. */
	TEST_CHECK(!put(&w, model, CONTROL, 11) && !put(&w, model, CONTROL, 11 | START) && tick(&w, model) == ATHRILL_DEVICE_NO_EVENT);

	/* A 1 over a 1 is no start, and a start leaves the mark and the line of the last result. */
	convert(&w, model, &layout);
	w.clock += 10;
	TEST_CHECK(!put(&w, model, CONTROL, 2 | START) && tick(&w, model) == LENGTH / 2 * 3 - 10U);
	w.clock += LENGTH / 2 * 3 - 10U;
	TEST_CHECK(tick(&w, model) == 1U && w.irq && get(&w, model, RESULT) == 2048U && w.irq);
	TEST_CHECK(!put(&w, model, CONTROL, 1) && !put(&w, model, CONTROL, 1 | START) && w.irq && get(&w, model, RAW) == MARK);
	TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE) && image.cursor == 8U);
	TEST_CHECK(state_image_pass(model, other.instance, &image, ATHRILL_STATE_LOAD));
	other.clock = w.clock;
	other.irq = TRUE;
	TEST_CHECK(!put(&other, model, CLEAR, ~(uint32)MARK) && other.irq && !put(&other, model, CLEAR, MARK) && !other.irq);
	TEST_CHECK(tick(&other, model) == LENGTH / 2 * 3);
	image.words[state_image_find(&image, "busy", 0)] = ATHRILL_ADC_CALIBRATING;
	TEST_CHECK(!state_image_pass(model, other.instance, &image, ATHRILL_STATE_CHECK));
	image.words[state_image_find(&image, "busy", 0)] = ATHRILL_ADC_CONVERTING;
	TEST_CHECK(state_image_pass(model, other.instance, &image, ATHRILL_STATE_CHECK));
	/* Software may have written the next channel already, also the one that stands for none. */
	image.words[1] = 11;
	TEST_CHECK(state_image_pass(model, other.instance, &image, ATHRILL_STATE_CHECK));
	/* A bit that is fixed. */
	image.words[0] ^= 1U;
	TEST_CHECK(!state_image_pass(model, other.instance, &image, ATHRILL_STATE_CHECK));
	/* The line follows the enable. */
	TEST_CHECK(!put(&w, model, ENABLE, 0) && !w.irq && !put(&w, model, ENABLE, MARK) && w.irq);
	model->destroy(w.instance);
	model->destroy(other.instance);
	return 0;
}
