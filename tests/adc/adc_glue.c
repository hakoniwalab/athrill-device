/* SPDX-License-Identifier: MIT */
/* What joins a part to the shared C: its addresses, fields and numbers, and its line. */
#include "adc_world.h"
#include GLUE

static const AthrillAdcLayout *layout_of(const AdcWorld *w) { return ((const AthrillAdc *)w->instance)->layout; }

static void settings_test(const AdcWorld *w)
{
	uint32 whole[sizeof(AthrillAdcLayout) / sizeof(uint32)] = {0};
	AthrillAdcLayout *l = (AthrillAdcLayout *)(void *)whole;
	for (uint32 i = 0; i < COUNT(settings); i++) {
		whole[settings[i].offset / sizeof(uint32)] = settings[i].value;
	}
	for (uint32 i = 0; i < COUNT(registers); i++) {
		l->reset[registers[i].offset / 4U] = registers[i].reset;
		l->keep[registers[i].offset / 4U] = registers[i].keep;
		l->refuse[registers[i].offset / 4U] = registers[i].refuse;
	}
	const uint32 *used = (const uint32 *)(const void *)layout_of(w);
	for (uint32 i = 0; i < COUNT(whole); i++) {
		TEST_CHECK(used[i] == whole[i]);
	}
}

static std_bool named(uint32 offset)
{
	for (uint32 i = 0; i < COUNT(registers); i++) {
		if (registers[i].offset == offset) {
			return TRUE;
		}
	}
	return FALSE;
}

static void window(AdcWorld *w)
{
	uint64 value = 73;
	for (uint32 offset = 0; offset < TEST_WINDOW; offset += 4U) {
		for (uint32 size = 0; size <= 8U; size++) {
			TEST_CHECK(model->mmio->read(w->instance, w->base + offset, size, &value) == (size == 4U ? 0 : -1));
			TEST_CHECK(size == 4U || model->mmio->write(w->instance, w->base + offset, size, 0) == -1);
		}
		for (uint32 lane = 1; lane < 4U; lane++) {
			TEST_CHECK(model->mmio->read(w->instance, w->base + offset + lane, 4, &value) == -1);
		}
		if (!named(offset)) {
			TEST_CHECK(!put(w, model, offset, UINT32_MAX) && !get(w, model, offset));
		}
	}
	TEST_CHECK(model->mmio->read(w->instance, w->base - 4U, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, w->base + TEST_WINDOW, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, w->base, 4, NULL) == -1);
}

static void bits(AdcWorld *w, const AdcRegister *r)
{
	const AthrillAdcLayout *l = layout_of(w);
	TEST_CHECK(!model->reset(w->instance));
	uint32 before = get(w, model, r->offset);
	TEST_CHECK(before == r->reset);
	for (uint32 b = 0; b < 32U; b++) {
		uint32 word = 1U << b;
		if (!athrill_adc_word_ok(l, r->offset, word)) {
			TEST_CHECK(put(w, model, r->offset, word) == -1 && (get(w, model, r->offset) & ~r->dynamic) == before);
			continue;
		}
		TEST_CHECK(!(word & r->refuse) && !put(w, model, r->offset, word));
		before = (word & r->keep) | (r->reset & ~r->keep);
		TEST_CHECK((get(w, model, r->offset) & ~r->dynamic) == before);
	}
}

static void wiring(AdcWorld *w)
{
	const AthrillAdcLayout *l = layout_of(w);
	TEST_CHECK(!model->reset(w->instance));
	w->calls = w->ticks = 0;
	convert(w, model, l);
	TEST_CHECK(w->ticks && !w->irq && (get(w, model, l->running.offset) & l->running.field) == l->running.field);
	w->clock += tick(w, model);
	TEST_CHECK(tick(w, model) == 1U && w->irq && w->calls);
	TEST_CHECK(get(w, model, l->done.offset) & l->done.field);
	TEST_CHECK(get(w, model, l->result) == 1U << (athrill_adc_chosen(w->instance, &l->bits) - 1U));
	TEST_CHECK(w->irq == !l->read_clears);
	TEST_CHECK(!model->reset(w->instance) && !w->irq && tick(w, model) == ATHRILL_DEVICE_NO_EVENT);
}

int main(void)
{
	AdcWorld w;
	start_world(&w, model, regions[0]);
	settings_test(&w);
	window(&w);
	for (uint32 i = 0; i < COUNT(registers); i++) {
		bits(&w, &registers[i]);
	}
	wiring(&w);
	model->destroy(w.instance);
	return 0;
}
