/* SPDX-License-Identifier: MIT */
#include "gpio_world.h"

typedef struct {
	enum { RESET, WRITE, PIN, TICK, BUSY } action;
	uint32 index, value;
	uint32 words[32];
	Effects effects;
} Step;

typedef struct {
	uint32 config, start, count;
} Case;

#include GLUE

static void check_access(World *w, uint64 address, uint32 size)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(model->mmio->read(w->instance, address, size, &value) == -1);
	TEST_CHECK(model->mmio->write(w->instance, address, size, UINT64_MAX) == -1);
}

static void connections(void)
{
	World w;
	Config cfg = { 2, 0 };
	uint64 base = 0x10000U;
	TEST_CHECK(open_bank(&w, model, cfg, base, LEAST - 1) == -1);
	TEST_CHECK(open_bank(&w, model, cfg, base + 1, LEAST) == -1);
	cfg.interrupts = 0;
	TEST_CHECK(open_bank(&w, model, cfg, base, LEAST) == -1);
	cfg.interrupts = 1;
	TEST_CHECK(open_bank(&w, model, cfg, base, LEAST) == -1);
	for (size_t i = 0; i < COUNT(combined); i++) {
		TEST_CHECK(!open_bank(&w, model, cfg, combined[i], LEAST));
		model->destroy(w.instance);
	}
	cfg.interrupts = 2;
	TEST_CHECK(!open_bank(&w, model, cfg, base, WINDOW));
	TEST_CHECK(model->mmio->read(w.instance, base, 4, NULL) == -1);
	for (uint32 size = 0; size <= 8; size++) {
		if (size != 4) {
			check_access(&w, base, size);
		}
	}
	for (uint32 i = 1; i < 4; i++) {
		check_access(&w, base + i, 4);
	}
	check_access(&w, base - 4, 4);
	check_access(&w, base + WINDOW, 4);
	check_access(&w, UINT64_MAX - 3, 4);
	for (uint32 offset = 0; offset < WINDOW; offset += 4) {
		TEST_CHECK(!read_word(&w, model, offset));
	}
	TEST_CHECK(!w.effects.pins && !w.effects.calls && !w.effects.ticks);
	model->destroy(w.instance);
}

static void step(World *w, const Step *s)
{
	clear_effects(w);
	switch (s->action) {
	case RESET:
		TEST_CHECK(!model->reset(w->instance));
		break;
	case WRITE:
		write_word(w, model, s->index, s->value);
		break;
	case PIN:
		w->input[s->index](w->pin[s->index], s->value);
		break;
	case TICK:
		tick(w, model);
		break;
	case BUSY:
		w->busy = s->value;
		break;
	}
	for (size_t i = 0; i < COUNT(offsets); i++) {
		TEST_CHECK(read_word(w, model, offsets[i]) == s->words[i]);
	}
	TEST_CHECK(w->effects.pins == s->effects.pins);
	TEST_CHECK(w->effects.levels == s->effects.levels);
	TEST_CHECK(w->effects.calls == s->effects.calls);
	TEST_CHECK(w->effects.high == s->effects.high);
	TEST_CHECK(w->effects.ticks == s->effects.ticks);
}

int main(void)
{
	connections();
	for (size_t i = 0; i < COUNT(cases); i++) {
		World w;
		Config cfg = configs[cases[i].config];
		uint64 base = cfg.interrupts == 1 ? combined[0] : 0x10000U;
		TEST_CHECK(!open_bank(&w, model, cfg, base, WINDOW));
		for (uint32 j = 0; j < PINS; j++) {
			TEST_CHECK(w.input[j]);
		}
		for (uint32 j = 0; j < cases[i].count; j++) {
			step(&w, &steps[cases[i].start + j]);
		}
		model->destroy(w.instance);
	}
	return 0;
}
