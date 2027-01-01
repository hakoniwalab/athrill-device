/* SPDX-License-Identifier: MIT */
#include "gpio_world.h"

typedef struct {
	enum { RESET, WRITE, PIN, TICK, BUSY, WRITE8, WRITE16 } action;
	uint32 index, value;
	uint32 words[MAX_WORDS * 16];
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
	Config cfg = configs[0];
#ifdef GPIO_SIZES
	const uint32 *sizes_to_test = GPIO_SIZES;
	size_t count = COUNT(GPIO_SIZES);
#else
	const uint32 sizes_to_test[] = {4};
	size_t count = COUNT(sizes_to_test);
#endif
	uint64 base = 0x10000U;
	TEST_CHECK(open_bank(&w, model, cfg, base, LEAST - 1) == -1);
	TEST_CHECK(open_bank(&w, model, cfg, base + 1, LEAST) == -1);
	cfg.interrupts = 0;
	TEST_CHECK(open_bank(&w, model, cfg, base, LEAST) == -1);
	if (cfg.watch) {
		cfg.interrupts = configs[0].interrupts - 1;
		TEST_CHECK(open_bank(&w, model, cfg, base, LEAST) == -1);
	} else {
		for (size_t i = 0; i < COUNT(interrupt_counts); i++) {
			cfg.interrupts = interrupt_counts[i];
			TEST_CHECK(!open_bank(&w, model, cfg, base, LEAST));
			model->destroy(w.instance);
		}
	}
	cfg = configs[0];
	if (cfg.watch) {
		for (int failure = BAD_REGION; failure <= NO_REGION; failure++) {
			cfg.failure = failure;
			TEST_CHECK(open_bank(&w, model, cfg, base, WINDOW) == -1);
		}
		cfg.failure = OK;
		TEST_CHECK(!open_bank(&w, model, cfg, base, LEAST));
		TEST_CHECK(cfg.watch(w.instance, PINS, observe_drive, w.listeners) == -1);
		model->destroy(w.instance);
	}
	TEST_CHECK(!open_bank(&w, model, cfg, base, WINDOW));
	TEST_CHECK(model->mmio->read(w.instance, base, 4, NULL) == -1);
	for (uint32 size = 0; size <= 8; size++) {
		std_bool allowed = FALSE;
		for (size_t i = 0; i < count; i++) {
			allowed |= size == sizes_to_test[i];
		}
		if (!allowed) {
			check_access(&w, base, size);
		}
	}
	for (uint32 i = 1; i < 4; i++) {
		check_access(&w, base + i, 4);
	}
	check_access(&w, base - 4, 4);
	check_access(&w, base + WINDOW, 4);
	check_access(&w, UINT64_MAX - 3, 4);
	clear_effects(&w);
	write_word(&w, model, LEAST, UINT32_MAX);
	for (uint32 offset = 0; offset < WINDOW; offset += 4) {
		uint32 word = read_word(&w, model, offset);
		std_bool known = FALSE;
		for (size_t i = 0; i < COUNT(offsets); i++) {
			known |= offsets[i] == offset;
		}
		if (!known) {
			TEST_CHECK(!word);
		}
		for (size_t i = 0; i < count; i++) {
			uint32 size = sizes_to_test[i];
			for (uint32 lane = 0; lane + size <= 4; lane++) {
				uint64 value = UINT64_MAX;
				TEST_CHECK(!model->mmio->read(w.instance, base + offset + lane, size, &value));
				TEST_CHECK(value == ((word >> (lane * 8)) & (UINT32_MAX >> (32 - size * 8))));
			}
		}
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
	case WRITE8:
	case WRITE16:
		TEST_CHECK(!model->mmio->write(w->instance, w->base + s->index, s->action == WRITE8 ? 1 : 2, s->value));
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
	TEST_CHECK(!read_word(w, model, LEAST));
	TEST_CHECK(w->effects.pins == s->effects.pins);
	TEST_CHECK(w->effects.levels == s->effects.levels);
	TEST_CHECK(w->effects.calls == s->effects.calls);
	TEST_CHECK(w->effects.high == s->effects.high);
	TEST_CHECK(w->effects.ticks == s->effects.ticks);
	TEST_CHECK(!memcmp(&w->effects, &s->effects, sizeof(Effects)));
}

int main(void)
{
	connections();
	for (size_t i = 0; i < COUNT(cases); i++) {
		World w;
		Config cfg = configs[cases[i].config];
		uint64 base = 0x10000U;
		TEST_CHECK(!open_bank(&w, model, cfg, base, WINDOW));
		for (uint32 j = 0; j < PINS; j++) {
			TEST_CHECK(w.input[j]);
		}
		TEST_CHECK(PINS == MAX_PINS || !w.input[PINS]);
		for (uint32 j = 0; j < cases[i].count; j++) {
			step(&w, &steps[cases[i].start + j]);
		}
		model->destroy(w.instance);
	}
	return 0;
}
