/* SPDX-License-Identifier: MIT */
#include "timer_world.h"

enum { INPUTS = -1 };
typedef struct {
	int offset;
	uint32 value;
} Action;

#include SNAPSHOT

typedef struct {
	uint64 words[COUNT(names)];
	std_bool present[COUNT(names)];
} Image;

typedef struct {
	Image *image;
	AthrillStateMode mode;
	size_t index;
	std_bool refused;
} Pass;

static void refuse(void *ctx, const char *reason)
{
	TEST_CHECK(reason);
	((Pass *)ctx)->refused = TRUE;
}

static uint64 field(void *ctx, const char *name, AthrillStateType kind, void *value, uint64 most)
{
	Pass *p = ctx;
	size_t i = p->index++;
	TEST_CHECK(i < COUNT(names) && !strcmp(name, names[i]));
	std_bool wide = limits[i] == UINT64_MAX;
	TEST_CHECK(value && kind == (wide ? ATHRILL_STATE_TYPE_U64 : ATHRILL_STATE_TYPE_U32));
	if (!p->refused) {
		TEST_CHECK(most == (i == PHASE ? p->image->words[DIVIDER] & limits[i] : limits[i]));
	}
	if (p->mode == ATHRILL_STATE_SAVE) {
		p->image->words[i] = wide ? *(uint64 *)value : *(uint32 *)value;
		p->image->present[i] = TRUE;
	}
	uint64 word = p->image->words[i];
	if (!p->image->present[i] || word > most) {
		p->refused = TRUE;
		return 0;
	}
	if (p->mode == ATHRILL_STATE_LOAD) {
		if (wide) {
			*(uint64 *)value = word;
		} else {
			*(uint32 *)value = (uint32)word;
		}
	}
	return word;
}

static std_bool visit(World *w, Image *image, AthrillStateMode mode)
{
	Pass pass = { .image = image, .mode = mode };
	const AthrillStateIo io = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = mode, .context = &pass,
		.value = field, .refuse = refuse
	};
	model->state->fields(w->instance, &io);
	TEST_CHECK(pass.index == COUNT(names));
	return !pass.refused;
}

static std_bool restore(World *w, Image *image)
{
	if (!visit(w, image, ATHRILL_STATE_CHECK) || !visit(w, image, ATHRILL_STATE_LOAD)) {
		return FALSE;
	}
	if (model->state->loaded) {
		model->state->loaded(w->instance);
	}
	return TRUE;
}

static void apply(World *w, Action action)
{
	if (action.offset == INPUTS) {
		AthrillClockRate rate = { w->config.machine };
		uint64 units = athrill_clock_to_units(rate, w->clock, w->config.hz);
		w->clock = athrill_clock_at_units_up(rate, units + action.value, w->config.hz);
		tick(w);
	} else {
		write_word(w, (uint32)action.offset, action.value);
	}
}

static void compare(World *a, World *b)
{
	for (size_t i = 0; i < COUNT(offsets); i++) {
		TEST_CHECK(read_word(a, offsets[i]) == read_word(b, offsets[i]));
	}
	TEST_CHECK(a->calls == b->calls && a->high == b->high && a->requests == b->requests);
	TEST_CHECK(tick(a) == tick(b));
}

/* Each bit of a register is either kept or refused. */
static void each_bit(World *w, const Image *saved)
{
	for (size_t i = 0; i < COUNT(masks); i++) {
		for (uint32 bit = 1; bit; bit <<= 1) {
			Image image = *saved;
			image.words[COUNTER] = image.words[PHASE] = 0;
			image.words[i] = bit;
			TEST_CHECK(visit(w, &image, ATHRILL_STATE_CHECK) == ((masks[i] & bit) != 0U));
		}
	}
}

static void round_trip(size_t index)
{
	Config cfg = configs[index];
	World a = { .config = cfg, .base = 0x10000, .size = WINDOW,
		.clock = athrill_clock_at_units_up((AthrillClockRate){cfg.machine}, origin, cfg.hz) };
	TEST_CHECK(!open_timer(&a, model));
	for (size_t i = 0; i < COUNT(start); i++) {
		apply(&a, start[i]);
	}
	Image saved = {0}, after = {0};
	TEST_CHECK(visit(&a, &saved, ATHRILL_STATE_SAVE));
	for (size_t i = 0; i < COUNT(names); i++) {
		TEST_CHECK(saved.words[i] == images[index][i]);
		Image bad = saved;
		bad.present[i] = FALSE;
		TEST_CHECK(!restore(&a, &bad));
		if (holes[i]) {
			bad = saved;
			bad.words[i] = holes[i];
			TEST_CHECK(!restore(&a, &bad));
		}
		if (limits[i] != UINT64_MAX) {
			bad = saved;
			bad.words[i] = limits[i] + 1U;
			TEST_CHECK(!restore(&a, &bad));
		}
	}
	each_bit(&a, &saved);
	/* A legal phase for the register width, but one past this image's prescaler. */
	Image bad = saved;
	bad.words[PHASE] = (saved.words[DIVIDER] & limits[PHASE]) + 1U;
	TEST_CHECK(!restore(&a, &bad));
	bad = saved;
	bad.words[CONTROL] = CLEAR;
	bad.words[PHASE] = 0;
	TEST_CHECK(!restore(&a, &bad));
	bad.words[PHASE] = saved.words[PHASE];
	bad.words[COUNTER] = 0;
	TEST_CHECK(!restore(&a, &bad));
	TEST_CHECK(visit(&a, &after, ATHRILL_STATE_SAVE));
	TEST_CHECK(!memcmp(&saved, &after, sizeof(saved)));

	World b = { .config = cfg, .base = a.base, .size = WINDOW, .clock = a.clock };
	TEST_CHECK(!open_timer(&b, model));
	/* Restoring a masked flag must leave the line low. */
	Image masked = saved;
	masked.words[ENABLE] = 0;
	masked.words[STATUS] = 1;
	TEST_CHECK(restore(&b, &masked));
	tick(&b);
	TEST_CHECK(!b.calls && !b.high);
	/* The target restores the interrupt level separately. */
	b.high = a.high;
	a.busy = b.busy = TRUE;
	a.calls = a.requests = b.calls = b.requests = 0;
	TEST_CHECK(restore(&b, &saved));
	TEST_CHECK(!b.calls && !b.requests);
	after = (Image){0};
	TEST_CHECK(visit(&b, &after, ATHRILL_STATE_SAVE));
	TEST_CHECK(!memcmp(&saved, &after, sizeof(saved)));
	compare(&a, &b);
	TEST_CHECK(!b.calls);
	a.busy = b.busy = FALSE;
	for (size_t i = 0; i < COUNT(resume); i++) {
		apply(&a, resume[i]);
		apply(&b, resume[i]);
		compare(&a, &b);
	}
	model->destroy(a.instance);
	model->destroy(b.instance);
}

int main(void)
{
	TEST_CHECK(!strcmp(model->state->type, type) && model->state->version == VERSION);
	for (size_t i = 0; i < COUNT(configs); i++) {
		round_trip(i);
	}
	return 0;
}
