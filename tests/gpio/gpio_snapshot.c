/* SPDX-License-Identifier: MIT */
#include "gpio_world.h"

typedef struct {
	uint32 offset, value;
} Write;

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

static uint64_t field(void *ctx, const char *name, AthrillStateType kind, void *value, uint64_t most)
{
	Pass *p = ctx;
	size_t i = p->index++;
	TEST_CHECK(i < COUNT(names) && !strcmp(name, names[i]));
	TEST_CHECK(kind == ATHRILL_STATE_TYPE_U32 && value && most == limits[i]);
	if (p->mode == ATHRILL_STATE_ASK) {
		return *(uint32 *)value;
	}
	if (p->mode == ATHRILL_STATE_SAVE) {
		p->image->words[i] = *(uint32 *)value;
		p->image->present[i] = TRUE;
	}
	uint64 word = p->image->words[i];
	if (!p->image->present[i] || word > most) {
		p->refused = TRUE;
		return 0;
	}
	if (p->mode == ATHRILL_STATE_LOAD) {
		*(uint32 *)value = (uint32)word;
	}
	return word;
}

static std_bool visit(World *w, Image *image, AthrillStateMode mode)
{
	Pass pass = { .image = image, .mode = mode };
	const AthrillStateIo io = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = mode, .context = &pass, .value = field
	};
	if (mode == ATHRILL_STATE_ASK && model->state->ask) {
		model->state->ask(w->instance, &io);
	}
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

static void compare(World *a, World *b)
{
	for (size_t i = 0; i < COUNT(offsets); i++) {
		TEST_CHECK(read_word(a, model, offsets[i]) == read_word(b, model, offsets[i]));
	}
	TEST_CHECK(!memcmp(&a->effects, &b->effects, sizeof(Effects)));
}

static void round_trip(size_t index)
{
	World a, b;
	Config cfg = configs[index];
	uint64 base = 0x10000U;
	TEST_CHECK(!open_bank(&a, model, cfg, base, WINDOW));
	cfg.inputs = ~cfg.inputs;
	for (size_t i = 0; i < COUNT(cfg.more); i++) {
		cfg.more[i] = ~cfg.more[i];
	}
	TEST_CHECK(!open_bank(&b, model, cfg, base, WINDOW));
	for (size_t i = 0; i < COUNT(start); i++) {
		clear_effects(&a);
		write_word(&a, model, start[i].offset, start[i].value);
	}
	Image saved = {0}, after = {0};
	TEST_CHECK(visit(&a, &saved, ATHRILL_STATE_ASK));
	TEST_CHECK(visit(&a, &saved, ATHRILL_STATE_SAVE));
	for (size_t i = 0; i < COUNT(names); i++) {
		TEST_CHECK(saved.words[i] == images[index][i]);
		Image bad = saved;
		bad.present[i] = FALSE;
		TEST_CHECK(!restore(&a, &bad));
		bad = saved;
		bad.words[i] = (uint64)limits[i] + 1U;
		TEST_CHECK(!restore(&a, &bad));
	}
	TEST_CHECK(visit(&a, &after, ATHRILL_STATE_SAVE));
	TEST_CHECK(!memcmp(&after, &saved, sizeof(saved)));
	clear_effects(&a);
	clear_effects(&b);
	/* The runtime also restores the target's interrupt state. */
	b.effects.high = a.effects.high;
	TEST_CHECK(restore(&b, &saved));
	compare(&a, &b);
	after = (Image){0};
	TEST_CHECK(visit(&b, &after, ATHRILL_STATE_SAVE));
	TEST_CHECK(!memcmp(&after, &saved, sizeof(saved)));
	tick(&a, model);
	tick(&b, model);
	compare(&a, &b);
	for (size_t i = 0; i < COUNT(resume); i++) {
		clear_effects(&a);
		clear_effects(&b);
		write_word(&a, model, resume[i].offset, resume[i].value);
		write_word(&b, model, resume[i].offset, resume[i].value);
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
