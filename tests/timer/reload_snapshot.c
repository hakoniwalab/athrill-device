/* SPDX-License-Identifier: MIT */
#include "timer_world.h"

enum { INPUTS = -1, FIELDS = 66 };
typedef struct {
	int offset;
	uint32 value;
} Action;

#include SNAPSHOT

enum { PER_CHANNEL = COUNT(names) - 2 };
typedef struct {
	uint64 words[FIELDS];
	uint32 index;
	std_bool refused;
	AthrillStateMode mode;
} Image;

static void refuse(void *ctx, const char *reason)
{
	TEST_CHECK(reason);
	((Image *)ctx)->refused = TRUE;
}

static uint64 field(void *ctx, const char *name, AthrillStateType kind, void *value, uint64 most)
{
	Image *image = ctx;
	uint32 i = image->index++;
	TEST_CHECK(i < FIELDS && value);
	uint32 k = i < CHANNELS * PER_CHANNEL ? i % PER_CHANNEL : i - (CHANNELS - 1) * PER_CHANNEL;
	TEST_CHECK(!strcmp(name, names[k]));
	uint32 width = widths[k];
	TEST_CHECK(kind == (width == 8 ? ATHRILL_STATE_TYPE_U8 : width == 16 ? ATHRILL_STATE_TYPE_U16 :
		width == 32 ? ATHRILL_STATE_TYPE_U32 : ATHRILL_STATE_TYPE_U64));
	if (image->mode == ATHRILL_STATE_SAVE) {
		image->words[i] = width == 8 ? *(uint8 *)value : width == 16 ? *(uint16 *)value :
			width == 32 ? *(uint32 *)value : *(uint64 *)value;
	}
	uint64 word = image->words[i];
	if (word > most) {
		image->refused = TRUE;
		return 0;
	}
	if (image->mode == ATHRILL_STATE_LOAD) {
		switch (width) {
		case 8: *(uint8 *)value = word; break;
		case 16: *(uint16 *)value = word; break;
		case 32: *(uint32 *)value = word; break;
		default: *(uint64 *)value = word; break;
		}
	}
	return word;
}

static std_bool visit(World *w, Image *image, AthrillStateMode mode)
{
	image->mode = mode;
	image->index = 0;
	image->refused = FALSE;
	const AthrillStateIo io = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = mode, .context = image,
		.value = field, .refuse = refuse
	};
	model->state->fields(w->instance, &io);
	TEST_CHECK(image->index == FIELDS);
	return !image->refused;
}

static void restore(World *w, Image *image)
{
	uint32 calls = w->calls, requests = w->requests;
	TEST_CHECK(visit(w, image, ATHRILL_STATE_CHECK));
	TEST_CHECK(visit(w, image, ATHRILL_STATE_LOAD));
	model->state->loaded(w->instance);
	TEST_CHECK(w->calls == calls && w->requests == requests);
}

static void every_bit(World *w, const Image *saved)
{
	for (uint32 i = 0; i < FIELDS; i++) {
		uint32 k = i < CHANNELS * PER_CHANNEL ? i % PER_CHANNEL : i - (CHANNELS - 1) * PER_CHANNEL;
		for (uint32 bit = 0; bit < widths[k]; bit++) {
			Image trial = *saved, original;
			TEST_CHECK(visit(w, &original, ATHRILL_STATE_SAVE));
			trial.words[i] ^= 1ULL << bit;
			std_bool valid = !(trial.words[i] & ~masks[k]);
			if (k == PHASE || k == CONTROL) {
				uint32 start = i - k;
				uint32 pcs = (trial.words[start + CONTROL] >> 9) & 15;
				uint32 divisor = pcs < 8 ? 1 : 1U << (pcs - 8);
				valid = trial.words[start + PHASE] < divisor;
			}
			TEST_CHECK(visit(w, &trial, ATHRILL_STATE_CHECK) == valid);
			Image current;
			TEST_CHECK(visit(w, &current, ATHRILL_STATE_SAVE));
			TEST_CHECK(!memcmp(original.words, current.words, sizeof(current.words)));
			if (valid) {
				restore(w, &trial);
				Image after;
				TEST_CHECK(visit(w, &after, ATHRILL_STATE_SAVE));
				TEST_CHECK(!memcmp(after.words, trial.words, sizeof(after.words)));
			}
		}
	}
}

static void apply(World *w, Action action)
{
	if (action.offset == INPUTS) {
		AthrillClockRate rate = { w->config.machine };
		uint64 input = athrill_clock_to_units(rate, w->clock, w->config.hz);
		w->clock = athrill_clock_at_units_up(rate, input + action.value, w->config.hz);
		tick(w);
	} else {
		TEST_CHECK(!model->mmio->write(w->instance, w->base + action.offset, 2, action.value));
	}
}

static void compare(World *a, World *b)
{
	TEST_CHECK(a->high == b->high && a->calls == b->calls && a->requests == b->requests);
	TEST_CHECK(tick(a) == tick(b));
	for (size_t i = 0; i < COUNT(offsets); i++) {
		uint64 x, y;
		TEST_CHECK(!model->mmio->read(a->instance, a->base + offsets[i], 2, &x));
		TEST_CHECK(!model->mmio->read(b->instance, b->base + offsets[i], 2, &y));
		TEST_CHECK(x == y);
	}
	for (uint32 i = 0; i < CHANNELS; i++) {
		AthrillDevicePwmSample x, y;
		TEST_CHECK(!model->pwm->sample(a->instance, i, &x));
		TEST_CHECK(!model->pwm->sample(b->instance, i, &y));
		TEST_CHECK(x.enabled == y.enabled && x.period_clocks == y.period_clocks && x.high_clocks == y.high_clocks);
	}
}

int main(void)
{
	TEST_CHECK(!strcmp(model->state->type, type) && model->state->version == VERSION);
	TEST_CHECK(FIELDS == CHANNELS * PER_CHANNEL + 2);
	for (size_t n = 0; n < COUNT(configs); n++) {
		World a = { .base = 0x1000, .size = LEAST, .config = configs[n] }, b = a;
		a.clock = athrill_clock_at_units_up((AthrillClockRate){a.config.machine}, origin, a.config.hz);
		TEST_CHECK(!open_timer(&a, model) && !open_timer(&b, model));
		for (size_t i = 0; i < COUNT(start); i++) {
			apply(&a, start[i]);
		}
		Image saved, after;
		TEST_CHECK(visit(&a, &saved, ATHRILL_STATE_SAVE));
		TEST_CHECK(!memcmp(saved.words, images[n], sizeof(saved.words)));
		TEST_CHECK(visit(&b, &saved, ATHRILL_STATE_CHECK));
		TEST_CHECK(visit(&b, &after, ATHRILL_STATE_SAVE) && !after.words[PHASE]);
		every_bit(&b, &saved);
		for (uint32 bit = 14; bit < 16; bit++) {
			Image stopped = saved;
			stopped.words[CONTROL] = 1U << bit;
			stopped.words[PHASE] = 1;
			TEST_CHECK(!visit(&b, &stopped, ATHRILL_STATE_CHECK));
			stopped.words[PHASE] = 0;
			TEST_CHECK(visit(&b, &stopped, ATHRILL_STATE_CHECK));
		}
		b.clock = a.clock;
		TEST_CHECK(!model->reset(b.instance));
		restore(&b, &saved);
		uint32 calls = b.calls;
		apply(&b, (Action){20, 0x49});
		TEST_CHECK(b.calls == calls + 1 && !b.high);
		restore(&b, &saved);
		b.high = a.high;
		b.calls = a.calls;
		b.requests = a.requests;
		for (size_t i = 0; i < COUNT(resume); i++) {
			apply(&a, resume[i]);
			apply(&b, resume[i]);
			compare(&a, &b);
		}
		model->destroy(a.instance);
		model->destroy(b.instance);
	}
	return 0;
}
