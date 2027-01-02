/* SPDX-License-Identifier: MIT */
#include "timer_world.h"

typedef struct {
	uint16 words[53];
	struct {
		uint64 interval;
		uint32 calls, high, requests;
	} effects;
	AthrillDevicePwmSample samples[4];
} Observation;

typedef struct {
	enum { RESET, WRITE, READ, TICK, BUSY, JUMP, SCAN, SAMPLE } action;
	uint32 offset, value;
	Observation expected[2];
} Step;

typedef struct {
	uint32 start, count;
} Case;

#include GLUE

static uint64 get(World *w, uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, w->base + offset, 2, &value));
	TEST_CHECK(value <= UINT16_MAX);
	return value;
}

static void put(World *w, uint32 offset, uint32 value)
{
	TEST_CHECK(!model->mmio->write(w->instance, w->base + offset, 2, value));
}

static AthrillDevicePwmSample sample(World *w, uint32 channel)
{
	AthrillDevicePwmSample s;
	TEST_CHECK(!model->pwm->sample(w->instance, channel, &s));
	return s;
}

static void same_sample(AthrillDevicePwmSample x, AthrillDevicePwmSample y)
{
	TEST_CHECK(x.enabled == y.enabled && x.period_clocks == y.period_clocks && x.high_clocks == y.high_clocks);
}

typedef struct {
	uint64 words[66];
	uint32 used;
} Image;

static uint64 capture(void *ctx, const char *name, AthrillStateType kind, void *field, uint64 most)
{
	Image *image = ctx;
	TEST_CHECK(image->used < COUNT(image->words) && name && field);
	uint64 value = kind == ATHRILL_STATE_TYPE_U8 ? *(uint8 *)field :
		kind == ATHRILL_STATE_TYPE_U16 ? *(uint16 *)field :
		kind == ATHRILL_STATE_TYPE_U32 ? *(uint32 *)field : *(uint64 *)field;
	TEST_CHECK(value <= most);
	image->words[image->used++] = value;
	return value;
}

static void refuse(void *ctx, const char *reason)
{
	(void)ctx;
	(void)reason;
	TEST_CHECK(FALSE);
}

static Image save(World *w)
{
	Image image = {0};
	const AthrillStateIo io = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = ATHRILL_STATE_SAVE,
		.context = &image, .value = capture, .refuse = refuse
	};
	model->state->fields(w->instance, &io);
	TEST_CHECK(image.used == COUNT(image.words));
	return image;
}

static void compare(World *a, World *b)
{
	Image x = save(a), y = save(b);
	TEST_CHECK(!memcmp(x.words, y.words, sizeof(x.words)));
	TEST_CHECK(a->clock == b->clock && a->high == b->high && a->interval == b->interval);
	for (size_t i = 0; i < COUNT(offsets); i++) {
		TEST_CHECK(get(a, offsets[i]) == get(b, offsets[i]));
	}
	for (uint32 i = 0; i < 4; i++) {
		same_sample(sample(a, i), sample(b, i));
	}
}

static void scan(World *slow, World *fast, uint32 clocks)
{
	uint64 end = slow->clock + clocks;
	while (slow->clock < end) {
		uint64 due = fast->interval;
		fast->clock += due < end - fast->clock ? due : end - fast->clock;
		while (slow->clock < fast->clock) {
			slow->clock++;
			uint32 calls = slow->calls;
			tick(slow);
			TEST_CHECK(slow->clock == fast->clock || calls == slow->calls);
		}
		tick(fast);
		TEST_CHECK(fast->calls == slow->calls);
		compare(slow, fast);
	}
}

static void operate(World *w, const Step *s)
{
	switch (s->action) {
	case RESET: TEST_CHECK(!model->reset(w->instance)); break;
	case WRITE: put(w, s->offset, s->value); break;
	case READ: (void)get(w, s->offset); break;
	case BUSY: w->busy = s->value; break;
	case SAMPLE: w->clock += s->value; break;
	case JUMP: w->clock += s->value; tick(w); break;
	case TICK: tick(w); break;
	case SCAN: break;
	}
}

static void check(World *w, const Observation *expected, std_bool sampling)
{
	TEST_CHECK(w->calls == expected->effects.calls && w->high == expected->effects.high);
	TEST_CHECK(w->requests == expected->effects.requests);
	for (uint32 i = 0; i < 4; i++) {
		same_sample(sample(w, i), expected->samples[i]);
	}
	if (!sampling) {
		for (size_t i = 0; i < COUNT(offsets); i++) {
			TEST_CHECK(get(w, offsets[i]) == expected->words[i]);
		}
	}
}

static void run(Case test, size_t n)
{
	World slow = { .base = 0x1000, .size = WINDOW, .config = configs[n] }, fast = slow;
	TEST_CHECK(!open_timer(&slow, model) && !open_timer(&fast, model));
	for (uint32 i = test.start; i < test.start + test.count; i++) {
		const Step *s = &steps[i];
		slow.calls = slow.requests = fast.calls = fast.requests = 0;
		if (s->action == SCAN) {
			scan(&slow, &fast, s->value);
		} else {
			operate(&slow, s);
			operate(&fast, s);
		}
		Image before = save(&slow);
		check(&slow, &s->expected[n], s->action == SAMPLE);
		Image after = save(&slow);
		TEST_CHECK(!memcmp(before.words, after.words, sizeof(before.words)));
		if (s->action != SAMPLE) {
			tick(&slow);
			tick(&fast);
			compare(&slow, &fast);
			TEST_CHECK(slow.interval == s->expected[n].effects.interval);
		}
	}
	model->destroy(slow.instance);
	model->destroy(fast.instance);
}

static void invalid(World *w, uint64 address, uint32 size)
{
	uint64 value = 123;
	TEST_CHECK(model->mmio->read(w->instance, address, size, &value) == -1 && value == 123);
	TEST_CHECK(model->mmio->write(w->instance, address, size, UINT64_MAX) == -1);
}

static void connections(void)
{
	World w = { .base = 0x1000, .size = LEAST - 1, .config = configs[0] };
	TEST_CHECK(open_timer(&w, model) == -1);
	w.size++;
	w.base++;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.base++;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.base -= 2;
	w.missing_irq = TRUE;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.missing_irq = FALSE;
	w.use_fixed = TRUE;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.fixed = 4000000001ULL;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.fixed = 4000000000ULL;
	TEST_CHECK(!open_timer(&w, model));
	model->destroy(w.instance);
	w.use_fixed = FALSE;
	w.size = WINDOW;
	TEST_CHECK(!open_timer(&w, model));
	TEST_CHECK(model->pwm->struct_size == offsetof(AthrillDevicePwmProviderOps, watch));
	AthrillDevicePwmSample s;
	TEST_CHECK(model->pwm->sample(w.instance, 4, &s) == -1);
	TEST_CHECK(model->pwm->sample(w.instance, 0, NULL) == -1);
	invalid(&w, w.base - 2, 2);
	invalid(&w, w.base + WINDOW, 2);
	invalid(&w, w.base + 1, 2);
	invalid(&w, w.base, 1);
	invalid(&w, w.base, 4);
	invalid(&w, w.base, 0);
	TEST_CHECK(model->mmio->read(w.instance, w.base, 2, NULL) == -1);
	for (uint32 offset = 0; offset < WINDOW; offset += 2) {
		std_bool used = FALSE;
		for (size_t i = 0; i < COUNT(offsets); i++) {
			used |= offsets[i] == offset;
		}
		if (!used) {
			put(&w, offset, UINT32_MAX);
			TEST_CHECK(!get(&w, offset));
		}
	}
	model->destroy(w.instance);
}

static void long_jumps(Config cfg)
{
	World slow = { .base = 0x1000, .size = WINDOW, .config = cfg }, fast = slow;
	TEST_CHECK(!open_timer(&slow, model) && !open_timer(&fast, model));
	for (size_t i = 0; i < COUNT(long_start); i++) {
		put(&slow, long_start[i].offset, long_start[i].value);
		put(&fast, long_start[i].offset, long_start[i].value);
	}
	for (size_t i = 0; i < COUNT(long_inputs); i++) {
		uint64 clocks = athrill_clock_at_units_up((AthrillClockRate){cfg.machine}, long_inputs[i], cfg.hz);
		fast.clock += clocks;
		tick(&fast);
		while (slow.clock < fast.clock) {
			uint64 left = fast.clock - slow.clock;
			uint64 chunk = i == 2 ? 1U << 30 : 1U << 22;
			slow.clock += left < chunk ? left : chunk;
			tick(&slow);
		}
		compare(&slow, &fast);
	}
	model->destroy(slow.instance);
	model->destroy(fast.instance);
}

int main(void)
{
	connections();
	for (size_t n = 0; n < COUNT(configs); n++) {
		long_jumps(configs[n]);
		for (size_t i = 0; i < COUNT(cases); i++) {
			run(cases[i], n);
		}
	}
	return 0;
}
