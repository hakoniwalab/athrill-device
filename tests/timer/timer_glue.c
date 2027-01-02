/* SPDX-License-Identifier: MIT */
#include "timer_world.h"

typedef struct {
	uint32 words[16];
	struct {
		uint64 interval;
		uint32 calls, high, requests;
	} effects;
} Observation;

typedef struct {
	enum { RESET, WRITE, READ, TICK, BUSY, JUMP, FAR } action;
	uint32 offset, value;
	Observation expected[2];
} Step;

typedef struct {
	uint32 start, count;
} Case;

#include GLUE

static void invalid(World *w, uint64 address, uint32 size)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(model->mmio->read(w->instance, address, size, &value) == -1);
	TEST_CHECK(model->mmio->write(w->instance, address, size, UINT64_MAX) == -1);
}

static void missing_callbacks(World *w)
{
	AthrillDeviceTargetOps ops = target;
	AthrillDeviceCreateArgs create = { &ops, w, &w->node };
	void *instance = NULL;
	ops.time_now = NULL;
	TEST_CHECK(model->create(&create, &instance) == -1);
	ops = target;
	ops.time_frequency_hz = NULL;
	TEST_CHECK(model->create(&create, &instance) == -1);
	ops = target;
	ops.irq_set = NULL;
	TEST_CHECK(model->create(&create, &instance) == -1);
	ops = target;
	ops.irq_is_active = NULL;
	TEST_CHECK(model->create(&create, &instance) == -1);
	ops = target;
	TEST_CHECK(!model->create(&create, &instance));
	AthrillDeviceResourceOps links = resources;
	const AthrillDeviceConnectArgs connect = { &links, w };
	links.request_tick = NULL;
	TEST_CHECK(model->connect(instance, &connect) == -1);
	links = resources;
	links.get_interrupt = NULL;
	TEST_CHECK(model->connect(instance, &connect) == -1);
	links = resources;
	TEST_CHECK(!model->connect(instance, &connect));
	for (size_t i = 0; i < COUNT(offsets); i++) {
		uint64 value;
		TEST_CHECK(!model->mmio->read(instance, w->base + offsets[i], 4, &value));
		TEST_CHECK(value == defaults[i]);
	}
	model->destroy(instance);
}

static void connections(void)
{
	World w = { .config = configs[0], .base = 0x10000, .size = LEAST - 1 };
	TEST_CHECK(open_timer(&w, model) == -1);
	w.size = LEAST;
	w.base++;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.base--;
	w.missing_irq = TRUE;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.missing_irq = FALSE;
	w.config.machine = 0;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.config = configs[0];
	w.config.hz = 0;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.use_fixed = TRUE;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.fixed = 4000000001U;
	TEST_CHECK(open_timer(&w, model) == -1);
	w.fixed = 4000000000U;
	TEST_CHECK(!open_timer(&w, model));
	model->destroy(w.instance);
	w.fixed = 1;
	TEST_CHECK(!open_timer(&w, model));
	model->destroy(w.instance);
	w.config = configs[0];
	w.use_fixed = FALSE;
	w.size = WINDOW;
	TEST_CHECK(!open_timer(&w, model));
	missing_callbacks(&w);
	TEST_CHECK(model->mmio->read(w.instance, w.base, 4, NULL) == -1);
	for (uint32 size = 0; size <= 8; size++) {
		if (size != 4) {
			invalid(&w, w.base, size);
		}
	}
	for (uint32 i = 1; i < 4; i++) {
		invalid(&w, w.base + i, 4);
	}
	invalid(&w, w.base - 4, 4);
	invalid(&w, w.base + WINDOW, 4);
	invalid(&w, UINT64_MAX - 3, 4);
	TEST_CHECK(!w.calls && !w.requests);
	for (uint32 offset = 0; offset < WINDOW; offset += 4) {
		std_bool known = FALSE;
		for (size_t i = 0; i < COUNT(offsets); i++) {
			known |= offset == offsets[i];
		}
		if (!known) {
			write_word(&w, offset, UINT32_MAX);
			TEST_CHECK(!read_word(&w, offset));
		}
	}
	TEST_CHECK(w.requests == WINDOW / 4 - COUNT(offsets));
	model->destroy(w.instance);
}

/* Between deadlines the single-clock run must see no IRQ calls. At a deadline
 * the two runs must deliver the same calls at exactly the same machine clock. */
static void jump(World *slow, World *fast, uint32 distance)
{
	uint64 end = slow->clock + distance;
	while (slow->clock < end) {
		uint64 next = fast->interval < end - fast->clock ? fast->clock + fast->interval : end;
		while (slow->clock < next) {
			slow->clock++;
			tick(slow);
			if (slow->clock < next) {
				TEST_CHECK(slow->calls == fast->calls && slow->high == fast->high);
			}
		}
		fast->clock = next;
		TEST_CHECK(tick(fast) == slow->interval);
		TEST_CHECK(slow->calls == fast->calls && slow->high == fast->high);
	}
}

static void operate(World *w, const Step *s)
{
	switch (s->action) {
	case RESET:
		TEST_CHECK(!model->reset(w->instance));
		break;
	case READ:
		(void)read_word(w, s->offset);
		break;
	case WRITE:
		write_word(w, s->offset, s->value);
		break;
	case BUSY:
		w->busy = s->value;
		break;
	case TICK:
		tick(w);
		break;
	case FAR:
		w->clock += (uint64)s->value << 20;
		tick(w);
		break;
	case JUMP:
		break;
	}
}

static void run(const Case *test, size_t index)
{
	World slow = { .config = configs[index], .base = 0x10000, .size = WINDOW };
	World fast = { .config = configs[index], .base = 0x10000, .size = WINDOW, .use_fixed = TRUE,
		.fixed = configs[index].hz };
	TEST_CHECK(!open_timer(&slow, model) && !open_timer(&fast, model));
	TEST_CHECK(tick(&slow) == tick(&fast));
	for (uint32 i = 0; i < test->count; i++) {
		const Step *s = &steps[test->start + i];
		const Observation *expected = &s->expected[index];
		slow.calls = fast.calls = slow.requests = fast.requests = 0;
		if (s->action == JUMP) {
			jump(&slow, &fast, s->value);
		} else {
			operate(&slow, s);
			operate(&fast, s);
		}
		for (size_t j = 0; j < COUNT(offsets); j++) {
			uint32 value = read_word(&slow, offsets[j]);
			TEST_CHECK(value == read_word(&fast, offsets[j]) && value == expected->words[j]);
		}
		TEST_CHECK(slow.calls == fast.calls && slow.calls == expected->effects.calls);
		TEST_CHECK(slow.high == fast.high && slow.high == expected->effects.high);
		TEST_CHECK(slow.requests == fast.requests && slow.requests == expected->effects.requests);
		if (s->action != JUMP && s->action != FAR && s->action != TICK) {
			TEST_CHECK(tick(&slow) == tick(&fast));
		}
		TEST_CHECK(slow.interval == expected->effects.interval);
		TEST_CHECK(slow.calls == fast.calls && slow.high == fast.high);
	}
	model->destroy(slow.instance);
	model->destroy(fast.instance);
}

int main(void)
{
	connections();
	for (size_t i = 0; i < COUNT(cases); i++) {
		for (size_t j = 0; j < COUNT(configs); j++) {
			run(&cases[i], j);
		}
	}
	return 0;
}
