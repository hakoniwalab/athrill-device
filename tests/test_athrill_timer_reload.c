/* SPDX-License-Identifier: MIT */
#include "athrill_timer_reload_impl.h"
#include "test_check.h"

typedef struct {
	AthrillTimerReload timer;
	uint16 words[4][8];
	uint64 clock;
	uint32 calls, requests;
	std_bool high, change_on_query;
} Bank;

static const AthrillReloadLayout layout = {
	.window = 64, .stride = 16, .channels = 4, .enable_offset = 14, .enable_mask = 15, .enable_reset = 15,
	.mode = 7, .source = 0x78, .direction = 0x80, .once = 0x100,
	.length = 0x200, .output = 0x1c00, .polarity = 2, .pin = 1,
	.overflow = 4, .overflow_ie = 8, .match = 16, .match_ie = 32,
	.first = 1, .first_ie = 2, .second = 4, .second_ie = 8, .load_first = 0x30, .load_second = 0xc0
};

static uint64 now(void *ctx)
{
	return ((Bank *)ctx)->clock;
}

static std_bool store(void *ctx, uint32 i, uint32 offset, uint32 word)
{
	Bank *b = ctx;
	if (offset == 0) {
		*b->timer.counters[i].comp1 = word;
	}
	return offset == 8;
}

static void put(Bank *b, uint32 offset, uint32 word)
{
	TEST_CHECK(!athrill_reload_write(&b->timer, offset, 2, word, b, store));
}

static sint32 irq(void *ctx, AthrillDeviceIrqLine line, std_bool high)
{
	Bank *b = ctx;
	TEST_CHECK(line.value == 5);
	b->calls++;
	b->high = high;
	if (high) {
		AthrillReloadCounter *last = &b->timer.counters[3];
		TEST_CHECK(last->count == 3 && last->phase == 1 && last->matched && last->oflag);
		TEST_CHECK(*last->comp1 == 7 && (*last->sctrl & layout.match));
		*b->timer.counters[0].sctrl = 0;
		put(b, 0, 9);
	}
	return 0;
}

static std_bool active(void *ctx, AthrillDeviceIrqLine line)
{
	Bank *b = ctx;
	TEST_CHECK(line.value == 5);
	if (b->change_on_query) {
		*b->timer.counters[0].sctrl = 0;
	}
	return FALSE;
}

static void request(void *ctx)
{
	Bank *b = ctx;
	b->requests++;
	if (b->requests == 1) {
		TEST_CHECK(!b->high && *b->timer.counters[0].comp1 == 9);
		put(b, 0, 11);
	}
}

static void init(Bank *b)
{
	static const AthrillDeviceTargetOps target = { .irq_set = irq, .irq_is_active = active, .time_now = now };
	static const AthrillDeviceResourceOps resources = { .request_tick = request };
	*b = (Bank){ .timer = {
		.base = { .create = { &target, b, NULL }, .connection = { &resources, b },
			.irq = {5}, .rate = {1}, .hz = 1 },
		.layout = &layout, .enbl = 15 } };
	for (uint32 i = 0; i < 4; i++) {
		uint16 *w = b->words[i];
		b->timer.counters[i] = (AthrillReloadCounter){
			.ctrl = &w[0], .comp1 = &w[1], .comp2 = &w[2], .load = &w[3],
			.cmpld1 = &w[4], .cmpld2 = &w[5], .sctrl = &w[6], .csctrl = &w[7] };
		w[0] = 1 | (9 << 3) | (3 << 10);
		w[1] = 3;
		w[4] = 7;
		w[7] = 0x10;
	}
}

static void callbacks(void)
{
	Bank b;
	init(&b);
	b.clock = 7;
	*b.timer.counters[0].sctrl = layout.match_ie;
	AthrillDeviceTickResult result;
	athrill_reload_tick(&b.timer, b.clock, &result);
	TEST_CHECK(b.calls == 2 && b.requests == 2 && !b.high);
	TEST_CHECK(*b.timer.counters[0].comp1 == 11);
	TEST_CHECK(result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	*b.timer.counters[0].sctrl = layout.match_ie;
	athrill_reload_tick(&b.timer, 7, &result);
	TEST_CHECK(result.next_event_interval == 15);
	b.change_on_query = TRUE;
	*b.timer.counters[0].sctrl |= layout.match;
	athrill_reload_tick(&b.timer, 7, &result);
	TEST_CHECK(!b.high && b.calls == 2 && result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
}

static void boundaries(void)
{
	Bank b;
	init(&b);
	AthrillReloadCounter *c = &b.timer.counters[0];
	b.timer.enbl = 1;
	*c->ctrl = 1 | (8 << 3) | (4 << 10) | layout.length;
	*c->comp1 = 4;
	*c->comp2 = 3;
	*c->csctrl = 0;
	athrill_reload_advance(&b.timer, UINT64_MAX);
	TEST_CHECK(c->count == 1 && !c->matched && c->oflag);
	TEST_CHECK(*c->sctrl == layout.match && *c->csctrl == (layout.first | layout.second));
	athrill_reload_advance(&b.timer, 0);
	TEST_CHECK(c->count == 1 && b.timer.last == UINT64_MAX);
	athrill_reload_reset(&b.timer, 0);
	*c->sctrl = layout.overflow_ie;
	TEST_CHECK(athrill_reload_interval(&b.timer, 0) == ATHRILL_DEVICE_NO_EVENT);
	*c->ctrl &= ~layout.length;
	TEST_CHECK(athrill_reload_interval(&b.timer, 0) == 65536);
	*c->sctrl = layout.pin;
	b.timer.base.rate.hz = 25;
	b.timer.base.hz = 16;
	*c->ctrl |= layout.length;
	*c->comp1 = 7;
	*c->comp2 = 7;
	AthrillDevicePwmSample sample;
	TEST_CHECK(!athrill_reload_sample(&b.timer, 0, &sample));
	TEST_CHECK(sample.enabled && sample.period_clocks == 25 && sample.high_clocks == 13);
}

static void checkpoints(void)
{
	AthrillReloadState a = {0}, b = a;
	TEST_CHECK(athrill_reload_same(&a, &b));
	b.count = 1;
	TEST_CHECK(!athrill_reload_same(&a, &b));
	b = a;
	b.oflag = 1;
	TEST_CHECK(!athrill_reload_same(&a, &b));
	b = a;
	b.comp1 = 1;
	TEST_CHECK(!athrill_reload_same(&a, &b));
	b = a;
	b.comp2 = 1;
	TEST_CHECK(!athrill_reload_same(&a, &b));
	b = a;
	b.sctrl = 1;
	TEST_CHECK(!athrill_reload_same(&a, &b));
	b = a;
	b.csctrl = 1;
	TEST_CHECK(!athrill_reload_same(&a, &b));

	Bank bank;
	init(&bank);
	AthrillReloadCounter *c = bank.timer.counters;
	*c->ctrl = 1 | (8 << 3) | (4 << 10) | layout.length;
	*c->comp1 = 3;
	*c->comp2 = 2;
	*c->cmpld1 = 5;
	*c->cmpld2 = 7;
	*c->csctrl = 0x90;
	*c->sctrl = layout.pin | layout.match_ie;
	bank.clock = 6;
	AthrillDevicePwmSample sample;
	TEST_CHECK(!athrill_reload_sample(&bank.timer, 0, &sample));
	TEST_CHECK(sample.enabled && sample.period_clocks == 14 && sample.high_clocks == 8);
	TEST_CHECK(!c->count && !c->oflag && !c->matched && *c->comp1 == 3 && *c->comp2 == 2);
	TEST_CHECK(!bank.timer.last && !bank.calls && !bank.requests);
	athrill_reload_advance(&bank.timer, 12);
	TEST_CHECK(c->count == 5 && c->matched && c->oflag && *c->comp1 == 5 && *c->comp2 == 7);
}

int main(void)
{
	callbacks();
	boundaries();
	checkpoints();
	return 0;
}
