/* SPDX-License-Identifier: MIT */
#include "athrill_timer_free_impl.h"
#include "test_check.h"

typedef struct {
	AthrillTimer timer;
	AthrillTimerLayout layout;
	uint32 control, divider, enable, status, matches[4];
	uint64 clock;
	uint32 calls, requests, queries;
	std_bool busy, high;
	enum { IDLE, ACKNOWLEDGE, MOVE, CHANGE_ON_REQUEST } action;
} Counter;

static uint64 now(void *ctx)
{
	return ((Counter *)ctx)->clock;
}

static uint32 read_word(void *ctx, uint32 offset)
{
	Counter *c = ctx;
	return offset ? c->status : c->timer.count;
}

static void write_word(void *ctx, uint32 offset, uint32 value)
{
	Counter *c = ctx;
	if (offset) {
		c->status &= ~value;
	} else {
		c->matches[0] = value;
	}
}

static void reset_words(void *ctx)
{
	((Counter *)ctx)->status = 0;
}

static void counter_write(Counter *c, uint32 offset, uint32 value)
{
	TEST_CHECK(!athrill_timer_write(&c->timer, offset, 4, value, c, write_word, reset_words));
}

static sint32 irq(void *ctx, AthrillDeviceIrqLine line, std_bool high)
{
	Counter *c = ctx;
	TEST_CHECK(line.value == 5);
	c->high = high;
	c->calls++;
	if (high && (c->action == ACKNOWLEDGE || c->action == MOVE)) {
		uint64 count, status;
		TEST_CHECK(!athrill_timer_read(&c->timer, 0, 4, &count, c, read_word));
		TEST_CHECK(!athrill_timer_read(&c->timer, 4, 4, &status, c, read_word));
		TEST_CHECK(count == 3 && status == 1 && c->timer.phase == 1 && c->timer.last == 7);
		if (c->action == MOVE) {
			counter_write(c, 0, 9);
		}
		counter_write(c, 4, 1);
		TEST_CHECK(!c->high);
	}
	return 0;
}

static std_bool active(void *ctx, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == 5);
	Counter *c = ctx;
	c->queries++;
	return c->busy;
}

static void request(void *ctx)
{
	Counter *c = ctx;
	c->requests++;
	if (c->action == CHANGE_ON_REQUEST) {
		c->action = IDLE;
		TEST_CHECK(c->matches[0] == 3);
		counter_write(c, 0, 7);
	}
}

static void init(Counter *c, uint32 channels)
{
	static const AthrillDeviceTargetOps target = { .irq_set = irq, .irq_is_active = active, .time_now = now };
	static const AthrillDeviceResourceOps resources = { .request_tick = request };
	*c = (Counter){
		.layout = { .window = 32, .control_offset = 8, .reset = 4, .clear_mask = 3, .clear_value = 2,
			.run_mask = 1, .run_value = 1, .prescaler_mask = 15, .channels = channels,
			.flags = { 1, 2, 4, 8 }, .rollover = 16 },
		.timer = { .layout = &c->layout, .control = &c->control, .prescaler = &c->divider,
			.enable = &c->enable, .status = &c->status,
			.compare = { &c->matches[0], &c->matches[1], &c->matches[2], &c->matches[3] },
			.base = { .create = { &target, c, NULL }, .connection = { &resources, c }, .irq = { 5 },
			.rate = { 1 }, .hz = 1 } },
		.control = 1, .matches = { 3, 4, 5, 6 }
	};
}

static uint64 tick(Counter *c, uint64 clock)
{
	AthrillDeviceTickResult result = {0};
	c->clock = clock;
	athrill_timer_tick(&c->timer, clock, &result);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static void distances(void)
{
	Counter c;
	for (uint32 n = 1; n <= 4; n++) {
		init(&c, n);
		c.enable = 1U << (n - 1);
		TEST_CHECK(tick(&c, 0) == n + 2);
		TEST_CHECK(tick(&c, n + 1) == 1 && !c.high && !c.queries);
		TEST_CHECK(tick(&c, n + 2) == 1 && c.high);
		TEST_CHECK(c.status == (1U << n) - 1);
		c.busy = TRUE;
		TEST_CHECK(tick(&c, n + 3) == 1 && c.calls == 1);
		c.busy = FALSE;
		TEST_CHECK(tick(&c, n + 4) == 1 && c.calls == 2);
		TEST_CHECK(tick(&c, (1ULL << 32) + n + 4) == 1);
		TEST_CHECK(c.status == ((1U << n) - 1) + 16 && c.high);
		TEST_CHECK(tick(&c, (2ULL << 32) + n + 4) == 1 && (c.status & 16));
	}
	init(&c, 4);
	c.enable = 16;
	c.matches[0] = 0;
	TEST_CHECK(tick(&c, 0) == (1ULL << 32));
	TEST_CHECK(tick(&c, UINT32_MAX) == 1 && c.status == 14 && !c.high);
	TEST_CHECK(tick(&c, 1ULL << 32) == 1 && c.status == 31 && c.high && !c.timer.count);
	counter_write(&c, 4, 31);
	TEST_CHECK(!c.high && tick(&c, 1ULL << 32) == (1ULL << 32));
	TEST_CHECK(tick(&c, (3ULL << 32) + 2) == 1 && c.timer.count == 2 && c.status == 31);
	init(&c, 1);
	c.divider = 15;
	c.timer.phase = 14;
	TEST_CHECK(tick(&c, UINT64_MAX) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(c.timer.count == 0 && c.timer.phase == 13 && c.status == 17);
}

static void clocks(void)
{
	Counter c;
	init(&c, 1);
	c.timer.base.rate.hz = 600000000;
	c.timer.base.hz = 16000000;
	c.divider = 15;
	c.matches[0] = 1000;
	c.enable = 1;
	TEST_CHECK(tick(&c, 0) == 600000);
	TEST_CHECK(tick(&c, 599999) == 1 && c.timer.count == 999 && c.timer.phase == 15 && !c.high);
	TEST_CHECK(tick(&c, 600000) == 1 && c.high && c.timer.count == 1000);
	init(&c, 1);
	c.timer.base.rate.hz = 25000000;
	c.timer.base.hz = 16000000;
	c.enable = 1;
	TEST_CHECK(tick(&c, 1) == 4);
	TEST_CHECK(tick(&c, 4) == 1 && !c.high);
	TEST_CHECK(tick(&c, 5) == 1 && c.high);
	init(&c, 1);
	c.timer.base.rate.hz = 1;
	c.timer.base.hz = 4000000000U;
	c.enable = 1;
	TEST_CHECK(tick(&c, 0) == 1);
	TEST_CHECK(tick(&c, 1) == 1 && c.high && c.timer.count == 4000000000U);
}

static void boundaries(void)
{
	Counter c;
	init(&c, 1);
	c.enable = 1;
	c.timer.base.rate.hz = 1ULL << 32;
	c.matches[0] = 0;
	TEST_CHECK(tick(&c, 0) == ATHRILL_DEVICE_NO_EVENT);
	c.matches[0] = UINT32_MAX;
	TEST_CHECK(tick(&c, 0) == (uint64)UINT32_MAX << 32);
	init(&c, 1);
	c.enable = 1;
	c.matches[0] = UINT32_MAX;
	c.timer.base.rate.hz = c.timer.base.hz = 10;
	c.timer.last = UINT64_MAX - 1;
	c.timer.count = UINT32_MAX - 1;
	TEST_CHECK(tick(&c, UINT64_MAX - 1) == 1);
	c.matches[0] = 0;
	TEST_CHECK(tick(&c, UINT64_MAX - 1) == ATHRILL_DEVICE_NO_EVENT);
	init(&c, 1);
	c.clock = 3;
	c.enable = 1;
	counter_write(&c, 0, 8);
	TEST_CHECK(c.timer.count == 3 && c.high && c.status == 1);
	counter_write(&c, 8, 4);
	TEST_CHECK(!c.high && !c.status && !c.timer.count && c.timer.last == 3);
	c.timer.base.rate.hz = 25;
	c.timer.base.hz = 16;
	c.clock = 7;
	athrill_timer_reset(&c.timer, c.clock);
	TEST_CHECK(c.timer.last == 4 && !c.timer.phase);
	TEST_CHECK(tick(&c, 8) == 11 && c.timer.count == 1);
	c.clock = 30;
	athrill_timer_reset(&c.timer, c.clock);
	c.matches[0] = 9;
	tick(&c, 20);
	TEST_CHECK(!c.timer.count && !c.status && c.timer.last == 19);
	tick(&c, 32);
	TEST_CHECK(c.timer.count == 1 && c.timer.last == 20);
}

static void callbacks(void)
{
	Counter c;
	init(&c, 1);
	c.divider = 1;
	c.enable = 1;
	c.action = ACKNOWLEDGE;
	TEST_CHECK(tick(&c, 7) == (1ULL << 33) - 1);
	TEST_CHECK(!c.status && !c.high && c.calls == 2 && c.requests == 1);
	init(&c, 1);
	c.divider = 1;
	c.enable = 1;
	c.action = MOVE;
	TEST_CHECK(tick(&c, 7) == 11 && c.matches[0] == 9 && !c.high && c.requests == 2);
	init(&c, 1);
	c.enable = 1;
	c.action = CHANGE_ON_REQUEST;
	counter_write(&c, 0, 3);
	TEST_CHECK(c.requests == 2 && tick(&c, 0) == 7);
	init(&c, 1);
	c.divider = 1;
	c.enable = 1;
	c.action = ACKNOWLEDGE;
	c.clock = 7;
	uint64 value;
	TEST_CHECK(!athrill_timer_read(&c.timer, 4, 4, &value, &c, read_word));
	TEST_CHECK(!value && !c.high && c.calls == 2);
}

int main(void)
{
	distances();
	clocks();
	boundaries();
	callbacks();
	return 0;
}
