/* SPDX-License-Identifier: MIT */
#include "athrill_channel.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

typedef struct {
	AthrillChannel *channel;
	std_bool checking;
	unsigned count;
	uint64 events[32];
} Endpoint;

static void notify(void *context, AthrillChannelNotification event, std_bool level, uint64 clock)
{
	Endpoint *e = context;
	TEST_CHECK(!e->checking && e->count < 32);
	e->events[e->count++] = (clock << 8) | (event << 1) | level;
}

static void start(Endpoint *e)
{
	AthrillChannelConfig config = {
		.peripheral_width = 1, .memory_width = 2, .capacity = 4, .threshold = 2, .burst = 2,
		.count_kind = ATHRILL_CHANNEL_COUNT_FIXED, .count = 6,
		.directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE, .notify = notify, .notify_context = e,
		.notifications = ATHRILL_CHANNEL_NOTIFY_TO_CHILD | ATHRILL_CHANNEL_NOTIFY_TO_OWNER |
			ATHRILL_CHANNEL_NOTIFY_HALF | ATHRILL_CHANNEL_NOTIFY_COMPLETE | ATHRILL_CHANNEL_NOTIFY_END
	};
	TEST_CHECK(!athrill_channel_create(&config, &e->channel));
}

static void fields(void *instance, const AthrillStateIo *io)
{
	athrill_channel_state(instance, io);
}

static void loaded(void *instance)
{
	athrill_channel_loaded(instance);
}

static const struct {
	enum { OPEN, CLOSE, SET, PUSH, POP, COMPLETE } op;
	AthrillChannelDirection direction;
	uint64 value;
	sint32 result;
} steps[] = {
	{OPEN, 0, 0, 1}, {SET, 0, 4, 0}, {POP, 1, 0, -1},
	{PUSH, 0, 0x101, 0}, {PUSH, 0, 0x202, 0}, {PUSH, 0, 0x303, 0},
	{POP, 0, 0x101, 0}, {POP, 0, 0x202, 0}, {PUSH, 0, 0x404, 0},
	{PUSH, 0, 0x505, 0}, {PUSH, 0, 0x606, 0}, {PUSH, 0, 0x707, -1},
	{PUSH, 1, 0x91, 0}, {PUSH, 1, 0x92, 0}, {COMPLETE, 0, 0, 0}, {COMPLETE, 0, 0, 0},
	{POP, 0, 0x303, 0}, {POP, 1, 0x91, 0}, {POP, 0, 0x404, 0},
	{COMPLETE, 0, 0, 0}, {COMPLETE, 0, 0, 0}, {COMPLETE, 0, 0, 0},
	{CLOSE, 0, 0, 0}, {OPEN, 0, 0, 1}, {POP, 0, 0x505, 0}, {POP, 0, 0x606, 0},
	{POP, 1, 0x92, 0}, {CLOSE, 0, 0, 0}
};

static void step(Endpoint *e, unsigned i)
{
	AthrillChannel *c = e->channel;
	AthrillChannelDirection d = steps[i].direction;
	uint64 value = steps[i].value, item = 0;
	sint32 result = -1;
	switch (steps[i].op) {
	case OPEN:
		result = athrill_channel_open(c, NULL, i);
		break;
	case CLOSE:
		result = athrill_channel_close(c, i);
		break;
	case SET:
		result = athrill_channel_set_count(c, value, TRUE);
		break;
	case PUSH:
		result = athrill_channel_push(c, d, value, i);
		break;
	case POP:
		result = athrill_channel_pop(c, d, &item, i);
		TEST_CHECK(result || item == value);
		break;
	case COMPLETE:
		result = athrill_channel_report_completion(c, i);
		break;
	}
	TEST_CHECK(result == steps[i].result);
}

static void compare(const Endpoint *a, const Endpoint *b)
{
	AthrillChannelStatus x, y;
	athrill_channel_status(a->channel, &x);
	athrill_channel_status(b->channel, &y);
	TEST_CHECK(!memcmp(&x, &y, sizeof(x)));
	TEST_CHECK(a->count == b->count && !memcmp(a->events, b->events, a->count * sizeof(uint64)));
	const AthrillChannelConfig *p = athrill_channel_config(a->channel), *q = athrill_channel_config(b->channel);
	TEST_CHECK(p->count_kind == q->count_kind && p->count == q->count && p->circular == q->circular);
}

int main(void)
{
	const AthrillDeviceStateOps state = {
		ATHRILL_STATE_ABI, sizeof(state), "channel", 1, NULL, fields, loaded, NULL
	};
	unsigned count = sizeof(steps) / sizeof(steps[0]);
	for (unsigned cut = 0; cut <= count; cut++) {
		Endpoint a = {0}, b = {0};
		start(&a);
		for (unsigned i = 0; i < cut; i++) {
			step(&a, i);
		}
		start(&b);
		b.count = a.count;
		memcpy(b.events, a.events, sizeof(a.events));
		a.checking = b.checking = TRUE;
		state_check(&state, a.channel, b.channel);
		a.checking = b.checking = FALSE;
		compare(&a, &b);
		for (unsigned i = cut; i < count; i++) {
			step(&a, i);
			step(&b, i);
			compare(&a, &b);
		}
		athrill_channel_destroy(a.channel);
		athrill_channel_destroy(b.channel);
	}
	return 0;
}
