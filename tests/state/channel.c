/* channel.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_protocol_spi.h"

#include <stdlib.h>
#include <string.h>

enum { COUNTED, STREAM, SPI };
enum { OPEN, CLOSE, PUSH, POP, CLEAR, ERRORS, COUNT, DONE, BYTE };
enum { CAPACITY = 4, THRESHOLD = 2, SELECT = 3, FAIL = 255 };

typedef struct {
	AthrillChannel *channel;
	AthrillSpiProtocol *spi;
} World;

static void announce(AthrillChannelNotification n, std_bool level, uint64 t)
{
	part_output('n', n);
	part_output('l', level);
	part_output('t', t);
}

static void notify(void *context, AthrillChannelNotification n, std_bool level, uint64 t)
{
	(void)context;
	announce(n, level, t);
}

static void select_child(void *context, uint64 t)
{
	(void)context;
	part_output('s', t);
}

static sint32 exchange(void *context, uint8 b, uint8 *answer, uint64 t)
{
	(void)context;
	part_output('b', b);
	part_output('t', t);
	if (b == FAIL) {
		return -1;
	}
	*answer = b ^ 0x80;
	return 0;
}

static void deselect_child(void *context, uint64 t)
{
	(void)context;
	part_output('d', t);
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillSpiChildOps child = {select_child, exchange, deselect_child};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	AthrillChannelConfig p = {
		.memory_width = config == SPI ? 1 : 2, .peripheral_width = 1,
		.capacity = CAPACITY, .threshold = THRESHOLD, .burst = 2,
		.selection = {ATHRILL_CHANNEL_SELECT_CHIP, SELECT},
		.directions = config == STREAM ? ATHRILL_CHANNEL_ALLOW_TO_CHILD : ATHRILL_CHANNEL_ALLOW_EXCHANGE,
		.notify = notify, .notifications = ATHRILL_CHANNEL_NOTIFY_TO_CHILD | ATHRILL_CHANNEL_NOTIFY_TO_OWNER |
			ATHRILL_CHANNEL_NOTIFY_END
	};
	if (config == COUNTED) {
		p.count_kind = ATHRILL_CHANNEL_COUNT_FIXED;
		p.count = 6;
		p.notifications |= ATHRILL_CHANNEL_NOTIFY_HALF | ATHRILL_CHANNEL_NOTIFY_COMPLETE;
	}
	if (!w || athrill_channel_create(&p, &w->channel) ||
		(config == SPI && athrill_spi_protocol_create(w->channel, &child, NULL, &w->spi))) {
		part_fail("cannot create channel");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	athrill_spi_protocol_destroy(w->spi);
	athrill_channel_destroy(w->channel);
	free(w);
}

static void *instance(void *world) { return world; }

static void fields(void *world, const AthrillStateIo *io)
{
	World *w = world;
	if (w->spi) {
		athrill_spi_protocol_state(w->spi, io);
	} else {
		athrill_channel_state(w->channel, io);
	}
}

static void loaded(void *world)
{
	World *w = world;
	if (w->spi) {
		athrill_spi_protocol_loaded(w->spi);
	} else {
		athrill_channel_loaded(w->channel);
	}
}

static void status(const AthrillChannelStatus *s)
{
	part_output('o', s->open);
	for (unsigned d = 0; d < 2; d++) {
		part_output('q', s->fill[d]);
		part_output('v', s->overflow[d]);
		part_output('u', s->underflow[d]);
	}
	part_output('r', s->remaining);
	part_output('c', s->completed);
	part_output('y', s->cycles);
	part_output('a', s->completion_time);
}

static uint64 call(World *w, const PartEvent *e, uint64 t)
{
	AthrillChannel *c = w->channel;
	AthrillChannelDirection d = (AthrillChannelDirection)e->a;
	AthrillChannelSelection s = {ATHRILL_CHANNEL_SELECT_CHIP, (uint32)e->a};
	uint64 item;
	uint8 answer;
	switch (e->op) {
	case OPEN:
		return w->spi ? athrill_spi_select(w->spi, s.value, t) : athrill_channel_open(c, &s, t);
	case CLOSE:
		return w->spi ? athrill_spi_deselect(w->spi, t) : athrill_channel_close(c, t);
	case PUSH:
		return athrill_channel_push(c, d, e->b, t);
	case POP:
		return athrill_channel_pop(c, d, &item, t) ? UINT64_MAX : item;
	case CLEAR:
		athrill_channel_clear(c, d);
		return 0;
	case ERRORS:
		athrill_channel_clear_errors(c);
		return 0;
	case COUNT:
		return athrill_channel_set_count(c, e->a, e->b);
	case DONE:
		return athrill_channel_report_completion(c, t);
	case BYTE:
		return athrill_spi_exchange(w->spi, e->a, &answer, t) ? UINT64_MAX : answer;
	}
	return 0;
}

static uint64 model(void *world, const PartEvent *e, uint64 t)
{
	World *w = world;
	uint64 result = call(w, e, t);
	AthrillChannelStatus s;
	athrill_channel_status(w->channel, &s);
	status(&s);
	if (w->spi) {
		part_output('i', athrill_spi_frame_items(w->spi));
		part_output('p', athrill_spi_is_selected(w->spi));
	}
	return result;
}

#define LINES(X) X(O01) X(O02) X(O03) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) \
	X(N01) X(N02) X(N03) X(N04) X(N05) X(S01) X(S02) X(S03) X(S04)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	AthrillChannelStatus s;
	uint64 count, queue[2][CAPACITY], items;
	unsigned removed[2];
	std_bool counted, circular, half, selected;
} F;

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->counted = config == COUNTED;
	f->s.remaining = f->count = f->counted ? 6 : 0;
}

static int open_channel(F *f, unsigned select)
{
	L(O01);
	if (f->s.open) {
		return -1;
	}
	if (select != SELECT) {
		return 0;
	}
	L(O02);
	f->s.open = TRUE;
	f->s.remaining = f->count;
	f->s.completed = f->s.cycles = f->s.completion_time = f->half = 0;
	return 1;
}

static int close_channel(F *f, uint64 t)
{
	L(O03);
	if (!f->s.open) {
		return -1;
	}
	f->s.open = FALSE;
	announce(ATHRILL_CHANNEL_NOTIFY_END, TRUE, t);
	return 0;
}

static std_bool allowed(const F *f, unsigned d)
{
	return f->s.open && d < 2 && (d == 0 || f->config != STREAM);
}

static void ready(unsigned d, std_bool level, uint64 t)
{
	announce(d ? ATHRILL_CHANNEL_NOTIFY_TO_OWNER : ATHRILL_CHANNEL_NOTIFY_TO_CHILD, level, t);
}

static int push(F *f, unsigned d, uint64 item, uint64 t)
{
	L(Q01);
	if (!allowed(f, d)) {
		return -1;
	}
	if (f->s.fill[d] == CAPACITY) {
		L(Q02);
		f->s.overflow[d] = TRUE;
		return -1;
	}
	L(Q03);
	f->queue[d][f->s.fill[d]++] = item & (d || f->config == SPI ? 0xff : 0xffff);
	if (f->s.fill[d] == THRESHOLD) {
		ready(d, TRUE, t);
	}
	return 0;
}

static uint64 pop(F *f, unsigned d, uint64 t)
{
	L(Q04);
	if (!allowed(f, d)) {
		return UINT64_MAX;
	}
	if (!f->s.fill[d]) {
		L(Q05);
		f->s.underflow[d] = TRUE;
		return UINT64_MAX;
	}
	L(Q06);
	uint64 item = f->queue[d][0];
	f->removed[d]++;
	f->s.fill[d]--;
	for (unsigned i = 0; i < f->s.fill[d]; i++) {
		f->queue[d][i] = f->queue[d][i + 1];
	}
	if (f->s.fill[d] == THRESHOLD - 1) {
		ready(d, FALSE, t);
	}
	return item;
}

static int complete(F *f, uint64 t)
{
	L(N02);
	if (!f->s.open || (f->counted && !f->s.remaining)) {
		return -1;
	}
	L(N03);
	f->s.completion_time = t;
	f->s.completed++;
	if (!f->counted) {
		return 0;
	}
	L(N04);
	f->s.remaining--;
	if (!f->half && f->s.remaining <= f->count / 2) {
		f->half = TRUE;
		if (f->config == COUNTED) {
			announce(ATHRILL_CHANNEL_NOTIFY_HALF, TRUE, t);
		}
	}
	if (!f->s.remaining) {
		L(N05);
		if (f->config == COUNTED) {
			announce(ATHRILL_CHANNEL_NOTIFY_COMPLETE, TRUE, t);
		}
		if (f->circular) {
			f->s.remaining = f->count;
			f->half = FALSE;
			f->s.cycles++;
		}
	}
	return 0;
}

static uint64 step(F *f, const PartEvent *e, uint64 t)
{
	unsigned d = e->a;
	switch (e->op) {
	case OPEN:
		if (f->config != SPI) {
			return open_channel(f, d);
		}
		L(S01);
		if (f->selected) {
			return UINT64_MAX;
		}
		int result = open_channel(f, d);
		if (result == 1) {
			f->selected = TRUE;
			f->items = 0;
			part_output('s', t);
		}
		return result;
	case CLOSE:
		if (f->config == SPI) {
			L(S04);
			if (!f->selected) {
				return UINT64_MAX;
			}
			part_output('d', t);
			f->selected = FALSE;
		}
		return close_channel(f, t);
	case PUSH:
		return push(f, d, e->b, t);
	case POP:
		return pop(f, d, t);
	case CLEAR:
		L(Q07);
		f->s.fill[d] = f->removed[d] = 0;
		return 0;
	case ERRORS:
		L(Q07);
		for (unsigned i = 0; i < 2; i++) {
			f->s.overflow[i] = f->s.underflow[i] = FALSE;
		}
		return 0;
	case COUNT:
		L(N01);
		if (!e->a) {
			return UINT64_MAX;
		}
		f->counted = TRUE;
		f->s.remaining = f->count = e->a;
		f->circular = e->b;
		f->s.completed = f->s.cycles = f->half = 0;
		return 0;
	case DONE:
		return complete(f, t);
	case BYTE:
		L(S02);
		if (!f->selected) {
			return UINT64_MAX;
		}
		push(f, 0, e->a, t);
		uint64 b = pop(f, 0, t);
		part_output('b', b);
		part_output('t', t);
		L(S03);
		if (b == FAIL) {
			return UINT64_MAX;
		}
		push(f, 1, b ^ 0x80, t);
		uint64 answer = pop(f, 1, t);
		complete(f, t);
		f->items++;
		return answer;
	}
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 t, unsigned known)
{
	F *f = context;
	(void)known;
	uint64 result = step(f, e, t);
	status(&f->s);
	if (f->config == SPI) {
		part_output('i', f->items);
		part_output('p', f->selected);
	}
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	if (f->config == SPI) {
		part_x(to, "selected", f->selected);
		part_x(to, "frame_items", f->items);
	}
	part_x(to, "open", f->s.open);
	part_x(to, "config.count_kind", f->counted);
	part_x(to, "config.count", f->count);
	part_x(to, "config.circular", f->circular);
	part_x(to, "remaining", f->s.remaining);
	part_x(to, "completed", f->s.completed);
	part_x(to, "cycles", f->s.cycles);
	part_x(to, "completion_time", f->s.completion_time);
	part_x(to, "half_reported", f->half);
	for (unsigned d = 0; d < 2; d++) {
		part_x(to, "fifo.fill", f->s.fill[d]);
		part_x(to, "fifo.overflow", f->s.overflow[d]);
		part_x(to, "fifo.underflow", f->s.underflow[d]);
		for (unsigned i = 0; i < f->s.fill[d]; i++) {
			part_x(to, "fifo.items", f->queue[d][i]);
		}
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	uint64 a = part_value(saved, "fifo.fill[0]"), b = part_value(saved, "fifo.fill[1]");
	PART_CHECK(a <= CAPACITY && b <= CAPACITY, "C01");
	if (f->config == SPI) {
		PART_CHECK(part_value(saved, "selected") == part_value(saved, "open") && !a && !b, "C02");
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	const F *f = context;
	static const unsigned ops[] = {OPEN, CLOSE, PUSH, PUSH, PUSH, POP, POP, CLEAR, ERRORS, COUNT, DONE, DONE};
	unsigned op = f->config == SPI ? part_random(r, 5) : PART_PICK(r, ops);
	if (f->config == SPI && op >= 2) {
		op = BYTE;
	}
	switch (op) {
	case OPEN:
		return (PartEvent){OPEN, part_random(r, 4) ? SELECT : 0, 0};
	case BYTE:
		return (PartEvent){BYTE, part_random(r, 8) ? part_random(r, 256) : FAIL, 0};
	case COUNT: {
		unsigned count = part_random(r, 7);
		return (PartEvent){COUNT, count, part_random(r, 2)};
	}
	default: {
		unsigned index = part_random(r, 2);
		return (PartEvent){op, index, part_random(r, 0x20000)};
	}
	}
}

#define STEP(op, a, b, result) {1, {op, a, b}, result, NULL}
#define O STEP(OPEN, SELECT, 0, 1)
#define C STEP(CLOSE, 0, 0, 0)
#define P(d, b) STEP(PUSH, d, b, 0)
#define R(d, b) STEP(POP, d, 0, b)
#define N(n, c) STEP(COUNT, n, c, 0)
#define D STEP(DONE, 0, 0, 0)
#define B(b, answer) STEP(BYTE, b, 0, answer)
#define BAD(op, a) STEP(op, a, 0, -1)

static const PartStep f01[] = {
	STEP(OPEN, 2, 0, 0), O, BAD(OPEN, SELECT),
	{1, {CLOSE, 0, 0}, 0, "n16 l1 t4 o0 q0 v0 u0 q0 v0 u0 r6 c0 y0 a0"}, BAD(CLOSE, 0)
};
static const PartStep f02[] = {
	BAD(PUSH, 0), BAD(POP, 0), O, P(0, 1),
	{1, {PUSH, 0, 2}, 0, "n1 l1 t5 o1 q2 v0 u0 q0 v0 u0 r6 c0 y0 a0"},
	P(0, 3), P(0, 4), BAD(PUSH, 0), BAD(PUSH, 0), R(0, 1), R(0, 2),
	{1, {POP, 0, 0}, 3, "n1 l0 t12 o1 q1 v1 u0 q0 v0 u0 r6 c0 y0 a0"},
	R(0, 4), BAD(POP, 0), BAD(POP, 0), P(0, 5), P(0, 6),
	{1, {CLEAR, 0, 0}, 0, "o1 q0 v1 u1 q0 v0 u0 r6 c0 y0 a0"},
	{1, {ERRORS, 0, 0}, 0, "o1 q0 v0 u0 q0 v0 u0 r6 c0 y0 a0"}, P(0, 7), P(0, 8)
};
static const PartStep f03[] = {O, P(0, 0x1ff), P(1, 0x1ff), R(0, 0x1ff), R(1, 0xff)};
static const PartStep f04[] = {
	BAD(DONE, 0), O, BAD(COUNT, 0), N(5, 1), D, D,
	{1, {DONE, 0, 0}, 0, "n4 l1 t7 o1 q0 v0 u0 q0 v0 u0 r2 c3 y0 a7"},
	{1, {DONE, 0, 0}, 0, "o1 q0 v0 u0 q0 v0 u0 r1 c4 y0 a8"},
	{1, {DONE, 0, 0}, 0, "n8 l1 t9 o1 q0 v0 u0 q0 v0 u0 r5 c5 y1 a9"},
	D, D, {1, {DONE, 0, 0}, 0, "n4 l1 t12 o1 q0 v0 u0 q0 v0 u0 r2 c8 y1 a12"}, D, D
};
static const PartStep f05[] = {O, N(1, 0), D, BAD(DONE, 0)};
static const PartStep f06[] = {
	O, P(1, 1), P(1, 2), P(1, 3), P(1, 4), R(1, 1), R(1, 2), P(1, 5), P(1, 6),
	C, O, R(1, 3), R(1, 4), R(1, 5), R(1, 6)
};
static const PartStep f07[] = {
	BAD(BYTE, 1), BAD(CLOSE, 0), STEP(OPEN, 2, 0, 0), O, BAD(OPEN, SELECT), B(1, 129),
	{1, {BYTE, FAIL, 0}, -1, "b255 t7 o1 q0 v0 u0 q0 v0 u0 r0 c1 y0 a6 i1 p1"},
	B(2, 130), {1, {BYTE, 3, 0}, 131, "b3 t9 o1 q0 v0 u0 q0 v0 u0 r0 c3 y0 a9 i3 p1"},
	C, BAD(BYTE, 4), BAD(CLOSE, 0), O, B(5, 133), C
};
static const PartStep stream[] = {O, BAD(PUSH, 1), BAD(POP, 1), D, D, N(2, 1), D, D, D, C, O, D, D};
static const PartStep both[] = {
	O, P(0, 1), P(1, 5), P(0, 2), P(1, 6), P(0, 3), P(1, 7), P(0, 4), P(1, 8),
	BAD(PUSH, 1), R(1, 5), R(1, 6), R(1, 7), R(1, 8), BAD(POP, 1),
	R(0, 1), R(0, 2), R(0, 3), R(0, 4), STEP(ERRORS, 0, 0, 0)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", COUNTED, f01), PART_SCRIPT("F02", COUNTED, f02), PART_SCRIPT("F03", COUNTED, f03),
	PART_SCRIPT("F04", COUNTED, f04), PART_SCRIPT("F05", COUNTED, f05), PART_SCRIPT("F06", COUNTED, f06),
	PART_SCRIPT("F07", SPI, f07), PART_SCRIPT("stream", STREAM, stream), PART_SCRIPT("both", COUNTED, both)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(x01, f->s.fill[1] == 4 && f->removed[1] == 2 && last->op == PUSH)
AT(x02, f->s.fill[0] == 1 && last->op == PUSH)
AT(x03, f->half && f->s.remaining == 2 && last->op == DONE)
AT(x04, f->selected && f->items == 1 && last->op == BYTE)
AT(x05, f->count == 5 && f->circular && last->op == COUNT)
AT(x06, !f->s.open && f->s.fill[1] == 4 && last->op == CLOSE)

static const PartMoment moments[] = {
	{"X01", x01}, {"X02", x02}, {"X03", x03}, {"X04", x04}, {"X05", x05}, {"X06", x06}
};

static std_bool channel(const void *context) { return ((const F *)context)->config == COUNTED; }
static std_bool frame(const void *context) { return ((const F *)context)->selected; }

static const PartBad bad[] = {
	{"C01", "fifo.fill[0]", 5, channel}, {"C01", "fifo.fill[1]", 5, channel},
	{"C02", "selected", 0, frame}, {"C02", "open", 0, frame},
	{"C02", "fifo.fill[0]", 1, frame}, {"C02", "fifo.fill[1]", 1, frame}
};

int main(int argc, char **argv)
{
	static const AthrillDeviceStateOps state = {
		ATHRILL_STATE_ABI, sizeof(state), "channel", 1, NULL, fields, loaded, NULL
	};
	static const uint32 waits[] = {0, 1, 5, 100};
	static const char *const each[] = {"fifo.fill", "fifo.overflow", "fifo.underflow", "fifo.items", NULL};
	static const PartNeedless needless[] = {{"limit config.count_kind", "only a fixed count uses the counters"}};
	static const PartCheck check = {
		.name = "channel", .state = &state, .configs = 3, .open = open_world, .close = close_world,
		.instance = instance, .model = model, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {CLOSE, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless),
		.each = each, .runs = 24, .steps = 120
	};
	return part_check_main(&check, argc, argv);
}
