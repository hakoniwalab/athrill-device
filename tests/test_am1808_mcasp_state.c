/* SPDX-License-Identifier: MIT */
#include "serial_state.h"
/* The test compares the private shift registers and peer queues directly. */
#include "am1808_mcasp.c"

static const AthrillDeviceModelOps *model = &athrill_device_am1808_mcasp_model;

typedef struct {
	Target *target;
	unsigned index;
	void *peer;
	sint32 (*send)(void *, uint8);
} Port;

typedef struct {
	Target target;
	Port ports[2];
} Board;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(!index);
	*address = 0;
	*size = 0x3000;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	Port *port = context;
	if (!strcmp(name, "clock-frequency")) {
		*value = 24000000;
	} else if (!strcmp(name, "athrill,axr")) {
		*value = (index ? 2 : 4) - port->index;
	} else if (!strcmp(name, "current-speed")) {
		*value = 240000;
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && !index);
	line->value = 54;
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	TEST_CHECK(line.value == 54);
	record(target(context), 'I', level);
	return 0;
}

static void batch(void *context)
{
	record(target(context), 'E', 0);
}

static sint32 receive(void *context, uint8 byte)
{
	Port *port = context;
	record(target(port->target), 'A' + port->index, byte);
	return 0;
}

static void open_mcasp(Board *b, std_bool restoring_now)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq, .end_batch = batch,
		.restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {.get_interrupt = get_irq, .request_tick = wake};
	static const AthrillDeviceNodeOps node_ops = {.get_reg = get_reg, .get_u32 = property};
	static const AthrillDeviceNode node = {.ops = &node_ops};
	static const AthrillDeviceUartPeripheralOps uart = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(uart), receive
	};
	Target *t = &b->target;
	t->restoring = restoring_now;
	start(t, model, &ops, &node, &resources);
	for (unsigned i = 0; i < 2; i++) {
		Port *port = &b->ports[i];
		port->target = t;
		port->index = i;
		AthrillDeviceNode child = {.ops = &node_ops, .context = port};
		TEST_CHECK(!mcasp_attach(t->chip, &child, &uart, port, &port->send, &port->peer));
	}
	TEST_CHECK(!model->reset(t->chip));
}

/* Two serializers in each direction. One bit takes 100 clocks. */
static const struct {
	uint64 clock;
	enum { WRITE, READ, RATE, INPUT, TICK } op;
	unsigned offset, value;
} steps[] = {
	{0, WRITE, 0x14, 0x18}, {0, WRITE, SRCTL + 4, 14}, {0, WRITE, SRCTL + 8, 14},
	{0, WRITE, SRCTL + 12, 13}, {0, WRITE, SRCTL + 16, 13},
	{0, WRITE, 0x64, UINT32_MAX}, {0, WRITE, 0x68, 0x30}, {0, WRITE, 0x6c, 2},
	{0, WRITE, 0x70, 0xa3}, {0, WRITE, 0x74, 0x8018}, {0, WRITE, 0x78, 1},
	{0, WRITE, 0xa4, UINT32_MAX}, {0, WRITE, 0xa8, 0x78}, {0, WRITE, 0xac, 2},
	{0, WRITE, 0xb0, 0xe3}, {0, WRITE, 0xb4, 0x8018}, {0, WRITE, 0xb8, 1},
	{0, WRITE, GBLCTL, 0x071f}, {0, WRITE, XBUF + 12, 0xfe00 | (0xa5 << 1)},
	{0, WRITE, XBUF + 16, 0xfe00 | (0x96 << 1)}, {0, WRITE, GBLCTL, 0x1f1f},
	{0, INPUT, 0, 0x69}, {0, INPUT, 1, 0xab}, {50, TICK, 0, 50},
	{100, TICK, 0, 50}, {200, RATE, 0, 480000}, {200, INPUT, 0, 0x55},
	{300, TICK, 0, 50}, {350, TICK, 0, 50}, {750, TICK, 0, 50},
	{750, WRITE, 0x7c, 32}, {750, READ, DMA, 0x56}, {750, READ, DMA, 0xd2},
	{800, TICK, 0, 50}, {1050, TICK, 0, 100}, {1100, WRITE, XBUF + 16, 0xfe00 | (0x33 << 1)},
	{1100, WRITE, XBUF + 12, 0xfe00 | (0x5a << 1)}, {1200, INPUT, 1, 0x77},
	{1550, READ, DMA, 0xef}, {1550, READ, DMA, 0xfe}, {1600, TICK, 0, 50},
	{1650, TICK, 0, 50}, {1700, TICK, 0, 25}, {1800, TICK, 0, 25},
	{2050, TICK, 0, 25}, {2200, READ, PDIN, 0xffff}, {2350, READ, DMA, 0xee},
	{2350, READ, DMA, 0xff}, {2350, WRITE, 0x7c, 0}, {2400, WRITE, GBLCTL, 0},
	{2400, TICK, 0, 25}, {2650, TICK, 0, 0}
};

static uint64 step(Board *b, unsigned i)
{
	Target *t = &b->target;
	t->clock = steps[i].clock;
	unsigned offset = steps[i].offset, value = steps[i].value;
	uint64 result = 0;
	switch (steps[i].op) {
	case WRITE:
		TEST_CHECK(!model->mmio->write(t->chip, offset, 4, value));
		break;
	case READ:
		TEST_CHECK(!model->mmio->read(t->chip, offset, 4, &result));
		if (result != value) {
			fprintf(stderr, "step %u register %x gave %llx\n", i, offset, (unsigned long long)result);
		}
		TEST_CHECK(result == value);
		break;
	case RATE:
		TEST_CHECK(!mcasp_baud(b->ports[offset].peer, value));
		break;
	case INPUT:
		TEST_CHECK(!b->ports[offset].send(b->ports[offset].peer, value));
		break;
	case TICK:
		result = tick_at(model, t);
		if (result != (value ? value : ATHRILL_DEVICE_NO_EVENT)) {
			fprintf(stderr, "step %u next interval %llu\n", i, (unsigned long long)result);
		}
		TEST_CHECK(result == (value ? value : ATHRILL_DEVICE_NO_EVENT));
		break;
	}
	return result;
}

static void compare(const Board *a, const Board *b)
{
	compare_calls(&a->target, &b->target);
	const Mcasp *x = a->target.chip, *y = b->target.chip;
	TEST_CHECK(x->now == y->now && x->interrupt == y->interrupt && x->pins == y->pins);
	TEST_CHECK(mcasp_deadline(x) == mcasp_deadline(y));
	TEST_CHECK(!memcmp(x->registers, y->registers, sizeof(x->registers)));
	for (unsigned i = 0; i < 2; i++) {
		const Stream *s = &x->stream[i], *r = &y->stream[i];
		TEST_CHECK(s->edge == r->edge && s->skipped == r->skipped && s->cursor == r->cursor);
		TEST_CHECK(s->bit == r->bit && s->slot == r->slot && s->ready == r->ready);
		TEST_CHECK(!memcmp(s->shift, r->shift, sizeof(s->shift)));
		const Peer *p = &x->peers[i], *q = &y->peers[i];
		TEST_CHECK(p->sample == q->sample && p->data == q->data && p->level == q->level);
		TEST_CHECK(p->baud == q->baud && p->receiving_baud == q->receiving_baud && p->due == q->due);
		TEST_CHECK(p->count == q->count);
		for (unsigned j = 0; j < p->count; j++) {
			const Character *u = &p->queue[(p->head + j) % QUEUE], *v = &q->queue[(q->head + j) % QUEUE];
			TEST_CHECK(u->start == v->start && u->end == v->end && u->baud == v->baud && u->data == v->data);
		}
		TEST_CHECK(athrill_uart_frame_ticks(p->protocol) == athrill_uart_frame_ticks(q->protocol));
		AthrillChannelStatus first, second;
		athrill_channel_status(p->channel, &first);
		athrill_channel_status(q->channel, &second);
		TEST_CHECK(!memcmp(&first, &second, sizeof(first)));
	}
}

int main(void)
{
	unsigned count = sizeof(steps) / sizeof(steps[0]);
	for (unsigned cut = 0; cut <= count; cut++) {
		Board a = {0}, b = {0};
		open_mcasp(&a, FALSE);
		for (unsigned i = 0; i < cut; i++) {
			(void)step(&a, i);
		}
		open_mcasp(&b, TRUE);
		restore(model, &a.target, &b.target);
		compare(&a, &b);
		for (unsigned i = cut; i < count; i++) {
			uint64 expected = step(&a, i);
			TEST_CHECK(step(&b, i) == expected);
			compare(&a, &b);
		}
		model->destroy(a.target.chip);
		model->destroy(b.target.chip);
	}
	return 0;
}
