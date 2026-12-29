/* SPDX-License-Identifier: MIT */
#include "state_check.h"
#include "test_check.h"
#include "am1808_spi.c"

enum { BASE = 0x01c41000, CS = 0xf7 << 16 };

typedef struct {
	uint64 time;
	unsigned call, value;
} Event;

typedef struct {
	void *master;
	AthrillDeviceGpioEdge edge;
	void *edge_context;
	std_bool restoring, checking;
	uint64 clock;
	Event events[96];
	unsigned count;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static void record(Target *t, unsigned call, unsigned value)
{
	TEST_CHECK(t->count < sizeof(t->events) / sizeof(t->events[0]));
	t->events[t->count++] = (Event){t->clock, call, value};
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static uint64 now(void *context)
{
	return target(context)->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return 10000000;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	TEST_CHECK(line.value == 56);
	record(target(context), 1, level);
	return 0;
}

static sint32 dma_request(void *context, const char *name, std_bool level)
{
	record(target(context), !strcmp(name, "tx") ? 2 : 3, level);
	return 0;
}

static void wake(void *context)
{
	record(target(context), 4, 0);
}

static void stable(void *context)
{
	record(target(context), 5, 0);
}

static void select_child(void *context, std_bool level)
{
	record(target(context), 6, level);
}

static uint8 exchange_byte(void *context, uint8 byte)
{
	record(target(context), 7, byte);
	return byte ^ 0xff;
}

static sint32 child(void *context, uint32 index, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceSpiPeripheralOps peripheral = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(peripheral), select_child, exchange_byte
	};
	if (index != 0 && index != 3) {
		return -1;
	}
	*ops = &peripheral;
	*instance = target(context);
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)target(context);
	TEST_CHECK(!strcmp(name, "cs-gpios"));
	if (index != 0) {
		return -1;
	}
	line->value = 44;
	return 0;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	Target *t = target(context);
	TEST_CHECK(line.value == 44);
	t->edge = edge;
	t->edge_context = instance;
	return 0;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	TEST_CHECK(!name && index == 0);
	line->value = 56;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "clock-frequency") && index == 0);
	*value = 3000000;
	return 0;
}

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0);
	*base = BASE;
	*size = 0x1000;
	return 0;
}

static const AthrillDeviceModelOps *model = &athrill_device_am1808_spi_model;

static void setup(Target *t, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {.get_u32 = property, .get_reg = reg};
	static const AthrillDeviceNode node = {.path = "/spi", .ops = &node_ops};
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.restoring = restoring, .time_now = now, .time_frequency_hz = frequency,
		.irq_set = irq_set, .stable_read = stable
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = get_irq, .get_gpio = gpio, .watch_gpio = watch, .get_spi_peripheral = child,
		.dma_request = dma_request, .request_tick = wake
	};
	AthrillDeviceCreateArgs create_args = {&ops, t, &node};
	AthrillDeviceConnectArgs connect_args = {&resources, t};
	t->restoring = restore;
	TEST_CHECK(model->create(&create_args, &t->master) == 0);
	TEST_CHECK(model->connect(t->master, &connect_args) == 0);
	TEST_CHECK(model->reset(t->master) == 0);
}

/* The second word starts on the first edge. Both replies wait through the
 * release delay. The next frame uses GPIO, then loopback with a new format. */
static const struct {
	uint64 time;
	enum { WRITE, READ, TICK, EDGE } op;
	unsigned offset;
	uint64 value;
} steps[] = {
	{0, WRITE, GCR0, 1}, {0, WRITE, FUNCTION, 8}, {0, WRITE, FORMAT, 8},
	{0, WRITE, GCR1, ENABLE | 3}, {0, WRITE, INT, DMA | RX | TX},
	{0, WRITE, DATA1, HOLD | CS | 0x12}, {1, WRITE, DATA1, WORD_DELAY | CS | 0x34},
	{2, READ, BUFFER, 0xa0000000}, {26, TICK, 0, 1}, {27, TICK, 0, 27},
	{28, WRITE, FORMAT, 16}, {28, READ, INPUT, 0}, {54, TICK, 0, 6},
	{55, READ, FLAGS, TX | RX}, {55, WRITE, LEVEL, RX}, {56, READ, VECTOR, 0x24},
	{57, READ, BUFFER, 0xcb}, {60, TICK, 0, ATHRILL_DEVICE_NO_EVENT},
	{61, EDGE, 0, 0}, {62, WRITE, DATA1, 0x1234}, {63, WRITE, FORMAT, 8},
	{116, TICK, 0, ATHRILL_DEVICE_NO_EVENT}, {117, READ, BUFFER, 0xedcb},
	{118, EDGE, 0, 1}, {119, WRITE, GCR1, ENABLE | LOOPBACK | 3},
	{120, WRITE, DATA1, 0x56}, {121, WRITE, DATA1, WORD_DELAY | 0x78},
	{147, TICK, 0, 27}, {174, TICK, 0, 6}, {175, READ, BUFFER, 0x56},
	{176, READ, BUFFER, 0x78}, {180, TICK, 0, ATHRILL_DEVICE_NO_EVENT},
	{181, WRITE, GCR0, 0}, {182, READ, BUFFER, 0x80000000}
};

static void step(Target *t, size_t index)
{
	uint64 value = steps[index].value;
	uint64 address = BASE + steps[index].offset;
	t->clock = steps[index].time;
	switch (steps[index].op) {
	case WRITE:
		TEST_CHECK(model->mmio->write(t->master, address, 4, value) == 0);
		break;
	case READ: {
		uint64 result;
		TEST_CHECK(model->mmio->read(t->master, address, 4, &result) == 0 && result == value);
		break;
	}
	case TICK: {
		AthrillDeviceTickResult tick;
		TEST_CHECK(model->tick(t->master, t->clock, &tick) == 0);
		TEST_CHECK(tick.contract == ATHRILL_DEVICE_TICK_DEADLINE && tick.can_skip);
		TEST_CHECK(tick.next_event_interval == value);
		break;
	}
	case EDGE:
		t->edge(t->edge_context, (std_bool)value);
		break;
	}
}

static void compare(const Target *a, const Target *b)
{
	const Spi *s = a->master, *t = b->master;
	TEST_CHECK(a->count == b->count);
	for (unsigned i = 0; i < a->count; i++) {
		TEST_CHECK(a->events[i].time == b->events[i].time && a->events[i].call == b->events[i].call);
		TEST_CHECK(a->events[i].value == b->events[i].value);
	}
	TEST_CHECK(!memcmp(s->registers, t->registers, sizeof(s->registers)));
	TEST_CHECK(s->due == t->due && s->rest == t->rest && s->selects == t->selects);
	TEST_CHECK(s->shift == t->shift && s->queued == t->queued && s->format == t->format);
	TEST_CHECK(s->receive == t->receive && s->backup == t->backup);
	TEST_CHECK(s->busy == t->busy && s->full == t->full && s->backup_full == t->backup_full);
	TEST_CHECK(s->irq_level == t->irq_level && s->releasing == t->releasing);
	TEST_CHECK(s->bus.chip_count == t->bus.chip_count);
	for (unsigned i = 0; i < s->bus.chip_count; i++) {
		const SpiBusChip *x = &s->bus.chips[i], *y = &t->bus.chips[i];
		TEST_CHECK(x->selected == y->selected);
		TEST_CHECK(athrill_spi_is_selected(x->protocol) == athrill_spi_is_selected(y->protocol));
		TEST_CHECK(athrill_spi_frame_items(x->protocol) == athrill_spi_frame_items(y->protocol));
		AthrillChannelStatus first, second;
		athrill_channel_status(x->channel, &first);
		athrill_channel_status(y->channel, &second);
		TEST_CHECK(first.open == second.open && first.completed == second.completed);
		TEST_CHECK(first.completion_time == second.completion_time);
	}
}

static void refuse(void *context, const char *reason)
{
	StateBuffer *buffer = context;
	TEST_CHECK(!strcmp(reason, "SPI word too long for MSB first"));
	buffer->position++;
}

static void changed_format(void)
{
	Target t = {0};
	setup(&t, FALSE);
	for (size_t i = 0; i < 7; i++) {
		step(&t, i);
	}
	/* A write after queuing can make the second word unsafe. */
	TEST_CHECK(model->mmio->write(t.master, BASE + FORMAT, 4, 17) == 0);
	StateBuffer buffer = {0};
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_ASK);
	io.refuse = refuse;
	model->state->fields(t.master, &io);
	TEST_CHECK(buffer.position == 1);
	TEST_CHECK(model->mmio->write(t.master, BASE + FORMAT, 4, LSB_FIRST | 17) == 0);
	model->state->fields(t.master, &io);
	TEST_CHECK(buffer.position == 1);
	model->destroy(t.master);
}

int main(void)
{
	changed_format();
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		setup(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, i);
		}
		setup(&b, TRUE);
		b.clock = a.clock;
		b.count = a.count;
		memcpy(b.events, a.events, sizeof(a.events));
		a.checking = b.checking = TRUE;
		state_check(model->state, a.master, b.master);
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, i);
			step(&b, i);
			compare(&a, &b);
		}
		model->destroy(a.master);
		model->destroy(b.master);
	}
	return 0;
}
