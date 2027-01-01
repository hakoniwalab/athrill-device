/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"
#include "uart_flow.h"

#include <string.h>

#define BASE 0x9000000U
#define CLOCK_HZ 48000000U

typedef struct {
	void *uart;
	UartFlow *flow;
	sint32 (*input)(void *, uint8);
	std_bool restoring;
	std_bool checking;
	uint64 clock;
	std_bool irq;
	uint32 edges, batches, wakes, rts_changes;
	uint8 output[8];
	uint32 sent;
} Target;

static const AthrillDeviceModelOps *model = &athrill_device_pl011_uart_model;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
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
	return CLOCK_HZ;
}

static void batch(void *context)
{
	target(context)->batches++;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	Target *t = target(context);
	TEST_CHECK(line.value == 3U);
	t->irq = level;
	t->edges++;
	return 0;
}

static sint32 console_write(void *context, uint32 channel, uint8 data)
{
	(void)context;
	(void)channel;
	(void)data;
	TEST_CHECK(0);
	return -1;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	(void)target(context);
	(void)key;
	(void)value;
	return -1;
}

static const AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps), .time_now = now, .time_frequency_hz = frequency,
	.end_batch = batch, .irq_set = irq_set, .console_write = console_write,
	.host_value = host_value, .restoring = restoring
};

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	(void)data;
	(void)size;
	return strcmp(name, "athrill,private-uart");
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0U);
	*address = BASE;
	*size = 0x1000U;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (index != 0U || strcmp(name, "clock-frequency") != 0) {
		return -1;
	}
	*value = CLOCK_HZ;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	TEST_CHECK(index == 0U);
	line->value = 3U;
	return 0;
}

static void bind(void *context, UartFlow *flow)
{
	target(context)->flow = flow;
}

static void rts_changed(void *context)
{
	target(context)->rts_changes++;
}

static sint32 receive(void *context, uint8 data)
{
	Target *t = target(context);
	TEST_CHECK(t->sent < sizeof(t->output));
	t->output[t->sent++] = data;
	return 0;
}

static sint32 peripheral(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const UartFlowOps endpoint = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(UartFlowOps), receive},
		bind, rts_changed
	};
	if (index != 0U) {
		return -1;
	}
	*ops = &endpoint.uart;
	*child = context;
	return 0;
}

static sint32 listen(void *context, sint32 (*input)(void *, uint8), void *instance)
{
	Target *t = target(context);
	TEST_CHECK(instance == t->uart);
	t->input = input;
	return 0;
}

static void wake(void *context)
{
	target(context)->wakes++;
}

static void start(Target *t, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
		property, get_u32, NULL, NULL, reg
	};
	static const AthrillDeviceNode node = { .path = "/uart", .ops = &node_ops };
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceResourceOps), .get_interrupt = interrupt,
		.get_uart_peripheral = peripheral, .uart_listen = listen, .request_tick = wake
	};
	AthrillDeviceCreateArgs create = {&target_ops, t, &node};
	AthrillDeviceConnectArgs connect = {&resources, t};
	t->restoring = restore;
	TEST_CHECK(model->create(&create, &t->uart) == 0);
	TEST_CHECK(model->connect(t->uart, &connect) == 0);
	TEST_CHECK(model->reset(t->uart) == 0);
}

/* 16 clocks per bit. The second byte waits behind the first, then for CTS. */
static const struct {
	uint64 clock;
	enum { WRITE, READ, INPUT, CTS, TICK } op;
	uint32 offset, value;
} steps[] = {
	{0, WRITE, 0x24, 1}, {0, WRITE, 0x28, 0}, {0, WRITE, 0x2c, 0x70},
	{0, WRITE, 0x30, 0xc301}, {0, WRITE, 0x38, 0x72}, {0, CTS, 0, 1},
	{0, WRITE, 0x00, 'A'}, {1, WRITE, 0x00, 'B'}, {2, WRITE, 0x44, 0x72},
	{10, INPUT, 0, 'x'}, {20, INPUT, 0, 'y'}, {30, CTS, 0, 0},
	{50, TICK}, {159, TICK}, {160, TICK}, {160, READ, 0x18, 0x08}, {170, WRITE, 0x44, 0x72},
	{180, CTS, 0, 1}, {200, TICK}, {340, TICK}, {531, TICK}, {532, TICK},
	{533, READ, 0x40, 0x62}, {534, READ, 0x00, 'x'}, {535, READ, 0x00, 'y'},
	{536, WRITE, 0x44, 0x72}, {537, READ, 0x40}, {538, TICK}
};

static uint64 step(Target *t, size_t index)
{
	uint64 result = 0U;
	uint32 value = steps[index].value;
	uint64 address = BASE + steps[index].offset;
	t->clock = steps[index].clock;
	switch (steps[index].op) {
	case WRITE:
		TEST_CHECK(model->mmio->write(t->uart, address, 4U, value) == 0);
		break;
	case READ:
		TEST_CHECK(model->mmio->read(t->uart, address, 4U, &result) == 0);
		TEST_CHECK(result == value);
		break;
	case INPUT:
		TEST_CHECK(t->input(t->uart, (uint8)value) == 0);
		break;
	case CTS:
		t->flow->set_cts(t->flow->controller, (std_bool)value);
		break;
	case TICK: {
		AthrillDeviceTickResult tick = {ATHRILL_DEVICE_NO_EVENT, TRUE, ATHRILL_DEVICE_TICK_EVERY};
		TEST_CHECK(model->tick(t->uart, t->clock, &tick) == 0);
		TEST_CHECK(tick.contract == ATHRILL_DEVICE_TICK_DEADLINE && tick.can_skip);
		result = tick.next_event_interval;
		break;
	}
	}
	return result;
}

static void compare(const Target *a, const Target *b)
{
	TEST_CHECK(a->irq == b->irq && a->edges == b->edges && a->batches == b->batches);
	TEST_CHECK(a->wakes == b->wakes && a->rts_changes == b->rts_changes);
	TEST_CHECK(a->flow->baud == b->flow->baud && a->flow->rts == b->flow->rts);
	TEST_CHECK(a->sent == b->sent && memcmp(a->output, b->output, a->sent) == 0);
}

int main(void)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			(void)step(&a, i);
		}
		start(&b, TRUE);
		b.clock = a.clock;
		b.irq = a.irq;
		b.edges = a.edges;
		b.batches = a.batches;
		b.wakes = a.wakes;
		b.rts_changes = a.rts_changes;
		b.sent = a.sent;
		memcpy(b.output, a.output, a.sent);
		a.checking = b.checking = TRUE;
		state_check(model->state, a.uart, b.uart);
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			uint64 expected = step(&a, i);
			TEST_CHECK(step(&b, i) == expected);
			compare(&a, &b);
		}
		TEST_CHECK(a.sent == 2U && a.output[0] == 'A' && a.output[1] == 'B' && !a.irq);
		model->destroy(a.uart);
		model->destroy(b.uart);
	}
	return 0;
}
