/* SPDX-License-Identifier: MIT */
#include "serial_state.h"
#include "uart_16550.h"

typedef struct {
	Target target;
	AthrillDeviceNode node;
	UartFlow *flow;
	sint32 (*input)(void *, uint8);
	void *receiver;
	std_bool console;
	unsigned pending;
} Wire;

static const AthrillDeviceModelOps *model = &athrill_device_am1808_uart_model;

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)data;
	(void)size;
	Wire *w = context;
	return strcmp(name, "dmas") && (!w->console || strcmp(name, "athrill,console"));
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(!index);
	*address = 0;
	*size = 0x1000;
	return 0;
}

static sint32 get_clock(void *context, uint32 index, uint64 *hz)
{
	TEST_CHECK(!index);
	*hz = frequency(context);
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && !index);
	line->value = 3;
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	TEST_CHECK(line.value == 3);
	record(target(context), 'I', level);
	return 0;
}

static sint32 dma(void *context, const char *name, std_bool level)
{
	record(target(context), name[0], level);
	return 0;
}

static void bind(void *context, UartFlow *flow)
{
	Wire *w = context;
	w->flow = flow;
}

static void rts(void *context)
{
	Wire *w = context;
	record(target(context), 'R', w->flow->rts);
}

static sint32 receive(void *context, uint8 byte)
{
	record(target(context), 'B', byte);
	return 0;
}

static AthrillDeviceUartLine line_state(void *context)
{
	Wire *w = context;
	return (AthrillDeviceUartLine){w->flow->baud, FALSE};
}

static sint32 peripheral(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const AthrillDeviceUartLineOps port = {
		{{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(port), receive}, bind, rts}, line_state
	};
	if (index != 0) {
		return -1;
	}
	*ops = &port.flow.uart;
	*child = context;
	return 0;
}

static sint32 listen(void *context, sint32 (*input)(void *, uint8), void *receiver)
{
	Wire *w = context;
	w->input = input;
	w->receiver = receiver;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*input)(void *, uint8), void *receiver)
{
	TEST_CHECK(!channel);
	return listen(context, input, receiver);
}

static sint32 console_write(void *context, uint32 channel, uint8 byte)
{
	TEST_CHECK(!channel);
	record(target(context), 'C', byte);
	return 0;
}

static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *data)
{
	Wire *w = context;
	TEST_CHECK(!channel && since == 10);
	record(target(context), 'c', w->pending);
	if (!w->pending) {
		return FALSE;
	}
	*data = w->pending--;
	return TRUE;
}

static void open_uart(Wire *w, std_bool console, std_bool restoring_now)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq, .restoring = restoring,
		.console_write = console_write, .console_read = console_read
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_interrupt = interrupt, .get_fixed_clock = get_clock, .get_uart_peripheral = peripheral,
		.uart_listen = listen, .console_listen = console_listen, .dma_request = dma, .request_tick = wake
	};
	static const AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_property = property, .get_reg = reg};
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w};
	w->target.restoring = restoring_now;
	w->console = console;
	w->pending = 2;
	start(&w->target, model, &ops, &w->node, &resources);
	TEST_CHECK(model->reset(w->target.chip) == 0);
}

typedef struct {
	uint64 clock;
	enum { WRITE, READ, INPUT, CTS, TICK } op;
	unsigned offset, value;
} Step;

static const Step fifo[] = {
	{0, WRITE, 0xc, 0x83}, {0, WRITE, 0, 2}, {0, WRITE, 4, 0}, {0, WRITE, 0xc, 3},
	{0, WRITE, 0x34, 1}, {0, WRITE, 0x1c, 0x77}, {0, WRITE, 8, 0x49},
	{0, WRITE, 0x30, 0x6001}, {0, WRITE, 0x10, 0x22}, {0, CTS, 0, 1},
	{0, WRITE, 0, 'A'}, {1, WRITE, 0, 'B'}, {2, WRITE, 0, 'C'}, {3, CTS, 0, 0},
	{10, INPUT, 0, 'x'}, {20, INPUT, 0, 'y'}, {30, TICK, 0, 230},
	{260, TICK, 0, 904}, {270, CTS, 0, 1}, {530, TICK, 0, 260}, {790, TICK, 0, 374},
	{1164, TICK, 0, 0}, {1165, WRITE, 4, 1}, {1166, READ, 8, 0xcc},
	{1167, INPUT, 0, 'z'}, {1168, INPUT, 0, 'w'}, {1169, READ, 8, 0xc4},
	{1170, READ, 0, 'x'}, {1171, READ, 0, 'y'}, {1172, READ, 0, 'z'}, {1173, READ, 0, 'w'},
	{1174, READ, 0x1c, 0x77}, {1175, WRITE, 0x10, 0x12}, {1176, WRITE, 0, 0x55},
	{1177, WRITE, 0, 0x66}, {1436, TICK, 0, 260}, {1696, TICK, 0, 1144},
	{1697, READ, 0, 0x55}, {1698, READ, 0, 0x66}, {1699, READ, 0x18, 0x10},
	{1700, WRITE, 8, 0}, {1701, INPUT, 1, 0}, {1702, WRITE, 0, 0x22},
	{1962, TICK, 0, 0}, {1962, WRITE, 0, 0x33}, {2222, TICK, 0, 0},
	{2223, READ, 0x14, 0x63}, {2224, READ, 0, 0x22}
};

static const Step console[] = {
	{0, WRITE, 0x20, 1}, {0, WRITE, 0xc, 3}, {0, WRITE, 8, 0x81},
	{10, WRITE, 0x30, 0x6000}, {10, WRITE, 0, 'X'}, {10, TICK, 0, 160},
	{169, TICK, 0, 1}, {170, TICK, 0, 160}, {171, READ, 0, 2},
	{330, TICK, 0, 545}, {331, READ, 0, 1}, {332, TICK, 0, 0}
};

static void step(Wire *w, Step s)
{
	Target *t = &w->target;
	t->clock = s.clock;
	uint64 result;
	switch (s.op) {
	case WRITE:
		TEST_CHECK(model->mmio->write(t->chip, s.offset, 4, s.value) == 0);
		break;
	case READ:
		TEST_CHECK(model->mmio->read(t->chip, s.offset, 4, &result) == 0);
		if (result != s.value) {
			fprintf(stderr, "clock %llu register %x gave %llx\n", (unsigned long long)t->clock,
				s.offset, (unsigned long long)result);
		}
		TEST_CHECK(result == s.value);
		break;
	case INPUT:
		TEST_CHECK(w->input(w->receiver, s.value) == (s.offset ? -1 : 0));
		break;
	case CTS:
		w->flow->set_cts(w->flow->controller, s.value);
		break;
	case TICK:
		result = tick_at(model, t);
		if (result != (s.value ? s.value : ATHRILL_DEVICE_NO_EVENT)) {
			fprintf(stderr, "clock %llu, next interval %llu\n", (unsigned long long)t->clock, (unsigned long long)result);
		}
		TEST_CHECK(result == (s.value ? s.value : ATHRILL_DEVICE_NO_EVENT));
		break;
	}
}

static const Uart16550 *uart_of(const Wire *w)
{
	return (const Uart16550 *)((const char *)w->flow->controller - offsetof(Uart16550, line));
}

static void compare(const Wire *a, const Wire *b)
{
	compare_calls(&a->target, &b->target);
	const Uart16550 *u = uart_of(a), *v = uart_of(b);
	TEST_CHECK(u->line.flow.baud == v->line.flow.baud && u->line.flow.rts == v->line.flow.rts);
	TEST_CHECK(u->rx_enabled == v->rx_enabled && u->tx_enabled == v->tx_enabled);
	TEST_CHECK(u->oversampling == v->oversampling && u->divisor == v->divisor);
	TEST_CHECK((u->line.causes != 0U) == (v->line.causes != 0U) && u->empty_interrupt == v->empty_interrupt);
	TEST_CHECK(u->shift == v->shift && u->tx.sending == v->tx.sending && u->rx.waiting == v->rx.waiting);
	TEST_CHECK(!u->tx.sending || u->tx.ends_at == v->tx.ends_at);
	TEST_CHECK(!u->rx.waiting || u->rx.timeout_at == v->rx.timeout_at);
	TEST_CHECK(u->line.since == v->line.since && u->line.next_character == v->line.next_character && a->pending == b->pending);
	TEST_CHECK(u->rx.count == v->rx.count && u->tx.count == v->tx.count);
	for (unsigned i = 0; i < u->rx.count; i++) {
		TEST_CHECK(u->rx.characters[(u->rx.head + i) % UART_16550_RX_CAPACITY] == v->rx.characters[(v->rx.head + i) % UART_16550_RX_CAPACITY]);
	}
	for (unsigned i = 0; i < u->tx.count; i++) {
		TEST_CHECK(u->tx.characters[(u->tx.head + i) % UART_16550_TX_CAPACITY] == v->tx.characters[(v->tx.head + i) % UART_16550_TX_CAPACITY]);
	}
}

static void run(const Step *steps, unsigned count, std_bool is_console)
{
	for (unsigned cut = 0; cut <= count; cut++) {
		Wire a = {0}, b = {0};
		open_uart(&a, is_console, FALSE);
		for (unsigned i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		open_uart(&b, is_console, TRUE);
		b.pending = a.pending;
		restore(model, &a.target, &b.target);
		compare(&a, &b);
		for (unsigned i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b);
		}
		model->destroy(a.target.chip);
		model->destroy(b.target.chip);
	}
}

int main(void)
{
	run(fifo, sizeof(fifo) / sizeof(fifo[0]), FALSE);
	run(console, sizeof(console) / sizeof(console[0]), TRUE);
	return 0;
}
