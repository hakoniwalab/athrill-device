/* SPDX-License-Identifier: MIT */
/* The events run as the model behaves today: the differences are in issues #282 and #318. */
#include "state_check.h"
#include "test_check.h"

#include "net.h"
#include "stm32_uart.c"

#ifdef _WIN32
#define fdopen _fdopen
#endif

enum { CHIP, BUS, TERMINAL, FILE_INPUT, INSTANT };
enum { BASE = 0x40004800, ENABLED = CR1_UE | CR1_RE | CR1_TE };

typedef struct {
	Uart *uart;
	int kind;
	std_bool checking, restoring, active, service, key, appended;
	uint64 clock, stamp;
	sint32 (*send)(void *, uint8);
	sint32 (*debugger)(void *, uint8);
	const AthrillDeviceBusListenerOps *bus;
	char path[sizeof(TEST_TMP_DIR "/uart-state-XXXXXX")];
	const char *text;	/* of the input file, NULL: "f" */
	const char *output;
	const char *link, *address;
	uint64 calls[2 * INPUT_QUEUE_SIZE + 32][5];
	unsigned count;
} Host;

static const AthrillDeviceModelOps *model = &athrill_device_stm32_uart_model;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static void record(Host *h, uint64 op, uint64 a, uint64 b, uint64 c)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count++];
	call[0] = op;
	call[1] = h->clock;
	call[2] = a;
	call[3] = b;
	call[4] = c;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	record(h, 'T', 0, 0, 0);
	return h->clock;
}

static uint64 frequency(void *context)
{
	record(host(context), 'F', 0, 0, 0);
	return 40000000;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static void end_batch(void *context)
{
	record(host(context), 'B', 0, 0, 0);
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	Host *h = host(context);
	record(h, 'A', line.value, h->active, 0);
	return h->active;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	record(host(context), 'I', line.value, high, 0);
	return 0;
}

static sint32 output(void *context, uint32 channel, uint8 byte)
{
	record(host(context), 'C', channel, byte, 0);
	return 0;
}

static std_bool terminal(void *context, uint32 channel, uint64 since, uint8 *byte)
{
	Host *h = host(context);
	record(h, 'K', channel, since, h->key);
	if (!h->key || h->stamp < since || h->stamp > h->clock) {
		return FALSE;
	}
	h->key = FALSE;
	*byte = 'k';
	return TRUE;
}

static sint32 setting(void *context, const char *name, const char **value)
{
	Host *h = host(context);
	if (!strcmp(name, "DEVICE_CONFIG_STM32_CONSOLE_UART")) {
		*value = h->kind >= TERMINAL ? "3" : "0";
	} else if (!strcmp(name, "DEVICE_CONFIG_STM32_UART_TX_DMA")) {
		*value = "1";
	} else if (!strcmp(name, "DEVICE_CONFIG_STM32_UART_TX_INSTANT") && h->kind == INSTANT) {
		*value = "1";
	} else if (!strcmp(name, "DEVICE_CONFIG_STM32_UART_RX_FILE") && h->kind == FILE_INPUT) {
		*value = h->path;
	} else if (!strcmp(name, "DEVICE_CONFIG_STM32_UART_TX_FILE") && h->output) {
		*value = h->output;
	} else if (h->link && !strcmp(name, h->link)) {
		*value = h->address;
	} else {
		return -1;
	}
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)host(context);
	if (strcmp(name, "reg") || index > 1) {
		return -1;
	}
	*value = index ? USART_BLOCK_SIZE : BASE;
	return 0;
}

static sint32 family(void *context, const char *name, const void **data, uint32 *size)
{
	*data = NULL;
	*size = 0;
	return host(context)->kind == BUS && !strcmp(name, "athrill,stm32h7-uart") ? 0 : -1;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)host(context);
	TEST_CHECK(!name && !index);
	line->value = 39;
	return 0;
}

static sint32 receive(void *context, uint8 byte)
{
	record(host(context), 'O', byte, 0, 0);
	return 0;
}

static sint32 child(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceUartPeripheralOps port = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(port), receive
	};
	TEST_CHECK(!index);
	if (host(context)->kind != CHIP) {
		return -1;
	}
	*ops = &port;
	*instance = context;
	return 0;
}

static sint32 listen(void *context, sint32 (*send)(void *, uint8), void *instance)
{
	Host *h = host(context);
	TEST_CHECK(h->uart == instance);
	h->send = send;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*send)(void *, uint8), void *instance)
{
	Host *h = host(context);
	TEST_CHECK(!channel && h->uart == instance);
	h->debugger = send;
	return 0;
}

static sint32 attach_bus(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops,
	void *instance)
{
	Host *h = host(context);
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_SERIAL && instance == h->uart);
	if (h->kind != BUS) {
		return 0;
	}
	h->bus = ops;
	return 1;
}

static void bus_state(void *context, uint32 state)
{
	record(host(context), 'S', state, 0, 0);
}

static uint64 submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	Host *h = host(context);
	const AthrillDeviceBusSerial *line = &frame->as.serial;
	TEST_CHECK(frame->size == 1 && !line->is_break);
	record(h, 'L', from, length, frame->data[0]);
	record(h, 'P', line->baud, line->data_bits, line->parity);
	record(h, 'H', line->stop_half_bits, 0, 0);
	return 1;
}

static void wake(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking || h->kind == FILE_INPUT);
	record(h, 'W', 0, 0, 0);
}

static void write_at(Host *h, uint32 offset, uint32 data)
{
	TEST_CHECK(!model->mmio->write(h->uart, BASE + offset, 4, data));
}

static uint32 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(!model->mmio->read(h->uart, BASE + offset, 4, &value));
	return (uint32)value;
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	Host *h = host(context);
	record(h, name[0], high, 0, 0);
	if (high && h->service && !strcmp(name, "rx")) {
		h->service = FALSE;
		TEST_CHECK(read_at(h, USART_RDR) == 'd');
		write_at(h, USART_TDR, 'A');
		write_at(h, USART_TDR, 'B');
	}
	return 0;
}

static void start(Host *h, int kind, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {.get_u32 = property, .get_property = family};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = frequency, .irq_set = irq, .irq_is_active = active,
		.end_batch = end_batch, .host_value = setting, .console_write = output, .console_read = terminal,
		.restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_uart_peripheral = child,
		.uart_listen = listen, .console_listen = console_listen, .dma_request = dma, .request_tick = wake,
		.bus_connect = attach_bus, .bus_submit = submit, .bus_set_state = bus_state
	};
	AthrillDeviceNode node = {.ops = &node_ops, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	void *instance;
	h->kind = kind;
	h->restoring = restore;
	if (kind == FILE_INPUT) {
		strcpy(h->path, TEST_TMP_DIR "/uart-state-XXXXXX");
		int fd = mkstemp(h->path);
		TEST_CHECK(fd >= 0);
		FILE *file = fdopen(fd, "wb");
		TEST_CHECK(file && fputs(h->text ? h->text : "f", file) >= 0);
		if (h->appended) {
			TEST_CHECK(fputc('g', file) == 'g');
		}
		TEST_CHECK(!fclose(file));
	}
	TEST_CHECK(!model->create(&create, &instance));
	h->uart = instance;
	TEST_CHECK(!model->connect(instance, &connect));
	TEST_CHECK(!model->reset(instance));
	h->count = 0;
}

static void stop(Host *h)
{
	model->destroy(h->uart);
	if (h->kind == FILE_INPUT) {
		TEST_CHECK(!remove(h->path));
	}
}

typedef struct {
	enum { WRITE, READ, TICK, SEND, ARRIVE, HANDLER, SERVICE, KEY, DEBUG, APPEND, FILL } op;
	uint32 arg, value;
	const char *calls;
} Step;

static void step(Host *h, Step s)
{
	Uart *u = h->uart;
	h->count = 0;
	switch (s.op) {
	case WRITE:
		write_at(h, s.arg, s.value);
		break;
	case READ:
		TEST_CHECK(read_at(h, s.arg) == s.value);
		break;
	case TICK: {
		AthrillDeviceTickResult result = {.next_event_interval = ATHRILL_DEVICE_NO_EVENT};
		h->clock = s.arg;
		TEST_CHECK(!model->tick(u, h->clock, &result));
		record(h, 'D', result.next_event_interval, result.contract, result.can_skip);
		break;
	}
	case SEND:
		TEST_CHECK(!h->send(u, (uint8)s.arg));
		break;
	case ARRIVE: {
		uint8 data = (uint8)s.arg;
		AthrillDeviceBusFrame frame = {.data = &data, .size = 1, .as.serial = {100000, 8, s.value, 2, 0}};
		h->bus->received(u, h->clock, &frame);
		break;
	}
	case HANDLER:
		h->active = s.arg;
		break;
	case SERVICE:
		h->service = TRUE;
		break;
	case KEY:
		h->stamp = s.arg;
		h->key = TRUE;
		break;
	case DEBUG:
		TEST_CHECK(!h->debugger(u, (uint8)s.arg));
		break;
	case APPEND: {
		FILE *file = fopen(h->path, "ab");
		TEST_CHECK(file && fputc('g', file) == 'g' && !fclose(file));
		h->appended = TRUE;
		break;
	}
	case FILL:
		for (uint32 i = 0; i < INPUT_QUEUE_SIZE; i++) {
			TEST_CHECK(!h->send(u, (uint8)(i % 255 + 1)));
		}
		TEST_CHECK(h->send(u, 'x') == -1);
		break;
	}
	if (s.calls) {
		for (unsigned i = 0; i < h->count; i++) {
			if (h->calls[i][0] != (uint64)s.calls[i]) {
				fprintf(stderr, "clock %llu, expected %s, got %c at %u\n",
					(unsigned long long)h->clock, s.calls, (int)h->calls[i][0], i);
			}
			TEST_CHECK(h->calls[i][0] == (uint64)s.calls[i]);
		}
		TEST_CHECK(h->count == strlen(s.calls));
	}
}

static void compare(const Host *a, const Host *b)
{
	Uart *u = a->uart;
	Uart *v = b->uart;
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(a->key == b->key && a->service == b->service);
	TEST_CHECK(u->asserted == v->asserted && u->rx_file_poll == v->rx_file_poll);
	TEST_CHECK(u->on_bus || u->rx_next == v->rx_next);
	if (u->console_read) {
		TEST_CHECK(u->rx_terminal_next == v->rx_terminal_next);
		TEST_CHECK(!listening(u) || u->rx_start == v->rx_start);
	}
	TEST_CHECK(u->rx_request == v->rx_request && u->tx_request == v->tx_request);
	TEST_CHECK(u->bus_receiving == v->bus_receiving);
	TEST_CHECK(u->bus_warned == v->bus_warned && u->overrun_warned == v->overrun_warned);
	TEST_CHECK(u->tdr_full == v->tdr_full && (!u->tdr_full || u->tdr == v->tdr));
	TEST_CHECK(u->sending == v->sending && (!u->sending || u->shift_end == v->shift_end));
	TEST_CHECK(u->input_count == v->input_count);
	TEST_CHECK(!u->tdr_full || (u->sending && u->tdr == reg(u, USART_TDR)));
	TEST_CHECK(!u->tc || !u->sending);
	TEST_CHECK((reg(u, USART_CR1) & CR1_UE) || (!u->sending && !u->rxne));
	TEST_CHECK(!u->on_bus || u->input_count + u->rxne <= RX_FIFO_SIZE);
	for (uint32 i = 0; i < u->input_count; i++) {
		TEST_CHECK(u->input[(u->input_head + i) % INPUT_QUEUE_SIZE] ==
			v->input[(v->input_head + i) % INPUT_QUEUE_SIZE]);
	}
	/* Reading RDR consumes a byte. Compare its latch without advancing either UART. */
	TEST_CHECK(u->rdr == v->rdr);
	for (uint32 offset = 0; offset < USART_REGS_SIZE; offset += 4) {
		if (offset != USART_RDR) {
			TEST_CHECK(read_register(u, offset) == read_register(v, offset));
		}
	}
	if (u->rx_file) {
		TEST_CHECK(ftell(u->rx_file) == ftell(v->rx_file));
	}
}

static void restore(Host *a, Host *b)
{
	b->appended = a->appended;
	start(b, a->kind, TRUE);
	b->clock = a->clock;
	b->active = a->active;
	b->service = a->service;
	b->key = a->key;
	b->stamp = a->stamp;
	a->count = 0;
	a->checking = b->checking = TRUE;
	state_check(model->state, a->uart, b->uart);
	a->checking = b->checking = FALSE;
	b->restoring = FALSE;
	b->count = 0;
	TEST_CHECK(b->uart->input_head == 0);
	compare(a, b);
}

static void run(int kind, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, kind, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b);
		}
		stop(&a);
		stop(&b);
	}
}

static const Step chip[] = {
	{READ, USART_ISR, ISR_TXE | ISR_TC},
	{WRITE, USART_BRR, 100}, {WRITE, USART_GTPR, 0x1234}, {WRITE, USART_RTOR, 0x5678},
	{WRITE, USART_CR2, 0x80000000}, {WRITE, USART_CR1, CR1_UE | CR1_TE},
	{SEND, 'x'}, {WRITE, USART_CR1, CR1_RE | CR1_TE}, {SEND, 'y'}, {SEND, 'z'},
	{READ, USART_ISR, ISR_TEACK | ISR_REACK | ISR_TXE | ISR_TC},
	{WRITE, USART_CR1, ENABLED | CR1_RXNEIE | CR1_TCIE | CR1_TXEIE},
	{TICK, 0}, {WRITE, USART_CR3, CR3_DMAT | CR3_DMAR},
	{HANDLER, TRUE}, {TICK, 1, 0, "AD"},
	{HANDLER, FALSE}, {TICK, 2, 0, "AID"},
	{READ, USART_RDR, 'x'}, {WRITE, USART_TDR, 'a', "TOW"}, {WRITE, USART_TDR, 'b'},
	{TICK, 2000}, {READ, USART_TDR, 'b'}, {TICK, 4002}, {READ, USART_RDR, 'y'},
	{TICK, 8002}, {READ, USART_ISR, ISR_TEACK | ISR_REACK | ISR_RXNE | ISR_TC | ISR_TXE},
	{WRITE, USART_ICR, ICR_TCCF}, {WRITE, USART_CR1, CR1_UE | CR1_RE, "TtW"},
	{READ, USART_ISR, ISR_REACK | ISR_TXE | ISR_RXNE}, {READ, USART_RDR, 'z'},
	{WRITE, USART_CR1, ENABLED}, {WRITE, USART_TDR, 'c'}, {WRITE, USART_TDR, 'd'},
	{SEND, 'w'}, {TICK, 9000}, {WRITE, USART_CR1, 0}, {READ, USART_TDR, 'd'},
	{READ, USART_RDR, 'z'}, {WRITE, USART_CR1, ENABLED}, {TICK, 12002},
	{READ, USART_RDR, 'w'}, {TICK, 16002}
};

static const Step nested[] = {
	{WRITE, USART_BRR, 100}, {WRITE, USART_CR1, ENABLED}, {SEND, 'd'}, {TICK, 0},
	{SERVICE}, {WRITE, USART_CR3, CR3_DMAR | CR3_DMAT, "TrBTtrWTOWTtWW"},
	{TICK, 1, 0, "D"}, {TICK, 4000, 0, "OtD"}, {TICK, 8000}
};

static const Step ring[] = {
	{WRITE, USART_BRR, 100}, {WRITE, USART_CR1, ENABLED}, {SEND, 'x'}, {TICK, 0},
	{FILL}, {READ, USART_RDR, 'x'}, {TICK, 4000}, {READ, USART_RDR, 1}, {SEND, 'y'},
	{TICK, 8000}, {READ, USART_RDR, 2}
};

static const Step bus[] = {
	{WRITE, USART_BRR, 100}, {WRITE, 0x2c, 1}, {READ, 0x2c, 0},
	{WRITE, USART_CR1, ENABLED | CR1_FIFOEN | CR1_RXNEIE | (1U << 30) | (1U << 31)},
	{WRITE, USART_CR3, CR3_DMAR | CR3_DMAT | CR3_EIE | (1U << 23) | (1U << 28)},
	{WRITE, USART_TDR, 0x181}, {READ, USART_TDR, 0x81},
	{WRITE, USART_TDR, 'B'}, {WRITE, USART_TDR, 'C'}, {WRITE, USART_RQR, 16},
	{ARRIVE, 'a', 1}, {ARRIVE, 1}, {ARRIVE, 2}, {ARRIVE, 3}, {ARRIVE, 4}, {ARRIVE, 5},
	{ARRIVE, 6}, {ARRIVE, 7}, {ARRIVE, 8}, {ARRIVE, 9}, {ARRIVE, 10}, {ARRIVE, 11},
	{ARRIVE, 12}, {ARRIVE, 13}, {ARRIVE, 14}, {ARRIVE, 15}, {ARRIVE, 16}, {ARRIVE, 17},
	{TICK, 1}, {READ, USART_ISR, ISR_TEACK | ISR_REACK | ISR_RXNE | ISR_ORE},
	{READ, USART_TDR, 'C'},
	{WRITE, USART_CR1, ENABLED | CR1_FIFOEN | (1U << 30) | (1U << 31)},
	{WRITE, USART_CR3, (1U << 23) | (1U << 28)}, {TICK, 2, 0, "D"},
	{WRITE, USART_ICR, ICR_ORECF}, {ARRIVE, 'a', 1}, {ARRIVE, 18}, {TICK, 4000},
	{READ, USART_RDR, 1}, {READ, USART_RDR, 2}, {TICK, 8000}, {WRITE, USART_RQR, RQR_RXFRQ},
	{WRITE, USART_CR1, CR1_UE}, {WRITE, USART_CR1, ENABLED | CR1_FIFOEN},
	{WRITE, USART_CR3, CR3_OVRDIS}, {ARRIVE, 19}, {ARRIVE, 20}, {READ, USART_RDR, 19},
	{READ, USART_RDR, 20}, {WRITE, USART_CR1, 0}
};

static const Step console[] = {
	{WRITE, USART_BRR, 100}, {TICK, 6000}, {KEY, 5999}, {WRITE, USART_CR1, ENABLED | (1U << 4)},
	{TICK, 6000}, {KEY, 6000}, {TICK, 6000}, {READ, USART_RDR, 'k'},
	{KEY, 6000}, {TICK, 9999}, {TICK, 10000}, {READ, USART_RDR, 'k'},
	{DEBUG, 'a'}, {DEBUG, 'b'}, {TICK, 20000}, {READ, USART_RDR, 'a'}, {READ, USART_RDR, 'b'},
	{KEY, 20000}, {TICK, 20000, 0, "D"},
	{WRITE, USART_CR1, CR1_UE}, {TICK, 25000}, {WRITE, USART_CR1, ENABLED},
	{TICK, 25000}, {READ, USART_ISR, ISR_TEACK | ISR_REACK | ISR_TC | ISR_TXE}
};

static const Step file[] = {
	{WRITE, USART_BRR, 100}, {WRITE, USART_CR1, ENABLED}, {TICK, 10000},
	{READ, USART_RDR, 'f'}, {TICK, 10000}, {APPEND}, {WRITE, USART_CR1, CR1_UE},
	{TICK, 11000}, {WRITE, USART_CR1, ENABLED}, {TICK, 1009999},
	{TICK, 1010000}, {READ, USART_RDR, 'g'}
};

static const Step instant[] = {
	{WRITE, USART_BRR, 100}, {WRITE, USART_CR1, ENABLED | CR1_TCIE}, {WRITE, USART_TDR, 'a'},
	{TICK, 0}, {WRITE, USART_TDR, 'b'}, {TICK, 1}, {READ, USART_ISR, ISR_TEACK | ISR_REACK | ISR_TC | ISR_TXE}
};

static void note_refusal(void *context, const char *reason)
{
	TEST_CHECK(!strncmp(reason, "DEVICE_CONFIG_STM32_UART_RX_FILE: ", 34));
	((StateBuffer *)context)->refused = 1;
}

static void queue_limits(void)
{
	Host a = {0}, b = {0};
	start(&a, CHIP, FALSE);
	start(&b, CHIP, TRUE);
	step(&a, (Step){WRITE, USART_CR1, ENABLED});
	step(&a, (Step){SEND, 'x'});
	step(&a, (Step){TICK, 0});
	step(&a, (Step){FILL});
	TEST_CHECK(a.uart->input_head == 1);
	a.checking = b.checking = TRUE;
	state_check(model->state, a.uart, b.uart);
	TEST_CHECK(b.uart->input_head == 0);
	TEST_CHECK(b.uart->input[0] == 1 && b.uart->input[INPUT_QUEUE_SIZE - 1] == 4);
	/* A second load must also start at slot zero after the receiver has popped a byte. */
	a.checking = b.checking = FALSE;
	step(&b, (Step){READ, USART_RDR, 'x'});
	step(&b, (Step){TICK, 40});
	TEST_CHECK(b.uart->input_head == 1);
	a.checking = b.checking = TRUE;
	state_check(model->state, a.uart, b.uart);
	TEST_CHECK(b.uart->input_head == 0);

	StateBuffer buffer = {0};
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);
	model->state->fields(a.uart, &io);
	/* The four bytes before the queue give its length, little endian. */
	size_t pos = 6 * 4 + 3 + 8 + 4;
	TEST_CHECK(buffer.size == pos + 4 + INPUT_QUEUE_SIZE + 6 * 8 + 4 + 2);
	TEST_CHECK(buffer.data[pos] == 0 && buffer.data[pos + 1] == 4);
	buffer.data[pos] = 1;
	buffer.expect_refusal = 1;
	io = state_io(&buffer, ATHRILL_STATE_CHECK);
	io.refuse = note_refusal;	/* the values after it are read from the wrong place */
	model->state->fields(b.uart, &io);
	TEST_CHECK(buffer.refused);
	free(buffer.data);
	stop(&a);
	stop(&b);
}

static void unused_values(void)
{
	Host a = {0}, b = {0};
	start(&a, CHIP, FALSE);
	start(&b, CHIP, TRUE);
	/* These values have no consumer in this configuration. */
	a.uart->shift_end = 17;
	a.uart->rx_terminal_next = 18;
	a.uart->rx_start = 19;
	a.uart->rx_file_poll = 20;
	a.uart->bus_warned = TRUE;
	a.uart->overrun_warned = TRUE;
	a.uart->input[0] = 'x';
	a.checking = b.checking = TRUE;
	state_check(model->state, a.uart, b.uart);
	TEST_CHECK(!b.uart->shift_end && !b.uart->rx_terminal_next && !b.uart->rx_start);
	TEST_CHECK(!b.uart->rx_file_poll && !b.uart->bus_warned && !b.uart->overrun_warned);
	TEST_CHECK(!b.uart->input[0]);
	stop(&a);
	stop(&b);
}

static long size_of(const char *path)
{
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file && !fseek(file, 0, SEEK_END));
	long size = ftell(file);
	TEST_CHECK(!fclose(file));
	return size;
}

/* What was read of the input file stays, what comes later can differ. */
static void input_file(void)
{
	static const struct { const char *text; int kind; std_bool refused; uint8 next; } cases[] = {
		{"ab", FILE_INPUT, FALSE, 0}, {"abc", FILE_INPUT, FALSE, 'c'}, {"abxyz", FILE_INPUT, FALSE, 'x'},
		{"xbc", FILE_INPUT, TRUE, 0}, {"axc", FILE_INPUT, TRUE, 0}, {"a", FILE_INPUT, TRUE, 0},
		{"", FILE_INPUT, TRUE, 0}, {NULL, TERMINAL, TRUE, 0}
	};
	Host a = {.text = "abc"}, none = {0}, later = {.text = "n"};
	start(&a, FILE_INPUT, FALSE);
	step(&a, (Step){WRITE, USART_BRR, 100});
	step(&a, (Step){WRITE, USART_CR1, ENABLED});
	step(&a, (Step){TICK, 10000});
	step(&a, (Step){READ, USART_RDR, 'a'});
	step(&a, (Step){TICK, 20000});
	TEST_CHECK(ftell(a.uart->rx_file) == 2);
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		Host b = {.text = cases[i].text};
		StateBuffer buffer = {0};
		start(&b, cases[i].kind, TRUE);
		AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);
		model->state->fields(a.uart, &io);
		TEST_CHECK(ftell(a.uart->rx_file) == 2);
		io = state_io(&buffer, ATHRILL_STATE_CHECK);
		io.refuse = note_refusal;
		model->state->fields(b.uart, &io);
		TEST_CHECK(buffer.refused == cases[i].refused);
		free(buffer.data);
		if (!cases[i].refused) {
			state_check(model->state, a.uart, b.uart);
			b.restoring = FALSE;
			step(&b, (Step){READ, USART_RDR, 'b'});
			step(&b, (Step){TICK, 30000});
			TEST_CHECK(b.uart->rxne == (cases[i].next != 0));
			if (cases[i].next) {
				step(&b, (Step){READ, USART_RDR, cases[i].next});
			}
		}
		stop(&b);
	}
	stop(&a);

	/* A run without a file, and one after it: a tick is asked for, as the last one did not know of input. */
	start(&none, TERMINAL, FALSE);
	start(&later, FILE_INPUT, TRUE);
	state_check(model->state, none.uart, later.uart);
	TEST_CHECK(later.count == 1 && later.calls[0][0] == 'W');
	stop(&none);
	stop(&later);
}

/* A restore that may still be refused leaves an earlier output file alone. */
static void output_file(void)
{
	Host a = {0}, b = {0};
	char path[] = TEST_TMP_DIR "/uart-state-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0);
	FILE *file = fdopen(fd, "wb");
	TEST_CHECK(file && fputs("old", file) >= 0 && !fclose(file));
	b.output = path;
	start(&a, TERMINAL, FALSE);
	start(&b, TERMINAL, TRUE);
	TEST_CHECK(size_of(path) == 3);
	a.checking = b.checking = TRUE;
	state_check(model->state, a.uart, b.uart);
	a.checking = b.checking = FALSE;
	TEST_CHECK(size_of(path) == 0);
	step(&b, (Step){WRITE, USART_CR1, ENABLED});
	step(&b, (Step){WRITE, USART_TDR, 'n'});
	stop(&a);
	stop(&b);
	TEST_CHECK(size_of(path) == 1 && !remove(path));
}

static void outside(void *context, const char *kind, const char *need)
{
	TEST_CHECK(!strncmp(need, "DEVICE_CONFIG_STM32_UART3_", 26));
	strcpy(context, kind);
}

static const char *told(Host *h)
{
	static char kind[32];
	AthrillStateIo io = {.mode = ATHRILL_STATE_ASK, .context = kind, .outside = outside};
	kind[0] = 0;
	model->state->ask(h->uart, &io);
	return kind;
}

/* A host link opens anew after the load. Bytes that wait in the old one are lost, and the ask tells of the link. */
static void links(void)
{
	char address[32];
	NetAddr addr = {NET_LOOPBACK, 0};
	NetSocket peer;
	uint8 byte = 0;
	TEST_CHECK(net_init() == NET_OK);
	TEST_CHECK(net_udp_open(&addr, &peer) == NET_OK);
	snprintf(address, sizeof(address), "127.0.0.1@%u", addr.port);
	Host a = {.link = "DEVICE_CONFIG_STM32_UART3_UDP_PEER_1", .address = address}, b = a;
	start(&a, CHIP, FALSE);
	step(&a, (Step){WRITE, USART_CR1, ENABLED});
	step(&a, (Step){WRITE, USART_TDR, 'x'});
	start(&b, CHIP, TRUE);
	TEST_CHECK(a.uart->udp && !b.uart->udp && !strcmp(told(&a), "UART over UDP") && !*told(&b));
	state_check(model->state, a.uart, b.uart);
	TEST_CHECK(b.uart->udp && !strcmp(told(&b), "UART over UDP"));
	stm32_uart_udp_transmit(b.uart->udp, 'n');
	stm32_uart_udp_poll(b.uart->udp, chip_send, b.uart, 1, 1);
	stm32_uart_udp_poll(b.uart->udp, chip_send, b.uart, 2, 1);
	/* The peer hears only what was sent after the restore. */
	TEST_CHECK(net_wait_readable(peer, 2000) == 1 && net_recvfrom(peer, &byte, 1, NULL, NULL) == 1 && byte == 'n');
	stop(&a);
	stop(&b);
	net_close(&peer);

	addr.port = 0;
	TEST_CHECK(net_tcp_listen(&addr, 1, &peer) == NET_OK);
	net_close(&peer);
	snprintf(address, sizeof(address), "%u", addr.port);
	a = (Host){0};
	b = (Host){.link = "DEVICE_CONFIG_STM32_UART3_TCP_PORT", .address = address};
	start(&a, CHIP, FALSE);
	start(&b, CHIP, TRUE);
	TEST_CHECK(!b.uart->tcp && !*told(&a));
	state_check(model->state, a.uart, b.uart);
	TEST_CHECK(b.uart->tcp && !strcmp(told(&b), "UART over TCP"));
	stop(&a);
	stop(&b);
}

int main(void)
{
	run(CHIP, chip, sizeof(chip) / sizeof(chip[0]));
	run(CHIP, nested, sizeof(nested) / sizeof(nested[0]));
	run(CHIP, ring, sizeof(ring) / sizeof(ring[0]));
	run(BUS, bus, sizeof(bus) / sizeof(bus[0]));
	run(TERMINAL, console, sizeof(console) / sizeof(console[0]));
	run(FILE_INPUT, file, sizeof(file) / sizeof(file[0]));
	run(INSTANT, instant, sizeof(instant) / sizeof(instant[0]));
	queue_limits();
	unused_values();
	input_file();
	output_file();
	links();
	return 0;
}
