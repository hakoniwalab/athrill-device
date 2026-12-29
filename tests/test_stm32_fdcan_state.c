/* SPDX-License-Identifier: MIT */
/* The steps run as the model behaves today: the differences are in issue #323. */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	BASE = 0x4000a000, RAM = 0x4000ac00, RAM_BYTES = 0x2800,
	DBTP = 0xc, TEST = 0x10, CCCR = 0x18, NBTP = 0x1c, TSCC = 0x20, TSCV = 0x24,
	ECR = 0x40, PSR = 0x44, IR = 0x50, IE = 0x54, ILS = 0x58, ILE = 0x5c,
	GFC = 0x80, SIDFC = 0x84, XIDFC = 0x88, XIDAM = 0x90, HPMS = 0x94, NDAT1 = 0x98, NDAT2 = 0x9c,
	RXF0C = 0xa0, RXF0S = 0xa4, RXF0A = 0xa8, RXBC = 0xac, RXF1C = 0xb0, RXF1S = 0xb4,
	RXF1A = 0xb8, RXESC = 0xbc, TXBC = 0xc0, TXFQS = 0xc4, TXESC = 0xc8, TXBRP = 0xcc,
	TXBAR = 0xd0, TXBCR = 0xd4, TXBTO = 0xd8, TXBCF = 0xdc, TXBTIE = 0xe0, TXBCIE = 0xe4,
	TXEFC = 0xf0, TXEFS = 0xf4, TXEFA = 0xf8,
	INIT = 1, CCE = 2, CSR = 16, MON = 32, DAR = 64, TESTM = 128, FD = 0x300, TXP = 0x4000,
	FIFO0 = 0x400, FIFO1 = 0x800, BUFFERS = 0xc00, EVENTS = 0x1800, TX = 0x1a00,
	EFC = 0x800000, FAST = 0x300000, SYNC = 176, WRAP = 1048576
};

#define ID(n) ((uint32)(n) << 18)
#define START ATHRILL_DEVICE_BUS_STARTED
#define LOST ATHRILL_DEVICE_BUS_ARBITRATION_LOST
#define SENT ATHRILL_DEVICE_BUS_SENT
#define MISS ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED
#define CANCELLED ATHRILL_DEVICE_BUS_CANCELLED
#define NONE ATHRILL_DEVICE_NO_EVENT

static const AthrillDeviceModelOps *model = &athrill_device_stm32_fdcan_model;

typedef struct {
	uint64 clock, next;
	uint32 ram[RAM_BYTES / 4], fail_at, bus_state, active;
} World;

typedef struct {
	uint64 clock, arg, value, request;
	uint32 id, size, length;
	uint8 extended, remote, fd, fast, single, data[64];
	char op;
} Call;

typedef struct {
	void *instance;
	const AthrillDeviceBusListenerOps *listener;
	std_bool checking, restoring, connected;
	World world;
	Call calls[640];
	unsigned count;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static Call *record(Host *h, char op, uint64 arg, uint64 value)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	Call *call = &h->calls[h->count++];
	memset(call, 0, sizeof(*call));
	call->op = op;
	call->clock = h->world.clock;
	call->arg = arg;
	call->value = value;
	return call;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static uint64 frequency(void *context)
{
	(void)host(context);
	return 16000000;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	record(h, 'T', 0, 0);
	return h->world.clock;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	record(host(context), 'I', line.value, high);
	return 0;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	Host *h = host(context);
	std_bool level = (h->world.active >> line.value) & 1U;
	record(h, 'A', line.value, level);
	return level;
}

static sint32 read_ram(void *context, uint64 address, void *data, uint32 size)
{
	Host *h = host(context);
	TEST_CHECK(size == 4 && address >= RAM && address < RAM + RAM_BYTES);
	uint32 at = (uint32)(address - RAM);
	uint32 word = h->world.ram[at / 4];
	record(h, 'R', address, word);
	if (at == h->world.fail_at) {
		return -1;
	}
	memcpy(data, &word, size);
	return 0;
}

static sint32 write_ram(void *context, uint64 address, const void *data, uint32 size)
{
	Host *h = host(context);
	TEST_CHECK(size == 4 && address >= RAM && address < RAM + RAM_BYTES);
	uint32 at = (uint32)(address - RAM);
	uint32 word;
	memcpy(&word, data, size);
	record(h, 'W', address, word);
	if (at == h->world.fail_at) {
		return -1;
	}
	h->world.ram[at / 4] = word;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "message-ram-reg") && index == 0);
	*value = RAM;
	return 0;
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)host(context);
	TEST_CHECK(index == 0);
	*address = BASE;
	*size = 0x400;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)host(context);
	TEST_CHECK(index < 2 && !strcmp(name, index ? "int1" : "int0"));
	line->value = index;
	return 0;
}

static sint32 clock_hz(void *context, uint32 index, uint64 *hz)
{
	TEST_CHECK(index == 0);
	*hz = frequency(context);
	return 0;
}

static void wake(void *context)
{
	record(host(context), 'K', 0, 0);
}

static sint32 connect_bus(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener,
	void *instance)
{
	Host *h = host(context);
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_CAN && instance == h->instance);
	h->listener = listener;
	return h->connected;
}

static uint64 submit(void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	Host *h = host(context);
	const AthrillDeviceBusCan *can = &frame->as.can;
	Call *call = record(h, 'S', from, clocks);
	TEST_CHECK(h->connected && frame->size <= sizeof(call->data));
	call->request = h->world.next++;
	call->id = can->id;
	call->size = frame->size;
	call->length = can->length;
	call->extended = can->extended;
	call->remote = can->remote;
	call->fd = can->fd;
	call->fast = can->bit_rate_switch;
	call->single = can->single_shot;
	memcpy(call->data, frame->data, frame->size);
	return call->request;
}

static void cancel(void *context, uint64 request)
{
	record(host(context), 'C', request, 0);
}

static void bus_state(void *context, uint32 state)
{
	Host *h = host(context);
	record(h, 'B', state, 0);
	h->world.bus_state = state;
}

static void start(Host *h, std_bool connected, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_u32 = property, .get_reg = reg
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .restoring = restoring,
		.time_frequency_hz = frequency, .time_now = now, .irq_set = irq, .irq_is_active = active,
		.memory_read = read_ram, .memory_write = write_ram
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_fixed_clock = clock_hz,
		.request_tick = wake, .bus_connect = connect_bus, .bus_submit = submit, .bus_cancel = cancel,
		.bus_set_state = bus_state
	};
	AthrillDeviceNode node = {.path = "/can", .ops = &node_ops, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->restoring = restore;
	h->connected = connected;
	h->world.fail_at = UINT32_MAX;
	TEST_CHECK(model->create(&create, &h->instance) == 0);
	TEST_CHECK(model->connect(h->instance, &connect) == 0);
	TEST_CHECK(model->reset(h->instance) == 0 && !h->count);
}

static void restore(Host *a, Host *b)
{
	start(b, a->connected, TRUE);
	b->world = a->world;
	a->checking = b->checking = TRUE;
	state_check(model->state, a->instance, b->instance);
	a->checking = b->checking = b->restoring = FALSE;
}

static void save(Host *h, StateBuffer *buffer)
{
	AthrillStateIo io = state_io(buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h->instance, &io);
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(!memcmp(a->world.ram, b->world.ram, sizeof(a->world.ram)));
	TEST_CHECK(a->world.next == b->world.next && a->world.bus_state == b->world.bus_state);
	StateBuffer first = {0}, second = {0};
	a->checking = b->checking = TRUE;
	save(a, &first);
	save(b, &second);
	a->checking = b->checking = FALSE;
	TEST_CHECK(first.size == second.size && !memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

static uint32 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(h->instance, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static void write_at(Host *h, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(h->instance, BASE + offset, 4, value) == 0);
}

typedef struct {
	enum { WRITE, READ, TIME, TICK, PUT, RX, ANSWER, ACTIVE, FAIL, RESET, WORD, FILL } op;
	uint32 arg;
	uint64 value;
} Step;

#define W(r, v) {WRITE, r, v}
#define R(r, v) {READ, r, v}
#define AT(t) {TIME, 0, t}
#define T(n) {TICK, ATHRILL_DEVICE_TICK_DEADLINE, n}
#define EVERY(n) {TICK, ATHRILL_DEVICE_TICK_EVERY, n}
#define RAM_WORD(at, v) {PUT, at, v}
#define CHECK_WORD(at, v) {WORD, at, v}
#define RECEIVE(id) {RX, id, 8}
#define RECEIVE_FD(id) {RX, id, 64}
#define REPLY(n, event) {ANSWER, event, n}
#define OPEN W(CCCR, INIT | CCE), W(NBTP, 0xa03)
#define GO(mode) W(CCCR, INIT | CCE | (mode)), W(CCCR, mode), AT(SYNC), T(NONE)

static void receive(Host *h, uint32 id, uint32 size)
{
	uint8 data[64];
	for (uint32 i = 0; i < sizeof(data); i++) {
		data[i] = (uint8)(i + 1);
	}
	AthrillDeviceBusFrame frame = {
		.data = data, .size = size,
		.as.can = {.id = id, .fd = size > 8, .bit_rate_switch = size > 8}
	};
	h->listener->received(h->instance, h->world.clock, &frame);
}

static uint64 step(Host *h, Step s)
{
	h->count = 0;
	switch (s.op) {
	case WRITE:
		write_at(h, s.arg, (uint32)s.value);
		break;
	case READ: {
		uint32 value = read_at(h, s.arg);
		if (value != s.value) {
			fprintf(stderr, "Clock %llu register %x expected %llx, got %x\n",
				(unsigned long long)h->world.clock, s.arg, (unsigned long long)s.value, value);
		}
		TEST_CHECK(value == s.value);
		break;
	}
	case TIME:
		h->world.clock = s.value;
		break;
	case TICK: {
		AthrillDeviceTickResult result = {.next_event_interval = NONE, .can_skip = TRUE};
		TEST_CHECK(model->tick(h->instance, h->world.clock, &result) == 0);
		TEST_CHECK(result.can_skip && result.contract == s.arg);
		if (s.value != 0) {
			TEST_CHECK(result.next_event_interval == s.value);
		}
		return result.next_event_interval;
	}
	case PUT:
		h->world.ram[s.arg / 4] = (uint32)s.value;
		break;
	case WORD:
		TEST_CHECK(h->world.ram[s.arg / 4] == s.value);
		break;
	case RX:
		receive(h, s.arg, (uint32)s.value);
		break;
	case ANSWER:
		h->listener->send_event(h->instance, h->world.clock, s.value, (AthrillDeviceBusEventKind)s.arg);
		break;
	case ACTIVE:
		h->world.active = s.arg;
		break;
	case FAIL:
		h->world.fail_at = s.arg;
		break;
	case RESET:
		TEST_CHECK(model->reset(h->instance) == 0);
		h->world.bus_state = 0;
		break;
	case FILL:
		h->world.next = s.value;
		for (uint32 i = 0; i < 32; i++) {
			uint32 *element = &h->world.ram[TX / 4 + 18 * i];
			element[0] = ID(i + 1);
			element[1] = FAST | 0xf0000;
			for (uint32 j = 2; j < 18; j++) {
				element[j] = 0x01020304 + i + j;
			}
		}
		break;
	}
	return 0;
}

static void run(std_bool connected, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, connected, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			uint64 next = step(&a, steps[i]);
			TEST_CHECK(step(&b, steps[i]) == next);
			compare(&a, &b);
		}
		a.count = b.count = 0;
		for (uint32 offset = 0; offset < 0x400; offset += 4) {
			uint32 value = read_at(&a, offset);
			TEST_CHECK(read_at(&b, offset) == value);
		}
		compare(&a, &b);
		model->destroy(a.instance);
		model->destroy(b.instance);
	}
}

#define RUN(bus, steps) run(bus, steps, sizeof(steps) / sizeof(steps[0]))

static const Step timing[] = {
	OPEN, W(TSCC, 1), W(CCCR, 0), AT(175), T(1), R(PSR, 0x707),
	AT(176), R(4, 0x87654321), T(NONE), R(PSR, 0x70f),
	AT(WRAP - 1), R(TSCV, 65535), AT(WRAP), R(TSCV, 0), R(IR, 0x10000),
	W(IR, 0x10000), W(IE, 0x10000), T(WRAP), AT(2 * WRAP - 1), T(1),
	AT(2 * WRAP), T(NONE), R(IR, 0x10000), W(IR, 0x10000),
	AT(2 * WRAP + 1), W(TSCV, 0), AT(2 * WRAP + 161), R(TSCV, 10),
	W(NBTP, 0), R(NBTP, 0xa03), R(TSCV, 0), AT(2 * WRAP + 321), R(TSCV, 10),
	W(TSCC, 0), R(TSCC, 1), R(TSCV, 0)
};

static const Step fifo[] = {
	OPEN, W(TXBC, 0x4020000 | TX), W(TXEFC, 0x2030000 | EVENTS),
	W(TXBTIE, 31), W(TXBCIE, 31), W(IE, 0x600), W(ILS, 0x400), W(ILE, 3),
	RAM_WORD(TX, ID(5)), RAM_WORD(TX + 4, EFC | 0x80000), RAM_WORD(TX + 8, 0x44332211),
	RAM_WORD(TX + 12, 0x88776655), RAM_WORD(TX + 16, ID(2)), RAM_WORD(TX + 20, EFC),
	RAM_WORD(TX + 32, ID(7)), RAM_WORD(TX + 36, EFC), RAM_WORD(TX + 48, ID(3)),
	RAM_WORD(TX + 52, EFC), RAM_WORD(TX + 64, ID(4)), RAM_WORD(TX + 68, EFC),
	W(CCCR, 0), W(TXBAR, 31), R(TXFQS, 0x50201), AT(SYNC), T(NONE),
	RAM_WORD(TX, ID(1)), RAM_WORD(TX + 8, 0), RAM_WORD(TX + 12, 0), W(TXBAR, 1),
	REPLY(0, START), REPLY(2, LOST), W(TXBCR, 1), W(TXBCR, 1), R(TXBCR, 1),
	AT(2000), REPLY(0, SENT), R(TXBTO, 1), R(TXBCF, 1), R(TXEFS, 0x10001),
	CHECK_WORD(EVENTS, ID(5)), CHECK_WORD(EVENTS + 4, 0x880000),
	{ACTIVE, 3}, EVERY(NONE), {ACTIVE, 1}, EVERY(NONE), W(TXBCR, 8), R(TXBCF, 9),
	AT(3000), REPLY(2, SENT), R(TXFQS, 0x50403), R(TXEFS, 0x20002),
	W(TXBCR, 2), REPLY(1, CANCELLED), R(TXBRP, 16), W(CCCR, CSR), R(CCCR, CSR),
	AT(4000), REPLY(3, SENT), R(CCCR, 0x19), R(TXEFS, 0x1000003),
	W(CCCR, 0), R(CCCR, 0), EVERY(SYNC), AT(4176), EVERY(NONE),
	W(TXBAR, 1), AT(6000), REPLY(4, SENT), R(TXEFS, 0x3000003),
	W(TXEFA, 1), R(TXEFS, 0x2000201), R(TXEFA, 1), W(IR, UINT32_MAX), T(NONE)
};

static const Step queue[] = {
	OPEN, W(TXBC, 0x44010000 | TX), GO(DAR),
	RAM_WORD(TX, ID(5)), RAM_WORD(TX + 32, ID(3)), RAM_WORD(TX + 48, ID(7)),
	W(TXBAR, 13), R(TXFQS, 0x40000), REPLY(1, LOST), R(TXBCF, 4),
	REPLY(2, START), W(TXBCR, 8), REPLY(2, MISS), R(TXBCF, 12), R(TXBRP, 1),
	REPLY(0, SENT), R(TXBTO, 1), R(ECR, 0x10007), R(ECR, 7),
	W(TXBAR, 4), W(CCCR, INIT), W(CCCR, INIT | CCE), REPLY(3, SENT), R(TXBTO, 0)
};

static const Step receive_fifos[] = {
	OPEN, W(RXF0C, 0x82030000 | FIFO0), W(RXF1C, 0x82030000 | FIFO1), W(RXESC, 0x777),
	W(RXBC, BUFFERS), W(SIDFC, 4 << 16), W(XIDFC, 0x10100), W(XIDAM, 0x1ffffffe),
	W(GFC, 0x20), RAM_WORD(0, 0x28010001), RAM_WORD(4, 0x30020002),
	RAM_WORD(8, 0x38030001), RAM_WORD(12, 0x38040021),
	W(IE, 0x11), W(ILS, 0x10), W(ILE, 3), GO(FD),
	AT(20000), RECEIVE(3), RECEIVE(4), R(NDAT1, 2), R(NDAT2, 2), CHECK_WORD(BUFFERS + 72, ID(3)),
	CHECK_WORD(BUFFERS + 33 * 72, ID(4)), W(NDAT2, 2), RECEIVE(4), R(NDAT2, 2),
	RECEIVE(1), R(RXF0S, 0x10001), R(HPMS, 0x80), RECEIVE_FD(2), R(HPMS, 0x1c0),
	R(RXF1S, 0x10001), CHECK_WORD(FIFO1 + 68, 0x403f3e3d), R(PSR, 0x3008), R(PSR, 0x70f),
	RECEIVE(1), RECEIVE(2), RECEIVE(1), RECEIVE(2), R(RXF0S, 0x1000003), R(RXF1S, 0x1000003),
	RECEIVE(1), RECEIVE(2), R(RXF0S, 0x1010103), R(RXF1S, 0x1010103),
	W(RXF0A, 1), W(RXF1A, 1), R(RXF0S, 0x10202), R(RXF1S, 0x10202),
	W(RXF0A, 0), W(RXF1A, 0), R(RXF0S, 0x10100), R(RXF1S, 0x10100),
	W(IR, UINT32_MAX), T(NONE)
};

static const Step local[] = {
	OPEN, W(TXBC, 0x20000 | TX), GO(0), RAM_WORD(TX + 16, ID(1)), W(TXBAR, 2), T(800),
	AT(176 + 12 * 800), T(800), R(ECR, 0xc0060), AT(176 + 16 * 800), T(NONE),
	R(ECR, 0x40080), R(ECR, 0x80), R(PSR, 0x76b), T(800), AT(176 + 17 * 800), T(NONE),
	R(PSR, 0x76b), R(PSR, 0x76f), W(TXBCR, 2), AT(176 + 18 * 800), T(NONE),
	R(TXBRP, 0), R(TXBCF, 2)
};

static const Step loopback[] = {
	OPEN, W(TXBC, 0x20000 | TX), W(TXESC, 7), W(RXF0C, 0x30000 | FIFO0), W(RXESC, 7),
	W(TXEFC, 0x30000 | EVENTS), W(CCCR, INIT | CCE | TESTM | MON | FD | TXP), W(TEST, 16),
	W(CCCR, TESTM | MON | FD | TXP), AT(176), T(NONE),
	RAM_WORD(TX, ID(1)), RAM_WORD(TX + 4, EFC), RAM_WORD(TX + 72, ID(2)),
	RAM_WORD(TX + 76, EFC | FAST | 0xf0000), RAM_WORD(TX + 80, 0x12345678),
	RAM_WORD(TX + 140, 0xabcdef01), W(TXBAR, 3), RAM_WORD(TX + 80, 0), RAM_WORD(TX + 140, 0),
	AT(976), T(0), R(TXBTO, 1), R(TXBRP, 2), AT(1008), T(0), AT(20000), T(NONE),
	R(TXBTO, 3), R(PSR, 8), CHECK_WORD(FIFO0 + 80, 0x12345678), CHECK_WORD(FIFO0 + 140, 0xabcdef01)
};

static const Step padding[] = {
	OPEN, W(TXBC, 0x10000 | TX), W(RXF0C, 0x10000 | FIFO0), W(RXESC, 7),
	W(CCCR, INIT | CCE | TESTM | MON | FD), W(TEST, 16), W(CCCR, TESTM | MON | FD),
	AT(176), T(NONE), RAM_WORD(TX, ID(1)), RAM_WORD(TX + 4, FAST | 0xf0000),
	RAM_WORD(TX + 8, 0x12345678), W(TXBAR, 1), RAM_WORD(TX + 8, 0), AT(20000), T(NONE),
	CHECK_WORD(FIFO0 + 8, 0x12345678), CHECK_WORD(FIFO0 + 16, 0xcccccccc),
	CHECK_WORD(FIFO0 + 68, 0xcccccccc), R(PSR, 0xf)
};

static const Step overlap[] = {
	OPEN, W(TXBC, 0x10000 | TX), W(RXF0C, 0x30000 | FIFO0), W(CCCR, INIT | CCE | TESTM | MON),
	W(TEST, 16), W(CCCR, TESTM | MON), AT(176), T(NONE), RAM_WORD(TX, ID(1)), W(TXBAR, 1),
	AT(200), W(CCCR, TESTM), AT(900), REPLY(0, SENT), R(TXBRP, 0),
	AT(976), T(NONE), R(RXF0S, 0x20002), CHECK_WORD(FIFO0 + 16, ID(1))
};

static const Step interrupted[] = {
	OPEN, W(TXBC, 0x10000 | TX), GO(0), RAM_WORD(TX, ID(1)), W(TXBAR, 1), W(TXBCR, 1),
	W(CCCR, INIT), R(TXBRP, 1), R(TXBCR, 1), W(CCCR, 0), AT(352), T(800),
	AT(1152), T(NONE), R(TXBCF, 1), R(ECR, 0x10008)
};

static const Step late[] = {
	OPEN, W(TSCC, 1), W(TXBC, 0x10000 | TX), W(TXEFC, 0x20000 | EVENTS),
	W(RXF0C, 0x30000 | FIFO0), GO(0), AT(959), {RX, 1, 0}, R(RXF0S, 0),
	AT(960), {RX, 1, 0}, R(RXF0S, 0x10001), CHECK_WORD(FIFO0 + 4, 0x8000000a),
	AT(1000), RAM_WORD(TX, ID(1)), RAM_WORD(TX + 4, EFC), W(TXBAR, 1),
	AT(1100), REPLY(0, START), AT(1400), W(TSCV, 0), AT(1900), REPLY(0, SENT),
	CHECK_WORD(EVENTS + 4, 0x400000)
};

static const Step warnings[] = {
	OPEN, W(RXF0C, 0x30000 | FIFO0), GO(0), AT(20000), RECEIVE_FD(1), R(RXF0S, 0),
	{FAIL, FIFO0 + 4}, RECEIVE(1), R(IR, 0x20001), R(RXF0S, 0x10001), CHECK_WORD(FIFO0, ID(1)),
	{RESET}, OPEN, W(RXF0C, 0x30000 | FIFO0), W(CCCR, 0), AT(20176), T(NONE),
	AT(40000), RECEIVE_FD(1), RECEIVE(1), R(IR, 0x20001)
};

static void registers(void)
{
	static const Step setup[] = {
		OPEN, W(CCCR, INIT | CCE | TESTM), W(TEST, 0x60), W(DBTP, 0x410), W(0x14, 1),
		W(TSCC, 1), W(0x28, 0x10001), W(0x48, 1), W(GFC, 1), W(SIDFC, 0x10000),
		W(XIDFC, 0x10100), W(XIDAM, 0x123), W(RXF0C, 0x30000 | FIFO0), W(RXF1C, 0x30000 | FIFO1),
		W(RXBC, BUFFERS), W(RXESC, 0x777), W(TXBC, 0x42010000 | TX), W(TXESC, 7),
		W(TXEFC, 0x30000 | EVENTS), W(RXF0A, 1), W(RXF1A, 1), W(TXEFA, 1),
		W(0x30, 1), R(0x30, 0), R(IR, 0)
	};
	RUN(TRUE, setup);
	Step high[192];
	for (uint32 i = 0; i < 192; i++) {
		high[i] = (Step)W(0x100 + 4 * i, i + 1);
	}
	RUN(FALSE, high);
}

static void all_slots(void)
{
	Step steps[46] = {
		OPEN, W(TXBC, 0x60000000 | TX), W(TXESC, 7), GO(FD | DAR),
		{FILL, 0, 0x100000001ULL}, W(TXBAR, UINT32_MAX), W(TXBCR, UINT32_MAX),
		R(TXBCR, UINT32_MAX), AT(20000)
	};
	for (uint32 i = 0; i < 32; i++) {
		steps[13 + i] = (Step)REPLY(0x100000001ULL + i, CANCELLED);
	}
	steps[45] = (Step)R(TXBCF, UINT32_MAX);
	RUN(TRUE, steps);
}

static void refuse(void *context, const char *reason)
{
	StateBuffer *buffer = context;
	TEST_CHECK(reason && buffer->expect_refusal);
	buffer->refused = 1;
}

static void check_image(Host *h, StateBuffer *image, const StateBuffer *before, int refusal)
{
	image->expect_refusal = refusal;
	AthrillStateIo io = state_io(image, ATHRILL_STATE_CHECK);
	io.refuse = refuse;
	model->state->fields(h->instance, &io);
	TEST_CHECK(image->refused == refusal && image->position == image->size);
	if (before == NULL) {
		return;
	}
	StateBuffer after = {0};
	save(h, &after);
	TEST_CHECK(before->size == after.size && !memcmp(before->data, after.data, before->size));
	free(after.data);
}

static void limits(void)
{
	static const Step setup[] = {
		OPEN, W(TXBC, 0x4010000 | TX), W(RXF0C, 0x30000 | FIFO0), W(RXF1C, 0x40000 | FIFO1),
		W(TXEFC, 0x20000 | EVENTS), GO(0)
	};
	Host a = {0}, b = {0};
	start(&a, TRUE, FALSE);
	start(&b, TRUE, TRUE);
	for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); i++) {
		step(&a, setup[i]);
	}
	write_at(&b, CCCR, INIT | CCE);
	write_at(&b, TXBC, 0x200000 | TX);
	a.checking = b.checking = TRUE;
	StateBuffer image = {0}, before = {0};
	save(&a, &image);
	save(&b, &before);
	/* 192 words from 100h on, and 35 below. TXBC is behind 25 of them. Then state and normal_at, five error words
	 * and two timestamp clocks */
	const size_t txbc = 25 * 4;
	size_t rings = (192 + 35) * 4 + 4 + 8 + 5 * 4 + 16;
	size_t fifo = rings + 36;
	size_t line = fifo + 8;
	TEST_CHECK(image.size == line + 4 + 16 + 8 + 2 + 32);
	check_image(&b, &image, &before, 0);
	for (uint32 i = 0; i < 3; i++) {
		size_t put = rings + i * 12 + 4;
		image.data[put] = (uint8[]){64, 64, 32}[i];
		check_image(&b, &image, &before, 1);
		image.data[put] = 0;
	}
	for (uint32 i = 0; i < 2; i++) {
		image.data[fifo + 4 * i] = 31;
		check_image(&b, &image, &before, 1);
		image.data[fifo + 4 * i] = 30;
		check_image(&b, &image, &before, 0);
	}
	/* With 32 dedicated buffers there is no FIFO. */
	image.data[txbc + 2] = 32;
	memset(image.data + fifo, 0, 8);
	check_image(&b, &image, &before, 0);
	image.data[fifo] = 1;
	check_image(&b, &image, &before, 1);
	image.data[fifo] = 0;
	memset(image.data + rings, 0xff, 4);
	memset(image.data + rings + 8, 0xff, 4);
	check_image(&b, &image, &before, 0);
	memset(image.data + line, 0, 4);
	image.data[line] = 32;
	check_image(&b, &image, &before, 1);
	memset(image.data + line, 0xff, 4);
	check_image(&b, &image, &before, 0);
	for (size_t i = line + 4 + 16 + 8; i < image.size; i++) {
		image.data[i] = 2;
		check_image(&b, &image, &before, 1);
		image.data[i] = 0;
	}
	free(image.data);
	free(before.data);
	model->destroy(a.instance);
	model->destroy(b.instance);
}

/*
 * A ring is loaded with values that the model never has. It then works on in internal loop-back, where each
 * frame goes through a receive FIFO and the event FIFO. read_ram and write_ram check that the message RAM is
 * not left, and record() that the work ends.
 */
static void broken_rings(void)
{
	static const uint32 values[] = {0, 2, 3, 64, 0x80000000, UINT32_MAX};
	static const Step setup[] = {
		OPEN, W(TXBC, 0x3000000 | TX), W(TXESC, 7), W(RXF0C, 0x30000 | FIFO0), W(RXF1C, 0x30000 | FIFO1),
		W(RXESC, 0x77), W(TXEFC, 0x30000 | EVENTS), W(CCCR, INIT | CCE | TESTM | MON), W(TEST, 16),
		W(CCCR, TESTM | MON), AT(176), T(NONE),
		RAM_WORD(TX + 4, EFC), RAM_WORD(TX + 76, EFC), RAM_WORD(TX + 148, EFC)
	};
	const unsigned count = sizeof(values) / sizeof(values[0]);
	Host a = {0};
	start(&a, FALSE, FALSE);
	for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); i++) {
		step(&a, setup[i]);
	}
	StateBuffer image = {0};
	save(&a, &image);
	for (unsigned n = 0; n < 3 * count * count * 2; n++) {
		static const uint32 most[] = {63, 63, 31}, status[] = {RXF0S, RXF1S, TXEFS}, ack[] = {RXF0A, RXF1A, TXEFA};
		const unsigned ring = n % 3, at = n / 3;
		const uint32 broken[3] = {values[at % count], (at / count / count) ? most[ring] : 0, values[at / count % count]};
		Host b = {0};
		start(&b, FALSE, TRUE);
		b.world = a.world;
		StateBuffer load = {.data = malloc(image.size), .size = image.size};
		memcpy(load.data, image.data, image.size);
		memcpy(load.data + (192 + 35) * 4 + 4 + 8 + 5 * 4 + 16 + 12 * ring, broken, sizeof(broken));
		load.data[12 * 4] = (ring == 1) ? 0x14 : 0;	/* GFC, behind 12 words: all frames to the FIFO of the ring */
		check_image(&b, &load, NULL, 0);
		load.position = 0;
		AthrillStateIo io = state_io(&load, ATHRILL_STATE_LOAD);
		model->state->fields(b.instance, &io);
		if (model->state->loaded) {
			model->state->loaded(b.instance);
		}
		b.restoring = FALSE;
		for (uint32 round = 0; round < 4; round++) {
			b.count = 0;
			(void)read_at(&b, status[ring]);
			write_at(&b, TXBAR, 7);
			for (uint32 k = 0; k < 6; k++) {
				AthrillDeviceTickResult result = {0};
				b.world.clock += 5000;
				TEST_CHECK(model->tick(b.instance, b.world.clock, &result) == 0);
			}
			TEST_CHECK(read_at(&b, TXBRP) == 0);
			/* A sound ring stores all three. */
			TEST_CHECK(round == 0 || (read_at(&b, status[ring]) & 0x100007f) == 0x1000003);
			write_at(&b, ack[ring], round ? 0 : UINT32_MAX);
			/* The acknowledge makes the ring sound again. */
			TEST_CHECK((read_at(&b, status[ring]) & 0xffff) <= 0x0203);
		}
		free(load.data);
		model->destroy(b.instance);
	}
	free(image.data);
	model->destroy(a.instance);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	all_slots();
	RUN(TRUE, timing);
	RUN(TRUE, fifo);
	RUN(TRUE, queue);
	RUN(TRUE, receive_fifos);
	RUN(FALSE, local);
	RUN(FALSE, loopback);
	RUN(TRUE, loopback);
	RUN(FALSE, padding);
	RUN(TRUE, overlap);
	RUN(FALSE, interrupted);
	RUN(TRUE, late);
	limits();
	broken_rings();
	RUN(TRUE, warnings);
	registers();
	return 0;
}
