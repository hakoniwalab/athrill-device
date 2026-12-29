/* SPDX-License-Identifier: MIT */
/* The scripts run as the model behaves today: the differences are in issues #283 and #320. */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	BASE = 0x40005c00, CR1 = 0, CR2 = 4, OAR1 = 8, OAR2 = 12, TIMING = 16,
	TIMEOUT = 20, ISR = 24, ICR = 28, PEC = 32, RXDR = 36, TXDR = 40,
	PE = 1, IRQ = 0x77, DMA = 0xc000, RD = 0x400, START = 0x2000, STOP = 0x4000,
	RELOAD = 0x1000000, AUTOEND = 0x2000000, TXE = 1, TXIS = 2, RXNE = 4,
	NACKF = 16, STOPF = 32, TC = 64, TCR = 128, BUSY = 0x8000, DIR = 0x10000,
	BYTE = 0x0e, MSG = 0x50, OTHER = 0x51, NACK = 0x72
};

static const AthrillDeviceModelOps *model = &athrill_device_stm32_i2c_model;

typedef struct Host Host;

typedef struct {
	Host *host;
	uint16 address;
	uint8 next;
} Chip;

struct Host {
	void *i2c;
	Chip chips[4];
	std_bool checking, restoring, active;
	uint64 clock;
	uint64 calls[32][4];
	char order[33];
	uint8 data[256];
	unsigned count, used;
};

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static void record(Host *h, char op, uint32 id, uint32 arg, uint32 value)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count];
	call[0] = h->clock;
	call[1] = id;
	call[2] = arg;
	call[3] = value;
	h->order[h->count++] = op;
	h->order[h->count] = 0;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	record(h, 'C', 0, 0, 0);
	return h->clock;
}

static void batch(void *context)
{
	record(host(context), 'B', 0, 0, 0);
}

static void wake(void *context)
{
	record(host(context), 'W', 0, 0, 0);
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
	TEST_CHECK(line.value == 72 && high);
	return 0;
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	(void)name;
	(void)high;
	record(host(context), 'D', 0, 0, 0);
	return 0;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static std_bool chip_start(void *context, std_bool read)
{
	Chip *c = context;
	record(host(c->host), 'S', c->address, read, 0);
	return c->address != NACK;
}

static void chip_write(void *context, uint8 byte)
{
	Chip *c = context;
	record(host(c->host), 'T', c->address, byte, 0);
}

static uint8 chip_read(void *context)
{
	Chip *c = context;
	record(host(c->host), 'R', c->address, c->next, 0);
	return c->next++;
}

static void chip_stop(void *context)
{
	Chip *c = context;
	record(host(c->host), 'P', c->address, 0, 0);
}

static sint32 transfer(void *context, AthrillDeviceI2cMessage *m, uint32 count)
{
	Chip *c = context;
	Host *h = host(c->host);
	TEST_CHECK(count == 1);
	record(h, 'M', c->address, m->size, m->read | (m->stop << 1));
	TEST_CHECK(m->size <= sizeof(h->data) - h->used);
	for (uint32 i = 0; i < m->size; i++) {
		if (m->read) {
			m->data[i] = c->next++;
		}
		h->data[h->used++] = m->data[i];
	}
	return 0;
}

static sint32 child(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceI2cPeripheralOps bytes = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(bytes),
		NULL, chip_start, chip_write, chip_read, chip_stop
	};
	static const AthrillDeviceI2cPeripheralOps messages = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(messages), transfer
	};
	static const AthrillDeviceI2cPeripheralOps silent = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(silent), NULL, chip_start
	};
	Host *h = host(context);
	for (unsigned i = 0; i < 4; i++) {
		if (h->chips[i].address == address) {
			*instance = &h->chips[i];
			*ops = address == BYTE ? &bytes : address == NACK ? &silent : &messages;
			return 0;
		}
	}
	return -1;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, index ? "error" : "event"));
	line->value = 72 + index;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "reg"));
	*value = index ? 0x400 : BASE;
	return 0;
}

static void start(Host *h, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {.get_u32 = property};
	static const AthrillDeviceNode node = {.path = "/i2c", .matched_compatible = "st,stm32-i2c-v2", .ops = &node_ops};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .time_now = now, .end_batch = batch,
		.irq_set = irq, .irq_is_active = active
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_i2c_peripheral = child,
		.request_tick = wake, .dma_request = dma
	};
	AthrillDeviceCreateArgs create = {&target, h, &node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->restoring = restore;
	h->chips[0] = (Chip){h, BYTE, 0x12};
	h->chips[1] = (Chip){h, MSG, 0xa0};
	h->chips[2] = (Chip){h, OTHER, 0xb0};
	h->chips[3] = (Chip){h, NACK, 0};
	TEST_CHECK(model->create(&create, &h->i2c) == 0);
	TEST_CHECK(model->connect(h->i2c, &connect) == 0);
	TEST_CHECK(model->reset(h->i2c) == 0);
	TEST_CHECK(h->count == 0);
}

static void restore(Host *a, Host *b)
{
	start(b, TRUE);
	b->clock = a->clock;
	b->active = a->active;
	for (unsigned i = 0; i < 4; i++) {
		b->chips[i].next = a->chips[i].next;
	}
	a->checking = b->checking = TRUE;
	state_check(model->state, a->i2c, b->i2c);
	a->checking = b->checking = b->restoring = FALSE;
}

static uint32 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(h->i2c, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static void write_at(Host *h, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(h->i2c, BASE + offset, 4, value) == 0);
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(!strcmp(a->order, b->order));
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(a->used == b->used && !memcmp(a->data, b->data, a->used));
}

typedef struct {
	enum { WRITE, READ, TICK, HANDLER, RESET } op;
	uint32 offset, value;
	const char *calls;
} Step;

#define W(offset, value, calls) {WRITE, offset, value, calls}
#define R(offset, value) {READ, offset, value, "BW"}
#define S(addr, n, mode, calls) W(CR2, START | ((addr) << 1) | ((n) << 16) | (mode), calls)
#define TX(byte, calls) W(TXDR, byte, calls)
#define RX(byte, calls) {READ, RXDR, byte, calls}
#define CLEAR(flag) W(ICR, flag, "W")
#define T(calls) {TICK, 0, 0, calls}
#define HANDLER(on) {HANDLER, 0, on, ""}
#define RESET_STEP {RESET, 0, 0, ""}

static void step(Host *h, Step s)
{
	h->clock++;
	h->count = h->used = 0;
	h->order[0] = 0;
	switch (s.op) {
	case WRITE:
		write_at(h, s.offset, s.value);
		break;
	case READ: {
		uint32 value = read_at(h, s.offset);
		if (value != s.value) {
			fprintf(stderr, "step %llu register %x expected %x, got %x\n",
				(unsigned long long)h->clock, s.offset, s.value, value);
		}
		TEST_CHECK(value == s.value);
		break;
	}
	case TICK: {
		AthrillDeviceTickResult result = {ATHRILL_DEVICE_NO_EVENT, TRUE, ATHRILL_DEVICE_TICK_EVERY};
		TEST_CHECK(model->tick(h->i2c, h->clock, &result) == 0);
		TEST_CHECK(result.contract == (s.calls[0] ? ATHRILL_DEVICE_TICK_EVERY : ATHRILL_DEVICE_TICK_DEADLINE));
		TEST_CHECK(result.next_event_interval == ATHRILL_DEVICE_NO_EVENT && result.can_skip);
		break;
	}
	case HANDLER:
		h->active = s.value;
		break;
	case RESET:
		TEST_CHECK(model->reset(h->i2c) == 0);
		break;
	}
	if (strcmp(h->order, s.calls)) {
		fprintf(stderr, "step %llu expected %s, got %s\n", (unsigned long long)h->clock, s.calls, h->order);
	}
	TEST_CHECK(!strcmp(h->order, s.calls));
}

/* RXDR advances a read, so sample it only as a scripted event or at the end. */
static void registers(Host *a, Host *b, std_bool last)
{
	a->count = b->count = a->used = b->used = 0;
	a->order[0] = b->order[0] = 0;
	for (uint32 offset = CR1; offset <= TXDR; offset += 4) {
		if (offset != RXDR || last) {
			TEST_CHECK(read_at(a, offset) == read_at(b, offset));
		}
	}
	compare(a, b);
}

static void run(const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		registers(&a, &b, FALSE);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b);
			registers(&a, &b, FALSE);
		}
		registers(&a, &b, TRUE);
		model->destroy(a.i2c);
		model->destroy(b.i2c);
	}
}

#define RUN(steps) run(steps, sizeof(steps) / sizeof(steps[0]))

static const Step bytes[] = {
	W(CR1, PE | DMA, "W"), W(OAR1, 0xdeadbeef, "W"), W(OAR2, 0x87654321, "W"),
	W(TIMING, 0x13579bdf, "W"), W(TIMEOUT, 0x2468ace0, "W"), W(PEC, 0xfedcba98, "W"),
	TX(0x77, "W"), R(TXDR, 0), R(ISR, TXE),
	S(BYTE, 2, AUTOEND, "WCS"), R(ISR, TXE | BUSY | TXIS), T(""),
	TX(0x11, "WCT"), TX(0x22, "WCTCP"), R(ISR, TXE | STOPF), CLEAR(STOPF),
	S(BYTE, 2, RD | AUTOEND, "WCSCR"), R(ISR, TXE | BUSY | DIR | RXNE),
	RX(0x12, "BWCRCP"), R(ISR, TXE | RXNE | STOPF), T(""), CLEAR(STOPF),
	R(RXDR, 0x13), R(ISR, TXE), R(RXDR, 0x13),
	W(CR1, IRQ, "W"), S(BYTE, 1, 0, "WCSI"), TX(0x44, "WCTI"),
	R(ISR, TXE | BUSY | TC), S(BYTE, 2, RD, "WCSCRI"),
	RX(0x14, "BWCRII"), R(ISR, TXE | BUSY | DIR | TC | RXNE),
	HANDLER(TRUE), T("A"), R(RXDR, 0x15), T("A"), HANDLER(FALSE), T("AI"),
	W(CR2, STOP, "WCPI"), R(ISR, TXE | STOPF), CLEAR(STOPF), T(""),
	S(BYTE, 0, 0, "WCSI"), R(ISR, TXE | BUSY | TC),
	S(BYTE, 0, RD | AUTOEND, "WCSCPI"), R(ISR, TXE | STOPF), CLEAR(STOPF),
	S(BYTE, 0, RELOAD, "WCSI"), R(ISR, TXE | BUSY | TCR),
	W(CR2, 0, "W"), R(ISR, TXE | BUSY | TCR), W(CR2, 1 << 16, "WI"),
	TX(0x55, "WCTI"), W(CR2, STOP, "WCPI"), CLEAR(STOPF),
	S(BYTE, 2, 0, "WCSI"), TX(0x66, "WCTI"), S(MSG, 1, AUTOEND, "WCI"),
	TX(0x77, "WCCMI"), R(ISR, TXE | STOPF)
};

static const Step reload[] = {
	W(CR1, IRQ, "W"), S(BYTE, 2, 0, "WCSI"), TX(0x11, "WCTI"),
	W(CR2, RELOAD | RD | (OTHER << 1) | (9 << 16), "W"), TX(0x22, "WCTI"),
	R(ISR, TXE | BUSY | TCR), W(CR2, 0, "W"), R(ISR, TXE | BUSY | TCR),
	W(CR2, AUTOEND | (1 << 16), "WI"), TX(0x33, "WCTCPI"), CLEAR(STOPF),
	S(BYTE, 1, RD | RELOAD, "WCSCRII"), R(ISR, TXE | BUSY | DIR | TCR | RXNE),
	W(CR2, AUTOEND | (2 << 16) | (MSG << 1), "WCRI"),
	RX(0x13, "BWCRCPII"), R(ISR, TXE | STOPF | RXNE), R(RXDR, 0x14), CLEAR(STOPF),
	S(BYTE, 2, RD | RELOAD, "WCSCRI"), W(CR2, (2 << 16) | (BYTE << 1), "W"),
	RX(0x15, "BWCRII"), R(ISR, TXE | BUSY | DIR | RXNE | TC), R(RXDR, 0x16),
	W(CR2, STOP, "WCPI"), CLEAR(STOPF)
};

static const Step flags[] = {
	W(CR1, IRQ, "W"), S(NACK, 3, RD, "WCSII"), R(ISR, TXE | NACKF | STOPF),
	HANDLER(TRUE), T("A"), CLEAR(NACKF), R(ISR, TXE | STOPF), HANDLER(FALSE), T("AI"),
	CLEAR(STOPF), T(""), S(0x24, 1, 0, "WII"), CLEAR(STOPF), R(ISR, TXE | NACKF),
	T("AI"), CLEAR(NACKF), T(""), S(BYTE, 3, RD, "WCSCRI"), RX(0x12, "BWCRI"),
	W(CR1, 0, "W"), R(ISR, TXE), W(CR2, START | STOP | (BYTE << 1), "W"),
	R(CR2, START | STOP | (BYTE << 1)), W(CR1, IRQ, "W"), R(ISR, TXE),
	R(RXDR, 0x13), W(CR2, STOP, "WI"), CLEAR(STOPF),
	S(BYTE, 1, RD, "WCSCRII"), S(BYTE, 2, 0, "WCSI"),
	R(ISR, TXE | BUSY | TXIS | RXNE), R(RXDR, 0x14), W(CR2, STOP, "WCPI"),
	CLEAR(STOPF), S(BYTE, 3, 0, "WCSI"), TX(0x32, "WCTI"), W(CR1, 0, "W"),
	W(CR1, IRQ, "W"), TX(0x33, "W"), R(ISR, TXE), S(BYTE, 1, AUTOEND, "WCSI"),
	TX(0x34, "WCTCPI")
};

static const Step messages[] = {
	W(CR1, PE, "W"), S(MSG, 2, 0, "WC"), TX(0x12, "WC"), TX(0x34, "WC"),
	R(ISR, TXE | BUSY | TC), S(MSG, 2, RD, "WCMCM"), RX(0xa0, "BWCM"),
	R(RXDR, 0xa1), W(CR2, STOP, "WCM"), CLEAR(STOPF),
	S(MSG, 2, 0, "WC"), TX(0x11, "WC"), S(OTHER, 1, 0, "WC"), TX(0x22, "WC"),
	W(CR2, STOP, "WCM"), S(MSG, 1, AUTOEND, "WCM"), TX(0x33, "WCCM"),
	CLEAR(STOPF), S(MSG, 3, 0, "WC"), TX(0x44, "WC"), S(OTHER, 1, 0, "WC"),
	TX(0x55, "WC"), RESET_STEP, R(ISR, TXE), W(CR1, PE, "W"),
	S(MSG, 1, RD | AUTOEND, "WCMCMCM"), R(RXDR, 0xa2),
	S(OTHER, 1, 0, "WCM"), TX(0x66, "WC"), W(CR1, 0, "W"), W(CR1, PE, "W"),
	S(OTHER, 1, RD, "WCMCM"), R(RXDR, 0xb0), W(CR2, STOP, "WCM"), CLEAR(STOPF),
	S(MSG, 2, RELOAD, "WC"), TX(0x77, "WC"), TX(0x88, "WC"),
	R(ISR, TXE | BUSY | TCR), W(CR2, AUTOEND | (1 << 16), "W"), TX(0x99, "WCCM")
};

static void capacity(void)
{
	Step steps[264];
	size_t n = 0;
	steps[n++] = (Step)W(CR1, PE, "W");
	steps[n++] = (Step)S(MSG, 255, RELOAD, "WC");
	for (unsigned i = 0; i < 255; i++) {
		steps[n++] = (Step)TX(i + 1, "WC");
	}
	steps[n++] = (Step)R(ISR, TXE | BUSY | TCR);
	steps[n++] = (Step)W(CR2, 3 << 16, "W");
	steps[n++] = (Step)TX(0x55, "WC");
	steps[n++] = (Step)TX(0x66, "WC");
	steps[n++] = (Step)TX(0x77, "WC");
	steps[n++] = (Step)R(ISR, TXE | BUSY | TC);
	steps[n++] = (Step)W(CR2, STOP, "WCM");
	run(steps, n);
	Host h = {0};
	start(&h, FALSE);
	for (size_t i = 0; i < n; i++) {
		step(&h, steps[i]);
	}
	TEST_CHECK(h.used == 256 && h.data[255] == 0x55);
	for (unsigned i = 0; i < 255; i++) {
		TEST_CHECK(h.data[i] == i + 1);
	}
	model->destroy(h.i2c);
}

static void save(Host *h, StateBuffer *buffer)
{
	AthrillStateIo io = state_io(buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h->i2c, &io);
}

static void refusals(void)
{
	Host a = {0}, b = {0};
	StateBuffer input = {0}, before = {0}, after = {0};
	start(&a, FALSE);
	save(&a, &input);
	write_at(&a, CR1, PE);
	write_at(&a, CR2, START | (MSG << 1) | (2 << 16));
	write_at(&a, TXDR, 0x42);
	restore(&a, &b);
	write_at(&a, CR2, START | RD | (BYTE << 1) | (3 << 16));
	a.checking = b.checking = TRUE;
	save(&b, &before);
	enum { SLOT = 30, READ = 31, LEFT = 32, LENGTH = 36 };
	input.data[SLOT] = 5;
	input.expect_refusal = 1;
	AthrillStateIo io = state_io(&input, ATHRILL_STATE_CHECK);
	model->state->fields(b.i2c, &io);
	TEST_CHECK(input.refused);
	save(&b, &after);
	TEST_CHECK(before.size == after.size && !memcmp(before.data, after.data, before.size));
	save(&a, &input);
	/* Seven words, flags, RXDR, slot, direction, remaining, first message length. */
	TEST_CHECK(input.data[SLOT] == 1 && input.data[READ] == 1 && input.data[LEFT] == 2);
	TEST_CHECK(input.data[LENGTH] == 1 && input.data[LENGTH + 4] == 0x42);
	const size_t offsets[] = {READ, LEFT + 1, input.size - 4};
	const uint16 invalid[] = {2, 1, 257};
	for (unsigned i = 0; i < 3; i++) {
		uint16 old = input.data[offsets[i]] | (input.data[offsets[i] + 1] << 8);
		input.data[offsets[i]] = invalid[i];
		input.data[offsets[i] + 1] = invalid[i] >> 8;
		input.expect_refusal = 1;
		io = state_io(&input, ATHRILL_STATE_CHECK);
		model->state->fields(b.i2c, &io);
		TEST_CHECK(input.refused);
		input.data[offsets[i]] = old;
		input.data[offsets[i] + 1] = old >> 8;
		save(&b, &after);
		TEST_CHECK(before.size == after.size && !memcmp(before.data, after.data, before.size));
	}
	input.expect_refusal = 0;
	io = state_io(&input, ATHRILL_STATE_CHECK);
	model->state->fields(b.i2c, &io);
	TEST_CHECK(!input.refused && input.position == input.size);
	save(&b, &after);
	TEST_CHECK(before.size == after.size && !memcmp(before.data, after.data, before.size));
	b.checking = FALSE;
	step(&b, (Step)TX(0x43, "WC"));
	step(&b, (Step)W(CR2, STOP, "WCM"));
	TEST_CHECK(b.used == 2 && b.data[0] == 0x42 && b.data[1] == 0x43);
	free(before.data);
	free(after.data);
	free(input.data);
	model->destroy(a.i2c);
	model->destroy(b.i2c);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	RUN(bytes);
	RUN(reload);
	RUN(flags);
	RUN(messages);
	capacity();
	refusals();
	return 0;
}
