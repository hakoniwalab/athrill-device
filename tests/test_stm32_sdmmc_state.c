/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "athrill_protocol_sd.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	BASE = 0x40012c00, RAM = 0x24000100, POWER = 0, CLK = 4, ARG = 8, CMD = 12,
	RESPCMD = 16, RESP1 = 20, RESP4 = 32, DLEN = 40, DCTRL = 44, DCOUNT = 48,
	STA = 52, ICR = 56, MASK = 60, COUNT = 72, IDMA = 80, BANK0 = 88, BANK1 = 92, FIFO = 128,
	F = 0x440, H = 0x1100, TRANS = 0x40, STOP = 0x80, ACTIVE = 0x1000,
	END = 0x500, SENT = 0x80, REPLY = 0x40, TIMEOUT = 4, RX = 0x200000, TX = 0x44000
};

static const AthrillDeviceModelOps *model = &athrill_device_stm32_sdmmc_model;

typedef struct {
	uint64 clock;
	std_bool active, fault;
	unsigned words, offset;
	uint8 ram[1024], card[1024];
} Bus;

typedef struct {
	void *sd;
	std_bool h7, restoring, checking;
	Bus bus;
	uint64 calls[128][4];
	unsigned count;
	char events[128];
	unsigned used;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static void record(Host *h, char op, uint64 arg, uint64 value)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count++];
	call[0] = op;
	call[1] = h->bus.clock;
	call[2] = arg;
	call[3] = value;
	if (op != 'B' && op != 'T' && op != 'N') {
		h->events[h->used++] = op;
		h->events[h->used] = 0;
	}
}

static uint64 now(void *context)
{
	Host *h = host(context);
	record(h, 'N', 0, 0);
	return h->bus.clock;
}

static uint64 rate(void *context)
{
	return host(context)->h7 ? 240000000 : 48000000;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static void batch(void *context)
{
	record(host(context), 'B', 0, 0);
}

static void wake(void *context)
{
	record(host(context), 'T', 0, 0);
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	Host *h = host(context);
	record(h, 'A', line.value, h->bus.active);
	return h->bus.active;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	record(host(context), 'I', line.value, high);
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	record(host(context), 'G', line.value, high);
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	Host *h = host(context);
	record(h, 'M', address, size);
	TEST_CHECK(address >= RAM && address + size <= RAM + sizeof(h->bus.ram));
	if (h->bus.fault) {
		return -1;
	}
	memcpy(data, h->bus.ram + (address - RAM), size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	Host *h = host(context);
	record(h, 'm', address, size);
	TEST_CHECK(address >= RAM && address + size <= RAM + sizeof(h->bus.ram));
	if (h->bus.fault) {
		return -1;
	}
	memcpy(h->bus.ram + (address - RAM), data, size);
	return 0;
}

static sint32 command(void *context, uint32 index, uint32 arg, AthrillSdResponse *answer)
{
	Host *h = host(context);
	record(h, 'C', index, arg);
	if (index == 63) {
		return -1;
	}
	if (index == 0) {
		return 0;
	}
	if (index == 2) {
		answer->kind = ATHRILL_SD_RESPONSE_LONG;
		for (unsigned i = 0; i < 4; i++) {
			answer->words[i] = 0x11223341 + i * 2;
		}
		return 0;
	}
	answer->kind = ATHRILL_SD_RESPONSE_SHORT;
	answer->has_index = TRUE;
	answer->words[0] = arg;
	if (index == 17 || index == 18 || index == 24) {
		h->bus.offset = arg;
		answer->data = index == 24 ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
	}
	return 0;
}

static sint32 read_data(void *context, uint8 *data, uint32 length)
{
	Host *h = host(context);
	record(h, 'r', h->bus.offset, length);
	TEST_CHECK(h->bus.offset + length <= sizeof(h->bus.card));
	memcpy(data, h->bus.card + h->bus.offset, length);
	return 0;
}

static sint32 write_data(void *context, const uint8 *data, uint32 length)
{
	Host *h = host(context);
	record(h, 'w', h->bus.offset, length);
	TEST_CHECK(h->bus.offset + length <= sizeof(h->bus.card));
	memcpy(h->bus.card + h->bus.offset, data, length);
	return 0;
}

static sint32 done(void *context)
{
	record(host(context), 'D', 0, 0);
	return 0;
}

static sint32 card(void *context, const void **ops, void **instance)
{
	static const AthrillSdCardOps card_ops = {command, read_data, write_data, done};
	*ops = &card_ops;
	*instance = host(context);
	return 0;
}

static uint32 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(h->sd, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static void write_at(Host *h, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(h->sd, BASE + offset, 4, value) == 0);
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	Host *h = host(context);
	std_bool rx = !strcmp(name, "rx");
	TEST_CHECK(rx || !strcmp(name, "tx"));
	record(h, rx ? (high ? 'R' : 'L') : (high ? 'X' : 'x'), 0, high);
	if (!high) {
		return 0;
	}
	for (unsigned i = 0; i < h->bus.words; i++) {
		uint8 *p = h->bus.ram + i * 4;
		if (rx) {
			uint32 word = read_at(h, FIFO);
			for (unsigned j = 0; j < 4; j++) {
				p[j] = (uint8)(word >> (8 * j));
			}
		}
		else {
			uint32 word = 0;
			for (unsigned j = 0; j < 4; j++) {
				word |= (uint32)p[j] << (8 * j);
			}
			write_at(h, FIFO, word);
		}
	}
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	TEST_CHECK(!strcmp(name, "athrill,stm32h7-sdmmc"));
	*data = NULL;
	*size = 0;
	return host(context)->h7 ? 0 : -1;
}

static sint32 reg(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "reg"));
	*value = index ? 0x400 : BASE;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)host(context);
	TEST_CHECK(!name && !index);
	line->value = 49;
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "athrill,d0-gpios") && !index);
	line->value = 40;
	return 0;
}

static void start(Host *h, std_bool h7, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = { .get_property = property, .get_u32 = reg };
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .time_now = now, .time_frequency_hz = rate,
		.irq_set = irq, .irq_is_active = active, .end_batch = batch, .restoring = restoring,
		.memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_gpio = gpio,
		.gpio_drive = drive, .get_sd_card = card, .dma_request = dma, .request_tick = wake
	};
	AthrillDeviceNode node = { .ops = &node_ops, .context = h };
	AthrillDeviceCreateArgs create = { &ops, h, &node };
	AthrillDeviceConnectArgs connect = { &resources, h };
	h->h7 = h7;
	h->restoring = restore;
	h->bus.clock = 50;
	for (unsigned i = 0; i < sizeof(h->bus.card); i++) {
		h->bus.card[i] = (uint8)(i + 1);
		h->bus.ram[i] = (uint8)(0xa0 + i);
	}
	TEST_CHECK(model->create(&create, &h->sd) == 0);
	TEST_CHECK(model->connect(h->sd, &connect) == 0);
	TEST_CHECK(model->reset(h->sd) == 0);
	TEST_CHECK(!strcmp(h->events, "G"));
}

static void restore(Host *a, Host *b)
{
	start(b, a->h7, TRUE);
	b->bus = a->bus;
	a->checking = b->checking = TRUE;
	state_check(model->state, a->sd, b->sd);
	a->checking = b->checking = b->restoring = FALSE;
}

typedef struct {
	enum { WRITE, READ, BYTE, TICK, WAIT, HANDLER, DMA, FAULT, DELAY, RAM_BYTE, CARD_BYTE } op;
	uint32 offset, value;
	const char *events;
} Step;

#define W(offset, value) {WRITE, offset, value, ""}
#define E(offset, value, calls) {WRITE, offset, value, calls}
#define R(offset, value) {READ, offset, value, ""}
#define T(calls) {TICK, 0, 0, calls}
#define DUE {WAIT, 0, 0, NULL}
#define LATE {WAIT, 0, 1, NULL}
#define IRQ(on) {HANDLER, 0, on, ""}
#define WORDS(n) {DMA, 0, n, ""}

static uint64 step(Host *h, const Step *s)
{
	AthrillDeviceTickResult result = { .next_event_interval = ATHRILL_DEVICE_NO_EVENT };
	uint64 value = 0;
	h->count = h->used = 0;
	h->events[0] = 0;
	switch (s->op) {
	case WRITE:
		write_at(h, s->offset, s->value);
		break;
	case READ:
		value = read_at(h, s->offset);
		if (value != s->value) {
			fprintf(stderr, "register %x gave %llx, expected %x\n", s->offset,
				(unsigned long long)value, s->value);
		}
		TEST_CHECK(value == s->value);
		break;
	case BYTE:
		TEST_CHECK(model->mmio->write(h->sd, BASE + s->offset, 1, s->value) == 0);
		break;
	case TICK:
	case WAIT:
		TEST_CHECK(model->tick(h->sd, h->bus.clock, &result) == 0);
		value = result.next_event_interval;
		if (s->op == WAIT) {
			TEST_CHECK(value != ATHRILL_DEVICE_NO_EVENT && value > 0);
			h->bus.clock += value + s->value;
		}
		break;
	case HANDLER:
		h->bus.active = s->value;
		break;
	case DMA:
		h->bus.words = s->value;
		break;
	case FAULT:
		h->bus.fault = s->value;
		break;
	case DELAY:
		h->bus.clock += s->value;
		break;
	case RAM_BYTE:
		TEST_CHECK(h->bus.ram[s->offset] == s->value);
		break;
	case CARD_BYTE:
		TEST_CHECK(h->bus.card[s->offset] == s->value);
		break;
	}
	if (s->events && strcmp(h->events, s->events)) {
		fprintf(stderr, "op %d at %x, value %x gave '%s', expected '%s'\n",
			s->op, s->offset, s->value, h->events, s->events);
		TEST_CHECK(!strcmp(h->events, s->events));
	}
	return value;
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(!memcmp(a->bus.ram, b->bus.ram, sizeof(a->bus.ram)));
	TEST_CHECK(!memcmp(a->bus.card, b->bus.card, sizeof(a->bus.card)));
}

static void run(std_bool h7, const Step *steps, unsigned count)
{
	for (unsigned cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, h7, FALSE);
		for (unsigned i = 0; i < cut; i++) {
			step(&a, steps + i);
		}
		restore(&a, &b);
		for (unsigned i = cut; i < count; i++) {
			uint64 value = step(&a, steps + i);
			TEST_CHECK(step(&b, steps + i) == value);
			compare(&a, &b);
		}
		a.count = b.count = a.used = b.used = 0;
		for (unsigned offset = 0; offset <= FIFO; offset += 4) {
			TEST_CHECK(read_at(&a, offset) == read_at(&b, offset));
		}
		compare(&a, &b);
		model->destroy(a.sd);
		model->destroy(b.sd);
	}
}

#define RUN(h7, steps) run(h7, steps, sizeof(steps) / sizeof(steps[0]))

static void registers(std_bool h7)
{
	Step steps[66];
	unsigned count = 0;
	for (unsigned offset = 0; offset <= FIFO; offset += 4) {
		uint32 value = 0x12000020 + offset;
		if (offset == DLEN) {
			value = 0x100001;
		}
		steps[count++] = (Step)W(offset, value);
	}
	for (unsigned offset = 0; offset <= FIFO; offset += 4) {
		uint32 value = steps[offset / 4].value;
		if (offset == RESPCMD || offset == DCOUNT || offset == STA || offset == ICR ||
		    (!h7 && (offset == COUNT || offset == FIFO))) {
			value = 0;
		}
		steps[count++] = (Step)R(offset, value);
	}
	run(h7, steps, count);
}

static void commands(std_bool h7)
{
	uint32 short_cmd = h7 ? H : F;
	Step steps[] = {
		W(ARG, 0x1aa), E(CMD, short_cmd | 8, "C"), R(RESPCMD, 8), R(RESP1, 0x1aa),
		R(STA, REPLY), IRQ(1), E(MASK, 0xff, "I"), T("A"), E(MASK, 0xff, "A"),
		E(CMD, (h7 ? 0x1000 : 0x400), "CI"), R(STA, SENT | REPLY),
		E(CMD, short_cmd | 63, "CI"), R(STA, SENT | REPLY | TIMEOUT),
		E(ICR, REPLY, "A"), E(ICR, TIMEOUT, "A"), IRQ(0), T("AI"),
		E(ICR, SENT, ""), R(STA, 0), E(CMD, (h7 ? 0x1300 : 0x4c0) | 2, "CI"),
		R(RESPCMD, 63), R(RESP4, 0x11223347), E(ICR, REPLY, ""),
		W(RESP1, 0x76543210), R(RESP1, 0x76543210),
		E(CMD, (h7 ? 0x1200 : 0x480) | 8, "CI"), R(STA, SENT),
		R(CMD, (h7 ? 0x1200 : 0x480) | 8)
	};
	RUN(h7, steps);
}

static void permission(std_bool h7)
{
	uint32 cmd = h7 ? H | TRANS : F;
	Step steps[] = {
		W(DLEN, 8), W(DCTRL, 3), W(BANK0, RAM), W(IDMA, 1),
		E(CMD, cmd | 17, "C"), R(DCOUNT, 8), E(CMD, (h7 ? H : F) | 13, "C"),
		LATE, T(""), R(STA, REPLY | 8), R(DCOUNT, 8), W(ICR, 8),
		E(CMD, cmd | 17, "C"), E(CMD, (h7 ? H : F) | 63, "C"),
		W(ICR, TIMEOUT), DUE, T(h7 ? "rmD" : "rD"), R(DCOUNT, 0)
	};
	RUN(h7, steps);
}

static const Step receive[] = {
	W(DLEN, 12), E(CMD, F | 17, "C"), R(COUNT, 0), W(DCTRL, 3), R(STA, REPLY),
	W(CLK, 8), LATE, T("rD"), R(STA, REPLY | END | RX), R(COUNT, 3),
	R(FIFO, 0x04030201), R(COUNT, 2), R(FIFO, 0x08070605), R(FIFO, 0x0c0b0a09),
	R(COUNT, 0), W(ICR, 0x100), W(ICR, 0x400), W(ICR, REPLY),
	W(DLEN, 7), E(CMD, F | 17, "C"), DUE, T("rD"),
	R(FIFO, 0x04030201), R(COUNT, 1), R(FIFO, 0x070605), R(COUNT, 0)
};

static const Step transmit[] = {
	W(DLEN, 16), W(DCTRL, 1), E(CMD, F | 24, "C"), R(STA, REPLY | TX),
	W(FIFO, 0x04030201), W(FIFO, 0x08070605), R(COUNT, 2),
	W(FIFO, 0x0c0b0a09), W(FIFO, 0x100f0e0d), R(STA, REPLY), LATE,
	T("wD"), R(STA, REPLY | END), R(COUNT, 0), {CARD_BYTE, 15, 16, ""},
	W(DLEN, 8), E(CMD, F | 24, "C"), W(FIFO, 0x14131211), W(DLEN, 20),
	W(FIFO, 0x18171615), R(COUNT, 2), DUE, T("wD"), {CARD_BYTE, 7, 24, ""},
	W(DLEN, 16), E(CMD, F | 24, "C"), W(FIFO, 0x14131211), W(DLEN, 6),
	W(FIFO, 0x28272625), R(COUNT, 2), DUE, T("wD"),
	{CARD_BYTE, 5, 38, ""}, {CARD_BYTE, 6, 23, ""},
	W(DLEN, 8), E(CMD, F | 24, "C"), W(DLEN, 0), W(FIFO, 1), W(DCTRL, 0),
	R(STA, REPLY | END | 0x80000), R(FIFO, 0), R(STA, REPLY | END)
};

static const Step requests[] = {
	W(DLEN, 16), W(DCTRL, 9), WORDS(4), E(CMD, F | 24, "CXx"), R(COUNT, 4),
	DUE, T("wD"), {CARD_BYTE, 15, 0xaf, ""}, W(DCTRL, 11), E(CMD, F | 17, "C"), R(COUNT, 0),
	DUE, T("rDRL"), R(COUNT, 0), {RAM_BYTE, 15, 0xaf, ""},
	W(DLEN, 36), WORDS(9), E(CMD, F | 17, "C"), {DELAY, 0, 100, ""}, T(""),
	R(COUNT, 0), DUE, T("rDRL"), {RAM_BYTE, 35, 36, ""}
};

static const Step stale[] = {
	W(DLEN, 16), W(DCTRL, 9), WORDS(2), E(CMD, F | 24, "CX"),
	W(DLEN, 8), E(DCTRL, 9, "x"), WORDS(0), E(DCTRL, 8, "R"), R(STA, REPLY | RX),
	R(FIFO, 0xa3a2a1a0), {READ, FIFO, 0xa7a6a5a4, "L"},
	W(DLEN, 8), W(DCTRL, 11), WORDS(1), E(CMD, F | 17, "C"),
	DUE, T("rDR"), R(COUNT, 1), {READ, FIFO, 0x08070605, "L"}
};

static const Step idma[] = {
	W(DLEN, 8), W(DCTRL, 3), W(IDMA, 3), W(BANK1, RAM + 64),
	E(CMD, H | TRANS | 17, "C"), R(STA, REPLY), W(CMD, 0), W(BANK0, RAM),
	R(STA, REPLY | ACTIVE), W(DLEN, 12), W(BANK0, RAM + 4), LATE, T("rmD"),
	{RAM_BYTE, 4, 1, ""}, {RAM_BYTE, 15, 12, ""}, {RAM_BYTE, 64, 0xe0, ""},
	R(IDMA, 3), R(DCTRL, 3), R(STA, REPLY | END), W(ICR, 0x100), W(ICR, 0x400),
	W(DLEN, 8), E(CMD, H | 24, "C"), W(DCTRL, 1), W(DCTRL, 0),
	R(STA, REPLY | ACTIVE), DUE, T("MwD"), R(STA, REPLY | END), {CARD_BYTE, 7, 8, ""},
	W(DCTRL, 3), E(CMD, H | TRANS | 17, "C"), W(ARG, 4), E(CMD, H | 17, "C"),
	R(STA, REPLY | END | ACTIVE), DUE, T("rmD"), {RAM_BYTE, 4, 5, ""},
	W(ICR, 0x100), W(ICR, 0x400), E(CMD, H | TRANS | 17, "C"),
	E(CMD, H | STOP | 12, "C"), R(STA, REPLY | 0x800), T(""),
	W(ICR, 0x800), W(DLEN, 0), E(CMD, H | TRANS | 17, "C"), R(STA, REPLY),
	W(DLEN, 8), {FAULT, 0, 1, ""}, DUE, T("rmD"), R(STA, REPLY | END)
};

static const Step seen[] = {
	W(DLEN, 8), W(DCTRL, 3), W(BANK0, RAM), W(IDMA, 1), W(MASK, ACTIVE), IRQ(1),
	E(CMD, H | TRANS | 17, "CIA"), W(IDMA, 0), E(IDMA, 1, "A"),
	W(IDMA, 0), T(""), E(IDMA, 1, "I"), T("A"), IRQ(0), T("AI"), DUE, T("rmD")
};

static const Step blocks[] = {
	W(DLEN, 1024), W(DCTRL, 3), W(BANK0, RAM), W(IDMA, 1),
	E(CMD, H | TRANS | 18, "C"), {DELAY, 0, 4197, ""}, T(""), R(STA, REPLY | ACTIVE),
	R(DCOUNT, 1024), DUE, T("rmD"), R(STA, REPLY | END), {RAM_BYTE, 1023, 0, ""}
};

static const Step no_fifo[] = {
	W(DLEN, 8), W(DCTRL, 3), E(CMD, H | TRANS | 17, "C"), W(FIFO, 0x55667788),
	R(FIFO, 0x55667788), R(STA, REPLY), W(IDMA, 1), R(STA, REPLY),
	{BYTE, ARG + 1, 0xaa, ""}, R(ARG, 0xaa00), W(POWER, 3), W(BANK0, RAM),
	R(STA, REPLY | ACTIVE), W(POWER, 0), R(POWER, 0), DUE, T("rmD")
};

static void fifo_storage(void)
{
	Host a = {0}, b = {0};
	StateBuffer buffer = {0}, before = {0}, after = {0};
	start(&a, FALSE, FALSE);
	start(&b, FALSE, TRUE);
	write_at(&a, DLEN, 8);
	write_at(&a, DCTRL, 1);
	write_at(&a, CMD, F | 24);
	write_at(&a, FIFO, 0x01020304);
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);
	model->state->fields(a.sd, &io);
	TEST_CHECK(buffer.size >= 12 && buffer.data[buffer.size - 12] == 8);
	TEST_CHECK(buffer.data[buffer.size - 8] == 4);
	buffer.data[buffer.size - 8] = 9;
	buffer.expect_refusal = 1;
	write_at(&b, DLEN, 7);
	write_at(&b, DCTRL, 3);
	write_at(&b, CMD, F | 17);
	b.bus.clock += 1000;
	TEST_CHECK(read_at(&b, FIFO) == 0x04030201);
	b.checking = TRUE;
	io = state_io(&before, ATHRILL_STATE_SAVE);
	model->state->fields(b.sd, &io);
	TEST_CHECK(before.size >= 7 && before.data[before.size - 7] == 3);
	TEST_CHECK(!memcmp(before.data + before.size - 3, (uint8[]){5, 6, 7}, 3));
	io = state_io(&buffer, ATHRILL_STATE_CHECK);
	model->state->fields(b.sd, &io);
	TEST_CHECK(buffer.refused);
	io = state_io(&after, ATHRILL_STATE_SAVE);
	model->state->fields(b.sd, &io);
	TEST_CHECK(before.size == after.size && !memcmp(before.data, after.data, before.size));
	free(before.data);
	free(after.data);
	free(buffer.data);
	model->destroy(a.sd);
	model->destroy(b.sd);
}

int main(void)
{
	for (int h7 = 0; h7 <= 1; h7++) {
		registers(h7);
		commands(h7);
		permission(h7);
	}
	RUN(FALSE, receive);
	RUN(FALSE, transmit);
	RUN(FALSE, requests);
	RUN(FALSE, stale);
	RUN(TRUE, idma);
	RUN(TRUE, seen);
	RUN(TRUE, blocks);
	RUN(TRUE, no_fifo);
	fifo_storage();
	return 0;
}
