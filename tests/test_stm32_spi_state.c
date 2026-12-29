/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum { BASE = 0x40013400, CR1 = 0, CR2 = 4, DR = 12, CFG1 = 8, CFG2 = 12,
	IER = 16, SR = 20, IFCR = 24, TXDR = 32, RXDR = 48 };
enum { NONE, READ_PORT, WRITE_PORT, CLEAR_ENABLE };

typedef struct Host Host;

typedef struct {
	Host *host;
	uint32 index;
	AthrillDeviceGpioEdge edge;
	void *context;
	std_bool selected;
} Chip;

struct Host {
	const AthrillDeviceModelOps *model;
	void *spi;
	Chip chips[2];
	std_bool checking, restoring, active;
	unsigned service;
	uint64 clock;
	uint64 calls[64][4];
	unsigned count;
};

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static void record(Host *h, char op, uint32 index, uint32 value)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count++];
	call[0] = op;
	call[1] = h->clock;
	call[2] = index;
	call[3] = value;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	record(h, 'C', 0, 0);
	return h->clock;
}

static void end_batch(void *context)
{
	record(host(context), 'B', 0, 0);
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	Host *h = host(context);
	record(h, 'A', line.value, h->active);
	return h->active;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	record(host(context), 'I', line.value, high);
	TEST_CHECK(high);
	return 0;
}

static void wake(void *context)
{
	record(host(context), 'W', 0, 0);
}

static void select_chip(void *context, std_bool selected)
{
	Chip *chip = context;
	record(host(chip->host), selected ? 'S' : 'D', chip->index, selected);
	TEST_CHECK(chip->selected != selected);
	chip->selected = selected;
}

static uint8 exchange(void *context, uint8 byte)
{
	Chip *chip = context;
	record(host(chip->host), 'E', chip->index, byte);
	TEST_CHECK(chip->selected);
	return byte ^ (chip->index ? 0x5a : 0xa5);
}

static sint32 child(void *context, uint32 index, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceSpiPeripheralOps peripheral = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(peripheral), select_chip, exchange
	};
	Host *h = host(context);
	if (index >= 2) {
		return -1;
	}
	*ops = &peripheral;
	*instance = &h->chips[index];
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "cs-gpios"));
	line->value = index;
	return 0;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	Chip *chip = &host(context)->chips[line.value];
	chip->edge = edge;
	chip->context = instance;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)host(context);
	TEST_CHECK(!name && index == 0);
	line->value = 84;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "reg"));
	*value = index ? 0x400 : BASE;
	return 0;
}

static uint32 read_at(Host *h, uint32 offset, uint32 size)
{
	uint64 value;
	TEST_CHECK(h->model->mmio->read(h->spi, BASE + offset, size, &value) == 0);
	return (uint32)value;
}

static void write_at(Host *h, uint32 offset, uint32 size, uint32 value)
{
	TEST_CHECK(h->model->mmio->write(h->spi, BASE + offset, size, value) == 0);
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	Host *h = host(context);
	std_bool rx = !strcmp(name, "rx");
	std_bool h7 = h->model == &athrill_device_stm32h7_spi_model;
	TEST_CHECK(rx || !strcmp(name, "tx"));
	record(h, rx ? (high ? 'R' : 'r') : (high ? 'T' : 't'), 0, high);
	if (!high || h->service == NONE || (h->service == WRITE_PORT) == rx) {
		return 0;
	}
	unsigned service = h->service;
	h->service = NONE;
	if (service == WRITE_PORT) {
		write_at(h, h7 ? TXDR : DR, 2, 0x2211);
	} else {
		uint32 value = read_at(h, h7 ? RXDR : DR, 1);
		record(h, 'V', 0, value);
		if (service == CLEAR_ENABLE) {
			write_at(h, h7 ? CFG1 + 1 : CR2, 1, 0);
		}
	}
	return 0;
}

static void start(Host *h, const AthrillDeviceModelOps *model, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {.get_u32 = property};
	static const AthrillDeviceNode node = {.path = "/spi", .ops = &node_ops};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .time_now = now, .end_batch = end_batch,
		.irq_set = irq, .irq_is_active = active
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .get_gpio = gpio, .watch_gpio = watch,
		.get_spi_peripheral = child, .dma_request = dma, .request_tick = wake
	};
	AthrillDeviceCreateArgs create = {&target, h, &node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->model = model;
	h->restoring = restore;
	for (unsigned i = 0; i < 2; i++) {
		h->chips[i].host = h;
		h->chips[i].index = i;
	}
	TEST_CHECK(model->validate(&node, NULL, 0) == 0);
	TEST_CHECK(model->create(&create, &h->spi) == 0);
	TEST_CHECK(model->connect(h->spi, &connect) == 0);
	TEST_CHECK(model->reset(h->spi) == 0);
	TEST_CHECK(h->count == 0);
}

static void restore(Host *a, Host *b)
{
	start(b, a->model, TRUE);
	b->clock = a->clock;
	b->active = a->active;
	b->service = a->service;
	for (unsigned i = 0; i < 2; i++) {
		b->chips[i].selected = a->chips[i].selected;
	}
	a->checking = b->checking = TRUE;
	state_check(a->model->state, a->spi, b->spi);
	a->checking = b->checking = b->restoring = FALSE;
}

typedef struct {
	enum { WRITE, READ, PIN, SERVICE, ACTIVE, RESET } op;
	uint32 offset, size, value;
	/* C clock, E exchange, S/D select, B end_batch, A active, I IRQ.
	 * R/T raise RX/TX, r/t lower them, V returns the nested read. */
	const char *calls;
	const uint8 *wire;
} Step;

static void step(Host *h, Step s)
{
	h->clock++;
	h->count = 0;
	switch (s.op) {
	case WRITE:
		write_at(h, s.offset, s.size, s.value);
		break;
	case READ: {
		uint32 value = read_at(h, s.offset, s.size);
		if (value != s.value) {
			fprintf(stderr, "%s step %llu register %x expected %x, got %x\n", h->model->model_name,
				(unsigned long long)h->clock, s.offset, s.value, value);
		}
		TEST_CHECK(value == s.value);
		break;
	}
	case PIN: {
		Chip *chip = &h->chips[s.offset];
		chip->edge(chip->context, s.value);
		break;
	}
	case SERVICE:
		h->service = s.value;
		break;
	case ACTIVE:
		h->active = s.value;
		break;
	case RESET:
		TEST_CHECK(h->model->reset(h->spi) == 0);
		break;
	}
	if (s.wire) {
		unsigned n = 0;
		for (unsigned i = 0; i < h->count; i++) {
			if (h->calls[i][0] == 'E') {
				TEST_CHECK(h->calls[i][3] == s.wire[n++]);
			}
		}
		TEST_CHECK(n == s.size);
	}
	if (s.calls) {
		char calls[sizeof(h->calls) / sizeof(h->calls[0]) + 1];
		for (unsigned i = 0; i < h->count; i++) {
			calls[i] = (char)h->calls[i][0];
		}
		calls[h->count] = '\0';
		if (strcmp(calls, s.calls)) {
			fprintf(stderr, "%s step %llu expected %s, got %s\n", h->model->model_name,
				(unsigned long long)h->clock, s.calls, calls);
		}
		TEST_CHECK(!strcmp(calls, s.calls));
	}
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(a->service == b->service);
	for (unsigned i = 0; i < 2; i++) {
		TEST_CHECK(a->chips[i].selected == b->chips[i].selected);
	}
	StateBuffer first = {0}, second = {0};
	AthrillStateIo io = state_io(&first, ATHRILL_STATE_SAVE);
	a->model->state->fields(a->spi, &io);
	io = state_io(&second, ATHRILL_STATE_SAVE);
	b->model->state->fields(b->spi, &io);
	TEST_CHECK(first.size == second.size);
	TEST_CHECK(!memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

static void run(const AthrillDeviceModelOps *model, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, model, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b);
		}
		model->destroy(a.spi);
		model->destroy(b.spi);
	}
}

static const Step f7[] = {
	{PIN, 0, 0, 0, "CS"},
	{SERVICE, 0, 0, WRITE_PORT, ""},
	{WRITE, CR2, 4, 0x702, "T"},
	{WRITE, CR1, 4, 0x40, ""},
	{READ, DR, 2, 0, "B"},
	{WRITE, CR2, 4, 0x17e0, "t"},
	{WRITE, DR, 1, 0x12, "CE"},
	{WRITE, CR1, 4, 0, ""},
	{READ, DR, 1, 0, "B"},
	{WRITE, CR1, 4, 0xc0, ""},
	{WRITE, CR2, 4, 0xf00, ""},
	{WRITE, DR, 2, 0x1234, "CECE", (const uint8[]){0x12, 0x34}},
	{READ, DR, 1, 0xb791, "B"},
	{WRITE, CR2, 4, 0x300, ""},
	{WRITE, DR, 1, 0xfa, "CE"},
	{READ, DR, 1, 0x5f, "B"},
	{WRITE, CR2, 4, 0x100, ""},
	{READ, CR2, 4, 0x100, "B"},
	{WRITE, CR2, 4, 0x6703, "T"},
	{WRITE, DR, 2, 0x2211, "CECER"},
	{READ, DR, 2, 0x87b4, "Br"},
	{WRITE, DR, 2, 0x4433, "CECER"},
	{READ, DR, 1, 0x96, "Br"},
	{READ, 8, 4, 0x202, "B"},
	{READ, DR, 1, 0xe1, "B"},
	{WRITE, CR2, 4, 0x17e0, "t"},
	{WRITE, DR, 1, 1, "CE"},
	{WRITE, DR, 1, 2, "CE"},
	{WRITE, DR, 1, 3, "CE"},
	{WRITE, CR2, 4, 0xf00, ""},
	{WRITE, DR, 2, 0x1234, "CECE"},
	{READ, DR, 2, 0xa7a4, "B"},
	{WRITE, DR, 2, 0x5678, "CECE"},
	{READ, DR, 2, 0x91a6, "B"},
	{READ, DR, 2, 0xf3dd, "B"},
	{PIN, 1, 0, 0, "CS"},
	{WRITE, DR, 2, 0x1234, "CECE"},
	{PIN, 0, 0, 1, "CD"},
	{WRITE, DR, 2, 0x1234, "CECE"},
	{READ, DR, 2, 0xb791, "B"},
	{READ, DR, 2, 0x486e, "B"},
	{RESET, 0, 0, 0, "CD"}
};

static const Step h7[] = {
	{PIN, 0, 0, 0, "CS"},
	{WRITE, CR2, 4, 2, ""},
	{SERVICE, 0, 0, WRITE_PORT, ""},
	{WRITE, CFG1, 4, 0x8007, ""},
	{WRITE, CR1, 4, 0x201, "TCECEt"},
	{READ, RXDR, 2, 0x87b4, "B"},
	{WRITE, CR1, 4, 1, ""},
	{WRITE, IFCR, 4, 0x18, ""},
	{WRITE, CFG1, 4, 0x4027, ""},
	{WRITE, IER, 4, 4, ""},
	{WRITE, TXDR, 1, 0x11, "CER"},
	{READ, SR, 4, 3, "B"},
	{READ, RXDR, 2, 0xffb4, "Br"},
	{READ, RXDR, 4, 0xffffffff, "B"},
	{WRITE, CR1, 4, 0x10001, ""},
	{WRITE, CFG1, 4, 15, ""},
	{WRITE, TXDR, 2, 0x1234, "CECE", (const uint8[]){0x12, 0x34}},
	{READ, RXDR, 1, 0x91, "B"},
	{WRITE, CFG2, 4, 0x800000, ""},
	{WRITE, TXDR, 2, 0x1234, "CECE", (const uint8[]){0x2c, 0x48}},
	{READ, RXDR, 4, 0xffb791b7, "B"},
	{WRITE, CFG2, 4, 0, ""},
	{WRITE, CFG1, 4, 23, ""},
	{WRITE, TXDR, 4, 0x44332211, "CECECECE", (const uint8[]){0x11, 0x22, 0x33, 0x44}},
	{READ, RXDR, 4, 0xe19687b4, "B"},
	{WRITE, CFG1, 4, 31, ""},
	{READ, CFG1, 4, 31, "B"},
	{WRITE, CFG1, 4, 7, ""},
	{WRITE, CR2, 4, 4, ""},
	{WRITE, CR1, 4, 0x201, ""},
	{WRITE, IER, 4, 0x16, ""},
	{WRITE, IER, 4, 0, ""},
	{READ, IER, 4, 0, "B"},
	{WRITE, IER, 4, 0x1e, ""},
	{WRITE, TXDR, 2, 0x2211, "CECE"},
	{READ, SR, 4, 0x20003, "B"},
	{WRITE, CR2, 4, 7, ""},
	{READ, SR, 4, 0x20003, "B"},
	{WRITE, CR1, 4, 1, ""},
	{WRITE, TXDR, 1, 0x33, "CE"},
	{READ, SR, 4, 0x20003, "B"},
	{WRITE, CR2, 4, 1, ""},
	{WRITE, CR1, 4, 0x201, ""},
	{WRITE, TXDR, 1, 0x44, "CEI"},
	{READ, IER, 4, 0x1e, "B"},
	{READ, SR, 4, 0x101b, "B"},
	{ACTIVE, 0, 0, 1, ""},
	{WRITE, IFCR, 4, 0x10, "A"},
	{READ, SR, 4, 0x100b, "B"},
	{WRITE, IER, 4, 8, "A"},
	{ACTIVE, 0, 0, 0, ""},
	{WRITE, IER, 4, 8, "AI"},
	{WRITE, IFCR, 4, 8, ""},
	{READ, SR, 4, 3, "B"},
	{WRITE, CR1, 4, 0x201, ""},
	{WRITE, TXDR, 1, 0x55, "CEI"},
	{WRITE, IFCR, 4, 8, ""},
	{READ, SR, 4, 0x13, "B"},
	{WRITE, CR1, 4, 0x201, ""},
	{READ, SR, 4, 0x10003, "B"},
	{WRITE, TXDR, 1, 0x77, "CEI"},
	{WRITE, IFCR, 4, 8, ""},
	{WRITE, IFCR, 4, 0x10, ""},
	{WRITE, CR2, 4, 5, ""},
	{WRITE, CR1, 4, 0x201, ""},
	{WRITE, TXDR, 1, 0x66, "CE"},
	{WRITE, CR1, 4, 0x601, "I"},
	{READ, SR, 4, 0x803, "B"},
	{READ, CR1, 4, 1, "B"},
	{WRITE, IFCR, 4, 0x800, ""},
	{READ, SR, 4, 3, "B"},
	{READ, RXDR, 4, 0xe19687b4, "B"},
	{READ, RXDR, 2, 0xd2f0, "B"},
	{READ, RXDR, 1, 0xc3, "B"},
	{WRITE, CR2, 4, 0, "I"},
	{WRITE, IER, 4, 0, ""},
	{WRITE, CR1, 4, 0x10000, ""},
	{READ, CR1, 4, 0x10000, "B"},
	{WRITE, CR1, 4, 1, ""},
	{WRITE, IER, 4, 2, ""},
	{WRITE, TXDR, 4, 0x04030201, "CECECECE"},
	{READ, SR, 4, 0x1003, "B"},
	{WRITE, TXDR, 2, 0x0605, "CECE"},
	{WRITE, TXDR, 1, 7, "CE"},
	{WRITE, CFG1, 4, 15, ""},
	{WRITE, TXDR, 2, 0x1234, "CECE"},
	{READ, SR, 4, 0x1003, "B"},
	{READ, RXDR, 2, 0xa7a4, "B"},
	{WRITE, TXDR, 2, 0x5678, "CECE"},
	{READ, RXDR, 4, 0xa3a0a1a6, "B"},
	{READ, RXDR, 4, 0xf3dd91a2, "B"},
	{PIN, 1, 0, 0, "CS"},
	{PIN, 0, 0, 1, "CD"},
	{WRITE, TXDR, 2, 0x1234, "CECE"},
	{READ, RXDR, 2, 0x486e, "B"},
	{RESET, 0, 0, 0, "CD"}
};

static void requests(const AthrillDeviceModelOps *model, std_bool h7)
{
	uint32 enable = h7 ? CFG1 : CR2;
	uint32 format = h7 ? 7 : 0x1700;
	uint32 rx = h7 ? 0x4000 : 1;
	uint32 tx = h7 ? 0x8000 : 2;
	uint32 data = h7 ? TXDR : DR;
	uint32 port = h7 ? RXDR : DR;
	uint32 status = h7 ? SR : 8;
	Step steps[] = {
		{PIN, 0, 0, 0, "CS"},
		{WRITE, CR1, 4, h7 ? 0x201 : 0x40, ""},
		{WRITE, enable, 4, format | rx | tx, "T"},
		{WRITE, data, 1, 0x12, "CER"},
		{READ, status, 4, h7 ? 0x1003 : 0x203, "B"},
		{READ, port, 1, 0xb7, "Br"},
		{WRITE, enable, 4, format, "t"},
		{WRITE, data, 1, 0x12, "CE"},
		{SERVICE, 0, 0, READ_PORT, ""},
		{WRITE, enable, 4, format | rx | tx, "RBrTV"},
		{WRITE, enable, 4, format, "t"},
		{WRITE, data, 1, 0x12, "CE"},
		{SERVICE, 0, 0, CLEAR_ENABLE, ""},
		{WRITE, enable, 4, format | rx | tx, "RBrTVtT"},
		{READ, 0x100, 4, 0, "Bt"},
		{READ, status, 4, h7 ? 0x1002 : 2, "B"},
		{WRITE, enable, 4, format, ""},
		{SERVICE, 0, 0, WRITE_PORT, ""},
		{WRITE, enable, 4, format | rx | tx, "TCECER"},
		{READ, port, 1, 0xb4, "B"},
		{READ, port, 1, 0x87, "Br"},
		{WRITE, enable, 4, format, "t"},
		{PIN, 0, 0, 1, "CD"}
	};
	run(model, steps, sizeof(steps) / sizeof(steps[0]));
}

static void registers(const AthrillDeviceModelOps *model, std_bool h7)
{
	Step steps[42];
	size_t count = 0;
	uint32 end = h7 ? 0x54 : 0x24;
	for (uint32 offset = 0; offset < end; offset += 4) {
		uint32 value = 0x12345678 + offset;
		if (offset == CR1) {
			value = h7 ? 0x12345001 : 0x12345640;
		}
		steps[count++] = (Step){WRITE, offset, 4, value, NULL};
	}
	for (uint32 offset = 0; offset < end; offset += 4) {
		uint32 value = steps[offset / 4].value;
		if (h7 && (offset == IFCR || offset == TXDR)) {
			value = 0;
		}
		if (offset == (h7 ? SR : 8)) {
			value = h7 ? 3 : 0x403;
		}
		if (offset == (h7 ? RXDR : DR)) {
			value = h7 ? 0xffffffff : 0xffff;
		}
		steps[count++] = (Step){READ, offset, 4, value, NULL};
	}
	run(model, steps, count);
}

static void fifo_limit(const AthrillDeviceModelOps *model, std_bool h7)
{
	Host h = {0}, other = {0};
	StateBuffer buffer = {0};
	uint32 depth = h7 ? 8 : 4;
	uint32 offset = h7 ? 68 : 28;
	start(&h, model, FALSE);
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h.spi, &io);
	size_t empty = buffer.size;
	buffer.data[offset] = (uint8)(depth + 1);
	buffer.expect_refusal = 1;
	io = state_io(&buffer, ATHRILL_STATE_CHECK);
	model->state->fields(h.spi, &io);
	TEST_CHECK(buffer.refused);
	h.chips[0].edge(h.chips[0].context, FALSE);
	write_at(&h, CR1, 4, h7 ? 1 : 0x40);
	write_at(&h, h7 ? TXDR : DR, 1, 0x10);
	TEST_CHECK(read_at(&h, h7 ? RXDR : DR, 1) == 0xb5);
	for (uint32 i = 0; i < depth; i++) {
		write_at(&h, h7 ? TXDR : DR, 1, i);
	}
	io = state_io(&buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h.spi, &io);
	TEST_CHECK(buffer.size == empty + depth);
	TEST_CHECK(buffer.data[offset] == depth);
	for (uint32 i = 0; i < depth; i++) {
		TEST_CHECK(buffer.data[offset + 4 + i] == (i ^ 0xa5));
	}
	/* A load into a ring already at slot one must also start at slot zero. */
	start(&other, model, TRUE);
	write_at(&other, CR1, 4, h7 ? 1 : 0x40);
	write_at(&other, h7 ? TXDR : DR, 1, 0x10);
	TEST_CHECK(read_at(&other, h7 ? RXDR : DR, 1) == 0xff);
	other.chips[0].selected = TRUE;
	h.checking = other.checking = TRUE;
	state_check(model->state, h.spi, other.spi);
	model->destroy(other.spi);
	free(buffer.data);
	model->destroy(h.spi);
}

int main(void)
{
	const AthrillDeviceModelOps *f = &athrill_device_stm32_spi_model;
	const AthrillDeviceModelOps *h = &athrill_device_stm32h7_spi_model;
	run(f, f7, sizeof(f7) / sizeof(f7[0]));
	run(h, h7, sizeof(h7) / sizeof(h7[0]));
	requests(f, FALSE);
	requests(h, TRUE);
	registers(f, FALSE);
	registers(h, TRUE);
	fifo_limit(f, FALSE);
	fifo_limit(h, TRUE);
	return 0;
}
