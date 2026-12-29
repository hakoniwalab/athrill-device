/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	DMA = 0x40026000, MUX = 0x40020800, PORT = 0x40004824, RAM = 0x20000000,
	CR = 0x10, NDTR = 0x14, PAR = 0x18, M0AR = 0x1c, M1AR = 0x20, FCR = 0x24,
	EN = 1, TEIE = 4, HTIE = 8, TCIE = 16, TX = 64, CIRC = 256, PINC = 512, MINC = 1024,
	P16 = 1 << 11, P32 = 2 << 11, M16 = 1 << 13, M32 = 2 << 13, CH = 3 << 25,
	TE = 8, HT = 16, TC = 32,
	S5 = 5 * 0x18
};

typedef struct {
	uint64 op, address, size, value;
} Call;

typedef struct {
	uint8 ram[64];
	uint32 port, reads, writes, interrupts;
	uint64 clock;
	Call calls[64];
	unsigned count;
} Bus;

typedef struct Board Board;

typedef struct {
	Board *board;
	const AthrillDeviceModelOps *model;
	const AthrillDeviceDmaProviderOps *provider;
	void *device;
	uint32 base;
} Device;

struct Board {
	Device dma, mux;
	std_bool checking, restoring;
	Bus bus;
};

static Board *target(void *context)
{
	Board *b = context;
	TEST_CHECK(!b->checking);
	return b;
}

static Device *device(void *context)
{
	Device *d = context;
	(void)target(d->board);
	return d;
}

static void record(Board *b, uint64 op, uint64 address, uint64 size, uint64 value)
{
	Bus *bus = &b->bus;
	TEST_CHECK(bus->count < sizeof(bus->calls) / sizeof(bus->calls[0]));
	bus->calls[bus->count++] = (Call){op, address, size, value};
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static uint64 now(void *context)
{
	Board *b = target(context);
	record(b, 'T', 0, 0, b->bus.clock);
	return b->bus.clock;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	Board *b = target(context);
	record(b, 'I', line.value, 0, high);
	b->bus.interrupts++;
	return 0;
}

static void request(Device *d, uint32 stream, uint32 channel, std_bool high)
{
	AthrillDeviceDmaRequestLine line = { .cell_count = 2, .cells = {stream, channel} };
	TEST_CHECK(!d->provider->request(d->device, &line, high));
}

static sint32 forward(void *context, const AthrillDeviceDmaRequestLine *line, std_bool high)
{
	Board *b = target(context);
	TEST_CHECK(line->requester == 2 && line->cell_count == 2 && line->index == line->cells[0]);
	record(b, 'D', line->cells[0], line->cells[1], high);
	return b->dma.provider->request(b->dma.device, line, high);
}

static sint32 master(void *context, uint32 index, const AthrillDeviceDmaProviderOps **ops,
	void **instance, AthrillDeviceNodeId *id, uint32 *count)
{
	static const AthrillDeviceDmaProviderOps provider = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(provider), forward
	};
	Board *b = device(context)->board;
	record(b, 'M', index, 0, 0);
	if (index) {
		return -1;
	}
	*ops = &provider;
	*instance = b;
	*id = 1;
	*count = 8;
	return 0;
}

static void lower(Board *b)
{
	if (b->mux.device) {
		request(&b->mux, 0, 42, FALSE);
	} else {
		request(&b->dma, 0, 3, FALSE);
	}
}

static uint32 bus_value(const void *data, uint32 size)
{
	if (size == 1) {
		return *(const uint8 *)data;
	}
	if (size == 2) {
		return *(const uint16 *)data;
	}
	return *(const uint32 *)data;
}

static sint32 read_memory(void *context, uint64 address, void *data, uint32 size)
{
	Board *b = target(context);
	if (address == PORT) {
		uint32 value = ++b->bus.reads;
		if (size == 1) {
			*(uint8 *)data = (uint8)value;
		} else if (size == 2) {
			*(uint16 *)data = (uint16)value;
		} else {
			*(uint32 *)data = value;
		}
	} else if (address == UINT32_MAX && size == 1) {
		*(uint8 *)data = 0x5a;
	} else if (address >= RAM && address + size <= RAM + sizeof(b->bus.ram)) {
		memcpy(data, b->bus.ram + (address - RAM), size);
	} else {
		record(b, 'R', address, size, 0);
		return -1;
	}
	record(b, 'R', address, size, bus_value(data, size));
	if (address == PORT) {
		lower(b);
	}
	return 0;
}

static sint32 write_memory(void *context, uint64 address, const void *data, uint32 size)
{
	Board *b = target(context);
	uint32 value = bus_value(data, size);
	record(b, 'W', address, size, value);
	if (address == PORT) {
		b->bus.port = value;
		b->bus.writes++;
		lower(b);
	} else if (address >= RAM && address + size <= RAM + sizeof(b->bus.ram)) {
		memcpy(b->bus.ram + (address - RAM), data, size);
	} else if (address != UINT32_MAX) {
		return -1;
	}
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	Device *d = device(context);
	if (index != 0) {
		return -1;
	}
	if (!strcmp(name, "reg")) {
		*value = d->base;
	} else if (!strcmp(name, "dma-channels")) {
		*value = 16;
	} else {
		return -1;
	}
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)device(context);
	(void)name;
	line->value = 11 + index;
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	Device *d = device(context);
	TEST_CHECK(instance == d->device);
	d->provider = ops;
	return 0;
}

static void start(Board *b, Device *d, uint32 base, const AthrillDeviceModelOps *model, const char *name)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = now, .irq_set = irq, .memory_read = read_memory, .memory_write = write_memory,
		.restoring = restoring
	};
	static const AthrillDeviceNodeOps node_ops = {.get_u32 = property};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .dma_provide = provide,
		.get_dma_master = master
	};
	d->board = b;
	d->model = model;
	d->base = base;
	AthrillDeviceNode node = {base == DMA ? 1U : 2U, "/test", name, &node_ops, d};
	AthrillDeviceCreateArgs create = {&ops, b, &node};
	AthrillDeviceConnectArgs connect = {&resources, d};
	TEST_CHECK(!model->create(&create, &d->device));
	TEST_CHECK(!model->connect(d->device, &connect));
	TEST_CHECK(!model->reset(d->device));
}

static void open_board(Board *b, std_bool h7, std_bool restore)
{
	b->restoring = restore;
	start(b, &b->dma, DMA, &athrill_device_stm32_dma_model, "st,stm32-dma-v1");
	if (h7) {
		start(b, &b->mux, MUX, &athrill_device_stm32_dmamux_model, "st,stm32-dmamux");
	}
	for (unsigned i = 0; i < sizeof(b->bus.ram); i += 4) {
		uint32 word = 0x04030201U + i * 0x01010101U;
		memcpy(b->bus.ram + i, &word, sizeof(word));
	}
}

static void close_board(Board *b)
{
	if (b->mux.device) {
		b->mux.model->destroy(b->mux.device);
	}
	b->dma.model->destroy(b->dma.device);
}

static uint32 read_reg(const Device *d, uint32 offset)
{
	uint64 value;
	TEST_CHECK(!d->model->mmio->read(d->device, d->base + offset, 4, &value));
	return (uint32)value;
}

static void write_reg(Device *d, uint32 offset, uint32 value)
{
	TEST_CHECK(!d->model->mmio->write(d->device, d->base + offset, 4, value));
}

static void compare_device(const Device *a, const Device *b)
{
	for (unsigned offset = 0; offset < 0x400; offset += 4) {
		TEST_CHECK(read_reg(a, offset) == read_reg(b, offset));
	}
}

static void compare(const Board *a, const Board *b)
{
	TEST_CHECK(a->bus.count == b->bus.count);
	TEST_CHECK(!memcmp(a->bus.calls, b->bus.calls, a->bus.count * sizeof(Call)));
	TEST_CHECK(!memcmp(a->bus.ram, b->bus.ram, sizeof(a->bus.ram)));
	TEST_CHECK(a->bus.port == b->bus.port && a->bus.reads == b->bus.reads);
	TEST_CHECK(a->bus.writes == b->bus.writes && a->bus.interrupts == b->bus.interrupts);
	compare_device(&a->dma, &b->dma);
	if (a->mux.device) {
		compare_device(&a->mux, &b->mux);
	}
}

typedef struct {
	enum { WRITE, MUX_WRITE, LINE, MUX_LINE, READ, IRQ_COUNT, READ_COUNT, WRITE_COUNT, RAM_WORD } op;
	uint32 offset, value;
} Step;

static void step(Board *b, Step s)
{
	b->bus.count = 0;
	b->bus.clock++;
	switch (s.op) {
	case WRITE:
		write_reg(&b->dma, s.offset, s.value);
		break;
	case MUX_WRITE:
		write_reg(&b->mux, s.offset, s.value);
		break;
	case LINE:
		request(&b->dma, s.offset >> 4, s.offset & 15U, s.value);	/* stream, channel */
		break;
	case MUX_LINE:
		request(&b->mux, 0, s.offset, s.value);
		break;
	case READ: {
		uint32 value = read_reg(&b->dma, s.offset);
		if (value != s.value) {
			fprintf(stderr, "step %llu register %x got %x expected %x\n",
				(unsigned long long)b->bus.clock, s.offset, value, s.value);
		}
		TEST_CHECK(value == s.value);
		break;
	}
	case IRQ_COUNT:
		TEST_CHECK(b->bus.interrupts == s.value);
		break;
	case READ_COUNT:
		TEST_CHECK(b->bus.reads == s.value);
		break;
	case WRITE_COUNT:
		TEST_CHECK(b->bus.writes == s.value);
		break;
	case RAM_WORD: {
		uint32 value;
		memcpy(&value, b->bus.ram + s.offset, sizeof(value));
		TEST_CHECK(value == s.value);
		break;
	}
	}
}

static void run(const Step *steps, size_t count, std_bool h7)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Board a = {0}, b = {0};
		open_board(&a, h7, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		open_board(&b, h7, TRUE);
		a.bus.count = 0;
		b.bus = a.bus;
		a.checking = b.checking = TRUE;
		state_check(a.dma.model->state, a.dma.device, b.dma.device);
		if (h7) {
			state_check(a.mux.model->state, a.mux.device, b.mux.device);
		}
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b);
		}
		close_board(&a);
		close_board(&b);
	}
}

static const Step direct[] = {
	{WRITE, PAR, PORT}, {WRITE, M0AR, RAM}, {WRITE, M1AR, 0x12345678}, {WRITE, FCR, 0x85},
	{LINE, 3, 1}, {WRITE, NDTR, 1}, {WRITE, CR, CH | TX | EN}, {READ, 0, HT | TC},
	{WRITE, CR, CH | TX | TCIE | HTIE}, {IRQ_COUNT, 0, 0}, {WRITE, 8, TC}, {READ, 0, HT},
	{WRITE, 8, HT}, {WRITE, NDTR, 4}, {WRITE, CR, CH | TX | EN | MINC | M32 | HTIE | TCIE},
	{LINE, 3, 1}, {READ, NDTR, 3}, {WRITE, CR, EN | CIRC | P16 | M16 | HTIE | TCIE},
	{LINE, 0, 1}, {READ, NDTR, 3}, {LINE, 0, 0}, {WRITE, CR, CH | EN | CIRC | P16 | HTIE | TCIE},
	{LINE, 3, 1}, {READ, NDTR, 2}, {LINE, 3, 1}, {LINE, 3, 1}, {READ, NDTR, 0},
	{READ, CR, CH | EN | CIRC | P16 | HTIE | TCIE}, {LINE, 3, 1}, {WRITE_COUNT, 0, 5},
	{IRQ_COUNT, 0, 2}, {WRITE, CR, 0}, {LINE, 3, 0}, {WRITE, 8, HT | TC},
	{WRITE, NDTR, 3}, {WRITE, M0AR, RAM + 16}, {WRITE, CR, CH | EN | CIRC | MINC | M16 | HTIE | TCIE},
	{LINE, 3, 1}, {LINE, 3, 1}, {LINE, 3, 1}, {READ, NDTR, 3}, {LINE, 3, 1}, {LINE, 3, 1},
	{READ, NDTR, 1}, {IRQ_COUNT, 0, 5}, {WRITE, CR, 0}, {WRITE, 8, HT | TC},
	{WRITE, NDTR, 4}, {WRITE, M0AR, RAM + 24}, {WRITE, CR, CH | EN | M32}, {LINE, 3, 1},
	{WRITE, CR, 0}, {READ, 0, 0}, {RAM_WORD, 24, 0x1c1b1a19},
	{WRITE, NDTR, 2}, {WRITE, M0AR, RAM + 64}, {WRITE, CR, CH | EN | TEIE}, {LINE, 3, 1},
	{READ, 0, TE}, {READ, CR, CH | TEIE}, {IRQ_COUNT, 0, 6},
	{WRITE, 8, TE}, {WRITE, M0AR, UINT32_MAX}, {WRITE, NDTR, 3}, {WRITE, CR, CH | EN | MINC | TEIE},
	{LINE, 3, 1}, {LINE, 3, 1}, {READ, NDTR, 2}, {READ, 0, HT}, {READ_COUNT, 0, 9},
	{LINE, 3, 1}, {READ, NDTR, 2}, {WRITE, CR, 0}, {WRITE, 8, HT},
	{WRITE, NDTR, 2}, {WRITE, M0AR, RAM + 32}, {WRITE, CR, CH | EN | (2 << 6) | PINC | MINC},
	{READ_COUNT, 0, 10}, {LINE, 3, 1}, {LINE, 3, 1}, {READ_COUNT, 0, 12}, {READ, 0, HT | TC},
	{WRITE, 8, HT | TC}, {WRITE, M0AR, RAM + 40}, {WRITE, NDTR, 2},
	{WRITE, CR, CH | EN | CIRC | P16 | MINC}, {LINE, 3, 1}, {WRITE, CR, CH | EN},
	{LINE, 3, 1}, {READ, CR, CH}, {READ, NDTR, 2}, {READ, 0, HT | TC},
	{WRITE, 8, HT | TC}, {WRITE, M0AR, RAM + 48}, {WRITE, NDTR, 3},
	{WRITE, CR, CH | EN | TX | P32 | MINC}, {LINE, 3, 1}, {LINE, 3, 1}, {LINE, 3, 1},
	{READ, 0, HT | TC}, {WRITE_COUNT, 0, 8},
	{WRITE, 8, HT | TC}, {WRITE, M0AR, UINT32_MAX}, {WRITE, NDTR, 5},
	{WRITE, CR, CH | EN | M16 | MINC}, {LINE, 3, 1}, {LINE, 3, 1}, {LINE, 3, 1},
	{LINE, 3, 1}, {LINE, 3, 1}, {READ, NDTR, 1}, {LINE, 3, 1}, {READ, NDTR, 1}, {READ, 0, HT},
	{WRITE, CR, 0}, {WRITE, 8, HT}, {WRITE, NDTR, 1}, {WRITE, CR, CH | EN | TX | MINC | P16},
	{LINE, 3, 1}, {LINE, 3, 1}, {READ, NDTR, 1}, {READ, 0, 0}, {WRITE_COUNT, 0, 8},
	{WRITE, CR, 0}, {LINE, 3, 0},
	{WRITE, S5 + PAR, PORT}, {WRITE, S5 + M0AR, RAM + 56}, {WRITE, S5 + NDTR, 1}, {WRITE, S5 + CR, CH | EN},
	{LINE, 0x53, 1}, {READ, 4, (HT | TC) << 6}, {LINE, 0x53, 0}, {WRITE, 0xc, TC << 6}, {READ, 4, HT << 6}
};

static const Step routed[] = {
	{MUX_WRITE, 0x80, 0xff}, {MUX_WRITE, 0x84, 0x09}, {MUX_WRITE, 0x3fc, UINT32_MAX},
	{MUX_WRITE, 0, 7}, {MUX_LINE, 42, 1}, {MUX_WRITE, 0, 42}, {WRITE, PAR, PORT},
	{WRITE, M0AR, RAM + 8}, {WRITE, NDTR, 3}, {WRITE, CR, EN | MINC | M32 | HTIE | TCIE},
	{READ, NDTR, 2}, {MUX_WRITE, 0, 7}, {MUX_LINE, 42, 1}, {READ, NDTR, 2},
	{MUX_WRITE, 0, 42}, {READ, NDTR, 1}, {MUX_LINE, 42, 1}, {READ, NDTR, 0},
	{IRQ_COUNT, 0, 2}, {RAM_WORD, 8, 0x00030201}, {MUX_LINE, 42, 1}, {MUX_WRITE, 0, 7}, {MUX_WRITE, 0, 42},
	{MUX_LINE, 42, 0}, {WRITE, NDTR, 1}, {WRITE, CR, EN | TX}, {WRITE_COUNT, 0, 0},
	{MUX_LINE, 42, 1}, {WRITE_COUNT, 0, 1}
};

int main(void)
{
	run(direct, sizeof(direct) / sizeof(direct[0]), FALSE);
	run(routed, sizeof(routed) / sizeof(routed[0]), TRUE);
	return 0;
}
