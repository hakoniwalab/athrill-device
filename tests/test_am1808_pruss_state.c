/* SPDX-License-Identifier: MIT */
#include "am1808_pruss.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	BASE = 0x01c30000, INTC = 0x4000, CTRL = 0x7000, DEBUG = 0x7400,
	CTRL1 = 0x7800, DEBUG1 = 0x7c00, CODE = 0x8000, CODE1 = 0xc000,
	EXTERNAL = 0x10000
};

typedef struct Target Target;

#define START_CLOCK (UINT64_C(1) << 32)

/* One serial edge, due on the same clock as both cores. */
struct Mcasp {
	Target *target;
	Pruss *pruss;
	uint64 due;
};

struct Target {
	Pruss *pruss;
	Mcasp serial;
	std_bool checking, restoring, irq[8];
	uint64 clock;
	uint32 memory[2];
	struct {
		char kind;
		uint64 clock, address;
		uint32 value;
	} calls[32];
	unsigned count;
};

static const AthrillDeviceModelOps *model = &athrill_device_am1808_pruss_model;

static void record(Target *t, char kind, uint64 address, uint32 value)
{
	TEST_CHECK(!t->checking && t->count < 32);
	unsigned i = t->count++;
	t->calls[i].kind = kind;
	t->calls[i].clock = pruss_time(t->pruss);
	t->calls[i].address = address;
	t->calls[i].value = value;
}

void mcasp_link(Mcasp *m, Pruss *pruss)
{
	TEST_CHECK(!m->target->checking);
	m->pruss = pruss;
}

uint64 mcasp_deadline(const Mcasp *m)
{
	record(m->target, 'D', m->due, 0);
	return m->due;
}

void mcasp_advance(Mcasp *m, uint64 now)
{
	record(m->target, 'S', now, 0);
	TEST_CHECK(now == m->due);
	m->due = ATHRILL_DEVICE_NO_EVENT;
	pruss_mcasp_irq(m->pruss, TRUE);
}

std_bool mcasp_transfer(Mcasp *m, uint32 address, uint8 *bytes, unsigned size, std_bool load)
{
	(void)bytes;
	record(m->target, 'M', address, load);
	TEST_CHECK(size == 4);
	return FALSE;
}

static uint64 now(void *context)
{
	Target *t = context;
	record(t, 'T', t->clock, 0);
	return t->clock;
}

static std_bool restoring(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t->restoring;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	Target *t = context;
	record(t, 'I', line.value, level);
	TEST_CHECK(line.value < 8);
	t->irq[line.value] = level;
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	Target *t = context;
	record(t, 'R', address, t->memory[0]);
	TEST_CHECK(address == EXTERNAL && size == 4);
	memcpy(data, &t->memory[0], size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	Target *t = context;
	uint32 word;
	TEST_CHECK(size == 4);
	memcpy(&word, data, size);
	record(t, 'W', address, word);
	if (address == EXTERNAL + 8) {
		return -1;
	}
	TEST_CHECK(address == EXTERNAL || address == EXTERNAL + 4);
	t->memory[(address - EXTERNAL) / 4] = word;
	return 0;
}

static void batch(void *context)
{
	record(context, 'B', 0, 0);
}

static void request_tick(void *context)
{
	record(context, 'Q', 0, 0);
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0);
	*address = BASE;
	*size = 0x10000;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && index < 8);
	line->value = index;
	return 0;
}

static void start(Target *t, std_bool restore)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .time_now = now, .irq_set = irq_set,
		.memory_read = memory_read, .memory_write = memory_write,
		.end_batch = batch, .restoring = restoring
	};
	static const AthrillDeviceNodeOps node_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(node_ops), .get_reg = reg
	};
	static const AthrillDeviceNode node = { .path = "/pruss", .ops = &node_ops };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = request_tick
	};
	AthrillDeviceCreateArgs create = {&ops, t, &node};
	AthrillDeviceConnectArgs connect = {&resources, t};
	void *instance;
	t->restoring = restore;
	TEST_CHECK(model->create(&create, &instance) == 0);
	t->pruss = instance;
	TEST_CHECK(model->connect(instance, &connect) == 0);
	t->serial.target = t;
	t->serial.due = START_CLOCK + 16;
	TEST_CHECK(am1808_link_serial(t->pruss, &t->serial) == 0);
	TEST_CHECK(model->reset(instance) == 0);
}

/* The carry must survive the stalls of the two-word burst.
 * Core 1 waits on R31 bit 31, while core 0 sleeps until bit 30 rises. */
static const struct {
	uint64 clock;
	enum { WRITE, READ, TICK, SERIAL } op;
	uint32 offset;
	uint64 value;
} steps[] = {
	{0, WRITE, 0x1fc, 0x12345678}, {0, WRITE, 0x21fc, 0x87654321},
	{0, WRITE, CTRL + 0x20, 0x000d000a}, {0, WRITE, CTRL1 + 0x2c, 0x87654321},
	{0, WRITE, DEBUG, UINT32_MAX}, {0, WRITE, DEBUG + 4, EXTERNAL},
	{0, WRITE, DEBUG + 8, 0x76543210}, {0, WRITE, DEBUG + 12, 0x01234567},
	{0, WRITE, DEBUG1 + 4, EXTERNAL},
	{0, WRITE, CODE, 0x0101e0e0},             /* ADD r0, r0, 1 */
	{0, WRITE, CODE + 4, 0xe1006182},         /* SBBO r2, r1, 0, 8 */
	{0, WRITE, CODE + 8, 0x0300e0e4},         /* ADC r4, r0, 0 */
	{0, WRITE, CODE + 12, 0x3e800000},        /* SLP with wake */
	{0, WRITE, CODE + 16, 0x81002384},        /* SBCO r4, C3, 0, 4 */
	{0, WRITE, CODE + 20, 0x2400221f},        /* event 34 */
	{0, WRITE, CODE + 24, 0x2a000000},
	{0, WRITE, CODE1, 0x91002482},            /* LBCO r2, C4, 0, 4 */
	{0, WRITE, CODE1 + 4, 0xc91fff00},        /* QBBC on R31 bit 31 */
	{0, WRITE, CODE1 + 8, 0xf1002183},        /* LBBO r3, r1, 0, 4 */
	{0, WRITE, CODE1 + 12, 0x81042483},       /* SBCO r3, C4, 4, 4 */
	{0, WRITE, CODE1 + 16, 0x2a000000},
	{0, WRITE, CODE1 + 20, 0x24abcde5}, {0, WRITE, CODE1 + 24, 0x21ffff00},
	{0, WRITE, CODE1 + 4092, 0xa0000000},
	{0, WRITE, CTRL + 8, 0x40000000},
	{0, WRITE, INTC + 0x41c, 0x03000000}, {0, WRITE, INTC + 0x420, 0x00040201},
	{0, WRITE, INTC + 0x800, 0x02010000}, {0, WRITE, INTC + 0x804, 3},
	{0, WRITE, INTC + 0x808, 0x0706}, {0, WRITE, INTC + 0x43c, 0x09000000},
	{0, WRITE, INTC + 0x204, 0x80000000}, {0, WRITE, INTC + 0x304, 7},
	{0, WRITE, INTC + 0x300, 0x80000000}, {0, WRITE, INTC + 0x10, 1},
	{0, WRITE, INTC + 0x1500, 11}, {0, WRITE, INTC + 4, 4},
	{0, WRITE, INTC + 0x1124, 0x80000005}, {0, WRITE, INTC + 0x1c, 0x80000007},
	{0, WRITE, INTC + 0xd04, 0x12345678}, {0, WRITE, INTC + 0xd84, 0x87654321},
	{0, SERIAL, 0, 1}, {0, READ, INTC + 0x200, 0x80000000},
	{0, WRITE, INTC + 0x34, 2}, {0, READ, INTC + 0x908, 31},
	{0, READ, INTC + 0x1108, 3}, {0, WRITE, INTC + 0x24, 31},
	{0, READ, INTC + 0x908, 31}, {0, WRITE, CTRL, 11}, {0, WRITE, CTRL1, 11},
	{0, TICK, 0, 302}, {1, SERIAL, 0, 0}, {1, WRITE, INTC + 0x24, 31},
	{1, TICK, 0, 301}, {2, READ, CTRL + 12, 1}, {4, READ, CTRL + 16, 0},
	{5, TICK, 0, 297}, {6, READ, CTRL + 16, 1}, {8, READ, CTRL1 + 12, 4},
	{10, READ, CTRL + 12, 5}, {12, READ, CTRL, 0x800f},
	{13, TICK, 0, 289}, {14, WRITE, INTC + 0x20, 32},
	{15, WRITE, INTC + 0x20, 33}, {15, TICK, 0, 301},
	{16, READ, 0, 1}, {16, READ, INTC + 0x908, 31},
	{18, READ, CTRL1 + 4, 2}, {20, READ, INTC + 0x204, 0x80000007},
	{22, READ, CTRL + 4, 6}, {24, READ, 4, 0x76543210},
	{28, READ, DEBUG1 + 12, 0x76543210}, {28, READ, DEBUG + 16, 1},
	{28, READ, DEBUG + 124, 0xc0000000}, {28, READ, CTRL + 16, 3},
	{28, READ, CTRL1 + 12, 14}, {28, READ, CTRL1 + 16, 4},
	{28, READ, CODE1 + 4092, 0xa0000000}, {28, TICK, 0, 288},
	{29, WRITE, INTC + 0xd80, 0x80000000}, {29, WRITE, INTC + 0x24, 31},
	{29, WRITE, INTC + 4, 8}, {29, WRITE, INTC + 0x1c, 0},
	{29, READ, INTC + 0x90c, 34}, {29, READ, INTC + 0x1c, 4},
	{29, WRITE, INTC + 0x24, 34}, {29, WRITE, INTC + 0x38, 0},
	{29, WRITE, INTC + 0x38, 1}, {29, WRITE, CTRL1, 0x5010a},
	{30, TICK, 0, 301}, {31, READ, DEBUG1 + 20, 0xabcd},
	{31, WRITE, CTRL, 0x3000a}, {31, WRITE, CTRL + 8, 0x40000000},
	{33, READ, CTRL, 0x3800f}, {34, WRITE, INTC + 0x34, 0},
	{35, READ, CTRL + 4, 3}, {36, READ, CTRL + 4, 4},
	{40, READ, CTRL + 4, 5}, {42, READ, CTRL + 4, 6}, {42, TICK, 0, ATHRILL_DEVICE_NO_EVENT},
	/* Single-step a jump beyond the code and a store to an unmapped word. */
	{43, WRITE, CTRL1, 0x103}, {45, READ, CTRL1 + 4, 6},
	{45, WRITE, CTRL, 0x70100}, {45, WRITE, DEBUG + 4, EXTERNAL + 8},
	{45, WRITE, CODE + 28, 0xe1002180}, {45, WRITE, CTRL, 0x103},
	{47, READ, CTRL + 4, 7}, {48, TICK, 0, ATHRILL_DEVICE_NO_EVENT}
};

static uint64 step(Target *t, size_t i)
{
	t->count = 0;
	t->clock = START_CLOCK + steps[i].clock;
	uint64 address = BASE + steps[i].offset;
	uint64 result = 0;
	switch (steps[i].op) {
	case WRITE:
		TEST_CHECK(model->mmio->write(t->pruss, address, 4, steps[i].value) == 0);
		break;
	case READ:
		TEST_CHECK(model->mmio->read(t->pruss, address, 4, &result) == 0);
		break;
	case TICK: {
		AthrillDeviceTickResult tick = {0};
		TEST_CHECK(model->tick(t->pruss, t->clock, &tick) == 0);
		TEST_CHECK(tick.contract == ATHRILL_DEVICE_TICK_DEADLINE && tick.can_skip);
		result = tick.next_event_interval;
		break;
	}
	case SERIAL:
		pruss_mcasp_irq(t->pruss, (std_bool)steps[i].value);
		break;
	}
	if ((steps[i].op == READ || steps[i].op == TICK) && result != steps[i].value) {
		fprintf(stderr, "Step %zu at clock %llu, offset 0x%x: got 0x%llx, expected 0x%llx\n",
			i, (unsigned long long)t->clock, steps[i].offset, (unsigned long long)result,
			(unsigned long long)steps[i].value);
		exit(EXIT_FAILURE);
	}
	return result;
}

static void compare_core(const PruCore *a, const PruCore *b)
{
	TEST_CHECK(!memcmp(a->registers, b->registers, sizeof(a->registers)));
	TEST_CHECK(!memcmp(a->constants, b->constants, sizeof(a->constants)));
	TEST_CHECK(a->control == b->control && a->wakeup == b->wakeup);
	TEST_CHECK(a->cycles == b->cycles && a->stalls == b->stalls);
	TEST_CHECK(a->pc == b->pc && a->status == b->status);
	TEST_CHECK(a->pending_stalls == b->pending_stalls);
	TEST_CHECK(a->carry == b->carry && a->wake_on_status == b->wake_on_status);
	TEST_CHECK(a->waiting == b->waiting && a->wait_mask == b->wait_mask && a->next == b->next);
	TEST_CHECK(!memcmp(a->code, b->code, sizeof(a->code)));
	for (unsigned i = 0; i < PRU_WORDS; i++) {
		const PruInstruction *x = &a->decoded[i], *y = &b->decoded[i];
		TEST_CHECK(x->op == y->op && x->destination == y->destination && x->source == y->source);
		TEST_CHECK(x->operand == y->operand && x->length == y->length && x->conditions == y->conditions);
		TEST_CHECK(x->immediate == y->immediate && x->offset == y->offset && x->literal == y->literal);
		TEST_CHECK(x->load == y->load && x->constant == y->constant);
	}
}

static void compare(const Target *a, const Target *b)
{
	const Pruss *x = a->pruss, *y = b->pruss;
	TEST_CHECK(x->now == y->now && x->next_tick == y->next_tick && x->bus_error == y->bus_error);
	TEST_CHECK(!memcmp(x->ram, y->ram, sizeof(x->ram)));
	TEST_CHECK(x->intc.pending == y->intc.pending && x->intc.enabled == y->intc.enabled);
	TEST_CHECK(x->intc.polarity == y->intc.polarity && x->intc.type == y->intc.type);
	TEST_CHECK(x->intc.hosts == y->intc.hosts && x->intc.outputs == y->intc.outputs);
	TEST_CHECK(x->intc.control == y->intc.control && x->intc.global == y->intc.global);
	TEST_CHECK(!memcmp(x->intc.channel, y->intc.channel, sizeof(x->intc.channel)));
	TEST_CHECK(!memcmp(x->intc.host, y->intc.host, sizeof(x->intc.host)));
	TEST_CHECK(!memcmp(x->intc.level, y->intc.level, sizeof(x->intc.level)));
	TEST_CHECK(x->intc.global_level == y->intc.global_level && x->intc.servicing == y->intc.servicing);
	TEST_CHECK(x->intc.mcasp == y->intc.mcasp);
	for (unsigned i = 0; i < 2; i++) {
		compare_core(&x->cores[i], &y->cores[i]);
	}
	TEST_CHECK(a->serial.due == b->serial.due && !memcmp(a->memory, b->memory, sizeof(a->memory)));
	TEST_CHECK(!memcmp(a->irq, b->irq, sizeof(a->irq)));
	TEST_CHECK(a->count == b->count);
	for (unsigned i = 0; i < a->count; i++) {
		TEST_CHECK(a->calls[i].kind == b->calls[i].kind && a->calls[i].clock == b->calls[i].clock);
		TEST_CHECK(a->calls[i].address == b->calls[i].address && a->calls[i].value == b->calls[i].value);
	}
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
		b.serial.due = a.serial.due;
		memcpy(b.memory, a.memory, sizeof(b.memory));
		memcpy(b.irq, a.irq, sizeof(b.irq));
		a.count = b.count = 0;
		a.checking = b.checking = TRUE;
		state_check(model->state, a.pruss, b.pruss);
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			uint64 expected = step(&a, i);
			TEST_CHECK(step(&b, i) == expected);
			compare(&a, &b);
		}
		TEST_CHECK(a.pruss->cores[1].pc == UINT16_MAX && !a.irq[0] && a.irq[1]);
		TEST_CHECK(a.memory[0] == 0x76543210 && a.memory[1] == 0x01234567 && a.pruss->bus_error);
		model->destroy(a.pruss);
		model->destroy(b.pruss);
	}
	return 0;
}
