/* SPDX-License-Identifier: MIT */
/* A GPIO port, the EXTI and the SYSCFG, saved between any two steps. */
#include "state_check.h"
#include "test_check.h"

#define athrill_device_exti_fabrics test_exti_fabrics
#define athrill_device_gpio_follow_output test_follow_output
#include "stm32_gpio.c"
#include "stm32_exti.c"

enum { PORT_B = 1, LINES = GPIO_PORTS * GPIO_PINS };

typedef struct Board Board;

typedef struct {
	Board *board;
	const AthrillDeviceModelOps *model;
	void *instance;
	uint32 base;
	char path[32];
} Part;

typedef struct {
	std_bool levels[LINES], watched[LINES];
	uint32 active;	/* interrupts, a bit each */
	unsigned requests;	/* of a tick */
	uint32 calls[64][3];
	unsigned count;
} Lines;

struct Board {
	Part gpio, exti, syscfg;
	Stm32ExtiFabric *fabrics;
	AthrillDeviceGpioEdge edges[LINES][2];
	void *pins[LINES][2];
	AthrillDeviceGpioEdge followers[LINES];
	void *followed[LINES];
	std_bool checking;
	Lines lines;
};

typedef struct {
	enum { GPIO, EXTI, SYSCFG, DRIVE, READ_GPIO, READ_EXTI, READ_SYSCFG, HANDLED, TICK, CALLS } op;
	uint32 offset, value;
} Step;

static Board *board(void *context)
{
	Part *part = context;
	TEST_CHECK(!part->board->checking);
	return part->board;
}

struct Stm32ExtiFabric **test_exti_fabrics(const AthrillDeviceNode *node)
{
	return &board(node->context)->fabrics;
}

static void record(Board *b, uint32 op, uint32 index, uint32 value)
{
	Lines *l = &b->lines;
	TEST_CHECK(l->count < sizeof(l->calls) / sizeof(l->calls[0]));
	uint32 *call = l->calls[l->count++];
	call[0] = op;
	call[1] = index;
	call[2] = value;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	Board *b = board(context);
	uint32 bit = 1U << line.value;
	record(b, 'I', (uint32)line.value, high);
	b->lines.active = high ? b->lines.active | bit : b->lines.active & ~bit;
	return 0;
}

static std_bool irq_active(void *context, AthrillDeviceIrqLine line)
{
	return (board(context)->lines.active >> line.value) & 1U;
}

static void request_tick(void *context)
{
	board(context)->lines.requests++;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)board(context);
	TEST_CHECK(!strcmp(name, "reg") && index == 0);
	*value = ((Part *)context)->base;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	static const char *const names[] = {"line0", "line1", "line2", "line3", "line4", "line5-9", "line10-15"};
	(void)board(context);
	(void)index;
	for (uint32 i = 0; i < 7; i++) {
		if (!strcmp(name, names[i])) {
			line->value = i;
		}
	}
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	unsigned base;
	(void)board(context);
	TEST_CHECK(sscanf(spec->provider_path, "/gpio@%x", &base) == 1);
	line->value = (base & 0xffffU) / GPIO_STRIDE * GPIO_PINS + spec->cells[0];
	TEST_CHECK(line->value < LINES);
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *pin)
{
	Board *b = board(context);
	unsigned slot = b->edges[line.value][0] != NULL;
	TEST_CHECK(b->edges[line.value][slot] == NULL);
	b->edges[line.value][slot] = edge;
	b->pins[line.value][slot] = pin;
	return 0;
}

sint32 test_follow_output(const AthrillDeviceNode *node, AthrillDeviceGpioLine line,
	AthrillDeviceGpioEdge edge, void *pin)
{
	Board *b = board(node->context);
	TEST_CHECK(!b->followers[line.value]);
	b->followers[line.value] = edge;
	b->followed[line.value] = pin;
	return 0;
}

/* The next two do what the runtime does. */
static void drive(Board *b, uint32 line, std_bool high)
{
	if (b->lines.levels[line] == high) {
		return;
	}
	b->lines.levels[line] = high;
	for (unsigned i = 0; i < 2 && b->edges[line][i]; i++) {
		b->edges[line][i](b->pins[line][i], high);
	}
}

static sint32 publish_outputs(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	Board *b = board(context);
	for (uint32 i = 0; i < count; i++) {
		std_bool high = (levels >> i) & 1U;
		if (b->lines.levels[lines[i].value] != high) {
			b->lines.levels[lines[i].value] = high;
			if (b->followers[lines[i].value]) {
				b->followers[lines[i].value](b->followed[lines[i].value], high);
			}
		}
		if (b->lines.watched[lines[i].value] != high) {
			b->lines.watched[lines[i].value] = high;
			record(b, 'W', (uint32)lines[i].value, high);
		}
	}
	return 0;
}

static void start(Board *b, Part *part, const AthrillDeviceModelOps *model, const char *name, uint32 base)
{
	static const AthrillDeviceNodeOps node_ops = { .struct_size = sizeof(node_ops), .get_u32 = property };
	static const AthrillDeviceTargetOps ops = { .struct_size = sizeof(ops), .irq_set = irq,
		.irq_is_active = irq_active };
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources),
		.get_interrupt = interrupt, .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.publish_gpio_outputs = publish_outputs, .request_tick = request_tick };
	part->board = b;
	part->model = model;
	part->base = base;
	(void)snprintf(part->path, sizeof(part->path), "/%s@%x", name, base);
	AthrillDeviceNode node = { .path = part->path, .matched_compatible = name, .ops = &node_ops, .context = part };
	/* The model keeps the node until connect. */
	AthrillDeviceCreateArgs create = {&ops, part, &node};
	AthrillDeviceConnectArgs connect = {&resources, part};
	TEST_CHECK(!model->create(&create, &part->instance));
	TEST_CHECK(!model->connect || !model->connect(part->instance, &connect));
	TEST_CHECK(!model->reset(part->instance));
}

static void open_board(Board *b, std_bool h7, std_bool syscfg)
{
	start(b, &b->gpio, &athrill_device_stm32_gpio_model, "gpio",
		(h7 ? H7_GPIO_BASE : F7_GPIO_BASE) + PORT_B * GPIO_STRIDE);
	start(b, &b->exti, &athrill_device_stm32_exti_model, "exti", h7 ? H7_EXTI_BASE : F7_EXTI_BASE);
	if (syscfg) {
		start(b, &b->syscfg, &athrill_device_stm32_syscfg_model, "syscfg", h7 ? H7_SYSCFG_BASE : F7_SYSCFG_BASE);
	}
}

static void close_board(Board *b)
{
	Part *parts[] = {&b->gpio, &b->exti, &b->syscfg};
	for (unsigned i = 0; i < 3; i++) {
		if (parts[i]->model) {
			parts[i]->model->destroy(parts[i]->instance);
		}
	}
	TEST_CHECK(!b->fabrics);
}

static uint32 read_at(const Part *part, uint32 address)
{
	uint64 value;
	TEST_CHECK(!part->model->mmio->read(part->instance, address, 4, &value));
	return (uint32)value;
}

static void write_at(const Part *part, uint32 offset, uint32 value)
{
	TEST_CHECK(!part->model->mmio->write(part->instance, part->base + offset, 4, value));
}

static void compare(const Board *a, const Board *b)
{
	TEST_CHECK(!memcmp(&a->lines, &b->lines, sizeof(a->lines)));
	for (uint32 i = 0; i < GPIO_REGS; i += 4) {
		TEST_CHECK(read_at(&a->gpio, a->gpio.base + i) == read_at(&b->gpio, b->gpio.base + i));
	}
	for (uint32 i = 0; i < EXTI_REGS; i += 4) {
		TEST_CHECK(read_at(&a->exti, a->exti.base + i) == read_at(&b->exti, b->exti.base + i));
	}
	for (uint32 i = 0; i < EXTICR_SIZE; i += 4) {
		uint32 at = ((Stm32Exti *)a->exti.instance)->exticr_base + i;
		TEST_CHECK(read_at(&a->exti, at) == read_at(&b->exti, at));
	}
	for (uint32 i = 0; a->syscfg.model && i < SYSCFG_REGS; i += 4) {
		TEST_CHECK(read_at(&a->syscfg, a->syscfg.base + i) == read_at(&b->syscfg, b->syscfg.base + i));
	}
}

static void step(Board *b, const Step *s)
{
	const Part *part = s->op == GPIO || s->op == READ_GPIO ? &b->gpio :
		s->op == SYSCFG || s->op == READ_SYSCFG ? &b->syscfg : &b->exti;
	if (s->op == CALLS) {	/* the calls of the step before */
		TEST_CHECK(b->lines.count == s->offset);
		TEST_CHECK(!s->offset || b->lines.calls[0][1] == s->value);
		return;
	}
	b->lines.count = 0;
	memset(b->lines.calls, 0, sizeof(b->lines.calls));
	switch (s->op) {
	case GPIO:
	case EXTI:
	case SYSCFG:
		write_at(part, s->offset, s->value);
		break;
	case HANDLED:
		b->lines.active &= ~(1U << s->offset);
		break;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		TEST_CHECK(!part->model->tick(part->instance, 0, &result));
		TEST_CHECK(result.contract == s->value);
		break;
	}
	case DRIVE:
		drive(b, s->offset, s->value);
		break;
	default:
		if (read_at(part, part->base + s->offset) != s->value) {
			fprintf(stderr, "register %x: %x, expected %x\n", s->offset,
				read_at(part, part->base + s->offset), s->value);
		}
		TEST_CHECK(read_at(part, part->base + s->offset) == s->value);
	}
}

static void run(const Step *steps, size_t count, std_bool h7, std_bool syscfg)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Board a = {0}, b = {0};
		open_board(&a, h7, syscfg);
		for (size_t i = 0; i < cut; i++) {
			step(&a, &steps[i]);
		}
		open_board(&b, h7, syscfg);
		b.lines = a.lines;
		a.checking = b.checking = TRUE;
		state_check(a.gpio.model->state, a.gpio.instance, b.gpio.instance);
		state_check(a.exti.model->state, a.exti.instance, b.exti.instance);
		if (syscfg) {
			state_check(a.syscfg.model->state, a.syscfg.instance, b.syscfg.instance);
		}
		a.checking = b.checking = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, &steps[i]);
			step(&b, &steps[i]);
			compare(&a, &b);
		}
		close_board(&a);
		close_board(&b);
	}
}

#define B(pin) (PORT_B * GPIO_PINS + (pin))

/* The same steps on both chips, with the offsets of each EXTI. */
#define GPIO_STEPS \
	{READ_GPIO, 0, 0x280}, {DRIVE, B(8), 1}, {READ_GPIO, 0x10, 0x100}, \
	{GPIO, 0, 0x00010280}, {CALLS, 0, 0}, {READ_GPIO, 0x10, 0},	/* an output hides the driven pin */ \
	{GPIO, 0x18, 0x100}, {CALLS, 1, B(8)}, {READ_GPIO, 0x10, 0x100}, \
	{GPIO, 0x18, 0x01000001}, {CALLS, 1, B(8)}, {READ_GPIO, 0x14, 1}, \
	{GPIO, 0, 0x00030280}, {CALLS, 1, B(8)}, {READ_GPIO, 0x10, 0},	/* analog */ \
	{GPIO, 0, 0x280}, {CALLS, 0, 0}, {READ_GPIO, 0x10, 0x100}, \
	{GPIO, 4, 0x11}, {GPIO, 8, 0x22}, {GPIO, 0xc, 0x33}, {GPIO, 0x1c, 0x44}, {GPIO, 0x20, 0x55}, {GPIO, 0x24, 0x66}, \
	{READ_GPIO, 0x24, 0x66}, {GPIO, 0x14, 0xffff}, {CALLS, 0, 0}, {GPIO, 0, 0x55555555}, {CALLS, 15, B(0)}, \
	{GPIO, 0x14, 0}, {CALLS, 16, B(0)}, {GPIO, 0, 0x280}, {CALLS, 1, B(8)}

#define EXTI_STEPS(HIGH, IMR, EMR, RTSR, FTSR, SWIER, PR) \
	{EXTI, RTSR, 0x204}, {EXTI, FTSR, 0x4}, {EXTI, IMR, HIGH | 0x204}, {EXTI, EMR, HIGH | 0x1000}, \
	{TICK, 0, ATHRILL_DEVICE_TICK_DEADLINE}, \
	{DRIVE, B(2), 1}, {CALLS, 0, 0}, {READ_EXTI, PR, 0},	/* port A is selected */ \
	{DRIVE, 2, 1}, {CALLS, 1, 2}, {READ_EXTI, PR, 4}, {TICK, 0, 0}, {CALLS, 0, 0}, \
	{HANDLED, 2, 0}, {TICK, 0, 0}, {CALLS, 1, 2}	/* still pending: it rises again */

/* FORCED is what a read of SWIER gives after a line was pended with it. */
#define ROUTE_STEPS(HIGH, IMR, SWIER, PR, FORCED) \
	{DRIVE, B(2), 0}, {CALLS, 0, 0}, {EXTI, PR, 4}, {CALLS, 1, 2}, {READ_EXTI, PR, 0}, \
	{EXTI, IMR, HIGH | 0x200}, {DRIVE, B(2), 1}, {CALLS, 0, 0}, {READ_EXTI, PR, 4}, \
	{EXTI, SWIER, 0x200}, {CALLS, 1, 5}, {READ_EXTI, PR, 0x204}, {READ_EXTI, SWIER, FORCED}, \
	{EXTI, PR, 4}, {READ_EXTI, PR, 0x200}, {EXTI, SWIER, 0x200}, {CALLS, 0, 0}, \
	{EXTI, PR, 0x200}, {CALLS, 1, 5}, {READ_EXTI, SWIER, 0}, {EXTI, SWIER, 0x200}, {CALLS, 1, 5}

static const Step f7[] = {
	GPIO_STEPS, EXTI_STEPS(0U, 0, 4, 8, 0xc, 0x10, 0x14),
	{SYSCFG, 8, 0xffff0100}, {READ_SYSCFG, 8, 0x100}, {SYSCFG, 0x14, 0x7}, {SYSCFG, 0, 0x3}, {SYSCFG, 4, 0x89abcdef},
	{SYSCFG, 0x3fc, 0x12345678}, ROUTE_STEPS(0U, 0, 0x10, 0x14, 0x200), {EXTI, 0xa8, 0x55},
	{READ_SYSCFG, 0x3fc, 0x12345678}
};
static const Step h7[] = {
	{READ_EXTI, 0x80, 0xffc00000}, GPIO_STEPS, EXTI_STEPS(0xffc00000U, 0x80, 0x84, 0, 4, 8, 0x88),
	{SYSCFG, 8, 0x100}, ROUTE_STEPS(0xffc00000U, 0x80, 8, 0x88, 0), {EXTI, 0x20, 0x77}, {READ_EXTI, 0x20, 0x77},
	{GPIO, 0, 0x290}, {READ_EXTI, 0x88, 0x204},	/* the edge of an output */
	{EXTI, 0, 0}, {CALLS, 1, 5}, {READ_EXTI, 0x88, 0}	/* another edge clears */
};
/* No SYSCFG in the tree: the EXTI alone carries the routes, reached through its own window. */
static const Step alone[] = {
	EXTI_STEPS(0U, 0, 4, 8, 0xc, 0x10, 0x14),
	{EXTI, F7_EXTICR_BASE - F7_EXTI_BASE, 0x100}, ROUTE_STEPS(0U, 0, 0x10, 0x14, 0x200)
};

int main(void)
{
	run(f7, sizeof(f7) / sizeof(f7[0]), FALSE, TRUE);
	run(h7, sizeof(h7) / sizeof(h7[0]), TRUE, TRUE);
	run(alone, sizeof(alone) / sizeof(alone[0]), FALSE, FALSE);
	return 0;
}
