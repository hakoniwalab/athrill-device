/* SPDX-License-Identifier: MIT */
/* The GPIO ports, EXTI and SYSCFG of an STM32F7 and an STM32H7 in one device tree. */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

#define F7 0
#define H7 1
#define PIN(n) (1U << (n))

enum { ODR = 0x14, IDR = 0x10, BSRR = 0x18, INPUT = 0, OUTPUT = 1, ANALOG = 3 };

/* Interrupts 6 to 10, 23 and 40 on the F7, 106 and so on for the H7. */
typedef struct {
	struct {
		uint64 address, size;
		const AthrillDeviceMmioOps *ops;
		void *instance;
	} windows[16];
	unsigned window_count;
	std_bool level[200], active[200];
	unsigned raised[200];
	uint64 now;
	AthrillDeviceRuntime *runtime;
} Target;

typedef struct {
	uint32 gpio, exti, syscfg, irq;
	uint32 rtsr, ftsr, swier, imr, emr, pr;
	const char *port_a, *port_b;
} Chip;

static const Chip chips[] = {
	{0x40020000, 0x40013c00, 0x40013800, 0, 0x08, 0x0c, 0x10, 0x00, 0x04, 0x14, "/gpio@40020000", "/gpio@40020400"},
	{0x58020000, 0x58000000, 0x58000400, 100, 0x00, 0x04, 0x08, 0x80, 0x84, 0x88, "/gpio@58020000", "/gpio@58020400"}
};

static sint32 mmio_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	Target *t = context;
	TEST_CHECK(t->window_count < 16);
	t->windows[t->window_count].address = address;
	t->windows[t->window_count].size = size;
	t->windows[t->window_count].ops = ops;
	t->windows[t->window_count].instance = instance;
	token->value = ++t->window_count;
	return 0;
}

static void mmio_unregister(void *context, AthrillDeviceMmioToken token)
{
	(void)context;
	(void)token;
}

static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	Target *t = context;
	t->level[line.value] = asserted;
	t->raised[line.value] += asserted != FALSE;
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	return ((Target *)context)->active[line.value];
}

static uint64 time_now(void *context)
{
	return ((Target *)context)->now;
}

static uint64 time_frequency(void *context)
{
	(void)context;
	return 1000000;
}

static const AthrillDeviceTargetOps ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps), .mmio_register = mmio_register,
	.mmio_unregister = mmio_unregister, .irq_resolve = irq_resolve, .irq_set = irq_set,
	.irq_is_active = irq_is_active, .time_now = time_now, .time_frequency_hz = time_frequency
};

static uint32 access_reg(Target *t, uint32 address, uint32 size, const uint32 *value)
{
	for (unsigned i = 0; i < t->window_count; i++) {
		if (address - t->windows[i].address < t->windows[i].size) {
			uint64 result = 0;
			TEST_CHECK(value ?
				!t->windows[i].ops->write(t->windows[i].instance, address, size, *value) :
				!t->windows[i].ops->read(t->windows[i].instance, address, size, &result));
			return (uint32)result;
		}
	}
	TEST_CHECK(FALSE);
	return 0;
}

static uint32 rd(Target *t, uint32 address)
{
	return access_reg(t, address, 4, NULL);
}

static void wr(Target *t, uint32 address, uint32 value)
{
	access_reg(t, address, 4, &value);
}

/* Pins of port B: the port's reset values touch pins 3 and 4 only. */
static void mode(Target *t, const Chip *c, unsigned pin, uint32 value)
{
	uint32 moder = c->gpio + 0x400;
	wr(t, moder, (rd(t, moder) & ~(3U << (2 * pin))) | (value << (2 * pin)));
}

static void drive(Target *t, const Chip *c, unsigned pin, std_bool high)
{
	TEST_CHECK(!athrill_device_gpio_drive(t->runtime, c->port_b, pin, high));
}

static std_bool line(Target *t, const Chip *c, unsigned pin)
{
	std_bool high;
	TEST_CHECK(!athrill_device_gpio_level(t->runtime, c->port_b, pin, &high));
	return high;
}

static uint32 input(Target *t, const Chip *c, unsigned pin)
{
	return (rd(t, c->gpio + 0x400 + IDR) >> pin) & 1U;
}

static uint32 exti(Target *t, const Chip *c, uint32 offset)
{
	return rd(t, c->exti + offset);
}

static void set(Target *t, const Chip *c, uint32 offset, uint32 value)
{
	wr(t, c->exti + offset, value);
}

static unsigned irq(const Chip *c, unsigned pin)
{
	return c->irq + (pin < 5 ? 6 + pin : pin < 10 ? 23 : 40);
}

/* Pin of port B, both edges, interrupt open. */
static void listen(Target *t, const Chip *c, uint32 pins)
{
	for (uint32 i = 0; i < 4; i++) {
		wr(t, c->syscfg + 8 + 4 * i, 0x1111);
	}
	set(t, c, c->rtsr, pins);
	set(t, c, c->ftsr, pins);
	set(t, c, c->imr, pins);
}

static void tick(Target *t)
{
	AthrillDeviceTickResult result;
	t->now += 1000;
	TEST_CHECK(!athrill_device_tick(t->runtime, t->now, &result));
}

/* #308: a pin in analog mode reads 0 and keeps what drives it. */
static void analog(Target *t, const Chip *c)
{
	drive(t, c, 8, TRUE);
	TEST_CHECK(input(t, c, 8) == 1);
	mode(t, c, 8, ANALOG);
	TEST_CHECK(input(t, c, 8) == 0);
	mode(t, c, 8, INPUT);
	TEST_CHECK(input(t, c, 8) == 1);
}

/* #279: a write to ODR leaves the input pins alone. */
static void other_pin(Target *t, const Chip *c)
{
	listen(t, c, PIN(2));
	drive(t, c, 2, TRUE);
	set(t, c, c->pr, PIN(2));
	mode(t, c, 0, OUTPUT);
	wr(t, c->gpio + 0x400 + BSRR, PIN(0));
	TEST_CHECK(line(t, c, 0) && line(t, c, 2));
	TEST_CHECK(exti(t, c, c->pr) == 0);
	drive(t, c, 2, FALSE);
	TEST_CHECK(input(t, c, 2) == 0);
	TEST_CHECK(exti(t, c, c->pr) == PIN(2));
}

/* #279: the mode decides who drives the line. */
static void mode_change(Target *t, const Chip *c)
{
	wr(t, c->gpio + 0x400 + ODR, PIN(5));
	TEST_CHECK(!line(t, c, 5));
	mode(t, c, 5, OUTPUT);
	TEST_CHECK(line(t, c, 5) && input(t, c, 5) == 1);
	mode(t, c, 5, INPUT);
	TEST_CHECK(!line(t, c, 5) && input(t, c, 5) == 0);
	drive(t, c, 5, TRUE);
	TEST_CHECK(input(t, c, 5) == 1);
	mode(t, c, 5, OUTPUT);
	wr(t, c->gpio + 0x400 + BSRR, PIN(5) << 16);
	TEST_CHECK(!line(t, c, 5));
	mode(t, c, 5, INPUT);
	TEST_CHECK(line(t, c, 5) && input(t, c, 5) == 1);
}

/* #279: a reset stops the outputs. */
static void port_reset(Target *t, const Chip *c)
{
	wr(t, c->gpio + 0x400 + ODR, PIN(5));
	mode(t, c, 5, OUTPUT);
	drive(t, c, 6, TRUE);
	TEST_CHECK(line(t, c, 5));
	TEST_CHECK(!athrill_device_reset(t->runtime));
	TEST_CHECK(!line(t, c, 5) && line(t, c, 6));
	TEST_CHECK(input(t, c, 6) == 1);
}

/* #308: on the H7 an output is an EXTI source too. On the F7 the pin has to be an input. */
static void output_edge(Target *t, const Chip *c)
{
	listen(t, c, PIN(7));
	mode(t, c, 7, OUTPUT);
	TEST_CHECK(exti(t, c, c->pr) == 0);
	wr(t, c->gpio + 0x400 + BSRR, PIN(7));
	TEST_CHECK(exti(t, c, c->pr) == (c == &chips[H7] ? PIN(7) : 0));
	set(t, c, c->pr, PIN(7));
	wr(t, c->gpio + 0x400 + BSRR, PIN(7));
	TEST_CHECK(exti(t, c, c->pr) == 0);
	/* The board takes over at the same level: no edge. */
	mode(t, c, 7, INPUT);
	set(t, c, c->pr, PIN(7));
	drive(t, c, 7, TRUE);
	set(t, c, c->pr, PIN(7));
	mode(t, c, 7, OUTPUT);
	TEST_CHECK(exti(t, c, c->pr) == 0);
	/* A reset lowers the output. The next rise counts. */
	drive(t, c, 7, FALSE);
	mode(t, c, 7, INPUT);
	drive(t, c, 7, FALSE);
	mode(t, c, 7, OUTPUT);
	TEST_CHECK(!athrill_device_reset(t->runtime));
	TEST_CHECK(!line(t, c, 7) && !t->level[irq(c, 7)]);
	listen(t, c, PIN(7));
	mode(t, c, 7, OUTPUT);
	wr(t, c->gpio + 0x400 + BSRR, PIN(7));
	TEST_CHECK(exti(t, c, c->pr) == (c == &chips[H7] ? PIN(7) : 0));
}

/* #308 and #283: the line follows PR and IMR. */
static void irq_line(Target *t, const Chip *c)
{
	listen(t, c, PIN(2) | PIN(5) | PIN(9));
	drive(t, c, 2, TRUE);
	TEST_CHECK(t->level[irq(c, 2)] && t->raised[irq(c, 2)] == 1);
	set(t, c, c->pr, PIN(2));
	TEST_CHECK(!t->level[irq(c, 2)]);
	/* A closed mask keeps the edge and gives the interrupt when it opens. */
	set(t, c, c->imr, 0);
	drive(t, c, 2, FALSE);
	TEST_CHECK(!t->level[irq(c, 2)] && exti(t, c, c->pr) == PIN(2));
	set(t, c, c->imr, PIN(2) | PIN(5) | PIN(9));
	TEST_CHECK(t->level[irq(c, 2)] && t->raised[irq(c, 2)] == 2);
	set(t, c, c->imr, PIN(5) | PIN(9));
	TEST_CHECK(!t->level[irq(c, 2)]);
	/* Two pins of one group: the handler clears one, and is entered again after its end. */
	drive(t, c, 5, TRUE);
	drive(t, c, 9, TRUE);
	unsigned group = irq(c, 5);
	TEST_CHECK(t->level[group]);
	t->active[group] = TRUE;
	unsigned raised = t->raised[group];
	set(t, c, c->pr, PIN(5));
	tick(t);
	TEST_CHECK(t->level[group] && t->raised[group] == raised);
	t->active[group] = FALSE;
	tick(t);
	TEST_CHECK(t->raised[group] == raised + 1);
	/* It clears both in one run: no second entry. */
	t->active[group] = TRUE;
	set(t, c, c->pr, PIN(9));
	TEST_CHECK(!t->level[group]);
	t->active[group] = FALSE;
	tick(t);
	TEST_CHECK(t->raised[group] == raised + 1);
	TEST_CHECK(!athrill_device_reset(t->runtime));
	TEST_CHECK(!t->level[irq(c, 2)] && !t->level[group]);
}

/* #308: SWIER of the F7 keeps the bit until PR is cleared. That of the H7 reads 0. */
static void software(Target *t, const Chip *c)
{
	uint32 kept = c == &chips[F7] ? PIN(3) : 0;
	set(t, c, c->imr, PIN(3));
	set(t, c, c->swier, PIN(3));
	TEST_CHECK(exti(t, c, c->swier) == kept && exti(t, c, c->pr) == PIN(3));
	TEST_CHECK(t->level[irq(c, 3)] && t->raised[irq(c, 3)] == 1);
	set(t, c, c->swier, 0);
	TEST_CHECK(exti(t, c, c->swier) == kept);
	set(t, c, c->pr, PIN(3));
	TEST_CHECK(exti(t, c, c->swier) == 0 && exti(t, c, c->pr) == 0 && !t->level[irq(c, 3)]);
	set(t, c, c->swier, PIN(3));
	TEST_CHECK(exti(t, c, c->pr) == PIN(3) && t->level[irq(c, 3)]);
}

/* #308: the masks of the H7 have 32 bits, and the direct inputs start open. */
static void masks(Target *t, const Chip *c)
{
	uint32 all = c == &chips[H7] ? UINT32_MAX : 0x01ffffff;
	TEST_CHECK(exti(t, c, c->imr) == (c == &chips[H7] ? 0xffc00000U : 0));
	TEST_CHECK(exti(t, c, c->emr) == 0);
	set(t, c, c->imr, UINT32_MAX);
	set(t, c, c->emr, UINT32_MAX);
	TEST_CHECK(exti(t, c, c->imr) == all && exti(t, c, c->emr) == all);
}

/* #308: another choice of the edge clears PR on the H7, for the changed pins. */
static void edge_choice(Target *t, const Chip *c)
{
	uint32 left = c == &chips[H7] ? 0 : PIN(1);
	listen(t, c, PIN(1) | PIN(4));
	drive(t, c, 1, TRUE);
	drive(t, c, 4, TRUE);
	set(t, c, c->rtsr, PIN(1) | PIN(4));
	TEST_CHECK(exti(t, c, c->pr) == (PIN(1) | PIN(4)));
	set(t, c, c->rtsr, PIN(4));
	TEST_CHECK(exti(t, c, c->pr) == (left | PIN(4)));
	TEST_CHECK(t->level[irq(c, 1)] == (left != 0) && t->level[irq(c, 4)]);
}

/* #308: the bridge to the APB of the F7 repeats a byte or a halfword over the word. */
static void short_write(Target *t, const Chip *c)
{
	uint32 byte = 0x02, half = 0x0304;
	access_reg(t, c->exti + c->rtsr, 1, &byte);
	TEST_CHECK(exti(t, c, c->rtsr) == (0x02020202 & 0x01ffffff));
	access_reg(t, c->exti + c->ftsr + 2, 2, &half);
	TEST_CHECK(exti(t, c, c->ftsr) == (0x03040304 & 0x01ffffff));
	access_reg(t, c->syscfg + 9, 1, &byte);
	TEST_CHECK(rd(t, c->syscfg + 8) == 0x0202);
	access_reg(t, c->syscfg + 4, 2, &half);
	TEST_CHECK(rd(t, c->syscfg + 4) == 0x03040304);
}

static void run(const char *name, unsigned chip)
{
	static const struct {
		const char *name;
		void (*test)(Target *t, const Chip *c);
	} tests[] = {
		{"analog", analog}, {"other-pin", other_pin}, {"mode-change", mode_change}, {"port-reset", port_reset},
		{"output-edge", output_edge}, {"irq-line", irq_line}, {"software", software}, {"masks", masks},
		{"edge-choice", edge_choice}, {"short-write", short_write}
	};
	AthrillDeviceBuildOptions options = {.dtb_path = TEST_DTB_DIR "/stm32-pins.dtb"};
	Target t = {0};
	TEST_CHECK(!athrill_device_build(&options, &ops, &t, &t.runtime));
	TEST_CHECK(!athrill_device_reset(t.runtime));
	std_bool found = FALSE;
	for (unsigned i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
		if (!strcmp(name, tests[i].name)) {
			tests[i].test(&t, &chips[chip]);
			found = TRUE;
		}
	}
	TEST_CHECK(found);
	athrill_device_destroy(t.runtime);
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 3);
	run(argv[2], !strcmp(argv[1], "h7"));
	return 0;
}
