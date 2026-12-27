/*
 * The Raspberry Pi's GPIO model (src/models/bcm2835_gpio.c). Expected values
 * are worked out from Broadcom's "BCM2711 ARM Peripherals" chapter 5 and the
 * model's description, not from running it.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0xFE200000ULL
#define GPFSEL(n) (4U * (n))
#define GPSET(n) (0x1CU + (4U * (n)))
#define GPCLR(n) (0x28U + (4U * (n)))
#define GPLEV(n) (0x34U + (4U * (n)))
#define GPEDS0 0x40U
#define GPREN0 0x4CU
#define GPPUD 0x94U
#define PULL(n) (0xE4U + (4U * (n)))

static uint64 window = 0xF4U;
static uint32 subscribed;
static AthrillDeviceGpioEdge edges[64];
static void *edge_instances[64];
static sint32 published[64];		/* -1: never an output */
static const uint32 *alternate_pins;	/* a pin and a function for each signal */
static uint32 alternate_cells;
static uint32 signal_lines;		/* how many athrill,alternate-gpios there are */
static AthrillDeviceGpioEdge signal_edges[4];
static void *signal_instances[4];
static uint32 publications;
static const AthrillDeviceModelOps *m = &athrill_device_bcm2835_gpio_model;
static void *dev;

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c; (void)index;
	*address = BASE;
	*size = window;
	return 0;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	TEST_CHECK(strcmp(name, "athrill,alternate-pins") == 0);
	if (index >= alternate_cells) {
		return -1;
	}
	*value = alternate_pins[index];
	return 0;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	NULL, get_u32, NULL, NULL, get_reg
};
static sint32 gpio_resolve(void *c, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(spec->provider_path, "/gpio@fe200000") == 0);
	line->value = 100U + spec->cells[0];
	return 0;
}
static sint32 gpio_subscribe(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	edges[line.value - 100U] = callback;
	edge_instances[line.value - 100U] = instance;
	subscribed++;
	return 0;
}
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(property, "athrill,alternate-gpios") == 0);
	line->value = 200U + index;
	return (index < signal_lines) ? 0 : -1;
}
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	signal_edges[line.value - 200U] = callback;
	signal_instances[line.value - 200U] = instance;
	return 0;
}
static sint32 publish_gpio_outputs(void *c, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	uint32 i;
	(void)c;
	TEST_CHECK(count >= 1U && count <= 32U);
	publications++;
	for (i = 0U; i < count; i++) {
		published[lines[i].value - 100U] = (sint32)((levels >> i) & 1U);
	}
	return 0;
}

static uint32 rd(uint32 offset)
{
	uint64 value = 0xDEADU;
	TEST_CHECK(m->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(m->mmio->write(dev, BASE + offset, 4U, value) == 0);
}
static void drive(uint32 pin, std_bool level)
{
	edges[pin](edge_instances[pin], level);
}

static AthrillDeviceTargetOps target;
static sint32 (*interrupts)(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line);

static void make(const char *compatible, sint32 connected)
{
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;

	memset(&node, 0, sizeof(node));
	node.path = "/gpio@fe200000";
	node.matched_compatible = compatible;
	node.ops = &node_ops;
	memset(&create, 0, sizeof(create));
	create.node = &node;
	create.target_ops = &target;
	TEST_CHECK(m->create(&create, &dev) == 0);
	resources.struct_size = sizeof(resources);
	resources.gpio_resolve = gpio_resolve;
	resources.gpio_subscribe = gpio_subscribe;
	resources.publish_gpio_outputs = publish_gpio_outputs;
	resources.get_gpio = get_gpio;
	resources.watch_gpio = watch_gpio;
	resources.get_interrupt = interrupts;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	subscribed = 0U;
	memset(published, 0xFF, sizeof(published));
	TEST_CHECK(m->connect(dev, &connect) == connected);
	TEST_CHECK(m->reset(dev) == 0);
}

static void test_reset_values(void)
{
	uint32 i;

	for (i = 0U; i < 0xE4U; i += 4U) {
		TEST_CHECK(rd(i) == 0U);
	}
	/* 1: up, 2: down. The pins 0 to 8 are up, 9 to 15 down. */
	TEST_CHECK(rd(PULL(0U)) == 0xAAA95555U);
	TEST_CHECK(rd(PULL(1U)) == 0xA0AAAAAAU);
	TEST_CHECK(rd(PULL(2U)) == 0x50AAA95AU);
	TEST_CHECK(rd(PULL(3U)) == 0x00055555U);
}

static void test_outputs(void)
{
	/* set before the pin is an output: seen when it becomes one */
	wr(GPSET(0U), 1U << 25);
	TEST_CHECK(rd(GPLEV(0U)) == 0U);
	TEST_CHECK(published[25] == -1);
	wr(GPFSEL(2U), 1U << 15);			/* pin 25 */
	TEST_CHECK(rd(GPFSEL(2U)) == (1U << 15));
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 25));
	TEST_CHECK(published[25] == 1);
	TEST_CHECK(published[24] == -1);

	/* zeros in GPSET and GPCLR change nothing; both read 0 */
	wr(GPFSEL(2U), (1U << 15) | (1U << 12));	/* and 24 */
	wr(GPSET(0U), 1U << 24);
	TEST_CHECK(rd(GPLEV(0U)) == (3U << 24));
	wr(GPCLR(0U), 1U << 25);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 24));
	TEST_CHECK(published[25] == 0 && published[24] == 1);
	TEST_CHECK(rd(GPSET(0U)) == 0U && rd(GPCLR(0U)) == 0U);

	/* no longer an output: the level is the line's */
	wr(GPFSEL(2U), 0U);
	TEST_CHECK(rd(GPLEV(0U)) == 0U);
	/* an alternate function is not an output */
	wr(GPFSEL(2U), 4U << 12);
	TEST_CHECK(rd(GPLEV(0U)) == 0U);
	wr(GPFSEL(2U), 5U << 12);
	TEST_CHECK(rd(GPLEV(0U)) == 0U);
}

/* GPFSEL3 has the pins 30 to 39: two of the first bank and eight of the second. */
static void test_both_banks(void)
{
	wr(GPSET(0U), 1U << 31);
	wr(GPSET(1U), (1U << 0) | (1U << 10) | (1U << 25) | (1U << 26));
	wr(GPFSEL(3U), (1U << 3) | (1U << 6));		/* 31 and 32 */
	TEST_CHECK(published[31] == 1 && published[32] == 1);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 31));
	TEST_CHECK(rd(GPLEV(1U)) == 1U);
	wr(GPFSEL(4U), 1U << 6);			/* 42: the green LED */
	TEST_CHECK(published[42] == 1);
	wr(GPFSEL(5U), 0x3FFFFFFFU & (1U << 21));	/* 57, the last one */
	TEST_CHECK(published[57] == 1);
	TEST_CHECK(rd(GPLEV(1U)) == (1U | (1U << 10) | (1U << 25)));
	wr(GPCLR(1U), 0xFFFFFFFFU);
	TEST_CHECK(rd(GPLEV(1U)) == 0U);
	TEST_CHECK(published[32] == 0 && published[42] == 0 && published[57] == 0 && published[31] == 1);
}

static void test_inputs(void)
{
	drive(20U, TRUE);
	drive(33U, TRUE);
	TEST_CHECK(rd(GPLEV(0U)) == ((1U << 31) | (1U << 20)));
	TEST_CHECK(rd(GPLEV(1U)) == (1U << 1));
	/* an output does not show what others drive */
	wr(GPFSEL(2U), 1U);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 31));
	wr(GPFSEL(2U), 0U);
	/* a reset leaves what others drive */
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 20));
	drive(20U, FALSE);
	TEST_CHECK(rd(GPLEV(0U)) == 0U);
	drive(33U, FALSE);
}

static void test_other_registers(void)
{
	uint64 value;

	wr(PULL(0U), 0x12345678U);
	TEST_CHECK(rd(PULL(0U)) == 0x12345678U && rd(PULL(1U)) == 0xA0AAAAAAU);
	wr(GPREN0, 0x10U);
	TEST_CHECK(rd(GPREN0) == 0x10U);
	drive(4U, TRUE);
	TEST_CHECK(rd(GPEDS0) == 0U);
	drive(4U, FALSE);
	wr(GPPUD, 2U);			/* the BCM2711 does not have it */
	TEST_CHECK(rd(GPPUD) == 0U);
	TEST_CHECK(m->mmio->read(dev, BASE + 0xF4U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE, 1U, &value) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE + 2U, 4U, 0U) != 0);
}

static void give(uint32 index, std_bool level)
{
	signal_edges[index](signal_instances[index], level);
}

/* Three signals: one for pin 12 and one for 13 as ALT0 (4 in GPFSEL), one for 19 as ALT5 (2) */
static void test_signals(void)
{
	static const uint32 pins[] = { 12U, 4U, 13U, 4U, 19U, 2U };
	static const uint32 wrong_pin[] = { 58U, 4U };
	uint32 before;

	alternate_pins = pins;
	alternate_cells = 6U;
	signal_lines = 3U;
	make("brcm,bcm2711-gpio", 0);
	/* not on its pin yet */
	give(0U, TRUE);
	TEST_CHECK(published[12] == -1 && rd(GPLEV(0U)) == 0U);
	drive(13U, TRUE);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 13));
	wr(GPSET(0U), 1U << 13);		/* has no effect on a signal */
	wr(GPFSEL(1U), (4U << 6) | (4U << 9));
	TEST_CHECK(published[12] == 1 && published[13] == 0);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 12));
	give(1U, TRUE);
	TEST_CHECK(published[13] == 1 && rd(GPLEV(0U)) == (3U << 12));
	give(0U, FALSE);
	TEST_CHECK(published[12] == 0 && rd(GPLEV(0U)) == (1U << 13));
	/* 19 with another function than its signal's */
	before = publications;
	give(2U, TRUE);
	TEST_CHECK(publications == before && published[19] == -1);
	wr(GPFSEL(1U), (4U << 6) | (4U << 9) | (4U << 27));
	TEST_CHECK(published[19] == -1);
	wr(GPFSEL(1U), (4U << 6) | (4U << 9) | (2U << 27));
	TEST_CHECK(published[19] == 1 && rd(GPLEV(0U)) == ((1U << 13) | (1U << 19)));
	/* an output again: what was set */
	wr(GPFSEL(1U), (1U << 6) | (1U << 9));
	TEST_CHECK(published[12] == 0 && published[13] == 1);
	give(1U, FALSE);
	TEST_CHECK(published[13] == 1);
	m->destroy(dev);

	alternate_cells = 5U;			/* a pin without its function */
	make("brcm,bcm2711-gpio", -1);
	m->destroy(dev);
	alternate_cells = 6U;
	signal_lines = 2U;			/* a pin without its line */
	make("brcm,bcm2711-gpio", -1);
	m->destroy(dev);
	alternate_pins = wrong_pin;
	alternate_cells = 2U;
	make("brcm,bcm2711-gpio", -1);
	m->destroy(dev);
}

static uint32 irqs;

static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(((irqs >> line.value) & 1U) != (asserted ? 1U : 0U));	/* only changes are told */
	irqs ^= 1U << line.value;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name;
	line->value = index;
	return (index < 4U) ? 0 : -1;
}

/* The interrupts: 0 of the pins to 27, 1 of those to 45, 2 of those from 46 on, 3 of all */
static void test_events(void)
{
	drive(4U, TRUE);
	drive(4U, FALSE);
	TEST_CHECK(rd(GPEDS0) == 0U && irqs == 0U);
	wr(GPREN0, 1U << 4);
	drive(4U, TRUE);
	TEST_CHECK(rd(GPEDS0) == (1U << 4) && irqs == 9U);
	drive(4U, FALSE);
	TEST_CHECK(irqs == 9U);
	wr(GPEDS0, 1U << 5);
	TEST_CHECK(irqs == 9U);
	wr(GPEDS0, 1U << 4);
	TEST_CHECK(rd(GPEDS0) == 0U && irqs == 0U);
	wr(GPREN0, 0U);
	wr(0x58U, 1U << 28);			/* GPFEN: falling */
	drive(28U, TRUE);
	TEST_CHECK(irqs == 0U);
	drive(28U, FALSE);
	TEST_CHECK(irqs == 10U);
	wr(GPEDS0, 0xFFFFFFFFU);
	wr(0x5CU, 1U << 14);			/* pin 46 */
	drive(46U, TRUE);
	drive(46U, FALSE);
	TEST_CHECK(irqs == 12U && rd(GPEDS0 + 4U) == (1U << 14));
	wr(GPEDS0 + 4U, 1U << 14);
	TEST_CHECK(irqs == 0U);
	/* a level cannot be cleared as long as it lasts */
	drive(25U, TRUE);
	wr(0x70U, 1U << 25);			/* GPLEN: low */
	TEST_CHECK(irqs == 0U);
	drive(25U, FALSE);
	TEST_CHECK(irqs == 9U);
	wr(GPEDS0, 1U << 25);
	TEST_CHECK(irqs == 9U && rd(GPEDS0) == (1U << 25));
	drive(25U, TRUE);
	TEST_CHECK(irqs == 9U);
	wr(GPEDS0, 1U << 25);
	TEST_CHECK(irqs == 0U);
	wr(0x64U, 1U << 25);			/* GPHEN: high, which it is */
	TEST_CHECK(irqs == 9U);
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(irqs == 0U && rd(GPEDS0) == 0U);
}

int main(void)
{
	make("brcm,bcm2711-gpio", 0);
	TEST_CHECK(subscribed == 58U);
	test_reset_values();
	test_outputs();
	test_both_banks();
	test_inputs();
	test_other_registers();
	m->destroy(dev);

	window = 0xA0U;
	make("brcm,bcm2835-gpio", 0);
	TEST_CHECK(subscribed == 54U);
	wr(GPPUD, 2U);
	TEST_CHECK(rd(GPPUD) == 2U);
	wr(GPSET(1U), 0xFFFFFFFFU);
	wr(GPFSEL(5U), 1U << 9 | 1U << 12);	/* 53 is the last pin */
	TEST_CHECK(rd(GPLEV(1U)) == (1U << 21));
	TEST_CHECK(published[53] == 1 && published[54] == -1);
	m->destroy(dev);

	target.irq_set = irq_set;
	interrupts = get_interrupt;
	make("brcm,bcm2835-gpio", 0);
	test_events();
	m->destroy(dev);
	interrupts = NULL;

	window = 0xF4U;
	test_signals();
	printf("test_bcm2835_gpio: PASS\n");
	return 0;
}
