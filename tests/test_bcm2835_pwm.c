/*
 * The Raspberry Pi's PWM model (src/models/bcm2835_pwm.c). Expected values are
 * worked out from Broadcom's "BCM2711 ARM Peripherals", chapters 5.4 and 8,
 * and the model's description, not from running it. The target's clock is
 * 100 MHz here and the PWM's 27 MHz, as the Raspberry Pi Mouse's driver sets it.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define PWM 0xFE20C000ULL
#define CM 0xFE1010A0ULL
#define CTL 0x00U
#define STA 0x04U
#define DMAC 0x08U
#define RNG1 0x10U
#define DAT1 0x14U
#define FIF1 0x18U
#define RNG2 0x20U
#define DAT2 0x24U
#define PASSWORD 0x5A000000U
#define BOTH_ON 0x8181U			/* PWEN and MSEN of both */

static const AthrillDeviceModelOps *m = &athrill_device_bcm2835_pwm_model;
static void *dev;
static uint64 now;
static uint64 clock_window = 8U;
static uint32 sources[] = { 1U, 54000000U, 6U, 750000000U };
static uint32 source_cells = 4U;
static sint32 level[2];
static uint32 rises[2];
static uint32 ticks_asked;

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	*address = (index == 0U) ? PWM : CM;
	*size = (index == 0U) ? 0x28U : clock_window;
	return (index < 2U) ? 0 : -1;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	TEST_CHECK(strcmp(name, "athrill,clock-sources") == 0);
	if (index >= source_cells) {
		return -1;
	}
	*value = sources[index];
	return 0;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	NULL, get_u32, NULL, NULL, get_reg
};
static uint64 time_now(void *t)
{
	(void)t;
	return now;
}
static uint64 time_frequency_hz(void *t)
{
	(void)t;
	return 100000000U;
}
static sint32 gpio_resolve(void *c, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)c;
	line->value = spec->cells[0];
	return 0;
}
static sint32 publish_gpio_outputs(void *c, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	uint32 i = lines[0].value;
	(void)c;
	TEST_CHECK(count == 1U && i < 2U && levels <= 1U);
	if (level[i] == 0 && levels == 1U) {
		rises[i]++;
	}
	level[i] = (sint32)levels;
	return 0;
}
static void request_tick(void *c)
{
	(void)c;
	ticks_asked++;
}

static uint32 rd(uint64 address)
{
	uint64 value = 0xDEADU;
	TEST_CHECK(m->mmio->read(dev, address, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint64 address, uint32 value)
{
	uint32 before = ticks_asked;
	TEST_CHECK(m->mmio->write(dev, address, 4U, value) == 0);
	TEST_CHECK(ticks_asked == before + 1U);
}
static uint64 tick(void)
{
	AthrillDeviceTickResult result;
	TEST_CHECK(m->tick(dev, now, &result) == 0);
	TEST_CHECK(result.can_skip);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}
/* The next change is after so many clocks; goes there, one clock early first. */
static void next_change(uint64 clocks, uint32 channel, sint32 expected)
{
	TEST_CHECK(tick() == clocks);
	now += clocks - 1U;
	TEST_CHECK(tick() == 1U);
	TEST_CHECK(level[channel] == !expected);
	now++;
	(void)tick();
	TEST_CHECK(level[channel] == expected);
}
/* As the mouse's driver does it: 54 MHz / 2 */
static void clock_on(void)
{
	wr(CM, PASSWORD | 0x20U);
	wr(CM + 4U, PASSWORD | (2U << 12));
	wr(CM, PASSWORD | 0x11U);
}
static void restart(void)
{
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(level[0] == 0 && level[1] == 0);
	rises[0] = 0U;
	rises[1] = 0U;
}

static void test_reset_values(void)
{
	TEST_CHECK(rd(PWM + CTL) == 0U);
	TEST_CHECK(rd(PWM + STA) == 2U);		/* the FIFO is empty */
	TEST_CHECK(rd(PWM + DMAC) == 0x707U);
	TEST_CHECK(rd(PWM + RNG1) == 0x20U && rd(PWM + RNG2) == 0x20U);
	TEST_CHECK(rd(PWM + DAT1) == 0U && rd(PWM + DAT2) == 0U);
	TEST_CHECK(rd(PWM + FIF1) == 0U);
	TEST_CHECK(rd(CM) == 0U && rd(CM + 4U) == 0U);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
}

static void test_registers(void)
{
	wr(PWM + CTL, 0xFFFFFFFFU);
	TEST_CHECK(rd(PWM + CTL) == 0xBFBFU);
	wr(PWM + CTL, 0U);
	wr(PWM + DMAC, 0x80000707U);
	TEST_CHECK(rd(PWM + DMAC) == 0x80000707U);
	/* the clock needs the password; it is busy when it runs */
	wr(CM, 0x11U);
	TEST_CHECK(rd(CM) == 0U);
	wr(CM + 4U, 2U << 12);
	TEST_CHECK(rd(CM + 4U) == 0U);
	wr(CM + 4U, PASSWORD | 0x2800U);
	TEST_CHECK(rd(CM + 4U) == 0x2800U);
	wr(CM, PASSWORD | 0x211U);
	TEST_CHECK(rd(CM) == 0x291U);
	wr(CM, PASSWORD | 0x31U);			/* KILL */
	TEST_CHECK(rd(CM) == 0x31U);
	restart();
}

/* A motor at 400 steps a second: 27 MHz / 400 = 67500, half of it high */
static void test_motor(void)
{
	clock_on();
	wr(PWM + CTL, 0U);
	wr(PWM + CTL, BOTH_ON);
	TEST_CHECK(rd(PWM + STA) == 0x602U);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);	/* DAT is 0: low */
	now += 12345U;
	wr(PWM + RNG1, 67500U);
	wr(PWM + DAT1, 33750U);
	TEST_CHECK(level[0] == 1 && level[1] == 0);
	next_change(125000U, 0U, 0);
	next_change(125000U, 0U, 1);
	/* a second later: 400 more */
	rises[0] = 0U;
	now += 100000000U;
	(void)tick();
	TEST_CHECK(rises[0] == 400U && rises[1] == 0U);
	TEST_CHECK(level[0] == 1);

	/* 100 a second from the end of the period, the other one 1000 */
	now += 1000U;
	wr(PWM + RNG1, 270000U);
	wr(PWM + DAT1, 135000U);
	next_change(124000U, 0U, 0);
	next_change(125000U, 0U, 1);
	next_change(500000U, 0U, 0);
	next_change(500000U, 0U, 1);

	/* a period started before the write, though no tick was in between: it keeps the old values */
	next_change(500000U, 0U, 0);
	now += 500100U;
	wr(PWM + RNG1, 27000U);
	wr(PWM + DAT1, 13500U);
	TEST_CHECK(level[0] == 1);
	now += 499899U;
	(void)tick();
	TEST_CHECK(level[0] == 1);
	now++;
	(void)tick();
	TEST_CHECK(level[0] == 0);
	now += 550000U;				/* the new ones from then on */
	(void)tick();
	TEST_CHECK(level[0] == 0);
	now += 50000U;
	(void)tick();
	TEST_CHECK(level[0] == 1);
	wr(PWM + CTL, 0x8100U);
	wr(PWM + RNG1, 270000U);
	wr(PWM + DAT1, 135000U);
	wr(PWM + CTL, BOTH_ON);

	wr(PWM + RNG2, 27000U);
	wr(PWM + DAT2, 13500U);
	rises[0] = 0U;
	rises[1] = 0U;
	now += 100000000U;
	(void)tick();
	TEST_CHECK(rises[0] == 100U && rises[1] == 1000U);

	/* off: low at once */
	wr(PWM + CTL, 0x8100U);
	TEST_CHECK(level[0] == 0 && level[1] == 1);
	restart();
}

/* 7 clocks of 27 MHz are 25.9 of 100 MHz: rounded up, and the rest is kept */
static void test_no_drift(void)
{
	clock_on();
	wr(PWM + RNG1, 7U);
	wr(PWM + DAT1, 3U);
	wr(PWM + CTL, 0x81U);
	TEST_CHECK(level[0] == 1);
	next_change(12U, 0U, 0);	/*  3 / 27 us: 11.1 */
	next_change(14U, 0U, 1);	/*  7:         25.9 */
	next_change(12U, 0U, 0);	/* 10:         37.04 */
	next_change(14U, 0U, 1);	/* 14:         51.9 */
	rises[0] = 0U;
	now += 700U;			/* 27 periods */
	(void)tick();
	TEST_CHECK(rises[0] == 27U);
	now += 700000000U - 52U - 700U;
	(void)tick();
	TEST_CHECK(rises[0] == 27000000U - 2U);
	restart();
}

static void test_levels(void)
{
	clock_on();
	wr(PWM + RNG1, 100U);
	wr(PWM + DAT1, 100U);			/* always high */
	wr(PWM + CTL, 0x81U);
	TEST_CHECK(level[0] == 1);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	wr(PWM + CTL, 0x91U);			/* POLA */
	TEST_CHECK(level[0] == 0);
	wr(PWM + DAT1, 0U);
	TEST_CHECK(level[0] == 1);
	wr(PWM + DAT1, 27U);
	TEST_CHECK(level[0] == 0);
	next_change(100U, 0U, 1);
	wr(PWM + CTL, 0x88U);			/* off, SBIT */
	TEST_CHECK(level[0] == 1);
	wr(PWM + CTL, 0x80U);
	TEST_CHECK(level[0] == 0);
	wr(PWM + RNG1, 0U);			/* no period */
	wr(PWM + CTL, 0x81U);
	TEST_CHECK(level[0] == 0);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	restart();
	/* modes that are not there send nothing */
	clock_on();
	wr(PWM + DAT1, 16U);
	wr(PWM + CTL, 0x01U);
	TEST_CHECK(level[0] == 0 && rd(PWM + STA) == 2U);
	wr(PWM + CTL, 0x83U);
	TEST_CHECK(level[0] == 0);
	wr(PWM + CTL, 0xA1U);
	TEST_CHECK(level[0] == 0);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	wr(PWM + CTL, 0x81U);
	TEST_CHECK(level[0] == 1);
	restart();
}

static void test_clock(void)
{
	wr(PWM + RNG1, 1000U);
	wr(PWM + DAT1, 400U);
	wr(PWM + CTL, 0x81U);
	TEST_CHECK(rd(PWM + STA) == 2U);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);	/* no clock yet */
	now += 5000U;
	/* PLLD_PER / 15 = 50 MHz, what Linux chooses */
	wr(CM + 4U, PASSWORD | (15U << 12));
	wr(CM, PASSWORD | 0x16U);
	next_change(800U, 0U, 0);
	/* stopped: stays low; started: a new period */
	wr(CM, PASSWORD | 0x06U);
	now += 1000000U;
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(level[0] == 0);
	wr(CM, PASSWORD | 0x16U);
	TEST_CHECK(level[0] == 1);
	next_change(800U, 0U, 0);
	next_change(1200U, 0U, 1);
	wr(CM, PASSWORD | 0x36U);			/* KILL, with ENAB */
	TEST_CHECK(rd(PWM + STA) == 2U);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	/* 2.5: the fraction counts only with MASH. 54 / 2.5 = 21.6 MHz */
	wr(CM, PASSWORD | 0x20U);
	wr(CM + 4U, PASSWORD | 0x2800U);
	wr(PWM + CTL, 0U);
	wr(PWM + RNG1, 540U);
	wr(PWM + DAT1, 270U);
	wr(PWM + CTL, 0x81U);
	wr(CM, PASSWORD | 0x11U);
	next_change(1000U, 0U, 0);
	wr(CM, PASSWORD | 0x211U);
	TEST_CHECK(level[0] == 1);
	next_change(1250U, 0U, 0);
	/* no source, no divisor */
	wr(CM, PASSWORD | 0x10U);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	wr(CM + 4U, PASSWORD);
	wr(CM, PASSWORD | 0x11U);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	restart();
}

static void test_bad_accesses(void)
{
	uint64 value;

	TEST_CHECK(m->mmio->read(dev, PWM + RNG1, 2U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, PWM + 0x28U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->write(dev, PWM + 0x12U, 4U, 0U) != 0);
	TEST_CHECK(m->mmio->write(dev, CM + 8U, 4U, 0U) != 0);
	TEST_CHECK(m->mmio->write(dev, CM - 4U, 4U, 0U) != 0);
}

int main(void)
{
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;

	target.time_now = time_now;
	target.time_frequency_hz = time_frequency_hz;
	node.path = "/pwm@fe20c000";
	node.matched_compatible = "brcm,bcm2835-pwm";
	node.ops = &node_ops;
	memset(&create, 0, sizeof(create));
	create.node = &node;
	create.target_ops = &target;
	clock_window = 4U;
	TEST_CHECK(m->create(&create, &dev) != 0);
	clock_window = 8U;
	source_cells = 3U;
	TEST_CHECK(m->create(&create, &dev) != 0);
	source_cells = 0U;
	TEST_CHECK(m->create(&create, &dev) != 0);
	source_cells = 4U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	resources.struct_size = sizeof(resources);
	resources.gpio_resolve = gpio_resolve;
	resources.publish_gpio_outputs = publish_gpio_outputs;
	resources.request_tick = request_tick;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	TEST_CHECK(m->connect(dev, &connect) == 0);
	TEST_CHECK(m->reset(dev) == 0);

	test_reset_values();
	test_registers();
	test_motor();
	test_no_drift();
	test_levels();
	test_clock();
	test_bad_accesses();
	m->destroy(dev);
	printf("test_bcm2835_pwm: PASS\n");
	return 0;
}
