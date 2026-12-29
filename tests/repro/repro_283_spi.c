/* Issue 283: the SPI controllers of the F7 and the H7, and their bus. SPDX-License-Identifier: MIT */
#include "models.h"

/* A second chip, for one of the cases */
static sint32 get_spi_peripheral(void *c, uint32 index, const AthrillDeviceSpiPeripheralOps **ops, void **instance);
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line);
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge cb, void *instance);
#define get_spi_peripheral(...) get_spi_peripheral_base(__VA_ARGS__)
#define get_gpio(...) get_gpio_base(__VA_ARGS__)
#define watch_gpio(...) watch_gpio_base(__VA_ARGS__)
#define main spi_test_main
#include "../test_stm32_spi.c"
#undef main
#undef get_spi_peripheral
#undef get_gpio
#undef watch_gpio
#include "repro.h"

static std_bool two;
static FakeChip second;
static AthrillDeviceGpioEdge second_callback;
static void *second_instance;

static sint32 get_spi_peripheral(void *c, uint32 index, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	if (two && (index == 1U)) {
		*ops = &chip_ops;
		*instance = &second;
		return 0;
	}
	return get_spi_peripheral_base(c, index, ops, instance);
}
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	if (two && (index == 1U) && (strcmp(property, "cs-gpios") == 0)) {
		line->value = 0x45U;
		return 0;
	}
	return get_gpio_base(c, property, index, line);
}
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge cb, void *instance)
{
	if (line.value == 0x45U) {
		second_callback = cb;
		second_instance = instance;
		return 0;
	}
	return watch_gpio_base(c, line, cb, instance);
}

static void tick_once(void)
{
	if (m->tick != NULL) {
		AthrillDeviceTickResult result = {0};

		TEST_CHECK(m->tick(dev, clock_now, &result) == 0);
	}
}
/* 8 bits, FRXTH, master, on */
static void f7(uint32 cr1, uint32 cr2)
{
	make(&athrill_device_stm32_spi_model, 0x40013400U);
	wr(F7_CR2, 4U, (7U << 8) | (1U << 12) | cr2);
	wr(F7_CR1, 4U, (1U << 6) | (1U << 2) | cr1);
}
/* 8 bits, on, started without an end */
static void h7(uint32 cfg1, uint32 ier)
{
	make(&athrill_device_stm32h7_spi_model, 0x40003800U);
	wr(0x08U, 4U, 7U | cfg1);
	wr(0x10U, 4U, ier);
	wr(0x00U, 4U, 1U);
	wr(0x00U, 4U, 1U | (1U << 9));
}

static int f7_interrupt(void)
{
	f7(0U, (1U << 7) | (1U << 6));	/* TXEIE, RXNEIE */
	wr(F7_DR, 1U, 0x12U);
	tick_once();
	return repro_result(raised[36] == 0U, "TXEIE and RXNEIE 1, SR 0x%x (TXE 0x2, RXNE 0x1): %u interrupts", rd(F7_SR, 4U), raised[36]);
}

static int h7_interrupt(void)
{
	h7(0U, 3U);			/* RXPIE, TXPIE */
	wr(0x20U, 1U, 0x12U);
	tick_once();
	return repro_result(raised[36] == 0U, "RXPIE and TXPIE 1, SR 0x%x (RXP 0x1, TXP 0x2): %u interrupts", rd(0x14U, 4U), raised[36]);
}

static int f7_overrun(void)
{
	uint32 i, sr;

	f7(0U, 0U);
	for (i = 0U; i < 6U; i++) {
		wr(F7_DR, 1U, i);
	}
	sr = rd(F7_SR, 4U);
	return repro_result((sr & (1U << 6)) == 0U, "6 bytes into a receive FIFO of 4: SR 0x%x (OVR 0x40)", sr);
}

static int h7_overrun(void)
{
	uint32 i, sr;

	h7(0U, 0U);
	for (i = 0U; i < 20U; i++) {
		wr(0x20U, 1U, i);
	}
	sr = rd(0x14U, 4U);
	return repro_result((sr & (1U << 6)) == 0U, "20 bytes into a receive FIFO of 16: SR 0x%x (OVR 0x40)", sr);
}

static int f7_lsbfirst(void)
{
	f7(1U << 7, 0U);
	cs(TRUE);
	cs(FALSE);
	wr(F7_DR, 1U, 0x01U);
	return repro_result(chip.command != 0x80U, "LSBFIRST 1, 0x01 is sent: the chip gets 0x%02x (0x80 with bit 0 first)", chip.command);
}

static int h7_threshold(void)
{
	uint32 sr;

	h7((3U << 5) | (1U << 14), 0U);	/* FTHLV 4 frames, RXDMAEN */
	wr(0x20U, 1U, 0x12U);
	sr = rd(0x14U, 4U);
	return repro_result(((sr & 1U) != 0U) || rx_level, "threshold of 4, 1 byte is there: SR 0x%x (RXP 0x1), DMA request %u",
		sr, rx_level ? 1U : 0U);
}

/* The line stays low over a reset: the runtime tells a watcher of changes only (resource_publish_gpio_outputs). */
static int cs_low_at_reset(void)
{
	uint8 before, after;

	f7(0U, 0U);
	cs(TRUE);
	cs(FALSE);
	before = f7_send(0x12U);
	TEST_CHECK(m->reset(dev) == 0);
	wr(F7_CR2, 4U, (7U << 8) | (1U << 12));
	wr(F7_CR1, 4U, (1U << 6) | (1U << 2));
	after = f7_send(0x12U);
	return repro_result(after != before, "chip select low before and after a reset: the answer to 0x12 is 0x%02x, then 0x%02x (0xff: no chip)", before, after);
}

static int two_chips(void)
{
	two = TRUE;
	f7(0U, 0U);
	cs(TRUE);
	second_callback(second_instance, TRUE);
	cs(FALSE);
	second_callback(second_instance, FALSE);
	(void)f7_send(0x12U);
	return repro_result(second.position == 0U, "both selected, 1 byte sent: the first gets %u, the second %u", chip.position, second.position);
}

static const ReproCase cases[] = {
	{ "f7-interrupt", f7_interrupt }, { "h7-interrupt", h7_interrupt }, { "f7-overrun", f7_overrun },
	{ "h7-overrun", h7_overrun }, { "f7-lsbfirst", f7_lsbfirst }, { "h7-threshold", h7_threshold },
	{ "cs-low-at-reset", cs_low_at_reset }, { "two-chips", two_chips },
};
REPRO_MAIN(cases)
