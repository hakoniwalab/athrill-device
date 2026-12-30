/* ESP32 A/D converters through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#define BASE 0x60040000U
#define START 0x20000000U
#define BOTH 0xc0000000U
#define MEAS 0x60000U
#define DONE 0x10000U

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio, *gpio;
static void *instance, *gpio_instance;
static uint64 now;
static std_bool irq, skip;
static uint32 batches, edges;

static uint32 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(!mmio->read(instance, BASE + offset, 4, &value));
	return (uint32)value;
}

static void write_reg(uint32 offset, uint32 value)
{
	TEST_CHECK(!mmio->write(instance, BASE + offset, 4, value));
}

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *device, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(address == BASE || address == 0x50000000);
	token->value = address;
	if (address == BASE) {
		TEST_CHECK(!mmio && (size == 0x40 || size == 0x400 || size == 0x1000));
		mmio = ops;
		instance = device;
	} else {
		gpio = ops;
		gpio_instance = device;
	}
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	if (token.value == BASE) {
		TEST_CHECK(mmio);
		mmio = NULL;
	} else {
		gpio = NULL;
	}
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1);
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value == 7 && high != irq);
	irq = high;
	edges++;
	/* Both results must already be visible inside the interrupt callback. */
	TEST_CHECK((read_reg(0x48) != 0) == high);
	if (high) {
		TEST_CHECK(read_reg(0x2c) == (edges == 1 ? 2048U : 0U) && read_reg(0x30) == 3072);
	}
	return 0;
}

static void batch(void *target)
{
	(void)target;
	batches++;
}

static uint64 time_now(void *target)
{
	(void)target;
	return now;
}

static uint64 rate(void *target)
{
	(void)target;
	return 160000000;
}

static sint32 build(const char *name)
{
	static const AthrillDeviceHostValue opt_in = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .end_batch = batch,
		.time_now = time_now, .time_frequency_hz = rate
	};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path, .host_values = &opt_in, .host_value_count = skip};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32-adc-%s.dtb", name);
	now = 0;
	batches = 0;
	edges = 0;
	irq = FALSE;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *name)
{
	TEST_CHECK(!build(name) && mmio);
	TEST_CHECK(!athrill_device_reset(runtime) && !irq && !batches);
}

static void stop(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(!mmio && !gpio);
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;

	now = clock;
	TEST_CHECK(!athrill_device_tick(runtime, now, &result) && result.can_skip);
	return result.next_event_interval;
}

static void construction(void)
{
	static const char *const bad[] = {
		"scale-short", "scale-zero", "short", "short-s3", "long-s3", "no-reg", "extra-reg", "unaligned", "missing", "one", "two",
		"zero-apb", "zero-pll", "zero-rtc", "empty-irq", "extra-irq", "s3-irq", "extra-input",
		"extra-input-s3", "bad-input", "unknown-input"
	};

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(bad[i]) == -1 && !runtime && !mmio);
	}
	start("plain");
	TEST_CHECK(read_reg(0x3fc) == 0x02007171 && read_reg(0xffc) == 0);
	write_reg(0x40, BOTH);
	write_reg(0x20, BOTH | START);
	now = 199;
	TEST_CHECK(!read_reg(0x48));
	now++;
	TEST_CHECK(read_reg(0x48) == BOTH && !read_reg(0x2c) && !read_reg(0x30));
	TEST_CHECK(!irq && !batches && !edges);
	stop();
}

static void c3(void)
{
	start("c3");
	TEST_CHECK(tick(0) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0, 2 << 7);
	write_reg(0x40, BOTH);
	write_reg(0x20, BOTH | START);
	TEST_CHECK(tick(1) == 99 && !irq);
	TEST_CHECK(gpio && !gpio->write(gpio_instance, 0x50000000, 4, 1));
	TEST_CHECK(!gpio->write(gpio_instance, 0x5000001c, 4, 1));
	TEST_CHECK(tick(99) == 1 && !irq);
	TEST_CHECK(tick(100) == ATHRILL_DEVICE_NO_EVENT && irq && edges == 1 && !batches);
	TEST_CHECK(read_reg(0x44) == BOTH && read_reg(0x48) == BOTH);
	write_reg(0x4c, 0x80000000);
	TEST_CHECK(irq && !batches && read_reg(0x48) == 0x40000000);
	write_reg(0x4c, 0x40000000);
	TEST_CHECK(!irq && batches == 1 && edges == 2);
	/* Poll an empty slot, a failed source and a channel beyond ADC1. */
	for (uint32 channel = 1; channel <= 5; channel += 2) {
		write_reg(0x20, 0);
		write_reg(0x20, 0x80000000 | START | (channel << 25));
		now += 99;
		TEST_CHECK(!read_reg(0x44) && read_reg(0x2c) == (channel == 1 ? 2048U : 0U));
		now++;
		uint32 before = (channel + 1) / 2;

		TEST_CHECK(!read_reg(0x2c) && irq && batches == before);
		write_reg(0x4c, BOTH);
		TEST_CHECK(!irq && batches == before + 1);
	}
	stop();
}

static void s3(void)
{
	start("scale");
	stop();
	start("s3");
	TEST_CHECK(read_reg(0) == 0x20040002 && read_reg(0x24) == 0x40050002);
	write_reg(0x14, 0);
	write_reg(0x38, 0);
	write_reg(0x24, 3);
	write_reg(0x0c, MEAS | (1U << 21));
	write_reg(0x30, MEAS | (1U << 28));
	TEST_CHECK(tick(0) == 458);
	now = 457;
	TEST_CHECK(!(read_reg(0x0c) & DONE));
	now++;
	TEST_CHECK((read_reg(0x0c) & 0x1ffff) == (DONE | 2048));
	TEST_CHECK(tick(458) == 228 && !(read_reg(0x30) & DONE));
	TEST_CHECK(tick(686) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK((read_reg(0x30) & 0x1ffff) == (DONE | 4095));
	write_reg(0x0c, 0);
	write_reg(0x0c, MEAS | (1U << 20));
	TEST_CHECK((read_reg(0x0c) & 0x1ffff) == 2048);
	now += 458;
	TEST_CHECK((read_reg(0x0c) & 0x1ffff) == DONE);
	TEST_CHECK(!irq && !edges && !batches);
	stop();
}

int main(void)
{
	construction();
	c3();
	s3();
	skip = TRUE;
	c3();
	s3();
	return 0;
}
