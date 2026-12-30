/* ESP32-C3 and ESP32-S3 GPIO through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

#define GPIO 0x60004000U
#define MUX 0x60005000U
#define SOURCE 0x50000000U
#define PATH "/gpio@60004000"
#define PIN(p) (GPIO + 0x74U + 4U * (p))
#define PAD(p) (MUX + 4U + 4U * (p))
#define SELECT(p) (GPIO + 0x554U + 4U * (p))

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio[3];
static void *instance[3];
static uint32 irq, batches, transitions;
static const char *events;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *device, AthrillDeviceMmioToken *token)
{
	(void)target;
	uint32 index = address == GPIO ? 0U : address == MUX ? 1U : 2U;

	TEST_CHECK(address == GPIO || address == MUX || address == SOURCE);
	TEST_CHECK(size == (index ? 0x100U : 0x1000U) && !mmio[index]);
	mmio[index] = ops;
	instance[index] = device;
	token->value = index;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value < 3U && mmio[token.value]);
	mmio[token.value] = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1 && (spec->cells[0] == 7 || spec->cells[0] == 8));
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value == 7 || line.value == 8);
	uint32 mask = 1U << (line.value - 7);

	TEST_CHECK(((irq & mask) != 0) != high);
	irq ^= mask;
	transitions++;
	return 0;
}

static void batch(void *target)
{
	(void)target;
	batches++;
}

static uint64 rate(void *target)
{
	(void)target;
	return 1000;
}

static sint32 setting(void *target, const char *key, const char **value)
{
	(void)target;
	if (events && !strcmp(key, "DEVICE_CONFIG_BUTTON_EVENTS")) {
		*value = events;
		return 0;
	}
	return -1;
}

static sint32 build(const char *name)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .end_batch = batch, .time_frequency_hz = rate,
		.host_value = setting
	};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32-gpio-%s.dtb", name);
	irq = 0;
	batches = 0;
	transitions = 0;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *name)
{
	TEST_CHECK(build(name) == 0 && mmio[0] && mmio[1] && instance[0] == instance[1]);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && !irq && !batches);
}

static void stop(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(!mmio[0] && !mmio[1] && !mmio[2]);
}

static uint32 read_reg(uint32 address)
{
	uint64 value;

	TEST_CHECK(mmio[0]->read(instance[0], address, 4, &value) == 0);
	return (uint32)value;
}

static void write_reg(uint32 address, uint32 value)
{
	uint32 index = address < GPIO ? 2U : address < MUX ? 0U : 1U;

	TEST_CHECK(mmio[index]->write(instance[index], address, 4, value) == 0);
}

static std_bool level(uint32 p)
{
	std_bool value;

	TEST_CHECK(athrill_device_gpio_level(runtime, PATH, p, &value) == 0);
	return value;
}

static void drive(uint32 p, std_bool value)
{
	TEST_CHECK(athrill_device_gpio_drive(runtime, PATH, p, value) == 0);
}

static void construction(void)
{
	static const char *const bad[] = {
		"short", "long", "missing", "cells", "no-irq", "extra-irq", "numbers", "lines", "few-lines",
		"many-lines", "duplicate", "large-c3", "large-s3", "many", "bad-size", "bad-line"
	};

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(bad[i]) == -1 && !runtime && !mmio[0] && !mmio[1] && !mmio[2]);
	}
	start("limit");
	write_reg(SELECT(0), 31);
	write_reg(SOURCE, 1);
	write_reg(SOURCE + 0x1c, 1);
	TEST_CHECK(level(0));
	stop();
	start("s3-cpu");
	write_reg(PIN(0), 0x4000);
	write_reg(GPIO + 0x48, 1);
	TEST_CHECK(read_reg(GPIO + 0x60) == 1 && !irq && !batches);
	stop();
}

static void button(void)
{
	AthrillDeviceTickResult result;
	uint32 mask = 1U << 9;

	events = "1:boot:down,2:boot:up";
	start("button");
	TEST_CHECK(level(9) && (read_reg(PAD(9)) & 0x300) == 0x300);
	write_reg(PIN(9), 0x2100);
	TEST_CHECK(athrill_device_tick(runtime, 1, &result) == 0);
	TEST_CHECK(!level(9) && !(read_reg(GPIO + 0x3c) & mask));
	TEST_CHECK(read_reg(GPIO + 0x5c) == mask && irq == 1 && !batches);
	write_reg(GPIO + 0x4c, mask);
	TEST_CHECK(!irq && batches == 1);
	TEST_CHECK(athrill_device_tick(runtime, 2, &result) == 0 && level(9) && !irq && batches == 1);
	stop();
	events = NULL;
}

static void strapping(void)
{
	uint64 value;

	start("c3");
	TEST_CHECK(read_reg(GPIO + 0x38) == 8);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(mmio[0]->read(instance[0], GPIO + 1, 4, &value) == -1);
	drive(9, FALSE);
	drive(2, TRUE);
	TEST_CHECK(read_reg(GPIO + 0x38) == 1);
	drive(8, TRUE);
	TEST_CHECK(read_reg(GPIO + 0x38) == 1 && level(8));
	TEST_CHECK(athrill_device_reset(runtime) == 0 && read_reg(GPIO + 0x38) == 5);
	TEST_CHECK(!batches);
	stop();

	start("s3");
	drive(46, TRUE);
	drive(0, FALSE);
	TEST_CHECK(read_reg(GPIO + 0x38) == 4);
	drive(45, TRUE);
	TEST_CHECK(read_reg(GPIO + 0x38) == 4);
	stop();
}

static void outputs(const char *name, uint32 count)
{
	start(name);
	for (uint32 p = 0; p < count; p++) {
		if (p >= 22 && p <= 25) {
			TEST_CHECK(athrill_device_gpio_drive(runtime, PATH, p, TRUE) == -1);
			continue;
		}
		write_reg(PAD(p), 0x1200);
	}
	for (uint32 b = 0; b < (count + 31U) / 32U; b++) {
		uint32 mask = count == 22 ? 0x3fffff : b ? 0x1ffff : 0xfc3fffff;
		uint32 offset = b * 12U;

		write_reg(GPIO + 0x24 + offset, mask);
		write_reg(GPIO + 0x08 + offset, mask);
		TEST_CHECK(read_reg(GPIO + 0x3c + b * 4U) == mask);
		for (uint32 i = 0; i < 32; i++) {
			if (mask & (1U << i)) {
				TEST_CHECK(level(32U * b + i));
			}
		}
		write_reg(GPIO + 0x0c + offset, mask);
		TEST_CHECK(!read_reg(GPIO + 0x3c + b * 4U));
		for (uint32 i = 0; i < 32; i++) {
			if (mask & (1U << i)) {
				TEST_CHECK(!level(32U * b + i));
			}
		}
		write_reg(GPIO + 0x28 + offset, mask);
	}
	TEST_CHECK(!batches && !transitions);
	/* The first low drive has the same level as the floating pin. */
	drive(1, FALSE);
	write_reg(PAD(1), 0x1300);
	TEST_CHECK(!level(1));
	write_reg(GPIO + 0x08, 2);
	write_reg(GPIO + 0x24, 2);
	drive(1, FALSE);
	TEST_CHECK(level(1));
	write_reg(GPIO + 0x28, 2);
	TEST_CHECK(!level(1));
	stop();
}

static void signals(void)
{
	start("signals");
	write_reg(PAD(0), 0x1200);
	write_reg(PAD(1), 0x1200);
	write_reg(SELECT(0), 45);
	write_reg(SELECT(1), 45);
	write_reg(SOURCE, 9);
	write_reg(SOURCE + 0x1c, 1);
	TEST_CHECK(level(0) && level(1) && (read_reg(GPIO + 0x3c) & 3) == 3);
	write_reg(SELECT(1), 127);
	TEST_CHECK(level(0) && !level(1));
	write_reg(SOURCE + 0x1c, 2);
	write_reg(SOURCE + 0x28, 1);
	TEST_CHECK(!level(0) && level(1));
	stop();
}

static void interrupts(void)
{
	start("s3");
	write_reg(PAD(32), 0x1200);
	write_reg(PAD(48), 0x1200);
	write_reg(PIN(32), 0x6080);
	write_reg(PIN(48), 0x2080);
	write_reg(GPIO + 0x30, 0x10001);
	TEST_CHECK(!batches);
	write_reg(GPIO + 0x14, 0x10001);
	TEST_CHECK(irq == 3 && transitions == 2 && batches == 1);
	TEST_CHECK(read_reg(GPIO + 0x68) == 0x10001 && read_reg(GPIO + 0x6c) == 1);
	write_reg(GPIO + 0x58, 1);
	TEST_CHECK(irq == 1 && batches == 2);
	write_reg(GPIO + 0x58, 1);
	write_reg(GPIO + 0x18, 0x10001);
	TEST_CHECK(irq == 1 && batches == 2);
	write_reg(GPIO + 0x58, 0x10000);
	TEST_CHECK(!irq && batches == 3);
	write_reg(GPIO + 0x34, 0x10000);
	drive(48, TRUE);
	TEST_CHECK(irq == 1 && batches == 3);
	write_reg(PIN(48), 0x4000);
	TEST_CHECK(irq == 2 && transitions == 7 && batches == 4);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && !irq && batches == 4);
	stop();
}

int main(void)
{
	construction();
	button();
	strapping();
	outputs("c3", 22);
	outputs("s3", 49);
	signals();
	interrupts();
	return 0;
}
