/* ESP32-C3 system timer through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#define BASE 0x60023000U
#define LATCH (1U << 30)
#define PERIOD (1U << 30)

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *timer;
static uint64 now, frequency, window_size;
static uint32 levels, edges, batches;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(address == BASE && size == window_size && !mmio);
	mmio = ops;
	timer = instance;
	token->value = 1U;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value == 1U);
	mmio = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1U && spec->cells[0] >= 7U && spec->cells[0] <= 9U);
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value >= 7U && line.value <= 9U);
	uint32 bit = 1U << (line.value - 7U);

	TEST_CHECK(((levels & bit) != 0U) != level);
	levels ^= bit;
	edges++;
	return 0;
}

static void end_batch(void *target)
{
	(void)target;
	batches++;
}

static uint64 clock_now(void *target)
{
	(void)target;
	return now;
}

static uint64 rate(void *target)
{
	(void)target;
	return frequency;
}

static sint32 build(const char *name, uint64 size, uint64 hz)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = rate,
		.end_batch = end_batch
	};
	static const AthrillDeviceHostValue skip = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path, .host_values = &skip, .host_value_count = 1};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32c3-systimer-%s.dtb", name);
	window_size = size;
	frequency = hz;
	now = 0;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void write_reg(uint32 offset, uint32 value)
{
	TEST_CHECK(mmio->write(timer, BASE + offset, 4U, value) == 0);
}

static uint32 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(mmio->read(timer, BASE + offset, 4U, &value) == 0 && value <= UINT32_MAX);
	return (uint32)value;
}

static uint64 tick(uint64 time)
{
	AthrillDeviceTickResult result;

	now = time;
	TEST_CHECK(athrill_device_tick(runtime, now, &result) == 0 && result.can_skip);
	return result.next_event_interval;
}

static uint64 latch(unsigned n)
{
	write_reg(0x04 + 4 * n, LATCH);
	TEST_CHECK(read_reg(0x04 + 4 * n) == 0x20000000U);
	return ((uint64)read_reg(0x40 + 8 * n) << 32) | read_reg(0x44 + 8 * n);
}

static void construction(void)
{
	uint64 value;

	TEST_CHECK(build("short", 0xfc, 160000000) == -1 && !runtime && !mmio);
	TEST_CHECK(build("missing", 0x100, 160000000) == -1 && !runtime && !mmio);
	TEST_CHECK(build("zero", 0x100, 160000000) == -1 && !runtime && !mmio);
	TEST_CHECK(build("two", 0x100, 160000000) == -1 && !runtime && !mmio);
	TEST_CHECK(build("irq", 0x100, 160000000) == -1 && !runtime && !mmio);
	TEST_CHECK(build("plain", 0x100, 0) == -1 && !runtime && !mmio);
	TEST_CHECK(build("plain", 0x100, 160000000) == 0 && mmio);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(read_reg(0) == 0x46000000U && read_reg(0xfc) == 0x2006171U);
	TEST_CHECK(mmio->read(timer, BASE + 0x100, 4U, &value) == -1);
	TEST_CHECK(mmio->write(timer, BASE - 4, 4U, 1U) == -1);
	TEST_CHECK(mmio->read(timer, BASE + 1, 4U, &value) == -1);
	TEST_CHECK(mmio->write(timer, BASE, 2U, 0) == -1);
	write_reg(0, 0x46c00000);
	write_reg(0x64, 7);
	write_reg(0x28, 1);
	write_reg(0x54, 1);
	TEST_CHECK(tick(0) == 10U && tick(10) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(read_reg(0x70) == 2 && !edges);
	athrill_device_destroy(runtime);
	TEST_CHECK(!mmio);
}

static void counters(void)
{
	TEST_CHECK(tick(159) == ATHRILL_DEVICE_NO_EVENT && latch(0) == 15 && latch(1) == 0);
	write_reg(0, 0x26000000U);
	write_reg(0x14, 0xffffffffU);
	write_reg(0x18, 0xfffffffeU);
	write_reg(0x60, 1);
	TEST_CHECK(tick(180) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(latch(0) == 15 && latch(1) == 1);
	write_reg(0, 0x66000000U);
	TEST_CHECK(tick(200) == ATHRILL_DEVICE_NO_EVENT && latch(0) == 17 && latch(1) == 3);
}

static void alarms(void)
{
	write_reg(0, 0x66c00000);
	write_reg(0x64, 7);
	write_reg(0x28, 22);
	write_reg(0x54, 1);
	write_reg(0x2c, 0);
	write_reg(0x30, 8);
	write_reg(0x3c, 0x80000000U);
	write_reg(0x58, 1);
	TEST_CHECK(tick(201) == 49 && tick(249) == 1 && !levels);
	uint32 before = batches;

	TEST_CHECK(tick(250) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(levels == 6 && edges == 2 && batches == before + 1);
	write_reg(0x68, 2);
	TEST_CHECK(levels == 4 && read_reg(0x70) == 4);
	write_reg(0x6c, 4);
	TEST_CHECK(!levels && edges == 4);
	write_reg(0x34, PERIOD | 3U);
	write_reg(0x50, 1);
	write_reg(0, 0x67c00000U);
	TEST_CHECK(tick(251) == 29 && tick(279) == 1);
	TEST_CHECK(tick(359) == 11 && levels == 1 && edges == 5);
	write_reg(0x6c, 1);
	TEST_CHECK(tick(370) == 30 && levels == 1 && edges == 7);
	write_reg(0, 0x27c00000U);
	TEST_CHECK(tick(371) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0, 0x67c00000U);
	TEST_CHECK(tick(379) == 21);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && !levels && edges == 8);
}

static void fractional(void)
{
	TEST_CHECK(build("plain", 0x100, 100000000) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	write_reg(0, 0x46800000);
	write_reg(0x28, 1);
	write_reg(0x54, 1);
	TEST_CHECK(tick(0) == 7 && tick(6) == 1 && tick(7) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0x38, PERIOD | 1U);
	write_reg(0x54, 1);
	TEST_CHECK(tick(7) == 6 && tick(13) == 6 && tick(19) == 6 && tick(25) == 7);
	TEST_CHECK(tick(8640000000000ULL) == 7 && latch(0) == 1382400000000ULL);
	athrill_device_destroy(runtime);
}

int main(void)
{
	construction();
	TEST_CHECK(build("lines", 0x1000, 160000000) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(read_reg(0xffc) == 0);
	counters();
	alarms();
	athrill_device_destroy(runtime);
	fractional();
	return 0;
}
