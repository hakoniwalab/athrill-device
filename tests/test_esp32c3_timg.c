/* ESP32-C3 timer group through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>
#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

#define BASE 0x6001f000U

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *timer;
static uint64 now, frequency, window_size;
static uint32 levels, edges, batches, resets;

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
	TEST_CHECK(spec->cell_count == 1U && spec->cells[0] >= 7U && spec->cells[0] <= 8U);
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value >= 7U && line.value <= 8U);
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

static void reset_machine(void *target, uint32 reason)
{
	(void)target;
	TEST_CHECK(reason == 0);
	resets++;
}

static sint32 build(const char *name, uint64 size, uint64 hz, std_bool can_reset)
{
	static AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = rate,
		.end_batch = end_batch, .request_system_reset = reset_machine
	};
	static const AthrillDeviceHostValue skip = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path, .host_values = &skip, .host_value_count = 1};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32c3-timg-%s.dtb", name);
	ops.request_system_reset = can_reset ? reset_machine : NULL;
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

static void construction(void)
{
	static const char *const invalid[] = {"missing", "four", "six", "apb", "xtal", "irq", "extra", "flag"};
	uint64 value;

	for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		TEST_CHECK(build(invalid[i], 0x100, 160000000, TRUE) == -1 && !runtime && !mmio);
	}
	TEST_CHECK(build("short", 0xfc, 160000000, TRUE) == -1 && !runtime && !mmio);
	TEST_CHECK(build("plain", 0x100, 0, TRUE) == -1 && !runtime && !mmio);
	TEST_CHECK(build("plain", 0x100, 160000000, FALSE) == 0 && mmio);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(read_reg(0) == 0x60002000U && read_reg(0xf8) == 0x2006191U);
	TEST_CHECK(mmio->read(timer, BASE + 0x100, 4U, &value) == -1);
	TEST_CHECK(mmio->write(timer, BASE - 4, 4U, 1U) == -1);
	TEST_CHECK(mmio->read(timer, BASE + 1, 4U, &value) == -1);
	TEST_CHECK(mmio->write(timer, BASE, 2U, 0) == -1);
	TEST_CHECK(tick(0) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0x70, 3);
	write_reg(0, 0xc0000400);
	write_reg(0x50, 1);
	write_reg(0x48, 0xe0000000);
	FILE *log = tmpfile();

	TEST_CHECK(log && fflush(stderr) == 0);
	int saved = dup(fileno(stderr));

	TEST_CHECK(saved >= 0 && dup2(fileno(log), fileno(stderr)) >= 0);
	TEST_CHECK(tick(0) == 2 && tick(2) == 272629756);
	TEST_CHECK(read_reg(0x78) == 1 && !edges && !resets);
	write_reg(0x60, 0);
	TEST_CHECK(tick(2) == 2 && tick(4) == 272629756);
	TEST_CHECK(!resets);
	TEST_CHECK(fflush(stderr) == 0 && dup2(saved, fileno(stderr)) >= 0);
	TEST_CHECK(close(saved) == 0);
	rewind(log);
	char message[128];

	TEST_CHECK(fgets(message, sizeof(message), log) && strstr(message, "cannot reset"));
	TEST_CHECK(fgetc(log) == EOF && !ferror(log));
	TEST_CHECK(fclose(log) == 0);
	athrill_device_destroy(runtime);
	TEST_CHECK(!mmio);
}

static void boot_watchdog(void)
{
	TEST_CHECK(build("boot", 0x1000, 160000000, TRUE) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(tick(0) == 52000000);
	TEST_CHECK(tick(51999999) == 1 && !resets);
	TEST_CHECK(tick(52000000) == 324629754 && resets == 1);
	write_reg(0x48, 0);
	TEST_CHECK(tick(52000000) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(tick(52000000) == 52000000);
	write_reg(0x48, 0x48000);
	TEST_CHECK(tick(104000000) == ATHRILL_DEVICE_NO_EVENT && resets == 1);
	athrill_device_destroy(runtime);
}

static void timer_and_watchdog(void)
{
	TEST_CHECK(build("lines", 0x1000, 160000000, TRUE) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(read_reg(0xffc) == 0);
	write_reg(0x70, 3);
	write_reg(0x10, 5);
	write_reg(0, 0xe0004400);
	write_reg(0x50, 3);
	write_reg(0x54, 7);
	write_reg(0x48, 0x88000000);
	TEST_CHECK(tick(0) == 20 && tick(19) == 1 && !levels);
	uint32 before = batches;

	TEST_CHECK(tick(23) == 4194317 && levels == 3 && edges == 2 && batches == before + 1);
	TEST_CHECK(read_reg(0x78) == 3 && !(read_reg(0) & 0x400));
	write_reg(0x7c, 3);
	TEST_CHECK(!levels && edges == 4);
	write_reg(0, 0xe0004400);
	/* The divider went on: the next alarm is at 40, not 20 clocks after the late write. */
	TEST_CHECK(tick(23) == 17 && tick(39) == 1 && !levels);
	TEST_CHECK(tick(43) == 4194297 && levels == 1);
	write_reg(0x48, 0);
	write_reg(0x68, 0x80010000);
	TEST_CHECK(tick(43) == 1176 && tick(1218) == 1);
	TEST_CHECK(!(read_reg(0x68) & 0x8000));
	TEST_CHECK(tick(1219) == ATHRILL_DEVICE_NO_EVENT && read_reg(0x6c) == 294 * 128);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && !levels && edges == 6);
	athrill_device_destroy(runtime);
}

static void fractional(void)
{
	TEST_CHECK(build("plain", 0x100, 100000000, TRUE) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	write_reg(0x10, 1);
	write_reg(0, 0xe0004400);
	TEST_CHECK(tick(0) == 3 && tick(2) == 1 && tick(3) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0, 0xc0004200);
	TEST_CHECK(tick(8640000000000ULL) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0x0c, 0);
	TEST_CHECK(read_reg(4) == (uint32)((8640000000000ULL - 3) / 5));
	TEST_CHECK(read_reg(8) == ((8640000000000ULL - 3) / 5 >> 32));
	athrill_device_destroy(runtime);
}

int main(void)
{
	construction();
	boot_watchdog();
	timer_and_watchdog();
	fractional();
	return 0;
}
