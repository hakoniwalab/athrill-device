/* Shared EV3 board test target. SPDX-License-Identifier: MIT */
#ifndef AM1808_BOARD_H
#define AM1808_BOARD_H

#include "models.h"
#include "test_check.h"

#include <string.h>
#ifndef _WIN32
#include <unistd.h>
#endif

static uint64 clock_now;
static unsigned interrupts[101];
static std_bool active[101];
static uint8 console_bytes[8];
static unsigned console_count;
static const char *image;
static const char *output;
static uint8 memory[2048];

static uint64 now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return 300000000;
}

static sint32 host(void *target, const char *key, const char **value)
{
	(void)target;
	if (image && !strcmp(key, "DEVICE_CONFIG_SDCARD_IMAGE")) {
		*value = image;
		return 0;
	}
	if (output && !strcmp(key, "DEVICE_CONFIG_LCD_FILE")) {
		*value = output;
		return 0;
	}
	return -1;
}

static sint32 irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value < 101);
	active[line.value] = high;
	if (high) {
		interrupts[line.value]++;
	}
	return 0;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	line->value = spec->cells[0];
	return 0;
}

static void end_batch(void *target)
{
	(void)target;
}

static sint32 console(void *target, uint32 channel, uint8 data)
{
	(void)target;
	TEST_CHECK(channel == 0 && console_count < sizeof(console_bytes));
	console_bytes[console_count++] = data;
	return 0;
}

typedef struct {
	uint64 address, size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

static Window windows[48];
static unsigned count;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(count < 48);
	windows[count++] = (Window){ address, size, ops, instance };
	token->value = count;
	return 0;
}

static Window *window(uint64 address)
{
	for (unsigned i = 0; i < count; i++) {
		if (address >= windows[i].address && address < windows[i].address + windows[i].size) {
			return &windows[i];
		}
	}
	TEST_CHECK(0);
	return NULL;
}

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if (address < sizeof(memory)) {
		TEST_CHECK(address + size <= sizeof(memory));
		memcpy(data, memory + address, size);
		return 0;
	}
	Window *w = window(address);
	uint64 value;
	TEST_CHECK(w->ops->read(w->instance, address, size, &value) == 0);
	memcpy(data, &value, size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if (address < sizeof(memory)) {
		TEST_CHECK(address + size <= sizeof(memory));
		memcpy(memory + address, data, size);
		return 0;
	}
	Window *w = window(address);
	uint64 value = 0;
	memcpy(&value, data, size);
	return w->ops->write(w->instance, address, size, value);
}

static const AthrillDeviceTargetOps target = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency,
	.irq_set = irq, .irq_resolve = resolve, .host_value = host, .end_batch = end_batch,
	.mmio_register = register_window, .memory_read = memory_read, .memory_write = memory_write,
	.console_write = console
};

static void write_reg(unsigned address, uint32 data)
{
	TEST_CHECK(memory_write(NULL, address, &data, 4) == 0);
}

static uint32 read_reg(unsigned address)
{
	uint32 data;
	TEST_CHECK(memory_read(NULL, address, &data, 4) == 0);
	return data;
}

static void board_tick(AthrillDeviceRuntime *runtime, uint64 time)
{
	AthrillDeviceTickResult result;
	clock_now = time;
	TEST_CHECK(athrill_device_tick(runtime, time, &result) == 0);
}

static sint32 rebuild_board(const char *dtb, const AthrillDeviceTargetOps *ops,
	const AthrillDevicePluginPath *plugin, AthrillDeviceRuntime *old, AthrillDeviceRuntime **runtime)
{
	const char *const compatibles[] = { "lego,ev3", "ti,am1808", "arm,arm926ej-s", "ti,cp-intc" };
	AthrillDeviceHostValue skip = { ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1" };
	AthrillDeviceBuildOptions options = {
		.dtb_path = dtb, .target_compatibles = compatibles, .target_compatible_count = 4,
		.plugins = plugin, .plugin_count = plugin != NULL,
		.host_values = &skip, .host_value_count = 1
	};
	count = 0;
	clock_now = 0;
	memset(interrupts, 0, sizeof(interrupts));
	return athrill_device_rebuild(old, &options, ops, NULL, runtime);
}

#ifdef EV3_DTB
static sint32 try_board_with_plugin(const AthrillDeviceTargetOps *ops,
	const AthrillDevicePluginPath *plugin, AthrillDeviceRuntime **runtime)
{
	return rebuild_board(EV3_DTB, ops, plugin, NULL, runtime);
}

static sint32 try_board(const AthrillDeviceTargetOps *ops, AthrillDeviceRuntime **runtime)
{
	return try_board_with_plugin(ops, NULL, runtime);
}

static inline AthrillDeviceRuntime *build_board(void)
{
	AthrillDeviceRuntime *runtime;
	TEST_CHECK(try_board(&target, &runtime) == 0);
	return runtime;
}
#endif

#endif
