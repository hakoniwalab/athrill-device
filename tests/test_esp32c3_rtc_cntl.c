/* ESP32-C3 RTC controller and timer groups through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>
#ifndef _WIN32
#include <unistd.h>
#endif

#define UNLOCK 0x50d83aa1U
#define NONE ATHRILL_DEVICE_NO_EVENT

static AthrillDeviceRuntime *runtime;
static struct {
	const AthrillDeviceMmioOps *ops;
	void *instance;
} windows[3];
static const uint64 bases[] = {0x60008000, 0x6001f000, 0x60020000};
static uint64 now, rate;
static uint32 cpu, system_cause, system_calls, batches, reads, edges;
static std_bool irq;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	for (unsigned i = 0; i < 3; i++) {
		if (address == bases[i]) {
			TEST_CHECK(!windows[i].ops && size >= 0x200);
			windows[i].ops = ops;
			windows[i].instance = instance;
			token->value = i;
			return 0;
		}
	}
	return -1;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	windows[token.value].ops = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1 && spec->cells[0] == 27);
	line->value = 27;
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value == 27 && level != irq);
	irq = level;
	edges++;
	return 0;
}

static void batch(void *target)
{
	(void)target;
	batches++;
}

static void stable(void *target)
{
	(void)target;
	reads++;
}

static uint64 clock_now(void *target)
{
	(void)target;
	return now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return rate;
}

static void cpu_reset(void *target, uint32 cause)
{
	(void)target;
	TEST_CHECK(!cpu);
	cpu = cause;
}

static void system_reset(void *target, uint32 cause)
{
	(void)target;
	system_cause = cause;
	system_calls++;
}

static AthrillDeviceTargetOps ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
	.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = frequency,
	.end_batch = batch, .stable_read = stable, .request_cpu_reset = cpu_reset, .request_system_reset = system_reset
};

static sint32 build(const char *name, uint64 hz)
{
	static const AthrillDeviceHostValue skip = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	char path[sizeof(TEST_DTB_DIR) + 64];
	AthrillDeviceBuildOptions options = {.dtb_path = path, .host_values = &skip, .host_value_count = 1};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32c3-rtc-cntl-%s.dtb", name);
	rate = hz;
	now = cpu = system_cause = system_calls = batches = reads = edges = irq = 0;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void reset(void)
{
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	system_cause = cpu = system_calls = 0;
}

static void write_word(unsigned index, uint32 offset, uint32 value)
{
	TEST_CHECK(windows[index].ops->write(windows[index].instance, bases[index] + offset, 4, value) == 0);
}

static void wr(uint32 offset, uint32 value)
{
	write_word(0, offset, value);
}

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(windows[0].ops->read(windows[0].instance, bases[0] + offset, 4, &value) == 0);
	return value;
}

static uint64 tick(uint64 t)
{
	AthrillDeviceTickResult result;

	now = t;
	TEST_CHECK(athrill_device_tick(runtime, t, &result) == 0 && result.can_skip);
	return result.next_event_interval;
}

static sint32 request(uint32 cause)
{
	return athrill_device_esp32c3_rtc_cntl_model.reset_controller->request(windows[0].instance, cause);
}

static uint64 time_value(void)
{
	wr(0x0c, 0x80000000U);
	return ((uint64)rd(0x14) << 32) | rd(0x10);
}

static void construction(void)
{
	static const char *const invalid[] = {"short", "missing", "two", "irq", "disabled", "absent",
		"wrong", "cells", "no-causes", "no-link", "one-cause"};
	uint64 value;

	for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		TEST_CHECK(build(invalid[i], 136000) == -1 && !runtime && !windows[0].ops);
	}
	TEST_CHECK(build("plain", 0) == -1);
	TEST_CHECK(build("plain", 136000) == 0);
	reset();
	TEST_CHECK(windows[0].ops->read(windows[0].instance, bases[0] + 0x200, 4, &value) == -1);
	TEST_CHECK(windows[0].ops->write(windows[0].instance, bases[0] - 4, 4, 1) == -1);
	TEST_CHECK(windows[0].ops->read(windows[0].instance, bases[0] + 1, 4, &value) == -1);
	TEST_CHECK(windows[0].ops->write(windows[0].instance, bases[0], 2, 0) == -1);
	TEST_CHECK(rd(0x38) == 0x3001 && rd(0x1fc) == 0x2007270 && reads == 2 && batches == 2);
	wr(0, 0x10);
	TEST_CHECK(!cpu && !system_cause && rd(0) == 0);
	wr(0x38, 0xffffffffU);
	TEST_CHECK(rd(0x38) == 0x030c3001);
	wr(0x18, 0x80000000U);
	wr(0x18, 0x80000000U);
	TEST_CHECK(rd(0x18) == 0x80000000U);
	athrill_device_destroy(runtime);
}

static void causes(void)
{
	static const uint32 codes[] = {0x0b, 0x0c, 0x0d, 0x11, 3, 5, 7, 8, 9, 0x14, 0x15, 0x16, 0x17,
		0x0f, 0x10, 0x12, 0x13, 1};

	TEST_CHECK(build("lines", 136000) == 0);
	reset();
	TEST_CHECK(request(0) == -1 && request(2) == -1 && request(UINT32_MAX) == -1);
	for (unsigned i = 0; i < sizeof(codes) / sizeof(codes[0]); i++) {
		uint32 code = codes[i];
		uint32 old = rd(0x38);
		uint32 before = batches;

		wr(0x50, 123);
		wr(0xa8, UNLOCK);
		wr(0x90, 0);
		now++;
		TEST_CHECK(request(code) == 0 && batches == before + 4);
		if (i < 4) {
			TEST_CHECK(cpu == code && !system_cause);
			cpu = 0;
		} else {
			TEST_CHECK(system_calls == 1 && system_cause == code && !cpu && rd(0x38) == old);
			reset();
		}
		TEST_CHECK(rd(0x38) == 0x3000 + code);
		TEST_CHECK(rd(0x50) == (i < 13 ? 123 : 0));
		TEST_CHECK(rd(0x90) == (i < 13 ? 0 : 0x13214));
		TEST_CHECK(time_value() == (code == 1 ? 0 : i + 1));
	}
	wr(0, 0x20);
	TEST_CHECK(cpu == 12 && rd(0x38) == 0x300c && rd(0) == 0);
	wr(0, 0x80000020U);
	TEST_CHECK(system_cause == 3 && rd(0) == 0);
	reset();
	TEST_CHECK(rd(0x38) == 0x3003);
	reset();
	TEST_CHECK(rd(0x38) == 0x3001 && time_value() == 0);
	athrill_device_destroy(runtime);
}

static void priority(void)
{
	static const uint32 pairs[][3] = {{3, 7, 3}, {7, 3, 7}, {9, 16, 16}, {16, 9, 16},
		{15, 19, 15}, {19, 15, 19}, {1, 16, 1}, {16, 1, 1}, {3, 11, 3}, {11, 3, 3}};

	TEST_CHECK(build("plain", 136000) == 0);
	reset();
	for (unsigned i = 0; i < sizeof(pairs) / sizeof(pairs[0]); i++) {
		TEST_CHECK(!request(pairs[i][0]) && !request(pairs[i][1]));
		TEST_CHECK(system_cause == pairs[i][2]);
		reset();
		TEST_CHECK(rd(0x38) == 0x3000 + pairs[i][2]);
	}
	athrill_device_destroy(runtime);
}

static void missing_hooks(void)
{
	ops.request_cpu_reset = ops.request_system_reset = NULL;
	TEST_CHECK(build("plain", 136000) == 0);
	reset();
	FILE *log = tmpfile();

	TEST_CHECK(log && fflush(stderr) == 0);
	int saved = dup(fileno(stderr));

	TEST_CHECK(saved >= 0 && dup2(fileno(log), fileno(stderr)) >= 0);
	wr(0, 0x20);
	wr(0, 0x80000000U);
	wr(0, 0x80000000U);
	TEST_CHECK(fflush(stderr) == 0 && dup2(saved, fileno(stderr)) >= 0);
	TEST_CHECK(close(saved) == 0);
	rewind(log);
	char message[128];

	TEST_CHECK(fgets(message, sizeof(message), log) && strstr(message, "cannot reset"));
	TEST_CHECK(fgetc(log) == EOF && !ferror(log));
	TEST_CHECK(fclose(log) == 0);
	TEST_CHECK(!system_calls && !cpu);
	reset();
	TEST_CHECK(rd(0x38) == 0x3001);
	athrill_device_destroy(runtime);

	ops.request_cpu_reset = cpu_reset;
	ops.request_system_reset = system_reset;
	for (unsigned i = 0; i < 2; i++) {
		ops.abi_minor = i ? 38 : 37;
		ops.struct_size = i ? offsetof(AthrillDeviceTargetOps, request_cpu_reset) : sizeof(ops);
		TEST_CHECK(build("plain", 136000) == 0);
		reset();
		wr(0, 0x20);
		TEST_CHECK(!cpu && rd(0x38) == 0x300c);
		athrill_device_destroy(runtime);
	}
	ops.struct_size = sizeof(ops);
}

static void timer(void)
{
	TEST_CHECK(build("lines", 136000) == 0);
	reset();
	wr(0xa8, UNLOCK);
	wr(0x90, 0);
	wr(4, 5);
	wr(8, 0x10000);
	wr(0x100, 0x408);
	TEST_CHECK(tick(0) == 5 && tick(4) == 1 && !irq && !rd(0x44));
	TEST_CHECK(tick(5) == NONE && irq && rd(0x48) == 0x400 && rd(8) == 0);
	wr(0x104, 0x400);
	TEST_CHECK(!irq && rd(0x44) == 0x400 && !rd(0x48));
	wr(0x100, 0x400);
	wr(0x4c, 0x400);
	TEST_CHECK(!irq && edges == 4 && tick(6) == NONE && !rd(0x44));
	TEST_CHECK(time_value() == 6);
	wr(0x70, 0x80000000U);
	now += 136000;
	TEST_CHECK(time_value() == 68365 && rd(0xdc) == 6);
	wr(0x70, 0x40000000U);
	now += 100;
	TEST_CHECK(time_value() == 68365);
	wr(0x70, 0);
	now += 1ULL << 48;
	TEST_CHECK(time_value() == 68365);
	athrill_device_destroy(runtime);
}

static void boot(void)
{
	TEST_CHECK(build("plain", 136000) == 0);
	reset();
	wr(0x90, 0);
	wr(0xa8, 0x50d83aa0);
	wr(0x94, 2);
	TEST_CHECK(rd(0x94) == 200000 && tick(0) == 400000);
	TEST_CHECK(tick(399999) == 1 && !system_cause);
	TEST_CHECK(tick(400000) == NONE && system_cause == 16);
	reset();
	TEST_CHECK(rd(0x38) == 0x3010 && tick(now) == 400000 && time_value() == 400000);
	TEST_CHECK(tick(800000) == NONE && system_cause == 16);
	reset();
	wr(0xa8, UNLOCK);
	wr(0x90, 0);
	TEST_CHECK(tick(1200000) == NONE && !system_cause);
	athrill_device_destroy(runtime);
}

static void standalone_groups(void)
{
	TEST_CHECK(build("standalone", 160000000) == 0);
	for (unsigned i = 1; i <= 2; i++) {
		for (unsigned act = 2; act <= 3; act++) {
			reset();
			wr(0xa8, UNLOCK);
			wr(0x90, 0);
			write_word(i, 0x50, 1);
			write_word(i, 0x48, 0x80000000U | (act << 29));
			TEST_CHECK(tick(now) == 2 && tick(now + 2) == 272629756);
			TEST_CHECK(!cpu && system_calls == 1 && system_cause == 0 && rd(0x38) == 0x3001);
		}
	}
	athrill_device_destroy(runtime);
}

static void groups(void)
{
	TEST_CHECK(build("linked", 160000000) == 0);
	reset();
	wr(0xa8, UNLOCK);
	wr(0x90, 0);
	for (unsigned i = 1; i <= 2; i++) {
		for (unsigned act = 2; act <= 3; act++) {
			write_word(i, 0x50, 1);
			write_word(i, 0x54, 1);
			write_word(i, 0x48, 0x80000000U | (act << 29) | ((5 - act) << 27));
			TEST_CHECK(tick(now) == 2);
			/* After a reset of the CPU the group goes on with its next stage. */
			TEST_CHECK(tick(now + 100) == (act == 2 ? 2 : NONE));
			uint32 expected = act == 2 ? (i == 1 ? 11 : 17) : (i == 1 ? 7 : 8);

			if (act == 2) {
				TEST_CHECK(cpu == expected && !system_cause && rd(0x38) == 0x3000 + expected);
				cpu = 0;
			} else {
				TEST_CHECK(system_cause == expected && !cpu);
			}
			if (act == 2) {
				expected = i == 1 ? 7 : 8;
				TEST_CHECK(tick(now + 2) == NONE && system_cause == expected);
			}
			write_word(i, 0x60, 1);
			TEST_CHECK(tick(now + 100) == NONE && !cpu);
			reset();
			TEST_CHECK(rd(0x38) == 0x3000 + expected);
			write_word(1, 0x48, 0);
		}
	}
	athrill_device_destroy(runtime);
}

int main(void)
{
	construction();
	causes();
	priority();
	missing_hooks();
	timer();
	boot();
	groups();
	standalone_groups();
	return 0;
}
