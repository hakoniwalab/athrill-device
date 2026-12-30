/* ESP32 GDMA through the device runtime and the requester in test_plugin_dma.c.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x6003f000U
#define REQUESTER 0x6000U
#define RAM 0x3fc88000U
#define SRC (RAM + 0x100)
#define DST (RAM + 0x200)
#define OWNER 0x80000000U
#define EOF_BIT 0x40000000U

static AthrillDeviceRuntime *runtime;
static AthrillDevicePluginPath plugin;
static const AthrillDeviceMmioOps *mmio[2];
static void *instance[2];
static uint8 memory[1024];
static uint32 irq, batches, changes;
static uint64 now;
static std_bool s3;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *device, AthrillDeviceMmioToken *token)
{
	(void)target;
	uint32 i = address == REQUESTER;

	TEST_CHECK((i || address == BASE) && !mmio[i] && size);
	mmio[i] = ops;
	instance[i] = device;
	token->value = i;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value < 2 && mmio[token.value]);
	mmio[token.value] = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1 && spec->cells[0] <= 11);
	line->value = spec->cells[0];
	return 0;
}

static uint32 read_word(uint32 address)
{
	uint64 value;
	uint32 i = address < BASE;

	TEST_CHECK(!mmio[i]->read(instance[i], address, 4, &value));
	return (uint32)value;
}

static void write_word(uint32 address, uint32 value)
{
	uint32 i = address < BASE;

	TEST_CHECK(!mmio[i]->write(instance[i], address, 4, value));
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	uint32 bit = 1U << (line.value - 1);

	TEST_CHECK(((irq & bit) != 0) != high);
	irq ^= bit;
	changes++;
	/* A receiver can inspect the finished channel from the interrupt. */
	uint32 group = s3 && line.value > 5 ? 0x68 : s3 ? 8 : 0;

	TEST_CHECK((read_word(BASE + group + 4) != 0) == high);
	return 0;
}

static void batch(void *target)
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
	return s3 ? 240000000 : 160000000;
}

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if (address < RAM || address - RAM + size > sizeof(memory)) {
		return -1;
	}
	memcpy(data, memory + (address - RAM), size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if (address < RAM || address - RAM + size > sizeof(memory)) {
		return -1;
	}
	memcpy(memory + (address - RAM), data, size);
	return 0;
}

static sint32 build(const char *name)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .end_batch = batch, .time_now = clock_now,
		.time_frequency_hz = rate, .memory_read = memory_read, .memory_write = memory_write
	};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path, .plugins = &plugin, .plugin_count = 1};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32-gdma-%s-%s.dtb", s3 ? "s3" : "c3", name);
	now = 0;
	irq = 0;
	batches = 0;
	changes = 0;
	memset(memory, 0, sizeof(memory));
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *name)
{
	TEST_CHECK(!build(name) && mmio[0] && mmio[1]);
	TEST_CHECK(!athrill_device_reset(runtime) && !irq && !batches);
}

static void stop(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(!mmio[0] && !mmio[1]);
}

static void construction(void)
{
	static const char *const bad[] = {
		"short", "missing", "zero", "two", "no-cells", "cells", "few", "extra", "empty", "bad-irq"
	};

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(bad[i]) == -1 && !runtime && !mmio[0] && !mmio[1]);
	}
	start("plain");
	TEST_CHECK(!read_word(BASE + 0xffc));
	stop();
}

static void descriptor(uint32 address, uint32 word, uint32 buffer, uint32 next)
{
	uint32 words[] = {word, buffer, next};

	TEST_CHECK(!memory_write(NULL, address, words, sizeof(words)));
}

static uint32 header(uint32 address)
{
	uint32 word;

	TEST_CHECK(!memory_read(NULL, address, &word, 4));
	return word;
}

static void arm(uint32 in, uint32 out, std_bool copy)
{
	uint32 first = BASE + (s3 ? 0 : 0x70);
	uint32 link = first + (s3 ? 0x20 : 0x10);
	uint32 select = first + (s3 ? 0x48 : 0x30);

	write_word(first, copy ? 16 : 0);
	write_word(select, 0);
	write_word(select + 0x60, 0);
	write_word(link, 0x400000 | (in & 0xfffff));
	write_word(link + 0x60, 0x200000 | (out & 0xfffff));
}

static void transfer(uint32 command, uint32 expected)
{
	write_word(REQUESTER + 8, command);
	TEST_CHECK(read_word(REQUESTER + 4) == expected);
}

static void peripheral(void)
{
	start("full");
	descriptor(RAM, OWNER | 8, DST, 0);
	descriptor(RAM + 16, OWNER | EOF_BIT | 0x5005, SRC, 0);
	memcpy(memory + 0x100, "hello", 5);
	write_word(BASE + (s3 ? 0x10 : 8), 3);
	write_word(BASE + (s3 ? 0x70 : 8), s3 ? 11 : 0x11b);
	arm(RAM, RAM + 16, FALSE);
	TEST_CHECK(batches == 7);
	batches = 0;
	transfer(2, 2);
	TEST_CHECK(read_word(REQUESTER + 0x10) == 'h' && read_word(REQUESTER + 0x11) == 'e');
	transfer(6, 3);
	TEST_CHECK(read_word(REQUESTER + 0x10) == 'l' && read_word(REQUESTER + 0x12) == 'o');
	TEST_CHECK(irq == (s3 ? 32U : 1U) && !batches);
	transfer(0x100 | 16 | 32 | 3, 3);
	TEST_CHECK(!memcmp(memory + 0x200, "llo", 3) && header(RAM) == (EOF_BIT | 0x3008));
	TEST_CHECK(irq == (s3 ? 33U : 1U) && !batches);
	write_word(BASE + (s3 ? 0x14 : 0xc), UINT32_MAX);
	if (s3) {
		TEST_CHECK(irq == 32);
		write_word(BASE + 0x74, UINT32_MAX);
	}
	TEST_CHECK(!irq && batches == (s3 ? 2U : 1U));
	stop();
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;

	now = clock;
	TEST_CHECK(!athrill_device_tick(runtime, now, &result));
	return result.next_event_interval;
}

static void copy(void)
{
	start("full");
	descriptor(RAM, OWNER | 12, DST, 0);
	descriptor(RAM + 16, OWNER | 0x5005, SRC, RAM + 32);
	descriptor(RAM + 32, OWNER | EOF_BIT | 0x3003, SRC + 5, 0);
	memcpy(memory + 0x100, "abcdefgh", 8);
	write_word(BASE + (s3 ? 0x10 : 8), 2);
	write_word(BASE + (s3 ? 0x70 : 8), s3 ? 8 : 0x102);
	arm(RAM, RAM + 16, TRUE);
	TEST_CHECK(batches == 7);
	batches = 0;
	uint64 first = s3 ? 4 : 3;
	uint64 second = s3 ? 3 : 2;

	TEST_CHECK(tick(0) == first && !irq && !memory[0x200]);
	TEST_CHECK(tick(first - 1) == 1 && !irq && !memory[0x200]);
	TEST_CHECK(tick(first) == second && !irq && !memcmp(memory + 0x200, "abcde", 5));
	TEST_CHECK(tick(first + second) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(irq == (s3 ? 33U : 1U) && changes == (s3 ? 2U : 1U) && !batches);
	TEST_CHECK(!memcmp(memory + 0x200, "abcdefgh", 8) && header(RAM) == (EOF_BIT | 0x800c));
	TEST_CHECK(!athrill_device_reset(runtime) && !irq && !batches);
	stop();
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 2);
	plugin = (AthrillDevicePluginPath){"vendor,dma-requester", argv[1]};
	for (uint32 chip = 0; chip < 2; chip++) {
		s3 = chip;
		construction();
		peripheral();
		copy();
	}
	return 0;
}
