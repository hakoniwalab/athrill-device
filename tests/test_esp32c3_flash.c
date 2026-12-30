/* ESP32-C3 flash through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define WINDOW 0x42000000U
#define BLOCK 0x10000U
#define IMAGE(name) TEST_DTB_DIR "/flash-" name ".bin"

static const uint32 base[] = {0x60002000, 0x60003000, 0x600c4000, 0x600c5000};
static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *flash;
static const char *image;
static uint8 memory[128 * BLOCK];
static uint32 registered, writes, last, length;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(registered < 4 && address == base[registered]);
	TEST_CHECK(size == (registered == 3 ? 0x200U : 0x400U));
	if (registered) {
		TEST_CHECK(mmio == ops && flash == instance);
	}
	mmio = ops;
	flash = instance;
	token->value = ++registered;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(registered && token.value == registered);
	registered--;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	TEST_CHECK(address >= WINDOW && address - WINDOW < sizeof(memory));
	last = address - WINDOW;
	length = size;
	TEST_CHECK(size && size <= BLOCK && last % BLOCK + size <= BLOCK);
	memcpy(memory + last, data, size);
	writes++;
	return 0;
}

static sint32 host_value(void *target, const char *key, const char **value)
{
	(void)target;
	if (image && !strcmp(key, "DEVICE_CONFIG_FLASH_main")) {
		*value = image;
		return 0;
	}
	return -1;
}

static uint64 now(void *target)
{
	(void)target;
	return 0;
}

static uint64 rate(void *target)
{
	(void)target;
	return 160000000;
}

static sint32 build(const char *name, const char *path)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.time_now = now, .time_frequency_hz = rate, .memory_write = memory_write, .host_value = host_value
	};
	char dtb[sizeof(TEST_DTB_DIR) + 64];
	AthrillDeviceBuildOptions options = {.dtb_path = dtb};

	image = path;
	runtime = NULL;
	snprintf(dtb, sizeof(dtb), TEST_DTB_DIR "/esp32c3-flash-%s.dtb", name);
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *name, const char *path)
{
	TEST_CHECK(build(name, path) == 0 && registered == 4);
	memset(memory, 0xaa, sizeof(memory));
	writes = 0;
	TEST_CHECK(athrill_device_reset(runtime) == 0 && writes == 128);
	for (uint32 i = 0; i < sizeof(memory); i++) {
		TEST_CHECK(memory[i] == 0);
	}
}

static void finish(void)
{
	athrill_device_destroy(runtime);
	TEST_CHECK(!registered);
}

static void write_reg(uint32 bank, uint32 offset, uint32 value)
{
	TEST_CHECK(mmio->write(flash, base[bank] + offset, 4, value) == 0);
}

static uint32 read_reg(uint32 bank, uint32 offset)
{
	uint64 value;

	TEST_CHECK(mmio->read(flash, base[bank] + offset, 4, &value) == 0);
	return value;
}

static void construction(void)
{
	static const char *const invalid[] = {
		"missing-reg", "short-reg", "short-table", "extra-reg", "missing-size", "two-sizes",
		"small", "large", "odd", "missing-id", "short-id", "long-id", "wide-id", "missing-window",
		"unaligned", "overflow", "empty", "long", "bad-char", "two-names", "unterminated"
	};

	for (uint32 i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		TEST_CHECK(build(invalid[i], NULL) == -1 && !runtime && !registered);
	}
	TEST_CHECK(build("main", IMAGE("long")) == -1 && !runtime && !registered);
	TEST_CHECK(build("main", IMAGE("missing")) == -1 && !runtime && !registered);
	start("plain", IMAGE("short"));
	write_reg(3, 0, 0);
	TEST_CHECK(memory[0] == 0xff);
	finish();
	start("min", NULL);
	write_reg(3, 0, 1);
	TEST_CHECK(memory[0] == 0);
	write_reg(3, 0, 0);
	TEST_CHECK(memory[0] == 0xff);
	finish();
	start("max", NULL);
	write_reg(3, 0x1fc, 255);
	TEST_CHECK(memory[sizeof(memory) - 1] == 0xff);
	finish();
	start("main", IMAGE("full"));
	write_reg(3, 0, 3);
	TEST_CHECK(memory[BLOCK - 1] == 0x5a);
	finish();
}

static void flash_commands(void)
{
	start("main", IMAGE("short"));
	TEST_CHECK(read_reg(1, 8) == 0x2c2000 && read_reg(2, 0x28) == 2);
	write_reg(0, 0, 0x10000000);
	TEST_CHECK(read_reg(0, 0x58) == 0x1240c8 && read_reg(0, 0) == 0);
	write_reg(3, 0, 0);
	write_reg(3, 4, 0);
	TEST_CHECK(memory[0] == 0x12 && memory[1] == 0x34 && memory[2] == 0x56 && memory[3] == 0xff);
	TEST_CHECK(!memcmp(memory, memory + BLOCK, BLOCK));
	writes = 0;
	write_reg(3, 4, 0x80000000);
	TEST_CHECK(!writes);
	write_reg(0, 4, 0x04000000);
	write_reg(0, 0, 0x80000000);
	TEST_CHECK(read_reg(0, 0x58) == 0xff563412);
	write_reg(0, 0x58, 0xff00ff10);
	write_reg(0, 0, 0x02000000);
	TEST_CHECK(!writes);
	write_reg(0, 0, 0x40000000);
	write_reg(0, 0, 0x02000000);
	TEST_CHECK(writes == 4 && last == BLOCK + 2 && length == 1);
	TEST_CHECK(memory[0] == 0x10 && memory[1] == 0x34 && memory[2] == 0 && memory[3] == 0xff);
	TEST_CHECK(!memcmp(memory, memory + BLOCK, BLOCK));
	write_reg(0, 0, 0x40000000);
	write_reg(0, 0, 0x01000000);
	TEST_CHECK(writes == 6 && last == BLOCK && length == 3);
	TEST_CHECK(memory[0] == 0xff && memory[BLOCK + 2] == 0xff);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && memory[0] == 0 && read_reg(3, 0) == 0x100);
	write_reg(3, 0, 0);
	TEST_CHECK(memory[0] == 0xff);
	finish();

	FILE *file = fopen(IMAGE("short"), "rb");

	TEST_CHECK(file && fgetc(file) == 0x12 && fgetc(file) == 0x34 && fgetc(file) == 0x56 && fgetc(file) == EOF);
	fclose(file);
}

int main(void)
{
	construction();
	flash_commands();
	return 0;
}
