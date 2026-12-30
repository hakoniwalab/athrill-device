/* ESP32-C3 and ESP32-S3 SPI through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

#define SPI 0x60024000U
#define GPIO 0x60004000U
#define MUX 0x60005000U
#define GDMA 0x6003f000U
#define RAM 0x3fc88000U
#define CMD (SPI + 0x00)
#define ADDRESS (SPI + 0x04)
#define CLOCK (SPI + 0x0c)
#define USER (SPI + 0x10)
#define USER1 (SPI + 0x14)
#define USER2 (SPI + 0x18)
#define DLEN (SPI + 0x1c)
#define MISC (SPI + 0x20)
#define DMA (SPI + 0x30)
#define ENA (SPI + 0x34)
#define CLR (SPI + 0x38)
#define RAW (SPI + 0x3c)
#define ST (SPI + 0x40)
#define W0 (SPI + 0x98)
#define GATE (SPI + 0xe8)
#define USR (1U << 24)
#define DONE (1U << 12)
#define CS (1U << 9)

enum { HOST, PINS, PAD, ENGINE, WINDOWS };
static const uint32 bases[] = {SPI, GPIO, MUX, GDMA};
static const AthrillDeviceMmioOps *mmio[WINDOWS];
static void *instance[WINDOWS];
static AthrillDeviceRuntime *runtime;
static std_bool s3, irq;
static uint32 batches, edges;
static uint64 now;
static uint8 memory[0x4000];

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *device, AthrillDeviceMmioToken *token)
{
	(void)target;
	for (uint32 i = 0; i < WINDOWS; i++) {
		if (address == bases[i] && !mmio[i] && size) {
			mmio[i] = ops;
			instance[i] = device;
			token->value = i;
			return 0;
		}
	}
	return -1;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value < WINDOWS && mmio[token.value]);
	mmio[token.value] = NULL;
}

static uint32 window(uint32 address)
{
	for (uint32 i = 0; i < WINDOWS; i++) {
		if (address - bases[i] < 0x1000) {
			return i;
		}
	}
	TEST_CHECK(FALSE);
	return 0;
}

static uint32 read_reg(uint32 address)
{
	uint32 i = window(address);
	uint64 value;

	TEST_CHECK(!mmio[i]->read(instance[i], address, 4, &value));
	return value;
}

static void write_reg(uint32 address, uint32 value)
{
	uint32 i = window(address);

	TEST_CHECK(!mmio[i]->write(instance[i], address, 4, value));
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
	TEST_CHECK(line.value == 7 && irq != high);
	irq = high;
	edges++;
	/* The listener can see the completed transaction from the interrupt. */
	TEST_CHECK((read_reg(ST) != 0) == high);
	TEST_CHECK(!(read_reg(CMD) & USR));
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
	if (address < RAM || address - RAM > sizeof(memory) || size > sizeof(memory) - (address - RAM)) {
		return -1;
	}
	memcpy(data, memory + (address - RAM), size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if (address < RAM || address - RAM > sizeof(memory) || size > sizeof(memory) - (address - RAM)) {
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
	AthrillDeviceBuildOptions options = {.dtb_path = path};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32-spi-%s-%s.dtb", s3 ? "s3" : "c3", name);
	now = 0;
	batches = 0;
	edges = 0;
	irq = FALSE;
	memset(memory, 0, sizeof(memory));
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *name)
{
	TEST_CHECK(!build(name) && mmio[HOST]);
	TEST_CHECK(!athrill_device_reset(runtime) && !irq && !batches);
	TEST_CHECK(read_reg(SPI + 0xf0) == (s3 ? 0x2101190 : 0x2007220));
}

static void stop(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	for (uint32 i = 0; i < WINDOWS; i++) {
		TEST_CHECK(!mmio[i]);
	}
}

static uint64 tick(uint64 wait)
{
	AthrillDeviceTickResult result;

	now += wait;
	TEST_CHECK(!athrill_device_tick(runtime, now, &result));
	return result.next_event_interval;
}

static void construction(void)
{
	static const char *const bad[] = {
		"short", "unaligned", "extra-reg", "missing", "one", "three", "zero-xtal", "zero-pll",
		"extra-irq", "empty-irq", "bad-cs", "bad-dma", "unnamed", "duplicate", "unknown"
	};

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(bad[i]) == -1 && !runtime);
		for (uint32 j = 0; j < WINDOWS; j++) {
			TEST_CHECK(!mmio[j]);
		}
	}
	start("plain");
	TEST_CHECK(!read_reg(SPI + 0xffc));
	write_reg(ENA, DONE);
	write_reg(USER, 1U << 28);
	write_reg(DLEN, 7);
	write_reg(CMD, USR);
	TEST_CHECK(tick(100) == ATHRILL_DEVICE_NO_EVENT && read_reg(CMD) == USR);
	write_reg(GATE, 3);
	TEST_CHECK(tick(0) == (s3 ? 54 : 36));
	now += 54;
	TEST_CHECK(!read_reg(CMD) && read_reg(ST) == DONE && read_reg(W0) == 0xff);
	write_reg(CLR, DONE);
	write_reg(DMA, 1U << 27);
	write_reg(CMD, USR);
	tick(54);
	TEST_CHECK(read_reg(RAW) == (DONE | 1) && read_reg(W0) == 0xff);
	TEST_CHECK(!edges && !batches);
	stop();
}

static void transfer(uint32 clocks)
{
	uint64 delay = clocks * (s3 ? 6U : 4U);
	uint32 before = batches;

	write_reg(CMD, USR);
	TEST_CHECK(read_reg(CMD) == USR && !irq && !read_reg(RAW));
	TEST_CHECK(tick(0) == delay);
	TEST_CHECK(tick(delay - 1) == 1 && !irq);
	TEST_CHECK(tick(1) == ATHRILL_DEVICE_NO_EVENT && irq && batches == before);
	TEST_CHECK(read_reg(ST) == DONE && !read_reg(CMD));
	write_reg(CLR, DONE);
	TEST_CHECK(!irq && batches == before + 1 && !read_reg(RAW));
}

static void fram(uint32 command, uint32 address, uint32 count, uint32 dma)
{
	uint32 user = 1U << 31;
	uint32 clocks = 9;

	if (count) {
		user |= 1U << 30 | (command == 2 ? 1U << 27 : 1U << 28);
		clocks += 16 + 8 * count;
	}
	write_reg(USER, user);
	write_reg(USER1, 15U << 27);
	write_reg(USER2, 7U << 28 | command);
	write_reg(ADDRESS, address << 16);
	write_reg(DLEN, count ? count * 8 - 1 : 0);
	write_reg(DMA, dma);
	transfer(clocks);
}

static void memory_chip(void)
{
	write_reg(MISC, 0x3d);
	write_reg(USER, 0x90000000);
	write_reg(USER2, 0x7000009f);
	write_reg(DLEN, 71);
	transfer(81);
	TEST_CHECK(read_reg(W0) == 0x7f7f7f7f && read_reg(W0 + 4) == 0x22c27f7f && read_reg(W0 + 8) == 8);
	fram(6, 0, 0, 0);
	write_reg(W0, 0x1280a5f3);
	fram(2, 0x1234, 4, 0);
	write_reg(W0, 0);
	fram(3, 0x1234, 4, 0);
	TEST_CHECK(read_reg(W0) == 0x1280a5f3);
}

static void converter(void)
{
	/* GPIO 9 starts high. The ADC takes its start bit on the sixth clock. */
	write_reg(MUX + 4 + 9 * 4, 0x1300);
	write_reg(GPIO + 0x08, CS);
	write_reg(GPIO + 0x24, CS);
	write_reg(MISC, 0x3f);
	write_reg(USER, 0x18000001);
	write_reg(DLEN, 23);
	write_reg(W0, 6);
	transfer(25);
	TEST_CHECK(read_reg(W0) == 0xffffff);
	write_reg(GPIO + 0x0c, CS);
	write_reg(W0, 6);
	transfer(25);
	write_reg(GPIO + 0x08, CS);
	TEST_CHECK(read_reg(W0) == 0x000200);
}

static void descriptors(std_bool receive)
{
	uint32 offset = receive ? 0x40 : 0;
	uint32 data = RAM + (receive ? 0x2000 : 0x100);
	uint32 first = s3 ? 0 : 0x70;
	uint32 channel = GDMA + first + (receive ? 0 : 0x60);
	uint32 sizes[] = {4092, 9};

	for (uint32 i = 0; i < 2; i++) {
		uint32 words[] = {0x80000000U | sizes[i], data, i ? 0 : RAM + offset + 12};

		if (!receive) {
			words[0] |= sizes[i] << 12;
			if (i) {
				words[0] |= 1U << 30;
			}
		}
		memcpy(memory + offset, words, sizeof(words));
		offset += 12;
		data += sizes[i];
	}
	write_reg(channel + (s3 ? 0x48 : 0x30), 0);
	write_reg(channel + (s3 ? 0x20 : 0x10),
		(receive ? 1U << 22 : 1U << 21) | ((RAM + (receive ? 0x40 : 0)) & 0xfffff));
}

static void dma(void)
{
	for (uint32 i = 0; i < 4101; i++) {
		memory[0x100 + i] = (uint8)(i * 37 + i / 256 + 5);
	}
	write_reg(MISC, 0x3d);
	fram(6, 0, 0, 0);
	descriptors(FALSE);
	fram(2, 0x4000, 4101, 1U << 28);
	descriptors(TRUE);
	fram(3, 0x4000, 4101, 1U << 27);
	TEST_CHECK(!memcmp(memory + 0x100, memory + 0x2000, 4101));
	uint32 first, last;

	memcpy(&first, memory + 0x40, 4);
	memcpy(&last, memory + 0x4c, 4);
	TEST_CHECK(first == (4092U << 12 | 4092U));
	TEST_CHECK(last == (1U << 30 | 9U << 12 | 9U));
}

int main(void)
{
	for (uint32 chip = 0; chip < 2; chip++) {
		s3 = chip != 0;
		construction();
		start("full");
		TEST_CHECK(mmio[PINS] && mmio[PAD] && mmio[ENGINE]);
		write_reg(GATE, 3);
		write_reg(CLOCK, 1U << 31);
		write_reg(ENA, DONE);
		memory_chip();
		converter();
		TEST_CHECK(edges == 12 && batches == 6);
		dma();
		/* The two GDMA register writes per direction also end their batches. */
		TEST_CHECK(edges == 18 && batches == 9 + 4);
		stop();
	}
	return 0;
}
