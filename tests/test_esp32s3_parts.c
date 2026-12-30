/* The ESP32-S3's parts through the device runtime, on the board's Devicetree.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

#define UART0 0x60000000U
#define UART1 0x60010000U
#define UART2 0x6002e000U
#define TIMG0 0x6001f000U
#define TIMG1 0x60020000U
#define SYSTIMER 0x60023000U
#define RTC 0x60008000U
#define SHA 0x6003b000U
#define SPI1 0x60002000U
#define TABLE 0x600c5000U
#define FLASH 0x42000000U
#define WINDOWS 50U

typedef struct {
	uint64 base, size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

static AthrillDeviceRuntime *runtime;
static Window windows[WINDOWS];
static uint64 now;
static __uint128_t levels;	/* a bit for each source */
static uint32 batches, stable;
static char printed[64];
static size_t printed_count;
static uint32 shown;		/* the first word at FLASH */
static uint32 blocks;		/* written to the flash window */
static uint32 reset_cause;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	for (uint32 i = 0; i < WINDOWS; i++) {
		if (!windows[i].ops) {
			windows[i] = (Window){address, size, ops, instance};
			token->value = i + 1U;
			return 0;
		}
	}
	return -1;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value >= 1U && token.value <= WINDOWS);
	windows[token.value - 1U].ops = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1U && spec->cells[0] < 99U);
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	__uint128_t bit = (__uint128_t)1 << line.value;

	(void)target;
	TEST_CHECK(((levels & bit) != 0U) != level);
	levels ^= bit;
	return 0;
}

static void stable_read(void *target)
{
	(void)target;
	stable++;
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
	return 240000000U;
}

static sint32 console(void *target, uint32 channel, uint8 data)
{
	(void)target;
	TEST_CHECK(channel == 0U && printed_count < sizeof(printed));
	printed[printed_count++] = (char)data;
	return 0;
}

/* The DMA controller has to have them. Nothing here starts it. */
static sint32 no_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	(void)address;
	(void)data;
	(void)size;
	return -1;
}

/* Only the window of the flash is written */
static sint32 write_memory(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	TEST_CHECK(address >= FLASH && address + size <= FLASH + 0x2000000U);
	blocks++;
	if (address == FLASH) {
		memcpy(&shown, data, sizeof(shown));
	}
	return 0;
}

static void reset_system(void *target, uint32 reason)
{
	(void)target;
	reset_cause = reason;
}

static sint32 build(const char *path)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = rate,
		.memory_read = no_read, .memory_write = write_memory, .request_system_reset = reset_system, .console_write = console, .end_batch = end_batch,
		.stable_read = stable_read
	};
	static const char *const target_parts[] = {"cdns,tensilica-xtensa-lx7", "espressif,esp32s3-intmtx"};
	static const AthrillDeviceHostValue skip = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	AthrillDeviceBuildOptions options = {
		.dtb_path = path, .host_values = &skip, .host_value_count = 1,
		.target_compatibles = target_parts, .target_compatible_count = 2
	};

	now = 0;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static const Window *window_of(uint32 address)
{
	for (uint32 i = 0; i < WINDOWS; i++) {
		if (windows[i].ops && address - windows[i].base < windows[i].size) {
			return &windows[i];
		}
	}
	TEST_CHECK(!"a window");
	return NULL;
}

static void put(uint32 address, uint32 value)
{
	const Window *w = window_of(address);

	TEST_CHECK(w->ops->write(w->instance, address, 4U, value) == 0);
}

static uint32 get(uint32 address)
{
	const Window *w = window_of(address);
	uint64 value;

	TEST_CHECK(w->ops->read(w->instance, address, 4U, &value) == 0 && value <= UINT32_MAX);
	return (uint32)value;
}

static uint64 tick(uint64 time)
{
	AthrillDeviceTickResult result;

	now = time;
	TEST_CHECK(athrill_device_tick(runtime, now, &result) == 0 && result.can_skip);
	return result.next_event_interval;
}

static sint32 try_build(const char *name)
{
	char path[sizeof(TEST_DTB_DIR) + 48];

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32s3-%s.dtb", name);
	sint32 result = build(path);

	if (result == 0) {
		athrill_device_destroy(runtime);
	}
	return result;
}

static void construction(void)
{
	TEST_CHECK(try_build("uart-most") == 0);
	TEST_CHECK(try_build("uart-large-tx") == -1);
	TEST_CHECK(try_build("uart-large-rx") == -1);
	TEST_CHECK(try_build("timg-three") == 0);
	TEST_CHECK(try_build("timg-two") == -1);
	TEST_CHECK(try_build("timg-four") == -1);
	TEST_CHECK(try_build("systimer-three") == 0);
	TEST_CHECK(try_build("systimer-two") == -1);
	TEST_CHECK(try_build("flash") == 0);
	TEST_CHECK(try_build("flash-short-table") == -1);
	TEST_CHECK(try_build("flash-overflow") == -1);
}

/* 80 MHz / 694 is 115274 baud: a character takes 10 * 694 * 240 / 80 clocks. */
static void uart(void)
{
	static const uint32 bases[] = {UART0, UART1, UART2};

	for (uint32 i = 0; i < 3U; i++) {
		TEST_CHECK(get(bases[i] + 0x24) == 0x18060U && get(bases[i] + 0x60) == 0x140012U);
		TEST_CHECK(get(bases[i] + 0x64) == 0U && get(bases[i] + 0x68) == 0x100200U);
		/* A loop may wait for the raw and masked interrupts, the counts and the transmitter. */
		uint32 seen = stable;
		get(bases[i]);
		get(bases[i] + 0x0c);
		TEST_CHECK(stable == seen);
		get(bases[i] + 0x04);
		get(bases[i] + 0x08);
		get(bases[i] + 0x1c);
		get(bases[i] + 0x6c);
		TEST_CHECK(stable == seen + 4U);
	}
	put(UART0 + 0x78, 0x3500000U);	/* APB */
	put(UART0 + 0x24, 0U);
	put(UART0 + 0x0c, 1U << 14);
	put(UART0 + 0x10, 1U << 14);
	uint32 before = batches;

	put(UART0, 'S');
	put(UART0, '3');
	TEST_CHECK(batches == before + 2U);
	TEST_CHECK((get(UART0 + 0x1c) >> 16 & 0x3ffU) == 1U && batches == before + 2U);
	uint64 step = tick(0);

	TEST_CHECK(step == 20820U && !levels);
	TEST_CHECK(tick(step) == step && printed_count == 1U && !levels);
	TEST_CHECK(tick(2U * step) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(printed_count == 2U && printed[0] == 'S' && printed[1] == '3');
	TEST_CHECK(levels == 1ULL << 27);
	put(UART0 + 0x10, 1U << 14);
	TEST_CHECK(!levels);
	/* The thresholds are at 0 and 10: one character is more than 0, no character less than 1. */
	put(UART0 + 0x0c, 1U);
	TEST_CHECK(athrill_device_console_input(runtime, 0U, 'x') == 0);
	TEST_CHECK(levels == 1ULL << 27);
	before = batches;
	TEST_CHECK(get(UART0) == 'x' && batches == before);
	put(UART0 + 0x10, 1U);
	TEST_CHECK(!levels);
	put(UART0 + 0x0c, 2U);
	put(UART0 + 0x10, 2U);
	TEST_CHECK(!levels);
	put(UART0 + 0x24, 1U << 9);
	TEST_CHECK(!levels);
	put(UART0 + 0x24, 1U << 10);
	TEST_CHECK(levels == 1ULL << 27);
	put(UART0 + 0x0c, 0U);
	TEST_CHECK(!levels);
	tick(now + 1000000U);	/* the receive timeout */
}

static void systimer(void)
{
	uint64 start = now;

	put(SYSTIMER, 0x47c00000U);
	put(SYSTIMER + 0x64, 7U);
	put(SYSTIMER + 0x34, (1U << 30) | 1000U);
	put(SYSTIMER + 0x50, 1U);
	uint64 step = tick(now);

	TEST_CHECK(step > 14980U && step <= 15000U);
	tick(now + step);
	TEST_CHECK(levels == 1ULL << 57);
	TEST_CHECK(get(SYSTIMER + 0x78) == 0U);
	uint32 alarm = get(SYSTIMER + 0x74);

	put(SYSTIMER + 0x6c, 1U);
	TEST_CHECK(!levels);
	step = tick(now);
	TEST_CHECK(step == 15000U);
	tick(now + step);
	TEST_CHECK(levels == 1ULL << 57 && get(SYSTIMER + 0x74) == alarm + 1000U && now > start);
	put(SYSTIMER + 0x64, 0U);
	put(SYSTIMER + 0x6c, 1U);
	put(SYSTIMER, 0x46000000U);
	TEST_CHECK(!levels);
}

/* Both timers of both groups, at 80 MHz / 2, with an alarm each */
static void timg(void)
{
	static const uint32 bases[] = {TIMG0, TIMG1};
	uint64 start = now;

	for (uint32 i = 0; i < 2U; i++) {
		put(bases[i] + 0x70, 3U);
		for (uint32 n = 0; n < 2U; n++) {
			uint32 t = bases[i] + 0x24U * n;

			put(t, 0x40002400U);
			put(t + 0x10, 100U + 100U * n + 200U * i);
			put(t + 0x14, 0U);
			put(t + 0x18, 0U);
			put(t + 0x1c, 0U);
			put(t + 0x20, 1U);
			put(t, 0xc0004400U);
		}
	}
	for (uint32 n = 1; n <= 4U; n++) {
		uint64 step = tick(now);

		TEST_CHECK(start + 600U * n - now - step <= 6U || now + step - start - 600U * n <= 6U);
		tick(now + step);
	}
	TEST_CHECK(levels == ((3ULL << 50) | (3ULL << 53)));
	put(TIMG0 + 0x7c, 1U);
	put(TIMG1 + 0x7c, 2U);
	TEST_CHECK(levels == ((1ULL << 51) | (1ULL << 53)));
	put(TIMG0 + 0x7c, 2U);
	put(TIMG1 + 0x7c, 1U);
	TEST_CHECK(!levels);
}

/* The empty chip in a window of 512 entries, and one word programmed through SPI1 */
static void flash(void)
{
	TEST_CHECK(blocks == 512U && shown == 0U && get(TABLE + 0x7fc) == 0x4000U);
	put(TABLE, 1U);
	TEST_CHECK(blocks == 513U && shown == UINT32_MAX);
	put(SPI1, 1U << 30);
	put(SPI1 + 0x04, (4U << 24) | 0x10000U);
	put(SPI1 + 0x58, 0x12345678U);
	put(SPI1, 1U << 25);
	TEST_CHECK(blocks == 514U && shown == 0x12345678U);
	put(TABLE, 0x8001U);	/* the external RAM */
	TEST_CHECK(shown == 0U);
}

/* FIPS 180-4's example "abc" */
static void sha(void)
{
	put(SHA, 2U);
	put(SHA + 0x80, 0x80636261U);
	put(SHA + 0xbc, 0x18000000U);
	put(SHA + 0x10, 1U);
	TEST_CHECK(get(SHA + 0x40) == 0xbf1678baU && get(SHA + 0x5c) == 0xad1500f2U);
}

/* The last stage of each group's watchdog resets the chip, and the cause is that of both cores */
static void resets(void)
{
	static const uint32 bases[] = {TIMG0, TIMG1};
	static const uint32 causes[] = {7U, 8U};

	for (uint32 i = 0; i < 2U; i++) {
		reset_cause = 0U;
		put(bases[i] + 0x64, 0x50d83aa1U);
		put(bases[i] + 0x4c, 1U << 16);
		put(bases[i] + 0x50, 10U);
		put(bases[i] + 0x48, 0xe0000000U);
		for (uint32 n = 0; n < 4U && !reset_cause; n++) {
			tick(now + 100U);
		}
		TEST_CHECK(reset_cause == causes[i]);
		put(RTC + 0x50, 0x1234U + i);
		TEST_CHECK(athrill_device_reset(runtime) == 0);
		TEST_CHECK((get(RTC + 0x38) & 0xfffU) == causes[i] * 65U && get(RTC + 0x50) == 0x1234U + i);
	}
}

int main(void)
{
	construction();
	TEST_CHECK(build(BOARD_DTB) == 0);
	blocks = 0;
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	flash();
	sha();
	/* Flash boot protection: the watchdogs of the first group and of the RTC count. */
	TEST_CHECK(get(RTC + 0x38) == 0x3041U);
	TEST_CHECK(tick(0) != ATHRILL_DEVICE_NO_EVENT);
	put(TIMG0 + 0x48, 0U);
	TEST_CHECK(tick(0) != ATHRILL_DEVICE_NO_EVENT);
	put(RTC + 0x98, 0U);
	TEST_CHECK(tick(0) == ATHRILL_DEVICE_NO_EVENT);
	uart();
	systimer();
	timg();
	resets();
	athrill_device_destroy(runtime);
	for (uint32 i = 0; i < WINDOWS; i++) {
		TEST_CHECK(!windows[i].ops);
	}
	return 0;
}
