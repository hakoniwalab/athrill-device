/* ESP32-C3 UART through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <stdio.h>

#define BASE 0x60000000U
#define TX_DONE (1U << 14)
#define RX_TIMEOUT (1U << 8)

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *uart;
static uint64 now;
static std_bool irq;
static uint32 edges, count;
static uint8 output[8];
static uint64 sent[8];

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(address == BASE && size == 0x84U && !mmio);
	mmio = ops;
	uart = instance;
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
	TEST_CHECK(spec->cell_count == 1U && spec->cells[0] == 7U);
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value == 7U && irq != level);
	irq = level;
	edges++;
	return 0;
}

static uint64 clock_now(void *target)
{
	(void)target;
	return now;
}

static uint64 rate(void *target)
{
	(void)target;
	return 160000000U;
}

static sint32 transmit(void *target, uint32 channel, uint8 data)
{
	(void)target;
	TEST_CHECK(channel == 2U && count < sizeof(output));
	sent[count] = now;
	output[count++] = data;
	return 0;
}

static void end_batch(void *target)
{
	(void)target;
}

static sint32 build(const char *path)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = rate,
		.console_write = transmit, .end_batch = end_batch
	};
	static const AthrillDeviceHostValue skip = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	AthrillDeviceBuildOptions options = {.dtb_path = path, .host_values = &skip, .host_value_count = 1};

	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void write_reg(uint32 offset, uint32 value)
{
	TEST_CHECK(mmio->write(uart, BASE + offset, 4U, value) == 0);
}

static uint32 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(mmio->read(uart, BASE + offset, 4U, &value) == 0);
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
	static const char *const invalid[] = {
		"short", "missing", "two", "four", "zero-apb", "zero-fast", "zero-xtal", "channel", "irq",
		"missing-limits", "one-limit", "three-limits", "zero-tx", "zero-rx",
		"unaligned-tx", "unaligned-rx", "large-tx", "large-rx"
	};

	for (uint32 i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		char path[sizeof(TEST_DTB_DIR) + 40];

		snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32c3-%s.dtb", invalid[i]);
		TEST_CHECK(build(path) == -1 && !runtime && !mmio);
	}
	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-plain.dtb") == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && mmio);
	TEST_CHECK(athrill_device_console_input(runtime, 2U, 'a') == -1);
	write_reg(0x0c, TX_DONE);
	write_reg(0, 'b');
	TEST_CHECK(tick(0) == 55520U);
	TEST_CHECK(tick(55520U) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(read_reg(0x08) == TX_DONE && count == 0 && edges == 0);
	athrill_device_destroy(runtime);
}

static void transmit_characters(void)
{
	TEST_CHECK(tick(0) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(0x78, 0x3500000U);
	write_reg(0x0c, TX_DONE);
	/* APB at 80 MHz. The nearest sixteenth to 80 MHz / 115200 is 694 + 7/16. */
	write_reg(0x14, 0x7002b6U);
	write_reg(0, 'A');
	write_reg(0, 'B');
	TEST_CHECK(read_reg(0x1c) == 0xe001c000U && read_reg(0x6c) == 0x10U);
	TEST_CHECK(tick(0) == 13889U && tick(13888U) == 1U && !count);
	TEST_CHECK(tick(13889U) == 13889U && count == 1U && !irq);
	TEST_CHECK(output[0] == 'A' && sent[0] == 13889U && read_reg(0x1c) == 0xe000c000U);
	TEST_CHECK(tick(27778U) == ATHRILL_DEVICE_NO_EVENT && count == 2U && irq);
	TEST_CHECK(output[1] == 'B' && sent[1] == 27778U && read_reg(0x08) == TX_DONE);
	write_reg(0x10, TX_DONE);
	TEST_CHECK(!irq && edges == 2U);

	/* 921600 bit/s uses 86 + 13/16. A late tick starts the next byte at that tick. */
	write_reg(0x14, 0xd00056U);
	write_reg(0, 'C');
	write_reg(0, 'D');
	TEST_CHECK(tick(now) == 1737U && tick(29514U) == 1U && count == 2U);
	TEST_CHECK(tick(30000U) == 1737U && count == 3U && !irq);
	TEST_CHECK(tick(31737U) == ATHRILL_DEVICE_NO_EVENT && count == 4U && irq);
	TEST_CHECK(output[2] == 'C' && sent[2] == 30000U && output[3] == 'D' && sent[3] == 31737U);
	write_reg(0x04, TX_DONE);
	TEST_CHECK(!irq && edges == 4U);
}

static void receive_characters(void)
{
	write_reg(0x24, 0x200001U);
	write_reg(0x60, 0x10012U);
	write_reg(0x0c, RX_TIMEOUT | 1U);
	TEST_CHECK(athrill_device_console_input(runtime, 0U, 'x') == -1);
	TEST_CHECK(athrill_device_console_input(runtime, 2U, 'a') == 0 && !irq);
	TEST_CHECK(tick(now) == 174U);
	TEST_CHECK(athrill_device_console_input(runtime, 2U, 'b') == 0 && irq);
	TEST_CHECK(read_reg(0x08) == 1U && read_reg(0) == 'a');
	write_reg(0x10, 1U);
	TEST_CHECK(!irq && read_reg(0x08) == 0U);
	TEST_CHECK(tick(now + 200U) == ATHRILL_DEVICE_NO_EVENT && irq);
	TEST_CHECK(read_reg(0x08) == RX_TIMEOUT && read_reg(0) == 'b' && read_reg(0) == 0U);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && !irq && edges == 8U);
	TEST_CHECK(read_reg(0x04) == 2U && read_reg(0x78) == 0x3701000U);
}

int main(void)
{
	construction();
	now = 0;
	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-uart.dtb") == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && mmio);
	transmit_characters();
	receive_characters();
	athrill_device_destroy(runtime);
	return 0;
}
