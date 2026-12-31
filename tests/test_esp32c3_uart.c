/* ESP32-C3 UART through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "state_check.h"
#include "test_check.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define BASE 0x60000000U
#define TX_DONE (1U << 14)
#define RX_TIMEOUT (1U << 8)
#define RX_OVERFLOW (1U << 4)
#define APB 0x3500000U
#define SLOW 13889U
#define FAST 1737U

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *uart;
static uint64 now;
static std_bool irq;
static uint32 edges, count, stable;
static uint8 output[8];
static uint64 sent[8];
static struct {
	uint64 stamp;
	uint8 data;
} typed[256];
static uint32 first, pending, polls;

static std_bool console_read(void *target, uint32 channel, uint64 since, uint8 *data)
{
	(void)target;
	TEST_CHECK(channel == 2U);
	polls++;
	while (first < pending && typed[first].stamp < since) {
		first++;
	}
	if (first == pending) {
		return FALSE;
	}
	*data = typed[first++].data;
	return TRUE;
}

static void type(uint8 data)
{
	TEST_CHECK(pending < sizeof(typed) / sizeof(typed[0]));
	typed[pending].stamp = now;
	typed[pending++].data = data;
	TEST_CHECK(athrill_device_console_arrived(runtime, 2U) == 0);
}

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

static void stable_read(void *target)
{
	(void)target;
	stable++;
}

static AthrillDeviceTargetOps ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
	.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = rate,
	.console_write = transmit, .end_batch = end_batch, .console_read = console_read,
	.stable_read = stable_read
};

static sint32 build(const char *path)
{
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
	TEST_CHECK(athrill_device_console_arrived(runtime, 2U) == -1 && !polls);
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

static void typed_arrival(void)
{
	now = 100U;
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	tick(now);
	polls = 0;
	type('A');
	tick(now);
	TEST_CHECK(read_reg(0) == 'A');
	TEST_CHECK(polls == 1U);
}

static void start_input(void)
{
	first = pending = 0;
	now = 1000U;
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	write_reg(0x78, APB);
	write_reg(0x14, 0x7002b6U);
	/* Keep the timeout later than the next character. */
	write_reg(0x60, 0x140012U);
	TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT);
	polls = 0;
}

static void typed_burst(uint32 period, std_bool every_clock, uint32 late)
{
	start_input();
	if (period == FAST) {
		write_reg(0x14, 0xd00056U);
	}
	type('a');
	type('b');
	type('c');
	for (uint32 i = 0; i < 3; i++) {
		TEST_CHECK(tick(now) == period && polls == i + 1U);
		TEST_CHECK((read_reg(0x1c) & 0x3ffU) == i + 1U);
		if (i == 2U) {
			break;
		}
		uint64 due = now + period;
		if (every_clock) {
			while (now + 1U < due) {
				uint64 interval = tick(now + 1U);
				TEST_CHECK(interval == due - now && polls == i + 1U);
			}
		}
		now = due + late;
	}
	TEST_CHECK(read_reg(0) == 'a' && read_reg(0) == 'b' && read_reg(0) == 'c');
	TEST_CHECK(tick(now + period) == ATHRILL_DEVICE_NO_EVENT && polls == 4U);
}

static void change_rate(void)
{
	start_input();
	type('a');
	type('b');
	type('c');
	TEST_CHECK(tick(now) == SLOW);
	write_reg(0x14, 0xd00056U);
	TEST_CHECK(tick(now + SLOW - 1U) == 1U && polls == 1U);
	TEST_CHECK(tick(now + 1U) == FAST && polls == 2U);
	TEST_CHECK(tick(now + FAST) == FAST && polls == 3U);
	TEST_CHECK(read_reg(0) == 'a' && read_reg(0) == 'b' && read_reg(0) == 'c');
}

static void receiver_gate(uint32 offset, uint32 off, uint32 on)
{
	start_input();
	write_reg(offset, off);
	type('x');
	TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT && !polls);
	now++;
	type('y');
	TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT && !polls);
	write_reg(offset, on);
	TEST_CHECK(tick(now) == SLOW && polls == 1U);
	TEST_CHECK(read_reg(0) == 'y' && read_reg(0) == 0U);
	now += SLOW + 1U;
	type('z');
	tick(now);
	TEST_CHECK(read_reg(0) == 'z');
}

static void receiver_start(void)
{
	receiver_gate(0x78, APB & ~(1U << 25), APB);
	receiver_gate(0x78, APB | (1U << 27), APB);
	receiver_gate(0x78, APB | (1U << 23), APB);
	receiver_gate(0x78, APB & ~(3U << 20), APB);
	receiver_gate(0x20, 0x2001cU, 0x1cU);
	start_input();
	type('x');
	now++;
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	type('y');
	tick(now);
	TEST_CHECK(read_reg(0) == 'y' && first == 2U);
}

static void typed_full(void)
{
	start_input();
	write_reg(0x60, 0x10012U);
	for (uint32 i = 0; i < 130U; i++) {
		type((uint8)i);
	}
	for (uint32 i = 0; i < 128U; i++) {
		TEST_CHECK(tick(i ? now + SLOW : now) == 1389U);
		TEST_CHECK(polls == i + 1U);
	}
	TEST_CHECK(tick(now + SLOW) == ATHRILL_DEVICE_NO_EVENT && polls == 128U);
	TEST_CHECK((read_reg(0x1c) & 0x3ffU) == 128U && read_reg(0) == 0U);
	TEST_CHECK(tick(now) == 1389U && first == 129U);
	TEST_CHECK(tick(now + SLOW) == ATHRILL_DEVICE_NO_EVENT && polls == 129U);
	write_reg(0x60, 0x10014U);
	TEST_CHECK(tick(now) == 1389U && first == 130U);
	for (uint32 i = 1; i < 130U; i++) {
		TEST_CHECK(read_reg(0) == i);
	}
	TEST_CHECK(!(read_reg(0x04) & RX_OVERFLOW));
}

static void typed_interrupts(void)
{
	start_input();
	write_reg(0x24, 0x200001U);
	write_reg(0x0c, RX_TIMEOUT | 1U);
	type('a');
	type('b');
	TEST_CHECK(tick(now) == SLOW && !irq);
	TEST_CHECK(tick(now + SLOW) == SLOW && irq && read_reg(0x08) == 1U);
	TEST_CHECK(read_reg(0) == 'a');
	write_reg(0x10, 1U);
	TEST_CHECK(!irq && tick(now + SLOW) == SLOW && !irq);
	TEST_CHECK(tick(now + SLOW - 1U) == 1U && !irq);
	TEST_CHECK(tick(now + 1U) == ATHRILL_DEVICE_NO_EVENT && irq);
	TEST_CHECK(read_reg(0x08) == RX_TIMEOUT && read_reg(0) == 'b');
}

static const AthrillStateIo *begin_part(void *context, const char *kind, const char *name,
	const char *type, uint32 version)
{
	(void)kind;
	(void)name;
	if (strcmp(type, "espressif,esp32c3-uart")) {
		return NULL;
	}
	TEST_CHECK(version == 2U);
	return context;
}

static void end_part(void *context)
{
	AthrillStateIo *io = context;
	StateBuffer *buffer = io->context;

	TEST_CHECK(buffer->position == buffer->size);
}

static void restore_uart(void)
{
	StateBuffer buffer = {0};
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);
	AthrillStateParts parts = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(parts), .mode = io.mode,
		.context = &io, .begin = begin_part, .end = end_part
	};

	athrill_device_state(runtime, &parts);
	TEST_CHECK(buffer.size && athrill_device_reset(runtime) == 0);
	io = state_io(&buffer, ATHRILL_STATE_LOAD);
	parts.mode = io.mode;
	athrill_device_state(runtime, &parts);
	free(buffer.data);
}

static void typed_restore(void)
{
	start_input();
	write_reg(0x78, APB | (1U << 27));
	type('x');
	now++;
	write_reg(0x78, APB);
	type('a');
	type('b');
	type('c');
	now++;
	restore_uart();
	TEST_CHECK(tick(now) == SLOW && first == 2U);
	now++;
	restore_uart();
	TEST_CHECK(tick(now) == SLOW - 1U && first == 2U);
	TEST_CHECK(tick(now + SLOW - 1U) == SLOW && first == 3U);
	TEST_CHECK(tick(now + SLOW) == SLOW && first == 4U);
	TEST_CHECK(read_reg(0) == 'a' && read_reg(0) == 'b' && read_reg(0) == 'c');
}

static void legacy_targets(void)
{
	for (uint32 i = 0; i < 3U; i++) {
		ops.abi_minor = i == 0U ? 24U : ATHRILL_DEVICE_ABI_MINOR;
		ops.struct_size = i == 1U ? offsetof(AthrillDeviceTargetOps, console_read) : sizeof(ops);
		ops.console_read = i == 2U ? NULL : console_read;
		TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-uart.dtb") == 0);
		start_input();
		type('x');
		TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT && !polls && !first);
		TEST_CHECK(athrill_device_console_input(runtime, 2U, 'a') == 0);
		TEST_CHECK(tick(now) == 27778U && read_reg(0) == 'a');
		TEST_CHECK(tick(now + 27778U) == ATHRILL_DEVICE_NO_EVENT && !polls);
		athrill_device_destroy(runtime);
	}
}

/* The state registers say that they are stable. The receive FIFO, whose read takes a character, does not. */
static void stable_reads(void)
{
	static const uint32 state[] = {0x04U, 0x08U, 0x1cU, 0x6cU};
	uint64 value;

	stable = 0;
	for (uint32 i = 0; i < sizeof(state) / sizeof(state[0]); i++) {
		read_reg(state[i]);
		TEST_CHECK(stable == i + 1U);
	}
	for (uint32 offset = 0; offset <= 0x80U; offset += 4U) {
		if (offset != 0x04U && offset != 0x08U && offset != 0x1cU && offset != 0x6cU) {
			read_reg(offset);
		}
	}
	TEST_CHECK(mmio->read(uart, BASE + 0x1cU, 1U, &value) == -1);
	TEST_CHECK(stable == 4U);
}

/* A host of the ABI before stable_read has a shorter structure. */
static void older_host(void)
{
	stable = 0;
	ops.abi_minor = 34U;
	ops.struct_size = offsetof(AthrillDeviceTargetOps, stable_read);
	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-uart.dtb") == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && mmio);
	read_reg(0x1cU);
	TEST_CHECK(stable == 0U);
	athrill_device_destroy(runtime);
}

int main(void)
{
	construction();
	now = 0;
	TEST_CHECK(build(TEST_DTB_DIR "/esp32c3-uart.dtb") == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0 && mmio);
	transmit_characters();
	receive_characters();
	typed_arrival();
	for (uint32 i = 0; i < 2U; i++) {
		uint32 period = i ? FAST : SLOW;
		typed_burst(period, TRUE, 0U);
		typed_burst(period, FALSE, 0U);
		typed_burst(period, FALSE, 17U);
	}
	change_rate();
	receiver_start();
	typed_full();
	typed_interrupts();
	typed_restore();
	stable_reads();
	athrill_device_destroy(runtime);
	legacy_targets();
	older_host();
	return 0;
}
