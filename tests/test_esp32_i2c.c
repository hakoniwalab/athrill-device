/* ESP32 I2C through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#define BASE 0x60013000U
#define COMMAND(n) (0x58U + 4U * (n))
#define START 0x3000U
#define SEND(n) (0x900U | (n))
#define RECEIVE(n) (0x1800U | (n))
#define STOP 0x1000U
#define END 0x2000U
#define COMPLETE 0x80U
#define NACK 0x400U
#define RATE 160000000U

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *instance;
static uint64 now, raised;
static uint32 batches, transitions;
static std_bool irq;

static uint32 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(!mmio->read(instance, BASE + offset, 4, &value));
	return (uint32)value;
}

static void write_reg(uint32 offset, uint32 value)
{
	TEST_CHECK(!mmio->write(instance, BASE + offset, 4, value));
}

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *device, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(!mmio && address == BASE && (size == 0x200 || size == 0x1000));
	mmio = ops;
	instance = device;
	token->value = 1;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(mmio && token.value == 1);
	mmio = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	if (spec->cell_count != 1 || (spec->cells[0] != 7 && spec->cells[0] != 8)) {
		return -1;
	}
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value == 7 && high != irq);
	irq = high;
	transitions++;
	/* The listener can already see the result of the step that raised the line. */
	TEST_CHECK((read_reg(0x2c) != 0) == high);
	if (high) {
		raised = now;
		TEST_CHECK(!(read_reg(8) & 0x10));
	}
	return 0;
}

static void batch(void *target)
{
	(void)target;
	batches++;
}

static uint64 time_now(void *target)
{
	(void)target;
	return now;
}

static uint64 rate(void *target)
{
	(void)target;
	return RATE;
}

static sint32 build(const char *name)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .end_batch = batch,
		.time_now = time_now, .time_frequency_hz = rate
	};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32-i2c-%s.dtb", name);
	now = 0;
	raised = 0;
	irq = FALSE;
	batches = 0;
	transitions = 0;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void open_board(const char *name)
{
	TEST_CHECK(!build(name) && mmio);
	TEST_CHECK(!athrill_device_reset(runtime));
	TEST_CHECK(read_reg(0xf8) == 0x20070201 && read_reg(0x20) == 2);
	/* 400 crystal clocks per bit. */
	write_reg(0, 199);
	write_reg(0x38, 198);
	write_reg(0x18, 0);
	write_reg(0x24, UINT32_MAX);
}

static void close_board(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(!mmio);
}

static void construction(void)
{
	static const char *const bad[] = {
		"short", "no-reg", "missing", "one", "three", "zero-xtal", "zero-fast", "empty-irq", "extra-irq"
	};

	for (uint32 n = 0; n < sizeof(bad) / sizeof(bad[0]); n++) {
		TEST_CHECK(build(bad[n]) == -1 && !runtime && !mmio);
	}
	open_board("plain");
	write_reg(0x28, 0x1000);
	TEST_CHECK(!read_reg(0x1c) && read_reg(0x2c) == 0x1000);
	TEST_CHECK(!irq && !batches);
	close_board();
}

static void run(void)
{
	AthrillDeviceTickResult tick;

	write_reg(4, 0x30);
	for (uint32 n = 0; n < 64; n++) {
		TEST_CHECK(!athrill_device_tick(runtime, now, &tick));
		if (tick.next_event_interval == ATHRILL_DEVICE_NO_EVENT) {
			return;
		}
		TEST_CHECK(tick.next_event_interval);
		now += tick.next_event_interval;
	}
	TEST_CHECK(FALSE);
}

static void page(void)
{
	open_board("c3");
	write_reg(0x1c, 0xa0);
	write_reg(0x1c, 0x01);
	write_reg(0x1c, 0x20);
	for (uint32 n = 0; n < 29; n++) {
		write_reg(0x1c, 0x80 + n);
	}
	write_reg(COMMAND(0), START);
	write_reg(COMMAND(1), SEND(32));
	write_reg(COMMAND(2), END);
	run();
	TEST_CHECK((read_reg(8) & 0x10) && (read_reg(0x20) & 8) && !(read_reg(0x20) & COMPLETE));
	for (uint32 n = 29; n < 32; n++) {
		write_reg(0x1c, 0x80 + n);
	}
	write_reg(COMMAND(0), SEND(3));
	write_reg(COMMAND(1), STOP);
	run();
	TEST_CHECK(!(read_reg(8) & 0x10) && (read_reg(0x20) & COMPLETE));
	write_reg(0x24, UINT32_MAX);
	/* The EEPROM is busy for 5 ms after STOP. */
	now += RATE / 200;
	write_reg(0x1c, 0xa0);
	write_reg(0x1c, 0x01);
	write_reg(0x1c, 0x20);
	write_reg(0x1c, 0xa1);
	write_reg(COMMAND(0), START);
	write_reg(COMMAND(1), SEND(3));
	write_reg(COMMAND(2), START);
	write_reg(COMMAND(3), SEND(1));
	write_reg(COMMAND(4), RECEIVE(31));
	write_reg(COMMAND(5), RECEIVE(1) | 0x400);
	write_reg(COMMAND(6), STOP);
	run();
	TEST_CHECK((read_reg(0x20) & (COMPLETE | NACK)) == COMPLETE);
	TEST_CHECK((read_reg(8) >> 8 & 63U) == 32);
	for (uint32 n = 0; n < 32; n++) {
		TEST_CHECK(read_reg(0x1c) == 0x80 + n);
	}
	close_board();
}

static void identification(const char *name)
{
	open_board(name);
	write_reg(0x1c, 0x1c);
	write_reg(0x1c, 0);
	write_reg(0x1c, 0x1d);
	write_reg(COMMAND(0), START);
	write_reg(COMMAND(1), SEND(2));
	write_reg(COMMAND(2), START);
	write_reg(COMMAND(3), SEND(1));
	write_reg(COMMAND(4), RECEIVE(1) | 0x400);
	write_reg(COMMAND(5), STOP);
	write_reg(0x28, COMPLETE);
	run();
	TEST_CHECK(irq && transitions == 1 && !batches);
	TEST_CHECK(raised == 3 * 72 + 4 * 14400 && raised == now);
	TEST_CHECK(read_reg(0x1c) == 0x10 && read_reg(0x2c) == COMPLETE);
	write_reg(0x24, COMPLETE);
	TEST_CHECK(!irq && transitions == 2 && batches == 1);
	close_board();
}

static void missing(void)
{
	open_board("s3");
	write_reg(0x1c, 0x62);
	write_reg(0x1c, 0x55);
	write_reg(COMMAND(0), START);
	write_reg(COMMAND(1), SEND(2));
	write_reg(COMMAND(2), STOP);
	write_reg(0x28, COMPLETE);
	run();
	TEST_CHECK(irq && raised == 72 + 14400 + 72 && !batches);
	TEST_CHECK((read_reg(0x20) & (COMPLETE | NACK)) == (COMPLETE | NACK));
	TEST_CHECK(read_reg(8) == 0x4c001 && read_reg(COMMAND(1)) == 0x80000902);
	TEST_CHECK(read_reg(COMMAND(2)) == STOP);
	close_board();
}

int main(void)
{
	construction();
	page();
	identification("c3");
	identification("s3");
	missing();
	return 0;
}
