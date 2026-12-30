/* ESP32-C3 system registers through the device runtime.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x600c0000U
#define CPU 0x08
#define CLK 0x58

static const AthrillDeviceModelOps *const model = &athrill_device_esp32c3_system_model;
static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *system_device;
static uint32 windows, calls, batches;
static uint64 last_hz;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK((address == BASE && size == 0x28) || (address == BASE + 0x38 && size == 0xfc8));
	TEST_CHECK(!windows || (mmio == ops && system_device == instance));
	mmio = ops;
	system_device = instance;
	token->value = windows++;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	(void)token;
	windows--;
}

static void set_clock(void *target, uint64 hz)
{
	TEST_CHECK(target == &last_hz);
	last_hz = hz;
	calls++;
}

static void end_batch(void *target)
{
	(void)target;
	batches++;
}

static AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(target_ops), .mmio_register = register_window,
	.mmio_unregister = unregister_window, .end_batch = end_batch, .set_cpu_clock = set_clock
};

static sint32 build(const char *name)
{
	char path[sizeof(TEST_DTB_DIR) + 64];
	AthrillDeviceBuildOptions options = {.dtb_path = path};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32c3-system-%s.dtb", name);
	calls = batches = 0;
	last_hz = 0;
	return athrill_device_build(&options, &target_ops, &last_hz, &runtime);
}

static void destroy(void)
{
	athrill_device_destroy(runtime);
	TEST_CHECK(!windows);
}

static uint32 read_word(uint32 offset)
{
	uint64 value;
	TEST_CHECK(mmio->read(system_device, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static void write_value(uint32 offset, uint32 size, uint32 value, uint64 expected)
{
	uint32 changed = expected != last_hz;
	calls = batches = 0;
	TEST_CHECK(mmio->write(system_device, BASE + offset, size, value) == 0);
	TEST_CHECK(calls == changed && batches == changed && last_hz == expected);
}

/* The original board's athrill,reset-values, independent of the new model. */
static const uint32 defaults[] = {
	0x4, 0xc0, 0x8, 0xc, 0xc, 0x1, 0x10, 0xf9c1e06f, 0x14, 0x200,
	0x1c, 0x1fe, 0x20, 0xff, 0x24, 0x2001001, 0x38, 0x1, 0x3c, 0x1,
	0x40, 0x5, 0x48, 0x7ff00000, 0x54, 0x1, 0x58, 0x1, 0x5c, 0x3,
	0x60, 0x3, 0x64, 0x3, 0x68, 0x3, 0xffc, 0x2007150
};

static sint32 property(void *context, const char *name, const void **data, uint32 *length)
{
	(void)context;
	if (strcmp(name, "athrill,reset-values")) {
		return -1;
	}
	*data = defaults;
	*length = sizeof(defaults);
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "athrill,reset-values") || index >= sizeof(defaults) / sizeof(defaults[0])) {
		return -1;
	}
	*value = defaults[index];
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = index ? BASE + 0x38 : BASE;
	*size = index ? 0xfc8 : 0x28;
	return index < 2 ? 0 : -1;
}

static void compare_reset(void)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	const AthrillDeviceModelOps *block = &athrill_device_register_block_model;
	AthrillDeviceNode node = {.path = "/system", .ops = &node_ops};
	AthrillDeviceCreateArgs args = {&target_ops, &last_hz, &node};
	void *instance;
	uint64 value;

	TEST_CHECK(block->create(&args, &instance) == 0 && block->reset(instance) == 0);
	for (uint32 offset = 0; offset < 0x1000; offset += 4) {
		if (offset >= 0x28 && offset < 0x38) {
			TEST_CHECK(mmio->read(system_device, BASE + offset, 4, &value) != 0);
			TEST_CHECK(mmio->write(system_device, BASE + offset, 4, 0) != 0);
			continue;
		}
		TEST_CHECK(block->mmio->read(instance, BASE + offset, 4, &value) == 0);
		TEST_CHECK(read_word(offset) == value);
	}
	block->destroy(instance);
}

static void table(void)
{
	static const uint32 dividers[] = {0, 1, 2, 1023};
	for (unsigned i = 0; i < 4; i++) {
		uint32 div = dividers[i];
		for (uint32 pll = 0; pll < 2; pll++) {
			for (uint32 period = 0; period < 4; period++) {
				write_value(CPU, 4, (pll << 2) | period, last_hz);
				write_value(CLK, 4, div, 40000000 / (div + 1));
				write_value(CLK, 4, 0x400 | div, period == 0 ? 80000000 : period == 1 ? 160000000 : last_hz);
				write_value(CLK, 4, 0x800 | div, 17500000 / (div + 1));
				write_value(CLK, 4, 0xc00 | div, last_hz);
			}
		}
	}
}

static void lanes(void)
{
	write_value(CLK, 4, 0xfffff001, 20000000);
	TEST_CHECK(read_word(CLK) == 1);
	write_value(CLK + 2, 2, 0xffff, 20000000);
	write_value(CLK + 1, 1, 0xf4, 80000000);
	write_value(CLK, 1, 2, 80000000);
	write_value(CPU, 1, 5, 160000000);
	write_value(CPU, 2, 0xfff9, 160000000);
	write_value(CPU, 1, 2, 160000000);
	write_value(CPU, 1, 3, 160000000);
	write_value(CLK + 1, 1, 0, 13333333);
	write_value(CLK, 2, 0xf801, 8750000);
	TEST_CHECK(read_word(CLK) == 0x801);
	write_value(0xffc, 4, 0xdeadbeef, 8750000);
	write_value(0xffd, 2, 0xabcd, 8750000);
	TEST_CHECK(read_word(0xffc) == 0xdeabcdef);
	TEST_CHECK(mmio->write(system_device, BASE + 0x27, 2, 0) != 0);
	TEST_CHECK(mmio->write(system_device, BASE + 0xfff, 2, 0) != 0);
	TEST_CHECK(mmio->write(system_device, BASE, 3, 0) != 0);
}

static void expect_refusal(void *context, const char *reason)
{
	StateBuffer *buffer = context;
	TEST_CHECK(!strcmp(reason, "read-only SYSCLK_CONF bits"));
	buffer->refused = 1;
}

static void restore(void)
{
	StateBuffer buffer = {0};
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);

	write_value(CLK, 2, 0xc00, 8750000);
	model->state->fields(system_device, &io);
	write_value(CLK, 2, 0, 40000000);
	write_value(0xffc, 4, 0, 40000000);
	calls = batches = 0;
	io = state_io(&buffer, ATHRILL_STATE_CHECK);
	model->state->fields(system_device, &io);
	io = state_io(&buffer, ATHRILL_STATE_LOAD);
	model->state->fields(system_device, &io);
	TEST_CHECK(!calls && !batches);
	model->state->loaded(system_device);
	TEST_CHECK(calls == 1 && !batches && last_hz == 8750000);
	TEST_CHECK(read_word(CLK) == 0xc00 && read_word(0xffc) == 0xdeabcdef);
	write_value(CLK, 2, 0x801, 8750000);

	/* The snapshot skips the 16-byte gap. Corrupt SYSCLK_CONF bit 12. */
	buffer.data[CLK - 0x10 + 1] |= 0x10;
	io = state_io(&buffer, ATHRILL_STATE_CHECK);
	io.refuse = expect_refusal;
	model->state->fields(system_device, &io);
	TEST_CHECK(buffer.refused && read_word(CLK) == 0x801);
	free(buffer.data);
}

int main(void)
{
	static const char *const bad[] = {"missing", "short", "zero-xtal", "zero-rc", "long"};
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(bad[i]) != 0 && !runtime && !windows && !calls);
	}
	TEST_CHECK(build("normal") == 0 && windows == 2 && calls == 1 && last_hz == 20000000 && !batches);
	compare_reset();
	lanes();
	restore();
	calls = batches = 0;
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(calls == 1 && last_hz == 20000000 && !batches);
	compare_reset();
	table();
	destroy();

	TEST_CHECK(build("other") == 0 && calls == 1 && last_hz == 12000000);
	write_value(CLK, 4, 0x800, 16000000);
	destroy();

	for (unsigned i = 0; i < 3; i++) {
		target_ops.set_cpu_clock = i ? set_clock : NULL;
		target_ops.abi_minor = i == 1 ? 38U : ATHRILL_DEVICE_ABI_MINOR;
		target_ops.struct_size = i == 2 ? offsetof(AthrillDeviceTargetOps, set_cpu_clock) : sizeof(target_ops);
		TEST_CHECK(build("normal") == 0 && !calls);
		write_value(CLK, 4, 0x400, 0);
		TEST_CHECK(read_word(CLK) == 0x400);
		state_check(model->state, system_device, system_device);
		TEST_CHECK(athrill_device_reset(runtime) == 0 && !calls && read_word(CLK) == 1);
		destroy();
	}
	return 0;
}
