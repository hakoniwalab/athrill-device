/* ESP32 LEDC through the runtime, GPIO matrix and PWM consumers.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

enum { GPIO = 0x60004000, MUX = 0x60005000, LEDC = 0x60019000 };
static const AthrillDeviceMmioOps *mmio[3];
static void *device[3];
static AthrillDeviceRuntime *runtime;
static uint64 now;
static uint32 batches, irq;
static std_bool recording;

static sint32 register_window(void *target, uint64 base, uint64 size, const AthrillDeviceMmioOps *ops,
	void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	uint32 i = base == GPIO ? 0 : base == MUX ? 1 : 2;

	TEST_CHECK(base == GPIO || base == MUX || base == LEDC);
	TEST_CHECK(!mmio[i] && (size == 0x100 || size == 0x1000));
	mmio[i] = ops;
	device[i] = instance;
	token->value = i;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value < 3 && mmio[token.value]);
	mmio[token.value] = NULL;
}

static uint32 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(!mmio[2]->read(device[2], LEDC + offset, 4, &value));
	return (uint32)value;
}

static void write_reg(uint32 offset, uint32 value)
{
	TEST_CHECK(!mmio[2]->write(device[2], LEDC + offset, 4, value));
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
	TEST_CHECK(line.value == 7 && high != irq);
	TEST_CHECK((read_reg(0xc4) != 0) == high);
	irq = high;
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
	return 160000000;
}

static sint32 settings(void *target, const char *key, const char **value)
{
	(void)target;
	if (recording && !strcmp(key, "DEVICE_CONFIG_BUZZER_FILE")) {
		*value = "ledc-beeper.csv";
		return 0;
	}
	if (recording && !strcmp(key, "DEVICE_CONFIG_STM32_ACTUATOR_FILE")) {
		*value = "ledc-actuator.txt";
		return 0;
	}
	return -1;
}

static sint32 build(const char *name)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .end_batch = batch,
		.time_now = time_now, .time_frequency_hz = rate, .host_value = settings
	};
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = {.dtb_path = path};

	snprintf(path, sizeof(path), TEST_DTB_DIR "/esp32-ledc-%s.dtb", name);
	now = 0;
	irq = 0;
	batches = 0;
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *name)
{
	TEST_CHECK(!build(name) && mmio[2]);
	TEST_CHECK(!athrill_device_reset(runtime) && !irq && !batches);
}

static void stop(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(!mmio[0] && !mmio[1] && !mmio[2]);
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;

	now = clock;
	TEST_CHECK(!athrill_device_tick(runtime, now, &result) && result.can_skip);
	return result.next_event_interval;
}

static void construction(void)
{
	static const char *const bad[] = {
		"short", "no-reg", "missing", "two", "four", "zero", "gpio", "pwm", "empty-irq", "extra-irq"
	};

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(bad[i]) == -1 && !runtime && !mmio[2]);
	}
	start("plain");
	TEST_CHECK(read_reg(0xfc) == 0x19061700);
	write_reg(0xc8, 1);
	write_reg(0xd0, 1);
	write_reg(0xa0, 0x2001006);
	TEST_CHECK(tick(0) == 128 && tick(128) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(read_reg(0xc4) == 1 && !batches && !irq);
	now = 160000000;
	TEST_CHECK(read_reg(0xa4) == 0);
	write_reg(0xcc, 1);
	TEST_CHECK(tick(now) == 128);
	stop();
}

static std_bool pin(void)
{
	std_bool high;

	TEST_CHECK(!athrill_device_gpio_level(runtime, "/gpio@60004000", 0, &high));
	return high;
}

static void pulses(const char *name, uint32 n, uint32 invert)
{
	start(name);
	TEST_CHECK(mmio[0] && mmio[1]);
	TEST_CHECK(!mmio[1]->write(device[1], MUX + 4, 4, 0x1200));
	TEST_CHECK(!mmio[0]->write(device[0], GPIO + 0x554, 4, 45));
	write_reg(0xd0, 1);
	write_reg(0xa0, 0x2001036);
	write_reg(0xc8, 1);
	write_reg(n * 20 + 4, 8);
	write_reg(n * 20 + 8, 16 * 16);
	write_reg(n * 20, 0x14);
	TEST_CHECK(!pin() && tick(0) == 130);
	TEST_CHECK(tick(129) == 1 && !pin());
	TEST_CHECK(tick(130) == 16 && irq && !batches);
	TEST_CHECK(!pin() && read_reg(n * 20 + 16) == 256);
	TEST_CHECK(tick(146) == 33 && pin());
	TEST_CHECK(!mmio[0]->write(device[0], GPIO + 0x554, 4, 45 | invert) && !pin());
	TEST_CHECK(tick(178) == 1 && !pin());
	TEST_CHECK(tick(179) == 80 && pin());
	write_reg(0xcc, 1);
	TEST_CHECK(!irq && batches == 1);
	TEST_CHECK(tick(259) == 17 && irq && pin() && batches == 1);
	TEST_CHECK(tick(276) == 32 && !pin());
	TEST_CHECK(tick(308) == 81 && pin());
	TEST_CHECK(!athrill_device_reset(runtime) && pin() == (n == 7) && !irq && batches == 1);
	stop();
}

static void recorded(const char *path, const char *expected)
{
	char text[512];
	FILE *file = fopen(path, "r"); /* as text: some models write the line ends of Windows there */

	TEST_CHECK(file);
	size_t length = fread(text, 1, sizeof(text), file);

	TEST_CHECK(!fclose(file));
	TEST_CHECK(length == strlen(expected) && !memcmp(text, expected, length));
	TEST_CHECK(!remove(path));
}

static void consumers(void)
{
	recording = TRUE;
	start("consumers");
	write_reg(0xd0, 1);
	write_reg(0xa0, 0x200000d | (500 << 4));
	write_reg(0xa8, 0x200000e | (20480 << 4));
	write_reg(8, 2048 << 4);
	write_reg(0, 0x14);
	write_reg(28, 1500 << 4);
	write_reg(20, 0x15);
	tick(0);
	tick(32000);
	write_reg(8, 4096 << 4);
	write_reg(0, 0x14);
	tick(64000);
	tick(2621440);
	write_reg(28, 1750 << 4);
	write_reg(20, 0x15);
	tick(5242880);
	stop();
	recording = FALSE;
	recorded("ledc-beeper.csv", "time_ns,frequency_hz,duty,on\n0,0,0,0\n"
		"200000,5000.000,0.250000,1\n400000,5000.000,0.500000,1\n");
	recorded("ledc-actuator.txt", "output=1 channel=1 pulse_us=0 command=0.000000\n"
		"output=1 channel=1 pulse_us=1500 command=0.500000\n"
		"output=1 channel=1 pulse_us=1750 command=0.750000\n");
}

int main(void)
{
	construction();
	pulses("c3", 5, 256);
	pulses("s3", 7, 512);
	consumers();
	return 0;
}
