/* Script a one-second drive through the board registers.
 * Run with the EV3 plugin, manifest path and output trace path.
 * SPDX-License-Identifier: MIT */
#include "am1808_board.h"

#include <math.h>
#include <stdio.h>

enum {
	GPIO = 0x01e26000, PINMUX = 0x01c14120, PWM1 = 0x01f02000, CAP0 = 0x01f06000,
	STEP = 300000, A = 1U << 27, C = 1U << 29
};

static const char *manifest, *trace;

static sint32 config(void *context, const char *key, const char **value)
{
	if (!strcmp(key, "DEVICE_CONFIG_EV3_MANIFEST")) {
		*value = manifest;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_TRACE_FILE")) {
		*value = trace;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_MOTOR_A")) {
		*value = "large=left";
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_MOTOR_C")) {
		*value = "large=right";
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_BODY")) {
		*value = "chassis";
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_BATTERY_MV")) {
		*value = "9000";
	} else {
		return host(context, key, value);
	}
	return 0;
}

static void start(void)
{
	write_reg(PINMUX + 20, 0x20);
	write_reg(PINMUX + 8, 0x20000000);
	write_reg(PINMUX + 0x60, 0x1000);
	write_reg(PWM1 + 0x18, 0x201);
	write_reg(PWM1 + 0x10, 0);
	write_reg(PWM1 + 0x08, 0x270f0000);
	write_reg(PWM1, 0x2030);
	uint16 control = 0x690;
	TEST_CHECK(memory_write(NULL, CAP0 + 0x2a, &control, 2) == 0);
	write_reg(CAP0 + 8, 9999);
	write_reg(CAP0 + 12, 0);
	/* Release IN0 and hold IN1 low. */
	write_reg(GPIO + 0x38, ~((uint32)1 << 22));
	write_reg(GPIO + 0x60, ~((uint32)1 << 25));
	write_reg(GPIO + 0x74, A | C);
	write_reg(GPIO + 0x7c, A | C);
	write_reg(GPIO + 8, 1U << 5);
}

static int count_edge(uint32 bit, uint32 direction)
{
	std_bool high = (read_reg(GPIO + 0x70) & bit) != 0;
	return high != ((direction & (1U << (bit == A ? 4 : 30))) != 0) ? 1 : -1;
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 4);
	AthrillDevicePluginPath plugin = { "lego,ev3-body", argv[1] };
	manifest = argv[2];
	trace = argv[3];
	AthrillDeviceTargetOps ops = target;
	ops.host_value = config;
	AthrillDeviceRuntime *runtime;
	TEST_CHECK(try_board_with_plugin(&ops, &plugin, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	start();
	board_tick(runtime, 0);
	int a = 0, c = 0;
	while (clock_now < 1001 * STEP) {
		AthrillDeviceTickResult result;
		TEST_CHECK(athrill_device_tick(runtime, clock_now, &result) == 0);
		uint32 status = read_reg(GPIO + 0x84);
		if (status & A) {
			a += count_edge(A, read_reg(GPIO + 0x20));
		}
		if (status & C) {
			c += count_edge(C, read_reg(GPIO + 0x48));
		}
		if (status) {
			write_reg(GPIO + 0x84, status);
		}
		TEST_CHECK(result.next_event_interval > 0 && result.next_event_interval <= STEP);
		clock_now += result.next_event_interval;
	}
	athrill_device_destroy(runtime);
	FILE *file = fopen(trace, "r");
	TEST_CHECK(file);
	char row[1024];
	TEST_CHECK(fgets(row, sizeof(row), file));
	double angle_a, angle_c, x, y;
	for (unsigned i = 1; i <= 1000; i++) {
		TEST_CHECK(fgets(row, sizeof(row), file));
		unsigned time;
		double duty_a, duty_c;
		TEST_CHECK(sscanf(row, "%u,%lf,%*f,%*f,%*f,%lf,%*f,%lf,%*f,%*f,%*f,%lf,%*f,%lf,%lf",
			&time, &duty_a, &angle_a, &duty_c, &angle_c, &x, &y) == 7);
		/* EPWM1B starts on its first 150 MHz tick, two CPU clocks in. */
		TEST_CHECK(time == 1000 * i && duty_c == 1);
		TEST_CHECK(duty_a == (i == 1 ? (STEP - 2.0) / STEP : 1));
	}
	fclose(file);
	printf("1 s: x %.6f m, y %.6f m, A %.6f rad (%d), C %.6f rad (%d)\n",
		x, y, angle_a, a, angle_c, c);
	TEST_CHECK(x > 0 && a > 0 && c > 0);
	TEST_CHECK(a == lround(angle_a * 180 / 3.14159265358979323846));
	TEST_CHECK(c == lround(angle_c * 180 / 3.14159265358979323846));
	return 0;
}
