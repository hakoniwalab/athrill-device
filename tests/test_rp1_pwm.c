/* SPDX-License-Identifier: MIT */
#include "rp1_pwm.h"

#include <stdio.h>

static World w;

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(w.pwm, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(w.pwm, BASE + offset, 4U, value) == 0);
}

static uint64 tick(uint64 now, uint32 levels)
{
	AthrillDeviceTickResult result = {0};

	w.clock = now;
	TEST_CHECK(model->tick(w.pwm, now, &result) == 0);
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(w.levels == levels);
	return result.next_event_interval;
}

static void registers(void)
{
	uint64 value;

	for (uint32 i = 0U; i < 0x100U; i += 4U) {
		uint32 expected = i == 4U ? 0x20000U : 0U;

		if (i >= CTRL(0U) && i <= CTRL(3U) && (i - CTRL(0U)) % 16U == 0U) {
			expected = 0x100U;
		}
		TEST_CHECK(rd(i) == expected);
	}
	for (uint32 i = 0U; i < 0x100U; i += 4U) {
		wr(i, UINT32_MAX);
	}
	TEST_CHECK(rd(0U) == 15U && rd(4U) == 0x801FF820U);
	TEST_CHECK(rd(8U) == UINT32_MAX && rd(12U) == UINT32_MAX && rd(16U) == 0U);
	for (uint32 i = 0U; i < 4U; i++) {
		TEST_CHECK(rd(CTRL(i)) == 0xFFFFF1FFU && rd(RANGE(i)) == UINT32_MAX);
		TEST_CHECK(rd(PHASE(i)) == UINT32_MAX && rd(DUTY(i)) == UINT32_MAX);
	}
	TEST_CHECK(rd(0x54U) == 0U && rd(0x58U) == 0x1FFU && rd(0x5CU) == 0x1FFU);
	for (uint32 i = 0x60U; i < 0x100U; i += 4U) {
		TEST_CHECK(rd(i) == 0U);
	}
	for (uint32 i = 0U; i < 9U; i++) {
		if (i != 4U) {
			TEST_CHECK(model->mmio->read(w.pwm, BASE, i, &value) == -1);
			TEST_CHECK(model->mmio->write(w.pwm, BASE, i, 0U) == -1);
		}
	}
	TEST_CHECK(model->mmio->read(w.pwm, BASE + 1U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(w.pwm, BASE + 2U, 4U, 0U) == -1);
	TEST_CHECK(model->mmio->read(w.pwm, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(w.pwm, BASE + 0x100U, 4U, 0U) == -1);
	TEST_CHECK(model->reset(w.pwm) == 0 && !w.levels);
}

static void updates(void)
{
	wr(RANGE(0U), 10U);
	wr(DUTY(0U), 3U);
	wr(CTRL(0U), 1U);
	wr(0U, 1U);
	TEST_CHECK(tick(0U, 0U) == ATHRILL_DEVICE_NO_EVENT);
	wr(0U, UPDATE | 1U);
	TEST_CHECK(tick(0U, 1U) == 3U);
	wr(0U, 0U);
	wr(CTRL(0U), 9U);
	TEST_CHECK(tick(2U, 1U) == 1U);
	wr(0U, UPDATE | 1U);
	TEST_CHECK(tick(2U, 0U) == 1U);
	wr(RANGE(0U), 7U);
	wr(DUTY(0U), 5U);
	TEST_CHECK(tick(3U, 1U) == 7U);
	TEST_CHECK(tick(10U, 0U) == 5U);
	w.clock = 15U;
	wr(CTRL(0U), 1U);
	wr(0U, UPDATE | 1U);
	TEST_CHECK(tick(15U, 0U) == 2U);
	wr(0U, UPDATE);
	TEST_CHECK(tick(16U, 0U) == ATHRILL_DEVICE_NO_EVENT);
	wr(0U, UPDATE | 1U);
	TEST_CHECK(tick(16U, 1U) == 5U);
	wr(CTRL(0U), 8U);
	wr(0U, UPDATE | 1U);
	TEST_CHECK(tick(18U, 1U) == ATHRILL_DEVICE_NO_EVENT);
	wr(0U, UPDATE);
	TEST_CHECK(w.levels == 1U);
	wr(CTRL(0U), 1U);
	wr(0U, UPDATE | 1U);
	TEST_CHECK(tick(18U, 1U) == 5U);
}

static void steady(void)
{
	TEST_CHECK(model->reset(w.pwm) == 0);
	wr(CTRL(3U), 1U);
	wr(0U, UPDATE | 8U);
	wr(DUTY(3U), 5U);
	TEST_CHECK(tick(20U, 0U) == ATHRILL_DEVICE_NO_EVENT);
	wr(RANGE(3U), 5U);
	TEST_CHECK(tick(20U, 8U) == ATHRILL_DEVICE_NO_EVENT);
	wr(DUTY(3U), 6U);
	TEST_CHECK(tick(20U, 8U) == ATHRILL_DEVICE_NO_EVENT);
	wr(DUTY(3U), 0U);
	TEST_CHECK(tick(20U, 0U) == ATHRILL_DEVICE_NO_EVENT);
	wr(DUTY(3U), 2U);
	TEST_CHECK(tick(20U, 8U) == 2U);
	wr(PHASE(3U), 4U);
	TEST_CHECK(tick(22U, 0U) == 3U);
	for (uint32 i = 2U; i <= 7U; i++) {
		wr(CTRL(3U), i);
		wr(0U, UPDATE | 8U);
		TEST_CHECK(tick(22U, 0U) == ATHRILL_DEVICE_NO_EVENT);
	}
	for (uint32 bit = 16U; bit <= 64U; bit *= 2U) {
		wr(CTRL(3U), bit | 9U);
		wr(0U, UPDATE | 8U);
		TEST_CHECK(tick(22U, 8U) == ATHRILL_DEVICE_NO_EVENT);
	}
}

static uint64 rounded(uint64 clocks)
{
	return (clocks * w.rate + HZ - 1U) / HZ;
}

static void no_drift(void)
{
	TEST_CHECK(model->reset(w.pwm) == 0);
	w.rate = 216000001U;
	w.clock = 0U;
	wr(RANGE(2U), 17U);
	wr(DUTY(2U), 7U);
	wr(CTRL(2U), 1U);
	wr(0U, UPDATE | 4U);
	for (uint32 i = 0U; i < 1000U; i++) {
		uint64 start = rounded(17U * i);
		uint64 fall = rounded(17U * i + 7U);
		uint64 end = rounded(17U * (i + 1U));

		TEST_CHECK(tick(start, 4U) == fall - start);
		TEST_CHECK(tick(fall - 1U, 4U) == 1U);
		TEST_CHECK(tick(fall, 0U) == end - fall);
		TEST_CHECK(tick(end - 1U, 0U) == 1U);
	}
	TEST_CHECK(tick(rounded(17000U), 4U) == rounded(17007U) - rounded(17000U));
}

int main(void)
{
	World bad = { .size = 0x63U, .hz = HZ, .windows = 1U, .cells = 2U };

	TEST_CHECK(create_pwm(&bad) == -1);
	bad.size = 0x64U;
	bad.windows = 2U;
	TEST_CHECK(create_pwm(&bad) == -1);
	bad.windows = 1U;
	bad.hz = 0U;
	TEST_CHECK(create_pwm(&bad) == -1);
	bad.hz = HZ;
	bad.cells = 1U;
	TEST_CHECK(create_pwm(&bad) == -1);
	bad.cells = 2U;
	TEST_CHECK(create_pwm(&bad) == 0);
	model->destroy(bad.pwm);
	w.rate = HZ;
	setup(&w);
	registers();
	updates();
	steady();
	no_drift();
	model->destroy(w.pwm);
	printf("test_rp1_pwm: PASS\n");
	return 0;
}
