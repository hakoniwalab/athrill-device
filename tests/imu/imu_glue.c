/* SPDX-License-Identifier: MIT */
/* What joins an IMU to the shared C: its registers, its rates and scales, the order of its bytes, its commands and its pin. */
#include "imu_world.h"

static void each_register(ImuWorld *w, const ImuRegister *r)
{
	TEST_CHECK(r->special || get(w, r->at) == r->reset);
	for (uint32 b = 0; !r->special && b < 8U; b++) {
		for (uint32 on = 0; on < 2U; on++) {
			uint8 value = on ? (uint8)(1U << b) : (uint8)~(1U << b), kept = (value | r->ones) & r->keep;
			put(w, r->at, value);
			uint8 found = get(w, r->at);
			TEST_CHECK(r->keep ? found == kept || (r->picky && found == r->reset) : found == r->reset);
			TEST_CHECK(!model->reset(w->instance));
			chip_select(w, FALSE);
		}
	}
}

static void nothing_between(ImuWorld *w)
{
	for (uint32 at = 0; at < 128U; at++) {
		std_bool there = FALSE;
		for (uint32 n = 0; n < COUNT(registers); n++) {
			there = there || registers[n].at == at;
		}
		for (uint32 n = 0; n < COUNT(shown); n++) {
			there = there || shown[n].at == at;
		}
		if (!there) {
			put(w, at, 0xff);
			TEST_CHECK(!get(w, at));
		}
	}
}

static void each_rate(ImuWorld *w)
{
	for (uint32 n = 0; n < COUNT(rates); n++) {
		const ImuRate *r = &rates[n];
		TEST_CHECK(!model->reset(w->instance));
		chip_select(w, FALSE);
		put(w, r->at, r->value);
		TEST_CHECK(get(w, r->at) == r->value);
		for (uint32 i = 0; i < COUNT(start); i++) {
			if (start[i].at != r->at) {
				put(w, start[i].at, start[i].value);
			}
		}
		TEST_CHECK(w->told[r->sensor] == 1000000000000ULL / r->mhz);
	}
}

/* A byte of x, y, z of a sensor, forward, left and up, as the chip has them. */
static uint8 expected(uint32 item, const float32 *counts)
{
	uint32 place = item & 0xffU, axis = place % 6U / 2U;
	std_bool accel = kinds[place / 6U] == ATHRILL_DEVICE_SAMPLE_ACCEL;
	double value = accel ? (double)acceleration[axis] / 9.80665 : (double)angular_velocity[axis] * 57.29577951;
	long raw = lround((axis ? -value : value) * (double)counts[place / 6U]);
	return (uint8)((unsigned long)raw >> (place % 2U * 8U));
}

static uint64 period_of(const ImuWorld *w)
{
	return w->told[COUNT(kinds) - 1U] * (HZ / 1000000U) / 1000U;
}

static void each_scale(ImuWorld *w)
{
	for (uint32 n = 0; n < COUNT(scales); n++) {
		float32 counts[2] = {0};
		TEST_CHECK(!model->reset(w->instance));
		chip_select(w, FALSE);
		for (uint32 i = 0; i < COUNT(scales); i++) {		/* the other sensor as it is after a reset */
			for (uint32 r = 0; r < COUNT(registers); r++) {
				if (scales[i].at == registers[r].at && scales[i].value == registers[r].reset) {
					counts[scales[i].sensor] = scales[i].counts;
				}
			}
		}
		put(w, scales[n].at, scales[n].value);
		counts[scales[n].sensor] = scales[n].counts;
		set_up(w);
		put(w, scales[n].at, scales[n].value);
		w->now += 2U * period_of(w) + 2U;
		command(w, FIFO);
		for (uint32 i = 0; i < 2U * COUNT(sample); i++) {
			uint32 item = sample[i % COUNT(sample)];
			TEST_CHECK(byte(w, 0) == (item < 0x100U ? item : expected(item, counts)));
		}
		chip_select(w, FALSE);
		for (uint32 i = 0; i < COUNT(shown); i++) {
			if (shown[i].item < ATHRILL_IMU_SHOWN + 6U * COUNT(kinds)) {
				TEST_CHECK(get(w, shown[i].at) == expected(shown[i].item, counts));
			}
		}
	}
}

static void pin(ImuWorld *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->reset(w->instance));
	chip_select(w, FALSE);
	set_up(w);
	uint64 began = w->now, period = period_of(w);
	TEST_CHECK(w->pin == !ACTIVE_HIGH && !model->tick(w->instance, w->now, &result));
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.next_event_interval == MARK * period);
	w->now = began + MARK * period - 1U;
	TEST_CHECK(!model->tick(w->instance, w->now, &result) && w->pin == !ACTIVE_HIGH && result.next_event_interval == 1U);
	w->now++;
	TEST_CHECK(!model->tick(w->instance, w->now, &result) && w->pin == ACTIVE_HIGH);
	command(w, FIFO);
	for (uint32 i = 0; i < MARK * COUNT(sample); i++) {
		uint32 item = sample[i % COUNT(sample)];
		uint8 found = byte(w, 0);
		TEST_CHECK(item >= 0x100U || found == item);
	}
	chip_select(w, FALSE);
	TEST_CHECK(w->pin == !ACTIVE_HIGH);
	command(w, FIFO);
	for (uint32 i = 0; i < 2U * COUNT(empty); i++) {
		TEST_CHECK(byte(w, 0) == empty[i % COUNT(empty)]);
	}
	chip_select(w, FALSE);
}

static void commands(ImuWorld *w)
{
	for (uint32 n = 0; n < COUNT(resets); n++) {
		set_up(w);
		put(w, resets[n].at, resets[n].value);
		for (uint32 i = 0; i < COUNT(registers); i++) {
			TEST_CHECK(registers[i].special || get(w, registers[i].at) == registers[i].reset);
		}
	}
}

int main(void)
{
	ImuWorld w;
	start_world(&w);
	for (uint32 n = 0; n < COUNT(registers); n++) {
		each_register(&w, &registers[n]);
	}
	nothing_between(&w);
	each_rate(&w);
	each_scale(&w);
	pin(&w);
	commands(&w);
	model->destroy(w.instance);
	return 0;
}
