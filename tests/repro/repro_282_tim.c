/* Issue 282: the STM32 timer. SPDX-License-Identifier: MIT */
#define main tim_test_main
#include "../test_stm32_tim.c"
#undef main
#include "repro.h"

/* TIM3: 2 CPU clocks for a count. Down from 0 comes ARR: the compare value 50 is not passed. */
static int down_from_0(void)
{
	uint32 sr;

	setup();
	wr(TIM3, ARR, 100U);
	wr(TIM3, CCR1, 50U);
	wr(TIM3, SR, 0U);
	wr(TIM3, CR1, 1U | (1U << 4));
	now = 2U;
	sr = rd(TIM3, SR);
	return repro_result((sr & 2U) != 0U, "down from 0, one count: CNT %u, CCR1 50, SR 0x%x (CC1IF 0x2)", rd(TIM3, CNT), sr);
}

/* UDIS = 1: UG starts the counter again, but there is no update event: no UIF, no new shadow values. */
static int ug_with_udis(void)
{
	Stm32TimPwmType pwm;
	uint32 sr;

	setup();
	wr(TIM3, ARR, 99U);
	wr(TIM3, CCR1, 25U);
	wr(TIM3, CCMR1, (6U << 4) | (1U << 3));
	wr(TIM3, CCER, 1U);
	wr(TIM3, EGR, 1U);
	wr(TIM3, SR, 0U);
	wr(TIM3, CR1, 1U | (1U << 1));
	wr(TIM3, CCR1, 75U);
	wr(TIM3, EGR, 1U);
	sr = rd(TIM3, SR);
	(void)stm32_tim_pwm(3U, 1U, &pwm);
	return repro_result(((sr & 1U) != 0U) || (pwm.high_clocks != 50U),
		"UG with UDIS 1: UIF %u, high for %llu counts (25 is the old value, 75 the new)", sr & 1U,
		(unsigned long long)pwm.high_clocks / 2U);
}

/* The flags of 1000 counts, looked at once or at every count. */
static uint32 center_flags(uint32 mode, uint32 ccr, uint64 step)
{
	uint64 end = 2000U;

	setup();
	wr(TIM3, ARR, 100U);
	wr(TIM3, CCR1, ccr);
	wr(TIM3, SR, 0U);
	wr(TIM3, CR1, 1U | (mode << 5));
	while (now < end) {
		now += step;
		(void)rd(TIM3, CNT);
	}
	return (rd(TIM3, SR) >> 1) & 1U;
}

static int center_ends(void)
{
	uint32 top_steps = center_flags(1U, 100U, 2U), top_once = center_flags(1U, 100U, 2000U);
	uint32 low_steps = center_flags(2U, 0U, 2U), low_once = center_flags(2U, 0U, 2000U);

	return repro_result((top_steps != top_once) || (low_steps != low_once),
		"CC1IF count by count and at once: CMS 1, CCR1 = ARR: %u and %u; CMS 2, CCR1 = 0: %u and %u",
		top_steps, top_once, low_steps, low_once);
}

static uint32 told;
static void on_period(void *listener, uint32 channel, uint64 time, uint64 periods, const AthrillDevicePwmSample *sample)
{
	(void)listener; (void)channel; (void)time; (void)sample;
	told += (uint32)periods;
}

/* Only a watcher: when is the next tick asked for? */
static int watcher_only(void)
{
	AthrillDeviceTickResult result = { ATHRILL_DEVICE_NO_EVENT, TRUE, ATHRILL_DEVICE_TICK_EVERY };
	TimerSlot *slot;

	setup();
	slot = timer_at(TIM3);
	wr(TIM3, ARR, 99U);
	wr(TIM3, CCR1, 25U);
	wr(TIM3, CCMR1, 6U << 4);
	wr(TIM3, CCER, 1U);
	if (timer_model->pwm->watch(slot->instance, 1U, on_period, NULL) != 0) {
		return 2;
	}
	wr(TIM3, CR1, 1U);
	now = 10U;
	if (timer_model->tick(slot->instance, now, &result) != 0) {
		return 2;
	}
	return repro_result((result.next_event_interval == ATHRILL_DEVICE_NO_EVENT) &&
		(result.contract == ATHRILL_DEVICE_TICK_DEADLINE),
		"a period of 200 clocks with a watcher: next event %s, contract %u (1 is every tick, 2 deadline), told %u",
		(result.next_event_interval == ATHRILL_DEVICE_NO_EVENT) ? "none" : "given", result.contract, told);
}

static const ReproCase cases[] = {
	{ "down-from-0", down_from_0 }, { "ug-with-udis", ug_with_udis }, { "center-ends", center_ends },
	{ "watcher-only", watcher_only },
};
REPRO_MAIN(cases)
