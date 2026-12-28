/* SPDX-License-Identifier: MIT */
#include "am1808_board.h"
#include "am1808_pwm.h"

#include <stddef.h>

enum {
	SYSCFG = 0x01c14000, PINMUX = SYSCFG + 0x120, GATE = SYSCFG + 0x180,
	PWM0 = 0x01f00000, PWM1 = 0x01f02000, CAP0 = 0x01f06000,
	CAP1 = 0x01f07000, CAP2 = 0x01f08000
};

static AthrillDeviceRuntime *board;
static unsigned changes;
static uint64 change_time;
static AthrillDevicePwmSample last;

static void put(unsigned address, uint16 value)
{
	TEST_CHECK(memory_write(NULL, address, &value, 2) == 0);
}

static uint16 get(unsigned address)
{
	uint16 value;
	TEST_CHECK(memory_read(NULL, address, &value, 2) == 0);
	return value;
}

static const AthrillDevicePwmProviderOps *provider(unsigned base)
{
	const AthrillDevicePwmProviderOps *ops = base < CAP0 ?
		athrill_device_am1808_ehrpwm_model.pwm : athrill_device_am1808_ecap_model.pwm;
	TEST_CHECK(ops->abi_minor >= 35 && ops->struct_size >=
		offsetof(AthrillDevicePwmProviderOps, watch_changes) + sizeof(ops->watch_changes));
	TEST_CHECK(ops->high_time && ops->watch_changes);
	return ops;
}

static AthrillDevicePwmSample sample(unsigned base, unsigned channel)
{
	AthrillDevicePwmSample result;
	TEST_CHECK(provider(base)->sample(window(base)->instance, channel, &result) == 0);
	return result;
}

static void check_sample(unsigned base, unsigned channel, uint64 period, uint64 high)
{
	AthrillDevicePwmSample result = sample(base, channel);
	TEST_CHECK(result.enabled == (period != 0));
	TEST_CHECK(result.period_clocks == period && result.high_clocks == high);
}

static uint64 high(unsigned base, unsigned channel, uint64 from, uint64 to)
{
	uint64 clocks;
	TEST_CHECK(provider(base)->high_time(window(base)->instance, channel, from, to, &clocks) == 0);
	return clocks;
}

static void changed(void *listener, uint32 channel, uint64 time, const AthrillDevicePwmSample *value)
{
	TEST_CHECK(listener == &changes && channel == 1);
	changes++;
	change_time = time;
	last = *value;
}

static void watch(unsigned base, AthrillDevicePwmChangeCallback callback)
{
	TEST_CHECK(provider(base)->watch_changes(window(base)->instance, 1, callback, &changes) == 0);
}

static void restart(void)
{
	clock_now = 0;
	TEST_CHECK(athrill_device_reset(board) == 0);
	memset(interrupts, 0, sizeof(interrupts));
	changes = 0;
}

static void pins(void)
{
	write_reg(PINMUX + 4, 0x48888084);
	write_reg(PINMUX + 8, 0x20044048);
	write_reg(PINMUX + 12, 0x01421121);
	write_reg(PINMUX + 20, 0x88188122);
}

static void trace(void)
{
	restart();
	pins();
	write_reg(GATE, 0x1000);
	put(PWM1, 0x2033);
	put(PWM1 + 6, 0);
	put(PWM1 + 8, 0);
	put(PWM1 + 14, 0);
	put(PWM1 + 22, 0x21);
	put(PWM1 + 24, 0x201);
	put(PWM1, 0x2030);
	put(PWM1 + 18, 0);
	put(PWM1 + 20, 0);
	put(PWM1 + 10, 0x270f);
	for (unsigned offset = 0; offset <= 4; offset += 4) {
		put(CAP0 + offset, 0);
		put(CAP1 + offset, 0);
	}
	put(CAP0 + 0x2a, 0x690);
	put(CAP1 + 0x2a, 0x690);
	put(CAP1 + 12, 0);
	put(CAP0 + 12, 0);
	put(CAP0 + 8, 0x270f);
	put(CAP1 + 8, 0x270f);
	put(PWM0 + 24, 0x102);
	put(PWM0 + 6, 0);
	put(PWM0 + 8, 0);
	put(PWM0 + 14, 0);
	put(PWM0, 0xc030);
	write_reg(GATE, 0x1000);
	write_reg(CAP2, 0);
	write_reg(CAP2 + 4, 0);
	put(CAP2 + 0x2a, 0x690);
	write_reg(CAP2 + 12, 0x8f1);
	write_reg(CAP2 + 8, 0x11e2);
	board_tick(board, 300000);
	check_sample(PWM1, 1, 20000, 20000);
	check_sample(PWM1, 2, 20000, 20000);
	check_sample(PWM0, 1, 0, 0);
	check_sample(PWM0, 2, 2, 0);
	check_sample(CAP0, 1, 20000, 20000);
	check_sample(CAP1, 1, 20000, 20000);
	check_sample(CAP2, 1, 9158, 4580);
	TEST_CHECK(high(CAP2, 1, 0, 300000) == 32 * 4580 + 300000 - 32 * 9158 - 4578);
	put(PWM1 + 20, 0);
	put(CAP0 + 12, 0);
	board_tick(board, 900000000);
	TEST_CHECK(high(PWM1, 2, 300000, clock_now) == clock_now - 300000);
	TEST_CHECK(high(CAP0, 1, 300000, clock_now) == clock_now - 300000);
	TEST_CHECK(!interrupts[65] && !interrupts[69] && !interrupts[71]);
}

static void apwm(void)
{
	restart();
	pins();
	watch(CAP0, changed);
	put(CAP0 + 0x2a, 0x210);
	write_reg(CAP0 + 8, 9);
	write_reg(CAP0 + 12, 3);
	TEST_CHECK(read_reg(CAP0 + 16) == 9 && read_reg(CAP0 + 20) == 3);
	board_tick(board, 7);
	TEST_CHECK(high(CAP0, 1, 0, 7) == 6);
	write_reg(CAP0 + 20, 7);
	write_reg(CAP0 + 16, 11);
	unsigned previous = changes;
	board_tick(board, 17);
	TEST_CHECK(changes == previous && read_reg(CAP0 + 12) == 3);
	board_tick(board, 35);
	TEST_CHECK(changes == previous + 1 && change_time == 18);
	TEST_CHECK(last.high_clocks == 14 && last.period_clocks == 24);
	TEST_CHECK(high(CAP0, 1, 0, 35) == 20);
	write_reg(CAP0 + 12, 9);
	TEST_CHECK(read_reg(CAP0 + 20) == 9 && change_time == 35);
	board_tick(board, 48);
	TEST_CHECK(high(CAP0, 1, 35, 48) == 4);
	put(CAP0 + 0x2a, 0x200);
	board_tick(board, 55);
	TEST_CHECK(read_reg(CAP0) == 2 && high(CAP0, 1, 48, 55) == 7);
	check_sample(CAP0, 1, 0, 0);
	write_reg(PINMUX + 8, 0);
	board_tick(board, 63);
	TEST_CHECK(high(CAP0, 1, 55, 63) == 0);
	pins();
	put(CAP0 + 0x2a, 0x610);
	write_reg(CAP0 + 12, 0);
	check_sample(CAP0, 1, 24, 24);
	write_reg(CAP0 + 12, 12);
	check_sample(CAP0, 1, 24, 0);
	write_reg(CAP0 + 12, UINT32_MAX);
	check_sample(CAP0, 1, 24, 0);
	write_reg(CAP0 + 8, UINT32_MAX);
	check_sample(CAP0, 1, 1ULL << 33, 2);
	watch(CAP0, NULL);
}

static void shadow(void)
{
	restart();
	pins();
	watch(PWM1, changed);
	put(PWM1 + 10, 9);
	put(PWM1 + 18, 3);
	put(PWM1 + 22, 0x12);
	put(PWM1, 0x30);
	board_tick(board, 7);
	TEST_CHECK(!changes && get(PWM1 + 8) == 0);
	write_reg(GATE, 0x1000);
	board_tick(board, 14);
	check_sample(PWM1, 1, 20, 6);
	TEST_CHECK(high(PWM1, 1, 0, 14) == 5);
	put(PWM1 + 18, 6);
	TEST_CHECK(get(PWM1 + 14) & 0x100);
	unsigned previous = changes;
	board_tick(board, 29);
	TEST_CHECK(changes == previous + 1 && change_time == 29);
	TEST_CHECK(!(get(PWM1 + 14) & 0x100));
	check_sample(PWM1, 1, 20, 12);
	board_tick(board, 33);
	put(PWM1 + 14, 0x10);
	put(PWM1 + 18, 4);
	TEST_CHECK(change_time == 33 && last.high_clocks == 8);
	board_tick(board, 40);
	TEST_CHECK(high(PWM1, 1, 29, 40) == 8);
	write_reg(GATE, 0);
	board_tick(board, 100);
	TEST_CHECK(get(PWM1 + 8) == 5);
	check_sample(PWM1, 1, 0, 0);
	write_reg(GATE, 0x1000);
	put(PWM1 + 6, 3);
	put(PWM1, 0x44);
	board_tick(board, 102);
	TEST_CHECK(get(PWM1 + 8) == 3 && !(get(PWM1) & 0x40));
	put(PWM1, 3);
	board_tick(board, 200);
	TEST_CHECK(get(PWM1 + 8) == 3);
	watch(PWM1, NULL);
}

static void load_points(void)
{
	restart();
	pins();
	put(PWM1 + 10, 5);
	put(PWM1 + 14, 0x50);
	put(PWM1 + 18, 2);
	put(PWM1 + 20, 1);
	put(PWM1 + 22, 0x12);
	put(PWM1 + 24, 0x102);
	put(PWM1, 0);
	write_reg(GATE, 0x1000);
	board_tick(board, 5);
	watch(PWM1, changed);
	put(PWM1 + 14, 0x0d);
	put(PWM1 + 18, 4);
	put(PWM1 + 20, 3);
	put(PWM1 + 10, 7);
	board_tick(board, 12);
	TEST_CHECK(changes == 1 && change_time == 12);
	check_sample(PWM1, 1, 12, 8);
	check_sample(PWM1, 2, 12, 2);
	TEST_CHECK((get(PWM1 + 14) & 0x300) == 0x200);
	board_tick(board, 14);
	TEST_CHECK(changes == 2 && change_time == 14);
	check_sample(PWM1, 1, 16, 8);
	put(PWM1 + 14, 0x09);
	board_tick(board, 28);
	check_sample(PWM1, 2, 16, 6);
	put(PWM1 + 0x1a, 0xc0);
	put(PWM1 + 0x1c, 2);
	board_tick(board, 30);
	check_sample(PWM1, 1, 16, 16);
	put(PWM1 + 0x1c, 0);
	board_tick(board, 32);
	check_sample(PWM1, 1, 16, 8);
	watch(PWM1, NULL);
}

static void apwm_reference(void)
{
	for (unsigned period = 0; period < 17; period++) {
		for (unsigned compare = 0; compare <= period + 2; compare++) {
			for (unsigned inverted = 0; inverted < 2; inverted++) {
				restart();
				pins();
				write_reg(CAP2 + 8, period);
				write_reg(CAP2 + 12, compare);
				put(CAP2 + 0x2a, 0x210 | (inverted << 10));
				uint64 total = 0;
				for (unsigned t = 0; t < 147; t++) {
					unsigned counter = (t / 2) % (period + 1);
					unsigned level = (counter < compare) ^ inverted;
					clock_now = t + 1;
					TEST_CHECK(high(CAP2, 1, t, t + 1) == level);
					total += level;
				}
				TEST_CHECK(high(CAP2, 1, 0, clock_now) == total);
			}
		}
	}
}

static void toggle_and_gating(void)
{
	restart();
	put(PWM0 + 10, 3);
	put(PWM0 + 22, 3);
	put(PWM0, 0);
	write_reg(GATE, 0x1000);
	board_tick(board, 12);
	check_sample(PWM0, 1, 0, 0);
	TEST_CHECK(high(PWM0, 1, 0, clock_now) == 0);
	write_reg(PINMUX + 12, 2);
	check_sample(PWM0, 1, 16, 8);
	board_tick(board, 300012);
	TEST_CHECK(high(PWM0, 1, 12, clock_now) == 150000);
	write_reg(PINMUX + 12, 1);
	board_tick(board, 300100);
	TEST_CHECK(high(PWM0, 1, 12, clock_now) == 150000);
	uint64 result;
	const AthrillDevicePwmProviderOps *ops = provider(PWM0);
	TEST_CHECK(ops->high_time(window(PWM0)->instance, 1, 4, 3, &result) == -1);
	TEST_CHECK(ops->high_time(window(PWM0)->instance, 1, 0, clock_now + 1, &result) == -1);
	TEST_CHECK(ops->high_time(window(PWM0)->instance, 3, 0, clock_now, &result) == -1);
}

static void reference(unsigned direction, unsigned period, unsigned compare, unsigned divider)
{
	restart();
	pins();
	put(PWM1 + 10, period);
	put(PWM1 + 18, compare);
	put(PWM1 + 20, compare);
	put(PWM1 + 22, direction == 0 ? 0x12 : direction == 1 ? 0x48 : 0x61);
	put(PWM1 + 24, direction == 0 ? 0x201 : direction == 1 ? 0x804 : 0x902);
	put(PWM1, direction | divider);
	write_reg(GATE, 0x1000);
	unsigned fast = (divider >> 7) & 7;
	unsigned step = 2 * (fast ? 2 * fast : 1) * (1U << (divider >> 10));
	unsigned length = direction == 2 ? 2 * period : period + 1;
	unsigned counter = direction == 1 ? period : 0;
	std_bool down = direction == 1;
	unsigned high_a = 0, high_b = 0;
	unsigned total = step * (length * 3 + 2) + 1;
	for (unsigned t = 0; t < total; t++) {
		if (t && !(t % step)) {
			if (t > step) {
				if (direction == 0) {
					counter = counter == period ? 0 : counter + 1;
				} else if (direction == 1) {
					counter = counter == 0 ? period : counter - 1;
				} else {
					counter = down ? counter - 1 : counter + 1;
					if (!counter || counter == period) {
						down = counter == period;
					}
				}
			}
			if (direction == 0) {
				high_a = counter < compare;
			} else if (direction == 1) {
				high_a = counter > compare;
			} else {
				high_a = down ? counter > compare : counter >= compare;
				if (!compare) {
					high_a = 1;
				}
			}
			high_b = !high_a;
		}
		clock_now = t + 1;
		if (high(PWM1, 1, t, t + 1) != high_a) {
			fprintf(stderr, "direction %u period %u compare %u step %u clock %u counter %u\n",
				direction, period, compare, step, t, counter);
			TEST_CHECK(0);
		}
		TEST_CHECK(high(PWM1, 2, t, t + 1) == high_b);
		if (t >= step && !(t % step)) {
			TEST_CHECK(get(PWM1 + 8) == counter);
		}
	}
}

static void interrupts_and_storage(void)
{
	restart();
	pins();
	put(CAP0 + 0x2a, 0x210);
	write_reg(CAP0 + 8, 9);
	write_reg(CAP0 + 12, 3);
	put(CAP0 + 0x2c, 0x80);
	board_tick(board, 5);
	TEST_CHECK(!interrupts[69]);
	board_tick(board, 6);
	TEST_CHECK(interrupts[69] == 1 && get(CAP0 + 0x2e) == 0x81);
	put(CAP0 + 0x30, 0x81);
	board_tick(board, 26);
	TEST_CHECK(interrupts[69] == 2);
	put(PWM1 + 10, 4);
	put(PWM1 + 0x32, 9);
	put(PWM1 + 0x34, 2);
	put(PWM1, 0);
	write_reg(GATE, 0x1000);
	board_tick(board, 37);
	TEST_CHECK(!interrupts[65]);
	board_tick(board, 38);
	TEST_CHECK(interrupts[65] == 1 && get(PWM1 + 0x36) == 1);
	put(PWM1 + 0x38, 1);
	TEST_CHECK(!get(PWM1 + 0x36));
	put(PWM1 + 0x1040, 3);
	TEST_CHECK(get(PWM1 + 0x1040) == 3);
	put(PWM1 + 0x3c, 1);
	TEST_CHECK(get(PWM1 + 0x3c) == 1);
}

static void bounded_history(void)
{
	restart();
	pins();
	put(CAP0 + 0x2a, 0x210);
	write_reg(CAP0 + 8, 9);
	Am1808Pwm *p = window(CAP0)->instance;
	const unsigned changes = 10000000;
	for (unsigned i = 0; i < changes; i++) {
		clock_now = 20ULL * i;
		write_reg(CAP0 + 12, i % 2 ? 10 : 0);
	}
	clock_now += 20;
	uint64 oldest = 20ULL * (changes - 1 - AM1808_PWM_HISTORY);
	uint64 result;
	TEST_CHECK(p->history_count == AM1808_PWM_HISTORY);
	TEST_CHECK(provider(CAP0)->high_time(p, 1, oldest - 1, clock_now, &result) == -1);
	TEST_CHECK(high(CAP0, 1, oldest, clock_now) == 20ULL * (AM1808_PWM_HISTORY / 2 + 1));
	TEST_CHECK(high(CAP0, 1, oldest, oldest + 20) == 20);
	TEST_CHECK(high(CAP0, 1, oldest + 20, oldest + 40) == 0);
	restart();
	TEST_CHECK(!p->history_count);
}

int main(void)
{
	board = build_board();
	trace();
	apwm();
	apwm_reference();
	shadow();
	load_points();
	toggle_and_gating();
	interrupts_and_storage();
	bounded_history();
	const unsigned dividers[] = { 0, 0x80, 0x180, 0x400, 0x900 };
	for (unsigned i = 0; i < sizeof(dividers) / sizeof(dividers[0]); i++) {
		for (unsigned direction = 0; direction < 3; direction++) {
			for (unsigned period = 1; period < 12; period++) {
				for (unsigned compare = 0; compare <= period + 1; compare++) {
					reference(direction, period, compare, dividers[i]);
				}
			}
		}
	}
	athrill_device_destroy(board);
	return 0;
}
