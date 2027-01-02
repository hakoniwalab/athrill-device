/* SPDX-License-Identifier: MIT */
/* docs/design/state/nxp-flexio.md, whose numbers stand here. */
#include "models.h"
#include "state_image.h"

enum { BASE = 0x401ac000, CLOCK = 108, IRQ = 90 };
enum {
	CTRL = 0x08, SHIFTSTAT = 0x10, TIMSTAT = 0x18, SHIFTSIEN = 0x20, SHIFTEIEN = 0x24, TIMIEN = 0x28,
	SHIFTCTL = 0x80, SHIFTCFG = 0x100, SHIFTBUF = 0x200, TIMCTL = 0x400, TIMCFG = 0x480, TIMCMP = 0x500
};
enum { COMPARE = 0x2f1d, WORD = 24 * 320 };	/* 30 clocks of the part for half a bit: 320 of the target for a bit */

typedef struct {
	uint32 channel;
	uint64 time, period, high;
	std_bool enabled;
} Pulse;

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	uint64 now, size;
	uint32 clock, calls, ticks, count;
	std_bool irq, handling, no_interrupt;
	Pulse pulses[256];
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_nxp_flexio_model;

static sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = BASE;
	*size = ((World *)context)->size;
	return n ? -1 : 0;
}

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = ((World *)context)->clock;
	return strcmp(name, "clock-frequency") || index || !*value ? -1 : 0;
}

static sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	line->value = IRQ;
	return name || n || ((World *)context)->no_interrupt ? -1 : 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = context;
	TEST_CHECK(line.value == IRQ);
	w->irq = high;
	w->calls++;
	return 0;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == IRQ);
	return ((World *)context)->handling;
}

static void wake(void *context) { ((World *)context)->ticks++; }
static uint64 now(void *context) { return ((World *)context)->now; }
static uint64 frequency(void *context) { (void)context; return 576; }

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
};
static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake
};

static void heard(void *listener, uint32 channel, uint64 time, uint64 periods, const AthrillDevicePwmSample *sample)
{
	World *w = listener;
	TEST_CHECK(periods == 1U && w->count < 256U);
	w->pulses[w->count++] = (Pulse){channel, time, sample->period_clocks, sample->high_clocks, sample->enabled};
}

static void start(World *w)
{
	static const AthrillDeviceNodeOps ops = {.get_reg = region, .get_u32 = number};
	*w = (World){.size = 0x7a0, .clock = CLOCK};
	w->node = (AthrillDeviceNode){.ops = &ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect));
	TEST_CHECK(!model->reset(w->instance));
	for (uint32 pin = 0; pin < 16U; pin++) {
		TEST_CHECK(!model->pwm->watch(w->instance, pin, heard, w));
	}
}

static void stop(World *w) { model->destroy(w->instance); }

static sint32 put(World *w, uint32 offset, uint32 value) { return model->mmio->write(w->instance, BASE + offset, 4, value); }

static uint32 get(World *w, uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, BASE + offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static uint64 tick(World *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, w->now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

/* As PX4's DShot driver sets a unit. */
static void set_up(World *w, uint32 n, uint32 pin)
{
	TEST_CHECK(!put(w, SHIFTCTL + 4U * n, 0) && !put(w, SHIFTCFG + 4U * n, 0x20));
	TEST_CHECK(!put(w, SHIFTCTL + 4U * n, n << 24 | 0x00030002U | pin << 8));
	TEST_CHECK(!put(w, TIMCFG + 4U * n, 0x2200) && !put(w, TIMCMP + 4U * n, COMPARE));
	TEST_CHECK(!put(w, TIMCTL + 4U * n, (4U * n + 1U) << 24 | 0x00c00001U));
}

static void check_pulse(const World *w, uint32 at, uint32 channel, uint64 time, uint64 period, uint64 high)
{
	const Pulse *p = &w->pulses[at];
	TEST_CHECK(at < w->count && p->channel == channel && p->time == time && p->period == period && p->high == high);
	TEST_CHECK(p->enabled == (period != 0U));
}

/* Three bits of the shifter for each bit of DShot, the first in the lowest. */
static uint32 dshot(uint32 bits)
{
	uint32 word = 0;
	for (uint32 n = 0; n < 8U; n++) {
		word |= (bits >> (7U - n) & 1U ? 3U : 1U) << (3U * n);
	}
	return word;
}

static void registers(void)
{
	World w;
	uint64 value;
	start(&w);
	TEST_CHECK(get(&w, 0) == 0x01010001U && get(&w, 4) == 0x02100808U);
	static const struct { uint32 at, keep; } kept[] = {
		{CTRL, 0xc0000005U}, {SHIFTSIEN, 0xff}, {SHIFTEIEN, 0xff}, {TIMIEN, 0xff}
	};
	for (uint32 n = 0; n < 4U; n++) {
		TEST_CHECK(!put(&w, kept[n].at, UINT32_MAX & ~2U) && get(&w, kept[n].at) == (kept[n].keep & ~2U));
		TEST_CHECK(!put(&w, kept[n].at, 0) && get(&w, kept[n].at) == 0U);
	}
	TEST_CHECK(model->mmio->read(w.instance, BASE + CTRL, 2, &value) && model->mmio->write(w.instance, BASE + CTRL, 1, 1));
	TEST_CHECK(model->mmio->read(w.instance, BASE + CTRL + 2U, 4, &value) && model->mmio->read(w.instance, BASE - 4U, 4, &value));
	TEST_CHECK(model->mmio->read(w.instance, BASE + 0x4000U, 4, &value));
	static const uint32 none[] = {0x0c, 0x280, 0x300, 0x380, 0x680, 0x700, 0x780, 0x2c, 0xa0};
	for (uint32 n = 0; n < sizeof(none) / sizeof(none[0]); n++) {
		TEST_CHECK(model->mmio->read(w.instance, BASE + none[n], 4, &value) && put(&w, none[n], 1));
	}
	TEST_CHECK(!put(&w, 0x30, 0) && put(&w, 0x30, 1) && !put(&w, 0x40, 0) && put(&w, 0x40, 1) && get(&w, 0x30) == 0U);
	stop(&w);
}

/* C01: every setting but that of a transmitter is refused, and changes nothing. */
static void settings(void)
{
	World w;
	static const struct { uint32 at, good; } rows[] = {
		{SHIFTCTL, 0x03030602U}, {SHIFTCFG, 0x20}, {TIMCTL, 0x0dc00001U}, {TIMCFG, 0x2200}, {TIMCMP, COMPARE}
	};
	start(&w);
	set_up(&w, 3, 6);
	for (uint32 r = 0; r < 5U; r++) {
		uint32 at = rows[r].at + 12U;
		for (uint32 b = 0; b < 32U; b++) {
			uint32 value = rows[r].good ^ 1U << b;
			std_bool pin = (r == 0U && b >= 8U && b <= 11U) || (r == 2U && b >= 7U && b <= 12U);
			std_bool time = r == 4U && b <= 15U && b != 8U && !((value >> 8) + 1U > 64U);
			std_bool off = r == 2U && b == 0U;
			TEST_CHECK(get(&w, at) == rows[r].good);
			TEST_CHECK(!put(&w, at, value) == (pin || time || off));
			TEST_CHECK(get(&w, at) == (pin || time || off ? value : rows[r].good));
			TEST_CHECK(!put(&w, at, rows[r].good));
		}
	}
	TEST_CHECK(put(&w, SHIFTCTL + 12U, 0) && !put(&w, TIMCTL + 12U, 0) && !put(&w, SHIFTCTL + 12U, 0));
	stop(&w);
}

/* What is off keeps every bit that the table names, and refuses the others and what would switch it on. */
static void off(void)
{
	static const struct { uint32 at, keep, mode; } rows[] = {
		{SHIFTCTL, 0x07831f87U, 7}, {SHIFTCFG, 0x001f0133U, 0}, {SHIFTBUF, UINT32_MAX, 0},
		{TIMCTL, 0x3fc31f83U, 3}, {TIMCFG, 0x03377732U, 0}, {TIMCMP, 0xffff, 0}
	};
	World w;
	start(&w);
	for (uint32 r = 0; r < 6U; r++) {
		for (uint32 n = 0; n < 8U; n++) {
			uint32 at = rows[r].at + 4U * n, all = rows[r].keep & ~rows[r].mode;
			for (uint32 b = 0; b < 32U; b++) {
				TEST_CHECK(!put(&w, at, 1U << b) == ((all >> b & 1U) != 0U));
				TEST_CHECK(get(&w, at) == (all >> b & 1U ? 1U << b : 0U) && !put(&w, at, 0));
			}
			TEST_CHECK(!put(&w, at, all) && get(&w, at) == all);
		}
	}
	TEST_CHECK(get(&w, SHIFTSTAT) == 0U && !put(&w, CTRL, 2) && !put(&w, CTRL, 0));
	for (uint32 r = 0; r < 6U; r++) {
		for (uint32 n = 0; n < 8U; n++) {
			TEST_CHECK(get(&w, rows[r].at + 4U * n) == 0U);
		}
	}
	for (uint32 b = 0; b < 32U; b++) {			/* only bit 1 resets */
		TEST_CHECK(!put(&w, TIMCMP, 7) && !put(&w, CTRL, 1U << b) && get(&w, TIMCMP) == (b == 1U ? 0U : 7U));
		TEST_CHECK(!put(&w, CTRL, 0));
	}
	TEST_CHECK(get(&w, 0x14) == 0U && !put(&w, 0x14, 0xff) && get(&w, 0x14) == 0U);
	/* A01 holds also while SWRST is 1. Everything else is taken then, and has no effect. */
	TEST_CHECK(!put(&w, CTRL, 2) && put(&w, 0x2c, 0) && put(&w, 0xa0, 1) && put(&w, 0xc80, 0) && put(&w, 0x7a0, 0));
	TEST_CHECK(model->mmio->write(w.instance, BASE + (1ULL << 32) + TIMCMP, 4, 0) && model->mmio->write(w.instance, BASE - 4U, 4, 0));
	TEST_CHECK(!put(&w, SHIFTCTL, UINT32_MAX) && !put(&w, 0x30, 1) && !put(&w, SHIFTSIEN, 1) && get(&w, SHIFTSIEN) == 0U);
	stop(&w);
}

/* The limits of C01, and the flag of a shifter that is switched or only gets another pin. */
static void limits(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 3);
	TEST_CHECK(get(&w, SHIFTSTAT) == 1U);
	TEST_CHECK(put(&w, SHIFTCTL, 0x00030002U | 16U << 8) && !put(&w, SHIFTCTL, 0x00030002U | 15U << 8));
	TEST_CHECK(!put(&w, TIMCMP, 0x3f1d) && put(&w, TIMCMP, 0x411d) && put(&w, TIMCMP, 0x431d) && put(&w, TIMCMP, 0x3e1d));
	TEST_CHECK(!put(&w, SHIFTBUF, 1) && get(&w, SHIFTSTAT) == 0U);
	TEST_CHECK(!put(&w, SHIFTCTL, 0x00030002U) && get(&w, SHIFTSTAT) == 0U);
	TEST_CHECK(!put(&w, TIMCTL, 0) && !put(&w, SHIFTCTL, 0) && get(&w, SHIFTSTAT) == 0U);
	for (uint32 n = 0; n < 4U; n++) {
		set_up(&w, n, 3);
	}
	TEST_CHECK(get(&w, SHIFTSTAT) == 15U && !put(&w, TIMCTL, 0) && !put(&w, SHIFTCTL, 0) && get(&w, SHIFTSTAT) == 14U);
	TEST_CHECK(!put(&w, SHIFTSTAT, 2) && get(&w, SHIFTSTAT) == 12U);
	stop(&w);
}

/* W03: a flag of SHIFTSTAT that is cleared sends the buffer again. The others stay. Nobody ticks. */
static void again(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 0);
	set_up(&w, 1, 1);
	set_up(&w, 2, 2);
	TEST_CHECK(!put(&w, TIMCTL + 4U, 0) && !put(&w, TIMCTL + 8U, 0) && !put(&w, SHIFTBUF + 4U, 1) && !put(&w, SHIFTBUF + 8U, 1));
	TEST_CHECK(!put(&w, CTRL, 1) && !put(&w, TIMIEN, 1) && !put(&w, SHIFTBUF, 1) && get(&w, SHIFTSTAT) == 1U);
	w.now = WORD;
	TEST_CHECK(get(&w, CTRL) == 1U && w.irq && w.calls == 1U && w.count == 2U);	/* A02: a read tells it */
	TEST_CHECK(!put(&w, TIMSTAT, 1) && !w.irq && w.calls == 2U);
	TEST_CHECK(!put(&w, SHIFTSTAT, 6) && get(&w, SHIFTSTAT) == 1U && w.count == 2U);
	TEST_CHECK(!put(&w, SHIFTSTAT, 1) && get(&w, SHIFTSTAT) == 1U);
	w.now = 2 * WORD;
	TEST_CHECK(!put(&w, TIMSTAT, 1) && w.calls == 4U && !w.irq && w.count == 4U);	/* so does a write, before it clears */
	check_pulse(&w, 2, 0, WORD, WORD, 320);
	check_pulse(&w, 3, 0, 2 * WORD, 0, 0);
	stop(&w);
}

/* After a pulse that was high to the end, the next one is another. Units that end together are told by their number. */
static void after(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 9);
	set_up(&w, 1, 8);
	TEST_CHECK(!put(&w, CTRL, 1) && !put(&w, SHIFTBUF + 4U, 1U << 23) && !put(&w, SHIFTBUF, 1U << 23));
	w.now = WORD;
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && w.count == 4U);
	check_pulse(&w, 0, 9, WORD - 320, 320, 320);
	check_pulse(&w, 2, 8, WORD - 320, 320, 320);
	w.now += 50;
	TEST_CHECK(!put(&w, SHIFTBUF, 5) && !put(&w, SHIFTBUF + 4U, 1));
	w.now += 640;				/* where bit 2 would begin: it has not */
	TEST_CHECK(!put(&w, CTRL, 0) && w.count == 8U);
	check_pulse(&w, 4, 9, WORD + 50, 640, 320);
	check_pulse(&w, 5, 9, WORD + 690, 0, 0);
	check_pulse(&w, 6, 8, WORD + 50, 640, 320);
	check_pulse(&w, 7, 8, WORD + 690, 0, 0);
	stop(&w);
}

/* More bits than clocks of the target: those of no length count too, and the last one leaves the pin low. */
static void short_bits(void)
{
	World w = {.size = 0x7a0, .clock = 5760};		/* a bit is a fifth of a clock */
	static const AthrillDeviceNodeOps ops = {.get_reg = region, .get_u32 = number};
	w.node = (AthrillDeviceNode){.ops = &ops, .context = &w};
	AthrillDeviceCreateArgs create = {&target, &w, &w.node};
	AthrillDeviceConnectArgs connect = {&resources, &w};
	TEST_CHECK(!model->create(&create, &w.instance) && !model->connect(w.instance, &connect) && !model->reset(w.instance));
	TEST_CHECK(!model->pwm->watch(w.instance, 0, heard, &w));
	set_up(&w, 0, 0);
	TEST_CHECK(!put(&w, TIMCTL, 0) && !put(&w, TIMCMP, 0x0700) && !put(&w, TIMCTL, 0x01c00001U) && !put(&w, CTRL, 1));
	TEST_CHECK(!put(&w, SHIFTBUF, 5) && tick(&w) == 1U);		/* bits at 0, 0.2, 0.4 and 0.6, over at 0.8 */
	w.now = 1;
	(void)tick(&w);
	TEST_CHECK(w.count == 3U);
	check_pulse(&w, 0, 0, 0, 1, 1);
	TEST_CHECK(w.pulses[1].time == 1U && w.pulses[1].enabled && !w.pulses[1].period && !w.pulses[1].high);
	check_pulse(&w, 2, 0, 1, 0, 0);
	stop(&w);
}

static void reset_outside(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 0);
	TEST_CHECK(!put(&w, CTRL, 0xc0000005U) && !put(&w, SHIFTSIEN, 1) && w.irq);
	TEST_CHECK(!model->reset(w.instance) && !w.irq && get(&w, CTRL) == 0U);
	AthrillDeviceConnectArgs connect = {&resources, &w};
	w.no_interrupt = TRUE;
	TEST_CHECK(model->connect(w.instance, &connect));
	stop(&w);
}

/* A frame as PX4 sends it: two words, the second from the handler of the first. */
static void frame(void)
{
	World w;
	start(&w);
	for (uint32 n = 0; n < 8U; n++) {
		set_up(&w, n, 15U - n);
	}
	TEST_CHECK(get(&w, SHIFTSTAT) == 0xffU && !w.irq);
	w.now = 1000;
	TEST_CHECK(!put(&w, SHIFTBUF + 8U, dshot(0xa5)) && get(&w, SHIFTSTAT) == 0xfbU);	/* not enabled: it waits */
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!put(&w, CTRL, 1) && get(&w, SHIFTSTAT) == 0xffU && w.ticks == 1U);
	TEST_CHECK(tick(&w) == WORD);
	TEST_CHECK(!put(&w, SHIFTSIEN, 4) && w.irq && w.calls == 1U && w.ticks == 2U);
	TEST_CHECK(tick(&w) == 1U && w.calls == 2U);		/* I01: raised again while nobody handles it */
	w.handling = TRUE;
	TEST_CHECK(tick(&w) == 1U && w.calls == 2U);
	w.now = 2000;
	TEST_CHECK(!put(&w, SHIFTBUF + 8U, dshot(0x3c)) && !w.irq && w.calls == 3U && get(&w, SHIFTSTAT) == 0xfbU);
	w.handling = FALSE;
	TEST_CHECK(tick(&w) == 1000U + WORD - 2000U && !w.count);
	w.now = 1000 + WORD;
	TEST_CHECK(tick(&w) == 1U && get(&w, TIMSTAT) == 4U && get(&w, SHIFTSTAT) == 0xffU && w.irq);
	TEST_CHECK(!put(&w, SHIFTSIEN, 0) && !w.irq && !put(&w, TIMIEN, 4) && w.irq);
	TEST_CHECK(!put(&w, TIMSTAT, 0xfb) && w.irq && !put(&w, TIMSTAT, 4) && !w.irq);
	w.now = 1000 + 2 * WORD;
	TEST_CHECK(tick(&w) == 1U && get(&w, TIMSTAT) == 4U && w.irq && w.count == 17U);
	for (uint32 n = 0; n < 16U; n++) {
		check_pulse(&w, n, 13, 1000 + 960 * n, 960, (0xa53cU >> (15U - n) & 1U) ? 640 : 320);
	}
	check_pulse(&w, 16, 13, 1000 + 2 * WORD, 0, 0);
	stop(&w);
}

/* T02: a bit that is no whole number of clocks is rounded up, each from the beginning. */
static void rounding(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 0);
	TEST_CHECK(!put(&w, TIMCMP, 0x0300) && !put(&w, CTRL, 1));	/* two bits of 2 / 108 */
	w.now = 5;
	TEST_CHECK(!put(&w, SHIFTBUF, 1) && tick(&w) == 22U);		/* 21.3 */
	w.now = 27;
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && w.count == 2U);
	check_pulse(&w, 0, 0, 5, 22, 11);
	check_pulse(&w, 1, 0, 27, 0, 0);
	w.count = 0;
	w.clock = 0;
	TEST_CHECK(!put(&w, TIMCMP, 0x3fff) && !put(&w, SHIFTBUF, 1U << 31));	/* the longest word */
	w.now = 27 + 32 * 2731;			/* 2 * 256 / 108 * 576 is 2730.7 */
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && w.count == 2U);
	check_pulse(&w, 0, 0, 27 + 84651, 2731, 2731);		/* 31 * 2730.67 = 84650.67, 32 * = 87381.33 */
	stop(&w);
	start(&w);
	stop(&w);
	w = (World){.size = 0x7a0, .clock = 577};		/* a rest of 1 of 577 counts as a clock too */
	static const AthrillDeviceNodeOps ops = {.get_reg = region, .get_u32 = number};
	w.node = (AthrillDeviceNode){.ops = &ops, .context = &w};
	AthrillDeviceCreateArgs create = {&target, &w, &w.node};
	AthrillDeviceConnectArgs connect = {&resources, &w};
	TEST_CHECK(!model->create(&create, &w.instance) && !model->connect(w.instance, &connect) && !model->reset(w.instance));
	set_up(&w, 0, 0);
	TEST_CHECK(!put(&w, TIMCTL, 0) && !put(&w, TIMCMP, 0x3f8f) && !put(&w, TIMCTL, 0x01c00001U) && !put(&w, CTRL, 1));
	for (uint32 pin = 0; pin < 16U; pin++) {
		TEST_CHECK(!model->pwm->watch(w.instance, pin, heard, &w));
	}
	TEST_CHECK(!put(&w, SHIFTBUF, 5) && tick(&w) == 9201U);		/* 32 * 288 * 576 / 577 = 9200.03 */
	w.now = 9201;
	(void)tick(&w);
	check_pulse(&w, 0, 0, 0, 576, 288);		/* bit 2 begins at 575.002, bit 1 at 287.5 */
	stop(&w);
}

/* N02: a word is cut by FLEXEN, SWRST, a reset and the timer, and by nothing else. */
static void cuts(void)
{
	for (uint32 way = 0; way < 6U; way++) {
		World w;
		start(&w);
		set_up(&w, 1, 7);
		set_up(&w, 2, 9);
		TEST_CHECK(!put(&w, CTRL, 1) && !put(&w, SHIFTSIEN, 2) && w.irq && !put(&w, SHIFTBUF + 4U, dshot(0)));
		w.now = 1000;
		TEST_CHECK(way != 0U || !put(&w, CTRL, 0));
		TEST_CHECK(way != 1U || !put(&w, CTRL, 3));
		TEST_CHECK(way != 2U || !model->reset(w.instance));
		TEST_CHECK(way != 3U || !put(&w, TIMCTL + 4U, 0));
		TEST_CHECK(way != 4U || put(&w, TIMCMP + 4U, 0x2f1e));
		TEST_CHECK(way != 5U || (!put(&w, CTRL, 5) && !put(&w, TIMCMP + 4U, COMPARE) && !put(&w, TIMCTL + 8U, 0)));
		if (way < 4U) {
			TEST_CHECK(w.count == 3U && get(&w, TIMSTAT) == 0U);
			check_pulse(&w, 0, 7, 0, 960, 320);
			check_pulse(&w, 1, 7, 960, 40, 40);
			check_pulse(&w, 2, 7, 1000, 0, 0);
		} else {
			TEST_CHECK(w.count == 0U && tick(&w) == 1U);
		}
		TEST_CHECK(get(&w, TIMCMP + 8U) == (way == 1U || way == 2U ? 0U : COMPARE));
		TEST_CHECK(w.irq == (way != 1U && way != 2U));
		if (way == 1U) {
			TEST_CHECK(get(&w, CTRL) == 3U && !put(&w, TIMCMP, 1) && get(&w, TIMCMP) == 0U && !put(&w, CTRL, 0));
			TEST_CHECK(!put(&w, TIMCMP, 1) && get(&w, TIMCMP) == 1U);
		}
		stop(&w);
	}
}

/* Two units at the same time end in the order of time, also when the tick is late. Nobody listens to one of them. */
static void two(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 4);
	set_up(&w, 7, 5);
	TEST_CHECK(!model->pwm->watch(w.instance, 4, NULL, NULL) && model->pwm->watch(w.instance, 16, heard, &w));
	TEST_CHECK(!put(&w, TIMCMP + 28U, 0x0f1d) && !put(&w, CTRL, 1) && !put(&w, SHIFTBUF, 1));
	w.now = 100;
	TEST_CHECK(!put(&w, SHIFTBUF + 28U, 0xff) && tick(&w) == 8U * 320U && !put(&w, SHIFTBUF + 28U, 0x01));
	w.now = 1000000;
	TEST_CHECK(get(&w, TIMSTAT) == 0x81U && w.count == 2U);
	check_pulse(&w, 0, 5, 100, 8U * 320U + 8U * 320U, 9U * 320U);	/* high over the end of the first word */
	check_pulse(&w, 1, 5, 100 + 16U * 320U, 0, 0);
	AthrillDevicePwmSample sample;
	TEST_CHECK(model->pwm->sample(w.instance, 5, &sample));
	stop(&w);
}

static void stops(void)
{
	static const AthrillDeviceNodeOps ops = {.get_reg = region, .get_u32 = number};
	for (uint32 way = 0; way < 2U; way++) {
		World w = {.size = way ? 0x7a0 : 0x79c, .clock = way ? 0 : CLOCK};
		w.node = (AthrillDeviceNode){.ops = &ops, .context = &w};
		AthrillDeviceCreateArgs create = {&target, &w, &w.node};
		TEST_CHECK(model->create(&create, &w.instance));
	}
}

static void run_out(World *w)
{
	for (uint32 n = 0; n < 40U; n++) {
		w->now += 517;
		(void)tick(w);
		if (n == 20U) {
			TEST_CHECK(!put(w, SHIFTBUF + 12U, dshot(0x0f)));
		}
	}
}

/* Each value by itself: what lies between the members has no value. */
static void same_pulse(const Pulse *a, const Pulse *b)
{
	TEST_CHECK(a->channel == b->channel && a->time == b->time && a->period == b->period && a->high == b->high);
	TEST_CHECK(a->enabled == b->enabled);
}

/* C02 B01: saved in the middle of a pulse, the copy goes on as the original. */
static void saved(void)
{
	World a, b;
	StateImage image = {0};
	start(&a);
	set_up(&a, 3, 2);
	set_up(&a, 5, 11);
	TEST_CHECK(!put(&a, CTRL, 1) && !put(&a, SHIFTSIEN, 8) && !put(&a, SHIFTBUF + 12U, 0x7));
	TEST_CHECK(!put(&a, SHIFTBUF + 12U, 0x9));	/* the pulse of the first word is not over */
	a.now = WORD + 300;
	(void)tick(&a);
	for (uint32 way = 0; way < 2U; way++) {
		if (way) {
			TEST_CHECK(!put(&a, SHIFTBUF + 12U, 1U << 23) && !put(&a, SHIFTBUF + 12U, 1));
			a.now += WORD;		/* the pin is still high */
			(void)tick(&a);
		}
		TEST_CHECK(state_image_pass(model, a.instance, &image, ATHRILL_STATE_SAVE));
		start(&b);
		b.now = a.now;
		b.irq = a.irq;
		TEST_CHECK(state_image_pass(model, b.instance, &image, ATHRILL_STATE_LOAD));
		b.calls = a.calls = a.count = b.count = b.ticks = a.ticks = 0U;
		run_out(&a);
		run_out(&b);
		TEST_CHECK(a.count > 1U && a.count == b.count);
		for (uint32 n = 0; n < a.count; n++) {
			same_pulse(&a.pulses[n], &b.pulses[n]);
		}
		TEST_CHECK(a.calls == b.calls && a.irq == b.irq && a.ticks == b.ticks && get(&a, TIMSTAT) == get(&b, TIMSTAT));
		stop(&b);
	}
	/* An idle part is loaded over one whose pin is high, for each unit. */
	for (uint32 n = 0; n < 8U; n++) {
		start(&b);
		set_up(&b, n, n);
		TEST_CHECK(state_image_pass(model, b.instance, &image, ATHRILL_STATE_SAVE) && !put(&b, CTRL, 1));
		TEST_CHECK(!put(&b, SHIFTBUF + 4U * n, 1U << 23) && !put(&b, SHIFTBUF + 4U * n, 1));
		b.now += WORD;
		(void)tick(&b);
		TEST_CHECK(state_image_pass(model, b.instance, &image, ATHRILL_STATE_LOAD));
		b.count = 0U;
		TEST_CHECK(!put(&b, CTRL, 1) && !put(&b, SHIFTBUF + 4U * n, 0));
		b.now += WORD;
		(void)tick(&b);
		TEST_CHECK(b.count == 0U);
		stop(&b);
	}
	stop(&a);
	TEST_CHECK(model->state->version == 1U && !strcmp(model->state->type, "nxp,imx-flexio"));
}

static void spoil(World *w, const char *name, uint32 n, uint64 value)
{
	StateImage image = {0};
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK));
	image.words[state_image_find(&image, name, n)] = value;
	TEST_CHECK(!state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK));
}

static void refused(void)
{
	World w;
	start(&w);
	set_up(&w, 0, 2);
	TEST_CHECK(!put(&w, CTRL, 1) && !put(&w, SHIFTBUF, 1) && !put(&w, SHIFTBUF, 1));
	w.now = WORD;
	(void)tick(&w);
	spoil(&w, "ctrl", 0, 0);
	spoil(&w, "ctrl", 0, 3);
	spoil(&w, "ctrl", 0, 9);
	static const char *const flags[] = {"shiftstat", "timstat", "shiftsien", "shifteien", "timien"};
	for (uint32 n = 0; n < 5U; n++) {
		spoil(&w, flags[n], 0, 0x100);
	}
	spoil(&w, "regs[at]", 0, 0x00030201);
	spoil(&w, "regs[at]", 3, 0);
	spoil(&w, "regs[at]", 6, 0x00030002);
	spoil(&w, "regs[at]", 11, 0x10000);
	spoil(&w, "begun", 0, 0);
	spoil(&w, "level", 0, 3);
	spoil(&w, "rise", 0, WORD);
	TEST_CHECK(!put(&w, SHIFTBUF, 1U << 23));
	w.now = 2 * WORD;
	(void)tick(&w);
	TEST_CHECK(!put(&w, SHIFTBUF, 1));
	w.now = 3 * WORD;
	(void)tick(&w);
	spoil(&w, "level", 0, 3);		/* high, and a word is on its way */
	stop(&w);
	AthrillDeviceCreateArgs create = {NULL, &w, &w.node};
	w.instance = NULL;
	TEST_CHECK(model->create(&create, &w.instance) && !w.instance);
}

int main(void)
{
	registers();
	settings();
	off();
	limits();
	again();
	after();
	short_bits();
	reset_outside();
	frame();
	rounding();
	cuts();
	two();
	stops();
	saved();
	refused();
	printf("nxp-flexio: all passed\n");
	return 0;
}
