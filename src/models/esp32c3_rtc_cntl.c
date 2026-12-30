/* RTC controller of the ESP32-C3 and the ESP32-S3. See docs/design/state/esp32c3-rtc-cntl.md
 * and esp32s3-rtc-cntl.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "esp32c3_clock.h"

#include <stdio.h>
#include <stdlib.h>

enum {
	OPTIONS, SLP_LO, SLP_HI, UPDATE, TIME0, STATE = 0x18 / 4,
	RESET_STATE = 0x38 / 4, ENA = 0x40 / 4, RAW, ST, CLR, WORDS = 0x200 / 4
};

#define MASK ((1ULL << 48) - 1U)
#define UNLOCK 0x50d83aa1U
#define BOOT (1U << 12)
#define ENABLE (1U << 31)
#define CPU_ENABLE (1U << 11)
#define CORE1_ENABLE (1U << 10)
#define CORE1_RESET (1U << 4)
#define ALARM_IRQ (1U << 10)
#define WDT_IRQ (1U << 3)

/* SVD reset values and stored bits, including the controller's own
 * cause, snapshots and raw interrupts. Other bits read zero. */
typedef struct {
	uint32 initial, mask;
} Register;

static const Register c3_registers[WORDS] = {
	[0x000 / 4] = {0x1c00a000U, 0x7ff3ffcfU}, /* OPTIONS0 */
	[0x004 / 4] = {0x00000000U, 0xffffffffU}, /* SLP_TIMER0 */
	[0x008 / 4] = {0x00000000U, 0x0000ffffU}, /* SLP_TIMER1 */
	[0x00c / 4] = {0x00000000U, 0x38000000U}, /* TIME_UPDATE */
	[0x010 / 4] = {0x00000000U, 0xffffffffU}, /* TIME_LOW0 */
	[0x014 / 4] = {0x00000000U, 0x0000ffffU}, /* TIME_HIGH0 */
	[0x018 / 4] = {0x00000000U, 0xe0400000U}, /* STATE0 */
	[0x01c / 4] = {0x28140403U, 0xffffffffU}, /* TIMER1 */
	[0x020 / 4] = {0x01000000U, 0xff000000U}, /* TIMER2 */
	[0x024 / 4] = {0x0a080a08U, 0xffffffffU}, /* TIMER3 */
	[0x028 / 4] = {0x10200a08U, 0xffffffffU}, /* TIMER4 */
	[0x02c / 4] = {0x00008000U, 0x0000ff00U}, /* TIMER5 */
	[0x030 / 4] = {0x0a080000U, 0xffff0000U}, /* TIMER6 */
	[0x034 / 4] = {0x00c40000U, 0xdfdc0000U}, /* ANA_CONF */
	[0x038 / 4] = {0x00003000U, 0x030c303fU}, /* RESET_STATE */
	[0x03c / 4] = {0x00060000U, 0xffff8000U}, /* WAKEUP_STATE */
	[0x040 / 4] = {0x00000000U, 0x0019860bU}, /* INT_ENA_RTC */
	[0x044 / 4] = {0x00000000U, 0x00000408U}, /* INT_RAW_RTC */
	[0x050 / 4] = {0x00000000U, 0xffffffffU}, /* STORE0 */
	[0x054 / 4] = {0x00000000U, 0xffffffffU}, /* STORE1 */
	[0x058 / 4] = {0x00000000U, 0xffffffffU}, /* STORE2 */
	[0x05c / 4] = {0x00000000U, 0xffffffffU}, /* STORE3 */
	[0x060 / 4] = {0x00066c80U, 0xc08fffffU}, /* EXT_XTL_CONF */
	[0x064 / 4] = {0x00000000U, 0x80000000U}, /* EXT_WAKEUP_CONF */
	[0x068 / 4] = {0x00000000U, 0xfffff000U}, /* SLP_REJECT_CONF */
	[0x06c / 4] = {0x00000000U, 0xe0000000U}, /* CPU_PERIOD_CONF */
	[0x070 / 4] = {0x11583218U, 0xfffff7feU}, /* CLK_CONF */
	[0x074 / 4] = {0x00400000U, 0xffc00000U}, /* SLOW_CLK_CONF */
	[0x078 / 4] = {0x0ab0be0aU, 0xfefffeffU}, /* SDIO_CONF */
	[0x07c / 4] = {0x00010800U, 0x03fffdffU}, /* BIAS_CONF */
	[0x080 / 4] = {0xa0000000U, 0xf03fc080U}, /* RTC_CNTL */
	[0x084 / 4] = {0x00000000U, 0x00200000U}, /* PWC */
	[0x088 / 4] = {0x00555010U, 0xf87ff81fU}, /* DIG_PWC */
	[0x08c / 4] = {0xaa805080U, 0xffc0f980U}, /* DIG_ISO */
	[0x090 / 4] = {0x00013214U, 0xffffffffU}, /* WDTCONFIG0 */
	[0x094 / 4] = {0x00030d40U, 0xffffffffU}, /* WDTCONFIG1 */
	[0x098 / 4] = {0x00013880U, 0xffffffffU}, /* WDTCONFIG2 */
	[0x09c / 4] = {0x00000fffU, 0xffffffffU}, /* WDTCONFIG3 */
	[0x0a0 / 4] = {0x00000fffU, 0xffffffffU}, /* WDTCONFIG4 */
	[0x0a8 / 4] = {0x00000000U, 0xffffffffU}, /* WDTWPROTECT */
	[0x0ac / 4] = {0x04b00000U, 0xcffe0000U}, /* SWD_CONF */
	[0x0b0 / 4] = {0x00000000U, 0xffffffffU}, /* SWD_WPROTECT */
	[0x0b4 / 4] = {0x00000000U, 0xfff00000U}, /* SW_CPU_STALL */
	[0x0b8 / 4] = {0x00000000U, 0xffffffffU}, /* STORE4 */
	[0x0bc / 4] = {0x00000000U, 0xffffffffU}, /* STORE5 */
	[0x0c0 / 4] = {0x00000000U, 0xffffffffU}, /* STORE6 */
	[0x0c4 / 4] = {0x00000000U, 0xffffffffU}, /* STORE7 */
	[0x0d0 / 4] = {0x00000000U, 0x0000003fU}, /* PAD_HOLD */
	[0x0d4 / 4] = {0x00000000U, 0xffffffffU}, /* DIG_PAD_HOLD */
	[0x0d8 / 4] = {0x43ff0010U, 0x5ffffff0U}, /* BROWN_OUT */
	[0x0dc / 4] = {0x00000000U, 0xffffffffU}, /* TIME_LOW1 */
	[0x0e0 / 4] = {0x00000000U, 0x0000ffffU}, /* TIME_HIGH1 */
	[0x0e4 / 4] = {0x00000000U, 0xffffffffU}, /* XTAL32K_CLK_FACTOR */
	[0x0e8 / 4] = {0x0ff00000U, 0xffffffffU}, /* XTAL32K_CONF */
	[0x0ec / 4] = {0x00000000U, 0x00040000U}, /* USB_CONF */
	[0x0f4 / 4] = {0x00000000U, 0x00000001U}, /* OPTION1 */
	[0x0fc / 4] = {0x0000c800U, 0xffffff00U}, /* ULP_CP_TIMER_1 */
	[0x108 / 4] = {0xa0d00000U, 0xfffc0000U}, /* RETENTION_CTRL */
	[0x10c / 4] = {0x00000007U, 0x00000007U}, /* FIB_SEL */
	[0x110 / 4] = {0x00000000U, 0xffffffc0U}, /* GPIO_WAKEUP */
	[0x114 / 4] = {0x00000000U, 0xfffffffeU}, /* DBG_SEL */
	[0x118 / 4] = {0x00000000U, 0xfffffffcU}, /* DBG_MAP */
	[0x11c / 4] = {0x00000000U, 0xf8000000U}, /* SENSOR_CTRL */
	[0x120 / 4] = {0x00000000U, 0xf8000000U}, /* DBG_SAR_SEL */
	[0x124 / 4] = {0x00000000U, 0xfc000000U}, /* PG_CTRL */
	[0x1fc / 4] = {0x02007270U, 0x0fffffffU}, /* DATE */
};

static const Register s3_registers[WORDS] = {
	[0x000 / 4] = {0x1c00a000U, 0x7f83ffcfU}, /* OPTIONS0 */
	[0x004 / 4] = {0x00000000U, 0xffffffffU}, /* SLP_TIMER0 */
	[0x008 / 4] = {0x00000000U, 0x0000ffffU}, /* SLP_TIMER1 */
	[0x00c / 4] = {0x00000000U, 0x38000000U}, /* TIME_UPDATE */
	[0x010 / 4] = {0x00000000U, 0xffffffffU}, /* TIME_LOW0 */
	[0x014 / 4] = {0x00000000U, 0x0000ffffU}, /* TIME_HIGH0 */
	[0x018 / 4] = {0x00000000U, 0xe0400000U}, /* STATE0 */
	[0x01c / 4] = {0x28140403U, 0xffffffffU}, /* TIMER1 */
	[0x020 / 4] = {0x01080000U, 0xffff8000U}, /* TIMER2 */
	[0x024 / 4] = {0x14160a08U, 0xffffffffU}, /* TIMER3 */
	[0x028 / 4] = {0x10200a08U, 0xffffffffU}, /* TIMER4 */
	[0x02c / 4] = {0x00008000U, 0x0000ff00U}, /* TIMER5 */
	[0x030 / 4] = {0x10200a08U, 0xffffffffU}, /* TIMER6 */
	[0x034 / 4] = {0x00440000U, 0xdfdc0000U}, /* ANA_CONF */
	[0x038 / 4] = {0x00003000U, 0x030c3fffU}, /* RESET_STATE */
	[0x03c / 4] = {0x00060000U, 0xffff8000U}, /* WAKEUP_STATE */
	[0x040 / 4] = {0x00000000U, 0x001fffffU}, /* INT_ENA_RTC */
	[0x044 / 4] = {0x00000000U, 0x00000408U}, /* INT_RAW_RTC */
	[0x050 / 4] = {0x00000000U, 0xffffffffU}, /* STORE0 */
	[0x054 / 4] = {0x00000000U, 0xffffffffU}, /* STORE1 */
	[0x058 / 4] = {0x00000000U, 0xffffffffU}, /* STORE2 */
	[0x05c / 4] = {0x00000000U, 0xffffffffU}, /* STORE3 */
	[0x060 / 4] = {0x00066c80U, 0xc08fffffU}, /* EXT_XTL_CONF */
	[0x064 / 4] = {0x00000000U, 0xe0000000U}, /* EXT_WAKEUP_CONF */
	[0x068 / 4] = {0x00000000U, 0xfffff000U}, /* SLP_REJECT_CONF */
	[0x06c / 4] = {0x00000000U, 0xe0000000U}, /* CPU_PERIOD_CONF */
	[0x070 / 4] = {0x00000000U, 0xffc00000U}, /* SDIO_ACT_CONF */
	[0x074 / 4] = {0x1158321cU, 0xfffff7feU}, /* CLK_CONF */
	[0x078 / 4] = {0x00400000U, 0xffc00000U}, /* SLOW_CLK_CONF */
	[0x07c / 4] = {0x0ab0be0aU, 0xfefffeffU}, /* SDIO_CONF */
	[0x080 / 4] = {0x00010800U, 0x3ffffc00U}, /* BIAS_CONF */
	[0x084 / 4] = {0xa0000000U, 0xf03fc080U}, /* RTC */
	[0x088 / 4] = {0x00000925U, 0x003c0fffU}, /* PWC */
	[0x08c / 4] = {0x00000000U, 0x0fffffffU}, /* REGULATOR_DRV_CTRL */
	[0x090 / 4] = {0x00545010U, 0xf87e7818U}, /* DIG_PWC */
	[0x094 / 4] = {0xaa805080U, 0xffc0f980U}, /* DIG_ISO */
	[0x098 / 4] = {0x00013214U, 0xffffffffU}, /* WDTCONFIG0 */
	[0x09c / 4] = {0x00030d40U, 0xffffffffU}, /* WDTCONFIG1 */
	[0x0a0 / 4] = {0x00013880U, 0xffffffffU}, /* WDTCONFIG2 */
	[0x0a4 / 4] = {0x00000fffU, 0xffffffffU}, /* WDTCONFIG3 */
	[0x0a8 / 4] = {0x00000fffU, 0xffffffffU}, /* WDTCONFIG4 */
	[0x0b0 / 4] = {0x50d83aa1U, 0xffffffffU}, /* WDTWPROTECT */
	[0x0b4 / 4] = {0x04b00000U, 0xcffe0000U}, /* SWD_CONF */
	[0x0b8 / 4] = {0x8f1d312aU, 0xffffffffU}, /* SWD_WPROTECT */
	[0x0bc / 4] = {0x00000000U, 0xfff00000U}, /* SW_CPU_STALL */
	[0x0c0 / 4] = {0x00000000U, 0xffffffffU}, /* STORE4 */
	[0x0c4 / 4] = {0x00000000U, 0xffffffffU}, /* STORE5 */
	[0x0c8 / 4] = {0x00000000U, 0xffffffffU}, /* STORE6 */
	[0x0cc / 4] = {0x00000000U, 0xffffffffU}, /* STORE7 */
	[0x0d8 / 4] = {0x00000000U, 0x003fffffU}, /* PAD_HOLD */
	[0x0dc / 4] = {0x00000000U, 0xffffffffU}, /* DIG_PAD_HOLD */
	[0x0e0 / 4] = {0x00000000U, 0x003fffffU}, /* EXT_WAKEUP1 */
	[0x0e8 / 4] = {0x43ff0010U, 0x5ffffff0U}, /* BROWN_OUT */
	[0x0ec / 4] = {0x00000000U, 0xffffffffU}, /* TIME_LOW1 */
	[0x0f0 / 4] = {0x00000000U, 0x0000ffffU}, /* TIME_HIGH1 */
	[0x0f4 / 4] = {0x00000000U, 0xffffffffU}, /* XTAL32K_CLK_FACTOR */
	[0x0f8 / 4] = {0x0ff00000U, 0xffffffffU}, /* XTAL32K_CONF */
	[0x0fc / 4] = {0x00000000U, 0xa00007ffU}, /* ULP_CP_TIMER */
	[0x100 / 4] = {0x00100200U, 0xf03fffffU}, /* ULP_CP_CTRL */
	[0x104 / 4] = {0x008a0810U, 0x0bffffffU}, /* COCPU_CTRL */
	[0x108 / 4] = {0x10000100U, 0xffffffffU}, /* TOUCH_CTRL1 */
	[0x10c / 4] = {0x000840ccU, 0xfffffffcU}, /* TOUCH_CTRL2 */
	[0x110 / 4] = {0xf0000102U, 0xffffff07U}, /* TOUCH_SCAN_CTRL */
	[0x114 / 4] = {0x78000000U, 0xfc3fffffU}, /* TOUCH_SLP_THRES */
	[0x118 / 4] = {0x50000000U, 0xff000000U}, /* TOUCH_APPROACH */
	[0x11c / 4] = {0x96aa8800U, 0xffffff80U}, /* TOUCH_FILTER_CTRL */
	[0x120 / 4] = {0x00000000U, 0x001fffffU}, /* USB_CONF */
	[0x124 / 4] = {0x007fffffU, 0x007fffffU}, /* TOUCH_TIMEOUT_CTRL */
	[0x12c / 4] = {0x00000000U, 0x00000001U}, /* OPTION1 */
	[0x134 / 4] = {0x0000c800U, 0xffffff00U}, /* ULP_CP_TIMER_1 */
	[0x140 / 4] = {0x28340000U, 0xfffffc00U}, /* RETENTION_CTRL */
	[0x144 / 4] = {0x00000000U, 0xfc000000U}, /* PG_CTRL */
	[0x148 / 4] = {0x00000007U, 0x00000007U}, /* FIB_SEL */
	[0x14c / 4] = {0x00000000U, 0xfffffffcU}, /* TOUCH_DAC */
	[0x150 / 4] = {0x00000000U, 0xfffe0000U}, /* TOUCH_DAC1 */
	[0x154 / 4] = {0x00000000U, 0x80000000U}, /* COCPU_DISABLE */
	[0x1fc / 4] = {0x02101271U, 0x0fffffffU}, /* DATE */
};

typedef struct {
	const char *name;
	const Register *registers;
	uint32 causes;		/* a reset of the chip or the system: 1 for each core, at its place in RESET_STATE */
	/* Word indices for registers whose locations vary between chips. */
	unsigned clock, config, hold, feed, key, set, clear, time1;
	unsigned stall;		/* SW_CPU_STALL of a chip with two cores */
} Chip;

static const Chip c3 = {
	"esp32c3-rtc-cntl", c3_registers, 1U,
	0x70 / 4, 0x90 / 4, 0x94 / 4, 0xa4 / 4, 0xa8 / 4, 0x100 / 4, 0x104 / 4, 0xdc / 4
};
static const Chip s3 = {
	"esp32s3-rtc-cntl", s3_registers, 1U | (1U << 6),
	0x74 / 4, 0x98 / 4, 0x9c / 4, 0xac / 4, 0xb0 / 4, 0x138 / 4, 0x13c / 4, 0xec / 4, 0xbc / 4
};

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *machine;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size, rate;
	uint32 clocks[3];
	std_bool has_line, warned;
	AthrillDeviceIrqLine line;

	uint32 reg[WORDS];
	uint64 val, at, phase;
	std_bool alarm;
	uint32 stage;
	uint64 past;
	uint32 pending;
	std_bool irq, sleep_warned;
} Rtc;

enum { UNKNOWN, CPU, CORE, SYSTEM, CHIP };

static unsigned kind(uint32 cause)
{
	switch (cause) {
	case 0x0b: case 0x0c: case 0x0d: case 0x11:
		return CPU;
	case 0x03: case 0x05: case 0x07: case 0x08: case 0x09:
	case 0x14: case 0x15: case 0x16: case 0x17:
		return CORE;
	case 0x0f: case 0x10: case 0x12: case 0x13:
		return SYSTEM;
	case 0x01:
		return CHIP;
	default:
		return UNKNOWN;
	}
}

/* The cores that are reset: core 0, or all */
static void set_cause(Rtc *s, uint32 cause, uint32 cores)
{
	s->reg[RESET_STATE] = (s->reg[RESET_STATE] & ~(63U * cores)) | (cause * cores);
}

static sint32 request(void *instance, uint32 cause)
{
	Rtc *s = instance;
	const AthrillDeviceTargetOps *ops = s->ops;
	unsigned level = kind(cause);
	void (*reset_target)(void *, uint32) = NULL;

	if (!level) {
		return -1;
	}
	ops->end_batch(s->machine);
	if (level <= kind(s->pending)) {
		return 0;
	}
	if (level == CPU) {
		set_cause(s, cause, 1U);
		if (ops->abi_minor >= 38U &&
		    ops->struct_size >= offsetof(AthrillDeviceTargetOps, request_cpu_reset) +
		                        sizeof(ops->request_cpu_reset)) {
			reset_target = ops->request_cpu_reset;
		}
	} else if (ops->abi_minor >= 23U &&
	           ops->struct_size >= offsetof(AthrillDeviceTargetOps, request_system_reset) +
	                               sizeof(ops->request_system_reset)) {
		reset_target = ops->request_system_reset;
	}
	if (reset_target) {
		if (level != CPU) {
			s->pending = cause;
		}
		reset_target(s->machine, cause);
	} else if (!s->warned) {
		fprintf(stderr, "%s: target cannot reset (cause 0x%x)\n", s->chip->name, cause);
		s->warned = TRUE;
	}
	return 0;
}

#define HAS_HOOK(ops, minor, hook) \
	((ops)->abi_minor >= (minor) && \
	 (ops)->struct_size >= offsetof(AthrillDeviceTargetOps, hook) + sizeof((ops)->hook) && (ops)->hook)

static void request_core1(Rtc *s, uint32 cause)
{
	const AthrillDeviceTargetOps *ops = s->ops;

	ops->end_batch(s->machine);
	if (s->pending) {
		return;
	}
	set_cause(s, cause, 1U << 6);
	if (HAS_HOOK(ops, 41U, request_core_reset)) {
		ops->request_core_reset(s->machine, 1U, cause);
	} else if (!s->warned) {
		fprintf(stderr, "%s: target cannot reset core 1 (cause 0x%x)\n", s->chip->name, cause);
		s->warned = TRUE;
	}
}

/* One bit for each core that software holds */
static uint32 stalls(const Rtc *s)
{
	uint32 low = s->reg[OPTIONS];
	uint32 high = s->reg[s->chip->stall];

	if (!s->chip->stall) {
		return 0;
	}
	return ((low >> 2 & 3U) == 2U && high >> 26 == 0x21U ? 1U : 0U) |
	       ((low & 3U) == 2U && (high >> 20 & 63U) == 0x21U ? 2U : 0U);
}

static void tell_stalls(Rtc *s, uint32 changed)
{
	if (!HAS_HOOK(s->ops, 41U, set_core_stall)) {
		return;
	}
	for (uint32 core = 0; core < 2; core++) {
		if (changed >> core & 1U) {
			s->ops->set_core_stall(s->machine, core, (stalls(s) >> core & 1U) != 0);
		}
	}
}

static uint32 frequency(const Rtc *s)
{
	unsigned source = s->reg[s->chip->clock] >> 30;

	return source < 3 ? s->clocks[source] : 0;
}

/* Keep the fraction of a slow tick in units of 1/rate. Whole seconds
 * can wrap the counter many times. Only the low 48 bits enter val. */
static uint64 advance(Rtc *s, uint64 now)
{
	uint32 hz = frequency(s);
	uint64 elapsed = now >= s->at ? now - s->at : 0;
	uint64 seconds = elapsed / s->rate;
	uint64 rest;
	uint64 part = esp32c3_fraction(elapsed % s->rate, hz, s->rate, &rest);

	s->at = now;
	if (rest >= s->rate - s->phase) {
		s->phase = rest - (s->rate - s->phase);
		part++;
	} else {
		s->phase += rest;
	}
	s->val = (s->val + seconds * hz + part) & MASK;
	if (hz && seconds > (UINT64_MAX - part) / hz) {
		return UINT64_MAX;
	}
	return seconds * hz + part;
}

/* First clock with another k slow ticks, accounting for the current phase. */
static uint64 delay(const Rtc *s, uint64 k)
{
	uint32 hz = frequency(s);

	if (!hz || !k) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	uint64 seconds = (k - 1) / hz;
	uint32 tail = (k - 1) % hz;
	uint64 rest;
	uint64 extra = esp32c3_fraction(s->rate % hz, tail, hz, &rest);
	uint64 last = s->rate - s->phase;

	extra += (s->rate / hz) * tail + last / hz + (rest + last % hz + hz - 1) / hz;
	if (extra > UINT64_MAX - s->at || seconds > (UINT64_MAX - s->at - extra) / s->rate) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	return seconds * s->rate + extra;
}

static uint64 distance(const Rtc *s)
{
	uint64 threshold = ((uint64)s->reg[SLP_HI] << 32) | s->reg[SLP_LO];

	return (threshold - s->val) & MASK;
}

static void tell(Rtc *s)
{
	std_bool level = (s->reg[RAW] & s->reg[ENA]) != 0;

	if (s->irq != level) {
		s->irq = level;
		if (s->has_line) {
			(void)s->ops->irq_set(s->machine, s->line, level);
		}
	}
}

static std_bool running(const Rtc *s)
{
	return (s->reg[s->chip->config] & (BOOT | ENABLE)) != 0;
}

static unsigned action(const Rtc *s, unsigned stage)
{
	uint32 conf = s->reg[s->chip->config];

	if (!stage && (conf & BOOT)) {
		return 4;
	}
	unsigned act = (conf >> (28 - 3 * stage)) & 7U;

	uint32 cores = s->chip->stall ? CPU_ENABLE | CORE1_ENABLE : CPU_ENABLE;

	return act > 4 || (act == 2 && !(conf & cores)) ? 0 : act;
}

static uint64 hold(const Rtc *s, unsigned stage)
{
	uint64 length = s->reg[s->chip->hold + stage];

	return length ? length << (stage == 0) : 1;
}

static void feed(Rtc *s)
{
	s->stage = 0;
	s->past = 0;
}

static std_bool watchdog(Rtc *s, uint64 elapsed)
{
	static const uint32 causes[] = {0, 0, 0x0d, 0x09, 0x10};
	unsigned steps = 0;

	if (!running(s) || s->pending) {
		return FALSE;
	}
	while (elapsed >= hold(s, s->stage) - s->past) {
		unsigned act = action(s, s->stage);

		elapsed -= hold(s, s->stage) - s->past;
		s->past = 0;
		s->stage = (s->stage + 1) % 4;
		if (act == 1) {
			s->reg[RAW] |= WDT_IRQ;
		} else if (act >= 2) {
			uint32 conf = s->reg[s->chip->config];

			if (act != 2 || (conf & CPU_ENABLE)) {
				(void)request(s, causes[act]);
			}
			if (act == 2 && s->chip->stall && (conf & CORE1_ENABLE)) {
				request_core1(s, causes[act]);
			}
			return TRUE;
		}
		/* One lap has raised every possible interrupt. Skip complete
		 * laps, keeping the position in the final one. */
		if (++steps == 4) {
			elapsed %= hold(s, 0) + hold(s, 1) + hold(s, 2) + hold(s, 3);
		}
	}
	s->past += elapsed;
	return FALSE;
}

static std_bool update(Rtc *s, uint64 now)
{
	uint64 remaining = distance(s);
	uint64 elapsed = advance(s, now);

	if (s->alarm && elapsed >= remaining) {
		s->alarm = FALSE;
		s->reg[RAW] |= ALARM_IRQ;
	}
	std_bool requested = watchdog(s, elapsed);

	tell(s);
	return requested;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Rtc *s = instance;

	update(s, now);
	uint64 next = s->alarm ? delay(s, distance(s)) : ATHRILL_DEVICE_NO_EVENT;

	if (running(s) && !s->pending) {
		uint64 ticks = 0;

		for (unsigned i = 0; i < 4; i++) {
			unsigned stage = (s->stage + i) % 4;

			ticks += hold(s, stage) - (i ? 0 : s->past);
			if (action(s, stage)) {
				uint64 interval = delay(s, ticks);

				if (interval < next) {
					next = interval;
				}
				break;
			}
		}
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = next;
	return 0;
}

static std_bool valid(const Rtc *s, uint64 address, uint32 size)
{
	return size == 4 && !(address & 3U) && address >= s->base && address - s->base <= s->size - 4;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Rtc *s = instance;

	if (!value || !valid(s, address, size)) {
		return -1;
	}
	uint64 word = (address - s->base) / 4;

	*value = word == ST ? s->reg[RAW] & s->reg[ENA] : word < WORDS ? s->reg[word] : 0;
	if (s->ops->abi_minor >= 35U &&
	    s->ops->struct_size >= offsetof(AthrillDeviceTargetOps, stable_read) + sizeof(s->ops->stable_read) &&
	    s->ops->stable_read) {
		s->ops->stable_read(s->machine);
	}
	return 0;
}

static void write_watchdog(Rtc *s, unsigned word, uint32 value)
{
	if (s->reg[s->chip->key] != UNLOCK) {
		return;
	}
	if (word == s->chip->feed) {
		feed(s);
		return;
	}
	std_bool was_running = running(s);

	s->reg[word] = value;
	if (!running(s) || !was_running) {
		feed(s);
	} else if (s->past >= hold(s, s->stage)) {
		s->past = hold(s, s->stage) - (s->pending != 0);
	}
}

static uint32 write_register(Rtc *s, unsigned word, uint32 value)
{
	uint32 *r = s->reg;

	if (word >= s->chip->config && word <= s->chip->feed) {
		write_watchdog(s, word, value);
	} else if (word == s->chip->set) {
		r[ENA] |= value & s->chip->registers[ENA].mask;
	} else if (word == s->chip->clear) {
		r[ENA] &= ~value;
	} else if (word == CLR) {
		r[RAW] &= ~value;
	} else if (word == UPDATE) {
		r[UPDATE] = value & s->chip->registers[UPDATE].mask;
		if (value & ENABLE) {
			r[s->chip->time1] = r[TIME0];
			r[s->chip->time1 + 1] = r[TIME0 + 1];
			r[TIME0] = s->val;
			r[TIME0 + 1] = s->val >> 32;
		}
	} else if (word == RESET_STATE) {
		uint32 causes = 63U * s->chip->causes;

		r[word] = (r[word] & causes) | (value & s->chip->registers[word].mask & ~causes);
	} else if (word != RAW && word != TIME0 && word != TIME0 + 1 &&
	           word != s->chip->time1 && word != s->chip->time1 + 1) {
		r[word] = value & s->chip->registers[word].mask;
	}
	if (word == SLP_HI) {
		s->alarm = (value & (1U << 16)) != 0;
	}
	if (word == STATE && (value & ENABLE) && !s->sleep_warned) {
		fprintf(stderr, "%s: sleep is not modelled\n", s->chip->name);
		s->sleep_warned = TRUE;
	}
	if (word == OPTIONS) {
		if (value & ENABLE) {
			return 0x03;
		}
		if (value & (1U << 5)) {
			return 0x0c;
		}
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Rtc *s = instance;

	if (!valid(s, address, size)) {
		return -1;
	}
	uint64 word = (address - s->base) / 4;
	std_bool requested = update(s, s->ops->time_now(s->machine));
	uint32 before = stalls(s);
	uint32 cause = word < WORDS ? write_register(s, word, value) : 0;
	std_bool core1 = word == OPTIONS && s->chip->stall && (value & CORE1_RESET);

	if (s->alarm && !distance(s)) {
		s->alarm = FALSE;
		s->reg[RAW] |= ALARM_IRQ;
	}
	if (cause || core1) {
		if (cause) {
			(void)request(s, cause);
		}
		if (core1) {
			request_core1(s, 0x0c);
		}
	} else if (!requested && !watchdog(s, 0)) {
		s->ops->end_batch(s->machine);
	}
	tell(s);
	tell_stalls(s, before ^ stalls(s));
	s->resources->request_tick(s->context);
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *chip)
{
	const AthrillDeviceNode *node = args->node;
	const char *frequencies = "athrill,clock-frequencies";
	const void *data;
	uint32 length;
	Rtc *s = calloc(1, sizeof(*s));

	if (!s) {
		return -1;
	}
	s->chip = chip;
	s->ops = args->target_ops;
	s->machine = args->target;
	if (!s->ops || !s->ops->time_now || !s->ops->time_frequency_hz || !s->ops->end_batch ||
	    node->ops->get_reg(node->context, 0, &s->base, &s->size) || s->size < 0x200 ||
	    node->ops->get_property(node->context, frequencies, &data, &length) || length != 12) {
		free(s);
		return -1;
	}
	for (unsigned i = 0; i < 3; i++) {
		if (node->ops->get_u32(node->context, frequencies, i, &s->clocks[i])) {
			free(s);
			return -1;
		}
	}
	s->rate = s->ops->time_frequency_hz(s->machine);
	s->has_line = node->ops->get_property(node->context, "interrupts", &data, &length) == 0;
	if (!s->rate || (s->has_line && (!s->ops->irq_set || length != 4))) {
		free(s);
		return -1;
	}
	*instance = s;
	return 0;
}

static sint32 create_c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &c3);
}

static sint32 create_s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &s3);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Rtc *s = instance;

	s->resources = args->resources;
	s->context = args->context;
	if (s->has_line && s->resources->get_interrupt(s->context, NULL, 0, &s->line)) {
		return -1;
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Rtc *s = instance;
	uint32 cause = s->pending ? s->pending : 1;
	uint64 now = s->ops->time_now(s->machine);
	uint32 before = stalls(s);

	if (kind(cause) == CHIP) {
		s->val = 0;
		s->at = now;
		s->phase = 0;
	} else {
		update(s, now);
	}
	if (kind(cause) != CORE) {
		for (unsigned i = 0; i < WORDS; i++) {
			s->reg[i] = s->chip->registers[i].initial;
		}
		s->alarm = FALSE;
		feed(s);
	}
	set_cause(s, cause, s->chip->causes);
	s->pending = 0;
	tell(s);
	tell_stalls(s, before ^ stalls(s));
	s->ops->end_batch(s->machine);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static const AthrillDeviceResetControllerOps controller = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(controller), request
};

static void rtc_fields(void *instance, const AthrillStateIo *io)
{
	Rtc *s = instance;
	uint32 reg[WORDS];

	for (unsigned i = 0; i < WORDS; i++) {
		reg[i] = ATHRILL_STATE_U32(io, s, reg[i], s->chip->registers[i].mask);
		if (reg[i] & ~s->chip->registers[i].mask) {
			io->refuse(io->context, "reserved register bits");
		}
	}
	if (!kind(reg[RESET_STATE] & 63U) || (s->chip->causes != 1U && !kind((reg[RESET_STATE] >> 6) & 63U))) {
		io->refuse(io->context, "unknown reset cause");
	}
	uint64 val = ATHRILL_STATE_U64(io, s, val);
	ATHRILL_STATE_U64(io, s, at);
	uint64 phase = ATHRILL_STATE_U64(io, s, phase);
	std_bool alarm = ATHRILL_STATE_BOOL(io, s, alarm);
	uint32 stage = ATHRILL_STATE_U32(io, s, stage, 3);
	uint64 past = ATHRILL_STATE_U64(io, s, past);
	uint32 pending = ATHRILL_STATE_U32(io, s, pending, 0x17);
	std_bool irq = ATHRILL_STATE_BOOL(io, s, irq);
	ATHRILL_STATE_BOOL(io, s, sleep_warned);

	if (val > MASK || phase >= s->rate) {
		io->refuse(io->context, "invalid timer or fraction");
	}
	if (alarm && val == (((uint64)reg[SLP_HI] << 32) | reg[SLP_LO])) {
		io->refuse(io->context, "alarm already reached");
	}
	uint64 length = (uint64)reg[s->chip->hold + stage] << (stage == 0);

	if (past >= (length ? length : 1) || (!(reg[s->chip->config] & (ENABLE | BOOT)) && (stage || past))) {
		io->refuse(io->context, "invalid watchdog position");
	}
	if (pending && kind(pending) < CORE) {
		io->refuse(io->context, "invalid pending reset");
	}
	if (irq != ((reg[RAW] & reg[ENA]) != 0)) {
		io->refuse(io->context, "interrupt level mismatch");
	}
}

static void s3_loaded(void *instance)
{
	tell_stalls(instance, 3U);
}

static const AthrillDeviceStateOps rtc_state = {
	ATHRILL_STATE_ABI, sizeof(rtc_state), "espressif,esp32c3-rtc-cntl", 1, NULL,
	rtc_fields, NULL, NULL
};

static const AthrillDeviceStateOps s3_state = {
	ATHRILL_STATE_ABI, sizeof(s3_state), "espressif,esp32s3-rtc-cntl", 1, NULL,
	rtc_fields, s3_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_rtc_cntl_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-rtc-cntl", "1", NULL,
	create_c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &rtc_state, NULL, &controller
};

const AthrillDeviceModelOps athrill_device_esp32s3_rtc_cntl_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-rtc-cntl", "1", NULL,
	create_s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &s3_state, NULL, &controller
};
