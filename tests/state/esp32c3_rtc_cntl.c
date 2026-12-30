/* docs/design/state/esp32c3-rtc-cntl.md
 *
 * esp32s3_rtc_cntl.c includes this file for the ESP32-S3, with ESP32S3 defined.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, TICK, RESET, REQUEST };
enum { FAST, FRACTIONAL, PLAIN, CONFIG_COUNT };
enum {
	OPTIONS, LO, HI, UPDATE, LOW0, HIGH0, STATE, CAUSE = 14, ENA = 16, RAW, ST, CLR, STORE,
#ifdef ESP32S3
	STALL = 47, CLK = 29, WC = 38, H0, H1, H2, H3, FEED, KEY, LOW1 = 59, HIGH1, SET = 78, CLEAR, WORDS = 128
#else
	CLK = 28, WC = 36, H0, H1, H2, H3, FEED, KEY, LOW1 = 55, HIGH1, SET = 64, CLEAR, WORDS = 128
#endif
};

/* RESET_STATE after a reset of all, and after one of core 0 only, that one after a chip reset */
#ifdef ESP32S3
#define MODEL athrill_device_esp32s3_rtc_cntl_model
#define EACH_CORE 65U
#define CPU_BITS 0xc00U	/* of WDTCONFIG0: which cores a CPU reset is for */
#else
#define MODEL athrill_device_esp32c3_rtc_cntl_model
#define EACH_CORE 1U
#define CPU_BITS 0x800U
#endif
#define ALL(cause) (0x3000U + (cause) * EACH_CORE)
#define CORE0(cause) (ALL(1U) - 1U + (cause))

#define BASE 0x60008000U
#define WRAP (1ULL << 48)
#define ACCESS(word, size) ((uint32)(4U * (word)) | ((uint64)(size) << 32))
#define UNLOCK 0x50d83aa1U
#define RUN 0x80000000U

static const uint32 clocks[] = {1, 0, 3};
static const uint64 rates[] = {4, 10, 4};
static const AthrillDeviceModelOps *const model = &MODEL;

typedef struct {
	void *rtc;
	unsigned config;
	uint64 clock;
	std_bool restoring;
	unsigned told;		/* the cores whose stall came with a restore */
} World;

static uint64 now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static uint64 rate(void *context)
{
	part_touch();
	return rates[((World *)context)->config];
}

static sint32 set_irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	if (line.value != 27) {
		part_fail("wrong line");
	}
	part_output('i', level);
	return 0;
}

static void reset_cpu(void *context, uint32 reason)
{
	(void)context;
	part_output('c', reason);
}

static void reset_system(void *context, uint32 reason)
{
	(void)context;
	part_output('r', reason);
}

static void reset_core(void *context, uint32 core, uint32 reason)
{
	(void)context;
	part_output('C', core * 100 + reason);
}

static void stall(void *context, uint32 core, std_bool on)
{
	World *w = context;

	/* The restore tells of both cores, between events. */
	if (w->restoring) {
		w->told |= 1U << core;
	} else {
		part_output('S', core * 2 + on);
	}
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void stable(void *context)
{
	(void)context;
	part_output('s', 0);
}

static void wake(void *context)
{
	(void)context;
	part_wake();
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x200;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;

	*data = clocks;
	if (!strcmp(name, "athrill,clock-frequencies")) {
		*size = sizeof(clocks);
		return 0;
	}
	if (w->config != PLAIN && !strcmp(name, "interrupts")) {
		*size = 4;
		return 0;
	}
	return -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (index >= 3 || strcmp(name, "athrill,clock-frequencies")) {
		return -1;
	}
	*value = clocks[index];
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = 27;
	return name || index ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.end_batch = end_batch, .stable_read = stable, .request_cpu_reset = reset_cpu,
		.request_system_reset = reset_system,
		.request_core_reset = reset_core, .set_core_stall = stall
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake
	};
	World *w = calloc(1, sizeof(*w));
	AthrillDeviceNode node = {.path = "/rtc", .ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	if (model->create(&create, &w->rtc) || model->connect(w->rtc, &connect) || model->reset(w->rtc)) {
		part_fail("the model does not start");
	}
	w->restoring = restoring;
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->rtc);
	free(world);
}

static void *instance(void *world)
{
	return ((World *)world)->rtc;
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value;
	AthrillDeviceTickResult tick = {0};

	if (w->restoring && EACH_CORE != 1 && w->told != 3) {
		part_fail("a restore tells of each core");
	}
	w->restoring = FALSE;
	w->clock = clock;
	switch (event->op) {
	case READ:
		return model->mmio->read(w->rtc, address, size, &value) ? UINT64_MAX : value;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->rtc, address, size, event->b);
	case RESET:
		return (uint64)(int64_t)model->reset(w->rtc);
	case REQUEST:
		return (uint64)(int64_t)model->reset_controller->request(w->rtc, event->a);
	default:
		if (model->tick(w->rtc, clock, &tick) || tick.contract != ATHRILL_DEVICE_TICK_DEADLINE || !tick.can_skip) {
			part_fail("a wrong tick");
		}
		return tick.next_event_interval;
	}
}


#ifdef ESP32S3
#define CORE1_LINES(X) X(R04)
#else
#define CORE1_LINES(X)
#endif
#define LINES(X) X(Z01) X(Z02) X(A01) X(Q01) X(R01) X(R02) X(R03) CORE1_LINES(X) X(W01) X(W02) X(W03) X(W04) \
	X(W05) X(W06) X(T01) X(T02) X(T03) X(T04) X(T05) X(O01)
PART_LINES(LINES);

static const uint32 initial[WORDS] = {
#ifdef ESP32S3
	[0] = 0x1c00a000U, [7] = 0x28140403U, [8] = 0x1080000U, [9] = 0x14160a08U,
	[10] = 0x10200a08U, [11] = 0x8000U, [12] = 0x10200a08U, [13] = 0x440000U,
	[14] = 0x3000U, [15] = 0x60000U, [24] = 0x66c80U, [29] = 0x1158321cU,
	[30] = 0x400000U, [31] = 0xab0be0aU, [32] = 0x10800U, [33] = 0xa0000000U,
	[34] = 0x925U, [36] = 0x545010U, [37] = 0xaa805080U, [38] = 0x13214U,
	[39] = 0x30d40U, [40] = 0x13880U, [41] = 0xfffU, [42] = 0xfffU,
	[44] = 0x50d83aa1U, [45] = 0x4b00000U, [46] = 0x8f1d312aU, [58] = 0x43ff0010U,
	[62] = 0xff00000U, [64] = 0x100200U, [65] = 0x8a0810U, [66] = 0x10000100U,
	[67] = 0x840ccU, [68] = 0xf0000102U, [69] = 0x78000000U, [70] = 0x50000000U,
	[71] = 0x96aa8800U, [73] = 0x7fffffU, [77] = 0xc800U, [80] = 0x28340000U,
	[82] = 0x7U, [127] = 0x2101271U,
#else
	[0] = 0x1c00a000U,
	[7] = 0x28140403U,
	[8] = 0x1000000U, [9] = 0xa080a08U, [10] = 0x10200a08U, [11] = 0x8000U,
	[12] = 0xa080000U, [13] = 0xc40000U, [14] = 0x3000U, [15] = 0x60000U,
	[24] = 0x66c80U,
	[28] = 0x11583218U, [29] = 0x400000U, [30] = 0xab0be0aU, [31] = 0x10800U,
	[32] = 0xa0000000U, [34] = 0x555010U, [35] = 0xaa805080U,
	[36] = 0x13214U, [37] = 0x30d40U, [38] = 0x13880U, [39] = 0xfffU,
	[40] = 0xfffU, [43] = 0x4b00000U,
	[54] = 0x43ff0010U,
	[58] = 0xff00000U,
	[63] = 0xc800U,
	[66] = 0xa0d00000U, [67] = 0x7U,
	[127] = 0x2007270U,
#endif
};

static const uint32 writable[WORDS] = {
#ifdef ESP32S3
	[0] = 0x7f83ffcfU, [1] = 0xffffffffU, [2] = 0xffffU, [3] = 0x38000000U,
	[6] = 0xe0400000U, [7] = 0xffffffffU, [8] = 0xffff8000U, [9] = 0xffffffffU,
	[10] = 0xffffffffU, [11] = 0xff00U, [12] = 0xffffffffU, [13] = 0xdfdc0000U,
	[14] = 0x30c3000U, [15] = 0xffff8000U, [16] = 0x1fffffU, [20] = 0xffffffffU,
	[21] = 0xffffffffU, [22] = 0xffffffffU, [23] = 0xffffffffU, [24] = 0xc08fffffU,
	[25] = 0xe0000000U, [26] = 0xfffff000U, [27] = 0xe0000000U, [28] = 0xffc00000U,
	[29] = 0xfffff7feU, [30] = 0xffc00000U, [31] = 0xfefffeffU, [32] = 0x3ffffc00U,
	[33] = 0xf03fc080U, [34] = 0x3c0fffU, [35] = 0xfffffffU, [36] = 0xf87e7818U,
	[37] = 0xffc0f980U, [38] = 0xffffffffU, [39] = 0xffffffffU, [40] = 0xffffffffU,
	[41] = 0xffffffffU, [42] = 0xffffffffU, [44] = 0xffffffffU, [45] = 0xcffe0000U,
	[46] = 0xffffffffU, [47] = 0xfff00000U, [48] = 0xffffffffU, [49] = 0xffffffffU,
	[50] = 0xffffffffU, [51] = 0xffffffffU, [54] = 0x3fffffU, [55] = 0xffffffffU,
	[56] = 0x3fffffU, [58] = 0x5ffffff0U, [61] = 0xffffffffU, [62] = 0xffffffffU,
	[63] = 0xa00007ffU, [64] = 0xf03fffffU, [65] = 0xbffffffU, [66] = 0xffffffffU,
	[67] = 0xfffffffcU, [68] = 0xffffff07U, [69] = 0xfc3fffffU, [70] = 0xff000000U,
	[71] = 0xffffff80U, [72] = 0x1fffffU, [73] = 0x7fffffU, [75] = 0x1U,
	[77] = 0xffffff00U, [80] = 0xfffffc00U, [81] = 0xfc000000U, [82] = 0x7U,
	[83] = 0xfffffffcU, [84] = 0xfffe0000U, [85] = 0x80000000U, [127] = 0xfffffffU,
#else
	[0] = 0x7ff3ffcfU, [1] = 0xffffffffU, [2] = 0xffffU, [3] = 0x38000000U,
	[6] = 0xe0400000U, [7] = 0xffffffffU,
	[8] = 0xff000000U, [9] = 0xffffffffU, [10] = 0xffffffffU, [11] = 0xff00U,
	[12] = 0xffff0000U, [13] = 0xdfdc0000U, [14] = 0x30c3000U, [15] = 0xffff8000U,
	[16] = 0x19860bU,
	[20] = 0xffffffffU, [21] = 0xffffffffU, [22] = 0xffffffffU, [23] = 0xffffffffU,
	[24] = 0xc08fffffU, [25] = 0x80000000U, [26] = 0xfffff000U, [27] = 0xe0000000U,
	[28] = 0xfffff7feU, [29] = 0xffc00000U, [30] = 0xfefffeffU, [31] = 0x3fffdffU,
	[32] = 0xf03fc080U, [33] = 0x200000U, [34] = 0xf87ff81fU, [35] = 0xffc0f980U,
	[36] = 0xffffffffU, [37] = 0xffffffffU, [38] = 0xffffffffU, [39] = 0xffffffffU,
	[40] = 0xffffffffU, [42] = 0xffffffffU, [43] = 0xcffe0000U,
	[44] = 0xffffffffU, [45] = 0xfff00000U, [46] = 0xffffffffU, [47] = 0xffffffffU,
	[48] = 0xffffffffU, [49] = 0xffffffffU,
	[52] = 0x3fU, [53] = 0xffffffffU, [54] = 0x5ffffff0U,
	[57] = 0xffffffffU, [58] = 0xffffffffU, [59] = 0x40000U,
	[61] = 0x1U, [63] = 0xffffff00U,
	[66] = 0xfffc0000U, [67] = 0x7U,
	[68] = 0xffffffc0U, [69] = 0xfffffffeU, [70] = 0xfffffffcU, [71] = 0xf8000000U,
	[72] = 0xf8000000U, [73] = 0xfc000000U,
	[127] = 0xfffffffU,
#endif
};

typedef struct {
	uint32 reg[WORDS], stage, pending;
	uint64 at, val, phase, past, clock;
	std_bool alarm, irq, sleep_warned;
	unsigned config;
} F;

/* The cores that the two halves of the stall code hold */
static unsigned held(const F *f)
{
#ifdef ESP32S3
	unsigned code = f->reg[OPTIONS] % 16;
	unsigned core0 = code / 4 == 2 && f->reg[STALL] / (1U << 26) == 0x21;
	unsigned core1 = code % 4 == 2 && f->reg[STALL] / (1U << 20) % 64 == 0x21;

	return core0 + 2 * core1;
#else
	(void)f;
	return 0;
#endif
}

static void tell_held(const F *f, unsigned before)
{
	L(O01);
	for (unsigned core = 0; core < 2; core++) {
		unsigned on = held(f) >> core & 1;

		if (on != (before >> core & 1)) {
			part_output('S', core * 2 + on);
		}
	}
}

static unsigned strength(uint32 code)
{
	static const uint8 levels[] = {
		0, 4, 0, 2, 0, 2, 0, 2, 2, 2, 0, 1, 1, 1, 0, 3, 3, 1, 3, 3, 2, 2, 2, 2
	};

	return code < PART_COUNT(levels) ? levels[code] : 0;
}

static void signal_line(F *f)
{
	L(T04);
	std_bool on = (f->reg[RAW] & f->reg[ENA]) != 0;

	if (on != f->irq && f->config != PLAIN) {
		part_output('i', on);
	}
	f->irq = on;
}

static void reset(F *f)
{
	uint32 cause = f->pending ? f->pending : 1;
	unsigned before = held(f);

	if (cause == 1) {
		f->val = f->phase = 0;
		f->at = f->clock;
	}
	if (strength(cause) != 2) {
		L(Z01);
		memcpy(f->reg, initial, sizeof(initial));
		f->alarm = FALSE;
		f->stage = f->past = 0;
	} else {
		L(Z02);
	}
	f->pending = 0;
	f->reg[CAUSE] = f->reg[CAUSE] / (EACH_CORE * 64U - EACH_CORE + 1U) * (EACH_CORE * 64U - EACH_CORE + 1U) + cause * EACH_CORE;
	signal_line(f);
	tell_held(f, before);
	part_output('e', 0);
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	reset(f);
}

static uint64 ask(F *f, uint32 code)
{
	L(R01);
	unsigned level = strength(code);

	if (!level) {
		return UINT64_MAX;
	}
	part_output('e', 0);
	if (level > strength(f->pending)) {
		if (level == 1) {
			L(R02);
			f->reg[CAUSE] = f->reg[CAUSE] / 64 * 64 + code;
			part_output('c', code);
		} else {
			L(R03);
			f->pending = code;
			part_output('r', code);
		}
	}
	return 0;
}

static void ask_core1(F *f, uint32 code)
{
#ifdef ESP32S3
	L(R04);
#endif
	part_output('e', 0);
	if (!f->pending) {
		f->reg[CAUSE] = f->reg[CAUSE] - f->reg[CAUSE] / 64 % 64 * 64 + code * 64;
		part_output('C', 100 + code);
	}
}

static uint64 frequency(const F *f)
{
	unsigned selector = f->reg[CLK] / (1U << 30);

	return selector == 2 ? 3 : selector == 0;
}

static uint64 distance(const F *f)
{
	uint64 target = (uint64)f->reg[HI] * (1ULL << 32) + f->reg[LO];

	return (target + WRAP - f->val) % WRAP;
}

static std_bool running(const F *f)
{
	return (f->reg[WC] & 0x80001000U) != 0;
}

static unsigned action(const F *f, unsigned stage)
{
	uint32 conf = f->reg[WC];
	unsigned act = (conf >> (19 + 3 * (3 - stage))) % 8;

	if (stage == 0 && (conf & 0x1000)) {
		return 4;
	}
	if (act == 2 && !(conf & CPU_BITS)) {
		return 0;
	}
	return act <= 4 ? act : 0;
}

static uint64 duration(const F *f, unsigned stage)
{
	uint64 n = (uint64)f->reg[H0 + stage] * (stage ? 1 : 2);

	return n ? n : 1;
}

static std_bool watchdog(F *f, uint64 elapsed)
{
	L(T02);
	if (f->pending || !running(f)) {
		return FALSE;
	}
	uint64 ticks = f->past + elapsed;
	uint64 lap = 0;

	for (unsigned i = 0; ticks >= duration(f, f->stage); i++) {
		uint64 length = duration(f, f->stage);
		unsigned act = action(f, f->stage);

		lap += length;
		ticks -= length;
		f->stage = (f->stage + 1) % 4;
		if (act == 1) {
			f->reg[RAW] |= 8;
		} else if (act > 1) {
			L(T03);
			f->past = 0;
			if (act != 2 || (f->reg[WC] & 0x800)) {
				ask(f, act == 2 ? 13 : act == 3 ? 9 : 16);
			}
			if (act == 2 && (f->reg[WC] & CPU_BITS & 0x400)) {
				ask_core1(f, 13);
			}
			return TRUE;
		}
		if (i == 3) {
			ticks %= lap;
		}
	}
	f->past = ticks;
	return FALSE;
}

static std_bool update(F *f)
{
	L(T01);
	uint64 units = (f->clock - f->at) * frequency(f) + f->phase;
	uint64 elapsed = units / rates[f->config];

	f->phase = units % rates[f->config];
	f->at = f->clock;
	if (f->alarm && elapsed >= distance(f)) {
		f->reg[RAW] |= 0x400;
		f->alarm = FALSE;
	}
	f->val = (f->val + elapsed) % WRAP;
	std_bool requested = watchdog(f, elapsed);

	signal_line(f);
	return requested;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 hz = frequency(f);
	uint64 ticks = f->alarm ? distance(f) : PART_NO_CLOCK;

	if (!hz) {
		return PART_NO_CLOCK;
	}
	if (running(f) && !f->pending) {
		uint64 sum = 0;

		for (unsigned i = 0; i < 4; i++) {
			unsigned stage = (f->stage + i) % 4;

			sum += duration(f, stage);
			if (action(f, stage)) {
				if (sum - f->past < ticks) {
					ticks = sum - f->past;
				}
				break;
			}
		}
	}
	return ticks == PART_NO_CLOCK ? ticks : f->at + (ticks * rates[f->config] - f->phase + hz - 1) / hz;
}

static unsigned write_word(F *f, unsigned word, uint32 value)
{
	uint32 *r = f->reg;
	uint32 bits = writable[word] & value;

	if (word >= WC && word <= FEED) {
		L(W04);
		if (r[KEY] == UNLOCK) {
			std_bool was_running = running(f);

			r[word] = bits;
			if (!was_running || !running(f) || word == FEED) {
				f->past = f->stage = 0;
			} else if (f->past >= duration(f, f->stage)) {
				f->past = duration(f, f->stage) - (f->pending != 0);
			}
		}
	} else if (word == SET || word == CLEAR || word == CLR) {
		L(W05);
		if (word == SET) {
			r[ENA] |= value & writable[ENA];
		} else {
			r[word == CLEAR ? ENA : RAW] &= ~value;
		}
	} else if (word == UPDATE) {
		L(W03);
		r[word] = bits;
		if (value >> 31) {
			r[LOW1] = r[LOW0];
			r[HIGH1] = r[HIGH0];
			r[LOW0] = f->val;
			r[HIGH0] = f->val >> 32;
		}
	} else if (word == OPTIONS) {
		L(W01);
		r[word] = bits;
		return value >> 31 ? 3 : value & 32 ? 12 : 0;
	} else if (word == HI) {
		L(W02);
		r[word] = bits;
		f->alarm = (value >> 16) % 2;
	} else {
		L(W06);
		r[word] = bits | (r[word] & ~writable[word]);
		if (word == STATE && (value >> 31)) {
			f->sleep_warned = TRUE;
		}
	}
	return 0;
}

static uint64 formula(void *context, const PartEvent *event, uint64 t, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;

	(void)known;
	f->clock = t;
	if (event->op == REQUEST) {
		return ask(f, offset);
	}
	if (event->op == RESET) {
		if (f->pending && f->pending != 1) {
			update(f);
		}
		reset(f);
		return 0;
	}
	if (event->op == TICK) {
		update(f);
		L(T05);
		uint64 next = due(f);

		return next == PART_NO_CLOCK ? next : next - t;
	}
	if (event->a >> 32 != 4 || offset % 4 || offset >= 0x200) {
		L(A01);
		return UINT64_MAX;
	}
	unsigned word = offset / 4;

	if (event->op == READ) {
		L(Q01);
		part_output('s', 0);
		return word == ST ? f->reg[RAW] & f->reg[ENA] : f->reg[word];
	}
	std_bool requested = update(f);
	unsigned before = held(f);
	unsigned cause = write_word(f, word, event->b);
	std_bool core1 = EACH_CORE != 1 && word == OPTIONS && (event->b & 16);

	if (f->alarm && !distance(f)) {
		f->reg[RAW] |= 0x400;
		f->alarm = FALSE;
	}
	if (cause || core1) {
		if (cause) {
			ask(f, cause);
		}
		if (core1) {
			ask_core1(f, 12);
		}
	} else if (!requested && !watchdog(f, 0)) {
		part_output('e', 0);
	}
	signal_line(f);
	tell_held(f, before);
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (unsigned i = 0; i < WORDS; i++) {
		part_x(to, "reg", f->reg[i]);
	}
	part_x(to, "val", f->val);
	part_x(to, "at", f->at);
	part_x(to, "phase", f->phase);
	part_x(to, "alarm", f->alarm);
	part_x(to, "stage", f->stage);
	part_x(to, "past", f->past);
	part_x(to, "pending", f->pending);
	part_x(to, "irq", f->irq);
	part_x(to, "sleep_warned", f->sleep_warned);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;

	PART_CHECK(part_value(saved, "at") <= clock && part_value(saved, "val") < WRAP &&
	           part_value(saved, "phase") < rates[f->config], "C01");
	PART_CHECK(part_value(saved, "irq") == ((part_value(saved, "reg[16]") & part_value(saved, "reg[17]")) != 0), "C02");
	PART_CHECK(strength(part_value(saved, "reg[14]") & 63U) &&
	           (!part_value(saved, "pending") || strength(part_value(saved, "pending")) >= 2), "C03");
#ifdef ESP32S3
	PART_CHECK(strength(part_value(saved, "reg[14]") / 64U % 64U), "C03");
#endif
	PART_CHECK(part_value(saved, "past") < duration(f, part_value(saved, "stage")), "C04");
	PART_CHECK(!part_value(saved, "alarm") || distance(f), "C05");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 actions[] = {0, 0x1000, RUN, 0x90000000, 0xa0000800, 0xb4000000,
		0xc0000000, 0x82980000, 0xa0000400, 0xa0000c00, 0xffffffffU};
	static const uint32 causes[] = {1, 3, 5, 8, 9, 11, 12, 13, 16, 20, 23, 24};
	static const unsigned words[] = {OPTIONS, LO, HI, UPDATE, CLK, KEY, WC, H0, H1, H2, H3, FEED,
		ENA, SET, CLEAR, CLR, STORE, CAUSE,
#ifdef ESP32S3
		STALL, OPTIONS, STALL,
#endif
	};
	const F *f = context;
	unsigned choice = part_random(random, 100);
	unsigned word = PART_PICK(random, words);
	uint32 value = part_random(random, UINT32_MAX);

	if (choice < 6) {
		return (PartEvent){RESET, 0, 0};
	}
	if (choice < 13) {
		return (PartEvent){REQUEST, PART_PICK(random, causes), 0};
	}
	if (choice < 26) {
		return (PartEvent){READ, ACCESS(part_random(random, WORDS), 4), 0};
	}
#ifdef ESP32S3
	if (word == OPTIONS && choice % 4) {
		value = part_random(random, 64);
	} else if (word == STALL && choice % 4) {
		value = 0x84000000U * part_random(random, 2);
		value += 0x2100000U * part_random(random, 2);
	}
#endif
	if (word == KEY) {
		value = choice % 3 ? UNLOCK : 0;
	} else if (word == WC) {
		value = PART_PICK(random, actions);
	} else if (word == LO) {
		value = f->val + part_random(random, 20);
	} else if (word == HI) {
		value = 0x10000;
	} else if (word >= H0 && word <= H3) {
		value = part_random(random, 10);
	}
	return (PartEvent){WRITE, ACCESS(word, 4), value};
}

#define R(word, value) {0, {READ, ACCESS(word, 4), 0}, value, "s0"}
#define W(word, value) {0, {WRITE, ACCESS(word, 4), value}, 0, "e0"}
#define WI(word, value, outputs) {0, {WRITE, ACCESS(word, 4), value}, 0, outputs}
#define T(wait, next, outputs) {wait, {TICK, 0, 0}, next, outputs}
#define Z(wait) {wait, {RESET, 0, 0}, 0, "e0"}
#define ASK(code, outputs) {0, {REQUEST, code, 0}, 0, outputs}
#define LATCH(value) W(UPDATE, RUN), R(LOW0, (uint32)(value)), R(HIGH0, (uint64)(value) >> 32)
#define STOP W(KEY, UNLOCK), W(WC, 0)

static PartStep f01[WORDS], f02[WORDS * 2 + 1];
static PartStep actions[20][10];
static const char *checks[WORDS + 2];
static char reserved[WORDS][16];

static void scripts_for_registers(void)
{
	unsigned n = 0;

	f02[0] = (PartStep)W(KEY, UNLOCK);
	for (unsigned i = 0; i < WORDS; i++) {
		f01[i] = (PartStep)R(i, i == CAUSE ? ALL(1U) : initial[i]);
		f02[2 * i + 1] = (PartStep)W(i, UINT32_MAX);
		f02[2 * i + 2] = (PartStep)R(i, writable[i] + (i == CAUSE ? EACH_CORE : 0U));
		if (initial[i] == writable[i] && writable[i]) {	/* so that the reset value is not what is written */
			f02[2 * i + 1].event.b = 0;
			f02[2 * i + 2].result = 0;
		}
		if (!writable[i] && i != RAW && i != LOW0 && i != HIGH0 && i != LOW1 && i != HIGH1) {
			snprintf(reserved[i], sizeof(reserved[i]), "reg[%u]", i);
			checks[n++] = reserved[i];
		}
	}
	checks[n] = "sleep_warned";
	f02[1].outputs = EACH_CORE != 1 ? "e0 r3 e0" : "e0 r3";
}

static void scripts_for_actions(void)
{
	static const char *const outputs[] = {"", "i1", "e0 c13", "e0 r9", "e0 r16"};

	for (unsigned i = 0; i < 20; i++) {
		unsigned stage = i / 5;
		unsigned act = i % 5;
		uint32 conf = RUN | 0x800 | (act << (28 - 3 * stage));
		uint64 wait = 4 * (stage + 2);

		actions[i][0] = (PartStep)W(KEY, UNLOCK);
		for (unsigned j = 0; j < 4; j++) {
			actions[i][j + 1] = (PartStep)W(H0 + j, 1);
		}
		actions[i][5] = (PartStep)W(ENA, 8);
		actions[i][6] = (PartStep)W(WC, conf);
		actions[i][7] = (PartStep)T(0, act ? wait : -1, "");
		actions[i][8] = (PartStep)T(wait, !act || act >= 3 ? -1 : 20, outputs[act]);
		actions[i][9] = (PartStep)R(RAW, act == 1 ? 8 : 0);
	}
}

static const PartStep access[] = {
	{0, {READ, ACCESS(0, 2), 0}, -1, ""}, {0, {WRITE, ACCESS(WORDS, 4), 0}, -1, ""},
	{0, {READ, ACCESS(0, 4) + 1, 0}, -1, ""}, {0, {REQUEST, 2, 0}, -1, ""},
	WI(OPTIONS, 0x20, "e0 c12"), R(OPTIONS, 0), R(CAUSE, CORE0(12)),
	WI(OPTIONS, RUN, "e0 r3"), Z(0), R(CAUSE, ALL(3))
};

static const PartStep core[] = {
	STOP, W(STORE, 99), T(13, -1, ""), LATCH(3), ASK(7, "e0 r7"), Z(3),
	R(STORE, 99), R(LOW0, 3), R(CAUSE, ALL(7)), LATCH(4), R(LOW1, 3)
};

static const PartStep system_time[] = {
	STOP, T(15, -1, ""), ASK(16, "e0 r16"), Z(1), LATCH(4), R(CAUSE, ALL(16)),
	ASK(13, "e0 c13"), T(4, 1599996, ""), LATCH(5), Z(0), LATCH(0)
};

static const PartStep priority[] = {
	ASK(7, "e0 r7"), ASK(9, "e0"), Z(0), R(CAUSE, ALL(7)),
	ASK(3, "e0 r3"), ASK(16, "e0 r16"), Z(0), R(CAUSE, ALL(16)),
	ASK(16, "e0 r16"), ASK(3, "e0"), Z(0), R(CAUSE, ALL(16))
};

static const PartStep timer[] = {
	STOP, T(13, -1, ""), LATCH(3), W(CLK, 0x80000000), T(3, -1, ""), LATCH(5), R(LOW1, 3),
	W(CLK, 0x40000000), T(100, -1, ""), LATCH(5), W(CLK, 0xc0000000), T(100, -1, ""), LATCH(5),
	W(CLK, 0), T(4, -1, ""), LATCH(6), W(UPDATE, 0x38000000), R(UPDATE, 0x38000000), R(LOW0, 6)
};

static const PartStep wrap[] = {
	STOP, T(4 * (WRAP - 2), -1, ""), LATCH(WRAP - 2), W(LO, 1), W(HI, 0x10000),
	T(0, 12, ""), T(11, 1, ""), R(RAW, 0), T(1, -1, ""), R(RAW, 0x400), LATCH(1),
	R(HIGH1, 0xffff), R(LOW1, 0xfffffffe), W(CLR, 0x400), T(4, -1, ""), R(RAW, 0)
};

static const PartStep alarm[] = {
	STOP, W(LO, 5), W(HI, 0x10000), W(SET, 0x400), T(49, 1, ""), R(ST, 0),
	T(1, -1, "i1"), R(ST, 0x400), WI(CLEAR, 0x400, "e0 i0"), R(RAW, 0x400),
	WI(ENA, 0x400, "e0 i1"), WI(CLR, 0x400, "e0 i0"), T(1, -1, ""), R(RAW, 0),
	WI(HI, 0x10000, "e0 i1"), R(HI, 0)
};

static const PartStep boot[] = {
	W(KEY, 0), W(WC, 0), W(H0, 1), W(FEED, 1), T(1599999, 1, ""), T(1, -1, "e0 r16"), Z(0),
	T(0, 1600000, ""), W(KEY, UNLOCK), W(WC, 0), T(1600000, -1, "")
};

static const PartStep feed[] = {
	W(KEY, UNLOCK), W(H0, 3), W(WC, 0x90000000), T(9, 15, ""), W(KEY, 0), W(FEED, 1),
	T(0, 15, ""), W(KEY, UNLOCK), W(FEED, 0), T(0, 23, ""), T(23, 352784, ""), R(RAW, 8),
	W(FEED, 1), W(WC, 0xa0000000), T(24, -1, ""), R(CAUSE, ALL(1))
};

static const PartStep late[] = {
	W(KEY, UNLOCK), W(H0, 1), W(H1, 1), W(H2, 1), W(H3, 1), W(WC, 0x84e00800),
	T(1000, 4, "e0 c13"), T(4, -1, "e0 r9"), Z(0), R(CAUSE, ALL(9)),
	T(4, -1, "e0 r16"), Z(0), R(CAUSE, ALL(16))
};

static const PartStep clock_watchdog[] = {
	W(KEY, UNLOCK), W(H0, 6), W(WC, 0x90000000), T(8, 40, ""), W(CLK, 0x40000000),
	T(100, -1, ""), W(CLK, 0x80000000), T(0, 14, ""), T(13, 1, ""), T(1, 117602, ""), R(RAW, 8)
};

static const PartStep no_line[] = {
	STOP, W(ENA, 0x400), W(LO, 1), W(HI, 0x10000), T(100, -1, ""), R(ST, 0x400)
};

static const PartStep short_hold[] = {
	W(KEY, UNLOCK), W(H0, 10), W(WC, 0x90000000), T(20, 60, ""), W(H0, 1), R(RAW, 8),
	W(WC, RUN), W(H1, 0), W(H2, 0), W(H3, 0), T(4000000000000ULL, -1, "")
};

static const PartStep snapshots[] = {
	STOP, T(4 * (1ULL << 32), -1, ""), LATCH(1ULL << 32), T(4, -1, ""),
	LATCH((1ULL << 32) + 1), R(HIGH1, 1), W(LO, 5), W(HI, 0x10001), T(0, 16, "")
};

#ifdef ESP32S3
static const PartStep core1_reset[] = {
	WI(OPTIONS, 0x10, "e0 C112"), R(OPTIONS, 0), R(CAUSE, 0x3000 + 12 * 64 + 1),
	WI(OPTIONS, 0x30, "e0 c12 e0 C112"), R(CAUSE, ALL(12)),
	WI(OPTIONS, RUN | 0x10, "e0 r3 e0"), WI(OPTIONS, 0x10, "e0"), Z(0), R(CAUSE, ALL(3))
};

static const PartStep core1_watchdog[] = {
	W(KEY, UNLOCK), W(H0, 1), W(H1, 1), W(H2, 1), W(H3, 1), W(WC, 0xa0000400), T(8, 20, "e0 C113"), R(CAUSE, 0x3000 + 13 * 64 + 1),
	W(WC, 0), W(WC, 0xa0000c00), T(8, 20, "e0 c13 e0 C113"), R(CAUSE, ALL(13)),
	W(WC, 0), W(WC, 0xa0000000), T(8, -1, "")
};

static const PartStep stalls[] = {
	W(OPTIONS, 2), WI(STALL, 0x02100000, "e0 S3"), W(STALL, 0x02100000), WI(STALL, 0x02200000, "e0 S2"),
	WI(STALL, 0x86100000, "e0 S3"), WI(OPTIONS, 10, "e0 S1"), WI(OPTIONS, 9, "e0 S2"), WI(OPTIONS, 0x12, "e0 C112 S0 S3"),
	WI(STALL, 0, "e0 S2")
};

/* A core reset leaves the registers as they are, any stronger one lets the cores go. */
static const PartStep stall_resets[] = {
	W(STALL, 0x86100000), WI(OPTIONS, 10, "e0 S1 S3"), ASK(3, "e0 r3"), Z(0), R(STALL, 0x86100000),
	ASK(16, "e0 r16"), {0, {RESET, 0, 0}, 0, "S0 S2 e0"}, R(STALL, 0)
};
#define CORE1_SCRIPTS PART_SCRIPT("F12 core 1", FAST, core1_reset), PART_SCRIPT("F12 watchdog", FAST, core1_watchdog), \
	PART_SCRIPT("F13 stall", FAST, stalls), PART_SCRIPT("F13 resets", FAST, stall_resets),
#else
#define CORE1_SCRIPTS
#endif

#define ACTIONS(n) PART_SCRIPT("F08 off", FAST, actions[n]), PART_SCRIPT("F08 interrupt", FAST, actions[n+1]), \
	PART_SCRIPT("F08 CPU", FAST, actions[n+2]), PART_SCRIPT("F08 core", FAST, actions[n+3]), \
	PART_SCRIPT("F08 system", FAST, actions[n+4])

static const PartScript scripts[] = {
	CORE1_SCRIPTS
	PART_SCRIPT("F01 reset values", FAST, f01), PART_SCRIPT("F02 masks", FAST, f02),
	PART_SCRIPT("F03 access", FAST, access), PART_SCRIPT("F04 core retention", FAST, core),
	PART_SCRIPT("F04 system time", FAST, system_time), PART_SCRIPT("F05 priority", FAST, priority),
	PART_SCRIPT("F06 clock", FAST, timer), PART_SCRIPT("F06 wrap", FAST, wrap),
	PART_SCRIPT("F06 snapshots", FAST, snapshots), PART_SCRIPT("F07 alarm", FRACTIONAL, alarm),
	ACTIONS(0), ACTIONS(5), ACTIONS(10), ACTIONS(15),
	PART_SCRIPT("F09 boot", FAST, boot), PART_SCRIPT("F09 feed", FAST, feed),
	PART_SCRIPT("F10 late", FAST, late), PART_SCRIPT("F10 shortened", FAST, short_hold),
	PART_SCRIPT("F11 no line", PLAIN, no_line), PART_SCRIPT("F09 clock", FAST, clock_watchdog)
};

static std_bool armed(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->alarm;
}

static std_bool waiting(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->pending != 0;
}

static std_bool fractional(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->phase != 0;
}

static const PartMoment moments[] = {
	{"Armed", armed}, {"Waiting for reset", waiting}, {"Between ticks", fractional}
};

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

static const PartBad bad[] = {
	{"C01", "at", UINT64_MAX, always}, {"C01", "phase", UINT64_MAX, always},
	{"C02", "irq", 2, always}, {"C03", "pending", 11, always}, {"C03", "reg[14]", 0, always},
#ifdef ESP32S3
	{"C03", "reg[14]", 1, always},
#endif
	 {"C04", "past", UINT64_MAX, always}
};

static const PartNeedless needless[] = {
	{"limit reg", "the masks constrain the register image"},
	{"limit pending", "the cause is also checked by kind"},
	{"refuse reserved register bits", "unused bits cannot address memory"},
	{"refuse unknown reset cause", "the code is only read back"},
	{"refuse invalid timer or fraction", "unsigned arithmetic stays defined"},
	{"refuse alarm already reached", "an alarm at the current count is safe"},
	{"refuse invalid watchdog position", "a bad position affects the deadline only"},
	{"refuse invalid pending reset", "the cause is classified by a switch"},
	{"refuse interrupt level mismatch", "the line is recomputed on update"}
};

#ifdef ESP32S3
static unsigned core_calls;

static void count_reset(void *context, uint32 core, uint32 reason)
{
	(void)context;
	(void)core;
	(void)reason;
	core_calls++;
}

static void count_stall(void *context, uint32 core, std_bool on)
{
	(void)context;
	(void)core;
	(void)on;
	core_calls++;
}

static void nothing(void *context)
{
	(void)context;
}

/* The hooks for each core belong to ABI 1.41. ABI 1.40 has something else, whatever the structure's size is. */
static void core_hooks_need_their_abi(uint32 minor, unsigned expected)
{
	const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = minor, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.end_batch = nothing, .stable_read = nothing,
		.request_cpu_reset = reset_cpu, .request_system_reset = reset_system,
		.request_core_reset = count_reset, .set_core_stall = count_stall
	};
	AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = nothing
	};
	World w = {0};
	AthrillDeviceNode node = {.path = "/rtc", .ops = &node_ops, .context = &w};
	AthrillDeviceCreateArgs create = {&target, &w, &node};
	AthrillDeviceConnectArgs connect = {&resources, &w};

	core_calls = 0;
	if (model->create(&create, &w.rtc) || model->connect(w.rtc, &connect) || model->reset(w.rtc) ||
	    model->mmio->write(w.rtc, BASE + 0xbcU, 4, 0x21U << 20) || model->mmio->write(w.rtc, BASE, 4, 0x12U)) {
		fprintf(stderr, "ABI 1.%u: the model does not start\n", minor);
		exit(1);
	}
	model->destroy(w.rtc);
	if (core_calls != expected) {
		fprintf(stderr, "ABI 1.%u: %u calls of the hooks for each core, not %u\n", minor, core_calls, expected);
		exit(1);
	}
}
#endif

int main(int argc, char **argv)
{
	static const char *const each[] = {"reg", NULL};
	static const uint32 waits[] = {0, 1, 2, 3, 4, 5, 7, 12, 21, 50, 123, 1000, 1000000};
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-rtc-cntl",
#else
		.name = "esp32s3-rtc-cntl",
#endif
		.state = model->state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .checks = checks,
		.needless = needless, .needless_count = PART_COUNT(needless)
	};

#ifdef ESP32S3
	core_hooks_need_their_abi(40, 0);
	core_hooks_need_their_abi(41, 2);
#endif
	scripts_for_registers();
	scripts_for_actions();
	return part_check_main(&check, argc, argv);
}
