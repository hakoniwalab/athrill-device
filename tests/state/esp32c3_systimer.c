/* docs/design/state/esp32c3-systimer.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 *
 * esp32s3_systimer.c includes this file for the ESP32-S3, with ESP32S3 defined.
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, TICK, RESET };
enum { FAST, FRACTIONAL, SLOW, THREE, PLAIN, LONG, CONFIG_COUNT };
enum { CONF, OP0, OP1, LOAD0, LOAD1 = 5, TARGET0 = 7, TARGET1 = 9, TARGET2 = 11,
	MODE0 = 13, MODE1, MODE2, VALUE0, VALUE1 = 18, COMP0 = 20, COMP1, COMP2,
	UNIT0, UNIT1, ENA, RAW, CLR, ST, REAL0, REAL_END = 35, DATE = 63 };

#ifdef ESP32S3
#define MODEL athrill_device_esp32s3_systimer_model
#define DATE_RESET 0x2012251
#else
#define MODEL athrill_device_esp32c3_systimer_model
#define DATE_RESET 0x2006171
#endif

#define BASE 0x60023000U
#define HZ 16000000U
#define WRAP (1ULL << 52)
#define LIMIT (WRAP / 2 - 1)
#define PERIOD 0x40000000U
#define LATCH 0x40000000U
#define ACCESS(word, size) ((uint32)(4U * (word)) | ((uint64)(size) << 32))

static const uint64 rates[] = {160000000, 100000000, 1000000, 3, 160000000, 1000000000};
static const AthrillDeviceModelOps *const model = &MODEL;

typedef struct {
	void *timer;
	unsigned config;
	uint64 clock;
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
	part_output(line.value < 3 ? 'a' + line.value : 'x', level);
	return 0;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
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
	*size = 0x100;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;

	*data = rates;
	if (!strcmp(name, "clock-frequency")) {
		*size = 4;
		return 0;
	}
	if (w->config != PLAIN && !strcmp(name, "interrupts")) {
		*size = 12;
		return 0;
	}
	return -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	*value = HZ;
	return index || strcmp(name, "clock-frequency") ? -1 : 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = context;

	line->value = index;
	return name || index >= 3 || w->config == PLAIN ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.end_batch = end_batch
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake
	};
	World *w = calloc(1, sizeof(*w));
	AthrillDeviceNode node = {.path = "/timer", .ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	(void)restoring;
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	if (model->create(&create, &w->timer) || model->connect(w->timer, &connect) || model->reset(w->timer)) {
		part_fail("the model does not start");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->timer);
	free(world);
}

static void *instance(void *world)
{
	return ((World *)world)->timer;
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 result;
	AthrillDeviceTickResult tick = {0};

	w->clock = clock;
	switch (event->op) {
	case READ:
		return model->mmio->read(w->timer, address, size, &result) ? UINT64_MAX : result;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->timer, address, size, event->b);
	case RESET:
		return (uint64)(int64_t)model->reset(w->timer);
	default:
		if (model->tick(w->timer, clock, &tick) || tick.contract != ATHRILL_DEVICE_TICK_DEADLINE || !tick.can_skip) {
			part_fail("a wrong tick");
		}
		return tick.next_event_interval;
	}
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) \
	X(B01) X(T01) X(T02) X(T03)
PART_LINES(LINES);

/* F keeps the register words in address order. Each alarm has its own
 * copy of the period and target taken at the time of the load. */
typedef struct {
	uint32 word[64], irq;
	uint64 off[2], alarm[3];
	uint32 step[3];
	std_bool armed[3];
	unsigned config;
	uint64 clock;
} F;

static uint64 pair(const F *f, unsigned word)
{
	return ((uint64)f->word[word] << 32) + f->word[word + 1];
}

static uint64 ticks(const F *f, uint64 t)
{
	uint64 rate = rates[f->config];

	return (t / rate * HZ + t % rate * HZ / rate) % WRAP;
}

static uint64 count(const F *f, unsigned n, uint64 t)
{
	return (f->word[CONF] >> (30 - n)) & 1U ? (f->off[n] + ticks(f, t)) % WRAP : f->off[n];
}

static unsigned unit(const F *f, unsigned x)
{
	return f->word[MODE0 + x] >> 31;
}

static std_bool works(const F *f, unsigned x)
{
	return (f->word[CONF] >> (24 - x)) & 1U;
}

static uint64 passed(const F *f, unsigned x, uint64 t)
{
	return (WRAP + count(f, unit(f, x), t) - f->alarm[x]) % WRAP;
}

static void tell(F *f)
{
	uint32 old = f->irq;

	f->irq = f->word[RAW] & f->word[ENA];
	for (unsigned x = 0; x < 3; x++) {
		if (f->config != PLAIN && ((old ^ f->irq) >> x & 1U)) {
			part_output('a' + x, f->irq >> x & 1U);
		}
	}
}

static void reset(F *f)
{
	L(Z01);
	unsigned config = f->config;
	uint32 irq = f->irq;

	*f = (F){.config = config, .irq = irq};
	f->word[CONF] = 0x46000000U;
	f->word[DATE] = DATE_RESET;
	tell(f);
	part_output('e', 0);
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	reset(f);
}

static uint32 read_word(const F *f, unsigned word)
{
	if (word == OP0 || word == OP1) {
		L(Q01);
		return 1U << 29;
	}
	if (word == ST) {
		L(Q01);
		return f->word[RAW] & f->word[ENA];
	}
	if (word < COMP0 || word == ENA || word == RAW || word == DATE) {
		L(Q01);
		return f->word[word];
	}
#ifdef ESP32S3
	if (word >= REAL0 && word < REAL_END) {
		L(Q01);
		uint64 alarm = f->alarm[(word - REAL0) / 2];

		return (word - REAL0) % 2 ? alarm >> 32 : alarm;
	}
#endif
	L(Q02);
	return 0;
}

static void begin(F *f, unsigned x, uint64 t)
{
	L(B01);
	if (f->word[MODE0 + x] & PERIOD) {
		f->alarm[x] = (count(f, unit(f, x), t) + f->step[x]) % WRAP;
		f->armed[x] = f->step[x] > 0;
	}
}

static void write_word(F *f, unsigned word, uint32 value, uint64 t)
{
	uint32 old = f->word[word];

	if (word == CONF) {
		L(W01);
		for (unsigned n = 0; n < 2; n++) {
			uint32 bit = 1U << (30 - n);

			if ((old & bit) && !(value & bit)) {
				f->off[n] = count(f, n, t);
			}
			if (!(old & bit) && (value & bit)) {
				f->off[n] = (WRAP + f->off[n] - ticks(f, t)) % WRAP;
			}
		}
		f->word[CONF] = value & 0xffc00001U;
		for (unsigned x = 0; x < 3; x++) {
			if (works(f, x) && !(old & (1U << (24 - x)))) {
				begin(f, x, t);
			}
		}
	} else if (word == OP0 || word == OP1) {
		L(W02);
		if (value & LATCH) {
			unsigned n = word - OP0;
			uint64 current = count(f, n, t);

			f->word[VALUE0 + 2 * n] = current >> 32;
			f->word[VALUE0 + 2 * n + 1] = current;
		}
	} else if (word >= LOAD0 && word < MODE0) {
		L(W03);
		f->word[word] = word % 2 ? value & 0xfffffU : value;
	} else if (word == UNIT0 || word == UNIT1) {
		L(W04);
		if (value & 1) {
			unsigned n = word - UNIT0;
			uint64 delta = pair(f, LOAD0 + 2 * n) + WRAP - count(f, n, t);

			f->off[n] = (f->off[n] + delta) % WRAP;
		}
	} else if (word >= MODE0 && word <= MODE2) {
		L(W05);
		unsigned x = word - MODE0;

		f->word[word] = value & 0xc3ffffffU;
		if (!(old & PERIOD) && (value & PERIOD)) {
			begin(f, x, t);
		}
		if ((old & PERIOD) && !(value & PERIOD)) {
			f->alarm[x] = pair(f, TARGET0 + 2 * x);
			f->armed[x] = FALSE;
		}
	} else if (word >= COMP0 && word <= COMP2) {
		L(W06);
		if (value & 1) {
			unsigned x = word - COMP0;

			f->step[x] = f->word[MODE0 + x] % (1U << 26);
			f->alarm[x] = pair(f, TARGET0 + 2 * x);
			f->armed[x] = TRUE;
			if (f->word[MODE0 + x] & PERIOD) {
				begin(f, x, t);
			}
		}
	} else if (word == ENA || word == RAW || word == CLR || word == DATE) {
		L(W07);
		if (word == ENA) {
			f->word[ENA] = value % 8;
		} else if (word == DATE) {
			f->word[DATE] = value;
		} else {
			f->word[RAW] &= ~value;
		}
	} else {
		L(W08);
	}
}

static void update(F *f, uint64 t)
{
	L(T01);
	for (unsigned x = 0; x < 3; x++) {
		if (f->armed[x] && works(f, x) && passed(f, x, t) < LIMIT) {
			f->word[RAW] |= 1U << x;
			if (f->word[MODE0 + x] & PERIOD) {
				uint64 periods = passed(f, x, t) / f->step[x] + 1;

				f->alarm[x] = (f->alarm[x] + f->step[x] * periods) % WRAP;
			} else {
				f->armed[x] = FALSE;
			}
		}
	}
	L(T02);
	tell(f);
}

/* Find the first crossing by bisection within a second. Each full
 * second advances the counter by HZ at any starting clock. */
static uint64 due(const void *context)
{
	const F *f = context;
	uint64 rate = rates[f->config];
	uint64 next = PART_NO_CLOCK;

	for (unsigned x = 0; x < 3; x++) {
		if (!f->armed[x] || !works(f, x) || !(f->word[CONF] & (1U << (30 - unit(f, x))))) {
			continue;
		}
		uint64 distance = WRAP - passed(f, x, f->clock);
		uint64 seconds = (distance - 1) / HZ;
		uint64 start = f->clock + seconds * rate;
		uint64 low = 0;
		uint64 high = rate;

		if (seconds > (UINT64_MAX - f->clock) / rate) {
			continue;
		}
		if (high > UINT64_MAX - start) {
			high = UINT64_MAX - start;
		}
		while (low + 1 < high) {
			uint64 mid = (low + high) / 2;

			if (passed(f, x, start + mid) < LIMIT) {
				high = mid;
			} else {
				low = mid;
			}
		}
		if (start + high < next && passed(f, x, start + high) < LIMIT) {
			next = start + high;
		}
	}
	return next;
}

static uint64 formula(void *context, const PartEvent *event, uint64 t, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;

	(void)known;
	f->clock = t;
	if (event->op == RESET) {
		reset(f);
		return 0;
	}
	if (event->op == TICK) {
		update(f, t);
		L(T03);
		uint64 next = due(f);

		return next == PART_NO_CLOCK ? next : next - t;
	}
	if (event->a >> 32 != 4 || offset % 4 || offset >= 0x100) {
		L(A01);
		return UINT64_MAX;
	}
	if (event->op == READ) {
		return read_word(f, offset / 4);
	}
	write_word(f, offset / 4, event->b, t);
	update(f, t);
	part_output('e', 0);
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "conf", f->word[CONF]);
	for (unsigned n = 0; n < 2; n++) {
		part_x(to, "load", pair(f, LOAD0 + 2 * n));
		part_x(to, "kept", pair(f, VALUE0 + 2 * n));
		part_x(to, "off", f->off[n]);
	}
	for (unsigned i = 0; i < 3; i++) {
		part_x(to, "target", pair(f, TARGET0 + 2 * i));
		part_x(to, "tconf", f->word[MODE0 + i]);
		part_x(to, "alarm", f->alarm[i]);
		part_x(to, "step", f->step[i]);
		part_x(to, "armed", f->armed[i]);
	}
	part_x(to, "ena", f->word[ENA]);
	part_x(to, "raw", f->word[RAW]);
	part_x(to, "date", f->word[DATE]);
	part_x(to, "irq", f->irq);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	static const char *const mode[] = {"tconf[0]", "tconf[1]", "tconf[2]"};
	static const char *const step[] = {"step[0]", "step[1]", "step[2]"};
	static const char *const armed[] = {"armed[0]", "armed[1]", "armed[2]"};

	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "irq") == (part_value(saved, "raw") & part_value(saved, "ena")), "C01");
	for (unsigned i = 0; i < 3; i++) {
		std_bool periodic = (part_value(saved, mode[i]) & PERIOD) != 0;

		PART_CHECK(!part_value(saved, armed[i]) || !periodic || part_value(saved, step[i]) > 0, "C02");
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 conf[] = {0, 0x46000000, 0x67c00000, 0x47c00000, 0x27c00000, 0xffffffff};
	static const uint32 modes[] = {0, 1, PERIOD, PERIOD | 1, PERIOD | 17, 0x80000000U, 0xc0000010U, UINT32_MAX};
	static const uint32 data[] = {0, 1, 2, 3, 7, 9, 0x7ffff, 0x80000, 0xfffff, UINT32_MAX};
	static const uint32 sizes[] = {1, 2, 4, 4, 4, 4, 8};
	const F *f = context;
	unsigned choice = part_random(random, 100);
	unsigned n = part_random(random, 2);
	unsigned x = part_random(random, 3);
	unsigned word = part_random(random, 64);
	uint32 value = PART_PICK(random, data);

	if (choice < 10) {
		return (PartEvent){TICK, 0, 0};
	}
	if (choice < 20) {
		return (PartEvent){READ, ACCESS(word, 4), 0};
	}
	if (choice < 30) {
		word = CONF;
		value = PART_PICK(random, conf);
	} else if (choice < 40) {
		word = MODE0 + x;
		value = PART_PICK(random, modes);
	} else if (choice < 50) {
		word = COMP0 + x;
		value = 1;
	} else if (choice < 60) {
		word = OP0 + n;
		value = LATCH;
	} else if (choice < 65) {
		word = UNIT0 + n;
		value = 1;
	} else if (choice < 75) {
		word = TARGET0 + 2 * x + 1;
		value = count(f, unit(f, x), f->clock) + part_random(random, 100);
	} else if (choice < 85) {
		word = LOAD0 + 2 * n + part_random(random, 2);
	} else if (choice < 95) {
		word = ENA + part_random(random, 3);
	} else {
		return (PartEvent){WRITE, ACCESS(word, PART_PICK(random, sizes)), value};
	}
	return (PartEvent){WRITE, ACCESS(word, 4), value};
}

#define R(word, value) {0, {READ, ACCESS(word, 4), 0}, value, ""}
#define W(word, value) {0, {WRITE, ACCESS(word, 4), value}, 0, "e0"}
#define WI(word, value, outputs) {0, {WRITE, ACCESS(word, 4), value}, 0, outputs}
#define T(wait, next, outputs) {wait, {TICK, 0, 0}, next, outputs}
#define BAD(op, offset, size) {0, {op, (uint32)(offset) | ((uint64)(size) << 32), 1}, -1, ""}
#define LATCH0(value) W(OP0, LATCH), R(VALUE0, (value) >> 32), R(VALUE0 + 1, (uint32)(value))

static const PartStep f01[] = {
	W(CONF, 0x46c00000), W(ENA, 7), WI(COMP1, 1, "b1 e0"), WI(COMP2, 1, "c1 e0"),
	{0, {RESET, 0, 0}, 0, "b0 c0 e0"},
	R(CONF, 0x46000000), R(OP0, 0x20000000), R(OP1, 0x20000000),
	R(LOAD0, 0), R(LOAD0 + 1, 0), R(LOAD1, 0), R(LOAD1 + 1, 0),
	R(TARGET0, 0), R(TARGET0 + 1, 0), R(TARGET1, 0), R(TARGET1 + 1, 0), R(TARGET2, 0), R(TARGET2 + 1, 0),
	R(MODE0, 0), R(MODE1, 0), R(MODE2, 0), R(VALUE0, 0), R(VALUE0 + 1, 0), R(VALUE1, 0), R(VALUE1 + 1, 0),
	R(COMP0, 0), R(COMP1, 0), R(COMP2, 0), R(UNIT0, 0), R(UNIT1, 0),
	R(ENA, 0), R(RAW, 0), R(CLR, 0), R(ST, 0), R(DATE, DATE_RESET),
	BAD(READ, 0, 0), BAD(READ, 0, 1), BAD(WRITE, 0, 2), BAD(READ, 0, 3), BAD(WRITE, 0, 8),
	BAD(READ, 1, 4), BAD(WRITE, 2, 4), BAD(READ, 3, 4), BAD(READ, -4, 4), BAD(WRITE, 0x100, 4),
	BAD(READ, 0x1000, 4), T(0, -1, "")
};

static PartStep f02[128];

static void fill_f02(void)
{
	static const uint32 expected[64] = {
		[CONF] = 0xffc00001, [OP0] = 0x20000000, [OP1] = 0x20000000,
		[LOAD0] = 0xfffff, [LOAD0 + 1] = UINT32_MAX, [LOAD1] = 0xfffff, [LOAD1 + 1] = UINT32_MAX,
		[TARGET0] = 0xfffff, [TARGET0 + 1] = UINT32_MAX, [TARGET1] = 0xfffff, [TARGET1 + 1] = UINT32_MAX,
		[TARGET2] = 0xfffff, [TARGET2 + 1] = UINT32_MAX,
		[MODE0] = 0xc3ffffff, [MODE1] = 0xc3ffffff, [MODE2] = 0xc3ffffff, [ENA] = 7, [DATE] = UINT32_MAX,
#ifdef ESP32S3
		/* the period, from the time when it was loaded */
		[REAL0] = 0x3ffffff, [REAL0 + 2] = 0x3ffffff, [REAL0 + 4] = 0x3ffffff
#endif
	};

	for (unsigned i = 0; i < 64; i++) {
		f02[2 * i] = (PartStep)W(i, UINT32_MAX);
		f02[2 * i + 1] = (PartStep)R(i, expected[i]);
	}
}

#define DAY(rate, microsecond, count) \
	T(microsecond, -1, ""), LATCH0(count), T((rate) - (microsecond), -1, ""), LATCH0(16000000ULL), \
	T(86399ULL * (rate), -1, ""), LATCH0(1382400000000ULL)

static const PartStep f03[] = {DAY(160000000, 160, 16ULL)};
static const PartStep f03_fractional[] = {DAY(100000000, 100, 16ULL)};
static const PartStep f03_slow[] = {DAY(1000000, 1, 16ULL)};
static const PartStep f03_three[] = {
	DAY(3, 0, 0ULL), T(1, -1, ""), LATCH0(1382405333333ULL), T(1, -1, ""), LATCH0(1382410666666ULL)
};

static const PartStep f04[] = {
	T(15, -1, ""), LATCH0(1ULL), W(CONF, 0), T(20, -1, ""), LATCH0(1ULL),
	W(LOAD0 + 1, 42), W(UNIT0, 1), T(10, -1, ""), LATCH0(42ULL),
	W(CONF, 0x40000000), T(5, -1, ""), LATCH0(43ULL),
	W(LOAD0, 0xfffff), W(LOAD0 + 1, 0xffffffff), W(UNIT0, 1), LATCH0(WRAP - 1),
	T(10, -1, ""), LATCH0(0ULL), W(OP0, 0), T(10, -1, ""), R(VALUE0 + 1, 0)
};

static const PartStep f05[] = {
	W(CONF, 0x46800000), W(ENA, 2), W(TARGET1 + 1, 2), W(COMP1, 1), T(0, 20, ""), T(19, 1, ""),
	T(1, -1, "b1"), WI(CLR, 2, "b0 e0"), WI(COMP1, 1, "b1 e0"), WI(CLR, 2, "b0 e0"),
	W(TARGET1 + 1, 1), WI(COMP1, 1, "b1 e0"), WI(CLR, 2, "b0 e0"),
	W(LOAD0, 0x7ffff), W(LOAD0 + 1, 0xffffffff), W(UNIT0, 1), WI(COMP1, 1, "b1 e0"),
	WI(CLR, 2, "b0 e0"), W(TARGET1 + 1, 0), W(COMP1, 1),
	T(0, (WRAP - LIMIT) * 10, ""), T((WRAP - LIMIT) * 10 - 1, 1, ""), T(1, -1, "b1")
};

static const PartStep f06[] = {
	W(CONF, 0x46800000), W(TARGET1 + 1, 1), W(COMP1, 1), T(10, -1, ""), R(RAW, 2), W(CLR, 2),
	T(100, -1, ""), R(RAW, 0), W(TARGET1 + 1, 20), T(100, -1, ""), R(RAW, 0),
	W(COMP1, 1), R(RAW, 2), W(CLR, 2), W(COMP1, 2), R(RAW, 0)
};

#define PERIOD_TEST(period) \
	W(CONF, 0x46800000), W(MODE1, PERIOD | (period)), W(COMP1, 1), W(ENA, 2), T(0, 10ULL * (period), ""), \
	T(10ULL * (period), 10ULL * (period), "b1"), WI(CLR, 2, "b0 e0"), \
	T(30ULL * (period) + 7, 10ULL * (period) - 7, "b1"), WI(CLR, 2, "b0 e0"), \
	T(10ULL * (period) - 7, 10ULL * (period), "b1")

static const PartStep f07[] = {PERIOD_TEST(1)};
static const PartStep f07_long[] = {PERIOD_TEST(160000)};
static const PartStep f07_max[] = {PERIOD_TEST(0x3ffffff)};
static const PartStep f07_fractional[] = {
	W(CONF, 0x46800000), W(MODE1, PERIOD | 1), W(COMP1, 1), T(0, 7, ""), T(6, 1, ""), T(1, 6, ""),
	W(CLR, 2), T(6, 6, ""), T(6, 6, ""), T(6, 7, ""), T(7, 6, "")
};

static const PartStep f08[] = {
	W(CONF, 0x46800000), W(MODE1, PERIOD), W(COMP1, 1), T(500, -1, ""), R(RAW, 0),
	W(MODE1, PERIOD | 1), T(500, -1, ""), R(RAW, 0), W(COMP1, 1), T(10, 10, ""),
	W(CLR, 2), W(MODE1, PERIOD), W(COMP1, 1), T(100, -1, ""), R(RAW, 0)
};

static const PartStep f09[] = {
	W(CONF, 0x46800000), W(MODE1, PERIOD | 4), W(COMP1, 1), T(10, 30, ""), W(MODE1, PERIOD | 7),
	T(30, 40, ""), W(CLR, 2), T(40, 40, ""), W(CLR, 2),
	W(COMP1, 1), T(0, 70, ""), T(70, 70, ""), W(CLR, 2), W(MODE1, 0),
	T(100, -1, ""), R(RAW, 0)
};

static const PartStep f10[] = {
	W(MODE0, 5), W(COMP0, 1), T(10, -1, ""), W(MODE0, PERIOD | 5), T(10, -1, ""),
	W(CONF, 0x47000000), W(ENA, 1), T(0, 50, ""), T(50, 50, "a1"), WI(CLR, 1, "a0 e0"),
	W(MODE0, 5), W(TARGET0 + 1, 20), W(COMP0, 1), T(10, 120, ""), W(MODE0, PERIOD | 5), T(0, 50, ""),
	T(50, 50, "a1"), WI(CLR, 1, "a0 e0"), W(MODE0, PERIOD | 3), T(10, 40, ""),
	W(COMP0, 1), T(0, 30, ""), T(30, 30, "a1")
};

static const PartStep f11[] = {
	W(CONF, 0x26c00000), W(MODE1, 0x80000000), W(TARGET1 + 1, 2), W(COMP1, 1),
	T(10, 10, ""), LATCH0(0ULL), W(OP1, LATCH), R(VALUE1 + 1, 1), T(10, -1, ""), R(RAW, 2),
	W(TARGET2 + 1, 3), W(COMP2, 1), T(30, -1, ""), R(RAW, 2),
	W(LOAD0 + 1, 3), W(UNIT0, 1), R(RAW, 6), LATCH0(3ULL)
};

static const PartStep f12[] = {
	W(CONF, 0x46800000), W(MODE1, PERIOD | 6), W(COMP1, 1), W(ENA, 2), T(20, 40, ""),
	W(LOAD0 + 1, 20), WI(UNIT0, 1, "b1 e0"), WI(CLR, 2, "b0 e0"), T(0, 40, ""),
	T(40, 60, "b1"), WI(CLR, 2, "b0 e0"), W(LOAD0 + 1, 22), W(UNIT0, 1),
	T(0, 80, ""), T(80, 60, "b1")
};

static const PartStep f13[] = {
	W(CONF, 0x47c00000), W(COMP0, 1), W(COMP1, 1), W(COMP2, 1), R(RAW, 7), R(ST, 0),
	WI(ENA, 7, "a1 b1 c1 e0"), R(ST, 7), WI(RAW, 2, "b0 e0"), R(ST, 5),
	WI(CLR, 5, "a0 c0 e0"), R(ST, 0), R(RAW, 0), WI(COMP2, 1, "c1 e0"),
	WI(ENA, 0, "c0 e0"), R(RAW, 4), R(ST, 0)
};

static const PartStep f14[] = {
	W(CONF, 0x46800000), W(ENA, 7), W(TARGET1 + 1, 1), W(COMP1, 1), T(9, 1, ""), T(1, -1, ""),
	R(ST, 2), W(CLR, 2), R(ST, 0)
};

#ifdef ESP32S3
static const PartStep f15[] = {
	W(CONF, 0x46800000), W(TARGET1, 0x12345), W(TARGET1 + 1, 0x89abcdef), R(REAL0 + 2, 0), R(REAL0 + 3, 0),
	W(COMP1, 1), R(REAL0 + 2, 0x89abcdef), R(REAL0 + 3, 0x12345), W(TARGET1 + 1, 1), R(REAL0 + 2, 0x89abcdef),
	W(MODE1, PERIOD | 4), W(COMP1, 1), R(REAL0 + 2, 4), R(REAL0 + 3, 0), T(40, 40, ""), R(REAL0 + 2, 8),
	T(90, 30, ""), R(REAL0 + 2, 16), W(MODE1, 0), R(REAL0 + 2, 1), R(REAL0 + 3, 0x12345),
	R(REAL0, 0), R(REAL0 + 1, 0), R(REAL0 + 4, 0), R(REAL0 + 5, 0)
};
#endif

static const PartStep longest[] = {
	W(CONF, 0x46800000), W(TARGET1, 0x7ffff), W(TARGET1 + 1, 0xffffffff), W(COMP1, 1),
	T(0, 140737488355327938ULL, ""), T(140737488355327937ULL, 1, ""),
	T(1, -1, ""), LATCH0(LIMIT), R(RAW, 2)
};

static const PartStep near_end[] = {
	T(UINT64_MAX - 9, -1, ""), W(OP0, LATCH), W(CONF, 0x46800000), W(MODE1, PERIOD | 1), W(COMP1, 1), T(0, -1, "")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", FAST, f01), PART_SCRIPT("F02", FAST, f02), PART_SCRIPT("F03", FAST, f03),
	PART_SCRIPT("F03 fractional", FRACTIONAL, f03_fractional), PART_SCRIPT("F03 slow", SLOW, f03_slow),
	PART_SCRIPT("F03 three", THREE, f03_three), PART_SCRIPT("F04", FAST, f04), PART_SCRIPT("F05", FAST, f05),
	PART_SCRIPT("F06", FAST, f06), PART_SCRIPT("F07", FAST, f07), PART_SCRIPT("F07 long", FAST, f07_long),
	PART_SCRIPT("F07 maximum", FAST, f07_max), PART_SCRIPT("F07 fractional", FRACTIONAL, f07_fractional),
	PART_SCRIPT("F08", FAST, f08), PART_SCRIPT("F09", FAST, f09), PART_SCRIPT("F10", FAST, f10),
	PART_SCRIPT("F11", FAST, f11), PART_SCRIPT("F12", FAST, f12), PART_SCRIPT("F13", FAST, f13),
#ifdef ESP32S3
	PART_SCRIPT("F15", FAST, f15),
#endif
	PART_SCRIPT("F14", PLAIN, f14), PART_SCRIPT("Longest deadline", LONG, longest),
	PART_SCRIPT("End of time", LONG, near_end)
};

static std_bool stopped(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return !(f->word[CONF] & (1U << 30)) && f->off[0] != 0;
}

static std_bool one_each(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->armed[2] && !f->armed[1] && (f->word[RAW] & 2) && !(f->word[RAW] & 4);
}

static std_bool periodic(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	return f->armed[1] && (f->word[MODE1] & PERIOD) && works(f, 1) && passed(f, 1, t) >= LIMIT;
}

static std_bool pending(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->word[RAW] && !f->word[ENA];
}

static const PartMoment moments[] = {
	{"Stopped counter", stopped}, {"One alarm to come and one passed", one_each},
	{"Period under way", periodic}, {"Raw without enable", pending}
};

static std_bool idle(const void *context)
{
	const F *f = context;

	return !f->irq;
}

static std_bool repeating(const void *context)
{
	const F *f = context;

	return f->armed[1] && (f->word[MODE1] & PERIOD);
}

static const PartBad bad[] = {
	{"C01", "irq", 1, idle}, {"C02", "step[1]", 0, repeating}
};

int main(int argc, char **argv)
{
	static const char *const each[] = {"load", "kept", "off", "target", "tconf", "alarm", "step", "armed", NULL};
	static const uint32 waits[] = {0, 1, 2, 6, 7, 10, 11, 25, 100, 10000, 1000000};
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-systimer",
#else
		.name = "esp32s3-systimer",
#endif
		.state = model->state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each
	};

	fill_f02();
	return part_check_main(&check, argc, argv);
}
