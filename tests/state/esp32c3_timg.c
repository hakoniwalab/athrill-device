/* docs/design/state/esp32c3-timg.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 *
 * esp32s3_timg.c includes this file for the ESP32-S3, with ESP32S3 defined.
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, TICK, RESET };
enum { FAST, FRACTIONAL, BOOT, PLAIN, CRYSTAL, LONG, LINKED, CONFIG_COUNT };
enum {
	CONF, LO, HI, UPDATE, ALARM, ALARM_HI, LOAD, LOAD_HI, APPLY, SECOND,	/* the second timer has the same ones */
	WC = 18, PRE, H0, H1, H2, H3, FEED, KEY, CAL, CAL1, ENA, RAW, ST, CLR, CAL2,
	DATE = 62, CLK
};

#ifdef ESP32S3
#define MODEL athrill_device_esp32s3_timg_model
enum { TIMERS = 2 };
#define DATE_RESET 0x2003071U
#define CLK_RESET 0U
#define CLK_MASK 0x80000000U
#define GATED 0
#define DIVIDER_RESET 0U
#define WC_MASK 0xff9ff000U
#define WL "c"		/* the watchdog's line */
#define FIRST(name) name "[0]"
#else
#define MODEL athrill_device_esp32c3_timg_model
enum { TIMERS = 1 };
#define DATE_RESET 0x2006191U
#define CLK_RESET 0x60000000U
#define CLK_MASK 0xe0000000U
#define GATED 1		/* REGCLK switches the clocks */
#define DIVIDER_RESET 0x1000U
#define WC_MASK 0xffbff000U
#define WL "b"
#define FIRST(name) name
#endif
#define WDT (1U << TIMERS)
#define ALL (2U * WDT - 1U)

#define BASE 0x6001f000U
#define WRAP (1ULL << 54)
#define HALF (WRAP / 2)
#define ACCESS(word, size) ((uint32)(4U * (word)) | ((uint64)(size) << 32))
#define RUN 0x80000000U
#define UP 0x40000000U
#define ALARM_ON 0x400U
#define UNLOCK 0x50d83aa1U

static const uint64 rates[] = {160000000, 100000000, 160000000, 160000000, 160000000, 1000000000, 160000000};
static const uint32 clocks[] = {80000000, 40000000, 136000, 68359, 32768};
static const AthrillDeviceModelOps *const model = &MODEL;

typedef struct {
	AthrillDeviceTargetOps ops;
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
	part_output(line.value <= TIMERS ? 'a' + line.value : 'x', level);
	return 0;
}

static void reset_machine(void *context, uint32 reason)
{
	(void)context;
	if (reason) {
		part_fail("wrong reset reason");
	}
	part_output('r', 1);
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

	*data = clocks;
	if (!strcmp(name, "athrill,clock-frequencies")) {
		*size = sizeof(clocks);
		return 0;
	}
	if (w->config == LINKED && !strcmp(name, "athrill,reset-controller")) {
		*size = 4;
		return 0;
	}
	if (w->config == LINKED && !strcmp(name, "athrill,reset-causes")) {
		*size = 8;
		return 0;
	}
	if (w->config == BOOT && !strcmp(name, "athrill,flash-boot-protection")) {
		*size = 0;
		return 0;
	}
	if (w->config != PLAIN && !strcmp(name, "interrupts")) {
		*size = 4 * (TIMERS + 1);
		return 0;
	}
	return -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = context;

	if (w->config == LINKED && index < 2 && !strcmp(name, "athrill,reset-causes")) {
		*value = index ? 7 : 11;
		return 0;
	}
	if (index >= 5 || strcmp(name, "athrill,clock-frequencies")) {
		return -1;
	}
	*value = index == 4 && w->config != CRYSTAL ? 0 : clocks[index];
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = context;

	line->value = index;
	return name || index > TIMERS || w->config == PLAIN ? -1 : 0;
}

static sint32 request(void *context, uint32 cause)
{
	end_batch(context);
	part_output('r', cause);
	return 0;
}

static sint32 controller(void *context, const char *property, AthrillDeviceResetController *out)
{
	static const AthrillDeviceResetControllerOps ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(ops), request
	};

	*out = (AthrillDeviceResetController){&ops, context};
	return strcmp(property, "athrill,reset-controller") ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.end_batch = end_batch, .request_system_reset = reset_machine
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_interrupt = interrupt, .request_tick = wake, .get_reset_controller = controller
	};
	World *w = calloc(1, sizeof(*w));
	AthrillDeviceNode node = {.path = "/timer", .ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&w->ops, w, &node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	(void)restoring;
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	w->ops = target;
	if (config == PLAIN) {
		w->ops.abi_minor = 22;
	}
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

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(W01) X(W02) X(W03) X(W04) X(W05) \
	X(W06) X(W07) X(W08) X(W09) X(W10) X(M01) X(T01) X(T02) X(T03) X(T04) X(T05)
PART_LINES(LINES);

/* The register image uses word indices. The timer and watchdog keep
 * their own starting clocks, even when reads come after a deadline. */
typedef struct {
	uint32 reg[64], irq, stage, past, mode, value;
	uint64 val[TIMERS], at[TIMERS], from, ends, clock;
	unsigned config;
	std_bool waiting;
	std_bool asked;	/* the last update asked for a reset */
} F;

static uint64 pair(const F *f, unsigned index)
{
	return f->reg[index] + ((uint64)f->reg[index + 1] << 32);
}

/* The word of timer i */
static uint32 word_of(const F *f, unsigned i, unsigned index)
{
	return f->reg[SECOND * i + index];
}

static std_bool runs(const F *f, unsigned i)
{
	return (word_of(f, i, CONF) >> 31) && (!GATED || (f->reg[CLK] & UP));
}

static std_bool protected_boot(const F *f)
{
	return f->config == BOOT && (f->reg[WC] & 0x4000);
}

static std_bool wruns(const F *f)
{
	return !f->waiting && ((f->reg[WC] >> 31) || protected_boot(f)) && (!GATED || (f->reg[CLK] & 0x20000000));
}

/* Which counter: a timer, or this */
enum { WATCHDOG = TIMERS };

static uint32 frequency(const F *f, unsigned which)
{
	return clocks[which == WATCHDOG ? (f->reg[WC] >> 21) % 2 : (word_of(f, which, CONF) >> 9) % 2];
}

static uint32 divisor(const F *f, unsigned which)
{
	uint32 d = which == WATCHDOG ? f->reg[PRE] >> 16 : (word_of(f, which, CONF) >> 13) % 65536;

	if (!d) {
		return 65536;
	}
	return d == 1 && which != WATCHDOG ? 2 : d;
}

/* Each block of d seconds contributes exactly frequency counts.
 * The reference rates are at most 1 GHz. */
static uint64 n(const F *f, uint64 elapsed, unsigned which)
{
	uint64 rate = rates[f->config];
	uint64 d = divisor(f, which);
	uint64 hz = frequency(f, which);
	uint64 block = rate * d;
	uint64 tail = elapsed % block;
	uint64 units = (tail / rate) * hz + (tail % rate) * hz / rate;

	return elapsed / block * hz + units / d;
}

/* Search the first clock with the required number of counts. */
static uint64 first(const F *f, uint64 start, uint64 k, unsigned which)
{
	uint64 block = rates[f->config] * divisor(f, which);
	uint64 hz = frequency(f, which);
	uint64 whole = k / hz;

	if (whole > (UINT64_MAX - start) / block) {
		return PART_NO_CLOCK;
	}
	uint64 low = whole * block;
	uint64 high = low + (block < UINT64_MAX - start - low ? block : UINT64_MAX - start - low);

	if (n(f, low, which) == k) {
		return start + low;
	}
	if (n(f, high, which) < k) {
		return PART_NO_CLOCK;
	}
	while (high - low > 1) {
		uint64 mid = low + (high - low) / 2;

		if (n(f, mid, which) < k) {
			low = mid;
		} else {
			high = mid;
		}
	}
	return start + high;
}

static uint64 current(const F *f, unsigned i)
{
	if (!runs(f, i)) {
		return f->val[i];
	}
	uint64 delta = n(f, f->clock - f->at[i], i) % WRAP;

	return (f->val[i] + ((word_of(f, i, CONF) & UP) ? delta : WRAP - delta)) % WRAP;
}

static uint64 passed(const F *f, unsigned i, uint64 count)
{
	uint64 alarm = pair(f, SECOND * i + ALARM);

	return (WRAP + ((word_of(f, i, CONF) & UP) ? count - alarm : alarm - count)) % WRAP;
}

static uint64 c1(const F *f)
{
	unsigned select = (f->reg[CAL] >> 13) % 4;

	if (select == 3 || (select == 2 && f->config != CRYSTAL)) {
		return 0;
	}
	return (uint64)((f->reg[CAL] >> 16) % 32768) * clocks[1] / clocks[2 + select];
}

static void tell(F *f)
{
	uint32 old = f->irq;

	f->irq = f->reg[ENA] & f->reg[RAW];
	for (unsigned i = 0; i <= TIMERS; i++) {
		if (f->config != PLAIN && ((old ^ f->irq) & (1U << i))) {
			part_output('a' + i, (f->irq >> i) % 2);
		}
	}
}

static void reset(F *f)
{
	L(Z01);
	*f = (F){.config = f->config, .irq = f->irq, .clock = f->clock, .from = f->clock};
	for (unsigned i = 0; i < TIMERS; i++) {
		f->reg[SECOND * i + CONF] = 0x60002000;
	}
	f->reg[WC] = 0x4c000;
	f->reg[PRE] = 0x10000;
	f->reg[H0] = 0x18cba80;
	f->reg[H1] = 0x7ffffff;
	f->reg[H2] = 0xfffff;
	f->reg[H3] = 0xfffff;
	f->reg[KEY] = UNLOCK;
	f->reg[CAL] = 0x13000;
	f->reg[CAL2] = 0xffffff98;
	f->reg[CLK] = CLK_RESET;
	f->reg[DATE] = DATE_RESET;
	f->mode = 2;
	f->value = c1(f);
	tell(f);
	part_output('e', 0);
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	reset(f);
}

static uint32 read_word(const F *f, unsigned index)
{
	if (index < SECOND * TIMERS && index % SECOND >= LO && index % SECOND <= UPDATE) {
		L(Q01);
		return f->reg[index];
	}
	switch (index) {
	case RAW:
		L(Q01);
		return f->reg[index];
	case ST:
		L(Q01);
		return f->reg[RAW] & f->reg[ENA];
	case CAL:
		L(Q02);
		return f->reg[CAL] + (f->mode == 2 ? 32768 : 0);
	case CAL1:
		L(Q02);
		return f->value * 128 + (f->mode == 2 && (f->reg[CAL] & 4096));
	case CAL2:
		L(Q02);
		return f->reg[CAL2] + (f->mode == 3);
	default:
		L(Q03);
		return f->reg[index];
	}
}

static void measure(F *f)
{
	L(M01);
	uint64 periods = c1(f);
	uint32 limit = f->reg[CAL2] / 128;

	f->mode = 1;
	f->value = periods <= limit ? periods : 0;
	uint64 cycles = f->value ? f->value : limit;
	uint64 product = cycles * rates[f->config];
	uint64 delay = (product + clocks[1] - 1) / clocks[1];

	f->ends = delay > UINT64_MAX - f->clock ? PART_NO_CLOCK : f->clock + delay;
}

static void stand(F *f, unsigned i)
{
	f->val[i] = current(f, i);
	f->at[i] = f->clock;
}

static void write_timer(F *f, unsigned i, unsigned index, uint32 value)
{
	uint32 *reg = &f->reg[SECOND * i];

	if (index == CONF) {
		L(W01);
		/* bits 31, 30, 28:13 and 9 */
		if ((value & DIVIDER_RESET) || (value ^ reg[CONF]) & 0xdfffe200) {
			stand(f, i);
		}
		reg[CONF] = value & 0xffffe600;
	} else if (index == UPDATE) {
		L(W02);
		uint64 kept = current(f, i);

		reg[LO] = kept;
		reg[HI] = kept >> 32;
	} else if (index == APPLY) {
		L(W02);
		f->val[i] = pair(f, SECOND * i + LOAD);
		f->at[i] = f->clock;
	} else if (index >= ALARM) {
		L(W03);
		reg[index] = index % 2 ? value % (1U << 22) : value;
	} else {
		L(W10);
	}
}

static void write_word(F *f, unsigned index, uint32 value)
{
	if (GATED && index == CLK && (value ^ f->reg[CLK]) & 0x40000000) {
		for (unsigned i = 0; i < TIMERS; i++) {
			stand(f, i);
		}
	}
	if (index < SECOND * TIMERS) {
		write_timer(f, index / SECOND, index % SECOND, value);
	} else if (!GATED && index == CLK) {
		L(W04);
		f->reg[CLK] = value & CLK_MASK;
	} else if (index == CLK || (index >= WC && index <= FEED)) {
		L(W07);
		if (index == CLK) {
			L(W04);
		}
		if (f->reg[KEY] != UNLOCK) {
			if (index == CLK) {
				f->reg[CLK] = value & CLK_MASK;
			}
			return;
		}
		if (index == CLK || index == WC || index == PRE) {
			L(W05);
			std_bool was_running = wruns(f);

			if (was_running) {
				uint64 total = f->past + n(f, f->clock - f->from, WATCHDOG);

				f->past = total > UINT32_MAX ? UINT32_MAX : total;
			}
			f->from = f->clock;
			if (index == CLK) {
				f->reg[CLK] = value & CLK_MASK;
			} else if (index == WC) {
				f->reg[WC] = value & WC_MASK;
			} else {
				f->reg[PRE] = value & 0xffff0000;
			}
			if (!was_running && wruns(f)) {
				f->stage = 0;
				f->past = 0;
			}
		} else {
			L(W06);
			if (index == FEED) {
				f->stage = 0;
				f->past = 0;
				f->from = f->clock;
			} else {
				f->reg[index] = value;
			}
		}
	} else if (index == KEY) {
		L(W07);
		f->reg[KEY] = value;
	} else if (index == CAL) {
		L(W08);
		uint32 old = f->reg[CAL];

		f->reg[CAL] = value & 0xffff7000;
		if (value >> 31 && !(old >> 31)) {
			measure(f);
		} else if (!(value >> 31)) {
			f->mode = value & 4096 ? 2 : 0;
			if (f->mode == 2) {
				f->value = c1(f) % (1U << 25);
			}
		}
	} else if (index == CAL2) {
		L(W09);
		f->reg[CAL2] = value & 0xfffffff8;
		if ((f->mode == 1 || (f->reg[CAL] & 4096)) && c1(f) > value / 128) {
			f->mode = 3;
		}
	} else {
		L(W10);
		if (index == ENA) {
			f->reg[ENA] = value & ALL;
		} else if (index == CLR) {
			f->reg[RAW] &= ~value;
		} else if (index == DATE) {
			f->reg[DATE] = value % (1U << 28);
		}
	}
}

static unsigned action(const F *f, unsigned stage)
{
	if (!stage && protected_boot(f) && !(f->reg[WC] >> 31)) {
		return 3;
	}
	return (f->reg[WC] >> (29 - stage * 2)) % 4;
}

static uint32 hold(const F *f, unsigned stage)
{
	return f->reg[H0 + stage] ? f->reg[H0 + stage] : 1;
}

/* changed_alarms: a bit for each timer */
static void update(F *f, uint32 changed_alarms)
{
	L(T01);
	for (unsigned i = 0; i < TIMERS; i++) {
		uint32 *conf = &f->reg[SECOND * i + CONF];

		if (runs(f, i) && (*conf & ALARM_ON) && passed(f, i, current(f, i)) < HALF) {
			f->reg[RAW] |= 1U << i;
			*conf &= ~ALARM_ON;
			if (*conf & 0x20000000) {
				uint64 distance = (WRAP - passed(f, i, f->val[i])) % WRAP;

				if (changed_alarms >> i & 1) {
					f->at[i] = f->clock;
				} else if (distance <= HALF) {
					f->at[i] = first(f, f->at[i], distance, i);
				}
				f->val[i] = pair(f, SECOND * i + LOAD);
			}
		}
	}
	L(T02);
	uint64 lap_start = 0;
	std_bool resets = FALSE;
	unsigned steps = 0;

	while (wruns(f) && f->past + n(f, f->clock - f->from, WATCHDOG) >= hold(f, f->stage)) {
		unsigned act = action(f, f->stage);

		if (act == 1) {
			f->reg[RAW] |= WDT;
		} else if (act >= 2 && f->config == LINKED) {
			f->asked = TRUE;
			f->waiting = act == 3;
			part_output('e', 0);
			part_output('r', act == 2 ? 11 : 7);
			if (act == 2) {
				f->from = f->clock;
				f->past = 0;
				f->stage = (f->stage + 1) % 4;
			}
			break;
		} else if (act >= 2 && f->config != PLAIN) {
			resets = TRUE;
		}
		if (f->past < hold(f, f->stage)) {
			f->from = first(f, f->from, hold(f, f->stage) - f->past, WATCHDOG);
		}
		f->past = 0;
		f->stage = (f->stage + 1) % 4;
		/* One lap after a partial stage gives the full cycle length.
		 * Laps in between do nothing new: the raw bit stays set, and
		 * one request resets the machine. */
		if (++steps == 1) {
			lap_start = f->from;
		} else if (steps == 5) {
			uint64 duration = f->from - lap_start;

			f->from += (f->clock - f->from) / duration * duration;
		}
	}
	if (resets) {
		part_output('r', 1);
	}
	L(T03);
	if (f->mode == 1 && f->clock >= f->ends) {
		f->mode = f->value ? 2 : 3;
	}
	L(T04);
	tell(f);
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = f->mode == 1 ? f->ends : PART_NO_CLOCK;

	for (unsigned i = 0; i < TIMERS; i++) {
		if (runs(f, i) && (word_of(f, i, CONF) & ALARM_ON)) {
			uint64 distance = WRAP - passed(f, i, current(f, i));
			uint64 k = n(f, f->clock - f->at[i], i) + distance;
			uint64 time = first(f, f->at[i], k, i);

			if (time < next) {
				next = time;
			}
		}
	}
	if (wruns(f)) {
		uint64 time = f->from;
		uint32 past = f->past;

		for (unsigned i = 0; i < 4; i++) {
			unsigned stage = (i + f->stage) % 4;

			if (past < hold(f, stage)) {
				time = first(f, time, hold(f, stage) - past, WATCHDOG);
			}
			if (action(f, stage)) {
				return time < next ? time : next;
			}
			past = 0;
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
		update(f, 0);
		L(T05);
		uint64 next = due(f);

		return next == PART_NO_CLOCK ? next : next - t;
	}
	if (event->a >> 32 != 4 || offset % 4 || offset >= 0x100) {
		L(A01);
		return UINT64_MAX;
	}
	unsigned index = offset / 4;

	if (event->op == READ) {
		return read_word(f, index);
	}
	uint32 changed = 0;
	F old = *f;

	write_word(f, index, event->b);
	for (unsigned i = 0; i < TIMERS; i++) {
		if (pair(f, SECOND * i + ALARM) != pair(&old, SECOND * i + ALARM) ||
		    (word_of(f, i, CONF) & ALARM_ON) > (word_of(&old, i, CONF) & ALARM_ON)) {
			changed |= 1U << i;
		}
	}
	f->asked = FALSE;
	update(f, changed);
	if (!f->asked) {
		part_output('e', 0);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (unsigned i = 0; i < TIMERS; i++) {
		part_x(to, "conf", word_of(f, i, CONF));
		part_x(to, "val", f->val[i]);
		if (runs(f, i)) {
			part_x(to, "at", f->at[i]);
		} else {
			part_x_any(to, "at");
		}
		part_x(to, "kept", pair(f, SECOND * i + LO));
		part_x(to, "alarm", pair(f, SECOND * i + ALARM));
		part_x(to, "load", pair(f, SECOND * i + LOAD));
	}
	part_x(to, "wconf", f->reg[WC]);
	part_x(to, "pre", f->reg[PRE] >> 16);
	for (unsigned i = 0; i < 4; i++) {
		part_x(to, "hold", f->reg[H0 + i]);
	}
	part_x(to, "key", f->reg[KEY]);
	part_x(to, "stage", f->stage);
	if (wruns(f)) {
		part_x(to, "from", f->from);
	} else {
		part_x_any(to, "from");
	}
	part_x(to, "past", f->past);
	part_x(to, "cali", f->reg[CAL]);
	part_x(to, "limit", f->reg[CAL2]);
	part_x(to, "value", f->value);
	if (f->mode == 1) {
		part_x(to, "ends", f->ends);
	} else {
		part_x_any(to, "ends");
	}
	part_x(to, "mode", f->mode);
	part_x(to, "ena", f->reg[ENA]);
	part_x(to, "raw", f->reg[RAW]);
	part_x(to, "clk", f->reg[CLK]);
	part_x(to, "date", f->reg[DATE]);
	part_x(to, "irq", f->irq);
	part_x(to, "waiting", f->waiting);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint32 clk = part_value(saved, "clk");
	uint32 wc = part_value(saved, "wconf");
	std_bool watching = !part_value(saved, "waiting") && (!GATED || (clk & 0x20000000)) &&
	                    ((wc & RUN) || (f->config == BOOT && (wc & 0x4000)));

	PART_CHECK(part_value(saved, "irq") == (part_value(saved, "raw") & part_value(saved, "ena")), "C01");
	static const char *const conf[] = {FIRST("conf"), "conf[1]"};
	static const char *const at[] = {FIRST("at"), "at[1]"};

	for (unsigned i = 0; i < TIMERS; i++) {
		std_bool running = (!GATED || (clk & UP)) && (part_value(saved, conf[i]) & RUN);

		PART_CHECK(!running || part_value(saved, at[i]) <= clock, "C02");
	}
	PART_CHECK(!watching || part_value(saved, "from") <= clock, "C02");
	PART_CHECK(!part_value(saved, "waiting") || f->config == LINKED, "C03");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 conf[] = {0, RUN, RUN | UP, 0xc0004400, 0xa0004600, 0xe00a0400, UINT32_MAX};
	static const uint32 wc[] = {0, 0x4000, RUN, 0x88000000, 0xa0000000, 0x80200000, 0xaaaa0000};
	static const uint32 values[] = {0, 1, 2, 4, 7, 19, 65536, 0x3fffff, UINT32_MAX};
	static const uint32 sizes[] = {0, 1, 2, 4, 4, 8};
	const F *f = context;
	unsigned choice = part_random(random, 100);
	unsigned word = part_random(random, 64);
	uint32 value = PART_PICK(random, values);
	unsigned i = part_random(random, TIMERS);

	if (choice < 12) {
		return (PartEvent){TICK, 0, 0};
	}
	if (choice < 25) {
		return (PartEvent){READ, ACCESS(word, 4), 0};
	}
	if (choice < 35) {
		word = SECOND * i + CONF;
		value = PART_PICK(random, conf);
	} else if (choice < 40) {
		word = SECOND * i + UPDATE;
	} else if (choice < 45) {
		word = SECOND * i + ALARM;
		value = current(f, i) + part_random(random, 100);
	} else if (choice < 50) {
		word = SECOND * i + LOAD + part_random(random, 3);
	} else if (choice < 58) {
		word = WC;
		value = PART_PICK(random, wc);
	} else if (choice < 64) {
		word = H0 + part_random(random, 4);
	} else if (choice < 68) {
		word = PRE;
		value <<= 16;
	} else if (choice < 72) {
		word = KEY;
		value = part_random(random, 3) ? UNLOCK : value;
	} else if (choice < 76) {
		word = FEED;
	} else if (choice < 80) {
		word = CLK;
		value = part_random(random, 8) << 29;
	} else if (choice < 86) {
		word = CAL;
		value = part_random(random, 8) << 12;
		value |= part_random(random, 128) << 16;
		value |= part_random(random, 2) << 31;
	} else if (choice < 90) {
		word = CAL2;
		value <<= 7;
	} else if (choice < 95) {
		word = part_random(random, 2) ? ENA : CLR;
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
#define LATCH(value) W(UPDATE, 0), R(LO, (uint32)(value)), R(HI, (uint64)(value) >> 32)

static PartStep f01[80], f02[128];

static void register_scripts(void)
{
	static const uint32 initial[64] = {
		[CONF] = 0x60002000,
#ifdef ESP32S3
		[SECOND] = 0x60002000,
#endif
		[WC] = 0x4c000, [PRE] = 0x10000,
		[H0] = 0x18cba80, [H1] = 0x7ffffff, [H2] = 0xfffff, [H3] = 0xfffff,
		[KEY] = UNLOCK, [CAL] = 0x1b000, [CAL1] = 585 * 128 + 1,
		[CAL2] = 0xffffff98, [DATE] = DATE_RESET, [CLK] = CLK_RESET
	};
	static const uint32 written[64] = {
		[CONF] = 0xffffe200, [ALARM] = UINT32_MAX, [ALARM_HI] = 0x3fffff,
		[LOAD] = UINT32_MAX, [LOAD_HI] = 0x3fffff,
#ifdef ESP32S3
		[SECOND + CONF] = 0xffffe200, [SECOND + ALARM] = UINT32_MAX, [SECOND + ALARM_HI] = 0x3fffff,
		[SECOND + LOAD] = UINT32_MAX, [SECOND + LOAD_HI] = 0x3fffff,
#endif
		[WC] = WC_MASK, [PRE] = 0xffff0000,
		[H0] = UINT32_MAX, [H1] = UINT32_MAX, [H2] = UINT32_MAX, [H3] = UINT32_MAX,
		[KEY] = UINT32_MAX, [CAL] = 0xffff7000, [ENA] = ALL, [RAW] = WDT - 1, [ST] = WDT - 1,
		[CAL2] = 0xfffffff8, [DATE] = 0xfffffff, [CLK] = CLK_MASK
	};
	static const PartStep before[] = {
		W(ENA, ALL), WI(CONF, 0xc0004400, "a1 e0"), W(H0, 1), W(WC, 0xa0000000),
		T(2, 272629756, WL "1"), {0, {RESET, 0, 0}, 0, "a0 " WL "0 e0"},
		BAD(READ, 0, 0), BAD(READ, 0, 1), BAD(WRITE, 0, 2), BAD(READ, 0, 3), BAD(WRITE, 0, 8),
		BAD(READ, 1, 4), BAD(WRITE, 2, 4), BAD(READ, 3, 4), BAD(READ, -4, 4), BAD(WRITE, 0x100, 4)
	};

	memcpy(f01, before, sizeof(before));
	for (unsigned i = 0; i < 64; i++) {
		f01[PART_COUNT(before) + i] = (PartStep)R(i, initial[i]);
		f02[2 * i] = (PartStep)W(i, UINT32_MAX);
		f02[2 * i + 1] = (PartStep)R(i, written[i]);
	}
	f02[2 * ENA].outputs = TIMERS == 1 ? "a1 e0" : "a1 b1 e0";
	f02[2 * CLR].outputs = TIMERS == 1 ? "a0 e0" : "a0 b0 e0";
}

static const PartStep f03[] = {
	W(CONF, 0xc0004000), T(40, -1, ""), LATCH(10),
	W(CONF, 0x800a0000), T(160, -1, ""), LATCH(9),
	W(CONF, 0xc0000200), T(262144, -1, ""), LATCH(10),
	W(CONF, 0x80002200), T(8, -1, ""), LATCH(9),
#ifdef ESP32S3
	W(CLK, UINT32_MAX), T(8, -1, ""), LATCH(8), W(CLK, 0),
#else
	W(CLK, 0x20000000), T(80, -1, ""), LATCH(9),
	W(CLK, 0x60000000), T(8, -1, ""), LATCH(8),
#endif
	W(CONF, 0x40000000), T(40, -1, ""), LATCH(8),
	W(CONF, 0xc00a0200), T(320, -1, ""), LATCH(9),
	W(CONF, 0x80004000), T(40, -1, ""), LATCH(WRAP - 1)
};

static const PartStep f04[] = {
	W(LOAD, UINT32_MAX), W(LOAD_HI, 2), W(APPLY, 0), W(CONF, 0xc0004000),
	T(8, -1, ""), R(LO, 0), R(HI, 0), LATCH(0x300000001ULL),
	T(4, -1, ""), R(LO, 1), R(HI, 3), LATCH(0x300000002ULL)
};

static const PartStep f05_up[] = {
	W(ALARM, 2), W(CONF, 0xc0004400), T(0, 8, ""), T(7, 1, ""), T(1, -1, ""),
	R(RAW, 1), W(CLR, 1), W(CONF, 0xc0004400), R(RAW, 1), W(CLR, 1),
	W(ALARM, 0), W(LOAD_HI, 0x1fffff), W(LOAD, UINT32_MAX), W(APPLY, 0),
	W(CONF, 0xc0004400), R(RAW, 1), W(CLR, 1), W(LOAD_HI, 0x200000), W(LOAD, 0),
	W(APPLY, 0), W(CONF, 0xc0004400), T(0, HALF * 4, ""), T(HALF * 4 - 1, 1, ""),
	T(1, -1, ""), R(RAW, 1)
};

static const PartStep f05_down[] = {
	W(LOAD, 2), W(APPLY, 0), W(CONF, 0x80004400), T(0, 8, ""), T(8, -1, ""),
	R(RAW, 1), W(CLR, 1), W(CONF, 0x80004400), R(RAW, 1), W(CLR, 1),
	W(ALARM_HI, 0x1fffff), W(ALARM, UINT32_MAX), W(CONF, 0x80004400), R(RAW, 1),
	W(CLR, 1), W(ALARM_HI, 0x200000), W(ALARM, 0), W(CONF, 0x80004400),
	T(0, HALF * 4, ""), T(HALF * 4, -1, ""), R(RAW, 1)
};

static const PartStep f06[] = {
	W(ALARM, 1), W(CONF, 0xc0004400), T(4, -1, ""), R(CONF, 0xc0004000),
	W(CLR, 1), T(100, -1, ""), R(RAW, 0), W(ALARM, 27), T(4, -1, ""), R(RAW, 0)
};

static PartStep f07[3003];

static void period_script(void)
{
	f07[0] = (PartStep)W(ALARM, 10);
	f07[1] = (PartStep)W(CONF, 0xe0004400);
	for (unsigned i = 0; i < 1000; i++) {
		f07[2 + 3 * i] = (PartStep)T(i ? 40 : 43, -1, "");
		f07[3 + 3 * i] = (PartStep)W(CLR, 1);
		f07[4 + 3 * i] = (PartStep)W(CONF, 0xe0004400);
	}
	f07[3002] = (PartStep)T(0, 37, "");
}

static const PartStep f08[] = {
	W(KEY, 0), W(WC, UINT32_MAX), W(PRE, 0), W(H0, 0), W(FEED, 1),
	R(WC, 0x4c000), R(PRE, 0x10000), R(H0, 0x18cba80), W(KEY, UNLOCK),
	W(H0, 0), W(H1, 2), W(H2, 3), W(H3, 4), W(WC, 0x97800000),
	T(0, 6, ""), T(6, 6, "r1"), T(6, 8, "r1"), T(8, 6, "r1"),
	W(WC, 0xa0000000), T(0, 2, ""), T(2, 20, ""), R(RAW, WDT),
	W(FEED, 0), T(0, 2, ""), W(H0, 10), T(6, 14, ""),
#ifdef ESP32S3
	W(CLK, 0), T(0, 14, ""), W(PRE, 0x10000), T(0, 14, ""),
	W(WC, 0), T(100, -1, ""), W(WC, 0xa0000000), T(0, 20, ""),
	W(PRE, 0x20000), T(8, 32, ""), W(WC, 0xa0200000), T(0, 32, ""),
	W(PRE, 0), T(0, 1048576, ""), W(FEED, 1), T(0, 1310720, "")
#else
	W(CLK, 0x40000000), T(100, -1, ""), W(CLK, 0x60000000), T(0, 20, ""),
	W(PRE, 0x20000), T(8, 32, ""), W(WC, 0xa0200000), T(0, 64, ""),
	W(PRE, 0), T(0, 2097152, ""), W(FEED, 1), T(0, 2621440, "")
#endif
};

static const PartStep late_watchdog[] = {
	W(H0, 1), W(H1, 1), W(H2, 1), W(H3, 1), W(WC, 0xc0000000), T(0, 2, ""),
	T(19, 7, "r1"), W(WC, RUN), T(8000000000ULL, -1, ""),
	W(WC, 0xa0000000), T(0, 8, ""), T(8, 8, ""), R(RAW, WDT)
};

/* A program makes the stages short late in a long one: 2^32 - 1 counts are left. */
static const PartStep shortened[] = {
	W(H0, UINT32_MAX), W(H1, 0), W(H2, 0), W(H3, 0), W(WC, 0xd5000000),
	T(0, 2 * (uint64)UINT32_MAX, ""), T(2 * (uint64)UINT32_MAX - 1, 1, ""), WI(H0, 0, "r1 e0"), T(0, 1, ""), T(1, 2, "r1")
};

/* The same with resets in one stage only, and a clock that is not a multiple of a count. */
static const PartStep shortened_one[] = {
	W(H0, UINT32_MAX), W(H1, 1), W(H2, 1), W(H3, 1), W(WC, 0x90000000),
	T(8000000000ULL, 589934592, ""), WI(H0, 1, "r1 e0")
};

/* No tick came for a very long time, as with a saved state that has an old clock. */
static const PartStep very_late[] = {
	W(H0, 0), W(H1, 0), W(H2, 0), W(H3, 0), W(WC, 0xc0000000), T(0, 2, ""), T(8000000000000000003ULL, 7, "r1")
};

static PartStep actions[12][9];

static void action_scripts(void)
{
	for (unsigned i = 0; i < 12; i++) {
		unsigned stage = i / 3;
		unsigned act = i % 3 + 1;
		uint32 conf = RUN | (act << (29 - 2 * stage));

		for (unsigned j = 0; j < 4; j++) {
			actions[i][j] = (PartStep)W(H0 + j, 1);
		}
		actions[i][4] = (PartStep)W(ENA, WDT);
		actions[i][5] = (PartStep)W(WC, conf);
		actions[i][6] = (PartStep)T(0, 2 * (stage + 1), "");
		actions[i][7] = (PartStep)T(2 * (stage + 1), 8, act == 1 ? WL "1" : "r1");
		actions[i][8] = (PartStep)R(RAW, act == 1 ? WDT : 0);
	}
}

static const PartStep f09[] = {
	T(0, 52000000, ""), T(51999999, 1, ""), T(1, 324629754, "r1"),
	W(WC, 0x48000), T(0, -1, ""), T(52000000, -1, "")
};

static const PartStep f09_plain[] = {T(52000000, -1, "")};

static const PartStep f10[] = {
	W(CAL, 0x80010000), T(0, 1176, ""), T(1175, 1, ""), R(CAL, 0x80010000),
	T(1, -1, ""), R(CAL, 0x80018000), R(CAL1, 294 * 128),
	W(CAL, 0), W(CAL, 0x80012000), T(0, 2340, ""), T(2340, -1, ""), R(CAL1, 585 * 128),
	W(CAL, 0), W(CAL2, 1280), W(CAL, 0x80014000), T(0, 40, ""), T(40, -1, ""),
	R(CAL2, 1281), R(CAL1, 0), W(CAL, 0), W(CAL, 0x80010000), T(0, 40, ""),
	T(40, -1, ""), R(CAL2, 1281), R(CAL1, 0)
};

static const PartStep f10_xtal[] = {
	W(CAL, 0x80014000), T(0, 4880, ""), T(4880, -1, ""), R(CAL1, 1220 * 128)
};

static const PartStep f11[] = {
	R(CAL, 0x1b000), R(CAL1, 585 * 128 + 1), W(CAL2, 128), R(CAL2, 129), R(CAL, 0x13000),
	W(CAL, 0), W(CAL2, 0xffffff98), W(CAL, 0x80010000), T(1176, -1, ""),
	R(CAL1, 294 * 128), R(CAL2, 0xffffff98), W(CAL, 0x11000), R(CAL1, 294 * 128 + 1),
	W(CAL, 0x80010000), W(CAL2, 128), R(CAL2, 129), T(0, -1, "")
};

static const PartStep f12[] = {
	W(CONF, 0xc0004400), W(H0, 1), W(WC, 0xa0000000), T(2, 272629756, ""), R(RAW, WDT | 1),
	WI(ENA, ALL, "a1 " WL "1 e0"), R(ST, WDT | 1), WI(CLR, 1, "a0 e0"), R(ST, WDT), WI(ENA, 0, WL "0 e0"),
	R(RAW, WDT), WI(ENA, WDT, WL "1 e0"), WI(CLR, WDT, WL "0 e0")
};

static const PartStep f13[] = {
	W(ENA, ALL), W(CONF, 0xc0004400), W(H0, 1), W(WC, 0xe0000000), T(2, 272629756, ""),
	W(FEED, 1), T(2, 272629756, ""), R(ST, 1)
};

static const PartStep large[] = {
	W(ALARM_HI, 0x1fffff), W(ALARM, UINT32_MAX), W(CONF, 0xc0004400),
	T(0, (HALF - 1) * 25, ""), T((HALF - 1) * 25 - 1, 1, ""), T(1, -1, ""),
	LATCH(HALF - 1), W(CONF, 0xc0000400), T(0, -1, "")
};

static const PartStep end_of_time[] = {
	T(UINT64_MAX - 10, -1, ""), W(ALARM, 3), W(CONF, 0xc0004400),
	T(0, -1, ""), T(9, -1, ""), LATCH(2), R(RAW, 0)
};

static const PartStep late_read[] = {
	W(ALARM, 5), W(CONF, 0xe0004400), W(ENA, 1), T(0, 20, ""),
	{27, {READ, ACCESS(RAW, 4), 0}, 0, ""}, R(CONF, 0xe0004400),
	T(0, -1, "a1"), LATCH(1), WI(CLR, 1, "a0 e0"), W(CONF, 0xe0004400),
	T(0, 13, ""), T(13, -1, "a1")
};

static const PartStep fractional[] = {
	W(ALARM, 5), W(CONF, 0xc0004400), T(0, 13, ""), T(12, 1, ""),
	T(1, -1, ""), LATCH(5), W(CONF, 0xc0004000), T(8640000000000ULL, -1, ""),
	LATCH(3456000000005ULL)
};

static const PartStep linked[] = {
	/* Stage 0 resets the CPU, stage 1 the core. The late tick finds both. */
	W(H0, 1), W(H1, 1), W(WC, 0xd8000000), T(10, 2, "e0 r11"),
	T(10, -1, "e0 r7"), W(FEED, 0), T(100, -1, ""), {0, {RESET, 0, 0}, 0, "e0"},
	W(H0, 1), W(H1, 1), W(WC, 0xf0000000), T(10, -1, "e0 r7"), T(10, -1, "")
};

#ifdef ESP32S3
/* Both timers at once, up and down, from both clocks. Bit 12 does nothing: the divider goes on. */
static const PartStep f16[] = {
	W(ENA, ALL), W(ALARM, 10), W(SECOND + LOAD, 6), W(SECOND + APPLY, 1), W(SECOND + ALARM, 1),
	W(CONF, 0xc0004400), W(SECOND + CONF, 0x80004600), T(0, 40, ""), T(20, 20, ""),
	W(SECOND + UPDATE, 1), R(SECOND + LO, 4), W(UPDATE, 1), R(LO, 5),
	T(20, -1, "a1 b1"), R(ST, 3), R(CONF, 0xc0004000), R(SECOND + CONF, 0x80004200),
	WI(CLR, 2, "b0 e0"), R(RAW, 1), WI(CLR, 1, "a0 e0"),
	W(SECOND + LOAD_HI, 0x12345), W(SECOND + LOAD, 7), W(SECOND + APPLY, 1), T(3, -1, ""),
	W(SECOND + CONF, 0x80005200), T(5, -1, ""), W(SECOND + UPDATE, 1), R(SECOND + LO, 6), R(SECOND + HI, 0x12345),
	R(LO, 5), W(UPDATE, 0), R(LO, 12), W(SECOND + CONF, 0), T(80, -1, ""), W(SECOND + UPDATE, 1), R(SECOND + LO, 6),
	W(SECOND + ALARM_HI, 0), W(SECOND + ALARM, 3), W(SECOND + LOAD_HI, 0), W(SECOND + LOAD, 0), W(SECOND + APPLY, 1),
	W(SECOND + CONF, 0xe0004400), T(0, 12, ""), T(13, -1, "b1"), WI(CLR, 2, "b0 e0"),
	W(SECOND + CONF, 0xe0004400), T(0, 11, "")
};
#endif

static const PartScript scripts[] = {
	PART_SCRIPT("F15 linked", LINKED, linked),
#ifdef ESP32S3
	PART_SCRIPT("F16", FAST, f16),
#endif
	PART_SCRIPT("F01", FAST, f01), PART_SCRIPT("F02", FAST, f02),
	PART_SCRIPT("F03", FAST, f03), PART_SCRIPT("F04", FAST, f04),
	PART_SCRIPT("F05 up", FAST, f05_up), PART_SCRIPT("F05 down", FAST, f05_down),
	PART_SCRIPT("F06", FAST, f06), PART_SLOW_SCRIPT("F07", FAST, f07),
	PART_SCRIPT("F08", FAST, f08), PART_SCRIPT("F08 late", FAST, late_watchdog),
	PART_SCRIPT("F14 shortened", FAST, shortened), PART_SCRIPT("F14 shortened, one stage", FAST, shortened_one),
	PART_SCRIPT("F14 very late", FAST, very_late),
	PART_SCRIPT("F08 stage 0 interrupt", FAST, actions[0]), PART_SCRIPT("F08 stage 0 CPU", FAST, actions[1]),
	PART_SCRIPT("F08 stage 0 core", FAST, actions[2]), PART_SCRIPT("F08 stage 1 interrupt", FAST, actions[3]),
	PART_SCRIPT("F08 stage 1 CPU", FAST, actions[4]), PART_SCRIPT("F08 stage 1 core", FAST, actions[5]),
	PART_SCRIPT("F08 stage 2 interrupt", FAST, actions[6]), PART_SCRIPT("F08 stage 2 CPU", FAST, actions[7]),
	PART_SCRIPT("F08 stage 2 core", FAST, actions[8]), PART_SCRIPT("F08 stage 3 interrupt", FAST, actions[9]),
	PART_SCRIPT("F08 stage 3 CPU", FAST, actions[10]), PART_SCRIPT("F08 stage 3 core", FAST, actions[11]),
	PART_SCRIPT("F09", BOOT, f09), PART_SCRIPT("F09 without boot", FAST, f09_plain),
	PART_SCRIPT("F10", FAST, f10), PART_SCRIPT("F10 crystal", CRYSTAL, f10_xtal),
	PART_SCRIPT("F11", FAST, f11), PART_SCRIPT("F12", FAST, f12), PART_SCRIPT("F13", PLAIN, f13),
	PART_SCRIPT("Large products", LONG, large), PART_SCRIPT("Fractional clocks", FRACTIONAL, fractional),
	PART_SCRIPT("End of time", FAST, end_of_time), PART_SCRIPT("Late read", FAST, late_read)
};

static std_bool timer_up(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return runs(f, 0) && (f->reg[CONF] & UP);
}

static std_bool timer_down(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return runs(f, 0) && !(f->reg[CONF] & UP);
}

static std_bool stopped(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return !runs(f, 0) && f->val[0];
}

static std_bool alarm_pending(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return runs(f, 0) && (f->reg[CONF] & ALARM_ON);
}

static std_bool stage_zero(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return wruns(f) && f->stage == 0;
}

static std_bool stage_one(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return wruns(f) && f->stage == 1;
}

static std_bool stage_two(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return wruns(f) && f->stage == 2;
}

static std_bool stage_three(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return wruns(f) && f->stage == 3;
}

static std_bool paused(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return !wruns(f) && f->past;
}

static std_bool measuring(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->mode == 1 && f->value;
}

static std_bool timing_out(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->mode == 1 && !f->value;
}

static std_bool waiting(const void *context, const PartEvent *last, uint64 t)
{
	(void)last;
	(void)t;
	return ((const F *)context)->waiting;
}

#ifdef ESP32S3
static std_bool both(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return runs(f, 0) && runs(f, 1) && f->val[0] != f->val[1] && (word_of(f, 1, CONF) & ALARM_ON);
}
#endif

static const PartMoment moments[] = {
	{"Waiting for reset", waiting},
#ifdef ESP32S3
	{"Both timers", both},
#endif
	{"Up", timer_up}, {"Down", timer_down}, {"Stopped", stopped}, {"Alarm armed", alarm_pending},
	{"Stage 0", stage_zero}, {"Stage 1", stage_one}, {"Stage 2", stage_two}, {"Stage 3", stage_three},
	{"Paused watchdog", paused}, {"Measuring", measuring}, {"Timeout pending", timing_out}
};

static std_bool idle(const void *context)
{
	return !((const F *)context)->irq;
}

static std_bool running(const void *context)
{
	return runs(context, 0);
}

static std_bool watching(const void *context)
{
	return wruns(context);
}

static const PartNeedless needless[] = {
	{"refuse watchdog waiting without a reset controller", "the standalone group cannot wait for a reset"}
};

static const PartBad bad[] = {
	{"C01", "irq", 1, idle}, {"C02", FIRST("at"), UINT64_MAX, running}, {"C02", "from", UINT64_MAX, watching}
};

int main(int argc, char **argv)
{
	static const char *const each[] = {
		"hold",
#ifdef ESP32S3
		"conf", "val", "at", "kept", "alarm", "load",
#endif
		NULL
	};
	static const uint32 waits[] = {0, 1, 2, 3, 4, 5, 7, 12, 21, 50, 123, 1000, 1000000};
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-timg",
#else
		.name = "esp32s3-timg",
#endif
		.state = model->state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.needless = needless, .needless_count = PART_COUNT(needless), .bad = bad, .bad_count = PART_COUNT(bad), .each = each
	};

	register_scripts();
	period_script();
	action_scripts();
	return part_check_main(&check, argc, argv);
}
