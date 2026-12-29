/* SPDX-License-Identifier: MIT */
/* The steps run as the model behaves today: the differences are in issues #282 and #319. */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	CR1 = 0, CR2 = 4, SMCR = 8, DIER = 12, SR = 16, EGR = 20, CCMR1 = 24, CCMR2 = 28,
	CCER = 32, CNT = 36, PSC = 40, ARR = 44, RCR = 48, CCR1 = 52, CCR2 = 56, CCR3 = 60,
	CCR4 = 64, BDTR = 68, DCR = 72, DMAR = 76, OR = 80, CCMR3 = 84, CCR5 = 88, CCR6 = 92,
	CEN = 1, UDIS = 2, URS = 4, OPM = 8, DIR = 16, ARPE = 128, REMAP = 2048, UDE = 256,
	TIM1 = 0x40010000, TIM2 = 0x40000000, TIM3 = 0x40000400, TIM6 = 0x40001000,
	TIM12 = 0x40001800, TIM13 = 0x40001c00, TIM15 = 0x40014000, TIM16 = 0x40014400
};

static const AthrillDeviceModelOps *model = &athrill_device_stm32_tim_model;

typedef struct {
	uint64 clock;
	std_bool active, up;
	uint32 immediate, next, port;
} Bus;

typedef struct {
	void *timer;
	AthrillDeviceNode node;
	uint32 base, watches;
	std_bool h7, restoring, checking;
	Bus bus;
	uint64 calls[128][8];
	char events[129];
	unsigned count;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static uint64 *record(Host *h, char op, uint64 arg, uint64 value)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count];
	h->events[h->count++] = op;
	h->events[h->count] = 0;
	call[0] = op;
	call[1] = h->bus.clock;
	call[2] = arg;
	call[3] = value;
	return call;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	record(h, 'C', 0, 0);
	return h->bus.clock;
}

static std_bool active(void *context, AthrillDeviceIrqLine irq)
{
	Host *h = host(context);
	record(h, 'A', irq.value, h->bus.active);
	return h->bus.active;
}

static sint32 pend(void *context, AthrillDeviceIrqLine irq, std_bool level)
{
	record(host(context), 'I', irq.value, level);
	TEST_CHECK(level);
	return 0;
}

static void wake(void *context)
{
	record(host(context), 'W', 0, 0);
}

static void period(void *context, uint32 channel, uint64 time, uint64 periods,
	const AthrillDevicePwmSample *sample)
{
	uint64 *call = record(host(context), 'P', channel, time);
	call[4] = periods;
	call[5] = sample->period_clocks;
	call[6] = sample->high_clocks;
	call[7] = sample->enabled;
}

static uint32 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(h->timer, h->base + offset, 4, &value) == 0);
	return (uint32)value;
}

static void write_at(Host *h, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(h->timer, h->base + offset, 4, value) == 0);
}

static void transfer(Host *h)
{
	TEST_CHECK(h->bus.up);
	write_at(h, h->bus.port, ++h->bus.next);
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	Host *h = host(context);
	TEST_CHECK(!strcmp(name, "up") && high != h->bus.up);
	h->bus.up = high;
	record(h, high ? 'D' : 'd', 0, high);
	if (high) {
		for (uint32 i = 0; i < h->bus.immediate; i++) {
			transfer(h);
		}
	}
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *irq)
{
	Host *h = host(context);
	TEST_CHECK(index == 0);
	if (h->base == TIM1) {
		static const char *const names[] = {"brk", "up", "trgcom", "cc"};
		for (uint32 i = 0; i < 4; i++) {
			if (!strcmp(name, names[i])) {
				irq->value = 24 + i;
				return 0;
			}
		}
		return -1;
	}
	TEST_CHECK(!strcmp(name, "global"));
	switch (h->base) {
	case TIM2:
		irq->value = 28;
		break;
	case TIM3:
		irq->value = 29;
		break;
	case TIM6:
		irq->value = 54;
		break;
	case TIM12:
		irq->value = 43;
		break;
	case TIM13:
		irq->value = 44;
		break;
	case TIM15:
		irq->value = 116;
		break;
	case TIM16:
		irq->value = 117;
		break;
	default:
		return -1;
	}
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	Host *h = host(context);
	if (!h->h7 || strcmp(name, "athrill,stm32h7-timer")) {
		return -1;
	}
	*data = NULL;
	*size = 0;
	return 0;
}

static sint32 reg(void *context, const char *name, uint32 index, uint32 *value)
{
	TEST_CHECK(!strcmp(name, "reg") && index == 0);
	*value = host(context)->base;
	return 0;
}

static void watch(Host *h, uint32 channel, std_bool on)
{
	TEST_CHECK(model->pwm->watch(h->timer, channel, on ? period : NULL, on ? h : NULL) == 0);
	if (on) {
		h->watches |= 1U << channel;
	} else {
		h->watches &= ~(1U << channel);
	}
}

static void start(Host *h, uint32 base, std_bool h7, std_bool restore, uint32 watches)
{
	static const AthrillDeviceNodeOps node = {.get_property = property, .get_u32 = reg};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .time_now = now, .irq_is_active = active, .irq_set = pend
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .dma_request = dma, .request_tick = wake
	};
	h->base = base;
	h->h7 = h7;
	h->restoring = restore;
	h->node = (AthrillDeviceNode){.path = "/timer", .ops = &node, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	TEST_CHECK(model->create(&create, &h->timer) == 0);
	TEST_CHECK(model->connect(h->timer, &connect) == 0);
	for (uint32 k = 1; k <= 4; k++) {
		if (watches & (1U << k)) {
			watch(h, k, TRUE);
		}
	}
	TEST_CHECK(model->reset(h->timer) == 0);
	TEST_CHECK(!h->count);
}

static void restore(Host *a, Host *b)
{
	start(b, a->base, a->h7, TRUE, a->watches);
	b->bus = a->bus;
	a->checking = b->checking = TRUE;
	state_check(model->state, a->timer, b->timer);
	a->checking = b->checking = b->restoring = FALSE;
}

static void save(Host *h, StateBuffer *buffer)
{
	AthrillStateIo io = state_io(buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h->timer, &io);
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(a->bus.up == b->bus.up && a->bus.next == b->bus.next);
	StateBuffer first = {0}, second = {0};
	a->checking = b->checking = TRUE;
	save(a, &first);
	save(b, &second);
	a->checking = b->checking = FALSE;
	TEST_CHECK(first.size == second.size && !memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

typedef struct {
	enum { WRITE, READ, TIME, TICK, ACTIVE, WATCH, SAMPLE, DMA, SERVICE, RESET } op;
	uint32 arg;
	uint64 value;
	const char *events;
	uint64 high;
	const uint64 (*calls)[8];
} Step;

#define W(r, v) {WRITE, r, v, NULL}
#define R(r, v) {READ, r, v, NULL}
#define AT(t) {TIME, 0, t, ""}
#define T(n, e) {TICK, ATHRILL_DEVICE_TICK_DEADLINE, n, e}
#define EVERY(n, e) {TICK, ATHRILL_DEVICE_TICK_EVERY, n, e}
#define PWM(k, p, h) {SAMPLE, k, p, "", h}
#define NONE ATHRILL_DEVICE_NO_EVENT

static void step(Host *h, Step s)
{
	memset(h->calls, 0, h->count * sizeof(h->calls[0]));
	h->count = 0;
	h->events[0] = 0;
	switch (s.op) {
	case WRITE:
		write_at(h, s.arg, (uint32)s.value);
		break;
	case READ: {
		uint32 value = read_at(h, s.arg);
		if (value != s.value) {
			fprintf(stderr, "%x at %llu, register %x expected %llx, got %x\n", h->base,
				(unsigned long long)h->bus.clock, s.arg, (unsigned long long)s.value, value);
		}
		TEST_CHECK(value == s.value);
		break;
	}
	case TIME:
		h->bus.clock = s.value;
		break;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		TEST_CHECK(model->tick(h->timer, h->bus.clock, &result) == 0);
		if (result.contract != s.arg || result.next_event_interval != s.value) {
			fprintf(stderr, "%x at %llu tick expected %u/%llu, got %u/%llu\n", h->base,
				(unsigned long long)h->bus.clock, s.arg, (unsigned long long)s.value,
				result.contract, (unsigned long long)result.next_event_interval);
		}
		TEST_CHECK(result.can_skip && result.contract == s.arg && result.next_event_interval == s.value);
		break;
	}
	case ACTIVE:
		h->bus.active = s.value != 0;
		break;
	case WATCH:
		watch(h, s.arg, s.value != 0);
		break;
	case SAMPLE: {
		AthrillDevicePwmSample sample;
		TEST_CHECK(model->pwm->sample(h->timer, s.arg, &sample) == 0);
		TEST_CHECK(sample.enabled && sample.period_clocks == s.value && sample.high_clocks == s.high);
		break;
	}
	case DMA:
		h->bus.port = s.arg;
		h->bus.immediate = (uint32)s.value;
		break;
	case SERVICE:
		transfer(h);
		break;
	case RESET:
		TEST_CHECK(model->reset(h->timer) == 0);
		h->bus.up = FALSE;
		break;
	}
	if (s.events) {
		if (strcmp(h->events, s.events)) {
			fprintf(stderr, "%x at %llu expected %s, got %s\n", h->base,
				(unsigned long long)h->bus.clock, s.events, h->events);
		}
		TEST_CHECK(!strcmp(h->events, s.events));
	}
	if (s.calls) {
		TEST_CHECK(!memcmp(h->calls, s.calls, h->count * sizeof(h->calls[0])));
	}
}

static void run(uint32 base, std_bool h7, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, base, h7, FALSE, 0);
		for (size_t i = 0; i < count; i++) {
			if (i == cut) {
				restore(&a, &b);
			}
			step(&a, steps[i]);
			if (i >= cut) {
				step(&b, steps[i]);
				compare(&a, &b);
			}
		}
		if (cut == count) {
			restore(&a, &b);
		}
		memset(a.calls, 0, sizeof(a.calls));
		memset(b.calls, 0, sizeof(b.calls));
		a.count = b.count = 0;
		for (uint32 offset = 0; offset <= CCR6; offset += 4) {
			TEST_CHECK(read_at(&a, offset) == read_at(&b, offset));
		}
		compare(&a, &b);
		model->destroy(a.timer);
		model->destroy(b.timer);
	}
}

#define RUN(base, h7, steps) run(base, h7, steps, sizeof(steps) / sizeof(steps[0]))

static const Step registers[] = {
	W(CR1, DIR), W(CR2, 1), W(SMCR, 1), W(DIER, 0xff), W(PSC, 2), W(EGR, 0xff),
	W(CCMR1, 0x6060), W(CCMR2, 0x7070), W(CCER, 0x1111), W(CNT, 4),
	W(ARR, 9), W(RCR, 2), W(CCR1, 1), W(CCR2, 2), W(CCR3, 3),
	W(CCR4, 4), W(BDTR, 0x8000), W(DCR, 0x30d), W(CCMR3, 0x40), W(CCR5, 5), W(CCR6, 6),
	R(CR1, DIR), R(SR, 0xff), R(CNT, 4), R(EGR, 0), R(DMAR, 1),
	R(CR2, 1), R(SMCR, 1), R(DIER, 0xff), R(CCMR1, 0x6060), R(CCMR2, 0x7070),
	R(CCER, 0x1111), R(PSC, 2), R(ARR, 9), R(RCR, 2), R(CCR1, 1), R(CCR2, 2),
	R(CCR3, 3), R(CCR4, 4), R(BDTR, 0x8000), R(DCR, 0x30d), R(OR, 0),
	R(CCMR3, 0x40), R(CCR5, 5), R(CCR6, 6), W(0x60, 1), R(0x60, 0)
};

static const Step phase[] = {
	W(ARR, 4), W(PSC, 2), W(CCR1, 2), W(EGR, 1), W(SR, 0), W(DIER, 2), W(CR1, CEN),
	AT(5), R(CNT, 0), T(7, ""), AT(6), R(CNT, 1), T(6, ""),
	AT(8), W(CR1, 0), AT(20), T(NONE, ""), W(CR1, CEN), AT(24), R(CNT, 2),
	EVERY(18, "I"), W(SR, 0), AT(25), W(CNT, 3), AT(30), R(CNT, 4),
	W(CR1, 0), AT(31), W(CR1, CEN), AT(36), R(CNT, 4), AT(37), R(CNT, 0),
	W(ARR, 0), AT(44), T(NONE, ""), R(CNT, 0), W(ARR, 4), AT(49), R(CNT, 1),
	W(PSC, 1), W(CCR1, 3), W(ARR, 5), W(SR, 0), T(12, ""),
	AT(61), R(CNT, 3), R(SR, 2), AT(79), R(CNT, 0), AT(83), R(CNT, 1)
};

static const Step remap[] = {
	W(OR, 1), R(OR, 1), W(CNT, 0x80001234), W(CR1, REMAP), R(CNT, 0x1234),
	W(EGR, 1), R(CNT, 0x80000000), W(CNT, 0x80000001), W(SR, 0), R(CNT, 1),
	W(CR1, 0), R(CNT, 0x80000001), W(CR1, CEN), AT(2), R(CNT, 0x80000002)
};

static const Step above[] = {
	W(CNT, 4), W(ARR, 2), W(CCR1, 6), W(CR1, CEN), AT(4), R(CNT, 6), R(SR, 2),
	W(SR, 0), AT(131064), R(CNT, 0), R(SR, 0x1d), W(SR, 0), W(CNT, 2),
	AT(131066), R(SR, 0x1d), W(SR, 0), W(CR1, CEN | DIR), W(ARR, 4),
	W(CCR1, 2), W(EGR, 1), W(SR, 0), AT(131074), R(CNT, 0), R(SR, 0x1e),
	W(SR, 0), AT(131076), R(CNT, 4), R(SR, 0x1f)
};

static const Step outside_compare[] = {
	W(ARR, 4), W(CCR1, 6), W(DIER, 2), W(CR1, CEN), AT(10), T(10, ""), R(SR, 0x1d),
	W(SR, 0), W(CCR1, 2), W(CR1, CEN | DIR), W(EGR, 1), W(SR, 0),
	AT(20), R(SR, 0x1f), W(SR, 0), W(EGR, 1), W(SR, 0),
	AT(28), R(CNT, 0), W(SR, 0), AT(30), R(SR, 0x1f)
};

static const Step centre[] = {
	W(ARR, 4), W(CCR1, 4), W(CR1, CEN | 0x20), AT(8), R(CNT, 4), R(CR1, 0x31),
	AT(16), R(CNT, 0), R(CR1, 0x21), AT(18), R(SR, 0x1d), W(SR, 0),
	W(EGR, 1), W(SR, 0), AT(36), R(SR, 0x1f), W(SR, 0), W(CCR1, 2),
	W(CR1, CEN | 0x60), W(EGR, 1), W(SR, 0), W(DIER, 2), T(4, ""),
	AT(40), R(CNT, 2), R(SR, 2), W(SR, 0), AT(44), R(CR1, 0x71),
	T(4, ""), AT(48), R(CNT, 2), R(SR, 3), AT(52), R(CR1, 0x61)
};

static const Step basic[] = {
	W(ARR, 4), W(PSC, 2), W(CR1, OPM | UDIS | CEN), W(EGR, 1), R(SR, 1),
	W(SR, 0), AT(6), R(CNT, 1), AT(30), EVERY(NONE, ""), R(CR1, 11), R(SR, 0),
	W(CR1, OPM | CEN | URS), W(PSC, 1), W(EGR, 1), R(SR, 0), R(CR1, 13),
	AT(49), R(CNT, 4), AT(50), EVERY(NONE, ""), R(CR1, 12), R(SR, 1),
	W(SR, 0), W(CR1, 0), T(NONE, ""), W(DIER, UDE), W(EGR, 1), R(DMAR, 0),
	W(DIER, 0), W(ARR, 0), W(CR1, CEN), AT(100), R(CNT, 0)
};

static const Step irq[] = {
	W(EGR, 3), W(DIER, 3), {ACTIVE, 0, 1, ""}, EVERY(NONE, "II"), EVERY(NONE, "AA"),
	W(SR, 0), W(EGR, 3), EVERY(NONE, "AA"), W(DIER, 7), W(EGR, 4), EVERY(NONE, "AI"),
	W(SR, 0), W(EGR, 0xe0), W(DIER, 0xe0), EVERY(NONE, "II"), EVERY(NONE, "AA"),
	{ACTIVE, 0, 0, ""}, EVERY(NONE, "AIAI"), W(SR, 0), T(NONE, ""),
	W(BDTR, 0x8000), W(EGR, 0x100), R(SR, 0), W(EGR, 0x80), R(SR, 0x80), R(BDTR, 0x8000)
};

static const Step input[] = {
	W(CCMR1, 1), W(CCER, 1), W(CCMR1, 2), R(CCMR1, 2), W(CCR1, 9), R(CCR1, 9),
	W(EGR, 2), W(EGR, 2), R(SR, 2), R(CCR1, 9), R(SR, 2), W(DIER, 3), W(EGR, 1),
	EVERY(NONE, "II"), EVERY(NONE, "AIAI"), W(SR, 0), T(NONE, "")
};

static const Step repetition[] = {
	W(ARR, 4), W(RCR, 2), W(EGR, 1), W(SR, 0), W(CR1, CEN), AT(5), W(RCR, 0),
	R(SR, 0x1e), W(SR, 0), AT(10), R(SR, 0x1e), AT(15), R(SR, 0x1f),
	W(SR, 0), AT(20), R(SR, 0x1f), W(CR1, CEN | 0x60), W(RCR, 2), W(EGR, 1),
	W(SR, 0), AT(24), R(CR1, 0x71), AT(28), R(CR1, 0x61), R(SR, 0x1e),
	AT(32), R(SR, 0x1f)
};

static const uint64 skipped[][8] = {
	{'P', 16006, 1, 21, 999, 16, 6, TRUE},
	{'P', 16006, 4, 21, 999, 16, 4, TRUE},
	{'P', 16006, 1, 16005, 1, 16, 6, TRUE},
	{'P', 16006, 4, 16005, 1, 16, 4, TRUE}
};

static const Step preload[] = {
	{WATCH, 1, 1, ""}, {WATCH, 4, 1, ""}, W(ARR, 4), W(CCR1, 2), W(CCR2, 1), W(CCR3, 3),
	W(CCR4, 2), W(CCMR1, 0x6868), W(CCMR2, 0x7868), W(CCER, 0x1111), W(BDTR, 0x8000),
	W(CR1, CEN | ARPE), T(NONE, ""), AT(1), W(ARR, 7), W(PSC, 1), W(CCR1, 3),
	W(CCR2, 4), W(CCR3, 5), W(CCR4, 6), W(CR1, CEN), W(CCMR1, 0x6060), W(CCMR2, 0x7060),
	PWM(1, 5, 2), PWM(4, 5, 3), T(4, ""), AT(6), PWM(1, 5, 2),
	{READ, CNT, 0, "CPP"}, PWM(1, 16, 6), PWM(4, 16, 4), T(NONE, ""),
	AT(16006), {TICK, ATHRILL_DEVICE_TICK_DEADLINE, NONE, "PPPP", 0, skipped},
	R(CNT, 0), {WATCH, 1, 0, ""}, AT(16021), T(NONE, "P"),
	{WATCH, 4, 0, ""}, AT(16037), T(NONE, "")
};

static const Step late_watch[] = {
	W(ARR, 4), W(CCR1, 2), W(CCMR1, 0x68), W(CCER, 1), W(BDTR, 0x8000), W(CR1, CEN),
	AT(1), W(CCR1, 3), AT(6), {WATCH, 1, 1, ""}, PWM(1, 5, 2),
	{READ, CNT, 1, "CP", 0, (const uint64[][8]){{'C', 6}, {'P', 6, 1, 5, 1, 5, 3, TRUE}}},
	PWM(1, 5, 3), T(NONE, ""), AT(11), {WATCH, 1, 0, ""},
	{READ, CNT, 1, "C"}, {WATCH, 1, 1, ""}, W(CR1, CEN | 0x60), AT(19), T(NONE, "PP")
};

static const Step dma_burst[] = {
	{WATCH, 1, 1, ""}, W(ARR, 4), W(CCMR1, 0x6868), W(CCMR2, 0x6868), W(CCER, 0x1111),
	W(BDTR, 0x8000), W(DCR, 0x30d), W(DIER, UDE), {DMA, DMAR, 2, ""}, W(CR1, CEN), T(5, ""),
	AT(5), T(5, "PDCWCW"), R(CCR1, 1), R(CCR2, 2), PWM(1, 5, 0),
	AT(10), T(NONE, "P"), PWM(1, 5, 1), {SERVICE, 0, 0, "CW"}, R(CCR3, 3),
	{READ, DMAR, 0, "Cd"}, R(DMAR, 1), W(DCR, 0x30d), AT(15), T(5, "PDCWCW"),
	W(DCR, 0x00d), R(DMAR, 4), {SERVICE, 0, 0, "CdW"}, R(CCR1, 6),
	{DMA, DMAR, 0, ""}, AT(20), T(NONE, "PD"), {WRITE, DIER, 0, "CdW"}, W(DCR, 0x30d),
	W(DIER, UDE), W(CR1, CEN | URS), {WRITE, EGR, 1, "CPW"}, W(CR1, CEN | UDIS),
	{WRITE, EGR, 1, "CW"}, W(CR1, CEN), {DMA, DMAR, 4, ""}, {WRITE, EGR, 1, "CPDCWCWCWCdWW"},
	R(CCR1, 7), R(CCR4, 10), R(DMAR, 7), R(DMAR, 8), W(DMAR, 11), R(CCR3, 11),
	W(DCR, 0x1f13), R(DMAR, 0), W(DCR, 0x1f1f), R(DMAR, 0), W(DCR, 0x30d),
	{DMA, DMAR, 0, ""}, W(EGR, 1), {RESET, 0, 0, ""}, R(SR, 0), R(DCR, 0), {WRITE, EGR, 1, "CPW"}
};

static const Step direct[] = {
	W(ARR, 4), W(DCR, 0x20d), W(DIER, UDE), W(CR1, CEN), {DMA, CCR1, 3, ""},
	AT(10), T(NONE, "DCWCWCW"), AT(20), T(NONE, ""), R(CCR1, 3),
	{WRITE, DIER, 0, "CdW"}
};

static const Step small[] = {
	W(CCMR2, 0x6060), R(CCMR2, 0x6060), W(CCER, 0x1111), R(CCER, 0x1111),
	W(CCR3, 3), R(CCR3, 0), W(ARR, 4), W(CR1, CEN | DIR), W(DIER, UDE), W(DCR, 0x10d),
	{WRITE, EGR, 0xe1, "CDW"}, R(SR, 0x41), R(CNT, 4), W(DMAR, 2), {READ, DMAR, 0, "Cd"},
	AT(2), R(CNT, 3), W(SMCR, 1), R(SMCR, 1)
};

static const Step h7_small[] = {
	W(SMCR, 0x100001), R(SMCR, 1), W(BDTR, 0x8000), R(BDTR, 0), W(RCR, 2), R(RCR, 0),
	W(CCMR1, 0x60), W(CCER, 5), R(CCER, 1), W(ARR, 4), W(CCR1, 2), W(CR1, CEN),
	W(EGR, 0xe1), R(SR, 0x41), W(SR, 0), PWM(1, 10, 4), AT(10), R(SR, 7), W(0x68, 1), R(0x68, 0)
};

static const Step h7_advanced[] = {
	W(CR2, 0x20000), R(CR2, 0x20000), W(CCER, 0x100001), R(CCER, 1),
	W(SMCR, 0x100001), R(SMCR, 1), W(ARR, 4), W(CCR1, 2), W(PSC, 1), W(EGR, 1),
	W(CCMR1, 0x68), W(BDTR, 0x8000), W(CR1, CEN | ARPE), {WATCH, 1, 1, ""},
	AT(3), W(ARR, 7), W(PSC, 0), W(CCR1, 3), T(17, ""), PWM(1, 20, 8),
	AT(20), T(NONE, "P"), PWM(1, 16, 6), AT(16020), T(NONE, "PP"), R(CNT, 0)
};

static void check_image(Host *h, StateBuffer *image, const StateBuffer *before, int refusal)
{
	image->expect_refusal = refusal;
	AthrillStateIo io = state_io(image, ATHRILL_STATE_CHECK);
	model->state->fields(h->timer, &io);
	TEST_CHECK(image->refused == refusal && image->position == image->size);
	StateBuffer after = {0};
	save(h, &after);
	TEST_CHECK(before->size == after.size && !memcmp(before->data, after.data, before->size));
	free(after.data);
}

static void limits(void)
{
	Host a = {0}, b = {0};
	start(&a, TIM2, FALSE, FALSE, 0);
	start(&b, TIM2, FALSE, TRUE, 0);
	write_at(&a, CR1, CEN | DIR);
	write_at(&a, PSC, 2);
	write_at(&a, EGR, 1);
	write_at(&a, PSC, 0);
	a.bus.clock = 5;
	read_at(&a, CNT);
	write_at(&b, ARR, 4);
	write_at(&b, CR1, CEN);
	b.bus.clock = 1;
	read_at(&b, CNT);
	a.checking = b.checking = TRUE;
	StateBuffer image = {0}, before = {0};
	save(&a, &image);
	save(&b, &before);
	/* TIM2 has 16 stored words, a count and a direction, six shadows and two clocks. */
	size_t down = 17 * 4;
	size_t remainder = down + 1 + 6 * 4 + 8;
	TEST_CHECK(image.size == remainder + 8 + 3 * 4);
	TEST_CHECK(image.data[0] == (CEN | DIR) && image.data[down] == 1 && image.data[remainder] == 5);
	check_image(&b, &image, &before, 0);
	image.data[remainder] = 6;
	check_image(&b, &image, &before, 1);
	image.data[remainder] = 5;
	image.data[down] = 2;
	check_image(&b, &image, &before, 1);
	free(image.data);
	free(before.data);
	model->destroy(a.timer);
	model->destroy(b.timer);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	RUN(TIM1, FALSE, registers);
	RUN(TIM1, FALSE, irq);
	RUN(TIM1, FALSE, repetition);
	RUN(TIM1, FALSE, preload);
	RUN(TIM1, FALSE, late_watch);
	RUN(TIM1, FALSE, dma_burst);
	RUN(TIM2, FALSE, phase);
	RUN(TIM2, FALSE, remap);
	RUN(TIM2, FALSE, input);
	RUN(TIM3, FALSE, above);
	RUN(TIM3, FALSE, outside_compare);
	RUN(TIM3, FALSE, centre);
	RUN(TIM3, FALSE, direct);
	RUN(TIM6, FALSE, basic);
	RUN(TIM12, FALSE, small);
	RUN(TIM13, FALSE, small);
	RUN(TIM1, TRUE, h7_advanced);
	RUN(TIM2, TRUE, remap);
	RUN(TIM15, TRUE, h7_small);
	RUN(TIM16, TRUE, small);
	limits();
	return 0;
}
