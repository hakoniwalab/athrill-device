/* SPDX-License-Identifier: MIT */
#include "am1808_pwm.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x01f00000U
#define RATE 300000000U

typedef struct {
	uint64 time, period, high;
	unsigned kind, value;
} Call;

typedef struct {
	const AthrillDeviceModelOps *model;
	AthrillDeviceNode node;
	Am1808Pwm *pwm;
	void *beeper;
	AthrillDeviceGpioEdge enable;
	void *listener;
	std_bool restoring, checking;
	uint64 clock;
	Call calls[128];
	unsigned count;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static void log_call(Target *t, unsigned kind, unsigned value, uint64 time, uint64 period, uint64 high)
{
	TEST_CHECK(t->count < sizeof(t->calls) / sizeof(t->calls[0]));
	t->calls[t->count++] = (Call){ time, period, high, kind, value };
}

static uint64 now(void *context)
{
	return target(context)->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return RATE;
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	Target *t = target(context);
	log_call(t, 1, 2 * line.value + high, t->clock, 0, 0);
	return 0;
}

static void wake(void *context)
{
	Target *t = target(context);
	log_call(t, 2, 0, t->clock, 0, 0);
}

static void watch(void *context, uint32 channel, uint64 time, const AthrillDevicePwmSample *sample)
{
	log_call(target(context), 3, channel, time, sample->period_clocks, sample->high_clocks);
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	Target *t = target(context);
	*data = NULL;
	*size = t->model == &athrill_device_am1808_ecap_model ? 12 : 24;
	return strcmp(name, "athrill,pinmux") && strcmp(name, "enable-gpios");
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)target(context);
	static const uint32 mux[] = {3, 0, 1, 3, 1, 1};
	if (!strcmp(name, "clock-frequency")) {
		*value = RATE / 2;
	} else if (!strcmp(name, "athrill,pinmux")) {
		TEST_CHECK(index < 6);
		*value = mux[index];
	} else {
		TEST_CHECK(!strcmp(name, "enable-gpios") && index == 2);
		*value = 0;
	}
	return 0;
}

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)target(context);
	TEST_CHECK(!index);
	*base = BASE;
	*size = 0x2000;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	TEST_CHECK(!name && index < 2);
	line->value = index + 1;
	return 0;
}

static sint32 get_pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *out)
{
	Target *t = target(context);
	TEST_CHECK(!strcmp(name, "pwms") && !index);
	*out = (AthrillDevicePwmChannel){ .ops = t->model->pwm, .instance = t->pwm, .channel = 2 };
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)target(context);
	TEST_CHECK(!strcmp(name, "enable-gpios") && !index);
	line->value = 111;
	return 0;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *listener)
{
	Target *t = target(context);
	TEST_CHECK(line.value == 111);
	t->enable = callback;
	t->listener = listener;
	return 0;
}

static sint32 gpio_read(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	(void)target(context);
	TEST_CHECK(line.value == 111);
	*high = TRUE;
	return 0;
}

static const AthrillDeviceModelOps *beeper = &athrill_device_pwm_beeper_model;

static void start(Target *t, const AthrillDeviceModelOps *model, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {
		.get_property = property, .get_u32 = get_u32, .get_reg = reg
	};
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = now, .time_frequency_hz = frequency, .irq_set = irq, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .request_tick = wake, .get_pwm = get_pwm,
		.get_gpio = get_gpio, .watch_gpio = watch_gpio, .gpio_read = gpio_read
	};
	t->node = (AthrillDeviceNode){ .path = "/pwm", .ops = &node_ops, .context = t };
	AthrillDeviceCreateArgs create = { &ops, t, &t->node };
	AthrillDeviceConnectArgs connect = { &resources, t };
	t->model = model;
	t->restoring = restore;
	void *instance;
	TEST_CHECK(model->create(&create, &instance) == 0);
	t->pwm = instance;
	TEST_CHECK(model->connect(t->pwm, &connect) == 0);
	TEST_CHECK(model->reset(t->pwm) == 0);
	TEST_CHECK(model->pwm->watch_changes(t->pwm, 1, watch, t) == 0);
	if (t->pwm->channels == 2) {
		TEST_CHECK(beeper->create(&create, &t->beeper) == 0);
		TEST_CHECK(beeper->connect(t->beeper, &connect) == 0);
		TEST_CHECK(beeper->reset(t->beeper) == 0);
	}
	t->count = 0;
}

static void stop(Target *t)
{
	if (t->beeper) {
		beeper->destroy(t->beeper);
	}
	t->model->destroy(t->pwm);
}

typedef struct {
	uint64 time;
	enum { MUX, WRITE, READ, TICK, SAMPLE, ENABLE } op;
	unsigned offset, value;
} Step;

/* Channel B changes at zero on clock 22, during the falling enable edge. */
static const Step ehrpwm[] = {
	{0, MUX, 0, 0x11}, {0, WRITE, 0, 11}, {0, WRITE, 10, 9},
	{0, WRITE, 14, 0x50}, {0, WRITE, 18, 6}, {0, WRITE, 20, 3},
	{0, WRITE, 22, 0x21}, {0, WRITE, 24, 0x102}, {0, WRITE, 0, 8},
	{0, WRITE, 0x34, 2}, {0, WRITE, 0x32, 1}, {2, SAMPLE, 2, 0},
	{5, WRITE, 14, 0}, {6, WRITE, 20, 7}, {8, WRITE, 18, 4},
	{10, WRITE, 0, 0}, {11, WRITE, 10, 11}, {21, TICK, 0, 0},
	{22, ENABLE, 0, 0}, {22, READ, 8, 0}, {23, ENABLE, 0, 1},
	{24, WRITE, 0x32, 9}, {26, WRITE, 0x38, 1}, {28, WRITE, 26, 0xc7},
	{28, WRITE, 28, 8}, {29, TICK, 0, 0}, {30, TICK, 0, 0},
	{31, WRITE, 28, 0}, {32, TICK, 0, 0}, {33, WRITE, 0, 2},
	{35, WRITE, 6, 5}, {35, WRITE, 0, 0x46}, {36, TICK, 0, 0},
	{40, READ, 8, 3}, {42, WRITE, 0, 1}, {46, SAMPLE, 1, 0},
	{49, WRITE, 0, 3}, {50, MUX, 0, 0}, {51, MUX, 0, 0x11},
	{52, WRITE, 0x1040, 0x80}, {53, READ, 0x1040, 0x80}, {54, TICK, 0, 0}
};

static const Step ecap[] = {
	{0, MUX, 0, 1}, {0, WRITE, 8, 9}, {0, WRITE, 12, 3}, {0, WRITE, 0x2a, 0x210},
	{5, WRITE, 16, 11}, {6, WRITE, 20, 7}, {7, READ, 0x2e, 0x80},
	{17, TICK, 0, 0}, {18, TICK, 0, 0}, {18, READ, 0, 9}, {18, READ, 8, 11},
	{18, READ, 12, 7}, {19, WRITE, 0x2c, 0}, {19, SAMPLE, 1, 0}, {20, READ, 0, 0},
	{21, WRITE, 0x2c, 0x40}, {22, READ, 0x2e, 0xc1}, {23, WRITE, 0x30, 0xff},
	{25, WRITE, 0x2a, 0x610}, {29, SAMPLE, 1, 0}, {41, TICK, 0, 0},
	{42, TICK, 0, 0}, {43, WRITE, 0x2a, 0}, {44, WRITE, 0, 0xfffffffe},
	{45, WRITE, 0x2a, 0x10}, {46, WRITE, 0x30, 0xff}, {47, WRITE, 0x2c, 0x20},
	{49, TICK, 0, 0}, {50, READ, 0x2e, 0x21}, {51, READ, 0, 1}
};

static uint64 step(Target *t, const Step *s)
{
	t->clock = s->time;
	t->count = 0;
	uint64 result = 0;
	unsigned size = t->pwm->channels == 1 && s->offset < 0x28 ? 4 : 2;
	switch (s->op) {
	case MUX: {
		uint32 regs[0x184 / 4] = {0};
		regs[0x120 / 4 + 3] = s->value;
		regs[0x180 / 4] = s->value ? 0x1000 : 0;
		am1808_pwm_syscfg(t->pwm, regs);
		break;
	}
	case WRITE:
		TEST_CHECK(!t->model->mmio->write(t->pwm, BASE + s->offset, size, s->value));
		break;
	case READ:
		TEST_CHECK(!t->model->mmio->read(t->pwm, BASE + s->offset, size, &result));
		TEST_CHECK(result == s->value);
		break;
	case TICK: {
		AthrillDeviceTickResult tick = {0};
		TEST_CHECK(!t->model->tick(t->pwm, t->clock, &tick));
		TEST_CHECK(tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		result = tick.next_event_interval;
		break;
	}
	case SAMPLE: {
		AthrillDevicePwmSample sample;
		TEST_CHECK(!t->model->pwm->sample(t->pwm, s->offset, &sample));
		result = sample.period_clocks;
		log_call(t, 4, sample.enabled, t->clock, result, sample.high_clocks);
		break;
	}
	case ENABLE:
		t->enable(t->listener, s->value);
		break;
	}
	return result;
}

static void compare_wave(const PwmWave *a, const PwmWave *b)
{
	TEST_CHECK(a->start == b->start && a->first == b->first && a->step == b->step);
	TEST_CHECK(a->period == b->period && a->phase == b->phase && a->count == b->count);
	TEST_CHECK(a->running == b->running && a->inverted == b->inverted);
	for (unsigned i = 0; i < 2; i++) {
		TEST_CHECK(a->selected[i] == b->selected[i] && a->level[i] == b->level[i]);
	}
	for (unsigned i = 0; i < a->count; i++) {
		TEST_CHECK(a->edges[i].phase == b->edges[i].phase);
		TEST_CHECK(a->edges[i].action[0] == b->edges[i].action[0]);
		TEST_CHECK(a->edges[i].action[1] == b->edges[i].action[1]);
	}
}

static const PwmWave *span(const Am1808Pwm *p, unsigned i)
{
	return &p->history[(p->history_next + AM1808_PWM_HISTORY - p->history_count + i) % AM1808_PWM_HISTORY];
}

static void compare(const Target *a, const Target *b)
{
	const Am1808Pwm *p = a->pwm, *q = b->pwm;
	TEST_CHECK(a->count == b->count);
	for (unsigned i = 0; i < a->count; i++) {
		const Call *x = &a->calls[i], *y = &b->calls[i];
		TEST_CHECK(x->kind == y->kind && x->value == y->value && x->time == y->time);
		TEST_CHECK(x->period == y->period && x->high == y->high);
	}
	TEST_CHECK(p->gate == q->gate && p->running == q->running);
	TEST_CHECK(p->next == q->next && p->step == q->step && p->due == q->due);
	TEST_CHECK(p->ticks == q->ticks && p->reset_time == q->reset_time);
	compare_wave(&p->wave, &q->wave);
	TEST_CHECK(p->history_count == q->history_count);
	for (unsigned i = 0; i < p->history_count; i++) {
		compare_wave(span(p, i), span(q, i));
	}
	for (unsigned i = 0; i < p->channels; i++) {
		TEST_CHECK(p->level[i] == q->level[i] && p->before[i] == q->before[i]);
		TEST_CHECK(p->selected[i] == q->selected[i]);
		uint64 from = p->history_count ? span(p, 0)->start : p->reset_time;
		uint64 x, y;
		TEST_CHECK(!a->model->pwm->high_time_at_boundary(a->pwm, i + 1, from, a->clock, &x));
		TEST_CHECK(!b->model->pwm->high_time_at_boundary(b->pwm, i + 1, from, b->clock, &y));
		TEST_CHECK(x == y);
	}
}

static void restore(Target *a, Target *b)
{
	start(b, a->model, TRUE);
	b->clock = a->clock;
	a->checking = b->checking = TRUE;
	state_check(a->model->state, a->pwm, b->pwm);
	if (a->beeper) {
		state_check(beeper->state, a->beeper, b->beeper);
	}
	a->checking = b->checking = b->restoring = FALSE;
	a->count = 0;
	compare(a, b);
}

static void run(const AthrillDeviceModelOps *model, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		start(&a, model, FALSE);
		for (size_t i = 0; i < cut; i++) {
			(void)step(&a, &steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			uint64 result = step(&a, &steps[i]);
			TEST_CHECK(step(&b, &steps[i]) == result);
			compare(&a, &b);
		}
		stop(&a);
		stop(&b);
	}
}

static void wrapped_history(void)
{
	Target a = {0}, b = {0};
	start(&a, &athrill_device_am1808_ecap_model, FALSE);
	for (unsigned i = 0; i < 4; i++) {
		(void)step(&a, &ecap[i]);
	}
	for (unsigned i = 1; i <= AM1808_PWM_HISTORY + 3; i++) {
		(void)step(&a, &(Step){i, WRITE, 0x2a, i & 1 ? 0x610 : 0x210});
	}
	TEST_CHECK(a.pwm->history_count == AM1808_PWM_HISTORY && a.pwm->history_next == 3);
	restore(&a, &b);
	TEST_CHECK(b.pwm->history_next == 0);
	for (unsigned i = 0; i < 2; i++) {
		Step change = {a.clock + 1, WRITE, 12, i + 1};
		(void)step(&a, &change);
		(void)step(&b, &change);
		compare(&a, &b);
		uint64 high;
		TEST_CHECK(b.model->pwm->high_time_at_boundary(b.pwm, 1, 0, b.clock, &high) != 0);
	}
	stop(&a);
	stop(&b);
}

int main(void)
{
	run(&athrill_device_am1808_ehrpwm_model, ehrpwm, sizeof(ehrpwm) / sizeof(ehrpwm[0]));
	run(&athrill_device_am1808_ecap_model, ecap, sizeof(ecap) / sizeof(ecap[0]));
	wrapped_history();
	return 0;
}
