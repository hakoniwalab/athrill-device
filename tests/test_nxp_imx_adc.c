/* SPDX-License-Identifier: MIT */
/* docs/design/state/nxp-imx-adc.md, whose numbers stand here. */
#include "models.h"
#include "state_image.h"

enum { BASE = 0x400c4000, CLOCK = 144, TARGET = 576, IRQ = 67, SIZE = 0x5c };
enum { HC0 = 0x00, HS = 0x20, R0 = 0x24, CFG = 0x44, GC = 0x48, GS = 0x4c, CV = 0x50, OFS = 0x54, CAL = 0x58 };
enum { PX4_CFG = 0x10258, PX4_LENGTH = 784, CALIBRATION = 10000 * 16 };	/* 12 bits, IPG / 4, 21 clocks for the sample: 49 * 4 * 4 */

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	uint64 now, size;
	uint32 clock, reference, cells[40], cell_count, calls, ticks;
	std_bool irq, handling, no_interrupt;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_nxp_imx_adc_model;

static sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = BASE;
	*size = ((World *)context)->size;
	return n ? -1 : 0;
}

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	const World *w = context;
	if (!strcmp(name, "athrill,adc-channel-microvolts")) {
		*value = index < w->cell_count ? w->cells[index] : 0U;
		return index < w->cell_count ? 0 : -1;
	}
	*value = !strcmp(name, "clock-frequency") ? w->clock : !strcmp(name, "athrill,adc-reference-microvolt") ? w->reference : 0U;
	return index || !*value ? -1 : 0;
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
static uint64 frequency(void *context) { (void)context; return TARGET; }

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
};
static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake
};
static const AthrillDeviceNodeOps node_ops = {.get_reg = region, .get_u32 = number};

static sint32 create(World *w)
{
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs args = {&target, w, &w->node};
	return model->create(&args, &w->instance);
}

static void begin(World *w)
{
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!create(w) && !model->connect(w->instance, &connect) && !model->reset(w->instance));
}

static const World board = {.size = SIZE, .clock = CLOCK, .cells = {13, 2500000, 0, 1, 15, 3299999, 7, 806, 5, 1650000, 4, 1649999}, .cell_count = 12};

static void start(World *w)
{
	*w = board;
	begin(w);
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

static uint32 reset_value(uint32 offset) { return offset < HS ? 0x1fU : offset == CFG ? 0x200U : 0U; }

/* Each bit of each register: kept, ignored or refused, and the values after a reset. */
static void registers(void)
{
	World w;
	uint64 value;
	start(&w);
	for (uint32 at = 0; at < SIZE; at += 4U) {
		uint32 kept = at < HS ? 0x9fU : at == CFG ? 0x1ffffU : at == GC ? 0x7fU : at == CV ? 0x0fff0fffU : at == CAL ? 0xfU : 0U;
		uint32 no = at == CFG ? 0x3802U : at == GC ? 0x52U : at == OFS ? 0x1fffU : 0U;
		TEST_CHECK(get(&w, at) == reset_value(at));
		for (uint32 b = 0; b < 32U; b++) {
			uint32 bit = 1U << b, before = get(&w, at);
			if (at == GC && bit == 0x80U) {
				continue;
			}
			std_bool refused = (no & bit) != 0U || (at == HC0 && bit == 0x10U);
			TEST_CHECK((put(&w, at, bit) != 0) == refused && get(&w, at) == (refused ? before : at == GS ? 0U : kept & bit));
		}
		TEST_CHECK(!model->reset(w.instance) && get(&w, at) == reset_value(at));
	}
	TEST_CHECK(put(&w, CFG, 0xc) && !put(&w, CFG, 0x1c7fdU ^ 0x4U) && get(&w, CFG) == (0x1c7fdU ^ 0x4U));
	TEST_CHECK(model->mmio->read(w.instance, BASE + CFG, 2, &value) && model->mmio->write(w.instance, BASE + CFG, 1, 0));
	TEST_CHECK(model->mmio->read(w.instance, BASE + CFG + 2U, 4, &value) && model->mmio->read(w.instance, BASE - 4U, 4, &value));
	TEST_CHECK(model->mmio->read(w.instance, BASE + SIZE, 4, &value) && put(&w, SIZE, 0) && put(&w, CFG + 1U, 0));
	TEST_CHECK(model->mmio->write(w.instance, BASE + (1ULL << 32) + CFG, 4, 0) && model->mmio->read(w.instance, BASE, 4, NULL));
	stop(&w);
}

/* As PX4 begins: calibration, then the channel with the 5 V of the board. */
static void px4(void)
{
	World w;
	start(&w);
	w.now = 1000;
	TEST_CHECK(!put(&w, CFG, PX4_CFG) && !put(&w, GS, 2) && !put(&w, GC, 0x80) && w.ticks == 1U);
	TEST_CHECK(get(&w, GC) == 0x80U && get(&w, GS) == 1U && get(&w, HS) == 0U && tick(&w) == CALIBRATION);
	w.now += CALIBRATION - 1;
	TEST_CHECK(get(&w, GC) == 0x80U && tick(&w) == 1U);
	w.now++;
	TEST_CHECK(get(&w, HS) == 1U && get(&w, GC) == 0U && get(&w, GS) == 0U && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(get(&w, R0) == 0U && get(&w, HS) == 0U);
	TEST_CHECK(!put(&w, GC, 0x20) && !put(&w, HC0, 13) && w.ticks == 2U && tick(&w) == (3 + 4 * 46) * 16);
	w.now += (3 + 4 * 46) * 16;
	TEST_CHECK(get(&w, HS) == 1U && get(&w, R0) == 3103U && get(&w, R0) == 3103U && get(&w, HS) == 0U && !w.calls);
	stop(&w);
}

/* T01 T03: every setting of the time, each on its own clock. */
static void times(void)
{
	World w;
	start(&w);
	for (uint32 cfg = 0; cfg < 0x10000U; cfg++) {
		if ((cfg & 0x3c82U) || (cfg & 0xcU) == 0xcU) {	/* refused, or without an effect on the time */
			continue;
		}
		for (uint32 average = 0; average < 2U; average++) {
			static const uint32 long_sample[] = {13, 17, 21, 25}, short_sample[] = {3, 5, 7, 9}, bits[] = {17, 21, 25}, samples[] = {4, 8, 16, 32};
			uint32 sample = (cfg & 0x10U ? long_sample : short_sample)[cfg >> 8 & 3U];
			uint32 clocks = 3U + (average ? samples[cfg >> 14] : 1U) * (bits[cfg >> 2 & 3U] + sample);
			uint32 divided = (cfg & 1U ? 2U : 1U) * (1U << (cfg >> 5 & 3U));
			TEST_CHECK(!put(&w, CFG, cfg) && !put(&w, GC, average << 5) && !put(&w, HC0, 13));
			TEST_CHECK(tick(&w) == 4ULL * clocks * divided && !put(&w, GC, 0x80) && tick(&w) == 40000ULL * divided);
		}
	}
	static const struct { uint32 at, value; } none[] = {{CFG, 0x10088}, {CFG, 0x408}, {GC, 1}, {GC, 4}, {GC, 8}};	/* U8 */
	for (uint32 n = 0; n < 5U; n++) {
		TEST_CHECK(!put(&w, GC, 0) && !put(&w, CFG, 8) && !put(&w, none[n].at, none[n].value) && !put(&w, HC0, 13) && tick(&w) == 31U * 4U);
	}
	stop(&w);
	w = board;				/* 28 clocks of 5 are 3225.6 of the target */
	w.clock = 5;
	begin(&w);
	TEST_CHECK(!put(&w, CFG, 8) && !put(&w, HC0, 13) && !put(&w, CFG, 8) && !put(&w, CFG, 8));
	TEST_CHECK(!put(&w, HC0, 13) && tick(&w) == 3572U);	/* 31 * 576 / 5 = 3571.2 */
	stop(&w);
}

static uint32 convert(World *w, uint32 channel)
{
	TEST_CHECK(!put(w, HC0, channel));
	w->now += 1000000;
	return get(w, R0);
}

/* V01 P04 P05 */
static void values(void)
{
	World w;
	start(&w);
	for (uint32 mode = 0; mode < 3U; mode++) {
		uint32 most = 256U << 2U * mode;
		TEST_CHECK(!put(&w, CFG, mode << 2));
		for (uint32 channel = 0; channel < 32U; channel++) {
			static const uint32 at_13[] = {193, 775, 3103};
			uint32 value = channel == 13U ? at_13[mode] : channel == 15U || channel == 25U ? most - 1U : channel == 7U && mode == 2U ? 1U :
				channel == 5U ? most / 2U : channel == 4U ? most / 2U - 1U : 0U;
			if (channel < 16U || channel == 25U) {
				TEST_CHECK(convert(&w, channel) == value);
			} else {
				TEST_CHECK((put(&w, HC0, channel) != 0) == (channel != 31U) && get(&w, HC0) == (channel == 31U ? 31U : channel < 25U ? 15U : 25U));
			}
		}
	}
	stop(&w);
	w = (World){.size = SIZE, .clock = CLOCK, .reference = 5000000, .cells = {0, 5000000, 1, UINT32_MAX, 2, 2500000, 3, 4998780}, .cell_count = 8};
	begin(&w);
	TEST_CHECK(!put(&w, CFG, 8) && convert(&w, 0) == 4095U && convert(&w, 1) == 4095U && convert(&w, 2) == 2048U && convert(&w, 3) == 4095U);
	stop(&w);
	w.reference = 1000000;
	w.cells[7] = 999;
	begin(&w);
	TEST_CHECK(!put(&w, CFG, 8) && convert(&w, 3) == 4U);
	stop(&w);
}

/* W01 W03 W04 E01: what gives up a conversion and a calibration, and what does not. */
static void given_up(void)
{
	static const struct { uint32 at, value; std_bool ends, refused; } ways[] = {
		{HC0, 31, TRUE, FALSE}, {CFG, PX4_CFG, TRUE, FALSE}, {GC, 0, TRUE, FALSE}, {HC0, 16, FALSE, TRUE}, {CFG, 2, FALSE, TRUE}, {GC, 2, FALSE, TRUE},
		{0x04, 1, FALSE, FALSE}, {0x1c, 1, FALSE, FALSE}, {HS, 1, FALSE, FALSE}, {R0, 1, FALSE, FALSE}, {GS, 2, FALSE, FALSE}, {CV, 1, FALSE, FALSE},
		{OFS, 0, FALSE, FALSE}, {OFS, 1, FALSE, TRUE}, {CAL, 1, FALSE, FALSE}
	};
	for (uint32 calibrating = 0; calibrating < 2U; calibrating++) {
		for (uint32 n = 0; n < sizeof(ways) / sizeof(ways[0]); n++) {
			World w;
			start(&w);
			TEST_CHECK(!put(&w, CFG, PX4_CFG) && convert(&w, 13) == 3103U && !put(&w, HC0, 15) && (!calibrating || !put(&w, GC, 0x80)));
			w.now += 10;
			TEST_CHECK((put(&w, ways[n].at, ways[n].value) != 0) == ways[n].refused);
			uint32 failed = calibrating && ways[n].ends ? 2U : 0U;
			TEST_CHECK(get(&w, GS) == failed + !ways[n].ends && get(&w, GC) == (calibrating && !ways[n].ends ? 0x80U : 0U));
			TEST_CHECK(!put(&w, GS, 1) && get(&w, GS) == failed + !ways[n].ends);
			w.now += CALIBRATION;
			TEST_CHECK(get(&w, HS) == !ways[n].ends && get(&w, R0) == (ways[n].ends ? 3103U : calibrating ? 0U : 4095U));
			TEST_CHECK(!put(&w, GS, 2) && get(&w, GS) == 0U);
			stop(&w);
		}
	}
	/* A new one begins at the write, and the end of the old one is forgotten. */
	World w;
	start(&w);
	TEST_CHECK(!put(&w, CFG, PX4_CFG) && !put(&w, HC0, 15));
	w.now = 100;
	TEST_CHECK(!put(&w, HC0, 13) && tick(&w) == PX4_LENGTH);
	w.now = PX4_LENGTH;
	TEST_CHECK(get(&w, HS) == 0U && !put(&w, GC, 0x80) && get(&w, GS) == 1U && !put(&w, GC, 0x80) && get(&w, GS) == 3U);
	TEST_CHECK(tick(&w) == CALIBRATION);
	w.now += CALIBRATION;
	TEST_CHECK(get(&w, HS) == 1U && !put(&w, CFG, PX4_CFG) && get(&w, HS) == 1U && !put(&w, GC, 0) && get(&w, HS) == 1U && get(&w, GS) == 2U);
	TEST_CHECK(!put(&w, GC, 0x80) && get(&w, HS) == 0U);
	stop(&w);
}

/* C03 I01 I02 */
static void interrupts(void)
{
	World w;
	start(&w);
	TEST_CHECK(!put(&w, CFG, PX4_CFG) && !put(&w, HC0, 0x8d) && get(&w, HC0) == 0x8dU && !w.calls && w.ticks == 1U);
	w.now = PX4_LENGTH;
	TEST_CHECK(get(&w, CFG) == PX4_CFG && w.irq && w.calls == 1U && w.ticks == 2U);	/* A02: a read tells it */
	TEST_CHECK(tick(&w) == 1U && w.calls == 2U);
	w.handling = TRUE;
	TEST_CHECK(tick(&w) == 1U && w.calls == 2U && get(&w, HS) == 1U && w.irq);
	TEST_CHECK(get(&w, R0) == 3103U && !w.irq && w.calls == 3U && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	w.handling = FALSE;
	TEST_CHECK(!put(&w, HC0, 0x8d));
	w.now *= 2;
	TEST_CHECK(tick(&w) == 1U && w.irq && w.calls == 5U && put(&w, HC0, 0x90) && w.irq);
	TEST_CHECK(!put(&w, HC0, 0x8d) && !w.irq && w.calls == 6U);
	w.now *= 2;
	TEST_CHECK(put(&w, OFS, 1) && w.irq && w.calls == 7U);			/* so does a write that is refused */
	TEST_CHECK(!model->reset(w.instance) && !w.irq && w.calls == 8U && get(&w, HS) == 0U && get(&w, R0) == 0U);
	TEST_CHECK(!put(&w, HC0, 0x8d));
	w.now *= 2;
	TEST_CHECK(!put(&w, HC0, 31) && !w.irq && w.calls == 10U);		/* over, and cleared by the same write */
	TEST_CHECK(!put(&w, GC, 0x80) && !put(&w, GC, 0) && get(&w, GS) == 2U && !model->reset(w.instance) && get(&w, GS) == 0U);
	TEST_CHECK(!put(&w, 0x04, 0x80) && !put(&w, HC0, 13));			/* the AIEN of HC1 has no effect */
	w.now *= 2;
	TEST_CHECK(get(&w, HS) == 1U && !w.irq && w.calls == 10U);
	TEST_CHECK(!put(&w, HC0, 13) && !put(&w, GC, 0x80) && !model->reset(w.instance) && get(&w, GS) == 0U && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	AthrillDeviceConnectArgs connect = {&resources, &w};
	w.no_interrupt = TRUE;
	TEST_CHECK(model->connect(w.instance, &connect));
	stop(&w);
}

/* P: boards that are refused. */
static void boards(void)
{
	static const struct { uint64 size; uint32 clock, reference, count, cells[4]; } bad[] = {
		{SIZE - 4, CLOCK, 0, 0, {0}}, {SIZE, 0, 0, 0, {0}}, {SIZE, CLOCK, 999999, 0, {0}}, {SIZE, CLOCK, 5000001, 0, {0}},
		{SIZE, CLOCK, 0, 2, {16, 1}}, {SIZE, CLOCK, 0, 4, {3, 1, 3, 1}}, {SIZE, CLOCK, 0, 3, {3, 1, 4}}, {SIZE, CLOCK, 0, 1, {3}}
	};
	for (uint32 n = 0; n < sizeof(bad) / sizeof(bad[0]); n++) {
		World w = {.size = bad[n].size, .clock = bad[n].clock, .reference = bad[n].reference, .cell_count = bad[n].count};
		memcpy(w.cells, bad[n].cells, sizeof(bad[n].cells));
		TEST_CHECK(create(&w) && !w.instance);
	}
	World w = board;
	w.node = (AthrillDeviceNode){.ops = &node_ops, .context = &w};
	AthrillDeviceCreateArgs args = {NULL, &w, &w.node};
	TEST_CHECK(model->create(&args, &w.instance) && !w.instance);
}

static void same(World *a, World *b)
{
	TEST_CHECK(a->irq == b->irq && a->calls == b->calls && a->ticks == b->ticks && tick(a) == tick(b));
	for (uint32 at = 0; at < SIZE; at += 4U) {
		TEST_CHECK(get(a, at) == get(b, at));
	}
}

/* B01: saved with nothing, a conversion, a calibration and a result, into a part that was busy with something else. */
static void saved(void)
{
	for (uint32 way = 0; way < 4U; way++) {
		World a, b;
		StateImage image = {0};
		start(&a);
		for (uint32 n = 1; n < 8U; n++) {
			TEST_CHECK(!put(&a, 4U * n, 0x80U + n));
		}
		TEST_CHECK(!put(&a, CFG, PX4_CFG) && !put(&a, CV, 0x01230456) && !put(&a, CAL, 9) && !put(&a, GC, 0x80) && !put(&a, GC, 0x25));
		TEST_CHECK(way == 0U || !put(&a, HC0, 0x8d));
		TEST_CHECK(way != 2U || !put(&a, GC, 0x80));
		a.now = way == 3U ? 5000 : 500;
		TEST_CHECK(way != 3U || (tick(&a) == 1U && a.irq));
		TEST_CHECK(state_image_pass(model, a.instance, &image, ATHRILL_STATE_SAVE) && image.cursor == (way == 1U || way == 2U ? 17U : 16U));
		start(&b);
		TEST_CHECK(!put(&b, HC0, 0x8f) && (way == 3U || !put(&b, GC, 0x80)));
		b.now = a.now;
		b.irq = a.irq;
		a.calls = a.ticks = b.calls = b.ticks = 0U;
		TEST_CHECK(state_image_pass(model, b.instance, &image, ATHRILL_STATE_LOAD) && !b.calls);
		for (uint32 n = 0; n < 6U; n++) {
			same(&a, &b);
			a.now += 700;
			b.now = a.now;
		}
		a.now += CALIBRATION;
		b.now = a.now;
		same(&a, &b);
		stop(&a);
		stop(&b);
	}
	TEST_CHECK(model->state->version == 1U && !strcmp(model->state->type, "nxp,imx-adc"));
}

static void spoil(World *w, const char *name, uint32 n, uint64 value, std_bool good)
{
	StateImage image = {0};
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK));
	image.words[state_image_find(&image, name, n)] = value;
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK) == good);
}

/* C02 */
static void refused(void)
{
	static const struct { const char *name; uint32 n, keep, no; } words[] = {
		{"regs[n]", 8, 0x1ffffU, 0x3802U}, {"regs[n]", 9, 0x7fU, 0x52U}, {"regs[n]", 10, 0x0fff0fffU, 0},
		{"regs[n]", 11, 0xfU, 0}, {"data", 0, 0xfffU, 0}
	};
	World w;
	start(&w);
	for (uint32 b = 0; b < 32U; b++) {
		for (uint32 n = 0; n < 5U; n++) {
			spoil(&w, words[n].name, words[n].n, 1U << b, (words[n].keep & ~words[n].no) >> b & 1U);
		}
		for (uint32 n = 0; n < 8U; n++) {
			spoil(&w, "regs[n]", n, 1U << b, (0x9fU >> b & 1U) && (n || b != 4U));
		}
	}
	spoil(&w, "regs[n]", 8, 0xc, FALSE);
	spoil(&w, "data", 0, 4095, TRUE);
	spoil(&w, "busy", 0, 1, FALSE);			/* HC0 has no channel */
	spoil(&w, "busy", 0, 3, FALSE);
	spoil(&w, "failed", 0, 1, TRUE);
	spoil(&w, "failed", 0, 2, FALSE);
	spoil(&w, "done", 0, 1, TRUE);
	spoil(&w, "done", 0, 2, FALSE);
	TEST_CHECK(!put(&w, HC0, 13));
	spoil(&w, "done", 0, 1, FALSE);
	spoil(&w, "regs[n]", 0, 31, FALSE);
	spoil(&w, "busy", 0, 2, TRUE);
	spoil(&w, "due", 0, UINT64_MAX, TRUE);
	TEST_CHECK(!put(&w, GC, 0x80));
	spoil(&w, "done", 0, 1, FALSE);
	spoil(&w, "regs[n]", 0, 31, TRUE);
	stop(&w);
}

int main(void)
{
	registers();
	px4();
	times();
	values();
	given_up();
	interrupts();
	boards();
	saved();
	refused();
	printf("nxp-imx-adc: all passed\n");
	return 0;
}
