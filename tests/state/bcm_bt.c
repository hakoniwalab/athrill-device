/* docs/design/state/bcm-bt.md
 * SPDX-License-Identifier: MIT
 */
#include "bt_world.h"

static uint64 model_byte(void *chip, uint8 byte) { return model->uart->receive_byte(chip, byte) == 0; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	uint8 b[80];
	w->clock = clock;
	switch (e->op) {
	case DRAIN:
		for (uint64 at = e->a; at; at -= e->b) {
			w->clock = clock - at + e->b;
			(void)model->tick(w->chip, w->clock, &result);
		}
		return result.next_event_interval;
	case TICK:
		if (model->tick(w->chip, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case RESET: return (uint64)(int64_t)model->reset(w->chip);
	case POWER: w->shutdown(w->chip, (std_bool)e->a); return 0;
	case BAUD: w->flow.baud = (uint32)e->a; return 0;
	case RTS:
		w->flow.rts = (std_bool)e->a;
		((const UartFlowOps *)model->uart)->rts_changed(w->chip);
		return 0;
	case HEARS: {
		AthrillDeviceBusFrame frame = {.data = b, .size = write_frame(&w->around, e, b)};
		uint64 back = e->a >> 32;
		heard(&w->around, b);
		w->start = back < clock ? clock - back : 0U;
		w->listener->received(w->chip, clock, &frame);
		return 0;
	}
	default: return says(model_byte, w->chip, e);
	}
}

/* F */

static void start(void *context, unsigned config)
{
	F *f = context;
	f->hz = configs[config].hz;
	f->bus = configs[config].bus;
	f->bcm43455 = config == BCM43455;
	f->rate = 115200;
	f->rts = TRUE;
	memcpy(f->own, own_of(config), 6);
	f->world = &((Formula *)context)->around;
	memcpy(((Formula *)context)->around.own, f->own, 6);
	power(f, FALSE);
}

static uint64 f_byte(void *f, uint8 byte) { return from_host(f, byte) == 0; }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint8 b[80];
	uint64 next = 0;
	(void)known;
	f->clock = clock;
	f->world = &((Formula *)context)->around;
	switch (e->op) {
	case DRAIN:
		for (uint64 at = e->a; at; at -= e->b) {
			f->clock = clock - at + e->b;
			next = tick(f);
		}
		return next;
	case TICK: return tick(f);
	case RESET: power(f, FALSE); return 0;
	case POWER: power(f, (std_bool)e->a); return 0;
	case BAUD: f->rate = (uint32)e->a; return 0;
	case RTS: f->rts = (std_bool)e->a; return 0;
	case HEARS: {
		uint32 n = write_frame(f->world, e, b);
		uint64 back = e->a >> 32;
		heard(f->world, b);
		if (f->on && !f->ready) {
			(void)hears(f, back < clock ? clock - back : 0U, b, n);
		}
		return 0;
	}
	default: return says(f_byte, f, e);
	}
}

#include "bt_scripts.h"

static const PartStep f01[] = {	/* power, bytes, their speed, the reset */
	ONE(1, 0, ""), HEAR(AD_FROM(1, 0, 0, 3, 0)), T(0, -1, ""), SWITCH(1, "b1 c0"), T(0, 1000, ""), ONE(1, 0, ""), T(999, 1, ""), T(1, -1, "c1"), ONE(0, 1, ""), ONE(6, 1, ""),
	SOME(RESET_, 3, 3), ONE(0, 1, "c0"), T(0, 87, ""), T(87, 87, "u4"), READS(0), T(87, -1, "u14"), T(500, -1, ""), READS(1), T(0, 87, ""), T(87, 87, "u4"), T(87, 87, "u1"), T(87, 87, "u3"),
	T(87, 87, "u12"), T(87, -1, "u0 c1"), SLOWLY(BAUD_SHORT), SLOWLY(BAUD_SLOW), SAY(BAUD_3M), T(0, 87, ""), SLOWLY(RESET_), DRAINS(696, 87), SOME(RESET_, 2, 0), BITS(3000000), SOME(RESET_, 2, 2), BITS(115200),
	ONE(3, 0, ""), BITS(2950000), SAID(RESET_, 3, 12, 0), SAID(RESET_1, 3, 12, 18), SAY(RESET_), ANY(0), SWITCH(0, "b0 c0"), T(10, -1, ""), SWITCH(1, "b1 c0"), T(1000, -1, "c1"), BITS(115200),
	SAY(RESET_), {0, {RESET, 0, 0}, 0, "b0 c0"}, T(0, -1, "")
};
static const PartStep f02[] = {	/* a patch, and the speed after it */
	READY, SAID(LAUNCH, 78, 252, 12), SAID(LOAD_1, 46, 252, 18), SAID(LOAD, 46, 252, 0), SAID(LAUNCH, 78, 252, 18), SAID(WRITE_A, 76, 252, 0), SAID(LAUNCH_AT, 78, 252, 0),
	BITS(115200), SLOWLY(LOAD), SLOWLY(BAUD_3M), BITS(3000000), DOES(WRITE_A), SAID(WRITE_B, 76, 252, 0), SAID(WRITE_LOW, 76, 252, 18), SAID(WRITE_HIGH, 76, 252, 18), SAID(WRITE_NONE, 76, 252, 18), SAID(WRITE_FIX, 76, 252, 18),
	SAID(LAUNCH_SHORT, 78, 252, 18), SAID(LAUNCH_AWAY, 78, 252, 18), DOES(LAUNCH), BITS(115200), SLOWLY(WRITE_A)
};
static const PartStep identity[] = {
	READY, DOES(RESET_), LONG(VERSION), LONG(VENDOR_1), LONG(GET_NAME), DRAINS(1024, 4),
	DOES(LOAD), SAID(WRITE_FIX, 76, 252, 0), DOES(WRITE_A), DOES(LAUNCH)
};

static const PartScript scripts[] = {
	PART_SCRIPT("BCM4345C0", BCM43455, identity),
	PART_SCRIPT("F01", ON_AIR, f01), PART_SCRIPT("F02", ON_AIR, f02), PART_SCRIPT("F03", ON_AIR, f03), PART_SCRIPT("F04", ON_AIR, f04), PART_SCRIPT("F05", ON_AIR, f05), PART_SCRIPT("F06", ON_AIR, f06),
	PART_SCRIPT("F07", ON_AIR, f07), PART_SCRIPT("F08", ON_AIR, f08), PART_SCRIPT("F09", ON_AIR, f09), PART_SCRIPT("F10", ON_AIR, f10), PART_SCRIPT("F11", ON_AIR, f11)
};

static const PartNeedless needless[] = {{"limit count", "a file can have that many bytes too, and the place for them has an end"}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 87, 1250, 10000};
	static const PartStep begin[] = {STARTS, SLOWLY(MASK), SLOWLY(LE_MASK)};
	const PartCheck check = {
		.name = "bcm-bt", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance, .model = call, .carry = carry,
		.formula_size = sizeof(Formula), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = any_event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless), .runs = 24
	};
	return part_check_main(&check, argc, argv);
}
