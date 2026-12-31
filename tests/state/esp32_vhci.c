/* docs/design/state/esp32-vhci.md
 * SPDX-License-Identifier: MIT
 */
#define VHCI
#include "bt_world.h"

static uint64 read_word(void *chip, uint64 offset)
{
	uint64 value;

	if (model->mmio->read(chip, base + offset, 4, &value) != 0) {
		part_fail("read failed");
	}
	return value;
}

static uint64 write_word(void *chip, uint64 offset, uint64 value)
{
	if (model->mmio->write(chip, base + offset, 4, value) != 0) {
		part_fail("write failed");
	}
	return 0;
}

static uint64 model_byte(void *chip, uint8 byte)
{
	write_word(chip, 4, byte);
	return 1;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	uint8 b[80];

	w->clock = clock;
	switch (e->op) {
	case DRAIN:
	case TICK:
		if (model->tick(w->chip, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("a wrong tick");
		}
		if (e->op == DRAIN) {
			while (read_word(w->chip, 12)) {
				part_output('r', read_word(w->chip, 16));
			}
		}
		return result.next_event_interval;
	case RESET: return (uint64)(int64_t)model->reset(w->chip);
	case READ: return read_word(w->chip, e->a);
	case WRITE: return write_word(w->chip, e->a, e->b);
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

static void clear(F *f, std_bool on)
{
	f->on = on;
	f->sent = FALSE;
	f->used = f->count = f->remaining = 0;
	f->air = 0;
	fresh(f);
	if (f->bus) {
		to_bus(f->world, on);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->hz = configs[config].hz;
	f->bus = configs[config].bus;
	memcpy(f->own, own_of(config), 6);
	f->world = &((Formula *)context)->around;
	memcpy(((Formula *)context)->around.own, f->own, 6);
	clear(f, FALSE);
}

static uint64 f_byte(void *context, uint8 byte)
{
	from_host(context, byte);
	return 1;
}

static uint32 length(const F *f)
{
	if (f->remaining || !f->count) {
		return f->remaining;
	}
	return f->out[0] == 4 ? 3 + f->out[2] : 5 + le(f->out + 3, 2);
}

static uint64 read_f(F *f, uint64 offset)
{
	switch (offset) {
	case 0: return f->status;
	case 8:
		L(V03);
		return f->on && f->count + REPLY <= OUT;
	case 12:
		L(V05);
		return length(f);
	case 16:
		L(V06);
		if (f->count) {
			uint8 byte = f->out[0];
			f->remaining = length(f) - 1;
			memmove(f->out, f->out + 1, --f->count);
			return byte;
		}
		return 0;
	case 20: return f->sent;
	default: return f->words[(offset - 24) / 4];
	}
}

static void write_f(F *f, uint64 offset, uint32 value)
{
	switch (offset) {
	case 0:
		L(V02);
		if (value <= 2U && (value + 1U == f->status || f->status + 1U == value)) {
			f->status = value;
			if (!value) {
				memset(f->words, 0, sizeof(f->words));
			}
			if (f->on != (value == 2U)) {
				clear(f, value == 2U);
			}
		}
		break;
	case 4: from_host(f, (uint8)value); break;
	case 20:
		L(V04);
		if (value & 1U) {
			f->sent = FALSE;
		}
		break;
	default:
		L(V07);
		f->words[(offset - 24) / 4] = value;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint8 b[80];
	uint64 next;

	(void)known;
	f->clock = clock;
	f->world = &((Formula *)context)->around;
	switch (e->op) {
	case DRAIN:
		next = tick(f);
		while (read_f(f, 12)) {
			part_output('r', read_f(f, 16));
		}
		return next;
	case TICK: return tick(f);
	case RESET:
		L(V01);
		f->status = 0;
		memset(f->words, 0, sizeof(f->words));
		clear(f, FALSE);
		return 0;
	case READ: return read_f(f, e->a);
	case WRITE: write_f(f, e->a, (uint32)e->b); return 0;
	case HEARS: {
		uint32 n = write_frame(f->world, e, b);
		uint64 back = e->a >> 32;
		heard(f->world, b);
		if (f->on) {
			(void)hears(f, back < clock ? clock - back : 0U, b, n);
		}
		return 0;
	}
	default: return says(f_byte, f, e);
	}
}

#define W(offset, value) {0, {WRITE, offset, value}, 0, NULL}
#define R(offset, value) {0, {READ, offset, 0}, value, ""}
#define ENABLE W(0, 1), W(0, 2)
#include "bt_scripts.h"

static const PartStep registers[] = {
	W(0, 2), R(0, 0), R(8, 0), W(4, 1), W(0, 1), W(0, 3), R(0, 1), W(4, 1), W(0, 2), W(0, 0), R(0, 2), R(8, 1),
	W(24, 0x12345678), W(28, 0xffffffff), W(32, 10), W(36, 33), R(24, 0x12345678), R(28, 0xffffffff), R(32, 10), R(36, 33),
	SAY(RESET_), R(20, 1), W(20, 0), R(20, 1), W(20, 1), R(20, 0), SAY(ADDRESS), R(12, 7), R(16, 4), R(12, 6), R(16, 14),
	SOME(DATA, 8, 8), R(20, 1), R(16, 4), R(12, 4), R(16, 1), R(16, 3), R(16, 12), R(16, 0), R(12, 13), R(16, 4),
	W(0, 1), R(12, 0), R(16, 0), R(20, 0), R(36, 33), W(0, 0), R(24, 0), R(28, 0), R(32, 0), R(36, 0),
	W(36, 33), {0, {RESET, 0, 0}, 0, "b0"}, R(36, 0),
	ENABLE, SAY(ADVERTISE), ANY(0), W(0, 1), T(0, -1, ""), W(0, 2), T(0, -1, ""), SAY(RAND), R(16, 4), R(16, 14), R(12, 13), DRAINS(0, 0)
};

static const PartStep full[] = {
	READY, DOES(SCANNING), DOES(SCAN), X32(HEAR(AD_FROM(5, 0, 0, 31, 31))), X8(HEAR(AD_FROM(5, 0, 0, 31, 31))),
	X8(SAY(GET_NAME)), SAY(GET_NAME), SAY(GET_NAME), R(8, 0), R(16, 4), DRAINS(0, 0), R(8, 1)
};

static const PartScript scripts[] = {
	PART_SCRIPT("registers", ON_AIR, registers), PART_SCRIPT("F03", ON_AIR, f03), PART_SCRIPT("F04", ON_AIR, f04),
	PART_SCRIPT("F05", ON_AIR, f05), PART_SCRIPT("F06", ON_AIR, f06), PART_SCRIPT("F07", ON_AIR, f07),
	PART_SCRIPT("F08", ON_AIR, f08), PART_SCRIPT("F09", ON_AIR, f09), PART_SCRIPT("F10", ON_AIR, full), PART_SCRIPT("F11", ON_AIR, f11)
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 87, 1250, 10000};
	static const PartStep begin[] = {READY};
	static const char *const each[] = {"words", NULL};
	static const PartNeedless needless[] = {
		{"limit count", "the output has a fixed size"},
		{"limit status", "only the three states are defined"},
		{"limit remaining", "a packet cannot be longer than the largest reply"}
	};
	const PartCheck check = {
		.name = "esp32-vhci", .state = model->state, .configs = BCM43455, .open = open_world, .close = close_world, .instance = instance, .model = call, .carry = carry,
		.formula_size = sizeof(Formula), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = any_event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless), .each = each, .runs = 24
	};
	return part_check_main(&check, argc, argv);
}
