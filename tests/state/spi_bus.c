/* spi-bus.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "../../src/models/spi_bus.h"

#include <stdlib.h>
#include <string.h>

#define LINES(X) X(G01) X(G02) X(G03) X(G04) X(G05) X(G06) X(G07)
PART_LINES(LINES);
#include "spi_bus_formula.h"

enum { SELECT, EDGE, BYTE, RESET };
enum { N1 = 1, N2 = 2 };
enum { NATIVE, GPIO, MIXED, HIGH, NINTH, PLAIN };

/* The chips of each configuration, by rising number */
typedef struct {
	unsigned count;
	struct { unsigned number; std_bool gpio, active_high; } chip[3];
} P;

static const P parameters[] = {
	{2, {{0, FALSE, FALSE}, {2, FALSE, FALSE}}},
	{2, {{0, TRUE, FALSE}, {1, TRUE, FALSE}}},
	{2, {{0, TRUE, FALSE}, {1, FALSE, FALSE}}},
	{2, {{0, TRUE, TRUE}, {1, TRUE, FALSE}}},
	{2, {{1, TRUE, FALSE}, {8, TRUE, FALSE}}},
	{3, {{0, TRUE, FALSE}, {3, TRUE, FALSE}, {15, TRUE, FALSE}}}	/* a controller without lines of its own */
};

typedef struct {
	const P *p;
	SpiBus bus;
	uint64 clock;
	AthrillDeviceGpioEdge edge[3];
	void *edge_context[3];
} World;

typedef struct {
	World *world;
	unsigned number;
} Chip;

static uint64 now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static void chip_select(void *instance, std_bool selected)
{
	spi_bus_told(selected ? 's' : 'd', *(const unsigned *)instance, 0);
}

static uint8 exchange_byte(void *instance, uint8 byte)
{
	unsigned number = *(const unsigned *)instance;
	spi_bus_told('b', number, byte);
	return spi_bus_reply(number, byte);
}

static int find(const World *w, uint64 number)
{
	for (unsigned i = 0; i < w->p->count; i++) {
		if (w->p->chip[i].number == number) {
			return (int)i;
		}
	}
	return -1;
}

static sint32 get_chip(void *context, uint32 number, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceSpiPeripheralOps chip = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), chip_select, exchange_byte
	};
	const World *w = context;
	int i = find(w, number);
	part_touch();
	if (i < 0) {
		return -1;
	}
	*ops = &chip;
	*instance = (void *)&w->p->chip[i].number;
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 number, AthrillDeviceGpioLine *line)
{
	const World *w = context;
	int i = find(w, number);
	part_touch();
	if (strcmp(name, "cs-gpios") || i < 0 || !w->p->chip[i].gpio) {
		return -1;
	}
	line->value = (uint64)i;
	return 0;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	World *w = context;
	part_touch();
	w->edge[line.value] = edge;
	w->edge_context[line.value] = instance;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {.struct_size = sizeof(target), .time_now = now};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_spi_peripheral = get_chip, .get_gpio = get_gpio, .watch_gpio = watch_gpio
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = &parameters[config];
	w->bus.target_ops = &target;
	w->bus.target = w;
	AthrillDeviceConnectArgs args = {&resources, w};
	if (config == PLAIN ? spi_bus_connect(&w->bus, &args) : spi_bus_connect_master(&w->bus, &args)) {
		part_fail("the bus does not connect");
	}
	return w;
}

static void close_world(void *world)
{
	spi_bus_destroy(&((World *)world)->bus);
	free(world);
}

static void *instance(void *world) { return &((World *)world)->bus; }
static void carry(void *from, void *to) { ((World *)to)->clock = ((World *)from)->clock; }

/* What an owner can ask of each frame */
static void status(unsigned number, uint64 items, uint64 done_at, std_bool open)
{
	part_output('n', number);
	part_output('i', items);
	part_output('t', done_at);
	part_output('o', open);
}

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	uint64 result = 0;
	w->clock = T;
	switch (e->op) {
	case SELECT: spi_bus_select(&w->bus, (uint32)e->a, T); break;
	case EDGE:
		if (e->a < w->p->count && w->edge[e->a]) {
			w->edge[e->a](w->edge_context[e->a], e->b != 0);
		}
		break;
	case BYTE: result = e->b ? spi_bus_exchange(&w->bus, (uint8)e->a) : spi_bus_exchange_at(&w->bus, (uint8)e->a, T); break;
	case RESET: spi_bus_reset(&w->bus); break;
	}
	for (unsigned i = 0; i < w->bus.chip_count; i++) {
		AthrillChannelStatus s;
		athrill_channel_status(w->bus.chips[i].channel, &s);
		uint64 items = athrill_spi_frame_items(w->bus.chips[i].protocol);
		if (s.completed != items) {
			part_output('c', s.completed);
		}
		status(w->bus.chips[i].chip_select, items, s.completion_time, s.open);
	}
	return result;
}

typedef struct {
	const P *p;
	BusF bus;
} F;

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = &parameters[config];
	f->bus.count = f->p->count;
	for (unsigned i = 0; i < f->p->count; i++) {
		f->bus.chip[i].number = f->p->chip[i].number;
		f->bus.chip[i].gpio = f->p->chip[i].gpio;
		f->bus.chip[i].active_high = f->p->chip[i].active_high;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	uint64 result = 0;
	if ((known & N2) && f->p == &parameters[NINTH]) {
		f->bus.count = 1;
	}
	if (known & N1) {
		f->bus.chip[0].active_high = FALSE;
	}
	switch (e->op) {
	case SELECT: spi_bus_f_select(&f->bus, (uint32)e->a); break;
	case EDGE:
		if (e->a < f->bus.count && f->bus.chip[e->a].gpio) {
			spi_bus_f_edge(&f->bus, (unsigned)e->a, e->b != 0);
		}
		break;
	case BYTE: result = spi_bus_f_exchange(&f->bus, (uint8)e->a, T); break;
	case RESET:
		L(G07);
		for (unsigned i = 0; i < f->bus.count; i++) {
			spi_bus_want(&f->bus, i, FALSE);
		}
		break;
	}
	for (unsigned i = 0; i < f->bus.count; i++) {
		status(f->bus.chip[i].number, f->bus.chip[i].items, f->bus.chip[i].done_at, f->bus.chip[i].selected);
	}
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	BusF bus = f->bus;
	if (f->p == &parameters[NINTH]) {
		bus.count = 1;
	}
	spi_bus_f_x(&bus, to);
}

static uint64 due(const void *f)
{
	(void)f;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
	const F *f = context;
	(void)T;
	unsigned count = f->p == &parameters[NINTH] ? 1 : f->p->count;
	PART_CHECK(part_value(saved, "chip_count") == count, "C01");
	PART_CHECK(part_value(saved, "selected") == part_value(saved, "chips.selected") &&
		part_value(saved, "open") == part_value(saved, "chips.selected"), "C02");
	PART_CHECK(part_value(saved, "completed") == part_value(saved, "frame_items"), "C03");
	PART_CHECK(!part_value(saved, "remaining") && !part_value(saved, "fifo.fill"), "C04");
}

#define S(levels, out) {1, {SELECT, levels, 0}, 0, out}
#define P_(i, level, out) {1, {EDGE, i, level}, 0, out}
#define B(byte, result, out) {1, {BYTE, byte, 0}, result, out}
#define R_(out) {1, {RESET, 0, 0}, 0, out}
static const PartStep f01[] = {S(~0U, "n0 i0 t0 o0 n2 i0 t0 o0"), B(1, 0xff, "n0 i0 t0 o0 n2 i0 t0 o0"),
	S(~4U, "s2 n0 i0 t0 o0 n2 i0 t0 o1"), B(0x12, 0x1d, "b530 n0 i0 t0 o0 n2 i1 t4 o1"),
	S(~4U, "n0 i0 t0 o0 n2 i1 t4 o1"), B(0x34, 0x3b, "b564 n0 i0 t0 o0 n2 i2 t6 o1"),
	S(~0U, "d2 n0 i0 t0 o0 n2 i2 t6 o0"), S(~4U, "s2 n0 i0 t0 o0 n2 i0 t0 o1")};
static const PartStep f02[] = {S(~1U, "s0 n0 i0 t0 o1 n2 i0 t0 o0"), S(~4U, "d0 s2 n0 i0 t0 o0 n2 i0 t0 o1"),
	S(~1U, "s0 d2 n0 i0 t0 o1 n2 i0 t0 o0"), S(0, "s2 n0 i0 t0 o1 n2 i0 t0 o1"),
	B(7, 0xa2, "b7 n0 i1 t5 o1 n2 i0 t0 o1"), R_("d0 d2 n0 i1 t5 o0 n2 i0 t0 o0")};
static const PartStep f03[] = {S(0, "n0 i0 t0 o0 n1 i0 t0 o0"), P_(1, 1, "n0 i0 t0 o0 n1 i0 t0 o0"),
	P_(1, 0, "s1 n0 i0 t0 o0 n1 i0 t0 o1"), S(~0U, "n0 i0 t0 o0 n1 i0 t0 o1"),
	B(7, 0x5d, "b263 n0 i0 t0 o0 n1 i1 t5 o1"), P_(1, 1, "d1 n0 i0 t0 o0 n1 i1 t5 o0")};
static const PartStep f04[] = {P_(0, 0, "s0 n0 i0 t0 o1 n1 i0 t0 o0"), S(~2U, "s1 n0 i0 t0 o1 n1 i0 t0 o1"),
	B(7, 0xa2, "b7 n0 i1 t3 o1 n1 i0 t0 o1"), P_(0, 1, "d0 n0 i1 t3 o0 n1 i0 t0 o1"),
	B(7, 0x5d, "b263 n0 i1 t3 o0 n1 i1 t5 o1")};
static const PartStep f05[] = {P_(0, 1, "s0 n0 i0 t0 o1 n1 i0 t0 o0"), B(7, 0xa2, "b7 n0 i1 t2 o1 n1 i0 t0 o0"),
	P_(0, 0, "d0 n0 i1 t2 o0 n1 i0 t0 o0"), B(7, 0xff, "n0 i1 t2 o0 n1 i0 t0 o0")};
static const PartStep f06[] = {P_(1, 0, "s8 n1 i0 t0 o0 n8 i0 t0 o1"), B(7, 0x4a, "b2055 n1 i0 t0 o0 n8 i1 t2 o1")};
static const PartStep f07[] = {P_(2, 0, "s15 n0 i0 t0 o0 n3 i0 t0 o0 n15 i0 t0 o1"),
	B(0, 0x40, "b3840 n0 i0 t0 o0 n3 i0 t0 o0 n15 i1 t2 o1"), R_("d15 n0 i0 t0 o0 n3 i0 t0 o0 n15 i1 t2 o0")};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", NATIVE, f01), PART_SCRIPT("F02", NATIVE, f02), PART_SCRIPT("F03", GPIO, f03),
	PART_SCRIPT("F04", MIXED, f04), PART_SCRIPT("F05", HIGH, f05), PART_SCRIPT("F06", NINTH, f06),
	PART_SCRIPT("F07", PLAIN, f07)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const BusF *b = &((const F *)context)->bus; (void)last; (void)T; return (condition); }
AT(s01, b->chip[1].selected && b->chip[1].items == 1)
AT(s02, b->chip[0].selected && b->chip[1].selected)
AT(s03, !b->chip[0].selected && b->chip[0].items)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}};

#define ISSUE "hakoniwalab/athrill-device, not opened yet"
static const PartKnown known[] = {{"N1", ISSUE}, {"N2", ISSUE}};

static std_bool always(const void *f) { return f != NULL; }
static const PartBad bad[] = {
	{"C01", "chip_count", 0, always}, {"C02", "selected", 2, always}, {"C03", "completed", 99, always},
	{"C04", "remaining", 1, always}
};

static const PartNeedless needless[] = {SPI_BUS_NEEDLESS};

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	unsigned k = part_random(random, 20), n = part_random(random, 256);
	if (k < 9) {
		return (PartEvent){BYTE, n, k & 1};
	}
	if (k < 14) {
		return (PartEvent){SELECT, n, 0};
	}
	if (k < 19) {
		return (PartEvent){EDGE, n % f->p->count, n >> 7};
	}
	return (PartEvent){RESET, 0, 0};
}

static void fields(void *bus, const AthrillStateIo *io) { spi_bus_state(bus, io); }
static void loaded(void *bus) { spi_bus_loaded(bus); }

int main(int argc, char **argv)
{
	static const AthrillDeviceStateOps state = {
		ATHRILL_STATE_ABI, sizeof(state), "test,spi-bus", 1, NULL, fields, loaded, NULL
	};
	static const uint32 waits[] = {0, 1, 7};
	static const char *const checks[] = {"chip_count", SPI_BUS_AT_REST, NULL};
	PartCheck check = {
		.name = "spi-bus", .state = &state, .configs = PART_COUNT(parameters), .open = open_world, .close = close_world,
		.instance = instance, .model = apply, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {BYTE, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless,
		.needless_count = PART_COUNT(needless), .checks = checks, .runs = 12, .steps = 60
	};
	return part_check_main(&check, argc, argv);
}
