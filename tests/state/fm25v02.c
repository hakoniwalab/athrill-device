/* docs/design/state/fm25v02.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { SELECT, EXCHANGE, TICK, RESET };
enum { WRSR = 1, WRITE, READ, WRDI, RDSR, WREN, FSTRD = 0x0b, RDID = 0x9f };
enum { SIZE = 32768, WEL = 2 };

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_fm25v02_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
} World;

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node)};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target)
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->node = (AthrillDeviceNode){.path = "/memory", .ops = &node, .context = w};
	(void)config;
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	if (model->create(&create, &w->chip) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the F-RAM");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {.contract = ATHRILL_DEVICE_TICK_DEADLINE};
	switch (e->op) {
	case SELECT:
		model->spi->set_chip_select(w->chip, e->a != 0U);
		return 0;
	case EXCHANGE:
		return model->spi->exchange_byte(w->chip, (uint8)e->a);
	case TICK:
		if (model->tick(w->chip, clock, &result) != 0) {
			part_fail("the tick fails");
		}
		part_output('n', result.contract == ATHRILL_DEVICE_TICK_NONE);
		part_output('s', (uint64)result.can_skip);
		return result.next_event_interval;
	default:
		return (uint64)(int64_t)model->reset(w->chip);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(S01) X(S02) X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) \
	X(A01) X(A02) X(A03) X(A04) X(T01)
PART_LINES(LINES);

typedef struct {
	uint8 mem[SIZE], sr, cmd;
	uint32 count, a;
} F;

static void reset(F *f)
{
	L(Z02);
	f->sr = f->cmd = 0;
	f->count = f->a = 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	(void)config;
	L(Z01);
	memset(f->mem, 0, sizeof(f->mem));
	reset(f);
}

static uint8 data_byte(F *f, uint8 input)
{
	uint8 answer = 0;
	if (f->count < 2U) {
		L(A01);
		f->a = (256U * f->a + input) % SIZE;
		return 0;
	}
	if (f->cmd == FSTRD && f->count == 2U) {
		L(A02);
		return 0;
	}
	if (f->cmd == WRITE) {
		L(A03);
		if (f->sr & WEL) {
			f->mem[f->a] = input;
		}
	} else {
		L(A04);
		answer = f->mem[f->a];
	}
	f->a = (f->a + 1U) % SIZE;
	return answer;
}

static uint8 exchange(F *f, uint8 input)
{
	static const uint8 id[9] = {0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0x7f, 0xc2, 0x22, 0x08};
	uint8 answer = 0;
	if (f->cmd == 0U) {
		L(B01);
		f->cmd = input;
		f->count = f->a = 0;
		L(B02);
		if (input == WREN) {
			f->sr |= WEL;
		} else if (input == WRDI) {
			f->sr &= (uint8)~WEL;
		}
		return 0;
	}
	switch (f->cmd) {
	case RDSR:
		L(B03);
		return f->sr;
	case WRSR:
		L(B04);
		if (f->count == 0U && (f->sr & WEL)) {
			f->sr = WEL | (input & 0x8cU);
		}
		break;
	case RDID:
		L(B05);
		answer = f->count < 9U ? id[f->count] : 0;
		break;
	case WRITE:
	case READ:
	case FSTRD:
		L(B06);
		answer = data_byte(f, input);
		break;
	default:
		L(B07);
		return 0;
	}
	L(B08);
	f->count++;
	return answer;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	(void)known;
	switch (e->op) {
	case SELECT:
		if (e->a == 0U && (f->cmd == WRITE || f->cmd == WRSR)) {
			L(S01);
			f->sr &= (uint8)~WEL;
		}
		L(S02);
		f->cmd = 0;
		f->count = 0;
		return 0;
	case EXCHANGE:
		return exchange(f, (uint8)e->a);
	case TICK:
		L(T01);
		part_output('n', 1);
		part_output('s', 1);
		return UINT64_MAX;
	default:
		reset(f);
		return 0;
	}
}

static std_bool addressed(const F *f) { return f->cmd == WRITE || f->cmd == READ || f->cmd == FSTRD; }

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x_bytes(to, "data", f->mem, sizeof(f->mem));
	part_x(to, "status", f->sr);
	part_x(to, "command", f->cmd);
	part_x(to, "count", f->count);
	if (addressed(f)) {
		part_x(to, "address", f->a);
	} else {
		part_x_any(to, "address");
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	uint64 cmd = part_value(saved, "command");
	(void)context;
	(void)clock;
	PART_CHECK((part_value(saved, "status") & ~0x8eULL) == 0U, "C01");
	PART_CHECK(part_value(saved, "count") == 0U || cmd == WRSR || cmd == WRITE || cmd == READ || cmd == FSTRD || cmd == RDID,
		"C02");
	PART_CHECK(part_value(saved, "address") < SIZE, "C03");
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 commands[] = {WRSR, WRITE, WRITE, READ, READ, WRDI, RDSR, WREN, WREN, WREN, FSTRD, RDID, 0, 0x77};
	static const uint32 bytes[] = {0, 1, 2, 0x7f, 0xfe, 0xff};
	const F *f = context;
	switch (part_random(r, 12)) {
	case 0:
		return (PartEvent){part_random(r, 4) ? TICK : RESET, 0, 0};
	case 1: case 2:
		return (PartEvent){SELECT, part_random(r, 2), 0};
	default:
		return (PartEvent){EXCHANGE, f->cmd == 0U ? PART_PICK(r, commands) :
			f->count < 2U ? PART_PICK(r, bytes) : part_random(r, 256), 0};
	}
}

/* The table of the specification. The time is what passes before the step. */

#define ON {0, {SELECT, 1, 0}, 0, ""}
#define OFF {0, {SELECT, 0, 0}, 0, ""}
#define E(input, answer) {0, {EXCHANGE, input, 0}, answer, ""}
#define B(input) E(input, 0)
#define R(answer) E(0, answer)
#define SEND(cmd) ON, B(cmd), OFF
#define STATUS(value) ON, B(RDSR), R(value), R(value), OFF
#define T {0, {TICK, 0, 0}, -1, "n1 s1"}
#define CLEAR {0, {RESET, 0, 0}, 0, ""}

static const PartStep f01[] = {STATUS(0), T, ON, B(READ), B(0), B(0), R(0), OFF};
static const PartStep f02[] = {ON, B(WRITE), B(0), B(1), B(0xaa), OFF, STATUS(0), ON, B(READ), B(0), B(1), R(0), OFF};
static const PartStep f03[] = {
	SEND(WREN), STATUS(2), ON, B(WRSR), B(0xff), B(0), OFF, STATUS(0x8c), SEND(WREN), STATUS(0x8e), SEND(WRDI), STATUS(0x8c),
	ON, B(WRSR), B(0), OFF, STATUS(0x8c)
};
static const PartStep f04[] = {
	ON, B(RDID), R(0x7f), R(0x7f), R(0x7f), R(0x7f), R(0x7f), R(0x7f), R(0xc2), R(0x22), R(8), R(0), OFF,
	ON, B(0x77), B(WREN), OFF, STATUS(0)
};
static const PartStep f05[] = {
	SEND(WREN), ON, B(WRITE), B(0xff), B(0xfe), B(0x11), B(0x22), B(0x33), OFF, STATUS(0),
	ON, B(READ), B(0x7f), B(0xfe), R(0x11), R(0x22), R(0x33), R(0), OFF, ON, B(FSTRD), B(0), B(0), E(0x11, 0), R(0x33), R(0), OFF
};
static const PartStep f06[] = {
	ON, B(0), B(WREN), ON, B(WRITE), B(0), B(5), B(0xa1), B(0xa2), CLEAR, OFF, STATUS(0),
	ON, B(READ), B(0), B(5), R(0xa1), R(0xa2), R(0), OFF
};
/* A write without data ends the enable too */
static const PartStep f07[] = {SEND(WREN), ON, B(WRITE), OFF, STATUS(0), SEND(WREN), ON, B(WRITE), B(0), ON, B(RDSR), R(2)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->cmd == WRSR && f->count == 0 && (f->sr & WEL))
AT(s02, f->cmd == RDID && f->count == 6)
AT(s03, f->cmd == WRITE && f->count == 1 && f->a != 0)
AT(s04, f->cmd == WRITE && f->count == 4 && (f->sr & WEL))
AT(s05, f->cmd == FSTRD && f->count == 2)
AT(s06, f->cmd == 0 && f->sr == 0x8c)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}
};

static std_bool always(const void *context) { (void)context; return TRUE; }
static std_bool waiting(const void *context) { return ((const F *)context)->cmd == 0U; }
static std_bool on_data(const void *context) { return addressed(context) && ((const F *)context)->count >= 2U; }
static const PartBad bad[] = {
	{"C01", "status", 0xff, always}, {"C02", "count", UINT32_MAX, waiting}, {"C03", "address", SIZE, on_data},
	{"C03", "address", UINT32_MAX, on_data}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 9, 10, 1000};
	const PartCheck check = {
		.name = "fm25v02", .state = model->state, .configs = 1, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 8, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
