/* docs/design/state/eeprom-24lc64.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { START, STOP, WRITE, READ, TRANSFER, RESET, NOTHING };
enum { NO_LIST, NO_DATA, EMPTY, WRITE_READ };	/* what a transfer has */
enum { IDLE, READING, HIGH, LOW, DATA, PENDING };	/* as in the model */
enum { SIZE = 8192, PAGE = 32 };

static const uint64 hz[] = {1000000, 1000001, 1, 216000000};
#define CONFIG_COUNT PART_COUNT(hz)

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_eeprom_24lc64_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	uint64 hz, clock;
} World;

static uint64 time_now(void *context)
{
	part_touch();
	part_output('c', 0);
	return ((World *)context)->clock;
}

static uint64 frequency(void *context) { return ((World *)context)->hz; }

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node)};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->node = (AthrillDeviceNode){.path = "/memory", .ops = &node, .context = w};
	w->hz = hz[config];
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	if (model->create(&create, &w->chip) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the EEPROM");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }

static uint64 transfer(void *chip, unsigned kind, uint64 value)
{
	uint8 out[2] = {(uint8)value, (uint8)(value >> 8)}, in[2] = {0xee, 0xee};
	AthrillDeviceI2cMessage list[2] = {{.data = out, .size = 2, .stop = TRUE}, {.data = in, .size = 2, .read = TRUE}};
	uint32 count = 2;
	sint32 result;
	if (kind == NO_LIST) {
		return (uint64)(int64_t)model->i2c->transfer(chip, NULL, (uint32)value);
	}
	if (kind == NO_DATA) {
		list[1].data = NULL;
	} else if (kind == EMPTY) {
		list[0] = (AthrillDeviceI2cMessage){.read = value != 0U};
		count = 1;
	}
	result = model->i2c->transfer(chip, list, count);
	if (kind == WRITE_READ) {
		part_output('b', in[0]);
		part_output('b', in[1]);
	}
	return (uint64)(int64_t)result;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	w->clock = clock;
	switch (e->op) {
	case START:
		return (uint64)model->i2c->start(w->chip, e->a != 0U);
	case STOP:
		model->i2c->stop(w->chip);
		return 0;
	case WRITE:
		model->i2c->write_byte(w->chip, (uint8)e->a);
		return 0;
	case READ:
		return model->i2c->read_byte(w->chip);
	case TRANSFER:
		return transfer(w->chip, (unsigned)e->a, e->b);
	case RESET:
		return (uint64)(int64_t)model->reset(w->chip);
	default:
		return 0;	/* It has no tick */
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(S01) X(S02) X(W01) X(W02) X(W03) X(W04) X(W05) X(R01) X(R02) X(E01) X(E02) \
	X(M01) X(M02) X(M03) X(M04)
PART_LINES(LINES);

typedef struct {
	uint8 mem[SIZE], page[PAGE], high;
	uint32 ptr, phase;
	std_bool writing;
	uint64 begin, span, now;
} F;

static void reset(F *f)
{
	L(Z02);
	f->ptr = 0;
	f->phase = IDLE;
	f->writing = FALSE;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	L(Z01);
	memset(f->mem, 0xff, sizeof(f->mem));
	f->span = (hz[config] - 1U) / 200U + 1U;
	reset(f);
}

static std_bool begin(F *f, std_bool read)
{
	L(S01);
	if (f->writing) {
		part_output('c', 0);
		if (f->now - f->begin < f->span) {
			return FALSE;
		}
		f->writing = FALSE;
	}
	L(S02);
	f->phase = read ? READING : HIGH;
	return TRUE;
}

static void write_byte(F *f, uint8 value)
{
	uint32 base = f->ptr / PAGE * PAGE;
	switch (f->phase) {
	case HIGH:
		L(W01);
		f->high = value;
		f->phase = LOW;
		break;
	case LOW:
		L(W02);
		f->ptr = (256U * f->high + value) % SIZE;
		f->phase = DATA;
		break;
	case DATA:
		L(W03);
		memcpy(f->page, &f->mem[base], PAGE);
		f->phase = PENDING;
		/* fall through */
	case PENDING:
		L(W04);
		f->page[f->ptr % PAGE] = value;
		f->ptr = base + (f->ptr + 1U) % PAGE;
		break;
	default:
		L(W05);
	}
}

static uint8 read_byte(F *f)
{
	if (f->phase != READING) {
		L(R02);
		return 0xff;
	}
	L(R01);
	uint8 value = f->mem[f->ptr];
	f->ptr = (f->ptr + 1U) % SIZE;
	return value;
}

static void stop(F *f)
{
	if (f->phase == PENDING) {
		L(E01);
		memcpy(&f->mem[f->ptr / PAGE * PAGE], f->page, PAGE);
		part_output('c', 0);
		f->begin = f->now;
		f->writing = TRUE;
	}
	L(E02);
	f->phase = IDLE;
}

static uint64 messages(F *f, unsigned kind, uint64 value)
{
	if (kind == NO_LIST) {
		L(M01);
		return value != 0U ? UINT64_MAX : 0U;
	}
	L(M02);
	L(M03);
	if (!begin(f, kind == EMPTY && value != 0U)) {
		if (kind == WRITE_READ) {	/* nothing has been read */
			part_output('b', 0xee);
			part_output('b', 0xee);
		}
		return UINT64_MAX;
	}
	if (kind != EMPTY) {
		write_byte(f, (uint8)value);
		write_byte(f, (uint8)(value >> 8));
		L(M04);
		stop(f);
		if (kind == NO_DATA) {
			return UINT64_MAX;
		}
		(void)begin(f, TRUE);
		part_output('b', read_byte(f));
		part_output('b', read_byte(f));
	}
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	f->now = clock;
	switch (e->op) {
	case START:
		return (uint64)begin(f, e->a != 0U);
	case STOP:
		stop(f);
		return 0;
	case WRITE:
		write_byte(f, (uint8)e->a);
		return 0;
	case READ:
		return read_byte(f);
	case TRANSFER:
		return messages(f, (unsigned)e->a, e->b);
	case RESET:
		reset(f);
		return 0;
	default:
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x_bytes(to, "data", f->mem, sizeof(f->mem));
	part_x(to, "pointer", f->ptr);
	part_x(to, "phase", f->phase);
	if (f->phase == LOW) {
		part_x(to, "high", f->high);
	}
	if (f->phase == PENDING) {
		part_x_bytes(to, "page", f->page, sizeof(f->page));
	}
	part_x(to, "busy", f->writing);
	if (f->writing) {
		part_x(to, "write_started", f->begin);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "busy") == 0U || part_value(saved, "phase") == IDLE, "C01");
	PART_CHECK(part_value(saved, "pointer") < SIZE && part_value(saved, "phase") <= PENDING, "C02");
}

/* The end of the write cycle is asked for, not told */
static uint64 due(const void *context)
{
	const F *f = context;
	return f->writing && f->begin + f->span > f->now ? f->begin + f->span : PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 bytes[] = {0, 0, 1, 0x1e, 0x1f, 0x20, 0x3f, 0xfe, 0xff};
	const F *f = context;
	switch (part_random(r, 24)) {
	case 0:
		return (PartEvent){part_random(r, 4) ? NOTHING : RESET, 0, 0};
	case 1: case 2: case 3:
		return (PartEvent){STOP, 0, 0};
	case 4: case 5: case 6: case 7:
		return (PartEvent){START, part_random(r, 3) == 0U, 0};
	case 8: case 9: {
		uint32 count = part_random(r, 4);
		uint32 low = PART_PICK(r, bytes);
		return (PartEvent){TRANSFER, count, low | PART_PICK(r, bytes) << 8};
	}
	case 10: case 11: case 12: case 13: case 14:
		return (PartEvent){READ, 0, 0};
	default:
		return (PartEvent){WRITE, f->phase == HIGH || f->phase == LOW ? PART_PICK(r, bytes) : part_random(r, 256), 0};
	}
}

/* The table of the specification. The time is what passes before the step. */

#define SW {0, {START, 0, 0}, 1, ""}
#define SR {0, {START, 1, 0}, 1, ""}
#define ASK(wait, read, result) {wait, {START, read, 0}, result, "c0"}	/* a start that has to look at the clock */
#define B(value) {0, {WRITE, value, 0}, 0, ""}
#define R(value) {0, {READ, 0, 0}, value, ""}
#define SET(high, low) SW, B(high), B(low)
#define END {0, {STOP, 0, 0}, 0, ""}
#define COMMIT {0, {STOP, 0, 0}, 0, "c0"}
#define CLEAR {0, {RESET, 0, 0}, 0, ""}
#define MESSAGES(kind, value, result, outputs) {0, {TRANSFER, kind, value}, result, outputs}

static const PartStep f01[] = {SR, R(0xff), R(0xff), END, {9, {NOTHING, 0, 0}, 0, ""}};
static const PartStep f02[] = {
	SET(0xe2, 0x3f), B(0x12), B(0x34), COMMIT, ASK(5000, 1, 1), R(0xff), END,
	SET(2, 0x3e), SR, R(0xff), R(0x12), R(0xff), R(0xff), END, SET(2, 0x20), SR, R(0x34), R(0xff), END
};
#define FOUR(v) B(v), B((v) + 1), B((v) + 2), B((v) + 3)
#define FOUR_BACK(v) R(v), R((v) + 1), R((v) + 2), R((v) + 3)
static const PartStep f03[] = {
	SET(0, 0x1f), FOUR(0), FOUR(4), FOUR(8), FOUR(12), FOUR(16), FOUR(20), FOUR(24), FOUR(28), B(0x20), COMMIT,
	ASK(5000, 1, 1), FOUR_BACK(1), FOUR_BACK(5), FOUR_BACK(9), FOUR_BACK(13), FOUR_BACK(17), FOUR_BACK(21), FOUR_BACK(25),
	R(29), R(30), R(31), R(32), R(0xff), END
};
static const PartStep f04[] = {
	SET(0, 0), B(0xff), {10, {STOP, 0, 0}, 0, "c0"}, ASK(5000, 1, 0), ASK(0, 0, 0), END, MESSAGES(EMPTY, 1, -1, "c0"),
	MESSAGES(WRITE_READ, 0, -1, "c0 b238 b238"), ASK(1, 1, 1), R(0xff), END
};
static const PartStep f05[] = {
	SET(0, 5), B(0xa1), SR, R(0xff), END, SW, B(7), END, SR, R(0xff), END, SET(0, 5), SR, R(0xff), END
};
static const PartStep f06[] = {
	SET(0, 0), B(0x55), COMMIT, ASK(5000, 0, 1), B(0x1f), B(0xff), SR, R(0xff), R(0x55), R(0xff), END
};
static const PartStep f07[] = {
	SET(0, 1), B(0x55), COMMIT, CLEAR, SR, R(0xff), R(0x55), END, SET(0, 1), B(0x77), CLEAR, SR, R(0xff), R(0x55), END
};
static const PartStep f08[] = {
	B(5), R(0xff), MESSAGES(NO_LIST, 1, -1, ""), MESSAGES(NO_LIST, 0, 0, ""), MESSAGES(NO_DATA, 0x0900, -1, ""), SR, R(0xff),
	MESSAGES(WRITE_READ, 0x0900, 0, "b255 b255"), MESSAGES(EMPTY, 0, 0, ""), B(0), B(9), B(0x44), COMMIT,
	ASK(5000, 0, 1), B(0), B(8), MESSAGES(EMPTY, 1, 0, ""), R(0xff), R(0x44), SR, B(6), R(0xff)
};
static const PartStep f09[] = {
	SET(0, 0), B(1), {UINT64_MAX - 1U, {STOP, 0, 0}, 0, "c0"}
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 1, f04),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08),
	PART_SCRIPT("F09", 0, f09)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->phase == LOW && f->high != 0)
AT(s02, f->phase == PENDING)
AT(s03, f->writing && t - f->begin == f->span - 1 && last->op == START)
AT(s04, f->phase == READING && f->ptr != 0 && last->op == START)
AT(s05, last->op == RESET && f->mem[1] != 0xff)
AT(s06, f->phase == DATA)
AT(s07, f->writing && t - f->begin >= f->span)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static std_bool pending(const void *context) { return ((const F *)context)->phase == PENDING; }
static std_bool reading(const void *context) { return ((const F *)context)->phase == READING; }
static std_bool idle(const void *context) { return ((const F *)context)->phase == IDLE; }
static const PartBad bad[] = {
	{"C02", "pointer", SIZE, pending}, {"C02", "pointer", UINT32_MAX, pending}, {"C02", "pointer", SIZE, reading},
	{"C02", "phase", 6, idle}, {"C02", "phase", UINT32_MAX, idle}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 10, 5000};
	const PartCheck check = {
		.name = "eeprom-24lc64", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {NOTHING, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 3 * CONFIG_COUNT, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
