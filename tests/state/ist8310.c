/* docs/design/state/ist8310.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { START, STOP, WRITE, READ, TRANSFER, FIELD, TICK, RESET };
enum { NO_LIST, NO_DATA, EMPTY, WRITE_READ };	/* what a transfer has */
enum { WAI = 0, STAT = 2, DATA = 3, CONTROL = 0x0a, SOFT = 0x0b, STATUS2 = 9, RESOLUTION = 0x0d, AVERAGE = 0x41 };
enum { PLAIN, TURNED, SKEW, ALONE, CONFIG_COUNT };

#define CLOCKS 2000U	/* in a second, so that a measurement takes 10 or 12 */

static const struct {
	const char *rotation;
	unsigned roll, pitch, yaw;
	std_bool linked;
} parameters[] = {
	{"none", 0, 0, 0, TRUE}, {"yaw-90", 0, 0, 90, TRUE}, {"roll-90-pitch-68-yaw-293", 90, 68, 293, TRUE},
	{"none", 0, 0, 0, FALSE}
};

/* Gauss. The third gives counts that end in .5, the last two leave the 16 bits. */
static const float32 fields[][3] = {
	{1, 2, 3}, {4, 5, 6}, {0.0625F, -0.0625F, 0.1875F}, {-0.2F, 0.4F, -0.1F}, {100, -100, 0}, {-1000, 1000, 99}
};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_ist8310_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	unsigned config, field;
	uint64 now;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 sample(void *context, AthrillDeviceSensorSample *value)
{
	memcpy(value->magnetic_field, fields[world_of(context)->field], sizeof(fields[0]));
	part_output('f', 0);
	return -1;	/* The model takes the values all the same */
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	*value = parameters[world_of(context)->config].rotation;
	return strcmp(name, "athrill,mount-rotation") == 0 && index == 0U ? 0 : -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	*data = &source;
	*size = sizeof(source);
	return parameters[world_of(context)->config].linked && strcmp(name, "value-source") == 0 ? 0 : -1;
}

static sint32 get_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {.struct_size = sizeof(ops), .sensor_sample = sample};
	(void)name;
	source->instance = context;
	source->ops = &ops;
	return 0;
}

static uint64 time_now(void *context)
{
	return world_of(context)->now;
}

static uint64 frequency(void *context)
{
	(void)world_of(context);
	return CLOCKS;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = get_property, .get_string = get_string
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_value_source = get_source};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){.path = "/magnetometer", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->chip) != 0 || model->connect(w->chip, &connect) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the magnetometer");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }
static void carry(void *from, void *to) { ((World *)to)->field = ((World *)from)->field; }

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
	AthrillDeviceTickResult result = {.contract = ATHRILL_DEVICE_TICK_DEADLINE};
	w->now = clock;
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
	case FIELD:
		w->field = (unsigned)e->a;
		return 0;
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

#define LINES(X) X(Z01) X(Z02) X(S01) X(S02) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(D01) X(D02) \
	X(Q01) X(Q02) X(M01) X(M02) X(M03) X(M04) X(T01)
PART_LINES(LINES);

typedef struct {
	unsigned config, field;
	uint8 r[256], p;
	std_bool ready, first;
	std_bool measuring;
	uint8 taken[6];
	uint64 due, now;
} F;

static void soft_reset(F *f)
{
	L(Z02);
	memset(f->r, 0, sizeof(f->r));
	f->ready = f->measuring = FALSE;
}

static void reset(F *f)
{
	L(Z01);
	soft_reset(f);
	f->p = 0;
	f->first = FALSE;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f);
}

/* Quarter turns give exact values, as in mount_rotation.c */
static float32 snap(float32 value)
{
	float32 whole = roundf(value);
	return fabsf(value - whole) < 0.000001F ? whole : value;
}

static void measure(F *f)
{
	const float32 *body = fields[f->field];
	float32 angle[3], s[3], c[3], v[3] = {0};
	angle[0] = (float32)parameters[f->config].roll;
	angle[1] = (float32)parameters[f->config].pitch;
	angle[2] = (float32)parameters[f->config].yaw;
	for (unsigned i = 0; i < 3U; i++) {
		s[i] = snap(sinf(angle[i] * 0.01745329251994329577F));
		c[i] = snap(cosf(angle[i] * 0.01745329251994329577F));
	}
	if (parameters[f->config].linked) {
		/* transpose(Rz * Ry * Rx) * body */
		v[0] = c[1] * c[2] * body[0] + c[1] * s[2] * body[1] - s[1] * body[2];
		v[1] = (s[0] * s[1] * c[2] - c[0] * s[2]) * body[0] + (s[0] * s[1] * s[2] + c[0] * c[2]) * body[1] +
			s[0] * c[1] * body[2];
		v[2] = -((c[0] * s[1] * c[2] + s[0] * s[2]) * body[0] + (c[0] * s[1] * s[2] - s[0] * c[2]) * body[1] +
			c[0] * c[1] * body[2]);
	}
	L(W08);
	for (unsigned i = 0; i < 3U; i++) {
		float32 count = roundf(v[i] * ((f->r[RESOLUTION] >> (4U + i) & 1U) ? 1320.0F : 100.0F / 0.3F));
		int raw = count > 32767.0F ? 32767 : count < -32768.0F ? -32768 : (int)count;
		f->taken[2U * i] = (uint8)raw;
		f->taken[1U + 2U * i] = (uint8)((unsigned)raw >> 8);
	}
	f->due = f->now + (f->r[AVERAGE] == 0x24U ? 12U : 10U);
	f->measuring = TRUE;
}

/* The end of a measurement shows at the next byte, so it can wait for it. */
static void finish(F *f)
{
	if (f->measuring && f->now >= f->due) {
		L(D01);
		memcpy(&f->r[DATA], f->taken, sizeof(f->taken));
		L(D02);
		f->ready = TRUE;
		f->r[CONTROL] = 0;
		f->measuring = FALSE;
	}
}

static void write_byte(F *f, uint8 value)
{
	if (f->first) {
		L(W01);
		f->p = value;
		f->first = FALSE;
		return;
	}
	L(W02);
	finish(f);
	uint8 at = f->p++;
	if (at == WAI || at == STAT) {
		L(W03);
	} else if (at == SOFT && (value & 1U)) {
		L(W04);
		soft_reset(f);
	} else if (at == RESOLUTION) {
		L(W05);
		f->r[at] = value & 0x70U;
	} else {
		L(W06);
		f->r[at] = value;
	}
	if (at == CONTROL && (value & 15U) == 1U) {
		L(W07);
		if (parameters[f->config].linked) {
			part_output('f', 0);
		}
		measure(f);
	}
}

static uint8 read_byte(F *f)
{
	L(Q01);
	finish(f);
	uint8 at = f->p++;
	uint8 value = at == WAI ? 0x10 : at == STAT ? (uint8)f->ready : f->r[at];
	if (at >= DATA && at <= STATUS2) {
		L(Q02);
		f->ready = FALSE;
	}
	return value;
}

static void start_message(F *f, std_bool read)
{
	L(S01);
	f->first = !read;
}

static uint64 messages(F *f, unsigned kind, uint64 value)
{
	if (kind == NO_LIST) {
		L(M01);
		return value != 0U ? UINT64_MAX : 0U;
	}
	L(M02);
	L(M03);
	start_message(f, kind == EMPTY && value != 0U);
	if (kind != EMPTY) {
		write_byte(f, (uint8)value);
		write_byte(f, (uint8)(value >> 8));
		L(M04);
		if (kind == NO_DATA) {
			return UINT64_MAX;
		}
		start_message(f, TRUE);
		part_output('b', read_byte(f));
		part_output('b', read_byte(f));
	}
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	(void)known;
	F *f = context;
	f->now = clock;
	switch (e->op) {
	case START:
		start_message(f, e->a != 0U);
		return 1;
	case STOP:
		L(S02);
		return 0;
	case WRITE:
		write_byte(f, (uint8)e->a);
		return 0;
	case READ:
		return read_byte(f);
	case TRANSFER:
		return messages(f, (unsigned)e->a, e->b);
	case FIELD:
		f->field = (unsigned)e->a;
		return 0;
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

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 1; i < 256U; i++) {
		part_x(to, "registers", i == STAT ? f->ready : f->r[i]);
	}
	part_x(to, "pointer", f->p);
	part_x(to, "address_next", f->first);
	part_x(to, "measuring", f->measuring);
	if (f->measuring) {
		part_x(to, "ready_at", f->due);
		part_x_bytes(to, "measured", f->taken, sizeof(f->taken));
	}
}

/* Register 0 is not saved, so register i is the element i - 1 */
static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	PART_CHECK(part_value(saved, "measuring") == 0U || part_value(saved, "ready_at") <= clock + 12U, "C02");
	PART_CHECK((part_value(saved, "registers[12]") & ~0x70ULL) == 0U, "C01");
	PART_CHECK((part_value(saved, "registers[10]") & 1U) == 0U, "C01");
	PART_CHECK(part_value(saved, "registers[1]") <= 1U, "C01");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->measuring && f->due > f->now ? f->due : PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 bytes[] = {0, 1, 1, 2, 3, 5, 8, 9, 0x0a, 0x0a, 0x0a, 0x0b, 0x0c, 0x0d, 0x0d, 0x24, 0x41, 0x50, 0x71, 0xfe, 0xff};
	(void)context;
	switch (part_random(r, 24)) {
	case 0:
		return (PartEvent){part_random(r, 8) ? STOP : RESET, 0, 0};
	case 1: case 2: case 3: case 4:
		return (PartEvent){START, part_random(r, 3) == 0U, 0};
	case 5: case 6: case 7: {
		uint32 count = part_random(r, 4);
		uint32 low = PART_PICK(r, bytes);
		return (PartEvent){TRANSFER, count, low | PART_PICK(r, bytes) << 8};
	}
	case 8: case 9:
		return (PartEvent){FIELD, part_random(r, PART_COUNT(fields)), 0};
	case 10:
		return (PartEvent){TICK, 0, 0};
	case 11: case 12: case 13: case 14: case 15:
		return (PartEvent){READ, 0, 0};
	default:
		return (PartEvent){WRITE, part_random(r, 4) ? PART_PICK(r, bytes) : part_random(r, 256), 0};
	}
}

/* The table of the specification. The time is what passes before the step. */

#define SW {0, {START, 0, 0}, 1, ""}
#define SR {0, {START, 1, 0}, 1, ""}
#define B(value) {0, {WRITE, value, 0}, 0, ""}
#define GO(outputs) {0, {WRITE, 1, 0}, 0, outputs}	/* 1 at 0A */
#define R(value) {0, {READ, 0, 0}, value, ""}
#define LATER(wait, value) {wait, {READ, 0, 0}, value, ""}
#define AT_REGISTER(a) SW, B(a), SR
#define SOURCE(i) {0, {FIELD, i, 0}, 0, ""}
#define END {0, {STOP, 0, 0}, 0, ""}
#define T {0, {TICK, 0, 0}, -1, "n1 s1"}
#define MESSAGES(kind, value, result, outputs) {0, {TRANSFER, kind, value}, result, outputs}

static const PartStep f01[] = {
	AT_REGISTER(0), R(0x10), R(0), R(0), R(0), T, MESSAGES(NO_LIST, 1, -1, ""), MESSAGES(NO_LIST, 0, 0, ""),
	MESSAGES(NO_DATA, 0x55ff, -1, ""), SR, R(0x10), AT_REGISTER(0xff), R(0x55),
	MESSAGES(WRITE_READ, 0x660c, 0, "b0 b0"), AT_REGISTER(0x0c), R(0x66),
	MESSAGES(EMPTY, 0, 0, ""), B(0xff), MESSAGES(EMPTY, 1, 0, ""), B(0x77), AT_REGISTER(0xff), R(0x77)
};
static const PartStep f02[] = {
	SW, B(0), B(0xff), B(0x33), B(0xff), SW, B(0x0d), B(0xff), SW, B(0x0a), B(2), B(0xfe), END,
	AT_REGISTER(0), R(0x10), R(0x33), R(0), AT_REGISTER(0x0d), R(0x70), AT_REGISTER(0x0a), R(2), R(0xfe)
};
static const PartStep f03[] = {
	SW, B(0x0a), {9, {WRITE, 1, 0}, 0, "f0"}, SOURCE(1),
	AT_REGISTER(2), R(0), R(0), R(0), R(0), R(0), R(0), R(0), AT_REGISTER(0x0a), LATER(9, 1),
	SW, B(2), {1, {START, 1, 0}, 1, ""}, R(1), R(0x4d), R(1), R(0x9b), R(2), R(0x18), R(0xfc),
	AT_REGISTER(2), R(0), R(0x4d), R(1), R(0x9b), R(2), R(0x18), R(0xfc), AT_REGISTER(0x0a), R(0)
};
static const PartStep f04[] = {
	SW, B(0x0d), B(0x50), SW, B(0x0a), {0, {WRITE, 0xf1, 0}, 0, "f0"}, SOURCE(1),
	SW, B(2), {10, {START, 1, 0}, 1, ""}, R(1), AT_REGISTER(8), R(0xf0), AT_REGISTER(2), R(0),
	R(0x50), R(0x0a), R(0xb3), R(0xfe), R(0x88), R(0xf0), AT_REGISTER(0x0a), R(0)
};
static const PartStep f05_large[] = {
	SOURCE(4), SW, B(0x0a), GO("f0"), SW, B(3), {10, {START, 1, 0}, 1, ""}, R(0xff), R(0x7f), R(0), R(0x80), R(0), R(0)
};
/* 82.5, -82.5 and -247.5 */
static const PartStep f05_half[] = {
	SOURCE(2), SW, B(0x0d), B(0x70), SW, B(0x0a), GO("f0"), SW, B(3), {10, {START, 1, 0}, 1, ""},
	R(83), R(0), R(0xad), R(0xff), R(8), R(0xff)
};
static const PartStep f05_alone[] = {
	SW, B(0x0a), GO(""), SW, B(2), {10, {START, 1, 0}, 1, ""}, R(1), R(0), R(0), R(0), R(0), R(0), R(0)
};
static const PartStep f06[] = {
	SW, B(0x0d), B(0x50), SW, B(0x0a), GO("f0"), {10, {STOP, 0, 0}, 0, ""}, SW, B(0x0b), B(1), B(0x77), SR, R(0),
	AT_REGISTER(0x0c), R(0x77), AT_REGISTER(0), R(0x10), R(0), R(0), R(0), R(0), R(0), R(0), R(0), R(0),
	SW, B(0x0a), GO("f0"), SW, B(0x0b), B(1), SW, B(2), {10, {START, 1, 0}, 1, ""}, R(0), R(0),
	SW, B(0x0a), GO("f0"), {0, {RESET, 0, 0}, 0, ""}, SW, B(2), {10, {START, 1, 0}, 1, ""}, R(0), R(0)
};
static const PartStep f07[] = {
	SW, B(0xff), B(0x12), B(0x34), B(0x56), SR, R(0), AT_REGISTER(0xff), R(0x12), R(0x10), R(0x56),
	SW, END, B(7), B(0x99), AT_REGISTER(7), R(0x99)
};
/* A second measurement takes the place of the first */
static const PartStep f08[] = {
	SW, B(0x0a), GO("f0"), SOURCE(1), SW, B(0x0a), {4, {WRITE, 1, 0}, 0, "f0"}, AT_REGISTER(2), LATER(6, 0),
	SW, B(2), {4, {START, 1, 0}, 1, ""}, R(1), R(0x35), R(5)
};
/* 16 averages take longer, and only as they are set at the command */
static const PartStep f10[] = {
	SW, B(0x41), B(0x24), SW, B(0x0a), GO("f0"), SW, B(0x41), B(0), AT_REGISTER(2), LATER(11, 0), AT_REGISTER(2), LATER(1, 1)
};
/* STAT2 has no value of its own here, but reading it takes ready away */
static const PartStep f11[] = {
	SW, B(0x0a), GO("f0"), AT_REGISTER(9), LATER(10, 0), AT_REGISTER(2), R(0), R(0x4d)
};
#define V(high, low) ((low) << 4 | 0xe)
#define ROW(M, h) M(V(h, 0)), M(V(h, 1)), M(V(h, 2)), M(V(h, 3)), M(V(h, 4)), M(V(h, 5)), M(V(h, 6)), M(V(h, 7)), \
	M(V(h, 8)), M(V(h, 9)), M(V(h, 10)), M(V(h, 11)), M(V(h, 12)), M(V(h, 13)), M(V(h, 14)), M(V(h, 15))
#define ROWS(M) ROW(M, 1), ROW(M, 2), ROW(M, 3), ROW(M, 4), ROW(M, 5), ROW(M, 6), ROW(M, 7), ROW(M, 8), ROW(M, 9), \
	ROW(M, 10), ROW(M, 11), ROW(M, 12), ROW(M, 13), ROW(M, 14), ROW(M, 15)
static const PartStep f09[] = {
	SW, B(0), ROW(B, 0), ROWS(B), SR, R(0x10), R(0x1e), R(0), R(0x3e), R(0x4e), R(0x5e), R(0x6e), R(0x7e), R(0x8e),
	R(0x9e), R(0xae), R(0xbe), R(0xce), R(0x50), R(0xee), R(0xfe), ROWS(R)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03),
	PART_SCRIPT("F04", TURNED, f04), PART_SCRIPT("F05", PLAIN, f05_large), PART_SCRIPT("F05 halves", PLAIN, f05_half),
	PART_SCRIPT("F05 no source", ALONE, f05_alone), PART_SCRIPT("F06", PLAIN, f06), PART_SCRIPT("F07", PLAIN, f07),
	PART_SCRIPT("F08", PLAIN, f08), PART_SLOW_SCRIPT("F09", PLAIN, f09),
	PART_SCRIPT("F10", PLAIN, f10), PART_SCRIPT("F11", PLAIN, f11)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->first && last->op == START)
AT(s02, f->p != 0 && !f->first && last->op == WRITE && f->r[1] != 0)
AT(s03, f->ready && f->r[DATA] != 0)
AT(s04, f->r[RESOLUTION] == 0x50 && last->op == WRITE)
AT(s06, f->measuring && f->r[DATA] != 0 && last->op == START)
AT(s05, !f->ready && f->p == DATA + 1 && last->op == READ && f->r[DATA] != 0)

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}};

static std_bool measuring(const void *context) { return ((const F *)context)->measuring; }
static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "registers[1]", 0xff, always}, {"C01", "registers[10]", 1, always}, {"C01", "registers[12]", 0xff, always},
	{"C02", "ready_at", UINT64_MAX, measuring}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 9, 10, 12, 1000};
	static const char *const each[] = {"registers", NULL};
	const PartCheck check = {
		.name = "ist8310", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each,
		.runs = 2 * CONFIG_COUNT, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
