/* docs/design/state/ms5611.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { SELECT, EXCHANGE, START, STOP, WRITE, READ, TRANSFER, AIR, TICK, RESET };
enum { NO_LIST, NO_DATA, EMPTY, WRITE_READ };	/* what a transfer has */
enum { N2 = 1 };
enum { PLAIN, ALONE, CONFIG_COUNT };

#define CLOCKS 100000U	/* in a second. The clocks of a conversion for each oversampling: */
static const uint32 span[] = {60, 117, 228, 454, 904};

/* hPa and degrees C */
static const struct { float32 pressure, temperature; } air[] = {
	{1000, 20}, {1000, 25}, {1000, 0}, {1000, -20}, {1013.25F, 15.37F}, {300, 85}, {1200, -40}, {2000, 150}, {0, -300}
};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_ms5611_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	unsigned config, air;
	uint64 now;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 sample(void *context, AthrillDeviceSensorSample *value)
{
	const World *w = world_of(context);
	value->pressure_hpa = air[w->air].pressure;
	value->temperature_c = air[w->air].temperature;
	part_output('f', 0);
	return -1;	/* The model takes the values all the same */
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	*data = &source;
	*size = sizeof(source);
	return world_of(context)->config != ALONE && strcmp(name, "value-source") == 0 ? 0 : -1;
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
		.struct_size = sizeof(node), .get_property = get_property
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
	w->node = (AthrillDeviceNode){.path = "/barometer", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->chip) != 0 || model->connect(w->chip, &connect) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the barometer");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }
static void carry(void *from, void *to) { ((World *)to)->air = ((World *)from)->air; }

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
	case SELECT:
		model->spi->set_chip_select(w->chip, e->a != 0U);
		return 0;
	case EXCHANGE:
		return model->spi->exchange_byte(w->chip, (uint8)e->a);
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
	case AIR:
		w->air = (unsigned)e->a;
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

#define LINES(X) X(Z01) X(Z02) X(S01) X(S02) X(B01) X(B02) X(C01) X(C02) X(C03) X(C04) X(C05) X(C06) X(D01) X(D02) X(Q01) X(Q02) \
	X(M01) X(M02) X(M03) X(M04) X(T01) X(G01) X(G02) X(G03) X(G04) X(H01) X(H02) X(H03) X(H04)
PART_LINES(LINES);

typedef struct {
	unsigned config, air;
	uint8 cmd;
	uint32 pos, answer, d2, result;
	std_bool temp;
	uint64 seed;
	std_bool converting;
	uint64 due, now;
} F;

static const uint32 prom[8] = {0, 0x9cbf, 0x903c, 0x5b15, 0x5af2, 0x82b8, 0x6e98, 0};

static void clear_bus(F *f)
{
	L(Z02);
	f->cmd = 0xff;
	f->pos = 0;
}

static void reset(F *f)
{
	L(Z01);
	clear_bus(f);
	f->temp = f->converting = FALSE;
	f->seed = 0x9e3779b97f4a7c15ULL;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f);
}

static double uniform(F *f)
{
	L(G03);
	f->seed ^= f->seed << 13;
	f->seed ^= f->seed >> 7;
	f->seed ^= f->seed << 17;
	return ((double)(f->seed >> 11) + 0.5) / 9007199254740992.0;
}

static float32 noise(F *f)
{
	double u = uniform(f), v = uniform(f);
	L(G04);
	return (float32)(sqrt(-2.0 * log(u)) * cos(6.283185307179586 * v));
}

/* Pressure or temperature, in hundredths, that a driver works out from the two words */
static int64_t compensated(std_bool pressure, uint32 d1, uint32 d2)
{
	int64_t dt = (int64_t)d2 - 8566784;
	int64_t t = 2000 + ((dt * 28312) >> 23);
	int64_t off = 36924LL * 65536 + ((23282 * dt) >> 7);
	int64_t sens = 40127LL * 32768 + ((23317 * dt) >> 8);
	if (t < 2000) {
		L(H01);
		int64_t square = (t - 2000) * (t - 2000);
		L(H02);
		off -= 5 * square >> 1;
		sens -= 5 * square >> 2;
		if (t < -1500) {
			L(H03);
			int64_t cold = (t + 1500) * (t + 1500);
			off -= 7 * cold;
			sens -= 11 * cold >> 1;
		}
		L(H04);
		t -= dt * dt >> 31;
	}
	return pressure ? (((int64_t)d1 * sens >> 21) - off) >> 15 : t;
}

/* The word for which a driver works out value. 24 bits, so 24 halves. */
static uint32 word_for(std_bool pressure, float32 value, uint32 d2)
{
	int64_t target = lround((double)value * 100.0);
	uint32 low = 0, high = 0xffffff;
	while (low < high) {
		uint32 middle = (low + high) / 2U;
		if (compensated(pressure, pressure ? middle : 0, pressure ? d2 : middle) < target) {
			low = middle + 1U;
		} else {
			high = middle;
		}
	}
	return low;
}

static void convert(F *f, uint8 cmd, unsigned known)
{
	static const float32 most[2][5] = {
		{0.065F, 0.042F, 0.027F, 0.018F, 0.012F}, {0.012F, 0.008F, 0.005F, 0.003F, 0.002F}
	};
	unsigned k = cmd >> 1 & 7U;
	L(C03);
	std_bool first = (cmd & 0xf0U) == 0x40U;
	float32 pressure = f->config == ALONE ? 1013.25F : air[f->air].pressure;
	float32 temperature = f->config == ALONE ? 20.0F : air[f->air].temperature;
	if (f->config != ALONE) {
		part_output('f', 0);
	}
	if ((known & N2) && k < 5U) {
		L(G01);
		L(G02);
		*(first ? &pressure : &temperature) += most[!first][k] * noise(f);
	}
	f->converting = TRUE;
	f->due = f->now + span[k < 5U ? k : 4U];
	if (first) {
		L(C05);
		f->result = word_for(TRUE, pressure, f->temp ? f->d2 : word_for(FALSE, temperature, 0));
	} else {
		L(C06);
		f->result = f->d2 = word_for(FALSE, temperature, 0);
		f->temp = TRUE;
	}
}

static void command(F *f, uint8 cmd, unsigned known)
{
	L(C01);
	f->cmd = cmd;
	if (cmd == 0x1eU) {
		L(C02);
		f->converting = FALSE;
	} else if ((cmd & 0xf0U) == 0x40U || (cmd & 0xf0U) == 0x50U) {
		convert(f, cmd, known);
	} else {
		L(C04);
		if (cmd == 0U) {
			L(D01);
			f->answer = 0;
			if (f->converting && f->now >= f->due) {
				L(D02);
				f->answer = f->result;
				f->converting = FALSE;
			}
		}
	}
}

static uint8 answer(F *f)
{
	uint32 length = f->cmd == 0U ? 3U : (f->cmd & 0xf0U) == 0xa0U ? 2U : 0U;
	uint32 word = f->cmd == 0U ? f->answer : prom[f->cmd >> 1 & 7U];
	if (f->pos < length) {
		L(Q01);
		f->pos++;
		return (uint8)(word >> (8U * (length - f->pos)));
	}
	L(Q02);
	return 0;
}

static void start_message(F *f, std_bool read)
{
	if (read) {
		L(S02);
		f->pos = 0;
	} else {
		L(S01);
		clear_bus(f);
	}
}

static void write_byte(F *f, uint8 value, unsigned known)
{
	L(B02);
	if (f->cmd == 0xffU) {
		command(f, value, known);
	}
}

static uint64 messages(F *f, unsigned kind, uint64 value, unsigned known)
{
	if (kind == NO_LIST) {
		L(M01);
		return value != 0U ? UINT64_MAX : 0U;
	}
	L(M02);
	L(M03);
	start_message(f, kind == EMPTY && value != 0U);
	if (kind != EMPTY) {
		write_byte(f, (uint8)value, known);
		write_byte(f, (uint8)(value >> 8), known);
		L(M04);
		if (kind == NO_DATA) {
			return UINT64_MAX;
		}
		start_message(f, TRUE);
		part_output('b', answer(f));
		part_output('b', answer(f));
	}
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = clock;
	switch (e->op) {
	case SELECT:
		L(S01);
		clear_bus(f);
		return 0;
	case EXCHANGE:
		L(B01);
		if (f->cmd == 0xffU) {
			command(f, (uint8)e->a, known);
			return 0;
		}
		return answer(f);
	case START:
		start_message(f, e->a != 0U);
		return 1;
	case STOP:
		L(S02);
		return 0;
	case WRITE:
		write_byte(f, (uint8)e->a, known);
		return 0;
	case READ:
		return answer(f);
	case TRANSFER:
		return messages(f, (unsigned)e->a, e->b, known);
	case AIR:
		f->air = (unsigned)e->a;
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
	part_x(to, "command", f->cmd);
	part_x(to, "out_pos", f->pos);
	if (f->cmd == 0U) {
		part_x(to, "adc", f->answer);
	}
	part_x(to, "has_d2", f->temp);
	if (f->temp) {
		part_x(to, "d2", f->d2);
	}
	part_x(to, "noise_state", f->seed);
	part_x(to, "converting", f->converting);
	if (f->converting) {
		part_x(to, "ready_at", f->due);
		part_x(to, "result", f->result);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	uint64 cmd = part_value(saved, "command");
	(void)context;
	PART_CHECK(part_value(saved, "converting") == 0U || part_value(saved, "ready_at") <= clock + 904U, "C02");
	PART_CHECK(part_value(saved, "out_pos") <= (cmd == 0U ? 3U : (cmd & 0xf0U) == 0xa0U ? 2U : 0U), "C01");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->converting && f->due > f->now ? f->due : PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 commands[] = {
		0, 0, 0, 0, 0x1e, 0x40, 0x42, 0x44, 0x46, 0x48, 0x4a, 0x4f, 0x50, 0x52, 0x54, 0x56, 0x58, 0x5a, 0x5f, 0xa2, 0xaf, 0x77, 0xff
	};
	(void)context;
	switch (part_random(r, 24)) {
	case 0:
		return (PartEvent){part_random(r, 8) ? STOP : RESET, 0, 0};
	case 1: case 2: case 3: case 4:
		return (PartEvent){SELECT, part_random(r, 2), 0};
	case 5: case 6: case 7: case 8:
		return (PartEvent){START, part_random(r, 2), 0};
	case 9: case 10: {
		uint32 count = part_random(r, 4);
		uint32 low = PART_PICK(r, commands);
		return (PartEvent){TRANSFER, count, low | PART_PICK(r, commands) << 8};
	}
	case 11: case 12:
		return (PartEvent){AIR, part_random(r, PART_COUNT(air)), 0};
	case 13:
		return (PartEvent){TICK, 0, 0};
	case 14: case 15: case 16:
		return (PartEvent){READ, 0, 0};
	case 17: case 18: case 19:
		return (PartEvent){WRITE, PART_PICK(r, commands), 0};
	default:
		return (PartEvent){EXCHANGE, PART_PICK(r, commands), 0};
	}
}

/* The table of the specification. The time is what passes before the step. */

#define SW {0, {START, 0, 0}, 1, ""}
#define SR {0, {START, 1, 0}, 1, ""}
#define B(value) {0, {WRITE, value, 0}, 0, ""}
#define R(value) {0, {READ, 0, 0}, value, ""}
#define SEND(value) SW, B(value)
#define SAMPLE(value) SW, {0, {WRITE, value, 0}, 0, "f0"}
#define GET(a, b, c) SEND(0), SR, R(a), R(b), R(c)
#define LATER(a, b, c) AFTER(904, a, b, c)
#define AFTER(wait, a, b, c) {wait, {START, 0, 0}, 1, ""}, B(0), SR, R(a), R(b), R(c)
#define PROM(c, a, b) SEND(c), SR, R(a), R(b), R(0)
#define ON {0, {SELECT, 1, 0}, 0, ""}
#define OFF {0, {SELECT, 0, 0}, 0, ""}
#define E(value, answer) {0, {EXCHANGE, value, 0}, answer, ""}
#define SPI_PROM(c, a, b) ON, E(c, 0), E(0, a), E(0, b), E(0, 0), OFF
#define SOURCE(i) {0, {AIR, i, 0}, 0, ""}
#define END {0, {STOP, 0, 0}, 0, ""}
#define T {0, {TICK, 0, 0}, -1, "n1 s1"}
#define CLEAR {0, {RESET, 0, 0}, 0, ""}
#define MESSAGES(kind, value, result, outputs) {0, {TRANSFER, kind, value}, result, outputs}
#define ALL_WORDS(M) M(0xa0, 0, 0), M(0xa2, 0x9c, 0xbf), M(0xa4, 0x90, 0x3c), M(0xa6, 0x5b, 0x15), M(0xa8, 0x5a, 0xf2), \
	M(0xaa, 0x82, 0xb8), M(0xac, 0x6e, 0x98), M(0xae, 0, 0)

static const PartStep f01[] = {SEND(0x1e), ALL_WORDS(PROM), ON, E(0x1e, 0), E(0, 0), OFF, ALL_WORDS(SPI_PROM)};
static const PartStep f02[] = {
	GET(0, 0, 0), {9, {START, 0, 0}, 1, ""}, {0, {WRITE, 0x5a, 0}, 0, "f0"}, GET(0, 0, 0), AFTER(903, 0, 0, 0),
	AFTER(1, 0x82, 0xb8, 0), R(0), GET(0, 0, 0)
};
static const PartStep f03[] = {
	SAMPLE(0x40), LATER(0x8a, 0xa3, 0x63), SAMPLE(0x40), LATER(0x8a, 0xa3, 0x63), SAMPLE(0x40), LATER(0x8a, 0xa3, 0x63)
};
static const PartStep f04[] = {
	SOURCE(2), SAMPLE(0x5a), LATER(0x7a, 0x50, 0x6a), SAMPLE(0x4a), LATER(0x8d, 0xde, 0x67)
};
static const PartStep f05[] = {
	SOURCE(1), SAMPLE(0x5a), LATER(0x84, 0xfa, 0xb2), SEND(0x1e), GET(0, 0, 0), SOURCE(0), SAMPLE(0x4a),
	LATER(0x89, 0xe1, 0x0c)
};
static const PartStep f05_reset[] = {
	SOURCE(1), SAMPLE(0x5a), LATER(0x84, 0xfa, 0xb2), CLEAR, GET(0, 0, 0), SOURCE(0), SAMPLE(0x4a), LATER(0x8a, 0xa3, 0x63)
};
static const PartStep f06[] = {
	SW, B(0xff), B(0xa3), B(0), SR, R(0x9c), SR, R(0x9c), R(0xbf), R(0), END,
	ON, E(0xff, 0), E(0xa3, 0), E(0, 0x9c), E(0, 0xbf), E(0, 0), OFF
};
static const PartStep f07[] = {
	MESSAGES(NO_LIST, 1, -1, ""), MESSAGES(NO_LIST, 0, 0, ""), MESSAGES(NO_DATA, 0xa4, -1, ""), SR, R(0x90), R(0x3c),
	MESSAGES(WRITE_READ, 0xa2, 0, "b156 b191"), MESSAGES(EMPTY, 1, 0, ""), R(0x9c), MESSAGES(EMPTY, 0, 0, ""), R(0),
	SEND(0x77), SR, R(0), T
};
static const PartStep f08[] = {SEND(0x4a), LATER(0x8b, 0xb1, 0xe3)};
static const PartStep f09[] = {SOURCE(3), SAMPLE(0x5a), LATER(0x72, 0xe5, 0x24)};
/* A command 1E ends a conversion, a new one takes its place, and an answer that has begun does not change */
static const PartStep f10[] = {
	SAMPLE(0x5a), SEND(0x1e), LATER(0, 0, 0),
	SAMPLE(0x5a), {5, {START, 0, 0}, 1, ""}, {0, {WRITE, 0x4a, 0}, 0, "f0"}, {903, {START, 0, 0}, 1, ""}, B(0), SR, R(0),
	{1, {READ, 0, 0}, 0, ""}, R(0), GET(0x8a, 0xa3, 0x63), R(0), SR, R(0x8a), GET(0, 0, 0)
};
#define ENDS(cmd, wait) SW, {0, {WRITE, cmd, 0}, 0, NULL}, AFTER((wait) - 1, 0, 0, 0), {1, {START, 0, 0}, 1, ""}, B(0), SR, \
	{0, {READ, 0, 0}, PART_ANY, NULL}, {0, {READ, 0, 0}, PART_ANY, NULL}, {0, {READ, 0, 0}, PART_ANY, NULL}, GET(0, 0, 0)
static const PartStep f11[] = {
	ENDS(0x50, 60), ENDS(0x42, 117), ENDS(0x54, 228), ENDS(0x46, 454), ENDS(0x58, 904), ENDS(0x4f, 904)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03),
	PART_SCRIPT("F04", PLAIN, f04), PART_SCRIPT("F05", PLAIN, f05), PART_SCRIPT("F05 reset", PLAIN, f05_reset),
	PART_SCRIPT("F06", PLAIN, f06), PART_SCRIPT("F07", PLAIN, f07), PART_SCRIPT("F08", ALONE, f08),
	PART_SCRIPT("F09", PLAIN, f09), PART_SCRIPT("F10", PLAIN, f10), PART_SCRIPT("F11", PLAIN, f11)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, (f->cmd & 0xf0U) == 0xa0U && f->pos == 1)
AT(s02, f->cmd == 0x40 && f->converting && !f->temp)
AT(s03, f->cmd == 0x1e && f->temp)
AT(s04, f->cmd == 0x5a && f->converting)
AT(s05, f->cmd == 0 && f->pos == 1 && f->answer != 0)

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}};
static const PartKnown known[] = {{"N2", "#329"}};

static std_bool converting(const void *context) { return ((const F *)context)->converting; }
static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {{"C01", "out_pos", 4, always}, {"C01", "out_pos", UINT32_MAX, always},
	{"C02", "ready_at", UINT64_MAX, converting}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 9, 60, 117, 228, 454, 904, 5000};
	const PartCheck check = {
		.name = "ms5611", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad)
	};
	return part_check_main(&check, argc, argv);
}
