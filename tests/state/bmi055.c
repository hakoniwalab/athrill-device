/* docs/design/state/bmi055.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "imu_formula.h"

#include <stdio.h>
#include <string.h>

/* P. Each die is a chip of its own on the bus */
static const struct { uint64 hz; std_bool gyro, ideal, turned, simple; } parameters[] = {
	{8000000, FALSE, TRUE, FALSE, FALSE}, {8000000, TRUE, TRUE, FALSE, FALSE}, {8000000, FALSE, FALSE, TRUE, FALSE},
	{8000000, TRUE, FALSE, FALSE, FALSE}, {8000000, TRUE, FALSE, TRUE, TRUE}
};
enum { ACCEL, GYRO, ACCEL_FILTERED, GYRO_FILTERED, GYRO_SIMPLE, CONFIG_COUNT };

static const AthrillDeviceModelOps *const model = &athrill_device_bmi055_model;
#define COMPATIBLE(config) (parameters[config].gyro ? "bosch,bmg160" : "bosch,bma280")
#include "imu_world.h"

/* F */

enum { N1 = FILTER_ROUNDS, N2 = 2, N3 = 4, N4 = 8, N5 = 16 };
enum { POS = 0x3f, FRAME = 6, MOST = 100 };

#define LINES(X) X(Z01) X(Z02) X(Z03) X(B01) X(B02) X(B03) X(B04) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) X(W02) \
	X(W03) X(W04) X(W05) X(W06) X(W07) X(L01) X(L02) X(L03) X(L04) X(L05) X(L06) X(L07) X(L08) X(L09) X(V01) X(V02) X(V03) \
	X(D01) X(D02) X(D03) X(D04)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	uint64 now;
	Air air;
	uint8 reg[64], address;		/* reg[POS]: the next byte of the frame that is being read */
	std_bool started, reading;
	uint64 told, due, base, used;
	uint32 lo, hi;
	uint8 store[MOST][FRAME], record[FRAME];
	Filter filter;
	/* with N2 to N5 corrected */
	int16_t set[3];
	std_bool latched, lost, gone;
	uint64 seen;
} F;

static std_bool is_gyro(const F *f) { return parameters[f->config].gyro; }
static unsigned accel_code(const F *f)
{
	unsigned c = f->reg[0x10] & 31U;
	return c < 8U ? 0U : c > 15U ? 7U : c - 8U;
}

static uint64 rate(const F *f)	/* 1/1000 Hz */
{
	static const uint32 gyro[8] = {2000000, 2000000, 1000000, 400000, 200000, 100000, 200000, 100000};
	return f->reg[0x13] & 0x80U ? 2000000U : is_gyro(f) ? gyro[f->reg[0x10] & 7U] : 15625U << accel_code(f);
}
static uint64 step_of(const F *f) { return parameters[f->config].hz * 1000U / rate(f); }
static unsigned mode(const F *f) { return f->reg[0x3e] >> 6; }
static uint32 capacity(const F *f) { return (is_gyro(f) ? 100U : 32U) - (mode(f) == 2U); }
static uint32 mark(const F *f) { return is_gyro(f) ? f->reg[0x3d] & 127U : f->reg[0x30] & 63U; }

static void design(F *f)
{
	static const float32 gyro[8] = {0, 230, 116, 47, 23, 12, 64, 32};
	float32 cutoff = is_gyro(f) ? gyro[f->reg[0x10] & 7U] : 7.8125F * (float32)(1U << accel_code(f));
	uint8 order = f->reg[0x13] & 0x80U || cutoff <= 0 ? 0 : 2;
	L(W04);
	filter_design(&f->filter, f->now, step_of(f), (float32)rate(f) / 1000.0F, 1, &order, &cutoff);
}

static void empty(F *f)
{
	L(Z03);
	f->base = f->now;
	f->used = f->due = 0;
	f->lo = f->hi = 0;
	f->reg[POS] = 0;
	f->lost = f->gone = FALSE;
}

static void registers(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->reg[0] = is_gyro(f) ? 0x0f : 0xfa;
	f->reg[0x0f] = is_gyro(f) ? 0 : 3;
	f->reg[0x10] = is_gyro(f) ? 0x80 : 0x0f;
	design(f);
	empty(f);
	f->seen = f->now;
	memset(f->set, 0, sizeof(f->set));
	f->latched = FALSE;
}

static void reset(F *f)
{
	L(Z02);
	registers(f);
	f->started = f->reading = FALSE;
	f->address = 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->air = (Air){.keep = KNOWN_CLOCKS, .simple = parameters[config].simple};
	reset(f);
}

/* The three numbers at t, as the chip shows them */
static void take_set(F *f, uint64 t, int16_t *set, unsigned known)
{
	static const float32 per_dps[8] = {16.384F, 32.768F, 65.536F, 16.384F, 131.072F, 262.144F, 16.384F, 16.384F};
	std_bool gyro = is_gyro(f);
	unsigned range = f->reg[0x0f] & 15U;
	AthrillDeviceSensorSample s;
	float32 in[3], v[3], scale;
	source_at(&f->air, t, &s);
	memcpy(in, part_of(&s, gyro), sizeof(in));
	if (!parameters[f->config].ideal) {
		filter_read(&f->filter, &f->air, t, gyro, in, known);
	}
	L(V01);
	turn(f->config, in, v);
	if (gyro) {
		L(V03);
		scale = per_dps[range & 7U] * 57.29577951F;
	} else {
		L(V02);
		scale = (range == 3U ? 1024.0F : range == 5U ? 512.0F : range == 8U ? 256.0F : 128.0F) / 9.80665F;
	}
	for (unsigned i = 0; i < 3U; i++) {
		set[i] = (int16_t)(gyro ? counts_of(v[i] * scale, -32768.0F, 32767.0F) : counts_of(v[i] * scale, -2048.0F, 2047.0F) * 16);
	}
}

static uint64 waiting(const F *f)
{
	uint64 made = mode(f) != 0U ? (f->now - f->base) / step_of(f) : 0U;
	return made > f->used ? made - f->used : 0U;
}

static uint32 count(F *f)
{
	uint32 saved = f->hi - f->lo, most = capacity(f);
	uint64 all = saved + waiting(f);
	L(L01);
	if (mode(f) == 0U) {
		return 0;
	}
	if (all > most) {
		L(L02);
		uint64 drop = all - most, old = drop < saved ? drop : saved;
		f->lo += (uint32)old;
		f->used += drop - old;
		L(L03);
		if (f->reg[POS] == 0U || f->gone || drop > 1U) {
			f->lost = TRUE;
		}
		f->gone = f->reg[POS] != 0U;
		all = most;
	}
	return (uint32)all;
}

static void pack(F *f, uint64 n, unsigned known)
{
	int16_t set[3];
	L(L04);
	take_set(f, f->base + (n + 1U) * step_of(f), set, known);
	for (unsigned i = 0; i < 3U; i++) {
		f->record[2U * i] = (uint8)set[i];
		f->record[2U * i + 1U] = (uint8)((uint16)set[i] >> 8);
	}
}

/* The rate or the filter changes: what is in the FIFO is worked out before */
static void keep_old(F *f, unsigned known)
{
	uint32 all = count(f), saved = f->hi - f->lo;
	if (all == 0U) {
		return;
	}
	L(L08);
	memmove(f->store[0], f->store[f->lo], saved * FRAME);
	for (uint32 i = 0; i < all - saved; i++) {
		pack(f, f->used + i, known);
		memcpy(f->store[saved + i], f->record, FRAME);
	}
	L(L09);
	f->hi = all;
	f->lo = 0;
	f->base = f->now;
	f->used = f->due = 0;
}

static uint8 port(F *f, unsigned known)
{
	uint8 at = f->reg[POS];
	L(L05);
	if (count(f) == 0U) {
		return 0;
	}
	if (at == 0U) {
		L(L06);
		f->gone = FALSE;
		if (f->lo < f->hi) {
			memcpy(f->record, f->store[f->lo], FRAME);
		} else {
			pack(f, f->used, known);
		}
	}
	f->reg[POS] = (at + 1U) % FRAME;
	if (at == FRAME - 1U) {
		L(L07);
		if (f->gone && !(known & N5)) {
			f->gone = FALSE;
		} else if (f->lo < f->hi) {
			f->lo++;
		} else {
			f->used++;
		}
	}
	return f->record[at];
}

static uint8 read(F *f, uint8 a, unsigned known)
{
	if (a >= 2U && a <= 7U) {
		L(Q02);
		if ((known & N2) || !f->latched) {
			take_set(f, f->now, f->set, known);
			f->latched = TRUE;
		}
		return (uint8)(a & 1U ? (uint16)f->set[a / 2U - 1U] >> 8 : f->set[a / 2U - 1U]);
	}
	switch (a) {
	case 0:
		L(Q01);
		return is_gyro(f) ? 0x0f : 0xfa;
	case 0x0a: {
		uint8 value = f->reg[a];
		if (!is_gyro(f)) {
			L(Q03);
			value = count(f) >= mark(f) ? 0x40 : 0;
		}
		if (!(known & N3)) {
			L(Q04);
			value = (value & 0x7fU) | (f->now / step_of(f) > f->seen / step_of(f) ? 0x80U : 0U);
			f->seen = f->now;
		}
		return value;
	}
	case 0x0e: {
		L(Q05);
		std_bool over = f->hi - f->lo + waiting(f) > capacity(f);
		uint8 all = (uint8)count(f);
		over = known & N4 ? over : f->lost;
		f->lost = FALSE;
		return all | (over ? 0x80U : 0U);
	}
	case POS:
		return port(f, known);
	default:
		L(Q06);
		return a == 8U && !is_gyro(f) ? 0xfa : f->reg[a];
	}
}

static void report(F *f)
{
	uint64 ns = 1000000000000U / rate(f);
	L(W07);
	if (!parameters[f->config].simple && ns != f->told) {
		f->told = ns;
		told_period(is_gyro(f) ? ATHRILL_DEVICE_SAMPLE_GYRO : ATHRILL_DEVICE_SAMPLE_ACCEL, ns);
	}
}

static void write(F *f, uint8 a, uint8 value, unsigned known)
{
	uint64 step = step_of(f);
	std_bool filters = a == 0x10U || a == 0x13U;
	L(W01);
	part_output('t', 0);
	if (a == 0x14U && value == 0xb6U) {
		L(W02);
		registers(f);
		return;
	}
	if (a == 0U || a == 0x0eU || a == POS) {
		L(W03);
		return;
	}
	if (filters && f->reg[a] != value) {
		keep_old(f, known);
	}
	f->reg[a] = value;
	if (filters) {
		if (step_of(f) != step && mode(f) != 0U) {
			L(W05);
			f->base = f->now;
			f->used = f->due = 0;
		}
		design(f);
	}
	if (a == 0x3eU || a == (is_gyro(f) ? 0x3dU : 0x30U)) {
		L(W06);
		empty(f);
	}
	if (mode(f) != 0U) {
		report(f);
	}
}

static uint8 byte(F *f, uint8 value, unsigned known)
{
	uint8 answer = 0;
	if (!f->started) {
		L(B02);
		f->started = TRUE;
		f->reading = value >> 7;
		f->address = value & 0x3fU;
		return 0;
	}
	if (f->reading) {
		L(B03);
		answer = read(f, f->address, known);
	} else {
		write(f, f->address, value, known);
	}
	L(B04);
	if (f->address != POS) {
		f->address = (f->address + 1U) & 0x3fU;
	}
	return answer;
}

static uint64 tick(F *f)
{
	const uint8 *r = f->reg;
	std_bool enabled = is_gyro(f) ? (r[0x15] & 0x40U) && (r[0x18] & 4U) && (r[0x1e] & 0x80U) : (r[0x17] & 0x40U) && (r[0x1a] & 2U);
	L(D01);
	part_output('p', 1);
	if (mode(f) == 0U || !enabled) {
		return UINT64_MAX;
	}
	L(D02);
	report(f);
	uint64 span = step_of(f) * (mark(f) == 0U ? 1U : mark(f));
	if (f->due == 0U) {
		f->due = (f->now / span + 1U) * span;
	}
	if (f->now >= f->due) {
		L(D03);
		part_output('p', 0);
		part_output('p', 1);
		f->due += span * (1U + (f->now - f->due) / span);
	}
	L(D04);
	return f->due - f->now;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = f->air.now = clock;
	switch (e->op) {
	case TICK: {
		uint64 interval = tick(f);
		part_output('d', 1);
		part_output('i', interval);
		return 0;
	}
	case SELECT:
		L(B01);
		f->started = f->latched = f->gone = FALSE;
		f->reg[POS] = 0;
		return 0;
	case BYTE:
		return byte(f, (uint8)e->a, known);
	case RESET:
		reset(f);
		part_output('p', 1);
		return 0;
	default:
		outside(&f->air, e);
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < sizeof(f->reg); i++) {
		part_x(to, "registers", f->reg[i]);
	}
	part_x(to, "started", f->started);
	part_x(to, "reading", f->reading);
	part_x(to, "address", f->address);
	part_x(to, "fifo_start", f->base);
	part_x(to, "fifo_read_frames", f->used);
	part_x(to, "reported_period_ns", f->told);
	part_x(to, "next_data_ready", f->due);
	part_x_bytes(to, "record", f->record, sizeof(f->record));
	part_x(to, "fifo_materialized_frames", f->hi);
	part_x(to, "fifo_materialized_read", f->lo);
	part_x_bytes(to, "fifo_materialized", f->store[0], (is_gyro(f) ? 100U : 32U) * FRAME);
	filter_x(&f->filter, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	PART_CHECK(part_value(saved, "fifo_materialized_read") <= part_value(saved, "fifo_materialized_frames") &&
		part_value(saved, "fifo_materialized_frames") <= (is_gyro(context) ? 100U : 32U), "C01");
	PART_CHECK(part_value(saved, "fifo_start") <= clock, "C02");
	PART_CHECK(part_value(saved, "address") < 64U && saved_of(saved, "registers", POS) < FRAME, "C03");
	PART_CHECK(saved_of(saved, "registers", 0) == (is_gyro(context) ? 0x0fU : 0xfaU), "C03");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return mode(f) != 0U && f->due > f->now ? f->due : PART_NO_CLOCK;
}

/* Mostly what a driver would do */
static PartEvent event(PartRandom *r, const void *context)
{
	static const struct { uint8 address; uint8 values[6]; } writes[] = {
		{0x3e, {0x80, 0x40, 0x80, 0xc0, 0, 0x80}}, {0x30, {0, 1, 2, 5, 31, 3}}, {0x3d, {0, 1, 2, 5, 60, 3}},
		{0x10, {0x0f, 0x0c, 0x0e, 0x1f, 3, 0x0b}}, {0x10, {0, 1, 2, 3, 4, 6}}, {0x13, {0, 0x80, 0, 0x80, 0, 0}},
		{0x0f, {3, 5, 8, 12, 0, 1}}, {0x0f, {1, 2, 4, 5, 6, 0}}, {0x17, {0x40, 0x40, 0x40, 0x40, 0x40, 0}},
		{0x1a, {2, 2, 2, 2, 2, 0}}, {0x15, {0x40, 0x40, 0x40, 0x40, 0x40, 0}}, {0x18, {4, 4, 4, 4, 4, 0}},
		{0x1e, {0x80, 0x80, 0x80, 0x80, 0x80, 0}}, {0x14, {0xb6, 0, 0, 0, 0, 0}}, {0x0a, {1, 2, 3, 0x80, 0x90, 0}}
	};
	static const uint8 reads[] = {0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x3f, 0x0e, 0x0e, 0x0a, 0x02, 0x02, 0x06, 0x0f, 0x00};
	static const uint32 keeps[] = {0, 3000, 20000, KNOWN_CLOCKS, KNOWN_CLOCKS};
	const F *f = context;
	switch (part_random(r, 100)) {
	case 0: case 1:
		return (PartEvent){AIR, part_random(r, AIR_KINDS), f->now};
	case 2:
		return (PartEvent){KEEP, PART_PICK(r, keeps), 0};
	case 3: {
		unsigned op = part_random(r, 8) ? BYTE : RESET;
		return (PartEvent){op, part_random(r, 256), 0};
	}
	case 4: case 5: case 6: case 7:
		return (PartEvent){TICK, 0, 0};
	default:
		break;
	}
	if (!f->started) {
		return (PartEvent){BYTE, part_random(r, 3) ? 0x80U | PART_PICK(r, reads) : PART_PICK(r, writes).address, 0};
	}
	if (f->reading) {
		return part_random(r, f->address == POS ? 30 : 6) ? (PartEvent){BYTE, 0, 0} : (PartEvent){SELECT, part_random(r, 2), 0};
	}
	unsigned from = part_random(r, PART_COUNT(writes));
	for (unsigned i = 0; i < PART_COUNT(writes); i++) {
		if (f->address == writes[(from + i) % PART_COUNT(writes)].address) {
			return (PartEvent){BYTE, PART_PICK(r, writes[(from + i) % PART_COUNT(writes)].values), 0};
		}
	}
	return (PartEvent){SELECT, part_random(r, 2), 0};
}

/* The table of the specification. The time is what passes before the step, in 1/8000 ms. */

#define SIX(a, b, c, d, e, g) V(a), V(b), V(c), V(d), V(e), V(g)
#define G1 SIX(0, 0x40, 0, 0, 0, 0)			/* 1 g along x */
#define TURNING SIX(0, 0, 0x2b, 0xfe, 0, 0)		/* -0.5 rad/s about y */
#define TELLS(address, value, outputs) {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, address, 0}, 0, ""}, {0, {BYTE, value, 0}, 0, outputs}
#define ON W(0x3e, 0x80)	/* 2 kHz: a frame each 4000 clocks */

static const PartStep f01a[] = {
	R(0), V(0xfa), TELLS(0, 0, "t0"), W(0x2f, 9), W(0x14, 0xb6), R(0), V(0xfa), R(0x0f), V(3), V(0x0f), R(0x2f), V(0), R(0x3e), V(0), V(0),
	{0, {RESET, 0, 0}, 0, "p1"}
};
static const PartStep f01g[] = {R(0), V(0x0f), W(0x0f, 5), W(0x14, 0xb6), R(0), V(0x0f), R(0x0f), V(0), V(0x80)};
static const PartStep f02a[] = {S(AIR_STILL, 0), PAUSE(4000), R(2), G1, V(0xfa), S(AIR_HARD, 0), R(2), SIX(0, 0x80, 0xf0, 0x7f, 0xf0, 0x7f)};
static const PartStep f02g[] = {S(AIR_STILL, 0), PAUSE(4000), R(2), TURNING, V(0), S(AIR_HARD, 0), R(2), SIX(0, 0x80, 0xff, 0x7f, 0xff, 0x7f)};
static const PartStep f03[] = {
	S(AIR_STILL, 0), TELLS(0x3e, 0x80, "t0 a500000"), PAUSE(4000), R(0x0e), V(1), R(0x3f), G1, R(0x0e), V(0), R(0x3f), V(0)
};
static const PartStep f04[] = {
	S(AIR_STILL, 0), ON, PAUSE(8000), TELLS(0x10, 0x0e, "t0 h4000 h8000 a1000000"), R(0x0e), V(2), R(0x3f), G1, G1, V(0), PAUSE(8000),
	R(0x0e), V(1), R(0x3f), G1
};
static const PartStep f05[] = {
	S(AIR_STILL, 0), ON, PAUSE(4000), R(0x3f), V(0), V(0x40), R(0x3f), G1, R(0x0e), V(0)
};
static const PartStep f06[] = {
	S(AIR_STEP, 8000), ON, PAUSE(124000), R(0x3f), V(0), PAUSE(4000), V(0), V(0), V(0), V(0), V(0), V(0), V(0x40), V(0), V(0x20), V(0), V(0),
	R(0x0e), V(30), PAUSE(4000), V(PART_ANY), R(0x0e), V(31), PAUSE(8000), R(0x0e), V(0x9f)
};
static const PartStep f07[] = {
	ON, PAUSE(128000), R(0x0a), V(0xc0), R(0x0e), V(0x9f), R(0x0e), V(0x1f), R(0x0a), V(0x40)
};
static const PartStep f08[] = {
	W(0x30, 2), W(0x17, 0x40), W(0x1a, 2), ON, T(1, "p1 d1 i7999"), T(7999, "p1 p0 p1 d1 i8000"), R(0x0a), V(0xc0), R(0x0a), V(0x40),
	W(0x30, 3), R(0x0a), V(0), T(16000, "p1 d1 i12000")
};
static const PartStep f09[] = {
	W(0x3d, 0), W(0x15, 0x40), W(0x18, 4), ON, T(1, "p1 d1 i18446744073709551615"), W(0x1e, 0x80), T(1, "p1 d1 i3998"),
	T(3998, "p1 p0 p1 d1 i4000")
};
static const PartStep f10a[] = {ON, TELLS(0x10, 0x0a, "t0 a16000000"), TELLS(0x13, 0x80, "t0 a500000"), W(0x13, 0), TELLS(0x10, 7, "t0 a64000000")};
static const PartStep f10g[] = {ON, TELLS(0x10, 0x83, "t0 g2500000"), TELLS(0x13, 0x80, "t0 g500000"), W(0x13, 0), TELLS(0x10, 5, "t0 g10000000")};
static const PartStep f11[] = {S(AIR_STILL, 0), PAUSE(4000), R(2), V(0), S(AIR_STEP, 1000000), V(0x40), V(0), R(2), V(0), V(0)};
static const PartStep f12[] = {
	ON, PAUSE(400000), R(0x0e), V(0xe3), W(0x3d, 1), R(0x0e), V(0), W(0x3e, 0x40), PAUSE(400000), R(0x0e), V(100), W(0x3e, 0), R(0x0e), V(0)
};
static const PartStep f13a[] = {
	S(AIR_STILL, 0), ON, PAUSE(4000), W(0x10, 0x0e), W(0x0f, 5), R(0x3f), V(0), V(0x40), ON, PAUSE(8000), R(0x3f), V(0), V(0x20), W(0x0f, 8),
	R(2), V(0), V(0x10), W(0x0f, 12), R(2), V(0), V(8), W(0x0f, 0), R(2), V(0), V(8)
};
static const PartStep f13g[] = {
	S(AIR_STILL, 0), W(0x0f, 1), R(4), V(0x55), V(0xfc), W(0x0f, 2), R(4), V(0xab), V(0xf8), W(0x0f, 4), R(4), V(0x55), V(0xf1), W(0x0f, 5),
	R(4), V(0xaa), V(0xe2)
};
static const PartStep f14[] = {
	S(AIR_LOUD, 0), W(0x10, 0x0a), ON, PAUSE(140000), R(0x3f), V(PART_ANY), V(PART_ANY), PAUSE(128000), V(PART_ANY), W(0x10, 0x0c),
	PAUSE(70000), R(0x3f), V(PART_ANY), V(PART_ANY), R(2), V(PART_ANY), PAUSE(33000), V(PART_ANY), V(PART_ANY)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", ACCEL, f01a), PART_SCRIPT("F01 gyro", GYRO, f01g), PART_SCRIPT("F02", ACCEL, f02a),
	PART_SCRIPT("F02 gyro", GYRO, f02g), PART_SCRIPT("F03", ACCEL, f03), PART_SCRIPT("F04", ACCEL, f04),
	PART_SCRIPT("F05", ACCEL, f05), PART_SCRIPT("F06", ACCEL, f06), PART_SCRIPT("F07", ACCEL, f07), PART_SCRIPT("F08", ACCEL, f08),
	PART_SCRIPT("F09", GYRO, f09), PART_SCRIPT("F10", ACCEL, f10a), PART_SCRIPT("F10 gyro", GYRO, f10g), PART_SCRIPT("F11", ACCEL, f11),
	PART_SCRIPT("F12", GYRO, f12), PART_SCRIPT("F13", ACCEL, f13a), PART_SCRIPT("F13 gyro", GYRO, f13g),
	PART_SCRIPT("F14", ACCEL_FILTERED, f14), PART_SCRIPT("F14 gyro", GYRO_FILTERED, f14), PART_SCRIPT("F14 simple", GYRO_SIMPLE, f14)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, last->op == BYTE && f->reading && f->address == POS && last->a != 0U)
AT(s02, last->op == BYTE && f->reg[POS] == 2)
AT(s03, last->op == BYTE && f->lo > 0 && f->lo < f->hi && f->reg[POS] == 1)
AT(s04, last->op == BYTE && f->reg[POS] == 2 && f->gone)
AT(s05, last->op == TICK && f->due > t)
AT(s06, last->op == BYTE && f->hi > 0 && f->lo == 0 && f->reg[0x0f] == 5 && !is_gyro(f))

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}};
static const PartKnown known[] = {{"N1", "#329"}, {"N2", "#329"}, {"N3", "#329"}, {"N4", "#329"}, {"N5", "#284"}};

static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "fifo_materialized_frames", MOST + 1, always}, {"C01", "fifo_materialized_read", MOST + 1, always},
	{"C02", "fifo_start", UINT64_MAX, always}, {"C03", "address", 64, always}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 0, 0, 0, 0, 100, 1000, 4000, 4000, 9000, 60000};
	const PartCheck check = {
		.name = "bmi055", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 5 * CONFIG_COUNT, .steps = 600
	};
	return part_check_main(&check, argc, argv);
}
