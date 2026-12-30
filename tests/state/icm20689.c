/* docs/design/state/icm20689.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "imu_formula.h"

#include <stdio.h>
#include <string.h>

static const AthrillDeviceModelOps *const model = &athrill_device_icm20689_model;

/* P */
static const struct { uint64 hz; std_bool ideal, turned, simple; } parameters[] = {
	{8000000, TRUE, FALSE, FALSE}, {8000000, FALSE, FALSE, FALSE}, {8000000, FALSE, TRUE, FALSE}, {8000000, FALSE, TRUE, TRUE}
};
enum { IDEAL, FILTERED, TURNED, SIMPLE, CONFIG_COUNT };

#include "imu_world.h"

/* F */

enum { N1 = FILTER_ROUNDS, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64 };
enum { STORE = 512 };

#define LINES(X) X(Z01) X(Z02) X(Z03) X(B01) X(B02) X(B03) X(B04) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) X(W02) \
	X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(L01) X(L02) X(L03) X(L04) X(L05) X(L06) X(L07) X(L08) X(G01) X(G02) X(G03) \
	X(G04) X(V01) X(V02) X(V03) X(D01) X(D02) X(D03) X(D04)
PART_LINES(LINES);

typedef struct { int16_t accel[3], heat, gyro[3]; } Set;

typedef struct {
	unsigned config;
	uint64 now;
	Air air;
	uint8 reg[128], address;
	std_bool started, reading;
	uint64 told_gyro, told_accel, due;
	uint64 base, used, taken;
	uint32 lo, hi;
	uint8 store[STORE], record[14];
	int16_t held[3];
	Filter accel, gyro;
	/* with N2, N3 and N7 corrected */
	Set set;
	std_bool latched, lost;
	uint64 seen;
} F;

static uint64 clocks(const F *f, uint64 mhz) { return parameters[f->config].hz * 1000U / mhz; }
static uint64 gyro_rate(const F *f)
{
	unsigned c = f->reg[0x1a] & 7U;
	return f->reg[0x1b] & 3U ? 32000000U : c == 0U || c == 7U ? 8000000U : 1000000U / (1U + f->reg[0x19]);
}
static uint64 accel_rate(const F *f) { return f->reg[0x1d] & 8U ? 4000000U : 1000000U / (1U + f->reg[0x19]); }

static uint32 size_of(const F *f)
{
	unsigned e = f->reg[0x23];
	return (e & 8U ? 6U : 0U) + 2U * ((e >> 7 & 1U) + (e >> 6 & 1U) + (e >> 5 & 1U) + (e >> 4 & 1U));
}
static std_bool awake(const F *f) { return (f->reg[0x6b] & 0x40U) == 0U; }
static std_bool on(const F *f) { return awake(f) && (f->reg[0x6a] & 0x40U) != 0U && size_of(f) != 0U; }

static void design(F *f)
{
	static const float32 slow_gyro[8] = {250, 176, 92, 41, 20, 10, 5, 3281};
	static const float32 slow_accel[8] = {218.1F, 218.1F, 99, 44.8F, 21.2F, 10.2F, 5.1F, 420};
	uint8 g = f->reg[0x1b] & 3U ? 0 : 2, a = f->reg[0x1d] & 8U ? 0 : 2;
	L(Z03);
	filter_design(&f->gyro, f->now, clocks(f, gyro_rate(f)), (float32)gyro_rate(f) / 1000.0F, 1, &g,
		&slow_gyro[f->reg[0x1a] & 7U]);
	filter_design(&f->accel, f->now, clocks(f, accel_rate(f)), (float32)accel_rate(f) / 1000.0F, 1, &a,
		&slow_accel[f->reg[0x1d] & 7U]);
}

static void empty(F *f)
{
	L(Z02);
	f->base = f->now;
	f->taken = f->used = 0;
	f->lo = f->hi = 0;
	f->lost = FALSE;
}

static void registers(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->reg[0x6b] = 0x40;
	f->reg[0x75] = 0x98;
	design(f);
	f->seen = f->now;
	memset(&f->set, 0, sizeof(f->set));
	f->latched = FALSE;
}

static void reset(F *f)
{
	registers(f);
	empty(f);
	f->base = 0;
	f->started = f->reading = FALSE;
	f->address = 0;
	f->due = 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->air = (Air){.keep = KNOWN_CLOCKS, .simple = parameters[config].simple};
	reset(f);
}

static int16_t word(float32 value) { return (int16_t)counts_of(value, -32768.0F, 32767.0F); }

static void take_set(F *f, uint64 t, Set *set, unsigned known)
{
	AthrillDeviceSensorSample s;
	float32 a[3], g[3];
	source_at(&f->air, t, &s);
	if (!parameters[f->config].ideal) {
		filter_read(&f->accel, &f->air, t, FALSE, s.acceleration, known);
		filter_read(&f->gyro, &f->air, t, TRUE, s.angular_velocity, known);
	}
	L(V01);
	turn(f->config, s.acceleration, a);
	turn(f->config, s.angular_velocity, g);
	L(V02);
	float32 per_g = (float32)(16384U >> (f->reg[0x1c] >> 3 & 3U)) / 9.80665F;
	float32 per_rad = (const float32[]){131.0F, 65.5F, 32.8F, 16.4F}[f->reg[0x1b] >> 3 & 3U] * 57.29577951F;
	for (unsigned i = 0; i < 3U; i++) {
		set->accel[i] = word(a[i] * per_g);
		set->gyro[i] = word(g[i] * per_rad);
	}
	L(V03);
	set->heat = word((s.temperature_c - 25.0F) * 326.8F);
}

/* The bytes that no one has read and that are not worked out yet */
static uint64 waiting(F *f)
{
	uint32 size = size_of(f);
	L(L01);
	if (on(f)) {
		f->taken = (f->now - f->base) / clocks(f, gyro_rate(f));
	}
	return f->taken * size > f->used ? f->taken * size - f->used : 0U;
}

static uint32 count(F *f)
{
	uint32 size = size_of(f), saved = f->hi - f->lo;
	if (size == 0U) {
		return 0;
	}
	uint64 all = saved + waiting(f), most = STORE / size * size;
	if (all > most) {
		L(L02);
		uint64 drop = all - most, old = drop < saved ? drop : saved;
		f->lo += (uint32)old;
		f->used += drop - old;
		f->lost = TRUE;
		all = most;
	}
	return (uint32)all;
}

static void put_word(uint8 *to, uint32 *at, int16_t value)
{
	to[(*at)++] = (uint8)((uint16)value >> 8);
	to[(*at)++] = (uint8)value;
}

static void pack(F *f, uint64 n, unsigned known)
{
	Set set;
	uint32 at = 0;
	unsigned e = f->reg[0x23];
	L(G01);
	take_set(f, f->base + (n + 1U) * clocks(f, gyro_rate(f)), &set, known);
	if (n % 2U == 0U || (!(known & N6) && gyro_rate(f) == accel_rate(f))) {
		L(G02);
		memcpy(f->held, set.accel, sizeof(f->held));
	}
	L(G03);
	for (unsigned i = 0; i < 3U && (e & 8U); i++) {
		put_word(f->record, &at, f->held[i]);
	}
	if (e & 0x80U) {
		put_word(f->record, &at, set.heat);
	}
	L(G04);
	for (unsigned i = 0; i < 3U; i++) {
		if (e & 0x40U >> i) {
			put_word(f->record, &at, set.gyro[i]);
		}
	}
}

/* The rate or a filter changes: what is in the FIFO is worked out before */
static void keep_old(F *f, unsigned known)
{
	uint32 size = size_of(f);
	if (!on(f)) {
		return;
	}
	L(L06);
	uint32 all = count(f);
	if (all == 0U && (known & N5)) {
		return;
	}
	uint32 saved = f->hi - f->lo;
	uint64 frames = waiting(f) / size, first = f->used / size;
	uint32 rest = (uint32)(f->used % size);
	if (saved > 0U) {
		memmove(f->store, &f->store[f->lo], saved);
	}
	if (rest > 0U && all > saved && !(known & N4)) {	/* the frame that is being read */
		L(L07);
		memcpy(&f->store[saved], &f->record[rest], size - rest);
		saved += size - rest;
		first++;
	}
	L(L08);
	for (uint64 i = 0; i < frames; i++) {
		pack(f, first + i, known);
		memcpy(&f->store[saved + i * size], f->record, size);
	}
	f->hi = all;
	f->lo = 0;
	f->base = f->now;
	f->taken = f->used = 0;
}

static uint8 port(F *f, unsigned known)
{
	L(L03);
	if (count(f) == 0U) {
		return 0;
	}
	if (f->lo < f->hi) {
		L(L04);
		return f->store[f->lo++];
	}
	L(L05);
	uint32 size = size_of(f), at = (uint32)(f->used % size);
	if (at == 0U) {
		pack(f, f->used / size, known);
	}
	f->used++;
	return f->record[at];
}

static uint8 read(F *f, uint8 a, unsigned known)
{
	if (a >= 0x3bU && a <= 0x48U) {
		L(Q02);
		if ((known & N2) || (!f->latched && awake(f))) {
			take_set(f, f->now, &f->set, known);
			f->latched = TRUE;
		}
		f->seen = f->now;
		int16_t value = a < 0x41U ? f->set.accel[(a - 0x3bU) / 2U] : a < 0x43U ? f->set.heat : f->set.gyro[(a - 0x43U) / 2U];
		return (uint8)(a & 1U ? (uint16)value >> 8 : (uint16)value);
	}
	switch (a) {
	case 0x3a: {
		L(Q03);
		uint64 step = clocks(f, gyro_rate(f));
		std_bool ready = known & N3 ? awake(f) : awake(f) && f->now / step > f->seen / step;
		if (!(known & N7)) {
			(void)count(f);
		}
		uint8 lost = f->lost && !(known & N7) ? 0x10 : 0;
		f->seen = f->now;
		f->lost = FALSE;
		return ready | lost;
	}
	case 0x72: {
		L(Q04);
		uint32 all = count(f);
		f->reg[0x73] = (uint8)all;
		return (uint8)(all >> 8);
	}
	case 0x74:
		L(Q05);
		return port(f, known);
	case 0x75:
		L(Q06);
		return 0x98;
	default:
		L(Q01);
		return f->reg[a];
	}
}

static void report(F *f)
{
	uint64 g = 1000000000000U / gyro_rate(f), a = 1000000000000U / accel_rate(f);
	L(W08);
	if (!parameters[f->config].simple && g != f->told_gyro) {
		f->told_gyro = g;
		told_period(ATHRILL_DEVICE_SAMPLE_GYRO, g);
	}
	if (!parameters[f->config].simple && a != f->told_accel) {
		f->told_accel = a;
		told_period(ATHRILL_DEVICE_SAMPLE_ACCEL, a);
	}
}

static void write(F *f, uint8 a, uint8 value, unsigned known)
{
	std_bool was_on = on(f), filters = a == 0x19U || a == 0x1aU || a == 0x1bU || a == 0x1dU;
	L(W01);
	part_output('t', 0);
	(void)count(f);
	if (a == 0x6bU && (value & 0x80U)) {
		L(W02);
		registers(f);
		empty(f);
		return;
	}
	if (a == 0x6aU) {
		L(W03);
		if (value & 4U) {
			empty(f);
		}
		value &= 0xfaU;
	}
	if (a == 0x68U) {
		L(W04);
		value = 0;
	}
	if (a == 0x3aU || (a >= 0x72U && a <= 0x75U)) {
		L(W05);
		return;
	}
	if (filters && f->reg[a] != value) {
		keep_old(f, known);
	}
	L(W06);
	f->reg[a] = value;
	if (filters) {
		design(f);
	}
	if (!was_on && on(f)) {
		L(W07);
		empty(f);
	}
	if (on(f) || (awake(f) && (f->reg[0x38] & 1U))) {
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
		f->address = value & 0x7fU;
		return 0;
	}
	if (f->reading) {
		L(B03);
		answer = read(f, f->address, known);
	} else {
		write(f, f->address, value, known);
	}
	L(B04);
	if (f->address != 0x74U) {
		f->address = (f->address + 1U) & 0x7fU;
	}
	return answer;
}

static uint64 tick(F *f)
{
	uint64 step = clocks(f, gyro_rate(f));
	std_bool idle = (f->reg[0x37] & 0x80U) != 0U;
	L(D01);
	if (!awake(f) || !(f->reg[0x38] & 1U)) {
		return UINT64_MAX;
	}
	L(D02);
	part_output('p', idle);
	if (f->due == 0U) {
		f->due = (f->now / step + 1U) * step;
	}
	if (f->now >= f->due) {
		L(D03);
		part_output('p', !idle);
		part_output('p', idle);
		f->due += step * (1U + (f->now - f->due) / step);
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
		f->started = f->latched = FALSE;
		return 0;
	case BYTE:
		return byte(f, (uint8)e->a, known);
	case RESET:
		reset(f);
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
	part_x(to, "fifo_read_bytes", f->used);
	part_x(to, "fifo_taken", f->taken);
	part_x(to, "reported_gyro_ns", f->told_gyro);
	part_x(to, "reported_accel_ns", f->told_accel);
	part_x(to, "next_sample", f->due);
	part_x_bytes(to, "record", f->record, sizeof(f->record));
	for (unsigned i = 0; i < 3U; i++) {
		part_x(to, "acceleration_held", (uint16)f->held[i]);
	}
	part_x(to, "fifo_materialized_bytes", f->hi);
	part_x(to, "fifo_materialized_read", f->lo);
	part_x_bytes(to, "fifo_materialized", f->store, sizeof(f->store));
	filter_x(&f->accel, to);
	filter_x(&f->gyro, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	PART_CHECK(part_value(saved, "fifo_materialized_read") <= part_value(saved, "fifo_materialized_bytes") &&
		part_value(saved, "fifo_materialized_bytes") <= STORE, "C01");
	PART_CHECK(part_value(saved, "fifo_start") <= clock, "C02");
	PART_CHECK(part_value(saved, "address") < 128U, "C03");
	PART_CHECK(saved_of(saved, "registers", 0x75) == 0x98U && saved_of(saved, "registers", 0x68) == 0U, "C03");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return awake(f) && (f->reg[0x38] & 1U) && f->due > f->now ? f->due : PART_NO_CLOCK;
}

/* Mostly what a driver would do */
static PartEvent event(PartRandom *r, const void *context)
{
	static const struct { uint8 address; uint8 values[6]; } writes[] = {
		{0x19, {0, 1, 4, 0, 1, 255}}, {0x1a, {0, 1, 3, 7, 1, 0}}, {0x1b, {0, 8, 0x18, 1, 0x10, 0}}, {0x1c, {0, 8, 0x10, 0x18, 0, 0}},
		{0x1d, {0, 8, 3, 7, 0, 8}}, {0x23, {0x78, 0xf8, 8, 0x80, 0x10, 0}}, {0x37, {0, 0x80, 0, 0x80, 0, 0}},
		{0x38, {0, 1, 1, 1, 1, 0}}, {0x68, {7, 7, 7, 7, 7, 7}}, {0x6a, {0x40, 0x44, 0x40, 0x45, 0, 4}},
		{0x6b, {0, 0, 0, 1, 0x40, 0x80}}, {0x74, {1, 2, 3, 4, 5, 6}}
	};
	static const uint8 reads[] = {0x74, 0x74, 0x74, 0x74, 0x74, 0x74, 0x72, 0x72, 0x3a, 0x3b, 0x3b, 0x41, 0x47, 0x6a, 0x75};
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
		return part_random(r, f->address == 0x74U ? 20 : 6) ? (PartEvent){BYTE, 0, 0} : (PartEvent){SELECT, part_random(r, 2), 0};
	}
	for (unsigned i = 0; i < PART_COUNT(writes); i++) {
		if (f->address == writes[i].address) {
			return (PartEvent){BYTE, PART_PICK(r, writes[i].values), 0};
		}
	}
	return (PartEvent){SELECT, part_random(r, 2), 0};
}

/* The table of the specification. The time is what passes before the step, in 1/8000 ms. */

#define BEGIN W(0x6b, 0), W(0x23, 8), W(0x6a, 0x40)	/* accelerometer only, 8 kHz: a frame of 6 bytes each 1000 clocks */
#define SIX(a, b, c, d, e, g) V(a), V(b), V(c), V(d), V(e), V(g)
#define G1 SIX(0x40, 0, 0, 0, 0, 0)
#define NOTHING SIX(0, 0, 0, 0, 0, 0)

static const PartStep f01[] = {
	R(0x75), V(0x98), {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x75, 0}, 0, ""}, {0, {BYTE, 0, 0}, 0, "t0"}, W(0x6b, 0x80),
	R(0x6b), V(0x40), R(0x75), V(0x98), W(0x68, 7), R(0x68), V(0), W(0x1c, 0x18), W(0x7f, 9), R(0x7f), V(9), V(0)
};
static const PartStep f02[] = {
	S(AIR_STILL, 0), BEGIN, PAUSE(1000), R(0x3b), G1, V(0), V(0), V(0), V(0), V(0xf1), V(0x57), V(0), V(0), W(0x6b, 0x40), S(AIR_STEP, 0),
	R(0x3b), V(0x40), V(0), V(0), V(0), V(0), V(0), V(0), V(0), W(0x6b, 0), W(0x1c, 8), R(0x3b), V(0x20), V(0), V(0x10), V(0),
	R(0x41), V(0xf9), V(0x9e)
};
static const PartStep f03[] = {
	S(AIR_STILL, 0), W(0x6b, 0), W(0x23, 0xf8), {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x6a, 0}, 0, ""},
	{0, {BYTE, 0x40, 0}, 0, "t0 g125000 a1000000"}, PAUSE(1000), R(0x72), V(0), V(14), R(0x74), G1, V(0), V(0), V(0), V(0),
	V(0xf1), V(0x57), V(0), V(0), V(0)
};
static const PartStep f04[] = {
	BEGIN, PAUSE(42000), R(0x72), V(0), PAUSE(1000), V(0xfc), R(0x72), V(1), V(2)
};
static const PartStep f05[] = {
	S(AIR_STILL, 0), BEGIN, PAUSE(1000), R(0x74), G1, W(0x1a, 1), PAUSE(7000), R(0x72), V(0), V(0), PAUSE(1000), R(0x72), V(0), V(6)
};
static const PartStep f06[] = {
	S(AIR_ODD, 0), BEGIN, W(0x1c, 8), PAUSE(1000), R(0x74), V(0x20), W(0x1a, 1), R(0x72), V(0), V(5), R(0x74), SIX(1, 0, 0, 0, 0, 0)
};
static const PartStep f07[] = {
	S(AIR_ODD, 0), BEGIN, W(0x1c, 8), PAUSE(2000), R(0x74), V(0x20), W(0x1a, 1), PAUSE(1), W(0x1a, 0), PAUSE(1000), R(0x74),
	V(1), V(0), V(0), V(0), V(0), V(0x20), V(1), V(0), V(0), V(0), V(0), V(0x20), V(1), V(0), V(0), V(0), V(0), V(0)
};
static const PartStep f08[] = {
	S(AIR_STEP, 16000), BEGIN, W(0x1a, 1), PAUSE(16000), R(0x74), NOTHING, SIX(0x40, 0, 0x20, 0, 0, 0), NOTHING
};
static const PartStep f09[] = {
	S(AIR_STEP, 2000), BEGIN, PAUSE(86000), R(0x3a), V(0x11), V(0x40), R(0x72), V(1), V(0xfe), R(0x74), NOTHING,
	SIX(0x40, 0, 0x20, 0, 0, 0), R(0x3a), V(0)
};
static const PartStep f10[] = {
	T(0, "d1 i18446744073709551615"), BEGIN, W(0x38, 1), T(5, "p0 d1 i995"), T(2995, "p0 p1 p0 d1 i1000"), W(0x37, 0x80),
	T(1000, "p1 p0 p1 d1 i1000"), W(0x6b, 0x40), T(1000, "d1 i18446744073709551615"), W(0x6b, 0), T(500, "p1 p0 p1 d1 i500")
};
static const PartStep f11[] = {
	S(AIR_STILL, 0), BEGIN, PAUSE(2000), W(0x6a, 0), PAUSE(3000), R(0x72), V(0), V(12), R(0x74), G1, R(0x72), V(0), V(6),
	W(0x23, 0), R(0x72), V(0), V(0), W(0x23, 8), R(0x72), V(0), V(6), W(0x6a, 0x44), R(0x72), V(0), V(0), R(0x6a), V(0x40)
};
static const PartStep f12[] = {
	S(AIR_STILL, 0), BEGIN, PAUSE(1000), R(0x3a), V(1), R(0x3a), V(0), PAUSE(1000), R(0x3b), V(0x40), S(AIR_ODD, 0), V(0),
	R(0x3a), V(0), R(0x3b), V(0x40), V(2)
};
static const PartStep f13[] = {
	S(AIR_STEP, 2000), BEGIN, PAUSE(2000), {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x1a, 0}, 0, ""},
	{0, {BYTE, 1, 0}, 0, "t0 h1000 h2000 g1000000"}, PAUSE(8000), W(0x1d, 1), R(0x74), NOTHING, NOTHING,
	SIX(0x40, 0, 0x20, 0, 0, 0), NOTHING
};
static const PartStep f14[] = {
	S(AIR_LOUD, 0), BEGIN, W(0x23, 0xf8), PAUSE(3000), R(0x74), V(PART_ANY), V(PART_ANY), PAUSE(100000), V(PART_ANY),
	W(0x1a, 2), W(0x1d, 2), PAUSE(50000), R(0x74), V(PART_ANY), V(PART_ANY), R(0x3b), V(PART_ANY), PAUSE(5000), V(PART_ANY),
	V(PART_ANY)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", IDEAL, f01), PART_SCRIPT("F02", IDEAL, f02), PART_SCRIPT("F03", IDEAL, f03),
	PART_SCRIPT("F04", IDEAL, f04), PART_SCRIPT("F05", IDEAL, f05), PART_SCRIPT("F06", IDEAL, f06),
	PART_SCRIPT("F07", IDEAL, f07), PART_SCRIPT("F08", IDEAL, f08), PART_SCRIPT("F09", IDEAL, f09),
	PART_SCRIPT("F10", IDEAL, f10), PART_SCRIPT("F11", IDEAL, f11), PART_SCRIPT("F12", IDEAL, f12),
	PART_SCRIPT("F13", IDEAL, f13), PART_SCRIPT("F14", FILTERED, f14), PART_SCRIPT("F14 turned", TURNED, f14),
	PART_SCRIPT("F14 simple", SIMPLE, f14)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, last->op == BYTE && f->reading && f->address == 0x73)
AT(s02, last->op == BYTE && !on(f) && f->taken > 0 && f->reg[0x23] == 0)
AT(s03, last->op == BYTE && f->address == 0x74 && f->used % 6 == 1 && size_of(f) == 6)
AT(s04, last->op == BYTE && f->address == 0x74 && f->lo > 0 && f->lo < f->hi)
AT(s05, last->op == TICK && f->due > t && f->due - t < 1000)
AT(s06, last->op == BYTE && f->reg[0x1a] == 1 && f->used == 6 && on(f))

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}};
static const PartKnown known[] = {
	{"N1", "#329"}, {"N2", "#329"}, {"N3", "#329"}, {"N4", "#284"}, {"N5", "#284"}, {"N6", "#329"}, {"N7", "#329"}
};

static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "fifo_materialized_bytes", STORE + 1, always}, {"C01", "fifo_materialized_read", STORE + 1, always},
	{"C02", "fifo_start", UINT64_MAX, always}, {"C03", "address", 128, always}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 0, 0, 0, 100, 1000, 1000, 2500, 8000, 60000};
	const PartCheck check = {
		.name = "icm20689", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 5 * CONFIG_COUNT, .steps = 600
	};
	return part_check_main(&check, argc, argv);
}
