/* docs/design/state/icm42688p.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "imu_formula.h"

#include <stdio.h>
#include <string.h>

/* P */
static const struct { uint64 hz; std_bool ideal, turned, simple, iim; } parameters[] = {
	{8000000, TRUE, FALSE, FALSE, FALSE}, {8000000, FALSE, FALSE, FALSE, FALSE}, {8000000, FALSE, TRUE, FALSE, TRUE},
	{8000000, FALSE, TRUE, TRUE, FALSE}
};
enum { IDEAL, FILTERED, IIM, SIMPLE, CONFIG_COUNT };

#define MODEL(config) (parameters[config].iim ? &athrill_device_iim42652_model : &athrill_device_icm42688p_model)
#include "imu_world.h"

/* F */

enum { N1 = FILTER_ROUNDS, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128, N9 = 256, N10 = 512, N11 = 1024 };
enum { STORE = 2048 };

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(B01) X(B02) X(B03) X(B04) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) \
	X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(L01) X(L02) X(L03) X(L04) X(L05) X(L06) X(L07) X(L08) X(G01) \
	X(G02) X(G03) X(G04) X(V01) X(V02) X(V03) X(D01) X(D02) X(D03) X(D04)
PART_LINES(LINES);

/* bandwidth, AAF_DELTSQR and AAF_BITSHIFT for AAF_DELT 1 to 63 */
static const uint16 aaf[63][3] = {
	{42, 1, 15}, {84, 4, 13}, {126, 9, 12}, {170, 16, 11}, {213, 25, 10}, {258, 36, 10}, {303, 49, 9}, {348, 64, 9},
	{394, 81, 9}, {441, 100, 8}, {488, 122, 8}, {536, 144, 8}, {585, 170, 8}, {634, 196, 7}, {684, 224, 7}, {734, 256, 7},
	{785, 288, 7}, {837, 324, 7}, {890, 360, 6}, {943, 400, 6}, {997, 440, 6}, {1051, 488, 6}, {1107, 528, 6}, {1163, 576, 6},
	{1220, 624, 6}, {1277, 680, 6}, {1336, 736, 5}, {1395, 784, 5}, {1454, 848, 5}, {1515, 896, 5}, {1577, 960, 5},
	{1639, 1024, 5}, {1702, 1088, 5}, {1766, 1152, 5}, {1830, 1232, 5}, {1896, 1296, 5}, {1962, 1376, 4}, {2029, 1440, 4},
	{2097, 1536, 4}, {2166, 1600, 4}, {2235, 1696, 4}, {2306, 1760, 4}, {2377, 1856, 4}, {2449, 1952, 4}, {2522, 2016, 4},
	{2596, 2112, 4}, {2671, 2208, 4}, {2746, 2304, 4}, {2823, 2400, 4}, {2900, 2496, 4}, {2978, 2592, 4}, {3057, 2720, 4},
	{3137, 2816, 3}, {3217, 2944, 3}, {3299, 3008, 3}, {3381, 3136, 3}, {3464, 3264, 3}, {3548, 3392, 3}, {3633, 3456, 3},
	{3718, 3584, 3}, {3805, 3712, 3}, {3892, 3840, 3}, {3979, 3968, 3}
};

typedef struct { int32_t accel[3], gyro[3], heat; } Set;

typedef struct {
	unsigned config;
	uint64 now;
	Air air;
	uint8 reg[5][128], bank, address;
	std_bool started, reading;
	uint64 told_gyro, told_accel, due, step;
	uint64 base, used;
	uint32 lo, hi;
	uint8 store[STORE], record[20];
	Filter accel, gyro;
	/* with N2, N3, N6 and N8 corrected */
	Set set;
	std_bool latched, lost, told_full, fresh;
	uint64 seen;
} F;

/* 1/1000 Hz of a rate code. The slowest one is half a unit more */
static uint64 rate(const F *f, std_bool gyro)
{
	static const uint32 rates[16] = {
		0, 32000000, 16000000, 8000000, 4000000, 2000000, 1000000, 200000, 100000, 50000, 25000, 12500, 6250, 3125, 1562, 500000
	};
	unsigned c = f->reg[0][gyro ? 0x4f : 0x50] & 15U;
	return gyro && c >= 12U && c <= 14U ? 0 : rates[c];
}
static std_bool slowest(const F *f, std_bool gyro, unsigned known) { return rate(f, gyro) == 1562U && !(known & N5); }
static uint64 ns_of(const F *f, std_bool gyro, unsigned known)
{
	uint64 r = rate(f, gyro);
	return slowest(f, gyro, known) ? 640000000U : r == 0U ? 0U : 1000000000000U / r;
}
static uint64 clocks_of(const F *f, std_bool gyro, unsigned known)
{
	uint64 r = rate(f, gyro), hz = parameters[f->config].hz;
	return slowest(f, gyro, known) ? hz * 64U / 100U : r == 0U ? 0U : hz * 1000U / r;
}

static uint32 size_of(const F *f) { return f->reg[0][0x5f] & 0x10U ? 20U : 16U; }
static std_bool awake(const F *f) { return (f->reg[0][0x4e] & 15U) != 0U; }
static std_bool on(const F *f) { return awake(f) && (f->reg[0][0x5f] & 3U) == 3U; }

static void aaf_stage(const uint8 *tuple, unsigned delta, std_bool off, uint8 *order, float32 *cutoff)
{
	L(W07);
	*order = 0;
	*cutoff = 0;
	if (delta > 0U && aaf[delta - 1U][1] == tuple[0] + 256U * (tuple[1] & 15U) && aaf[delta - 1U][2] == tuple[1] >> 4) {
		*cutoff = aaf[delta - 1U][0];
		*order = off ? 0 : 2;
	}
}

static void ui_stage(unsigned code, unsigned order_code, float32 hz, uint8 *order, float32 *cutoff)
{
	static const uint8 part[8] = {2, 4, 5, 8, 10, 16, 20, 40};
	*order = code > 7U || order_code == 3U ? 0 : (uint8)(order_code + 1U);
	*cutoff = code > 7U ? 0 : (code == 0U || hz > 400.0F ? hz : 400.0F) / part[code];
}

static void design(F *f, unsigned known)
{
	uint8 order[2];
	float32 cutoff[2], hz = (float32)rate(f, TRUE) / 1000.0F;
	const uint8 *r = f->reg[0];
	aaf_stage(&f->reg[1][0x0d], f->reg[1][0x0c] & 63U, (f->reg[1][0x0b] & 2U) != 0U, &order[0], &cutoff[0]);
	ui_stage(r[0x52] & 15U, r[0x51] >> 2 & 3U, hz, &order[1], &cutoff[1]);
	filter_design(&f->gyro, f->now, clocks_of(f, TRUE, known), hz, 2, order, cutoff);
	hz = slowest(f, FALSE, known) ? 1.5625F : (float32)rate(f, FALSE) / 1000.0F;
	aaf_stage(&f->reg[2][0x04], f->reg[2][0x03] >> 1 & 63U, (f->reg[2][0x03] & 1U) != 0U, &order[0], &cutoff[0]);
	ui_stage(r[0x52] >> 4, r[0x53] >> 3 & 3U, hz, &order[1], &cutoff[1]);
	filter_design(&f->accel, f->now, clocks_of(f, FALSE, known), hz, 2, order, cutoff);
}

static void empty(F *f)
{
	L(Z04);
	f->base = f->now;
	f->used = f->due = 0;
	f->lo = f->hi = 0;
	f->lost = FALSE;
}

static void new_step(F *f, unsigned known)
{
	uint64 step = clocks_of(f, TRUE, known);
	if ((step == 0U && (known & N5)) || step == f->step) {
		return;
	}
	L(W08);
	if (on(f)) {
		f->base = f->now;
		f->used = f->due = 0;
	}
	f->step = step;
}

static void registers(F *f, unsigned known)
{
	static const uint8 fixed[][3] = {
		{0, 0x4f, 0x06}, {0, 0x50, 0x06}, {0, 0x51, 0x16}, {0, 0x52, 0x11}, {0, 0x53, 0x0d}, {0, 0x2d, 0x10}, {1, 0x0b, 0xa0},
		{1, 0x0c, 0x0d}, {1, 0x0d, 0xaa}, {1, 0x0e, 0x80}, {2, 0x03, 0x30}, {2, 0x04, 0x40}, {2, 0x05, 0x62}
	};
	std_bool iim = parameters[f->config].iim;
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->bank = 0;
	f->reg[0][0x75] = iim ? 0x6f : 0x47;
	f->reg[0][0x4c] = iim || !(known & N7) ? 0x30 : 0;
	L(Z02);
	for (unsigned i = 0; i < PART_COUNT(fixed); i++) {
		f->reg[fixed[i][0]][fixed[i][1]] = fixed[i][2];
	}
	new_step(f, known);
	design(f, known);
	empty(f);
	f->seen = f->now;
	memset(&f->set, 0, sizeof(f->set));
	f->latched = f->told_full = FALSE;
}

static void reset(F *f, unsigned known)
{
	L(Z03);
	registers(f, known);
	f->started = f->reading = FALSE;
	f->address = 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->air = (Air){.keep = KNOWN_CLOCKS, .simple = parameters[config].simple};
	f->step = parameters[config].hz / 1000U;
	reset(f, 0xffffU);
	f->fresh = TRUE;
}

static void take_set(F *f, uint64 t, std_bool wide, std_bool fifo, Set *set, unsigned known)
{
	static const float32 per_dps[8] = {16.4F, 32.8F, 65.5F, 131.0F, 262.0F, 524.3F, 1048.6F, 2097.2F};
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
	unsigned full = f->reg[0][0x50] >> 5;
	float32 per_g = (wide ? 8192.0F : full < 4U ? (float32)(2048U << full) : 2048.0F) / 9.80665F;
	float32 per_rad = (wide ? 131.0F : per_dps[f->reg[0][0x4f] >> 5]) * 57.29577951F;
	float32 most_a = wide ? 131071.0F : 32767.0F, most_g = wide ? 262143.0F : 32767.0F;
	/* the lowest numbers mark what is not valid, unless bit 7 of 4C says otherwise */
	std_bool all = (f->reg[0][0x4c] & 0x80U) != 0U;
	float32 least_a = known & N10 ? -most_a : all ? -most_a - 1.0F : wide ? -131064.0F : -32766.0F;
	float32 least_g = known & N10 ? -most_g : all ? -most_g - 1.0F : wide ? -262128.0F : -32766.0F;
	for (unsigned i = 0; i < 3U; i++) {
		set->accel[i] = counts_of(a[i] * per_g, least_a, most_a);
		set->gyro[i] = counts_of(g[i] * per_rad, least_g, most_g);
	}
	L(V03);
	if (known & N11) {
		set->heat = counts_of((s.temperature_c - 25.0F) * (wide ? 132.48F : 2.0F), -32768.0F, 32767.0F);
	} else if (wide || !fifo) {
		set->heat = counts_of((s.temperature_c - 25.0F) * 132.48F, -32768.0F, 32767.0F);
	} else {
		set->heat = counts_of((s.temperature_c - 25.0F) * 2.07F, -128.0F, 127.0F);
	}
}

/* The bytes that no one has read and that are not worked out yet */
static uint64 waiting(const F *f)
{
	uint64 made = on(f) && f->step > 0U ? (f->now - f->base) / f->step * size_of(f) : 0U;
	return made > f->used ? made - f->used : 0U;
}

static uint32 count(F *f)
{
	uint32 size = size_of(f), saved = f->hi - f->lo;
	L(L01);
	if (!on(f)) {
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

static void put_word(uint8 *to, int32_t value, std_bool big)
{
	to[big ? 0 : 1] = (uint8)((uint32)value >> 8);
	to[big ? 1 : 0] = (uint8)value;
}

static void pack(F *f, uint64 n, unsigned known)
{
	std_bool wide = size_of(f) == 20U, big = (f->reg[0][0x4c] & 0x10U) != 0U;
	Set set;
	uint64 ns = ns_of(f, TRUE, known);
	uint8 *r = f->record;
	L(G01);
	take_set(f, f->base + (n + 1U) * f->step, wide, TRUE, &set, known);
	if (!wide) {
		L(G02);
		r[0] = 0x68;
		for (unsigned i = 0; i < 3U; i++) {
			put_word(&r[1U + 2U * i], set.accel[i], big);
			put_word(&r[7U + 2U * i], set.gyro[i], big);
		}
		r[13] = (uint8)set.heat;
		put_word(&r[14], (int32_t)(ns / 1000U), big);
		return;
	}
	L(G03);
	r[0] = 0x78;
	for (unsigned i = 0; i < 3U; i++) {
		int32_t a = set.accel[i] * 4, g = set.gyro[i] * 2;
		put_word(&r[1U + 2U * i], a >> 4, TRUE);
		put_word(&r[7U + 2U * i], g >> 4, TRUE);
		r[17U + i] = (uint8)((uint32)(a & 15) << 4 | (uint32)(g & 15));
	}
	L(G04);
	put_word(&r[13], set.heat, TRUE);
	put_word(&r[15], (int32_t)((ns * 7U + 62500U) / 125000U), TRUE);
}

/* The rate or a filter changes: what is in the FIFO is worked out before */
static void keep_old(F *f, unsigned known)
{
	uint32 size = size_of(f), all = count(f);
	if (all == 0U) {
		return;
	}
	L(L06);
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
	f->used = f->due = 0;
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

/* The bytes at which the FIFO is full enough for an interrupt, or 0 */
static uint32 mark(const F *f, unsigned known)
{
	uint32 n = f->reg[0][0x60] + 256U * (f->reg[0][0x61] & 15U);
	return (f->reg[0][0x4c] & 0x40U) && !(known & N9) ? n * size_of(f) : n;
}

static uint8 status(F *f, unsigned known)
{
	uint8 *held = &f->reg[0][0x2d], value = *held;
	uint32 enough = mark(f, known), all = enough > 0U || !(known & N6) ? count(f) : 0;
	L(Q03);
	if (enough > 0U && all >= enough && ((known & N8) || !f->told_full)) {
		value |= 4;
		f->told_full = TRUE;
	}
	if (!(known & N3) && awake(f) && f->step > 0U && f->now / f->step > f->seen / f->step) {
		value |= 8;
	}
	if (!(known & N6) && f->lost) {
		value |= 2;
	}
	f->seen = f->now;
	f->lost = FALSE;
	if (!(known & N8)) {
		*held = 0;
	}
	return value;
}

static uint8 read(F *f, uint8 a, unsigned known)
{
	uint8 *r = f->reg[0];
	if (a == 0x76U || f->bank != 0U) {
		L(Q01);
		return a == 0x76U ? f->bank : f->reg[f->bank][a];
	}
	if (a >= 0x1dU && a <= 0x2aU) {
		L(Q02);
		if ((known & N2) || (!f->latched && awake(f))) {
			take_set(f, f->now, FALSE, FALSE, &f->set, known);
			f->latched = TRUE;
		}
		int32_t value = a < 0x1fU ? f->set.heat : a < 0x25U ? f->set.accel[(a - 0x1fU) / 2U] : f->set.gyro[(a - 0x25U) / 2U];
		uint8 word[2];
		put_word(word, value, (r[0x4c] & 0x10U) != 0U);
		return word[a & 1U ? 0 : 1];
	}
	switch (a) {
	case 0x2d:
		return status(f, known);
	case 0x2e: {
		L(Q04);
		uint32 all = count(f);
		put_word(&r[0x2e], (int32_t)(r[0x4c] & 0x40U ? all / size_of(f) : all), (r[0x4c] & 0x20U) != 0U);
		return r[0x2e];
	}
	case 0x30:
		L(Q05);
		return port(f, known);
	default:
		L(Q06);
		return r[a];
	}
}

static void report(F *f, unsigned known)
{
	uint64 g = ns_of(f, TRUE, known), a = ns_of(f, FALSE, known);
	L(W09);
	if (!parameters[f->config].simple && g != f->told_gyro) {
		f->told_gyro = g;
		told_period(ATHRILL_DEVICE_SAMPLE_GYRO, g);
	}
	if (!parameters[f->config].simple && a != f->told_accel) {
		f->told_accel = a;
		told_period(ATHRILL_DEVICE_SAMPLE_ACCEL, a);
	}
}

/* The registers that a filter depends on */
static std_bool filters(unsigned bank, uint8 a)
{
	return bank == 0U ? a >= 0x4fU && a <= 0x53U : bank == 1U ? a >= 0x0bU && a <= 0x0eU : bank == 2U && a >= 3U && a <= 5U;
}

static void write(F *f, uint8 a, uint8 value, unsigned known)
{
	std_bool was_on = on(f);
	if (a == 0x76U) {
		L(W01);
		f->bank = (value & 7U) > 4U ? 0 : value & 7U;
		return;
	}
	if (f->bank == 0U && a == 0x11U && (value & 1U)) {
		L(W02);
		registers(f, known);
		return;
	}
	if (f->bank == 0U && a == 0x4bU) {
		L(W03);
		if (value & 2U) {
			empty(f);
		}
		value = 0;
	}
	if (f->bank == 0U && ((a >= 0x2dU && a <= 0x30U) || a == 0x75U)) {
		L(W04);
		return;
	}
	L(W05);
	if (filters(f->bank, a) && f->reg[f->bank][a] != value) {
		keep_old(f, known);
	}
	f->reg[f->bank][a] = value;
	if (f->bank == 0U && a == 0x4fU) {
		new_step(f, known);
	}
	if (filters(f->bank, a)) {
		design(f, known);
	}
	if (f->bank == 0U && a != 0x4bU) {
		L(W06);
		if (!was_on && on(f)) {
			empty(f);
		}
		if (on(f)) {
			report(f, known);
		}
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
	if (f->address != 0x30U) {
		f->address = (f->address + 1U) & 0x7fU;
	}
	if (!(known & N8) && count(f) < mark(f, known)) {
		f->told_full = FALSE;
	}
	return answer;
}

static uint64 tick(F *f, unsigned known)
{
	std_bool idle = (f->reg[0][0x14] & 1U) == 0U;
	uint32 size = size_of(f), enough = mark(f, known);
	L(D01);
	part_output('p', idle);
	if (!on(f) || !(f->reg[0][0x65] & 4U) || f->step == 0U) {
		return UINT64_MAX;
	}
	L(D02);
	report(f, known);
	uint64 span = f->step * (enough == 0U ? 1U : (enough + size - 1U) / size);
	if (f->due == 0U) {
		f->due = (f->now / span + 1U) * span;
	}
	if (f->now >= f->due) {
		L(D03);
		part_output('p', !idle);
		part_output('p', idle);
		f->due += span * (1U + (f->now - f->due) / span);
	}
	L(D04);
	return f->due - f->now;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = f->air.now = clock;
	if (f->fresh && !(known & N7)) {	/* start() does not know of N7 */
		f->reg[0][0x4c] = 0x30;
	}
	f->fresh = FALSE;
	switch (e->op) {
	case TICK: {
		uint64 interval = tick(f, known);
		part_output('d', 0);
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
		reset(f, known);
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
	for (unsigned i = 0; i < 5U * 128U; i++) {
		part_x(to, "regs", f->reg[i / 128U][i % 128U]);
	}
	part_x(to, "bank", f->bank);
	part_x(to, "started", f->started);
	part_x(to, "reading", f->reading);
	part_x(to, "address", f->address);
	part_x(to, "fifo_start", f->base);
	part_x(to, "fifo_read_bytes", f->used);
	part_x(to, "reported_gyro_ns", f->told_gyro);
	part_x(to, "reported_accel_ns", f->told_accel);
	part_x(to, "next_data_ready", f->due);
	part_x_bytes(to, "record", f->record, sizeof(f->record));
	part_x(to, "fifo_materialized_bytes", f->hi);
	part_x(to, "fifo_materialized_read", f->lo);
	part_x_bytes(to, "fifo_materialized", f->store, sizeof(f->store));
	if (f->gyro.step == 0U) {
		part_x(to, "clocks_per_sample", f->step);
	}
	filter_x(&f->accel, to);
	filter_x(&f->gyro, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	PART_CHECK(part_value(saved, "fifo_materialized_read") <= part_value(saved, "fifo_materialized_bytes") &&
		part_value(saved, "fifo_materialized_bytes") <= STORE, "C01");
	PART_CHECK(part_value(saved, "fifo_start") <= clock, "C02");
	PART_CHECK(part_value(saved, "address") < 128U && part_value(saved, "bank") <= 4U, "C03");
	PART_CHECK(saved_of(saved, "regs", 0x4b) == 0U, "C03");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return on(f) && (f->reg[0][0x65] & 4U) && f->due > f->now ? f->due : PART_NO_CLOCK;
}

/* Mostly what a driver would do */
static PartEvent event(PartRandom *r, const void *context)
{
	static const struct { uint8 address; uint8 values[6]; } writes[] = {
		{0x4e, {15, 15, 15, 15, 0, 3}}, {0x5f, {3, 0x13, 3, 0x13, 0, 1}}, {0x4f, {3, 6, 5, 0x26, 0xe4, 0}}, {0x4f, {6, 12, 15, 1, 0x43, 0x63}},
		{0x50, {3, 6, 5, 0x26, 0x44, 0}}, {0x50, {6, 12, 14, 1, 0x63, 0x87}}, {0x51, {0x16, 0x12, 0x1a, 0x1e, 0x16, 0}},
		{0x52, {0x11, 0, 0x74, 0x3f, 0x25, 0x86}}, {0x53, {0x0d, 5, 0x15, 0x1d, 0x0d, 0}}, {0x4c, {0, 0x10, 0x20, 0x30, 0x70, 0xb0}},
		{0x60, {16, 20, 64, 1, 3, 200}}, {0x61, {0, 0, 0, 0, 0x10, 3}}, {0x65, {4, 4, 4, 4, 0, 8}}, {0x4b, {2, 2, 2, 0, 1, 2}},
		{0x11, {1, 0, 0, 0, 1, 0}}, {0x14, {0, 1, 0, 1, 0, 1}}, {0x76, {1, 2, 1, 2, 3, 7}}, {0x30, {1, 2, 3, 4, 5, 6}}
	};
	static const uint8 reads[] = {
		0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x2e, 0x2e, 0x2d, 0x2d, 0x1d, 0x1f, 0x1f, 0x25, 0x4b, 0x75, 0x76
	};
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
		if (f->bank != 0U && part_random(r, 3)) {
			return (PartEvent){BYTE, f->bank == 1U && part_random(r, 2) ? 0x0c : f->bank == 2U && part_random(r, 2) ? 3 : 0x76, 0};
		}
		return (PartEvent){BYTE, part_random(r, 3) ? 0x80U | PART_PICK(r, reads) : PART_PICK(r, writes).address, 0};
	}
	if (f->reading) {
		return part_random(r, f->address == 0x30U ? 30 : 6) ? (PartEvent){BYTE, 0, 0} : (PartEvent){SELECT, part_random(r, 2), 0};
	}
	if (f->address == 0x76U && f->bank != 0U && part_random(r, 4)) {
		return (PartEvent){BYTE, 0, 0};
	}
	if (f->bank == 1U || f->bank == 2U) {	/* a row of the table, sometimes with a mistake */
		uint8 first = f->bank == 1U ? 0x0c : 3, i = (uint8)(f->address - first);
		unsigned delta = f->bank == 1U ? f->reg[1][0x0c] & 63U : f->reg[2][3] >> 1 & 63U;
		const uint16 *row = aaf[delta == 0U ? 0U : delta - 1U];
		uint32 wrong = part_random(r, 10) == 0U;
		if (i == 0U) {
			delta = part_random(r, 64);
			return (PartEvent){BYTE, f->bank == 1U ? delta : delta << 1 | wrong, 0};
		}
		if (i < 3U) {
			return (PartEvent){BYTE, (i == 1U ? row[1] & 0xffU : row[1] >> 8 | (uint32)row[2] << 4) ^ wrong, 0};
		}
		return (PartEvent){SELECT, part_random(r, 2), 0};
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

#define ON W(0x4e, 15), W(0x5f, 3)	/* both sensors, 1 kHz: a frame of 16 bytes each 8000 clocks */
#define SIX(a, b, c, d, e, g) V(a), V(b), V(c), V(d), V(e), V(g)
#define ZEROS SIX(0, 0, 0, 0, 0, 0)
#define TURNING SIX(0, 0, 0xfe, 0x2a, 0, 0)	/* -0.5 rad/s about y */

static const PartStep f01[] = {
	R(0x75), V(0x47), R(0x4c), V(0x30), W(0x76, 2), R(0x03), V(0x30), V(0x40), V(0x62), R(0x76), V(2), W(0x30, 5), R(0x30), V(5), V(5),
	W(0x76, 7), R(0x76), V(0), W(0x76, 1), R(0x0b), V(0xa0), V(0x0d), V(0xaa), V(0x80), W(0x76, 0), W(0x4f, 3), W(0x75, 0),
	W(0x11, 1), R(0x4f), V(6), V(6), V(0x16), V(0x11), V(0x0d), W(0x4b, 9), R(0x4b), V(0), R(0x75), V(0x47), R(0x7f), V(0), V(0),
	{0, {RESET, 0, 0}, 0, "p1"}
};
static const PartStep f02[] = {
	S(AIR_STILL, 0), W(0x4e, 15), {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x5f, 0}, 0, ""}, {0, {BYTE, 3, 0}, 0, "g1000000 a1000000"},
	PAUSE(8000), R(0x2e), V(0), V(16), R(0x30), V(0x68), SIX(8, 0, 0, 0, 0, 0), TURNING, V(0), V(3), V(0xe8), V(0)
};
static const PartStep f03[] = {
	S(AIR_STILL, 0), W(0x4e, 15), W(0x5f, 0x13), W(0x4f, 0x26), W(0x50, 0x66), PAUSE(8000), R(0x30), V(0x78), SIX(8, 0, 0, 0, 0, 0),
	TURNING, V(0), V(0), V(0), V(0x38), V(0), V(0x0e), V(0), V(0)
};
static const PartStep f04[] = {
	ON, {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x50, 0}, 0, ""}, {0, {BYTE, 0x0e, 0}, 0, "a640000000"}, {0, {SELECT, 1, 0}, 0, ""},
	{0, {BYTE, 0x4f, 0}, 0, ""}, {0, {BYTE, 0, 0}, 0, "g0"}, PAUSE(16000), R(0x2e), V(0), V(0), W(0x4f, 6), PAUSE(8000), R(0x2e), V(0), V(16),
	W(0x4f, 3), W(0x4f, 0), PAUSE(8000), R(0x2e), V(0), V(16)
};
static const PartStep f05[] = {
	ON, PAUSE(120000), R(0x2e), V(0), PAUSE(8000), V(0xf0), R(0x2e), V(1), V(0), W(0x4c, 0), R(0x2e), V(0), V(1), W(0x4c, 0x70), R(0x2e),
	V(0), V(16)
};
static const PartStep f06[] = {
	ON, PAUSE(8000), R(0x2d), V(0x18), R(0x2d), V(0), W(0x60, 16), R(0x2d), V(4), R(0x2d), V(0), R(0x30), V(PART_ANY), PAUSE(8000),
	R(0x2d), V(0x0c), W(0x4c, 0x70), W(0x60, 3), R(0x2d), V(0), PAUSE(8000), R(0x2d), V(8), PAUSE(8000), R(0x2d), V(0x0c)
};
static const PartStep f07[] = {
	S(AIR_STILL, 0), ON, W(0x50, 0x66), PAUSE(8000), R(0x1d), V(0), V(0), V(0x40), S(AIR_ODD, 0), V(0), W(0x4c, 0), R(0x1f), V(2), V(0x40),
	W(0x4e, 0), S(AIR_STEP, 0), R(0x1f), V(2), V(0x40), W(0x4c, 0x30), W(0x4e, 15), R(0x1d), V(0xfd), V(0x6a), V(0x40), V(0), V(0x20),
	V(0), V(0), V(0), V(0), V(0), V(0), V(0), V(0xfc), V(0x54), V(PART_ANY)
};
static const PartStep f08[] = {
	S(AIR_STILL, 0), ON, PAUSE(8000), R(0x30), V(0x68), W(0x4f, 3), PAUSE(1000), R(0x30), SIX(8, 0, 0, 0, 0, 0), TURNING, V(0), V(3), V(0xe8),
	V(0x68), SIX(8, 0, 0, 0, 0, 0), TURNING, V(0), V(0), V(0x7d), V(0)
};
static const PartStep f09[] = {
	S(AIR_STEP, 12000), K(2000000), ON, PAUSE(1032000), R(0x2d), V(0x1a), R(0x2e), V(8), V(0), R(0x30), V(0x68), SIX(8, 0, 4, 0, 0, 0),
	SIX(0, 0, 0, 0, 0xfc, 0x54), V(0xf6), V(3), V(0xe8), R(0x2d), V(0)
};
static const PartStep f10[] = {
	T(0, "p1 d0 i18446744073709551615"), ON, W(0x65, 4), W(0x60, 0x17), T(1, "p1 d0 i15999"), T(31999, "p1 p0 p1 d0 i16000"), W(0x14, 1),
	T(16000, "p0 p1 p0 d0 i16000"), W(0x4b, 2), W(0x4c, 0x70), W(0x60, 3), T(8000, "p0 d0 i16000"), W(0x65, 0),
	T(0, "p0 d0 i18446744073709551615")
};
static const PartStep f11[] = {
	S(AIR_HARD, 0), ON, PAUSE(8000), R(0x1d), V(0x7f), V(0xff), V(0x80), V(2), V(0x7f), V(0xff), V(0x7f), V(0xff), W(0x4c, 0xb0), R(0x1f),
	V(0x80), V(0), R(0x30), V(0x68), V(0x80), V(0), SIX(0x7f, 0xff, 0x7f, 0xff, 0x80, 0), SIX(0x7f, 0xff, 0x7f, 0xff, 0x7f, 3), V(0xe8),
	W(0x5f, 0x13), W(0x4b, 2), PAUSE(8000), R(0x30), V(0x78), V(0x80), V(0), SIX(0x7f, 0xff, 0x7f, 0xff, 0x80, 0),
	SIX(0x7f, 0xff, 0x7f, 0xff, 0x7f, 0xff), V(0), V(0x38), V(0), V(0xce), V(0xce), W(0x4c, 0x30), PAUSE(8000), R(0x30), V(0x78),
	V(0x80), V(2), V(0x7f)
};
static const PartStep f12[] = {
	S(AIR_LOUD, 0), ON, PAUSE(24000), R(0x30), V(PART_ANY), PAUSE(100000), V(PART_ANY), W(0x76, 1), {0, {SELECT, 1, 0}, 0, ""},
	{0, {BYTE, 0x0c, 0}, 0, ""}, {0, {BYTE, 6, 0}, 0, NULL}, {0, {BYTE, 36, 0}, 0, NULL}, {0, {BYTE, 0xa0, 0}, 0, NULL}, W(0x76, 0),
	W(0x51, 8), W(0x52, 0x44), PAUSE(50000), R(0x30), V(PART_ANY), V(PART_ANY), R(0x1f), V(PART_ANY), PAUSE(9000), V(PART_ANY), W(0x4f, 12),
	W(0x50, 0x0d), PAUSE(9000), R(0x1f), V(PART_ANY), R(0x2e), V(PART_ANY), V(PART_ANY), W(0x4f, 6), W(0x50, 6), PAUSE(9000), R(0x25),
	V(PART_ANY)
};
static const PartStep f13[] = {
	R(0x75), V(0x6f), R(0x4c), V(0x30), W(0x11, 1), R(0x4c), V(0x30), R(0x75), V(0x6f)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", IDEAL, f01), PART_SCRIPT("F02", IDEAL, f02), PART_SCRIPT("F03", IDEAL, f03),
	PART_SCRIPT("F04", IDEAL, f04), PART_SCRIPT("F05", IDEAL, f05), PART_SCRIPT("F06", IDEAL, f06),
	PART_SCRIPT("F07", IDEAL, f07), PART_SCRIPT("F08", IDEAL, f08), PART_SCRIPT("F09", IDEAL, f09),
	PART_SCRIPT("F10", IDEAL, f10), PART_SCRIPT("F11", IDEAL, f11), PART_SCRIPT("F12", FILTERED, f12),
	PART_SCRIPT("F12 turned", IIM, f12), PART_SCRIPT("F12 simple", SIMPLE, f12), PART_SCRIPT("F13", IIM, f13)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, last->op == BYTE && f->bank == 1 && f->started && !f->reading && f->address == 0x0c)
AT(s02, last->op == BYTE && f->address == 0x30 && f->used % size_of(f) == 1)
AT(s03, last->op == BYTE && f->address == 0x30 && f->lo > 0 && f->lo < f->hi)
AT(s04, last->op == BYTE && on(f) && rate(f, TRUE) == 0)
AT(s05, last->op == TICK && f->due > t)
AT(s06, last->op == BYTE && f->reading && f->address == 0x2f)
AT(s07, last->op == BYTE && f->used == 20 && size_of(f) == 16)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};
static const PartKnown known[] = {
	{"N1", "#329"}, {"N2", "#329"}, {"N3", "#329"}, {"N4", "#284"}, {"N5", "#329"}, {"N6", "#329"}, {"N7", "#327"}, {"N8", "#327"},
	{"N9", "#327"}, {"N10", "#327"}, {"N11", "#327"}
};

static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "fifo_materialized_bytes", STORE + 1, always}, {"C01", "fifo_materialized_read", STORE + 1, always},
	{"C02", "fifo_start", UINT64_MAX, always}, {"C03", "address", 128, always}, {"C03", "bank", 5, always}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 0, 0, 0, 0, 100, 1000, 2500, 8000, 8000, 60000};
	const PartCheck check = {
		.name = "icm42688p", .state = athrill_device_icm42688p_model.state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 5 * CONFIG_COUNT, .steps = 600
	};
	return part_check_main(&check, argc, argv);
}
