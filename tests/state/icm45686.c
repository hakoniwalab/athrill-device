/* docs/design/state/icm45686.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "imu_formula.h"

#include <stdio.h>
#include <string.h>

/* P. ideal changes nothing */
static const struct { uint64 hz; std_bool ideal, turned, simple; } parameters[] = {
	{8000000, FALSE, FALSE, FALSE}, {480000000, TRUE, TRUE, FALSE}, {8000000, FALSE, TRUE, TRUE}
};
enum { PLAIN, TURNED, SIMPLE, CONFIG_COUNT };

static const AthrillDeviceModelOps *const model = &athrill_device_icm45686_model;
#include "imu_world.h"

/* F */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(B01) X(B02) X(B03) X(B04) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(A07) X(A08) \
	X(A09) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(G01) X(G02) X(V01) \
	X(V02) X(V03) X(V04) X(V05) X(V06) X(D01) X(D02) X(D03) X(D04)
PART_LINES(LINES);

enum { MOST = 409 };
typedef struct {
	unsigned config;
	uint64 now;
	Air air;
	uint8 reg[128], started, reading, address, at, wake;
	uint16 n;
	uint64 told_g, told_a, due;
	uint8 frames[MOST][20];		/* the oldest first */
} F;

/* The axes of the chip */
static void source(const F *f, uint64 t, float32 accel[3], float32 gyro[3], float32 *temperature)
{
	AthrillDeviceSensorSample s;
	source_at(&f->air, t, &s);
	turn(f->config, s.acceleration, accel);
	turn(f->config, s.angular_velocity, gyro);
	*temperature = s.temperature_c;
}

enum { FRAME = 20, REGISTERS = 128 };

static unsigned least(uint64 a, unsigned b)
{
	return a < b ? (unsigned)a : b;
}

/* rate(c) in 1/1000 Hz, 0 for none */
static uint64 rate(uint8 c)
{
	static const uint32 rates[16] = {
		0, 0, 0, 6400000, 3200000, 1600000, 800000, 400000, 200000, 100000, 50000, 25000, 12500, 6250, 3125, 1562
	};
	return rates[c & 0x0F];
}

static uint64 step(const F *f)
{
	uint64 r = rate(f->reg[0x1C]);
	return r ? parameters[f->config].hz * 1000 / r : 0;
}

static uint64 ns(uint8 c)
{
	uint64 r = rate(c);
	return r ? UINT64_C(1000000000000) / r : 0;
}

/* 1D bits 7,6 : 0 bypass, 1 stream, 2 stop */
static unsigned mode(const F *f)
{
	return f->reg[0x1D] >> 6;
}

static int on(const F *f)
{
	const uint8 *r = f->reg;
	return (r[0x10] & 0x0C) && (r[0x10] & 0x03) && (mode(f) == 1 || mode(f) == 2) && (r[0x21] & 0x0F) == 0x0F
		&& !(r[0x22] & 0x04) && step(f);
}

static unsigned most(const F *f)
{
	return (f->reg[0x1D] & 0x3F) == 0x1F ? 409 : 102;
}

static unsigned idle(const F *f)
{
	return !(f->reg[0x18] & 0x01);
}

/* Z: reset and empty */

static void restart(F *f, uint64 now)
{
	f->due = on(f) ? now + step(f) : 0;
}

static void empty(F *f, uint64 now)
{
	L(Z04);
	f->n = 0;
	f->at = 0;
	f->reg[0x19] &= 0xFC;
	f->wake &= 0xFC;
	restart(f, now);
}

static void reset_chip(F *f, uint64 now)
{
	L(Z01);
	memset(f->reg, 0, sizeof f->reg);
	f->reg[0x16] = 0x80;
	f->reg[0x18] = 0x04;
	f->reg[0x1B] = 0x06;
	f->reg[0x1C] = 0x06;
	f->reg[0x20] = 0x20;
	f->reg[0x26] = 0x03;
	f->reg[0x2C] = 0x9A;
	f->reg[0x72] = 0xE9;
	f->reg[0x7F] = 0x01;
	f->reg[0x19] = 0x80;
	L(Z02);
	f->wake = 0x80;
	empty(f, now);
}

static void reset_machine(F *f, uint64 now)
{
	L(Z03);
	f->started = 0;
	f->reading = 0;
	f->address = 0;
	f->told_g = 0;
	f->told_a = 0;
	reset_chip(f, now);
	part_output('p', idle(f));
}

/* V and G: values and frames */

static int32_t whole(float value, float low, float high)
{
	L(V06);
	value = fminf(fmaxf(value, low), high);
	return (int32_t)(value < 0.0f ? value - 0.5f : value + 0.5f);
}

static uint8 value_byte(const F *f, unsigned address, uint64 now)
{
	float accel[3], gyro[3], temperature, s;
	unsigned axis = address / 2, c;
	int32_t value;

	L(V01);
	source(f, now, accel, gyro, &temperature);
	if (axis < 3) {
		L(V02);
		c = (f->reg[0x1B] >> 4) & 0x07;
		s = (float)(1024 << (c > 4 ? 0 : c));
		value = whole(accel[axis] * s / 9.80665f, -32767.0f, 32767.0f);
	} else if (axis < 6) {
		L(V03);
		c = f->reg[0x1C] >> 4;
		s = 8.192f * (float)(1 << (c > 8 ? 0 : c));
		value = whole(gyro[axis - 3] * 57.29577951f * s, -32767.0f, 32767.0f);
	} else {
		L(V04);
		value = whole((temperature - 25.0f) * 128.0f, -32768.0f, 32767.0f);
	}
	return (uint8)((uint32)value >> (address & 1 ? 8 : 0));
}

static void put2(uint8 *to, uint32 value)
{
	to[0] = (uint8)value;
	to[1] = (uint8)(value >> 8);
}

static void make_frame(const F *f, uint8 *frame, uint64 t)
{
	float accel[3], gyro[3], temperature;

	L(G01);
	L(V01);
	source(f, t, accel, gyro, &temperature);
	L(V05);
	L(G02);
	frame[0] = 0x78;
	for (int i = 0; i < 3; i++) {
		uint32 a = (uint32)whole(accel[i] * 8192.0f / 9.80665f, -262143.0f, 262143.0f) * 2;
		uint32 g = (uint32)whole(gyro[i] * 57.29577951f * 131.1f, -524287.0f, 524287.0f);
		put2(frame + 1 + 2 * i, a >> 4);
		put2(frame + 7 + 2 * i, g >> 4);
		frame[17 + i] = (uint8)((a & 0x0F) << 4 | (g & 0x0F));
	}
	put2(frame + 13, (uint32)whole((temperature - 25.0f) * 132.48f, -32768.0f, 32767.0f));
	put2(frame + 15, 0);
}

/* A: the FIFO */

static void drop_oldest(F *f, unsigned count)
{
	if (count == 0)
		return;
	f->n = (uint16)(f->n - count);
	f->at = 0;
	memmove(f->frames[0], f->frames[count], (size_t)f->n * FRAME);
}

static void catch_up(F *f, uint64 now)
{
	uint64 k, come, each = step(f);
	unsigned m = f->n, fit = most(f), w;
	uint8 e = 0x04;

	L(A01);
	if (!on(f) || now < f->due)
		return;
	L(A02);
	k = (now - f->due) / each + 1;
	if (mode(f) == 1) {
		L(A03);
		come = least(k, fit);
		if (f->n + come > fit)
			drop_oldest(f, (unsigned)(f->n + come - fit));
	} else {
		L(A04);
		come = least(k, f->n < fit ? fit - f->n : 0);
	}
	L(A05);
	/* stream gives the last of the k, stop the first */
	for (uint64 i = mode(f) == 1 ? k - come : 0, end = i + come; i < end; i++)
		make_frame(f, f->frames[f->n++], f->due + i * each);
	L(A06);
	f->due += k * each;

	w = (unsigned)f->reg[0x1F] << 8 | f->reg[0x1E];
	if (w != 0) {
		unsigned bytes = f->n * FRAME;
		L(A07);
		if (f->reg[0x20] & 0x08 ? bytes >= w : m * FRAME < w && bytes == w)
			e |= 0x02;
	}
	if (f->n == fit || (mode(f) == 2 && come < k)) {
		L(A08);
		e |= 0x01;
	}
	L(A09);
	f->reg[0x19] |= e;
	f->wake |= e & f->reg[0x16];
}

/* Q: read a register */

static uint8 read_fifo(F *f)
{
	uint8 value;

	if (f->n == 0)
		return 0x7F;
	value = f->frames[0][f->at++];
	if (f->at == FRAME)
		drop_oldest(f, 1);
	return value;
}

static uint8 read_register(F *f, unsigned address, uint64 now)
{
	uint8 value;

	if (address <= 0x0D) {
		L(Q01);
		return value_byte(f, address, now);
	}
	switch (address) {
	case 0x12:
	case 0x13:
		L(Q02);
		catch_up(f, now);
		return (uint8)(address == 0x12 ? f->n : f->n >> 8);
	case 0x14:
		L(Q03);
		catch_up(f, now);
		return read_fifo(f);
	case 0x19:
	case 0x1A:
		L(Q04);
		catch_up(f, now);
		value = f->reg[address];
		f->reg[address] = 0;
		f->wake &= (uint8)~value;
		if (address == 0x19 && f->wake == 0 && (f->reg[0x18] & 0x02)) {
			L(Q05);
			part_output('p', idle(f));
		}
		return value;
	default:
		L(Q06);
		return f->reg[address];
	}
}

/* W: write a register */

static void tell_periods(F *f)
{
	uint64 g = ns(f->reg[0x1C]), a = ns(f->reg[0x1B]);

	L(W08);
	if (parameters[f->config].simple)
		return;
	if (g != f->told_g)
		part_output('g', g);
	if (a != f->told_a)
		part_output('a', a);
	f->told_g = g;
	f->told_a = a;
}

static int makes_frames_first(unsigned address)
{
	return address == 0x10 || (address >= 0x1B && address <= 0x22);
}

static int cannot_be_written(unsigned address)
{
	return address <= 0x0D || (address >= 0x12 && address <= 0x14) || address == 0x19 || address == 0x1A || address == 0x72;
}

static void write_register(F *f, unsigned address, uint8 value, uint64 now)
{
	int was_on = on(f);
	uint64 old_step = step(f), old_due;

	if (cannot_be_written(address)) {
		L(W04);
		return;
	}
	if (address == 0x7F) {
		L(W02);
		if (value & 0x02)
			reset_chip(f, now);
		return;
	}
	if (makes_frames_first(address) && was_on) {
		L(W01);
		catch_up(f, now);
	}
	if (address == 0x20) {
		L(W03);
		f->reg[0x20] = value & 0x7F;
		old_due = f->due;
		if (value & 0x80) {
			empty(f, now);
			if (on(f) && old_due != 0)
				f->due = old_due;
		}
		return;
	}
	L(W05);
	f->reg[address] = value;
	if (address == 0x16)
		f->wake &= value;
	if (address == 0x1D && mode(f) == 0)
		empty(f, now);
	if ((address == 0x1B || address == 0x1C) && step(f) != old_step) {
		L(W06);
		restart(f, now);
		if (on(f))
			tell_periods(f);
	}
	if (on(f) != was_on) {
		L(W07);
		restart(f, now);
		if (on(f))
			tell_periods(f);
	}
}

/* B and D: the events */

static uint8 spi_byte(F *f, uint8 in, uint64 now)
{
	uint8 out = 0;

	if (!f->started) {
		L(B02);
		f->started = 1;
		f->reading = in >> 7;
		f->address = in & 0x7F;
		return 0;
	}
	L(B03);
	if (f->reading)
		out = read_register(f, f->address, now);
	else
		write_register(f, f->address, in, now);
	L(B04);
	if (f->address != 0x14)
		f->address = (f->address + 1) % REGISTERS;
	return out;
}

static void tick(F *f, uint64 now)
{
	L(D01);
	catch_up(f, now);
	if (f->wake != 0) {
		L(D02);
		part_output('p', !idle(f));
		if (!(f->reg[0x18] & 0x02)) {
			part_output('p', idle(f));
			f->wake = 0;
		}
	} else {
		L(D03);
		part_output('p', idle(f));
	}
	L(D04);
	if (on(f))
		tell_periods(f);
	part_output('d', 0);
	part_output('i', on(f) ? f->due - now : UINT64_MAX);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->air = (Air){.keep = KNOWN_CLOCKS, .simple = parameters[config].simple};
	reset_machine(f, 0);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	f->now = f->air.now = clock;
	switch (e->op) {
	case TICK:
		tick(f, clock);
		return 0;
	case SELECT:
		L(B01);
		f->started = 0;
		return 0;
	case BYTE:
		return spi_byte(f, (uint8)e->a, clock);
	case RESET:
		reset_machine(f, clock);
		return 0;
	default:
		outside(&f->air, e);
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < 128U; i++) {
		part_x(to, "registers", f->reg[i]);
	}
	part_x(to, "started", f->started);
	part_x(to, "reading", f->reading);
	part_x(to, "address", f->address);
	part_x(to, "fifo_count", f->n);
	part_x(to, "fifo_offset", f->at);
	for (unsigned i = 0; i < f->n; i++) {
		part_x_bytes(to, "fifo", f->frames[i], sizeof(f->frames[i]));
	}
	part_x(to, "interrupt_pending", f->wake);
	part_x(to, "next_sample_time", f->due);
	part_x(to, "reported_gyro_ns", f->told_g);
	part_x(to, "reported_accel_ns", f->told_a);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 n = part_value(saved, "fifo_count"), at = part_value(saved, "fifo_offset"), next = part_value(saved, "next_sample_time");
	PART_CHECK(n <= MOST && at < FRAME && (n > 0U || at == 0U), "C01");
	PART_CHECK(on(f) ? next != 0U && next <= clock + step(f) : next == 0U, "C02");
	PART_CHECK(part_value(saved, "address") < 128U, "C03");
	PART_CHECK(saved_of(saved, "registers", 0x72) == 0xe9U && saved_of(saved, "registers", 0x7f) == 1U &&
		saved_of(saved, "registers", 0x20) < 0x80U, "C03");
	PART_CHECK((part_value(saved, "interrupt_pending") & ~saved_of(saved, "registers", 0x19)) == 0U, "C04");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return on(f) && (f->reg[0x16] & 4U) && f->due > f->now ? f->due : PART_NO_CLOCK;
}

/* Mostly what a driver would do */
static PartEvent event(PartRandom *r, const void *context)
{
	static const struct { uint8 address; uint8 values[6]; } writes[] = {
		{0x10, {15, 15, 15, 15, 5, 3}}, {0x1b, {3, 0x13, 0x23, 0x45, 0x66, 0}}, {0x1c, {3, 3, 0x14, 0x83, 0xf5, 0}},
		{0x1d, {0x9f, 0x5f, 0x47, 0x87, 0, 0xdf}}, {0x1e, {20, 40, 60, 0, 200, 50}}, {0x1f, {0, 0, 0, 0, 1, 0x1f}},
		{0x20, {0x20, 0x28, 0xa0, 0xa8, 0x80, 0x28}}, {0x21, {15, 15, 15, 15, 7, 0xff}}, {0x22, {0, 0, 0, 0, 4, 2}},
		{0x16, {4, 2, 3, 6, 0x80, 0}}, {0x18, {0, 1, 2, 3, 4, 5}}, {0x7f, {2, 0, 1, 0xfd, 0, 1}}, {0x26, {0, 3, 0x23, 0x60, 1, 2}},
		{0x72, {0, 1, 2, 3, 4, 5}}, {0x19, {0, 1, 0xff, 3, 4, 5}}, {0x7e, {1, 2, 3, 4, 5, 6}}
	};
	static const uint8 reads[] = {0x14, 0x14, 0x14, 0x14, 0x14, 0x12, 0x12, 0, 6, 0x0c, 0x0b, 0x19, 0x19, 0x1a, 0x1b, 0x31, 0x72, 0x7f};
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
	case 4: case 5: case 6: case 7: case 8: case 9:
		return (PartEvent){TICK, 0, 0};
	default:
		break;
	}
	if (!f->started) {
		return (PartEvent){BYTE, part_random(r, on(f) ? 2 : 4) ? PART_PICK(r, writes).address : 0x80U | PART_PICK(r, reads), 0};
	}
	if (f->reading) {
		return part_random(r, f->address == 0x14U ? 40 : 5) ? (PartEvent){BYTE, 0, 0} : (PartEvent){SELECT, part_random(r, 2), 0};
	}
	for (unsigned i = 0; i < PART_COUNT(writes); i++) {
		if (f->address == writes[i].address) {
			return (PartEvent){BYTE, PART_PICK(r, writes[i].values), 0};
		}
	}
	return (PartEvent){SELECT, part_random(r, 2), 0};
}

/* The table of the specification. The time is what passes before the step, in 1/8000 ms. A frame comes each 1250. */

#define SENSORS W(0x10, 15), W(0x21, 15), W(0x1b, 3), W(0x1c, 3)
#define ON SENSORS, W(0x1d, 0x9f)
#define FRAME_1G V(0x78), V(0), V(4), V(0), V(0), V(0), V(0), V(0), V(0), V(0x15), V(0xff), V(0), V(0), V(0), V(0), V(0), V(0), V(0), V(4), V(0)
#define ANY_FRAME V(0x78), ANY7, ANY7, V(PART_ANY), V(0), V(0), V(PART_ANY), V(PART_ANY)
#define COUNT(low, high) R(0x12), V(low), V(high)
#define NO_TICK "i18446744073709551615"

static const PartStep f01[] = {
	R(0x72), V(0xe9), R(0x7f), V(1), R(0x16), V(0x80), V(0), V(4), R(0x1b), V(6), V(6), V(0), V(0), V(0), V(0x20), R(0x26), V(3),
	R(0x2c), V(0x9a), R(0x19), V(0x80), V(0), R(0x19), V(0), W(0x72, 1), R(0x72), V(0xe9), W(0x10, 15), W(0x20, 0x88), R(0x20), V(8),
	W(0x7f, 1), R(0x10), V(15), W(0x7f, 2), R(0x10), V(0), R(0x20), V(0x20), R(0x7f), V(1), V(PART_ANY), R(0x19), V(0x80),
	{0, {RESET, 0, 0}, 0, "p1"}
};
static const PartStep f02[] = {
	S(AIR_STILL, 0), SENSORS, {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x1d, 0}, 0, ""}, {0, {BYTE, 0x9f, 0}, 0, "g156250 a156250"},
	PAUSE(1249), COUNT(0, 0), PAUSE(1), COUNT(1, 0), R(0x14), FRAME_1G, V(0x7f), V(0x7f), COUNT(0, 0)
};
static const PartStep f03[] = {
	S(AIR_STEP, 1251), K(2000000), ON, PAUSE(1250U * 409U), COUNT(0x99, 1), R(0x19), V(0x85), PAUSE(1250), COUNT(0x99, 1), R(0x19), V(5),
	R(0x14), V(0x78), V(0), V(0), W(0x1d, 0), COUNT(0, 0), R(0x14), V(0x7f)
};
static const PartStep f04[] = {
	S(AIR_STILL, 0), SENSORS, W(0x1d, 0x47), PAUSE(1250 * 102), COUNT(102, 0), R(0x14), V(0x78), PAUSE(1250), COUNT(102, 0), R(0x14),
	FRAME_1G, V(0x78), COUNT(101, 0), PAUSE(1250 * 500), COUNT(102, 0), R(0x14), FRAME_1G
};
static const PartStep f05[] = {
	W(0x16, 2), T(0, "p1 d0 " NO_TICK), ON, W(0x1e, 40), T(0, "p1 d0 i1250"), T(1250, "h1250 p1 d0 i1250"), T(1250, "h2500 p0 p1 d0 i1250"),
	T(1250, "h3750 p1 d0 i1250"), R(0x19), V(0x86), W(0x20, 0x28), T(1250, "h5000 p0 p1 d0 i1250"), T(1, "p1 d0 i1249"), T(1249, "h6250 p0 p1 d0 i1250"),
	W(0x10, 0), T(9999, "p1 d0 " NO_TICK), W(0x18, 5), T(0, "p0 d0 " NO_TICK)
};
static const PartStep f06[] = {
	W(0x18, 3), W(0x16, 4), T(0, "p0 d0 " NO_TICK), ON, T(1250, "h1250 p1 d0 i1250"), T(0, "p1 d0 i1250"), {0, {SELECT, 1, 0}, 0, ""},
	{0, {BYTE, 0x99, 0}, 0, ""}, {0, {BYTE, 0, 0}, 0x84, "p0"}, T(0, "p0 d0 i1250"), W(0x18, 2), T(1250, "h2500 p0 d0 i1250"), W(0x16, 0),
	T(0, "p1 d0 i1250")
};
static const PartStep f07[] = {
	ON, PAUSE(1900), COUNT(1, 0), W(0x20, 0x80), COUNT(0, 0), PAUSE(600), COUNT(1, 0), W(0x1d, 0), COUNT(0, 0), PAUSE(1000), W(0x1d, 0x9f),
	PAUSE(1249), COUNT(0, 0), PAUSE(1), COUNT(1, 0), PAUSE(1000), {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x1c, 0}, 0, ""},
	{0, {BYTE, 4, 0}, 0, "g312500"}, PAUSE(2499), COUNT(1, 0), PAUSE(1), COUNT(2, 0), W(0x22, 4), PAUSE(5000), COUNT(2, 0), W(0x22, 0),
	PAUSE(2500), COUNT(3, 0), W(0x1c, 1), PAUSE(99999), COUNT(3, 0), {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x1b, 0}, 0, ""},
	{0, {BYTE, 5, 0}, 0, ""}, {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x1c, 0}, 0, ""}, {0, {BYTE, 3, 0}, 0, "g156250 a625000"}
};
#define MINUS V(1), V(0x80)
#define PLUS V(0xff), V(0x7f)
static const PartStep f08[] = {
	S(AIR_STILL, 0), R(0), V(0), V(4), V(0), V(0), V(0), V(0), V(0), V(0), V(0x15), V(0xff), V(0), V(0), V(0), V(0),
	W(0x1b, 0x46), W(0x1c, 0x76), R(0), V(0), V(0x40), R(8), V(0xa9), V(0x8a),
	W(0x1c, 0x86), R(8), V(1), V(0x80), W(0x1b, 0x56), W(0x1c, 0x96), R(0), V(0), V(4), R(8), V(0x15),
	V(0xff), S(AIR_HARD, 0), R(0), MINUS, PLUS, PLUS, MINUS, PLUS, PLUS, PLUS
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03), PART_SCRIPT("F04", PLAIN, f04),
	PART_SCRIPT("F05", PLAIN, f05), PART_SCRIPT("F06", PLAIN, f06), PART_SCRIPT("F07", PLAIN, f07), PART_SCRIPT("F08", PLAIN, f08)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->started && f->reading && f->address == 0x14 && f->n > 1 && f->at == 0)
AT(s02, f->at == 7 && f->n > 1)
AT(s03, f->n == MOST)
AT(s04, mode(f) == 1 && f->n == most(f) && f->due > 200U * step(f))
AT(s05, on(f) && f->due <= t)
AT(s06, (f->wake & 4U) && last->op != TICK)
AT(s07, f->wake != 0 && last->op == TICK)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static std_bool always(const void *context) { (void)context; return TRUE; }
static std_bool none(const void *context) { return ((const F *)context)->n == 0; }
static std_bool off(const void *context) { return !on(context); }
static const PartBad bad[] = {
	{"C01", "fifo_offset", 1, none}, {"C02", "next_sample_time", 1, off}, {"C03", "address", 128, always},
	{"C04", "interrupt_pending", 0x40, always}
};

static const PartNeedless needless[] = {
	{"limit fifo_count", "the code keeps each access within the FIFO, but so many frames are no state of the chip"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 0, 0, 0, 0, 100, 1000, 1250, 2500, 20000, 600000};
	const PartCheck check = {
		.name = "icm45686", .state = athrill_device_icm45686_model.state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless),
		.runs = 10 * CONFIG_COUNT, .steps = 600
	};
	return part_check_main(&check, argc, argv);
}
