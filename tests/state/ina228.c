/* docs/design/state/ina228.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { START, STOP, WRITE, READ, LIST, MOTORS, TICK, RESET };
enum { NO_LIST, NO_DATA, EMPTY, WRITE_READ, WRITE_3 };	/* what a list of messages has */
enum { FIXED, LINKED, LARGE, CONFIG_COUNT };

/* Few clocks in a second, so that rounds end often */
typedef struct {
	uint64 hz;
	uint32 shunt;
	int64_t volt, amp;
	sint32 heat;
	std_bool linked;
} Parameters;
static const Parameters parameters[] = {
	{10000, 500, 16000000, 2000000, 25000, FALSE}, {13337, 1250, 292, -125, -10001, TRUE},
	{10000, 1000000, 85000000, 2147483647, 125000, TRUE}
};

typedef struct { float32 voltage; std_bool has_current; float32 current; } Motor;
enum { MOTORS_MAX = 16, SETS = 6 };

static const Motor *motors_now(unsigned set, unsigned *count)
{
	static const Motor three[] = {{NAN, TRUE, 1.5F}, {15.9F, FALSE, 99}, {12, TRUE, -3}};
	static const Motor odd[] = {{-1, TRUE, INFINITY}, {1e30F, TRUE, 1e30F}, {16, TRUE, 1}};
	static const Motor low[] = {{1e-9F, TRUE, -1e30F}};
	static const Motor half[] = {{0.000292F, TRUE, 0.0000005F}};
	static const Motor many[MOTORS_MAX] = {[3] = {14, TRUE, 2}, [15] = {15, TRUE, 1e30F}, [14] = {1, TRUE, 1e30F}};
	static const Motor *const sets[SETS] = {NULL, three, odd, low, half, many};
	static const unsigned counts[SETS] = {0, PART_COUNT(three), PART_COUNT(odd), 1, 1, MOTORS_MAX};
	*count = counts[set];
	return sets[set];
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_ina228_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	unsigned config, set;
	uint64 now;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 motor_status(void *context, uint32 number, AthrillDeviceMotorStatus *status)
{
	unsigned count;
	const Motor *motor = motors_now(world_of(context)->set, &count);
	part_output('m', number);
	if (number >= count) {
		return -1;
	}
	status->voltage_v = motor[number].voltage;
	status->has_current = motor[number].has_current;
	status->current_a = motor[number].current;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const Parameters *q = &parameters[world_of(context)->config];
	if (index != 0U) {
		return -1;
	}
	if (strcmp(name, "shunt-resistor-micro-ohms") == 0) {
		*value = q->shunt;
	} else if (strcmp(name, "athrill,bus-microvolt") == 0) {
		*value = (uint32)q->volt;
	} else if (strcmp(name, "athrill,current-microamp") == 0) {
		*value = (uint32)(sint32)q->amp;
	} else if (strcmp(name, "athrill,temperature-millicelsius") == 0) {
		*value = (uint32)q->heat;
	} else if (strcmp(name, "value-source") == 0 && q->linked) {
		*value = 1;
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_motors(void *context, const char *name, const AthrillDeviceMotorStatusOps **ops, void **motors)
{
	static const AthrillDeviceMotorStatusOps status = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(status), .motor_status = motor_status
	};
	(void)name;
	*ops = &status;
	*motors = context;
	return 0;
}

static uint64 time_now(void *context) { return world_of(context)->now; }
static uint64 frequency(void *context) { return parameters[world_of(context)->config].hz; }

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_u32 = get_u32};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_motor_status = get_motors};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){.path = "/power-monitor", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->chip) != 0 || model->connect(w->chip, &connect) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the power monitor");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }
static void carry(void *from, void *to) { ((World *)to)->set = ((World *)from)->set; }

static uint64 send_list(void *chip, unsigned kind, uint64 value)
{
	uint8 out[3] = {(uint8)value, (uint8)(value >> 8), (uint8)(value >> 16)}, in[4] = {0};
	AthrillDeviceI2cMessage list[2] = {{.data = out, .size = 1}, {.data = in, .size = 4, .read = TRUE, .stop = TRUE}};
	uint32 count = 2;
	sint32 result;
	if (kind == NO_LIST) {
		return (uint64)(int64_t)model->i2c->transfer(chip, NULL, (uint32)value);
	}
	if (kind == NO_DATA) {
		list[1] = (AthrillDeviceI2cMessage){.size = 1, .read = TRUE};
	} else if (kind == EMPTY) {
		list[0] = (AthrillDeviceI2cMessage){.read = value != 0U, .stop = TRUE};
		count = 1;
	} else if (kind == WRITE_3) {
		list[0] = (AthrillDeviceI2cMessage){.data = out, .size = 3, .stop = TRUE};
		count = 1;
	}
	result = model->i2c->transfer(chip, list, count);
	for (unsigned i = 0; kind == WRITE_READ && i < 4U; i++) {
		part_output('b', in[i]);
	}
	return (uint64)(int64_t)result;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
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
	case LIST:
		return send_list(w->chip, (unsigned)e->a, e->b);
	case MOTORS:
		w->set = (unsigned)e->a;
		return 0;
	case RESET:
		return (uint64)(int64_t)model->reset(w->chip);
	default:
		return 0;	/* the chip has no tick */
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(H01) X(H02) X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(M07) X(C10) X(C11) X(S01) X(S02) X(S03) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(Q01) X(Q02) X(N01) X(N02) X(N03) X(N04)
PART_LINES(LINES);

#define MICRO_LIMIT 542551296285.0
#define MEASURES 0x7000U
#define OVERFLOWED 0x0200U
#define READY 0x0002U

typedef struct {
	unsigned config, set;
	/* X. What does not count now is 0 */
	uint32 r[18];
	uint8 run, p, step, high, left;
	uint64 begun, wait, done;
	uint32 shot;
} F;
typedef struct { int read; unsigned size; uint8 *data; int stop; } Message;

static uint64 clocks(const F *f, uint64 us)
{
	return (us * parameters[f->config].hz + 999999) / 1000000;
}

static uint64 round_clocks(const F *f)
{
	static const uint16 time[8] = { 50, 84, 150, 280, 540, 1052, 2074, 4120 };
	static const uint16 average[8] = { 1, 4, 16, 64, 128, 256, 512, 1024 };
	uint32 c = f->r[0x01];
	uint64 us = 0;

	if (c & 0x1000)
		us += time[c >> 9 & 7];
	if (c & 0x2000)
		us += time[c >> 6 & 7];
	if (c & 0x4000)
		us += time[c >> 3 & 7];
	return clocks(f, us * average[c & 7]);
}

static uint8 size(uint8 a)
{
	if (a == 0x04 || a == 0x05 || a == 0x07 || a == 0x08)
		return 3;
	return a == 0x09 || a == 0x0A ? 5 : 2;
}

static uint32 reg(const F *f, uint8 a)
{
	if (a == 0x3E)
		return 0x5449;
	if (a == 0x3F)
		return 0x2281;
	return a < 18 ? f->r[a] : 0;
}

static int64_t micro(float x)
{
	double y = (double)x * 1000000.0;

	if (!isfinite(x))
		return 0;
	return llround(fmax(-MICRO_LIMIT, fmin(MICRO_LIMIT, y)));
}

/* To the nearest, halves away from 0 */
static int64_t nearest(int64_t n, int64_t d)
{
	return n < 0 ? -((-n + d / 2) / d) : (n + d / 2) / d;
}

static int64_t within(int64_t x, int64_t low, int64_t high)
{
	return x < low ? low : x > high ? high : (int64_t)x;
}

static void ask(const F *f, int64_t *u, int64_t *i)
{
	const Parameters *q = &parameters[f->config];
	const Motor *motor;
	unsigned count = 0;
	int found = 0;

	*u = q->volt;
	*i = q->amp;
	if (!q->linked)
		return;
	motor = motors_now(f->set, &count);
	for (unsigned n = 0; n < MOTORS_MAX; n++) {
		part_output('m', n);
		if (n >= count)
			break;
		if (!found && isfinite(motor[n].voltage) && motor[n].voltage > 0) {
			*u = micro(motor[n].voltage);
			found = 1;
		}
		if (motor[n].has_current)
			*i += micro(motor[n].current);
	}
}

static void measure(F *f)
{
	const Parameters *q = &parameters[f->config];
	uint32 *r = f->r;
	int64_t u, i;

	L(M01);
	ask(f, &u, &i);
	if (r[0x01] & 0x4000) {
		L(M02);
		r[0x06] = (uint32)nearest((int64_t)q->heat * 16, 125) & 0xFFFF;
	}
	if (r[0x01] & 0x2000) {
		int64_t s, c = 0;

		L(M03);
		s = within(nearest(i * q->shunt, r[0x00] & 0x10 ? 78125 : 312500), -524288, 524287);
		r[0x04] = (uint32)(s * 16) & 0xFFFFFF;
		L(M04);
		if (r[0x02]) {
			int64_t exact = s * 4096 / (int64_t)r[0x02];

			c = within(exact, -524288, 524287);
			if (c != exact)
				r[0x0B] |= OVERFLOWED;
		}
		r[0x07] = (uint32)(c * 16) & 0xFFFFFF;
	}
	if (r[0x01] & 0x1000) {
		uint64 b, c = r[0x07] >> 4;

		L(M05);
		b = (uint64)within(nearest(u * 16, 3125), 0, 524287);
		r[0x05] = (uint32)(b * 16);
		L(M06);
		if (c & 0x80000)
			c = 0x100000 - c;
		r[0x08] = r[0x02] ? (uint32)(c * b / 16384) : 0;
	}
	L(M07);
	r[0x0B] |= READY;
}

static void halt(F *f)
{
	f->run = 0;
	f->begun = f->wait = f->done = 0;
}

static void look(F *f, uint64 clock)
{
	uint64 passed, rounds;

	if (!f->run || clock < f->begun || clock - f->begun < f->wait)
		return;
	passed = clock - f->begun - f->wait;
	rounds = passed / round_clocks(f);
	if (rounds <= f->done)
		return;
	L(H01);
	f->done = rounds;
	measure(f);
	if (!(f->r[0x01] & 0x8000)) {
		L(H02);
		halt(f);
	}
}

static void begin(F *f, uint64 clock)
{
	L(C10);
	halt(f);
	if (!(f->r[0x01] & MEASURES))
		return;
	L(C11);
	f->r[0x0B] &= ~(OVERFLOWED | READY);
	f->begun = clock;
	f->wait = clocks(f, 2000 * (uint64)(f->r[0x00] >> 6 & 0xFF));
	f->run = 1;
}

static void reset_registers(F *f, uint64 clock)
{
	L(Z02);
	for (unsigned a = 0; a < 18; a++)
		f->r[a] = 0;
	f->r[0x01] = 0xFB68;
	f->r[0x02] = 0x1000;
	f->r[0x0B] = 1;
	f->r[0x0C] = f->r[0x0E] = f->r[0x10] = 0x7FFF;
	f->r[0x0D] = 0x8000;
	f->r[0x11] = 0xFFFF;
	begin(f, clock);
}

/* What does not count with the new step becomes 0 */
static void go(F *f, uint8 step)
{
	f->step = step;
	f->high = 0;
	f->left = 0;
	f->shot = 0;
}

static void reset(F *f, uint64 clock)
{
	L(Z01);
	f->p = 0;
	go(f, 0);
	reset_registers(f, clock);
}

static void start(F *f, int read, uint64 clock)
{
	look(f, clock);
	if (!read) {
		L(S01);
		go(f, 1);
		return;
	}
	L(S02);
	go(f, 4);
	f->left = size(f->p);
	f->shot = reg(f, f->p);
	if (f->p == 0x0B)
		f->r[0x0B] &= ~READY;
}

static void stop(F *f, uint64 clock)
{
	look(f, clock);
	L(S03);
	go(f, 0);
}

static void write_register(F *f, uint32 v, uint64 clock)
{
	uint32 *r = f->r;

	switch (f->p) {
	case 0x00:
		L(W04);
		if (v & 0x8000) {
			reset_registers(f, clock);
			break;
		}
		if (v & 0x4000)
			r[0x0B] &= ~OVERFLOWED;
		r[0x00] = v & 0x3FF0;
		break;
	case 0x01:
		L(W05);
		r[0x01] = v;
		begin(f, clock);
		break;
	case 0x02: case 0x0E: case 0x0F:
		L(W06);
		r[f->p] = v & 0x7FFF;
		break;
	case 0x03:
		L(W06);
		r[0x03] = v & 0x3FFF;
		break;
	case 0x0C: case 0x0D: case 0x10: case 0x11:
		L(W06);
		r[f->p] = v;
		break;
	case 0x0B:
		L(W07);
		r[0x0B] = (r[0x0B] & 0x0FFF) | (v & 0xF000);
		break;
	default:
		L(W08);
		break;
	}
}

static void write_byte(F *f, uint8 byte, uint64 clock)
{
	uint32 v;

	look(f, clock);
	switch (f->step) {
	case 1:
		L(W01);
		f->p = byte;
		go(f, 2);
		break;
	case 2:
		L(W02);
		go(f, 3);
		f->high = byte;
		break;
	case 3:
		L(W03);
		v = 256u * f->high + byte;
		go(f, 0);
		write_register(f, v, clock);
		break;
	default:
		L(W09);
		break;
	}
}

static uint8 read_byte(F *f, uint64 clock)
{
	look(f, clock);
	if (f->step == 4 && f->left > 0) {
		L(Q01);
		f->left--;
		return (uint8)((uint64)f->shot >> (8 * f->left));
	}
	L(Q02);
	return 0xFF;
}

static int64_t transfer(F *f, const Message *list, uint64 count, uint64 clock)
{
	if (!list) {
		L(N01);
		return count ? -1 : 0;
	}
	for (uint64 n = 0; n < count; n++) {
		const Message *m = &list[n];

		L(N02);
		if (m->size && !m->data)
			return -1;
		L(N03);
		start(f, m->read, clock);
		for (unsigned k = 0; k < m->size; k++) {
			if (m->read)
				m->data[k] = read_byte(f, clock);
			else
				write_byte(f, m->data[k], clock);
		}
		L(N04);
		if (m->stop)
			stop(f, clock);
	}
	return 0;
}

static int64_t whole_messages(F *f, uint64 kind, uint64 b, uint64 clock)
{
	uint8 out[3] = { (uint8)b, (uint8)(b >> 8), (uint8)(b >> 16) };
	uint8 in[4] = { 0 };
	Message list[2] = { { 0, 1, out, 0 }, { 1, 4, in, 1 } };
	int64_t result;

	switch (kind) {
	case NO_LIST:
		return transfer(f, NULL, b, clock);
	case NO_DATA:
		list[1] = (Message){ 1, 1, NULL, 0 };
		return transfer(f, list, 2, clock);
	case EMPTY:
		list[0] = (Message){ b != 0, 0, NULL, 1 };
		return transfer(f, list, 1, clock);
	case WRITE_READ:
		result = transfer(f, list, 2, clock);
		for (unsigned k = 0; k < 4; k++)
			part_output('b', in[k]);
		return result;
	case WRITE_3:
		list[0] = (Message){ 0, 3, out, 1 };
		return transfer(f, list, 1, clock);
	default:
		return 0;
	}
}

static void start_f(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f, 0);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	switch (e->op) {
	case START:
		start(f, e->a != 0, clock);
		return 1;
	case STOP:
		stop(f, clock);
		return 0;
	case WRITE:
		write_byte(f, (uint8)e->a, clock);
		return 0;
	case READ:
		return read_byte(f, clock);
	case LIST:
		return (uint64)whole_messages(f, e->a, e->b, clock);
	case MOTORS:
		f->set = (unsigned)e->a;
		return 0;
	case RESET:
		reset(f, clock);
		return 0;
	default:
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < 18U; i++) {
		if (i != 9U && i != 10U) {
			part_x(to, "reg", f->r[i]);
		}
	}
	part_x(to, "running", f->run);
	if (f->run) {
		part_x(to, "started", f->begun);
		part_x(to, "delay", f->wait);
		part_x(to, "completed", f->done);
	}
	part_x(to, "pointer", f->p);
	part_x(to, "phase", f->step);
	if (f->step == 3U) {
		part_x(to, "high", f->high);
	}
	if (f->step == 4U) {
		part_x(to, "remaining", f->left);
		part_x(to, "snapshot", f->shot);
	}
}

/* 09 and 0A are not saved, so register 0B is the element 9 */
static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	static const uint32 bits[] = {
		0x3ff0, 0xffff, 0x7fff, 0x3fff, 0xfffff0, 0x7ffff0, 0xffff, 0xfffff0, 0xffffff, 0xf203, 0xffff, 0xffff, 0x7fff, 0x7fff,
		0xffff, 0xffff
	};
	char name[16];
	(void)context;
	for (unsigned i = 0; i < PART_COUNT(bits); i++) {
		(void)snprintf(name, sizeof(name), "reg[%u]", i);
		PART_CHECK((part_value(saved, name) & ~(uint64)bits[i]) == 0U, "C01");
	}
	PART_CHECK(part_value(saved, "reg[9]") & 1U, "C01");
	PART_CHECK(!part_value(saved, "running") || (part_value(saved, "reg[1]") & MEASURES), "C02");
	if (part_value(saved, "running") && (part_value(saved, "reg[1]") & MEASURES)) {
		PART_CHECK(part_value(saved, "started") <= clock, "C03");
	}
	PART_CHECK(part_value(saved, "phase") <= 4U, "C04");
	if (part_value(saved, "phase") == 4U) {
		PART_CHECK(part_value(saved, "remaining") <= 5U && part_value(saved, "snapshot") >> 24 == 0U, "C04");
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;	/* nothing happens before somebody looks */
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint8 numbers[] = {0, 0, 1, 1, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x0a, 0x0b, 0x0b, 0x0c, 0x0e, 0x11, 0x12, 0x3e, 0x3f, 0xff};
	static const uint16 modes[] = {0xf000, 0xb000, 0xfb68, 0x7000, 0x1000, 0x2001, 0x4002, 0xc003, 0x0000, 0x8000, 0x9007, 0x3fff, 0xd249};
	static const uint16 settings[] = {0x0010, 0x0040, 0x0050, 0x4000, 0x8000, 0x0000, 0x00c0, 0x7fff};
	static const uint16 values[] = {0, 1, 0x1000, 0x7fff, 0xffff, 0x8000, 0x0fd2};
	const F *f = context;
	switch (part_random(r, 24)) {
	case 0:
		return (PartEvent){part_random(r, 8) ? STOP : RESET, 0, 0};
	case 1:
		return (PartEvent){STOP, 0, 0};
	case 2: case 3: case 4: case 5:
		return (PartEvent){START, part_random(r, 2), 0};
	case 6:
		return (PartEvent){MOTORS, part_random(r, SETS), 0};
	case 7: case 8: {
		uint32 kind = part_random(r, 5), a = PART_PICK(r, numbers);
		uint32 v = a == 1U ? PART_PICK(r, modes) : a == 0U ? PART_PICK(r, settings) : PART_PICK(r, values);
		return (PartEvent){LIST, kind, a | (v >> 8 | (v & 0xffU) << 8) << 8};
	}
	default:
		break;
	}
	if (f->step == 4U) {
		return (PartEvent){READ, 0, 0};
	}
	uint32 v = f->p == 1U ? PART_PICK(r, modes) : f->p == 0U ? PART_PICK(r, settings) : PART_PICK(r, values);
	uint32 byte = f->step == 1U ? PART_PICK(r, numbers) : f->step == 2U ? v >> 8 : v & 0xffU;
	return (PartEvent){part_random(r, 12) ? WRITE : READ, byte, 0};
}

/* The table of the specification. The time is what passes before the step, in 1/10 ms. A round takes 32 after a reset. */

#define SW {0, {START, 0, 0}, 1, ""}
#define SR {0, {START, 1, 0}, 1, ""}
#define B(value) {0, {WRITE, value, 0}, 0, ""}
#define R(value) {0, {READ, 0, 0}, value, ""}
#define END {0, {STOP, 0, 0}, 0, ""}
#define PAUSE(clocks) {clocks, {TICK, 0, 0}, 0, ""}
#define MESSAGES(kind, value, result, outputs) {0, {LIST, kind, value}, result, outputs}
#define PUT(a, high, low) SW, B(a), B(high), B(low)
#define AT_REGISTER(a) SW, B(a), SR
#define IS2(a, high, low) AT_REGISTER(a), R(high), R(low), R(0xff)
#define IS3(a, high, middle, low) AT_REGISTER(a), R(high), R(middle), R(low), R(0xff)
#define IS5(a) AT_REGISTER(a), R(0), R(0), R(0), R(0), R(0), R(0xff)

static const PartStep f01[] = {
	SR, R(0), R(0), R(0xff), IS2(1, 0xfb, 0x68), IS2(2, 0x10, 0), IS2(3, 0, 0), IS3(4, 0, 0, 0), IS3(5, 0, 0, 0), IS2(6, 0, 0),
	IS3(7, 0, 0, 0), IS3(8, 0, 0, 0), IS5(9), IS5(0x0a), IS2(0x0b, 0, 1), IS2(0x0c, 0x7f, 0xff), IS2(0x0d, 0x80, 0),
	IS2(0x0e, 0x7f, 0xff), IS2(0x0f, 0, 0), IS2(0x10, 0x7f, 0xff), IS2(0x11, 0xff, 0xff), IS2(0x12, 0, 0), IS2(0x3e, 0x54, 0x49),
	IS2(0x3f, 0x22, 0x81), IS2(0xff, 0, 0), END, R(0xff), MESSAGES(NO_LIST, 1, -1, ""), MESSAGES(NO_LIST, 0, 0, ""),
	MESSAGES(NO_DATA, 0x3e, -1, ""), SR, R(0x54), MESSAGES(EMPTY, 0, 0, ""), MESSAGES(EMPTY, 1, 0, ""),
	MESSAGES(WRITE_READ, 0x3f, 0, "b34 b129 b255 b255"), MESSAGES(WRITE_3, 0x341202, 0, ""), IS2(2, 0x12, 0x34)
};
static const PartStep f02[] = {
	PAUSE(31), IS3(5, 0, 0, 0), PAUSE(1), IS3(5, 0x14, 0, 0), IS3(4, 0, 0xc8, 0), IS2(6, 0x0c, 0x80), IS3(7, 0, 0xc8, 0),
	IS3(8, 0, 0x3e, 0x80), IS2(0x0b, 0, 3), IS2(0x0b, 0, 1)
};
#define ONES(a) PUT(a, 0xff, 0xff), B(0x55)
static const PartStep f03[] = {
	PUT(1, 0, 0), ONES(2), ONES(3), ONES(4), ONES(5), ONES(6), ONES(7), ONES(8), ONES(9), ONES(0x0a), ONES(0x0b), ONES(0x0c), ONES(0x0d),
	ONES(0x0e), ONES(0x0f), ONES(0x10), ONES(0x11), ONES(0x3e), PUT(0, 0x3f, 0xff), B(0x55), SW, B(0x0c), B(0), END, B(0), SR, B(0),
	IS2(0, 0x3f, 0xf0), IS2(2, 0x7f, 0xff), IS2(3, 0x3f, 0xff), IS3(4, 0, 0, 0), IS3(5, 0, 0, 0), IS2(6, 0, 0), IS3(7, 0, 0, 0),
	IS3(8, 0, 0, 0), IS5(9), IS5(0x0a), IS2(0x0b, 0xf0, 1), IS2(0x0c, 0xff, 0xff), IS2(0x0d, 0xff, 0xff), IS2(0x0e, 0x7f, 0xff),
	IS2(0x0f, 0x7f, 0xff), IS2(0x10, 0xff, 0xff), IS2(0x11, 0xff, 0xff), IS2(0x3e, 0x54, 0x49), ONES(0), IS2(0, 0, 0), IS2(2, 0x10, 0)
};
static const PartStep f04[] = {
	PUT(2, 0, 1), PUT(1, 0xfb, 0x68), PAUSE(32), IS2(0x0b, 2, 3), IS3(7, 0x7f, 0xff, 0xf0), PUT(0, 0x40, 0), IS2(0x0b, 0, 1),
	PAUSE(32), IS2(0x0b, 2, 3), PUT(1, 0, 0), IS2(0x0b, 2, 1), PUT(1, 0x70, 0), IS2(0x0b, 0, 1)
};
static const PartStep f05[] = {
	PUT(0, 0, 0x40), PUT(1, 0x1f, 0xc0), PAUSE(61), IS3(5, 0, 0, 0), PAUSE(1), IS3(5, 0x14, 0, 0), IS2(0x0b, 0, 3), PAUSE(1000),
	IS2(0x0b, 0, 1)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", FIXED, f01), PART_SCRIPT("F02", FIXED, f02), PART_SCRIPT("F03", FIXED, f03), PART_SCRIPT("F04", FIXED, f04),
	PART_SCRIPT("F05", FIXED, f05)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->step == 2)
AT(s02, f->step == 3)
AT(s03, f->step == 4 && f->left == 2 && size(f->p) == 3 && f->shot != 0)
AT(s04_wait, f->run && t < f->begun + f->wait)
AT(s04_round, f->run && t > f->begun + f->wait)
AT(s05, !f->run && (f->r[1] & MEASURES))
AT(s06, f->run && f->wait != clocks(f, 2000U * (f->r[0] >> 6)))

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04 wait", s04_wait}, {"S04 round", s04_round}, {"S05", s05}, {"S06", s06}
};

static std_bool always(const void *f) { (void)f; return TRUE; }
static std_bool runs(const void *f) { return ((const F *)f)->run; }
static std_bool shut(const void *f) { return !(((const F *)f)->r[1] & MEASURES); }
static std_bool reads(const void *f) { return ((const F *)f)->step == 4; }
static const PartBad bad[] = {
	{"C01", "reg[0]", 1, always}, {"C01", "reg[9]", 0, always}, {"C02", "running", 1, shut}, {"C03", "started", UINT64_MAX, runs},
	{"C04", "phase", 5, always}, {"C04", "remaining", 6, reads}, {"C04", "snapshot", 1ULL << 24, reads}
};

static const PartNeedless needless[] = {
	{"limit phase", "a step that does not exist would do nothing, but it is no state of the chip"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 0, 0, 1, 1, 2, 5, 20, 32, 300};
	static const char *const each[] = {"reg", NULL};
	const PartCheck check = {
		.name = "ina228", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start_f, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless), .each = each,
		.runs = 10 * CONFIG_COUNT, .steps = 400
	};
	return part_check_main(&check, argc, argv);
}
