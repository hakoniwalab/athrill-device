/* docs/design/state/ev3-uart-sensor.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "ev3_ports.h"
#include "athrill_protocol_uart.h"
#include "uart_flow.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, RX, RESET, QUERY, SAMPLE, SPEED, REJECT, ARRIVE };
enum { N1 = 1, N2 = 2, N3 = 4 };
enum { BREAK, ANNOUNCING, WAIT_ACK, RUNNING };
enum { COLOR, TURN, RANGE, SLOW_CLOCK, NO_FLOW, NO_PIN, NO_HOOK, OPEN, TOUCH, TURN_100, ODD_CLOCK };
enum { START_BAUD = 2400, DATA_BAUD = 57600 };

typedef AthrillDeviceEv3Sample Sample;
typedef struct {
	SensorKind kind;
	uint64 H;
	std_bool pin, flow, hook;
} P;

static P parameters(unsigned config)
{
	static const SensorKind kinds[] = {COLOUR, GYRO, ULTRASONIC, COLOUR, COLOUR, COLOUR, COLOUR, OPEN_PORT,
		TOUCH_1, GYRO, COLOUR};
	uint64 H = config == SLOW_CLOCK ? 1000000 : config == ODD_CLOCK ? 57601 : 300000000;
	return (P){kinds[config], H, config != NO_PIN, config != NO_FLOW, config != NO_HOOK};
}

/* The last entry at or before the requested clock, also for a late tick */
enum { DARK, TEN, TWENTY, THIRTY, HALF, LIGHT, BLACK, BLUE, GREEN, YELLOW, RED, WHITE, BROWN, RGB3, RGB4, RGB5,
	ANGLE, ANGLE_107, TURNED, BOTH, HIGH, LOW, FAR, NEAR, ECHO, ONE, TWO, FAIL };
static const Sample samples[] = {
	[DARK] = {0}, [TEN] = {.reflected = 10}, [TWENTY] = {.reflected = 20, .ambient = 20},
	[THIRTY] = {.reflected = 30}, [HALF] = {.reflected = 9.5, .ambient = 9.5},
	[LIGHT] = {.reflected = 50, .ambient = 100}, [BLACK] = {.red = .05},
	[BLUE] = {.blue = 1}, [GREEN] = {.green = 1}, [YELLOW] = {.red = 1, .green = 1}, [RED] = {.red = 1},
	[WHITE] = {.red = 1, .green = 1, .blue = 1}, [BROWN] = {.red = .4, .green = .4},
	[RGB3] = {.red = 1./1020, .green = 2./1020, .blue = 3./1020},
	[RGB4] = {.red = 1./1020, .green = 2./1020, .blue = 4./1020},
	[RGB5] = {.red = 1./1020, .green = 2./1020, .blue = 5./1020},
	[ANGLE] = {.angle = 100}, [ANGLE_107] = {.angle = 107}, [TURNED] = {.angle = 120}, [BOTH] = {.angle = 4660, .rate = -10},
	[HIGH] = {.angle = 40000, .rate = 500}, [LOW] = {.angle = -40000, .rate = -500},
	[FAR] = {.distance = 2.5}, [NEAR] = {.distance = 1}, [ECHO] = {.distance = INFINITY},
	[ONE] = {.distance = .001}, [TWO] = {.distance = .002}
};

typedef struct {
	uint64 time[512];
	uint8 value[512];
	unsigned count;
} Scene;

static const Sample *sample(const Scene *s, uint64 t)
{
	unsigned i = s->count;
	while (i && s->time[i - 1] > t) {
		i--;
	}
	unsigned v = i ? s->value[i - 1] : DARK;
	return v == FAIL ? NULL : &samples[v];
}

static void change(Scene *s, uint64 t, unsigned v)
{
	if (s->count == PART_COUNT(s->time)) {
		part_fail("too many changes");
	}
	s->time[s->count] = t;
	s->value[s->count++] = (uint8)v;
}

/* The model and what is around it */
typedef struct {
	P p;
	void *sensor;
	AthrillDeviceNode node;
	AthrillDeviceResourceOps resources;
	UartFlow flow;
	Scene scene;
	uint64 clock;
	std_bool restoring, pin, reject;
	int arriving;	/* the byte that comes while the next one is sent, or -1 */
	unsigned polls;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_ev3_uart_sensor_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 time_now(void *context)
{
	World *w = world_of(context);
	if (w->restoring) {
		part_fail("time read on restore");
	}
	return w->clock;
}

static uint64 frequency(void *context) { return world_of(context)->p.H; }
static std_bool restoring(void *context) { return world_of(context)->restoring; }

static sint32 port(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	(void)context;
	if (index || strcmp(name, "athrill,port")) {
		return -1;
	}
	*value = 3;
	return 0;
}

sint32 ev3_sensor_kind(const AthrillDeviceCreateArgs *args, unsigned port_number, SensorKind *kind)
{
	World *w = world_of(args->target);
	if (port_number != 3) {
		return -1;
	}
	*kind = w->p.kind;
	return 0;
}

static sint32 sample_at(void *context, uint64 t, Sample *value)
{
	World *w = world_of(context);
	/* A missing poll clock can cause thousands of reads in one call. */
	if (w->polls < 512) {
		part_output('s', t);
	}
	if (w->restoring || t > w->clock) {
		part_fail("unexpected sample");
	}
	w->polls++;
	const Sample *v = sample(&w->scene, t);
	if (!v) {
		return -1;
	}
	*value = *v;
	return 0;
}

sint32 ev3_source(const AthrillDeviceConnectArgs *args, Ev3Source *source)
{
	static const AthrillDeviceEv3InputOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.sample_at = sample_at
	};
	*source = (Ev3Source){&ops, world_of(args->context)};
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	if (!world_of(context)->p.pin || index || strcmp(name, "tx-gpios")) {
		return -1;
	}
	line->value = 30;
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	World *w = world_of(context);
	if (w->restoring || line.value != 30 || !w->p.pin) {
		part_fail("unexpected drive");
	}
	w->pin = level;
	part_output('g', level);
	return 0;
}

sint32 athrill_uart_peer_set_baud(const AthrillDeviceNode *node, uint32 baud)
{
	World *w = world_of(node->context);
	part_output('v', baud);
	if (w->restoring) {
		part_fail("baud set on restore");
	}
	if (!baud || baud > w->p.H) {
		return -1;
	}
	w->flow.baud = baud;
	return 0;
}

static sint32 send_byte(void *context, uint8 byte)
{
	World *w = world_of(context);
	part_output('u', byte);
	if (w->restoring) {
		part_fail("byte sent on restore");
	}
	if (w->arriving >= 0) {
		/* A controller that first runs up to now, and takes a byte of the EV3 on its way */
		uint8 arrived = (uint8)w->arriving;
		w->arriving = -1;
		(void)model->uart->receive_byte(w->sensor, arrived);
	}
	if (w->reject) {
		w->reject = FALSE;
		return -1;
	}
	return 0;
}

static void request_tick(void *context)
{
	if (world_of(context)->restoring) {
		part_fail("tick requested on restore");
	}
	part_wake();
	part_output('q', 1);
}

static void *open_world(unsigned config, std_bool restoring_now)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .restoring = restoring
	};
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_u32 = port};
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->restoring = restoring_now;
	w->pin = TRUE;
	w->arriving = -1;
	if (config == TURN_100) {
		change(&w->scene, 0, ANGLE);
	}
	w->node = (AthrillDeviceNode){.matched_compatible = "lego,ev3-uart-sensor", .ops = &node, .context = w};
	w->resources = (AthrillDeviceResourceOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->resources),
		.get_gpio = gpio, .gpio_drive = drive, .uart_send = send_byte, .request_tick = w->p.hook ? request_tick : NULL
	};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	if (model->create(&create, &w->sensor) || model->connect(w->sensor, &connect)) {
		part_fail("the model does not start");
	}
	if (w->p.flow) {
		athrill_device_uart_line_ops(model->uart)->flow.bind(w->sensor, &w->flow);
	}
	if (model->reset(w->sensor)) {
		part_fail("reset failed");
	}
	w->restoring = FALSE;
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->sensor);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->sensor; }

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->scene = a->scene;
	b->clock = a->clock;
	b->flow = a->flow;
	b->pin = a->pin;
	b->reject = a->reject;
	b->arriving = a->arriving;
}

static uint64 query(uint32 baud, std_bool active)
{
	part_output('l', baud);
	part_output('b', active);
	return ((uint64)baud << 1) | (unsigned)active;
}

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	uint64 result = 0;
	w->clock = T;
	w->polls = 0;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult tick = {0};
		sint32 status = model->tick(w->sensor, T, &tick);
		unsigned contract = w->p.kind < COLOUR || status ? ATHRILL_DEVICE_TICK_NONE : ATHRILL_DEVICE_TICK_DEADLINE;
		if (!tick.can_skip || tick.contract != contract || (contract == ATHRILL_DEVICE_TICK_NONE &&
				tick.next_event_interval != PART_NO_CLOCK)) {
			part_fail("wrong tick contract");
		}
		result = status ? (uint64)(int64_t)status : tick.next_event_interval;
		break;
	}
	case RX:
		result = (uint64)(int64_t)model->uart->receive_byte(w->sensor, (uint8)e->a);
		break;
	case RESET:
		result = (uint64)(int64_t)model->reset(w->sensor);
		break;
	case SAMPLE:
		change(&w->scene, T, (unsigned)e->a);
		break;
	case SPEED:
		w->flow.baud = (uint32)e->a;
		break;
	case REJECT:
		w->reject = TRUE;
		break;
	case ARRIVE:
		w->arriving = (int)e->a;
		break;
	}
	if (w->polls > 512) {
		part_output('n', w->polls - 512);
	}
	AthrillDeviceUartLine line = athrill_device_uart_line_ops(model->uart)->line_state(w->sensor);
	uint64 value = query(line.baud, line.break_active);
	return e->op == QUERY ? value : result;
}

/* F, line by line */
#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) \
	X(D09) X(D10) X(D11) X(D12) X(D13) X(D14) X(M01) X(M02) X(M03) X(M04) X(M05) X(B01) X(B02) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) X(R10) X(R11) X(R12) X(R13) \
	X(R14) X(R15) X(R16) X(R17) X(R18)
PART_LINES(LINES);

/* O1. Modes in increasing order */
typedef struct {
	const char *name, *symbol;
	float lo, hi, scale;
	uint8 count, type, digits, decimals;
} Mode;

static const Mode colour[] = {
	{"COL-REFLECT", "pct", 0, 100, 1, 1, 0, 3, 0},
	{"COL-AMBIENT", "pct", 0, 100, 1, 1, 0, 3, 0},
	{"COL-COLOR", "col", 0, 8, 1, 1, 0, 1, 0},
	{"REF-RAW", "raw", 0, 1020, 1, 2, 1, 4, 0},
	{"RGB-RAW", "raw", 0, 1020, 1, 3, 1, 4, 0},
	{"COL-CAL", "raw", 0, 1020, 1, 4, 1, 4, 0}
};
static const Mode gyro[] = {
	{"GYRO-ANG", "deg", -32768, 32767, 1, 1, 1, 5, 0},
	{"GYRO-RATE", "d/s", -440, 440, 1, 1, 1, 4, 0},
	{"GYRO-FAS", "d/s", -440, 440, 1, 1, 1, 4, 0},
	{"GYRO-G&A", "deg", -32768, 32767, 1, 2, 1, 5, 0},
	{"GYRO-CAL", "raw", -32768, 32767, 1, 4, 1, 5, 0}
};
static const Mode ultrasonic[] = {
	{"US-DIST-CM", "cm", 0, 2550, .1f, 1, 1, 5, 1},
	{"US-DIST-IN", "inch", 0, 1003, .1f, 1, 1, 5, 1},
	{"US-LISTEN", "bin", 0, 1, 1, 1, 0, 1, 0},
	{"US-SI-CM", "cm", 0, 2550, .1f, 1, 1, 5, 1},
	{"US-SI-IN", "inch", 0, 1003, .1f, 1, 1, 5, 1},
	{"US-DC-CM", "cm", 0, 2550, .1f, 1, 1, 5, 1},
	{"US-DC-IN", "inch", 0, 1003, .1f, 1, 1, 5, 1}
};

typedef struct {
	P p;
	const Mode *desc;
	unsigned modes, phase, mode, i;
	uint64 due, watch, poll, r;
	uint8 out[10], last[8], rx[33];
	unsigned nout, length, nrx, written;
	std_bool force, repeat;
	double zero;
	/* P and worked out */
	Scene scene;
	uint8 plan[361];
	unsigned first[7], size, known, peer;
	int arriving;
	std_bool settled, started;
	unsigned polls;
	uint64 clock;
} F;

static unsigned n(uint8 h) { return 1U << ((h >> 3) & 7U); }
static unsigned baud(const F *f) { return f->phase == RUNNING ? DATA_BAUD : START_BAUD; }
static unsigned start_of(const F *f) { return f->mode + 1 == f->modes ? 0 : f->first[f->mode]; }
static unsigned end_of(const F *f) { return f->mode ? f->first[f->mode - 1] : f->size; }
static unsigned length(const Mode *m) { return m->count * (m->type + 1U); }
static uint64 ms(const F *f, unsigned x) { return (x * f->p.H + 999) / 1000; }

static uint8 check(const uint8 *s, unsigned size)
{
	uint8 c = 0xff;
	for (unsigned j = 0; j < size; j++) {
		c ^= s[j];
	}
	return c;
}

static unsigned message(uint8 *to, unsigned k, unsigned m, unsigned j, const void *s, unsigned size)
{
	unsigned h = k | m;
	while (n((uint8)h) < size) {
		h += 8;
	}
	unsigned p = 0;
	to[p++] = (uint8)h;
	if (k == 0x80) {
		to[p++] = (uint8)j;
	}
	memcpy(to + p, s, size);
	memset(to + p + size, 0, n((uint8)h) - size);
	p += n((uint8)h);
	to[p] = check(to, p);
	return p + 1;
}

static void binary32(uint8 *to, float value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	for (unsigned j = 0; j < 4; j++) {
		to[j] = (uint8)(bits >> (8U * j));
	}
}

static void plan(F *f, uint8 type)
{
	const uint8 modes[] = {(uint8)(f->modes - 1), 2}, speed[] = {0, 0xe1, 0, 0};
	uint8 *p = f->plan;
	p += message(p, 0x40, 0, 0, &type, 1);
	p += message(p, 0x40, 1, 0, modes, 2);
	p += message(p, 0x40, 2, 0, speed, 4);
	for (unsigned m = f->modes; m--;) {
		const Mode *d = &f->desc[m];
		uint8 range[8], format[] = {d->count, d->type, d->digits, d->decimals};
		f->first[m] = (unsigned)(p - f->plan);
		p += message(p, 0x80, m, 0, d->name, (unsigned)strlen(d->name));
		binary32(range, d->lo);
		binary32(range + 4, d->hi);
		p += message(p, 0x80, m, 1, range, 8);
		binary32(range, d->lo * d->scale);
		binary32(range + 4, d->hi * d->scale);
		p += message(p, 0x80, m, 3, range, 8);
		p += message(p, 0x80, m, 4, d->symbol, (unsigned)strlen(d->symbol));
		p += message(p, 0x80, m, 0x80, format, 4);
	}
	*p++ = 4;
	f->size = (unsigned)(p - f->plan);
}

static int R(double x)
{
	return x < -32768 ? -32768 : x > 32767 ? 32767 : (int)round(x);
}

static int number(const Sample *s)
{
	double r = s->red, g = s->green, b = s->blue;
	double p = fmax(fmax(r, g), b);
	if (!p) {
		return 0;
	}
	if (p < .1) {
		return 1;
	}
	if (fmin(fmin(r, g), b) >= .8 * p) {
		return 6;
	}
	if (b == p) {
		return 2;
	}
	if (r >= .6 * p && g >= .6 * p && b < .6 * p) {
		return p < .5 ? 7 : 4;
	}
	return g > r ? 3 : 5;
}

/* O2, O3. D2 leaves the two calibrations and listen at zero. */
static uint64 packed(const F *f, const Sample *s, uint8 *v)
{
	unsigned m = f->mode;
	const Mode *d = &f->desc[m];
	int a[4] = {0};
	uint64 span = ms(f, 1);
	if (f->p.kind == COLOUR) {
		switch (m) {
		case 0: a[0] = R(s->reflected); break;
		case 1: a[0] = R(s->ambient); break;
		case 2: a[0] = number(s); break;
		case 3:
			a[0] = R(s->reflected * 1020 / 100);
			a[1] = R(s->ambient * 1020 / 100);
			break;
		case 4:
			a[0] = R(s->red * 1020);
			a[1] = R(s->green * 1020);
			a[2] = R(s->blue * 1020);
			break;
		}
	} else if (f->p.kind == GYRO) {
		int angle = R(s->angle - f->zero), rate = R(fmax(-440, fmin(440, s->rate)));
		if (m == 0 || m == 3) {
			a[0] = angle;
		}
		if (m == 1 || m == 2 || m == 3) {
			a[m == 3] = rate;
		}
	} else if (m != 2) {
		int mm = s->distance >= 2.55 ? 2550 : R(s->distance * 1000);
		/* N2. The name of the mode tells the unit. The code takes inches for every odd mode. */
		std_bool inches = (f->known & N2) ? m % 2 != 0 : m == 1 || m == 4 || m == 6;
		a[0] = inches ? R(mm / 2.54) : mm;
		/* N3. O3 and F15 give 1003 at the limit. The code rounds to 1004. */
		if (inches && mm == 2550 && !(f->known & N3)) {
			a[0] = 1003;
		}
		unsigned us = 6 * mm < 1000 ? 1000U : (unsigned)(6 * mm);
		span = (us * f->p.H + 999999) / 1000000;
	}
	for (unsigned j = 0; j < d->count; j++) {
		*v++ = (uint8)a[j];
		if (d->type) {
			*v++ = (uint8)((uint16)a[j] >> 8);
		}
	}
	return span;
}

static void Z(F *f, uint64 t, std_bool timeout)
{
	L(Z01);
	f->phase = BREAK;
	part_output('v', f->peer = START_BAUD);
	f->due = t + ms(f, 500);
	L(Z02);
	f->watch = f->poll = PART_NO_CLOCK;
	f->nout = f->length = f->nrx = 0;
	f->repeat = f->force = FALSE;
	L(Z03);
	f->zero = 0;
	if (f->p.kind == GYRO && !timeout && !(f->known & N1)) {
		const Sample *s = sample(&f->scene, t);
		if (s) {
			f->zero = s->angle;
		}
	}
	L(Z04);
	if (f->p.pin) {
		part_output('g', 0);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){.p = parameters(config), .arriving = -1};
	if (config == TURN_100) {
		change(&f->scene, 0, ANGLE);
	}
	switch (f->p.kind) {
	case COLOUR:
		f->desc = colour;
		f->modes = PART_COUNT(colour);
		plan(f, 29);
		break;
	case GYRO:
		f->desc = gyro;
		f->modes = PART_COUNT(gyro);
		plan(f, 32);
		break;
	case ULTRASONIC:
		f->desc = ultrasonic;
		f->modes = PART_COUNT(ultrasonic);
		plan(f, 30);
		break;
	default:
		f->due = f->poll = f->watch = PART_NO_CLOCK;
		return;
	}
	Z(f, 0, FALSE);
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = f->due < f->watch ? f->due : f->watch;
	return next < f->poll ? next : f->poll;
}

static std_bool fits(const F *f)
{
	return !f->p.flow || (f->peer >= 97 * baud(f) / 100 && f->peer <= 103 * baud(f) / 100);
}

static void B01(F *f, uint64 t)
{
	L(B01);
	uint64 parts = 10 * f->p.H + f->r;
	f->due = t + parts / baud(f);
	f->r = parts % baud(f);
}

static void B02(F *f, uint64 t)
{
	L(B02);
	f->nout = message(f->out, 0xc0, f->mode, 0, f->last, f->length);
	f->written = f->nout;
	f->repeat = FALSE;
	B01(f, t);
}

static std_bool M(F *f, uint64 t)
{
	L(M01);
	if (f->polls++ < 512) {
		part_output('s', t);
	}
	const Sample *s = sample(&f->scene, t);
	if (!s) {
		return FALSE;
	}
	L(M02);
	uint8 v[8];
	uint64 span = packed(f, s, v);
	unsigned len = length(&f->desc[f->mode]);
	if (f->force || f->length != len || memcmp(f->last, v, len)) {
		L(M03);
		memcpy(f->last, v, len);
		f->length = len;
		f->force = FALSE;
		f->repeat = TRUE;
	}
	L(M04); f->poll = t + span;
	if (f->repeat && f->due == PART_NO_CLOCK) {
		L(M05); B02(f, t);
	}
	return TRUE;
}

static uint64 receive(F *f, uint8 b, uint64 T);

static std_bool D(F *f, uint64 T)
{
	uint64 t;
	while ((t = due(f)) <= T && t != PART_NO_CLOCK) {
		L(D01);
		if (t == f->watch) {
			L(D02); Z(f, t, TRUE);
			continue;
		}
		if (t == f->poll) {
			L(D03);
			if (!M(f, t)) {
				return FALSE;
			}
			continue;
		}
		if (f->phase == BREAK || (f->phase == ANNOUNCING && !f->nout && f->i == end_of(f))) {
			if (f->phase == BREAK) {
				L(D04);
				if (f->p.pin) {
					part_output('g', 1);
				}
				f->mode = f->modes - 1;
			} else {
				L(D05);
			}
			L(D06);
			f->phase = ANNOUNCING;
			f->i = start_of(f);
			f->r = 2399;
			B01(f, t);
			continue;
		}
		L(D07);
		uint8 b;
		if (f->phase == ANNOUNCING) {
			b = f->plan[f->i++];
		} else {
			b = f->out[0];
			memmove(f->out, f->out + 1, --f->nout);
		}
		if (f->phase == ANNOUNCING ? f->i < end_of(f) : f->nout != 0) {
			L(D08); B01(f, t);
		} else {
			L(D09); f->due = PART_NO_CLOCK;
			if (f->phase == ANNOUNCING && f->mode) {
				L(D10);
				f->mode--;
				f->i = end_of(f);
				f->due = t + ms(f, 10);
			} else if (f->phase == ANNOUNCING) {
				L(D11);
				f->phase = WAIT_ACK;
				f->watch = t + ms(f, 80);
			} else if (f->repeat) {
				L(D12); B02(f, t);
			}
		}
		if (fits(f)) {
			L(D13); part_output('u', b);
			if (f->arriving >= 0) {
				uint8 arrived = (uint8)f->arriving;
				f->arriving = -1;
				if (D(f, T)) {
					(void)receive(f, arrived, T);
				}
			}
		}
	}
	return TRUE;
}

static std_bool command(F *f, uint8 b, uint64 T)
{
	unsigned size = f->nrx;
	L(R11); f->nrx = 0;
	if (b != check(f->rx, size)) {
		L(R12);
		return TRUE;
	}
	uint8 h = f->rx[0], v = f->rx[1];
	if (h == 0x43 && v < f->modes) {
		L(R13); f->mode = v; f->force = TRUE;
		L(R14); f->repeat = FALSE; f->length = 0; f->poll = T;
		return TRUE;
	}
	if ((h & 0xc7) != 0x44 || f->p.kind != GYRO || (v != 0 && v != 1 && v != 0x11)) {
		L(R15);
		return TRUE;
	}
	L(R16);
	part_output('s', T);
	const Sample *s = sample(&f->scene, T);
	if (!s) {
		return FALSE;
	}
	L(R17); f->zero = s->angle; f->force = TRUE;
	return TRUE;
}

static uint64 receive(F *f, uint8 b, uint64 T)
{
	if (!fits(f)) {
		L(R01);
		return 0;
	}
	if (f->phase == WAIT_ACK && b == 4) {
		L(R02);
		f->phase = RUNNING;
		f->mode = 0;
		part_output('v', f->peer = DATA_BAUD);
		f->r = 57599;
		L(R03);
		f->watch = T + ms(f, 1000);
		f->poll = T;
		f->force = TRUE;
	} else if (f->phase != RUNNING) {
		L(R04);
		return 0;
	} else if (!f->nrx && b == 2) {
		L(R05); f->watch = T + ms(f, 1000);
		if (f->length) {
			L(R06); f->repeat = TRUE;
			if (f->due == PART_NO_CLOCK) {
				B02(f, T);
			}
		}
		L(R07);
	} else if (!f->nrx) {
		if ((b & 0xc0) != 0x40 || n(b) > 32) {
			L(R08);
			return 0;
		}
		L(R09); f->rx[f->nrx++] = b;
	} else if (f->nrx < 1 + n(f->rx[0])) {
		L(R10); f->rx[f->nrx++] = b;
	} else if (!command(f, b, T)) {
		return (uint64)-1;
	}
	L(R18);
	if (f->p.hook) {
		part_output('q', 1);
	}
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->clock = T;
	f->polls = 0;
	f->settled = FALSE;
	if (!f->started && (known & N1)) {
		f->zero = 0;
	}
	f->started = TRUE;
	uint64 result = 0;
	if (!f->modes) {
		result = e->op == TICK ? PART_NO_CLOCK : 0;
	} else if (e->op == RESET) {
		Z(f, T, FALSE);
	} else if (e->op == SAMPLE) {
		change(&f->scene, T, (unsigned)e->a);
	} else if (e->op == ARRIVE) {
		f->arriving = (int)e->a;
	} else if (e->op == SPEED) {
		f->peer = (unsigned)e->a;
	} else if (e->op == TICK || e->op == RX) {
		if (!D(f, T)) {
			result = (uint64)-1;
		} else if (e->op == RX) {
			result = receive(f, (uint8)e->a, T);
		} else {
			L(D14);
			result = due(f) - T;
			f->settled = TRUE;
		}
	}
	if (f->polls > 512) {
		part_output('n', f->polls - 512);
	}
	uint64 value = query(f->modes ? baud(f) : 0, f->modes && f->phase == BREAK);
	return e->op == QUERY ? value : result;
}

static std_bool announcing(const F *f)
{
	return f->phase == ANNOUNCING && f->i < end_of(f);
}

static uint64 bits(double value)
{
	uint64 b;
	memcpy(&b, &value, sizeof(b));
	return b;
}

/* The code saves only the suffix, with its offset in the original word. */
static void x(const void *context, PartX *to)
{
	const F *f = context;
	if (!f->modes) {
		return;
	}
	std_bool live = f->phase == RUNNING, sending = announcing(f);
	part_x(to, "line.baud", baud(f));
	part_x(to, "line.break_active", f->phase == BREAK);
	part_x(to, "phase", f->phase);
	part_x(to, "due", f->due);
	if (live || sending) {
		part_x(to, "remainder", f->r);
	} else {
		part_x_any(to, "remainder");
	}
	part_x(to, "watchdog", f->watch);
	part_x(to, "measure_due", f->poll);
	if (live || f->phase == ANNOUNCING) {
		part_x(to, "mode", f->mode);
	} else {
		part_x_any(to, "mode");
	}
	unsigned written = sending ? end_of(f) - start_of(f) : f->nout ? f->written : 0;
	unsigned sent = sending ? f->i - start_of(f) : written - f->nout;
	part_x(to, "written", written);
	part_x(to, "sent", sent);
	for (unsigned j = sent; j < written; j++) {
		part_x(to, "output", sending ? f->plan[start_of(f) + j] : f->out[j - sent]);
	}
	if (f->nrx) {
		part_x(to, "expected", 2 + n(f->rx[0]));
	} else {
		part_x_any(to, "expected");
	}
	part_x(to, "received", f->nrx);
	for (unsigned j = 0; j < f->nrx; j++) {
		part_x(to, "command", f->rx[j]);
	}
	part_x(to, "length", f->length);
	for (unsigned j = 0; j < f->length; j++) {
		part_x(to, "last", f->last[j]);
	}
	part_x(to, "repeat", f->repeat);
	part_x(to, "force", f->force);
	part_x(to, "zero", bits(f->zero));
}

#define UNCHECKED " accepted by the state function"

static uint64 gcd(uint64 a, uint64 b)
{
	while (b) {
		uint64 r = a % b;
		a = b;
		b = r;
	}
	return a;
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	if (!f->modes) {
		return;
	}
	uint64 phase = V("phase"), m = V("mode"), written = V("written"), sent = V("sent");
	uint64 d = V("due"), w = V("watchdog"), p = V("measure_due"), r = V("remainder");
	uint64 len = V("length"), rx = V("received"), zero = V("zero");
	std_bool live = phase == RUNNING, wait = phase == WAIT_ACK, announce = phase == ANNOUNCING;
	PART_CHECK(phase <= RUNNING && m < f->modes, "C01");
	if (announce && m < f->modes) {
		unsigned begin = m + 1 == f->modes ? 0 : f->first[m];
		unsigned end = m ? f->first[m - 1] : f->size;
		PART_CHECK(written ? written == end - begin && sent < written : m + 1 < f->modes, "C01" UNCHECKED);
	}
	PART_CHECK(V("line.baud") == (live ? DATA_BAUD : START_BAUD) && V("line.break_active") == (phase == BREAK),
		"line" UNCHECKED);
	PART_CHECK((w != PART_NO_CLOCK) == (wait || live), "C02" UNCHECKED);
	if (!live) {
		PART_CHECK((d == PART_NO_CLOCK) == wait && p == PART_NO_CLOCK && (announce || !written) &&
			!len && !rx && !V("repeat") && !V("force") && !zero, "C02" UNCHECKED);
	} else {
		PART_CHECK((d != PART_NO_CLOCK) == (sent < written) && written - sent <= 10 && p != PART_NO_CLOCK,
			"C03" UNCHECKED);
		PART_CHECK(!len || (m < f->modes && len == length(&f->desc[m])), "C03" UNCHECKED);
		PART_CHECK(!V("repeat") || (len && written > sent), "C04" UNCHECKED);
		PART_CHECK(len || V("force"), "C04" UNCHECKED);
		uint64 g = gcd(10 * f->p.H, DATA_BAUD);
		PART_CHECK(r < DATA_BAUD && r % g == g - 1, "C07" UNCHECKED);
	}
	if (rx) {
		uint8 h = (uint8)V("command[0]");
		PART_CHECK((h & 0xc0) == 0x40 && n(h) <= 32 && rx <= 1 + n(h) && V("expected") == 2 + n(h),
			"C05" UNCHECKED);
	}
	PART_CHECK(!f->settled || (d > T && p > T && w > T), "C06" UNCHECKED);
	PART_CHECK((zero & UINT64_C(0x7ff0000000000000)) != UINT64_C(0x7ff0000000000000), "finite zero" UNCHECKED);
	if (announce && written && m < f->modes && sent < written) {
		unsigned begin = m + 1 == f->modes ? 0 : f->first[m];
		uint64 k = (sent + 1) * 10 * f->p.H;
		PART_CHECK(r == (2399 + k) % 2400, "announce r" UNCHECKED);
		PART_CHECK(V("output[0]") == f->plan[begin + sent], "plan" UNCHECKED);
	}
#undef V
}

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	static const unsigned speeds[] = {0, 2327, 2328, 2400, 2472, 2473, 55871, 55872, 57600, 59328, 59329};
	static const unsigned bytes[] = {0, 2, 2, 4, 0x43, 0x44, 0x4c, 0x6c, 0x74, 0x7c, 0x80, 0xc0};
	unsigned k = part_random(random, 100);
	if (k < 3) {
		return (PartEvent){RESET, 0, 0};
	}
	if (k < 7) {
		return (PartEvent){SPEED, PART_PICK(random, speeds), 0};
	}
	if (k < 10) {
		return (PartEvent){REJECT, 0, 0};
	}
	if (k < 12) {
		return (PartEvent){ARRIVE, f->phase == WAIT_ACK || f->phase == ANNOUNCING ? 4U : 2U, 0};
	}
	if (k < 14) {
		return (PartEvent){QUERY, 0, 0};
	}
	if (k < 30) {
		return (PartEvent){SAMPLE, part_random(random, FAIL + 1), 0};
	}
	if (f->phase == WAIT_ACK) {
		return (PartEvent){RX, 4, 0};
	}
	if (f->phase != RUNNING && k < 80) {
		return (PartEvent){TICK, 0, 0};
	}
	if (f->nrx && k < 80) {
		unsigned b = f->nrx == 1 + n(f->rx[0]) ? check(f->rx, f->nrx) : part_random(random, 8);
		return (PartEvent){RX, b, 0};
	}
	return k < 60 ? (PartEvent){RX, PART_PICK(random, bytes), 0} : (PartEvent){TICK, 0, 0};
}

/* The last two outputs are the line query. */
#define BREAK_LINE "l2400 b1"
#define SLOW "l2400 b0"
#define FAST "l57600 b0"
#define T_(wait, interval, out) {wait, {TICK, 0, 0}, interval, out}
#define A_(wait, interval, out) T_(wait, interval, out SLOW)
#define L_(wait, interval, out) T_(wait, interval, out FAST)
#define R_(wait, byte, out) {wait, {RX, byte, 0}, 0, out}
#define B_(wait, byte) R_(wait, byte, "q1 " FAST)
#define SET(wait, value) {wait, {SAMPLE, value, 0}, 0, NULL}
#define RATE(value) {0, {SPEED, value, 0}, 0, NULL}
#define RESET_(wait) {wait, {RESET, 0, 0}, 0, "v2400 g0 " BREAK_LINE}
#define ACK_(wait) R_(wait, 4, "v57600 q1 " FAST)
#define SELECT_(wait, m, c) B_(wait, 0x43), B_(0, m), B_(0, c)
#define C_START T_(565000000, 24000000, NULL)
#define G_START T_(483250000, 24000000, NULL)
#define U_START T_(619250000, 24000000, NULL)
#define C_LIVE C_START, ACK_(0)
#define G_LIVE G_START, ACK_(0)
#define U_LIVE U_START, ACK_(0)

static const PartStep f01[] = {
	RESET_(0), T_(75000000, 75000000, BREAK_LINE), T_(74999999, 1, BREAK_LINE), A_(1, 1250000, "g1 "), A_(875000, 375000, ""),
	A_(375000, 1250000, "u64 ")
};

static const PartStep f02c[] = {
	A_(166250000, 1250000, "g1 u64 u29 u162 u73 u5 u2 u177 u82 u0 u225 u0 u0 u76 ")
};
static const PartStep f02g[] = {
	A_(166250000, 1250000, "g1 u64 u32 u159 u73 u4 u2 u176 u82 u0 u225 u0 u0 u76 ")
};
static const PartStep f02u[] = {
	A_(166250000, 1250000, "g1 u64 u30 u161 u73 u6 u2 u178 u82 u0 u225 u0 u0 u76 ")
};

static const PartStep f03[] = {
	T_(166250000, 1250000, NULL), A_(1250000, 1250000, "u157 "),
	A_(12500000, 1250000, "u0 u67 u79 u76 u45 u67 u65 u76 u0 u65 "),
	T_(45000000, 3000000, NULL), A_(3000000, 1250000, ""), A_(1250000, 1250000, "u156 ")
};
static const PartStep f04[] = {
	T_(518750000, 1250000, NULL),
	A_(46250000, 24000000, "u152 u1 u0 u0 u0 u0 u0 u0 u200 u66 u236 u152 u3 u0 u0 u0 u0 u0 u0 u200 u66 u238 "
		"u144 u4 u112 u99 u116 u0 u12 u144 u128 u1 u0 u3 u0 u237 u4 ")
};

/* F05. Literal bytes by block, including padding and check. */
#define C_HEAD "g1 u64 u29 u162 u73 u5 u2 u177 u82 u0 u225 u0 u0 u76 "
#define G_HEAD "g1 u64 u32 u159 u73 u4 u2 u176 u82 u0 u225 u0 u0 u76 "
#define U_HEAD "g1 u64 u30 u161 u73 u6 u2 u178 u82 u0 u225 u0 u0 u76 "
#define PAD4 "u0 u0 u0 u0 "
#define RAW "u0 u0 u0 u0 u0 u0 u127 u68 "
#define PCT "u0 u0 u0 u0 u0 u0 u200 u66 "
#define RANGES(h, values, raw, si) h "u1 " values raw h "u3 " values si
#define RAW_UNIT "u4 u114 u97 u119 u0 "
#define PCT_UNIT "u4 u112 u99 u116 u0 "
#define FORMAT "u128 "
#define C5 "u157 u0 u67 u79 u76 u45 u67 u65 u76 u0 u65 " RANGES("u157 ", RAW, "u88 ", "u90 ") \
	"u149 " RAW_UNIT "u10 u149 " FORMAT "u4 u1 u4 u0 u235 "
#define C4 "u156 u0 u82 u71 u66 u45 u82 u65 u87 u0 u93 " RANGES("u156 ", RAW, "u89 ", "u91 ") \
	"u148 " RAW_UNIT "u11 u148 " FORMAT "u3 u1 u4 u0 u237 "
#define C3 "u155 u0 u82 u69 u70 u45 u82 u65 u87 u0 u92 " RANGES("u155 ", RAW, "u94 ", "u92 ") \
	"u147 " RAW_UNIT "u12 u147 " FORMAT "u2 u1 u4 u0 u235 "
#define C2 "u162 u0 u67 u79 u76 u45 u67 u79 u76 u79 u82 u0 u0 u0 u0 u0 u0 u0 u109 " \
	RANGES("u154 ", "u0 u0 u0 u0 u0 u0 u0 u65 ", "u37 ", "u39 ") \
	"u146 u4 u99 u111 u108 u0 u9 u146 " FORMAT "u1 u0 u1 u0 u237 "
#define C1 "u161 u0 u67 u79 u76 u45 u65 u77 u66 u73 u69 u78 u84 u0 u0 u0 u0 u0 u107 " \
	RANGES("u153 ", PCT, "u237 ", "u239 ") "u145 " PCT_UNIT "u13 u145 " FORMAT "u1 u0 u3 u0 u236 "
#define C0 "u160 u0 u67 u79 u76 u45 u82 u69 u70 u76 u69 u67 u84 u0 u0 u0 u0 u0 u125 " \
	RANGES("u152 ", PCT, "u236 ", "u238 ") "u144 " PCT_UNIT "u12 u144 " FORMAT "u1 u0 u3 u0 u237 u4 "

static const PartStep f05c[] = {
	A_(225000000, 3000000, C_HEAD C5), A_(61750000, 3000000, C4), A_(61750000, 3000000, C3),
	A_(71750000, 3000000, C2), A_(71750000, 3000000, C1), A_(3000000, 1250000, ""), A_(70000000, 24000000, C0)
};
#define ANGLE_RANGE "u0 u0 u0 u199 u0 u254 u255 u70 "
#define RATE_RANGE "u0 u0 u220 u195 u0 u0 u220 u67 "
#define DEG "u4 u100 u101 u103 u0 "
#define DPS "u4 u100 u47 u115 u0 "
#define G4 "u156 u0 u71 u89 u82 u79 u45 u67 u65 u76 u3 " \
	RANGES("u156 ", ANGLE_RANGE, "u226 ", "u224 ") "u148 " RAW_UNIT "u11 u148 " FORMAT "u4 u1 u5 u0 u235 "
#define G3 "u155 u0 u71 u89 u82 u79 u45 u71 u38 u65 u106 " \
	RANGES("u155 ", ANGLE_RANGE, "u229 ", "u231 ") "u147 " DEG "u14 u147 " FORMAT "u2 u1 u5 u0 u234 "
#define G2 "u154 u0 u71 u89 u82 u79 u45 u70 u65 u83 u31 " \
	RANGES("u154 ", RATE_RANGE, "u228 ", "u230 ") "u146 " DPS "u81 u146 " FORMAT "u1 u1 u4 u0 u233 "
#define G1 "u161 u0 u71 u89 u82 u79 u45 u82 u65 u84 u69 u0 u0 u0 u0 u0 u0 u0 u114 " \
	RANGES("u153 ", RATE_RANGE, "u231 ", "u229 ") "u145 " DPS "u82 u145 " FORMAT "u1 u1 u4 u0 u234 "
#define G0 "u152 u0 u71 u89 u82 u79 u45 u65 u78 u71 u1 " \
	RANGES("u152 ", ANGLE_RANGE, "u230 ", "u228 ") "u144 " DEG "u13 u144 " FORMAT "u1 u1 u5 u0 u234 u4 "

static const PartStep f05g[] = {
	A_(225000000, 3000000, G_HEAD G4), A_(61750000, 3000000, G3), A_(61750000, 3000000, G2),
	A_(71750000, 3000000, G1), A_(63000000, 24000000, G0)
};
#define CM "u0 u0 u0 u0 u0 u96 u31 u69 "
#define SI_CM "u0 u0 u0 u0 u0 u0 u127 u67 "
#define INCH "u0 u0 u0 u0 u0 u192 u122 u68 "
#define SI_INCH "u0 u0 u0 u0 u154 u153 u200 u66 "
#define CM_UNIT "u4 u99 u109 "
#define IN_UNIT "u4 u105 u110 u99 u104 "
#define DIST "u128 u1 u1 u5 u1 "
#define U6 "u158 u0 u85 u83 u45 u68 u67 u45 u73 u78 u103 " \
	"u158 u1 " INCH "u158 u158 u3 " SI_INCH "u235 u150 " IN_UNIT "u97 u150 " DIST "u237 "
#define U5 "u157 u0 u85 u83 u45 u68 u67 u45 u67 u77 u109 " \
	"u157 u1 " CM "u89 u157 u3 " SI_CM "u93 u141 " CM_UNIT "u120 u149 " DIST "u238 "
#define U4 "u156 u0 u85 u83 u45 u83 u73 u45 u73 u78 u120 " \
	"u156 u1 " INCH "u156 u156 u3 " SI_INCH "u233 u148 " IN_UNIT "u99 u148 " DIST "u239 "
#define U3 "u155 u0 u85 u83 u45 u83 u73 u45 u67 u77 u118 " \
	"u155 u1 " CM "u95 u155 u3 " SI_CM "u91 u139 " CM_UNIT "u126 u147 " DIST "u232 "
#define U2 "u162 u0 u85 u83 u45 u76 u73 u83 u84 u69 u78 u0 u0 u0 u0 u0 u0 u0 u127 " \
	RANGES("u154 ", "u0 u0 u0 u0 u0 u0 u128 u63 ", "u219 ", "u217 ") \
	"u146 u4 u98 u105 u110 u0 u12 u146 " FORMAT "u1 u0 u1 u0 u237 "
#define U1 "u161 u0 u85 u83 u45 u68 u73 u83 u84 u45 u73 u78 u0 u0 u0 u0 u0 u0 u85 " \
	"u153 u1 " INCH "u153 u153 u3 " SI_INCH "u236 u145 " IN_UNIT "u102 u145 " DIST "u234 "
#define U0 "u160 u0 u85 u83 u45 u68 u73 u83 u84 u45 u67 u77 u0 u0 u0 u0 u0 u0 u93 " \
	"u152 u1 " CM "u92 u152 u3 " SI_CM "u88 u136 " CM_UNIT "u125 u144 " DIST "u235 u4 "

static const PartStep f05u[] = {
	A_(225000000, 3000000, U_HEAD U6), A_(59250000, 3000000, U5), A_(61750000, 3000000, U4),
	A_(59250000, 3000000, U3), A_(71750000, 3000000, U2), A_(71750000, 3000000, U1),
	A_(70500000, 24000000, U0)
};

static const PartStep f06[] = {
	R_(0, 4, BREAK_LINE), C_START, A_(23999999, 1, ""), ACK_(0), L_(0, 52084, "s588999999 ")
};
static const PartStep f06_timeout[] = {
	C_START, A_(23999999, 1, ""), T_(1, 150000000, "v2400 g0 " BREAK_LINE), A_(150000000, 1250000, "g1 ")
};
static const PartStep f06_expiry[] = {
	C_START, R_(24000000, 4, "v2400 g0 " BREAK_LINE), T_(0, 150000000, BREAK_LINE)
};

#define TEN_WORD "u192 u10 u53 "
#define TWENTY_WORD "u192 u20 u43 "
#define AMBIENT "u193 u20 u42 "
#define F07 C_LIVE, SET(0, TEN), L_(0, 52084, "s565000000 "), L_(52084, 52083, "u192 "), SET(47916, TWENTY), \
	L_(4167, 52083, "u10 "), L_(52083, 143750, "u53 "), L_(143750, 52084, "s565300000 "), \
	L_(52084, 52083, "u192 "), L_(52083, 52083, "u20 "), L_(52083, 143750, "u43 "), L_(143750, 300000, "s565600000 ")

static const PartStep f07[] = {F07};
static const PartStep f08[] = {
	F07, SET(89399999, THIRTY), T_(0, 1, NULL), B_(0, 2), L_(1, 52083, "s655000000 "),
	L_(156249, 52084, TWENTY_WORD), L_(156250, 287501, "u192 u30 s655300000 u33 "),
	T_(299687499, 1, NULL), T_(1, 150000000, "v2400 g0 " BREAK_LINE)
};
static const PartStep f09[] = {
	F07, SELECT_(100000, 1, 0xbc), SELECT_(0, 1, 0xbd), L_(0, 52084, "s565700000 "), L_(156250, 143750, AMBIENT)
};
static const PartStep f10[] = {
	C_LIVE, L_(0, 52084, "s565000000 "), B_(0, 0x4c), B_(0, 2), B_(0, 4), B_(0, 0xb5),
	B_(0, 0x4c), B_(0, 2), B_(0, 4), B_(0, 0xb4), B_(0, 0x44), B_(0, 4), B_(0, 0xbf),
	SELECT_(0, 7, 0xbb), B_(0, 0x40), B_(0, 2), B_(0, 0xbd),
	R_(0, 0, FAST), R_(0, 4, FAST), R_(0, 0x80, FAST), R_(0, 0xc0, FAST), R_(0, 0x74, FAST), R_(0, 0x7c, FAST)
};

#define WRITE_(wait, v, c, out) B_(wait, 0x44), B_(0, v), R_(0, c, out FAST)

#define G_100 G_LIVE, SET(0, ANGLE), L_(208334, 91666, "s483250000 u200 u100 u0 u83 ")
static const PartStep f11[] = {
	G_100, WRITE_(0, 0, 0xbb, "s483458334 q1 "), WRITE_(0, 1, 0xba, "s483458334 q1 "),
	WRITE_(0, 0x11, 0xaa, "s483458334 q1 "), B_(0, 0x4c), B_(0, 0x11), B_(0, 2), R_(0, 0xa0, "s483458334 q1 " FAST),
	WRITE_(0, 2, 0xb9, "q1 "), WRITE_(0, 0, 0xba, "q1 "), L_(91666, 52083, "s483550000 ")
};

/* A mode change with a fresh fraction after the two initial words. */

static const PartStep f12[] = {
	G_LIVE, L_(208334, 91666, "s483250000 u200 u0 u0 u55 "), B_(0, 2),
	L_(208333, 183333, "u200 s483550000 u0 u0 u55 "), B_(0, 2), L_(208333, 275000, "u200 u0 u0 s483850000 u55 "),
	SET(0, BOTH), SELECT_(0, 3, 0xbf), L_(0, 52084, "s483875000 "), L_(312500, 287500, "u211 u52 u18 u246 u255 s484175000 u3 ")
};
static const PartStep f12_angle[] = {
	G_LIVE, SET(0, HIGH), L_(208334, 91666, "s483250000 u200 u255 u127 u183 "), SET(0, LOW),
	L_(300000, 91666, "s483550000 u200 u0 u128 u183 ")
};

#define G_RATE G_LIVE, L_(208334, 91666, "s483250000 u200 u0 u0 u55 "), SET(0, HIGH)
static const PartStep f12_rate[] = {
	G_RATE, SELECT_(0, 1, 0xbd), L_(208333, 91667, "s483458334 u201 u184 u1 u143 "),
	SET(0, LOW), L_(300000, 91667, "s483758334 u201 u72 u254 u128 "),
	SET(0, HIGH), SELECT_(0, 2, 0xbe), L_(208334, 91666, "s483966667 u202 u184 u1 u140 "),
	SET(0, LOW), L_(299999, 91667, "s484266667 u202 u72 u254 u131 ")
};

#define RGB_FIRST "u220 u1 u0 u2 u0 u3 u0 u0 u0 u35 "
#define RGB_NEXT "u220 u1 u0 u2 u0 u4 u0 u0 u0 u36 "
#define RGB_LAST "u220 u1 u0 u2 u0 u5 u0 u0 u0 u37 "
#define C_RGB C_LIVE, R_(0, 2, "s565000000 q1 " FAST), L_(312500, 287500, "u192 u0 u63 u192 u0 s565300000 u63 "), \
	SET(0, RGB3), SELECT_(0, 4, 0xb8), L_(0, 52084, "s565312500 ")
static const PartStep f13[] = {
	C_RGB, SET(300000, RGB4), L_(0, 12500, "u220 u1 u0 u2 u0 s565612500 "),
	L_(220834, 52083, "u3 u0 u0 u0 u35 "), L_(79166, 25000, "u220 s565912500 "),
	L_(441667, 158333, "u1 u0 u2 u0 u4 u0 s566212500 u0 u0 u36 ")
};

static const PartStep f14[] = {
	U_LIVE, SET(0, FAR), L_(208334, 4291666, "s619250000 u200 u196 u9 u250 "), SET(91666, NEAR),
	L_(4200000, 52083, "s623750000 "), L_(208333, 1591667, "u200 u232 u3 u220 "),
	SET(1591667, ECHO), L_(208333, 4381667, "s625550000 u200 u246 u9 u200 ")
};

#define U_INIT U_LIVE, SET(0, ONE), L_(208334, 91666, "s619250000 u200 u1 u0 u54 ")
static const PartStep f15[] = {
	U_INIT, SELECT_(0, 3, 0xbf), L_(208333, 91667, "s619458334 u203 u1 u0 u53 "),
	SELECT_(0, 5, 0xb9), L_(208333, 91667, "s619666667 u205 u1 u0 u51 "),
	SELECT_(0, 2, 0xbe), L_(156250, 143750, "s619875000 u194 u0 u61 "),
	SET(0, ECHO), SELECT_(0, 1, 0xbd), L_(208334, 4381666, "s620031250 u201 u235 u3 u222 "),
	SELECT_(0, 4, 0xb8), L_(208333, 4381667, "s620239584 u204 u235 u3 u219 "),
	SELECT_(0, 6, 0xba), L_(208333, 4381667, "s620447917 u206 u235 u3 u217 ")
};
static const PartStep f15_short[] = {
	U_INIT, SELECT_(0, 1, 0xbd), L_(208333, 91667, "s619458334 u201 u0 u0 u54 "),
	SET(0, TWO), L_(300000, 91667, "s619758334 u201 u1 u0 u55 ")
};
static const PartStep f16[] = {
	C_LIVE, SET(0, TEN), R_(100000, 2, "s565000000 u192 q1 " FAST), R_(20000, 2, "u10 q1 " FAST),
	L_(192500, 287500, "u53 u192 u10 s565300000 u53 ")
};

static const PartStep f17[] = {
	A_(500000, 4167, "g1 "), A_(4167, 4167, "u64 "), A_(4167, 4166, "u29 "), A_(4166, 4167, "u162 "),
	T_(1370836, 80000, NULL), ACK_(0), SET(0, TEN), L_(0, 174, "s1883336 "),
	L_(174, 174, "u192 "), L_(174, 173, "u10 "), L_(173, 479, "u53 ")
};

#define EDGE_SLOW RATE(2327), A_(1250000, 1250000, ""), RATE(2328), A_(1250000, 1250000, "u29 "), \
	RATE(2472), A_(1250000, 1250000, "u162 "), RATE(2473), A_(1250000, 1250000, "")
#define EDGE_FAST RATE(55871), R_(0, 2, FAST), L_(52084, 52083, ""), RATE(55872), B_(0, 2), \
	L_(52083, 52083, "u10 "), RATE(59328), B_(0, 2), L_(52083, 52084, "u53 "), RATE(59329), \
	R_(0, 2, FAST), L_(52084, 52083, "")
static const PartStep f18[] = {
	A_(150000000, 1250000, "g1 "), EDGE_SLOW, RATE(2400), T_(410000000, 24000000, NULL),
	RATE(2327), R_(0, 4, SLOW), RATE(2473), R_(0, 4, SLOW), RATE(2328), ACK_(0),
	SET(0, TEN), L_(0, 52084, "s565000000 "), EDGE_FAST, RATE(0), R_(0, 2, FAST),
	L_(52083, 39583, ""), RATE(57600), L_(52083, 287500, "s565300000 u53 ")
};
static const PartStep f18_high[] = {C_START, RATE(2472), ACK_(0)};
static const PartStep f18_unbound[] = {
	A_(150000000, 1250000, "g1 "), RATE(0), A_(1250000, 1250000, "u64 "), T_(413750000, 24000000, NULL),
	RATE(0), ACK_(0), SET(0, TEN), RATE(0), L_(0, 52084, "s565000000 "), B_(0, 2),
	L_(312500, 287500, TEN_WORD "u192 u10 s565300000 u53 ")
};
static const PartStep f19[] = {
	C_LIVE, SET(0, TEN), L_(0, 52084, "s565000000 "), SET(120000, TWENTY), L_(0, 36250, "u192 u10 "), SELECT_(0, 1, 0xbd),
	L_(0, 36250, "s565120000 "), L_(36250, 52084, "u53 "), L_(156250, 107500, AMBIENT)
};

#define ZEROS B_(0, 0), B_(0, 0), B_(0, 0), B_(0, 0), B_(0, 0)
static const PartStep f20[] = {
	G_100, B_(0, 0x6c), ZEROS, ZEROS, ZEROS, ZEROS, ZEROS, ZEROS, B_(0, 0), B_(0, 0),
	R_(0, 0x93, "s483458334 q1 " FAST), L_(91666, 52083, "s483550000 ")
};
static const PartStep f21[] = {
	C_LIVE, SET(0, TEN), L_(156250, 143750, "s565000000 " TEN_WORD), T_(299843749, 1, NULL),
	R_(1, 2, "v2400 g0 " BREAK_LINE)
};
static const PartStep f21_now[] = {
	C_LIVE, SET(0, TEN), R_(0, 2, "s565000000 q1 " FAST), L_(312500, 287500, TEN_WORD "u192 u10 s565300000 u53 ")
};
static const PartStep f22[] = {
	C_LIVE, SET(0, HALF), L_(156250, 143750, "s565000000 " TEN_WORD),
	SELECT_(0, 1, 0xbd), L_(156250, 143750, "s565156250 u193 u10 u52 "),
	SET(0, LIGHT), SELECT_(0, 3, 0xbf), L_(312500, 287500, "s565312500 u211 u254 u1 u252 u3 s565612500 u44 "),
	SET(0, DARK), SELECT_(0, 2, 0xbe), L_(156250, 143750, "s565625000 u194 u0 u61 "),
	SET(0, BLACK), L_(300000, 143750, "s565925000 u194 u1 u60 "),
	SET(0, BLUE), L_(300000, 143750, "s566225000 u194 u2 u63 "),
	SET(0, GREEN), L_(300000, 143750, "s566525000 u194 u3 u62 "),
	SET(0, YELLOW), L_(300000, 143750, "s566825000 u194 u4 u57 "),

	SET(0, RED), L_(300000, 143750, "s567125000 u194 u5 u56 "),
	SET(0, WHITE), L_(300000, 143750, "s567425000 u194 u6 u59 "),
	SET(0, BROWN), L_(300000, 143750, "s567725000 u194 u7 u58 "),
	SELECT_(0, 5, 0xb9), L_(520834, 79166, "s567881250 u221 " PAD4 "s568181250 " PAD4 "u34 ")
};
static const PartStep f22_cal[] = {
	G_LIVE, L_(208334, 91666, "s483250000 u200 u0 u0 u55 "), SELECT_(0, 4, 0xb8),
	L_(520833, 79167, "s483458334 u220 " PAD4 "s483758334 " PAD4 "u35 ")
};
#define CUT C_LIVE, SET(0, TEN), L_(0, 52084, "s565000000 "), SET(120000, TWENTY), L_(0, 36250, "u192 u10 "), SELECT_(0, 1, 0xbd), \
	L_(0, 36250, "s565120000 "), B_(0, 0x43)
static const PartStep f23[] = {CUT, RESET_(0), T_(36250, 149963750, BREAK_LINE)};
static const PartStep f23_pin[] = {CUT, {0, {RESET, 0, 0}, 0, "v2400 " BREAK_LINE}, T_(36250, 149963750, BREAK_LINE)};

static const PartStep f24[] = {
	G_LIVE, L_(208334, 91666, "s483250000 u200 u0 u0 u55 "), SET(0, TURNED),
	L_(300000, 91666, "s483550000 u200 u20 u0 u35 "), RESET_(0), G_START, ACK_(0),
	L_(208334, 91666, "s967008334 u200 u0 u0 u55 "), T_(299791666, 150000000, NULL), G_START, ACK_(0),
	L_(208334, 91666, "s1750258334 u200 u120 u0 u79 ")
};

static const PartStep f25[] = {
	C_LIVE, SET(0, FAIL), T_(0, -1, "s565000000 " FAST), SET(0, TEN), L_(0, 52084, "s565000000 ")
};
static const PartStep f25_write[] = {
	G_100, B_(0, 0x44), B_(0, 0), SET(0, FAIL), {0, {RX, 0xbb, 0}, -1, "s483458334 " FAST},
	SET(0, ANGLE), L_(91666, 300000, "s483550000 ")
};
static const PartStep f26[] = {
	A_(150000000, 1250000, "g1 "), {0, {REJECT, 0, 0}, 0, SLOW}, A_(1250000, 1250000, "u64 "),
	A_(1250000, 1250000, "u29 "), T_(412500000, 24000000, NULL), R_(0, 4, "v57600 " FAST),
	R_(0, 0x43, "s565000000 " FAST)
};
static const PartStep inactive[] = {
	{0, {QUERY, 0, 0}, 0, "l0 b0"}, {0, {RESET, 0, 0}, 0, "l0 b0"}, R_(0, 4, "l0 b0"),
	T_(300000000, -1, "l0 b0")
};
/* F29. A NACK while the last byte leaves: the check once, then the same word again. An ACK in the last byte of the plan. */
#define ARRIVE_(byte) {0, {ARRIVE, byte, 0}, 0, NULL}
static const PartStep f29[] = {
	C_LIVE, SET(0, TEN), L_(0, 52084, "s565000000 "), L_(104167, 52083, "u192 u10 "), ARRIVE_(2), L_(52083, 52084, "u53 q1 "),
	L_(156250, 287500, "u192 u10 s565300000 u53 ")
};
static const PartStep f29_ack[] = {
	T_(563750000, 1250000, NULL), ARRIVE_(4), L_(1250000, 52084, "u4 v57600 q1 s565000000 ")
};
static const PartStep f27[] = {
	C_LIVE, SET(0, TEN), L_(156250, 143750, "s565000000 " TEN_WORD), SET(0, TWENTY),
	R_(143750, 2, "s565300000 q1 " FAST), L_(312500, 287500, TWENTY_WORD "u192 u20 s565600000 u43 ")
};
static const PartStep f27_rgb[] = {
	C_RGB, SET(220834, RGB4), L_(0, 39583, "u220 u1 u0 u2 "), SELECT_(0, 4, 0xb8), L_(0, 39583, "s565533334 "), SET(300000, RGB5),
	L_(0, 52083, "u0 u3 u0 u0 u0 s565833334 u35 "),
	L_(520833, 79167, "u220 u1 u0 u2 u0 s566133334 u5 u0 u0 u0 u37 ")
};

static const PartStep f28[] = {
	C_LIVE, SET(0, TEN), L_(156250, 143750, "s565000000 " TEN_WORD), SELECT_(43750, 0, 0xbc),
	L_(0, 52084, "s565200000 "), B_(0, 0x43), R_(100000, 2, "u192 q1 " FAST),
	L_(56250, 143750, "u10 u53 "), T_(299643749, 1, NULL), T_(1, 150000000, "v2400 g0 " BREAK_LINE)
};

static const PartStep s10_idle[] = {
	C_RGB, L_(520834, 79166, "u220 u1 u0 u2 u0 s565612500 u3 u0 u0 u0 u35 "),
	R_(79166, 2, "s565912500 q1 " FAST), L_(52083, 52083, "u220 ")
};
static const PartStep s12[] = {
	G_100, WRITE_(0, 0, 0xbb, "s483458334 q1 "), L_(300000, 91666, "s483550000 u200 u0 u0 u55 "),
	SET(0, ANGLE_107), L_(300000, 91666, "s483850000 u200 u7 u0 u48 ")
};
static const PartStep s13[] = {
	G_100, SELECT_(0, 1, 0xbd), L_(208333, 91667, "s483458334 u201 u0 u0 u54 "),
	WRITE_(0, 0, 0xbb, "s483666667 q1 "), L_(300000, 91667, "s483758334 u201 u0 u0 u54 ")
};
static const PartStep s14[] = {
	C_RGB, SET(120000, RGB4), L_(0, 36250, "u220 u1 "), SELECT_(0, 4, 0xb8), L_(0, 36250, "s565432500 "),
	SET(300000, RGB5), L_(0, 48750, "u0 u2 u0 u3 u0 u0 s565732500 "),
	L_(100834, 52083, "u0 u35 "), L_(520833, 278333, "u220 u1 u0 s566032500 u2 u0 u5 u0 u0 u0 s566332500 u37 ")
};

#define ONES B_(0, 1), B_(0, 1), B_(0, 1), B_(0, 1), B_(0, 1)
static const PartStep prefix[] = {
	G_100, B_(0, 0x6c), B_(0, 0x11), ONES, ONES, ONES, ONES, ONES, ONES, B_(0, 1),
	R_(0, 0x83, "s483458334 q1 " FAST), L_(91666, 52083, "s483550000 ")
};
static const PartStep rgb_high[] = {
	C_RGB, SET(300000, WHITE), T_(1041667, 158333, NULL), B_(0, 2), T_(520833, 237500, NULL)
};

/* S01 to S15 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01_before, f->phase == BREAK && f->due == T + 1)
AT(s01_after, announcing(f) && f->i == 0 && f->due == T + 1250000)
AT(s02_header, f->p.kind == COLOUR && announcing(f) && f->i == 14)
AT(s02_gap, f->phase == ANNOUNCING && !announcing(f) && f->mode == 4)
AT(s03, f->phase == WAIT_ACK && f->watch == T + 1)
AT(s04_before, f->nout == 2 && f->out[0] == 10 && f->due == T + 4167)
AT(s04_after, f->nout == 1 && f->out[0] == 0x35 && f->due == T + 52083)
AT(s05_before, f->phase == RUNNING && f->length == 1 && f->last[0] == 20 && f->poll == T + 1)
AT(s05_after, f->phase == RUNNING && !f->nout && f->length == 1 && f->last[0] == 30 && f->watch == T + 299687500)
AT(s06_header, f->nrx == 1 && f->rx[0] == 0x43)
AT(s06_payload, f->nrx == 2 && f->rx[0] == 0x43 && f->rx[1] == 1)
AT(s07, f->nrx == 33 && f->rx[0] == 0x6c && f->rx[1] == 0)
AT(s08, f->repeat && f->nout == 1 && f->watch == T + 300000000 && last->op == RX && last->a == 2)
AT(s09_select, f->mode == 1 && f->poll == T && f->nout == 1 && f->out[0] == 0x35 && !f->length)
AT(s09_poll, f->mode == 1 && f->repeat && f->nout == 1 && f->out[0] == 0x35 && f->last[0] == 20)

static const PartScript scripts[] = {
	PART_SLOW_SCRIPT("F01", COLOR, f01), PART_SLOW_SCRIPT("F02 colour", COLOR, f02c), PART_SLOW_SCRIPT("F02 gyro", TURN, f02g),
	PART_SLOW_SCRIPT("F02 ultrasonic", RANGE, f02u), PART_SLOW_SCRIPT("F03", COLOR, f03), PART_SLOW_SCRIPT("F04", COLOR, f04),
	PART_SCRIPT("F05 colour", COLOR, f05c), PART_SLOW_SCRIPT("F05 gyro", TURN, f05g), PART_SLOW_SCRIPT("F05 ultrasonic", RANGE, f05u),
	PART_SLOW_SCRIPT("F06", COLOR, f06), PART_SLOW_SCRIPT("F06 timeout", COLOR, f06_timeout), PART_SLOW_SCRIPT("F06 expiry", COLOR, f06_expiry),
	PART_SCRIPT("F07", COLOR, f07), PART_SLOW_SCRIPT("F08", COLOR, f08), PART_SLOW_SCRIPT("F09", COLOR, f09),
	PART_SCRIPT("F10", COLOR, f10), PART_SLOW_SCRIPT("F11", TURN, f11), PART_SLOW_SCRIPT("F12", TURN, f12),
	PART_SLOW_SCRIPT("F12 angle", TURN, f12_angle), PART_SLOW_SCRIPT("F12 rate", TURN, f12_rate),
	PART_SLOW_SCRIPT("F13", COLOR, f13), PART_SLOW_SCRIPT("F14", RANGE, f14), PART_SLOW_SCRIPT("F15", RANGE, f15),
	PART_SLOW_SCRIPT("F15 short", RANGE, f15_short), PART_SCRIPT("F16", COLOR, f16), PART_SLOW_SCRIPT("F17", SLOW_CLOCK, f17),
	PART_SLOW_SCRIPT("F18", COLOR, f18), PART_SLOW_SCRIPT("F18 high", COLOR, f18_high), PART_SLOW_SCRIPT("F18 unbound", NO_FLOW, f18_unbound),
	PART_SCRIPT("F19", COLOR, f19), PART_SCRIPT("F20", TURN, f20), PART_SLOW_SCRIPT("F21", COLOR, f21),
	PART_SLOW_SCRIPT("F21 now", COLOR, f21_now), PART_SCRIPT("F22", COLOR, f22), PART_SCRIPT("F22 cal", TURN, f22_cal),
	PART_SLOW_SCRIPT("F23", COLOR, f23), PART_SLOW_SCRIPT("F23 absent", NO_PIN, f23_pin), PART_SLOW_SCRIPT("F24", TURN_100, f24),
	PART_SLOW_SCRIPT("F25", COLOR, f25), PART_SLOW_SCRIPT("F25 write", TURN, f25_write), PART_SLOW_SCRIPT("F26", NO_HOOK, f26),
	PART_SCRIPT("F26 open", OPEN, inactive), PART_SCRIPT("F26 touch", TOUCH, inactive), PART_SLOW_SCRIPT("F27", COLOR, f27),
	PART_SLOW_SCRIPT("F27 RGB", COLOR, f27_rgb), PART_SLOW_SCRIPT("F28", COLOR, f28), PART_SCRIPT("S10 idle", COLOR, s10_idle),
	PART_SCRIPT("S12", TURN, s12), PART_SCRIPT("S13", TURN, s13), PART_SCRIPT("S14", COLOR, s14),
	PART_SCRIPT("F29", COLOR, f29), PART_SCRIPT("F29 ACK", COLOR, f29_ack),
	PART_SCRIPT("nonzero prefix", TURN, prefix), PART_SCRIPT("white", COLOR, rgb_high)
};

/* S10. The next byte is already booked after C0, so its carry is 38399. */
AT(s10, f->nout == 2 && f->out[0] == 10 && f->r == 38399 && f->due == T + 52083)
AT(s10_idle_at, f->mode == 4 && f->length == 6 && !f->nout && f->r == 19199 && f->last[4] == 3)
AT(s11, f->p.kind == ULTRASONIC && !f->nout && f->poll == T + 4200000 && sample(&f->scene, T) == &samples[NEAR])
AT(s12_at, f->p.kind == GYRO && !f->mode && f->zero == 100 && f->force && f->length && !f->nout)
AT(s13_at, f->p.kind == GYRO && f->mode == 1 && f->zero == 100 && f->force && f->length && !f->nout)
AT(s14_at, f->p.kind == COLOUR && f->mode == 4 && f->repeat && f->last[4] == 5 && f->nout == 2 && f->out[1] == 35)
AT(s15_break, f->p.pin && f->phase == BREAK && f->due == T + 75000000)
AT(s15_live, f->phase == RUNNING && f->nout && f->due > T && f->due < T + 52083)

static const PartMoment moments[] = {
	{"S01 before", s01_before}, {"S01 after", s01_after}, {"S02 name", s02_header}, {"S02 gap", s02_gap},
	{"S03", s03}, {"S04 before", s04_before}, {"S04 after", s04_after}, {"S05 before", s05_before},
	{"S05 after", s05_after}, {"S06 header", s06_header}, {"S06 payload", s06_payload}, {"S07", s07}, {"S08", s08},
	{"S09 select", s09_select}, {"S09 poll", s09_poll}, {"S10", s10}, {"S10 idle", s10_idle_at}, {"S11", s11},
	{"S12", s12_at}, {"S13", s13_at}, {"S14", s14_at}, {"S15 break", s15_break}, {"S15 live", s15_live}
};

static const PartKnown known[] = {{"N1", "hakoniwalab/athrill-device#302"}, {"N2", "hakoniwalab/athrill-device#302"}, {"N3", "hakoniwalab/athrill-device#302"}};


/* Bad X. The command and output indices are relative to the first saved byte. */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(active, f->modes != 0)
WHEN(live, f->phase == RUNNING)
WHEN(gyro_live, f->p.kind == GYRO && f->phase == RUNNING && f->mode == 0 && !f->length)
WHEN(live_colour, f->p.kind == COLOUR && f->phase == RUNNING)
WHEN(gap, f->p.kind == COLOUR && f->phase == ANNOUNCING && !announcing(f))
WHEN(in_break, f->modes && f->phase == BREAK)
WHEN(announcing_first, announcing(f) && f->i == 0)
WHEN(busy, f->phase == RUNNING && f->nout >= 2)
WHEN(no_last, f->phase == RUNNING && !f->length)
WHEN(idle, f->phase == RUNNING && !f->nout && f->length)
WHEN(short_word, f->phase == RUNNING && f->length == 1)
WHEN(prefix_one, f->nrx == 1)
WHEN(prefix_two, f->nrx == 2 && f->rx[0] == 0x43)
WHEN(prefix_full, f->nrx == 33)
WHEN(settled, f->settled && f->phase == RUNNING)
WHEN(fraction, f->phase == RUNNING && f->p.H == 300000000)
WHEN(slow, f->modes && f->phase != RUNNING)
WHEN(wait_ack, f->phase == WAIT_ACK)

static const PartBad bad[] = {
	{"finite zero" UNCHECKED, "zero", UINT64_C(0x7ff8000000000000), gyro_live},
	{"C01", "mode", 6, live_colour}, {"C01", "mode", 6, gap}, {"C01", "phase", 4, active},
	{"C01" UNCHECKED, "mode", 5, gap}, {"C01" UNCHECKED, "written", 129, announcing_first},
	{"C01" UNCHECKED, "sent", 129, announcing_first}, {"C01" UNCHECKED, "sent", 60, announcing_first},

	{"C02" UNCHECKED, "watchdog", 0, in_break}, {"C02" UNCHECKED, "due", 0, wait_ack},
	{"C02" UNCHECKED, "measure_due", 0, in_break}, {"C02" UNCHECKED, "repeat", 1, in_break},
	{"C02" UNCHECKED, "force", 1, in_break}, {"C02" UNCHECKED, "zero", 1, in_break},
	{"C03" UNCHECKED, "due", PART_NO_CLOCK, busy}, {"C03" UNCHECKED, "due", 0, idle},
	{"C03" UNCHECKED, "length", 9, short_word}, {"C03" UNCHECKED, "length", 2, short_word},
	{"C03" UNCHECKED, "measure_due", PART_NO_CLOCK, live},
	{"C04" UNCHECKED, "repeat", 1, idle}, {"C04" UNCHECKED, "force", 0, no_last},
	{"C05" UNCHECKED, "command[0]", 0x74, prefix_one}, {"C05" UNCHECKED, "command[0]", 0, prefix_two},
	{"C05" UNCHECKED, "expected", 35, prefix_full}, {"C05" UNCHECKED, "received", 34, prefix_full},
	{"C05" UNCHECKED, "received", 3, prefix_two}, {"C05" UNCHECKED, "expected", 2, prefix_two},
	{"C06" UNCHECKED, "measure_due", 0, settled}, {"C06" UNCHECKED, "due", 0, settled},
	{"C07" UNCHECKED, "remainder", 0, fraction}, {"C07" UNCHECKED, "remainder", UINT64_MAX, live},
	{"line" UNCHECKED, "line.baud", 0, busy}, {"line" UNCHECKED, "line.baud", 57601, slow},
	{"line" UNCHECKED, "line.break_active", 1, live}, {"announce r" UNCHECKED, "remainder", 0, announcing_first},
	{"plan" UNCHECKED, "output[0]", 0, announcing_first}
};

/* A matching set of counts and bytes for the overdue poll in section 4. */
static void more(void)
{
	World *w = open_world(COLOR, TRUE);
	World *empty = open_world(OPEN, TRUE);
	PartX *state = part_save(empty);
	close_world(empty);
	part_x(state, "line.baud", 57600);
	part_x(state, "line.break_active", FALSE);
	part_x(state, "phase", RUNNING);
	part_x(state, "due", PART_NO_CLOCK);
	part_x(state, "remainder", 57599);
	part_x(state, "watchdog", 3000000001ULL);
	part_x(state, "measure_due", 0);
	part_x(state, "mode", 0);
	part_x(state, "written", 0);
	part_x(state, "sent", 0);
	part_x(state, "expected", 0);
	part_x(state, "received", 0);
	part_x(state, "length", 1);
	part_x(state, "last", 0);
	part_x(state, "repeat", FALSE);
	part_x(state, "force", FALSE);
	part_x(state, "zero", 0);
	part_load(w, state);
	w->flow.baud = DATA_BAUD;
	w->pin = TRUE;
	uint64 interval = apply(w, &(PartEvent){TICK, 0, 0}, 3000000000ULL);
	if (interval != 1 || w->polls != 10001) {
		part_fail("wrong count of overdue polls");
	}
	part_free(state);
	close_world(w);
}

static const PartNeedless needless[] = {
	{"limit line.baud", "the lower bound protects division, the upper bound guards meaning"},
	{"limit phase", "only the known tags have a special meaning"},
	{"refuse empty sensor transmission", "harm only with both counts at 128, which this test does not reach. Keep it"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 52084, 300000, 1250000, 3000000, 150000000};
	static const char *const each[] = {"output", "command", "last", NULL};
	/* Only the CAL modes have eight data bytes. D2 fixes the high pair at zero. */
	static const char *const checks[] = {"last[6]", "last[7]", NULL};
	static const PartCheck check = {
		.name = "ev3-uart-sensor", .configs = 11, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.known = known, .known_count = PART_COUNT(known), .each = each, .checks = checks, .runs = 6, .steps = 70,
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .more = more, .broken = 400
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
