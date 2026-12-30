/* docs/design/state/ev3-ports.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "ev3_ports.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { RESET, TICK, ROUND, SAMPLE, NEXT, DRIVE, OUTPUT, INPUT, DATA, MASK, WATCH, BREAK, BYTE,
	ADC, CONVERT, SELECT, HIGH, LOW, FRAME, FAIL, BATTERY, TRY, LOAD, BEGIN, TX };
enum { N1 = 1, N2 = 2 };
enum { EMPTY, LIGHT, TWO, GYRO3, MOTORS, SUPPLY, SHORT, ROBOT, MV, HALF, LATE, PRESS, SERIAL,
	NONE, NAMED, COMMA, COUNT };
enum { PINS = 144, H = 300000000 };
enum { OK, NO_HZ, NO_NOW, NO_LINE, NO_SOURCE, NO_SAMPLE, OLD_SOURCE, OLD_RESOURCES, SHORT_RESOURCES };
enum { GOOD, BAD_SAMPLE, BAD_DRIVE, BAD_READ };

static const AthrillDeviceModelOps *const script = &athrill_device_ev3_input_model;
static const AthrillDeviceModelOps *const board = &athrill_device_ev3_ports_model;

/* X is empty, so neither may have anything to save. */
static void nothing_saved(void)
{
	const AthrillDeviceModelOps *models[] = {script, board};
	for (unsigned i = 0; i < PART_COUNT(models); i++) {
		if (!models[i]->state || models[i]->state->version || models[i]->state->fields || models[i]->state->ask ||
				models[i]->state->loaded || models[i]->state->parts) {
			part_fail("model %u no longer has empty X", i);
		}
	}
}

static const unsigned pin2[] = {34, 143, 123, 120}, pin5[] = {2, 14, 12, 1}, pin6[] = {15, 13, 30, 31};
static const unsigned direction[] = {4, 41, 62, 40}, adc5[] = {1, 0, 13, 14};

typedef AthrillDeviceEv3Sample Sample;
typedef AthrillDeviceTickResult Tick;

typedef struct {
	uint64 hz;
	const char *sensor[4], *motor[4], *mv, *text;
	std_bool named, robot, short_table;
	unsigned missing;
} P;

static const P settings[] = {
	[EMPTY] = {.hz = H},
	[LIGHT] = {H, .text = "0:red:0.3,2:blue:0.7,3:red:0.9,3:red:1"},
	[TWO] = {H, .sensor = {NULL, "touch", NULL, "touch"}, .text = "0:touch_2:1,1:touch_1:1"},
	[GYRO3] = {H, .sensor = {NULL, NULL, "gyro=x"}, .named = TRUE, .text = "0:rate:-10"},
	[MOTORS] = {H, .motor = {"large", "medium", "large", "medium"}},
	[SUPPLY] = {H, .mv = "9000"},
	[SHORT] = {H, .robot = TRUE, .short_table = TRUE},
	[ROBOT] = {H, .sensor = {"touch", "gyro"}, .robot = TRUE},
	[MV] = {H, .robot = TRUE},
	[HALF] = {1001, .text = "1:reflected:100,1:ambient:25,1:green:1,1:distance_mm:1250,1:angle:-9,1:rate:3,2:distance_mm:inf"},
	[LATE] = {H, .sensor = {"touch"}, .text = "1:touch_1:1,2:touch_1:0"},
	[PRESS] = {H, .sensor = {"touch"}, .text = "0:touch_1:1"},
	[SERIAL] = {H, .sensor = {"colour", "colour", NULL, "ultrasonic"}, .text = "0:red:0.5,0:distance_mm:500"},
	[NONE] = {H, .sensor = {"none"}, .mv = "0"},
	[NAMED] = {H, .sensor = {"touch=x"}, .motor = {"medium=y"}, .named = TRUE, .mv = "8589934"},
	[COMMA] = {H, .text = "0:red:,1:blue:1"}
};

#define LINES(X) X(J01) X(J02) X(J03) X(J04) X(J05) X(J06) X(J07) X(J08) X(J09) X(J10) X(J11) \
	X(V01) X(V02) X(V03) X(Z01) X(Z02) X(Z03) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) \
	X(G01) X(G02) X(G03) X(G04) X(G05) X(G06) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(A07) X(A08) X(A09)
PART_LINES(LINES);

/* The runtime, GPIO, child and converter own these values. */
typedef struct {
	std_bool level, input, out, in, rising, flag, watch, last;
} Pin;

typedef struct {
	Pin pin[PINS];
	uint64 clock, due, origin;
	uint32 contract, mv;
	unsigned fail, line;
	uint16 reply, command;
	unsigned channel;
	std_bool wide, second, skip, is_break[4];
} Lines;

static void init(Lines *l, unsigned config)
{
	*l = (Lines){ .mv = 9000, .skip = config >= COUNT };
	for (unsigned g = 0; g < PINS; g++) {
		l->pin[g].input = TRUE;
	}
}

static unsigned data(const Pin *p)
{
	return p->input ? p->in : p->out;
}

static void edge(Pin *p, unsigned g, unsigned before)
{
	if (p->rising && !before && data(p)) {
		p->flag = TRUE;
		part_output('e', g);
	}
}

static void drive(Lines *l, unsigned g, std_bool b)
{
	L(G01);
	Pin *p = &l->pin[g];
	if (p->level == b) {
		return;
	}
	p->level = b;
	L(G02);
	part_output('i', g);
	part_output('I', b);
	unsigned before = data(p);
	p->in = b;
	edge(p, g, before);
}

static void gpio(Lines *l, unsigned g, std_bool input, std_bool b)
{
	L(G03);
	Pin *p = &l->pin[g];
	unsigned before = data(p);
	std_bool changed = p->input != input || (!input && p->out != b);
	p->input = input;
	if (!input) {
		p->out = b;
	}
	if (changed) {
		edge(p, g, before);
		L(G04);
		p->level = data(p);
		part_output('p', g);
		part_output('P', p->level);
		if (p->watch && p->last != p->level) {
			p->last = p->level;
			part_output('w', p->level);
		}
	}
}

static sint32 send(Lines *l, unsigned g, std_bool b)
{
	part_output('d', g);
	part_output('D', b);
	if (l->fail == BAD_DRIVE && l->line == g) {
		return -1;
	}
	drive(l, g, b);
	return 0;
}

static sint32 read_line(Lines *l, unsigned g, std_bool *b)
{
	part_output('r', g);
	if (l->fail == BAD_READ && l->line == g) {
		return -1;
	}
	*b = l->pin[g].level;
	part_output('R', *b);
	return 0;
}

/* The model and its links */
typedef struct {
	P p;
	Lines l;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
	void *input, *ports, *source, *adc;
	const AthrillDeviceEv3InputOps *ops;
	AthrillDeviceEv3InputOps robot;
	const AthrillDeviceAnalogInputOps *analog;
	unsigned linked, calls;
} World;

static World *world_of(void *context)
{
	part_touch();
	World *w = context;
	w->calls++;
	return w;
}

static uint64 frequency(void *context) { return world_of(context)->p.hz; }

static uint64 time_now(void *context)
{
	uint64 t = world_of(context)->l.clock;
	part_output('t', t);
	return t;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	const P *p = &world_of(context)->p;
	const char *s = NULL;
	if (!strcmp(key, "DEVICE_CONFIG_EV3_MANIFEST")) {
		s = p->named ? "manifest" : NULL;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_INPUT_EVENTS")) {
		s = p->text;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_BATTERY_MV")) {
		s = p->mv;
	} else {
		static const char *const sensors[] = {"DEVICE_CONFIG_EV3_SENSOR_1", "DEVICE_CONFIG_EV3_SENSOR_2",
			"DEVICE_CONFIG_EV3_SENSOR_3", "DEVICE_CONFIG_EV3_SENSOR_4"};
		static const char *const motors[] = {"DEVICE_CONFIG_EV3_MOTOR_A", "DEVICE_CONFIG_EV3_MOTOR_B",
			"DEVICE_CONFIG_EV3_MOTOR_C", "DEVICE_CONFIG_EV3_MOTOR_D"};
		for (unsigned i = 0; i < 4; i++) {
			if (!strcmp(key, sensors[i])) {
				s = p->sensor[i];
			} else if (!strcmp(key, motors[i])) {
				s = p->motor[i];
			}
		}
	}
	if (!s) {
		return -1;
	}
	*value = s;
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceEv3InputOps *ops, void *instance)
{
	World *w = world_of(context);
	w->ops = ops;
	w->source = instance;
	return 0;
}

static sint32 sample_at(void *context, uint64 t, Sample *s)
{
	World *w = world_of(context);
	part_output('s', t);
	if (w->l.fail == BAD_SAMPLE) {
		return -1;
	}
	if (w->p.robot) {
		*s = (Sample){ .distance = INFINITY };
		return 0;
	}
	return w->ops->sample_at(w->source, t, s);
}

static uint64 next_change(void *context, uint64 t)
{
	World *w = world_of(context);
	part_output('n', t);
	return w->ops->next_change(w->source, t);
}

static uint32 battery_mv(void *context)
{
	uint32 mv = world_of(context)->l.mv;
	part_output('m', mv);
	return mv;
}

static sint32 get_source(void *context, const char *key, const AthrillDeviceEv3InputOps **ops, void **instance)
{
	World *w = world_of(context);
	if (strcmp(key, "value-source") || w->p.missing == NO_SOURCE) {
		return -1;
	}
	w->robot = (AthrillDeviceEv3InputOps){
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(w->robot), sample_at,
		w->p.robot ? NULL : next_change, w->p.robot ? battery_mv : NULL
	};
	if (w->p.short_table) {
		w->robot.struct_size = offsetof(AthrillDeviceEv3InputOps, battery_mv);
	}
	if (w->p.missing == NO_SAMPLE) {
		w->robot.sample_at = NULL;
	} else if (w->p.missing == OLD_SOURCE) {
		w->robot.abi_minor = 34;
	}
	*ops = &w->robot;
	*instance = w;
	return 0;
}

/* gpio@1e26000 */
static uint64 handle(unsigned g)
{
	return (UINT64_C(0x1e26000) << 16) ^ g;
}

static sint32 get_gpio(void *context, const char *key, uint32 index, AthrillDeviceGpioLine *line)
{
	World *w = world_of(context);
	static const char *const names[] = {"pin2-gpios", "pin5-gpios", "pin6-gpios", "motor-direction-gpios"};
	static const unsigned *const wires[] = {pin2, pin5, pin6, direction};
	if (index == 0 && !strcmp(key, "battery-enable-gpios")) {
		line->value = handle(6);
		w->linked++;
		return 0;
	}
	for (unsigned i = 0; i < 4 && index < 4; i++) {
		if (!strcmp(key, names[i])) {
			if (w->p.missing == NO_LINE && i == 2 && index == 3) {
				return -1;
			}
			line->value = handle(wires[i][index]);
			w->linked++;
			return 0;
		}
	}
	return -1;
}

static sint32 gpio_read(void *context, AthrillDeviceGpioLine line, std_bool *level)
{
	World *w = world_of(context);
	uint64 g = line.value ^ handle(0);
	return g < PINS ? read_line(&w->l, (unsigned)g, level) : -1;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	World *w = world_of(context);
	uint64 g = line.value ^ handle(0);
	return g < PINS ? send(&w->l, (unsigned)g, level) : -1;
}

static sint32 provide_adc(void *context, const AthrillDeviceAnalogInputOps *ops, void *instance)
{
	World *w = world_of(context);
	w->analog = ops;
	w->adc = instance;
	return 0;
}

static sint32 connect(World *w, P p)
{
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target),
		.time_now = p.missing == NO_NOW ? NULL : time_now, .time_frequency_hz = p.missing == NO_HZ ? NULL : frequency,
		.host_value = host_value
	};
	w->resources = (AthrillDeviceResourceOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = p.missing == OLD_RESOURCES ? 34 : ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = p.missing == SHORT_RESOURCES ? offsetof(AthrillDeviceResourceOps, pci_function_provide) - 1 : sizeof(w->resources),
		.get_gpio = get_gpio, .gpio_drive = gpio_drive, .gpio_read = gpio_read,
		.ev3_input_provide = provide, .get_ev3_input = get_source, .analog_input_provide = provide_adc
	};
	AthrillDeviceNode node = { .path = "/ev3-ports" };
	AthrillDeviceCreateArgs create = {&w->target, w, &node};
	AthrillDeviceConnectArgs links = {&w->resources, w};
	w->p = p;
	if (!p.robot && (script->create(&create, &w->input) || script->connect(w->input, &links))) {
		return -1;
	}
	if (board->create(&create, &w->ports) || board->connect(w->ports, &links)) {
		return -1;
	}
	if (w->linked != 17 || !w->analog || !w->analog->analog_input || (!p.robot && (!w->ops ||
			!w->ops->sample_at || !w->ops->next_change))) {
		part_fail("missing link");
	}
	return 0;
}

static void destroy(World *w)
{
	if (w->input) {
		script->destroy(w->input);
	}
	if (w->ports) {
		board->destroy(w->ports);
	}
}

static void close_world(void *world)
{
	destroy(world);
	free(world);
}

static void *instance(void *world) { return world; }

static void carry(void *from, void *to)
{
	((World *)to)->l = ((World *)from)->l;
}

static const P trials[] = {
	{.hz = 0}, {H, .missing = NO_HZ}, {H, .missing = NO_NOW}, {H, .missing = NO_LINE}, {H, .missing = NO_SOURCE},
	{H, .sensor = {"touch", "touch", "touch"}}, {H, .sensor = {"touch_1"}}, {H, .sensor = {"touch=x"}},
	{H, .motor = {"large"}, .named = TRUE}, {H, .sensor = {"gyro="}, .named = TRUE},
	{H, .sensor = {"gyro=x=y"}, .named = TRUE}, {H, .mv = "-1"}, {H, .mv = "8589935"},
	{H, .text = ""}, {H, .text = "0:blue:1,"}, {H, .text = "2:red:1,1:red:0"}, {H, .text = "0.5:red:1"},
	{H, .text = "61489146912000:red:1"}, {H, .text = "0:unknown:0"}, {H, .text = "0:red:"},
	{H, .text = "0:red: 1"}, {H, .text = "0:red:NaN"}, {H, .text = "0:touch_1:2"}, {H, .text = "0:ambient:101"},
	{H, .text = "0:red:3"}, {H, .text = "0:distance_mm:-1"}, {H, .text = "0:rate:inf"},
	{H, .missing = NO_SAMPLE}, {H, .missing = OLD_SOURCE}, {H, .missing = OLD_RESOURCES}, {H, .missing = SHORT_RESOURCES},
	{.hz = 0, .robot = TRUE}, {H, .robot = TRUE, .missing = NO_HZ}, {H, .robot = TRUE, .missing = OLD_RESOURCES},
	{H, .robot = TRUE, .missing = SHORT_RESOURCES}
};

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	init(&w->l, config);
	if (connect(w, settings[config % COUNT]) || board->reset(w->ports)) {
		part_fail("start failed");
	}
	if (restoring) {
		/* Frequency, settings, source, 17 lines, ADC and the reset drives. */
		unsigned calls = 30 + (w->p.robot ? 0 : 3) + 8;
		for (unsigned i = 0; i < 4; i++) {
			const char *s = w->p.sensor[i];
			calls += !s || !strcmp(s, "none") || !strncmp(s, "touch", 5);
		}
		if (!w->l.pin[34].level || !w->l.pin[34].in || w->calls != calls) {
			part_fail("reset on restore: %u calls, expected %u", w->calls, calls);
		}
	}
	return w;
}

/* F. The rows are worked out from P each time the part starts. */
typedef struct {
	P p;
	Lines l;
	unsigned kind[4], rank[4], motor[4], mv0, count, known;
	struct { uint64 due; Sample sample; } row[16];
} F;

static int kind(const char *text, std_bool named, std_bool motor)
{
	static const char *const inputs[] = {"touch", "colour", "gyro", "ultrasonic"};
	static const char *const outputs[] = {"large", "medium"};
	L(J02);
	if (!text || (!named && !strcmp(text, "none"))) {
		return 0;
	}
	const char *eq = strchr(text, '=');
	if (named) {
		L(J03);
		if (!eq || !eq[1] || strchr(eq + 1, '=')) {
			return -1;
		}
	} else if (eq) {
		return -1;
	}
	size_t length = eq ? (size_t)(eq - text) : strlen(text);
	for (unsigned i = 0; i < (motor ? 2U : 4U); i++) {
		const char *name = motor ? outputs[i] : inputs[i];
		if (length == strlen(name) && !strncmp(text, name, length)) {
			return (int)i + 1;
		}
	}
	return -1;
}

static std_bool setting(F *f)
{
	unsigned touches = 0;
	for (unsigned i = 0; i < 4; i++) {
		int s = kind(f->p.sensor[i], f->p.named, FALSE);
		int m = kind(f->p.motor[i], f->p.named, TRUE);
		L(J04);
		if (s < 0 || m < 0 || (s == 1 && ++touches > 2)) {
			return FALSE;
		}
		f->kind[i] = (unsigned)s;
		f->motor[i] = (unsigned)m;
		f->rank[i] = touches;
	}

	L(J05);
	const char *mv = f->p.mv;
	f->mv0 = 8000;
	if (mv) {
		if (!*mv || mv[strspn(mv, "0123456789")]) {
			return FALSE;
		}
		unsigned long v = strtoul(mv, NULL, 10);
		if (v > 8589934UL) {
			return FALSE;
		}
		f->mv0 = (unsigned)v;
	}
	return TRUE;
}

static std_bool field(Sample *s, const char *name, size_t length, double v)
{
	static const char *const names[] = {"touch_1", "touch_2", "reflected", "ambient", "red", "green", "blue",
		"distance_mm", "angle", "rate"};
	double *values[] = {&s->reflected, &s->ambient, &s->red, &s->green, &s->blue, &s->distance, &s->angle, &s->rate};
	unsigned i = 0;
	while (i < PART_COUNT(names) && (strlen(names[i]) != length || strncmp(name, names[i], length))) {
		i++;
	}
	if (i < 2) {
		if (v != 0 && v != 1) {
			return FALSE;
		}
		s->touch[i] = v == 1;
		return TRUE;
	}
	if (i == PART_COUNT(names) || (i != 7 && !isfinite(v)) || (i < 8 && v < 0) ||
			(i < 4 && v > 100) || (i >= 4 && i <= 6 && v > 1)) {
		return FALSE;
	}
	*values[i - 2] = i == 7 ? v / 1000 : v;
	return TRUE;
}

static std_bool rows(F *f)
{
	L(J06);
	f->count = 1;
	f->row[0].sample = (Sample){ .distance = INFINITY };
	uint64 previous = 0, hz = f->p.hz;
	const char *text = f->p.text;
	while (text) {
		L(J07);
		char *end;
		errno = 0;
		uint64 ms = strtoull(text, &end, 10);
		if (*text < '0' || *text > '9' || *end != ':' || errno || ms < previous || ms / 1000 >= UINT64_MAX / hz) {
			return FALSE;
		}
		previous = ms;

		L(J08);
		const char *name = end + 1, *colon = strchr(name, ':');
		if (!colon || !colon[1] || colon[1] == ' ') {
			return FALSE;
		}
		double v = strtod(colon + 1, &end);
		Sample s = f->row[f->count - 1].sample;
		if (errno || isnan(v) || (*end && *end != ',') || !field(&s, name, (size_t)(colon - name), v)) {
			return FALSE;
		}
		L(J09);
		f->row[f->count].due = ms / 1000 * hz + (ms % 1000 * hz + 999) / 1000;
		f->row[f->count++].sample = s;
		text = *end ? end + 1 : NULL;
	}
	return TRUE;
}

static sint32 setup(F *f, P p)
{
	f->p = p;
	L(J01);
	if (p.hz && p.missing != NO_HZ && p.missing != NO_NOW && setting(f) && rows(f)) {
		L(J10);
		if (p.missing == OK) {
			return 0;
		}
	}
	L(J11);
	return -1;
}

static unsigned row(const F *f, uint64 t)
{
	L(V01);
	unsigned lo = 0, hi = f->count;
	while (hi - lo > 1) {
		unsigned m = lo + (hi - lo) / 2;
		if (f->row[m].due <= t) {
			lo = m;
		} else {
			hi = m;
		}
	}
	return lo;
}

static sint32 sample(F *f, uint64 t, Sample *s)
{
	L(V02);
	part_output('s', t);
	if (f->l.fail == BAD_SAMPLE) {
		return -1;
	}
	*s = f->p.robot ? (Sample){ .distance = INFINITY } : f->row[row(f, t)].sample;
	return 0;
}

static uint64 next(const F *f, uint64 t)
{
	L(V03);
	part_output('n', t);
	unsigned i = row(f, t) + 1;
	return i < f->count ? f->row[i].due : PART_NO_CLOCK;
}

static sint32 reset(F *f)
{
	L(Z01);
	for (unsigned i = 0; i < 4; i++) {
		L(Z02);
		if (send(&f->l, pin2[i], TRUE) || send(&f->l, pin5[i], f->kind[i] != 1)) {
			L(T07);
			return -1;
		}
		L(Z03);
		if (f->kind[i] < 2 && send(&f->l, pin6[i], FALSE)) {
			L(T07);
			return -1;
		}
	}
	return 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){0};
	init(&f->l, config);
	if (setup(f, settings[config % COUNT]) || reset(f)) {
		part_fail("F start failed");
	}
}

static sint32 tick(F *f, uint64 t, Tick *r)
{
	L(T01);
	*r = (Tick){PART_NO_CLOCK, TRUE, ATHRILL_DEVICE_TICK_NONE};
	L(T02);
	if (!f->rank[3]) {
		return 0;
	}
	Sample s;
	if (sample(f, t, &s)) {
		L(T07);
		return -1;
	}
	for (unsigned i = 0; i < 4; i++) {
		if (f->kind[i] == 1) {
			L(T03);
			if (send(&f->l, pin6[i], s.touch[f->rank[i] - 1])) {
				L(T07);
				return -1;
			}
		}
	}
	L(T04);
	r->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	if (!f->p.robot) {
		uint64 n = next(f, t);
		L(T05);
		if (n != PART_NO_CLOCK) {
			r->next_event_interval = n - t;
		}
	} else {
		L(T06);
		r->next_event_interval = f->p.hz / 1000 + (f->p.hz % 1000 != 0);
	}
	return 0;
}

static uint32 motor_voltage(unsigned kind, std_bool inverted)
{
	if (kind == 1) {
		return inverted ? 1600000 : 2000000;
	}
	if (kind == 2) {
		return inverted ? 250000 : 450000;
	}
	return 2500000;
}

static sint32 voltage(F *f, unsigned c, uint32 *v)
{
	L(A01);
	*v = 0;
	if (c >= 16) {
		return -1;
	}
	std_bool high;
	if (c >= 5 && c <= 12) {
		unsigned p = (c - 5) / 2, k = f->kind[p];
		if (c == 2 * p + 6) {
			L(A02);
			*v = k == 0 ? 5000000 : k == 1 ? 417000 : 0;
		} else if (k == 1) {
			L(A03);
			Sample s;
			part_output('t', f->l.clock);
			if (sample(f, f->l.clock, &s)) {
				L(A09);
				return -1;
			}
			*v = s.touch[f->rank[p] - 1] ? 4950000 : 0;
		} else {
			L(A04);
			if (k || !(f->known & N2)) {
				if (read_line(&f->l, pin6[p], &high)) {
					L(A09);
					return -1;
				}
				*v = high ? 3300000 : 0;
			}
		}
	} else if (c == 3) {
		L(A06);
		/* S1. The board has no load input. LOAD checks the circuit. */
		*v = 0;
	} else if (c == 4) {
		L(A07);
		if (read_line(&f->l, 6, &high)) {
			L(A09);
			return -1;
		}
		uint32 mv = f->mv0;
		if (f->p.robot && !f->p.short_table) {
			mv = f->l.mv;
			part_output('m', mv);
		}
		*v = high && mv > 100 ? (uint32)(mv * 500U - 50000U) : 0;
	} else if (c == 2 || c == 15) {
		L(A08);
	} else {
		L(A05);
		unsigned a = 0;
		while (adc5[a] != c) {
			a++;
		}
		if (read_line(&f->l, direction[a], &high)) {
			L(A09);
			return -1;
		}
		if (f->motor[a] || !(f->known & N1)) {
			*v = motor_voltage(f->motor[a], high);
		}
	}
	L(A09);
	return 0;
}

/* The samples in these scripts are exact multiples of a hundredth. */
static void show_sample(const Sample *s)
{
	part_output('a', s->touch[0]);
	part_output('b', s->touch[1]);
	double values[] = {s->reflected, s->ambient, s->red, s->green, s->blue, s->distance, s->angle, s->rate};
	for (unsigned i = 0; i < PART_COUNT(values); i++) {
		double v = values[i];
		if (v == INFINITY) {
			part_output('f', 1);
		} else {
			if (!(v >= -100 && v <= 100)) {
				part_fail("sample out of range");
			}
			int n = (int)round(v * 100);
			if (v != n / 100.0) {
				part_fail("sample differs from %d hundredths", n);
			}
			if (n < 0) {
				part_output('m', 1);
			}
			part_output("RAMGBDXZ"[i], (unsigned)abs(n));
		}
	}
}

static unsigned code(uint32 voltage, uint32 span)
{
	uint64 n = (uint64)voltage * 1024 / span;
	return n > 1023 ? 1023 : (unsigned)n;
}

static void codes(uint32 voltage)
{
	part_output('u', code(voltage, 2500000));
	part_output('v', code(voltage, 5000000));
}

static uint64 adc(World *w, F *f, Lines *l, const PartEvent *e)
{
	unsigned c = e->op == SELECT ? l->channel : (unsigned)e->a;
	uint32 v = UINT32_MAX;
	sint32 status = 0;
	if (e->op != ADC && (c == 2 || c == 15)) {
		L(A08);
		v = 0;
	} else {
		part_output('c', c);
		status = f ? voltage(f, c, &v) : w->analog->analog_input(w->adc, c, &v);
		if (status && v) {
			part_fail("failed ADC left a voltage");
		}
	}
	part_output('V', v);
	codes(v);
	if (e->op == SELECT) {
		l->reply = (uint16)((c << 12) | (code(v, l->wide ? 5000000 : 2500000) << 2));
		l->second = FALSE;
		return l->reply;
	}
	return status ? (uint64)-1 : v;
}

/* Two manual frames set the mux and its span. The reply belongs to the select. */
static uint64 exchange(Lines *l, unsigned byte)
{
	if (!l->second) {
		l->command = (uint16)(byte << 8);
		l->second = TRUE;
		return l->reply >> 8;
	}
	l->second = FALSE;
	l->command |= (uint16)byte;
	l->channel = (l->command >> 7) & 15U;
	l->wide = (l->command & 0x40U) != 0;
	return l->reply & 255U;
}

static uint64 run_tick(World *w, F *f, Lines *l, std_bool round)
{
	uint64 t = l->clock;
	if (round && l->skip) {
		if (l->contract == ATHRILL_DEVICE_TICK_NONE) {
			return PART_NO_CLOCK;
		}
		if (l->contract == ATHRILL_DEVICE_TICK_DEADLINE && t < l->due) {
			return l->due == PART_NO_CLOCK ? PART_NO_CLOCK : l->due - t;
		}
	}
	Tick r = {0};
	if (f ? tick(f, t, &r) : board->tick(w->ports, t, &r)) {
		return (uint64)-1;
	}
	part_output('k', r.can_skip);
	part_output('q', r.contract);
	if (l->skip) {
		l->contract = r.contract;
		if (r.contract == ATHRILL_DEVICE_TICK_DEADLINE) {
			l->due = r.next_event_interval > PART_NO_CLOCK - t ? PART_NO_CLOCK : t + r.next_event_interval;
		}
	}
	return r.next_event_interval;
}

static uint64 query(World *w, F *f, const PartEvent *e)
{
	if (e->op == NEXT) {
		return f ? next(f, e->a) : next_change(w, e->a);
	}
	Sample s;
	if (f ? sample(f, e->a, &s) : sample_at(w, e->a, &s)) {
		return (uint64)-1;
	}
	show_sample(&s);
	return 0;
}

static uint64 action(World *w, F *f, const PartEvent *e, uint64 clock)
{
	Lines *l = f ? &f->l : &w->l;
	unsigned g = (unsigned)e->a;
	l->clock = clock - l->origin;
	switch (e->op) {
	case BEGIN:
		/* The tool starts random runs at 1. The target starts at zero. */
		l->origin = clock;
		l->clock = 0;
		break;
	case RESET:
		l->contract = ATHRILL_DEVICE_TICK_EVERY;
		return (uint64)(f ? reset(f) : board->reset(w->ports));
	case TICK:
	case ROUND:
		return run_tick(w, f, l, e->op == ROUND);
	case SAMPLE:
	case NEXT:
		return query(w, f, e);
	case DRIVE:
		drive(l, g, e->b != 0);
		break;
	case OUTPUT:
	case INPUT:
		gpio(l, g, e->op == INPUT, e->b != 0);
		break;
	case DATA:
		L(G05);
		part_output('l', l->pin[g].level);
		part_output('i', l->pin[g].in);
		part_output('e', l->pin[g].flag);
		return data(&l->pin[g]);
	case MASK:
		l->pin[g].rising = TRUE;
		break;
	case WATCH:
		l->pin[g].watch = TRUE;
		break;
	case BREAK:
		L(G06);
		l->is_break[g] = e->b != 0;
		drive(l, pin6[g], !l->is_break[g]);
		break;
	case BYTE:
		break;	/* S3. A serial byte takes no GPIO step. */
	case TX:
		/* S3. With the buffer enabled, a low TX pulls the physical pin down. */
		return l->pin[139].level || e->a;
	case ADC:
	case CONVERT:
	case SELECT:
		return adc(w, f, l, e);
	case FRAME:
		exchange(l, g >> 8);
		exchange(l, g & 255U);
		break;
	case HIGH:
	case LOW:
		return exchange(l, g);
	case FAIL:
		l->fail = g;
		l->line = (unsigned)e->b;
		break;
	case BATTERY:
		l->mv = g;
		break;
	case TRY:
		if (f) {
			F trial = {0};
			return (uint64)setup(&trial, trials[g]);
		}
		World trial = {0};
		sint32 status = connect(&trial, trials[g]);
		destroy(&trial);
		return (uint64)status;
	case LOAD:
		/* S1. The ideal circuit at the given load in mA. */
		L(A06);
		codes(800U * g);
		return 800U * g;
	}
	return 0;
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	return action(world, NULL, e, clock);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->known = known;
	return action(NULL, f, e, clock);
}

static void x(const void *context, PartX *to)
{
	(void)context;
	(void)to;
}

/* There is no obligation to run a tick before the next query. */
static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)saved;
	PART_CHECK(f->count && f->row[0].due == 0 && f->row[row(f, clock)].due <= clock, "C01");
	for (unsigned i = 0; i < 4; i++) {
		PART_CHECK(!f->l.is_break[i] || f->kind[i] >= 2, "C02");
	}
	for (unsigned g = 0; g < PINS; g++) {
		const Pin *p = &f->l.pin[g];
		PART_CHECK(p->level <= 1 && p->in <= 1 && p->out <= 1, "C03");
	}
	PART_CHECK(!f->l.skip || f->l.contract <= ATHRILL_DEVICE_TICK_DEADLINE, "C04");
	PART_CHECK(!f->l.second || (f->l.reply & 3U) == 0, "C05");
	PART_CHECK(f->l.clock + f->l.origin == clock, "C06");
}

static const PartKnown known[] = {
	{"N1", "hakoniwalab/athrill-device#306"}, {"N2", "hakoniwalab/athrill-device#306"}
};

/* F01 to F20 */
#define E(wait, op, a, b, result, out) {wait, {op, a, b}, result, out}
#define Z(out) E(0, RESET, 0, 0, 0, out)
#define T(wait, interval, out) E(wait, TICK, 0, 0, interval, out)
#define A(c, v, out) E(0, ADC, c, 0, v, out)
#define D(g, b, out) E(0, DRIVE, g, b, 0, out)
#define O(g, b, out) E(0, OUTPUT, g, b, 0, out)
#define I(g, out) E(0, INPUT, g, 0, 0, out)
#define R(g, b, out) E(0, DATA, g, 0, b, out)
#define Q(wait, t, out, n) E(wait, SAMPLE, t, 0, 0, out), E(0, NEXT, t, 0, n, "n" #t)
#define FRAME_(word) E(0, FRAME, word, 0, 0, "")
#define SELECT_(word, out) E(0, SELECT, 0, 0, word, out)
#define HI(b, v) E(0, HIGH, b, 0, v, "")
#define LO(b, v) E(0, LOW, b, 0, v, "")
#define FAIL_(what, g) E(0, FAIL, what, g, 0, "")
#define TRY_(i) E(0, TRY, i, 0, -1, "")
#define INF "f1 X0 Z0"
#define DARK "R0 A0 M0 G0 B0 "
#define LOW_BIT "l0 i0 e0"
#define HIGH_BIT "l1 i1 e0"
#define ZERO "V0 u0 v0"
#define FULL "V5000000 u1023 v1023"
#define ID "V417000 u170 v85"
#define PRESSED "V4950000 u1023 v1013"
#define HIGH_PIN "V3300000 u1023 v675"
#define DEADLINE "k1 q2"
#define EMPTY_RESET "d34 D1 d2 D1 d15 D0 d143 D1 d14 D1 d13 D0 d123 D1 d12 D1 d30 D0 d120 D1 d1 D1 d31 D0"
#define TWO_RESET "d34 D1 d2 D1 d15 D0 d143 D1 d14 D0 d13 D0 d123 D1 d12 D1 d30 D0 d120 D1 d1 D0 d31 D0"

static const PartStep f01[] = {
	Z(EMPTY_RESET), Z(EMPTY_RESET), T(0, -1, "k1 q1"),
	A(5, 0, "c5 r15 R0 " ZERO), A(6, 5000000, "c6 " FULL), A(7, 0, "c7 r13 R0 " ZERO),
	A(8, 5000000, "c8 " FULL), A(9, 0, "c9 r30 R0 " ZERO), A(10, 5000000, "c10 " FULL),
	A(11, 0, "c11 r31 R0 " ZERO), A(12, 5000000, "c12 " FULL)
};

#define LIGHT_ROW(red, blue) "a0 b0 R0 A0 M" #red " G0 B" #blue " " INF
static const PartStep f02[] = {
	Q(899999, 899999, "s899999 " LIGHT_ROW(30, 70), 900000),
	Q(1, 900000, "s900000 " LIGHT_ROW(100, 70), -1),
	Q(0, 600000, "s600000 " LIGHT_ROW(30, 70), 900000),
	Q(0, 0, "s0 " LIGHT_ROW(30, 0), 600000)
};

#define FIRST "s0 d13 D0 d31 D1 i31 I1 n0 " DEADLINE
#define BEFORE "s299999 d13 D0 d31 D1 n299999 " DEADLINE
#define AT_PRESS "s300000 d13 D1 i13 I1 e13 d31 D1 n300000 " DEADLINE
#define SWITCHES Z(TWO_RESET), R(13, 0, LOW_BIT), R(31, 0, LOW_BIT), T(0, 300000, FIRST), T(299999, 1, BEFORE)
static const PartStep f03[] = {
	SWITCHES, T(1, -1, "s300000 d13 D1 i13 I1 d31 D1 n300000 " DEADLINE),
	A(8, 417000, "c8 " ID), A(12, 417000, "c12 " ID)
};

#define PRESS_7 "c7 t300000 s300000 " PRESSED
static const PartStep f04[] = {
	E(0, MASK, 13, 0, 0, ""), SWITCHES, R(14, 0, LOW_BIT), R(13, 0, LOW_BIT),
	A(7, 0, "c7 t299999 s299999 " ZERO), E(1, DATA, 14, 0, 0, LOW_BIT), R(13, 0, LOW_BIT),
	A(7, 4950000, PRESS_7), T(0, -1, AT_PRESS), R(14, 0, LOW_BIT), R(13, 1, "l1 i1 e1"),
	A(7, 4950000, PRESS_7), T(0, -1, "s300000 d13 D1 d31 D1 n300000 " DEADLINE)
};

static const PartStep f05[] = {
	Z("d34 D1 d2 D1 d15 D0 d143 D1 d14 D1 d13 D0 d123 D1 d12 D1 d120 D1 d1 D1 d31 D0"),
	E(0, SAMPLE, 0, 0, 0, "s0 a0 b0 " DARK "f1 X0 m1 Z1000"),
	E(0, BREAK, 2, 1, 0, ""), R(123, 1, HIGH_BIT), R(12, 1, HIGH_BIT), R(30, 0, LOW_BIT),
	A(10, 0, "c10 " ZERO), A(9, 0, "c9 r30 R0 " ZERO),
	E(150000000, BREAK, 2, 0, 0, "i30 I1"), R(123, 1, HIGH_BIT), R(12, 1, HIGH_BIT), R(30, 1, HIGH_BIT),
	A(9, 3300000, "c9 r30 R1 " HIGH_PIN), E(0, BYTE, 2, 0x55, 0, ""), R(30, 1, HIGH_BIT)
};

static const PartStep f06[] = {
	E(0, WATCH, 2, 0, 0, ""), O(2, 0, "p2 P0"), R(2, 0, "l0 i1 e0"), I(2, "p2 P1 w1"), R(2, 1, HIGH_BIT),
	E(0, TX, 0, 0, 0, ""), R(2, 1, HIGH_BIT)
};

#define LARGE_LOW "V2000000 u819 v409"
#define LARGE_HIGH "V1600000 u655 v327"
#define MEDIUM_LOW "V450000 u184 v92"
#define MEDIUM_HIGH "V250000 u102 v51"
#define MOTORS_LOW A(1, 2000000, "c1 r4 R0 " LARGE_LOW), A(13, 2000000, "c13 r62 R0 " LARGE_LOW), \
	A(0, 450000, "c0 r41 R0 " MEDIUM_LOW), A(14, 450000, "c14 r40 R0 " MEDIUM_LOW)
static const PartStep f07[] = {
	MOTORS_LOW, D(4, 1, "i4 I1"), D(41, 1, "i41 I1"), D(62, 1, "i62 I1"), D(40, 1, "i40 I1"),
	A(1, 1600000, "c1 r4 R1 " LARGE_HIGH), A(13, 1600000, "c13 r62 R1 " LARGE_HIGH),
	A(0, 250000, "c0 r41 R1 " MEDIUM_HIGH), A(14, 250000, "c14 r40 R1 " MEDIUM_HIGH)
};

static const PartStep s04_steps[] = {
	FRAME_(0x10c0), FRAME_(0x10c0), SELECT_(0x1664, "c1 r4 R0 " LARGE_LOW), HI(0x10, 0x16),
	D(4, 1, "i4 I1"), LO(0xc0, 0x64), SELECT_(0x151c, "c1 r4 R1 " LARGE_HIGH), HI(0x10, 0x15), LO(0xc0, 0x1c)
};

static const PartStep f08[] = {
	MOTORS_LOW, FRAME_(0x1040), FRAME_(0x1040), SELECT_(0x0170, "c0 r41 R0 " MEDIUM_LOW),
	D(41, 1, "i41 I1"), SELECT_(0x00cc, "c0 r41 R1 " MEDIUM_HIGH),
	A(1, 2000000, "c1 r4 R0 " LARGE_LOW), A(13, 2000000, "c13 r62 R0 " LARGE_LOW),
	A(14, 450000, "c14 r40 R0 " MEDIUM_LOW)
};

#define GAP(c) E(0, CONVERT, c, 0, 0, ZERO)
#define SUPPLY_OFF E(0, LOAD, 1500, 0, 1200000, "u491 v245"), GAP(2), A(3, 0, "c3 " ZERO), \
	A(4, 0, "c4 r6 R0 " ZERO), GAP(15), D(6, 1, "i6 I1")
#define SUPPLY_ON GAP(2), A(3, 0, "c3 " ZERO), GAP(15)
#define MV8 "V3950000 u1023 v808"
#define MV9 "V4450000 u1023 v911"
static const PartStep f09[] = {SUPPLY_OFF, SUPPLY_ON, A(4, 3950000, "c4 r6 R1 " MV8)};
static const PartStep f09_mv[] = {SUPPLY_OFF, SUPPLY_ON, A(4, 4450000, "c4 r6 R1 " MV9)};

static const PartStep f10[] = {
	E(0, MASK, 13, 0, 0, ""), FRAME_(0x1bc0), FRAME_(0x1bc0), SWITCHES,
	SELECT_(0x7000, "c7 t299999 s299999 " ZERO), HI(0x1b, 0x70), T(1, -1, AT_PRESS),
	LO(0xc0, 0x00), SELECT_(0x7fd4, PRESS_7), HI(0x1b, 0x7f), LO(0xc0, 0xd4)
};

#define SIX "a0 b0 R10000 A2500 M0 G100 B0 "
static const PartStep f11[] = {
	Q(1, 1, "s1 a0 b0 " DARK INF, 2), Q(1, 2, "s2 " SIX "D125 m1 X900 Z300", 3),
	Q(1, 3, "s3 " SIX "f1 m1 X900 Z300", -1)
};

static const PartStep f12[] = {
	TRY_(0), TRY_(1), TRY_(2), TRY_(3), TRY_(4), TRY_(5), TRY_(6), TRY_(7), TRY_(8), TRY_(9), TRY_(10),
	TRY_(11), TRY_(12), TRY_(27), TRY_(28), TRY_(29), TRY_(30), TRY_(31), TRY_(32), TRY_(33), TRY_(34)
};

static const PartStep f12_none[] = {
	A(6, 5000000, "c6 " FULL), D(6, 1, "i6 I1"), A(4, 0, "c4 r6 R1 " ZERO)
};

static const PartStep f12_named[] = {
	A(6, 417000, "c6 " ID), A(8, 5000000, "c8 " FULL), A(1, 450000, "c1 r4 R0 " MEDIUM_LOW),
	D(6, 1, "i6 I1"), A(4, 4294917000U, "c4 r6 R1 V4294917000 u1023 v1023")
};

static const PartStep f13[] = {
	TRY_(13), TRY_(14), TRY_(15), TRY_(16), TRY_(17), TRY_(18), TRY_(19), TRY_(20), TRY_(21), TRY_(22), TRY_(23),
	TRY_(24), TRY_(25), TRY_(26), Q(300000, 300000, "s300000 " LIGHT_ROW(0, 100), -1)
};

#define ROBOT_TICK "s0 d15 D0 " DEADLINE
#define FAILED_READ(g, c) FAIL_(BAD_READ, g), A(c, -1, "c" #c " r" #g " " ZERO)
static const PartStep f14[] = {
	T(0, 300000, ROBOT_TICK), FAIL_(BAD_SAMPLE, 0), T(0, -1, "s0"), A(5, -1, "c5 t0 s0 " ZERO),
	FAIL_(BAD_DRIVE, 15), T(0, -1, "s0 d15 D0"), FAIL_(BAD_DRIVE, 2), E(0, RESET, 0, 0, -1, "d34 D1 d2 D0"),
	FAILED_READ(13, 7), FAILED_READ(4, 1), FAILED_READ(41, 0), FAILED_READ(62, 13), FAILED_READ(40, 14),
	FAILED_READ(6, 4), FAIL_(GOOD, 0), A(2, 0, "c2 " ZERO), A(15, 0, "c15 " ZERO), A(16, -1, "c16 " ZERO),
	A(UINT32_MAX, -1, "c4294967295 " ZERO)
};

static const PartStep s09_steps[] = {
	E(10, ROUND, 0, 0, 300000, "s10 d15 D0 " DEADLINE), E(299990, ROUND, 0, 0, 10, ""),
	E(10, ROUND, 0, 0, 300000, "s300010 d15 D0 " DEADLINE)
};

static const PartStep f15[] = {
	A(4, 0, "c4 r6 R0 m9000 " ZERO), D(6, 1, "i6 I1"), A(4, 4450000, "c4 r6 R1 m9000 " MV9),
	E(0, BATTERY, 100, 0, 0, ""), A(4, 0, "c4 r6 R1 m100 " ZERO),
	E(0, BATTERY, 101, 0, 0, ""), A(4, 500, "c4 r6 R1 m101 V500 u0 v0")
};
static const PartStep f15_short[] = {D(6, 1, "i6 I1"), A(4, 3950000, "c4 r6 R1 " MV8)};

#define LATE_TICK "s900000 d15 D0 n900000 " DEADLINE
#define TOUCH_RESET "d34 D1 d2 D0 d15 D0 d143 D1 d14 D1 d13 D0 d123 D1 d12 D1 d30 D0 d120 D1 d1 D1 d31 D0"
static const PartStep f16[] = {
	T(900000, -1, LATE_TICK), Z(TOUCH_RESET), T(0, -1, LATE_TICK), Q(0, 300000, "s300000 a1 b0 " DARK INF, 600000)
};

#define EMPTY_MOTOR "c1 r4 R0 V2500000 u1023 v512"
static const PartStep f17[] = {
	A(1, 2500000, EMPTY_MOTOR), FRAME_(0x1080), FRAME_(0x1080), SELECT_(0x1ffc, EMPTY_MOTOR),
	FRAME_(0x10c0), FRAME_(0x10c0), SELECT_(0x1800, EMPTY_MOTOR)
};

#define LINE_15 "c5 r15 R1 " HIGH_PIN
static const PartStep f18[] = {
	O(15, 0, "p15 P0"), O(15, 1, "p15 P1"), R(15, 1, "l1 i0 e0"), A(5, 3300000, LINE_15),
	FRAME_(0x1280), FRAME_(0x1280), SELECT_(0x5ffc, LINE_15), FRAME_(0x12c0), FRAME_(0x12c0),
	SELECT_(0x5a8c, LINE_15), I(15, "p15 P0"), R(15, 0, LOW_BIT), SELECT_(0x5000, "c5 r15 R0 " ZERO)
};

#define TOUCH_5 A(5, 4950000, "c5 t0 s0 " PRESSED)
static const PartStep f19[] = {
	T(0, -1, "s0 d15 D1 i15 I1 n0 " DEADLINE), R(15, 1, HIGH_BIT), TOUCH_5,
	O(15, 0, "p15 P0"), R(15, 0, "l0 i1 e0"), TOUCH_5,
	T(0, -1, "s0 d15 D1 i15 I1 n0 " DEADLINE), R(15, 0, HIGH_BIT), TOUCH_5, I(15, "p15 P1"),
	R(15, 1, HIGH_BIT), TOUCH_5
};

#define COLOUR E(0, SAMPLE, 0, 0, 0, "s0 a0 b0 R0 A0 M50 G0 B0 D50 X0 Z0")
static const PartStep f20[] = {
	Z("d34 D1 d2 D1 d143 D1 d14 D1 d123 D1 d12 D1 d30 D0 d120 D1 d1 D1"),
	COLOUR, COLOUR, COLOUR, E(0, BREAK, 0, 0, 0, "i15 I1"), E(0, BREAK, 1, 0, 0, "i13 I1"),
	E(0, BREAK, 3, 0, 0, "i31 I1"), A(6, 0, "c6 " ZERO), A(8, 0, "c8 " ZERO), A(12, 0, "c12 " ZERO),
	A(5, 3300000, "c5 r15 R1 " HIGH_PIN), A(7, 3300000, "c7 r13 R1 " HIGH_PIN), A(11, 3300000, "c11 r31 R1 " HIGH_PIN)
};

static const PartStep s10_steps[] = {
	Z(EMPTY_RESET), O(34, 0, "p34 P0"), R(34, 0, "l0 i1 e0"), I(34, "p34 P1"), R(34, 1, HIGH_BIT)
};

static const PartStep skip_empty[] = {
	E(0, ROUND, 0, 0, -1, "k1 q1"), E(300000, ROUND, 0, 0, -1, ""), Z(EMPTY_RESET),
	E(0, ROUND, 0, 0, -1, "k1 q1")
};

static const PartStep skip_touch[] = {
	E(0, MASK, 13, 0, 0, ""), Z(TWO_RESET), E(0, ROUND, 0, 0, 300000, FIRST),
	E(299999, ROUND, 0, 0, 1, ""), R(13, 0, LOW_BIT), A(7, 0, "c7 t299999 s299999 " ZERO),
	E(1, ADC, 7, 0, 4950000, PRESS_7), R(13, 0, LOW_BIT), E(0, ROUND, 0, 0, -1, AT_PRESS),
	E(1, ROUND, 0, 0, -1, ""), R(13, 1, "l1 i1 e1")
};

static const PartStep skip_late[] = {
	E(900000, ROUND, 0, 0, -1, LATE_TICK), E(0, ROUND, 0, 0, -1, ""), Z(TOUCH_RESET),
	E(0, ROUND, 0, 0, -1, LATE_TICK)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", EMPTY, f01), PART_SCRIPT("F02", LIGHT, f02), PART_SCRIPT("F03", TWO, f03),
	PART_SCRIPT("F04", TWO, f04), PART_SCRIPT("F05", GYRO3, f05), PART_SCRIPT("F06", EMPTY, f06),
	PART_SCRIPT("F07", MOTORS, f07), PART_SCRIPT("F08", MOTORS, f08), PART_SCRIPT("F09", EMPTY, f09),
	PART_SCRIPT("F09, 9000", SUPPLY, f09_mv), PART_SCRIPT("F10", TWO, f10), PART_SCRIPT("F11", HALF, f11),
	PART_SCRIPT("F12", EMPTY, f12), PART_SCRIPT("F12, none", NONE, f12_none), PART_SCRIPT("F12, named", NAMED, f12_named),
	PART_SCRIPT("F13", COMMA, f13), PART_SCRIPT("F14", ROBOT, f14), PART_SCRIPT("F15", MV, f15),
	PART_SCRIPT("F15, short", SHORT, f15_short), PART_SCRIPT("F16", LATE, f16), PART_SCRIPT("F17", EMPTY, f17),
	PART_SCRIPT("F18", EMPTY, f18), PART_SCRIPT("F19", PRESS, f19), PART_SCRIPT("F20", SERIAL, f20),
	PART_SCRIPT("S04", MOTORS, s04_steps), PART_SCRIPT("S09", ROBOT + COUNT, s09_steps), PART_SCRIPT("S10", EMPTY, s10_steps),
	PART_SCRIPT("F01, skip", EMPTY + COUNT, skip_empty), PART_SCRIPT("F03, skip", TWO + COUNT, f03),
	PART_SCRIPT("F04, skip", TWO + COUNT, skip_touch), PART_SCRIPT("F10, skip", TWO + COUNT, f10),
	PART_SCRIPT("F14, skip", ROBOT + COUNT, f14), PART_SCRIPT("F16, skip", LATE + COUNT, skip_late)
};

/* S01 to S10 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; T -= f->l.origin; (void)T; return (condition); }
AT(s01_before, last->op == SAMPLE && last->a == 899999 && f->p.text == settings[LIGHT].text)
AT(s01_at, last->op == SAMPLE && last->a == 900000 && f->p.text == settings[LIGHT].text)
AT(s02_before, last->op == RESET && f->rank[3] == 2 && !f->l.pin[31].level && T == 0)
AT(s02_after, last->op == TICK && f->rank[3] == 2 && f->l.pin[31].level && T == 0)
AT(s03_before, last->op == BREAK && last->a == 2 && f->l.is_break[2])
AT(s03_after, last->op == BREAK && last->a == 2 && !f->l.is_break[2] && f->l.pin[30].level)
AT(s04, f->l.second && f->l.reply == 0x1664 && f->l.pin[4].level)
AT(s05, last->op == TICK && f->l.second && f->l.reply == 0x7000 && f->l.pin[13].level)
AT(s06, f->l.pin[2].watch && !f->l.pin[2].input && !f->l.pin[2].level && f->l.pin[2].in)
AT(s07, last->op == ADC && last->a == 7 && T == 300000 && f->rank[3] == 2 && !f->l.pin[13].level)
AT(s08, last->op == TICK && f->kind[0] == 1 && f->l.pin[15].level && !data(&f->l.pin[15]))
AT(s09, f->l.skip && f->p.robot && f->l.due == 300010 && f->l.contract == ATHRILL_DEVICE_TICK_DEADLINE)
AT(s10, !f->l.pin[34].input && !f->l.pin[34].level && f->l.pin[34].in && !f->l.pin[34].out)

static const PartMoment moments[] = {
	{"S01, before", s01_before}, {"S01, at", s01_at}, {"S02, before", s02_before}, {"S02, after", s02_after},
	{"S03, before", s03_before}, {"S03, after", s03_after}, {"S04", s04}, {"S05", s05}, {"S06", s06},
	{"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10}
};

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	static const unsigned lines[] = {2, 6, 15, 13, 30, 31, 34, 4, 41, 62, 40, 12, 14, 120, 123, 143};
	static const uint64 times[] = {0, 1, 2, 3, 299999, 300000, 600000, 899999, 900000};
	static const uint32 mv[] = {0, 100, 101, 8000, 9000, 8589934, 8589935, UINT32_MAX};
	unsigned g = PART_PICK(random, lines), b = part_random(random, 2);
	if (f->l.clock < 300000 && f->rank[3] == 2) {
		return (PartEvent){ADC, 7, 0};
	}
	if (!f->l.clock && f->p.robot && f->rank[3]) {
		return (PartEvent){TICK, 0, 0};
	}
	if (f->motor[0] == 1 && !f->l.pin[4].level && !f->l.fail && part_random(random, 3) != 0) {
		if (f->l.reply != 0x1664) {
			if (f->l.channel != 1 || !f->l.wide) {
				return (PartEvent){FRAME, 0x10c0, 0};
			}
			return (PartEvent){SELECT, 0, 0};
		}
		return f->l.second ? (PartEvent){DRIVE, 4, 1} : (PartEvent){HIGH, 0x10, 0};
	}
	switch (part_random(random, 25)) {
	case 0: return (PartEvent){RESET, 0, 0};
	case 1: case 2: case 3: return (PartEvent){TICK, 0, 0};
	case 4: case 5: return (PartEvent){ROUND, 0, 0};
	case 6: case 7:
		if (!f->p.robot) {
			return (PartEvent){b ? SAMPLE : NEXT, PART_PICK(random, times), 0};
		}
		return (PartEvent){BATTERY, PART_PICK(random, mv), 0};
	case 8: return (PartEvent){DRIVE, g, b};
	case 9: case 10: return (PartEvent){OUTPUT, g, b};
	case 11: return (PartEvent){INPUT, g, 0};
	case 12: return (PartEvent){DATA, g, 0};
	case 13: return (PartEvent){MASK, g, 0};
	case 14: return (PartEvent){WATCH, g, 0};
	case 15:
		for (unsigned i = 0; i < 4; i++) {
			if (f->kind[i] >= 2) {
				return (PartEvent){BREAK, i, b};
			}
		}
		return (PartEvent){DRIVE, g, b};
	case 16: return (PartEvent){FAIL, part_random(random, 4), g};
	case 17: return (PartEvent){FRAME, 0x1000U | (part_random(random, 16) << 7) | (b << 6), 0};
	case 18: return (PartEvent){SELECT, 0, 0};
	case 19: return (PartEvent){f->l.second ? LOW : HIGH, f->l.second ? 0xc0 : 0x10, 0};
	case 20: return (PartEvent){TRY, 3, 0};
	default: return (PartEvent){ADC, part_random(random, 17), 0};
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 9, 10, 10, 299999, 600000, 300000, 300000};
	static const PartStep begin[] = {E(0, BEGIN, 0, 0, 0, NULL), Z(NULL), T(0, 0, NULL)};
	static const PartCheck check = {
		.name = "ev3-ports", .configs = 2 * COUNT,
		.open = open_world, .close = close_world, .instance = instance, .model = apply, .carry = carry,
		.formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.runs = 64, .steps = 160
	};
	nothing_saved();
	PartCheck with_state = check;
	with_state.state = board->state;
	return part_check_main(&with_state, argc, argv);
}
