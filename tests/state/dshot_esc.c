/* docs/design/state/dshot-esc.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "test_check.h"
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif

enum { RUN, TICK, BYTE, COMMAND, ANSWER, STATUS, SEND, RESET };
enum { PASS, DROP, REPLACE, ERROR };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8 };
enum { MOST = 8, FAR = 0xffff };

/* P. A child of a UART answers on it. The board gives uart_send to others too, where it fails, or has none. */
static const struct {
	uint64 hz, loss;
	uint32 motors, loss_us, erpm, current_ma, voltage_mv, temperature;
	const char *poles;
	std_bool hooks, sink, trace;
	enum { CHILD, NO_CHILD, NO_SEND } line;
} parameters[] = {
	{60000000, 21600000, 1, 360000, 70000, 30000, 16000, 30, "12", TRUE, TRUE, FALSE, CHILD},
	{60000000, 21600000, 2, 360000, 70000, 30000, 16000, 30, "12", TRUE, TRUE, FALSE, CHILD},
	{60000000, 6000000, 2, 100000, 70000, 30000, 16000, 30, "2", TRUE, TRUE, TRUE, CHILD},
	{60000000, 0, 1, 0, 70000, 30000, 16000, 30, NULL, TRUE, FALSE, FALSE, NO_CHILD},
	{216000001, 1513, MOST, 7, 50000, 20000, 12345, 300, NULL, FALSE, TRUE, FALSE, NO_SEND}
};
enum { ONE, PAIR, TRACE, APART, BARE, CONFIG_COUNT };

/* What the source says of a motor. The first: nothing */
static const AthrillDeviceMotorStatus states[] = {
	{0, 0, 0, 0, FALSE}, {5000, 4.2F, 15.1F, 0, TRUE}, {5000, 9, 0, 0, FALSE}, {1000, 30, 16, 0, TRUE}, {-100, -3, 16, 0, TRUE}
};

/* What the hooks, the source and the line do next. It belongs to neither the model nor F. */
typedef struct {
	unsigned command, answer, state, fail, sent;
	uint16 value;
} Outside;

static void outside(Outside *o, const PartEvent *e)
{
	switch (e->op) {
	case COMMAND:
		o->command = (unsigned)e->a;
		o->value = (uint16)e->b;
		break;
	case ANSWER:
		o->answer = (unsigned)e->a;
		break;
	case STATUS:
		o->state = (unsigned)e->a;
		break;
	default:
		o->fail = (unsigned)e->a;
	}
}

static uint64 bits_of(float32 value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

/* The numbers of a line of the trace */
static void tell_line(const char *line)
{
	unsigned long long time;
	unsigned motor, frame, valid, action, value;
	double current, speed;
	if (sscanf(line, "time=%llu motor=%u frame=%x valid=%u action=%u value=%u", &time, &motor, &frame, &valid, &action,
			&value) == 6) {
		part_output('X', frame);
		part_output('O', valid);
		part_output('V', value);
	} else if (sscanf(line, "time=%llu motor=%u telemetry action=%u current_a=%lf erpm=%lf", &time, &motor, &action,
			&current, &speed) == 5) {
		part_output('A', (uint64)llround(current * 1000.0));
		part_output('E', (uint64)llround(speed));
	} else {
		char lost[80];
		(void)snprintf(lost, sizeof(lost), "time=%llu motor=%u signal-lost\n", time, motor);
		action = FAR;
		if (strcmp(line, lost) != 0) {
			part_fail("a line that nobody knows: %s", line);
		}
	}
	part_output('T', time);
	part_output('M', motor);
	part_output('K', action);
}


/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_dshot_esc_model;

typedef struct {
	void *esc;
	AthrillDeviceNode node;
	unsigned config;
	std_bool restoring;
	Outside outside;
	AthrillDevicePwmPeriodCallback period[MOST];
	void *motor[MOST];
	char path[128];
	long offset;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static std_bool restoring(void *context) { return ((World *)context)->restoring; }
static uint64 frequency(void *context) { return parameters[((World *)context)->config].hz; }

static sint32 host_value(void *context, const char *name, const char **value)
{
	World *w = context;
	std_bool trace = strcmp(name, "DEVICE_CONFIG_DSHOT_ESC_FILE") == 0;
	*value = trace ? w->path : parameters[w->config].poles;
	return trace ? (parameters[w->config].trace ? 0 : -1) :
		*value != NULL && strcmp(name, "DEVICE_CONFIG_ESC_MOTOR_POLES") == 0 ? 0 : -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	*data = &source;
	*size = sizeof(source);
	return parameters[((World *)context)->config].sink && strcmp(name, "value-source") == 0 ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	unsigned c = ((World *)context)->config;
	const struct { const char *name; uint32 value; } properties[] = {
		{"athrill,signal-timeout-us", parameters[c].loss_us}, {"athrill,telemetry-full-erpm", parameters[c].erpm},
		{"athrill,telemetry-full-current-ma", parameters[c].current_ma},
		{"athrill,telemetry-voltage-mv", parameters[c].voltage_mv},
		{"athrill,telemetry-temperature-c", parameters[c].temperature}
	};
	for (unsigned i = 0; i < PART_COUNT(properties) && index == 0U; i++) {
		if (strcmp(name, properties[i].name) == 0) {
			*value = properties[i].value;
			return 0;
		}
	}
	return -1;
}

static sint32 watch(void *context, uint32 channel, AthrillDevicePwmPeriodCallback callback, void *listener)
{
	World *w = context;
	w->period[channel] = callback;
	w->motor[channel] = listener;
	return 0;
}

static sint32 get_pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *channel)
{
	static const AthrillDevicePwmProviderOps ops = {.struct_size = sizeof(ops), .watch = watch};
	*channel = (AthrillDevicePwmChannel){&ops, context, index};
	return strcmp(name, "pwms") == 0 && index < parameters[((World *)context)->config].motors ? 0 : -1;
}

static sint32 output(void *context, const float32 *values, uint32 count)
{
	(void)world_of(context);
	part_output('s', count);
	for (uint32 i = 0; i < count; i++) {
		part_output('f', bits_of(values[i]));
	}
	return -1;	/* The model goes on all the same */
}

static sint32 get_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {.struct_size = sizeof(ops), .actuator_output = output};
	(void)name;
	*source = (AthrillDeviceValueSource){&ops, context};
	return 0;
}

static sint32 motor_status(void *context, uint32 motor, AthrillDeviceMotorStatus *status)
{
	World *w = world_of(context);
	part_output('m', motor);
	*status = states[w->outside.state];
	return w->outside.state != 0U ? 0 : -1;
}

static sint32 get_motor_status(void *context, const char *name, const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	static const AthrillDeviceMotorStatusOps status = {.struct_size = sizeof(status), .motor_status = motor_status};
	*ops = &status;
	*instance = context;
	return parameters[((World *)context)->config].hooks && strcmp(name, "value-source") == 0 ? 0 : -1;
}

/* The hooks. F tells the same and calls what follows them too. */
static void tell_command(uint32 motor, uint64 time, const AthrillDeviceEscCommand *c)
{
	part_output('c', motor);
	part_output('t', time);
	part_output('w', c->frame);
	part_output('o', c->valid);
	part_output('v', c->value);
	part_output('r', c->telemetry_request);
}

static sint32 rewrite_command(const Outside *o, AthrillDeviceEscCommand *c, AthrillDeviceEscFaultAction *action)
{
	*action = o->command == DROP ? ATHRILL_DEVICE_ESC_FAULT_DROP : o->command == REPLACE ? ATHRILL_DEVICE_ESC_FAULT_REPLACE :
		ATHRILL_DEVICE_ESC_FAULT_PASS;
	if (o->command == REPLACE) {
		c->value = o->value;
		c->valid = TRUE;
	}
	return o->command == ERROR ? -1 : 0;
}

static void tell_answer(uint32 motor, uint64 time, const AthrillDeviceEscTelemetry *a)
{
	part_output('h', motor);
	part_output('t', time);
	part_output('f', bits_of(a->temperature_c));
	part_output('f', bits_of(a->voltage_v));
	part_output('f', bits_of(a->current_a));
	part_output('f', bits_of(a->consumption_mah));
	part_output('f', bits_of(a->erpm));
}

static sint32 rewrite_answer(const Outside *o, AthrillDeviceEscTelemetry *a, AthrillDeviceEscFaultAction *action)
{
	*action = o->answer == DROP ? ATHRILL_DEVICE_ESC_FAULT_DROP : o->answer == REPLACE ? ATHRILL_DEVICE_ESC_FAULT_REPLACE :
		ATHRILL_DEVICE_ESC_FAULT_PASS;
	if (o->answer == REPLACE) {
		a->current_a = a->erpm = 0;
	}
	return o->answer == ERROR ? -1 : 0;
}

static sint32 command_hook(void *context, uint32 motor, uint64 time, AthrillDeviceEscCommand *command,
	AthrillDeviceEscFaultAction *action)
{
	World *w = world_of(context);
	tell_command(motor, time, command);
	return rewrite_command(&w->outside, command, action);
}

static sint32 answer_hook(void *context, uint32 motor, uint64 time, AthrillDeviceEscTelemetry *answer,
	AthrillDeviceEscFaultAction *action)
{
	World *w = world_of(context);
	tell_answer(motor, time, answer);
	return rewrite_answer(&w->outside, answer, action);
}

static sint32 get_esc_fault(void *context, const char *name, const AthrillDeviceEscFaultOps **ops, void **instance)
{
	static const AthrillDeviceEscFaultOps hooks = {
		.struct_size = sizeof(hooks), .command = command_hook, .telemetry = answer_hook
	};
	*ops = &hooks;
	*instance = context;
	return parameters[((World *)context)->config].hooks && strcmp(name, "fault-model") == 0 ? 0 : -1;
}

static sint32 uart_send(void *context, uint8 data)
{
	World *w = world_of(context);
	part_output('u', data);
	return parameters[w->config].line != CHILD || ++w->outside.sent == w->outside.fail ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_property = get_property, .get_u32 = get_u32};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .restoring = restoring,
		.time_frequency_hz = frequency, .host_value = host_value
	};
	AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = get_source, .get_pwm = get_pwm, .get_esc_fault = get_esc_fault,
		.get_motor_status = get_motor_status, .uart_send = uart_send
	};
	static AthrillDeviceResourceOps kept[2];
	static unsigned number;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	kept[0] = kept[1] = resources;
	kept[1].uart_send = NULL;
	w->config = config;
	w->restoring = restore;
	(void)snprintf(w->path, sizeof(w->path), "%s/esc-%ld-%u", TEST_TMP_DIR, (long)getpid(), number++);
	w->node = (AthrillDeviceNode){.path = "/esc", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&kept[parameters[config].line == NO_SEND], w};
	if (model->create(&create, &w->esc) != 0 || model->connect(w->esc, &connect) != 0 || model->reset(w->esc) != 0) {
		part_fail("cannot create the ESC");
	}
	w->restoring = FALSE;
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->esc);
	if (parameters[w->config].trace) {
		(void)remove(w->path);
	}
	free(w);
}

static void *instance(void *world) { return ((World *)world)->esc; }
static void carry(void *from, void *to) { ((World *)to)->outside = ((World *)from)->outside; }

/* The lines that are new in the file */
static void read_trace(World *w)
{
	char line[128];
	(void)fflush(NULL);
	FILE *file = fopen(w->path, "r");
	if (file == NULL || fseek(file, w->offset, SEEK_SET) != 0) {
		part_fail("the trace is not there");
	}
	while (fgets(line, sizeof(line), file) != NULL) {
		tell_line(line);
	}
	w->offset = ftell(file);
	(void)fclose(file);
}

#define MOTOR(e) ((uint32)(e)->a & 0xffU)
#define ENABLED(e) (((e)->a >> 8 & 1U) != 0U)
#define COUNT(e) ((e)->a >> 16)
#define PERIOD(e) ((e)->b & UINT32_MAX)
#define HIGH(e) ((e)->b >> 32)

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {.contract = ATHRILL_DEVICE_TICK_NONE};
	uint64 answer = 0;
	w->outside.sent = 0;
	switch (e->op) {
	case RUN: {
		AthrillDevicePwmSample sample = {ENABLED(e), PERIOD(e), HIGH(e)};
		w->period[MOTOR(e)](w->motor[MOTOR(e)], MOTOR(e), clock, COUNT(e), &sample);
		break;
	}
	case TICK:
		answer = (uint64)(int64_t)model->tick(w->esc, clock, &result);
		part_output('d', result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
		part_output('i', result.next_event_interval);
		break;
	case BYTE:
		return (uint64)(int64_t)model->uart->receive_byte(w->esc, (uint8)e->a);
	case RESET:
		return (uint64)(int64_t)model->reset(w->esc);
	default:
		outside(&w->outside, e);
		return 0;
	}
	if (parameters[w->config].trace) {
		read_trace(w);
	}
	return answer;
}

/* F */

#define LINES(X) X(Z01) X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(P07) X(P08) X(G01) X(G02) X(G03) X(G04) X(G05) X(V01) \
	X(M01) X(M02) X(M03) X(I01) X(I02) X(U01) X(U02) X(U03) X(U04) X(D01) X(D02) X(D03) X(D04) X(B01)
PART_LINES(LINES);

typedef struct {
	uint32 k, w;
	std_bool bad, gap;
	uint64 first, last;
	float32 q, a;
} Motor;

typedef struct {
	unsigned config, count;
	Outside outside;
	Motor motor[MOST];
	uint64 now;
	char lines[8][128];		/* of the trace, in this event */
	unsigned line_count;
} F;

static void reset(F *f)
{
	L(Z01);
	memset(f->motor, 0, sizeof(f->motor));
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->count = parameters[config].motors;
	reset(f);
}

#define TRACED(f, ...) \
	do { \
		if (parameters[(f)->config].trace) { \
			(void)snprintf((f)->lines[(f)->line_count++], sizeof((f)->lines[0]), __VA_ARGS__); \
		} \
	} while (0)

static void set(F *f, Motor *m, float32 value)
{
	L(V01);
	std_bool changed = value != m->q;
	m->q = value;
	if (changed && parameters[f->config].sink) {
		part_output('s', f->count);
		for (unsigned i = 0; i < f->count; i++) {
			part_output('f', bits_of(f->motor[i].q));
		}
	}
}

static AthrillDeviceEscTelemetry motor_now(const F *f, const Motor *m, unsigned known)
{
	const AthrillDeviceMotorStatus *s = &states[f->outside.state];
	float32 full = (float32)parameters[f->config].current_ma / 1000.0F;
	L(M01);
	AthrillDeviceEscTelemetry now = {
		(float32)parameters[f->config].temperature, (float32)parameters[f->config].voltage_mv / 1000.0F,
		full * m->q * m->q, m->a, (float32)parameters[f->config].erpm * m->q
	};
	if (parameters[f->config].hooks) {
		part_output('m', (uint64)(m - f->motor));
		if (f->outside.state != 0U) {
			const char *poles = parameters[f->config].poles;
			L(M02);
			now.erpm = s->rpm * ((float32)(poles != NULL ? atoi(poles) : 14) / 2.0F);
			now.voltage_v = (known & N3) && !(s->voltage_v > 0) ? now.voltage_v : s->voltage_v;
			if (s->has_current) {
				L(M03);
				now.current_a = s->current_a > 0 ? s->current_a : 0;
			}
		}
	}
	return now;
}

static void integrate(F *f, Motor *m, uint64 t, unsigned known)
{
	if (t > m->last) {
		L(I01);
		float32 seconds = (float32)(t - m->last) / (float32)parameters[f->config].hz;
		float32 current = motor_now(f, m, known).current_a;
		L(I02);
		m->a += current * seconds / 3.6F;
	}
	m->last = t;
}

static uint32 rounded(float32 value, uint32 most)
{
	return !(value > 0) ? 0 : value >= (float32)most ? most : (uint32)(value + 0.5F);
}

static void answer(F *f, Motor *m, uint64 t, unsigned known)
{
	uint32 i = (uint32)(m - f->motor);
	std_bool child = parameters[f->config].line == CHILD;
	AthrillDeviceEscFaultAction action = ATHRILL_DEVICE_ESC_FAULT_PASS;
	if (!child && !((known & N4) && parameters[f->config].line == NO_CHILD)) {
		return;
	}
	L(U01);
	AthrillDeviceEscTelemetry now = motor_now(f, m, known);
	if (parameters[f->config].hooks) {
		L(U02);
		tell_answer(i, t, &now);
		if (rewrite_answer(&f->outside, &now, &action) != 0) {
			action = ATHRILL_DEVICE_ESC_FAULT_DROP;
		}
	}
	TRACED(f, "time=%llu motor=%u telemetry action=%u current_a=%.3f erpm=%.0f\n", (unsigned long long)t, i,
		(unsigned)action, (double)now.current_a, (double)now.erpm);
	if (action == ATHRILL_DEVICE_ESC_FAULT_DROP) {
		return;
	}
	L(U03);
	const uint32 words[4] = {
		rounded(now.voltage_v * 100.0F, 65535), rounded(now.current_a * 100.0F, 65535), rounded(now.consumption_mah, 65535),
		rounded(now.erpm / 100.0F, 65535)
	};
	uint8 crc = 0;
	for (unsigned n = 0; n < 10U; n++) {
		uint8 byte = (uint8)(n == 0U ? rounded(now.temperature_c, 255) : n == 9U ? crc : words[(n - 1U) / 2U] >> (n & 1U ? 8 : 0));
		crc ^= byte;
		for (unsigned bit = 0; bit < 8U; bit++) {
			crc = (uint8)(crc << 1 ^ (crc & 0x80U ? 7 : 0));
		}
		part_output('u', byte);
		if (!child || n + 1U == f->outside.fail) {
			L(U04);
			return;
		}
	}
}

static void frame(F *f, Motor *m, uint64 t, uint32 w, std_bool valid, unsigned known)
{
	uint32 i = (uint32)(m - f->motor);
	AthrillDeviceEscCommand c = {(uint16)w, valid, (uint16)(w >> 5), (w >> 4 & 1U) != 0U};
	AthrillDeviceEscFaultAction action = ATHRILL_DEVICE_ESC_FAULT_PASS;
	L(G01);
	if (parameters[f->config].hooks) {
		L(G02);
		tell_command(i, t, &c);
		if (rewrite_command(&f->outside, &c, &action) != 0) {
			action = ATHRILL_DEVICE_ESC_FAULT_DROP;
		}
	}
	TRACED(f, "time=%llu motor=%u frame=0x%04x valid=%u action=%u value=%u\n", (unsigned long long)t, i, (unsigned)c.frame,
		(unsigned)c.valid, (unsigned)action, (unsigned)c.value);
	if (action == ATHRILL_DEVICE_ESC_FAULT_DROP || !c.valid) {
		L(G03);
		return;
	}
	L(G04);
	integrate(f, m, t, known);
	uint32 value = c.value > 2047U ? 2047U : c.value;
	set(f, m, value < 48U ? 0.0F : (float32)(value - 48U) / 1999.0F);
	if (c.telemetry_request) {
		L(G05);
		answer(f, m, t, known);
	}
}

static std_bool rate(uint64 p, uint64 hz)
{
	for (uint32 r = 150; r <= 1200U; r *= 2U) {
		uint64 thousand = hz / r;
		if (100000U * p >= 85U * thousand && 100000U * p <= 115U * thousand) {
			return TRUE;
		}
	}
	return FALSE;
}

static int bit(uint64 h, uint64 p)
{
	return 100U * h >= 20U * p && 100U * h <= 45U * p ? 0 : 100U * h >= 55U * p && 100U * h <= 90U * p ? 1 : -1;
}

static std_bool crc(uint32 w) { return ((w ^ w >> 4 ^ w >> 8 ^ w >> 12) & 15U) == 0U; }

static void run(F *f, const PartEvent *e, unsigned known)
{
	Motor *m = &f->motor[MOTOR(e)];
	uint64 p = PERIOD(e), h = HIGH(e), count = COUNT(e), t = f->now;
	std_bool idle = !ENABLED(e) || h == 0U || p == 0U;
	L(P01);
	if (idle) {
		L(P02);
		if (m->k > 0U) {
			frame(f, m, t, m->w << (16U - m->k), FALSE, known);
		}
		L(P03);
		m->k = 0;
		m->gap = FALSE;
		return;
	}
	if ((known & N2) && count > 18U) {
		count = 18;
	}
	for (; count > 0U; count--, t += p) {
		if (m->k == 0U) {
			L(P04);
			m->w = 0;
			m->bad = m->gap;
			m->gap = FALSE;
			m->first = p;
		}
		L(P05);
		int b = bit(h, p);
		if (b < 0 || !rate(p, parameters[f->config].hz) || 100U * p < 98U * m->first || 100U * p > 102U * m->first) {
			m->bad = TRUE;
		}
		L(P06);
		m->w = (m->w << 1 | (b == 1)) & 0xffffU;
		m->k++;
		if (m->k == 16U) {
			L(P07);
			frame(f, m, t + p, m->w, !m->bad && crc(m->w), known);
			L(P08);
			m->k = 0;
			m->gap = TRUE;
		}
	}
}

static uint64 tick(F *f, unsigned known)
{
	uint64 loss = parameters[f->config].loss, interval = UINT64_MAX;
	L(D01);
	for (unsigned i = 0; loss != 0U && i < f->count; i++) {
		Motor *m = &f->motor[i];
		uint64 due = m->last + loss;
		if (!(m->q > 0)) {
			continue;
		}
		if (f->now < due) {
			L(D02);
			interval = due - f->now < interval ? due - f->now : interval;
			continue;
		}
		L(D03);
		TRACED(f, "time=%llu motor=%u signal-lost\n", (unsigned long long)f->now, i);
		if (!(known & N1)) {
			integrate(f, m, due, known);
		}
		set(f, m, 0);
	}
	L(D04);
	return interval;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = clock;
	f->line_count = 0;
	switch (e->op) {
	case RUN:
		run(f, e, known);
		break;
	case TICK: {
		uint64 interval = tick(f, known);
		part_output('d', 1);
		part_output('i', interval);
		break;
	}
	case BYTE:
		L(B01);
		break;
	case RESET:
		reset(f);
		break;
	default:
		outside(&f->outside, e);
	}
	for (unsigned i = 0; i < f->line_count; i++) {	/* The test reads the file afterwards */
		tell_line(f->lines[i]);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < f->count; i++) {
		const Motor *m = &f->motor[i];
		if (m->k > 0U) {
			part_x(to, "motors.bits", m->w);
		} else {
			part_x_any(to, "motors.bits");
		}
		part_x(to, "motors.count", m->k);
		if (m->k > 0U) {
			part_x(to, "motors.broken", m->bad);
		} else {
			part_x_any(to, "motors.broken");
		}
		part_x(to, "motors.need_idle", m->gap);
		if (m->k > 0U && !m->bad) {
			part_x(to, "motors.bit_period", m->first);
		} else {
			part_x_any(to, "motors.bit_period");
		}
		part_x(to, "motors.command", bits_of(m->q));
		part_x(to, "motors.last_valid", m->last);
		part_x(to, "motors.consumption_mah", bits_of(m->a));
	}
}

static uint64 saved_of(const PartX *saved, const char *member, unsigned motor)
{
	char name[48];
	(void)snprintf(name, sizeof(name), "motors.%s[%u]", member, motor);
	return part_value(saved, name);
}

static float32 float_of(uint64 bits)
{
	uint32 low = (uint32)bits;
	float32 value;
	memcpy(&value, &low, sizeof(value));
	return value;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	for (unsigned i = 0; i < f->count; i++) {
		uint64 k = saved_of(saved, "count", i);
		float32 q = float_of(saved_of(saved, "command", i)) * 1999.0F;
		PART_CHECK(k < 16U && (k == 0U || (!saved_of(saved, "need_idle", i) && saved_of(saved, "bits", i) >> k == 0U)), "C01");
		PART_CHECK(k == 0U || saved_of(saved, "broken", i) || rate(saved_of(saved, "bit_period", i), parameters[f->config].hz),
			"C02");
		PART_CHECK(q >= 0 && q < 1999.5F && fabsf(q - roundf(q)) < 0.01F, "C03");
		PART_CHECK(float_of(saved_of(saved, "consumption_mah", i)) >= 0, "C04");
	}
}

/* A tick comes up to 1000 clocks late here */
static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = PART_NO_CLOCK, loss = parameters[f->config].loss;
	for (unsigned i = 0; loss != 0U && i < f->count; i++) {
		if (f->motor[i].q > 0) {
			uint64 at = f->motor[i].last + loss;
			at = at > f->now ? at : at + 1000U > f->now ? at + 1000U : f->now;
			next = at < next ? at : next;
		}
	}
	return next;
}

/* The next bits of a word that a motor takes, mostly */
static PartEvent bits(PartRandom *r, const F *f)
{
	static const uint32 lengths[] = {100, 100, 100, 50, 200, 400, 85, 84, 115, 116}, odd[] = {0, 1, 19, 20, 45, 46, 50, 54, 55, 90, 91, 100};
	uint32 i = part_random(r, f->count < 3U ? f->count : 3U);
	const Motor *m = &f->motor[i];
	uint32 one = part_random(r, 2), count = 1;
	uint64 p = m->k > 0U ? m->first : PART_PICK(r, lengths) * (parameters[f->config].hz / 1000000U) / 60U;
	if (part_random(r, 60) == 0U) {
		p += part_random(r, 5);
	}
	if ((m->gap && part_random(r, 6)) || part_random(r, 80) == 0U) {
		uint32 enabled = part_random(r, 2);
		return (PartEvent){RUN, i | (uint64)enabled << 8 | (uint64)(1U + part_random(r, 40)) << 16, p};
	}
	if (m->k == 0U || (m->k == 1U && part_random(r, 3))) {
		count = 1U + part_random(r, part_random(r, 10) ? 4 : 40);
	}
	if (m->k == 11U) {
		one = part_random(r, 4) != 0U;
	} else if (m->k >= 12U && part_random(r, 30)) {	/* the right CRC */
		uint32 data = m->w >> (m->k - 12U);
		one = (data ^ data >> 4 ^ data >> 8) >> (15U - m->k) & 1U;
	}
	uint64 high = p * (part_random(r, 60) ? (one ? 67U : 33U) : PART_PICK(r, odd)) / 100U;
	return (PartEvent){RUN, i | 1U << 8 | (uint64)count << 16, p | high << 32};
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 values[] = {0, 47, 48, 49, 1000, 2047, 2048, 65535};
	switch (part_random(r, 120)) {
	case 0: {
		unsigned op = part_random(r, 4) ? BYTE : RESET;
		return (PartEvent){op, part_random(r, 256), 0};
	}
	case 1: {
		uint32 motor = part_random(r, 4);
		return (PartEvent){COMMAND, motor, PART_PICK(r, values)};
	}
	case 2:
		return (PartEvent){ANSWER, part_random(r, 4), 0};
	case 3:
		return (PartEvent){STATUS, part_random(r, PART_COUNT(states)), 0};
	case 4:
		return (PartEvent){SEND, part_random(r, 12), 0};
	case 5: case 6:
		return (PartEvent){COMMAND, PASS, 0};
	case 7: case 8: case 9: case 10:
		return (PartEvent){TICK, 0, 0};
	default:
		return bits(r, context);
	}
}

/* The table of the specification. The time is what passes before the step. The expected values come from a small program
 * apart from F. A run is {motor | enabled << 8 | periods << 16, length | high << 32}. */

static const PartStep f01[] = {
	{0, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t1600 w33547 o1 v1048 r0 m0 s2 f1056968804 f0"},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 1 | 1 << 8 | 11 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1100, {RUN, 1 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 1 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 1 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0,
		"c1 t3300 w65518 o1 v2047 r0 m1 s2 f1056968804 f1065353216"},
	{100, {RUN, 1 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0, "c0 t5000 w33547 o1 v1048 r0 m0"},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 1 | 1 << 8 | 11 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1100, {RUN, 1 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 1 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 1 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, "c1 t6700 w65518 o1 v2047 r0 m1"},
	{100, {RUN, 1 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f02[] = {
	{0, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, "c0 t1600 w33546 o0 v1048 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 10 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1000, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, "c0 t2700 w65472 o0 v2046 r0"},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t4400 w16005 o1 v500 r0 m0 s1 f1046972974"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, "c0 t6000 w48008 o0 v1500 r0"},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 0 << 8 | 1 << 16, 100 | (uint64)50 << 32}, 0, "c0 t6400 w57344 o0 v1792 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 0 | (uint64)50 << 32}, 0, "c0 t6600 w32768 o0 v1024 r0"}
};

static const PartStep f03[] = {
	{0, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)45 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t1600 w16005 o1 v500 r0 m0 s1 f1046972974"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)46 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t3300 w16005 o0 v500 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)20 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t5000 w16005 o1 v500 r0 m0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)19 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t6700 w16005 o0 v500 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)55 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t8400 w16005 o1 v500 r0 m0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)54 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t10100 w11909 o0 v372 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)90 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t11800 w16005 o1 v500 r0 m0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)91 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t13500 w11909 o0 v372 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f04[] = {
	{0, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 102 | (uint64)34 << 32}, 0, ""},
	{102, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t1602 w16005 o1 v500 r0 m0 s1 f1046972974"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 103 | (uint64)34 << 32}, 0, ""},
	{103, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t3305 w16005 o0 v500 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 98 | (uint64)34 << 32}, 0, ""},
	{98, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t5003 w16005 o1 v500 r0 m0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 97 | (uint64)34 << 32}, 0, ""},
	{97, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t6700 w16005 o0 v500 r0"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f05[] = {
	{0, {RUN, 0 | 1 << 8 | 3 << 16, 85 | (uint64)28 << 32}, 0, ""},
	{255, {RUN, 0 | 1 << 8 | 1 << 16, 85 | (uint64)56 << 32}, 0, ""},
	{85, {RUN, 0 | 1 << 8 | 1 << 16, 85 | (uint64)28 << 32}, 0, ""},
	{85, {RUN, 0 | 1 << 8 | 3 << 16, 85 | (uint64)56 << 32}, 0, ""},
	{255, {RUN, 0 | 1 << 8 | 2 << 16, 85 | (uint64)28 << 32}, 0, ""},
	{170, {RUN, 0 | 1 << 8 | 1 << 16, 85 | (uint64)56 << 32}, 0, ""},
	{85, {RUN, 0 | 1 << 8 | 2 << 16, 85 | (uint64)28 << 32}, 0, ""},
	{170, {RUN, 0 | 1 << 8 | 1 << 16, 85 | (uint64)56 << 32}, 0, ""},
	{85, {RUN, 0 | 1 << 8 | 2 << 16, 85 | (uint64)28 << 32}, 0,
		"c0 t1360 w5924 o1 v185 r0 m0 s1 f1032608690"},
	{170, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 84 | (uint64)27 << 32}, 0, ""},
	{252, {RUN, 0 | 1 << 8 | 1 << 16, 84 | (uint64)56 << 32}, 0, ""},
	{84, {RUN, 0 | 1 << 8 | 1 << 16, 84 | (uint64)27 << 32}, 0, ""},
	{84, {RUN, 0 | 1 << 8 | 3 << 16, 84 | (uint64)56 << 32}, 0, ""},
	{252, {RUN, 0 | 1 << 8 | 5 << 16, 84 | (uint64)27 << 32}, 0, ""},
	{420, {RUN, 0 | 1 << 8 | 2 << 16, 84 | (uint64)56 << 32}, 0, ""},
	{168, {RUN, 0 | 1 << 8 | 1 << 16, 84 | (uint64)27 << 32}, 0, "c0 t2804 w5894 o0 v184 r0"},
	{84, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 115 | (uint64)37 << 32}, 0, ""},
	{345, {RUN, 0 | 1 << 8 | 2 << 16, 115 | (uint64)77 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 1 << 16, 115 | (uint64)37 << 32}, 0, ""},
	{115, {RUN, 0 | 1 << 8 | 1 << 16, 115 | (uint64)77 << 32}, 0, ""},
	{115, {RUN, 0 | 1 << 8 | 1 << 16, 115 | (uint64)37 << 32}, 0, ""},
	{115, {RUN, 0 | 1 << 8 | 3 << 16, 115 | (uint64)77 << 32}, 0, ""},
	{345, {RUN, 0 | 1 << 8 | 2 << 16, 115 | (uint64)37 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 1 << 16, 115 | (uint64)77 << 32}, 0, ""},
	{115, {RUN, 0 | 1 << 8 | 1 << 16, 115 | (uint64)37 << 32}, 0, ""},
	{115, {RUN, 0 | 1 << 8 | 1 << 16, 115 | (uint64)77 << 32}, 0,
		"c0 t4744 w6885 o1 v215 r0 m0 s1 f1034622963"},
	{115, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 116 | (uint64)38 << 32}, 0, ""},
	{348, {RUN, 0 | 1 << 8 | 2 << 16, 116 | (uint64)77 << 32}, 0, ""},
	{232, {RUN, 0 | 1 << 8 | 1 << 16, 116 | (uint64)38 << 32}, 0, ""},
	{116, {RUN, 0 | 1 << 8 | 2 << 16, 116 | (uint64)77 << 32}, 0, ""},
	{232, {RUN, 0 | 1 << 8 | 4 << 16, 116 | (uint64)38 << 32}, 0, ""},
	{464, {RUN, 0 | 1 << 8 | 1 << 16, 116 | (uint64)77 << 32}, 0, ""},
	{116, {RUN, 0 | 1 << 8 | 1 << 16, 116 | (uint64)38 << 32}, 0, ""},
	{116, {RUN, 0 | 1 << 8 | 1 << 16, 116 | (uint64)77 << 32}, 0, ""},
	{116, {RUN, 0 | 1 << 8 | 1 << 16, 116 | (uint64)38 << 32}, 0, "c0 t6700 w6922 o0 v216 r0"},
	{116, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 43 | (uint64)14 << 32}, 0, ""},
	{129, {RUN, 0 | 1 << 8 | 1 << 16, 43 | (uint64)28 << 32}, 0, ""},
	{43, {RUN, 0 | 1 << 8 | 3 << 16, 43 | (uint64)14 << 32}, 0, ""},
	{129, {RUN, 0 | 1 << 8 | 4 << 16, 43 | (uint64)28 << 32}, 0, ""},
	{172, {RUN, 0 | 1 << 8 | 1 << 16, 43 | (uint64)14 << 32}, 0, ""},
	{43, {RUN, 0 | 1 << 8 | 3 << 16, 43 | (uint64)28 << 32}, 0, ""},
	{129, {RUN, 0 | 1 << 8 | 1 << 16, 43 | (uint64)14 << 32}, 0,
		"c0 t7488 w4590 o1 v143 r0 m0 s1 f1027778631"},
	{43, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 42 | (uint64)13 << 32}, 0, ""},
	{126, {RUN, 0 | 1 << 8 | 1 << 16, 42 | (uint64)28 << 32}, 0, ""},
	{42, {RUN, 0 | 1 << 8 | 3 << 16, 42 | (uint64)13 << 32}, 0, ""},
	{126, {RUN, 0 | 1 << 8 | 3 << 16, 42 | (uint64)28 << 32}, 0, ""},
	{126, {RUN, 0 | 1 << 8 | 2 << 16, 42 | (uint64)13 << 32}, 0, ""},
	{84, {RUN, 0 | 1 << 8 | 2 << 16, 42 | (uint64)28 << 32}, 0, ""},
	{84, {RUN, 0 | 1 << 8 | 2 << 16, 42 | (uint64)13 << 32}, 0, "c0 t8260 w4556 o0 v142 r0"},
	{84, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 57 | (uint64)18 << 32}, 0, ""},
	{171, {RUN, 0 | 1 << 8 | 1 << 16, 57 | (uint64)38 << 32}, 0, ""},
	{57, {RUN, 0 | 1 << 8 | 2 << 16, 57 | (uint64)18 << 32}, 0, ""},
	{114, {RUN, 0 | 1 << 8 | 3 << 16, 57 | (uint64)38 << 32}, 0, ""},
	{171, {RUN, 0 | 1 << 8 | 1 << 16, 57 | (uint64)18 << 32}, 0, ""},
	{57, {RUN, 0 | 1 << 8 | 1 << 16, 57 | (uint64)38 << 32}, 0, ""},
	{57, {RUN, 0 | 1 << 8 | 1 << 16, 57 | (uint64)18 << 32}, 0, ""},
	{57, {RUN, 0 | 1 << 8 | 1 << 16, 57 | (uint64)38 << 32}, 0, ""},
	{57, {RUN, 0 | 1 << 8 | 3 << 16, 57 | (uint64)18 << 32}, 0,
		"c0 t9272 w5032 o1 v157 r0 m0 s1 f1029658619"},
	{171, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 58 | (uint64)19 << 32}, 0, ""},
	{174, {RUN, 0 | 1 << 8 | 1 << 16, 58 | (uint64)38 << 32}, 0, ""},
	{58, {RUN, 0 | 1 << 8 | 2 << 16, 58 | (uint64)19 << 32}, 0, ""},
	{116, {RUN, 0 | 1 << 8 | 4 << 16, 58 | (uint64)38 << 32}, 0, ""},
	{232, {RUN, 0 | 1 << 8 | 2 << 16, 58 | (uint64)19 << 32}, 0, ""},
	{116, {RUN, 0 | 1 << 8 | 3 << 16, 58 | (uint64)38 << 32}, 0, ""},
	{174, {RUN, 0 | 1 << 8 | 1 << 16, 58 | (uint64)19 << 32}, 0, "c0 t10300 w5070 o0 v158 r0"},
	{58, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 170 | (uint64)56 << 32}, 0, ""},
	{340, {RUN, 0 | 1 << 8 | 1 << 16, 170 | (uint64)113 << 32}, 0, ""},
	{170, {RUN, 0 | 1 << 8 | 4 << 16, 170 | (uint64)56 << 32}, 0, ""},
	{680, {RUN, 0 | 1 << 8 | 3 << 16, 170 | (uint64)113 << 32}, 0, ""},
	{510, {RUN, 0 | 1 << 8 | 2 << 16, 170 | (uint64)56 << 32}, 0, ""},
	{340, {RUN, 0 | 1 << 8 | 4 << 16, 170 | (uint64)113 << 32}, 0,
		"c0 t13120 w8655 o1 v270 r0 m0 s1 f1038315797"},
	{680, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 169 | (uint64)55 << 32}, 0, ""},
	{338, {RUN, 0 | 1 << 8 | 1 << 16, 169 | (uint64)113 << 32}, 0, ""},
	{169, {RUN, 0 | 1 << 8 | 4 << 16, 169 | (uint64)55 << 32}, 0, ""},
	{676, {RUN, 0 | 1 << 8 | 2 << 16, 169 | (uint64)113 << 32}, 0, ""},
	{338, {RUN, 0 | 1 << 8 | 1 << 16, 169 | (uint64)55 << 32}, 0, ""},
	{169, {RUN, 0 | 1 << 8 | 1 << 16, 169 | (uint64)113 << 32}, 0, ""},
	{169, {RUN, 0 | 1 << 8 | 1 << 16, 169 | (uint64)55 << 32}, 0, ""},
	{169, {RUN, 0 | 1 << 8 | 1 << 16, 169 | (uint64)113 << 32}, 0, ""},
	{169, {RUN, 0 | 1 << 8 | 2 << 16, 169 | (uint64)55 << 32}, 0, ""},
	{338, {RUN, 0 | 1 << 8 | 1 << 16, 169 | (uint64)113 << 32}, 0, "c0 t15924 w8617 o0 v269 r0"},
	{169, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 230 | (uint64)75 << 32}, 0, ""},
	{460, {RUN, 0 | 1 << 8 | 1 << 16, 230 | (uint64)154 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 1 << 16, 230 | (uint64)75 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 1 << 16, 230 | (uint64)154 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 2 << 16, 230 | (uint64)75 << 32}, 0, ""},
	{460, {RUN, 0 | 1 << 8 | 1 << 16, 230 | (uint64)154 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 1 << 16, 230 | (uint64)75 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 1 << 16, 230 | (uint64)154 << 32}, 0, ""},
	{230, {RUN, 0 | 1 << 8 | 2 << 16, 230 | (uint64)75 << 32}, 0, ""},
	{460, {RUN, 0 | 1 << 8 | 4 << 16, 230 | (uint64)154 << 32}, 0,
		"c0 t19704 w10575 o1 v330 r0 m0 s1 f1041265867"},
	{920, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 231 | (uint64)76 << 32}, 0, ""},
	{462, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)154 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)76 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)154 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 2 << 16, 231 | (uint64)76 << 32}, 0, ""},
	{462, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)154 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)76 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 2 << 16, 231 | (uint64)154 << 32}, 0, ""},
	{462, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)76 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 2 << 16, 231 | (uint64)154 << 32}, 0, ""},
	{462, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)76 << 32}, 0, ""},
	{231, {RUN, 0 | 1 << 8 | 1 << 16, 231 | (uint64)154 << 32}, 0, "c0 t23500 w10605 o0 v331 r0"},
	{231, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 340 | (uint64)112 << 32}, 0, ""},
	{680, {RUN, 0 | 1 << 8 | 2 << 16, 340 | (uint64)227 << 32}, 0, ""},
	{680, {RUN, 0 | 1 << 8 | 1 << 16, 340 | (uint64)112 << 32}, 0, ""},
	{340, {RUN, 0 | 1 << 8 | 3 << 16, 340 | (uint64)227 << 32}, 0, ""},
	{1020, {RUN, 0 | 1 << 8 | 5 << 16, 340 | (uint64)112 << 32}, 0, ""},
	{1700, {RUN, 0 | 1 << 8 | 1 << 16, 340 | (uint64)227 << 32}, 0, ""},
	{340, {RUN, 0 | 1 << 8 | 2 << 16, 340 | (uint64)112 << 32}, 0,
		"c0 t29040 w14084 o1 v440 r0 m0 s1 f1044958701"},
	{680, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 339 | (uint64)111 << 32}, 0, ""},
	{678, {RUN, 0 | 1 << 8 | 2 << 16, 339 | (uint64)227 << 32}, 0, ""},
	{678, {RUN, 0 | 1 << 8 | 1 << 16, 339 | (uint64)111 << 32}, 0, ""},
	{339, {RUN, 0 | 1 << 8 | 2 << 16, 339 | (uint64)227 << 32}, 0, ""},
	{678, {RUN, 0 | 1 << 8 | 1 << 16, 339 | (uint64)111 << 32}, 0, ""},
	{339, {RUN, 0 | 1 << 8 | 3 << 16, 339 | (uint64)227 << 32}, 0, ""},
	{1017, {RUN, 0 | 1 << 8 | 1 << 16, 339 | (uint64)111 << 32}, 0, ""},
	{339, {RUN, 0 | 1 << 8 | 1 << 16, 339 | (uint64)227 << 32}, 0, ""},
	{339, {RUN, 0 | 1 << 8 | 1 << 16, 339 | (uint64)111 << 32}, 0, ""},
	{339, {RUN, 0 | 1 << 8 | 2 << 16, 339 | (uint64)227 << 32}, 0, "c0 t34564 w14059 o0 v439 r0"},
	{678, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 460 | (uint64)151 << 32}, 0, ""},
	{460, {RUN, 0 | 1 << 8 | 1 << 16, 460 | (uint64)308 << 32}, 0, ""},
	{460, {RUN, 0 | 1 << 8 | 3 << 16, 460 | (uint64)151 << 32}, 0, ""},
	{1380, {RUN, 0 | 1 << 8 | 2 << 16, 460 | (uint64)308 << 32}, 0, ""},
	{920, {RUN, 0 | 1 << 8 | 7 << 16, 460 | (uint64)151 << 32}, 0, ""},
	{3220, {RUN, 0 | 1 << 8 | 1 << 16, 460 | (uint64)308 << 32}, 0, ""},
	{460, {RUN, 0 | 1 << 8 | 1 << 16, 460 | (uint64)151 << 32}, 0,
		"c0 t42024 w17922 o1 v560 r0 m0 s1 f1048781624"},
	{460, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 461 | (uint64)152 << 32}, 0, ""},
	{461, {RUN, 0 | 1 << 8 | 1 << 16, 461 | (uint64)308 << 32}, 0, ""},
	{461, {RUN, 0 | 1 << 8 | 3 << 16, 461 | (uint64)152 << 32}, 0, ""},
	{1383, {RUN, 0 | 1 << 8 | 2 << 16, 461 | (uint64)308 << 32}, 0, ""},
	{922, {RUN, 0 | 1 << 8 | 3 << 16, 461 | (uint64)152 << 32}, 0, ""},
	{1383, {RUN, 0 | 1 << 8 | 1 << 16, 461 | (uint64)308 << 32}, 0, ""},
	{461, {RUN, 0 | 1 << 8 | 5 << 16, 461 | (uint64)152 << 32}, 0, "c0 t49500 w17952 o0 v561 r0"},
	{2305, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f06[] = {
	{0, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0,
		"c0 t1600 w65518 o1 v2047 r0 m0 s1 f1065353216"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {COMMAND, DROP, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0, "c0 t3300 w65535 o1 v2047 r1"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {COMMAND, REPLACE, 48}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t5000 w65535 o1 v2047 r1 m0 s1 f0 m0 h0 t5000 f1106247680 f1098907648 f0 f972526745 f0 "
		"u30 u6 u64 u0 u0 u0 u0 u0 u0 u122"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 15 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1500, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0,
		"c0 t6700 w65534 o0 v2047 r1 m0 m0 h0 t6700 f1106247680 f1098907648 f0 f972526745 f0 u30 u6 "
		"u64 u0 u0 u0 u0 u0 u0 u122"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {COMMAND, PASS, 0}, 0, ""},
	{0, {ANSWER, DROP, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t8400 w65535 o1 v2047 r1 m0 s1 f1065353216 m0 h0 t8400 f1106247680 f1098907648 "
		"f1106247680 f972526745 f1200142336"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {ANSWER, PASS, 0}, 0, ""},
	{0, {COMMAND, ERROR, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, "c0 t10100 w17 o1 v0 r1"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {COMMAND, PASS, 0}, 0, ""},
	{0, {ANSWER, ERROR, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t11800 w65535 o1 v2047 r1 m0 m0 h0 t11800 f1106247680 f1098907648 f1106247680 "
		"f980915353 f1200142336"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {ANSWER, REPLACE, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t13500 w65535 o1 v2047 r1 m0 m0 h0 t13500 f1106247680 f1098907648 f1106247680 "
		"f983219424 f1200142336 u30 u6 u64 u0 u0 u0 u0 u0 u0 u122"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f07[] = {
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t1600 w65535 o1 v2047 r1 m0 s1 f1065353216 m0 h0 t1600 f1106247680 f1098907648 "
		"f1106247680 f0 f1200142336 u30 u6 u64 u11 u184 u0 u0 u2 u188 u129"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {STATUS, 1, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t3300 w65535 o1 v2047 r1 m0 m0 h0 t3300 f1106247680 f1097963930 f1082549862 f940221730 "
		"f1189765120 u30 u5 u230 u1 u164 u0 u0 u1 u44 u44"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {STATUS, 2, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t5000 w65535 o1 v2047 r1 m0 m0 h0 t5000 f1106247680 f0 f1106247680 f965549809 "
		"f1189765120 u30 u0 u0 u11 u184 u0 u0 u1 u44 u104"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {STATUS, 4, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t6700 w65535 o1 v2047 r1 m0 m0 h0 t6700 f1106247680 f1098907648 f0 f965549809 "
		"f3289776128 u30 u6 u64 u0 u0 u0 u0 u0 u0 u122"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f08[] = {
	{0, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0,
		"c0 t1600 w65518 o1 v2047 r0 m0 s1 f1065353216"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {TICK, 0, 0}, 0, "d1 i21599900"},
	{21599899, {TICK, 0, 0}, 0, "d1 i1"},
	{1, {TICK, 0, 0}, 0, "m0 s1 f0 d1 i18446744073709551615"},
	{100, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t21603300 w17 o1 v0 r1 m0 m0 h0 t21603300 f1106247680 f1098907648 f0 f1077936129 f0 u30 "
		"u6 u64 u0 u0 u0 u3 u0 u0 u199"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {TICK, 0, 0}, 0, "d1 i18446744073709551615"}
};

static const PartStep f09[] = {
	{0, {RUN, 0 | 1 << 8 | 19 << 16, 100 | (uint64)33 << 32}, 0, "c0 t1600 w0 o1 v0 r0 m0"},
	{1900, {RUN, 0 | 1 << 8 | 13 << 16, 100 | (uint64)67 << 32}, 0, "c0 t3200 w8191 o0 v255 r1"},
	{1300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f10[] = {
	{0, {BYTE, 85, 0}, 0, ""},
	{0, {SEND, 4, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t1600 w65535 o1 v2047 r1 m0 s1 f1065353216 m0 h0 t1600 f1106247680 f1098907648 "
		"f1106247680 f0 f1200142336 u30 u6 u64 u11"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {SEND, 0, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t3300 w65535 o1 v2047 r1 m0 m0 h0 t3300 f1106247680 f1098907648 f1106247680 f964138137 "
		"f1200142336 u30 u6 u64 u11 u184 u0 u0 u2 u188 u129"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f11[] = {
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0, "c0 t1600 w65535 o1 v2047 r1 m0"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{21600000, {TICK, 0, 0}, 0, "d1 i18446744073709551615"},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)67 << 32}, 0, "c0 t21603200 w65535 o1 v2047 r1 m0"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{1099490024576, {TICK, 0, 0}, 0, "d1 i18446744073709551615"}
};

static const PartStep f12[] = {
	{0, {STATUS, 3, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)33 << 32}, 0, "c0 t1600 w0 o1 v0 r0 m0"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{21596800, {STATUS, 0, 0}, 0, ""},
	{0, {RUN, 0 | 1 << 8 | 16 << 16, 100 | (uint64)33 << 32}, 0, "c0 t21600000 w0 o1 v0 r0 m0"},
	{1600, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {STATUS, 3, 0}, 0, ""},
	{21598300, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t43200000 w17 o1 v0 r1 m0 m0 h0 t43200000 f1106247680 f1098907648 f1106247680 "
		"f1077937061 f1169915904 u30 u6 u64 u11 u184 u0 u3 u0 u60 u159"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f13[] = {
	{0, {RUN, 7 | 1 << 8 | 1 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{360, {RUN, 7 | 1 << 8 | 1 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{360, {RUN, 7 | 1 << 8 | 3 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{1080, {RUN, 7 | 1 << 8 | 1 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{360, {RUN, 7 | 1 << 8 | 3 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{1080, {RUN, 7 | 1 << 8 | 3 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{1080, {RUN, 7 | 1 << 8 | 1 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{360, {RUN, 7 | 1 << 8 | 3 << 16, 360 | (uint64)118 << 32}, 0, "s8 f0 f0 f0 f0 f0 f0 f0 f1060762352"},
	{1080, {RUN, 7 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{1800, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 4 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{1440, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 2 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{720, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{1800, {RUN, 0 | 1 << 8 | 2 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{720, {RUN, 0 | 1 << 8 | 6 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{2160, {RUN, 0 | 1 << 8 | 2 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{720, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{1800, {RUN, 0 | 1 << 8 | 2 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{720, {RUN, 0 | 1 << 8 | 3 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{1080, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 2 << 16, 360 | (uint64)118 << 32}, 0, ""},
	{720, {RUN, 0 | 1 << 8 | 1 << 16, 360 | (uint64)241 << 32}, 0, ""},
	{360, {RUN, 0 | 1 << 8 | 2 << 16, 360 | (uint64)118 << 32}, 0,
		"s8 f973284152 f0 f0 f0 f0 f0 f0 f1060762352"},
	{720, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {TICK, 0, 0}, 0,
		"s8 f973284152 f0 f0 f0 f0 f0 f0 f0 d1 i1413"},
	{3000, {TICK, 0, 0}, 0,
		"s8 f0 f0 f0 f0 f0 f0 f0 f0 d1 i18446744073709551615"}
};

static const PartStep f15[] = {
	{0, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0,
		"c0 t1600 w65518 o1 v2047 r0 m0 s1 f1065353216"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{21599900, {TICK, 0, 0}, 0, "m0 s1 f0 d1 i18446744073709551615"},
	{100, {RUN, 0 | 1 << 8 | 9 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{900, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, "c0 t21603100 w65504 o0 v2047 r0"},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartStep f14[] = {
	{0, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 5 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{500, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{200, {RUN, 0 | 1 << 8 | 4 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{400, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 2 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t1600 w33547 o1 v1048 r0 m0 s1 f1056968804"},
	{200, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""},
	{100, {RESET, 0, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i18446744073709551615"},
	{0, {RUN, 0 | 1 << 8 | 11 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{1100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0, ""},
	{100, {RUN, 0 | 1 << 8 | 3 << 16, 100 | (uint64)33 << 32}, 0, ""},
	{300, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)67 << 32}, 0,
		"c0 t3300 w17 o1 v0 r1 m0 m0 h0 t3300 f1106247680 f1098907648 f0 f0 f0 u30 u6 u64 u0 u0 u0 "
		"u0 u0 u0 u122"},
	{100, {RUN, 0 | 1 << 8 | 1 << 16, 100 | (uint64)0 << 32}, 0, ""}
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PAIR, f01),
	PART_SCRIPT("F02", ONE, f02),
	PART_SCRIPT("F03", ONE, f03),
	PART_SCRIPT("F04", ONE, f04),
	PART_SCRIPT("F05", ONE, f05),
	PART_SCRIPT("F06", ONE, f06),
	PART_SCRIPT("F07", ONE, f07),
	PART_SCRIPT("F08", ONE, f08),
	PART_SCRIPT("F09", ONE, f09),
	PART_SCRIPT("F10", ONE, f10),
	PART_SCRIPT("F11", APART, f11),
	PART_SCRIPT("F12", ONE, f12),
	PART_SCRIPT("F13", BARE, f13),
	PART_SCRIPT("F15", ONE, f15),
	PART_SCRIPT("F14", ONE, f14)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, last->op == RUN && f->motor[0].k == 5 && f->motor[0].w == 16)
AT(s02, last->op == RUN && f->motor[0].k == 2 && f->motor[0].bad)
AT(s03, last->op == RUN && f->motor[0].gap && f->motor[0].q > 0.2F && f->motor[0].q < 0.3F)
AT(s04, last->op == TICK && f->motor[0].q == 1 && f->motor[0].last + parameters[f->config].loss == t + 1U)
AT(s05, last->op == TICK && f->motor[0].q == 0 && f->motor[0].last != 0)
AT(s06, last->op == STATUS && f->motor[0].q == 0 && f->motor[0].last == 21600000 && f->outside.state == 3)
AT(s07, last->op == TICK && f->motor[0].q == 0 && f->motor[0].last != 0 && f->motor[0].k > 0)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};
static const PartKnown known[] = {{"N1", "#282"}, {"N2", "#282"}, {"N3", "#329"}, {"N4", "#328"}};

static std_bool always(const void *context) { (void)context; return TRUE; }
static std_bool clean(const void *context)
{
	const F *f = context;
	return f->motor[0].k > 0U && !f->motor[0].bad;
}
static std_bool begun(const void *context) { return ((const F *)context)->motor[0].k > 0U; }
static std_bool resting(const void *context) { return ((const F *)context)->motor[0].gap; }
static const PartBad bad[] = {
	{"C01", "motors.count", 16, always}, {"C01", "motors.bits", 0xffff, begun}, {"C01", "motors.need_idle", 1, begun},
	{"C01", "motors.count", 3, resting}, {"C02", "motors.bit_period", 0, clean}, {"C03", "motors.command", 0x7fc00000, always},
	{"C03", "motors.command", 0x3f7ff000, always}, {"C04", "motors.consumption_mah", 0xbf800000, always}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100, 100, 100, 100, 2000, 30000000};
	const PartCheck check = {
		.name = "dshot-esc", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 6 * CONFIG_COUNT, .steps = 600
	};
	return part_check_main(&check, argc, argv);
}
