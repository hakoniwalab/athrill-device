/* runtime.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"

#include <stdlib.h>
#include <string.h>

enum { DRIVE, PUBLISH, READ, RESET, TICK, ARM, BUS, REENTER, SEEN, FAIL_RESET, FAIL_TICK };
enum { A, B, C, MODELS };
enum { PORTS = 2, PINS = 2, WATCHES = 3 };
#define COMPATIBLE "test,part"
#define ABI ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR

typedef struct {
	uint64 due;
	std_bool busy;
	uint64 seen; /* the clock of the last tick, which a part saves */
} Values;

typedef struct {
	const AthrillDeviceResourceOps *ops;
	void *context;
	AthrillDeviceGpioLine lines[PINS];
	Values values;
	unsigned id;
	struct World *world;
} Model;

struct AthrillDeviceBusPort {
	unsigned id, next, count;
	AthrillDeviceBusEvent events[3];
};

struct AthrillDeviceBus {
	AthrillDeviceBusPort ports[PORTS];
};

typedef struct World {
	AthrillDeviceRuntime *runtime;
	Model models[MODELS];
	AthrillDeviceBus bus;
	uint64 clock;
	unsigned calls;
	std_bool running, reenter, fail, first;
	void (*output)(char, uint64);
} World;

#ifdef RUNTIME_PLUGIN

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	World *w = args->target;
	uint32 reg;
	if (args->node->ops->get_u32(args->node->context, "reg", 0, &reg) || reg / 16 - 1 >= MODELS) {
		return -1;
	}
	Model *m = &w->models[reg / 16 - 1];
	m->id = reg / 16 - 1;
	m->world = w;
	*instance = m;
	return 0;
}

static void destroy(void *instance) { (void)instance; }

static void edge(Model *m, unsigned pin, char kind, std_bool level)
{
	std_bool read;
	if (m->ops->gpio_read(m->context, m->lines[pin], &read) || read != level) {
		m->world->output('!', pin);
	}
	m->world->output(kind, level);
}

static void driven(void *instance, std_bool level)
{
	Model *m = instance;
	edge(m, m->id == C, 'a' + m->id, level);
	if (m->id == A && m->world->reenter) {
		m->world->reenter = FALSE;
		m->ops->publish_gpio_outputs(m->context, &m->lines[1], 1, level);
	}
}

static void watched(void *instance, std_bool level)
{
	Model *m = instance;
	edge(m, m->id == B, 'x' + m->id, level);
}

static void received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Model *m = instance;
	m->world->output('f' + m->id, frame->data[0]);
	m->world->output('t', now);
	m->world->output('s', m->ops->bus_frame_start(m->context));
}

static void notice(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind kind)
{
	Model *m = instance;
	m->world->output('n', kind);
	m->world->output('r', request);
	m->world->output('t', now);
}

static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	static const AthrillDeviceBusListenerOps listener = {ABI, sizeof(listener), received, notice};
	Model *m = instance;
	m->ops = args->resources;
	m->context = args->context;
	AthrillDeviceSpecifier spec = {.provider_path = "/a@10", .cell_count = 1};
	for (unsigned pin = 0; pin < PINS; pin++) {
		spec.cells[0] = pin;
		if (m->ops->gpio_resolve(m->context, &spec, &m->lines[pin])) {
			return -1;
		}
	}
	if (m->ops->gpio_subscribe(m->context, m->lines[m->id == C], driven, m) ||
		(m->id != C && m->ops->bus_connect(m->context, ATHRILL_DEVICE_BUS_SERIAL, &listener, m) != 1)) {
		return -1;
	}
	return m->ops->watch_gpio(m->context, m->lines[m->id == B], watched, m);
}

static sint32 reset(void *instance)
{
	Model *m = instance;
	World *w = m->world;
	if (w->running) {
		w->output('z', m->id);
		w->output('t', w->clock);
	}
	if (m->id == B && w->fail) {
		return -1;
	}
	m->values = (Values){.due = PART_NO_CLOCK};
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Model *m = instance;
	World *w = m->world;
	Values *v = &m->values;
	w->calls = 10 * w->calls + m->id + 1;
	if (m->id == B && w->fail) {
		w->output('e', now);
		return -1;
	}
	v->seen = now;
	if (m->id == C) {
		result->contract = ATHRILL_DEVICE_TICK_NONE;
		return 0;
	}
	if (v->due <= now) {
		w->output('k', m->id);
		w->output('t', now);
		v->due = PART_NO_CLOCK;
	}
	if (v->due != PART_NO_CLOCK) {
		result->next_event_interval = v->due - now;
	}
	result->can_skip = !v->busy;
	result->contract = v->busy ? ATHRILL_DEVICE_TICK_EVERY : ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static const AthrillDeviceMmioOps mmio = {ABI, sizeof(mmio), NULL, NULL};
static void model_fields(void *instance, const AthrillStateIo *io)
{
	Model *m = instance;
	ATHRILL_STATE_U64(io, m, values.due);
	ATHRILL_STATE_BOOL(io, m, values.busy);
	ATHRILL_STATE_U64(io, m, values.seen);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "test", 1, NULL, model_fields, NULL, NULL
};
/* The ABI 1.36 table ends at state. */
static const AthrillDeviceModelOps model = {
	ATHRILL_DEVICE_ABI_MAJOR, 36U, offsetof(AthrillDeviceModelOps, child_target), "part", "1",
	.create = create, .destroy = destroy, .mmio = &mmio,
	.connect = connect_model, .reset = reset, .tick = tick, .state = &state
};
static const char *const compatibles[] = {COMPATIBLE};
static const AthrillDeviceModelRegistration registration = {compatibles, 1, &model};
const AthrillDevicePlugin athrill_device_plugin_v1 = {
	ATHRILL_DEVICE_PLUGIN_MAGIC, ABI, sizeof(athrill_device_plugin_v1), "part", "1", &registration, 1
};

#else

#include "fdt.h"
#include <dlfcn.h>
#include <unistd.h>


/* The bundled libfdt only reads trees. */
#define BE(n) (uint8)((n) >> 24), (uint8)((n) >> 16), (uint8)((n) >> 8), (uint8)(n)
#define PROP(name, size) BE(FDT_PROP), BE(size), BE(name)
#define NODE(letter, digit, address) BE(FDT_BEGIN_NODE), letter, '@', digit, '0', 0, 0, 0, 0, \
	PROP(27, 10), 't', 'e', 's', 't', ',', 'p', 'a', 'r', 't', 0, 0, 0, PROP(38, 8), BE(address), BE(16)
#define PORT(letter, digit, address) NODE(letter, digit, address), PROP(42, 2), 'u', 0, 0, 0, BE(FDT_END_NODE)

static char path[] = "state-board-XXXXXX";

static void remove_tree(void) { unlink(path); }

static void tree(void)
{
	static const char names[] = "#address-cells\0#size-cells\0compatible\0reg\0athrill,bus";
	static const uint8 nodes[] = {
		BE(FDT_BEGIN_NODE), BE(0), PROP(0, 4), BE(1), PROP(15, 4), BE(1),
		PORT('a', '1', 16), PORT('b', '2', 32), NODE('c', '3', 48),
		BE(FDT_END_NODE), BE(FDT_END_NODE), BE(FDT_END)
	};
	static const uint8 header[56] = {
		BE(FDT_MAGIC), BE(56 + sizeof(nodes) + sizeof(names)), BE(56), BE(56 + sizeof(nodes)),
		BE(40), BE(17), BE(16), BE(0), BE(sizeof(names)), BE(sizeof(nodes))
	};
	int fd = mkstemp(path);
	if (fd >= 0) {
		atexit(remove_tree);
	}
	if (fd < 0 || write(fd, header, sizeof(header)) != sizeof(header) ||
		write(fd, nodes, sizeof(nodes)) != sizeof(nodes) || write(fd, names, sizeof(names)) != sizeof(names) ||
		close(fd)) {
		part_fail("cannot write device tree");
	}
}

static AthrillDeviceBusPort *open_port(AthrillDeviceBus *bus, uint32 machine, const char *name,
	uint64 address, AthrillDeviceBusKind kind)
{
	(void)machine;
	if (strcmp(name, "u") || kind != ATHRILL_DEVICE_BUS_SERIAL || address / 16 - 1 >= PORTS) {
		return NULL;
	}
	AthrillDeviceBusPort *p = &bus->ports[address / 16 - 1];
	p->id = address / 16 - 1;
	return p;
}

static void reset_port(AthrillDeviceBusPort *p, AthrillSimTime now)
{
	p->next = p->count = 0;
	part_output('p', p->id);
	part_output('t', now.ns / 1000);
}

static void close_port(AthrillDeviceBusPort *p, AthrillSimTime now)
{
	(void)p;
	(void)now;
}

static AthrillSimTime next_event(const AthrillDeviceBusPort *p)
{
	return p->next < p->count ? p->events[p->next].time : (AthrillSimTime){UINT64_MAX};
}

static int take(AthrillDeviceBusPort *p, AthrillSimTime now, AthrillDeviceBusEvent *event)
{
	if (p->next == p->count || next_event(p).ns > now.ns) {
		return 0;
	}
	*event = p->events[p->next++];
	return 1;
}

static void send(AthrillDeviceBusPort *p, uint64 t, std_bool timed)
{
	static const uint8 data[] = {11, 22};
	uint64 arrival = timed ? (t + 2) * 1000 : 0;
	p->next = 0;
	p->count = timed ? 3 : 2;
	for (unsigned i = 0; i < 2; i++) {
		p->events[i] = (AthrillDeviceBusEvent){
			.kind = ATHRILL_DEVICE_BUS_RECEIVED, .time = {arrival}, .start = {timed ? t * 1000 : 0},
			.end = {timed ? (t + 1) * 1000 : 4500}, .frame = {.data = &data[i], .size = 1}
		};
	}
	p->events[2] = (AthrillDeviceBusEvent){.kind = ATHRILL_DEVICE_BUS_SENT, .time = {arrival}, .request = 7};
}

static uint64 now(void *target) { return ((World *)target)->clock; }
static uint64 frequency(void *target) { (void)target; return 1000000; }

static sint32 register_mmio(void *target, uint64 address, uint64 size, const AthrillDeviceMmioOps *ops,
	void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	(void)size;
	(void)ops;
	(void)instance;
	token->value = address;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		ABI, sizeof(target), .mmio_register = register_mmio, .time_now = now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceBusOps bus = {
		.open = open_port, .reset = reset_port, .close = close_port, .next_event = next_event, .take = take
	};
	static const AthrillDevicePluginPath plugin = {COMPATIBLE, RUNTIME_MODEL};
	static const AthrillDeviceHostValue skip = {ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1"};
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->output = part_output;
	AthrillDeviceBuildOptions options = {
		.dtb_path = path, .plugins = &plugin, .plugin_count = 1, .host_values = &skip, .host_value_count = !config,
		.bus = {&bus, &w->bus, 0}
	};
	if (athrill_device_build(&options, &target, w, &w->runtime)) {
		part_fail("cannot build board");
	}
	w->running = TRUE;
	w->first = !restoring;
	return w;
}

static void close_world(void *world)
{
	athrill_device_destroy(((World *)world)->runtime);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->runtime; }

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->clock = a->clock;
	b->bus = a->bus;
	for (unsigned i = 0; i < MODELS; i++) {
		b->models[i].values = a->models[i].values;
	}
}

static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type,
	uint32 version)
{
	(void)name;
	(void)type;
	(void)version;
	return strcmp(kind, "board") ? NULL : context;
}

static void end(void *context) { (void)context; }

static void fields(void *runtime, const AthrillStateIo *io)
{
	AthrillStateParts parts = {
		ATHRILL_STATE_ABI, sizeof(parts), io->mode, (void *)io, .begin = begin, .end = end
	};
	athrill_device_state(runtime, &parts);
}

static uint64 model_event(void *world, const PartEvent *e, uint64 t)
{
	World *w = world;
	Model *m = &w->models[A];
	w->clock = t;
	w->fail = e->op == FAIL_RESET || e->op == FAIL_TICK;
	switch (e->op) {
	case DRIVE:
	case REENTER: {
		w->reenter = e->op == REENTER;
		int result = m->ops->gpio_drive(m->context, m->lines[e->a], e->b);
		w->reenter = FALSE;
		return result;
	}
	case PUBLISH:
		return m->ops->publish_gpio_outputs(m->context, m->lines, e->a, e->b);
	case READ: {
		std_bool level;
		AthrillDeviceGpioLine line = e->a < PINS ? m->lines[e->a] : (AthrillDeviceGpioLine){UINT64_MAX};
		return m->ops->gpio_read(m->context, line, &level) ? UINT64_MAX : (uint64)level;
	}
	case SEEN:
		return w->models[e->a].values.seen;
	case RESET:
	case FAIL_RESET:
		w->first = !w->fail;
		return athrill_device_reset(w->runtime);
	case ARM:
		m = &w->models[e->a];
		m->values = (Values){.due = t + e->b, .busy = e->a == B};
		m->ops->request_tick(m->context);
		return 0;
	case BUS:
		send(&w->bus.ports[e->a], t, e->b);
		return 0;
	case FAIL_TICK:
		w->models[B].ops->request_tick(w->models[B].context);
		/* fall through */
	case TICK: {
		AthrillDeviceTickResult result;
		w->calls = 0;
		int error = athrill_device_tick(w->runtime, t, &result);
		if (w->first && w->calls != (w->fail ? 12 : 123)) {
			part_output('!', w->calls);
		}
		w->first = FALSE;
		if (error) {
			return UINT64_MAX;
		}
		part_output('i', result.next_event_interval);
		part_output('c', result.can_skip);
	}
	}
	return 0;
}

#define LINES(X) X(D01) X(D02) X(P01) X(P02) X(Q01) X(Z01) X(Z02) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(K01) X(Z03)
PART_LINES(LINES);

typedef struct {
	std_bool line[PINS], outside[PINS], told[WATCHES];
	uint64 busy[PORTS];
	Values model[MODELS];
	struct {
		unsigned waiting;
		std_bool timed;
		uint64 start;
	} port[PORTS];
	struct {
		uint32 kind;
		uint64 until;
		std_bool asked;
	} promise[MODELS];
	std_bool skip;
} F;

static std_bool skipping;

static void start(void *context, unsigned config)
{
	F *f = context;
	f->skip = !config && skipping;
	if (!skipping) {
		L(T05); /* never in a build without skipping */
	}
	for (unsigned i = 0; i < MODELS; i++) {
		f->model[i].due = PART_NO_CLOCK;
	}
}

static void publish(F *f, unsigned pin, std_bool v)
{
	L(P01);
	f->line[pin] = v;
	for (unsigned w = 0; w < WATCHES; w++) {
		if (pin == (w == B) && f->told[w] != v) {
			L(P02);
			f->told[w] = v;
			part_output('x' + w, v);
		}
	}
}

static int reset_board(F *f, uint64 t, std_bool fail)
{
	L(Z01);
	memset(f->told, 0, sizeof(f->told));
	L(Z02);
	for (unsigned p = 0; p < PORTS; p++) {
		f->port[p].waiting = 0;
		part_output('p', p);
		part_output('t', t);
	}
	for (unsigned i = 0; i < MODELS; i++) {
		part_output('z', i);
		part_output('t', t);
		if (i == B && fail) {
			return -1;
		}
		f->model[i] = (Values){.due = PART_NO_CLOCK};
		L(Z03);
		memset(&f->promise[i], 0, sizeof(f->promise[i]));
	}
	return 0;
}

static uint64 arrival(const F *f, unsigned p)
{
	return f->port[p].timed ? f->port[p].start + 2 : 0;
}

static int tick_board(F *f, uint64 t, std_bool fail)
{
	L(T01);
	for (unsigned p = 0; p < PORTS; p++) {
		while (f->port[p].waiting && t >= f->busy[p] && t >= arrival(f, p)) {
			if (!f->port[p].timed) {
				L(T02);
				f->busy[p] = t + 5;
			}
			L(T03);
			unsigned left = --f->port[p].waiting;
			if (f->port[p].timed && !left) {
				part_output('n', ATHRILL_DEVICE_BUS_SENT);
				part_output('r', 7);
				part_output('t', t);
			} else {
				part_output('f' + p, left == (unsigned)f->port[p].timed ? 22 : 11);
				part_output('t', t);
				part_output('s', f->port[p].timed ? f->port[p].start : PART_NO_CLOCK);
			}
		}
	}
	uint64 interval = PART_NO_CLOCK;
	std_bool can_skip = TRUE;
	for (unsigned i = 0; i < MODELS; i++) {
		L(T04);
		Values *v = &f->model[i];
		uint32 kind = f->promise[i].kind;
		std_bool left_out = f->skip && (kind == ATHRILL_DEVICE_TICK_NONE ||
			(kind == ATHRILL_DEVICE_TICK_DEADLINE && !f->promise[i].asked && t < f->promise[i].until));
		if (left_out) {
			L(T05);
			if (kind == ATHRILL_DEVICE_TICK_DEADLINE && f->promise[i].until != PART_NO_CLOCK &&
				f->promise[i].until - t < interval) {
				interval = f->promise[i].until - t;
			}
			continue;
		}
		f->promise[i].asked = FALSE;
		if (i == B && fail) {
			part_output('e', t);
			return -1;
		}
		v->seen = t;
		if (v->due <= t) {
			part_output('k', i);
			part_output('t', t);
			v->due = PART_NO_CLOCK;
		}
		L(T07);
		f->promise[i].kind = i == C ? ATHRILL_DEVICE_TICK_NONE :
			v->busy ? ATHRILL_DEVICE_TICK_EVERY : ATHRILL_DEVICE_TICK_DEADLINE;
		f->promise[i].until = v->due;
		if (v->due != PART_NO_CLOCK && v->due - t < interval) {
			interval = v->due - t;
		}
		can_skip &= !v->busy;
	}
	L(T06);
	for (unsigned p = 0; p < PORTS; p++) {
		if (f->port[p].waiting) {
			uint64 next = arrival(f, p);
			if (next < f->busy[p]) {
				next = f->busy[p];
			}
			uint64 wait = next > t ? next - t : 1;
			if (wait < interval) {
				interval = wait;
			}
		}
	}
	part_output('i', interval);
	part_output('c', can_skip);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 t, unsigned known)
{
	F *f = context;
	unsigned a = e->a;
	(void)known;
	switch (e->op) {
	case DRIVE:
	case REENTER:
		if (f->outside[a] == (std_bool)e->b && f->line[a] == (std_bool)e->b) {
			L(D01);
			return 0;
		}
		L(D02);
		f->line[a] = f->outside[a] = e->b;
		if (!a) {
			part_output('a', e->b);
			if (e->op == REENTER) {
				publish(f, 1, e->b);
			}
			part_output('b', e->b);
		} else {
			part_output('c', e->b);
		}
		break;
	case PUBLISH:
		for (unsigned pin = 0; pin < a; pin++) {
			publish(f, pin, (e->b >> pin) & 1);
		}
		break;
	case READ:
		L(Q01);
		return a < PINS ? (uint64)f->line[a] : UINT64_MAX;
	case SEEN:
		return f->model[a].seen;
	case RESET:
	case FAIL_RESET:
		return reset_board(f, t, e->op == FAIL_RESET);
	case TICK:
	case FAIL_TICK:
		return tick_board(f, t, e->op == FAIL_TICK);
	case ARM:
		f->model[a] = (Values){.due = t + e->b, .busy = a == B};
		L(K01);
		f->promise[a].asked = TRUE;
		break;
	case BUS:
		f->port[a].timed = e->b;
		f->port[a].start = t;
		f->port[a].waiting = e->b ? 3 : 2;
		break;
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < PINS; i++) {
		part_x(to, "gpio_lines.level", f->line[i]);
		part_x(to, "gpio_lines.outside", f->outside[i]);
	}
	for (unsigned i = 0; i < WATCHES; i++) {
		part_x(to, "gpio_watches.level", f->told[i]);
	}
	for (unsigned i = 0; i < PORTS; i++) {
		part_x(to, "bus_ports.ports.line_busy_until", f->busy[i]);
	}
	if (f->skip) {
		part_x(to, "nodes.tick_contract", ATHRILL_DEVICE_TICK_EVERY); /* the root */
	}
	for (unsigned i = 0; f->skip && i < MODELS; i++) {
		part_x(to, "nodes.tick_contract", f->promise[i].kind);
		if (f->promise[i].kind == ATHRILL_DEVICE_TICK_DEADLINE) {
			part_x(to, "nodes.tick_due", f->promise[i].until);
			part_x(to, "nodes.tick_requested", f->promise[i].asked);
		}
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)saved;
	(void)context;
	(void)clock;
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const unsigned ops[] = {DRIVE, DRIVE, PUBLISH, READ, RESET, TICK, TICK, ARM, BUS, REENTER, SEEN};
	(void)context;
	unsigned op = PART_PICK(r, ops);
	unsigned i = part_random(r, 2);
	switch (op) {
	case SEEN:
		return (PartEvent){op, part_random(r, MODELS), 0};
	case PUBLISH:
		return (PartEvent){op, 1 + i, part_random(r, 4)};
	case READ:
		return (PartEvent){op, part_random(r, 3), 0};
	case ARM:
		return (PartEvent){op, i, part_random(r, 20)};
	case REENTER:
		return (PartEvent){op, 0, i};
	default:
		return (PartEvent){op, i, part_random(r, 2)};
	}
}

#define STEP(wait, op, a, b, result, out) {wait, {op, a, b}, result, out}
#define D(v, out) STEP(0, DRIVE, 0, v, 0, out)
#define P(n, v, out) STEP(0, PUBLISH, n, v, 0, out)
#define Q(pin, v) STEP(0, READ, pin, 0, v, "")
#define Z STEP(0, RESET, 0, 0, 0, "p0 t0 p1 t0 z0 t0 z1 t0 z2 t0")
#define T(wait, out) STEP(wait, TICK, 0, 0, 0, out)
#define ARM_AT(id, delay) STEP(0, ARM, id, delay, 0, "")
#define SEND(id, timed) STEP(0, BUS, id, timed, 0, "")
#define NEVER "18446744073709551615"

static const PartStep f01[] = {D(1, "a1 b1"), Q(0, 1), D(1, ""), D(0, "a0 b0"), Q(0, 0)};
static const PartStep f02[] = {P(2, 3, "x1 z1 y1"), P(2, 3, ""), P(2, 0, "x0 z0 y0"), P(2, 0, "")};
static const PartStep f03[] = {P(1, 1, "x1 z1"), D(0, "a0 b0"), Q(0, 0), P(1, 1, ""), P(1, 0, "x0 z0")};
static const PartStep f04[] = {P(1, 1, "x1 z1"), Z, Q(0, 1), P(1, 1, "x1 z1")};
static const PartStep f05[] = {
	SEND(A, 0), T(1, "f11 t1 s" NEVER " i5 c1"), T(4, "i1 c1"), T(1, "f22 t6 s" NEVER " i" NEVER " c1")
};
static const PartStep f06[] = {
	ARM_AT(A, 10), ARM_AT(B, 4), T(1, "i3 c0"), T(3, "k1 t4 i6 c0"), T(6, "k0 t10 i" NEVER " c0")
};
static const PartStep f07[] = {
	Q(2, -1), STEP(1, FAIL_RESET, 0, 0, -1, "p0 t1 p1 t1 z0 t1 z1 t1"),
	ARM_AT(A, 0), STEP(0, FAIL_TICK, 0, 0, -1, "k0 t1 e1")
};
static const PartStep f08[] = {P(1, 1, "x1 z1"), D(1, "a1 b1"), D(1, ""), P(1, 0, "x0 z0"), D(1, "a1 b1"), P(1, 0, ""), Z, D(0, "a0 b0")};
static const PartStep deadline[] = {
	ARM_AT(A, 1000), T(0, "i1000 c1"), T(1, "i999 c1"), T(999, "k0 t1000 i" NEVER " c1")
};
static const PartStep timed[] = {
	SEND(B, 1), SEND(A, 0), ARM_AT(A, 2), T(0, "f11 t0 s" NEVER " i2 c1"),
	T(2, "g11 t2 s0 g22 t2 s0 n3 r7 t2 k0 t2 i3 c1"), T(3, "f22 t5 s" NEVER " i" NEVER " c1")
};
static const PartStep second[] = {
	SEND(B, 0), T(0, "g11 t0 s" NEVER " i5 c1"), T(1, "i4 c1"), T(4, "g22 t5 s" NEVER " i" NEVER " c1")
};
static const PartStep nested[] = {
	STEP(0, REENTER, 0, 1, 0, "a1 y1 b1"), Q(1, 1), P(2, 2, ""), P(2, 0, "y0")
};
static const PartStep request[] = {
	T(0, "i" NEVER " c1"), ARM_AT(A, 5), T(1, "i4 c1"), ARM_AT(A, 0), T(0, "k0 t1 i" NEVER " c1")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03),
	PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06),
	PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08), PART_SCRIPT("S05", 0, deadline), PART_SCRIPT("no skip", 1, deadline),
	PART_SCRIPT("timed", 0, timed), PART_SCRIPT("second port", 1, second), PART_SCRIPT("nested", 0, nested),
	PART_SCRIPT("request", 0, request)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)t; return (condition); }
AT(s01, last->op == DRIVE && f->line[0])
AT(s02, last->op == DRIVE && f->told[0] && !f->line[0])
AT(s03, last->op == RESET && f->line[0] && !f->told[0])
AT(s06, last->op == PUBLISH && f->line[0] && !f->outside[0])
AT(s04, last->op == TICK && f->busy[0] > t && f->port[0].waiting)
AT(s05, last->op == TICK && f->skip && f->model[A].due == t + 1000)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S06", s06}, {"S05", s05}
};

static std_bool skips(unsigned config)
{
	World *w = open_world(config, FALSE);
	model_event(w, &deadline[0].event, 0);
	model_event(w, &deadline[1].event, 0);
	if (w->calls != 123) {
		part_fail("first tick order: %u", w->calls);
	}
	model_event(w, &deadline[2].event, 1);
	unsigned calls = w->calls;
	close_world(w);
	if (calls != 0 && calls != 123) {
		part_fail("early tick order: %u", calls);
	}
	return calls == 0;
}

int main(int argc, char **argv)
{
	static const AthrillDeviceStateOps state = {ATHRILL_STATE_ABI, sizeof(state), "runtime", 2, NULL, fields, NULL, NULL};
	static const uint32 waits[] = {0, 1, 2, 5, 20};
	static const char *const each[] = {"gpio_lines.level", "gpio_lines.outside", "gpio_watches.level", "bus_ports.ports.line_busy_until", NULL};
	PartCheck check = {
		.name = "runtime", .state = &state, .configs = 2, .open = open_world, .close = close_world,
		.instance = instance, .model = model_event, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.each = each, .runs = 12, .steps = 80, .broken = 400
	};
	/* Keep the plugin mapped across the runtime's repeated opens and closes. */
	void *plugin = dlopen(RUNTIME_MODEL, RTLD_NOW | RTLD_LOCAL);
	if (!plugin) {
		part_fail("%s", dlerror());
	}
	tree();
	skipping = skips(0);
	if (skips(1)) {
		part_fail("skipping without host value");
	}
#ifdef ATHRILL_DEVICE_TICK_SKIP
	if (!skipping) {
		part_fail("host value did not enable tick skipping");
	}
#endif
	if (!skipping) {
		check.moment_count--;
	}
	int result = part_check_main(&check, argc, argv);
	dlclose(plugin);
	return result;
}
#endif
