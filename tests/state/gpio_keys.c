/* docs/design/state/gpio-keys.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, KEY, VIEW, DISCONNECT, POINTER, RESET, RESTORE_RESET };
enum { LEFT, RIGHT, UP, DOWN, CENTRE, BACK, BUTTONS };
enum { EMPTY, LONG, FOUR, ZERO, BOTH, LOST, ODD, SHARED, LATE, TIE, EXACT, ALL, SIX, CONFIGS };

static const AthrillDeviceModelOps *const model = &athrill_device_gpio_keys_model;

/* P */
typedef struct {
	const char *label;
	uint32 code, gpios[3];
} Key;

#define BUTTON(label, code, pin, flags) {label, code, {1, pin, flags}}
static const Key board[] = {
	BUTTON("left", 105, 102, 0), BUTTON("right", 106, 124, 0), BUTTON("up", 103, 127, 0),
	BUTTON("down", 108, 126, 0), BUTTON("centre", 28, 29, 0), BUTTON("back", 1, 106, 0)
};
static const Key shared[] = {BUTTON("centre", 28, 29, 0), BUTTON("other", 28, 106, 1), BUTTON("extra", 99, 102, 0)};
static const uint8 usages[] = {0x50, 0x4f, 0x52, 0x51, 0x28, 0x29};

typedef struct {
	uint64 hz;
	const char *text;
} List;

#define HZ 300000000
static const List lists[] = {
	{HZ, NULL}, {HZ, "3500:centre:down,3650:centre:up"},
	{HZ, "1:left:down,1:back:down,1:left:up,1:right:down"}, {HZ, "0:up:down,2:up:up"},
	{HZ, "1:centre:down,3:centre:up"}, {HZ, "1:back:down,3:back:up"},
	{1501, "1:up:down,2:up:up,3:up:down"}, {HZ, "1:extra:down,2:extra:up"},
	{HZ, "1:left:down,2:left:up"}, {HZ, "1:centre:down"}, {1000, "1:up:down,2:up:up"},
	{HZ, "1:left:up,1:right:up,1:up:up,1:down:up,1:centre:up,1:back:up"},
	{HZ, "1:left:down,1:right:down,1:up:down,1:down:down,1:centre:down,1:back:down"}
};

/* The display delivers these calls on its tick. The keys see only the deliveries. */
typedef struct {
	std_bool held[256];
} Screen;

typedef struct {
	void *keys;
	AthrillDeviceNode node, children[BUTTONS + 1];
	Key buttons[BUTTONS];
	unsigned count, calls, provides, restore_queries;
	List list;
	uint64 origin, clock;
	unsigned asked;
	const AthrillDeviceInputOps *input;
	std_bool restoring, fail_drive, level[128];
	Screen screen;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

/* Saving reads the clock. */
static uint64 now(void *context) { return ((World *)context)->clock; }
/* A restore with another list asks for a tick. */
static void request_tick(void *context) { ((World *)context)->asked++; }
static uint64 frequency(void *context) { return world_of(context)->list.hz; }

static std_bool restoring(void *context)
{
	World *w = world_of(context);
	w->restore_queries++;
	return w->restoring;
}

static sint32 host(void *context, const char *name, const char **text)
{
	World *w = world_of(context);
	if (strcmp(name, "DEVICE_CONFIG_BUTTON_EVENTS") || !w->list.text) {
		return -1;
	}
	*text = w->list.text;
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	part_touch();
	const Key *k = context;
	if (!k && !strcmp(name, "zephyr,code")) {
		*data = &board[0].code;
		*size = 4;
	} else if (k && !strcmp(name, "linux,code")) {
		*data = &k->code;
		*size = 4;
	} else if (k && !strcmp(name, "gpios")) {
		*data = k->gpios;
		*size = sizeof(k->gpios);
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	const Key *k = context;
	if (k && !strcmp(name, "linux,code") && index == 0) {
		*value = k->code;
	} else if (k && !strcmp(name, "gpios") && index == 2) {
		*value = k->gpios[2];
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	part_touch();
	const Key *k = context;
	if (!k || strcmp(name, "label") || index || !k->label) {
		return -1;
	}
	*value = k->label;
	return 0;
}

const AthrillDeviceNode *athrill_device_next_child(const AthrillDeviceNode *parent, uint32 *cursor)
{
	World *w = world_of(parent->context);
	return *cursor <= w->count ? &w->children[(*cursor)++] : NULL;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	part_touch();
	const Key *k = context;
	if (strcmp(name, "gpios") || index || k->gpios[1] >= 128) {
		return -1;
	}
	line->value = k->gpios[1];
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	World *w = world_of(context);
	uint64 p = line.value;
	w->calls++;
	part_output('d', 2 * p + level);
	if (p >= PART_COUNT(w->level) || w->fail_drive) {
		return -1;
	}
	if (w->level[p] != level) {
		w->level[p] = level;
		part_output('e', 2 * p + level);
	}
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceInputOps *ops, void *instance)
{
	World *w = world_of(context);
	if (instance != w->keys || w->provides) {
		return -1;
	}
	w->provides++;
	w->input = ops;
	return 0;
}

static World *create(unsigned config)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = frequency, .host_value = host, .restoring = restoring
	};
	static const AthrillDeviceNodeOps nodes = {
		.struct_size = sizeof(nodes), .get_property = property, .get_u32 = get_u32, .get_string = get_string
	};
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->list = lists[config];
	w->count = config == SHARED ? PART_COUNT(shared) : BUTTONS;
	memcpy(w->buttons, config == SHARED ? shared : board, w->count * sizeof(Key));
	w->node = (AthrillDeviceNode){.path = "/keys", .context = w};
	w->children[0] = (AthrillDeviceNode){.path = "/zephyr", .ops = &nodes};
	for (unsigned i = 0; i < w->count; i++) {
		w->children[i + 1] = (AthrillDeviceNode){.path = w->buttons[i].label, .ops = &nodes, .context = &w->buttons[i]};
	}
	AthrillDeviceCreateArgs args = {&target, w, &w->node};
	if (model->create(&args, &w->keys)) {
		part_fail("create");
	}
	return w;
}

static sint32 connect(World *w)
{
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_gpio = get_gpio, .gpio_drive = drive, .input_provide = provide,
		.request_tick = request_tick
	};
	AthrillDeviceConnectArgs args = {&resources, w};
	return model->connect(w->keys, &args);
}

static void *open_world(unsigned config, std_bool restoring_now)
{
	World *w = create(config);
	w->restoring = restoring_now;
	if (connect(w) || model->reset(w->keys) || w->provides != 1 || w->restore_queries != 1 ||
			w->calls != (restoring_now ? 0 : w->count)) {
		part_fail("connect or reset");
	}
	w->restoring = FALSE;
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->keys);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->keys; }

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->screen = a->screen;
	b->origin = a->origin;
	b->clock = a->clock;
	memcpy(b->level, a->level, sizeof(b->level));
}

static void deliver(World *w, uint8 u, std_bool down)
{
	if (u && w->screen.held[u] != down) {
		w->screen.held[u] = down;
		w->input->key(w->keys, u, down);
	}
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	if (e->op >= RESET && e->a) {
		w->origin = clock;	/* A new machine clock on reset */
	}
	w->clock = clock -= w->origin;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->keys, clock, &result)) {
			return (uint64)-1;
		}
		if (!result.can_skip || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("tick contract");
		}
		return result.next_event_interval;
	}
	case KEY:
		w->input->key(w->keys, (uint8)e->a, (std_bool)e->b);
		break;
	case VIEW:
		deliver(w, (uint8)e->a, (std_bool)e->b);
		break;
	case DISCONNECT:
		for (unsigned i = 1; i < 256; i++) {
			deliver(w, (uint8)i, FALSE);
		}
		break;
	case POINTER:
		w->input->pointer(w->keys, 15, 1, 1, -1);
		break;
	default: {
		w->restoring = e->op == RESTORE_RESET;
		sint32 rc = model->reset(w->keys);
		w->restoring = FALSE;
		return (uint64)(int64_t)rc;
	}
	}
	return 0;
}

/* F, line by line */

#define LINES(X) X(J01) X(J02) X(Z01) X(Z02) X(L01) X(L02) X(L03) X(L04) X(V01) X(V02) X(U01) X(D01) X(D02) \
	X(R01) X(R02) X(R03) X(R04)
PART_LINES(LINES);

typedef struct {
	uint64 due;
	unsigned key;
	std_bool down;
} Entry;

typedef struct {
	const Key *keys;
	unsigned count, length, n;
	Entry list[6];
	std_bool view[256], line[BUTTONS];
	uint8 usage[BUTTONS];
	Screen screen;
	uint64 last, origin, now;
	unsigned config;
	std_bool ticked, restoring;
} F;

static std_bool script(const F *f, unsigned k, uint64 n)
{
	while (n && n <= f->length) {
		const Entry *e = &f->list[--n];
		if (e->key == k) {
			return e->down;
		}
	}
	return FALSE;
}

static std_bool level(const F *f, unsigned k, std_bool view, uint64 n)
{
	return (view || script(f, k, n)) != (f->keys[k].gpios[2] & 1U);
}

static void D(F *f, unsigned k, unsigned n)
{
	L(D01);
	std_bool high = level(f, k, f->view[f->usage[k]], n);
	unsigned value = 2 * f->keys[k].gpios[1] + high;
	part_output('d', value);
	L(D02);
	if (f->line[k] != high) {
		f->line[k] = high;
		part_output('e', value);
	}
}

static void Z(F *f, std_bool restoring_now)
{
	L(Z01);
	f->n = 0;
	f->ticked = FALSE;
	f->restoring = restoring_now;
	memset(f->view, 0, sizeof(f->view));
	if (!restoring_now) {
		for (unsigned k = 0; k < f->count; k++) {
			D(f, k, 0);
		}
	}
	L(Z02);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){.config = config};
	L(J01);
	f->keys = config == SHARED ? shared : board;
	f->count = config == SHARED ? PART_COUNT(shared) : BUTTONS;
	L(J02);
	for (unsigned k = 0; k < f->count; k++) {
		for (unsigned i = 0; i < BUTTONS; i++) {
			if (f->keys[k].code == board[i].code) {
				f->usage[k] = usages[i];
			}
		}
	}
	const char *p = lists[config].text;
	while (p && *p) {
		char *end;
		uint64 ms = strtoull(p, &end, 10);
		p = end + 1;
		const char *action = strchr(p, ':');
		unsigned k = 0;
		while (k < f->count && (strlen(f->keys[k].label) != (size_t)(action - p) ||
				strncmp(f->keys[k].label, p, (size_t)(action - p)))) {
			k++;
		}
		f->list[f->length++] = (Entry){(ms * lists[config].hz + 999) / 1000, k, action[1] == 'd'};
		p = strchr(action, ',');
		if (p) {
			p++;
		}
	}
	Z(f, FALSE);
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->n < f->length ? f->origin + f->list[f->n].due : PART_NO_CLOCK;
}

static uint64 tick(F *f, uint64 T)
{
	L(L01);
	f->last = T;
	f->ticked = TRUE;
	L(L02);
	while (f->n < f->length && f->list[f->n].due <= T) {
		L(L03); D(f, f->list[f->n].key, f->n + 1);
		f->n++;
	}
	L(L04);
	return f->n == f->length ? PART_NO_CLOCK : f->list[f->n].due - T;
}

static void V(F *f, uint8 u, std_bool down)
{
	std_bool matched = FALSE;
	for (unsigned k = 0; k < f->count; k++) {
		if (u && f->usage[k] == u) {
			L(V01);
			f->view[u] = down;
			D(f, k, f->n);
			matched = TRUE;
		}
	}
	if (!matched) {
		L(V02);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	uint8 u = (uint8)e->a;
	std_bool down = (std_bool)e->b;
	(void)known;
	if (e->op >= RESET && e->a) {
		f->origin = T;
	}
	f->now = T - f->origin;
	switch (e->op) {
	case TICK:
		return tick(f, T - f->origin);
	case KEY:
		V(f, u, down);
		break;
	case VIEW:
		if (u && f->screen.held[u] != down) {
			f->screen.held[u] = down;
			V(f, u, down);
		}
		break;
	case DISCONNECT:
		L(U01);
		for (unsigned i = 1; i < 256; i++) {
			if (f->screen.held[i]) {
				f->screen.held[i] = FALSE;
				V(f, (uint8)i, FALSE);
			}
		}
		break;
	case POINTER:
		L(V02); break;
	default:
		Z(f, e->op == RESTORE_RESET);
		break;
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	uint64 hz = lists[f->config].hz;
	L(R01);
	part_x(to, "input_list.until", hz ? f->now / hz * 1000000 + f->now % hz * 1000000 / hz : 0);
	part_x_any(to, "input_list.entries");	/* R02: other_lists() */
	part_x(to, "next", f->n);
	for (unsigned k = 0; k < f->count; k++) {
		part_x(to, "viewer", f->view[f->usage[k]]);
		part_x(to, "scripted", script(f, k, f->n));
	}
}

#define UNCHECKED " accepted by the state function"
static void conditions(const PartX *saved, const void *context, uint64 T)
{
	static const char *const views[] = {"viewer[0]", "viewer[1]", "viewer[2]",
		"viewer[3]", "viewer[4]", "viewer[5]"};
	static const char *const scripts[] = {"scripted[0]", "scripted[1]", "scripted[2]",
		"scripted[3]", "scripted[4]", "scripted[5]"};
	const F *f = context;
	uint64 n = part_value(saved, "next");
	(void)T;
	PART_CHECK(n <= f->length, "range" UNCHECKED);
	PART_CHECK(f->ticked || n == 0, "C01" UNCHECKED);
	unsigned prefix = 0;
	while (f->ticked && prefix < f->length && f->list[prefix].due <= f->last) {
		prefix++;
	}
	PART_CHECK(n == prefix, "C04" UNCHECKED);
	for (unsigned k = 0; k < f->count; k++) {
		uint64 v = part_value(saved, views[k]);
		PART_CHECK(f->usage[k] || !v, "C02" UNCHECKED);
		for (unsigned j = 0; j < k; j++) {
			if (f->usage[k] == f->usage[j]) {
				PART_CHECK(v == part_value(saved, views[j]), "C02" UNCHECKED);
			}
		}
		std_bool held = v || part_value(saved, scripts[k]);
		PART_CHECK(f->restoring || (held != (f->keys[k].gpios[2] & 1U)) == f->line[k], "C03" UNCHECKED);
		PART_CHECK(part_value(saved, scripts[k]) == (uint64)script(f, k, n), "scripted" UNCHECKED);
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned ops[] = {TICK, TICK, TICK, TICK, KEY, KEY, VIEW, VIEW, DISCONNECT, POINTER, RESET};
	static const uint8 keys[] = {0x50, 0x4f, 0x52, 0x51, 0x28, 0x29, 0, 0x37};
	const F *f = context;
	unsigned op = PART_PICK(random, ops);
	uint8 u = PART_PICK(random, keys);
	if (op == VIEW && part_random(random, 2)) {
		return (PartEvent){op, u, !f->screen.held[u]};
	}
	return (PartEvent){op, op == KEY || op == VIEW ? u : 0, part_random(random, 2)};
}

/* F01 to F14. A drive d is followed by e only if the line changes. */
#define T(wait, interval, out) {wait, {TICK, 0, 0}, interval, out}
#define K(wait, u, down, out) {wait, {KEY, u, down}, 0, out}
#define V_(wait, u, down, out) {wait, {VIEW, u, down}, 0, out}
#define U(wait, out) {wait, {DISCONNECT, 0, 0}, 0, out}
#define Z_ "d204 d248 d254 d252 d58 d212"
#define PRESS V_(0, 0x50, 1, "d205 e205"), V_(0, 0x4f, 1, "d249 e249"), V_(0, 0x52, 1, "d255 e255"), \
	V_(0, 0x51, 1, "d253 e253"), V_(0, 0x28, 1, "d59 e59"), V_(0, 0x29, 1, "d213 e213")
#define UP_ALL V_(0, 0x50, 0, "d204 e204"), V_(0, 0x4f, 0, "d248 e248"), V_(0, 0x52, 0, "d254 e254"), \
	V_(0, 0x51, 0, "d252 e252"), V_(0, 0x28, 0, "d58 e58"), V_(0, 0x29, 0, "d212 e212")

static const PartStep f01[] = {T(1049999999, 1, ""), T(1, 45000000, "d59 e59"), T(44999999, 1, ""), T(1, -1, "d58 e58")};
static const PartStep f02[] = {T(300000, -1, "d205 e205 d213 e213 d204 e204 d249 e249"), T(0, -1, "")};
static const PartStep f03[] = {{0, {RESET, 0, 0}, 0, Z_}, T(0, 600000, "d255 e255"), T(0, 600000, ""),
	T(600000, -1, "d254 e254"), {0, {RESET, 1, 0}, 0, Z_}, T(0, 600000, "d255 e255")};
static const PartStep f04[] = {V_(0, 0x50, 1, "d205 e205"), V_(0, 0x50, 0, "d204 e204"),
	V_(0, 0x4f, 1, "d249 e249"), V_(0, 0x4f, 0, "d248 e248"), V_(0, 0x52, 1, "d255 e255"), V_(0, 0x52, 0, "d254 e254"),
	V_(0, 0x51, 1, "d253 e253"), V_(0, 0x51, 0, "d252 e252"), V_(0, 0x28, 1, "d59 e59"), V_(0, 0x28, 0, "d58 e58"),
	V_(0, 0x29, 1, "d213 e213"), V_(0, 0x29, 0, "d212 e212")};
static const PartStep f05[] = {T(300000, 600000, "d59 e59"), V_(300000, 0x28, 1, "d59"), T(300000, -1, "d59"),
	V_(300000, 0x28, 0, "d58 e58")};
static const PartStep f06[] = {V_(0, 0x29, 1, "d213 e213"), V_(0, 0x50, 1, "d205 e205"), T(300000, 600000, "d213"),
	U(300000, "d213 d204 e204"), T(300000, -1, "d212 e212"), U(0, "")};
static const PartStep f07[] = {V_(0, 0x51, 1, "d253 e253"), V_(0, 0x51, 1, ""), V_(0, 0x51, 0, "d252 e252"), V_(0, 0x51, 0, "")};
static const PartStep direct[] = {K(0, 0x51, 1, "d253 e253"), K(0, 0x51, 1, "d253"), K(0, 0x51, 0, "d252 e252"),
	K(0, 0x51, 0, "d252")};
static const PartStep f08[] = {T(1, 1, ""), T(1, 2, "d255 e255"), T(1, 1, ""), T(1, 1, "d254 e254"), T(1, -1, "d255 e255")};
static const PartStep f09[] = {K(0, 0x28, 1, "d59 e59 d212 e212"), {0, {POINTER, 0, 0}, 0, ""}, K(0, 0, 1, ""),
	K(0, 0x28, 0, "d58 e58 d213 e213"), T(300000, 300000, "d205 e205"), T(300000, -1, "d204 e204")};
static const PartStep f10[] = {{0, {RESET, 0, 0}, 0, Z_}, T(0, -1, "")};
static const PartStep f11[] = {V_(0, 0x29, 1, "d213 e213"), V_(0, 0x28, 1, "d59 e59"), U(0, "d58 e58 d212 e212")};
static const PartStep early[] = {T(300000, 300000, "d205 e205"), T(300000, -1, "d204 e204")};
static const PartStep late[] = {T(900000, -1, "d205 e205 d204 e204"), T(0, -1, "")};
static const PartStep f12[] = {V_(0, 0x28, 1, "d59 e59"), T(300000, -1, "d59"), V_(0, 0x28, 0, "d59")};
static const PartStep reverse[] = {V_(0, 0x28, 1, "d59 e59"), V_(300000, 0x28, 0, "d58 e58"), T(0, -1, "d59 e59")};
static const PartStep f13[] = {T(0, 1, ""), T(1, 1, "d255 e255"), T(1, -1, "d254 e254")};
static const PartStep f14[] = {V_(0, 0x28, 1, "d59 e59"), {0, {RESET, 0, 0}, 0, "d204 d248 d254 d252 d58 e58 d212"},
	{0, {RESTORE_RESET, 0, 0}, 0, ""}};
static const PartStep s07_steps[] = {T(300000, 600000, "d59 e59"), K(0, 0x28, 0, "d59"), T(600000, -1, "d58 e58")};
static const PartStep six[] = {T(300000, -1, "d205 e205 d249 e249 d255 e255 d253 e253 d59 e59 d213 e213"),
	K(0, 0x51, 0, "d253"), {0, {RESET, 0, 0}, 0, "d204 e204 d248 e248 d254 e254 d252 e252 d58 e58 d212 e212"}};
static const PartStep all[] = {PRESS, T(300000, -1, "d205 d249 d255 d253 d59 d213"), UP_ALL};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", LONG, f01), PART_SCRIPT("F02", FOUR, f02), PART_SCRIPT("F03", ZERO, f03), PART_SCRIPT("F04", EMPTY, f04),
	PART_SCRIPT("F05", BOTH, f05), PART_SCRIPT("F06", LOST, f06), PART_SCRIPT("F07", EMPTY, f07),
	PART_SCRIPT("F07, direct", EMPTY, direct), PART_SCRIPT("F08", ODD, f08), PART_SCRIPT("F09", SHARED, f09),
	PART_SCRIPT("F10", EMPTY, f10), PART_SCRIPT("F11", EMPTY, f11), PART_SCRIPT("F11, late", LATE, late),
	PART_SCRIPT("F12", TIE, f12), PART_SCRIPT("F12, reverse", TIE, reverse), PART_SCRIPT("F13", EXACT, f13),
	PART_SCRIPT("F14", EMPTY, f14), PART_SCRIPT("S07", BOTH, s07_steps), PART_SCRIPT("left held", LATE, early), PART_SCRIPT("each hold", ALL, all), PART_SCRIPT("six presses", SIX, six)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01_before, f->config == LONG && T == 1049999999 && !f->n)
AT(s01_after, f->config == LONG && T == 1050000000 && f->n == 1)
AT(s02, f->config == FOUR && f->n == 4)
AT(s03, f->config == BOTH && T == 600000 && f->n == 1 && f->view[0x28])
AT(s04_before, f->config == LOST && f->n == 1 && f->view[0x29] && f->view[0x50])
AT(s04_after, f->config == LOST && f->n == 1 && last->op == DISCONNECT)
AT(s05, f->config == ODD && T == 3 && f->n == 1)
AT(s06_before, f->config == ZERO && T == f->origin && !f->ticked)
AT(s06_after, f->config == ZERO && T == f->origin && f->n == 1)
AT(s07, f->config == BOTH && f->n == 1 && !f->view[0x28])
AT(s08, f->config == LATE && T == 900000 && f->n == 2)

static const PartMoment moments[] = {
	{"S01, before", s01_before}, {"S01, after", s01_after}, {"S02", s02}, {"S03", s03},
	{"S04, before", s04_before}, {"S04, after", s04_after}, {"S05", s05}, {"S06, before", s06_before},
	{"S06, after", s06_after}, {"S07", s07}, {"S08", s08}
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(before, !f->ticked && f->length)
WHEN(duplicate, f->config == SHARED && !f->view[0x28])
WHEN(unused, f->config == SHARED)
WHEN(released, f->config == EMPTY && !f->view[0x50] && !f->restoring)
WHEN(pressed, f->config == LATE && f->n == 1)
WHEN(zero, f->config == ZERO && f->n == 1)
WHEN(end, f->config == FOUR && f->n == 4)
WHEN(empty, f->config == EMPTY)

static const PartBad bad[] = {
	{"C01" UNCHECKED, "next", 1, before}, {"C02" UNCHECKED, "viewer[1]", 1, duplicate},
	{"C02" UNCHECKED, "viewer[2]", 1, unused}, {"C03" UNCHECKED, "viewer[0]", 1, released},
	{"C04" UNCHECKED, "next", 0, zero}, {"C04" UNCHECKED, "next", 3, end},
	{"scripted" UNCHECKED, "scripted[0]", 1, released}, {"scripted" UNCHECKED, "scripted[0]", 0, pressed},
	{"range" UNCHECKED, "next", 1, empty}, {"range" UNCHECKED, "next", 5, end}, {"range" UNCHECKED, "next", UINT64_MAX, end}
};

#define OTHER_PAST "DEVICE_CONFIG_BUTTON_EVENTS: the entries until # ms have to be the same, later ones can differ"
static const PartNeedless needless[] = {
	{"refuse " OTHER_PAST, "only compared. Without it an entry would be missed, or made too late"}
};

/* A board with this list, one clock for each millisecond */
static World *run_list(const char *text, std_bool restoring_now)
{
	World *w = create(EMPTY);
	w->list = (List){1000, text};
	w->restoring = restoring_now;
	if (connect(w) || model->reset(w->keys)) {
		part_fail("list %s", text);
	}
	w->restoring = FALSE;
	return w;
}

static uint64 tick_at(World *w, uint64 clock) { return apply(w, &(PartEvent){TICK, 0, 0}, clock); }

/* F15 and F16. Saved with one list, restored with another. ticked: the last tick, or PART_NO_CLOCK */
static void other_list(const char *before, const char *after, uint64 saved, uint64 ticked, const char *refusal)
{
	World *a = run_list(before, FALSE), *b = run_list(after, TRUE);
	uint64 interval = 0;
	for (uint64 t = 0; t <= ticked && ticked != PART_NO_CLOCK; t++) {
		interval = tick_at(a, t);
	}
	a->clock = saved;	/* later than the last tick, as with ticks left out */
	PartX *x = part_save(a);
	carry(a, b);
	const char *reason = part_refusal(b, x);
	if ((reason == NULL) != (refusal == NULL) || (reason && strcmp(reason, refusal))) {
		part_fail("%s, then %s at %u: %s", before ? before : "none", after ? after : "none", (unsigned)saved, reason ? reason : "taken");
	}
	if (!refusal) {
		/* From here on all is as if the new list had been there from the start. */
		World *c = run_list(after, FALSE);
		for (uint64 t = 0; t <= ticked && ticked != PART_NO_CLOCK; t++) {
			tick_at(c, t);
		}
		b->asked = 0;
		part_load(b, x);
		L(R04);
		if (!b->asked) {
			part_fail("%s, then %s: asks for no tick", before ? before : "none", after ? after : "none");
		}
		uint64 due = ticked == PART_NO_CLOCK ? 0 : interval == ATHRILL_DEVICE_NO_EVENT ? interval : ticked + interval;
		for (uint64 t = saved + (ticked == saved); t < 20; t++) {
			tick_at(c, t);
			if (b->asked || t >= due) {	/* ticks are left out as the runtime does */
				b->asked = 0;
				interval = tick_at(b, t);
				due = interval == ATHRILL_DEVICE_NO_EVENT ? interval : t + interval;
			}
			if (memcmp(b->level, c->level, sizeof(b->level))) {
				part_fail("%s, then %s: other levels at %u", before ? before : "none", after ? after : "none", (unsigned)t);
			}
		}
		close_world(c);
	}
	part_free(x);
	close_world(a);
	close_world(b);
}

static void other_lists(void)
{
	static const char three[] = "2:up:down,4:up:up,9:left:down";
	L(R03);
	/* the same up to 5: later rows other, sooner, more, fewer */
	other_list(three, three, 5, 5, NULL);
	other_list(three, "2:up:down,4:up:up,9:back:down", 5, 5, NULL);
	other_list(three, "2:up:down,4:up:up,6:left:down,9:left:up", 5, 5, NULL);
	other_list(three, "2:up:down,4:up:up,12:left:down", 5, 5, NULL);
	other_list(three, "2:up:down,4:up:up", 5, 5, NULL);
	/* the last tick was at 4, the save is at 7 */
	other_list(three, "2:up:down,4:up:up,8:left:down", 7, 4, NULL);
	/* the list is used up */
	other_list("2:up:down", "2:up:down,8:up:up,8:left:down", 5, 5, NULL);
	other_list("2:up:down", "2:up:down,8:up:up", 7, 2, NULL);
	/* no list before, or no row reached */
	other_list(NULL, "8:up:down", 5, 5, NULL);
	other_list("9:up:down", "8:left:down", 5, 5, NULL);
	/* before the first tick */
	other_list("0:up:down,3:up:up", "0:up:down,1:up:up", 0, PART_NO_CLOCK, NULL);
	L(R02);
	other_list(three, "2:up:down,4:up:up,5:left:down", 5, 5, OTHER_PAST);
	other_list(three, "1:back:down,2:up:down,4:up:up,9:left:down", 5, 5, OTHER_PAST);
	other_list(three, "2:up:down,4:up:up,6:left:down", 7, 4, OTHER_PAST);
	other_list(three, "2:up:down,9:left:down", 5, 5, OTHER_PAST);
	other_list(three, "2:up:down", 5, 5, OTHER_PAST);
	other_list(three, "3:up:down,4:up:up,9:left:down", 5, 5, OTHER_PAST);
	other_list(three, "2:left:down,4:up:up,9:left:down", 5, 5, OTHER_PAST);
	other_list(three, "2:up:down,4:up:down,9:left:down", 5, 5, OTHER_PAST);
	other_list(NULL, "5:up:down", 5, 5, OTHER_PAST);
	other_list("0:up:down,3:up:up", "0:left:down,3:up:up", 0, PART_NO_CLOCK, OTHER_PAST);
	other_list(three, NULL, 5, 5, OTHER_PAST);
	/* later ones only */
	L(R03);
	other_list("9:up:down", NULL, 5, 5, NULL);
}

/* F10. A rejected setup has no state to save. */
static void more(void)
{
	other_lists();
	static const List invalid[] = {
		{HZ, "1:unknown:down"}, {HZ, ""}, {HZ, "1:up:down,"}, {HZ, "2:up:down,1:up:up"},
		{0, "1:up:down"}, {HZ, "1:up:DOWN"}, {HZ, "1:up:up "}, {HZ, " 1:up:up"}, {HZ, "1:up:downx"},
		{HZ, "18446744073709551616:up:up"}, {1000, "18446744073709551000:up:up"}, {UINT64_MAX, "1:up:up"}
	};
	for (unsigned i = 0; i < PART_COUNT(invalid); i++) {
		World *w = create(EMPTY);
		w->list = invalid[i];
		L(J02);
		if (connect(w) != -1 || w->provides) {
			part_fail("invalid list %u", i);
		}
		close_world(w);
	}
	static const char *const labels[] = {"left", "bad,label", "bad:label", NULL};
	for (unsigned i = 0; i < PART_COUNT(labels); i++) {
		World *w = create(EMPTY);
		w->buttons[1].label = labels[i];
		L(J01);
		if (connect(w) != -1 || w->provides) {
			part_fail("invalid label %u", i);
		}
		close_world(w);
	}
	World *w = create(EMPTY);
	w->buttons[0].gpios[1] = 144;
	if (connect(w) != -1 || w->provides) {
		part_fail("invalid GPIO line");
	}
	close_world(w);
	w = create(ZERO);
	w->fail_drive = TRUE;
	if (connect(w) || model->reset(w->keys) != -1 || w->calls != 1) {
		part_fail("failed reset");
	}
	close_world(w);
	w = open_world(ZERO, FALSE);
	w->fail_drive = TRUE;
	AthrillDeviceTickResult result = {0};
	if (model->tick(w->keys, 0, &result) != -1 || w->level[127]) {
		part_fail("failed tick");
	}
	w->fail_drive = FALSE;
	if (model->tick(w->keys, 0, &result) || !w->level[127] || result.next_event_interval != 600000) {
		part_fail("retry");
	}
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 1, 2, 3, 100, 299999, 300000, 600000, 900000, 1049999999, 1050000000};
	static const PartStep begin[] = {{0, {RESET, 1, 0}, 0, NULL}, T(0, PART_ANY, NULL)};
	static const char *const each[] = {"viewer", "scripted", NULL};
	/* Only another list makes them differ: other_lists(). */
	static const char *const compared[] = {"input_list.until", "input_list.entries", NULL};
	static const PartCheck check = {
		.name = "gpio-keys", .configs = CONFIGS, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .checks = compared, .more = more,
		.runs = 52, .steps = 90, .broken = 800
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
