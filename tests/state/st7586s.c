/* docs/design/state/st7586s.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "screen_input.h"
#include "spi_bus.h"
#include "test_check.h"

#include <string.h>
#if defined(_WIN32)
#include <direct.h>
#include <process.h>
#define getpid _getpid
#else
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

enum { SELECT, RELEASE, TRANSFER, A0, RST, FAIL, RESET, TICK, FINISH, REQUEST, HOST, KEY, POINTER, LEAVE, WAIT, PIXEL, CHECK };
enum { OFF, SINGLE, PREFIX, VIEW, VIEW_ONE, LINK, SMALL, SMALL_FILE, SMALL_LINK };
enum { W = 178, H = 128, PIXELS = W * H, RAM = 60 * H, CAPACITY = 64 };
enum { RELEASES = 7 };	/* at most: six keys and the pointer */

typedef struct {
	unsigned w, h, off, groups, scale;
	std_bool file, single, viewer, link;
} P;

static P parameters(unsigned config)
{
	std_bool small = config >= SMALL;
	unsigned w = small ? 7U : W;
	return (P){w, small ? 3U : H, 2, (w + 2U) / 3U, config == VIEW_ONE ? 1U : 4U,
		config == SINGLE || config == PREFIX || config == VIEW || config == VIEW_ONE || config == SMALL_FILE,
		config == SINGLE, config == VIEW || config == VIEW_ONE || config == LINK || config == SMALL_LINK,
		config == LINK || config == SMALL_LINK};
}

/* The viewer is paused between calls. It owns the request and the last picture. */

typedef struct {
	uint64 now, limit;
	std_bool wanted, changes, sent;
	uint32 waiting;
	uint8 last[PIXELS];
} Viewer;

typedef struct World World;
static void read_file(World *w);

struct ScreenVnc {
	World *world;
	ScreenInput input;
	void *context;
	unsigned width, height;
	Viewer viewer;
	uint16 port;
	ScreenVnc *next;
};

static ScreenVnc *screens;

static void request(Viewer *v, std_bool changes)
{
	v->changes = changes && v->sent && (!v->wanted || v->changes);
	v->wanted = TRUE;
}

static void rows(unsigned first, unsigned end)
{
	part_output('r', first);
	part_output('n', end - first);
}

static void copy_picture(Viewer *v, const uint8 *pixels, unsigned width, unsigned height, unsigned scale)
{
	part_output('v', width * scale);
	part_output('h', height * scale);
	part_output('p', pixels[0]);
	unsigned first = height;
	for (unsigned y = 0; y <= height; y++) {
		std_bool changed = y < height && (!v->changes || memcmp(pixels + y * width, v->last + y * width, width));
		if (changed && first == height) {
			first = y;
		} else if (!changed && first != height) {
			rows(first * scale, y * scale);
			first = height;
		}
	}
	if (v->changes && !memcmp(pixels, v->last, width * height)) {
		return;
	}
	memcpy(v->last, pixels, width * height);
	v->wanted = FALSE;
	v->sent = TRUE;
}

sint32 screen_vnc_port(const AthrillDeviceTargetOps *ops, void *target, const char *path, uint16 *port, std_bool *wait)
{
	const char *text;
	(void)path;
	*wait = FALSE;
	*port = ops->host_value(target, "DEVICE_CONFIG_SCREEN_VNC_PORT", &text) == 0 ? (uint16)atoi(text) : 0;
	return 0;
}

/* loaded opens an output. The local service has no socket or thread. */
ScreenVnc *screen_vnc_open(uint16 *port, std_bool wait, uint32 width, uint32 height, ScreenInput input, void *context)
{
	(void)wait;
	for (ScreenVnc *s = screens; s; s = s->next) {
		if (s->port != *port) {
			continue;
		}
		s->width = width;
		s->height = height;
		s->input = input;
		s->context = context;
		return s;
	}
	return NULL;
}

void screen_vnc_close(ScreenVnc *screen)
{
	if (screen) {
		screen->input = NULL;
		screen->context = NULL;
	}
}

void screen_vnc_tick(ScreenVnc *s, const ScreenFrame *frame, const AthrillDeviceTargetOps *ops, void *target)
{
	part_touch();
	(void)ops;
	(void)target;
	read_file(s->world);
	Viewer *v = &s->viewer;
	if (v->wanted && v->now >= v->limit) {
		if (frame->width * frame->scale != s->width || frame->height * frame->scale != s->height ||
				frame->depth != 8 || frame->pitch != frame->width) {
			part_fail("bad screen size or format");
		}
		v->limit = v->now + 50U;
		copy_picture(v, frame->pixels, frame->width, frame->height, frame->scale);
	}
}

#if !defined(_WIN32)
/* The library's model has a hook for the test of the real server. It must not bring that server in. */
#include "net.h"
ScreenVnc *screen_vnc_test_open(NetSocket socket, uint32 width, uint32 height, ScreenInput input, void *context);
ScreenVnc *screen_vnc_test_open(NetSocket socket, uint32 width, uint32 height, ScreenInput input, void *context)
{
	(void)socket;
	(void)width;
	(void)height;
	(void)input;
	(void)context;
	return NULL;
}
#endif

/* The model with SPI, GPIO, a file and a viewer */

struct World {
	P p;
	void *lcd;
	SpiBus bus;
	AthrillDeviceNode node;
	AthrillDeviceGpioEdge edge;
	void *receiver;
	std_bool restoring, a0, rst, fail_file;
	std_bool loading, asked;	/* a restore with a viewer asks for a tick, and only that */
	unsigned fail_read, frames;
	uint64 clock;
	char dir[96], path[112];
	ScreenVnc screen;
	char port[8];
	/* A restore ends the viewer's session. The unbroken model gets that end when the restored one acts on it. */
	std_bool left, down[256];
	unsigned queued, buttons;
};

static const AthrillDeviceModelOps *const model = &athrill_device_st7586s_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

/* The server's thread waits for room. The machine's thread goes on, so a tick comes. F never lets it wait, so only
 * broken values lead here, or a value that was left out. */
static World *sending;

static void to_model(World *w, const ScreenEvent *event)
{
	sending = w;
	w->screen.input(w->screen.context, event);
	sending = NULL;
}

void net_sleep_us(uint32_t us)
{
	World *w = sending;
	AthrillDeviceTickResult result = {0};
	(void)us;
	if (w == NULL) {
		part_fail("a tick does not make room");
	}
	sending = NULL;		/* one tick is enough */
	model->tick(w->lcd, w->clock, &result);
}

static uint64 time_now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { (void)world_of(context); return 1000; }
static std_bool restoring(void *context) { return world_of(context)->restoring; }

static sint32 host_value(void *context, const char *name, const char **value)
{
	World *w = world_of(context);
	if (w->p.file && !strcmp(name, "DEVICE_CONFIG_LCD_FILE")) {
		*value = w->path;
	} else if (w->p.viewer && !strcmp(name, "DEVICE_CONFIG_SCREEN_VNC_PORT")) {
		*value = w->port;
	} else if (w->p.scale == 1U && !strcmp(name, "DEVICE_CONFIG_SCREEN_SCALE")) {
		*value = "1";
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const P *p = &world_of(context)->p;
	if (index != 0U) {
		return -1;
	}
	if (!strcmp(name, "width")) {
		*value = p->w;
	} else if (!strcmp(name, "height")) {
		*value = p->h;
	} else if (!strcmp(name, "column-offset")) {
		*value = p->off;
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint8 link[] = {0, 0, 0, 1};
	if (!world_of(context)->p.link || strcmp(name, "athrill,screen-input")) {
		return -1;
	}
	*data = link;
	*size = sizeof(link);
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)world_of(context);
	if (index != 0U) {
		return -1;
	}
	if (!strcmp(name, "a0-gpios")) {
		line->value = 43;
	} else if (!strcmp(name, "reset-gpios")) {
		line->value = 80;
	} else {
		return -1;
	}
	return 0;
}

static sint32 gpio_read(void *context, AthrillDeviceGpioLine line, std_bool *level)
{
	World *w = world_of(context);
	if (w->fail_read == line.value || (line.value != 43 && line.value != 80)) {
		return -1;
	}
	*level = line.value == 43 ? w->a0 : w->rst;
	return 0;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *receiver)
{
	World *w = world_of(context);
	if (line.value != 80) {
		return -1;
	}
	w->edge = edge;
	w->receiver = receiver;
	return 0;
}

static sint32 get_spi(void *context, uint32 index, const AthrillDeviceSpiPeripheralOps **ops, void **child)
{
	World *w = world_of(context);
	if (index != 0U) {
		return -1;
	}
	*ops = model->spi;
	*child = w->lcd;
	return 0;
}

static void key(void *context, uint8 usage, std_bool down)
{
	(void)context;
	part_output(down ? 'k' : 'u', usage);
}

static void pointer(void *context, sint32 x, sint32 y, uint8 buttons, sint32 wheel)
{
	(void)context;
	part_output('x', (unsigned)x);
	part_output('y', (unsigned)y);
	part_output('b', buttons);
	part_output('w', (unsigned)(wheel + 1));
}

static sint32 get_input(void *context, const char *name, const AthrillDeviceInputOps **ops, void **child)
{
	static const AthrillDeviceInputOps input = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(input), key, pointer
	};
	if (!world_of(context)->p.link || strcmp(name, "athrill,screen-input")) {
		return -1;
	}
	*ops = &input;
	*child = context;
	return 0;
}

static void request_tick(void *context)
{
	World *w = context;
	if (w->loading) {
		w->asked = TRUE;
		return;
	}
	part_wake();
	part_output('t', 1);
}

static int make_dir(const char *dir)
{
#ifdef _WIN32
	return _mkdir(dir);
#else
	return mkdir(dir, 0700);
#endif
}

static int remove_dir(const char *dir)
{
#ifdef _WIN32
	return _rmdir(dir);
#else
	return rmdir(dir);
#endif
}

static void file_name(const World *w, char *path, size_t size)
{
	if (w->p.single) {
		snprintf(path, size, "%s", w->path);
	} else {
		snprintf(path, size, "%s-%06u.pgm", w->path, w->frames);
	}
}

static void file_output(unsigned number, const uint8 *pixels, unsigned size)
{
	part_output('f', number);
	part_output('p', pixels[0]);
	part_output('z', pixels[size - 1U]);
}

/* Read each finished file once */
static void read_file(World *w)
{
	if (!w->p.file || w->fail_file) {
		return;
	}
	char path[136], header[48], actual[48];
	uint8 pixels[PIXELS];
	file_name(w, path, sizeof(path));
	FILE *file = fopen(path, "rb");
	if (file == NULL) {
		return;
	}
	unsigned size = w->p.w * w->p.h;
	size_t length = (size_t)snprintf(header, sizeof(header), "P5\n%u %u\n255\n", w->p.w, w->p.h);
	if (fread(actual, 1, length, file) != length || memcmp(actual, header, length) ||
			fread(pixels, 1, size, file) != size || fgetc(file) != EOF || fclose(file) != 0 || remove(path) != 0) {
		part_fail("bad PGM");
	}
	file_output(w->frames++, pixels, size);
}

static void fail_file(World *w, std_bool fail)
{
	char away[112];
	snprintf(away, sizeof(away), "%s-away", w->dir);
	if (w->fail_file != fail && (fail ? rename(w->dir, away) : rename(away, w->dir)) != 0) {
		part_fail("cannot change the file destination");
	}
	w->fail_file = fail;
}

/* A frame count that is wrong or left out also changes the names. */
static void remove_files(const World *w)
{
	char path[400];
#ifdef _WIN32
	for (unsigned i = 0; i <= w->frames && remove_dir(w->dir) != 0; i++) {
		snprintf(path, sizeof(path), "%s-%06u.pgm", w->path, i);
		remove(w->p.single ? w->path : path);
	}
#else
	DIR *dir = opendir(w->dir);
	for (struct dirent *e; dir != NULL && (e = readdir(dir)) != NULL;) {
		if (e->d_name[0] != '.') {
			snprintf(path, sizeof(path), "%s/%s", w->dir, e->d_name);
			remove(path);
		}
	}
	if (dir != NULL) {
		closedir(dir);
	}
#endif
	remove_dir(w->dir);
}

static void *open_world(unsigned config, std_bool restoring_now)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .host_value = host_value, .restoring = restoring
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_u32 = get_u32, .get_property = get_property
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_gpio = get_gpio, .gpio_read = gpio_read, .watch_gpio = watch_gpio,
		.get_spi_peripheral = get_spi, .get_input = get_input, .request_tick = request_tick
	};
	static unsigned serial;
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	if (w->p.viewer) {
		w->screen.world = w;
		w->screen.port = (uint16)(screens ? screens->port + 1U : 5900U);
		snprintf(w->port, sizeof(w->port), "%u", w->screen.port);
		w->screen.next = screens;
		screens = &w->screen;
	}
	w->rst = w->a0 = TRUE;
	w->restoring = restoring_now;
	if (w->p.file) {
		for (unsigned i = 0; ; i++) {
			snprintf(w->dir, sizeof(w->dir), TEST_TMP_DIR "/athrill-lcd-%d-%u", (int)getpid(), ++serial);
			if (make_dir(w->dir) == 0) {
				break;
			}
			if (i == 1000U) {
				part_fail("cannot create a temporary directory");
			}
		}
		snprintf(w->path, sizeof(w->path), "%s/lcd%s", w->dir, w->p.single ? ".pgm" : "");
	}
	w->node = (AthrillDeviceNode){ .path = "/lcd", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->lcd) != 0 || model->connect(w->lcd, &connect) != 0 || model->reset(w->lcd) != 0 ||
			spi_bus_connect_master(&w->bus, &connect) != 0) {
		part_fail("the model does not start");
	}
	w->restoring = FALSE;
	w->loading = restoring_now;
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	spi_bus_destroy(&w->bus);
	model->destroy(w->lcd);
	if (w->p.viewer) {
		ScreenVnc **s = &screens;
		while (*s != &w->screen) {
			s = &(*s)->next;
		}
		*s = w->screen.next;
	}
	if (w->p.file) {
		fail_file(w, FALSE);
		remove_files(w);
	}
	free(w);
}

static void *instance(void *world) { return ((World *)world)->lcd; }

static void no_edge(void *chip, std_bool selected)
{
	(void)chip;
	(void)selected;
}

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->screen.viewer = a->screen.viewer;
	b->clock = a->clock;
	b->a0 = a->a0;
	b->rst = a->rst;
	b->fail_read = a->fail_read;
	b->frames = a->frames;
	fail_file(b, a->fail_file);
	if (a->bus.chips[0].selected) {
		/* Restore the bus without giving the chip a second edge. */
		AthrillDeviceSpiPeripheralOps silent = *model->spi;
		silent.set_chip_select = no_edge;
		b->bus.chips[0].ops = &silent;
		spi_bus_select(&b->bus, 0, b->clock);
		b->bus.chips[0].ops = model->spi;
	}
}

static ScreenEvent input(const PartEvent *e)
{
	return (ScreenEvent){e->op == KEY, (uint32)e->a, e->b != 0, (uint32)e->b, (uint32)e->a >> 16, (uint16)e->a};
}

static void leave(World *w)
{
	for (unsigned i = 0; i < PART_COUNT(w->down); i++) {
		w->queued += w->down[i] != 0;
		w->down[i] = FALSE;
	}
	w->queued += (w->buttons & 7U) != 0U;
	w->buttons = 0;
	w->left = FALSE;
	to_model(w, NULL);
}

static void send(World *w, const ScreenEvent *event)
{
	if (w->left) {
		leave(w);
	}
	if (!event->key) {
		w->queued++;
		w->buttons = event->buttons;
	} else if (event->keysym != 0U && w->down[event->keysym & 255U] != event->down) {
		w->queued++;
		w->down[event->keysym & 255U] = event->down;
	}
	to_model(w, event);
}

static std_bool something_to_send(const World *w)
{
	std_bool result = w->queued != 0U || (w->buttons & 7U) != 0U;
	for (unsigned i = 0; i < PART_COUNT(w->down); i++) {
		result |= w->down[i];
	}
	return result;
}

static AthrillDeviceTickResult tick(World *w)
{
	AthrillDeviceTickResult result = {0};
	std_bool leaves = w->left && something_to_send(w);
	/* The server would wait for room in a full queue. The releases come right behind it. */
	std_bool full = leaves && w->queued + RELEASES > CAPACITY;
	if (leaves && !full) {
		leave(w);
	}
	model->tick(w->lcd, w->clock, &result);
	w->queued = 0;
	if (full) {
		leave(w);
		model->tick(w->lcd, w->clock, &result);
		w->queued = 0;
	}
	return result;
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 result = 0;
	if (w->loading && w->asked != w->p.viewer) {
		part_fail("a restore with a viewer asks for a tick, as the saved run may have had none and promised no event");
	}
	w->loading = FALSE;
	w->clock = clock;
	switch (e->op) {
	case SELECT:
	case RELEASE:
		spi_bus_select(&w->bus, e->op == SELECT ? 0U : 1U, clock);
		break;
	case TRANSFER:
		result = spi_bus_exchange_at(&w->bus, (uint8)e->a, clock);
		break;
	case A0:
		w->a0 = (std_bool)e->a;
		break;
	case RST:
		if (w->rst != (std_bool)e->a) {
			w->rst = (std_bool)e->a;
			w->edge(w->receiver, w->rst);
		}
		break;
	case FAIL:
		w->fail_read = (unsigned)e->a;
		fail_file(w, (std_bool)e->b);
		break;
	case RESET:
		model->reset(w->lcd);
		break;
	case TICK: {
		AthrillDeviceTickResult t = tick(w);
		if (!t.can_skip || t.contract != (w->p.viewer ? ATHRILL_DEVICE_TICK_EVERY : ATHRILL_DEVICE_TICK_DEADLINE)) {
			part_fail("bad tick contract");
		}
		result = t.next_event_interval;
		if (w->screen.viewer.waiting) {
			ScreenEvent next = { .key = TRUE, .keysym = w->screen.viewer.waiting, .down = TRUE };
			w->screen.viewer.waiting = 0;
			send(w, &next);
		}
		break;
	}
	case FINISH:
		st7586s_finish(w->lcd);
		break;
	case REQUEST:
		request(&w->screen.viewer, (std_bool)e->a);
		break;
	case WAIT:
		/* The server cannot finish this input call until the next tick. */
		w->screen.viewer.waiting = (uint32)e->a;
		break;
	case HOST:
		w->screen.viewer.now = e->a;
		break;
	case KEY:
	case POINTER:
	case LEAVE: {
		ScreenEvent event = input(e);
		if (e->op != LEAVE) {
			send(w, &event);
		} else {
			leave(w);
			w->screen.viewer.wanted = w->screen.viewer.sent = FALSE;
		}
		break;
	}
	default:
		break;
	}
	if (w->p.file && !w->fail_file && (e->op == TRANSFER || e->op == RST || (e->op == TICK && !w->p.viewer) || e->op == FINISH)) {
		read_file(w);
	}
	return result;
}

/* F, line by line */

#define LINES(X) X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(Z01) X(Z02) X(Z03) X(Z04) \
	X(C01) X(C02) X(C03) X(C04) X(C05) X(C06) X(C07) X(C08) X(C09) X(C10) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(R01) X(R02) X(R03) X(R04) X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(P07) X(P08) \
	X(V01) X(V02) X(I01) X(I02) X(I03) X(I04) X(I05) X(I06) X(I07)
PART_LINES(LINES);

typedef struct {
	uint16 first, last, current;
} Range;

typedef struct {
	Range col, row;
	uint8 cmd, arg[4], n, scan, start;
	uint8 ram[RAM], shown[PIXELS], last[PIXELS];
	std_bool sel, sleep, visible, invert, mono, made, pending;
	uint32 frames;
	uint64 next;
	ScreenInputEvent q[SCREEN_INPUT_ROOM];
	unsigned count, buttons;
	uint16 x, y;
	std_bool held[0xe8];
	/* Outside X */
	P p;
	std_bool bus, a0, rst, fail_file;
	unsigned fail_read;
	std_bool left;	/* restored, and nobody was told that the viewer has gone */
	Viewer viewer;
	/* The bytes that fields saves, including spent parameters and spare bits. */
	uint8 parameters[256][4], command, used, packed[RAM];
} F;

static void Z(F *f)
{
	L(Z01); f->cmd = f->n = f->scan = f->start = 0;
	memset(f->arg, 0, sizeof(f->arg));
	f->command = f->used = 0;
	memset(f->parameters, 0, sizeof(f->parameters));
	L(Z02); f->sleep = TRUE; f->visible = f->invert = f->mono = FALSE;
	L(Z03);
	f->col = (Range){f->p.off, f->p.off + f->p.groups - 1U, f->p.off};
	f->row = (Range){0, f->p.h - 1U, 0};
	L(Z04);
	memset(f->ram, 0, sizeof(f->ram));
	memset(f->packed, 0, sizeof(f->packed));
	memset(f->shown, 255, sizeof(f->shown));
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .p = parameters(config), .rst = TRUE, .a0 = TRUE };
	Z(f);
}

static uint8 pixel(const F *f, unsigned x, unsigned y)
{
	if (f->sleep || !f->visible) {
		return 255;
	}
	unsigned r = ((f->scan & 128U ? f->p.h - 1U - y : y) + f->start) % f->p.h;
	unsigned c = f->scan & 64U ? f->p.w - 1U - x : x;
	unsigned raw = (f->ram[r * f->p.groups + c / 3U] >> (6U - 3U * (c % 3U))) & 3U;
	unsigned shade = f->mono && raw ? 3U : raw;
	return (uint8)(255U - 85U * (f->invert ? 3U - shade : shade));
}

static void render(F *f)
{
	for (unsigned y = 0; y < f->p.h; y++) {
		for (unsigned x = 0; x < f->p.w; x++) {
			f->shown[y * f->p.w + x] = pixel(f, x, y);
		}
	}
}

static void publish(F *f, uint64 T)
{
	L(P01); f->pending = FALSE;
	unsigned size = f->p.w * f->p.h;
	if (!f->p.file || (f->frames && !memcmp(f->shown, f->last, size))) {
		return;
	}
	if (f->p.single) {
		L(P02);
	} else {
		L(P03);
	}
	if (f->fail_file) {
		L(P05);
		return;
	}
	L(P04);
	file_output(f->frames, f->shown, size);
	memcpy(f->last, f->shown, size);
	f->frames++;
	f->next = T + 20U;
}

static void R(F *f, uint64 T)
{
	L(R01); f->made = TRUE; render(f);
	if (!f->p.file) {
		L(R02);
		return;
	}
	if (T >= f->next) {
		L(R03); publish(f, T);
	} else if (!f->pending) {
		L(R04); f->pending = TRUE;
		part_output('t', 1);
	}
}

static void C(F *f, uint8 b, uint64 T)
{
	L(C01); f->cmd = f->n = f->used = 0;
	f->command = b;
	memset(f->arg, 0, sizeof(f->arg));
	switch (b) {
	case 1:
		L(C02); Z(f);
		break;
	case 0x10: case 0x11:
		L(C03); f->sleep = b == 0x10;
		break;
	case 0x20: case 0x21:
		L(C04); f->invert = b == 0x21;
		break;
	case 0x28: case 0x29:
		L(C05); f->visible = b == 0x29;
		break;
	case 0x38: case 0x39:
		L(C06); f->mono = b == 0x39;
		break;
	case 0x2c:
		L(C07); f->cmd = b; f->col.current = f->col.first; f->row.current = f->row.first;
		return;
	case 0x2a: case 0x2b: case 0x36: case 0x37:
		L(C08); f->cmd = b;
		return;
	default:
		L(C09);
		return;
	}
	if (f->made) {
		L(C10); R(f, T);
	}
}

static void A(F *f, uint8 b, uint64 T)
{
	if (f->used < 4U) {
		f->parameters[f->command][f->used++] = b;
	}
	if (f->cmd == 0x2a || f->cmd == 0x2b) {
		L(A01); f->arg[f->n++] = b;
		if (f->n == 4U) {
			L(A02);
			Range *r = f->cmd == 0x2a ? &f->col : &f->row;
			r->first = (uint16)(256U * f->arg[0] + f->arg[1]);
			r->last = (uint16)(256U * f->arg[2] + f->arg[3]);
			r->current = r->first;
			L(A03); f->n = f->cmd = 0;
			memset(f->arg, 0, sizeof(f->arg));
		}
	} else if ((f->cmd == 0x36 || f->cmd == 0x37) && f->n < 4U) {
		L(A04);
		if (f->n == 0U) {
			if (f->cmd == 0x36) {
				f->scan = b & 0xc0U;
			} else {
				f->start = b;
			}
		}
		L(A05); f->n++;
		if (f->made) {
			R(f, T);
		}
	} else {
		L(A06);
	}
}

static void write_pixel(F *f, uint8 b, uint64 T)
{
	L(W01); unsigned g = f->col.current, y = f->row.current;
	if (g >= f->p.off && g < f->p.off + f->p.groups && y < f->p.h) {
		L(W02);
		unsigned i = y * f->p.groups + g - f->p.off;
		unsigned remaining = f->p.w - (g - f->p.off) * 3U;
		f->packed[i] = b;
		f->ram[i] = b & (remaining == 1U ? 0xc0U : remaining == 2U ? 0xd8U : 0xdbU);
	}
	if (g < f->col.last) {
		L(W03); f->col.current++;
		return;
	}
	L(W04); f->col.current = f->col.first;
	if (y < f->row.last) {
		f->row.current++;
		return;
	}
	L(W05); f->row.current = f->row.first;
	R(f, T);
}

static void V(F *f)
{
	Viewer *v = &f->viewer;
	if (v->wanted && v->now >= v->limit) {
		L(V01); v->limit = v->now + 50;
		L(V02);
		part_output('v', f->p.w * f->p.scale);
		part_output('h', f->p.h * f->p.scale);
		part_output('p', f->shown[0]);
		unsigned y = 0;
		while (y < f->p.h) {
			unsigned first = y;
			while (y < f->p.h && (!v->changes || memcmp(f->shown + y * f->p.w, v->last + y * f->p.w, f->p.w))) {
				y++;
			}
			if (first == y) {
				y++;
			} else {
				rows(first * f->p.scale, y * f->p.scale);
				v->wanted = FALSE;
			}
		}
		v->sent = TRUE;
		memcpy(v->last, f->shown, f->p.w * f->p.h);
	}
}

static void enqueue(F *f, ScreenInputEvent event)
{
	L(I04);
	if (f->count >= CAPACITY) {
		unsigned i = 0;
		if (f->q[f->count - 1U].move && event.move) {
			i = f->count - 1U;
		} else {
			while (i < f->count && !f->q[i].move) {
				i++;
			}
			if (i == f->count) {
				part_fail("the viewer is waiting for room");
			}
		}
		memmove(f->q + i, f->q + i + 1U, (f->count - i - 1U) * sizeof(event));
		f->count--;
	}
	f->q[f->count++] = event;
}

/* The keys used by the EV3 viewer */
static unsigned usage(uint32 keysym)
{
	switch (keysym) {
	case 0xff51: return 0x50;
	case 0xff53: return 0x4f;
	case 0xff52: return 0x52;
	case 0xff54: return 0x51;
	case 0xff0d: return 0x28;
	case 0xff1b: return 0x29;
	default: return 0;
	}
}

static void I_key(F *f, unsigned u, std_bool down)
{
	L(I01);
	if (u && f->held[u] != down) {
		f->held[u] = down;
		enqueue(f, (ScreenInputEvent){ .usage = (uint8)u, .down = down });
	}
}

static uint16 axis(unsigned p, unsigned size)
{
	return size <= 1U ? 0U : p >= size - 1U ? 32767U : (uint16)(p * 32767U / (size - 1U));
}

static void I_pointer(F *f, unsigned buttons, uint16 x, uint16 y)
{
	L(I02);
	unsigned diff = buttons ^ f->buttons, rising = buttons & diff;
	int wheel = (int)((rising >> 3) & 1U) - (int)((rising >> 4) & 1U);
	f->buttons = buttons;
	f->x = x; f->y = y;
	enqueue(f, (ScreenInputEvent){ .x = x, .y = y, .buttons = (uint8)((buttons & 1U) | (buttons & 4U) >> 1 | (buttons & 2U) << 1),
		.wheel = wheel, .move = !wheel && !(diff & 7U) });
}

static void disconnect(F *f)
{
	L(I03);
	for (unsigned u = 1; u < PART_COUNT(f->held); u++) {
		if (f->held[u]) {
			I_key(f, u, FALSE);
		}
	}
	if (f->buttons & 7U) {
		I_pointer(f, 0, f->x, f->y);
	}
	f->buttons = 0;
}

static std_bool holds(const F *f)
{
	std_bool result = (f->buttons & 7U) != 0U;
	for (unsigned u = 1; u < PART_COUNT(f->held); u++) {
		result |= f->held[u];
	}
	return result;
}

static void I_left(F *f)
{
	if (!f->left) {
		return;
	}
	L(I06);
	f->left = FALSE;
	for (unsigned u = 1; u < PART_COUNT(f->held); u++) {
		if (f->held[u]) {
			f->held[u] = FALSE;
			f->q[f->count++] = (ScreenInputEvent){ .usage = (uint8)u };
		}
	}
	if (f->buttons & 7U) {
		f->q[f->count++] = (ScreenInputEvent){ .x = f->x, .y = f->y };
	}
	f->buttons = 0;
}

static void restored(void *context, void *unbroken)
{
	F *f = context;
	World *w = unbroken;
	f->left = w->left = f->p.link;
	if (f->p.viewer) {
		L(I07);	/* checked in apply() */
	}
}

static void I(F *f)
{
	if (f->count || holds(f)) {
		I_left(f);
	}
	L(I05);
	unsigned n = f->count;
	f->count = 0;
	for (unsigned i = 0; i < n; i++) {
		const ScreenInputEvent *event = &f->q[i];
		if (event->usage) {
			key(NULL, event->usage, event->down);
		} else {
			pointer(NULL, event->x, event->y, event->buttons, event->wheel);
		}
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	uint8 b = (uint8)e->a;
	switch (e->op) {
	case SELECT:
		if (!f->bus) {
			L(B01); f->bus = f->sel = TRUE;
		}
		break;
	case TRANSFER:
		if (!f->bus) {
			L(B02); return 0xff;
		}
		L(B03);
		if (!f->sel || f->fail_read == 80 || !f->rst || f->fail_read == 43) {
			return 0xff;
		}
		L(B04);
		if (!f->a0) {
			C(f, b, T);
		} else if (f->cmd == 0x2c) {
			write_pixel(f, b, T);
		} else {
			A(f, b, T);
		}
		return 0xff;
	case RELEASE:
		if (f->bus) {
			L(B05); f->sel = f->bus = FALSE;
		}
		break;
	case A0:
		f->a0 = b;
		break;
	case RST:
		L(B06);
		if (f->rst && !b) {
			Z(f);
			if (f->made) {
				R(f, T);
			}
		}
		f->rst = b;
		break;
	case FAIL:
		f->fail_read = b;
		f->fail_file = (std_bool)e->b;
		break;
	case RESET:
		L(B07); f->sel = f->pending = f->made = FALSE; f->next = 0;
		Z(f);
		break;
	case FINISH:
		if (f->p.file) {
			L(P06); render(f); publish(f, T);
		}
		break;
	case TICK:
		if (f->pending && T >= f->next) {
			L(P07); publish(f, T);
		}
		L(P08);
		if (f->p.viewer) {
			I(f);
			V(f);
			if (f->viewer.waiting) {
				I_left(f);
				I_key(f, usage(f->viewer.waiting), TRUE);
				f->viewer.waiting = 0;
			}
		}
		return f->pending ? f->next - T : PART_NO_CLOCK;
	case REQUEST:
		request(&f->viewer, b);
		break;
	case WAIT:
		L(I04);
		PART_CHECK(f->count == CAPACITY, "I04");
		for (unsigned i = 0; i < f->count; i++) {
			PART_CHECK(!f->q[i].move, "I04");
		}
		f->viewer.waiting = (uint32)e->a;
		break;
	case HOST:
		f->viewer.now = e->a;
		break;
	case KEY:
		I_left(f);
		I_key(f, usage((uint32)e->a), (std_bool)e->b);
		break;
	case POINTER:
		I_left(f);
		I_pointer(f, (unsigned)e->b, axis((unsigned)e->a >> 16, f->p.w * f->p.scale),
			axis((uint16)e->a, f->p.h * f->p.scale));
		break;
	case LEAVE:
		I_left(f);
		disconnect(f);
		f->viewer.wanted = f->viewer.sent = FALSE;
		break;
	/* Script checks of the picture and window. The code gives these through X. */
	case PIXEL:
		return known ? 0 : f->shown[e->a + e->b * f->p.w];
	case CHECK:
		return known ? 0 : (uint64)f->cmd | (uint64)f->col.current << 8 | (uint64)f->row.current << 24 |
			(uint64)f->made << 40 | (uint64)f->pending << 41 | (uint64)f->frames << 42;
	}
	return 0;
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->pending ? f->next : PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define X_(name) part_value(saved, name)
	const F *f = context;
	PART_CHECK(X_("column.current") >= X_("column.first") &&
		(X_("column.current") <= X_("column.last") || X_("column.current") == X_("column.first")), "C01");
	PART_CHECK(X_("row.current") >= X_("row.first") &&
		(X_("row.current") <= X_("row.last") || X_("row.current") == X_("row.first")), "C01");
	PART_CHECK(X_("count[0]") <= 4U && (X_("command") != 0x2c || X_("count[0]") == 0U), "C02");
	PART_CHECK(X_("has_frame") || !X_("pending"), "C03");
	PART_CHECK(f->p.file || (!X_("frames") && !X_("pending") && !X_("next_write")), "C04");
	PART_CHECK(!X_("pending") || X_("next_write") >= T, "C05");
	unsigned count = (unsigned)X_("count[1]");
	PART_CHECK(count <= CAPACITY + RELEASES && (f->p.link || (!count && !X_("buttons"))), "C06");
	for (unsigned i = 0; i < count && i < f->count; i++) {
		char name[32];
		snprintf(name, sizeof(name), "events.usage[%u]", i);
		std_bool is_key = X_(name) != 0U;
		snprintf(name, sizeof(name), "events.move[%u]", i);
		PART_CHECK(!is_key || !X_(name), "C07");
	}
	PART_CHECK(!X_("held[0]"), "C08");
	PART_CHECK(!X_("selected") || f->bus, "C09");
#undef X_
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	unsigned size = f->p.w * f->p.h;
	part_x_bytes(to, "ram", f->packed, f->p.groups * f->p.h);
	part_x_bytes(to, "pixels", f->shown, size);
	part_x(to, "command", f->command);
	part_x_bytes(to, "parameters", f->parameters, sizeof(f->parameters));
	part_x(to, "count", f->used);
	part_x(to, "column.first", f->col.first);
	part_x(to, "column.last", f->col.last);
	part_x(to, "column.current", f->col.current);
	part_x(to, "row.first", f->row.first);
	part_x(to, "row.last", f->row.last);
	part_x(to, "row.current", f->row.current);
	part_x(to, "selected", f->sel);
	part_x(to, "asleep", f->sleep);
	part_x(to, "visible", f->visible);
	part_x(to, "inverted", f->invert);
	part_x(to, "mono", f->mono);
	part_x(to, "pending", f->pending);
	part_x(to, "has_frame", f->made);
	part_x(to, "next_write", f->next);
	part_x(to, "frames", f->frames);
	if (f->frames) {
		part_x_bytes(to, "previous", f->last, size);
	}
	part_x(to, "count", f->count);
	for (unsigned i = 0; i < f->count; i++) {
		const ScreenInputEvent *e = &f->q[i];
		part_x(to, "events.usage", e->usage);
		part_x(to, "events.down", e->down);
		part_x(to, "events.x", e->x);
		part_x(to, "events.y", e->y);
		part_x(to, "events.buttons", e->buttons);
		part_x(to, "events.wheel", (uint32)e->wheel);
		part_x(to, "events.move", e->move);
	}
	for (unsigned i = 0; i < PART_COUNT(f->held); i++) {
		part_x(to, "held", f->held[i]);
	}
	part_x(to, "buttons", f->buttons);
	part_x(to, "x", f->x);
	part_x(to, "y", f->y);
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint8 commands[] = {1, 0x10, 0x11, 0x11, 0x20, 0x21, 0x28, 0x29, 0x29, 0x2a, 0x2b, 0x2c,
		0x2c, 0x2c, 0x36, 0x37, 0x38, 0x39, 0x99};
	static const unsigned keys[] = {0xff51, 0xff53, 0xff52, 0xff54, 0xff0d, 0xff1b, 0};
	static const unsigned failures[] = {0, 0, 43, 80};
	const F *f = context;
	unsigned kind = part_random(random, 100), byte = part_random(random, 256);
	if (f->viewer.waiting || f->count >= CAPACITY - 7U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 3U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind < 6U) {
		return (PartEvent){RST, !f->rst, 0};
	}
	if (kind < 9U) {
		return (PartEvent){FAIL, PART_PICK(random, failures), f->p.file && (byte & 1U)};
	}
	if (kind < 12U) {
		return (PartEvent){FINISH, 0, 0};
	}
	if (kind < 19U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (f->p.viewer && kind < 23U) {
		return (PartEvent){REQUEST, byte & 1U, 0};
	}
	if (f->p.viewer && kind < 27U) {
		return (PartEvent){HOST, f->viewer.now + byte, 0};
	}
	if (f->p.link && kind < 38U) {
		if (kind < 29U) {
			return (PartEvent){LEAVE, 0, 0};
		}
		if (kind < 33U) {
			return (PartEvent){KEY, PART_PICK(random, keys), byte & 1U};
		}
		unsigned pointer = byte << 16 | part_random(random, 512);
		return (PartEvent){POINTER, pointer, part_random(random, 32)};
	}
	if (!f->bus || !f->sel) {
		return (PartEvent){f->bus ? RELEASE : kind < 40U ? TRANSFER : SELECT, byte, 0};
	}
	if (!f->rst) {
		return (PartEvent){RST, 1, 0};
	}
	if (f->fail_read || f->fail_file) {
		return (PartEvent){FAIL, 0, 0};
	}
	if (kind < 42U) {
		return (PartEvent){RELEASE, 0, 0};
	}
	if (!f->a0) {
		if (f->cmd == 0x2a || f->cmd == 0x2b || f->cmd == 0x36 || f->cmd == 0x37) {
			return (PartEvent){A0, 1, 0};
		}
		if (f->cmd == 0x2c && kind < 80U) {
			return (PartEvent){A0, 1, 0};
		}
		return (PartEvent){TRANSFER, PART_PICK(random, commands), 0};
	}
	if (f->cmd == 0x2a || f->cmd == 0x2b) {
		unsigned lo = f->cmd == 0x2a ? 2U : 0U;
		unsigned value = f->n == 3 ? lo + part_random(random, 3) : f->n == 1 ? lo : 0;
		return (PartEvent){TRANSFER, value, 0};
	}
	if ((f->cmd == 0x36 || f->cmd == 0x37) && f->n < 4U) {
		return (PartEvent){TRANSFER, byte, 0};
	}
	if (f->cmd == 0x2c && kind < 88U) {
		return (PartEvent){TRANSFER, byte, 0};
	}
	return (PartEvent){kind < 64U ? TRANSFER : A0, kind < 64U ? byte : 0, 0};
}

/* F01 to F18. PGM outputs give the suffix and the two end pixels. */

#define E(op, a, b) {0, {op, a, b}, 0, ""}
#define S E(SELECT, 0, 0)
#define END E(RELEASE, 0, 0)
#define A_(v) E(A0, v, 0)
#define B_(wait, b, out) {wait, {TRANSFER, b, 0}, 255, out}
#define D(b) B_(0, b, "")
#define C_(b) A_(0), D(b)
#define DATA(b) A_(1), D(b)
#define T_(wait, v, out) {wait, {TICK, 0, 0}, v, out}
#define IDLE(wait, out) T_(wait, -1, out)
#define FIN(out) {0, {FINISH, 0, 0}, 0, out}
#define P_(x, y, shade) {0, {PIXEL, x, y}, shade, ""}
#define STATE(cmd, x, y, made, pending, frames) {0, {CHECK, 0, 0}, (cmd) | (x) << 8 | (y) << 24 | \
	(int64_t)(made) << 40 | (int64_t)(pending) << 41 | (int64_t)(frames) << 42, ""}
#define ON S, C_(0x11), D(0x29)
#define COL(a, b) C_(0x2a), DATA(0), D(a), D(0), D(b)
#define ROW(a, b) C_(0x2b), DATA(0), D(a), D(0), D(b)
#define BOX COL(2, 3), ROW(0, 0), C_(0x2c), A_(1)
#define BLACK "f0 p0 z255"
#define WHITE "f0 p255 z255"
#define START ON, BOX, D(0xc0), B_(0, 0, BLACK)
#define F06 ON, BOX, D(0), B_(0, 0, WHITE), B_(5, 0x40, ""), B_(0, 0, "t1"), B_(5, 0x80, ""), D(0), \
	T_(9, 1, ""), IDLE(1, "f1 p85 z255")
#define LEFT(d) E(KEY, 0xff51, d)
#define MOUSE(x, y, b) E(POINTER, (x) << 16 | (y), b)
#define LEAVE_ E(LEAVE, 0, 0)
#define REQUEST_(changes) E(REQUEST, changes, 0)
#define HOST_(ms) E(HOST, ms, 0)

static const PartStep f01[] = {D(0), S, C_(0x2c), END, D(0), STATE(0x2c, 2, 0, 0, 0, 0)};
static const PartStep f02[] = {S, C_(0x11), A_(1), C_(0x29), E(RST, 0, 0), D(0x11), E(RST, 1, 0), E(FAIL, 80, 0),
	D(0x11), E(FAIL, 43, 0), D(0x29), E(FAIL, 0, 0), STATE(0, 2, 0, 0, 0, 0)};
static const PartStep f03[] = {ON, BOX, D(0xd1), D(0x80), P_(0, 0, 0), P_(1, 0, 85), P_(2, 0, 170), P_(3, 0, 85),
	P_(4, 0, 255), P_(5, 0, 255), STATE(0x2c, 2, 0, 1, 0, 0)};
static const PartStep f04[] = {ON, COL(0x3d, 0x3d), ROW(0x7f, 0x7f), C_(0x2c), A_(1), B_(0, 0xff, "f0 p255 z0"),
	P_(177, 127, 0), P_(176, 127, 255), FIN("")};
static const PartStep f05[] = {ON, BOX, D(0xc0), STATE(0x2c, 3, 0, 0, 0, 0), B_(0, 0, BLACK), A_(0), B_(0, 0x20, "t1")};
static const PartStep f06[] = {F06, B_(20, 0x80, ""), D(0), STATE(0x2c, 2, 0, 1, 0, 2)};
static const PartStep f07[] = {F06, B_(1, 0xc0, ""), FIN("f2 p0 z255")};
#define FULL4 "v712 h512 p0 r0 n512"
#define FULL1 "v178 h128 p0 r0 n128"
#define F08(full, same, changed) START, REQUEST_(0), IDLE(0, full), REQUEST_(1), HOST_(49), IDLE(0, ""), HOST_(50), \
	IDLE(0, same), D(0), B_(0, 0, "t1"), HOST_(100), IDLE(20, "f1 p255 z255 " changed), FIN("")
static const PartStep f08[] = {F08(FULL4, "v712 h512 p0", "v712 h512 p255 r0 n4")};
static const PartStep f08_one[] = {F08(FULL1, "v178 h128 p0", "v178 h128 p255 r0 n1")};
static const PartStep f09[] = {LEFT(1), LEFT(1), MOUSE(711, 511, 10), MOUSE(711, 511, 10), LEAVE_,
	IDLE(0, "k80 x32767 y32767 b4 w2 x32767 y32767 b4 w1 u80 x32767 y32767 b0 w1")};
static const PartStep f10[] = {START, {20, {RST, 0, 0}, 0, "f1 p255 z255"}, E(RST, 1, 0), A_(0), B_(0, 0x11, "t1"), D(0x29), BOX,
	D(0xc0), B_(20, 0, "f2 p0 z255"), A_(0), B_(20, 1, "f3 p255 z255"), B_(0, 0x11, "t1"), D(0x29), BOX, D(0xc0), D(0),
	E(RESET, 0, 0), D(0x11), STATE(0, 2, 0, 0, 0, 4), END, S, C_(0x11)};
static const PartStep f11[] = {ON, BOX, D(0x48), D(0), P_(0, 0, 170), P_(1, 0, 170), C_(0x39), P_(0, 0, 0), P_(1, 0, 0),
	D(0x21), P_(0, 0, 255), P_(1, 0, 255), P_(2, 0, 0), D(0x28), P_(2, 0, 255), D(0x29), P_(2, 0, 0), D(0x10),
	P_(2, 0, 255), D(0x11), D(0x20), D(0x38), P_(2, 0, 255)};
static const PartStep f12[] = {ON, BOX, D(0xc0), D(0), C_(0x36), DATA(0xc0), D(0), D(0), D(0), D(0xff), P_(177, 127, 0),
	C_(0x37), DATA(1), P_(177, 0, 0)};
static const PartStep f13[] = {ON, COL(1, 2), ROW(1, 0), C_(0x2c), DATA(255), D(3), C_(0x99), DATA(255),
	P_(2, 1, 0), P_(0, 1, 255), STATE(0, 1, 1, 1, 0, 0)};
static const PartStep f14[] = {E(FAIL, 0, 1), ON, BOX, D(0), D(0), E(FAIL, 0, 0), B_(5, 0xc0, ""), B_(0, 0, BLACK),
	B_(5, 0x40, ""), B_(0, 0, "t1"), E(FAIL, 0, 1), IDLE(15, ""), STATE(0x2c, 2, 0, 1, 0, 1), E(FAIL, 0, 0)};
#define PAIR LEFT(1), LEFT(0)
#define EIGHT PAIR, PAIR, PAIR, PAIR
#define TWO "k80 u80 "
#define EIGHT_OUT TWO TWO TWO TWO
static const PartStep f15[] = {EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, PAIR, PAIR, PAIR, LEFT(1),
	MOUSE(1, 1, 0), MOUSE(2, 2, 0), LEFT(0), E(WAIT, 0xff51, 1), IDLE(0, EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT
	TWO TWO TWO "k80 u80"), IDLE(0, "k80")};
static const PartStep f16[] = {S, C_(0x2a), DATA(0), D(2), D(0), END, S, D(4), C_(0x2c), STATE(0x2c, 2, 0, 0, 0, 0),
	DATA(1), D(2), STATE(0x2c, 4, 0, 0, 0, 0)};
static const PartStep f17[] = {START, C_(0x2c), DATA(0), REQUEST_(0), IDLE(0, FULL4), A_(0), B_(0, 0x20, "t1"),
	REQUEST_(0), HOST_(50), T_(0, 20, "v712 h512 p255 r0 n512"), FIN("f1 p255 z255")};
static const PartStep f18[] = {LEFT(1), E(RESET, 0, 0), IDLE(0, "k80"), LEAVE_, IDLE(0, "u80")};
static const PartStep mono[] = {ON, BOX, D(0x48), B_(0, 0, "f0 p170 z255"), A_(0), B_(0, 0x39, "t1"),
	B_(20, 0x20, "f1 p0 z255"), B_(0, 0x21, "t1"), B_(20, 0x39, "f2 p255 z0")};
static const PartStep s02_steps[] = {ON, BOX, D(0xc0), REQUEST_(0), IDLE(0, "v712 h512 p255 r0 n512"), B_(0, 0, BLACK), FIN("")};
static const PartStep s03_steps[] = {ON, COL(2, 4), ROW(0, 2), C_(0x2c), DATA(1), D(2), D(3), D(4), D(5), D(6), D(7), D(8), D(9)};
static const PartStep s04_steps[] = {ON, BOX, D(0), B_(0, 0, WHITE), B_(5, 0x40, ""), B_(0, 0, "t1"), B_(5, 0x80, ""),
	D(0), B_(1, 0xc0, ""), IDLE(9, "f1 p85 z255"), FIN("f2 p0 z255")};
static const PartStep s06_steps[] = {START, C_(0x36), A_(1), B_(0, 0xc0, "t1"), D(0), D(0), IDLE(20, "f1 p255 z0"),
	B_(0, 0, "t1"), D(0xff), C_(0x37), DATA(1)};
static const PartStep s06_end[] = {START, C_(0x36), A_(1), B_(0, 0xc0, "t1"), D(0), D(0), D(0), IDLE(20, "f1 p255 z0"), D(0xff)};
static const PartStep mouse[] = {MOUSE(711, 511, 10), MOUSE(711, 511, 10), LEAVE_,
	IDLE(0, "x32767 y32767 b4 w2 x32767 y32767 b4 w1 x32767 y32767 b0 w1")};
static const PartStep release_button[] = {MOUSE(711, 511, 2), LEAVE_,
	IDLE(0, "x32767 y32767 b4 w1 x32767 y32767 b0 w1")};
static const PartStep s08_steps[] = {ON, BOX, D(0), D(0), C_(0x28), C_(0x2c), DATA(0xc0), C_(0x29), P_(0, 0, 0),
	D(0x10), C_(0x2c), DATA(0x80), C_(0x11), P_(0, 0, 85)};

/* A full queue and a key that is down */
static const PartStep s10_steps[] = {EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, PAIR, PAIR, PAIR, E(KEY, 0xff52, 1),
	MOUSE(1, 1, 0), IDLE(0, EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT
	TWO TWO TWO "k82 x46 y64 b0 w1"), E(KEY, 0xff52, 0), IDLE(0, "u82")};
/* A full queue that ends with moves: the next one replaces the last, a key replaces the first */
static const PartStep s12_steps[] = {EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, PAIR, PAIR, PAIR, MOUSE(1, 1, 0), MOUSE(2, 2, 0),
	MOUSE(3, 3, 0), LEFT(1), IDLE(0, EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT EIGHT_OUT
	TWO TWO TWO "x138 y192 b0 w1 k80")};
/* Only the wheel is turned, then it turns again */
static const PartStep s11_steps[] = {MOUSE(0, 0, 8), IDLE(0, "x0 y0 b0 w2"), MOUSE(0, 0, 8), IDLE(0, "x0 y0 b0 w1")};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", OFF, f01), PART_SCRIPT("F02", OFF, f02), PART_SCRIPT("F03", OFF, f03), PART_SCRIPT("F04", PREFIX, f04),
	PART_SCRIPT("F05", SINGLE, f05), PART_SCRIPT("F06", PREFIX, f06), PART_SCRIPT("F07", PREFIX, f07),
	PART_SCRIPT("F08", VIEW, f08), PART_SCRIPT("F08, scale 1", VIEW_ONE, f08_one), PART_SCRIPT("F10", PREFIX, f10),
	PART_SCRIPT("F11", OFF, f11), PART_SCRIPT("F12", OFF, f12), PART_SCRIPT("F13", OFF, f13), PART_SCRIPT("F14", PREFIX, f14),
	PART_SCRIPT("F16", OFF, f16), PART_SCRIPT("F17", VIEW, f17), PART_SCRIPT("S02", VIEW, s02_steps), PART_SCRIPT("S03", OFF, s03_steps),
	PART_SCRIPT("S04", PREFIX, s04_steps), PART_SCRIPT("S06", PREFIX, s06_steps), PART_SCRIPT("S06, four", PREFIX, s06_end), PART_SCRIPT("S08", OFF, s08_steps), PART_SCRIPT("F11, mono", PREFIX, mono),
	PART_APART_SCRIPT("F09", LINK, f09), PART_APART_SCRIPT("F15", LINK, f15), PART_APART_SCRIPT("F18", LINK, f18), PART_APART_SCRIPT("F09, pointer", LINK, mouse),
	PART_SCRIPT("F09, button release", LINK, release_button),
	PART_APART_SCRIPT("S10", LINK, s10_steps), PART_APART_SCRIPT("S11", LINK, s11_steps),
	PART_APART_SCRIPT("S12", LINK, s12_steps)
};

/* S01 to S09 */

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01_in, f->sel && f->cmd == 0x2a && f->n == 3 && f->arg[1] == 2)
AT(s01_out, !f->bus && f->cmd == 0x2a && f->n == 3 && f->arg[1] == 2)
AT(s02, f->p.viewer && f->cmd == 0x2c && f->col.current == 3 && f->ram[0] == 0xc0 && f->shown[0] == 255)
AT(s03, f->col.first == 2 && f->col.last == 4 && f->col.current == 3 && f->row.first == 0 && f->row.last == 2 && f->row.current == 1)
AT(s04, f->pending && f->shown[0] == 85 && f->ram[0] == 0xc0 && f->next == 20)
AT(s05, f->frames == 2 && f->next == 40 && !f->pending && f->last[0] == 85)
AT(s06_three, f->cmd == 0x36 && f->n == 3 && f->next > T && !f->pending)
AT(s06_four, f->cmd == 0x36 && f->n == 4 && f->next > T && !f->pending)
AT(s07_before, f->held[0x50] && f->buttons == 10 && f->count == 3)
AT(s07_after, !f->held[0x50] && !f->buttons && f->count == 5)
AT(s08, f->made && (f->sleep || !f->visible) && f->ram[0] && f->cmd == 0x2c && f->col.current == 3)
AT(s09, last->op == RESET && f->bus && !f->sel)
AT(s10, f->count == CAPACITY && f->held[0x52])
AT(s11, !f->count && f->buttons == 8)
AT(s12, f->count == CAPACITY && f->q[CAPACITY - 1].move && !holds(f))

static const PartMoment moments[] = {
	{"S01, selected", s01_in}, {"S01, released", s01_out}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05},
	{"S06, three", s06_three}, {"S06, four", s06_four}, {"S07, before", s07_before}, {"S07, after", s07_after},
	{"S08", s08}, {"S09", s09}, {"S10", s10}, {"S11", s11}, {"S12", s12}
};

/* What the conditions have to see */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(window, f->col.first > 0)
WHEN(writing, f->command == 0x2c)
WHEN(no_frame, !f->made)
WHEN(no_file, !f->p.file)
WHEN(offered, f->pending && f->next > 20U)
WHEN(no_link, !f->p.link)
WHEN(key_event, f->count && f->q[0].usage)
WHEN(outside, !f->bus)

static const PartBad bad[] = {
	{"C01", "column.current", 0, window},
	{"C01", "row.current", 65535, always},
	{"C02", "count[0]", 5, always},
	{"C02", "count[0]", 3, writing},
	{"C03", "pending", 1, no_frame},
	{"C04", "frames", 1, no_file},
	{"C04", "next_write", 1, no_file},
	{"C05", "next_write", 0, offered},
	{"C06", "count[1]", 72, always},
	{"C06", "buttons", 1, no_link},
	{"C07", "events.move", 1, key_event},
	{"C08", "held", 1, always},
	{"C09", "selected", 1, outside}
};

#define SENT "no harm here. It stays, as the part that takes the input gets only what a viewer can send"
static const PartNeedless needless[] = {
	{"limit x", SENT}, {"limit y", SENT}, {"limit events.usage", SENT}, {"limit events.x", SENT}, {"limit events.y", SENT},
	{"limit events.buttons", SENT}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 5, 10, 20, 50};
	static const char *const each[] = {"count", NULL};
	static const PartStep begin[] = {ON, BOX, D(0xc0), D(0)};
	PartCheck check = {
		.name = "st7586s", .configs = 9, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .restored = restored, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each,
		.needless = needless, .needless_count = PART_COUNT(needless),
		.runs = 9, .steps = 72
	};
	check.state = model->state;
	/* A name after the number of runs takes only that script */
	if (argc > 2) {
		for (size_t i = 0; i < PART_COUNT(scripts); i++) {
			if (!strcmp(argv[2], scripts[i].name)) {
				check.scripts = scripts + i;
				check.script_count = 1;
				break;
			}
		}
	}
	return part_check_main(&check, argc, argv);
}
