/* SPDX-License-Identifier: MIT */
#include "state_check.h"
#include "test_check.h"
#include "screen_input.h"
#ifndef _WIN32
#include <unistd.h>
#endif

/* Use a local viewer to check when the output opens and what it sees. */
static ScreenVnc *test_open(uint16 *, std_bool, uint32, uint32, ScreenInput, void *);
static void test_tick(ScreenVnc *, const ScreenFrame *, const AthrillDeviceTargetOps *, void *);
static void test_close(ScreenInputQueue *, ScreenVnc *);
#define screen_vnc_open test_open
#define screen_vnc_tick test_tick
#define screen_input_close test_close
#include "st7586s.c"
#undef screen_input_close

enum { WIDTH = 5, HEIGHT = 2, PIXELS = WIDTH * HEIGHT };

typedef struct {
	void *panel;
	AthrillDeviceGpioEdge edge;
	void *edge_context;
	std_bool restoring, checking, pins[2], viewer;
	uint64 clock;
	unsigned reads, wakes, outside;
	unsigned events;
	uint8 picture[PIXELS];
	char path[64];
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static uint64 now(void *context)
{
	return target(context)->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return 1000;
}

static sint32 settings(void *context, const char *key, const char **value)
{
	Target *t = target(context);
	if (!strcmp(key, "DEVICE_CONFIG_LCD_FILE") && t->path[0]) {
		*value = t->path;
		return 0;
	}
	if (!strcmp(key, "DEVICE_CONFIG_SCREEN_VNC_PORT") && t->viewer) {
		*value = "5901";
		return 0;
	}
	return -1;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(index == 0);
	if (!strcmp(name, "width")) {
		*value = WIDTH;
	} else if (!strcmp(name, "height")) {
		*value = HEIGHT;
	} else if (!strcmp(name, "column-offset")) {
		*value = 0x101;
	} else {
		return -1;
	}
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)target(context);
	TEST_CHECK(index == 0);
	line->value = !strcmp(name, "reset-gpios");
	return 0;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	Target *t = target(context);
	TEST_CHECK(line.value == 1);
	t->edge = edge;
	t->edge_context = instance;
	return 0;
}

static sint32 read_gpio(void *context, AthrillDeviceGpioLine line, std_bool *level)
{
	Target *t = target(context);
	TEST_CHECK(line.value < 2);
	t->reads++;
	*level = t->pins[line.value];
	return 0;
}

static void wake(void *context)
{
	Target *t = context;
	if (t->checking) {
		TEST_CHECK(t->viewer);	/* the only call after a restore */
		return;
	}
	t->wakes++;
}

static void key(void *context, uint8 usage, std_bool down)
{
	Target *t = target(context);
	TEST_CHECK(usage == 4 && t->events == (down ? 0 : 2));
	t->events++;
}

static void pointer(void *context, sint32 x, sint32 y, uint8 buttons, sint32 wheel)
{
	Target *t = target(context);
	TEST_CHECK(x == 32767 && y == 0 && t->events == (buttons ? 1 : 3));
	TEST_CHECK(buttons ? buttons == 1 && wheel == -1 : wheel == 0);
	t->events++;
}

static sint32 get_input(void *context, const char *name, const AthrillDeviceInputOps **ops, void **instance)
{
	static const AthrillDeviceInputOps provider = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(provider), key, pointer
	};
	TEST_CHECK(!strcmp(name, "athrill,screen-input"));
	*ops = &provider;
	*instance = target(context);
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	(void)data;
	(void)size;
	return strcmp(name, "athrill,screen-input");
}

struct ScreenVnc {
	Target *target;
};

ScreenVnc *test_open(uint16 *port, std_bool wait, uint32 width, uint32 height, ScreenInput input, void *context)
{
	TEST_CHECK(*port == 5901 && !wait && input == screen_input_event && width == WIDTH * 4 && height == HEIGHT * 4);
	ScreenVnc *screen = calloc(1, sizeof(*screen));
	TEST_CHECK(screen);
	screen->target = ((ScreenInputQueue *)context)->instance;
	return screen;
}

void test_tick(ScreenVnc *screen, const ScreenFrame *view, const AthrillDeviceTargetOps *ops, void *context)
{
	TEST_CHECK(!ops && !context && view->pitch == WIDTH && view->depth == 8);
	memcpy(target(screen->target)->picture, view->pixels, PIXELS);
}

void test_close(ScreenInputQueue *input, ScreenVnc *screen)
{
	free(screen);
	screen_input_close(input, NULL);
}

static const AthrillDeviceModelOps *model = &athrill_device_st7586s_model;

static void setup(Target *t, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {.get_property = get_property, .get_u32 = property};
	static const AthrillDeviceNode node = {.path = "/lcd", .ops = &node_ops};
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops), .restoring = restoring,
		.time_now = now, .time_frequency_hz = frequency, .host_value = settings
	};
	static const AthrillDeviceResourceOps resources = {
		.get_gpio = gpio, .watch_gpio = watch, .gpio_read = read_gpio, .request_tick = wake,
		.struct_size = sizeof(resources), .get_input = get_input
	};
	AthrillDeviceCreateArgs create_args = {&ops, t, &node};
	AthrillDeviceConnectArgs connect_args = {&resources, t};
	t->restoring = restore;
	TEST_CHECK(model->create(&create_args, &t->panel) == 0);
	TEST_CHECK(model->connect(t->panel, &connect_args) == 0);
	TEST_CHECK(model->reset(t->panel) == 0);
	if (restore) {
		TEST_CHECK(!((Lcd *)t->panel)->screen);
	}
}

/* Two columns of packed pixels, two rows. The second frame changes RAM
 * before the first one disappears from the screen. */
static const struct {
	uint64 time;
	enum { SELECT, RESET, A0, TRANSFER, TICK } op;
	unsigned value;
} steps[] = {
	{0, RESET, 1}, {0, SELECT, 1}, {0, TRANSFER, 0x11}, {0, TRANSFER, 0x29},
	{1, TRANSFER, 0x2a}, {1, A0, 1}, {1, TRANSFER, 1}, {1, TRANSFER, 1}, {1, TRANSFER, 1}, {1, TRANSFER, 2},
	{2, A0, 0}, {2, TRANSFER, 0x2b}, {2, A0, 1}, {2, TRANSFER, 0}, {2, TRANSFER, 0}, {2, TRANSFER, 0}, {2, TRANSFER, 1},
	{3, A0, 0}, {3, TRANSFER, 0x2c}, {3, A0, 1}, {3, TRANSFER, 0xc0}, {3, TRANSFER, 0x40},
	{3, TRANSFER, 0x80}, {3, TRANSFER, 0}, {4, TRANSFER, 0}, {4, TRANSFER, 0x80}, {4, TICK, 0},
	{5, TRANSFER, 0x40}, {5, TRANSFER, 0xc0}, {6, TICK, 17}, {22, TICK, 1}, {23, TICK, 0},
	{24, A0, 0}, {24, TRANSFER, 0x21}, {25, TRANSFER, 0x39}, {26, TRANSFER, 0x36}, {26, A0, 1},
	{26, TRANSFER, 0xc0}, {27, A0, 0}, {27, TRANSFER, 0x37}, {27, A0, 1}, {27, TRANSFER, 1},
	{43, TICK, 0}, {44, A0, 0}, {44, TRANSFER, 0x10}, {45, TRANSFER, 0x28}, {46, TRANSFER, 0x38},
	{47, TRANSFER, 0x20}, {63, TICK, 0}, {64, TRANSFER, 0x11}, {65, TRANSFER, 0x29}, {83, TICK, 0},
	{84, RESET, 0}, {84, TRANSFER, 0x11}, {85, RESET, 1}, {85, SELECT, 0}, {103, TICK, 0}
};

static void step(Target *t, size_t index)
{
	t->clock = steps[index].time;
	unsigned value = steps[index].value;
	switch (steps[index].op) {
	case SELECT:
		model->spi->set_chip_select(t->panel, (std_bool)value);
		break;
	case RESET:
		t->pins[1] = (std_bool)value;
		t->edge(t->edge_context, t->pins[1]);
		break;
	case A0:
		t->pins[0] = (std_bool)value;
		break;
	case TRANSFER:
		TEST_CHECK(model->spi->exchange_byte(t->panel, (uint8)value) == 0xff);
		break;
	case TICK: {
		AthrillDeviceTickResult tick;
		TEST_CHECK(model->tick(t->panel, t->clock, &tick) == 0);
		TEST_CHECK(tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		TEST_CHECK(tick.next_event_interval == (value ? value : ATHRILL_DEVICE_NO_EVENT));
		break;
	}
	}
}

static void compare(const Target *a, const Target *b)
{
	const Lcd *x = a->panel, *y = b->panel;
	TEST_CHECK(a->reads == b->reads && a->wakes == b->wakes);
	TEST_CHECK(!memcmp(x->ram, y->ram, x->columns * x->height));
	TEST_CHECK(!memcmp(x->pixels, y->pixels, PIXELS) && y->view.pixels == y->pixels);
	TEST_CHECK(x->command == y->command && x->count == y->count);
	TEST_CHECK(!memcmp(x->parameters, y->parameters, sizeof(x->parameters)));
	TEST_CHECK(x->column.first == y->column.first && x->column.last == y->column.last);
	TEST_CHECK(x->row.first == y->row.first && x->row.last == y->row.last);
	TEST_CHECK(x->column.current == y->column.current && x->row.current == y->row.current);
	TEST_CHECK(x->selected == y->selected && x->asleep == y->asleep && x->visible == y->visible);
	TEST_CHECK(x->mono == y->mono && x->inverted == y->inverted && x->has_frame == y->has_frame);
	TEST_CHECK(x->pending == y->pending && x->next_write == y->next_write && x->frames == y->frames);
	if (x->frames) {
		TEST_CHECK(!memcmp(x->previous, y->previous, PIXELS));
	}
}

/* The names differ in themselves: mkstemp() of test_check.h may give the name of a removed file again. */
static void output(Target *t, const char *name)
{
	strcpy(t->path, name);
	int fd = mkstemp(t->path);
	TEST_CHECK(fd >= 0);
	TEST_CHECK(close(fd) == 0 && remove(t->path) == 0);
	strcat(t->path, ".pgm");
}

static void check_file(const Target *t)
{
	const Lcd *lcd = t->panel;
	FILE *file = fopen(t->path, "rb");
	TEST_CHECK(file);
	uint8 bytes[PIXELS];
	char header[32];
	TEST_CHECK(fread(header, 1, 11, file) == 11 && !memcmp(header, "P5\n5 2\n255\n", 11));
	TEST_CHECK(fread(bytes, 1, PIXELS, file) == PIXELS && !memcmp(bytes, lcd->previous, PIXELS));
	TEST_CHECK(fgetc(file) == EOF && fclose(file) == 0);
}

static void outside(void *context, const char *kind, const char *need)
{
	Target *t = context;
	TEST_CHECK(!strcmp(kind, "VNC screen") && !strcmp(need, "DEVICE_CONFIG_SCREEN_VNC_PORT"));
	t->outside++;
}

static void viewer(void)
{
	Target a = {0}, b = {.viewer = TRUE};
	setup(&a, FALSE);
	for (size_t i = 0; i < 26; i++) {
		step(&a, i);
	}
	ScreenInputQueue *input = &((Lcd *)a.panel)->input;
	screen_input_event(input, &(ScreenEvent){.key = TRUE, .keysym = 'a', .down = TRUE});
	screen_input_event(input, &(ScreenEvent){.x = 19, .buttons = 17});
	setup(&b, TRUE);
	a.checking = b.checking = TRUE;
	state_check(model->state, a.panel, b.panel);
	a.checking = b.checking = b.restoring = FALSE;
	Lcd *lcd = b.panel;
	TEST_CHECK(lcd->screen && lcd->ram[0] == 0 && lcd->ram[1] == 0x80);
	TEST_CHECK(lcd->input.count == 2 && !b.events && lcd->input.held[4] && lcd->input.buttons == 17);
	AthrillStateIo io = {.mode = ATHRILL_STATE_ASK, .context = &b, .outside = outside};
	model->state->ask(b.panel, &io);
	TEST_CHECK(b.outside == 1);
	AthrillDeviceTickResult tick;
	TEST_CHECK(model->tick(b.panel, 4, &tick) == 0 && tick.contract == ATHRILL_DEVICE_TICK_EVERY);
	/* The first tick released the key and the button. The wheel of buttons = 17 did not turn again. */
	TEST_CHECK(b.events == 4 && !lcd->input.count && !lcd->input.held[4] && !lcd->input.buttons);
	TEST_CHECK(model->tick(b.panel, 5, &tick) == 0 && b.events == 4);
	static const uint8 first[PIXELS] = {0, 255, 255, 170, 255, 85, 255, 255, 255, 255};
	TEST_CHECK(!memcmp(b.picture, first, PIXELS));
	model->destroy(a.panel);
	model->destroy(b.panel);
}

int main(void)
{
	viewer();
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		output(&a, "lcd-saved-XXXXXX");
		output(&b, "lcd-restored-XXXXXX");
		setup(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, i);
		}
		setup(&b, TRUE);
		b.clock = a.clock;
		b.reads = a.reads;
		b.wakes = a.wakes;
		memcpy(b.pins, a.pins, sizeof(a.pins));
		a.checking = b.checking = TRUE;
		state_check(model->state, a.panel, b.panel);
		a.checking = b.checking = b.restoring = FALSE;
		TEST_CHECK(!fopen(b.path, "rb"));
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			unsigned frames = ((Lcd *)a.panel)->frames;
			step(&a, i);
			step(&b, i);
			compare(&a, &b);
			if (((Lcd *)a.panel)->frames != frames) {
				check_file(&a);
				check_file(&b);
			}
		}
		model->destroy(a.panel);
		model->destroy(b.panel);
		TEST_CHECK(remove(a.path) == 0);
		(void)remove(b.path);
	}
	return 0;
}
