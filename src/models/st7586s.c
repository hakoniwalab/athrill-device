/* ST7586S four-wire serial display. Pixel packing and commands per stage b2.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"
#include "screen_input.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
	uint16 first, last, current;
} Range;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceGpioLine command_line, reset_line;
	AthrillClockRate rate;
	unsigned width, height, columns, offset;
	/* The panel is a view of the packed display RAM. */
	uint8 *ram, *pixels, *previous;
	uint8 command, parameters[256][4], count;
	Range column, row;
	std_bool selected, asleep, visible, inverted, mono, pending, has_frame;
	char *path;
	unsigned frames;
	uint64 next_write;
	ScreenVnc *screen;
	ScreenInputQueue input;
	ScreenFrame view;
	std_bool restoring;
	uint16 port;
	std_bool wait;
} Lcd;

static void render(Lcd *lcd)
{
	uint8 scan = lcd->parameters[0x36][0];
	unsigned start = lcd->parameters[0x37][0];
	for (unsigned y = 0; y < lcd->height; y++) {
		unsigned row = (scan & 0x80) ? lcd->height - 1 - y : y;
		row = (row + start) % lcd->height;
		for (unsigned x = 0; x < lcd->width; x++) {
			unsigned column = (scan & 0x40) ? lcd->width - 1 - x : x;
			uint8 packed = lcd->ram[row * lcd->columns + column / 3];
			unsigned shade = (packed >> (6 - 3 * (column % 3))) & 3;
			if (lcd->mono) {
				shade = shade ? 3 : 0;
			}
			if (lcd->inverted) {
				shade = 3 - shade;
			}
			lcd->pixels[y * lcd->width + x] = lcd->asleep || !lcd->visible ? 255 : 255 - 85 * shade;
		}
	}
}

static void write_frame(Lcd *lcd, uint64 now)
{
	lcd->pending = FALSE;
	if (!lcd->path) {
		return;
	}
	size_t size = lcd->width * lcd->height;
	if (lcd->frames && !memcmp(lcd->pixels, lcd->previous, size)) {
		return;
	}
	const char *path = lcd->path;
	size_t length = strlen(path);
	char *numbered = NULL;
	if (length < 4 || strcmp(path + length - 4, ".pgm")) {
		numbered = malloc(length + 24);
		if (!numbered) {
			return;
		}
		snprintf(numbered, length + 24, "%s-%06u.pgm", path, lcd->frames);
		path = numbered;
	}
	FILE *file = fopen(path, "wb");
	std_bool success = FALSE;
	if (file) {
		success = fprintf(file, "P5\n%u %u\n255\n", lcd->width, lcd->height) > 0 &&
			fwrite(lcd->pixels, 1, size, file) == size;
		if (fclose(file) != 0) {
			success = FALSE;
		}
	}
	if (success) {
		memcpy(lcd->previous, lcd->pixels, size);
		lcd->frames++;
		lcd->next_write = now + athrill_clock_at_units_up(lcd->rate, 20, ATHRILL_MSEC_PER_SECOND);
	} else {
		fprintf(stderr, "ST7586S: cannot write %s\n", path);
	}
	free(numbered);
}

static void frame(Lcd *lcd)
{
	lcd->has_frame = TRUE;
	render(lcd);
	if (!lcd->path) {
		return;
	}
	uint64 now = lcd->target_ops->time_now(lcd->target);
	if (now >= lcd->next_write) {
		write_frame(lcd, now);
	} else if (!lcd->pending) {
		lcd->pending = TRUE;
		if (lcd->resources->request_tick) {
			lcd->resources->request_tick(lcd->context);
		}
	}
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Lcd *lcd = instance;
	if (lcd->pending && now >= lcd->next_write) {
		write_frame(lcd, now);
	}
	/* Viewer requests never set a deadline or change the PGM write schedule. */
	screen_input_tick(&lcd->input);	/* without a screen: what a restore left */
	if (lcd->screen) {
		screen_vnc_tick(lcd->screen, &lcd->view, NULL, NULL);
	}
	result->contract = lcd->screen ? ATHRILL_DEVICE_TICK_EVERY : ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = lcd->pending ? lcd->next_write - now : ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static void reset_panel(Lcd *lcd)
{
	lcd->command = lcd->count = 0;
	lcd->asleep = TRUE;
	lcd->visible = lcd->inverted = lcd->mono = FALSE;
	lcd->column = (Range){ lcd->offset, lcd->offset + lcd->columns - 1, lcd->offset };
	lcd->row = (Range){ 0, lcd->height - 1, 0 };
	memset(lcd->parameters, 0, sizeof(lcd->parameters));
	memset(lcd->ram, 0, lcd->columns * lcd->height);
	memset(lcd->pixels, 255, lcd->width * lcd->height);
}

static void reset_edge(void *instance, std_bool high)
{
	Lcd *lcd = instance;
	if (!high) {
		reset_panel(lcd);
		if (lcd->has_frame) {
			frame(lcd);
		}
	}
}

static void command(Lcd *lcd, uint8 code)
{
	lcd->command = code;
	lcd->count = 0;
	switch (code) {
	case 0x01:
		reset_panel(lcd);
		break;
	case 0x10:
	case 0x11:
		lcd->asleep = code == 0x10;
		break;
	case 0x20:
	case 0x21:
		lcd->inverted = code == 0x21;
		break;
	case 0x28:
	case 0x29:
		lcd->visible = code == 0x29;
		break;
	case 0x2c:
		lcd->column.current = lcd->column.first;
		lcd->row.current = lcd->row.first;
		return;
	case 0x38:
	case 0x39:
		lcd->mono = code == 0x39;
		break;
	default:
		return;
	}
	if (lcd->has_frame) {
		frame(lcd);
	}
}

static std_bool advance(Range *range)
{
	if (range->current < range->last) {
		range->current++;
		return FALSE;
	}
	range->current = range->first;
	return TRUE;
}

static void pixel_data(Lcd *lcd, uint8 data)
{
	unsigned column = lcd->column.current - lcd->offset;
	unsigned row = lcd->row.current;
	if (column < lcd->columns && row < lcd->height) {
		lcd->ram[row * lcd->columns + column] = data;
	}
	if (advance(&lcd->column) && advance(&lcd->row)) {
		frame(lcd);
	}
}

static void parameter(Lcd *lcd, uint8 data)
{
	uint8 *bytes = lcd->parameters[lcd->command];
	if (lcd->count == 4) {
		return;
	}
	bytes[lcd->count++] = data;
	if (lcd->command == 0x2a || lcd->command == 0x2b) {
		if (lcd->count == 4) {
			Range *range = lcd->command == 0x2a ? &lcd->column : &lcd->row;
			range->first = (bytes[0] << 8) | bytes[1];
			range->last = (bytes[2] << 8) | bytes[3];
			range->current = range->first;
		}
	} else if (lcd->command == 0x36 || lcd->command == 0x37) {
		if (lcd->has_frame) {
			frame(lcd);
		}
	}
}

static void select_chip(void *instance, std_bool asserted)
{
	Lcd *lcd = instance;
	lcd->selected = asserted;
}

static uint8 exchange(void *instance, uint8 data)
{
	Lcd *lcd = instance;
	std_bool high, reset;
	if (!lcd->selected || lcd->resources->gpio_read(lcd->context, lcd->reset_line, &reset) != 0 ||
	    !reset || lcd->resources->gpio_read(lcd->context, lcd->command_line, &high) != 0) {
		return 0xff;
	}
	if (!high) {
		command(lcd, data);
	} else if (lcd->command == 0x2c) {
		pixel_data(lcd, data);
	} else {
		parameter(lcd, data);
	}
	return 0xff;
}

static const AthrillDeviceSpiPeripheralOps peripheral = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(peripheral), select_chip, exchange
};

static sint32 open_screen(Lcd *lcd)
{
	if (!lcd->port) {
		return 0;
	}
	lcd->screen = screen_vnc_open(&lcd->port, lcd->wait, lcd->width * lcd->view.scale,
		lcd->height * lcd->view.scale, lcd->input.ops ? screen_input_event : NULL, &lcd->input);
	return lcd->screen ? 0 : -1;
}

static sint32 connect_screen(Lcd *lcd, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceNode *node = lcd->node;
	const AthrillDeviceTargetOps *ops = lcd->target_ops;
	void *target = lcd->target;
	const char *key = "DEVICE_CONFIG_SCREEN_SCALE";
	const char *text = NULL;
	uint32 scale = 4;

	if (ops->host_value && ops->host_value(target, key, &text) == 0) {
		char *end;
		unsigned long value = strtoul(text ? text : "", &end, 10);
		if (!text || *text < '0' || *text > '9' || *end || value < 1 || value > 8) {
			fprintf(stderr, "%s: %s must be an integer from 1 to 8\n", node->path, key);
			return -1;
		}
		scale = (uint32)value;
	}
	lcd->view = (ScreenFrame){
		.width = lcd->width, .height = lcd->height, .pitch = lcd->width,
		.depth = 8, .pixels = lcd->pixels, .scale = scale
	};
	uint32 width = lcd->width * scale;
	uint32 height = lcd->height * scale;
	if (screen_input_connect(&lcd->input, node, args, width, height) != 0 ||
	    screen_vnc_port(ops, target, node->path, &lcd->port, &lcd->wait) != 0) {
		return -1;
	}
	return lcd->restoring ? 0 : open_screen(lcd);
}

#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
sint32 st7586s_test_open_screen(void *instance, NetSocket socket)
{
	Lcd *lcd = instance;
	if (lcd->screen) {
		return -1;
	}
	lcd->screen = screen_vnc_test_open(socket, lcd->width * lcd->view.scale, lcd->height * lcd->view.scale,
		lcd->input.ops ? screen_input_event : NULL, &lcd->input);
	return lcd->screen ? 0 : -1;
}
#endif

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Lcd *lcd = instance;
	lcd->resources = args->resources;
	lcd->context = args->context;
	const AthrillDeviceResourceOps *r = args->resources;
	if (r->get_gpio(args->context, "a0-gpios", 0, &lcd->command_line) != 0 ||
	    r->get_gpio(args->context, "reset-gpios", 0, &lcd->reset_line) != 0) {
		return -1;
	}
	if (r->watch_gpio(args->context, lcd->reset_line, reset_edge, lcd) != 0) {
		return -1;
	}
	return connect_screen(lcd, args);
}

static sint32 reset(void *instance)
{
	Lcd *lcd = instance;
	lcd->selected = lcd->pending = lcd->has_frame = FALSE;
	lcd->next_write = 0;
	reset_panel(lcd);
	return 0;
}

void st7586s_finish(void *instance)
{
	Lcd *lcd = instance;
	if (!lcd->restoring && lcd->path && lcd->pixels && lcd->ram) {
		render(lcd);
		write_frame(lcd, lcd->target_ops->time_now(lcd->target));
	}
}

static void destroy(void *instance)
{
	Lcd *lcd = instance;
	screen_input_close(&lcd->input, lcd->screen);
	st7586s_finish(lcd);
	free(lcd->path);
	free(lcd->ram);
	free(lcd->pixels);
	free(lcd->previous);
	free(lcd);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Lcd *lcd = calloc(1, sizeof(*lcd));
	if (!lcd) {
		return -1;
	}
	lcd->node = args->node;
	lcd->target_ops = args->target_ops;
	lcd->target = args->target;
	const AthrillDeviceTargetOps *ops = lcd->target_ops;
	lcd->restoring = ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) &&
		ops->restoring != NULL && ops->restoring(lcd->target);
	lcd->rate.hz = args->target_ops->time_frequency_hz(args->target);
	const AthrillDeviceNode *node = args->node;
	if (!lcd->rate.hz || !node->ops->get_u32 ||
	    node->ops->get_u32(node->context, "width", 0, &lcd->width) != 0 ||
	    node->ops->get_u32(node->context, "height", 0, &lcd->height) != 0 ||
	    !lcd->width || !lcd->height || lcd->width > 4096 || lcd->height > 4096) {
		free(lcd);
		return -1;
	}
	lcd->columns = (lcd->width + 2) / 3;
	if (node->ops->get_u32(node->context, "column-offset", 0, &lcd->offset) != 0) {
		lcd->offset = 0;
	}
	if (lcd->offset > 65536 - lcd->columns) {
		free(lcd);
		return -1;
	}
	if (screen_input_init(&lcd->input) != 0) {
		free(lcd);
		return -1;
	}
	lcd->ram = calloc(lcd->columns, lcd->height);
	lcd->pixels = malloc(lcd->width * lcd->height);
	const char *path = NULL;
	if (args->target_ops->host_value &&
	    args->target_ops->host_value(args->target, "DEVICE_CONFIG_LCD_FILE", &path) == 0 &&
	    path && *path) {
		lcd->previous = malloc(lcd->width * lcd->height);
		lcd->path = malloc(strlen(path) + 1);
		if (!lcd->path || !lcd->previous) {
			free(lcd->path);
			lcd->path = NULL;
			destroy(lcd);
			return -1;
		}
		strcpy(lcd->path, path);
	} else if (lcd->restoring) {
		/* The new run may have no output file. Keep the last image either way. */
		lcd->previous = malloc(lcd->width * lcd->height);
		if (!lcd->previous) {
			destroy(lcd);
			return -1;
		}
	}
	if (!lcd->ram || !lcd->pixels) {
		destroy(lcd);
		return -1;
	}
	reset_panel(lcd);
	*instance = lcd;
	return 0;
}

static void lcd_ask(void *instance, const AthrillStateIo *io)
{
	Lcd *lcd = instance;
	if (lcd->screen) {
		io->outside(io->context, "VNC screen", "DEVICE_CONFIG_SCREEN_VNC_PORT");
	}
}

static void lcd_fields(void *instance, const AthrillStateIo *io)
{
	Lcd *lcd = instance;
	size_t size = lcd->width * lcd->height;

	io->bytes(io->context, "ram", lcd->ram, lcd->columns * lcd->height);
	/* A partial frame has already changed RAM. */
	io->bytes(io->context, "pixels", lcd->pixels, size);
	ATHRILL_STATE_U8(io, lcd, command, UINT8_MAX);
	ATHRILL_STATE_BYTES(io, lcd, parameters);
	ATHRILL_STATE_U8(io, lcd, count, 4);
	ATHRILL_STATE_U16(io, lcd, column.first, UINT16_MAX);
	ATHRILL_STATE_U16(io, lcd, column.last, UINT16_MAX);
	ATHRILL_STATE_U16(io, lcd, column.current, UINT16_MAX);
	ATHRILL_STATE_U16(io, lcd, row.first, UINT16_MAX);
	ATHRILL_STATE_U16(io, lcd, row.last, UINT16_MAX);
	ATHRILL_STATE_U16(io, lcd, row.current, UINT16_MAX);
	ATHRILL_STATE_BOOL(io, lcd, selected);
	ATHRILL_STATE_BOOL(io, lcd, asleep);
	ATHRILL_STATE_BOOL(io, lcd, visible);
	ATHRILL_STATE_BOOL(io, lcd, inverted);
	ATHRILL_STATE_BOOL(io, lcd, mono);
	ATHRILL_STATE_BOOL(io, lcd, pending);
	ATHRILL_STATE_BOOL(io, lcd, has_frame);
	ATHRILL_STATE_U64(io, lcd, next_write);
	uint32 frames = ATHRILL_STATE_U32(io, lcd, frames, UINT32_MAX);
	if (frames) {
		io->bytes(io->context, "previous", lcd->previous, size);
	}
	screen_input_state(&lcd->input, io);
}

static void lcd_loaded(void *instance)
{
	Lcd *lcd = instance;
	screen_input_loaded(&lcd->input);
	lcd->restoring = FALSE;
	(void)open_screen(lcd);
	if (lcd->screen && lcd->resources->request_tick) {
		lcd->resources->request_tick(lcd->context);	/* the saved run may have had no screen to look at */
	}
}

static const AthrillDeviceStateOps lcd_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "sitronix,st7586s", 1, lcd_ask, lcd_fields, lcd_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_st7586s_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "st7586s",
	.model_version = "1",
	.create = create,
	.destroy = destroy,
	.spi = &peripheral,
	.connect = connect,
	.reset = reset,
	.tick = tick,
	.state = &lcd_state
};
