/*
 * RFB 3.8 (RFC 6143 sections 7.5.4 and 7.5.5), X11 keysyms and
 * HID Usage Tables pages 1, 7 and 9.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "screen_input.h"
#include "net.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

sint32 screen_input_init(ScreenInputQueue *input)
{
	atomic_init(&input->pending, 0);
	atomic_init(&input->ends, 0);
	return pthread_mutex_init(&input->mutex, NULL);
}

sint32 screen_input_connect(ScreenInputQueue *input, const AthrillDeviceNode *node,
	const AthrillDeviceConnectArgs *args, uint32 width, uint32 height)
{
	const char *name = "athrill,screen-input";
	const AthrillDeviceResourceOps *resources = args->resources;
	const void *property;
	uint32 size;

	if (node->ops->get_property == NULL ||
	    node->ops->get_property(node->context, name, &property, &size) != 0) {
		return 0;
	}
	if (resources->struct_size < offsetof(AthrillDeviceResourceOps, get_input) + sizeof(resources->get_input) ||
	    resources->get_input == NULL ||
	    resources->get_input(args->context, name, &input->ops, &input->instance) != 0) {
		fprintf(stderr, "%s: %s needs an input provider\n", node->path, name);
		return -1;
	}
	input->width = width;
	input->height = height;
	return 0;
}

void screen_input_close(ScreenInputQueue *input, ScreenVnc *screen)
{
	atomic_store(&input->ends, 1);
	screen_vnc_close(screen);
	pthread_mutex_destroy(&input->mutex);
}

static uint8 usage(uint32 keysym)
{
	static const uint8 latin1[256] = {
		[' '] = 0x2C,
		['1'] = 0x1E, ['!'] = 0x1E, ['2'] = 0x1F, ['@'] = 0x1F,
		['3'] = 0x20, ['#'] = 0x20, ['4'] = 0x21, ['$'] = 0x21,
		['5'] = 0x22, ['%'] = 0x22, ['6'] = 0x23, ['^'] = 0x23,
		['7'] = 0x24, ['&'] = 0x24, ['8'] = 0x25, ['*'] = 0x25,
		['9'] = 0x26, ['('] = 0x26, ['0'] = 0x27, [')'] = 0x27,
		['-'] = 0x2D, ['_'] = 0x2D, ['='] = 0x2E, ['+'] = 0x2E,
		['['] = 0x2F, ['{'] = 0x2F, [']'] = 0x30, ['}'] = 0x30,
		['\\'] = 0x31, ['|'] = 0x31, [';'] = 0x33, [':'] = 0x33,
		['\''] = 0x34, ['"'] = 0x34, ['`'] = 0x35, ['~'] = 0x35,
		[','] = 0x36, ['<'] = 0x36, ['.'] = 0x37, ['>'] = 0x37,
		['/'] = 0x38, ['?'] = 0x38,
		['a'] = 4, ['b'] = 5, ['c'] = 6, ['d'] = 7, ['e'] = 8, ['f'] = 9,
		['g'] = 10, ['h'] = 11, ['i'] = 12, ['j'] = 13, ['k'] = 14, ['l'] = 15,
		['m'] = 16, ['n'] = 17, ['o'] = 18, ['p'] = 19, ['q'] = 20, ['r'] = 21,
		['s'] = 22, ['t'] = 23, ['u'] = 24, ['v'] = 25, ['w'] = 26, ['x'] = 27,
		['y'] = 28, ['z'] = 29
	};
	static const uint8 special[256] = {
		[0x08] = 0x2A, [0x09] = 0x2B, [0x0D] = 0x28, [0x1B] = 0x29,
		[0x13] = 0x48, [0x14] = 0x47, [0x15] = 0x46, [0x61] = 0x46,
		[0x50] = 0x4A, [0x51] = 0x50, [0x52] = 0x52, [0x53] = 0x4F,
		[0x54] = 0x51, [0x55] = 0x4B, [0x56] = 0x4E, [0x57] = 0x4D,
		[0x63] = 0x49, [0x67] = 0x65, [0x6B] = 0x48, [0xFF] = 0x4C,
		/* Keypad, including the navigation symbols with Num Lock off. */
		[0x7F] = 0x53, [0x80] = 0x2C, [0x89] = 0x2B, [0x8D] = 0x58,
		[0x91] = 0x3A, [0x92] = 0x3B, [0x93] = 0x3C, [0x94] = 0x3D,
		[0x95] = 0x5F, [0x96] = 0x5C, [0x97] = 0x60, [0x98] = 0x5E,
		[0x99] = 0x5A, [0x9A] = 0x61, [0x9B] = 0x5B, [0x9C] = 0x59,
		[0x9D] = 0x5D, [0x9E] = 0x62, [0x9F] = 0x63,
		[0xAA] = 0x55, [0xAB] = 0x57, [0xAD] = 0x56, [0xAE] = 0x63,
		[0xAF] = 0x54, [0xB0] = 0x62, [0xB1] = 0x59, [0xB2] = 0x5A,
		[0xB3] = 0x5B, [0xB4] = 0x5C, [0xB5] = 0x5D, [0xB6] = 0x5E,
		[0xB7] = 0x5F, [0xB8] = 0x60, [0xB9] = 0x61, [0xBD] = 0x67,
		/* F1 through F24 */
		[0xBE] = 0x3A, 0x3B, 0x3C, 0x3D, 0x3E, 0x3F, 0x40, 0x41, 0x42, 0x43, 0x44, 0x45,
		[0xCA] = 0x68, 0x69, 0x6A, 0x6B, 0x6C, 0x6D, 0x6E, 0x6F, 0x70, 0x71, 0x72, 0x73,
		[0xE1] = 0xE1, [0xE2] = 0xE5, [0xE3] = 0xE0, [0xE4] = 0xE4,
		[0xE5] = 0x39, [0xE6] = 0x39, [0xE7] = 0xE3, [0xE8] = 0xE7,
		[0xE9] = 0xE2, [0xEA] = 0xE6, [0xEB] = 0xE3, [0xEC] = 0xE7
	};

	if ((keysym >= 'A') && (keysym <= 'Z')) {
		keysym += 'a' - 'A';
	}
	if (keysym < sizeof(latin1)) {
		return latin1[keysym];
	}
	if (keysym == 0xFE20U) {	/* ISO_Left_Tab */
		return 0x2BU;
	}
	return (keysym >> 8) == 0xFFU ? special[keysym & 0xFFU] : 0U;
}

static std_bool merge_move(ScreenInputQueue *input, const ScreenInputEvent *event)
{
	ScreenInputEvent *last = &input->events[input->count - 1U];
	uint32 i;

	if (last->move && event->move) {
		*last = *event;
		return TRUE;
	}
	for (i = 0U; i < input->count; i++) {
		if (input->events[i].move) {
			memmove(&input->events[i], &input->events[i + 1U],
				(input->count - i - 1U) * sizeof(*last));
			*last = *event;
			return TRUE;
		}
	}
	return FALSE;
}

/* What the viewer holds changes together with the queue, so that a snapshot has both or neither. */
static void hold(ScreenInputQueue *input, const ScreenInputEvent *event, uint32 buttons)
{
	if (event->usage != 0U) {
		input->held[event->usage] = event->down;
	} else {
		input->buttons = buttons;
		input->x = event->x;
		input->y = event->y;
	}
}

static void enqueue(ScreenInputQueue *input, const ScreenInputEvent *event, uint32 buttons)
{
	pthread_mutex_lock(&input->mutex);
	while (input->count >= SCREEN_INPUT_EVENTS) {
		if (merge_move(input, event) || atomic_load(&input->ends)) {
			hold(input, event, buttons);
			pthread_mutex_unlock(&input->mutex);
			return;
		}
		/* Only transitions remain. Let the CPU take them before reading on. */
		pthread_mutex_unlock(&input->mutex);
		net_sleep_us(200U);
		pthread_mutex_lock(&input->mutex);
	}
	input->events[input->count++] = *event;
	hold(input, event, buttons);
	atomic_store(&input->pending, 1);
	pthread_mutex_unlock(&input->mutex);
}

static void key(ScreenInputQueue *input, uint8 code, std_bool down)
{
	ScreenInputEvent event = { .usage = code, .down = down };

	if ((code != 0U) && (input->held[code] != down)) {
		enqueue(input, &event, 0U);
	}
}

static uint16 coordinate(uint32 pixel, uint32 size)
{
	if (size <= 1U) {
		return 0U;
	}
	return pixel >= size - 1U ? 32767U : (uint16)(pixel * 32767U / (size - 1U));
}

static void pointer(ScreenInputQueue *input, uint32 buttons, uint16 x, uint16 y)
{
	uint32 pressed = buttons & ~input->buttons;
	ScreenInputEvent event = {
		.x = x, .y = y,
		.buttons = (uint8)((buttons & 1U) | ((buttons & 2U) << 1) | ((buttons & 4U) >> 1)),
		.wheel = (sint32)((pressed >> 3) & 1U) - (sint32)((pressed >> 4) & 1U)
	};

	event.move = (event.wheel == 0) && (((buttons ^ input->buttons) & 7U) == 0U);
	enqueue(input, &event, buttons);
}

static void release(ScreenInputQueue *input)
{
	uint32 i;

	for (i = 0U; i < sizeof(input->held) / sizeof(input->held[0]); i++) {
		if (input->held[i]) {
			key(input, (uint8)i, FALSE);
		}
	}
	if ((input->buttons & 7U) != 0U) {
		pointer(input, 0U, input->x, input->y);
	}
	pthread_mutex_lock(&input->mutex);
	input->buttons = 0U;	/* a wheel's bit may be left */
	pthread_mutex_unlock(&input->mutex);
}

/*
 * The viewer of the saved run is gone, as after a disconnection. The first tick or a new viewer tells the program,
 * whichever comes first. The queue has room for it, as nothing was added since the restore.
 */
static void release_restored(ScreenInputQueue *input)
{
	uint32 i;

	if (!input->restored) {
		return;
	}
	input->restored = FALSE;
	for (i = 0U; i < SCREEN_INPUT_USAGES; i++) {
		if (input->held[i]) {
			input->held[i] = FALSE;
			input->events[input->count++] = (ScreenInputEvent){ .usage = (uint8)i };
		}
	}
	if ((input->buttons & 7U) != 0U) {
		input->events[input->count++] = (ScreenInputEvent){ .x = input->x, .y = input->y };
	}
	input->buttons = 0U;
}

void screen_input_event(void *context, const ScreenEvent *event)
{
	ScreenInputQueue *input = context;

	pthread_mutex_lock(&input->mutex);
	release_restored(input);
	pthread_mutex_unlock(&input->mutex);
	if (event == NULL) {
		release(input);
	} else if (event->key) {
		key(input, usage(event->keysym), event->down);
	} else {
		pointer(input, event->buttons, coordinate(event->x, input->width),
			coordinate(event->y, input->height));
	}
}

void screen_input_tick(ScreenInputQueue *input)
{
	ScreenInputEvent events[SCREEN_INPUT_ROOM];
	uint32 count;
	uint32 i;

	if (!atomic_load(&input->pending)) {
		return;
	}
	pthread_mutex_lock(&input->mutex);
	release_restored(input);
	count = input->count;
	memcpy(events, input->events, count * sizeof(*events));
	input->count = 0U;
	atomic_store(&input->pending, 0);
	pthread_mutex_unlock(&input->mutex);

	for (i = 0U; i < count; i++) {
		const ScreenInputEvent *event = &events[i];

		if (event->usage != 0U) {
			input->ops->key(input->instance, event->usage, event->down);
		} else {
			input->ops->pointer(input->instance, event->x, event->y, event->buttons, event->wheel);
		}
	}
}

void screen_input_state(ScreenInputQueue *input, const AthrillStateIo *io)
{
	/* The viewer can still enqueue while the machine is stopped. */
	std_bool live = io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE;
	if (live) {
		pthread_mutex_lock(&input->mutex);
	}
	uint32 count = ATHRILL_STATE_U32(io, input, count, SCREEN_INPUT_ROOM);
	for (uint32 i = 0; i < count; i++) {
		ATHRILL_STATE_U8(io, input, events[i].usage, 0xe7);
		ATHRILL_STATE_BOOL(io, input, events[i].down);
		ATHRILL_STATE_U16(io, input, events[i].x, 32767);
		ATHRILL_STATE_U16(io, input, events[i].y, 32767);
		ATHRILL_STATE_U8(io, input, events[i].buttons, 7);
		ATHRILL_STATE_S32(io, input, events[i].wheel);
		ATHRILL_STATE_BOOL(io, input, events[i].move);
	}
	uint32 releases = 1U;
	for (uint32 i = 0; i < SCREEN_INPUT_USAGES; i++) {
		releases += ATHRILL_STATE_BOOL(io, input, held[i]) != 0;
	}
	if (count + releases > SCREEN_INPUT_ROOM) {
		io->refuse(io->context, "too many screen input events");
	}
	uint32 buttons = ATHRILL_STATE_U32(io, input, buttons, UINT32_MAX);
	if ((count || releases > 1U || buttons) && !input->ops) {
		io->refuse(io->context, "screen input has no provider");
	}
	ATHRILL_STATE_U16(io, input, x, 32767);
	ATHRILL_STATE_U16(io, input, y, 32767);
	if (live) {
		pthread_mutex_unlock(&input->mutex);
	}
}

void screen_input_loaded(ScreenInputQueue *input)
{
	std_bool holds = (input->buttons & 7U) != 0U;
	for (uint32 i = 0U; i < SCREEN_INPUT_USAGES; i++) {
		holds |= input->held[i];
	}
	input->restored = TRUE;
	atomic_store(&input->pending, input->count != 0U || holds);
}
