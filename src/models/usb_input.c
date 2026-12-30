/*
 * A full-speed keyboard and absolute pointer (USB 2.0 chapter 9, HID 1.11
 * sections 6 and 7 and appendix B, HID Usage Tables pages 1, 7, 8 and 9).
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "usb_device.h"

#include <stdlib.h>
#include <string.h>

#define KEYBOARD 0U
#define POINTER 1U
#define INTERFACES 2U
#define REPORT_SIZE 8U
#define QUEUE_SIZE 256U

static const uint8 keyboard_report[] = {
	0x05, 1, 0x09, 6, 0xA1, 1,			/* Keyboard */
	0x05, 7, 0x19, 0xE0, 0x29, 0xE7,
	0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2,	/* modifiers */
	0x75, 8, 0x95, 1, 0x81, 1,
	0x05, 8, 0x19, 1, 0x29, 5,
	0x75, 1, 0x95, 5, 0x91, 2,			/* LEDs */
	0x75, 3, 0x95, 1, 0x91, 1,
	0x05, 7, 0x19, 0, 0x29, 0xDF,
	0x15, 0, 0x26, 0xDF, 0, 0x75, 8, 0x95, 6, 0x81, 0,
	0xC0
};

static const uint8 pointer_report[] = {
	0x05, 1, 0x09, 2, 0xA1, 1, 0x09, 1, 0xA1, 0,	/* Mouse, Pointer */
	0x05, 9, 0x19, 1, 0x29, 3,
	0x15, 0, 0x25, 1, 0x75, 1, 0x95, 3, 0x81, 2,
	0x75, 5, 0x95, 1, 0x81, 1,
	0x05, 1, 0x09, 0x30, 0x09, 0x31,
	0x15, 0, 0x26, 0xFF, 0x7F, 0x75, 16, 0x95, 2, 0x81, 2,
	0x09, 0x38, 0x15, 0x81, 0x25, 127, 0x75, 8, 0x95, 1, 0x81, 6,
	0xC0, 0xC0
};

static const uint8 device_descriptor[] = {
	18, 1, 0, 2, 0, 0, 0, 8, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1
};

static const uint8 configuration[] = {
	9, 2, 59, 0, 2, 1, 0, 0x80, 50,
	9, 4, 0, 0, 1, 3, 1, 1, 0,
	9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(keyboard_report), 0,
	7, 5, 0x81, 3, 8, 0, 10,
	9, 4, 1, 0, 1, 3, 0, 0, 0,
	9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(pointer_report), 0,
	7, 5, 0x82, 3, 6, 0, 10
};

typedef struct {
	uint8 current[REPORT_SIZE];
	uint8 queue[QUEUE_SIZE][REPORT_SIZE];
	std_bool move[QUEUE_SIZE];
	uint32 head;
	uint32 count;
	uint64 last;
	uint8 idle;
	std_bool halted;
} Hid;

typedef struct {
	UsbDevice device;
	uint8 address;
	std_bool configured;
	std_bool protocol;	/* 0: boot */
	uint8 leds;
	std_bool keys[0xE8];
	Hid hid[INTERFACES];
	uint8 type;
	uint8 request;
	uint16 value;
	uint16 index;
	const uint8 *reply;
	uint32 sent;
	uint32 left;
	uint8 data[REPORT_SIZE];
	std_bool status_in;
	std_bool status_out;
	std_bool expect_leds;
} UsbInput;

static uint32 report_size(uint32 interface)
{
	return (interface == KEYBOARD) ? 8U : 6U;
}

/* Keep a press and release between two polls. If full, replace the newest
 * report so the last state still reaches the host. */
static void queue_report(Hid *h, const uint8 *report, std_bool move)
{
	uint32 at;

	if (memcmp(h->current, report, REPORT_SIZE) == 0) {
		return;
	}
	memcpy(h->current, report, REPORT_SIZE);
	if (h->count < QUEUE_SIZE) {
		h->count++;
	}
	at = (h->head + h->count - 1U) % QUEUE_SIZE;
	memcpy(h->queue[at], report, REPORT_SIZE);
	h->move[at] = move;
}

static void input_key(void *instance, uint8 usage, std_bool pressed)
{
	UsbInput *input = instance;
	uint8 report[REPORT_SIZE] = { 0 };
	uint32 key;
	uint32 at = 2U;

	if ((usage < 4U) || (usage >= 0xE8U)) {
		return;
	}
	input->keys[usage] = pressed;
	for (key = 0xE0U; key <= 0xE7U; key++) {
		if (input->keys[key]) {
			report[0] |= (uint8)(1U << (key - 0xE0U));
		}
	}
	for (key = 4U; key < 0xE0U; key++) {
		if (input->keys[key]) {
			if (at == REPORT_SIZE) {
				memset(&report[2], 1, 6U);	/* ErrorRollOver */
				break;
			}
			report[at++] = (uint8)key;
		}
	}
	queue_report(&input->hid[KEYBOARD], report, FALSE);
}

static uint16 coordinate(sint32 value)
{
	if (value < 0) {
		return 0U;
	}
	return (value > 32767) ? 32767U : (uint16)value;
}

static void input_pointer(void *instance, sint32 x, sint32 y, uint8 buttons, sint32 wheel)
{
	UsbInput *input = instance;
	uint16 px = coordinate(x);
	uint16 py = coordinate(y);
	uint8 report[REPORT_SIZE] = {
		buttons & 7U, (uint8)px, (uint8)(px >> 8), (uint8)py, (uint8)(py >> 8)
	};
	Hid *h = &input->hid[POINTER];
	std_bool move = (wheel == 0) && (report[0] == h->current[0]);

	if (wheel > 127) {
		wheel = 127;
	} else if (wheel < -127) {
		wheel = -127;
	}
	report[5] = (uint8)wheel;
	if (move && (h->count != 0U)) {			/* only where it is now matters */
		uint32 last = (h->head + h->count - 1U) % QUEUE_SIZE;

		if (h->move[last]) {
			memcpy(h->queue[last], report, REPORT_SIZE);
			memcpy(h->current, report, REPORT_SIZE);
			return;
		}
	}
	queue_report(h, report, move);
	h->current[5] = 0U;		/* a relative step is sent only once */
}

const AthrillDeviceInputOps usb_input_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceInputOps), input_key, input_pointer
};

static void input_reset(UsbDevice *device)
{
	UsbInput *u = (UsbInput *)device;

	*u = (UsbInput){ .device = *device };
	u->protocol = 1U;
	u->hid[KEYBOARD].idle = 125U;
}

static uint8 input_address(const UsbDevice *device)
{
	return ((const UsbInput *)device)->address;
}

static void reply(UsbInput *u, const uint8 *data, uint32 size)
{
	u->reply = data;
	u->sent = 0U;
	u->left = size;
}

static std_bool descriptor(UsbInput *u, uint8 type)
{
	if ((u->value & 0xFFU) != 0U) {
		return FALSE;
	}
	if ((type == 0x80U) && (u->index == 0U)) {
		if (u->value == 0x0100U) {
			reply(u, device_descriptor, sizeof(device_descriptor));
			return TRUE;
		}
		if (u->value == 0x0200U) {
			reply(u, configuration, sizeof(configuration));
			return TRUE;
		}
	}
	if ((type != 0x81U) || (u->index >= INTERFACES)) {
		return FALSE;
	}
	if (u->value == 0x2100U) {
		reply(u, &configuration[18U + 25U * u->index], 9U);
	} else if (u->value == 0x2200U) {
		if (u->index == KEYBOARD) {
			reply(u, keyboard_report, sizeof(keyboard_report));
		} else {
			reply(u, pointer_report, sizeof(pointer_report));
		}
	} else {
		return FALSE;
	}
	return TRUE;
}

static std_bool hid_request(UsbInput *u, uint8 type, uint16 length)
{
	Hid *h = &u->hid[u->index];

	if (type == 0xA1U) {
		if ((u->request == 1U) && (u->value == 0x0100U)) {
			memcpy(u->data, h->current, REPORT_SIZE);
			reply(u, u->data, report_size(u->index));
		} else if ((u->request == 1U) && (u->value == 0x0200U) && (u->index == KEYBOARD)) {
			u->data[0] = u->leds;
		} else if ((u->request == 2U) && (u->value == 0U)) {
			u->data[0] = h->idle;
		} else if ((u->request == 3U) && (u->value == 0U) && (u->index == KEYBOARD)) {
			u->data[0] = u->protocol;
		} else {
			return FALSE;
		}
		return TRUE;
	}
	if (type != 0x21U) {
		return FALSE;
	}
	if ((u->request == 9U) && (u->value == 0x0200U) && (u->index == KEYBOARD) && (length == 1U)) {
		u->expect_leds = TRUE;
		return TRUE;
	}
	return (length == 0U) && (((u->request == 10U) && ((u->value & 0xFFU) == 0U)) ||
		((u->request == 11U) && (u->index == KEYBOARD) && (u->value <= 1U)));
}

static std_bool get_status(UsbInput *u, uint8 type)
{
	reply(u, u->data, 2U);
	if (type == 0x80U) {
		return u->index == 0U;
	}
	if (type == 0x81U) {
		return u->configured && (u->index < INTERFACES);
	}
	if (type != 0x82U) {
		return FALSE;
	}
	if ((u->index == 0U) || (u->index == 0x80U)) {
		return TRUE;
	}
	if (u->configured && (u->index >= 0x81U) && (u->index <= 0x82U)) {
		u->data[0] = u->hid[u->index - 0x81U].halted;
		return TRUE;
	}
	return FALSE;
}

static std_bool standard_request(UsbInput *u, uint8 type, uint16 length)
{
	switch (u->request) {
	case 0U:
		return (u->value == 0U) && (length == 2U) && get_status(u, type);
	case 1U:
	case 3U:
		return (type == 2U) && u->configured && (u->value == 0U) && (length == 0U) &&
			(u->index >= 0x81U) && (u->index <= 0x82U);
	case 5U:
		return (type == 0U) && (u->index == 0U) && (length == 0U) && (u->value < 128U);
	case 6U:
		return (length != 0U) && descriptor(u, type);
	case 8U:
		u->data[0] = u->configured;
		return (type == 0x80U) && (u->index == 0U) && (u->value == 0U) && (length == 1U);
	case 9U:
		return (type == 0U) && (u->index == 0U) && (length == 0U) && (u->value <= 1U);
	case 10U:
	case 11U:
		return u->configured && (u->index < INTERFACES) && (u->value == 0U) &&
			((u->request == 10U) ? ((type == 0x81U) && (length == 1U)) :
				((type == 1U) && (length == 0U)));
	default:
		return FALSE;
	}
}

static uint16 word(const uint8 *data)
{
	return (uint16)(data[0] | (data[1] << 8));
}

static sint32 input_setup(UsbDevice *device, const uint8 data[8])
{
	UsbInput *u = (UsbInput *)device;
	uint16 length = word(&data[6]);
	uint8 type = data[0];
	std_bool valid;

	u->type = type;
	u->request = data[1];
	u->value = word(&data[2]);
	u->index = word(&data[4]);
	u->status_in = FALSE;
	u->status_out = FALSE;
	u->expect_leds = FALSE;
	memset(u->data, 0, sizeof(u->data));
	reply(u, u->data, 1U);
	if ((type & 0x60U) == 0U) {
		valid = standard_request(u, type, length);
	} else {
		valid = u->configured && (u->index < INTERFACES) && hid_request(u, type, length);
	}
	if (!valid) {
		/* SETUP is always acknowledged. The next stage stalls. */
		u->left = 0U;
		return 8;
	}
	if ((type & 0x80U) != 0U) {
		if (u->left > length) {
			u->left = length;
		}
		u->status_out = TRUE;
	} else {
		u->left = 0U;
		u->status_in = !u->expect_leds;
	}
	return 8;
}

/* A new address takes effect only after the status packet at the old one. */
static void finish_request(UsbInput *u, uint64 ms)
{
	u->status_in = FALSE;
	if (u->type == 0x21U) {
		if (u->request == 9U) {
			u->leds = u->data[0] & 31U;
		} else if (u->request == 10U) {
			u->hid[u->index].idle = (uint8)(u->value >> 8);
			u->hid[u->index].last = ms;
		} else {
			u->protocol = (uint8)u->value;
		}
		return;
	}
	switch (u->request) {
	case 1U:
	case 3U:
		u->hid[u->index - 0x81U].halted = u->request == 3U;
		break;
	case 5U:
		u->address = (uint8)u->value;
		u->configured = 0U;
		break;
	case 9U:
		u->configured = (uint8)u->value;
		u->hid[KEYBOARD].halted = FALSE;
		u->hid[POINTER].halted = FALSE;
		break;
	case 11U:
		u->hid[u->index].halted = FALSE;
		break;
	}
}

static sint32 poll_report(UsbInput *u, uint32 interface, uint8 *data, uint32 size, uint64 ms)
{
	Hid *h = &u->hid[interface];
	uint32 length = report_size(interface);

	if (h->halted || (size < length)) {
		return USB_STALL;
	}
	if (h->count != 0U) {
		memcpy(data, h->queue[h->head], length);
		h->head = (h->head + 1U) % QUEUE_SIZE;
		h->count--;
	} else {
		if ((interface != KEYBOARD || u->protocol != 0U) &&
		    ((h->idle == 0U) || (ms - h->last < 4U * h->idle))) {
			return USB_NAK;
		}
		memcpy(data, h->current, length);
	}
	h->last = ms;
	return (sint32)length;
}

static sint32 input_in(UsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms)
{
	UsbInput *u = (UsbInput *)device;
	uint32 count;

	if (endpoint != 0U) {
		if (!u->configured || (endpoint > INTERFACES)) {
			return USB_STALL;
		}
		return poll_report(u, endpoint - 1U, data, size, ms);
	}
	if (u->status_in) {
		finish_request(u, ms);
		return 0;
	}
	if (!u->status_out) {
		return USB_STALL;
	}
	count = (size < u->left) ? size : u->left;
	memcpy(data, &u->reply[u->sent], count);
	u->sent += count;
	u->left -= count;
	return (sint32)count;
}

static sint32 input_out(UsbDevice *device, uint8 endpoint, const uint8 *data, uint32 size, uint64 ms)
{
	UsbInput *u = (UsbInput *)device;

	(void)ms;
	if (endpoint == 0U) {
		if (u->status_out && (size == 0U)) {
			u->status_out = FALSE;
			return 0;
		}
		if (u->expect_leds && (size == 1U)) {
			u->data[0] = data[0];
			u->expect_leds = FALSE;
			u->status_in = TRUE;
			return 1;
		}
	}
	return USB_STALL;
}

UsbDevice *usb_input_create(void)
{
	UsbInput *u = calloc(1U, sizeof(*u));

	if (u == NULL) {
		return NULL;
	}
	u->device = (UsbDevice){ input_reset, input_address, input_setup, input_in, input_out };
	return &u->device;
}

void usb_input_destroy(UsbDevice *device)
{
	free(device);
}

static void usb_hid_state(Hid *h, const AthrillStateIo *io)
{
	uint32 count;
	uint32 i;

	ATHRILL_STATE_BYTES(io, h, current);
	if (io->mode == ATHRILL_STATE_LOAD) {
		h->head = 0U;		/* only the order matters */
	}
	count = ATHRILL_STATE_U32(io, h, count, QUEUE_SIZE);
	for (i = 0U; i < count; i++) {
		ATHRILL_STATE_BYTES(io, h, queue[(h->head + i) % QUEUE_SIZE]);
		ATHRILL_STATE_BOOL(io, h, move[(h->head + i) % QUEUE_SIZE]);
	}
	ATHRILL_STATE_U64(io, h, last);
	ATHRILL_STATE_U8(io, h, idle, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, h, halted);
}

/* Whether the request that waits for its status packet is one that finish_request can do */
static std_bool is_possible(const UsbInput *u)
{
	if (u->type == 0x21U) {
		return u->index < INTERFACES;
	}
	switch (u->request) {
	case 1U:
	case 3U:
		return (u->index >= 0x81U) && (u->index <= 0x82U);
	case 11U:
		return u->index < INTERFACES;
	default:
		return TRUE;
	}
}

/* Where the reply comes from follows from the request */
static uint32 find_reply(UsbInput *u)
{
	reply(u, u->data, sizeof(u->data));
	if (((u->type & 0x60U) == 0U) && (u->request == 6U)) {
		(void)descriptor(u, u->type);
	}
	return u->left;
}

void usb_input_state(UsbDevice *device, const AthrillStateIo *io)
{
	UsbInput *u = (UsbInput *)device;
	UsbInput now = { .left = 0U };
	uint32 size;
	uint32 i;

	ATHRILL_STATE_U8(io, u, address, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, u, configured);
	ATHRILL_STATE_BOOL(io, u, protocol);
	ATHRILL_STATE_U8(io, u, leds, UINT8_MAX);
	for (i = 0U; i < sizeof(u->keys) / sizeof(u->keys[0]); i++) {
		ATHRILL_STATE_BOOL(io, u, keys[i]);
	}
	for (i = 0U; i < INTERFACES; i++) {
		usb_hid_state(&u->hid[i], io);
	}
	now.type = ATHRILL_STATE_U8(io, u, type, UINT8_MAX);
	now.request = ATHRILL_STATE_U8(io, u, request, UINT8_MAX);
	now.value = ATHRILL_STATE_U16(io, u, value, UINT16_MAX);
	now.index = ATHRILL_STATE_U16(io, u, index, UINT16_MAX);
	now.sent = ATHRILL_STATE_U32(io, u, sent, UINT32_MAX);
	now.left = ATHRILL_STATE_U32(io, u, left, UINT32_MAX);
	ATHRILL_STATE_BYTES(io, u, data);
	now.status_in = ATHRILL_STATE_BOOL(io, u, status_in);
	now.status_out = ATHRILL_STATE_BOOL(io, u, status_out);
	ATHRILL_STATE_BOOL(io, u, expect_leds);
	if ((io->mode == ATHRILL_STATE_CHECK) || (io->mode == ATHRILL_STATE_LOAD)) {
		uint32 sent = now.sent;
		uint32 left = now.left;

		size = find_reply(&now);
		if ((now.status_in && !is_possible(&now)) || (now.status_out && ((sent > size) || (left > size - sent)))) {
			io->refuse(io->context, "an impossible USB request");
		} else if (io->mode == ATHRILL_STATE_LOAD) {
			(void)find_reply(u);
			u->sent = sent;
			u->left = left;
		}
	}
}
