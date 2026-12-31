/* The keyboard and pointer of docs/design/state/bcm2835-usb.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef USB_INPUT_FORMULA_H
#define USB_INPUT_FORMULA_H

#include <string.h>

enum { REPORTS = 256, USAGES = 0xE8 };

typedef struct {
	uint8 b[8];
	std_bool move;
} Report;

typedef struct {
	Report now, queue[REPORTS];
	uint32 head, count;
	uint64 last;
	uint8 idle;
	std_bool halted;
} Interface;

typedef struct {
	uint8 address, leds;
	std_bool configured, protocol, held[USAGES];
	Interface hid[2];
	uint8 type, request, data[8];
	uint16 value, index;
	uint32 sent, left;
	std_bool gives, done, wants;	/* a data packet to the host, the status packet to the host, the byte of the LEDs */
} Keys;

/* The descriptors: what they say is in the document */
static const uint8 of_keyboard[] = {
	5, 1, 9, 6, 0xa1, 1, 5, 7, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0x75, 8, 0x95, 1, 0x81, 1, 5, 8, 0x19, 1, 0x29, 5, 0x75, 1,
	0x95, 5, 0x91, 2, 0x75, 3, 0x95, 1, 0x91, 1, 5, 7, 0x19, 0, 0x29, 0xdf, 0x15, 0, 0x26, 0xdf, 0, 0x75, 8, 0x95, 6, 0x81, 0, 0xc0
};
static const uint8 of_pointer[] = {
	5, 1, 9, 2, 0xa1, 1, 9, 1, 0xa1, 0, 5, 9, 0x19, 1, 0x29, 3, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 3, 0x81, 2, 0x75, 5, 0x95, 1, 0x81, 1, 5, 1, 9, 0x30, 9, 0x31,
	0x15, 0, 0x26, 0xff, 0x7f, 0x75, 16, 0x95, 2, 0x81, 2, 9, 0x38, 0x15, 0x81, 0x25, 127, 0x75, 8, 0x95, 1, 0x81, 6, 0xc0, 0xc0
};
static const uint8 of_device[] = {18, 1, 0, 2, 0, 0, 0, 8, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1};
static const uint8 of_configuration[] = {
	9, 2, 59, 0, 2, 1, 0, 0x80, 50, 9, 4, 0, 0, 1, 3, 1, 1, 0, 9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(of_keyboard), 0, 7, 5, 0x81, 3, 8, 0, 10,
	9, 4, 1, 0, 1, 3, 0, 0, 0, 9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(of_pointer), 0, 7, 5, 0x82, 3, 6, 0, 10
};

/* The descriptor that the request asks for, or NULL */
static const uint8 *descriptor(const Keys *d, uint32 *size)
{
	if (d->type == 0x80U && d->index == 0U && d->value == 0x100U) {
		*size = sizeof(of_device);
		return of_device;
	}
	if (d->type == 0x80U && d->index == 0U && d->value == 0x200U) {
		*size = sizeof(of_configuration);
		return of_configuration;
	}
	if (d->type == 0x81U && d->index < 2U && d->value == 0x2100U) {
		*size = 9;
		return of_configuration + (d->index ? 43 : 18);
	}
	if (d->type == 0x81U && d->index < 2U && d->value == 0x2200U) {
		*size = d->index ? sizeof(of_pointer) : sizeof(of_keyboard);
		return d->index ? of_pointer : of_keyboard;
	}
	return NULL;
}

static std_bool asks_descriptor(const Keys *d) { return (d->type & 0x60U) == 0U && d->request == 6U; }

static void reset_keys(Keys *d)
{
	L(D01);
	*d = (Keys){ .protocol = 1 };
	d->hid[0].idle = 125;
}

/* Whether the device can do the request. What it gives is in data and left. */
static std_bool possible(Keys *d, uint32 length)
{
	uint32 way = (uint32)d->type << 8 | d->request, size;
	std_bool endpoint = d->index == 0x81U || d->index == 0x82U, side = d->index < 2U;
	Interface *h = &d->hid[side ? d->index : 0U];
	if (asks_descriptor(d)) {
		L(D04);
		d->left = descriptor(d, &size) != NULL ? size : 0U;
		return length != 0U && d->left != 0U;
	}
	d->left = 1;
	switch (way) {
	case 0x8000: case 0x8100: case 0x8200:
		L(D05);
		d->left = 2;
		if (way == 0x8200U && endpoint && d->configured) {
			d->data[0] = (uint8)d->hid[d->index - 0x81U].halted;
		} else if (way == 0x8000U ? d->index != 0U : way == 0x8100U ? !side || !d->configured : d->index != 0U && d->index != 0x80U) {
			return FALSE;
		}
		return d->value == 0U && length == 2U;
	case 0x0005:
		return d->index == 0U && length == 0U && d->value < 128U;
	case 0x0009:
		return d->index == 0U && length == 0U && d->value <= 1U;
	case 0x8008:
		d->data[0] = (uint8)d->configured;
		return d->index == 0U && d->value == 0U && length == 1U;
	case 0x0201: case 0x0203:
		return d->configured && endpoint && d->value == 0U && length == 0U;
	case 0x810a:
		return d->configured && side && d->value == 0U && length == 1U;
	case 0x010b:
		return d->configured && side && d->value == 0U && length == 0U;
	default:
		break;
	}
	if (!d->configured || !side) {
		return FALSE;
	}
	L(H01);
	switch (way) {
	case 0xa101:
		if (d->value == 0x100U) {
			memcpy(d->data, h->now.b, 8);
			d->left = d->index ? 6 : 8;
			return TRUE;
		}
		d->data[0] = d->leds;
		return d->value == 0x200U && d->index == 0U;
	case 0xa102:
		d->data[0] = h->idle;
		return d->value == 0U;
	case 0xa103:
		d->data[0] = (uint8)d->protocol;
		return d->value == 0U && d->index == 0U;
	case 0x2109:
		return d->value == 0x200U && d->index == 0U && length == 1U;
	case 0x210a:
		return length == 0U && (d->value & 0xffU) == 0U;
	case 0x210b:
		return length == 0U && d->index == 0U && d->value <= 1U;
	default:
		return FALSE;
	}
}

static int begin_request(Keys *d, const uint8 *packet)
{
	uint32 length = packet[6] | (uint32)packet[7] << 8;
	L(D02);
	d->type = packet[0];
	d->request = packet[1];
	d->value = (uint16)(packet[2] | packet[3] << 8);
	d->index = (uint16)(packet[4] | packet[5] << 8);
	d->gives = d->done = d->wants = FALSE;
	d->sent = 0;
	memset(d->data, 0, 8);
	if (!possible(d, length)) {
		L(D03);
		d->left = 0;
	} else if (d->type & 0x80U) {
		d->gives = TRUE;
		d->left = d->left > length ? length : d->left;
	} else {
		d->left = 0;
		d->wants = d->type == 0x21U && d->request == 9U;
		d->done = !d->wants;
	}
	return 8;
}

static void finish(Keys *d, uint64 t)
{
	L(D07);
	d->done = FALSE;
	switch ((uint32)d->type << 8 | d->request) {
	case 0x2109: L(H02); d->leds = d->data[0] & 31U; break;
	case 0x210a: L(H03); d->hid[d->index].idle = (uint8)(d->value >> 8); d->hid[d->index].last = t; break;
	case 0x210b: L(H04); d->protocol = d->value; break;
	case 0x0201: L(D10); d->hid[d->index - 0x81U].halted = FALSE; break;
	case 0x0203: L(D10); d->hid[d->index - 0x81U].halted = TRUE; break;
	case 0x0005: L(D08); d->address = (uint8)d->value; d->configured = FALSE; break;
	case 0x0009: L(D09); d->configured = d->value; d->hid[0].halted = d->hid[1].halted = FALSE; break;
	default: L(D10); d->hid[d->index].halted = FALSE; break;
	}
}

/* A packet to the host: its size, NOTHING or STALLED below 0 */
static int gives(Keys *d, uint32 endpoint, uint8 *data, uint32 room, uint64 t)
{
	if (endpoint == 0U) {
		uint32 size;
		if (d->done) {
			finish(d, t);
			return 0;
		}
		if (!d->gives) {
			L(D11);
			return -STALLED;
		}
		L(D06);
		size = room < d->left ? room : d->left;
		uint32 all;
		const uint8 *from = asks_descriptor(d) ? descriptor(d, &all) : d->data;
		memcpy(data, from + d->sent, size);
		d->sent += size;
		d->left -= size;
		return (int)size;
	}
	Interface *h = &d->hid[(endpoint - 1U) % 2U];
	uint32 size = endpoint == 1U ? 8 : 6;
	if (!d->configured || endpoint > 2U || h->halted || room < size) {
		L(D11);
		return -STALLED;
	}
	if (h->count) {
		L(H05);
		memcpy(data, h->queue[h->head].b, size);
		h->head = (h->head + 1U) % REPORTS;
		h->count--;
	} else if ((endpoint == 1U && !d->protocol) || (h->idle && t - h->last >= 4U * (uint64)h->idle)) {
		L(H06);
		memcpy(data, h->now.b, size);
	} else {
		L(H07);
		return -NOTHING;
	}
	h->last = t;
	return (int)size;
}

static int takes(Keys *d, uint32 endpoint, const uint8 *data, uint32 size)
{
	if (endpoint == 0U && d->gives && size == 0U) {
		L(D12);
		d->gives = FALSE;
		return 0;
	}
	if (endpoint == 0U && d->wants && size == 1U) {
		L(H02);
		d->data[0] = data[0];
		d->wants = FALSE;
		d->done = TRUE;
		return 1;
	}
	return -STALLED;
}

static void report(Interface *h, const uint8 *b, std_bool move)
{
	if (memcmp(h->now.b, b, 8) == 0) {
		return;
	}
	L(K03);
	memcpy(h->now.b, b, 8);
	if (h->count == REPORTS) {
		L(K04);
		h->count--;
	}
	Report *r = &h->queue[(h->head + h->count++) % REPORTS];
	memcpy(r->b, b, 8);
	r->move = move;
}

static void key(Keys *d, uint32 usage, std_bool down)
{
	uint8 b[8] = {0};
	uint32 count = 0;
	if (usage < 4U || usage >= USAGES) {
		L(K01);
		return;
	}
	L(K02);
	d->held[usage] = down;
	for (uint32 u = 4; u < USAGES; u++) {
		if (d->held[u] && u >= 0xe0U) {
			b[0] |= (uint8)(1U << (u & 7U));
		} else if (d->held[u] && ++count <= 6U) {
			b[1U + count] = (uint8)u;
		}
	}
	if (count > 6U) {
		memset(b + 2, 1, 6);
	}
	report(&d->hid[0], b, FALSE);
}

static uint32 place(sint32 v) { return v < 0 ? 0U : v > 32767 ? 32767U : (uint32)v; }

static void pointer(Keys *d, sint32 px, sint32 py, uint8 buttons, sint32 wheel)
{
	Interface *h = &d->hid[1];
	uint32 x = place(px), y = place(py);
	uint8 b[8] = {buttons & 7U, (uint8)x, (uint8)(x >> 8), (uint8)y, (uint8)(y >> 8), (uint8)(wheel > 127 ? 127 : wheel < -127 ? -127 : wheel)};
	std_bool move = wheel == 0 && b[0] == h->now.b[0];
	Report *newest = &h->queue[(h->head + h->count + REPORTS - 1U) % REPORTS];
	L(K05);
	if (move && h->count && newest->move) {
		L(K06);
		memcpy(newest->b, b, 8);
		memcpy(h->now.b, b, 8);
		return;
	}
	report(h, b, move);
	h->now.b[5] = 0;
}

static void part_x_if(PartX *to, std_bool meant, const char *name, uint64 value)
{
	if (meant) {
		part_x(to, name, value);
	} else {
		part_x_any(to, name);
	}
}

static void keys_x(const Keys *d, PartX *to)
{
	part_x(to, "address", d->address);
	part_x(to, "configured", d->configured);
	part_x(to, "protocol", d->protocol);
	part_x(to, "leds", d->leds);
	for (unsigned u = 0; u < USAGES; u++) {
		part_x(to, "keys", d->held[u]);
	}
	for (unsigned i = 0; i < 2U; i++) {
		const Interface *h = &d->hid[i];
		part_x_bytes(to, "current", h->now.b, 8);
		part_x(to, "count", h->count);
		for (uint32 k = 0; k < h->count; k++) {
			part_x_bytes(to, "queue", h->queue[(h->head + k) % REPORTS].b, 8);
			part_x(to, "move", h->queue[(h->head + k) % REPORTS].move);
		}
		part_x(to, "last", h->last);
		part_x(to, "idle", h->idle);
		part_x(to, "halted", h->halted);
	}
	/* A request has a meaning until its last packet, its bytes only where they are not from a descriptor */
	std_bool asked = d->gives || d->done || d->wants;
	part_x_if(to, asked, "type", d->type);
	part_x_if(to, asked, "request", d->request);
	part_x_if(to, asked, "value", d->value);
	part_x_if(to, asked, "index", d->index);
	part_x_if(to, d->gives, "sent", d->sent);
	part_x_if(to, d->gives, "left", d->left);
	if ((d->gives && !asks_descriptor(d)) || (d->done && d->type == 0x21U && d->request == 9U)) {
		part_x_bytes(to, "data", d->data, 8);
	} else {
		part_x_any(to, "data");
	}
	part_x(to, "status_in", d->done);
	part_x(to, "status_out", d->gives);
	part_x(to, "expect_leds", d->wants);
}

#endif
