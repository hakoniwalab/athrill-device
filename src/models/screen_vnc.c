/*
 * RFB 3.8 (RFC 6143), security type None, Raw rectangles. Only the CPU
 * thread sees guest memory. The server owns the socket and the last picture
 * sent to the client. It never holds the mutex during network I/O.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "screen_vnc.h"
#include "net.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#endif

#define WAIT_MS 50U
#define MAX_STALLS 200U			/* 10 s without room for more */
#define UPDATE_MS 5U
#define FRAME_NS 50000000ULL
#define MAX_ENCODINGS 4096U
#define MAX_TEXT (1024U * 1024U)

typedef struct {
	uint32 bytes;
	std_bool big_endian;
	uint32 maximum[3];
	uint32 shift[3];
} PixelFormat;

typedef struct {
	uint32 x;
	uint32 y;
	uint32 width;
	uint32 height;
	std_bool incremental;
} UpdateRequest;

typedef struct {
	ScreenFrame frame;
	uint8 *pixels;
} Picture;

struct ScreenVnc {
	NetSocket listener;
	pthread_t thread;
	atomic_int ends;
	uint32 width;
	uint32 height;
	ScreenInput input;
	void *context;
	uint64 next_frame;		/* host time, CPU thread only */
	atomic_int wanted;
	pthread_mutex_t mutex;
	std_bool first_request;
	Picture back;
	std_bool ready;
#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
	NetSocket retry;
#endif
};

typedef struct {
	ScreenVnc *screen;
	NetSocket socket;
	PixelFormat format;
	UpdateRequest request;
	Picture front;
	uint32 *previous;
	uint8 *row;
	uint8 *changed;
} Client;

static uint16 get16(const uint8 *p)
{
	return (uint16)(((uint32)p[0] << 8) | p[1]);
}

static uint32 get32(const uint8 *p)
{
	return ((uint32)get16(p) << 16) | get16(p + 2U);
}

static void put16(uint8 *p, uint32 value)
{
	p[0] = (uint8)(value >> 8);
	p[1] = (uint8)value;
}

static std_bool send_bytes(Client *c, const void *data, uint32 size)
{
	const uint8 *p = data;
	uint32 stalls = 0U;

	while (size != 0U) {
		long sent;

		if (atomic_load(&c->screen->ends)) {
			return FALSE;
		}
		sent = net_send(c->socket, p, size);
		if ((sent == -NET_ETIMEDOUT) && (stalls < MAX_STALLS)) {
			stalls++;
			continue;
		}
		if (sent <= 0) {
			return FALSE;
		}
		stalls = 0U;
		p += sent;
		size -= (uint32)sent;
	}
	return TRUE;
}

static std_bool receive_bytes(Client *c, uint8 *p, uint32 size)
{
	while (size != 0U) {
		int ready = net_wait_readable(c->socket, WAIT_MS);
		long received;

		if (atomic_load(&c->screen->ends)) {
			return FALSE;
		}
		if (ready == -NET_ETIMEDOUT) {
			continue;
		}
		if (ready != 1) {
			return FALSE;
		}
		received = net_recv(c->socket, p, size);
		if (received <= 0) {
			return FALSE;
		}
		p += received;
		size -= (uint32)received;
	}
	return TRUE;
}

static std_bool discard(Client *c, uint32 size)
{
	uint8 data[512];

	while (size != 0U) {
		uint32 part = (size > sizeof(data)) ? sizeof(data) : size;

		if (!receive_bytes(c, data, part)) {
			return FALSE;
		}
		size -= part;
	}
	return TRUE;
}

static std_bool handshake(Client *c)
{
	static const char version[] = "RFB 003.008\n";
	static const uint8 security[] = { 1U, 1U };
	static const uint8 success[4] = { 0U };
	static const char name[] = "Athrill";
	uint8 reply[12];
	uint8 init[24] = {
		0U, 0U, 0U, 0U, 32U, 24U, 0U, 1U,
		0U, 255U, 0U, 255U, 0U, 255U, 16U, 8U, 0U, 0U, 0U, 0U,
		0U, 0U, 0U, sizeof(name) - 1U
	};

	if (!send_bytes(c, version, 12U) || !receive_bytes(c, reply, 12U) ||
	    (memcmp(reply, version, 12U) != 0) || !send_bytes(c, security, sizeof(security)) ||
	    !receive_bytes(c, reply, 1U) || (reply[0] != 1U) || !send_bytes(c, success, sizeof(success)) ||
	    !receive_bytes(c, reply, 1U)) {
		return FALSE;
	}
	put16(init, c->screen->width);
	put16(init + 2U, c->screen->height);
	c->format = (PixelFormat){ 4U, FALSE, { 255U, 255U, 255U }, { 16U, 8U, 0U } };
	return send_bytes(c, init, sizeof(init)) && send_bytes(c, name, sizeof(name) - 1U);
}

static std_bool set_format(Client *c, const uint8 *p)
{
	uint32 bits = p[0];
	uint32 used = 0U;
	uint32 depth = 0U;
	uint32 i;

	if (((bits != 8U) && (bits != 16U) && (bits != 32U)) || (p[1] == 0U) || (p[1] > bits) || (p[3] == 0U)) {
		return FALSE;
	}
	c->format.bytes = bits / 8U;
	c->format.big_endian = (p[2] != 0U);
	for (i = 0U; i < 3U; i++) {
		uint32 maximum = get16(p + 4U + 2U * i);
		uint32 shift = p[10U + i];
		uint32 mask;

		if ((maximum == 0U) || ((maximum & (maximum + 1U)) != 0U) || (shift >= bits) ||
		    (maximum > (UINT32_MAX >> (32U - bits + shift)))) {
			return FALSE;
		}
		mask = maximum << shift;
		if ((mask & used) != 0U) {
			return FALSE;
		}
		used |= mask;
		while (mask != 0U) {
			depth += mask & 1U;
			mask >>= 1;
		}
		c->format.maximum[i] = maximum;
		c->format.shift[i] = shift;
	}
	return depth <= p[1];
}

static std_bool request_update(Client *c, const uint8 *p)
{
	ScreenVnc *s = c->screen;
	UpdateRequest r = { get16(p + 1U), get16(p + 3U), get16(p + 5U), get16(p + 7U), p[0] != 0U };

	if ((r.width == 0U) || (r.height == 0U) || (r.x + r.width > s->width) || (r.y + r.height > s->height)) {
		return FALSE;
	}
	/* One update may answer several outstanding requests. */
	if (c->request.width != 0U) {
		UpdateRequest old = c->request;
		uint32 right = r.x + r.width;
		uint32 bottom = r.y + r.height;

		if (old.x + old.width > right) {
			right = old.x + old.width;
		}
		if (old.y + old.height > bottom) {
			bottom = old.y + old.height;
		}
		r.x = (r.x < old.x) ? r.x : old.x;
		r.y = (r.y < old.y) ? r.y : old.y;
		r.width = right - r.x;
		r.height = bottom - r.y;
		r.incremental = r.incremental && old.incremental;
	}
	c->request = r;
	pthread_mutex_lock(&s->mutex);
	s->first_request = TRUE;
	if (!s->ready) {
		atomic_store(&s->wanted, 1);
	}
	pthread_mutex_unlock(&s->mutex);
	return TRUE;
}

static std_bool client_message(Client *c)
{
	static const uint8 length[] = { 19U, 0U, 3U, 9U, 7U, 5U, 7U };
	ScreenVnc *s = c->screen;
	uint8 type;
	uint8 p[19];
	uint32 count;

	if (!receive_bytes(c, &type, 1U) || (type >= sizeof(length)) || (length[type] == 0U) ||
	    !receive_bytes(c, p, length[type])) {
		return FALSE;
	}
	switch (type) {
	case 0U:
		return set_format(c, p + 3U);
	case 2U:			/* Raw is always allowed */
		count = get16(p + 1U);
		return (count <= MAX_ENCODINGS) && discard(c, 4U * count);
	case 3U:
		return request_update(c, p);
	case 4U:
		if (s->input != NULL) {
			ScreenEvent event = { .key = TRUE, .keysym = get32(p + 3U), .down = p[0] != 0U };

			s->input(s->context, &event);
		}
		break;
	case 5U:
		if (s->input != NULL) {
			ScreenEvent event = { .buttons = p[0], .x = get16(p + 1U), .y = get16(p + 3U) };

			s->input(s->context, &event);
		}
		break;
	case 6U:
		count = get32(p + 3U);
		return (count <= MAX_TEXT) && discard(c, count);
	}
	return TRUE;
}

/* In RGB order the first byte of a 24/32-bit pixel is red. A 16-bit
 * pixel has 5, 6 and 5 bits, starting at the high end of the word. */
static uint32 colour(const Picture *picture, uint32 x, uint32 y)
{
	const ScreenFrame *f = &picture->frame;
	const uint8 *p;
	uint32 first;
	uint32 green;
	uint32 last;
	uint32 opacity = 255U;

	if (f->scale > 1U) {
		x /= f->scale;
		y /= f->scale;
	}
	if (f->blank || (x >= f->width) || (y >= f->height) ||
	    (x < f->overscan[2]) || (x >= f->width - f->overscan[3]) ||
	    (y < f->overscan[0]) || (y >= f->height - f->overscan[1])) {
		return 0U;
	}
	p = picture->pixels + (y * f->width + x) * (f->depth / 8U);
	if (f->depth == 8U) {
		return p[0] * 0x010101U;
	}
	if (f->depth == 16U) {
		uint32 pixel = p[0] | ((uint32)p[1] << 8);

		first = (pixel >> 11) * 255U / 31U;
		green = ((pixel >> 5) & 63U) * 255U / 63U;
		last = (pixel & 31U) * 255U / 31U;
	} else {
		first = p[0];
		green = p[1];
		last = p[2];
		if ((f->depth == 32U) && (f->alpha != 2U)) {
			opacity = (f->alpha == 0U) ? 255U - p[3] : p[3];
		}
	}
	if (f->order == 0U) {
		uint32 red = last;

		last = first;
		first = red;
	}
	return ((first * opacity / 255U) << 16) | ((green * opacity / 255U) << 8) | (last * opacity / 255U);
}

static void encode_pixel(const PixelFormat *format, uint32 rgb, uint8 *out)
{
	uint32 value = 0U;
	uint32 i;

	for (i = 0U; i < 3U; i++) {
		uint32 channel = (rgb >> (16U - 8U * i)) & 255U;
		uint32 scaled = (channel * format->maximum[i] + 127U) / 255U;

		value |= scaled << format->shift[i];
	}
	for (i = 0U; i < format->bytes; i++) {
		uint32 index = format->big_endian ? format->bytes - i - 1U : i;

		out[index] = (uint8)(value >> (8U * i));
	}
}

/* Compare only what the client asked for. The cache for other rectangles
 * must still describe what the client saw there. */
static uint32 changed_rows(Client *c)
{
	const UpdateRequest *r = &c->request;
	uint32 rectangles = 0U;
	uint32 y;

	for (y = r->y; y < r->y + r->height; y++) {
		uint32 *row = &c->previous[y * c->screen->width];
		uint32 x;

		c->changed[y] = !r->incremental;
		for (x = r->x; x < r->x + r->width; x++) {
			uint32 rgb = colour(&c->front, x, y);

			if (row[x] != rgb) {
				row[x] = rgb;
				c->changed[y] = TRUE;
			}
		}
		if (c->changed[y] && ((y == r->y) || !c->changed[y - 1U])) {
			rectangles++;
		}
	}
	return rectangles;
}

static std_bool send_rows(Client *c, uint32 first, uint32 end)
{
	const UpdateRequest *r = &c->request;
	uint8 header[12] = { 0U };	/* encoding 0, Raw */
	uint32 y;

	put16(header, r->x);
	put16(header + 2U, first);
	put16(header + 4U, r->width);
	put16(header + 6U, end - first);
	if (!send_bytes(c, header, sizeof(header))) {
		return FALSE;
	}
	for (y = first; y < end; y++) {
		const uint32 *row = &c->previous[y * c->screen->width + r->x];
		uint32 x;

		for (x = 0U; x < r->width; x++) {
			encode_pixel(&c->format, row[x], c->row + x * c->format.bytes);
		}
		if (!send_bytes(c, c->row, r->width * c->format.bytes)) {
			return FALSE;
		}
	}
	return TRUE;
}

static std_bool update(Client *c)
{
	ScreenVnc *s = c->screen;
	Picture spare;
	uint8 header[4] = { 0U };
	uint32 count;
	uint32 y = c->request.y;
	uint32 end = y + c->request.height;

	pthread_mutex_lock(&s->mutex);
	if (!s->ready) {
		pthread_mutex_unlock(&s->mutex);
		return TRUE;
	}
	spare = c->front;
	c->front = s->back;
	s->back = spare;
	s->ready = FALSE;
	pthread_mutex_unlock(&s->mutex);

	count = changed_rows(c);
	if (count == 0U) {
		/* An incremental request waits until something changes. */
		atomic_store(&s->wanted, 1);
		return TRUE;
	}
	put16(header + 2U, count);
	if (!send_bytes(c, header, sizeof(header))) {
		return FALSE;
	}
	while (y < end) {
		uint32 first = y;

		if (!c->changed[y]) {
			y++;
			continue;
		}
		while ((y < end) && c->changed[y]) {
			y++;
		}
		if (!send_rows(c, first, y)) {
			return FALSE;
		}
	}
	c->request.width = 0U;
	return TRUE;
}

static void serve(Client *c)
{
	ScreenVnc *s = c->screen;
	uint32 pixels = s->width * s->height;

	if ((net_set_send_timeout(c->socket, WAIT_MS) != NET_OK) || !handshake(c)) {
		return;
	}
	s->back.pixels = malloc(pixels * 4U);
	c->front.pixels = malloc(pixels * 4U);
	c->previous = malloc(pixels * 4U);
	c->row = malloc(s->width * 4U);
	c->changed = malloc(s->height);
	if ((s->back.pixels == NULL) || (c->front.pixels == NULL) || (c->previous == NULL) ||
	    (c->row == NULL) || (c->changed == NULL)) {
		return;
	}
	memset(c->previous, 0xFF, pixels * 4U);
	while (!atomic_load(&s->ends)) {
		int ready = net_wait_readable(c->socket, (c->request.width != 0U) ? UPDATE_MS : WAIT_MS);

		if (ready == 1) {
			if (!client_message(c)) {
				return;
			}
		} else if (ready != -NET_ETIMEDOUT) {
			return;
		}
		if ((c->request.width != 0U) && !update(c)) {
			return;
		}
	}
}

static void disconnect(Client *c)
{
	ScreenVnc *s = c->screen;

	if (s->input != NULL) {
		s->input(s->context, NULL);
	}
	pthread_mutex_lock(&s->mutex);
	atomic_store(&s->wanted, 0);
	s->ready = FALSE;
	pthread_mutex_unlock(&s->mutex);
	free(s->back.pixels);
	s->back.pixels = NULL;
	free(c->front.pixels);
	free(c->previous);
	free(c->row);
	free(c->changed);
	net_close(&c->socket);
}

static void *server_thread(void *arg)
{
	ScreenVnc *s = arg;

	while (!atomic_load(&s->ends)) {
		Client client = { .screen = s };

		if ((net_wait_readable(s->listener, WAIT_MS) == 1) &&
		    (net_accept(s->listener, NET_TCP_NODELAY, &client.socket) == NET_OK)) {
			serve(&client);
			disconnect(&client);
		}
	}
	return NULL;
}

static ScreenVnc *create_server(NetSocket socket, uint32 width, uint32 height, ScreenInput input, void *context)
{
	ScreenVnc *s;

	if ((width == 0U) || (height == 0U) || (width > 65535U) || (height > 65535U) ||
	    ((uint64)width * height > UINT32_MAX / 4U)) {
		net_close(&socket);
		return NULL;
	}
	s = calloc(1U, sizeof(*s));
	if (s == NULL) {
		net_close(&socket);
		return NULL;
	}
	s->listener = socket;
#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
	s->retry = net_socket_invalid();
#endif
	s->width = width;
	s->height = height;
	s->input = input;
	s->context = context;
	atomic_init(&s->ends, 0);
	atomic_init(&s->wanted, 0);
	if (pthread_mutex_init(&s->mutex, NULL) != 0) {
		net_close(&s->listener);
		free(s);
		return NULL;
	}
	return s;
}

static ScreenVnc *start_server(ScreenVnc *s, void *(*thread)(void *))
{
	if (s == NULL) {
		return NULL;
	}
	if (pthread_create(&s->thread, NULL, thread, s) != 0) {
		pthread_mutex_destroy(&s->mutex);
		net_close(&s->listener);
		free(s);
		return NULL;
	}
	return s;
}

static void wait_for_viewer(ScreenVnc *s)
{
	pthread_mutex_lock(&s->mutex);
	while (!s->first_request) {
		pthread_mutex_unlock(&s->mutex);
		net_sleep_us(10000U);
		pthread_mutex_lock(&s->mutex);
	}
	pthread_mutex_unlock(&s->mutex);
}

sint32 screen_vnc_port(const AthrillDeviceTargetOps *ops, void *target, const char *path, uint16 *port, std_bool *wait)
{
	const char *port_key = "DEVICE_CONFIG_SCREEN_VNC_PORT";
	const char *wait_key = "DEVICE_CONFIG_SCREEN_VNC_WAIT";
	const char *text = NULL;

	*port = 0;
	*wait = FALSE;
	if (ops->host_value == NULL) {
		return 0;
	}
	if (ops->host_value(target, port_key, &text) == 0) {
		char *end;
		unsigned long number = strtoul(text ? text : "", &end, 10);

		if (!text || *text < '0' || *text > '9' || *end != '\0' || number == 0U || number > 65535U) {
			fprintf(stderr, "%s: %s is not a port\n", path, port_key);
			return -1;
		}
		*port = (uint16)number;
	}
	text = NULL;
	if (ops->host_value(target, wait_key, &text) != 0) {
		return 0;
	}
	if (!text || (strcmp(text, "0") != 0 && strcmp(text, "1") != 0)) {
		fprintf(stderr, "%s: %s must be 0 or 1\n", path, wait_key);
		return -1;
	}
	*wait = text[0] == '1';
	if (*wait && *port == 0U) {
		fprintf(stderr, "%s: %s requires %s\n", path, wait_key, port_key);
		return -1;
	}
	return 0;
}

ScreenVnc *screen_vnc_open(uint16 *port, std_bool wait, uint32 width, uint32 height, ScreenInput input, void *context)
{
	NetAddr address = { NET_LOOPBACK, *port };
	NetSocket listener;
	ScreenVnc *s;
	int error;

	if (net_init() != NET_OK) {
		return NULL;
	}
	error = net_tcp_listen(&address, 1, &listener);
	if (error != NET_OK) {
		fprintf(stderr, "VNC: cannot listen on 127.0.0.1:%u (%s, OS error %d)\n", *port, net_strerror(error), net_last_os_error());
		return NULL;
	}
	s = create_server(listener, width, height, input, context);
	s = start_server(s, server_thread);
	if (s != NULL) {
		*port = address.port;
		if (wait) {
			fprintf(stderr, "VNC: waiting for a viewer on 127.0.0.1:%u\n", *port);
			wait_for_viewer(s);
		} else {
			fprintf(stderr, "VNC: listening on 127.0.0.1:%u\n", *port);
		}
	}
	return s;
}

#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
/* A connected stream lets the protocol tests run where bind is forbidden. */
static void *test_thread(void *arg)
{
	ScreenVnc *s = arg;
	Client client = { .screen = s, .socket = s->listener };

	s->listener = net_socket_invalid();
	serve(&client);
	disconnect(&client);
	if (net_socket_valid(s->retry)) {
		client = (Client){ .screen = s, .socket = s->retry };
		serve(&client);
		disconnect(&client);
	}
	return NULL;
}

ScreenVnc *screen_vnc_test_open(NetSocket socket, uint32 width, uint32 height, ScreenInput input, void *context)
{
	return start_server(create_server(socket, width, height, input, context), test_thread);
}

ScreenVnc *screen_vnc_test_open_wait(NetSocket first, NetSocket retry, uint32 width, uint32 height)
{
	ScreenVnc *s = create_server(first, width, height, NULL, NULL);

	if (s != NULL) {
		s->retry = retry;
		s = start_server(s, test_thread);
	}
	if (s == NULL) {
		net_close(&retry);
		return NULL;
	}
	wait_for_viewer(s);
	return s;
}
#endif

void screen_vnc_close(ScreenVnc *s)
{
	if (s == NULL) {
		return;
	}
	atomic_store(&s->ends, 1);
	pthread_join(s->thread, NULL);
	net_close(&s->listener);
	pthread_mutex_destroy(&s->mutex);
	free(s);
}

static uint64 host_time(void)
{
#ifdef _WIN32
	return GetTickCount64() * 1000000ULL;
#else
	struct timespec now;

	if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
		return 0U;
	}
	return (uint64)now.tv_sec * 1000000000ULL + (uint64)now.tv_nsec;
#endif
}

/* Copy just the visible window, omitting padding and the other pages. */
static void capture(Picture *back, const ScreenFrame *f, const AthrillDeviceTargetOps *ops, void *target)
{
	uint32 bytes;
	uint32 y;
	uint64 address;

	if ((f == NULL) || f->blank) {
		back->frame.blank = TRUE;
		return;
	}
	back->frame = *f;
	bytes = f->width * (f->depth / 8U);
	address = (uint64)f->y * f->pitch + f->x * (f->depth / 8U);
	back->frame.pixels = NULL;
	for (y = 0U; y < f->height; y++) {
		uint8 *row = back->pixels + y * bytes;
		if (f->pixels != NULL) {
			memcpy(row, f->pixels + address, bytes);
		} else if (ops->memory_read(target, f->address + address, row, bytes) != 0) {
			back->frame.blank = TRUE;
			return;
		}
		address += f->pitch;
	}
}

void screen_vnc_tick(ScreenVnc *s, const ScreenFrame *frame, const AthrillDeviceTargetOps *ops, void *target)
{
	uint64 now;

	if (!atomic_load(&s->wanted)) {
		return;
	}
	now = host_time();
	if (now < s->next_frame) {
		return;
	}
	pthread_mutex_lock(&s->mutex);
	if (atomic_load(&s->wanted)) {
		atomic_store(&s->wanted, 0);
		capture(&s->back, frame, ops, target);
		s->ready = TRUE;
		s->next_frame = now + FRAME_NS;
	}
	pthread_mutex_unlock(&s->mutex);
}
