/*
 * An Ethernet cable over TCP: Athrill listens on 127.0.0.1 for one client at a
 * time. Each frame is its size, 4 bytes with the highest first, and its bytes
 * without the check sequence. QEMU's `-netdev socket` has the same format.
 *
 * A thread accepts the client and collects its frames in a queue. The device
 * takes them from there at a time of the virtual clock. While the queue is full
 * the thread does not read, so no frame is lost. Only the local host can connect.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "net.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIZE_BYTES 4U
#define QUEUE_FRAMES 256U
#define WAIT_MS 50U			/* how soon the thread sees that it has to end */
#define FULL_WAIT_US 200U

typedef struct {
	uint32 size;
	uint8 data[ETHERNET_FRAME_MAX];
} Frame;

struct EthernetLink {
	NetSocket listener;
	pthread_t thread;
	atomic_int ends;
	pthread_mutex_t mutex;		/* for what follows */
	NetSocket client;		/* the thread alone changes it */
	uint32 head;
	uint32 count;
	Frame queue[QUEUE_FRAMES];
};

static void set_client(EthernetLink *link, NetSocket client)
{
	pthread_mutex_lock(&link->mutex);
	link->client = client;
	pthread_mutex_unlock(&link->mutex);
}

/* Fills the buffer from the client; FALSE when it is gone or the link ends. */
static std_bool receive_bytes(EthernetLink *link, NetSocket client, uint8 *data, uint32 size)
{
	uint32 have = 0U;

	while (have < size) {
		long received;
		int ready = net_wait_readable(client, WAIT_MS);

		if (atomic_load(&link->ends) != 0) {
			return FALSE;
		}
		if (ready == -NET_ETIMEDOUT) {
			continue;
		}
		received = net_recv(client, &data[have], size - have);
		if (received <= 0) {
			return FALSE;
		}
		have += (uint32)received;
	}
	return TRUE;
}

static std_bool queue_is_full(EthernetLink *link)
{
	std_bool full;

	pthread_mutex_lock(&link->mutex);
	full = (link->count == QUEUE_FRAMES) ? TRUE : FALSE;
	pthread_mutex_unlock(&link->mutex);
	return full;
}

static void put_into_queue(EthernetLink *link, const uint8 *data, uint32 size)
{
	Frame *frame;

	while (queue_is_full(link)) {
		if (atomic_load(&link->ends) != 0) {
			return;
		}
		net_sleep_us(FULL_WAIT_US);
	}
	pthread_mutex_lock(&link->mutex);
	frame = &link->queue[(link->head + link->count) % QUEUE_FRAMES];
	memcpy(frame->data, data, size);
	frame->size = size;
	link->count++;
	pthread_mutex_unlock(&link->mutex);
}

static void serve(EthernetLink *link, NetSocket client)
{
	uint8 head[SIZE_BYTES];
	uint8 data[ETHERNET_FRAME_MAX];

	while (receive_bytes(link, client, head, SIZE_BYTES)) {
		uint32 size = ((uint32)head[0] << 24U) | ((uint32)head[1] << 16U) | ((uint32)head[2] << 8U) | head[3];

		if ((size < ETHERNET_FRAME_MIN) || (size > ETHERNET_FRAME_MAX)) {
			fprintf(stderr, "Ethernet link: a frame of %u bytes, the client is disconnected\n", size);
			return;
		}
		if (!receive_bytes(link, client, data, size)) {
			return;
		}
		put_into_queue(link, data, size);
	}
}

static void *link_thread(void *arg)
{
	EthernetLink *link = arg;

	while (atomic_load(&link->ends) == 0) {
		NetSocket client;

		if ((net_wait_readable(link->listener, WAIT_MS) != 1) ||
		    (net_accept(link->listener, NET_TCP_NODELAY, &client) != NET_OK)) {
			continue;
		}
		fprintf(stderr, "Ethernet link: connected\n");
		set_client(link, client);
		serve(link, client);
		set_client(link, net_socket_invalid());
		net_close(&client);
		fprintf(stderr, "Ethernet link: disconnected\n");
	}
	return NULL;
}

EthernetLink *ethernet_link_open(uint32 port)
{
	NetAddr address = { NET_LOOPBACK, (uint16_t)port };
	EthernetLink *link = calloc(1U, sizeof(*link));
	int error;

	if ((link == NULL) || (net_init() != NET_OK)) {
		free(link);
		return NULL;
	}
	atomic_init(&link->ends, 0);
	link->client = net_socket_invalid();
	error = net_tcp_listen(&address, 1, &link->listener);
	if (error != NET_OK) {
		fprintf(stderr, "Ethernet link: cannot listen on 127.0.0.1:%u (%s)\n", port, net_strerror(error));
		free(link);
		return NULL;
	}
	(void)pthread_mutex_init(&link->mutex, NULL);
	if (pthread_create(&link->thread, NULL, link_thread, link) != 0) {
		(void)pthread_mutex_destroy(&link->mutex);
		net_close(&link->listener);
		free(link);
		return NULL;
	}
	fprintf(stderr, "Ethernet link: listening on 127.0.0.1:%u\n", port);
	return link;
}

void ethernet_link_close(EthernetLink *link)
{
	if (link == NULL) {
		return;
	}
	atomic_store(&link->ends, 1);
	(void)pthread_join(link->thread, NULL);
	net_close(&link->listener);
	(void)pthread_mutex_destroy(&link->mutex);
	free(link);
}

std_bool ethernet_link_is_up(EthernetLink *link)
{
	std_bool up;

	pthread_mutex_lock(&link->mutex);
	up = net_socket_valid(link->client) ? TRUE : FALSE;
	pthread_mutex_unlock(&link->mutex);
	return up;
}

uint32 ethernet_link_receive(EthernetLink *link, uint8 frame[ETHERNET_FRAME_MAX])
{
	uint32 size = 0U;

	pthread_mutex_lock(&link->mutex);
	if (link->count != 0U) {
		size = link->queue[link->head].size;
		memcpy(frame, link->queue[link->head].data, size);
		link->head = (link->head + 1U) % QUEUE_FRAMES;
		link->count--;
	}
	pthread_mutex_unlock(&link->mutex);
	return size;
}

void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size)
{
	uint8 data[SIZE_BYTES + ETHERNET_FRAME_MAX];
	uint32 total = SIZE_BYTES + size;
	uint32 sent = 0U;

	if (size > ETHERNET_FRAME_MAX) {
		return;
	}
	data[0] = (uint8)(size >> 24U);
	data[1] = (uint8)(size >> 16U);
	data[2] = (uint8)(size >> 8U);
	data[3] = (uint8)size;
	memcpy(&data[SIZE_BYTES], frame, size);
	pthread_mutex_lock(&link->mutex);	/* the thread does not close the client meanwhile */
	while (net_socket_valid(link->client) && (sent < total)) {
		long result = net_send(link->client, &data[sent], total - sent);

		if (result <= 0) {
			break;			/* the thread sees it, too */
		}
		sent += (uint32)result;
	}
	pthread_mutex_unlock(&link->mutex);
}
