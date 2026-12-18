/*
 * See stm32_uart_udp.h. The ring has one producer (the link's thread) and one
 * consumer (the UART's tick), synchronised with C11 atomics.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "stm32_uart_udp.h"
#include "net.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define UART_COUNT	8U
#define RING_SIZE	65536U	/* power of two */
#define TX_SIZE		4096U
#define RX_SIZE		2048U
#define ADDR_TEXT_SIZE	32U

struct UartUdp {
	uint32 number;
	NetSocket socket;
	NetAddr bound;
	uint16_t listen_port;	/* the configured port, which may be zero */
	NetAddr destinations[STM32_UART_LINK_MAX_DESTINATIONS];
	size_t destination_count;
	std_bool send_failed[STM32_UART_LINK_MAX_DESTINATIONS];
	uint8 rx_ring[RING_SIZE];
	atomic_uint rx_head;	/* next byte to take (consumer) */
	atomic_uint rx_tail;	/* next byte to fill (producer) */
	uint8 tx[TX_SIZE];
	uint32 tx_count;
	uint32 tx_count_at_poll;	/* tx_count when the last poll ended */
	uint64 last_tx_clock;	/* guest clock of the last poll that saw new bytes */
	atomic_bool stop;
	pthread_t thread;
};

static void put_into_ring(UartUdp *l, const uint8 *data, uint32 size)
{
	uint32 i;
	uint32 tail;

	for (i = 0U; i < size; i++) {
		tail = atomic_load_explicit(&l->rx_tail, memory_order_relaxed);
		while ((tail - atomic_load_explicit(&l->rx_head, memory_order_acquire)) >= RING_SIZE) {
			if (atomic_load_explicit(&l->stop, memory_order_relaxed)) {
				return;
			}
			net_sleep_us(1000);
		}
		l->rx_ring[tail & (RING_SIZE - 1U)] = data[i];
		atomic_store_explicit(&l->rx_tail, tail + 1U, memory_order_release);
	}
}

static void *receive_thread(void *arg)
{
	UartUdp *l = arg;
	uint8 buffer[RX_SIZE];
	NetAddr from;
	std_bool warned = FALSE;

	while (!atomic_load_explicit(&l->stop, memory_order_relaxed)) {
		int ready = net_wait_readable(l->socket, 10U);
		if (ready == -NET_ETIMEDOUT) {
			continue;
		}
		if (ready != 1) {
			net_sleep_us(1000);
			continue;
		}
		int truncated = 0;
		long received = net_recvfrom(l->socket, buffer, sizeof(buffer), &from, &truncated);
		if (received < 0) {
			net_sleep_us(1000);
			continue;
		}
		if (truncated && !warned) {
			printf("UART%u UDP: a datagram was longer than %u bytes and was cut\n",
				l->number, RX_SIZE);
			warned = TRUE;
		}
		if (received > 0) {
			put_into_ring(l, buffer, (uint32)received);
		}
	}
	return NULL;
}

static NetAddr destination_addr(const Stm32UartLinkDestination *destination)
{
	const uint8_t *octets = destination->address;
	NetAddr addr = {
		((uint32_t)octets[0] << 24) | ((uint32_t)octets[1] << 16) |
		((uint32_t)octets[2] << 8) | (uint32_t)octets[3],
		destination->port
	};
	return addr;
}

static std_bool same_settings(const UartUdp *l, const Stm32UartLink *link)
{
	size_t i;

	if (l->listen_port != link->udp_listen_port ||
	    l->destination_count != link->udp_destination_count) {
		return FALSE;
	}
	for (i = 0U; i < l->destination_count; i++) {
		NetAddr addr = destination_addr(&link->udp_destinations[i]);
		if (l->destinations[i].ip != addr.ip || l->destinations[i].port != addr.port) {
			return FALSE;
		}
	}
	return TRUE;
}

static std_bool start_link(UartUdp *l, const Stm32UartLink *link)
{
	char address[ADDR_TEXT_SIZE];
	char peers[STM32_UART_LINK_MAX_DESTINATIONS * ADDR_TEXT_SIZE + 1U] = "";
	char *next = peers;
	size_t i;
	int err;

	l->listen_port = link->udp_listen_port;
	l->bound = (NetAddr){ NET_LOOPBACK, l->listen_port };
	l->destination_count = link->udp_destination_count;
	for (i = 0U; i < l->destination_count; i++) {
		l->destinations[i] = destination_addr(&link->udp_destinations[i]);
		if (link->udp_destinations[i].address[0] != 127U) {
			l->bound.ip = NET_ANY;
		}
	}
	err = net_udp_open(&l->bound, &l->socket);
	net_addr_format(&l->bound, address, sizeof(address));
	if (err != NET_OK) {
		printf("ERROR: UART%u UDP: can not bind %s (%s, os error %d)\n",
			l->number, address, net_strerror(err), net_last_os_error());
		return FALSE;
	}
	(void)net_set_rcvbuf(l->socket, 256 * 1024);
	atomic_init(&l->rx_head, 0U);
	atomic_init(&l->rx_tail, 0U);
	err = pthread_create(&l->thread, NULL, receive_thread, l);
	if (err != 0) {
		net_close(&l->socket);
		printf("ERROR: UART%u UDP: can not start receive thread (pthread error %d)\n", l->number, err);
		return FALSE;
	}
	for (i = 0U; i < l->destination_count; i++) {
		*next++ = ' ';
		net_addr_format(&l->destinations[i], next, ADDR_TEXT_SIZE);
		next += strlen(next);
	}
	printf("UART%u UDP: bound %s, sending to%s\n", l->number, address, peers);
	return TRUE;
}

UartUdp *stm32_uart_udp_open(UartUdp *existing, uint32 number, const Stm32UartLink *link)
{
	UartUdp *l;

	if (net_init() != NET_OK) {
		return NULL;
	}
	if (number == 0U || number > UART_COUNT || link == NULL ||
	    link->kind != STM32_UART_LINK_UDP || link->udp_destination_count == 0U ||
	    link->udp_destination_count > STM32_UART_LINK_MAX_DESTINATIONS) {
		return NULL;
	}
	if (existing != NULL) {
		return existing->number == number && same_settings(existing, link) ? existing : NULL;
	}
	l = calloc(1U, sizeof(*l));
	if (l == NULL) {
		return NULL;
	}
	l->number = number;
	l->socket = net_socket_invalid();
	atomic_init(&l->stop, 0);
	if (!start_link(l, link)) {
		free(l);
		return NULL;
	}
	return l;
}

void stm32_uart_udp_close(UartUdp *link)
{
	if (link == NULL) {
		return;
	}
	atomic_store_explicit(&link->stop, 1, memory_order_relaxed);
	(void)pthread_join(link->thread, NULL);
	net_close(&link->socket);
	free(link);
}

static void flush(UartUdp *l)
{
	size_t i;

	if (l->tx_count == 0U) {
		return;
	}
	for (i = 0U; i < l->destination_count; i++) {
		const NetAddr *to = &l->destinations[i];
		long result = net_sendto(l->socket, l->tx, l->tx_count, to);
		if (result >= 0) {
			l->send_failed[i] = FALSE;
		}
		else if (!l->send_failed[i]) {
			char address[ADDR_TEXT_SIZE];
			net_addr_format(to, address, sizeof(address));
			printf("UART%u UDP: can not send to %s (%s, os error %d)\n",
				l->number, address, net_strerror((int)result), net_last_os_error());
			l->send_failed[i] = TRUE;
		}
	}
	l->tx_count = 0U;
	l->tx_count_at_poll = 0U;
}

void stm32_uart_udp_transmit(UartUdp *link, uint8 data)
{
	link->tx[link->tx_count] = data;
	link->tx_count++;
	if (link->tx_count == TX_SIZE) {
		flush(link);
	}
}

void stm32_uart_udp_poll(UartUdp *link, sint32 (*send)(void *context, uint8 data), void *context,
	uint64 now, uint64 quiet_clocks)
{
	uint32 head = atomic_load_explicit(&link->rx_head, memory_order_relaxed);
	while (head != atomic_load_explicit(&link->rx_tail, memory_order_acquire)) {
		if (send(context, link->rx_ring[head & (RING_SIZE - 1U)]) != 0) {
			break;	/* the UART's queue is full: the rest waits in the ring */
		}
		head++;
	}
	atomic_store_explicit(&link->rx_head, head, memory_order_release);
	/*
	 * Send what the guest wrote once the line goes quiet: when no byte has
	 * come for quiet_clocks of guest time. A MAVLink packet then leaves as
	 * one datagram instead of one datagram per byte. The decision uses the
	 * guest clock only, so the same guest output gives the same datagram
	 * boundaries.
	 */
	if (link->tx_count != link->tx_count_at_poll) {
		link->last_tx_clock = now;
	}
	else if ((now - link->last_tx_clock) >= quiet_clocks) {
		flush(link);
	}
	link->tx_count_at_poll = link->tx_count;
}

int stm32_uart_udp_local_port(const UartUdp *link)
{
	return link->bound.port;
}
