/*
 * See stm32_uart_tcp.h. The ring has one producer (the link's thread) and one
 * consumer (the UART's tick), synchronised with C11 atomics.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "stm32_uart_tcp.h"
#include "net.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>

#define UART_COUNT	8U
#define RING_SIZE	65536U	/* power of two */
#define TX_SIZE		4096U

struct UartTcp {
	uint32 number;		/* UART 1 to 8 */
	uint32 port;
	NetSocket listen_fd;
	pthread_mutex_t client_mutex;
	NetSocket client_fd;
	uint8 rx_ring[RING_SIZE];
	atomic_uint rx_head;	/* next byte to take (consumer) */
	atomic_uint rx_tail;	/* next byte to fill (producer) */
	uint8 tx[TX_SIZE];
	uint32 tx_count;
	std_bool open;
};
typedef struct UartTcp UartTcpType;

static UartTcpType links[UART_COUNT];

static void set_client(UartTcpType *l, NetSocket fd)
{
	pthread_mutex_lock(&l->client_mutex);
	l->client_fd = fd;
	pthread_mutex_unlock(&l->client_mutex);
}

static void put_into_ring(UartTcpType *l, const uint8 *data, uint32 size)
{
	uint32 i;
	uint32 tail;

	for (i = 0U; i < size; i++) {
		tail = atomic_load_explicit(&l->rx_tail, memory_order_relaxed);
		while ((tail - atomic_load_explicit(&l->rx_head, memory_order_acquire)) >= RING_SIZE) {
			net_sleep_us(1000);
		}
		l->rx_ring[tail & (RING_SIZE - 1U)] = data[i];
		atomic_store_explicit(&l->rx_tail, tail + 1U, memory_order_release);
	}
}

static void *receive_thread(void *arg)
{
	UartTcpType *l = (UartTcpType *)arg;
	uint8 buffer[1024];
	long received;
	NetSocket fd;

	for (;;) {
		if (net_accept(l->listen_fd, NET_TCP_NODELAY, &fd) != NET_OK) {
			return NULL;
		}
		printf("UART%u TCP: client connected\n", l->number);
		set_client(l, fd);
		for (;;) {
			received = net_recv(fd, buffer, sizeof(buffer));
			if (received <= 0) {
				break;
			}
			put_into_ring(l, buffer, (uint32)received);
		}
		set_client(l, net_socket_invalid());
		net_close(&fd);
		printf("UART%u TCP: client disconnected\n", l->number);
	}
}

static std_bool listen_on(UartTcpType *l)
{
	NetAddr a = { NET_LOOPBACK, (uint16_t)l->port };
	pthread_t thread;
	int err;

	err = net_tcp_listen(&a, 1, &l->listen_fd);
	if (err != NET_OK) {
		printf("ERROR: UART%u TCP: can not listen on 127.0.0.1:%u (%s, os error %d)\n",
			l->number, l->port, net_strerror(err), net_last_os_error());
		return FALSE;
	}
	err = pthread_create(&thread, NULL, receive_thread, l);
	if (err != 0) {
		net_close(&l->listen_fd);
		printf("ERROR: UART%u TCP: can not start receive thread (pthread error %d)\n", l->number, err);
		return FALSE;
	}
	(void)pthread_detach(thread);
	printf("UART%u TCP: listening on 127.0.0.1:%u\n", l->number, l->port);
	return TRUE;
}

static void flush(UartTcpType *l)
{
	uint32 sent = 0U;
	long result;

	if (l->tx_count == 0U) {
		return;
	}
	pthread_mutex_lock(&l->client_mutex);
	while (net_socket_valid(l->client_fd) && (sent < l->tx_count)) {
		result = net_send(l->client_fd, &l->tx[sent], l->tx_count - sent);
		if (result <= 0) {
			break;
		}
		sent += (uint32)result;
	}
	pthread_mutex_unlock(&l->client_mutex);
	l->tx_count = 0U;
}

void stm32_uart_tcp_transmit(UartTcp *link, uint8 data)
{
	UartTcpType *l = link;

	if (l->tx_count == TX_SIZE) {
		flush(l);
	}
	l->tx[l->tx_count] = data;
	l->tx_count++;
}



UartTcp *stm32_uart_tcp_open(uint32 number, uint32 port)
{
	UartTcpType *l;
	if (net_init() != NET_OK) {
		return NULL;
	}
	if (number == 0U || number > UART_COUNT || port == 0U) {
		return NULL;
	}
	l = &links[number - 1U];
	if (l->open) {
		return (l->port == port) ? l : NULL;
	}
	l->open = TRUE;
	l->number = number;
	l->port = port;
	l->listen_fd = net_socket_invalid();
	l->client_fd = net_socket_invalid();
	(void)pthread_mutex_init(&l->client_mutex, NULL);
	atomic_init(&l->rx_head, 0U);
	atomic_init(&l->rx_tail, 0U);
	l->tx_count = 0U;
	if (!listen_on(l)) {
		l->port = 0U;
		return NULL;
	}
	return l;
}

void stm32_uart_tcp_poll(UartTcp *link, sint32 (*send)(void *context, uint8 data), void *context)
{
	UartTcpType *l = link;
	uint32 head;
	head = atomic_load_explicit(&l->rx_head, memory_order_relaxed);
	while (head != atomic_load_explicit(&l->rx_tail, memory_order_acquire)) {
		if (send(context, l->rx_ring[head & (RING_SIZE - 1U)]) != 0) {
			break;	/* the UART's queue is full: the rest waits in the ring */
		}
		head++;
	}
	atomic_store_explicit(&l->rx_head, head, memory_order_release);
	flush(l);
}
