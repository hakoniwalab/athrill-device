/*
 * The Shakti UART's line over TCP (DEVICE_CONFIG_ERBIUM_UART_TCP_PORT).
 * Ported unchanged from athrill-target-riscv src/device/peripheral/
 * erbium_uart_tcp.c (only the names and the Std_ReturnType results changed);
 * the listener is opened once per process, so a reset (a rebuilt runtime)
 * keeps the client.
 *
 * Athrill listens on 127.0.0.1:<port> for one client at a time, for example
 * QGroundControl talking MAVLink to PX4. Only the local host can connect.
 *
 * - Receive: a thread accepts the client and copies what it sends into a
 *   ring buffer; the UART takes one byte per character period while its RX
 *   FIFO has room (shakti_uart_tcp_get, called from the device tick). When
 *   the ring is full the thread waits, so no byte is lost.
 * - Transmit: bytes the guest writes are collected (shakti_uart_tcp_put)
 *   and sent from the device thread (shakti_uart_tcp_flush). Without a
 *   client they are dropped, as on an unconnected serial line.
 *
 * The ring has one producer (the thread) and one consumer (the device
 * tick), synchronised with C11 atomics.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "shakti_uart_tcp.h"
#include "net.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>

#define UART_TCP_RING_SIZE 65536U	/* power of two */
#define UART_TCP_TX_SIZE 4096U

static uint8 rx_ring[UART_TCP_RING_SIZE];
static atomic_uint rx_head;	/* next byte to take (consumer) */
static atomic_uint rx_tail;	/* next byte to fill (producer) */
static uint8 tx_buffer[UART_TCP_TX_SIZE];
static uint32 tx_count;
static NetSocket listen_fd = { NET_SOCKET_INVALID_VALUE };
static pthread_mutex_t client_mutex = PTHREAD_MUTEX_INITIALIZER;
static NetSocket client_fd = { NET_SOCKET_INVALID_VALUE };
static std_bool enabled = FALSE;

static void set_client(NetSocket fd)
{
	pthread_mutex_lock(&client_mutex);
	client_fd = fd;
	pthread_mutex_unlock(&client_mutex);
}

static void put_into_ring(const uint8 *data, uint32 size)
{
	uint32 index;
	uint32 tail;

	for (index = 0U; index < size; index++) {
		tail = atomic_load_explicit(&rx_tail, memory_order_relaxed);
		while ((tail - atomic_load_explicit(&rx_head, memory_order_acquire)) >= UART_TCP_RING_SIZE) {
			net_sleep_us(1000);
		}
		rx_ring[tail & (UART_TCP_RING_SIZE - 1U)] = data[index];
		atomic_store_explicit(&rx_tail, tail + 1U, memory_order_release);
	}
}

static void *receive_thread(void *arg)
{
	uint8 buffer[1024];
	long received;
	NetSocket fd;

	(void)arg;
	for (;;) {
		if (net_accept(listen_fd, NET_TCP_NODELAY, &fd) != NET_OK) {
			return NULL;
		}
		printf("UART TCP: client connected\n");
		set_client(fd);
		for (;;) {
			received = net_recv(fd, buffer, sizeof(buffer));
			if (received <= 0) {
				break;
			}
			put_into_ring(buffer, (uint32)received);
		}
		set_client(net_socket_invalid());
		net_close(&fd);
		printf("UART TCP: client disconnected\n");
	}
}

sint32 shakti_uart_tcp_open(uint32 port)
{
	NetAddr a = { NET_LOOPBACK, (uint16_t)port };
	pthread_t thread;
	int err;

	if (net_init() != NET_OK) {
		return -1;
	}
	err = net_tcp_listen(&a, 1, &listen_fd);
	if (err != NET_OK) {
		printf("ERROR: UART TCP: can not listen on 127.0.0.1:%u (%s, os error %d)\n",
			port, net_strerror(err), net_last_os_error());
		return -1;
	}
	err = pthread_create(&thread, NULL, receive_thread, NULL);
	if (err != 0) {
		net_close(&listen_fd);
		printf("ERROR: UART TCP: can not start receive thread (pthread error %d)\n", err);
		return -1;
	}
	(void)pthread_detach(thread);
	enabled = TRUE;
	printf("UART TCP: listening on 127.0.0.1:%u\n", port);
	return 0;
}

std_bool shakti_uart_tcp_enabled(void)
{
	return enabled;
}

std_bool shakti_uart_tcp_pending(void)
{
	return atomic_load_explicit(&rx_head, memory_order_relaxed)
		!= atomic_load_explicit(&rx_tail, memory_order_acquire);
}

std_bool shakti_uart_tcp_get(uint8 *data)
{
	uint32 head = atomic_load_explicit(&rx_head, memory_order_relaxed);

	if (head == atomic_load_explicit(&rx_tail, memory_order_acquire)) {
		return FALSE;
	}
	*data = rx_ring[head & (UART_TCP_RING_SIZE - 1U)];
	atomic_store_explicit(&rx_head, head + 1U, memory_order_release);
	return TRUE;
}

void shakti_uart_tcp_flush(void)
{
	uint32 sent = 0U;
	long result;

	if (tx_count == 0U) {
		return;
	}
	pthread_mutex_lock(&client_mutex);
	while (net_socket_valid(client_fd) && (sent < tx_count)) {
		result = net_send(client_fd, &tx_buffer[sent], tx_count - sent);
		if (result <= 0) {
			break;
		}
		sent += (uint32)result;
	}
	pthread_mutex_unlock(&client_mutex);
	tx_count = 0U;
}

void shakti_uart_tcp_put(uint8 data)
{
	if (tx_count == UART_TCP_TX_SIZE) {
		shakti_uart_tcp_flush();
	}
	tx_buffer[tx_count] = data;
	tx_count++;
}
