/*
 * Host configuration for an STM32 UART link.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_STM32_UART_LINK_H
#define ATHRILL_DEVICE_STM32_UART_LINK_H

#include <stddef.h>
#include <stdint.h>

#define STM32_UART_LINK_MAX_DESTINATIONS 8U

#define STM32_UART_TCP_PORT_KEY "DEVICE_CONFIG_STM32_UART%u_TCP_PORT"
#define STM32_UART_UDP_PEER_KEY "DEVICE_CONFIG_STM32_UART%u_UDP_PEER_%u"
#define STM32_UART_UDP_LISTEN_PORT_KEY "DEVICE_CONFIG_STM32_UART%u_UDP_LISTEN_PORT"

typedef struct {
	const char *tcp_port;
	const char *udp_peers[STM32_UART_LINK_MAX_DESTINATIONS];
	const char *udp_listen_port;
} Stm32UartLinkValues;

typedef enum {
	STM32_UART_LINK_NONE,
	STM32_UART_LINK_TCP,
	STM32_UART_LINK_UDP
} Stm32UartLinkKind;

typedef struct {
	uint8_t address[4];	/* IPv4 octets in dotted order */
	uint16_t port;
} Stm32UartLinkDestination;

typedef struct {
	Stm32UartLinkKind kind;
	uint16_t tcp_port;
	Stm32UartLinkDestination udp_destinations[STM32_UART_LINK_MAX_DESTINATIONS];
	size_t udp_destination_count;
	uint16_t udp_listen_port;	/* 0 when omitted */
} Stm32UartLink;

/* NULL text means the key is absent. Athrill splits configuration lines at
 * spaces, commas and colons, so values must contain none of them.
 * _TCP_PORT is decimal (0 disables the link). _UDP_PEER_<k> is IPv4@port,
 * with consecutive keys from 1 to 8 and no leading zeros in IPv4 octets.
 * _UDP_LISTEN_PORT is optional and requires a peer. UDP ports are decimal
 * from 1 to 65535. TCP and UDP keys are mutually exclusive.
 * Returns 0 with a parsed link, or -1 with a diagnostic naming the key(s)
 * for the given UART number if an error buffer is provided. */
int stm32_uart_link_parse(const Stm32UartLinkValues *values,
	unsigned int number, Stm32UartLink *link, char *error, size_t error_size);

/* Offset only configured local ports. Zero retains its existing meaning. */
int stm32_uart_link_apply_index(Stm32UartLink *link, uint32_t index);

#endif
