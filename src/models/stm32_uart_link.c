/*
 * Parse STM32 UART host link values without using sockets.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "stm32_uart_link.h"

#include <stdio.h>

static int read_decimal(const char **text, uint32_t maximum, uint32_t *number)
{
	const char *p = *text;
	uint32_t value = 0U;

	while (*p >= '0' && *p <= '9') {
		value = value * 10U + (uint32_t)(*p - '0');
		if (value > maximum) {
			return -1;
		}
		p++;
	}
	if (p == *text) {
		return -1;
	}
	*text = p;
	*number = value;
	return 0;
}

static int read_port(const char *text, uint32_t minimum, uint16_t *port)
{
	uint32_t value;

	if (read_decimal(&text, 65535U, &value) != 0 || value < minimum || *text != '\0') {
		return -1;
	}
	*port = (uint16_t)value;
	return 0;
}

static int read_destination(const char *text, Stm32UartLinkDestination *destination)
{
	const char *p = text;
	size_t i;

	for (i = 0U; i < sizeof(destination->address); i++) {
		const char *start = p;
		uint32_t octet;
		char separator = (i == 3U) ? '@' : '.';

		if (read_decimal(&p, 255U, &octet) != 0 ||
		    (start[0] == '0' && p - start > 1) || *p != separator) {
			return -1;
		}
		destination->address[i] = (uint8_t)octet;
		p++;
	}
	return read_port(p, 1U, &destination->port);
}

int stm32_uart_link_parse(const Stm32UartLinkValues *values,
	unsigned int number, Stm32UartLink *link, char *error, size_t error_size)
{
	unsigned int peer;

	*link = (Stm32UartLink){0};
	if (error == NULL) {
		error_size = 0U;
	}
	for (peer = 0U; peer < STM32_UART_LINK_MAX_DESTINATIONS && values->udp_peers[peer] == NULL; peer++) {
	}
	if (values->tcp_port != NULL) {
		if (peer < STM32_UART_LINK_MAX_DESTINATIONS || values->udp_listen_port != NULL) {
			(void)snprintf(error, error_size, "set either " STM32_UART_TCP_PORT_KEY
				" or DEVICE_CONFIG_STM32_UART%u_UDP_PEER_<k>, not both", number, number);
			return -1;
		}
		if (read_port(values->tcp_port, 0U, &link->tcp_port) != 0) {
			(void)snprintf(error, error_size, STM32_UART_TCP_PORT_KEY
				": expected a decimal port from 0 to 65535", number);
			return -1;
		}
		link->kind = link->tcp_port == 0U ? STM32_UART_LINK_NONE : STM32_UART_LINK_TCP;
		return 0;
	}
	for (; peer < STM32_UART_LINK_MAX_DESTINATIONS; peer++) {
		if (values->udp_peers[peer] == NULL) {
			continue;
		}
		if (peer != link->udp_destination_count) {
			(void)snprintf(error, error_size, STM32_UART_UDP_PEER_KEY
				": missing " STM32_UART_UDP_PEER_KEY, number, peer + 1U,
				number, (unsigned int)link->udp_destination_count + 1U);
			return -1;
		}
		if (read_destination(values->udp_peers[peer], &link->udp_destinations[peer]) != 0) {
			(void)snprintf(error, error_size, STM32_UART_UDP_PEER_KEY
				": expected dotted IPv4@port with a decimal port from 1 to 65535",
				number, peer + 1U);
			return -1;
		}
		link->udp_destination_count++;
	}
	if (values->udp_listen_port != NULL) {
		if (link->udp_destination_count == 0U) {
			(void)snprintf(error, error_size, STM32_UART_UDP_LISTEN_PORT_KEY
				": requires " STM32_UART_UDP_PEER_KEY, number, number, 1U);
			return -1;
		}
		if (read_port(values->udp_listen_port, 1U, &link->udp_listen_port) != 0) {
			(void)snprintf(error, error_size, STM32_UART_UDP_LISTEN_PORT_KEY
				": expected a decimal port from 1 to 65535", number);
			return -1;
		}
	}
	link->kind = link->udp_destination_count == 0U ? STM32_UART_LINK_NONE : STM32_UART_LINK_UDP;
	return 0;
}

int stm32_uart_link_apply_index(Stm32UartLink *link, uint32_t index)
{
	uint16_t *port = link->kind == STM32_UART_LINK_TCP ? &link->tcp_port : &link->udp_listen_port;
	if (*port == 0U) {
		return 0;
	}
	if (index > (uint32_t)UINT16_MAX - *port) {
		return -1;
	}
	*port = (uint16_t)(*port + index);
	return 0;
}
