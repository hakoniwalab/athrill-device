/*
 * A UART line over UDP (DEVICE_CONFIG_STM32_UART<n>_UDP_PEER_<k>).
 * Each flush sends one datagram to each peer. One socket handles both
 * directions because peers reply to the source port. Windows Firewall asks
 * once when the socket binds to 0.0.0.0 for a non-loopback peer.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_STM32_UART_UDP_H
#define ATHRILL_DEVICE_STM32_UART_UDP_H

#include "athrill_device_if.h"
#include "stm32_uart_link.h"

typedef struct UartUdp UartUdp;

/* Returns the existing link
 * for the same settings, or NULL if the link cannot be opened. */
UartUdp *stm32_uart_udp_open(UartUdp *existing, uint32 number, const Stm32UartLink *link);
void stm32_uart_udp_close(UartUdp *link);
/* Buffer a byte from the UART and flush when the buffer fills. */
void stm32_uart_udp_transmit(UartUdp *link, uint8 data);
/* Deliver received bytes until send returns nonzero. Flush the output when
 * no byte has been transmitted for quiet_clocks of guest time up to now. */
void stm32_uart_udp_poll(UartUdp *link, sint32 (*send)(void *context, uint8 data), void *context,
	uint64 now, uint64 quiet_clocks);
/* The local port peers can reply to. */
int stm32_uart_udp_local_port(const UartUdp *link);

#endif
