/*
 * An Ethernet cable over TCP (ethernet_link.c).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_ETHERNET_LINK_H
#define ATHRILL_DEVICE_ETHERNET_LINK_H

#include "athrill_device_if.h"

#define ETHERNET_FRAME_MAX 1518U	/* with a VLAN tag, without the check sequence */
#define ETHERNET_FRAME_MIN 14U

typedef struct EthernetLink EthernetLink;

/* Listens on 127.0.0.1:port; NULL when it cannot. */
EthernetLink *ethernet_link_open(uint32 port);
void ethernet_link_close(EthernetLink *link);
/* Somebody is at the other end. */
std_bool ethernet_link_is_up(EthernetLink *link);
/* The next frame from the other end; its size, 0 for none. */
uint32 ethernet_link_receive(EthernetLink *link, uint8 frame[ETHERNET_FRAME_MAX]);
/* A frame to the other end; it is lost when nobody is there. */
void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size);

#endif
