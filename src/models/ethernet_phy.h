/*
 * An Ethernet PHY on MDIO, for the model of a MAC (ethernet_phy.c).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_ETHERNET_PHY_H
#define ATHRILL_DEVICE_ETHERNET_PHY_H

#include "athrill_device_if.h"
#include "athrill_state.h"

#define ETHERNET_PHY_REGISTERS 32U
#define ETHERNET_PHY_AUX 8U
#define ETHERNET_PHY_SHADOWS 32U

/* A part of the MAC's own state. The MAC sets id, all else is of the PHY. */
typedef struct {
	uint32 id;			/* registers 2 and 3 */
	uint16 registers[ETHERNET_PHY_REGISTERS];
	uint16 aux[ETHERNET_PHY_AUX];
	uint32 aux_select;
	uint16 shadow[ETHERNET_PHY_SHADOWS];
	uint32 shadow_select;
	std_bool cable;			/* somebody is at the other end */
	std_bool link_lost;		/* since the last read of the status */
} EthernetPhy;

void ethernet_phy_reset(EthernetPhy *phy);
uint16 ethernet_phy_read(EthernetPhy *phy, uint32 number);
void ethernet_phy_write(EthernetPhy *phy, uint32 number, uint16 value);
void ethernet_phy_set_cable(EthernetPhy *phy, std_bool cable);
/* Frames pass. */
std_bool ethernet_phy_is_up(const EthernetPhy *phy);
void ethernet_phy_state(EthernetPhy *phy, const AthrillStateIo *io);

#endif
