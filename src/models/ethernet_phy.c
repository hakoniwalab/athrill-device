/*
 * An Ethernet PHY for 10, 100 and 1000 Mbit/s: the registers of IEEE 802.3
 * clause 22, and those that Broadcom's PHYs have beside them (the BCM54213PE of
 * a Raspberry Pi 5), as far as BSD's drivers describe them. The other end offers
 * everything with full duplex, and the two agree at once.
 *
 * Specification: docs/design/state/cadence-gem.md, lines Y and L.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_phy.h"

#include <string.h>

#define CONTROL 0U
#define CONTROL_RESET 0x8000U
#define CONTROL_SPEED_100 0x2000U
#define CONTROL_NEGOTIATE 0x1000U
#define CONTROL_POWER_DOWN 0x0800U
#define CONTROL_ISOLATE 0x0400U
#define CONTROL_RESTART 0x0200U
#define CONTROL_FULL_DUPLEX 0x0100U
#define CONTROL_SPEED_1000 0x0040U
#define CONTROL_AT_RESET 0x1140U
#define STATUS 1U
#define STATUS_ABLE 0x7949U		/* 10 and 100 Mbit/s, negotiation, register 15 */
#define STATUS_NEGOTIATED 0x0020U
#define STATUS_LINK 0x0004U
#define ID_HIGH 2U
#define ID_LOW 3U
#define ADVERTISE 4U
#define ADVERTISE_AT_RESET 0x01E1U
#define PARTNER 5U
#define PARTNER_OFFERS 0x41E1U
#define EXPANSION 6U
#define PARTNER_NEGOTIATES 0x0001U
#define CONTROL_1000 9U
#define CONTROL_1000_AT_RESET 0x0300U
#define ADVERTISE_1000_FULL 0x0200U
#define STATUS_1000 10U
#define STATUS_1000_GOOD 0x3800U	/* both receivers, the partner has full duplex */
#define MMD_DATA 14U
#define EXTENDED_STATUS 15U
#define ABLE_1000 0x3000U
/* Broadcom's */
#define FIRST_COUNTER 17U
#define EXPANSION_DATA 21U
#define AUX_CONTROL 24U
#define AUX_SELECT 7U			/* the shadow that also chooses which one is read */
#define SHADOW_WRITE 0x8000U
#define AUX_STATUS 25U
#define AUX_STATUS_GOOD 0xE014U
#define INTERRUPT_STATUS 26U
#define SHADOW 28U

/* As AUX_STATUS has them; 0: none */
enum { WAY_10_HALF = 1, WAY_10_FULL, WAY_100_HALF, WAY_100_FULL = 5, WAY_1000_HALF, WAY_1000_FULL };

static uint32 way_of(const EthernetPhy *phy)
{
	uint32 control = phy->registers[CONTROL];
	uint32 offered = phy->registers[ADVERTISE];
	std_bool full = ((control & CONTROL_FULL_DUPLEX) != 0U) ? TRUE : FALSE;

	if ((control & CONTROL_NEGOTIATE) != 0U) {
		if ((phy->registers[CONTROL_1000] & ADVERTISE_1000_FULL) != 0U) {
			return WAY_1000_FULL;
		}
		if ((offered & 0x0100U) != 0U) {
			return WAY_100_FULL;
		}
		if ((offered & 0x0080U) != 0U) {
			return WAY_100_HALF;
		}
		if ((offered & 0x0040U) != 0U) {
			return WAY_10_FULL;
		}
		return ((offered & 0x0020U) != 0U) ? WAY_10_HALF : 0U;
	}
	switch (control & (CONTROL_SPEED_1000 | CONTROL_SPEED_100)) {
	case CONTROL_SPEED_1000:
		return full ? WAY_1000_FULL : WAY_1000_HALF;
	case CONTROL_SPEED_100:
		return full ? WAY_100_FULL : WAY_100_HALF;
	case 0U:
		return full ? WAY_10_FULL : WAY_10_HALF;
	default:
		return 0U;
	}
}

std_bool ethernet_phy_is_up(const EthernetPhy *phy)
{
	return (phy->cable && ((phy->registers[CONTROL] & (CONTROL_POWER_DOWN | CONTROL_ISOLATE)) == 0U) &&
	        (way_of(phy) != 0U)) ? TRUE : FALSE;
}

/* The cable stays as it is. */
void ethernet_phy_reset(EthernetPhy *phy)
{
	memset(phy->registers, 0, sizeof(phy->registers));
	memset(phy->aux, 0, sizeof(phy->aux));
	memset(phy->shadow, 0, sizeof(phy->shadow));
	phy->registers[CONTROL] = CONTROL_AT_RESET;
	phy->registers[ADVERTISE] = ADVERTISE_AT_RESET;
	phy->registers[CONTROL_1000] = CONTROL_1000_AT_RESET;
	phy->aux_select = 0U;
	phy->shadow_select = 0U;
	phy->link_lost = FALSE;
}

void ethernet_phy_set_cable(EthernetPhy *phy, std_bool cable)
{
	std_bool was_up = ethernet_phy_is_up(phy);

	phy->cable = cable;
	if (was_up && !ethernet_phy_is_up(phy)) {
		phy->link_lost = TRUE;
	}
}

uint16 ethernet_phy_read(EthernetPhy *phy, uint32 number)
{
	std_bool up = ethernet_phy_is_up(phy);
	uint32 value;

	switch (number) {
	case STATUS:
		value = STATUS_ABLE;
		if (up) {
			value |= STATUS_NEGOTIATED | (phy->link_lost ? 0U : STATUS_LINK);
		}
		phy->link_lost = FALSE;
		return (uint16)value;
	case ID_HIGH:
		return (uint16)(phy->id >> 16U);
	case ID_LOW:
		return (uint16)phy->id;
	case EXTENDED_STATUS:
		return ABLE_1000;
	case PARTNER:
		return up ? PARTNER_OFFERS : 0U;
	case EXPANSION:
		return up ? PARTNER_NEGOTIATES : 0U;
	case STATUS_1000:
		return up ? STATUS_1000_GOOD : 0U;
	case AUX_STATUS:
		return up ? (uint16)(AUX_STATUS_GOOD | (way_of(phy) << 8U)) : 0U;
	case AUX_CONTROL:
		return (uint16)(phy->aux[phy->aux_select] | phy->aux_select);
	case SHADOW:
		return (uint16)((phy->shadow_select << 10U) | phy->shadow[phy->shadow_select]);
	default:
		return phy->registers[number % ETHERNET_PHY_REGISTERS];
	}
}

static void write_control(EthernetPhy *phy, uint16 value)
{
	if ((value & CONTROL_RESET) != 0U) {
		ethernet_phy_reset(phy);
		return;
	}
	if (((value & CONTROL_RESTART) != 0U) && ethernet_phy_is_up(phy)) {
		phy->link_lost = TRUE;
	}
	phy->registers[CONTROL] = value & (uint16)~CONTROL_RESTART;
}

static void write_aux(EthernetPhy *phy, uint16 value)
{
	if (((value & AUX_SELECT) == AUX_SELECT) && ((value & SHADOW_WRITE) == 0U)) {
		phy->aux_select = ((uint32)value >> 12U) & 7U;
	} else {
		phy->aux[value & 7U] = value & 0x7FF8U;
	}
}

void ethernet_phy_write(EthernetPhy *phy, uint32 number, uint16 value)
{
	std_bool was_up = ethernet_phy_is_up(phy);

	switch (number) {
	case CONTROL:
		write_control(phy, value);
		break;
	case AUX_CONTROL:
		write_aux(phy, value);
		break;
	case SHADOW:
		phy->shadow_select = ((uint32)value >> 10U) & 31U;
		if ((value & SHADOW_WRITE) != 0U) {
			phy->shadow[phy->shadow_select] = value & 0x03FFU;
		}
		break;
	case STATUS:
	case ID_HIGH:
	case ID_LOW:
	case PARTNER:
	case EXPANSION:
	case STATUS_1000:
	case MMD_DATA:
	case EXTENDED_STATUS:
	case AUX_STATUS:
	case INTERRUPT_STATUS:
		break;
	default:
		if ((number < FIRST_COUNTER) || (number > EXPANSION_DATA)) {
			phy->registers[number % ETHERNET_PHY_REGISTERS] = value;
		}
		break;
	}
	if (was_up && !ethernet_phy_is_up(phy)) {
		phy->link_lost = TRUE;
	}
}

void ethernet_phy_state(EthernetPhy *phy, const AthrillStateIo *io)
{
	uint32 i;

	for (i = 0U; i < ETHERNET_PHY_REGISTERS; i++) {
		ATHRILL_STATE_U16(io, phy, registers[i], UINT16_MAX);
	}
	for (i = 0U; i < ETHERNET_PHY_AUX; i++) {
		ATHRILL_STATE_U16(io, phy, aux[i], UINT16_MAX);
	}
	ATHRILL_STATE_U32(io, phy, aux_select, ETHERNET_PHY_AUX - 1U);
	for (i = 0U; i < ETHERNET_PHY_SHADOWS; i++) {
		ATHRILL_STATE_U16(io, phy, shadow[i], UINT16_MAX);
	}
	ATHRILL_STATE_U32(io, phy, shadow_select, ETHERNET_PHY_SHADOWS - 1U);
	ATHRILL_STATE_BOOL(io, phy, cable);
	ATHRILL_STATE_BOOL(io, phy, link_lost);
}
