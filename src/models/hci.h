/* SPDX-License-Identifier: MIT */
#ifndef HCI_H
#define HCI_H

#include "le_link.h"

typedef struct {
	unsigned identity;
	uint8 address[6];
	uint8 name[248];
	uint8 event_mask[8];
	LeLink le;
	uint8 device_class[3];
	uint8 le_host[2];
	uint8 page_timeout[2];
	uint8 accept_timeout[2];
	uint8 scan_enable;
	uint8 iac[4];
	uint8 page_scan[4];
	uint8 page_type;
} Hci;

typedef struct {
	uint8 status;
	std_bool only_status;		/* Command Status, not Command Complete. What was asked for is an event later. */
	uint8 length;
	uint8 data[251];
} HciReply;

enum {
	HCI_OK = 0,
	HCI_UNKNOWN = 1,
	HCI_NO_CONNECTION = 2,
	HCI_DISALLOWED = 0x0c,
	HCI_INVALID = 0x12
};

std_bool hci_select_chip(Hci *hci, uint32 number);
/* Everything but the identity, the address and the port of le */
void hci_reset(Hci *hci);
/* Does the host want events with this code? */
std_bool hci_event_enabled(const Hci *hci, uint8 code);
void hci_command(Hci *hci, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);
/* Disconnect and Read Remote Version Information */
void hci_link_command(LeLink *link, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);
void hci_le_command(LeLink *link, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);
void hci_state(Hci *hci, const AthrillStateIo *io);

#endif
