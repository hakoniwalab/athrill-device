/* SPDX-License-Identifier: MIT */
#ifndef HCI_H
#define HCI_H

#include "athrill_device_if.h"

typedef struct {
	uint8 event_mask[8];
	uint8 random_address[6];
} HciLe;

typedef struct {
	uint8 address[6];
	uint8 name[248];
	uint8 event_mask[8];
	HciLe le;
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
	uint8 length;
	uint8 data[251];
} HciReply;

enum {
	HCI_OK = 0,
	HCI_UNKNOWN = 1,
	HCI_DISALLOWED = 0x0c,
	HCI_INVALID = 0x12
};

void hci_reset(Hci *hci);
void hci_command(Hci *hci, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);
void hci_le_command(HciLe *le, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);

#endif
