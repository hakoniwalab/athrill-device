/* Bluetooth Core, Vol 4 Part E. HCI parameters are little endian.
 * SPDX-License-Identifier: MIT
 */
#include "hci.h"

#include <stdio.h>
#include <string.h>

static const struct {
	uint32 number;
	char name[11];
	uint8 version[8];
	uint8 vendor, features;	/* the first bytes of the answers to 0xfc79 and 0xfc6e */
} identities[] = {
	{43430U, "BCM43430A1", {6U, 0U, 0x10U, 6U, 15U, 0U, 9U, 0x22U}, 0x42U, 0U},
	{43455U, "BCM4345C0", {7U, 0U, 0U, 7U, 15U, 0U, 0x19U, 0x61U}, 0x6bU, 0x2fU}
};

std_bool hci_select_chip(Hci *hci, uint32 number)
{
	for (unsigned i = 0U; i < sizeof(identities) / sizeof(identities[0]); i++) {
		if (identities[i].number == number) {
			hci->identity = i;
			return TRUE;
		}
	}
	return FALSE;
}

void hci_reset(Hci *hci)
{
	const unsigned identity = hci->identity;
	const LeLink le = hci->le;
	uint8 address[6];

	memcpy(address, hci->address, sizeof(address));
	memset(hci, 0, sizeof(*hci));
	hci->identity = identity;
	memcpy(hci->address, address, sizeof(address));
	hci->le = le;
	memcpy(hci->le.public_address, address, sizeof(address));
	le_link_reset(&hci->le);
	memcpy(hci->event_mask, (uint8[]){0xff, 0xff, 0xff, 0xff, 0xff, 0x1f}, 6);
	memcpy(hci->name, identities[identity].name, sizeof(identities[identity].name));
	hci->page_timeout[1] = 0x20U;
	memcpy(hci->accept_timeout, (uint8[]){0x00, 0x1f}, 2);
	memcpy(hci->iac, (uint8[]){1, 0x33, 0x8b, 0x9e}, 4);
	memcpy(hci->page_scan, (uint8[]){0, 8, 0x12, 0}, 4);
}

/* The mask has no bit for Command Complete, Command Status and Number Of Completed Packets (Vol 4 Part E, 7.3.1). */
std_bool hci_event_enabled(const Hci *hci, uint8 code)
{
	const uint32 bit = code - 1U;

	if (code == 0x0eU || code == 0x0fU || code == 0x13U) {
		return TRUE;
	}
	return bit < 64U && (hci->event_mask[bit / 8U] & (1U << (bit % 8U))) != 0U;
}

static void read_value(HciReply *reply, const uint8 *value, uint8 length)
{
	reply->length = length;
	memcpy(reply->data, value, length);
}

static void write_value(HciReply *reply, uint8 *value, uint8 size, const uint8 *data, uint8 length)
{
	if (length != size) {
		reply->status = HCI_INVALID;
		return;
	}
	memcpy(value, data, size);
}

static void information(Hci *hci, uint16 opcode, HciReply *reply)
{
	static const uint8 commands[64] = {
		[0] = 0x20,	/* Disconnect */
		[2] = 0x80,	/* remote version */
		[5] = 0xc0,	/* Set Event Mask, Reset */
		[6] = 0x01,	/* Set Event Filter */
		[7] = 0xff,	/* local name, timeouts, scan enable */
		[8] = 0x03,	/* page scan activity */
		[9] = 0x07,	/* device class, read voice setting */
		[11] = 0x70,	/* inquiry access codes */
		[13] = 0x03,	/* page scan type */
		[14] = 0xb8,	/* version, commands, features, buffer size */
		[15] = 0x02,	/* address */
		[24] = 0x60,	/* LE host support */
		[25] = 0xf7,	/* LE mask, buffer, features, random address, advertising */
		[26] = 0x7f,	/* LE advertising, scanning, connecting, filter accept list size */
		[27] = 0xa4,	/* LE connection update, remote features, Rand */
		[28] = 0x08,	/* LE states */
	};
	static const uint8 features[8] = {[4] = 0x60};	/* LE; no BR/EDR, though the real chip has it */
	static const uint8 buffers[] = {0xfb, 0, 0, 1, 0, 0, 0};

	switch (opcode) {
	case 0x1001:
		read_value(reply, identities[hci->identity].version, sizeof(identities[0].version));
		break;
	case 0x1002:
		read_value(reply, commands, sizeof(commands));
		break;
	case 0x1003:
		read_value(reply, features, sizeof(features));
		break;
	case 0x1005:
		read_value(reply, buffers, sizeof(buffers));
		break;
	case 0x1009:
		read_value(reply, hci->address, sizeof(hci->address));
		break;
	case 0xfc79:
		reply->length = 6U;
		reply->data[0] = identities[hci->identity].vendor;
		break;
	case 0xfc6e:
		reply->length = 8U;
		reply->data[0] = identities[hci->identity].features;
		break;
	default:
		reply->status = HCI_UNKNOWN;
	}
}

static void configure(Hci *hci, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	switch (opcode) {
	case 0x0c01:
		write_value(reply, hci->event_mask, 8, data, length);
		break;
	case 0x0c05:
		if (length != 1U || data[0] != 0U) {
			reply->status = HCI_INVALID;
		}
		break;
	case 0x0c13:
		write_value(reply, hci->name, sizeof(hci->name), data, length);
		break;
	case 0x0c16:
		write_value(reply, hci->accept_timeout, 2, data, length);
		break;
	case 0x0c18:
		write_value(reply, hci->page_timeout, 2, data, length);
		break;
	case 0x0c1a:
		if (length != 1U || data[0] > 3U) {
			reply->status = HCI_INVALID;
			return;
		}
		hci->scan_enable = data[0];
		break;
	case 0x0c24:
		write_value(reply, hci->device_class, 3, data, length);
		break;
	case 0x0c1c:
		write_value(reply, hci->page_scan, 4, data, length);
		break;
	case 0x0c3a:
		if (length != 4U || data[0] != 1U) {
			reply->status = HCI_INVALID;
			return;
		}
		write_value(reply, hci->iac, 4, data, length);
		break;
	case 0x0c47:
		if (length != 1U || data[0] > 1U) {
			reply->status = HCI_INVALID;
			return;
		}
		hci->page_type = data[0];
		break;
	case 0x0c6d:
		if (length != 2U || data[0] > 1U || data[1] > 1U) {
			reply->status = HCI_INVALID;
			return;
		}
		write_value(reply, hci->le_host, 2, data, length);
		break;
	default:
		reply->status = HCI_UNKNOWN;
	}
}

static void query(Hci *hci, uint16 opcode, HciReply *reply)
{
	switch (opcode) {
	case 0x0c14:
		read_value(reply, hci->name, sizeof(hci->name));
		break;
	case 0x0c15:
		read_value(reply, hci->accept_timeout, 2);
		break;
	case 0x0c17:
		read_value(reply, hci->page_timeout, 2);
		break;
	case 0x0c19:
		read_value(reply, &hci->scan_enable, 1);
		break;
	case 0x0c23:
		read_value(reply, hci->device_class, 3);
		break;
	case 0x0c25:
		read_value(reply, (uint8[]){0x60, 0}, 2);
		break;
	case 0x0c1b:
		read_value(reply, hci->page_scan, 4);
		break;
	case 0x0c38:
		read_value(reply, (uint8[]){1}, 1);
		break;
	case 0x0c39:
		read_value(reply, hci->iac, 4);
		break;
	case 0x0c46:
		read_value(reply, &hci->page_type, 1);
		break;
	case 0x0c6c:
		read_value(reply, hci->le_host, 2);
		break;
	default:
		information(hci, opcode, reply);
	}
}

void hci_command(Hci *hci, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	memset(reply, 0, sizeof(*reply));
	switch (opcode) {
	case 0x0c03:
		if (length) {
			reply->status = HCI_INVALID;
			return;
		}
		hci_reset(hci);
		break;
	case 0x0c01:
	case 0x0c05:
	case 0x0c13:
	case 0x0c16:
	case 0x0c18:
	case 0x0c1a:
	case 0x0c1c:
	case 0x0c24:
	case 0x0c3a:
	case 0x0c47:
	case 0x0c6d:
		configure(hci, opcode, data, length, reply);
		break;
	case 0x0406:
	case 0x041d:
		hci_link_command(&hci->le, opcode, data, length, reply);
		break;
	default:
		if ((opcode & 0xfc00U) == 0x2000U) {
			hci_le_command(&hci->le, opcode, data, length, reply);
			break;
		}
		query(hci, opcode, reply);
		if (length && reply->status == HCI_OK) {
			reply->status = HCI_INVALID;
			reply->length = 0U;
		}
	}
	if (reply->status == HCI_UNKNOWN) {
		fprintf(stderr, "INFO: Bluetooth unknown command 0x%04x\n", opcode);
	}
}

void hci_state(Hci *hci, const AthrillStateIo *io)
{
	ATHRILL_STATE_BYTES(io, hci, name);
	ATHRILL_STATE_BYTES(io, hci, event_mask);
	ATHRILL_STATE_BYTES(io, hci, device_class);
	ATHRILL_STATE_BYTES(io, hci, le_host);
	ATHRILL_STATE_BYTES(io, hci, page_timeout);
	ATHRILL_STATE_BYTES(io, hci, accept_timeout);
	ATHRILL_STATE_U8(io, hci, scan_enable, UINT8_MAX);
	ATHRILL_STATE_BYTES(io, hci, iac);
	ATHRILL_STATE_BYTES(io, hci, page_scan);
	ATHRILL_STATE_U8(io, hci, page_type, UINT8_MAX);
	le_link_state(&hci->le, io);
}
