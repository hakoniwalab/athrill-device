/* The LE commands of the controller: Bluetooth Core, Vol 4 Part E, 7.8. No connections.
 * SPDX-License-Identifier: MIT
 */
#include "hci.h"

#include <string.h>

static uint16 half(const uint8 *data)
{
	return (uint16)(data[0] | (data[1] << 8U));
}

static uint8 advertising_parameters(LeLink *link, const uint8 *data)
{
	LeAdvertiser *advertiser = &link->advertiser;
	const uint16 least = half(data), most = half(data + 2);
	const uint8 type = data[4];

	if (advertiser->enabled) {
		return HCI_DISALLOWED;
	}
	/* no directed advertising, no resolvable addresses, no accept list */
	if (least < 0x20U || most > 0x4000U || least > most || (type != 0U && type != 2U && type != 3U) || data[5] > 1U ||
	    !data[13] || data[13] > 7U || data[14]) {
		return HCI_INVALID;
	}
	advertiser->interval = least;
	advertiser->type = type;
	advertiser->own_type = data[5];
	advertiser->channels = data[13];
	return HCI_OK;
}

static uint8 advertising_data(LeData *to, const uint8 *data)
{
	if (data[0] > LE_DATA_MAX) {
		return HCI_INVALID;
	}
	to->length = data[0];
	memcpy(to->bytes, data + 1, data[0]);
	return HCI_OK;
}

static uint8 scan_parameters(LeLink *link, const uint8 *data)
{
	LeScanner *scanner = &link->scanner;
	const uint16 interval = half(data + 1), window = half(data + 3);

	if (scanner->enabled) {
		return HCI_DISALLOWED;
	}
	if (data[0] > 1U || interval < 4U || interval > 0x4000U || window < 4U || window > interval || data[5] > 1U || data[6]) {
		return HCI_INVALID;
	}
	scanner->active = data[0];
	scanner->interval = interval;
	scanner->window = window;
	scanner->own_type = data[5];
	return HCI_OK;
}

static std_bool has_address(const LeLink *link, uint8 type)
{
	return !type || memcmp(link->random_address, (uint8[6]){0}, 6U) != 0;
}

static uint8 enable(LeLink *link, uint16 opcode, const uint8 *data)
{
	const uint8 own_type = opcode == 0x200aU ? link->advertiser.own_type : link->scanner.own_type;

	if (data[0] > 1U || (opcode == 0x200cU && data[1] > 1U) || (data[0] && !has_address(link, own_type))) {
		return HCI_INVALID;
	}
	if (opcode == 0x200aU) {
		le_link_advertise(link, data[0]);
	}
	else {
		le_link_scan(link, data[0], data[1]);
	}
	return HCI_OK;
}

static uint8 write_command(LeLink *link, uint16 opcode, const uint8 *data)
{
	switch (opcode) {
	case 0x2001:
		memcpy(link->event_mask, data, sizeof(link->event_mask));
		return HCI_OK;
	case 0x2005:
		if (link->advertiser.enabled || link->scanner.enabled) {
			return HCI_DISALLOWED;
		}
		memcpy(link->random_address, data, sizeof(link->random_address));
		return HCI_OK;
	case 0x2006:
		return advertising_parameters(link, data);
	case 0x2008:
		return advertising_data(&link->advertiser.data, data);
	case 0x2009:
		return advertising_data(&link->advertiser.response, data);
	case 0x200b:
		return scan_parameters(link, data);
	default:
		return enable(link, opcode, data);
	}
}

static void read_command(uint16 opcode, HciReply *reply)
{
	switch (opcode) {
	case 0x2002:
		reply->length = 3U;
		reply->data[0] = 251U;
		reply->data[2] = 1U;
		break;
	case 0x201c:
		/* advertising (not directed), scanning, and both at once */
		reply->data[0] = 0x37U;
		reply->data[1] = 0x77U;
		reply->length = 8U;
		break;
	case 0x2003:
		reply->length = 8U;
		break;
	default:
		reply->length = 1U;	/* transmit power 0 dBm, accept list of 0 entries */
	}
}

void hci_le_command(LeLink *link, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	static const struct {
		uint16 opcode;
		uint8 length;
	} commands[] = {
		{0x2001, 8}, {0x2002, 0}, {0x2003, 0}, {0x2005, 6}, {0x2006, 15}, {0x2007, 0}, {0x2008, 32}, {0x2009, 32},
		{0x200a, 1}, {0x200b, 7}, {0x200c, 2}, {0x200f, 0}, {0x201c, 0}
	};

	for (uint32 i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
		if (commands[i].opcode != opcode) {
			continue;
		}
		if (commands[i].length != length) {
			reply->status = HCI_INVALID;
		}
		else if (length) {
			reply->status = write_command(link, opcode, data);
		}
		else {
			read_command(opcode, reply);
		}
		return;
	}
	reply->status = HCI_UNKNOWN;
}
