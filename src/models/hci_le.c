/* The LE commands of the controller: Bluetooth Core, Vol 4 Part E, 7.8. One connection at a time.
 * SPDX-License-Identifier: MIT
 */
#include "hci.h"

#include <string.h>

static uint8 advertising_parameters(LeLink *link, const uint8 *data)
{
	LeAdvertiser *advertiser = &link->advertiser;
	const uint16 least = le_get16(data), most = le_get16(data + 2);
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
	const uint16 interval = le_get16(data + 1), window = le_get16(data + 3);

	if (scanner->enabled) {
		return HCI_DISALLOWED;
	}
	if (data[0] > 1U || interval < 4U || interval > 0x4000U || window < 4U || window > interval || data[5] > 1U || data[6]) {
		return HCI_INVALID;
	}
	scanner->active = data[0];
	scanner->listening = (LeListening){interval, window, 0U};
	scanner->own_type = data[5];
	return HCI_OK;
}

static std_bool has_address(const LeLink *link, uint8 type)
{
	return !type || memcmp(link->random_address, (uint8[6]){0}, 6U) != 0;
}

/* Another connection is not possible, and not a second way into one. */
static std_bool may_connect(const LeLink *link)
{
	return !link->connection.open && !link->initiator.enabled && !link->initiator.cancelled;
}

static uint8 create_connection(LeLink *link, const uint8 *data)
{
	LeInitiator *initiator = &link->initiator;
	const LeListening listening = {le_get16(data), le_get16(data + 2), 0U};
	const LeTiming timing = {le_get16(data + 13), le_get16(data + 17), le_get16(data + 19)};

	if (!may_connect(link) || (link->advertiser.enabled && !link->advertiser.type)) {
		return HCI_DISALLOWED;
	}
	if (listening.interval < 4U || listening.interval > 0x4000U || listening.window < 4U ||
	    listening.window > listening.interval || data[4] || data[5] > 1U || data[12] > 1U || !has_address(link, data[12]) ||
	    le_get16(data + 15) < timing.interval || le_get16(data + 15) > 3200U || !le_timing_is_valid(&timing)) {
		return HCI_INVALID;
	}
	initiator->listening = listening;
	initiator->peer.type = data[5];
	memcpy(initiator->peer.value, data + 6, sizeof(initiator->peer.value));
	initiator->own_type = data[12];
	initiator->timing = timing;
	le_link_connect(link);
	return HCI_OK;
}

static uint8 update_connection(LeLink *link, const uint8 *data)
{
	const LeTiming timing = {le_get16(data + 2), le_get16(data + 6), le_get16(data + 8)};

	if (le_get16(data + 4) < timing.interval || le_get16(data + 4) > 3200U || !le_timing_is_valid(&timing)) {
		return HCI_INVALID;
	}
	/* The peripheral would need a feature that is not there. */
	return le_connection_change(&link->connection, &timing) ? HCI_OK : HCI_DISALLOWED;
}

static std_bool reason_is_valid(uint8 reason)
{
	return reason == 0x05U || (reason >= 0x13U && reason <= 0x15U) || reason == 0x1aU || reason == 0x29U || reason == 0x3bU;
}

/* The commands for the connection. The first two bytes are its handle. */
static uint8 connection_command(LeLink *link, uint16 opcode, const uint8 *data)
{
	LeConnection *connection = &link->connection;

	if (!connection->open || le_get16(data) != LE_HANDLE) {
		return HCI_NO_CONNECTION;
	}
	switch (opcode) {
	case 0x0406:
		if (!reason_is_valid(data[2])) {
			return HCI_INVALID;
		}
		return le_connection_end(connection, &link->port, data[2]) ? HCI_OK : HCI_DISALLOWED;
	case 0x041d:
		le_connection_ask(connection, &link->port, &connection->version);
		return HCI_OK;
	case 0x2013:
		return update_connection(link, data);
	default:
		le_connection_ask(connection, &link->port, &connection->features);
		return HCI_OK;
	}
}

void hci_link_command(LeLink *link, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	reply->only_status = TRUE;
	reply->status = length == (opcode == 0x0406U ? 3U : 2U) ? connection_command(link, opcode, data) : HCI_INVALID;
}

static uint8 enable(LeLink *link, uint16 opcode, const uint8 *data)
{
	const uint8 own_type = opcode == 0x200aU ? link->advertiser.own_type : link->scanner.own_type;

	if (data[0] > 1U || (opcode == 0x200cU && data[1] > 1U) || (data[0] && !has_address(link, own_type))) {
		return HCI_INVALID;
	}
	if (opcode == 0x200aU) {
		if (data[0] && !link->advertiser.type && !link->advertiser.enabled && !may_connect(link)) {
			return HCI_DISALLOWED;
		}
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
		if (link->advertiser.enabled || link->scanner.enabled || link->initiator.enabled) {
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
	case 0x200d:
		return create_connection(link, data);
	case 0x2013:
	case 0x2016:
		return connection_command(link, opcode, data);
	default:
		return enable(link, opcode, data);
	}
}

static void read_command(LeLink *link, uint16 opcode, HciReply *reply)
{
	switch (opcode) {
	case 0x2002:
		reply->length = 3U;
		reply->data[0] = LE_PACKET_MAX;
		reply->data[2] = LE_ACL_PACKETS;
		break;
	case 0x2018:
		reply->length = 8U;
		for (uint32 i = 0; i < reply->length; i += 4U) {
			uint32 value = le_random(&link->rand_state);

			for (uint32 j = 0; j < 4U; j++) {
				reply->data[i + j] = (uint8)(value >> (8U * j));
			}
		}
		break;
	case 0x201c:
		/* advertising (not directed), scanning, connecting and one connection, and two of them at once unless both
		 * could end in a connection */
		memcpy(reply->data, (uint8[]){0xf7, 0x77, 0xff, 0x0f}, 4);
		reply->length = 8U;
		break;
	case 0x2003:
		reply->length = 8U;
		reply->data[0] = LE_LOCAL_FEATURES;
		break;
	case 0x200e:
		reply->status = le_link_cancel(link) ? HCI_OK : HCI_DISALLOWED;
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
		{0x200a, 1}, {0x200b, 7}, {0x200c, 2}, {0x200d, 25}, {0x200e, 0}, {0x200f, 0},
		{0x2013, 14}, {0x2016, 2}, {0x2018, 0}, {0x201c, 0}
	};

	for (uint32 i = 0; i < sizeof(commands) / sizeof(commands[0]); i++) {
		if (commands[i].opcode != opcode) {
			continue;
		}
		reply->only_status = opcode == 0x200dU || opcode == 0x2013U || opcode == 0x2016U;
		if (commands[i].length != length) {
			reply->status = HCI_INVALID;
		}
		else if (length) {
			reply->status = write_command(link, opcode, data);
		}
		else {
			read_command(link, opcode, reply);
		}
		return;
	}
	reply->status = HCI_UNKNOWN;
}
