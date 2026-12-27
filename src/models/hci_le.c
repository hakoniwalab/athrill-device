/* LE controller configuration. No advertising, scanning or connection states.
 * SPDX-License-Identifier: MIT
 */
#include "hci.h"

#include <string.h>

void hci_le_command(HciLe *le, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	switch (opcode) {
	case 0x2001:
		if (length == sizeof(le->event_mask)) {
			memcpy(le->event_mask, data, length);
			return;
		}
		break;
	case 0x2005:
		if (length == sizeof(le->random_address)) {
			memcpy(le->random_address, data, length);
			return;
		}
		break;
	case 0x2002:
		reply->length = 3U;
		reply->data[0] = 251U;
		reply->data[2] = 1U;
		break;
	case 0x2003:
	case 0x201c:
		reply->length = 8U;
		break;
	case 0x200f:
		reply->length = 1U;
		break;
	default:
		reply->status = HCI_UNKNOWN;
		return;
	}
	if (length || !reply->length) {
		reply->status = HCI_INVALID;
		reply->length = 0U;
	}
}
