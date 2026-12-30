/* Broadcom minidriver commands. The RAM stores the transfer as data.
 * SPDX-License-Identifier: MIT
 */
#include "bcm_bt_patch.h"

#include <stdio.h>
#include <string.h>

static uint32 address_of(const uint8 *data)
{
	return data[0] | (data[1] << 8U) | (data[2] << 16U) | ((uint32)data[3] << 24U);
}

static uint8 write_ram(BcmPatch *patch, const uint8 *data, uint8 length)
{
	if (length <= 4U) {
		return HCI_INVALID;
	}
	uint32 address = address_of(data);
	uint32 size = length - 4U;

	if (address < RAM_BASE || address - RAM_BASE > RAM_SIZE - size || patch->bytes > UINT32_MAX - size) {
		return HCI_INVALID;
	}
	memcpy(patch->ram + (address - RAM_BASE), data + 4U, size);
	if (address < patch->first) {
		patch->first = address;
	}
	if (address + size > patch->end) {
		patch->end = address + size;
	}
	patch->bytes += size;
	patch->records++;
	return HCI_OK;
}

static uint8 launch(BcmPatch *patch, const uint8 *data, uint8 length)
{
	if (length != 4U) {
		return HCI_INVALID;
	}
	uint32 entry = address_of(data);

	if (!patch->records || (entry != UINT32_MAX && (entry < patch->first || entry >= patch->end))) {
		return HCI_INVALID;
	}
	patch->launched = TRUE;
	patch->loading = FALSE;
	fprintf(stderr, "INFO: Bluetooth patch launched at %08x, %u writes, %u bytes, RAM [%08x,%08x)\n",
		entry, patch->records, patch->bytes, patch->first, patch->end);
	return HCI_OK;
}

uint8 bcm_patch_command(BcmPatch *patch, uint16 opcode, const uint8 *data, uint8 length)
{
	if (opcode == 0xfc2eU) {
		if (length) {
			return HCI_INVALID;
		}
		memset(patch, 0, sizeof(*patch));
		patch->loading = TRUE;
		patch->first = UINT32_MAX;
		return HCI_OK;
	}
	if (!patch->loading) {
		return HCI_DISALLOWED;
	}
	if (opcode == 0xfc4cU) {
		return write_ram(patch, data, length);
	}
	if (opcode == 0xfc4eU) {
		return launch(patch, data, length);
	}
	return HCI_UNKNOWN;
}

/* Nobody reads the RAM, nor whether a patch was launched. */
void bcm_patch_state(BcmPatch *patch, const AthrillStateIo *io)
{
	if (ATHRILL_STATE_BOOL(io, patch, loading)) {
		ATHRILL_STATE_U32(io, patch, bytes, UINT32_MAX);
		ATHRILL_STATE_U32(io, patch, records, UINT32_MAX);
		ATHRILL_STATE_U32(io, patch, first, UINT32_MAX);
		ATHRILL_STATE_U32(io, patch, end, UINT32_MAX);
	}
}
