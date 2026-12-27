/* SPDX-License-Identifier: MIT */
#include "bcdc.h"

#include <string.h>

static uint32 word(const uint8 *bytes)
{
	return bytes[0] | (bytes[1] << 8) | (bytes[2] << 16) | ((uint32)bytes[3] << 24);
}

static void put_word(uint8 *bytes, uint32 value)
{
	for (uint32 i = 0; i < 4; i++) {
		bytes[i] = (uint8)(value >> (8 * i));
	}
}

uint32 bcdc_exchange(const uint8 *data, uint32 size, uint8 *reply, uint32 capacity,
                     BcdcHandler handler, void *context)
{
	if (size < BCDC_HEADER || capacity < BCDC_HEADER) {
		return 0;
	}
	uint32 flags = word(data + 8);
	BcdcRequest request = {
		.command = word(data),
		.id = (uint16)(flags >> 16),
		.interface = (uint8)((flags >> 12) & 15),
		.set = (flags & 2) != 0,
		.data = data + BCDC_HEADER,
		.size = word(data + 4)
	};
	uint32 output = 0;
	sint32 status = -2;
	/* Large queries advertise the result capacity, but the host only
	 * transmits the first part of the input buffer. */
	if (!request.set && request.size <= capacity - BCDC_HEADER &&
	    request.size > size - BCDC_HEADER && size >= 1500) {
		request.size = size - BCDC_HEADER;
	}
	if (request.size <= size - BCDC_HEADER && request.size <= capacity - BCDC_HEADER) {
		output = request.size;
		memset(reply + BCDC_HEADER, 0, output);
		status = handler(context, &request, reply + BCDC_HEADER, &output);
	}
	if (status || request.set) {
		output = 0;
	}
	put_word(reply, request.command);
	put_word(reply + 4, output);
	put_word(reply + 8, (flags & ~1U) | (status != 0));
	put_word(reply + 12, (uint32)status);
	return BCDC_HEADER + output;
}
