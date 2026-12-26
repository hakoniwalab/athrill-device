/*
 * What the UART models have in common on a serial bus between machines (docs/device-bus.md).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_SERIAL_LINE_H
#define ATHRILL_DEVICE_SERIAL_LINE_H

#include "athrill_device_if.h"

#include <stdio.h>

/*
 * Whether a receiver set as mine can read a character sent as theirs: the speeds are within 3 %, and the data bits and
 * the parity are the same. A receiver looks at the first stop bit only, so their number does not matter.
 */
static inline std_bool serial_line_matches(const AthrillDeviceBusSerial *mine, const AthrillDeviceBusSerial *theirs)
{
	const uint64 a = (uint64)mine->baud * 100U;
	const uint64 b = theirs->baud;

	return ((a >= (b * 97U)) && (a <= (b * 103U)) && (mine->data_bits == theirs->data_bits) &&
		(mine->parity == theirs->parity)) ? TRUE : FALSE;
}

/* Tells once why nothing readable arrives. */
static inline void serial_line_warn(std_bool *warned, const char *device, const AthrillDeviceBusSerial *mine,
	const AthrillDeviceBusSerial *theirs)
{
	static const char parity[] = { 'N', 'O', 'E' };

	if (*warned) {
		return;
	}
	*warned = TRUE;
	fprintf(stderr, "WARNING: %s: characters are lost: it receives %u baud %u%c, the other end sends %u baud %u%c\n",
		device, (unsigned)mine->baud, (unsigned)mine->data_bits, parity[mine->parity], (unsigned)theirs->baud,
		(unsigned)theirs->data_bits, parity[theirs->parity]);
}

#endif
