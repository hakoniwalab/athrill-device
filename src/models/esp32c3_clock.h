/* Clock conversions for the ESP32-C3.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ESP32C3_CLOCK_H
#define ESP32C3_CLOCK_H

/* For a < divisor, divide a * b without losing the remainder. The
 * bitwise path is only needed for unusually large target clocks. */
static inline uint64 esp32c3_fraction(uint64 a, uint32 b, uint64 divisor, uint64 *remainder)
{
	uint64 quotient = 0;
	uint64 rest = 0;

	if (!b || a <= UINT64_MAX / b) {
		rest = a * b;
		quotient = rest / divisor;
		rest %= divisor;
	} else {
		for (unsigned bit = 32; bit > 0; bit--) {
			quotient *= 2;
			if (rest >= divisor - rest) {
				rest -= divisor - rest;
				quotient++;
			} else {
				rest *= 2;
			}
			if (b & (1U << (bit - 1))) {
				if (rest >= divisor - a) {
					rest -= divisor - a;
					quotient++;
				} else {
					rest += a;
				}
			}
		}
	}
	*remainder = rest;
	return quotient;
}

#endif
