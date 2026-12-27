/*
 * The clock of a machine, for its devices: the only place that calculates with its frequency.
 *
 * Three things are counted, and each has a function to or from clocks:
 *   time        since the start, as AthrillSimTime or in microseconds
 *   counts      of something with a frequency of its own: a timer, bits on a line, samples of a chip
 *   seconds     as a floating-point number, for the physics
 *
 * Counts never go through time: a nanosecond is too coarse for the bit of a line or the tick of a timer. A function
 * rounds down, unless its name ends with _up. Products of a clock since the start are split, so that they do not
 * overflow. Counts are of one period or one transfer: count * frequency must fit in 64 bits.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_CLOCK_RATE_H
#define ATHRILL_CLOCK_RATE_H

#include <stdint.h>

#include "athrill_sim_time.h"

#define ATHRILL_NS_PER_SECOND 1000000000ULL
#define ATHRILL_USEC_PER_SECOND 1000000ULL
#define ATHRILL_MSEC_PER_SECOND 1000ULL

/* A type of its own, so that a frequency is not used in a calculation by mistake. */
typedef struct {
	uint64_t hz;
} AthrillClockRate;

/* Units of a second that has units_per_second of them, up to a clock */
static inline uint64_t athrill_clock_to_units(AthrillClockRate rate, uint64_t clock, uint64_t units_per_second)
{
	return ((clock / rate.hz) * units_per_second) + (((clock % rate.hz) * units_per_second) / rate.hz);
}

/* The first clock that does not begin before so many units */
static inline uint64_t athrill_clock_at_units_up(AthrillClockRate rate, uint64_t units, uint64_t units_per_second)
{
	return ((units / units_per_second) * rate.hz) +
		((((units % units_per_second) * rate.hz) + (units_per_second - 1U)) / units_per_second);
}

/* When a clock begins */
static inline AthrillSimTime athrill_clock_to_time(AthrillClockRate rate, uint64_t clock)
{
	AthrillSimTime time;

	time.ns = athrill_clock_to_units(rate, clock, ATHRILL_NS_PER_SECOND);
	return time;
}

/* The first clock that does not begin before a time */
static inline uint64_t athrill_clock_at_time_up(AthrillClockRate rate, AthrillSimTime time)
{
	return athrill_clock_at_units_up(rate, time.ns, ATHRILL_NS_PER_SECOND);
}

/* The last clock that does not begin after a time */
static inline uint64_t athrill_clock_at_time(AthrillClockRate rate, AthrillSimTime time)
{
	return athrill_clock_at_units_up(rate, time.ns + 1U, ATHRILL_NS_PER_SECOND) - 1U;
}

/* The same in microseconds and milliseconds */
static inline uint64_t athrill_clock_to_usec(AthrillClockRate rate, uint64_t clock)
{
	return athrill_clock_to_units(rate, clock, ATHRILL_USEC_PER_SECOND);
}

static inline uint64_t athrill_clock_at_usec_up(AthrillClockRate rate, uint64_t usec)
{
	return athrill_clock_at_units_up(rate, usec, ATHRILL_USEC_PER_SECOND);
}

static inline uint64_t athrill_clock_to_msec(AthrillClockRate rate, uint64_t clock)
{
	return athrill_clock_to_units(rate, clock, ATHRILL_MSEC_PER_SECOND);
}

/* The clocks that so many counts of a frequency take */
static inline uint64_t athrill_clocks_of_counts(AthrillClockRate rate, uint64_t counts, uint64_t counts_hz)
{
	return (counts * rate.hz) / counts_hz;
}

static inline uint64_t athrill_clocks_of_counts_up(AthrillClockRate rate, uint64_t counts, uint64_t counts_hz)
{
	const uint64_t parts = counts * rate.hz;

	return (parts / counts_hz) + (((parts % counts_hz) != 0U) ? 1U : 0U);
}

/*
 * The same, one after the other without losing anything: rest is what is left of the calls before, in parts of a clock
 * (counts_hz-ths). It is 0 at first.
 */
static inline uint64_t athrill_clocks_of_counts_rest(AthrillClockRate rate, uint64_t counts, uint64_t counts_hz,
	uint64_t *rest)
{
	const uint64_t parts = (counts * rate.hz) + *rest;

	*rest = parts % counts_hz;
	return parts / counts_hz;
}

/* The other way: the counts of a frequency in so many clocks; rest is in parts of a count (hz-ths). */
static inline uint64_t athrill_counts_of_clocks_rest(AthrillClockRate rate, uint64_t clocks, uint64_t counts_hz,
	uint64_t *rest)
{
	const uint64_t parts = (clocks * counts_hz) + *rest;

	*rest = parts % rate.hz;
	return parts / rate.hz;
}

/* The clocks until athrill_counts_of_clocks_rest() has given so many counts more; UINT64_MAX when that is too far. */
static inline uint64_t athrill_clocks_until_counts_up(AthrillClockRate rate, uint64_t counts, uint64_t counts_hz,
	uint64_t rest)
{
	uint64_t parts;

	if (counts > ((UINT64_MAX - counts_hz) / rate.hz)) {
		return UINT64_MAX;
	}
	parts = (counts * rate.hz) - rest;
	return (parts + (counts_hz - 1U)) / counts_hz;
}

/* The frequency of something of which so many counts take so many clocks */
static inline uint64_t athrill_clock_counts_hz(AthrillClockRate rate, uint64_t counts, uint64_t clocks)
{
	return (counts * rate.hz) / clocks;
}

static inline float athrill_clock_seconds(AthrillClockRate rate, uint64_t clocks)
{
	return (float)clocks / (float)rate.hz;
}

/* A microsecond is a whole number of clocks: what counts in microseconds loses nothing. */
static inline int athrill_clock_is_whole_mhz(AthrillClockRate rate)
{
	return (rate.hz >= ATHRILL_USEC_PER_SECOND) && ((rate.hz % ATHRILL_USEC_PER_SECOND) == 0U);
}

#endif
