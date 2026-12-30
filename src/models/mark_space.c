/* SPDX-License-Identifier: MIT */
#include "mark_space.h"

std_bool mark_space_constant(const MarkSpace *c)
{
	return (c->mark == 0U) || (c->mark >= c->period);
}

/* Round only the edge, keeping the exact start for the next period. */
static uint64 time_of(const MarkSpace *c, AthrillClockRate rate, uint64 hz, uint32 clocks)
{
	uint64_t rest = c->start_fraction;
	uint64 whole = athrill_clocks_of_counts_rest(rate, clocks, hz, &rest);

	return c->start + whole + ((rest != 0U) ? 1U : 0U);
}

static void begin_period(MarkSpace *c)
{
	c->period = c->rng;
	c->mark = c->dat;
	c->high = ((c->mark != 0U) && (c->period != 0U)) ? TRUE : FALSE;
}

void mark_space_start(MarkSpace *c, uint64 now)
{
	c->start = now;
	c->start_fraction = 0U;
	begin_period(c);
}

/* A broken snapshot could otherwise make the first tick replay years of edges. */
void mark_space_check_start(MarkSpace *c, AthrillClockRate rate, uint64 hz, uint64 now)
{
	if (!mark_space_constant(c) && ((c->start > now) || ((now - c->start) >
	    (time_of(c, rate, hz, c->period) - c->start + rate.hz)))) {
		c->start = now;
	}
}

uint64 mark_space_edge(const MarkSpace *c, AthrillClockRate rate, uint64 hz)
{
	return time_of(c, rate, hz, c->high ? c->mark : c->period);
}

/* Take one edge at a time so the caller can publish even coincident edges. */
std_bool mark_space_advance(MarkSpace *c, AthrillClockRate rate, uint64 hz, uint64 now)
{
	if (mark_space_constant(c) || now < mark_space_edge(c, rate, hz)) {
		return FALSE;
	}
	if (c->high) {
		c->high = FALSE;
	} else {
		uint64_t rest = c->start_fraction;

		c->start += athrill_clocks_of_counts_rest(rate, c->period, hz, &rest);
		c->start_fraction = rest;
		begin_period(c);
	}
	return TRUE;
}
