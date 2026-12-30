/* SPDX-License-Identifier: MIT */
#ifndef MARK_SPACE_H
#define MARK_SPACE_H

#include "athrill_clock_rate.h"
#include "models.h"

typedef struct {
	uint32 rng;
	uint32 dat;
	uint32 period;
	uint32 mark;
	std_bool high;
	uint64 start;
	uint64 start_fraction;
} MarkSpace;

std_bool mark_space_constant(const MarkSpace *c);
void mark_space_start(MarkSpace *c, uint64 now);
void mark_space_check_start(MarkSpace *c, AthrillClockRate rate, uint64 hz, uint64 now);
std_bool mark_space_advance(MarkSpace *c, AthrillClockRate rate, uint64 hz, uint64 now);
uint64 mark_space_edge(const MarkSpace *c, AthrillClockRate rate, uint64 hz);

#endif
