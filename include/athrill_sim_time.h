/* The same as Athrill core's src/inc/athrill_sim_time.h, for a build without the core. */
#ifndef ATHRILL_SIM_TIME_H
#define ATHRILL_SIM_TIME_H

#include <stdint.h>

/*
 * The time since the start of the run, the same for all machines, whatever the frequency of their CPUs.
 * A type of its own, so that it is not mixed up with a count of clocks: only one place turns one into
 * the other. 64 bits of nanoseconds are 584 years.
 */
typedef struct {
	uint64_t ns;
} AthrillSimTime;

#endif
