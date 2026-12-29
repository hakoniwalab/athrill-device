/* SPDX-License-Identifier: MIT */
#ifndef AM1808_PRUSS_H
#define AM1808_PRUSS_H

#include "am1808_serial.h"
#include "pru_core.h"

typedef struct {
	uint64 pending, enabled, polarity, type;
	uint32 hosts, outputs, control, global;
	uint32 channel[16], host[3], level[10], global_level;
	uint64 servicing;
	std_bool mcasp;
} Interrupts;

struct Pruss {
	Am1808Device device;
	PruCore cores[2];
	uint8 ram[2][512];
	Interrupts intc;
	AthrillDeviceIrqLine lines[8];
	Mcasp *mcasp;
	PruCore *running;
	uint64 now, next_tick;
	std_bool syncing, bus_error;
};

#endif
