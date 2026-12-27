/*
 * The acceptance filter lists of the FDCAN, which are in the message RAM (RM0433 Rev 9, 56.4.22 and 56.4.23).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_STM32_FDCAN_FILTER_H
#define ATHRILL_STM32_FDCAN_FILTER_H

#include "athrill_device_if.h"

typedef struct {
	uint32 gfc;
	uint32 sidfc;
	uint32 xidfc;
	uint32 xidam;
	uint64 new_data;	/* NDAT1 and NDAT2: a bit for each locked receive buffer */
} Stm32FdcanFilters;

typedef enum { FDCAN_REJECT, FDCAN_TO_FIFO, FDCAN_TO_BUFFER } Stm32FdcanAction;

typedef struct {
	Stm32FdcanAction action;
	uint32 target;		/* the FIFO or the buffer */
	std_bool matched;	/* else the frame is a non-matching one */
	std_bool priority;	/* the element asks for HPM; the action can be FDCAN_REJECT then */
	std_bool debug;		/* for a debug message: neither new data nor a flag [56.4.3] */
	uint32 index;
} Stm32FdcanMatch;

/* Reads a word of the message RAM. offset: in bytes from its beginning. 0: read */
typedef sint32 (*Stm32FdcanRamRead)(void *context, uint32 offset, uint32 *value);

/* What happens to a frame. -1: the RAM could not be read */
sint32 stm32_fdcan_filter(Stm32FdcanRamRead read, void *context, const Stm32FdcanFilters *filters, uint32 id,
	std_bool extended, std_bool remote, Stm32FdcanMatch *match);

#endif
