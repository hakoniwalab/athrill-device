/* SPDX-License-Identifier: MIT */
#ifndef AM1808_MMC_H
#define AM1808_MMC_H

#include "am1808.h"
#include "athrill_protocol_sd.h"

enum { FIFOCTL = 0x74, FIFO_SIZE = 64 };

typedef enum {
	IDLE, SEND, RESPONSE, RESPONSE_TIMEOUT, DATA_TIMEOUT, PAYLOAD, TRAILER, PROGRAM, READ_WAIT
} Phase;

typedef struct {
	Phase phase;
	uint64 due, rest;
} Deadline;

typedef struct {
	Am1808Device device;
	AthrillDeviceIrqLine irq, sdio_irq;
	const AthrillSdCardOps *card;
	void *card_context;
	AthrillClockRate rate;
	uint64 frequency, stopped;
	uint32 registers[FIFOCTL / 4 + 1];
	Deadline command, data;
	AthrillSdResponse response;
	uint32 argument;
	uint8 fifo[FIFO_SIZE];
	unsigned used, block_length, remaining, chunk, requested;
	std_bool writing, streaming, dma, waiting;
	Am1808DmaEvent rx_event, tx_event;
} Mmc;

#endif
