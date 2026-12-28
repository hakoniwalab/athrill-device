/* SPDX-License-Identifier: MIT */
#ifndef PRU_CORE_H
#define PRU_CORE_H

#include "athrill_device_if.h"

enum {
	PRU_ENABLE = 2, PRU_SLEEP = 4, PRU_COUNT = 8, PRU_STEP = 0x100,
	PRU_RUNNING = 0x8000, PRU_WORDS = 1024
};

typedef enum {
	ADD, ADC, SUB, SUC, LSL, LSR, RSB, RSC, AND, OR, XOR, NOT, MIN, MAX, CLR, SET,
	JMP, JAL, LDI, LMBD, SCAN, HALT, SLP, COMPARE, TEST_BIT, BURST, INVALID
} PruOperation;

typedef struct {
	PruOperation op;
	uint8 destination, source, operand, length, conditions;
	uint16 immediate;
	int16_t offset;
	std_bool literal, load, constant;
} PruInstruction;

typedef struct {
	uint32 registers[32];
	uint32 constants[32];
	uint32 control, wakeup, cycles, stalls;
	uint16 pc, status;
	unsigned pending_stalls;
	std_bool carry, wake_on_status, waiting;
	uint32 wait_mask;
	uint64 next;
	std_bool shared_access;
	uint32 code[PRU_WORDS];
	PruInstruction decoded[PRU_WORDS];
	unsigned id;
	void *context;
	uint8 *ram;
	void (*event)(void *context, unsigned index);
	void (*transfer)(void *context, unsigned id, uint32 address, uint8 *bytes,
		unsigned length, std_bool load);
} PruCore;

PruInstruction pru_decode(uint32 code);
void pru_reset(PruCore *core);
void pru_input(PruCore *core, uint32 input, uint64 now);
uint32 pru_read(PruCore *core, unsigned offset);
void pru_write(PruCore *core, unsigned offset, uint32 value, uint64 now);
void pru_advance(PruCore *core, uint64 now);
void pru_execute(PruCore *core);
void pru_run(PruCore *core, uint64 limit);

#endif
