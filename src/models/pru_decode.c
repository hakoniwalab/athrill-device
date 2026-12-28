/* SPDX-License-Identifier: MIT */
#include "pru_core.h"

/* 13.6 */
PruInstruction pru_decode(uint32 code)
{
	PruInstruction instruction = {
		.op = INVALID,
		.destination = code,
		.source = code >> 8,
		.operand = code >> 16,
		.literal = (code >> 24) & 1,
		.immediate = (code >> 16) & 0xff
	};
	unsigned subop = (code >> 25) & 15;
	unsigned format = code >> 29;
	switch (format) {
	case 0:
		instruction.op = (PruOperation)subop;
		break;
	case 1:
		if (subop <= 5) {
			instruction.op = (PruOperation)(JMP + subop);
		}
		if (subop == 15) {
			instruction.op = SLP;
		}
		if (instruction.op == LDI || instruction.op == JMP || instruction.op == JAL) {
			instruction.immediate = code >> 8;
		}
		if (instruction.op == SCAN && (instruction.destination != instruction.source ||
		    instruction.source < 0xe0)) {
			instruction.op = INVALID;
		}
		break;
	case 2:
	case 3:
	case 6:
		instruction.op = format == 6 ? TEST_BIT : COMPARE;
		instruction.conditions = (code >> 27) & 7;
		instruction.offset = ((code >> 17) & 0x300) | (code & 0xff);
		if (instruction.offset & 0x200) {
			instruction.offset -= 1024;
		}
		break;
	case 4:
	case 7:
		instruction.op = BURST;
		instruction.constant = format == 4;
		instruction.load = (code >> 28) & 1;
		instruction.length = ((code >> 21) & 0x70) | ((code >> 12) & 14) | ((code >> 7) & 1);
		if ((instruction.destination & 31) == 31) {
			instruction.op = INVALID;
		}
		break;
	default:
		break;
	}
	return instruction;
}
