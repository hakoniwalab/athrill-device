/* SPDX-License-Identifier: MIT */
#include "pru_core.h"

#include <stdio.h>
#include <string.h>

/* 13.3 */
static const uint32 constants[32] = {
	0x4000, 0x01c20000, 0x01c22000, 0, 0x2000, 0x01c40000, 0x01c41000, 0x01c42000,
	0x01d02000, 0x01d06000, 0x01d0a000, 0x01d0c000, 0x01d0d000, 0x01e00000, 0x01e25000, 0x01e10000,
	0x01e12000, 0x01e28000, 0x01f00000, 0x01f02000, 0x01f04000, 0x01f06000, 0x01f07000, 0x01f08000,
	0, 0x01d00000, 0x01d04000, 0x01d08000, 0x11000000, 0x40000000, 0x80000000, 0xc0000000
};

static const uint8 shifts[] = {0, 8, 16, 24, 0, 8, 16, 0};
static const uint32 masks[] = {255, 255, 255, 255, 65535, 65535, 65535, UINT32_MAX};

static uint32 field(const PruCore *core, uint8 selector)
{
	unsigned index = selector >> 5;
	return (core->registers[selector & 31] >> shifts[index]) & masks[index];
}

/* 13.4 */
static void store(PruCore *core, uint8 selector, uint32 value)
{
	unsigned index = selector >> 5;
	unsigned shift = shifts[index];
	uint32 mask = masks[index] << shift;
	value = (value << shift) & mask;
	uint32 *word = &core->registers[selector & 31];
	if ((selector & 31) == 31) {
		if (value & 32) {
			core->event(core->context, 32 + (value & 31));
		}
		return;
	}
	*word = (*word & ~mask) | value;
}

void pru_reset(PruCore *core)
{
	memset(core->registers, 0, sizeof(core->registers));
	memcpy(core->constants, constants, sizeof(constants));
	core->control = 1;
	core->wake_on_status = core->waiting = core->carry = FALSE;
	core->pc = core->status = 0;
	core->cycles = core->stalls = core->wakeup = 0;
	core->pending_stalls = 0;
	core->next = 0;
}

static void resume(PruCore *core, uint64 now)
{
	core->control &= ~PRU_SLEEP;
	core->waiting = FALSE;
	core->next = now + 2;
}

void pru_input(PruCore *core, uint32 input, uint64 now)
{
	uint32 changed = core->registers[31] ^ input;
	core->registers[31] = input;
	if (core->waiting && (changed & core->wait_mask)) {
		/* A branch waiting on an input continues on the same clock phase. */
		core->waiting = FALSE;
	}
	if ((core->control & PRU_SLEEP) && core->wake_on_status && (input & core->wakeup)) {
		resume(core, now);
	}
}

/* 13.8.1.3 */
uint32 pru_read(PruCore *core, unsigned offset)
{
	switch (offset) {
	case 0:
		return core->control | ((core->control & PRU_ENABLE) ? PRU_RUNNING : 0);
	case 4:
		return core->status;
	case 8:
		return core->wakeup;
	case 12:
		return core->cycles;
	case 16:
		return core->stalls;
	case 0x20:
		return ((core->constants[24] >> 8) & 15) | ((core->constants[25] << 8) & 0xf0000);
	case 0x28:
	case 0x2c: {
		unsigned index = 28 + (offset - 0x28) / 2;
		return ((core->constants[index] >> 8) & 0xffff) | (core->constants[index + 1] << 8);
	}
	default:
		if (!(core->control & PRU_ENABLE)) {
			if (offset >= 0x400 && offset < 0x480) {
				return core->registers[(offset - 0x400) / 4];
			}
			if (offset >= 0x480 && offset < 0x500) {
				return core->constants[(offset - 0x480) / 4];
			}
		}
		return 0;
	}
}

void pru_write(PruCore *core, unsigned offset, uint32 value, uint64 now)
{
	switch (offset) {
	case 0: {
		uint32 previous = core->control;
		uint32 input = core->registers[31];
		if (!(value & 1)) {
			pru_reset(core);
			core->registers[31] = input;
			core->pc = core->status = value >> 16;
			previous = 0;
		}
		core->control = (value & 0xffff010e) | 1;
		if (!(value & PRU_ENABLE)) {
			core->waiting = FALSE;
		} else if (!(value & PRU_SLEEP) && (!(previous & PRU_ENABLE) || (previous & PRU_SLEEP))) {
			resume(core, now);
		}
		break;
	}
	case 8:
		core->wakeup = value;
		pru_input(core, core->registers[31], now);
		break;
	case 12:
		core->cycles = core->stalls = 0;
		break;
	case 0x20:
		core->constants[24] = (value & 15) << 8;
		core->constants[25] = constants[25] | ((value >> 8) & 0xf00);
		break;
	case 0x28:
	case 0x2c: {
		unsigned index = 28 + (offset - 0x28) / 2;
		core->constants[index] = constants[index] | ((value & 0xffff) << 8);
		core->constants[index + 1] = constants[index + 1] | ((value >> 16) << 8);
		break;
	}
	default:
		if (!(core->control & PRU_ENABLE) && offset >= 0x400 && offset < 0x480) {
			store(core, 0xe0 | ((offset - 0x400) / 4), value);
		}
		break;
	}
}

/* 13.5 */
static uint32 arithmetic(PruCore *core, PruOperation op, uint32 a, uint32 b, uint32 mask)
{
	uint64 extra = (op == ADC || op == SUC || op == RSC) && core->carry;
	if (op == RSB || op == RSC) {
		uint32 swap = a;
		a = b;
		b = swap;
	}
	if (op == ADD || op == ADC) {
		uint64 sum = a + (uint64)b + extra;
		core->carry = sum > mask;
		return (uint32)sum;
	}
	core->carry = a < b + extra;
	return (uint32)(a - b - extra);
}

static uint32 logical(PruOperation op, uint32 a, uint32 b, uint32 mask)
{
	unsigned bit = b & 31;
	switch (op) {
	case LSL:
		return a << bit;
	case LSR:
		return a >> bit;
	case AND:
		return a & b;
	case OR:
		return a | b;
	case XOR:
		return a ^ b;
	case NOT:
		return ~a;
	case MIN:
		return a < b ? a : b;
	case MAX:
		return a > b ? a : b;
	case CLR:
		return a & ~(1U << bit);
	case SET:
		return a | (1U << bit);
	case LMBD: {
		uint32 matches = (b & 1) ? a : ~a & mask;
		return matches ? 31 - __builtin_clz(matches) : 32;
	}
	default:
		return 0;
	}
}

static unsigned scan(PruCore *core, uint8 destination, uint32 pattern)
{
	uint32 descriptor = field(core, destination);
	unsigned address = descriptor & 255;
	unsigned count = (descriptor >> 8) & 255;
	unsigned width = (descriptor >> 16) & 255;
	unsigned stride = descriptor >> 24;
	unsigned tested = 0;
	if ((width == 1 || width == 2 || width == 4) && stride && stride <= 4) {
		uint32 mask = UINT32_MAX >> (32 - width * 8);
		while (count && address + width <= 128) {
			uint32 data = 0;
			for (unsigned i = 0; i < width; i++) {
				unsigned byte = address + i;
				data |= field(core, (byte / 4) | ((byte % 4) << 5)) << (8 * i);
			}
			tested++;
			if (data == (pattern & mask)) {
				break;
			}
			address += stride;
			count--;
		}
	}
	uint32 result = count && tested && address + width <= 128 ? address | (count << 8) : 255;
	store(core, destination, (descriptor & 0xffff0000) | result);
	return 2 + (width == stride ? (tested * width + 3) / 4 : tested);
}

static unsigned burst(PruCore *core, const PruInstruction *instruction, uint32 offset)
{
	unsigned base = instruction->source & 31;
	uint32 address = offset + (instruction->constant ? core->constants[base] : core->registers[base]);
	unsigned length = instruction->length + 1;
	if (length > 124) {
		length = field(core, (instruction->length - 124) << 5);
	}
	unsigned first = (instruction->destination & 31) * 4 + ((instruction->destination >> 5) & 3);
	if (first + length > 124) {
		length = 124 - first;
	}
	if (!length) {
		return 1;
	}
	uint8 *bytes = (uint8 *)core->registers + first;
	if (core->ram && address <= 512 - length) {
		if (instruction->load) {
			memcpy(bytes, core->ram + address, length);
		} else {
			memcpy(core->ram + address, bytes, length);
		}
	} else {
		core->transfer(core->context, core->id, address, bytes, length, instruction->load);
	}
	unsigned words = ((address & 3) + length + 3) / 4;
	return 1 + words + (instruction->load && address >= 0x10000);
}

static void branch(PruCore *core, const PruInstruction *instruction, uint32 a, uint32 b)
{
	unsigned condition;
	if (instruction->op == TEST_BIT) {
		condition = (a & (1U << (b & 31))) ? 2 : 1;
	} else {
		condition = b > a ? 4 : (b == a ? 2 : 1);
	}
	if (!(instruction->conditions & condition)) {
		return;
	}
	core->pc = core->status + instruction->offset;
	if (instruction->op == TEST_BIT && !instruction->offset &&
	    (instruction->source & 31) == 31 && (instruction->literal || (instruction->operand & 31) != 31)) {
		unsigned selector = instruction->source >> 5;
		core->wait_mask = ((1U << (b & 31)) & masks[selector]) << shifts[selector];
		core->waiting = core->wait_mask != 0;
	}
}

static void count_cycles(PruCore *core, uint64 cycles, unsigned stalls)
{
	if (!(core->control & PRU_COUNT)) {
		return;
	}
	if (cycles >= UINT32_MAX - core->cycles) {
		cycles = UINT32_MAX - core->cycles;
		core->control &= ~PRU_COUNT;
	}
	core->cycles += (uint32)cycles;
	core->stalls += stalls < cycles ? stalls : (uint32)cycles;
}

void pru_advance(PruCore *core, uint64 now)
{
	if (core->pending_stalls) {
		uint64 first = core->next - 2 * core->pending_stalls;
		if (first <= now) {
			uint64 elapsed = (now - first) / 2 + 1;
			unsigned stalls = elapsed < core->pending_stalls ? (unsigned)elapsed : core->pending_stalls;
			count_cycles(core, stalls, stalls);
			core->pending_stalls -= stalls;
		}
	}
	if (core->waiting && core->next <= now) {
		uint64 cycles = (now - core->next) / 2 + 1;
		count_cycles(core, cycles, 0);
		core->next += cycles * 2;
	}
}

void pru_execute(PruCore *core)
{
	if (core->pending_stalls) {
		count_cycles(core, core->pending_stalls, core->pending_stalls);
	}
	if (core->pc >= PRU_WORDS || core->decoded[core->pc].op == INVALID) {
		fprintf(stderr, "PRU%u stopped at PC 0x%04x, undefined code 0x%08x\n",
			core->id, core->pc, core->pc < PRU_WORDS ? core->code[core->pc] : 0);
		core->control &= ~PRU_ENABLE;
		core->pending_stalls = 0;
		return;
	}
	const PruInstruction *instruction = &core->decoded[core->pc];
	PruOperation op = instruction->op;
	uint8 destination = instruction->destination;
	uint32 b = instruction->literal ? instruction->immediate : field(core, instruction->operand);
	unsigned cycles = 1;
	core->status = core->pc++;
	if (op <= SET) {
		uint32 a = field(core, instruction->source);
		uint32 result;
		if (op <= SUC || op == RSB || op == RSC) {
			result = arithmetic(core, op, a, b, masks[destination >> 5]);
		} else {
			result = logical(op, a, b, masks[instruction->source >> 5]);
		}
		store(core, destination, result);
	} else {
		switch (op) {
		case JMP:
		case JAL:
			if (op == JAL) {
				store(core, destination, core->pc);
			}
			core->pc = b;
			break;
		case LDI:
			store(core, destination, instruction->immediate);
			break;
		case LMBD:
			store(core, destination, logical(op, field(core, instruction->source), b,
				masks[instruction->source >> 5]));
			break;
		case SCAN:
			cycles = scan(core, destination, b);
			break;
		case HALT:
			core->pc = core->status;
			core->control &= ~PRU_ENABLE;
			break;
		case SLP:
			core->wake_on_status = (instruction->immediate & 128) != 0;
			if (!core->wake_on_status || !(core->wakeup & core->registers[31])) {
				core->control |= PRU_SLEEP;
			}
			break;
		case COMPARE:
		case TEST_BIT:
			branch(core, instruction, field(core, instruction->source), b);
			break;
		case BURST:
			cycles = burst(core, instruction, b);
			break;
		default:
			break;
		}
	}
	count_cycles(core, 1, 0);
	core->pending_stalls = cycles - 1;
	core->next += 2 * cycles;
	if (core->control & PRU_STEP) {
		core->control &= ~PRU_ENABLE;
		core->waiting = FALSE;
	}
}

/* Up to limit, or to the first step that others can see or that waits */
void pru_run(PruCore *core, uint64 limit)
{
	core->shared_access = FALSE;
	do {
		pru_execute(core);
	} while (core->next <= limit && !core->shared_access && !core->waiting &&
		(core->control & (PRU_ENABLE | PRU_SLEEP)) == PRU_ENABLE);
}
