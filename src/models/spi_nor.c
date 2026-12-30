/* SPI NOR flash chip.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "spi_nor.h"

#include <string.h>

#define WRITE_LATCH 2U
#define PAGE_SIZE 256U

/* Stop a run at a gap so a write never covers a byte that stayed the same. */
static void update(SpiNor *chip, uint32_t start, uint32_t length, const uint8_t *out,
	SpiNorChange changed, void *context)
{
	uint32_t first = length;

	for (uint32_t i = 0; i < length; i++) {
		uint8_t *byte = &chip->mem[start + i];
		uint8_t value = out ? *byte & out[i] : 0xffU;

		if (value != *byte) {
			*byte = value;
			if (first == length) {
				first = i;
			}
		} else if (first != length) {
			if (changed) {
				changed(context, start + first, i - first);
			}
			first = length;
		}
	}
	if (changed && first != length) {
		changed(context, start + first, length - first);
	}
}

static void program(SpiNor *chip, uint32_t at, const uint8_t *out, uint32_t sent,
	SpiNorChange changed, void *context)
{
	uint32_t page = at - at % PAGE_SIZE;

	while (sent) {
		uint32_t count = page + PAGE_SIZE - at;

		if (count > sent) {
			count = sent;
		}
		update(chip, at, count, out, changed, context);
		at = page;
		out += count;
		sent -= count;
	}
}

static void erase(SpiNor *chip, uint32_t at, uint32_t length, SpiNorChange changed, void *context)
{
	update(chip, at - at % length, length, NULL, changed, context);
}

static void write_status(SpiNor *chip, uint8_t opcode, const uint8_t *out, uint32_t sent)
{
	if (!sent) {
		return;
	}
	if (opcode == 0x01) {
		chip->sr[0] = out[0] & 0xfcU;
		if (sent > 1U) {
			chip->sr[1] = out[1];
		}
	} else {
		chip->sr[opcode == 0x31 ? 1 : 2] = out[0];
	}
}

void spi_nor_command(SpiNor *chip, uint8_t opcode, uint32_t address,
	const uint8_t *out, uint32_t sent, uint8_t *in, uint32_t received,
	SpiNorChange changed, void *context)
{
	uint32_t at = address % chip->size;

	if (received) {
		memset(in, 0xff, received);
	}
	switch (opcode) {
	case 0x06:
	case 0x50:
		chip->sr[0] |= WRITE_LATCH;
		return;
	case 0x04:
		chip->sr[0] &= ~WRITE_LATCH;
		return;
	case 0x05:
	case 0x35:
	case 0x15:
		if (received) {
			memset(in, chip->sr[opcode == 0x05 ? 0 : opcode == 0x35 ? 1 : 2], received);
		}
		return;
	case 0x9f:
		for (uint32_t i = 0; i < received && i < 3U; i++) {
			in[i] = chip->id[i];
		}
		return;
	case 0x03:
	case 0x0b:
	case 0x3b:
	case 0x6b:
	case 0xbb:
	case 0xeb:
		for (uint32_t i = 0; i < received; i++) {
			in[i] = chip->mem[(at + i) % chip->size];
		}
		return;
	case 0x4b:
		if (received) {
			memset(in, 0, received);
		}
		return;
	case 0xab:
		if (received) {
			in[0] = chip->id[2] - 1U;
		}
		return;
	default:
		break;
	}
	if (!(chip->sr[0] & WRITE_LATCH)) {
		return;
	}
	switch (opcode) {
	case 0x02:
	case 0x32:
		program(chip, at, out, sent, changed, context);
		break;
	case 0x20:
		erase(chip, at, 4096U, changed, context);
		break;
	case 0x52:
		erase(chip, at, 32768U, changed, context);
		break;
	case 0xd8:
		erase(chip, at, 65536U, changed, context);
		break;
	case 0x60:
	case 0xc7:
		erase(chip, at, chip->size, changed, context);
		break;
	case 0x01:
	case 0x31:
	case 0x11:
		write_status(chip, opcode, out, sent);
		break;
	default:
		return;
	}
	chip->sr[0] &= ~WRITE_LATCH;
}
