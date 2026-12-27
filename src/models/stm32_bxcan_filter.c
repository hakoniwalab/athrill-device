/*
 * The acceptance filters of the bxCAN. Section numbers are of RM0410 Rev 5.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "stm32_bxcan_filter.h"

/* A bank as the frame meets it */
typedef struct {
	std_bool wide;		/* one 32-bit scale, or two of 16 bits */
	std_bool list;		/* identifiers, or identifier and mask */
	uint32 fr[2];
} Bank;

/* The identifier as a 16-bit filter sees it: STID, RTR, IDE, EXID[17:15] (figure 496) */
static uint32 identifier16(uint32 identifier)
{
	return ((identifier >> 16U) & 0xFFE0U) | ((identifier & 2U) << 3U) | ((identifier & 4U) << 1U) |
		((identifier >> 18U) & 7U);
}

static uint32 filters_in(const Bank *bank)
{
	return (bank->wide ? 1U : 2U) * (bank->list ? 2U : 1U);
}

/* Filter n of a bank */
static std_bool passes(const Bank *bank, uint32 n, uint32 identifier)
{
	uint32 value, mask, seen;

	if (bank->wide) {
		seen = identifier;
		value = bank->list ? bank->fr[n] : bank->fr[0];
		mask = bank->list ? 0xFFFFFFFFU : bank->fr[1];
	} else {
		seen = identifier16(identifier);
		value = bank->list ? (bank->fr[n / 2U] >> (16U * (n % 2U))) : bank->fr[n];
		mask = bank->list ? 0xFFFFU : (bank->fr[n] >> 16U);
		mask &= 0xFFFFU;
	}
	return ((seen ^ value) & mask) == 0U;
}

/* 40.7.4: 32 bits before 16, then a list before a mask. The lower is the better. */
static uint32 rank_of(const Bank *bank)
{
	return (bank->wide ? 0U : 2U) + (bank->list ? 0U : 1U);
}

/* 40.9.4: CAN2SB is the first bank of CAN2. With 0 all banks are for one controller, and which is up to the software. */
static void own_banks(uint32 fmr, std_bool can2, uint32 *first, uint32 *end)
{
	uint32 split = (fmr >> FMR_CAN2SB_SHIFT) & FMR_CAN2SB_MASK;

	if (split > BXCAN_FILTER_BANKS) {
		split = BXCAN_FILTER_BANKS;
	}
	*first = can2 ? split : 0U;
	*end = (can2 || (split == 0U)) ? BXCAN_FILTER_BANKS : split;
}

sint32 stm32_bxcan_filter(Stm32BxcanFilterRead read, void *context, std_bool can2, uint32 identifier,
	Stm32BxcanMatch *match)
{
	uint32 fmr, mode, scale, assignment, active, number, end, n;
	uint32 numbers[2] = { 0U, 0U };		/* each FIFO counts its own filters, also those not active */
	uint32 best = 4U;			/* worse than each rank */

	if ((read(context, BXCAN_FMR, &fmr) != 0) || (read(context, BXCAN_FM1R, &mode) != 0) ||
	    (read(context, BXCAN_FS1R, &scale) != 0) || (read(context, BXCAN_FFA1R, &assignment) != 0) ||
	    (read(context, BXCAN_FA1R, &active) != 0)) {
		return -1;
	}
	if ((fmr & FMR_FINIT) != 0U) {
		return 0;
	}
	for (own_banks(fmr, can2, &number, &end); number < end; number++) {
		uint32 fifo = (assignment >> number) & 1U;
		Bank bank;

		bank.wide = ((scale >> number) & 1U) != 0U;
		bank.list = ((mode >> number) & 1U) != 0U;
		if ((((active >> number) & 1U) != 0U) && (rank_of(&bank) < best)) {
			if ((read(context, BXCAN_FR + (8U * number), &bank.fr[0]) != 0) ||
			    (read(context, BXCAN_FR + (8U * number) + 4U, &bank.fr[1]) != 0)) {
				return -1;
			}
			for (n = 0U; n < filters_in(&bank); n++) {
				if (passes(&bank, n, identifier)) {
					best = rank_of(&bank);
					match->fifo = fifo;
					match->index = numbers[fifo] + n;
					break;
				}
			}
		}
		numbers[fifo] += filters_in(&bank);
	}
	return (best < 4U) ? 1 : 0;
}
