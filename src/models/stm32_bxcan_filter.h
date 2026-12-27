/*
 * The acceptance filters of the bxCAN (RM0410 40.7.4): 28 banks in the registers of CAN1, which CAN2 shares.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_STM32_BXCAN_FILTER_H
#define ATHRILL_STM32_BXCAN_FILTER_H

#include "athrill_device_if.h"

#define BXCAN_FMR		0x200U
#define BXCAN_FM1R		0x204U
#define BXCAN_FS1R		0x20CU
#define BXCAN_FFA1R		0x214U
#define BXCAN_FA1R		0x21CU
#define BXCAN_FR		0x240U	/* two registers for each bank */
#define BXCAN_FILTER_BANKS	28U
#define BXCAN_FILTERS_END	(BXCAN_FR + (8U * BXCAN_FILTER_BANKS))

#define FMR_FINIT		(1U << 0)
#define FMR_CAN2SB_SHIFT	8U
#define FMR_CAN2SB_MASK		0x3FU

/* Reads a filter register by its offset in CAN1. 0: read */
typedef sint32 (*Stm32BxcanFilterRead)(void *context, uint32 offset, uint32 *value);

typedef struct {
	uint32 fifo;
	uint32 index;		/* the filter match index */
} Stm32BxcanMatch;

/*
 * The filter that takes a frame. identifier is as in RIxR: STID or EXID, IDE and RTR.
 * 1: match is set; 0: no filter takes it, or FINIT is set; -1: a register could not be read
 */
sint32 stm32_bxcan_filter(Stm32BxcanFilterRead read, void *context, std_bool can2, uint32 identifier,
	Stm32BxcanMatch *match);

#endif
