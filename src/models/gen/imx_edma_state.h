/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_EDMA_STATE_H
#define IMX_EDMA_STATE_H

#include "athrill_device_if.h"

static void imx_edma_state_fields(AthrillDmaDescriptor *u, const AthrillStateIo *io)
{
	uint32 cr = ATHRILL_STATE_U32(io, u, cr, UINT32_MAX);
	athrill_part_check_bits(io, cr, IMX_EDMA_CR_KEEP, "Invalid cr");
	uint32 es = ATHRILL_STATE_U32(io, u, es, UINT32_MAX);
	athrill_part_check_bits(io, es, IMX_EDMA_ES_KEEP, "Invalid es");
	ATHRILL_STATE_U32(io, u, erq, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, eei, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, irq_bits, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, err, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, ears, UINT32_MAX);
	uint32 channel = ATHRILL_STATE_U32(io, u, channel, 32U);
	uint32 left = ATHRILL_STATE_U32(io, u, left, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, from, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, to, UINT32_MAX);
	athrill_dma_state_arrays(u, io, channel, left);
}

#endif
