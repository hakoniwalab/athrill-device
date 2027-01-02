/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_GPT_STATE_H
#define IMX_GPT_STATE_H

#include "athrill_device_if.h"

static void imx_gpt_state_fields(ImxGpt *u, const AthrillStateIo *io)
{
	ImxGptRegs *regs = &u->regs;
	uint32 cr = ATHRILL_STATE_U32(io, regs, cr, 0x1FFF07FFU);
	athrill_part_check_bits(io, cr, 0x1FFF07FFU, "Invalid control bits");
	uint32 pr = ATHRILL_STATE_U32(io, regs, pr, 0xFFFFU);
	ATHRILL_STATE_U32(io, regs, ir, 0x3FU);
	ATHRILL_STATE_U32(io, regs, ocr1, 0xFFFFFFFFU);
	ATHRILL_STATE_U32(io, regs, ocr2, 0xFFFFFFFFU);
	ATHRILL_STATE_U32(io, regs, ocr3, 0xFFFFFFFFU);
	uint32 status = ATHRILL_STATE_U32(io, regs, status, 0x27U);
	athrill_part_check_bits(io, status, 0x27U, "Invalid status bits");
	athrill_timer_state(&u->timer, io, cr, pr);
}

#endif
