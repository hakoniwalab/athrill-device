/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_QTIMER_STATE_H
#define IMX_QTIMER_STATE_H

#include "athrill_device_if.h"

static void imx_qtimer_state_fields(ImxQtimer *u, const AthrillStateIo *io)
{
	AthrillTimerReload *timer = &u->timer;

	ATHRILL_RELOAD_CHANNELS(IMX_QTIMER_COUNT, i,
		ImxQtimerRegs *regs = &u->regs[i];
		ATHRILL_STATE_U16(io, regs, comp1, 0xFFFFU);
		ATHRILL_STATE_U16(io, regs, comp2, 0xFFFFU);
		ATHRILL_STATE_U16(io, regs, capt, 0xFFFFU);
		ATHRILL_STATE_U16(io, regs, load, 0xFFFFU);
		ATHRILL_STATE_U16(io, regs, hold, 0xFFFFU);
		uint16 ctrl = ATHRILL_STATE_U16(io, regs, ctrl, 0xFFFFU);
		uint16 sctrl = ATHRILL_STATE_U16(io, regs, sctrl, 0xFFFFU);
		athrill_part_check_bits(io, sctrl, 0xF6FBU, "Invalid status and control bits");
		ATHRILL_STATE_U16(io, regs, cmpld1, 0xFFFFU);
		ATHRILL_STATE_U16(io, regs, cmpld2, 0xFFFFU);
		uint16 csctrl = ATHRILL_STATE_U16(io, regs, csctrl, 0xFFFFU);
		athrill_part_check_bits(io, csctrl, 0xFCFFU, "Invalid compare control bits");
		ATHRILL_STATE_U16(io, regs, filt, 0x7FFU);
		ATHRILL_STATE_U16(io, regs, dma, 0x7U);
		athrill_reload_state(&u->timer.counters[i], io, u->timer.layout, ctrl);
	);
	ATHRILL_STATE_U16(io, timer, enbl, 15U);
	ATHRILL_STATE_U64(io, timer, last);
}

#endif
