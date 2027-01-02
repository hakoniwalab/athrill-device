/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_GPT_STATE_H
#define IMX_GPT_STATE_H

#include "athrill_device_if.h"

static void imx_gpt_state_fields(ImxGpt *u, const AthrillStateIo *io)
{
	uint32 cr;
	uint32 pr;
	imx_gpt_regs_state(&u->regs, io, &cr, &pr);
	athrill_timer_state(&u->timer, io, cr, pr);
}

#endif
