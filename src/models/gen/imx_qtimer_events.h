/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_QTIMER_EVENTS_H
#define IMX_QTIMER_EVENTS_H

#include "athrill_device_if.h"

#include "../athrill_timer_reload_impl.h"

typedef struct {
	AthrillTimerReload timer;
	ImxQtimerRegs regs[IMX_QTIMER_COUNT];
} ImxQtimer;

static const AthrillReloadLayout imx_qtimer_layout = {
	.window = IMX_QTIMER_SIZE, .stride = IMX_QTIMER_STRIDE, .channels = IMX_QTIMER_COUNT,
	.enable_offset = IMX_QTIMER_ENABLE_OFFSET, .enable_mask = IMX_QTIMER_ENABLE_MASK,
	.enable_reset = IMX_QTIMER_ENABLE_RESET,
	.mode = IMX_QTIMER_CTRL_CM,
	.source = IMX_QTIMER_CTRL_PCS,
	.direction = IMX_QTIMER_CTRL_DIR,
	.once = IMX_QTIMER_CTRL_ONCE,
	.length = IMX_QTIMER_CTRL_LENGTH,
	.output = IMX_QTIMER_CTRL_OUTMODE,
	.pin = IMX_QTIMER_SCTRL_OEN,
	.polarity = IMX_QTIMER_SCTRL_OPS,
	.overflow = IMX_QTIMER_SCTRL_TOF,
	.overflow_ie = IMX_QTIMER_SCTRL_TOFIE,
	.match = IMX_QTIMER_SCTRL_TCF,
	.match_ie = IMX_QTIMER_SCTRL_TCFIE,
	.first = IMX_QTIMER_CSCTRL_TCF1,
	.first_ie = IMX_QTIMER_CSCTRL_TCF1EN,
	.second = IMX_QTIMER_CSCTRL_TCF2,
	.second_ie = IMX_QTIMER_CSCTRL_TCF2EN,
	.load_first = IMX_QTIMER_CSCTRL_CL1,
	.load_second = IMX_QTIMER_CSCTRL_CL2,
};

static void imx_qtimer_init(void *instance)
{
	ImxQtimer *u = instance;
	u->timer.layout = &imx_qtimer_layout;
	ATHRILL_RELOAD_CHANNELS(IMX_QTIMER_COUNT, i,
		AthrillReloadCounter *c = &u->timer.counters[i];
		c->load = &u->regs[i].load;
		c->comp1 = &u->regs[i].comp1;
		c->comp2 = &u->regs[i].comp2;
		c->cmpld1 = &u->regs[i].cmpld1;
		c->cmpld2 = &u->regs[i].cmpld2;
		c->ctrl = &u->regs[i].ctrl;
		c->sctrl = &u->regs[i].sctrl;
		c->csctrl = &u->regs[i].csctrl;
	);
}

static uint32 imx_qtimer_event_read(void *instance, uint32 i, uint32 offset)
{
	ImxQtimer *u = instance;
	const AthrillReloadCounter *c = &u->timer.counters[i];
	ImxQtimerValues values = { .cntr = c->count, .csctrl_oflag = c->oflag };
	uint32 word;
	imx_qtimer_regs_read(&u->regs[i], &values, offset, &word);
	return word;
}

static std_bool imx_qtimer_event_write(void *instance, uint32 i, uint32 offset, uint32 word)
{
	ImxQtimer *u = instance;
	return imx_qtimer_regs_write(&u->regs[i], offset, word) == IMX_QTIMER_CNTR;
}

static sint32 imx_qtimer_event_reset(void *instance)
{
	ImxQtimer *u = instance;
	uint64 clock = athrill_timer_now(&u->timer.base);
	ATHRILL_RELOAD_CHANNELS(IMX_QTIMER_COUNT, i, imx_qtimer_regs_reset(&u->regs[i]););
	athrill_reload_reset(&u->timer, clock);
	return 0;
}

static void imx_qtimer_event_loaded(void *instance)
{
	ImxQtimer *u = instance;
	athrill_reload_loaded(&u->timer);
}

#endif
