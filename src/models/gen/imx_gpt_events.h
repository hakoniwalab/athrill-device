/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_GPT_EVENTS_H
#define IMX_GPT_EVENTS_H

#include "athrill_device_if.h"

#include "../athrill_timer_free_impl.h"

typedef struct {
	AthrillTimer timer;
	ImxGptRegs regs;
} ImxGpt;

static const AthrillTimerLayout imx_gpt_layout = {
	.window = IMX_GPT_SIZE, .control_offset = IMX_GPT_CR, .reset = IMX_GPT_CR_SWR,
	.clear_mask = IMX_GPT_CR_EN | IMX_GPT_CR_ENMOD, .clear_value = IMX_GPT_CR_ENMOD,
	.run_mask = IMX_GPT_CR_EN | IMX_GPT_CR_CLKSRC | IMX_GPT_CR_FRR,
	.run_value = IMX_GPT_CR_EN | (1U << 6U) | IMX_GPT_CR_FRR,
	.prescaler_mask = IMX_GPT_PR_PRESCALER,
	.channels = 3, .flags = { IMX_GPT_SR_OF1, IMX_GPT_SR_OF2, IMX_GPT_SR_OF3 }, .rollover = IMX_GPT_SR_ROV
};

static void imx_gpt_init(void *instance)
{
	ImxGpt *u = instance;
	u->timer.layout = &imx_gpt_layout;
	u->timer.control = &u->regs.cr;
	u->timer.prescaler = &u->regs.pr;
	u->timer.enable = &u->regs.ir;
	u->timer.status = &u->regs.status;
	u->timer.compare[0] = &u->regs.ocr1;
	u->timer.compare[1] = &u->regs.ocr2;
	u->timer.compare[2] = &u->regs.ocr3;
	imx_gpt_regs_reset(&u->regs);
}

static uint32 imx_gpt_event_read(void *instance, uint32 offset)
{
	ImxGpt *u = instance;
	ImxGptValues values = { .cnt = u->timer.count };
	uint32 word;
	imx_gpt_regs_read(&u->regs, &values, offset, &word);
	return word;
}

static void imx_gpt_event_write(void *instance, uint32 offset, uint32 word)
{
	ImxGpt *u = instance;
	imx_gpt_regs_write(&u->regs, offset, word);
}

static void imx_gpt_reset_words(void *instance)
{
	ImxGpt *u = instance;
	imx_gpt_regs_reset(&u->regs);
}

static sint32 imx_gpt_event_reset(void *instance)
{
	ImxGpt *u = instance;
	uint64 clock = athrill_timer_now(&u->timer.base);
	imx_gpt_reset_words(u);
	athrill_timer_reset(&u->timer, clock);
	return 0;
}

static void imx_gpt_event_loaded(void *instance)
{
	ImxGpt *u = instance;
	athrill_timer_loaded(&u->timer);
}

#endif
