/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_GPT_REGS_H
#define IMX_GPT_REGS_H

#include "athrill_device_if.h"

#include "../athrill_timer_common_impl.h"

typedef enum {
	IMX_GPT_CR = 0x0U,
	IMX_GPT_PR = 0x4U,
	IMX_GPT_SR = 0x8U,
	IMX_GPT_IR = 0xCU,
	IMX_GPT_OCR1 = 0x10U,
	IMX_GPT_OCR2 = 0x14U,
	IMX_GPT_OCR3 = 0x18U,
	IMX_GPT_ICR1 = 0x1CU,
	IMX_GPT_ICR2 = 0x20U,
	IMX_GPT_CNT = 0x24U,
	IMX_GPT_NONE = -1
} ImxGptRegister;

enum {
	IMX_GPT_SIZE = 0x4000U,
	IMX_GPT_MINIMUM_REGION = 0x28U,
};

enum {
	IMX_GPT_CR_EN = 0x1U,
	IMX_GPT_CR_ENMOD = 0x2U,
	IMX_GPT_CR_MODES = 0x3CU,
	IMX_GPT_CR_CLKSRC = 0x1C0U,
	IMX_GPT_CR_FRR = 0x200U,
	IMX_GPT_CR_EN_24M = 0x400U,
	IMX_GPT_CR_SWR = 0x8000U,
	IMX_GPT_CR_PINS = 0x1FFF0000U,
	IMX_GPT_CR_FORCE = 0xE0000000U,
	IMX_GPT_CR_MASK = 0xFFFF87FFU
};

enum {
	IMX_GPT_PR_PRESCALER = 0xFFFU,
	IMX_GPT_PR_PRESCALER24M = 0xF000U,
	IMX_GPT_PR_MASK = 0xFFFFU
};

enum {
	IMX_GPT_SR_OF1 = 0x1U,
	IMX_GPT_SR_OF2 = 0x2U,
	IMX_GPT_SR_OF3 = 0x4U,
	IMX_GPT_SR_CAPTURE = 0x18U,
	IMX_GPT_SR_ROV = 0x20U,
	IMX_GPT_SR_MASK = 0x3FU
};

enum {
	IMX_GPT_IR_ENABLE = 0x3FU,
	IMX_GPT_IR_MASK = 0x3FU
};

enum {
	IMX_GPT_OCR1_MATCH = 0xFFFFFFFFU,
	IMX_GPT_OCR1_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPT_OCR2_MATCH = 0xFFFFFFFFU,
	IMX_GPT_OCR2_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPT_OCR3_MATCH = 0xFFFFFFFFU,
	IMX_GPT_OCR3_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPT_ICR1_CAPTURE = 0xFFFFFFFFU,
	IMX_GPT_ICR1_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPT_ICR2_CAPTURE = 0xFFFFFFFFU,
	IMX_GPT_ICR2_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPT_CNT_COUNT = 0xFFFFFFFFU,
	IMX_GPT_CNT_MASK = 0xFFFFFFFFU
};

typedef struct ImxGptRegs {
	uint32 cr;
	uint32 pr;
	uint32 ir;
	uint32 ocr1;
	uint32 ocr2;
	uint32 ocr3;
	uint32 status;
} ImxGptRegs;

static inline void imx_gpt_regs_state(ImxGptRegs *regs, const AthrillStateIo *io, uint32 *saved_cr, uint32 *saved_pr)
{
	uint32 cr = ATHRILL_STATE_U32(io, regs, cr, 0x1FFF07FFU);
	athrill_timer_check_bits(io, cr, 0x1FFF07FFU, "Invalid control bits");
	uint32 pr = ATHRILL_STATE_U32(io, regs, pr, 0xFFFFU);
	ATHRILL_STATE_U32(io, regs, ir, 0x3FU);
	ATHRILL_STATE_U32(io, regs, ocr1, 0xFFFFFFFFU);
	ATHRILL_STATE_U32(io, regs, ocr2, 0xFFFFFFFFU);
	ATHRILL_STATE_U32(io, regs, ocr3, 0xFFFFFFFFU);
	uint32 status = ATHRILL_STATE_U32(io, regs, status, 0x27U);
	athrill_timer_check_bits(io, status, 0x27U, "Invalid status bits");
	*saved_cr = cr;
	*saved_pr = pr;
}

static inline void imx_gpt_regs_reset(ImxGptRegs *regs)
{
	regs->cr = 0x0U;
	regs->pr = 0x0U;
	regs->ir = 0x0U;
	regs->ocr1 = 0xFFFFFFFFU;
	regs->ocr2 = 0xFFFFFFFFU;
	regs->ocr3 = 0xFFFFFFFFU;
	regs->status = 0x0U;
}

typedef struct {
	uint32 cnt;
} ImxGptValues;

static inline ImxGptRegister imx_gpt_regs_read(const ImxGptRegs *regs, const ImxGptValues *values,
	uint32 offset, uint32 *word)
{
	switch (offset) {
	case IMX_GPT_CR:
		*word = regs->cr;
		break;
	case IMX_GPT_PR:
		*word = regs->pr;
		break;
	case IMX_GPT_SR:
		*word = regs->status;
		break;
	case IMX_GPT_IR:
		*word = regs->ir;
		break;
	case IMX_GPT_OCR1:
		*word = regs->ocr1;
		break;
	case IMX_GPT_OCR2:
		*word = regs->ocr2;
		break;
	case IMX_GPT_OCR3:
		*word = regs->ocr3;
		break;
	case IMX_GPT_CNT:
		*word = (values->cnt & 0xFFFFFFFFU);
		break;
	default:
		*word = 0U;
		break;
	}
	return IMX_GPT_NONE;
}

static inline ImxGptRegister imx_gpt_regs_write(ImxGptRegs *regs, uint32 offset, uint32 word)
{
	switch (offset) {
	case IMX_GPT_CR:
		regs->cr = word & 0x1FFF07FFU;
		return IMX_GPT_CR;
	case IMX_GPT_PR:
		regs->pr = word & 0xFFFFU;
		break;
	case IMX_GPT_SR:
		regs->status &= ~(word & 0x27U);
		break;
	case IMX_GPT_IR:
		regs->ir = word & 0x3FU;
		break;
	case IMX_GPT_OCR1:
		regs->ocr1 = word & 0xFFFFFFFFU;
		break;
	case IMX_GPT_OCR2:
		regs->ocr2 = word & 0xFFFFFFFFU;
		break;
	case IMX_GPT_OCR3:
		regs->ocr3 = word & 0xFFFFFFFFU;
		break;
	default:
		break;
	}
	return IMX_GPT_NONE;
}

#endif
