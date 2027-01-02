/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_QTIMER_REGS_H
#define IMX_QTIMER_REGS_H

#include "athrill_device_if.h"

typedef enum {
	IMX_QTIMER_COMP1 = 0x0U,
	IMX_QTIMER_COMP2 = 0x2U,
	IMX_QTIMER_CAPT = 0x4U,
	IMX_QTIMER_LOAD = 0x6U,
	IMX_QTIMER_HOLD = 0x8U,
	IMX_QTIMER_CNTR = 0xAU,
	IMX_QTIMER_CTRL = 0xCU,
	IMX_QTIMER_SCTRL = 0xEU,
	IMX_QTIMER_CMPLD1 = 0x10U,
	IMX_QTIMER_CMPLD2 = 0x12U,
	IMX_QTIMER_CSCTRL = 0x14U,
	IMX_QTIMER_FILT = 0x16U,
	IMX_QTIMER_DMA = 0x18U,
	IMX_QTIMER_NONE = -1
} ImxQtimerRegister;

enum {
	IMX_QTIMER_SIZE = 0x4000U,
	IMX_QTIMER_ENABLE_MASK = 0xFU,
	IMX_QTIMER_ENABLE_OFFSET = 0x1EU,
	IMX_QTIMER_ENABLE_RESET = 0xFU,
	IMX_QTIMER_MINIMUM_REGION = 0x7AU,
};

enum {
	IMX_QTIMER_START = 0x0U,
	IMX_QTIMER_STRIDE = 0x20U,
	IMX_QTIMER_COUNT = 0x4U,
	IMX_QTIMER_LAST = 0xDU,
};

enum {
	IMX_QTIMER_COMP1_VALUE = 0xFFFFU,
	IMX_QTIMER_COMP1_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_COMP2_VALUE = 0xFFFFU,
	IMX_QTIMER_COMP2_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_CAPT_VALUE = 0xFFFFU,
	IMX_QTIMER_CAPT_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_LOAD_VALUE = 0xFFFFU,
	IMX_QTIMER_LOAD_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_HOLD_VALUE = 0xFFFFU,
	IMX_QTIMER_HOLD_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_CNTR_COUNT = 0xFFFFU,
	IMX_QTIMER_CNTR_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_CTRL_OUTMODE = 0x7U,
	IMX_QTIMER_CTRL_COINIT = 0x8U,
	IMX_QTIMER_CTRL_DIR = 0x10U,
	IMX_QTIMER_CTRL_LENGTH = 0x20U,
	IMX_QTIMER_CTRL_ONCE = 0x40U,
	IMX_QTIMER_CTRL_SCS = 0x180U,
	IMX_QTIMER_CTRL_PCS = 0x1E00U,
	IMX_QTIMER_CTRL_CM = 0xE000U,
	IMX_QTIMER_CTRL_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_SCTRL_OEN = 0x1U,
	IMX_QTIMER_SCTRL_OPS = 0x2U,
	IMX_QTIMER_SCTRL_FORCE = 0x4U,
	IMX_QTIMER_SCTRL_OPTIONS = 0xF8U,
	IMX_QTIMER_SCTRL_INPUT = 0x100U,
	IMX_QTIMER_SCTRL_INPUTS = 0x600U,
	IMX_QTIMER_SCTRL_IEF = 0x800U,
	IMX_QTIMER_SCTRL_TOFIE = 0x1000U,
	IMX_QTIMER_SCTRL_TOF = 0x2000U,
	IMX_QTIMER_SCTRL_TCFIE = 0x4000U,
	IMX_QTIMER_SCTRL_TCF = 0x8000U,
	IMX_QTIMER_SCTRL_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_CMPLD1_VALUE = 0xFFFFU,
	IMX_QTIMER_CMPLD1_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_CMPLD2_VALUE = 0xFFFFU,
	IMX_QTIMER_CMPLD2_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_CSCTRL_CL1 = 0x3U,
	IMX_QTIMER_CSCTRL_CL2 = 0xCU,
	IMX_QTIMER_CSCTRL_TCF1 = 0x10U,
	IMX_QTIMER_CSCTRL_TCF2 = 0x20U,
	IMX_QTIMER_CSCTRL_TCF1EN = 0x40U,
	IMX_QTIMER_CSCTRL_TCF2EN = 0x80U,
	IMX_QTIMER_CSCTRL_OFLAG = 0x100U,
	IMX_QTIMER_CSCTRL_UP = 0x200U,
	IMX_QTIMER_CSCTRL_OPTIONS = 0xFC00U,
	IMX_QTIMER_CSCTRL_MASK = 0xFFFFU
};

enum {
	IMX_QTIMER_FILT_FILTER = 0x7FFU,
	IMX_QTIMER_FILT_MASK = 0x7FFU
};

enum {
	IMX_QTIMER_DMA_ENABLES = 0x7U,
	IMX_QTIMER_DMA_MASK = 0x7U
};

typedef struct ImxQtimerRegs {
	uint16 comp1;
	uint16 comp2;
	uint16 capt;
	uint16 load;
	uint16 hold;
	uint16 ctrl;
	uint16 sctrl;
	uint16 cmpld1;
	uint16 cmpld2;
	uint16 csctrl;
	uint16 filt;
	uint16 dma;
} ImxQtimerRegs;

static inline void imx_qtimer_regs_reset(ImxQtimerRegs *regs)
{
	regs->comp1 = 0x0U;
	regs->comp2 = 0x0U;
	regs->capt = 0x0U;
	regs->load = 0x0U;
	regs->hold = 0x0U;
	regs->ctrl = 0x0U;
	regs->sctrl = 0x0U;
	regs->cmpld1 = 0x0U;
	regs->cmpld2 = 0x0U;
	regs->csctrl = 0x0U;
	regs->filt = 0x0U;
	regs->dma = 0x0U;
}

typedef struct {
	uint32 cntr;
	uint32 csctrl_oflag;
} ImxQtimerValues;

static inline ImxQtimerRegister imx_qtimer_regs_read(const ImxQtimerRegs *regs, const ImxQtimerValues *values,
	uint32 offset, uint32 *word)
{
	switch (offset) {
	case IMX_QTIMER_COMP1:
		*word = regs->comp1;
		break;
	case IMX_QTIMER_COMP2:
		*word = regs->comp2;
		break;
	case IMX_QTIMER_CAPT:
		*word = regs->capt;
		break;
	case IMX_QTIMER_LOAD:
		*word = regs->load;
		break;
	case IMX_QTIMER_HOLD:
		*word = regs->hold;
		break;
	case IMX_QTIMER_CNTR:
		*word = (values->cntr & 0xFFFFU);
		break;
	case IMX_QTIMER_CTRL:
		*word = regs->ctrl;
		break;
	case IMX_QTIMER_SCTRL:
		*word = regs->sctrl;
		break;
	case IMX_QTIMER_CMPLD1:
		*word = regs->cmpld1;
		break;
	case IMX_QTIMER_CMPLD2:
		*word = regs->cmpld2;
		break;
	case IMX_QTIMER_CSCTRL:
		*word = regs->csctrl |
			(values->csctrl_oflag ? IMX_QTIMER_CSCTRL_OFLAG : 0U);
		break;
	case IMX_QTIMER_FILT:
		*word = regs->filt;
		break;
	case IMX_QTIMER_DMA:
		*word = regs->dma;
		break;
	default:
		*word = 0U;
		break;
	}
	return IMX_QTIMER_NONE;
}

static inline ImxQtimerRegister imx_qtimer_regs_write(ImxQtimerRegs *regs, uint32 offset, uint32 word)
{
	switch (offset) {
	case IMX_QTIMER_COMP1:
		regs->comp1 = word & 0xFFFFU;
		break;
	case IMX_QTIMER_COMP2:
		regs->comp2 = word & 0xFFFFU;
		break;
	case IMX_QTIMER_CAPT:
		regs->capt = word & 0xFFFFU;
		break;
	case IMX_QTIMER_LOAD:
		regs->load = word & 0xFFFFU;
		break;
	case IMX_QTIMER_HOLD:
		regs->hold = word & 0xFFFFU;
		break;
	case IMX_QTIMER_CNTR:
		return IMX_QTIMER_CNTR;
	case IMX_QTIMER_CTRL:
		regs->ctrl = word & 0xFFFFU;
		break;
	case IMX_QTIMER_SCTRL:
		regs->sctrl = (word & 0x56FBU) | (regs->sctrl & word & 0xA000U);
		break;
	case IMX_QTIMER_CMPLD1:
		regs->cmpld1 = word & 0xFFFFU;
		break;
	case IMX_QTIMER_CMPLD2:
		regs->cmpld2 = word & 0xFFFFU;
		break;
	case IMX_QTIMER_CSCTRL:
		regs->csctrl = (word & 0xFCCFU) | (regs->csctrl & word & 0x30U);
		break;
	case IMX_QTIMER_FILT:
		regs->filt = word & 0x7FFU;
		break;
	case IMX_QTIMER_DMA:
		regs->dma = word & 0x7U;
		break;
	default:
		break;
	}
	return IMX_QTIMER_NONE;
}

#endif
