/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_GPIO_REGS_H
#define IMX_GPIO_REGS_H

#include "athrill_device_if.h"

typedef enum {
	IMX_GPIO_DR = 0x0U,
	IMX_GPIO_GDIR = 0x4U,
	IMX_GPIO_PSR = 0x8U,
	IMX_GPIO_ICR1 = 0xCU,
	IMX_GPIO_ICR2 = 0x10U,
	IMX_GPIO_IMR = 0x14U,
	IMX_GPIO_ISR = 0x18U,
	IMX_GPIO_EDGE_SEL = 0x1CU,
	IMX_GPIO_DR_SET = 0x84U,
	IMX_GPIO_DR_CLEAR = 0x88U,
	IMX_GPIO_DR_TOGGLE = 0x8CU,
	IMX_GPIO_NONE = -1
} ImxGpioRegister;

enum {
	IMX_GPIO_SIZE = 0x4000U,
	IMX_GPIO_MINIMUM_REGION = 0x90U,
};

enum {
	IMX_GPIO_DR_DATA = 0xFFFFFFFFU,
	IMX_GPIO_DR_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_GDIR_DIRECTION = 0xFFFFFFFFU,
	IMX_GPIO_GDIR_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_PSR_PADS = 0xFFFFFFFFU,
	IMX_GPIO_PSR_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_ICR1_MODES = 0xFFFFFFFFU,
	IMX_GPIO_ICR1_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_ICR2_MODES = 0xFFFFFFFFU,
	IMX_GPIO_ICR2_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_IMR_ENABLE = 0xFFFFFFFFU,
	IMX_GPIO_IMR_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_ISR_STATUS = 0xFFFFFFFFU,
	IMX_GPIO_ISR_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_EDGE_SEL_BOTH = 0xFFFFFFFFU,
	IMX_GPIO_EDGE_SEL_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_DR_SET_SET = 0xFFFFFFFFU,
	IMX_GPIO_DR_SET_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_DR_CLEAR_CLEAR = 0xFFFFFFFFU,
	IMX_GPIO_DR_CLEAR_MASK = 0xFFFFFFFFU
};

enum {
	IMX_GPIO_DR_TOGGLE_TOGGLE = 0xFFFFFFFFU,
	IMX_GPIO_DR_TOGGLE_MASK = 0xFFFFFFFFU
};

typedef struct ImxGpioRegs {
	uint32 icr1;
	uint32 icr2;
	uint32 edge_sel;
} ImxGpioRegs;

static inline void imx_gpio_regs_state(ImxGpioRegs *regs, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, regs, icr1, 0xFFFFFFFFU);
	ATHRILL_STATE_U32(io, regs, icr2, 0xFFFFFFFFU);
	ATHRILL_STATE_U32(io, regs, edge_sel, 0xFFFFFFFFU);
}

static inline void imx_gpio_regs_reset(ImxGpioRegs *regs)
{
	regs->icr1 = 0x0U;
	regs->icr2 = 0x0U;
	regs->edge_sel = 0x0U;
}

typedef struct {
	uint32 offset;
	uint32 shift;
	uint32 mask;
} ImxGpioAccess;

static inline std_bool imx_gpio_regs_access(uint64 base, uint64 address, uint32 size, ImxGpioAccess *access)
{
	uint64 offset = address - base;

	if (size != 4U || address < base ||
	    offset > IMX_GPIO_SIZE - size || (address & 3U) + size > 4U) {
		return FALSE;
	}
	access->offset = (uint32)offset & ~3U;
	access->shift = ((uint32)offset & 3U) * 8U;
	access->mask = (uint32)((1ULL << (size * 8U)) - 1U);
	return TRUE;
}

static inline uint32 imx_gpio_regs_extract(const ImxGpioAccess *access, uint32 word)
{
	return (word >> access->shift) & access->mask;
}

static inline uint32 imx_gpio_regs_place(const ImxGpioAccess *access, uint64 data)
{
	return ((uint32)data & access->mask) << access->shift;
}

typedef struct {
	uint32 dr;
	uint32 gdir;
	uint32 psr;
	uint32 imr;
	uint32 isr;
} ImxGpioValues;

static inline ImxGpioRegister imx_gpio_regs_read(const ImxGpioRegs *regs, const ImxGpioValues *values,
	uint32 offset, uint32 *word)
{
	switch (offset) {
	case IMX_GPIO_DR:
		*word = (values->dr & 0xFFFFFFFFU);
		break;
	case IMX_GPIO_GDIR:
		*word = (values->gdir & 0xFFFFFFFFU);
		break;
	case IMX_GPIO_PSR:
		*word = (values->psr & 0xFFFFFFFFU);
		break;
	case IMX_GPIO_ICR1:
		*word = regs->icr1;
		break;
	case IMX_GPIO_ICR2:
		*word = regs->icr2;
		break;
	case IMX_GPIO_IMR:
		*word = (values->imr & 0xFFFFFFFFU);
		break;
	case IMX_GPIO_ISR:
		*word = (values->isr & 0xFFFFFFFFU);
		break;
	case IMX_GPIO_EDGE_SEL:
		*word = regs->edge_sel;
		break;
	default:
		*word = 0U;
		break;
	}
	return IMX_GPIO_NONE;
}

static inline ImxGpioRegister imx_gpio_regs_write(ImxGpioRegs *regs, uint32 offset, uint32 word)
{
	switch (offset) {
	case IMX_GPIO_DR:
		return IMX_GPIO_DR;
	case IMX_GPIO_GDIR:
		return IMX_GPIO_GDIR;
	case IMX_GPIO_ICR1:
		regs->icr1 = word & 0xFFFFFFFFU;
		return IMX_GPIO_ICR1;
	case IMX_GPIO_ICR2:
		regs->icr2 = word & 0xFFFFFFFFU;
		return IMX_GPIO_ICR2;
	case IMX_GPIO_IMR:
		return IMX_GPIO_IMR;
	case IMX_GPIO_ISR:
		return IMX_GPIO_ISR;
	case IMX_GPIO_EDGE_SEL:
		regs->edge_sel = word & 0xFFFFFFFFU;
		return IMX_GPIO_EDGE_SEL;
	case IMX_GPIO_DR_SET:
		return IMX_GPIO_DR_SET;
	case IMX_GPIO_DR_CLEAR:
		return IMX_GPIO_DR_CLEAR;
	case IMX_GPIO_DR_TOGGLE:
		return IMX_GPIO_DR_TOGGLE;
	default:
		break;
	}
	return IMX_GPIO_NONE;
}

#endif
