/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef LPUART_REGS_H
#define LPUART_REGS_H

#include "athrill_device_if.h"

typedef enum {
	LPUART_VERID = 0x0U,
	LPUART_PARAM = 0x4U,
	LPUART_GLOBAL = 0x8U,
	LPUART_PINCFG = 0xCU,
	LPUART_BAUD = 0x10U,
	LPUART_STAT = 0x14U,
	LPUART_CTRL = 0x18U,
	LPUART_DATA = 0x1CU,
	LPUART_MATCH = 0x20U,
	LPUART_MODIR = 0x24U,
	LPUART_FIFO = 0x28U,
	LPUART_WATER = 0x2CU,
	LPUART_NONE = -1
} LpuartRegister;

enum {
	LPUART_SIZE = 0x4000U,
	LPUART_FIFO_WORDS = 0x4U,
	LPUART_MINIMUM_REGION = 0x30U,
};

enum {
	LPUART_VERID_FEATURE = 0xFFFFU,
	LPUART_VERID_MINOR = 0xFF0000U,
	LPUART_VERID_MAJOR = 0xFF000000U,
	LPUART_VERID_MASK = 0xFFFFFFFFU
};

enum {
	LPUART_PARAM_TXFIFO = 0xFFU,
	LPUART_PARAM_RXFIFO = 0xFF00U,
	LPUART_PARAM_MASK = 0xFFFFU
};

enum {
	LPUART_GLOBAL_RST = 0x2U,
	LPUART_GLOBAL_MASK = 0x2U
};

enum {
	LPUART_PINCFG_TRGSEL = 0x3U,
	LPUART_PINCFG_MASK = 0x3U
};

enum {
	LPUART_BAUD_SBR = 0x1FFFU,
	LPUART_BAUD_SBNS = 0x2000U,
	LPUART_BAUD_RXEDGIE = 0x4000U,
	LPUART_BAUD_LBKDIE = 0x8000U,
	LPUART_BAUD_RESYNCDIS = 0x10000U,
	LPUART_BAUD_BOTHEDGE = 0x20000U,
	LPUART_BAUD_MATCFG = 0xC0000U,
	LPUART_BAUD_RDMAE = 0x200000U,
	LPUART_BAUD_TDMAE = 0x800000U,
	LPUART_BAUD_OSR = 0x1F000000U,
	LPUART_BAUD_M10 = 0x20000000U,
	LPUART_BAUD_MAEN2 = 0x40000000U,
	LPUART_BAUD_MAEN1 = 0x80000000U,
	LPUART_BAUD_MASK = 0xFFAFFFFFU
};

enum {
	LPUART_STAT_MA2F = 0x4000U,
	LPUART_STAT_MA1F = 0x8000U,
	LPUART_STAT_PF = 0x10000U,
	LPUART_STAT_FE = 0x20000U,
	LPUART_STAT_NF = 0x40000U,
	LPUART_STAT_OR = 0x80000U,
	LPUART_STAT_IDLE = 0x100000U,
	LPUART_STAT_RDRF = 0x200000U,
	LPUART_STAT_TC = 0x400000U,
	LPUART_STAT_TDRE = 0x800000U,
	LPUART_STAT_RAF = 0x1000000U,
	LPUART_STAT_LBKDE = 0x2000000U,
	LPUART_STAT_BRK13 = 0x4000000U,
	LPUART_STAT_RWUID = 0x8000000U,
	LPUART_STAT_RXINV = 0x10000000U,
	LPUART_STAT_MSBF = 0x20000000U,
	LPUART_STAT_RXEDGIF = 0x40000000U,
	LPUART_STAT_LBKDIF = 0x80000000U,
	LPUART_STAT_MASK = 0xFFFFC000U
};

enum {
	LPUART_CTRL_PT = 0x1U,
	LPUART_CTRL_PE = 0x2U,
	LPUART_CTRL_ILT = 0x4U,
	LPUART_CTRL_WAKE = 0x8U,
	LPUART_CTRL_M = 0x10U,
	LPUART_CTRL_RSRC = 0x20U,
	LPUART_CTRL_DOZEEN = 0x40U,
	LPUART_CTRL_LOOPS = 0x80U,
	LPUART_CTRL_IDLECFG = 0x700U,
	LPUART_CTRL_M7 = 0x800U,
	LPUART_CTRL_MA2IE = 0x4000U,
	LPUART_CTRL_MA1IE = 0x8000U,
	LPUART_CTRL_SBK = 0x10000U,
	LPUART_CTRL_RWU = 0x20000U,
	LPUART_CTRL_RE = 0x40000U,
	LPUART_CTRL_TE = 0x80000U,
	LPUART_CTRL_ILIE = 0x100000U,
	LPUART_CTRL_RIE = 0x200000U,
	LPUART_CTRL_TCIE = 0x400000U,
	LPUART_CTRL_TIE = 0x800000U,
	LPUART_CTRL_PEIE = 0x1000000U,
	LPUART_CTRL_FEIE = 0x2000000U,
	LPUART_CTRL_NEIE = 0x4000000U,
	LPUART_CTRL_ORIE = 0x8000000U,
	LPUART_CTRL_TXINV = 0x10000000U,
	LPUART_CTRL_TXDIR = 0x20000000U,
	LPUART_CTRL_R9T8 = 0x40000000U,
	LPUART_CTRL_R8T9 = 0x80000000U,
	LPUART_CTRL_MASK = 0xFFFFCFFFU
};

enum {
	LPUART_DATA_DATA = 0x3FFU,
	LPUART_DATA_IDLINE = 0x800U,
	LPUART_DATA_RXEMPT = 0x1000U,
	LPUART_DATA_FRETSC = 0x2000U,
	LPUART_DATA_PARITYE = 0x4000U,
	LPUART_DATA_NOISY = 0x8000U,
	LPUART_DATA_MASK = 0xFBFFU
};

enum {
	LPUART_MATCH_MA1 = 0x3FFU,
	LPUART_MATCH_MA2 = 0x3FF0000U,
	LPUART_MATCH_MASK = 0x3FF03FFU
};

enum {
	LPUART_MODIR_TXCTSE = 0x1U,
	LPUART_MODIR_TXRTSE = 0x2U,
	LPUART_MODIR_TXRTSPOL = 0x4U,
	LPUART_MODIR_RXRTSE = 0x8U,
	LPUART_MODIR_TXCTSC = 0x10U,
	LPUART_MODIR_TXCTSSRC = 0x20U,
	LPUART_MODIR_RTSWATER = 0x300U,
	LPUART_MODIR_TNP = 0x30000U,
	LPUART_MODIR_IREN = 0x40000U,
	LPUART_MODIR_MASK = 0x7033FU
};

enum {
	LPUART_FIFO_RXFIFOSIZE = 0x7U,
	LPUART_FIFO_RXFE = 0x8U,
	LPUART_FIFO_TXFIFOSIZE = 0x70U,
	LPUART_FIFO_TXFE = 0x80U,
	LPUART_FIFO_RXUFE = 0x100U,
	LPUART_FIFO_TXOFE = 0x200U,
	LPUART_FIFO_RXIDEN = 0x1C00U,
	LPUART_FIFO_RXFLUSH = 0x4000U,
	LPUART_FIFO_TXFLUSH = 0x8000U,
	LPUART_FIFO_RXUF = 0x10000U,
	LPUART_FIFO_TXOF = 0x20000U,
	LPUART_FIFO_RXEMPT = 0x400000U,
	LPUART_FIFO_TXEMPT = 0x800000U,
	LPUART_FIFO_MASK = 0xC3DFFFU
};

enum {
	LPUART_WATER_TXWATER = 0x3U,
	LPUART_WATER_TXCOUNT = 0x700U,
	LPUART_WATER_RXWATER = 0x30000U,
	LPUART_WATER_RXCOUNT = 0x7000000U,
	LPUART_WATER_MASK = 0x7030703U
};

typedef struct LpuartRegs {
	uint32 global;
	uint32 pincfg;
	uint32 baud;
	uint32 stat;
	uint32 ctrl;
	uint32 match;
	uint32 modir;
	uint32 fifo_setup;
	uint32 water;
} LpuartRegs;

static inline void lpuart_regs_state(LpuartRegs *regs, const AthrillStateIo *io)
{
	uint32 global = ATHRILL_STATE_U32(io, regs, global, 0x2U);

	if (global & ~0x2U) {
		io->refuse(io->context, "invalid global register");
	}
	ATHRILL_STATE_U32(io, regs, pincfg, 0x3U);
	uint32 baud = ATHRILL_STATE_U32(io, regs, baud, 0xFFAFFFFFU);

	if (baud & ~0xFFAFFFFFU) {
		io->refuse(io->context, "invalid baud register");
	}
	uint32 stat = ATHRILL_STATE_U32(io, regs, stat, 0x3E100000U);

	if (stat & ~0x3E100000U) {
		io->refuse(io->context, "invalid status register");
	}
	uint32 ctrl = ATHRILL_STATE_U32(io, regs, ctrl, 0xFFFFCFFFU);

	if (ctrl & ~0xFFFFCFFFU) {
		io->refuse(io->context, "invalid control register");
	}
	uint32 match = ATHRILL_STATE_U32(io, regs, match, 0x3FF03FFU);

	if (match & ~0x3FF03FFU) {
		io->refuse(io->context, "invalid match register");
	}
	uint32 modir = ATHRILL_STATE_U32(io, regs, modir, 0x7033FU);

	if (modir & ~0x7033FU) {
		io->refuse(io->context, "invalid modem register");
	}
	uint32 fifo_setup = ATHRILL_STATE_U32(io, regs, fifo_setup, 0x31F88U);

	if (fifo_setup & ~0x31F88U) {
		io->refuse(io->context, "invalid FIFO register");
	}
	uint32 water = ATHRILL_STATE_U32(io, regs, water, 0x30003U);

	if (water & ~0x30003U) {
		io->refuse(io->context, "invalid watermark register");
	}
}

static inline void lpuart_regs_reset(LpuartRegs *regs)
{
	regs->global = 0x0U;
	regs->pincfg = 0x0U;
	regs->baud = 0xF000004U;
	regs->stat = 0x0U;
	regs->ctrl = 0x0U;
	regs->match = 0x0U;
	regs->modir = 0x0U;
	regs->fifo_setup = 0x0U;
	regs->water = 0x0U;
}

typedef struct {
	uint32 offset;
	uint32 shift;
	uint32 mask;
} LpuartAccess;

static inline std_bool lpuart_regs_access(uint64 base, uint64 address, uint32 size, LpuartAccess *access)
{
	uint64 offset = address - base;

	if ((size != 4U && !((size == 1U || size == 2U) && (offset == LPUART_DATA))) || address < base ||
	    offset > LPUART_SIZE - size || (address & 3U) + size > 4U) {
		return FALSE;
	}
	access->offset = (uint32)offset & ~3U;
	access->shift = ((uint32)offset & 3U) * 8U;
	access->mask = (uint32)((1ULL << (size * 8U)) - 1U);
	return TRUE;
}

static inline uint32 lpuart_regs_extract(const LpuartAccess *access, uint32 word)
{
	return (word >> access->shift) & access->mask;
}

static inline uint32 lpuart_regs_place(const LpuartAccess *access, uint64 data)
{
	return ((uint32)data & access->mask) << access->shift;
}

typedef struct {
	uint32 stat;
	uint32 fifo;
	uint32 water;
} LpuartValues;

static inline LpuartRegister lpuart_regs_read(const LpuartRegs *regs, const LpuartValues *values,
	uint32 offset, uint32 *word)
{
	switch (offset) {
	case LPUART_VERID:
		*word = 0x4010003U;
		break;
	case LPUART_PARAM:
		*word = 0x202U;
		break;
	case LPUART_GLOBAL:
		*word = regs->global;
		break;
	case LPUART_PINCFG:
		*word = regs->pincfg;
		break;
	case LPUART_BAUD:
		*word = regs->baud;
		break;
	case LPUART_STAT:
		*word = regs->stat |
			(values->stat & 0xE80000U);
		break;
	case LPUART_CTRL:
		*word = regs->ctrl;
		break;
	case LPUART_DATA:
		return LPUART_DATA;
	case LPUART_MATCH:
		*word = regs->match;
		break;
	case LPUART_MODIR:
		*word = regs->modir;
		break;
	case LPUART_FIFO:
		*word = regs->fifo_setup |
			(values->fifo & 0xC00000U) |
			0x11U;
		break;
	case LPUART_WATER:
		*word = regs->water |
			(values->water & 0x7000700U);
		break;
	default:
		*word = 0U;
		break;
	}
	return LPUART_NONE;
}

static inline LpuartRegister lpuart_regs_write(LpuartRegs *regs, uint32 offset, uint32 word)
{
	switch (offset) {
	case LPUART_GLOBAL:
		regs->global = word & 0x2U;
		return LPUART_GLOBAL;
	case LPUART_PINCFG:
		regs->pincfg = word & 0x3U;
		break;
	case LPUART_BAUD:
		regs->baud = word & 0xFFAFFFFFU;
		return LPUART_BAUD;
	case LPUART_STAT:
		regs->stat = (regs->stat & 0x100000U) | (word & 0x3E000000U);
		regs->stat &= ~(word & 0x100000U);
		return LPUART_STAT;
	case LPUART_CTRL:
		regs->ctrl = word & 0xFFFFCFFFU;
		return LPUART_CTRL;
	case LPUART_DATA:
		return LPUART_DATA;
	case LPUART_MATCH:
		regs->match = word & 0x3FF03FFU;
		break;
	case LPUART_MODIR:
		regs->modir = word & 0x7033FU;
		break;
	case LPUART_FIFO:
		regs->fifo_setup = (regs->fifo_setup & 0x30000U) | (word & 0x1F88U);
		regs->fifo_setup &= ~(word & 0x30000U);
		return LPUART_FIFO;
	case LPUART_WATER:
		regs->water = word & 0x30003U;
		break;
	default:
		break;
	}
	return LPUART_NONE;
}

static inline uint32 lpuart_clear_overrun(uint32 word)
{
	return (word & 0x80000U) >> 19U;
}

static inline uint32 lpuart_complete_irq_enabled(uint32 word)
{
	return (word & 0x400000U) >> 22U;
}

static inline uint32 lpuart_flush_receive(uint32 word)
{
	return (word & 0x4000U) >> 14U;
}

static inline uint32 lpuart_flush_transmit(uint32 word)
{
	return (word & 0x8000U) >> 15U;
}

static inline uint32 lpuart_gives_rts(uint32 word)
{
	return (word & 0x8U) >> 3U;
}

static inline uint32 lpuart_idle(uint32 word)
{
	return (word & 0x100000U) >> 20U;
}

static inline uint32 lpuart_idle_irq_enabled(uint32 word)
{
	return (word & 0x100000U) >> 20U;
}

static inline uint32 lpuart_looped(uint32 word)
{
	return (word & 0x80U) >> 7U;
}

static inline uint32 lpuart_modulo_divisor(uint32 word)
{
	return (word & 0x1FFFU);
}

static inline uint32 lpuart_nine_bits(uint32 word)
{
	return (word & 0x10U) >> 4U;
}

static inline uint32 lpuart_odd_parity(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 lpuart_overflow(uint32 word)
{
	return (word & 0x20000U) >> 17U;
}

static inline uint32 lpuart_overflow_irq_enabled(uint32 word)
{
	return (word & 0x200U) >> 9U;
}

static inline uint32 lpuart_overrun_irq_enabled(uint32 word)
{
	return (word & 0x8000000U) >> 27U;
}

static inline uint32 lpuart_oversampling_ratio(uint32 word)
{
	return (word & 0x1F000000U) >> 24U;
}

static inline uint32 lpuart_parity_enabled(uint32 word)
{
	return (word & 0x2U) >> 1U;
}

static inline uint32 lpuart_receive_dma(uint32 word)
{
	return (word & 0x200000U) >> 21U;
}

static inline uint32 lpuart_receive_fifo(uint32 word)
{
	return (word & 0x8U) >> 3U;
}

static inline uint32 lpuart_receive_irq_enabled(uint32 word)
{
	return (word & 0x200000U) >> 21U;
}

static inline uint32 lpuart_receive_watermark(uint32 word)
{
	return (word & 0x30000U) >> 16U;
}

static inline uint32 lpuart_receiver_enabled(uint32 word)
{
	return (word & 0x40000U) >> 18U;
}

static inline uint32 lpuart_seven_bits(uint32 word)
{
	return (word & 0x800U) >> 11U;
}

static inline uint32 lpuart_single_wire(uint32 word)
{
	return (word & 0x20U) >> 5U;
}

static inline uint32 lpuart_software_reset(uint32 word)
{
	return (word & 0x2U) >> 1U;
}

static inline uint32 lpuart_transmit_dma(uint32 word)
{
	return (word & 0x800000U) >> 23U;
}

static inline uint32 lpuart_transmit_fifo(uint32 word)
{
	return (word & 0x80U) >> 7U;
}

static inline uint32 lpuart_transmit_irq_enabled(uint32 word)
{
	return (word & 0x800000U) >> 23U;
}

static inline uint32 lpuart_transmit_watermark(uint32 word)
{
	return (word & 0x3U);
}

static inline uint32 lpuart_transmitter_enabled(uint32 word)
{
	return (word & 0x80000U) >> 19U;
}

static inline uint32 lpuart_two_stop_bits(uint32 word)
{
	return (word & 0x2000U) >> 13U;
}

static inline uint32 lpuart_tx_data(uint32 word)
{
	return (word & 0x3FFU);
}

static inline uint32 lpuart_underflow(uint32 word)
{
	return (word & 0x10000U) >> 16U;
}

static inline uint32 lpuart_underflow_irq_enabled(uint32 word)
{
	return (word & 0x100U) >> 8U;
}

static inline uint32 lpuart_waits_for_cts(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 lpuart_idle_characters(uint32 word)
{
	static const uint32 values[] = { 1U, 2U, 4U, 8U, 16U, 32U, 64U, 128U };

	return values[(word >> 8U) & 0x7U];
}

static inline uint32 lpuart_parity(uint32 word)
{
	static const uint32 values[] = { 0U, 0U, 2U, 1U };

	return values[word & 0x3U];
}

static inline uint32 lpuart_stop_half_bits(uint32 word)
{
	static const uint32 values[] = { 2U, 4U };

	return values[(word >> 13U) & 0x1U];
}

#endif
