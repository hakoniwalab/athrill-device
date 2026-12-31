/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef PL011_REGS_H
#define PL011_REGS_H

#include "athrill_device_if.h"

typedef enum {
	PL011_DR = 0x0U,
	PL011_RSR = 0x4U,
	PL011_FR = 0x18U,
	PL011_ILPR = 0x20U,
	PL011_IBRD = 0x24U,
	PL011_FBRD = 0x28U,
	PL011_LCR_H = 0x2CU,
	PL011_CR = 0x30U,
	PL011_IFLS = 0x34U,
	PL011_IMSC = 0x38U,
	PL011_RIS = 0x3CU,
	PL011_MIS = 0x40U,
	PL011_ICR = 0x44U,
	PL011_DMACR = 0x48U,
	PL011_PERIPH_ID0 = 0xFE0U,
	PL011_PERIPH_ID1 = 0xFE4U,
	PL011_PERIPH_ID2 = 0xFE8U,
	PL011_PERIPH_ID3 = 0xFECU,
	PL011_CELL_ID0 = 0xFF0U,
	PL011_CELL_ID1 = 0xFF4U,
	PL011_CELL_ID2 = 0xFF8U,
	PL011_CELL_ID3 = 0xFFCU,
	PL011_NONE = -1
} Pl011Register;

enum {
	PL011_SIZE = 0x1000U,
	PL011_BAUD = 0x1C200U,
	PL011_BITS_PER_CHARACTER = 0xAU,
	PL011_CLOCK_SCALE = 0x4U,
	PL011_DIVISOR_SCALE = 0x40U,
	PL011_FIFO_MAX = 0x20U,
	PL011_MINIMUM_REGION = 0x200U,
	PL011_TIMEOUT_BITS = 0x20U,
};

#define PL011_PERIPH_ID_PROPERTY "arm,primecell-periphid"
#define PL011_PERIPH_ID_RESET 0x341011U

enum {
	PL011_DR_DATA = 0xFFU,
	PL011_DR_OE = 0x800U,
	PL011_DR_MASK = 0x8FFU
};

enum {
	PL011_RSR_OE = 0x8U,
	PL011_RSR_MASK = 0x8U
};

enum {
	PL011_FR_CTS = 0x1U,
	PL011_FR_BUSY = 0x8U,
	PL011_FR_RXFE = 0x10U,
	PL011_FR_TXFF = 0x20U,
	PL011_FR_RXFF = 0x40U,
	PL011_FR_TXFE = 0x80U,
	PL011_FR_MASK = 0xF9U
};

enum {
	PL011_ILPR_DIVISOR = 0xFFU,
	PL011_ILPR_MASK = 0xFFU
};

enum {
	PL011_IBRD_DIVISOR = 0xFFFFU,
	PL011_IBRD_MASK = 0xFFFFU
};

enum {
	PL011_FBRD_DIVISOR = 0x3FU,
	PL011_FBRD_MASK = 0x3FU
};

enum {
	PL011_LCR_H_BRK = 0x1U,
	PL011_LCR_H_PEN = 0x2U,
	PL011_LCR_H_EPS = 0x4U,
	PL011_LCR_H_STP2 = 0x8U,
	PL011_LCR_H_FEN = 0x10U,
	PL011_LCR_H_WLEN = 0x60U,
	PL011_LCR_H_SPS = 0x80U,
	PL011_LCR_H_MASK = 0xFFU
};

enum {
	PL011_CR_UARTEN = 0x1U,
	PL011_CR_SIREN = 0x2U,
	PL011_CR_SIRLP = 0x4U,
	PL011_CR_LBE = 0x80U,
	PL011_CR_TXE = 0x100U,
	PL011_CR_RXE = 0x200U,
	PL011_CR_DTR = 0x400U,
	PL011_CR_RTS = 0x800U,
	PL011_CR_OUT1 = 0x1000U,
	PL011_CR_OUT2 = 0x2000U,
	PL011_CR_RTSEN = 0x4000U,
	PL011_CR_CTSEN = 0x8000U,
	PL011_CR_MASK = 0xFF87U
};

enum {
	PL011_IFLS_TXIFLS = 0x7U,
	PL011_IFLS_RXIFLS = 0x38U,
	PL011_IFLS_MASK = 0x3FU
};

enum {
	PL011_IMSC_RI = 0x1U,
	PL011_IMSC_CTS = 0x2U,
	PL011_IMSC_DCD = 0x4U,
	PL011_IMSC_DSR = 0x8U,
	PL011_IMSC_RX = 0x10U,
	PL011_IMSC_TX = 0x20U,
	PL011_IMSC_RT = 0x40U,
	PL011_IMSC_FE = 0x80U,
	PL011_IMSC_PE = 0x100U,
	PL011_IMSC_BE = 0x200U,
	PL011_IMSC_OE = 0x400U,
	PL011_IMSC_MASK = 0x7FFU
};

enum {
	PL011_RIS_RI = 0x1U,
	PL011_RIS_CTS = 0x2U,
	PL011_RIS_DCD = 0x4U,
	PL011_RIS_DSR = 0x8U,
	PL011_RIS_RX = 0x10U,
	PL011_RIS_TX = 0x20U,
	PL011_RIS_RT = 0x40U,
	PL011_RIS_FE = 0x80U,
	PL011_RIS_PE = 0x100U,
	PL011_RIS_BE = 0x200U,
	PL011_RIS_OE = 0x400U,
	PL011_RIS_MASK = 0x7FFU
};

enum {
	PL011_MIS_RI = 0x1U,
	PL011_MIS_CTS = 0x2U,
	PL011_MIS_DCD = 0x4U,
	PL011_MIS_DSR = 0x8U,
	PL011_MIS_RX = 0x10U,
	PL011_MIS_TX = 0x20U,
	PL011_MIS_RT = 0x40U,
	PL011_MIS_FE = 0x80U,
	PL011_MIS_PE = 0x100U,
	PL011_MIS_BE = 0x200U,
	PL011_MIS_OE = 0x400U,
	PL011_MIS_MASK = 0x7FFU
};

enum {
	PL011_ICR_RI = 0x1U,
	PL011_ICR_CTS = 0x2U,
	PL011_ICR_DCD = 0x4U,
	PL011_ICR_DSR = 0x8U,
	PL011_ICR_RX = 0x10U,
	PL011_ICR_TX = 0x20U,
	PL011_ICR_RT = 0x40U,
	PL011_ICR_FE = 0x80U,
	PL011_ICR_PE = 0x100U,
	PL011_ICR_BE = 0x200U,
	PL011_ICR_OE = 0x400U,
	PL011_ICR_MASK = 0x7FFU
};

enum {
	PL011_DMACR_RXDMAE = 0x1U,
	PL011_DMACR_TXDMAE = 0x2U,
	PL011_DMACR_DMAONERR = 0x4U,
	PL011_DMACR_MASK = 0x7U
};

enum {
	PL011_PERIPH_ID0_ID = 0xFFU,
	PL011_PERIPH_ID0_MASK = 0xFFU
};

enum {
	PL011_PERIPH_ID1_ID = 0xFFU,
	PL011_PERIPH_ID1_MASK = 0xFFU
};

enum {
	PL011_PERIPH_ID2_ID = 0xFFU,
	PL011_PERIPH_ID2_MASK = 0xFFU
};

enum {
	PL011_PERIPH_ID3_ID = 0xFFU,
	PL011_PERIPH_ID3_MASK = 0xFFU
};

enum {
	PL011_CELL_ID0_ID = 0xFFU,
	PL011_CELL_ID0_MASK = 0xFFU
};

enum {
	PL011_CELL_ID1_ID = 0xFFU,
	PL011_CELL_ID1_MASK = 0xFFU
};

enum {
	PL011_CELL_ID2_ID = 0xFFU,
	PL011_CELL_ID2_MASK = 0xFFU
};

enum {
	PL011_CELL_ID3_ID = 0xFFU,
	PL011_CELL_ID3_MASK = 0xFFU
};

typedef struct Pl011Regs {
	uint32 ilpr;
	uint32 ibrd;
	uint32 fbrd;
	uint32 lcr_h;
	uint32 cr;
	uint32 ifls;
	uint32 imsc;
	uint32 ris;
	uint32 dmacr;
	uint32 rsr;
} Pl011Regs;

static inline void pl011_regs_state(Pl011Regs *regs, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, regs, ilpr, 0xFFU);
	ATHRILL_STATE_U32(io, regs, ibrd, 0xFFFFU);
	ATHRILL_STATE_U32(io, regs, fbrd, 0x3FU);
	ATHRILL_STATE_U32(io, regs, lcr_h, 0xFFU);
	uint32 cr = ATHRILL_STATE_U32(io, regs, cr, 0xFF87U);

	if (cr & ~0xFF87U) {
		io->refuse(io->context, "invalid control register");
	}
	ATHRILL_STATE_U32(io, regs, ifls, 0x3FU);
	ATHRILL_STATE_U32(io, regs, imsc, 0x7FFU);
	ATHRILL_STATE_U32(io, regs, ris, 0x7FFU);
	ATHRILL_STATE_U32(io, regs, dmacr, 0x7U);
	ATHRILL_STATE_U32(io, regs, rsr, 0x8U);
}

static inline void pl011_regs_reset(Pl011Regs *regs)
{
	regs->ilpr = 0x0U;
	regs->ibrd = 0x0U;
	regs->fbrd = 0x0U;
	regs->lcr_h = 0x0U;
	regs->cr = 0x300U;
	regs->ifls = 0x12U;
	regs->imsc = 0x0U;
	regs->ris = 0x0U;
	regs->dmacr = 0x0U;
	regs->rsr = 0x0U;
}

typedef struct {
	uint32 offset;
	uint32 shift;
	uint32 mask;
} Pl011Access;

static inline std_bool pl011_regs_access(uint64 base, uint64 address, uint32 size, Pl011Access *access)
{
	uint64 offset = address - base;

	if (!(size == 1U || size == 2U || size == 4U) || address < base ||
	    offset > PL011_SIZE - size || (address & 3U) + size > 4U) {
		return FALSE;
	}
	access->offset = (uint32)offset & ~3U;
	access->shift = ((uint32)offset & 3U) * 8U;
	access->mask = (uint32)((1ULL << (size * 8U)) - 1U);
	return TRUE;
}

static inline uint32 pl011_regs_extract(const Pl011Access *access, uint32 word)
{
	return (word >> access->shift) & access->mask;
}

static inline uint32 pl011_regs_place(const Pl011Access *access, uint64 data)
{
	return ((uint32)data & access->mask) << access->shift;
}

typedef struct {
	uint32 fr_cts;
	uint32 fr_busy;
	uint32 fr_rxfe;
	uint32 fr_txff;
	uint32 fr_rxff;
	uint32 fr_txfe;
	uint32 mis;
	uint32 periph_id;
} Pl011Values;

static inline Pl011Register pl011_regs_read(const Pl011Regs *regs, const Pl011Values *values,
	uint32 offset, uint32 *word)
{
	switch (offset) {
	case PL011_DR:
		return PL011_DR;
	case PL011_RSR:
		*word = regs->rsr;
		break;
	case PL011_FR:
		*word = (values->fr_cts ? PL011_FR_CTS : 0U) |
			(values->fr_busy ? PL011_FR_BUSY : 0U) |
			(values->fr_rxfe ? PL011_FR_RXFE : 0U) |
			(values->fr_txff ? PL011_FR_TXFF : 0U) |
			(values->fr_rxff ? PL011_FR_RXFF : 0U) |
			(values->fr_txfe ? PL011_FR_TXFE : 0U);
		break;
	case PL011_ILPR:
		*word = regs->ilpr;
		break;
	case PL011_IBRD:
		*word = regs->ibrd;
		break;
	case PL011_FBRD:
		*word = regs->fbrd;
		break;
	case PL011_LCR_H:
		*word = regs->lcr_h;
		break;
	case PL011_CR:
		*word = regs->cr;
		break;
	case PL011_IFLS:
		*word = regs->ifls;
		break;
	case PL011_IMSC:
		*word = regs->imsc;
		break;
	case PL011_RIS:
		*word = regs->ris;
		break;
	case PL011_MIS:
		*word = (values->mis & 0x7FFU);
		break;
	case PL011_DMACR:
		*word = regs->dmacr;
		break;
	case PL011_PERIPH_ID0:
		*word = (values->periph_id & 0xFFU);
		break;
	case PL011_PERIPH_ID1:
		*word = ((values->periph_id >> 8U) & 0xFFU);
		break;
	case PL011_PERIPH_ID2:
		*word = ((values->periph_id >> 16U) & 0xFFU);
		break;
	case PL011_PERIPH_ID3:
		*word = ((values->periph_id >> 24U) & 0xFFU);
		break;
	case PL011_CELL_ID0:
		*word = 0xDU;
		break;
	case PL011_CELL_ID1:
		*word = 0xF0U;
		break;
	case PL011_CELL_ID2:
		*word = 0x5U;
		break;
	case PL011_CELL_ID3:
		*word = 0xB1U;
		break;
	default:
		*word = 0U;
		break;
	}
	return PL011_NONE;
}

static inline Pl011Register pl011_regs_write(Pl011Regs *regs, uint32 offset, uint32 word)
{
	switch (offset) {
	case PL011_DR:
		return PL011_DR;
	case PL011_RSR:
		regs->rsr = 0U;
		break;
	case PL011_ILPR:
		regs->ilpr = word & 0xFFU;
		break;
	case PL011_IBRD:
		regs->ibrd = word & 0xFFFFU;
		break;
	case PL011_FBRD:
		regs->fbrd = word & 0x3FU;
		break;
	case PL011_LCR_H:
		regs->lcr_h = word & 0xFFU;
		return PL011_LCR_H;
	case PL011_CR:
		regs->cr = word & 0xFF87U;
		return PL011_CR;
	case PL011_IFLS:
		regs->ifls = word & 0x3FU;
		break;
	case PL011_IMSC:
		regs->imsc = word & 0x7FFU;
		return PL011_IMSC;
	case PL011_ICR:
		regs->ris &= ~(word & 0x7FFU);
		break;
	case PL011_DMACR:
		regs->dmacr = word & 0x7U;
		break;
	default:
		break;
	}
	return PL011_NONE;
}

static inline uint32 pl011_automatic_cts(uint32 word)
{
	return (word & 0x8000U) >> 15U;
}

static inline uint32 pl011_automatic_rts(uint32 word)
{
	return (word & 0x4000U) >> 14U;
}

static inline uint32 pl011_enabled(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 pl011_fifo_enabled(uint32 word)
{
	return (word & 0x10U) >> 4U;
}

static inline uint32 pl011_fractional_divisor(uint32 word)
{
	return (word & 0x3FU);
}

static inline uint32 pl011_integer_divisor(uint32 word)
{
	return (word & 0xFFFFU);
}

static inline uint32 pl011_parity_enabled(uint32 word)
{
	return (word & 0x2U) >> 1U;
}

static inline uint32 pl011_receive_overrun(uint32 word)
{
	return (word & 0x800U) >> 11U;
}

static inline uint32 pl011_receiver_enabled(uint32 word)
{
	return (word & 0x200U) >> 9U;
}

static inline uint32 pl011_rts(uint32 word)
{
	return (word & 0x800U) >> 11U;
}

static inline uint32 pl011_transmit_irq_enabled(uint32 word)
{
	return (word & 0x20U) >> 5U;
}

static inline uint32 pl011_transmitter_enabled(uint32 word)
{
	return (word & 0x100U) >> 8U;
}

static inline uint32 pl011_two_stop_bits(uint32 word)
{
	return (word & 0x8U) >> 3U;
}

static inline uint32 pl011_tx_data(uint32 word)
{
	return (word & 0xFFU);
}

static inline uint32 pl011_data_bits(uint32 word)
{
	static const uint32 values[] = { 5U, 6U, 7U, 8U };

	return values[(word >> 5U) & 0x3U];
}

static inline uint32 pl011_data_mask(uint32 word)
{
	static const uint32 values[] = { 31U, 63U, 127U, 255U };

	return values[(word >> 5U) & 0x3U];
}

static inline uint32 pl011_fifo_size(uint32 word)
{
	static const uint32 values[] = { 16U, 16U, 16U, 32U, 32U, 32U, 32U, 32U, 32U, 32U, 32U, 32U, 32U, 32U, 32U, 32U };

	return values[(word >> 20U) & 0xFU];
}

static inline uint32 pl011_parity(uint32 word)
{
	static const uint32 values[] = { 0U, 1U, 0U, 2U };

	return values[(word >> 1U) & 0x3U];
}

static inline uint32 pl011_receive_eighths(uint32 word)
{
	static const uint32 values[] = { 1U, 2U, 4U, 6U, 7U, 7U, 7U, 7U };

	return values[(word >> 3U) & 0x7U];
}

static inline uint32 pl011_stop_half_bits(uint32 word)
{
	static const uint32 values[] = { 2U, 4U };

	return values[(word >> 3U) & 0x1U];
}

static inline uint32 pl011_transmit_eighths(uint32 word)
{
	static const uint32 values[] = { 1U, 2U, 4U, 6U, 7U, 7U, 7U, 7U };

	return values[word & 0x7U];
}

#endif
