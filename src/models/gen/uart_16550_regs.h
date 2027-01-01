/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef UART_16550_REGS_H
#define UART_16550_REGS_H

#include "athrill_device_if.h"

enum { UART_16550_BANK_OFFSET = 0x10000U };

typedef enum {
	UART_16550_DLL = 0x0U + UART_16550_BANK_OFFSET,
	UART_16550_RBR = 0x0U,
	UART_16550_THR = 0x0U,
	UART_16550_DLH = 0x4U + UART_16550_BANK_OFFSET,
	UART_16550_IER = 0x4U,
	UART_16550_IIR = 0x8U,
	UART_16550_FCR = 0x8U,
	UART_16550_LCR = 0xCU,
	UART_16550_MCR = 0x10U,
	UART_16550_LSR = 0x14U,
	UART_16550_MSR = 0x18U,
	UART_16550_SCRATCH = 0x1CU,
	UART_16550_NONE = -1
} Uart16550Register;

enum {
	UART_16550_SIZE = 0x20U,
	UART_16550_ID_DATA = 0x4U,
	UART_16550_ID_EMPTY = 0x2U,
	UART_16550_ID_ERROR = 0x6U,
	UART_16550_ID_MODEM = 0x0U,
	UART_16550_ID_NONE = 0x1U,
	UART_16550_ID_TIMEOUT = 0xCU,
};

enum {
	UART_16550_DLL_DIVISOR = 0xFFU,
	UART_16550_DLL_MASK = 0xFFU
};

enum {
	UART_16550_RBR_DATA = 0xFFU,
	UART_16550_RBR_MASK = 0xFFU
};

enum {
	UART_16550_THR_DATA = 0xFFU,
	UART_16550_THR_MASK = 0xFFU
};

enum {
	UART_16550_DLH_DIVISOR = 0xFFU,
	UART_16550_DLH_MASK = 0xFFU
};

enum {
	UART_16550_IER_ERBI = 0x1U,
	UART_16550_IER_ETBEI = 0x2U,
	UART_16550_IER_ELSI = 0x4U,
	UART_16550_IER_EDSSI = 0x8U,
	UART_16550_IER_MASK = 0xFU
};

enum {
	UART_16550_IIR_ID = 0xFU,
	UART_16550_IIR_FIFO = 0xC0U,
	UART_16550_IIR_MASK = 0xCFU
};

enum {
	UART_16550_FCR_FIFOEN = 0x1U,
	UART_16550_FCR_RXCLR = 0x2U,
	UART_16550_FCR_TXCLR = 0x4U,
	UART_16550_FCR_DMAMODE = 0x8U,
	UART_16550_FCR_RXFIFTL = 0xC0U,
	UART_16550_FCR_MASK = 0xCFU
};

enum {
	UART_16550_LCR_WLS = 0x3U,
	UART_16550_LCR_STB = 0x4U,
	UART_16550_LCR_PEN = 0x8U,
	UART_16550_LCR_EPS = 0x10U,
	UART_16550_LCR_REST = 0x60U,
	UART_16550_LCR_DLAB = 0x80U,
	UART_16550_LCR_MASK = 0xFFU
};

enum {
	UART_16550_MCR_DTR = 0x1U,
	UART_16550_MCR_RTS = 0x2U,
	UART_16550_MCR_OUT1 = 0x4U,
	UART_16550_MCR_OUT2 = 0x8U,
	UART_16550_MCR_LOOP = 0x10U,
	UART_16550_MCR_AFE = 0x20U,
	UART_16550_MCR_MASK = 0x3FU
};

enum {
	UART_16550_LSR_DR = 0x1U,
	UART_16550_LSR_OE = 0x2U,
	UART_16550_LSR_THRE = 0x20U,
	UART_16550_LSR_TEMT = 0x40U,
	UART_16550_LSR_MASK = 0x63U
};

enum {
	UART_16550_MSR_DCTS = 0x1U,
	UART_16550_MSR_DDSR = 0x2U,
	UART_16550_MSR_TERI = 0x4U,
	UART_16550_MSR_DDCD = 0x8U,
	UART_16550_MSR_CTS = 0x10U,
	UART_16550_MSR_DSR = 0x20U,
	UART_16550_MSR_RI = 0x40U,
	UART_16550_MSR_DCD = 0x80U,
	UART_16550_MSR_MASK = 0xFFU
};

enum {
	UART_16550_SCRATCH_SCRATCH = 0xFFU,
	UART_16550_SCRATCH_MASK = 0xFFU
};

typedef struct Uart16550Regs {
	uint8 ier;
	uint8 fcr;
	uint8 lcr;
	uint8 mcr;
	uint8 msr;
	uint8 scratch;
} Uart16550Regs;

static inline uint8 uart_16550_regs_state(Uart16550Regs *regs, const AthrillStateIo *io)
{
	ATHRILL_STATE_U8(io, regs, ier, 0xFU);
	uint8 fcr = ATHRILL_STATE_U8(io, regs, fcr, 0xFFU);
	ATHRILL_STATE_U8(io, regs, lcr, 0xFFU);
	ATHRILL_STATE_U8(io, regs, mcr, 0xFFU);
	ATHRILL_STATE_U8(io, regs, msr, 0xFFU);
	ATHRILL_STATE_U8(io, regs, scratch, 0xFFU);
	return fcr;
}

static inline void uart_16550_regs_reset(Uart16550Regs *regs)
{
	regs->ier = 0x0U;
	regs->fcr = 0x0U;
	regs->lcr = 0x0U;
	regs->mcr = 0x0U;
	regs->msr = 0x0U;
	regs->scratch = 0x0U;
}

typedef struct {
	uint32 offset;
	uint32 shift;
	uint32 mask;
} Uart16550Access;

static inline std_bool uart_16550_regs_access(uint64 base, uint64 address, uint32 size, Uart16550Access *access)
{
	uint64 offset = address - base;

	if (!(size == 1U || size == 2U || size == 4U) || address < base ||
	    offset > UART_16550_SIZE - size || (address & 3U) + size > 4U) {
		return FALSE;
	}
	access->offset = (uint32)offset & ~3U;
	access->shift = ((uint32)offset & 3U) * 8U;
	access->mask = (uint32)((1ULL << (size * 8U)) - 1U);
	return TRUE;
}

static inline uint32 uart_16550_regs_extract(const Uart16550Access *access, uint32 word)
{
	return (word >> access->shift) & access->mask;
}

static inline uint32 uart_16550_regs_place(const Uart16550Access *access, uint64 data)
{
	return ((uint32)data & access->mask) << access->shift;
}

static inline uint32 uart_16550_automatic_flow(uint32 word)
{
	return (word & 0x20U) >> 5U;
}

static inline uint32 uart_16550_cts(uint32 word)
{
	return (word & 0x10U) >> 4U;
}

static inline uint32 uart_16550_data(uint32 word)
{
	return (word & 0xFFU);
}

static inline uint32 uart_16550_data_irq_enabled(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 uart_16550_divisor_access(uint32 word)
{
	return (word & 0x80U) >> 7U;
}

static inline uint32 uart_16550_dma_mode(uint32 word)
{
	return (word & 0x8U) >> 3U;
}

static inline uint32 uart_16550_dtr(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 uart_16550_empty_irq_enabled(uint32 word)
{
	return (word & 0x2U) >> 1U;
}

static inline uint32 uart_16550_error_irq_enabled(uint32 word)
{
	return (word & 0x4U) >> 2U;
}

static inline uint32 uart_16550_fifo_enabled(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 uart_16550_loop(uint32 word)
{
	return (word & 0x10U) >> 4U;
}

static inline uint32 uart_16550_modem_irq_enabled(uint32 word)
{
	return (word & 0x8U) >> 3U;
}

static inline uint32 uart_16550_out1(uint32 word)
{
	return (word & 0x4U) >> 2U;
}

static inline uint32 uart_16550_out2(uint32 word)
{
	return (word & 0x8U) >> 3U;
}

static inline uint32 uart_16550_receive_clear(uint32 word)
{
	return (word & 0x2U) >> 1U;
}

static inline uint32 uart_16550_receive_level(uint32 word)
{
	return (word & 0xC0U) >> 6U;
}

static inline uint32 uart_16550_ri(uint32 word)
{
	return (word & 0x40U) >> 6U;
}

static inline uint32 uart_16550_rts(uint32 word)
{
	return (word & 0x2U) >> 1U;
}

static inline uint32 uart_16550_transmit_clear(uint32 word)
{
	return (word & 0x4U) >> 2U;
}

static inline uint32 uart_16550_data_bits(uint32 word)
{
	static const uint32 values[] = { 5U, 6U, 7U, 8U };

	return values[word & 0x3U];
}

static inline uint32 uart_16550_data_mask(uint32 word)
{
	static const uint32 values[] = { 31U, 63U, 127U, 255U };

	return values[word & 0x3U];
}

static inline uint32 uart_16550_frame_bits(uint32 word)
{
	static const uint32 values[] = { 7U, 8U, 9U, 10U, 8U, 9U, 10U, 11U, 8U, 9U, 10U, 11U, 9U, 10U, 11U, 12U };

	return values[word & 0xFU];
}

static inline uint32 uart_16550_modem_changes(uint32 word)
{
	return word & 0xFU;
}

static inline uint32 uart_16550_parity(uint32 word)
{
	static const uint32 values[] = { 0U, 1U, 0U, 2U };

	return values[(word >> 3U) & 0x3U];
}

static inline uint32 uart_16550_stop_half_bits(uint32 word)
{
	static const uint32 values[] = { 2U, 4U };

	return values[(word >> 2U) & 0x1U];
}

typedef struct {
	uint32 dll_divisor;
	uint32 dlh_divisor;
	uint32 iir;
	uint32 lsr;
} Uart16550Values;

static inline Uart16550Register uart_16550_regs_read(Uart16550Regs *regs, const Uart16550Values *values,
	uint32 offset, uint32 *word)
{
	if ((offset == 0x0U || offset == 0x4U) && uart_16550_divisor_access(regs->lcr)) {
		offset += UART_16550_BANK_OFFSET;
	}
	switch (offset) {
	case UART_16550_DLL:
		*word = (values->dll_divisor & 0xFFU);
		break;
	case UART_16550_RBR:
		return UART_16550_RBR;
	case UART_16550_DLH:
		*word = (values->dlh_divisor & 0xFFU);
		break;
	case UART_16550_IER:
		*word = regs->ier;
		break;
	case UART_16550_IIR:
		*word = (values->iir & 0xCFU);
		return UART_16550_IIR;
	case UART_16550_LCR:
		*word = regs->lcr;
		break;
	case UART_16550_MCR:
		*word = regs->mcr;
		break;
	case UART_16550_LSR:
		*word = (values->lsr & 0x63U);
		return UART_16550_LSR;
	case UART_16550_MSR:
		*word = regs->msr;
		regs->msr &= ~0xFU;
		break;
	case UART_16550_SCRATCH:
		*word = regs->scratch;
		break;
	default:
		*word = 0U;
		break;
	}
	return UART_16550_NONE;
}

static inline Uart16550Register uart_16550_regs_write(Uart16550Regs *regs, uint32 offset, uint32 word)
{
	if ((offset == 0x0U || offset == 0x4U) && uart_16550_divisor_access(regs->lcr)) {
		offset += UART_16550_BANK_OFFSET;
	}
	switch (offset) {
	case UART_16550_DLL:
		return UART_16550_DLL;
	case UART_16550_THR:
		return UART_16550_THR;
	case UART_16550_DLH:
		return UART_16550_DLH;
	case UART_16550_IER:
		regs->ier = word & 0xFU;
		return UART_16550_IER;
	case UART_16550_FCR:
		if (!(word & UART_16550_FCR_FIFOEN)) {
			regs->fcr = 0U;
			return UART_16550_FCR;
		}
		regs->fcr = word & 0xC9U;
		return UART_16550_FCR;
	case UART_16550_LCR:
		regs->lcr = word & 0xFFU;
		return UART_16550_LCR;
	case UART_16550_MCR:
		regs->mcr = word & 0x3FU;
		return UART_16550_MCR;
	case UART_16550_SCRATCH:
		regs->scratch = word & 0xFFU;
		break;
	default:
		break;
	}
	return UART_16550_NONE;
}

#endif
