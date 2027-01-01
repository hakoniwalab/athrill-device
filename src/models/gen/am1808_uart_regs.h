/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef AM1808_UART_REGS_H
#define AM1808_UART_REGS_H

#include "athrill_device_if.h"
#include "uart_16550_regs.h"

static inline uint32 am1808_uart_base_write(uint32 offset, uint32 word)
{
	if (offset == UART_16550_MCR) {
		word &= ~UART_16550_MCR_DTR;
	}
	return word;
}

typedef enum {
	AM1808_UART_DLL_DIRECT = 0x20U,
	AM1808_UART_DLH_DIRECT = 0x24U,
	AM1808_UART_REVID1 = 0x28U,
	AM1808_UART_PWREMU_MGMT = 0x30U,
	AM1808_UART_MDR = 0x34U,
	AM1808_UART_SKIPPED = -2,
	AM1808_UART_NONE = -1
} Am1808UartRegister;

enum {
	AM1808_UART_SIZE = 0x1000U,
	AM1808_UART_MINIMUM_REGION = 0x38U,
};

enum {
	AM1808_UART_DLL_DIRECT_DIVISOR = 0xFFU,
	AM1808_UART_DLL_DIRECT_MASK = 0xFFU
};

enum {
	AM1808_UART_DLH_DIRECT_DIVISOR = 0xFFU,
	AM1808_UART_DLH_DIRECT_MASK = 0xFFU
};

enum {
	AM1808_UART_REVID1_REVISION = 0xFFFFFFFFU,
	AM1808_UART_REVID1_MASK = 0xFFFFFFFFU
};

enum {
	AM1808_UART_PWREMU_MGMT_FREE = 0x1U,
	AM1808_UART_PWREMU_MGMT_URRST = 0x2000U,
	AM1808_UART_PWREMU_MGMT_UTRST = 0x4000U,
	AM1808_UART_PWREMU_MGMT_MASK = 0x6001U
};

enum {
	AM1808_UART_MDR_OSM_SEL = 0x1U,
	AM1808_UART_MDR_MASK = 0x1U
};

typedef struct Am1808UartRegs {
	uint16 power;
	uint8 mdr;
} Am1808UartRegs;

static inline void am1808_uart_regs_state(Am1808UartRegs *regs, const AthrillStateIo *io)
{
	ATHRILL_STATE_U16(io, regs, power, 0x6001U);
	ATHRILL_STATE_U8(io, regs, mdr, 0x1U);
}

static inline void am1808_uart_regs_reset(Am1808UartRegs *regs)
{
	regs->power = 0x0U;
	regs->mdr = 0x0U;
}

typedef struct {
	uint32 offset;
	uint32 shift;
	uint32 mask;
} Am1808UartAccess;

static inline std_bool am1808_uart_regs_access(uint64 base, uint64 address, uint32 size, Am1808UartAccess *access)
{
	uint64 offset = address - base;

	if (!(size == 1U || size == 2U || size == 4U) || address < base ||
	    offset > AM1808_UART_SIZE - size || (address & 3U) + size > 4U) {
		return FALSE;
	}
	access->offset = (uint32)offset & ~3U;
	access->shift = ((uint32)offset & 3U) * 8U;
	access->mask = (uint32)((1ULL << (size * 8U)) - 1U);
	return TRUE;
}

static inline uint32 am1808_uart_regs_extract(const Am1808UartAccess *access, uint32 word)
{
	return (word >> access->shift) & access->mask;
}

static inline uint32 am1808_uart_regs_place(const Am1808UartAccess *access, uint64 data)
{
	return ((uint32)data & access->mask) << access->shift;
}

static inline std_bool am1808_uart_regs_upper_bytes(uint32 offset)
{
	return offset == AM1808_UART_REVID1 || offset == AM1808_UART_PWREMU_MGMT;
}

typedef struct {
	uint32 dll_direct_divisor;
	uint32 dlh_direct_divisor;
} Am1808UartValues;

static inline Am1808UartRegister am1808_uart_regs_read(const Am1808UartRegs *regs, const Am1808UartValues *values,
	uint32 offset, uint32 *word)
{
	switch (offset) {
	case AM1808_UART_DLL_DIRECT:
		*word = (values->dll_direct_divisor & 0xFFU);
		break;
	case AM1808_UART_DLH_DIRECT:
		*word = (values->dlh_direct_divisor & 0xFFU);
		break;
	case AM1808_UART_REVID1:
		*word = 0x11020002U;
		break;
	case AM1808_UART_PWREMU_MGMT:
		*word = regs->power;
		break;
	case AM1808_UART_MDR:
		*word = regs->mdr;
		break;
	default:
		*word = 0U;
		break;
	}
	return AM1808_UART_NONE;
}

static inline Am1808UartRegister am1808_uart_regs_write(Am1808UartRegs *regs, const Am1808UartAccess *access, uint32 word)
{
	uint32 offset = access->offset;

	if (access->shift && offset != AM1808_UART_PWREMU_MGMT) {
		return AM1808_UART_SKIPPED;
	}
	switch (offset) {
	case AM1808_UART_DLL_DIRECT:
		return AM1808_UART_DLL_DIRECT;
	case AM1808_UART_DLH_DIRECT:
		return AM1808_UART_DLH_DIRECT;
	case AM1808_UART_PWREMU_MGMT:
		word = (regs->power & ~(access->mask << access->shift)) |
			am1808_uart_regs_place(access, word);
		regs->power = word & 0x6001U;
		return AM1808_UART_PWREMU_MGMT;
	case AM1808_UART_MDR:
		regs->mdr = word & 0x1U;
		return AM1808_UART_MDR;
	default:
		break;
	}
	return AM1808_UART_NONE;
}

static inline uint32 am1808_uart_free(uint32 word)
{
	return (word & 0x1U);
}

static inline uint32 am1808_uart_receiver_enabled(uint32 word)
{
	return (word & 0x2000U) >> 13U;
}

static inline uint32 am1808_uart_transmitter_enabled(uint32 word)
{
	return (word & 0x4000U) >> 14U;
}

static inline uint32 am1808_uart_oversampling(uint32 word)
{
	static const uint32 values[] = { 16U, 13U };

	return values[word & 0x1U];
}

#endif
