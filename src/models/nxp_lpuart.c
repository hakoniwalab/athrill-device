/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The LPUART of NXP's i.MX RT1064 (nxp,lpuart): queues of four characters, and one interrupt for everything.
 *
 * reg: 0x30 bytes or more. interrupts, clock-frequency or clocks. The child is the serial device. With athrill,console
 * it is the terminal.
 *
 * Each character takes its time at the speed of BAUD. The requests tx and rx of a DMA controller
 * are optional. Left out: 10 bits, breaks, wake-up, address match, LIN, RS-485, IrDA, and the errors of a line.
 */
#include "models.h"
#include "gen/lpuart_regs.h"
#include "gen/lpuart_fixed.h"
#include "athrill_uart_state.h"

#include <stdlib.h>

typedef struct {
	AthrillUartLine line;
	uint64 base;
	const AthrillDeviceNode *node;
	std_bool cts;
	uint64 frame_time;
	LpuartRegs regs;
	AthrillUartRx rx;
	AthrillUartQuiet quiet;
	AthrillUartTx tx;
	uint16 rx_storage[LPUART_RX_CAPACITY];
	uint16 tx_storage[LPUART_TX_CAPACITY];
	AthrillClockRate rate;
} Lpuart;

#include "gen/lpuart_events.h"
#include "gen/lpuart_state.h"

static sint32 lpuart_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Lpuart *u = instance;
	LpuartAccess access;

	if (result == NULL || !lpuart_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	*result = lpuart_regs_extract(&access, lpuart_event_read(u, access.offset));
	return 0;
}

static sint32 lpuart_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Lpuart *u = instance;
	LpuartAccess access;

	if (!lpuart_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	lpuart_event_write(u, access.offset, lpuart_regs_place(&access, data));
	return 0;
}

static sint32 lpuart_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Lpuart *u = instance;

	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	lpuart_event_tick(u, clock);
	result->next_event_interval = lpuart_event_next_event(u, clock);
	return 0;
}

static sint32 lpuart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Lpuart *u = calloc(1U, sizeof(*u));

	if (u == NULL || athrill_part_region(args->node, "nxp-lpuart", LPUART_MINIMUM_REGION, &u->base) != 0) {
		free(u);
		return -1;
	}
	u->node = args->node;
	if (athrill_uart_line_create(&u->line, &lpuart_fixed, args) != 0) {
		free(u);
		return -1;
	}
	*instance = u;
	return 0;
}

static void lpuart_destroy(void *instance)
{
	Lpuart *u = instance;

	athrill_uart_line_destroy(&u->line);
	free(u);
}

static sint32 lpuart_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	static const AthrillUartEntries entries = { lpuart_event_receive, lpuart_event_cts };
	Lpuart *u = instance;
	const AthrillUartPeers peers = {
		.console = athrill_part_has(u->node, "athrill,console") ? ATHRILL_UART_REQUIRED : ATHRILL_UART_UNUSED,
		.chip = ATHRILL_UART_OPTIONAL
	};

	u->rx.characters = u->rx_storage;
	u->tx.characters = u->tx_storage;
	return athrill_uart_line_connect(&u->line, args, &peers, &entries, u);
}

static sint32 lpuart_reset(void *instance)
{
	return lpuart_event_reset(instance);
}

static void lpuart_fields(void *instance, const AthrillStateIo *io)
{
	lpuart_state_fields(instance, io);
}

static void lpuart_loaded(void *instance)
{
	lpuart_event_loaded(instance);
}

static const AthrillDeviceMmioOps lpuart_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), lpuart_read, lpuart_write
};

static const AthrillDeviceStateOps lpuart_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,lpuart", 1, NULL,
	lpuart_fields, lpuart_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_lpuart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-lpuart", "1", NULL,
	lpuart_create, lpuart_destroy, &lpuart_mmio, NULL, NULL, NULL,
	lpuart_connect, lpuart_reset, lpuart_tick, NULL, NULL, &lpuart_state
};
