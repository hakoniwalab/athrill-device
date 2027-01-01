/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * AM1808 UART, SPRUH82C 31.2 and 31.3.
 */
#include "models.h"
#include "uart_16550.h"
#include "gen/am1808_uart_regs.h"

#include <stdlib.h>

typedef struct {
	uint64 base;
	const AthrillDeviceNode *node;
	Uart16550 uart;
	Am1808UartRegs regs;
} Uart;

#include "gen/am1808_uart_events.h"

static sint32 am1808_uart_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Uart *u = instance;
	Am1808UartAccess access;

	if (result == NULL || !am1808_uart_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	uart_16550_advance(&u->uart, athrill_uart_line_now(&u->uart.line));
	if (access.shift && !am1808_uart_regs_upper_bytes(access.offset)) {
		*result = 0U;
		return 0;
	}
	uint32 word = access.offset < UART_16550_SIZE ? uart_16550_read(&u->uart, access.offset) :
		am1808_uart_event_read(u, access.offset);
	*result = am1808_uart_regs_extract(&access, word);
	uart_16550_interrupt(&u->uart);
	return 0;
}

static sint32 am1808_uart_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Uart *u = instance;
	Am1808UartAccess access;

	if (!am1808_uart_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	uart_16550_advance(&u->uart, athrill_uart_line_now(&u->uart.line));
	if (access.offset < UART_16550_SIZE && !access.shift) {
		uart_16550_write(&u->uart, access.offset, am1808_uart_base_write(access.offset, (uint32)data));
	} else if (!am1808_uart_event_write(u, &access, (uint32)data)) {
		athrill_uart_line_request_tick(&u->uart.line);
		return 0;
	}
	uart_16550_written(&u->uart);
	return 0;
}

static sint32 am1808_uart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	static const Uart16550FifoConfig queue = { 16U, { 1U, 4U, 8U, 14U } };
	Uart *u = calloc(1U, sizeof(*u));

	if (u == NULL || athrill_part_region(args->node, "am1808-uart", AM1808_UART_MINIMUM_REGION, &u->base) != 0) {
		free(u);
		return -1;
	}
	u->node = args->node;
	if (athrill_uart_line_create(&u->uart.line, &uart_16550_fixed, args) != 0) {
		free(u);
		return -1;
	}
	u->uart.fifo = &queue;
	*instance = u;
	return 0;
}

static void am1808_uart_destroy(void *instance)
{
	Uart *u = instance;

	athrill_uart_line_destroy(&u->uart.line);
	free(u);
}

static sint32 am1808_uart_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *u = instance;
	const AthrillUartPeers peers = {
		.console = athrill_part_has(u->node, "athrill,console") ? ATHRILL_UART_REQUIRED : ATHRILL_UART_UNUSED,
		.chip = ATHRILL_UART_OPTIONAL
	};

	return uart_16550_connect(&u->uart, args, &peers);
}

static void am1808_uart_follow(Uart *u)
{
	u->uart.oversampling = am1808_uart_oversampling(u->regs.mdr);
	u->uart.rx_enabled = am1808_uart_receiver_enabled(u->regs.power);
	u->uart.tx_enabled = am1808_uart_transmitter_enabled(u->regs.power);
}

static sint32 am1808_uart_reset(void *instance)
{
	Uart *u = instance;

	am1808_uart_regs_reset(&u->regs);
	am1808_uart_follow(u);
	return uart_16550_reset(&u->uart);
}

static sint32 am1808_uart_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Uart *u = instance;

	uart_16550_tick(&u->uart, clock, result);
	return 0;
}

static void am1808_uart_fields(void *instance, const AthrillStateIo *io)
{
	Uart *u = instance;

	am1808_uart_regs_state(&u->regs, io);
	uart_16550_state(&u->uart, io);
}

static void am1808_uart_loaded(void *instance)
{
	Uart *u = instance;

	am1808_uart_follow(u);
	uart_16550_loaded(&u->uart);
}

static const AthrillDeviceMmioOps am1808_uart_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), am1808_uart_read, am1808_uart_write
};

static const AthrillDeviceStateOps am1808_uart_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da830-uart", 1, NULL,
	am1808_uart_fields, am1808_uart_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-uart", "1", NULL,
	am1808_uart_create, am1808_uart_destroy, &am1808_uart_mmio, NULL, NULL, NULL,
	am1808_uart_connect, am1808_uart_reset, am1808_uart_tick, NULL, NULL, &am1808_uart_state
};
