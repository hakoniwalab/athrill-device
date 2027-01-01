/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The UART of the BCM2712's Bluetooth (brcm,bcm7271-uart): a 16550 with a FIFO of 32 characters.
 *
 * reg: 0x20 bytes, a register in each word. interrupts, clock-frequency or clocks. The child is the serial device.
 *
 * No manual is public. The registers are those of a 16550. The depth of the FIFO and its trigger levels
 * (1, 8, 16, 30) are from what is written about the hardware on the web; they are assumptions.
 * Left out: the DMA window and the fractional baud rate, which the Raspberry Pi 5's Devicetree does not have.
 */
#include "models.h"
#include "uart_16550.h"

#include <stdlib.h>

typedef struct {
	uint64 base;
	const AthrillDeviceNode *node;
	Uart16550 uart;
} Uart;

static sint32 bcm7271_uart_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Uart *u = instance;
	Uart16550Access access;

	if (result == NULL || !uart_16550_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	uart_16550_advance(&u->uart, athrill_uart_line_now(&u->uart.line));
	*result = access.shift ? 0U : uart_16550_read(&u->uart, access.offset);
	uart_16550_interrupt(&u->uart);
	return 0;
}

static sint32 bcm7271_uart_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Uart *u = instance;
	Uart16550Access access;

	if (!uart_16550_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	uart_16550_advance(&u->uart, athrill_uart_line_now(&u->uart.line));
	if (!access.shift) {
		uart_16550_write(&u->uart, access.offset, (uint8)data);
		uart_16550_written(&u->uart);
	}
	return 0;
}

static sint32 bcm7271_uart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	static const Uart16550FifoConfig queue = { 32U, { 1U, 8U, 16U, 30U } };
	Uart *u = calloc(1U, sizeof(*u));

	if (u == NULL || athrill_part_region(args->node, "bcm7271-uart", UART_16550_SIZE, &u->base) != 0) {
		free(u);
		return -1;
	}
	u->node = args->node;
	if (athrill_uart_line_create(&u->uart.line, &uart_16550_fixed_bcm7271_uart, args) != 0) {
		free(u);
		return -1;
	}
	u->uart.fifo = &queue;
	u->uart.oversampling = 16U;
	u->uart.rx_enabled = 1U;
	u->uart.tx_enabled = 1U;
	*instance = u;
	return 0;
}

static void bcm7271_uart_destroy(void *instance)
{
	Uart *u = instance;

	athrill_uart_line_destroy(&u->uart.line);
	free(u);
}

static sint32 bcm7271_uart_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *u = instance;
	const AthrillUartPeers peers = {
		.console = ATHRILL_UART_UNUSED,
		.chip = ATHRILL_UART_OPTIONAL
	};

	return uart_16550_connect(&u->uart, args, &peers);
}

static sint32 bcm7271_uart_reset(void *instance)
{
	Uart *u = instance;

	return uart_16550_reset(&u->uart);
}

static sint32 bcm7271_uart_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Uart *u = instance;

	uart_16550_tick(&u->uart, clock, result);
	return 0;
}

static void bcm7271_uart_fields(void *instance, const AthrillStateIo *io)
{
	Uart *u = instance;

	uart_16550_state(&u->uart, io);
}

static void bcm7271_uart_loaded(void *instance)
{
	Uart *u = instance;

	uart_16550_loaded(&u->uart);
}

static const AthrillDeviceMmioOps bcm7271_uart_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), bcm7271_uart_read, bcm7271_uart_write
};

static const AthrillDeviceStateOps bcm7271_uart_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm7271-uart", 1, NULL,
	bcm7271_uart_fields, bcm7271_uart_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm7271_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm7271-uart", "1", NULL,
	bcm7271_uart_create, bcm7271_uart_destroy, &bcm7271_uart_mmio, NULL, NULL, NULL,
	bcm7271_uart_connect, bcm7271_uart_reset, bcm7271_uart_tick, NULL, NULL, &bcm7271_uart_state
};
