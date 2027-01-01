/* The UART of the BCM2712's Bluetooth (brcm,bcm7271-uart): a 16550 with a FIFO of 32 characters.
 *
 * reg: 0x20 bytes, a register in each word. interrupts, clock-frequency or clocks. The child is the serial device.
 *
 * No manual is public. The registers are those of a 16550. The depth of the FIFO and its trigger levels
 * (1, 8, 16, 30) are from what is written about the hardware on the web; they are assumptions.
 * Left out: the DMA window and the fractional baud rate, which the Raspberry Pi 5's Devicetree does not have.
 *
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "uart_16550.h"

#include <stdlib.h>

typedef struct {
	uint64 base;
	Uart16550 uart;
} Uart;

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Uart *port = instance;
	Uart16550Access access;

	if (!value || !uart_16550_regs_access(port->base, address, size, &access)) {
		return -1;
	}
	Uart16550 *u = &port->uart;
	uart_16550_advance(u, athrill_uart_line_now(&u->line));
	*value = access.shift ? 0U : uart_16550_read(u, access.offset / 4U);
	uart_16550_update_irq(u);
	return 0;
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Uart *port = instance;
	Uart16550Access access;

	if (!uart_16550_regs_access(port->base, address, size, &access)) {
		return -1;
	}
	Uart16550 *u = &port->uart;
	uart_16550_advance(u, athrill_uart_line_now(&u->line));
	if (!access.shift) {
		uart_16550_write(u, access.offset / 4U, (uint8)value);
		uart_16550_finish_write(u);
	}
	return 0;
}

static void destroy(void *instance)
{
	Uart *port = instance;
	athrill_uart_line_destroy(&port->uart.line);
	free(port);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	static const Uart16550FifoConfig fifo = {32U, {1U, 8U, 16U, 30U}};
	const AthrillDeviceNode *node = args->node;
	Uart *port = calloc(1U, sizeof(*port));
	uint64 size;
	if (!port || node->ops->get_reg(node->context, 0U, &port->base, &size) != 0 || size < UART_16550_SIZE) {
		free(port);
		return -1;
	}
	if (athrill_uart_line_create(&port->uart.line, &uart_16550_fixed_bcm7271_uart, args) != 0) {
		destroy(port);
		return -1;
	}
	port->uart.fifo = &fifo;
	port->uart.rx_enabled = TRUE;
	port->uart.tx_enabled = TRUE;
	port->uart.auto_flow = TRUE;
	port->uart.oversampling = 16U;
	*instance = port;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *port = instance;
	return uart_16550_connect(&port->uart, args);
}

static sint32 reset(void *instance)
{
	Uart *port = instance;
	return uart_16550_reset(&port->uart);
}

static sint32 tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Uart *port = instance;
	uart_16550_tick(&port->uart, clock, result);
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Uart *port = instance;
	uart_16550_state(&port->uart, io);
}

static void loaded(void *instance)
{
	Uart *port = instance;
	uart_16550_loaded(&port->uart);
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_register, write_register
};

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm7271-uart", 1U, NULL, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm7271_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm7271-uart", "1", NULL,
	create, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
