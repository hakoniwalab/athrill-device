/* AM1808 UART, SPRUH82C 31.2 and 31.3.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"
#include "uart_16550.h"
#include "gen/am1808_uart_regs.h"

#include <stdlib.h>

typedef struct {
	Am1808Device device;
	Uart16550 uart;
	Am1808DmaEvent tx_event, rx_event;
	Am1808UartRegs regs;
} Uart;

#include "gen/am1808_uart_events.h"

static void dma_request(void *context, std_bool transmit)
{
	Uart *u = context;
	am1808_dma_event(&u->device, transmit ? &u->tx_event : &u->rx_event, transmit ? "tx" : "rx");
}

static sint32 uart_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Uart *u = instance;
	Am1808UartAccess access;

	if (!value || !am1808_uart_regs_access(u->device.base, address, size, &access)) {
		return -1;
	}
	uart_16550_advance(&u->uart, athrill_uart_line_now(&u->uart.line));
	if (access.shift && !am1808_uart_regs_upper_bytes(access.offset)) {
		*value = 0U;
		return 0;
	}
	uint32 word = access.offset < UART_16550_SIZE
		? uart_16550_read(&u->uart, access.offset / 4U)
		: am1808_uart_event_read(u, access.offset);
	*value = am1808_uart_regs_extract(&access, word);
	uart_16550_update_irq(&u->uart);
	return 0;
}

static sint32 uart_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Uart *u = instance;
	Am1808UartAccess access;

	if (!am1808_uart_regs_access(u->device.base, address, size, &access)) {
		return -1;
	}
	uart_16550_advance(&u->uart, athrill_uart_line_now(&u->uart.line));
	if (access.offset < UART_16550_SIZE && !access.shift) {
		uint32 word = am1808_uart_base_write(access.offset, (uint32)value);
		uart_16550_write(&u->uart, access.offset / 4U, (uint8)word);
	} else if (!am1808_uart_event_write(u, &access, (uint32)value)) {
		am1808_reschedule(&u->device);
		return 0;
	}
	uart_16550_finish_write(&u->uart);
	return 0;
}

static void uart_destroy(void *instance)
{
	Uart *u = instance;
	athrill_uart_line_destroy(&u->uart.line);
	free(u);
}

static sint32 uart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Uart *u = calloc(1, sizeof(*u));
	if (!u || am1808_init(&u->device, args, AM1808_UART_MINIMUM_REGION) != 0) {
		free(u);
		return -1;
	}
	if (athrill_uart_line_create(&u->uart.line, &uart_16550_fixed, args) != 0) {
		uart_destroy(u);
		return -1;
	}
	u->uart.auto_flow = TRUE;
	const AthrillDeviceNode *node = args->node;
	const void *property;
	uint32 length;
	if (node->ops->get_property) {
		if (node->ops->get_property(node->context, "athrill,console", &property, &length) == 0) {
			u->uart.console_need = ATHRILL_UART_REQUIRED;
		}
		if (node->ops->get_property(node->context, "dmas", &property, &length) == 0) {
			u->uart.dma_request = dma_request;
			u->uart.dma_context = u;
		}
	}
	*instance = u;
	return 0;
}

static sint32 uart_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *u = instance;
	am1808_connect(&u->device, args);
	return uart_16550_connect(&u->uart, args);
}

static void uart_settings(Uart *u)
{
	u->uart.rx_enabled = am1808_uart_receiver_enabled(u->regs.power);
	u->uart.tx_enabled = am1808_uart_transmitter_enabled(u->regs.power);
	u->uart.oversampling = am1808_uart_oversampling(u->regs.mdr);
}

static sint32 uart_reset(void *instance)
{
	Uart *u = instance;
	am1808_uart_regs_reset(&u->regs);
	uart_settings(u);
	return uart_16550_reset(&u->uart);
}

static sint32 uart_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Uart *u = instance;
	uart_16550_tick(&u->uart, clock, result);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), uart_read, uart_write
};

static void uart_fields(void *instance, const AthrillStateIo *io)
{
	Uart *u = instance;
	am1808_uart_regs_state(&u->regs, io);
	uart_16550_state(&u->uart, io);
}

static void uart_loaded(void *instance)
{
	Uart *u = instance;
	uart_settings(u);
	uart_16550_loaded(&u->uart);
}

static const AthrillDeviceStateOps uart_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da830-uart", 1, NULL, uart_fields, uart_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-uart", "1", NULL,
	uart_create, uart_destroy, &mmio, NULL, NULL, NULL, uart_connect, uart_reset, uart_tick, NULL, NULL, &uart_state
};
