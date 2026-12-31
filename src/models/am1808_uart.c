/* AM1808 UART, SPRUH82C 31.2 and 31.3.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"
#include "uart_16550.h"

#include <stdlib.h>

enum { RX_ON = 0x2000, TX_ON = 0x4000 };

typedef struct {
	Am1808Device device;
	Uart16550 uart;
	Am1808DmaEvent tx_event, rx_event;
	uint16 power;
	uint8 mdr;
} Uart;

static void dma_request(void *context, std_bool transmit)
{
	Uart *u = context;
	am1808_dma_event(&u->device, transmit ? &u->tx_event : &u->rx_event, transmit ? "tx" : "rx");
}

static sint32 uart_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Uart *u = instance;
	if (!value || !am1808_access(&u->device, address, size, 0x1000)) {
		return -1;
	}
	uart_16550_advance(&u->uart, u->device.target_ops->time_now(u->device.target));
	uint32 offset = (uint32)(address - u->device.base);
	unsigned reg = offset & ~3U;
	if ((offset & 3U) && reg != 0x28 && reg != 0x30) {
		*value = 0;
		return 0;
	}
	uint32 word = 0;
	if (reg < UART_16550_SIZE) {
		word = uart_16550_read(&u->uart, reg / 4);
	} else if (reg == 0x20 || reg == 0x24) {
		/* Direct divisor access works with either DLAB setting. */
		word = (u->uart.divisor >> (reg == 0x24 ? 8 : 0)) & 0xff;
	} else if (reg == 0x28) {
		word = 0x11020002;
	} else if (reg == 0x30) {
		word = u->power;
	} else if (reg == 0x34) {
		word = u->mdr;
	}
	*value = am1808_extract(word, address, size);
	uart_16550_update_irq(&u->uart);
	return 0;
}

static sint32 uart_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Uart *u = instance;
	if (!am1808_access(&u->device, address, size, 0x1000)) {
		return -1;
	}
	uart_16550_advance(&u->uart, u->device.target_ops->time_now(u->device.target));
	uint32 offset = (uint32)(address - u->device.base);
	if ((offset & ~3U) == 0x30) {
		u->power = am1808_merge(u->power, address, size, (uint32)value) & 0x6001;
		uart_16550_enable(&u->uart, (u->power & RX_ON) != 0, (u->power & TX_ON) != 0);
	} else if (offset & 3U) {
		am1808_reschedule(&u->device);
		return 0;
	} else if (offset < UART_16550_SIZE) {
		/* MCR bit 0 is reserved. */
		if (offset == UART_16550_MCR) {
			value &= ~UART_16550_MCR_DTR;
		}
		uart_16550_write(&u->uart, offset / 4, (uint8)value);
	} else if (offset == 0x20 || offset == 0x24) {
		uart_16550_write_divisor(&u->uart, offset == 0x24, (uint8)value);
	} else if (offset == 0x34) {
		u->mdr = value & 1;
		uart_16550_set_oversampling(&u->uart, u->mdr ? 13 : 16);
	}
	uart_16550_finish_write(&u->uart);
	return 0;
}

static sint32 uart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Uart *u = calloc(1, sizeof(*u));
	if (!u || am1808_init(&u->device, args, 0x38) != 0) {
		free(u);
		return -1;
	}
	u->uart.line.target_ops = args->target_ops;
	u->uart.line.target = args->target;
	u->uart.auto_flow = TRUE;
	const AthrillDeviceNode *node = args->node;
	const void *property;
	uint32 length;
	if (node->ops->get_property) {
		u->uart.console = node->ops->get_property(node->context, "athrill,console", &property, &length) == 0;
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
	u->uart.hz = uart_clock(u->device.node, args);
	return uart_16550_connect(&u->uart, args);
}

static sint32 uart_reset(void *instance)
{
	Uart *u = instance;
	u->power = 0;
	u->mdr = 0;
	u->uart.rx_enabled = FALSE;
	u->uart.tx_enabled = FALSE;
	u->uart.oversampling = 16;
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
	ATHRILL_STATE_U16(io, u, power, 0x6001);
	ATHRILL_STATE_U8(io, u, mdr, 1);
	uart_16550_state(&u->uart, io);
}

static void uart_loaded(void *instance)
{
	Uart *u = instance;
	u->uart.rx_enabled = (u->power & RX_ON) != 0;
	u->uart.tx_enabled = (u->power & TX_ON) != 0;
	u->uart.oversampling = u->mdr ? 13 : 16;
	uart_16550_loaded(&u->uart);
}

static const AthrillDeviceStateOps uart_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da830-uart", 1, NULL, uart_fields, uart_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-uart", "1", NULL,
	uart_create, free, &mmio, NULL, NULL, NULL, uart_connect, uart_reset, uart_tick, NULL, NULL, &uart_state
};
