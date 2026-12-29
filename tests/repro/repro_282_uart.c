/* Issue 282: the STM32 UART. SPDX-License-Identifier: MIT */
#define main uart_test_main
#include "../test_stm32_uart.c"
#undef main
#include "repro.h"

#include <arpa/inet.h>
#include <sys/socket.h>

/* The chip sends while UE and RE are 0; nothing of it is there when the port opens. */
static int closed_port(void)
{
	char got[32] = "";
	uint32 i, count = 0U, kept = 0U;

	setup(NULL);
	stm32_uart_attach(1U, &chip_ops, NULL);
	wr(USART1, BRR, 469U);
	for (i = 0U; i < 1100U; i++) {
		now += FRAME_115200;
		(void)tick();
		kept += (listen_receive[0](listen_instance[0], (uint8)('a' + (i % 26U))) == 0) ? 1U : 0U;
	}
	wr(USART1, CR1, UE | RE);
	for (i = 0U; i < 2200U; i++) {
		now += FRAME_115200;
		(void)tick();
		if ((rd(USART1, ISR) & RXNE) != 0U) {
			char c = (char)rd(USART1, RDR);

			if (count < 8U) {
				got[count] = c;
			}
			count++;
		}
	}
	return repro_result(count != 0U, "1100 characters while the port was closed (%u taken): %u arrive after it opens, first \"%s\"",
		kept, count, got);
}

/* RXNE and TXE are there when DMAR and DMAT are set together. */
static int dma_together(void)
{
	uint32 i;

	setup(NULL);
	stm32_uart_attach(1U, &chip_ops, NULL);
	wr(USART1, BRR, 469U);
	wr(USART1, CR1, UE | RE | TE);
	(void)listen_receive[0](listen_instance[0], 'x');
	for (i = 0U; i < 4U; i++) {
		now += FRAME_115200;
		(void)tick();
	}
	dma_len = 0U;
	dma_enabled = TRUE;
	dma_tx_data = "ABCDEF";
	wr(USART1, CR3, DMAR | (1U << 7));
	for (i = 0U; i < 20U; i++) {
		now += FRAME_115200;
		(void)tick();
	}
	return repro_result(strcmp(chip_out, "ABCDEF") != 0, "received \"%s\"; the DMA sent \"ABCDEF\", on the line \"%s\"",
		dma_got, chip_out);
}

/* A USART on a bus, or with a TCP port: what the test's shim does not have */
static AthrillDeviceModelOps changed;
static AthrillDeviceResourceOps with_bus;
static AthrillDeviceTargetOps with_port;
static const AthrillDeviceBusListenerOps *bus_ops;
static void *bus_instance;
static char port_text[16];

static sint32 bus_connect(void *c, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *instance)
{
	(void)kind;
	if (c != NULL) {
		return 0;	/* USART1 only */
	}
	bus_ops = ops;
	bus_instance = instance;
	return 1;
}
static uint64 bus_submit(void *c, uint64 start, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	(void)c; (void)start; (void)clocks; (void)frame;
	return 0;
}
static void bus_set_state(void *c, uint32 state) { (void)c; (void)state; }
static void no_tick(void *c) { (void)c; }
static sint32 connect_on_bus(void *instance, const AthrillDeviceConnectArgs *args)
{
	AthrillDeviceConnectArgs a = *args;

	with_bus = *args->resources;
	with_bus.struct_size = sizeof(with_bus);
	with_bus.bus_connect = bus_connect;
	with_bus.bus_submit = bus_submit;
	with_bus.bus_set_state = bus_set_state;
	with_bus.request_tick = no_tick;
	a.resources = &with_bus;
	return athrill_device_stm32_uart_model.connect(instance, &a);
}

static int ovrdis_fifo(void)
{
	AthrillDeviceBusFrame frame;
	uint8 data;
	char got[32] = "";
	uint32 i, count = 0U;

	changed = athrill_device_stm32_uart_model;
	changed.connect = connect_on_bus;
	m = &changed;
	setup_family(NULL, TRUE, 0U);
	wr(USART1, BRR, 469U);
	wr(USART1, CR3, 1U << 12);			/* OVRDIS */
	wr(USART1, CR1, UE | RE | (1U << 29));		/* FIFOEN */
	memset(&frame, 0, sizeof(frame));
	frame.data = &data;
	frame.size = 1U;
	frame.as.serial.baud = 115200U;
	frame.as.serial.data_bits = 8U;
	frame.as.serial.stop_half_bits = 2U;
	{
		/* the line as the USART itself has it (its kernel clock is the test's) */
		AthrillDeviceBusSerial line = frame.as.serial;

		line.baud = 480000000U / (469U * 4U);
		frame.as.serial = line;
	}
	for (i = 0U; i < 17U; i++) {
		data = (uint8)('a' + i);
		now += FRAME_115200;
		bus_ops->received(bus_instance, now, &frame);
	}
	while ((count < 20U) && ((rd(USART1, ISR) & RXNE) != 0U)) {
		got[count++] = (char)rd(USART1, RDR);
		now += FRAME_115200;
		(void)tick();
	}
	if (count == 0U) {
		return 2;
	}
	return repro_result(got[0] == 'q', "17 characters a..q, FIFO of 16, OVRDIS 1: read \"%s\"", got);
}

static sint32 port_value(void *t, const char *key, const char **value)
{
	if (strcmp(key, "DEVICE_CONFIG_STM32_UART1_TCP_PORT") == 0) {
		*value = port_text;
		return 0;
	}
	return host_value(t, key, value);
}
static sint32 create_with_port(const AthrillDeviceCreateArgs *args, void **instance)
{
	AthrillDeviceCreateArgs a = *args;

	with_port = *args->target_ops;
	with_port.host_value = port_value;
	a.target_ops = &with_port;
	return athrill_device_stm32_uart_model.create(&a, instance);
}
static sint32 connected = 1;
static sint32 connect_and_note(void *instance, const AthrillDeviceConnectArgs *args)
{
	connected = athrill_device_stm32_uart_model.connect(instance, args);
	return 0;
}

/* The port is taken by another program. */
static int port_taken(void)
{
	struct sockaddr_in address;
	socklen_t size = sizeof(address);
	int other = socket(AF_INET, SOCK_STREAM, 0);

	memset(&address, 0, sizeof(address));
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_ANY);
	if ((other < 0) || (bind(other, (struct sockaddr *)&address, size) != 0) || (listen(other, 1) != 0) ||
	    (getsockname(other, (struct sockaddr *)&address, &size) != 0)) {
		perror("socket");
		return 2;
	}
	(void)snprintf(port_text, sizeof(port_text), "%u", (unsigned)ntohs(address.sin_port));
	changed = athrill_device_stm32_uart_model;
	changed.create = create_with_port;
	changed.connect = connect_and_note;
	m = &changed;
	shim_console = 3U;
	shim_create(0U);
	return repro_result(connected == 0, "UART1's TCP port is in use: connect gives %d", connected);
}

static const ReproCase cases[] = {
	{ "closed-port", closed_port }, { "dma-together", dma_together }, { "ovrdis-fifo", ovrdis_fifo },
	{ "port-taken", port_taken },
};
REPRO_MAIN(cases)
