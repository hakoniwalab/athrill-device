/* Private extension of the UART operations for the on-board four-wire link.
 * SPDX-License-Identifier: MIT
 */
#ifndef UART_FLOW_H
#define UART_FLOW_H

#include "athrill_device_if.h"

typedef struct {
	void *controller;
	void (*set_cts)(void *controller, std_bool ready);
	uint32 baud;
	std_bool rts;
} UartFlow;

typedef struct {
	AthrillDeviceUartPeripheralOps uart;
	void (*bind)(void *child, UartFlow *flow);
	void (*rts_changed)(void *child);
} UartFlowOps;

#endif
