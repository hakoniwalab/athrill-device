/* Private extension of the UART operations for the on-board four-wire link.
 * SPDX-License-Identifier: MIT
 */
#ifndef UART_FLOW_H
#define UART_FLOW_H

#include "athrill_device_if.h"

typedef AthrillDeviceUartFlow UartFlow;
typedef AthrillDeviceUartFlowOps UartFlowOps;

/* The controller supplies the baud. RTS has its own history. */
static inline void uart_flow_state(UartFlow *flow, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, flow, rts);
}

/* The rate of the UART's clock, from the Devicetree; 0 when it does not tell */
static inline uint64 uart_clock(const AthrillDeviceNode *node, const AthrillDeviceConnectArgs *args)
{
	uint32 of_node;
	uint64 of_clock;

	if ((node->ops->get_u32 != NULL) && (node->ops->get_u32(node->context, "clock-frequency", 0U, &of_node) == 0)) {
		return of_node;
	}
	return (args->resources->get_fixed_clock != NULL &&
		args->resources->get_fixed_clock(args->context, 0U, &of_clock) == 0) ? of_clock : 0U;
}

#endif
