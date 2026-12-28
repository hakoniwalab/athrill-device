/* SPDX-License-Identifier: MIT */
#ifndef AM1808_SERIAL_H
#define AM1808_SERIAL_H

#include "am1808.h"

typedef struct Pruss Pruss;
typedef struct Mcasp Mcasp;

sint32 am1808_link_serial(Pruss *pruss, Mcasp *mcasp);
uint64 pruss_time(const Pruss *pruss);
void pruss_reschedule(Pruss *pruss);
sint32 mcasp_baud(void *context, uint32 baud);
void pruss_sync(Pruss *pruss, uint64 now);
void pruss_mcasp_irq(Pruss *pruss, std_bool active);
uint64 mcasp_deadline(const Mcasp *mcasp);
std_bool mcasp_transfer(Mcasp *mcasp, uint32 address, uint8 *bytes, unsigned size,
	std_bool load);
void mcasp_advance(Mcasp *mcasp, uint64 now);
void mcasp_link(Mcasp *mcasp, Pruss *pruss);
sint32 mcasp_attach(Mcasp *mcasp, const AthrillDeviceNode *node,
	const AthrillDeviceUartPeripheralOps *ops, void *child,
	sint32 (**receive)(void *, uint8), void **context);

#endif
