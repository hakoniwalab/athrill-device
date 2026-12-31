/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_XHCI_H
#define ATHRILL_XHCI_H

#include "athrill_clock_rate.h"
#include "usb_device.h"

enum { XHCI_PORTS = 8, XHCI_SLOTS = 8, XHCI_ENDPOINTS = 31 };

typedef struct {
	std_bool on;
	uint8 link;
	uint32 changes;
	uint8 wake;
	uint32 pm, hlpm;
	std_bool owed;
} XhciPort;

typedef struct {
	uint8 state, type;
	uint16 mps;
	uint8 interval;
	uint64 trb;
	std_bool cycle;
	uint32 done, sum;
	uint8 dir, skip;
	uint32 left;
	std_bool rung;
	uint64 next;
} XhciEndpoint;

typedef struct {
	uint8 state, port, address;
	XhciEndpoint endpoints[XHCI_ENDPOINTS];
} XhciSlot;

typedef struct {
	uint32 cmd, sts;
	uint16 notify;
	uint8 config;
	uint64 dcbaa, cr;
	std_bool cr_cycle, cr_runs, cr_rung;
	uint64 mf0, start;
	std_bool ip, ie;
	uint32 imod;
	uint16 ersz;
	uint64 erst, erdp;
	std_bool ehb;
	uint16 seg, at;
	std_bool pcs;
	XhciPort ports[XHCI_PORTS];
	XhciSlot slots[XHCI_SLOTS];
} XhciState;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine irq;
	AthrillClockRate rate;
	uint64 base, size;
	uint8 n2, n3;
	UsbDevice *devices[XHCI_PORTS];
	UsbDevice *input;
	std_bool line;
	uint8 told;
	XhciState x;
} Xhci;

sint32 xhci_create(const AthrillDeviceCreateArgs *args, Xhci **host, uint64 minimum);
void xhci_destroy(void *instance);
sint32 xhci_connect(void *instance, const AthrillDeviceConnectArgs *args);
sint32 xhci_reset(void *instance);
sint32 xhci_read(void *instance, uint64 address, uint32 size, uint64 *value);
sint32 xhci_write(void *instance, uint64 address, uint32 size, uint64 value);
sint32 xhci_tick(void *instance, uint64 now, AthrillDeviceTickResult *result);
void xhci_fields(void *instance, const AthrillStateIo *io);

#endif
