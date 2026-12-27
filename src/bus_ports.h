/*
 * The ports of one machine's devices on the buses between machines (docs/device-bus.md). The runtime's: a model knows
 * clocks only, and hears of a frame in its machine's thread, at the first clock that is not before the frame's time.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_BUS_PORTS_H
#define ATHRILL_BUS_PORTS_H

#include "athrill_clock_rate.h"
#include "athrill_device_if.h"

typedef struct {
	AthrillDeviceBusPort *port;
	const AthrillDeviceBusListenerOps *listener;
	void *instance;
	uint64 line_busy_until;	/* without a common time: the clock before which no more characters can arrive */
	uint64 frame_start;	/* of the frame being given, in clocks; otherwise ATHRILL_DEVICE_NO_EVENT */
} BusPort;

typedef struct {
	AthrillDeviceMachineBus bus;	/* ops is NULL without buses */
	AthrillClockRate rate;		/* of the machine's clock */
	BusPort *ports;
	uint32 count;
} BusPorts;

void athrill_bus_ports_init(BusPorts *ports, const AthrillDeviceMachineBus *bus, uint64 frequency_hz);
/* The devices are gone. The ports stay on the buses: the same devices built anew get them again. */
void athrill_bus_ports_free(BusPorts *ports);
/* index: for submit and set_state. -1: the bus said why, or there is no memory. */
sint32 athrill_bus_ports_open(BusPorts *ports, const char *bus_name, uint64 address, AthrillDeviceBusKind kind,
	const AthrillDeviceBusListenerOps *listener, void *instance, uint32 *index);
uint64 athrill_bus_ports_bits_per_second(const BusPorts *ports, uint32 index);
uint64 athrill_bus_ports_submit(BusPorts *ports, uint32 index, uint64 now, uint64 from, uint64 length,
	const AthrillDeviceBusFrame *frame);
uint64 athrill_bus_ports_frame_start(const BusPorts *ports, uint32 index);
void athrill_bus_ports_set_state(BusPorts *ports, uint32 index, uint64 now, uint32 state);
/* All devices are as after power-on. */
void athrill_bus_ports_reset(BusPorts *ports, uint64 now);
/* The machine has ended. */
void athrill_bus_ports_close(BusPorts *ports, uint64 now);
/* Gives the models what has arrived up to now. */
void athrill_bus_ports_deliver(BusPorts *ports, uint64 now);
/* The clocks from now to the next event, at least 1; ATHRILL_DEVICE_NO_EVENT without one. */
uint64 athrill_bus_ports_next(const BusPorts *ports, uint64 now);

#endif
