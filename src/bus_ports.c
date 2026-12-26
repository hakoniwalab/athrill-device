/*
 * The ports of one machine's devices on the buses between machines.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "bus_ports.h"

#include <stdlib.h>
#include <string.h>

#define NS_PER_SECOND 1000000000ULL

/* The time at which a clock begins; its fraction of a nanosecond is cut off, as in Athrill's core. */
static AthrillSimTime time_of(const BusPorts *ports, uint64 clock)
{
	const uint64 hz = ports->frequency_hz;
	AthrillSimTime time;

	time.ns = ((clock / hz) * NS_PER_SECOND) + (((clock % hz) * NS_PER_SECOND) / hz);
	return time;
}

/* The first clock that is not before a time (DB-22) */
static uint64 first_clock_at(const BusPorts *ports, AthrillSimTime time)
{
	const uint64 hz = ports->frequency_hz;

	return ((time.ns / NS_PER_SECOND) * hz)
		+ ((((time.ns % NS_PER_SECOND) * hz) + (NS_PER_SECOND - 1U)) / NS_PER_SECOND);
}

void athrill_bus_ports_init(BusPorts *ports, const AthrillDeviceMachineBus *bus, uint64 frequency_hz)
{
	memset(ports, 0, sizeof(*ports));
	ports->bus = *bus;
	ports->frequency_hz = frequency_hz;
}

void athrill_bus_ports_free(BusPorts *ports)
{
	free(ports->ports);
	ports->ports = NULL;
	ports->count = 0U;
}

sint32 athrill_bus_ports_open(BusPorts *ports, const char *bus_name, uint64 address, AthrillDeviceBusKind kind,
	const AthrillDeviceBusListenerOps *listener, void *instance, uint32 *index)
{
	BusPort *grown = realloc(ports->ports, (ports->count + 1U) * sizeof(*grown));
	BusPort *port;

	if (grown == NULL) {
		return -1;
	}
	ports->ports = grown;
	port = &grown[ports->count];
	port->port = ports->bus.ops->open(ports->bus.bus, ports->bus.machine, bus_name, address, kind);
	if (port->port == NULL) {
		return -1;
	}
	port->listener = listener;
	port->instance = instance;
	port->line_busy_until = 0U;
	*index = ports->count;
	ports->count++;
	return 0;
}

uint64 athrill_bus_ports_submit(BusPorts *ports, uint32 index, uint64 now, uint64 from, uint64 length,
	const AthrillDeviceBusFrame *frame)
{
	const AthrillSimTime start = time_of(ports, from);
	/* The end is a clock's time too: the next frame, booked for that clock, starts exactly then. */
	const uint64 length_ns = time_of(ports, from + length).ns - start.ns;

	return ports->bus.ops->submit(ports->ports[index].port, time_of(ports, now), start,
		(length_ns != 0U) ? length_ns : 1U, frame);
}

void athrill_bus_ports_set_state(BusPorts *ports, uint32 index, uint64 now, uint32 state)
{
	ports->bus.ops->set_state(ports->ports[index].port, time_of(ports, now), state);
}

void athrill_bus_ports_reset(BusPorts *ports, uint64 now)
{
	uint32 i;

	for (i = 0U; i < ports->count; i++) {
		ports->bus.ops->reset(ports->ports[i].port, time_of(ports, now));
	}
}

void athrill_bus_ports_close(BusPorts *ports, uint64 now)
{
	uint32 i;

	for (i = 0U; i < ports->count; i++) {
		ports->bus.ops->close(ports->ports[i].port, time_of(ports, now));
	}
}

/*
 * Without a common time a frame has no time of arrival (time 0): all that wait could be given at one clock, and overrun
 * any receiver. They follow each other as on the line instead, each for its own length.
 */
void athrill_bus_ports_deliver(BusPorts *ports, uint64 now)
{
	uint32 i;

	for (i = 0U; i < ports->count; i++) {
		BusPort *port = &ports->ports[i];
		AthrillDeviceBusEvent event;

		while ((now >= port->line_busy_until) && ports->bus.ops->take(port->port, time_of(ports, now), &event) != 0) {
			if (event.kind == ATHRILL_DEVICE_BUS_RECEIVED) {
				if (event.time.ns == 0U) {
					const AthrillSimTime length = { event.end.ns - event.start.ns };

					port->line_busy_until = now + first_clock_at(ports, length);
				}
				port->listener->received(port->instance, now, &event.frame);
			}
			else if (port->listener->send_event != NULL) {
				port->listener->send_event(port->instance, now, event.request, event.kind);
			}
		}
	}
}

uint64 athrill_bus_ports_next(const BusPorts *ports, uint64 now)
{
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;
	uint32 i;

	for (i = 0U; i < ports->count; i++) {
		const AthrillSimTime time = ports->bus.ops->next_event(ports->ports[i].port);
		uint64 clock;

		if (time.ns == UINT64_MAX) {
			continue;
		}
		clock = first_clock_at(ports, time);
		if (clock < ports->ports[i].line_busy_until) {
			clock = ports->ports[i].line_busy_until;
		}
		if (clock <= now) {
			return 1U;
		}
		if ((clock - now) < interval) {
			interval = clock - now;
		}
	}
	return interval;
}
