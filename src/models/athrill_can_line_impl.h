/* SPDX-License-Identifier: MIT */
/* The side of a CAN controller that meets the line: when it takes part, which frame it gives to the bus, how long a frame
 * takes, and the error counters. Where the frames are kept, and what the program sees of them, is up to the part. */
/* Shaped by one part so far, and compared with three others. */
#ifndef ATHRILL_CAN_LINE_IMPL_H
#define ATHRILL_CAN_LINE_IMPL_H

#include "athrill_can_frame.h"
#include "athrill_clock_rate.h"
#include "athrill_part.h"

#include <stddef.h>
#include <string.h>

enum { ATHRILL_CAN_SYNC_BITS = 11, ATHRILL_CAN_WARNING = 96, ATHRILL_CAN_PASSIVE = 128, ATHRILL_CAN_LEAST_CLOCK = 1000000 };
#define ATHRILL_CAN_NO_FRAME UINT32_MAX

enum { ATHRILL_CAN_SENDS_NOTHING, ATHRILL_CAN_SENDS_TO_BUS, ATHRILL_CAN_SENDS_ALONE, ATHRILL_CAN_SENDINGS };
typedef enum { ATHRILL_CAN_SENT, ATHRILL_CAN_NOT_ACKNOWLEDGED, ATHRILL_CAN_TAKEN_BACK } AthrillCanOutcome;

/* What the registers ask for. */
typedef struct {
	uint32 bit, data_bit;		/* clocks of the part in one bit, and in one of the faster ones */
	std_bool stop, loopback, listen, fd;
} AthrillCanSettings;

typedef struct AthrillCanLine AthrillCanLine;

/* The part's side. What it is asked first must not change anything. */
typedef struct {
	AthrillCanSettings (*settings)(const AthrillCanLine *line);
	uint32 (*next)(const AthrillCanLine *line);	/* which frame goes first, or ATHRILL_CAN_NO_FRAME */
	std_bool (*wanted)(const AthrillCanLine *line, uint32 next);	/* is the frame that was given away still the one? */
	std_bool (*told)(const AthrillCanLine *line);	/* would one more missing acknowledge show nothing new? */
	AthrillDeviceBusFrame (*take)(AthrillCanLine *line, uint32 frame, uint8 *bytes);
	void (*began)(AthrillCanLine *line, uint64 at);
	void (*over)(AthrillCanLine *line, AthrillCanOutcome outcome, uint32 tec_before);
	void (*received)(AthrillCanLine *line, const AthrillDeviceBusFrame *frame, uint64 began);
	void (*runs)(AthrillCanLine *line, std_bool runs, uint64 at);
	void (*changed)(AthrillCanLine *line);		/* after anything that came from the bus */
} AthrillCanPartOps;

struct AthrillCanLine {
	const AthrillCanPartOps *part;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	const char *path;
	AthrillClockRate rate;
	uint32 clock_hz;
	std_bool on_bus, fd_told;

	uint32 tec, rec;
	std_bool synced;		/* it takes part, since sync_at */
	uint64 sync_at;
	uint32 sending;
	std_bool started, cancelled;	/* of a frame on the bus */
	uint64 request, end;

	std_bool running;		/* worked out */
	uint32 bus_told;
};

static inline uint64 athrill_can_line_clocks(const AthrillCanLine *c, const AthrillDeviceBusFrame *frame)
{
	AthrillCanSettings s = c->part->settings(c);
	uint32 rate = athrill_can_bits_per_second(c->clock_hz, 1U, s.bit);
	uint32 data_rate = frame->as.can.bit_rate_switch ? athrill_can_bits_per_second(c->clock_hz, 1U, s.data_bit) : 0U;
	return athrill_clock_at_time_up(c->rate, (AthrillSimTime){athrill_can_frame_ns(frame, rate, data_rate)});
}

/* A part that is alone tries again and again. When no more attempt would show, it stops, so that the time can be skipped. */
static inline std_bool athrill_can_line_says_nothing(const AthrillCanLine *c, const AthrillCanSettings *s)
{
	return !c->on_bus && !s->loopback && c->tec >= ATHRILL_CAN_PASSIVE && c->part->told(c);
}

/* The bus compares the identifiers of all machines. This part gives it one frame, and takes it back for a better one. */
static inline void athrill_can_line_send(AthrillCanLine *c, uint64 now, uint64 at)
{
	AthrillCanSettings s = c->part->settings(c);
	uint32 next = ATHRILL_CAN_NO_FRAME;
	uint8 bytes[64];
	AthrillDeviceBusFrame frame;
	uint64 clocks;
	if (c->sending != ATHRILL_CAN_SENDS_NOTHING && (c->sending != ATHRILL_CAN_SENDS_TO_BUS || c->started || c->cancelled)) {
		return;
	}
	if (c->synced && !s.stop && !s.listen) {
		next = c->part->next(c);
	}
	if (c->sending == ATHRILL_CAN_SENDS_TO_BUS) {
		if (!c->part->wanted(c, next)) {
			c->cancelled = TRUE;
			c->resources->bus_cancel(c->context, c->request);
		}
		return;
	}
	if (next == ATHRILL_CAN_NO_FRAME || athrill_can_line_says_nothing(c, &s)) {
		return;
	}
	frame = c->part->take(c, next, bytes);
	clocks = athrill_can_line_clocks(c, &frame);
	if (c->on_bus && !s.loopback) {
		c->sending = ATHRILL_CAN_SENDS_TO_BUS;
		c->started = FALSE;
		c->cancelled = FALSE;
		c->request = c->resources->bus_submit(c->context, now, clocks, &frame);
	} else {
		c->sending = ATHRILL_CAN_SENDS_ALONE;
		c->end = at + clocks;
		c->part->began(c, at);
	}
}

static inline void athrill_can_line_over(AthrillCanLine *c, AthrillCanOutcome outcome)
{
	uint32 before = c->tec;
	c->sending = ATHRILL_CAN_SENDS_NOTHING;
	if (outcome == ATHRILL_CAN_SENT && c->tec) {
		c->tec--;
	} else if (outcome == ATHRILL_CAN_NOT_ACKNOWLEDGED && c->tec < ATHRILL_CAN_PASSIVE) {
		c->tec += 8U;		/* one that is error passive does not count this (ISO 11898-1) */
	}
	c->part->over(c, outcome, before);
}

/* It stops after the frame that it sends, and takes part 11 bits after its start. */
static inline void athrill_can_line_follow(AthrillCanLine *c, uint64 now)
{
	AthrillCanSettings s = c->part->settings(c);
	std_bool running = !s.stop || c->sending != ATHRILL_CAN_SENDS_NOTHING;
	if (running == c->running) {
		return;
	}
	if (running) {
		c->sync_at = now + athrill_clocks_of_counts_up(c->rate, (uint64)ATHRILL_CAN_SYNC_BITS * s.bit, c->clock_hz);
	} else {
		c->synced = FALSE;
	}
	c->part->runs(c, running, now);
	c->running = running;
}

/* What is due up to now, each at its own time. */
static inline void athrill_can_line_advance(AthrillCanLine *c, uint64 now)
{
	if (c->running && !c->synced && now >= c->sync_at) {
		c->synced = TRUE;
		athrill_can_line_send(c, now, c->sync_at);
	}
	while (c->sending == ATHRILL_CAN_SENDS_ALONE && now >= c->end) {
		uint64 end = c->end;
		athrill_can_line_over(c, c->part->settings(c).loopback ? ATHRILL_CAN_SENT : ATHRILL_CAN_NOT_ACKNOWLEDGED);
		athrill_can_line_follow(c, end);
		athrill_can_line_send(c, now, end);
	}
}

static inline uint32 athrill_can_line_bus_state(const AthrillCanLine *c)
{
	AthrillCanSettings s = c->part->settings(c);
	if (!c->on_bus || !c->synced || s.loopback) {
		return 0U;
	}
	return ATHRILL_DEVICE_BUS_CAN_RECEIVE | (s.listen ? 0U : ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE);
}

static inline void athrill_can_line_settle(AthrillCanLine *c, uint64 now)
{
	uint32 state;
	athrill_can_line_follow(c, now);
	athrill_can_line_send(c, now, now);
	state = athrill_can_line_bus_state(c);
	if (state != c->bus_told) {
		c->bus_told = state;
		c->resources->bus_set_state(c->context, state);
	}
}

static inline uint64 athrill_can_line_next_event(const AthrillCanLine *c, uint64 now)
{
	if (c->running && !c->synced) {
		return c->sync_at - now;
	}
	return c->sending == ATHRILL_CAN_SENDS_ALONE ? c->end - now : ATHRILL_DEVICE_NO_EVENT;
}

/* On a busy line the 11 bits come after a frame, so one that began before them is not received. */
static inline void athrill_can_line_bus_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	AthrillCanLine *c = instance;
	AthrillCanSettings s = c->part->settings(c);
	uint64 began = ATHRILL_DEVICE_NO_EVENT;
	athrill_can_line_advance(c, now);
	if (c->resources->struct_size >= offsetof(AthrillDeviceResourceOps, bus_frame_start) + sizeof(void *) &&
	    c->resources->bus_frame_start) {
		began = c->resources->bus_frame_start(c->context);
	}
	if (began == ATHRILL_DEVICE_NO_EVENT) {
		uint64 clocks = athrill_can_line_clocks(c, frame);
		began = now > clocks ? now - clocks : 0U;
	}
	if (c->synced && began >= c->sync_at && !s.loopback) {
		if (!frame->as.can.fd || s.fd) {
			c->rec = c->rec > 127U ? 127U : c->rec - (c->rec ? 1U : 0U);
			c->part->received(c, frame, began);
		} else if (!c->fd_told) {
			c->fd_told = TRUE;
			fprintf(stderr, "%s: drops a CAN FD frame, as CAN FD is off\n", c->path);
		}
	}
	c->part->changed(c);
}

/* A frame that lost the arbitration stays on the bus and competes again. */
static inline void athrill_can_line_bus_event(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind event)
{
	AthrillCanLine *c = instance;
	athrill_can_line_advance(c, now);
	if (c->sending != ATHRILL_CAN_SENDS_TO_BUS || request != c->request) {
		return;
	}
	if (event == ATHRILL_DEVICE_BUS_STARTED) {
		c->started = TRUE;
		c->part->began(c, now);
	}
	if (event == ATHRILL_DEVICE_BUS_STARTED || event == ATHRILL_DEVICE_BUS_ARBITRATION_LOST) {
		return;
	}
	athrill_can_line_over(c, event == ATHRILL_DEVICE_BUS_SENT ? ATHRILL_CAN_SENT :
		event == ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED ? ATHRILL_CAN_NOT_ACKNOWLEDGED : ATHRILL_CAN_TAKEN_BACK);
	c->part->changed(c);
}

static const AthrillDeviceBusListenerOps athrill_can_line_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps),
	athrill_can_line_bus_received, athrill_can_line_bus_event
};

static inline sint32 athrill_can_line_create(AthrillCanLine *c, const AthrillCanPartOps *part, const AthrillDeviceCreateArgs *args)
{
	c->part = part;
	c->target_ops = args->target_ops;
	c->target = args->target;
	c->path = args->node->path ? args->node->path : "";
	c->rate.hz = c->target_ops->time_frequency_hz(c->target);
	c->clock_hz = athrill_part_number(args->node, "clock-frequency", 0U);
	if (c->clock_hz < ATHRILL_CAN_LEAST_CLOCK) {
		fprintf(stderr, "CAN %s: needs clock-frequency, at least 1 MHz\n", c->path);
		return -1;
	}
	return 0;
}

/* Without a bus the part is alone on its line. */
static inline sint32 athrill_can_line_connect(AthrillCanLine *c, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *r = args->resources;
	sint32 connected = 0;
	if (r->struct_size >= offsetof(AthrillDeviceResourceOps, bus_cancel) + sizeof(void *) && r->bus_connect && r->bus_cancel) {
		connected = r->bus_connect(args->context, ATHRILL_DEVICE_BUS_CAN, &athrill_can_line_listener, c);
	}
	if (connected < 0) {
		return -1;
	}
	c->on_bus = connected > 0;
	c->resources = r;
	c->context = args->context;
	return 0;
}

/* The reset that a program asks for. The bus still knows the frame, unless the whole machine was reset. */
static inline void athrill_can_line_clear(AthrillCanLine *c, std_bool bus_knows)
{
	if (bus_knows && c->sending == ATHRILL_CAN_SENDS_TO_BUS && !c->cancelled) {
		c->resources->bus_cancel(c->context, c->request);
	}
	c->sending = ATHRILL_CAN_SENDS_NOTHING;
	c->tec = 0U;
	c->rec = 0U;
}

/* s: of the registers in the same image. */
static inline uint32 athrill_can_line_state(AthrillCanLine *c, const AthrillStateIo *io, const AthrillCanSettings *s)
{
	ATHRILL_STATE_U32(io, c, tec, 255U);
	ATHRILL_STATE_U32(io, c, rec, 255U);
	std_bool synced = ATHRILL_STATE_BOOL(io, c, synced);
	ATHRILL_STATE_U64(io, c, sync_at);
	uint32 sending = ATHRILL_STATE_U32(io, c, sending, ATHRILL_CAN_SENDINGS - 1U);
	std_bool sends = sending != ATHRILL_CAN_SENDS_NOTHING;
	if (sending == ATHRILL_CAN_SENDS_TO_BUS) {
		ATHRILL_STATE_BOOL(io, c, started);
		ATHRILL_STATE_BOOL(io, c, cancelled);
		ATHRILL_STATE_U64(io, c, request);
		if (!c->on_bus || s->loopback) {
			io->refuse(io->context, "A frame is on a bus that is not there");
		}
	} else if (sending == ATHRILL_CAN_SENDS_ALONE) {
		ATHRILL_STATE_U64(io, c, end);
	}
	if (s->stop ? synced != sends : sends && !synced) {
		io->refuse(io->context, "A frame goes out exactly while the part takes part");
	}
	return sending;
}

/* The bus keeps what it was told, so it is worked out again and not told. */
static inline void athrill_can_line_loaded(AthrillCanLine *c)
{
	c->running = !c->part->settings(c).stop || c->sending != ATHRILL_CAN_SENDS_NOTHING;
	c->bus_told = athrill_can_line_bus_state(c);
}

#endif
