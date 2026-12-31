/* A connection of Bluetooth LE. Both sides know the anchor of each event, and each sends one frame there. The frame of an
 * event acknowledges what came before it, so it says how many packets were taken, not only the next bit.
 * SPDX-License-Identifier: MIT
 */
#include "le_connection.h"

#include <stdio.h>
#include <string.h>

enum {
	/* version, kind, access address, role, event, packets taken, number of the packet, its kind, its length */
	FRAME_HEADER = 13,
	NO_PACKET = 0,
	CONTROL = 3,

	CONNECTION_UPDATE_IND = 0x00,
	TERMINATE_IND = 0x02,
	UNKNOWN_RSP = 0x07,
	FEATURE_REQ = 0x08,
	FEATURE_RSP = 0x09,
	VERSION_IND = 0x0c,
	REJECT_IND = 0x0d,
	PERIPHERAL_FEATURE_REQ = 0x0e,
	REJECT_EXT_IND = 0x11,

	TIMED_OUT = 0x08,
	ENDED_HERE = 0x16,
	UNSUPPORTED_REMOTE_FEATURE = 0x1a,
	INSTANT_PASSED = 0x28,
	NOT_ESTABLISHED = 0x3e,

	FIRST_EVENTS = 6,		/* the peer has to be heard in one of them */
	REPEAT_AFTER = 4,		/* events; an acknowledgement normally comes within two */
	CHANGE_AFTER = 20		/* events; the packet may wait behind others */
};

static const uint8 version[5] = {6, 15, 0, 9, 0x22};	/* 4.0, Broadcom, as Read Local Version Information */

void le_event(const LePort *port, const uint8 *packet)
{
	if (!port->ops->to_host(port->context, 4U, packet, 2U + packet[1], FALSE)) {
		fprintf(stderr, "WARNING: Bluetooth: the host does not read, event %02x is lost\n", packet[0]);
	}
}

void le_meta_event(const LePort *port, const uint8 *packet)
{
	const uint32 bit = packet[2] - 1U;

	if (port->event_mask[bit / 8U] & (1U << (bit % 8U))) {
		le_event(port, packet);
	}
}

std_bool le_timing_is_valid(const LeTiming *timing)
{
	return timing->interval >= 6U && timing->interval <= 3200U && timing->latency <= 499U && timing->timeout >= 10U &&
		timing->timeout <= 3200U && timing->timeout * 4U > (1U + timing->latency) * timing->interval;
}

static void anchor(LeConnection *connection, const LePort *port)
{
	const uint16 events = (uint16)(connection->event - connection->base_event);

	connection->anchor = connection->base + le_clocks(port, (uint64)events * connection->timing.interval * 1250U);
	if (events == 0x8000U) {
		connection->base = connection->anchor;
		connection->base_event = connection->event;
	}
}

void le_connection_open(LeConnection *connection, const LePort *port, uint8 role, const LeAddress *peer, uint32 access,
	const LeTiming *timing, uint64 first)
{
	uint8 event[21] = {0x3e, 19, 1, 0, LE_HANDLE, 0, role, peer->type};

	memset(connection, 0, sizeof(*connection));
	connection->open = TRUE;
	connection->role = role;
	connection->access = access;
	connection->peer = *peer;
	connection->timing = *timing;
	connection->base = first;
	connection->anchor = first;
	memcpy(event + 8, peer->value, sizeof(peer->value));
	le_put16(event + 14, timing->interval);
	le_put16(event + 16, timing->latency);
	le_put16(event + 18, timing->timeout);
	le_meta_event(port, event);
	port->ops->wake(port->context);
}

static void close_with(LeConnection *connection, const LePort *port, uint8 reason)
{
	connection->open = FALSE;
	le_event(port, (uint8[]){0x05, 4, 0, LE_HANDLE, 0, reason});
}

static uint32 waiting(const LeConnection *connection)
{
	return (uint8)(connection->end - connection->first);
}

static std_bool put(LeConnection *connection, uint8 kind, const uint8 *bytes, uint32 length)
{
	LePacket *packet = &connection->queue[connection->end % LE_QUEUE];

	if (waiting(connection) == LE_QUEUE) {
		return FALSE;
	}
	packet->kind = kind;
	packet->length = (uint8)length;
	memcpy(packet->bytes, bytes, length);
	connection->end++;
	return TRUE;
}

std_bool le_connection_send(LeConnection *connection, const uint8 *acl, uint32 size)
{
	const uint32 handle = size >= 4U ? le_get16(acl) : 0U;
	const uint32 boundary = handle >> 12U;
	uint32 packets = 0;

	if (size < 5U || size - 4U > LE_PACKET_MAX || le_get16(acl + 2) != size - 4U || !connection->open ||
	    connection->ending || (handle & 0xfffU) != LE_HANDLE || boundary > 1U) {
		return FALSE;
	}
	for (uint32 i = 0; i < waiting(connection); i++) {
		packets += connection->queue[(uint8)(connection->first + i) % LE_QUEUE].kind != CONTROL;
	}
	return packets < LE_ACL_PACKETS && put(connection, boundary ? 1U : 2U, acl + 4, size - 4U);
}

std_bool le_connection_end(LeConnection *connection, const LePort *port, uint8 reason)
{
	if (!connection->open || connection->ending) {
		return FALSE;
	}
	/* What was not sent yet is given up. */
	connection->end = connection->next;
	if (!put(connection, CONTROL, (uint8[]){TERMINATE_IND, reason}, 2U)) {
		return FALSE;
	}
	connection->ending = TRUE;
	port->ops->wake(port->context);
	return TRUE;
}

std_bool le_connection_change(LeConnection *connection, const LeTiming *timing)
{
	uint8 update[12] = {CONNECTION_UPDATE_IND, 1};

	if (!connection->open || connection->role || connection->changing || connection->ending) {
		return FALSE;
	}
	connection->change = *timing;
	connection->instant = (uint16)(connection->event + CHANGE_AFTER);
	le_put16(update + 4, timing->interval);
	le_put16(update + 6, timing->latency);
	le_put16(update + 8, timing->timeout);
	le_put16(update + 10, connection->instant);
	connection->changing = put(connection, CONTROL, update, sizeof(update));
	return connection->changing;
}

static void send_version(LeConnection *connection)
{
	uint8 packet[6] = {VERSION_IND};

	memcpy(packet + 1, version, sizeof(version));
	connection->version.sent = put(connection, CONTROL, packet, sizeof(packet));
}

static uint8 feature_request(const LeConnection *connection)
{
	return connection->role ? PERIPHERAL_FEATURE_REQ : FEATURE_REQ;
}

void le_connection_ask(LeConnection *connection, const LePort *port, LeExchange *what)
{
	what->asked = TRUE;
	if (!what->known && !what->sent) {
		if (what == &connection->version) {
			send_version(connection);
		}
		else {
			what->sent = put(connection, CONTROL, (uint8[9]){feature_request(connection), LE_LOCAL_FEATURES}, 9U);
		}
	}
	port->ops->wake(port->context);
}

/* What the host asked for and is known now */
static void tell_answers(LeConnection *connection, const LePort *port)
{
	LeExchange *exchange = &connection->version;

	if (exchange->asked && exchange->known) {
		uint8 event[10] = {0x0c, 8, exchange->status, LE_HANDLE, 0};

		memcpy(event + 5, exchange->value, 5);
		exchange->asked = FALSE;
		le_event(port, event);
	}
	exchange = &connection->features;
	if (exchange->asked && exchange->known) {
		uint8 event[14] = {0x3e, 12, 4, exchange->status, LE_HANDLE, 0};

		memcpy(event + 6, exchange->value, 8);
		exchange->asked = FALSE;
		le_meta_event(port, event);
	}
}

static void refused(LeConnection *connection, uint8 opcode)
{
	LeExchange *exchange = opcode == VERSION_IND ? &connection->version : &connection->features;

	if ((opcode == feature_request(connection) || opcode == VERSION_IND) && exchange->sent && !exchange->known) {
		exchange->known = TRUE;
		exchange->status = UNSUPPORTED_REMOTE_FEATURE;
	}
}

static std_bool update(LeConnection *connection, const uint8 *data)
{
	const LeTiming timing = {le_get16(data + 4), le_get16(data + 6), le_get16(data + 8)};

	if (!connection->role || connection->changing || le_get16(data + 2) || !le_timing_is_valid(&timing)) {
		return FALSE;
	}
	connection->change = timing;
	connection->instant = le_get16(data + 10);
	if ((uint16)(connection->instant - connection->event) >= 0x7fffU) {
		connection->ended = INSTANT_PASSED;
	}
	else {
		connection->changing = TRUE;
	}
	return TRUE;
}

static void control(LeConnection *connection, const uint8 *data, uint32 length)
{
	switch (length << 8U | data[0]) {
	case 12U << 8U | CONNECTION_UPDATE_IND:
		if (update(connection, data)) {
			return;
		}
		break;
	case 2U << 8U | TERMINATE_IND:
		connection->ended = data[1] ? data[1] : 0x13U;
		return;
	case 2U << 8U | UNKNOWN_RSP:
		refused(connection, data[1]);
		return;
	case 2U << 8U | REJECT_IND:
		return;
	case 3U << 8U | REJECT_EXT_IND:
		refused(connection, data[1]);
		return;
	case 9U << 8U | FEATURE_REQ:
	case 9U << 8U | PERIPHERAL_FEATURE_REQ:
		if (data[0] != feature_request(connection)) {
			(void)put(connection, CONTROL, (uint8[9]){FEATURE_RSP, LE_LOCAL_FEATURES & data[1]}, 9U);
			return;
		}
		break;
	case 9U << 8U | FEATURE_RSP:
		if (connection->features.sent) {
			memcpy(connection->features.value, data + 1, 8);
			connection->features.known = TRUE;
		}
		return;
	case 6U << 8U | VERSION_IND:
		memcpy(connection->version.value, data + 1, 5);
		connection->version.known = TRUE;
		if (!connection->version.sent) {
			send_version(connection);
		}
		return;
	default:
		if (data[0] == UNKNOWN_RSP || data[0] == REJECT_IND || data[0] == REJECT_EXT_IND) {
			return;
		}
	}
	(void)put(connection, CONTROL, (uint8[]){UNKNOWN_RSP, data[0]}, 2U);
}

/* FALSE: there is no room for it now, and the peer sends it again. */
static std_bool take(LeConnection *connection, const LePort *port, const uint8 *frame)
{
	const uint8 kind = frame[11], length = frame[12];
	uint8 acl[4U + LE_PACKET_MAX] = {LE_HANDLE, (uint8)((kind == 1U ? 1U : 2U) << 4U), length};

	if (kind == CONTROL) {
		if (waiting(connection) == LE_QUEUE) {
			return FALSE;
		}
		control(connection, frame + FRAME_HEADER, length);
		tell_answers(connection, port);
		return TRUE;
	}
	memcpy(acl + 4, frame + FRAME_HEADER, length);
	return connection->ending || port->ops->to_host(port->context, 2U, acl, 4U + length, TRUE);
}

static void acknowledged(LeConnection *connection, const LePort *port, uint8 taken)
{
	uint8 packets = 0;
	std_bool end = FALSE;

	while (connection->first != taken) {
		const LePacket *packet = &connection->queue[connection->first % LE_QUEUE];

		packets += packet->kind != CONTROL;
		end |= packet->kind == CONTROL && packet->bytes[0] == TERMINATE_IND;
		connection->first++;
		connection->silent_events = 0U;
	}
	if (packets) {
		le_event(port, (uint8[]){0x13, 5, 1, LE_HANDLE, 0, packets, 0});
	}
	if (end) {
		close_with(connection, port, ENDED_HERE);
	}
}

std_bool le_connection_receive(LeConnection *connection, const LePort *port, uint64 start, const uint8 *frame, uint32 size)
{
	uint32 access;

	if (size < FRAME_HEADER || frame[6] > 1U || frame[11] > CONTROL || frame[12] > LE_PACKET_MAX ||
	    size != FRAME_HEADER + (uint32)frame[12] || (frame[11] == NO_PACKET) != (frame[12] == 0U)) {
		return FALSE;
	}
	access = le_get16(frame + 2) | (uint32)le_get16(frame + 4) << 16U;
	if (!connection->open || access != connection->access || frame[6] == connection->role) {
		return TRUE;
	}
	if ((uint8)(frame[9] - connection->first) > (uint8)(connection->next - connection->first)) {
		return FALSE;
	}
	connection->heard = TRUE;
	connection->heard_at = start;
	acknowledged(connection, port, frame[9]);
	if (connection->open && frame[11] != NO_PACKET && frame[10] == connection->expected &&
	    take(connection, port, frame)) {
		connection->expected++;
	}
	return TRUE;
}

static void send_frame(LeConnection *connection, const LePort *port)
{
	uint8 frame[FRAME_HEADER + LE_PACKET_MAX] = {LE_FRAME_VERSION, LE_FRAME_CONNECTION};
	uint32 length = 0;

	le_put16(frame + 2, (uint16)connection->access);
	le_put16(frame + 4, (uint16)(connection->access >> 16U));
	frame[6] = connection->role;
	le_put16(frame + 7, connection->event);
	frame[9] = connection->expected;
	if (connection->first != connection->next && connection->silent_events++ == REPEAT_AFTER) {
		connection->next = connection->first;
		connection->silent_events = 0U;
	}
	if (connection->next != connection->end) {
		const LePacket *packet = &connection->queue[connection->next % LE_QUEUE];

		length = packet->length;
		frame[10] = connection->next++;
		frame[11] = packet->kind;
		frame[12] = packet->length;
		memcpy(frame + FRAME_HEADER, packet->bytes, length);
	}
	/* 1 Mbit/s: preamble, access address, header, data, check sequence */
	(void)port->ops->send(port->context, frame, FRAME_HEADER + length, 8U * (1U + 4U + 2U + length + 3U));
}

static void change_timing(LeConnection *connection, const LePort *port)
{
	uint8 event[12] = {0x3e, 10, 3, 0, LE_HANDLE, 0};

	connection->changing = FALSE;
	connection->timing = connection->change;
	connection->base = connection->anchor;
	connection->base_event = connection->event;
	le_put16(event + 6, connection->timing.interval);
	le_put16(event + 8, connection->timing.latency);
	le_put16(event + 10, connection->timing.timeout);
	le_meta_event(port, event);
}

uint64 le_connection_tick(LeConnection *connection, const LePort *port, uint64 now)
{
	if (!connection->open) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	tell_answers(connection, port);
	if (now < connection->anchor) {
		return connection->anchor;
	}
	if (!connection->heard && connection->event >= FIRST_EVENTS) {
		close_with(connection, port, NOT_ESTABLISHED);
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (connection->heard && now > connection->heard_at &&
	    now - connection->heard_at >= le_clocks(port, connection->timing.timeout * 10000U)) {
		close_with(connection, port, connection->ending ? ENDED_HERE : TIMED_OUT);
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (connection->changing && connection->event == connection->instant) {
		change_timing(connection, port);
	}
	send_frame(connection, port);
	if (connection->ended) {
		/* The frame told the peer that its packet was taken. */
		close_with(connection, port, connection->ended);
		return ATHRILL_DEVICE_NO_EVENT;
	}
	connection->event++;
	anchor(connection, port);
	return connection->anchor;
}

static void le_queue_state(LeConnection *connection, const AthrillStateIo *io)
{
	uint8 first = ATHRILL_STATE_U8(io, connection, first, UINT8_MAX);

	ATHRILL_STATE_U8(io, connection, next, UINT8_MAX);
	uint8 end = ATHRILL_STATE_U8(io, connection, end, UINT8_MAX);

	for (; first != end; first++) {
		LePacket *packet = &connection->queue[first % LE_QUEUE];

		ATHRILL_STATE_U8(io, packet, kind, UINT8_MAX);
		uint32 length = ATHRILL_STATE_U8(io, packet, length, LE_PACKET_MAX);
		io->bytes(io->context, "bytes", packet->bytes, length);
	}
}

/* An answer that is known, or was asked for */
static void le_exchange_state(LeExchange *exchange, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, exchange, sent);
	ATHRILL_STATE_BOOL(io, exchange, asked);
	if (ATHRILL_STATE_BOOL(io, exchange, known)) {
		(void)ATHRILL_STATE_U8(io, exchange, status, UINT8_MAX);
		ATHRILL_STATE_BYTES(io, exchange, value);
	}
}

/* Nobody asks for the peer's address or the latency after the beginning. */
void le_connection_state(LeConnection *connection, const AthrillStateIo *io)
{
	if (!ATHRILL_STATE_BOOL(io, connection, open)) {
		return;
	}
	ATHRILL_STATE_U8(io, connection, role, UINT8_MAX);
	ATHRILL_STATE_U32(io, connection, access, UINT32_MAX);
	ATHRILL_STATE_U16(io, connection, timing.interval, UINT16_MAX);
	ATHRILL_STATE_U16(io, connection, timing.timeout, UINT16_MAX);
	ATHRILL_STATE_U64(io, connection, base);
	ATHRILL_STATE_U16(io, connection, base_event, UINT16_MAX);
	ATHRILL_STATE_U16(io, connection, event, UINT16_MAX);
	ATHRILL_STATE_U64(io, connection, anchor);
	if (ATHRILL_STATE_BOOL(io, connection, heard)) {
		ATHRILL_STATE_U64(io, connection, heard_at);
	}
	ATHRILL_STATE_U8(io, connection, silent_events, UINT8_MAX);
	ATHRILL_STATE_U8(io, connection, expected, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, connection, ending);
	ATHRILL_STATE_U8(io, connection, ended, UINT8_MAX);
	le_exchange_state(&connection->version, io);
	le_exchange_state(&connection->features, io);
	if (ATHRILL_STATE_BOOL(io, connection, changing)) {
		ATHRILL_STATE_U16(io, connection, instant, UINT16_MAX);
		ATHRILL_STATE_U16(io, connection, change.interval, UINT16_MAX);
		ATHRILL_STATE_U16(io, connection, change.latency, UINT16_MAX);
		ATHRILL_STATE_U16(io, connection, change.timeout, UINT16_MAX);
	}
	le_queue_state(connection, io);
}
