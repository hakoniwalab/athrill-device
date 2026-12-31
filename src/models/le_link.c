/* The link layer of Bluetooth LE outside of a connection. Clocks are of the machine.
 *
 * An advertising event is one frame for each channel. The frame carries the answer to a scan request too, as nobody can
 * ask and be answered within 150 us between two machines. For the same reason a request to connect may come when the
 * advertiser has done other things. It is valid as long as the advertising goes on.
 * SPDX-License-Identifier: MIT
 */
#include "le_link.h"

#include <stdio.h>
#include <string.h>

enum {
	/* version, kind, channel, type, address type, address, length of the data, length of the scan response */
	FRAME_HEADER = 13,
	/* version, kind, channel, both addresses with their types, access address, offset, interval, latency, timeout */
	CONNECT_SIZE = 29,
	/* From the end of the request to the first event: 1.25 ms and the offset, in 1.25 ms. The peer hears of it up to
	 * 5 ms late (DB-47). */
	CONNECT_OFFSET = 4,

	ADV_IND = 0,
	ADV_SCAN_IND = 2,
	ADV_NONCONN_IND = 3,
	SCAN_RSP = 4,		/* in a report */

	FIRST_CHANNEL = 37,
	CHANNELS = 3,
	UNIT_USEC = 625,
	RSSI = -50
};

/* The numbers begin with the address: every run is the same, and two machines differ. */
static uint32 seed(const uint8 address[6])
{
	uint32 value = 2166136261U;

	for (uint32 i = 0; i < 6U; i++) {
		value = (value ^ address[i]) * 16777619U;
	}
	return value | 1U;
}

uint32 le_random(uint32 *state)
{
	uint32 x = *state;

	x ^= x << 13U;
	x ^= x >> 17U;
	x ^= x << 5U;
	*state = x;
	return x;
}

void le_link_reset(LeLink *link)
{
	LePort port = link->port;
	uint8 address[6];

	memcpy(address, link->public_address, sizeof(address));
	memset(link, 0, sizeof(*link));
	port.event_mask = link->event_mask;
	link->port = port;
	memcpy(link->public_address, address, sizeof(address));
	link->rand_state = seed(address);
	link->event_mask[0] = 0x1fU;
	link->advertiser.interval = 0x800U;
	link->advertiser.channels = 7U;
	link->scanner.listening.interval = 0x10U;
	link->scanner.listening.window = 0x10U;
}

static LeAddress own_address(const LeLink *link, uint8 type)
{
	LeAddress address = {type, {0}};

	memcpy(address.value, type ? link->random_address : link->public_address, sizeof(address.value));
	return address;
}

void le_link_advertise(LeLink *link, std_bool enable)
{
	LeAdvertiser *advertiser = &link->advertiser;

	if (enable && !advertiser->enabled) {
		const LeAddress own = own_address(link, advertiser->own_type);

		advertiser->next = link->port.ops->now(link->port.context);
		advertiser->random = seed(own.value);
	}
	advertiser->enabled = enable;
	link->port.ops->wake(link->port.context);
}

static void send_advertising(LeLink *link)
{
	const LeAdvertiser *advertiser = &link->advertiser;
	const LeAddress own = own_address(link, advertiser->own_type);
	const uint32 length = advertiser->data.length;
	const uint32 response = advertiser->type == ADV_NONCONN_IND ? 0U : advertiser->response.length;
	/* 1 Mbit/s: preamble, access address, header, address, data, check sequence */
	const uint32 usec = 8U * (1U + 4U + 2U + 6U + length + 3U);
	uint8 frame[FRAME_HEADER + 2U * LE_DATA_MAX] = {LE_FRAME_VERSION, LE_FRAME_ADVERTISING, 0U, advertiser->type, own.type};

	memcpy(frame + 5, own.value, sizeof(own.value));
	frame[11] = (uint8)length;
	frame[12] = (uint8)response;
	memcpy(frame + FRAME_HEADER, advertiser->data.bytes, length);
	memcpy(frame + FRAME_HEADER + length, advertiser->response.bytes, response);
	for (uint32 i = 0; i < CHANNELS; i++) {
		if (advertiser->channels & (1U << i)) {
			frame[2] = (uint8)(FIRST_CHANNEL + i);
			(void)link->port.ops->send(link->port.context, frame, FRAME_HEADER + length + response, usec);
		}
	}
}

static uint64 advertising_tick(LeLink *link, uint64 now)
{
	LeAdvertiser *advertiser = &link->advertiser;

	if (!advertiser->enabled) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (now >= advertiser->next) {
		send_advertising(link);
		/* 0 to 10 ms more, so that two advertisers do not stay together (Vol 6 Part B, 4.4.2.2) */
		const uint32 delay = le_random(&advertiser->random) % 10001U;

		advertiser->next += le_clocks(&link->port, (uint64)advertiser->interval * UNIT_USEC + delay);
	}
	return advertiser->next;
}

/* An attempt to connect that ended without a connection: LE Connection Complete with the reason */
static void not_connected(LeLink *link, uint8 reason)
{
	uint8 event[21] = {0x3e, 19, 1, reason};

	le_meta_event(&link->port, event);
}

uint64 le_link_tick(LeLink *link, uint64 now)
{
	uint64 next, other;

	if (link->initiator.cancelled) {
		link->initiator.cancelled = FALSE;
		not_connected(link, 0x02U);
	}
	next = advertising_tick(link, now);
	other = le_connection_tick(&link->connection, &link->port, now);
	return next < other ? next : other;
}

void le_link_scan(LeLink *link, std_bool enable, std_bool filter)
{
	LeScanner *scanner = &link->scanner;

	if (enable && !scanner->enabled) {
		scanner->listening.since = link->port.ops->now(link->port.context);
	}
	if (enable) {
		scanner->seen_count = 0U;
	}
	scanner->enabled = enable;
	scanner->filter = filter;
}

void le_link_connect(LeLink *link)
{
	link->initiator.enabled = TRUE;
	link->initiator.listening.since = link->port.ops->now(link->port.context);
}

std_bool le_link_cancel(LeLink *link)
{
	if (!link->initiator.enabled) {
		return FALSE;
	}
	link->initiator.enabled = FALSE;
	link->initiator.cancelled = TRUE;
	link->port.ops->wake(link->port.context);
	return TRUE;
}

static std_bool hears(const LeLink *link, const LeListening *listening, uint64 start, uint8 channel)
{
	const uint64 interval = le_clocks(&link->port, (uint64)listening->interval * UNIT_USEC);
	uint64 clocks;

	if (start < listening->since) {
		return FALSE;
	}
	clocks = start - listening->since;
	return clocks % interval < le_clocks(&link->port, (uint64)listening->window * UNIT_USEC) &&
		(clocks / interval) % CHANNELS == (uint64)channel - FIRST_CHANNEL;
}

/* Remembers the report. FALSE: it was told before, since the scan began. The oldest one is forgotten first. */
static std_bool is_new(LeScanner *scanner, const LeAddress *address, uint8 event)
{
	const uint32 kept = scanner->seen_count < LE_SEEN_MAX ? scanner->seen_count : LE_SEEN_MAX;
	LeSeen *seen;

	for (uint32 i = 0; i < kept; i++) {
		seen = &scanner->seen[i];
		if (seen->event == event && seen->address.type == address->type &&
		    !memcmp(seen->address.value, address->value, sizeof(address->value))) {
			return FALSE;
		}
	}
	seen = &scanner->seen[scanner->seen_count % LE_SEEN_MAX];
	seen->address = *address;
	seen->event = event;
	scanner->seen_count++;
	return TRUE;
}

static void report(LeLink *link, const LeAddress *address, uint8 event, const uint8 *data, uint8 length)
{
	uint8 out[2U + 12U + LE_DATA_MAX] = {0x3eU, (uint8)(12U + length), 2U, 1U, event, address->type};

	if (!(link->event_mask[0] & 2U) || (link->scanner.filter && !is_new(&link->scanner, address, event))) {
		return;
	}
	memcpy(out + 6, address->value, sizeof(address->value));
	out[12] = length;
	memcpy(out + 13, data, length);
	out[13U + length] = (uint8)RSSI;
	if (!link->port.ops->to_host(link->port.context, 4U, out, 14U + length, TRUE)) {
		link->lost_reports++;
	}
}

static std_bool advertising_is_valid(const uint8 *frame, uint32 size)
{
	return size >= FRAME_HEADER && frame[2] >= FIRST_CHANNEL && frame[2] < FIRST_CHANNEL + CHANNELS &&
		(frame[3] == ADV_IND || frame[3] == ADV_SCAN_IND || frame[3] == ADV_NONCONN_IND) && frame[4] <= 1U &&
		frame[11] <= LE_DATA_MAX && frame[12] <= LE_DATA_MAX && size == FRAME_HEADER + (uint32)frame[11] + frame[12];
}

/* The first event of the connection, for both sides from the end of the request */
static uint64 first_anchor(const LeLink *link, uint64 end, uint32 offset)
{
	return end + le_clocks(&link->port, (1U + offset) * 1250U);
}

/* Asks the advertiser for a connection. It does not answer: the connection begins, and may turn out to be none. */
static void request_connection(LeLink *link, uint8 channel)
{
	LeInitiator *initiator = &link->initiator;
	const LeAddress own = own_address(link, initiator->own_type);
	const LeTiming *timing = &initiator->timing;
	uint8 frame[CONNECT_SIZE] = {LE_FRAME_VERSION, LE_FRAME_CONNECT, channel, own.type};
	uint32 access = 2166136261U + initiator->connections++;
	uint64 end;

	memcpy(frame + 4, own.value, 6);
	frame[10] = initiator->peer.type;
	memcpy(frame + 11, initiator->peer.value, 6);
	for (uint32 i = 3; i < 17U; i++) {
		access = (access ^ frame[i]) * 16777619U;
	}
	le_put16(frame + 17, (uint16)access);
	le_put16(frame + 19, (uint16)(access >> 16U));
	le_put16(frame + 21, CONNECT_OFFSET);
	le_put16(frame + 23, timing->interval);
	le_put16(frame + 25, timing->latency);
	le_put16(frame + 27, timing->timeout);
	/* 1 Mbit/s: preamble, access address, header, 34 bytes, check sequence */
	end = link->port.ops->send(link->port.context, frame, sizeof(frame), 8U * (1U + 4U + 2U + 34U + 3U));
	initiator->enabled = FALSE;
	le_connection_open(&link->connection, &link->port, 0U, &initiator->peer, access, timing,
		first_anchor(link, end, CONNECT_OFFSET));
}

static std_bool same_address(const LeAddress *address, uint8 type, const uint8 *value)
{
	return address->type == type && !memcmp(address->value, value, sizeof(address->value));
}

static std_bool receive_request(LeLink *link, uint64 start, const uint8 *frame, uint32 size)
{
	LeAdvertiser *advertiser = &link->advertiser;
	const LeAddress own = own_address(link, advertiser->own_type);
	LeTiming timing;
	LeAddress peer;

	if (size != CONNECT_SIZE || frame[3] > 1U || frame[10] > 1U) {
		return FALSE;
	}
	timing = (LeTiming){le_get16(frame + 23), le_get16(frame + 25), le_get16(frame + 27)};
	if (!le_timing_is_valid(&timing) || le_get16(frame + 21) > timing.interval) {
		return FALSE;
	}
	/* hci_le.c does not let it advertise so with a connection. */
	if (!advertiser->enabled || advertiser->type != ADV_IND || !same_address(&own, frame[10], frame + 11)) {
		return TRUE;
	}
	advertiser->enabled = FALSE;
	peer.type = frame[3];
	memcpy(peer.value, frame + 4, sizeof(peer.value));
	le_connection_open(&link->connection, &link->port, 1U, &peer, le_get16(frame + 17) | (uint32)le_get16(frame + 19) << 16U,
		&timing, first_anchor(link, start + le_clocks(&link->port, 8U * 44U), le_get16(frame + 21)));
	return TRUE;
}

static std_bool receive_advertising(LeLink *link, uint64 start, const uint8 *frame, uint32 size)
{
	const LeInitiator *initiator = &link->initiator;
	LeAddress address;

	if (!advertising_is_valid(frame, size)) {
		return FALSE;
	}
	address.type = frame[4];
	memcpy(address.value, frame + 5, sizeof(address.value));
	if (link->scanner.enabled && hears(link, &link->scanner.listening, start, frame[2])) {
		report(link, &address, frame[3], frame + FRAME_HEADER, frame[11]);
		if (link->scanner.active && frame[3] != ADV_NONCONN_IND) {
			report(link, &address, SCAN_RSP, frame + FRAME_HEADER + frame[11], frame[12]);
		}
	}
	if (initiator->enabled && frame[3] == ADV_IND && same_address(&initiator->peer, frame[4], frame + 5) &&
	    hears(link, &initiator->listening, start, frame[2])) {
		request_connection(link, frame[2]);
	}
	return TRUE;
}

void le_link_receive(LeLink *link, uint64 start, const uint8 *frame, uint32 size)
{
	std_bool valid = FALSE;

	if (size >= 2U && frame[0] == LE_FRAME_VERSION) {
		switch (frame[1]) {
		case LE_FRAME_ADVERTISING:
			valid = receive_advertising(link, start, frame, size);
			break;
		case LE_FRAME_CONNECT:
			valid = receive_request(link, start, frame, size);
			break;
		case LE_FRAME_CONNECTION:
			valid = le_connection_receive(&link->connection, &link->port, start, frame, size);
			break;
		default:
			break;
		}
	}
	if (!valid && !link->bad_frames++) {
		fprintf(stderr, "WARNING: Bluetooth: a frame on the air that is not of this version\n");
	}
}

static void le_advertiser_state(LeLink *link, const AthrillStateIo *io)
{
	ATHRILL_STATE_U16(io, link, advertiser.interval, UINT16_MAX);
	ATHRILL_STATE_U8(io, link, advertiser.type, UINT8_MAX);
	ATHRILL_STATE_U8(io, link, advertiser.own_type, UINT8_MAX);
	ATHRILL_STATE_U8(io, link, advertiser.channels, UINT8_MAX);
	uint32 length = ATHRILL_STATE_U8(io, link, advertiser.data.length, LE_DATA_MAX);
	io->bytes(io->context, "advertiser.data.bytes", link->advertiser.data.bytes, length);
	uint32 response = ATHRILL_STATE_U8(io, link, advertiser.response.length, LE_DATA_MAX);
	io->bytes(io->context, "advertiser.response.bytes", link->advertiser.response.bytes, response);
	if (ATHRILL_STATE_BOOL(io, link, advertiser.enabled)) {
		ATHRILL_STATE_U64(io, link, advertiser.next);
		ATHRILL_STATE_U32(io, link, advertiser.random, UINT32_MAX);
	}
}

static void le_scanner_state(LeLink *link, const AthrillStateIo *io)
{
	LeScanner *scanner = &link->scanner;

	if (!ATHRILL_STATE_U16(io, link, scanner.listening.interval, UINT16_MAX)) {
		io->refuse(io->context, "a Bluetooth scan without an interval");
	}
	ATHRILL_STATE_U16(io, link, scanner.listening.window, UINT16_MAX);
	ATHRILL_STATE_U8(io, link, scanner.active, UINT8_MAX);
	ATHRILL_STATE_U8(io, link, scanner.own_type, UINT8_MAX);
	if (!ATHRILL_STATE_BOOL(io, link, scanner.enabled)) {
		return;
	}
	ATHRILL_STATE_U64(io, link, scanner.listening.since);
	if (!ATHRILL_STATE_BOOL(io, link, scanner.filter)) {
		return;
	}
	uint32 count = ATHRILL_STATE_U32(io, link, scanner.seen_count, UINT32_MAX);
	for (uint32 i = 0; i < count && i < LE_SEEN_MAX; i++) {
		LeSeen *seen = &scanner->seen[i];

		ATHRILL_STATE_U8(io, seen, event, UINT8_MAX);
		ATHRILL_STATE_U8(io, seen, address.type, UINT8_MAX);
		ATHRILL_STATE_BYTES(io, seen, address.value);
	}
}

static void le_initiator_state(LeLink *link, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, link, initiator.connections, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, link, initiator.cancelled);
	if (!ATHRILL_STATE_BOOL(io, link, initiator.enabled)) {
		return;
	}
	if (!ATHRILL_STATE_U16(io, link, initiator.listening.interval, UINT16_MAX)) {
		io->refuse(io->context, "a search for a Bluetooth device without an interval");
	}
	ATHRILL_STATE_U16(io, link, initiator.listening.window, UINT16_MAX);
	ATHRILL_STATE_U64(io, link, initiator.listening.since);
	ATHRILL_STATE_U8(io, link, initiator.own_type, UINT8_MAX);
	ATHRILL_STATE_U8(io, link, initiator.peer.type, UINT8_MAX);
	ATHRILL_STATE_BYTES(io, link, initiator.peer.value);
	ATHRILL_STATE_U16(io, link, initiator.timing.interval, UINT16_MAX);
	ATHRILL_STATE_U16(io, link, initiator.timing.latency, UINT16_MAX);
	ATHRILL_STATE_U16(io, link, initiator.timing.timeout, UINT16_MAX);
}

/* Without the counters that only tell a person about frames that were lost */
void le_link_state(LeLink *link, const AthrillStateIo *io)
{
	ATHRILL_STATE_BYTES(io, link, random_address);
	ATHRILL_STATE_U32(io, link, rand_state, UINT32_MAX);
	ATHRILL_STATE_BYTES(io, link, event_mask);
	le_advertiser_state(link, io);
	le_scanner_state(link, io);
	le_initiator_state(link, io);
	le_connection_state(&link->connection, io);
}
