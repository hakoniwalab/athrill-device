/* The link layer of Bluetooth LE, without a connection so far. Clocks are of the machine.
 *
 * An advertising event is one frame for each channel. The frame carries the answer to a scan request too, as nobody can
 * ask and be answered within 150 us between two machines.
 * SPDX-License-Identifier: MIT
 */
#include "le_link.h"

#include <stdio.h>
#include <string.h>

enum {
	FRAME_VERSION = 1,
	FRAME_ADVERTISING = 1,
	/* version, kind, channel, type, address type, address, length of the data, length of the scan response */
	FRAME_HEADER = 13,

	ADV_IND = 0,
	ADV_SCAN_IND = 2,
	ADV_NONCONN_IND = 3,
	SCAN_RSP = 4,		/* in a report */

	FIRST_CHANNEL = 37,
	CHANNELS = 3,
	UNIT_USEC = 625,
	RSSI = -50
};

void le_link_reset(LeLink *link)
{
	const LePort port = link->port;
	uint8 address[6];

	memcpy(address, link->public_address, sizeof(address));
	memset(link, 0, sizeof(*link));
	link->port = port;
	memcpy(link->public_address, address, sizeof(address));
	link->event_mask[0] = 0x1fU;
	link->advertiser.interval = 0x800U;
	link->advertiser.channels = 7U;
	link->scanner.interval = 0x10U;
	link->scanner.window = 0x10U;
}

static uint64 clocks_of(const LeLink *link, uint64 usec)
{
	return athrill_clocks_of_counts_up(link->port.rate, usec, ATHRILL_USEC_PER_SECOND);
}

static LeAddress own_address(const LeLink *link, uint8 type)
{
	LeAddress address = {type, {0}};

	memcpy(address.value, type ? link->random_address : link->public_address, sizeof(address.value));
	return address;
}

/* 0 to 10 ms are added to each interval, so that two advertisers do not stay together (Vol 6 Part B, 4.4.2.2).
 * The numbers begin with the address: every run is the same, and two machines differ. */
static uint32 advertising_delay(LeAdvertiser *advertiser)
{
	uint32 x = advertiser->random;

	x ^= x << 13U;
	x ^= x >> 17U;
	x ^= x << 5U;
	advertiser->random = x;
	return x % 10001U;
}

void le_link_advertise(LeLink *link, std_bool enable)
{
	LeAdvertiser *advertiser = &link->advertiser;

	if (enable && !advertiser->enabled) {
		const LeAddress own = own_address(link, advertiser->own_type);

		advertiser->next = link->port.ops->now(link->port.context);
		advertiser->random = 2166136261U;
		for (uint32 i = 0; i < sizeof(own.value); i++) {
			advertiser->random = (advertiser->random ^ own.value[i]) * 16777619U;
		}
		advertiser->random |= 1U;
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
	uint8 frame[FRAME_HEADER + 2U * LE_DATA_MAX] = {FRAME_VERSION, FRAME_ADVERTISING, 0U, advertiser->type, own.type};

	memcpy(frame + 5, own.value, sizeof(own.value));
	frame[11] = (uint8)length;
	frame[12] = (uint8)response;
	memcpy(frame + FRAME_HEADER, advertiser->data.bytes, length);
	memcpy(frame + FRAME_HEADER + length, advertiser->response.bytes, response);
	for (uint32 i = 0; i < CHANNELS; i++) {
		if (advertiser->channels & (1U << i)) {
			frame[2] = (uint8)(FIRST_CHANNEL + i);
			link->port.ops->send(link->port.context, frame, FRAME_HEADER + length + response, usec);
		}
	}
}

uint64 le_link_tick(LeLink *link, uint64 now)
{
	LeAdvertiser *advertiser = &link->advertiser;

	if (!advertiser->enabled) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (now >= advertiser->next) {
		send_advertising(link);
		advertiser->next += clocks_of(link, (uint64)advertiser->interval * UNIT_USEC + advertising_delay(advertiser));
	}
	return advertiser->next;
}

void le_link_scan(LeLink *link, std_bool enable, std_bool filter)
{
	LeScanner *scanner = &link->scanner;

	if (enable && !scanner->enabled) {
		scanner->since = link->port.ops->now(link->port.context);
	}
	if (enable) {
		scanner->seen_count = 0U;
	}
	scanner->enabled = enable;
	scanner->filter = filter;
}

/* The scanner takes the channels in turn, one in each interval, and listens at the beginning of the interval. */
static std_bool hears(const LeLink *link, uint64 start, uint8 channel)
{
	const LeScanner *scanner = &link->scanner;
	const uint64 interval = clocks_of(link, (uint64)scanner->interval * UNIT_USEC);
	uint64 clocks;

	if (!scanner->enabled || start < scanner->since) {
		return FALSE;
	}
	clocks = start - scanner->since;
	return clocks % interval < clocks_of(link, (uint64)scanner->window * UNIT_USEC) &&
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
	if (!link->port.ops->event(link->port.context, out, 14U + length)) {
		link->lost_reports++;
	}
}

static std_bool advertising_is_valid(const uint8 *frame, uint32 size)
{
	return size >= FRAME_HEADER && frame[2] >= FIRST_CHANNEL && frame[2] < FIRST_CHANNEL + CHANNELS &&
		(frame[3] == ADV_IND || frame[3] == ADV_SCAN_IND || frame[3] == ADV_NONCONN_IND) && frame[4] <= 1U &&
		frame[11] <= LE_DATA_MAX && frame[12] <= LE_DATA_MAX && size == FRAME_HEADER + (uint32)frame[11] + frame[12];
}

void le_link_receive(LeLink *link, uint64 start, const uint8 *frame, uint32 size)
{
	LeAddress address;

	if (size < 2U || frame[0] != FRAME_VERSION || frame[1] != FRAME_ADVERTISING || !advertising_is_valid(frame, size)) {
		if (!link->bad_frames++) {
			fprintf(stderr, "WARNING: Bluetooth: a frame on the air that is not of this version\n");
		}
		return;
	}
	if (!hears(link, start, frame[2])) {
		return;
	}
	address.type = frame[4];
	memcpy(address.value, frame + 5, sizeof(address.value));
	report(link, &address, frame[3], frame + FRAME_HEADER, frame[11]);
	if (link->scanner.active && frame[3] != ADV_NONCONN_IND) {
		report(link, &address, SCAN_RSP, frame + FRAME_HEADER + frame[11], frame[12]);
	}
}
