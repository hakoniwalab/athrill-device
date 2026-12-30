/* See wifi_ap.h. Frames and their fields from IEEE 802.11-2020, the LLC and SNAP header from RFC 1042.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "wifi_ap.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CABLE_KEY "DEVICE_CONFIG_WIFI_TCP_PORT"

enum {
	ASSOCIATE = 0x00, ASSOCIATED = 0x10, REASSOCIATE = 0x20, REASSOCIATED = 0x30, PROBE = 0x40, PROBED = 0x50,
	BEACON = 0x80, DISASSOCIATE = 0xa0, AUTHENTICATE = 0xb0, DEAUTHENTICATE = 0xc0, ACTION = 0xd0, DATA = 0x08,
	DATA_QOS = 0x88
};
enum { SSID = 0, RATES = 1, TIM = 5, RSN = 48, MORE_RATES = 50 };
enum { TO_DS = 1, FROM_DS = 2, PROTECTED = 0x40 };
enum { HEAD = 24, SNAP = 8, FIXED_BEACON = 12, ASSOCIATION_ID = 0xc001 };
enum { OK = 0, REFUSED = 1, OTHER_ALGORITHM = 13, WITHOUT_RSN = 40 };
enum { NOT_KNOWN = 6, NOT_JOINED = 7, LEAVING = 3 };
enum { TELL_LOST = 1, TELL_BEACON = 2, TELL_PASSWORD = 4, TELL_BLOCKS = 8, TELL_ENCRYPTED = 16, TELL_ADDRESS = 32,
	TELL_ALL = 63 };
enum { AIR_US = 200, BEACON_US = 102400, LOOK_US = 100, PATIENCE_US = 1000000 };

static const uint8 everybody[6] = {255, 255, 255, 255, 255, 255};
static const uint8 snap[6] = {0xaa, 0xaa, 3, 0, 0, 0};

static uint64 clocks(const WifiAp *ap, uint64 us)
{
	return athrill_clocks_of_counts_up(ap->rate, us, 1000000);
}

static void note(WifiAp *ap, uint32 what, const char *text)
{
	if (!(ap->noted & what)) {
		ap->noted |= what;
		fprintf(stderr, "%s: %s\n", ap->path, text);
	}
}

/* The next frame to the station, or NULL if too many are on their way. body bytes follow the header. */
static uint8 *begin(WifiAp *ap, uint8 type, uint8 flags, const uint8 *to, const uint8 *from, uint32 body)
{
	if (ap->count == WIFI_AP_QUEUE) {
		note(ap, TELL_LOST, "too many frames wait for the station, some are lost");
		return NULL;
	}
	if (!ap->count) {
		ap->arrival = ap->now + clocks(ap, AIR_US);
	}
	WifiFrame *frame = &ap->frames[ap->count++];
	uint8 *data = frame->data;

	frame->size = HEAD + body;
	memset(data, 0, frame->size);
	data[0] = type;
	data[1] = flags;
	memcpy(data + 4, to, 6);
	memcpy(data + 10, ap->ap.bssid, 6);
	memcpy(data + 16, from, 6);
	data[22] = (uint8)(ap->sequence << 4);
	data[23] = (uint8)(ap->sequence >> 4);
	ap->sequence = (ap->sequence + 1) & 0xfff;
	return data + HEAD;
}

static uint8 *answer(WifiAp *ap, uint8 type, uint32 body)
{
	return begin(ap, type, 0, ap->station, ap->ap.bssid, body);
}

/* The elements first to last but one */
static uint32 elements(const WifiAp *ap, uint8 *out, uint32 first, uint32 last, uint32 without)
{
	const uint8 *all = ap->ap.elements;
	uint32 size = 0;

	for (uint32 at = 0; at < ap->ap.element_size; at += 2U + all[at + 1]) {
		if (all[at] >= first && all[at] <= last && all[at] != without) {
			if (out) {
				memcpy(out + size, all + at, 2U + all[at + 1]);
			}
			size += 2U + all[at + 1];
		}
	}
	return size;
}

static void describe(WifiAp *ap, uint8 type, const uint8 *to)
{
	uint32 without = type == BEACON ? 256 : TIM;
	/* The TIM is only in a beacon */
	uint8 *body = begin(ap, type, 0, to, ap->ap.bssid, FIXED_BEACON + elements(ap, NULL, 0, 255, without));

	if (!body) {
		return;
	}
	uint64 us = athrill_clock_to_usec(ap->rate, ap->now);

	for (uint32 i = 0; i < 8; i++) {
		body[i] = (uint8)(us >> (8 * i));
	}
	body[8] = 100;		/* times 1024 us */
	body[10] = 1;		/* an access point, without encryption */
	(void)elements(ap, body + FIXED_BEACON, 0, 255, without);
}

static void send_away(WifiAp *ap, uint8 reason)
{
	uint8 *body = answer(ap, DEAUTHENTICATE, 2);

	if (body) {
		body[0] = reason;
	}
}

/* The first element of a type, or NULL */
static const uint8 *element(const uint8 *data, uint32 size, uint8 type)
{
	for (uint32 at = 0; at + 2 <= size && at + 2 + data[at + 1] <= size; at += 2U + data[at + 1]) {
		if (data[at] == type) {
			return data + at;
		}
	}
	return NULL;
}

/* A station that wants a password never says so: it only searches again and again */
static void want_password(WifiAp *ap)
{
	note(ap, TELL_PASSWORD, "a program looks for this network, but does not join. The network has no password: "
		"if the program's Wi-Fi settings have one, take it out");
}

static void hear_probe(WifiAp *ap, const uint8 *body, uint32 size)
{
	const uint8 *name = element(body, size, SSID);

	if (!name || !virtual_ap_matches(&ap->ap, name + 2, name[1])) {
		return;
	}
	describe(ap, PROBED, ap->station);
	if (name[1] && !ap->known) {
		if (!ap->asked) {
			ap->asked = ap->now;
		} else if (ap->now - ap->asked >= clocks(ap, PATIENCE_US)) {
			want_password(ap);
		}
	}
}

static void hear_authentication(WifiAp *ap, const uint8 *body, uint32 size)
{
	if (size < 6 || body[2] != 1 || body[3]) {
		return;
	}
	uint32 open = !body[0] && !body[1];
	uint8 *out = answer(ap, AUTHENTICATE, 6);

	ap->known = open;
	ap->joined = FALSE;
	ap->asked = 0;
	if (out) {
		memcpy(out, body, 2);
		out[2] = 2;
		out[4] = open ? OK : OTHER_ALGORITHM;
	}
}

static void hear_association(WifiAp *ap, uint8 type, const uint8 *body, uint32 size)
{
	uint32 fixed = type == ASSOCIATE ? 4 : 10;
	uint8 status = OK;

	if (!ap->known) {
		send_away(ap, NOT_KNOWN);
		return;
	}
	if (size < fixed) {
		return;
	}
	const uint8 *name = element(body + fixed, size - fixed, SSID);

	if (!name || !name[1] || !virtual_ap_matches(&ap->ap, name + 2, name[1])) {
		status = REFUSED;
	} else if (element(body + fixed, size - fixed, RSN)) {
		want_password(ap);
		status = WITHOUT_RSN;
	}
	uint32 rates = elements(ap, NULL, RATES, RATES, 0);
	uint8 *out = answer(ap, type + ASSOCIATED, 6 + rates + elements(ap, NULL, MORE_RATES, MORE_RATES, 0));

	ap->joined = status == OK;
	if (out) {
		out[0] = 1;
		out[2] = status;
		out[4] = ap->joined ? ASSOCIATION_ID & 0xff : 0;
		out[5] = ap->joined ? ASSOCIATION_ID >> 8 : 0;
		(void)elements(ap, out + 6, RATES, RATES, 0);
		(void)elements(ap, out + 6 + rates, MORE_RATES, MORE_RATES, 0);
	}
}

static void send_down(void *context, const uint8 *ethernet, uint32 size)
{
	WifiAp *ap = context;

	if (!ap->joined || (!(ethernet[0] & 1) && memcmp(ethernet, ap->station, 6))) {
		return;
	}
	if (!memcmp(ethernet + 6, ap->station, 6)) {
		note(ap, TELL_ADDRESS, "the network has a computer with the address of the station");
	}
	uint8 *body = begin(ap, DATA, FROM_DS, ethernet, ethernet + 6, SNAP + size - ETHERNET_FRAME_MIN);

	if (body) {
		memcpy(body, snap, 6);
		memcpy(body + 6, ethernet + 12, size - 12);
	}
}

static void hear_data(WifiAp *ap, const uint8 *frame, uint32 size)
{
	uint32 head = frame[0] == DATA_QOS ? HEAD + 2 : HEAD;
	uint8 ethernet[ETHERNET_FRAME_MAX];

	if (!ap->joined) {
		send_away(ap, NOT_JOINED);
		return;
	}
	if (frame[1] & PROTECTED) {
		note(ap, TELL_ENCRYPTED, "the station sends encrypted frames, which are lost: this network has no encryption");
		return;
	}
	if (frame[0] != DATA && frame[0] != DATA_QOS) {
		return;		/* without data: the station sleeps or wakes */
	}
	if ((frame[1] & (TO_DS | FROM_DS)) != TO_DS || size < head + SNAP || memcmp(frame + head, snap, 6) ||
	    size - head - SNAP > sizeof(ethernet) - ETHERNET_FRAME_MIN) {
		return;
	}
	memcpy(ethernet, frame + 16, 6);
	memcpy(ethernet + 6, frame + 10, 6);
	memcpy(ethernet + 12, frame + head + 6, size - head - 6);
	size = size - head - 6 + 12;
	if (ap->link) {
		ethernet_link_send(ap->link, ethernet, size);
	} else if (ap->has_host) {
		echo_host_hear(&ap->host, ethernet, size, ap->now);
	}
}

void wifi_ap_hear(WifiAp *ap, uint32 channel, const uint8 *frame, uint32 size, uint64 now)
{
	if (size < HEAD) {
		return;
	}
	if (frame[0] == BEACON || frame[0] == PROBED) {
		note(ap, TELL_BEACON, "the station wants to be an access point, but nobody can hear it");
		return;
	}
	if (!ap->present || channel != ap->ap.channel ||
	    (memcmp(frame + 4, ap->ap.bssid, 6) && (frame[0] != PROBE || memcmp(frame + 4, everybody, 6)))) {
		return;
	}
	if (memcmp(frame + 10, ap->station, 6)) {
		memcpy(ap->station, frame + 10, 6);
		ap->known = FALSE;
		ap->joined = FALSE;
		ap->asked = 0;
	}
	ap->now = now;
	const uint8 *body = frame + HEAD;
	uint32 length = size - HEAD;

	switch (frame[0]) {
	case PROBE:
		hear_probe(ap, body, length);
		break;
	case AUTHENTICATE:
		hear_authentication(ap, body, length);
		break;
	case ASSOCIATE:
	case REASSOCIATE:
		hear_association(ap, frame[0], body, length);
		break;
	case DISASSOCIATE:
	case DEAUTHENTICATE:
		ap->joined = FALSE;
		ap->known = ap->known && frame[0] == DISASSOCIATE;
		break;
	case ACTION:
		note(ap, TELL_BLOCKS, "the station asks for something of 802.11n or later, without an answer");
		break;
	default:
		if ((frame[0] & 0x0c) == DATA) {
			hear_data(ap, frame, size);
		}
		break;
	}
}

uint64 wifi_ap_due(const WifiAp *ap)
{
	if (!ap->present) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	uint64 due = ap->has_host && !ap->link ? echo_host_due(&ap->host) : ATHRILL_DEVICE_NO_EVENT;

	if (ap->beacon < due) {
		due = ap->beacon;
	}
	if (ap->count && ap->arrival < due) {
		due = ap->arrival;
	}
	if (ap->link && ap->look < due) {
		due = ap->look;
	}
	return due;
}

static void look_at_cable(WifiAp *ap)
{
	uint8 frame[ETHERNET_FRAME_MAX];
	uint32 size;

	/* Without a station all of them are lost. Else some room stays for answers. */
	while ((!ap->joined || ap->count < WIFI_AP_QUEUE / 2) && (size = ethernet_link_receive(ap->link, frame)) != 0) {
		send_down(ap, frame, size);
	}
}

const WifiFrame *wifi_ap_tick(WifiAp *ap, uint64 now)
{
	uint64 due = wifi_ap_due(ap);

	if (due > now) {
		return NULL;
	}
	ap->now = now;
	if (ap->count && ap->arrival == due) {
		ap->arrived = ap->frames[0];
		ap->count--;
		memmove(ap->frames, ap->frames + 1, ap->count * sizeof(WifiFrame));
		ap->arrival = ap->count ? now + clocks(ap, AIR_US) : 0;
		return &ap->arrived;
	}
	if (ap->beacon == due) {
		ap->beacon = now + clocks(ap, BEACON_US);
		describe(ap, BEACON, everybody);
	} else if (ap->link && ap->look == due) {
		ap->look = now + clocks(ap, LOOK_US);
		look_at_cable(ap);
	} else {
		echo_host_tick(&ap->host, now);
	}
	return NULL;
}

void wifi_ap_reset(WifiAp *ap, uint64 now)
{
	memset(ap->station, 0, sizeof(ap->station));
	ap->known = FALSE;
	ap->joined = FALSE;
	ap->asked = 0;
	ap->sequence = 0;
	ap->beacon = now + clocks(ap, BEACON_US);
	ap->look = ap->link ? now + clocks(ap, LOOK_US) : 0;
	ap->arrival = 0;
	ap->count = 0;
	echo_host_reset(&ap->host);
}

static sint32 plug_in(WifiAp *ap, const AthrillDeviceCreateArgs *args)
{
	const char *text;
	char *end;

	if (!args->target_ops->host_value || args->target_ops->host_value(args->target, CABLE_KEY, &text) != 0) {
		return 0;
	}
	unsigned long port = strtoul(text, &end, 10);

	if (*text < '0' || *text > '9' || *end || !port || port > 65535) {
		fprintf(stderr, "%s: %s is not a port\n", ap->path, CABLE_KEY);
		return -1;
	}
	if (!ap->present) {
		fprintf(stderr, "%s: %s needs an access point, athrill,ssid\n", ap->path, CABLE_KEY);
		return -1;
	}
	ap->link = ethernet_link_open((uint32)port);
	return ap->link ? 0 : -1;
}

sint32 wifi_ap_create(WifiAp *ap, const AthrillDeviceCreateArgs *args)
{
	const AthrillDeviceNode *node = args->node;
	const void *data;
	uint32 length;
	uint32 channel;

	ap->path = node->path;
	ap->rate.hz = args->target_ops->time_frequency_hz(args->target);
	ap->host.rate = ap->rate;
	ap->host.send = send_down;
	ap->host.context = ap;
	if (node->ops->get_property(node->context, "athrill,ssid", &data, &length) == 0) {
		const uint8 *name = data;

		if (length < 2 || length > 33 || name[length - 1] || memchr(name, 0, length - 1) ||
		    virtual_ap_init(&ap->ap, name, length - 1)) {
			fprintf(stderr, "%s: athrill,ssid has 1 to 32 characters\n", ap->path);
			return -1;
		}
		ap->present = TRUE;
	}
	if (node->ops->get_property(node->context, "athrill,channel", &data, &length) == 0) {
		if (!ap->present || length != 4 || node->ops->get_u32(node->context, "athrill,channel", 0, &channel) != 0 ||
		    !channel || channel > 13) {
			fprintf(stderr, "%s: athrill,channel is one number from 1 to 13, with athrill,ssid\n", ap->path);
			return -1;
		}
		virtual_ap_tune(&ap->ap, (uint8)channel);
	}
	ap->has_host = node->ops->get_property(node->context, "athrill,echo-host", &data, &length) == 0;
	if (ap->has_host && !ap->present) {
		fprintf(stderr, "%s: athrill,echo-host needs athrill,ssid\n", ap->path);
		return -1;
	}
	return plug_in(ap, args);
}

void wifi_ap_destroy(WifiAp *ap)
{
	ethernet_link_close(ap->link);
}

void wifi_ap_ask(const WifiAp *ap, const AthrillStateIo *io)
{
	if (ap->link) {
		io->outside(io->context, "Wi-Fi over TCP", CABLE_KEY);
	}
}

void wifi_ap_state(WifiAp *ap, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, ap, noted, TELL_ALL);
	if (!ap->present) {
		return;
	}
	ATHRILL_STATE_BYTES(io, ap, station);
	std_bool known = ATHRILL_STATE_BOOL(io, ap, known);

	if (ATHRILL_STATE_BOOL(io, ap, joined) && !known) {
		io->refuse(io->context, "a station that joined without authentication");
	}
	ATHRILL_STATE_U64(io, ap, asked);
	ATHRILL_STATE_U32(io, ap, sequence, 0xfff);
	ATHRILL_STATE_U64(io, ap, beacon);
	if (ap->link) {
		ATHRILL_STATE_U64(io, ap, look);
	}
	uint32 count = ATHRILL_STATE_U32(io, ap, count, WIFI_AP_QUEUE);

	if (count) {
		ATHRILL_STATE_U64(io, ap, arrival);
	}
	for (uint32 i = 0; i < count; i++) {
		uint32 size = ATHRILL_STATE_U32(io, ap, frames[i].size, WIFI_AP_FRAME_MAX);

		io->bytes(io->context, "frames[i].data", ap->frames[i].data, size);
	}
	if (ap->has_host && !ap->link) {
		echo_host_state(&ap->host, io);
	}
}

/* Who was at the other end of the cable is not there any more: the station has to join again. Without a cable all goes
 * on as if nothing had happened. */
void wifi_ap_loaded(WifiAp *ap)
{
	if (!ap->link || !ap->known) {
		return;
	}
	ap->known = FALSE;
	ap->joined = FALSE;
	ap->count = 0;
	ap->now = ap->look;
	send_away(ap, LEAVING);
}
