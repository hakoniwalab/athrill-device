/* The host at 192.168.77.1: gives the address 192.168.77.2 by DHCP, and returns what it gets by ping and on port 7 of
 * UDP and TCP. All in the virtual time, so that each run is the same. docs/design/state/echo-host.md.
 * From RFC 791, 768, 792, 826, 862, 2131 and 9293.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "echo_host.h"

#include <string.h>

enum { ETHERNET = 14, IP = 20, TCP = 20, UDP = 8, DHCP = 236 };
enum { PROTOCOL_ICMP = 1, PROTOCOL_TCP = 6, PROTOCOL_UDP = 17 };
enum { PORT_ECHO = 7, PORT_DHCP_SERVER = 67, PORT_DHCP_CLIENT = 68 };
enum { FIN = 1, SYN = 2, RST = 4, PSH = 8, ACK = 16 };
enum { SEGMENT = 1460, SEGMENT_DEFAULT = 536, TRIES = 7, DHCP_ANSWER = 300 };
enum { DISCOVER = 1, OFFER = 2, REQUEST = 3, YES = 5, NO = 6 };

static const uint8 own_mac[6] = {0x02, 0, 0, 0, 0, 0xbb};
static const uint8 everybody[6] = {255, 255, 255, 255, 255, 255};
static const uint8 own_ip[4] = {192, 168, 77, 1};
static const uint8 guest_ip[4] = {192, 168, 77, 2};
static const uint8 net_mask[4] = {255, 255, 255, 0};

static uint32 get16(const uint8 *data)
{
	return ((uint32)data[0] << 8) | data[1];
}

static uint32 get32(const uint8 *data)
{
	return (get16(data) << 16) | get16(data + 2);
}

static void put16(uint8 *data, uint32 value)
{
	data[0] = (uint8)(value >> 8);
	data[1] = (uint8)value;
}

static void put32(uint8 *data, uint32 value)
{
	put16(data, value >> 16);
	put16(data + 2, value);
}

static uint32 sum(const uint8 *data, uint32 size, uint32 start)
{
	for (uint32 i = 0; i < size; i++) {
		start += i % 2 ? data[i] : (uint32)data[i] << 8;
	}
	return start;
}

static uint32 checksum(uint32 total)
{
	while (total >> 16) {
		total = (total & 0xffff) + (total >> 16);
	}
	return total ^ 0xffff;
}

/* What TCP and UDP add to their sum from the IP header */
static uint32 pseudo_sum(const uint8 *ip, uint32 size)
{
	return sum(ip + 12, 8, ip[9] + size);
}

/* The size bytes behind the IP header are written, with 0 as their checksum */
static void send_ip(EchoHost *host, uint8 *frame, uint32 protocol, uint32 size, const uint8 *mac, const uint8 *address)
{
	uint8 *ip = frame + ETHERNET;

	memcpy(frame, mac, 6);
	memcpy(frame + 6, own_mac, 6);
	put16(frame + 12, 0x800);
	memset(ip, 0, IP);
	ip[0] = 0x45;
	put16(ip + 2, IP + size);
	put16(ip + 4, host->packets);
	host->packets = (host->packets + 1) & 0xffff;
	ip[8] = 64;
	ip[9] = (uint8)protocol;
	memcpy(ip + 12, own_ip, 4);
	memcpy(ip + 16, address, 4);
	put16(ip + 10, checksum(sum(ip, IP, 0)));

	uint8 *data = ip + IP;

	if (protocol == PROTOCOL_ICMP) {
		put16(data + 2, checksum(sum(data, size, 0)));
	} else {
		uint32 total = checksum(sum(data, size, pseudo_sum(ip, size)));

		put16(data + (protocol == PROTOCOL_TCP ? 16 : 6), protocol == PROTOCOL_UDP && !total ? 0xffff : total);
	}
	host->send(host->context, frame, ETHERNET + IP + size);
}

static void send_udp(EchoHost *host, uint8 *frame, uint32 from, uint32 to, uint32 size, const uint8 *mac,
	const uint8 *address)
{
	uint8 *udp = frame + ETHERNET + IP;

	put16(udp, from);
	put16(udp + 2, to);
	put16(udp + 4, UDP + size);
	put16(udp + 6, 0);
	send_ip(host, frame, PROTOCOL_UDP, UDP + size, mac, address);
}

static void hear_arp(EchoHost *host, const uint8 *frame, uint32 size)
{
	static const uint8 request[8] = {0, 1, 8, 0, 6, 4, 0, 1};
	const uint8 *arp = frame + ETHERNET;
	uint8 answer[60] = {0};

	if (size < ETHERNET + 28 || memcmp(arp, request, 8) || memcmp(arp + 24, own_ip, 4)) {
		return;
	}
	memcpy(answer, arp + 8, 6);
	memcpy(answer + 6, own_mac, 6);
	put16(answer + 12, 0x806);
	memcpy(answer + 14, request, 8);
	answer[21] = 2;
	memcpy(answer + 22, own_mac, 6);
	memcpy(answer + 28, own_ip, 4);
	memcpy(answer + 32, arp + 8, 10);
	host->send(host->context, answer, sizeof(answer));
}

static uint8 *option(uint8 *at, uint8 type, const uint8 *data, uint8 size)
{
	at[0] = type;
	at[1] = size;
	memcpy(at + 2, data, size);
	return at + 2 + size;
}

static void hear_dhcp(EchoHost *host, const uint8 *message, uint32 size)
{
	static const uint8 cookie[4] = {99, 130, 83, 99};
	static const uint8 lease[4] = {0, 1, 0x51, 0x80};
	uint8 frame[ETHERNET + IP + UDP + DHCP_ANSWER] = {0};
	uint8 *answer = frame + ETHERNET + IP + UDP;
	uint8 wanted[4];
	uint8 kind = 0;

	if (size < DHCP + 4 || message[0] != 1 || memcmp(message + DHCP, cookie, 4)) {
		return;
	}
	memcpy(wanted, message + 12, 4);
	for (uint32 at = DHCP + 4; at < size && message[at] != 255;) {
		if (!message[at]) {
			at++;
			continue;
		}
		if (at + 2 > size || at + 2 + message[at + 1] > size) {
			return;
		}
		const uint8 *data = message + at + 2;
		uint8 length = message[at + 1];

		if (message[at] == 53 && length == 1) {
			kind = data[0];
		} else if (message[at] == 50 && length == 4) {
			memcpy(wanted, data, 4);
		} else if (message[at] == 54 && (length != 4 || memcmp(data, own_ip, 4))) {
			return;		/* it asks another server */
		}
		at += 2 + length;
	}
	if (kind == DISCOVER) {
		kind = OFFER;
	} else if (kind == REQUEST) {
		kind = memcmp(wanted, guest_ip, 4) ? NO : YES;
	} else {
		return;
	}
	answer[0] = 2;
	memcpy(answer + 1, message + 1, 2);
	memcpy(answer + 4, message + 4, 4);
	memcpy(answer + 10, message + 10, 2);
	if (kind != NO) {
		memcpy(answer + 16, guest_ip, 4);
	}
	memcpy(answer + 20, own_ip, 4);
	memcpy(answer + 28, message + 28, 16);
	memcpy(answer + DHCP, cookie, 4);

	uint8 *at = option(answer + DHCP + 4, 53, &kind, 1);

	at = option(at, 54, own_ip, 4);
	if (kind != NO) {
		at = option(at, 51, lease, 4);
		at = option(at, 1, net_mask, 4);
		at = option(at, 3, own_ip, 4);
	}
	*at = 255;
	send_udp(host, frame, PORT_DHCP_SERVER, PORT_DHCP_CLIENT, DHCP_ANSWER, everybody, everybody);
}

static void hear_udp(EchoHost *host, const uint8 *ip, const uint8 *udp, uint32 size)
{
	uint8 frame[ECHO_HOST_FRAME_MAX];

	if (size < UDP || get16(udp + 4) != size) {
		return;
	}
	if (get16(udp + 6) && checksum(sum(udp, size, pseudo_sum(ip, size)))) {
		return;
	}
	uint32 port = get16(udp + 2);

	if (port == PORT_DHCP_SERVER) {
		hear_dhcp(host, udp + UDP, size - UDP);
	} else if (port == PORT_ECHO && !memcmp(ip + 16, own_ip, 4)) {
		memcpy(frame + ETHERNET + IP + UDP, udp + UDP, size - UDP);
		send_udp(host, frame, PORT_ECHO, get16(udp), size - UDP, host->guest, ip + 12);
	}
}

static void hear_ping(EchoHost *host, const uint8 *ip, const uint8 *icmp, uint32 size)
{
	uint8 frame[ECHO_HOST_FRAME_MAX];
	uint8 *answer = frame + ETHERNET + IP;

	if (size < 8 || icmp[0] != 8 || icmp[1] || checksum(sum(icmp, size, 0))) {
		return;
	}
	memcpy(answer, icmp, size);
	answer[0] = 0;
	put16(answer + 2, 0);
	send_ip(host, frame, PROTOCOL_ICMP, size, host->guest, ip + 12);
}

static uint32 room(const EchoConnection *c)
{
	return ECHO_HOST_ROOM - c->count;
}

static void send_segment(EchoHost *host, const EchoConnection *c, uint32 at, uint32 size, uint32 flags)
{
	uint8 frame[ECHO_HOST_FRAME_MAX];
	uint8 *tcp = frame + ETHERNET + IP;
	uint32 head = TCP;

	memset(tcp, 0, TCP);
	put16(tcp, PORT_ECHO);
	put16(tcp + 2, c->port);
	put32(tcp + 4, c->una + at);
	put32(tcp + 8, c->next);
	tcp[13] = (uint8)flags;
	put16(tcp + 14, room(c));
	if (flags & SYN) {
		put32(tcp + TCP, 0x02040000 | SEGMENT);
		head += 4;
	}
	tcp[12] = (uint8)(head << 2);
	memcpy(tcp + head, c->data + at, size);
	send_ip(host, frame, PROTOCOL_TCP, head + size, host->guest, guest_ip);
}

/* What is not a part of a connection */
static void refuse(EchoHost *host, const uint8 *ip, const uint8 *tcp, uint32 length)
{
	uint8 frame[ECHO_HOST_FRAME_MAX];
	uint8 *answer = frame + ETHERNET + IP;
	uint32 flags = tcp[13];

	if (flags & RST) {
		return;
	}
	memset(answer, 0, TCP);
	memcpy(answer, tcp + 2, 2);
	memcpy(answer + 2, tcp, 2);
	if (flags & ACK) {
		memcpy(answer + 4, tcp + 8, 4);
		answer[13] = RST;
	} else {
		put32(answer + 8, get32(tcp + 4) + length + ((flags & SYN) != 0) + ((flags & FIN) != 0));
		answer[13] = RST | ACK;
	}
	answer[12] = TCP << 2;
	send_ip(host, frame, PROTOCOL_TCP, TCP, host->guest, ip + 12);
}

/* All that may go now. TRUE: there was something */
static std_bool push(EchoHost *host, EchoConnection *c)
{
	std_bool any = FALSE;

	while (c->sent < c->count && c->sent < c->window) {
		uint32 size = c->count - c->sent;

		if (size > c->window - c->sent) {
			size = c->window - c->sent;
		}
		if (size > c->mss) {
			size = c->mss;
		}
		send_segment(host, c, c->sent, size, ACK | PSH);
		c->sent += size;
		any = TRUE;
	}
	if (c->ending && !c->fin && c->sent == c->count) {
		send_segment(host, c, c->sent, 0, ACK | FIN);
		c->fin = TRUE;
		any = TRUE;
	}
	return any;
}

static std_bool waits(const EchoConnection *c)
{
	return c->syn || c->sent || c->fin;
}

static uint64 later(const EchoHost *host, uint64 now, uint32 tries)
{
	return now + (host->rate.hz << tries);
}

static uint32 segment_size(const uint8 *tcp, uint32 head)
{
	for (uint32 at = TCP; at + 1 < head && tcp[at];) {
		if (tcp[at] == 1) {
			at++;
			continue;
		}
		if (tcp[at] == 2 && tcp[at + 1] == 4 && at + 4 <= head) {
			uint32 size = get16(tcp + at + 2);

			return !size || size > SEGMENT ? SEGMENT : size;
		}
		at += tcp[at + 1] < 2 ? 2 : tcp[at + 1];
	}
	return SEGMENT_DEFAULT;
}

static void open_connection(EchoHost *host, const uint8 *tcp, uint32 head, EchoConnection *c, uint64 now)
{
	*c = (EchoConnection){
		.used = TRUE, .syn = TRUE, .port = get16(tcp), .una = get16(tcp) << 16,
		.next = get32(tcp + 4) + 1, .window = get16(tcp + 14), .mss = segment_size(tcp, head),
		.due = later(host, now, 0)
	};
	send_segment(host, c, 0, 0, SYN | ACK);
}

/* FALSE: the connection is over */
static std_bool acknowledge(EchoConnection *c, uint32 number)
{
	uint32 first = c->syn ? 1 : 0;
	uint32 done = number - c->una;

	if (!done || done > first + c->sent + (c->fin ? 1 : 0)) {
		return TRUE;
	}
	c->syn = FALSE;
	c->una += first;
	done -= first;
	if (c->fin && done > c->sent) {
		return FALSE;
	}
	memmove(c->data, c->data + done, c->count - done);
	c->count -= done;
	c->sent -= done;
	c->una += done;
	c->tries = 0;
	return TRUE;
}

static void hear_segment(EchoHost *host, EchoConnection *c, const uint8 *tcp, const uint8 *data, uint32 length, uint64 now)
{
	uint32 flags = tcp[13];
	uint32 number = get32(tcp + 4);
	uint32 before = room(c);
	uint32 una = c->una;
	std_bool asked = length || (flags & (FIN | SYN));	/* it wants an answer */

	if (flags & RST) {
		c->used = FALSE;
		return;
	}
	if (!(flags & ACK) || (flags & SYN)) {
		send_segment(host, c, c->syn ? 0 : c->sent + (c->fin ? 1 : 0), 0, c->syn ? SYN | ACK : ACK);
		return;
	}
	if (!acknowledge(c, get32(tcp + 8))) {
		c->used = FALSE;
		return;
	}
	c->window = get16(tcp + 14);
	if (!c->syn && number == c->next && !c->ending) {
		uint32 taken = length < room(c) ? length : room(c);

		memcpy(c->data + c->count, data, taken);
		c->count += taken;
		c->next += taken;
		if ((flags & FIN) && taken == length) {
			c->ending = TRUE;
			c->next++;
		}
	}
	if (c->syn) {
		return;
	}
	if (!push(host, c) && (asked || (before < SEGMENT && room(c) >= SEGMENT))) {
		send_segment(host, c, c->sent + (c->fin ? 1 : 0), 0, ACK);
	}
	if (!waits(c)) {
		c->due = 0;
	} else if (!c->due || c->una != una) {
		c->due = later(host, now, 0);
	}
}

static void hear_tcp(EchoHost *host, const uint8 *ip, const uint8 *tcp, uint32 size, uint64 now)
{
	if (size < TCP || (tcp[12] >> 4) * 4U < TCP || (tcp[12] >> 4) * 4U > size ||
	    checksum(sum(tcp, size, pseudo_sum(ip, size)))) {
		return;
	}
	uint32 head = (tcp[12] >> 4) * 4U;
	uint32 length = size - head;
	EchoConnection *found = NULL;
	EchoConnection *empty = NULL;

	for (uint32 i = ECHO_HOST_CONNECTIONS; i-- > 0;) {
		EchoConnection *c = &host->connections[i];

		if (!c->used) {
			empty = c;
		} else if (c->port == get16(tcp)) {
			found = c;
		}
	}
	if (get16(tcp + 2) != PORT_ECHO || memcmp(ip + 12, guest_ip, 4)) {
		refuse(host, ip, tcp, length);
	} else if (found) {
		hear_segment(host, found, tcp, tcp + head, length, now);
	} else if (empty && (tcp[13] & (SYN | ACK | RST | FIN)) == SYN) {
		open_connection(host, tcp, head, empty, now);
	} else {
		refuse(host, ip, tcp, length);
	}
}

void echo_host_hear(EchoHost *host, const uint8 *frame, uint32 size, uint64 now)
{
	const uint8 *ip = frame + ETHERNET;

	if (size < ETHERNET || size > ECHO_HOST_FRAME_MAX ||
	    (memcmp(frame, own_mac, 6) && memcmp(frame, everybody, 6))) {
		return;
	}
	memcpy(host->guest, frame + 6, 6);
	if (get16(frame + 12) == 0x806) {
		hear_arp(host, frame, size);
		return;
	}
	if (get16(frame + 12) != 0x800 || size < ETHERNET + IP || ip[0] != 0x45) {
		return;
	}
	uint32 total = get16(ip + 2);

	/* No options and no pieces */
	if (total < IP || total > size - ETHERNET || (get16(ip + 6) & 0x3fff) || checksum(sum(ip, IP, 0)) ||
	    (memcmp(ip + 16, own_ip, 4) && ip[9] != PROTOCOL_UDP)) {
		return;
	}
	if (ip[9] == PROTOCOL_ICMP) {
		hear_ping(host, ip, ip + IP, total - IP);
	} else if (ip[9] == PROTOCOL_UDP) {
		hear_udp(host, ip, ip + IP, total - IP);
	} else if (ip[9] == PROTOCOL_TCP) {
		hear_tcp(host, ip, ip + IP, total - IP, now);
	}
}

uint64 echo_host_due(const EchoHost *host)
{
	uint64 due = ATHRILL_DEVICE_NO_EVENT;

	for (uint32 i = 0; i < ECHO_HOST_CONNECTIONS; i++) {
		const EchoConnection *c = &host->connections[i];

		if (c->used && c->due && c->due < due) {
			due = c->due;
		}
	}
	return due;
}

void echo_host_tick(EchoHost *host, uint64 now)
{
	for (uint32 i = 0; i < ECHO_HOST_CONNECTIONS; i++) {
		EchoConnection *c = &host->connections[i];

		if (!c->used || !c->due || c->due > now) {
			continue;
		}
		if (c->tries == TRIES) {
			c->used = FALSE;
			continue;
		}
		c->tries++;
		c->due = later(host, now, c->tries);
		if (c->syn) {
			send_segment(host, c, 0, 0, SYN | ACK);
		} else {
			c->sent = 0;
			c->fin = FALSE;
			push(host, c);
			if (!waits(c)) {
				c->due = 0;	/* no room there: it tells when there is */
			}
		}
	}
}

void echo_host_reset(EchoHost *host)
{
	memset(host->guest, 0, sizeof(host->guest));
	host->packets = 0;
	memset(host->connections, 0, sizeof(host->connections));
}

void echo_host_state(EchoHost *host, const AthrillStateIo *io)
{
	ATHRILL_STATE_BYTES(io, host, guest);
	ATHRILL_STATE_U32(io, host, packets, 0xffff);
	for (uint32 i = 0; i < ECHO_HOST_CONNECTIONS; i++) {
		if (!ATHRILL_STATE_BOOL(io, host, connections[i].used)) {
			continue;
		}
		ATHRILL_STATE_BOOL(io, host, connections[i].syn);
		ATHRILL_STATE_BOOL(io, host, connections[i].ending);
		ATHRILL_STATE_BOOL(io, host, connections[i].fin);
		ATHRILL_STATE_U32(io, host, connections[i].port, 0xffff);
		ATHRILL_STATE_U32(io, host, connections[i].una, UINT32_MAX);
		ATHRILL_STATE_U32(io, host, connections[i].next, UINT32_MAX);
		ATHRILL_STATE_U32(io, host, connections[i].window, 0xffff);
		if (!ATHRILL_STATE_U32(io, host, connections[i].mss, SEGMENT)) {
			io->refuse(io->context, "a TCP connection with segments of no size");
		}
		uint32 count = ATHRILL_STATE_U32(io, host, connections[i].count, ECHO_HOST_ROOM);

		ATHRILL_STATE_U32(io, host, connections[i].sent, count);
		ATHRILL_STATE_U32(io, host, connections[i].tries, TRIES);
		ATHRILL_STATE_U64(io, host, connections[i].due);
		io->bytes(io->context, "connections[i].data", host->connections[i].data, count);
	}
}
