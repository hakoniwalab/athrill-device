/* docs/design/state/echo-host.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ECHO_HOST_FORMULA_H
#define ECHO_HOST_FORMULA_H

#include "part_check.h"

#include <stdio.h>
#include <string.h>

#define ECHO_LINES(X) X(EZ01) X(EE01) X(EE02) X(EQ01) X(EI01) X(EI02) X(EG01) \
	X(EU01) X(EU02) X(EU03) X(EU04) X(EU05) X(ES01) X(ES02) X(ES03) X(ES04) \
	X(ES05) X(ES06) X(ES07) X(ES08) X(ES09) X(ES10) X(ES11) X(ES12) X(EO01) X(EX01) X(ER01)

#ifndef LINES
#define LINES(X) ECHO_LINES(X)
#endif
PART_LINES(LINES);

enum { ECHO_RATE = 160000000, ROOM = 4096, MAX_FRAME = 1514, MAX_MSS = 1460 };
enum { FIN = 1, SYN = 2, RST = 4, PSH = 8, ACK = 16 };
#define SERVER 0xc0a84d01U
#define CLIENT 0xc0a84d02U

static const uint8 server_mac[6] = {2, 0, 0, 0, 0, 0xbb};
static const uint8 broadcast[6] = {255, 255, 255, 255, 255, 255};

typedef struct {
	std_bool used, syn, ending, fin;
	uint32 port, una, next, window, mss, count, sent, tries;
	uint64 due;
	uint8 data[ROOM];
} Connection;

typedef struct {
	uint8 guest[6];
	uint16 packets;
	Connection connections[4];
} EchoF;

static void echo_answer(void *context, const uint8 *frame, uint32 size);

static void echo_reset(EchoF *f)
{
	L(EZ01);
	memset(f, 0, sizeof(*f));
}

static uint32 be16(const uint8 *p)
{
	return (uint32)p[0] << 8 | p[1];
}

static uint32 be32(const uint8 *p)
{
	return be16(p) << 16 | be16(p + 2);
}

static void put16(uint8 *p, uint32 v)
{
	p[0] = v >> 8;
	p[1] = v;
}

static void put32(uint8 *p, uint32 v)
{
	put16(p, v >> 16);
	put16(p + 2, v);
}

static uint32 checksum(const uint8 *p, uint32 n, uint32 sum)
{
	for (; n >= 2; n -= 2, p += 2) {
		sum += be16(p);
	}
	if (n) {
		sum += (uint32)*p << 8;
	}
	while (sum >> 16) {
		sum = (sum & 65535) + (sum >> 16);
	}
	return sum ^ 65535;
}

static uint32 transport_sum(const uint8 *ip, uint32 n)
{
	return checksum(ip + 20, n, be16(ip + 12) + be16(ip + 14) + be16(ip + 16) +
		be16(ip + 18) + ip[9] + n);
}

static void ip_header(uint8 *ip, uint32 protocol, uint32 size, uint32 id, uint32 src, uint32 dst)
{
	ip[0] = 0x45;
	put16(ip + 2, 20 + size);
	put16(ip + 4, id);
	ip[8] = 64;
	ip[9] = protocol;
	put32(ip + 12, src);
	put32(ip + 16, dst);
	put16(ip + 10, checksum(ip, 20, 0));
}

static void echo_ip(EchoF *f, void *context, uint32 protocol, uint32 dst, uint8 *frame, uint32 size)
{
	uint8 *ip = frame + 14;
	uint8 *body = ip + 20;

	L(EI02);
	memcpy(frame, dst == UINT32_MAX ? broadcast : f->guest, 6);
	memcpy(frame + 6, server_mac, 6);
	put16(frame + 12, 0x800);
	ip_header(ip, protocol, size, f->packets++, SERVER, dst);
	if (protocol == 1) {
		put16(body + 2, checksum(body, size, 0));
	} else {
		uint32 sum = transport_sum(ip, size);

		put16(body + (protocol == 6 ? 16 : 6), protocol == 17 && !sum ? 65535 : sum);
	}
	echo_answer(context, frame, 34 + size);
}

static void arp(EchoF *f, void *context, const uint8 *p, uint32 size)
{
	uint8 out[60] = {0};

	if (size < 28 || be16(p) != 1 || be16(p + 2) != 0x800 || p[4] != 6 || p[5] != 4 ||
	    be16(p + 6) != 1 || be32(p + 24) != SERVER) {
		return;
	}
	L(EQ01);
	memcpy(out, f->guest, 6);
	memcpy(out + 6, server_mac, 6);
	put16(out + 12, 0x806);
	memcpy(out + 14, p, 6);
	put16(out + 20, 2);
	memcpy(out + 22, server_mac, 6);
	put32(out + 28, SERVER);
	memcpy(out + 32, p + 8, 10);
	echo_answer(context, out, sizeof(out));
}

static void dhcp(EchoF *f, void *context, const uint8 *p, uint32 size)
{
	uint8 out[42 + 300] = {0};
	uint8 *reply = out + 42;
	uint32 wanted, kind = 0;

	if (size < 240 || p[0] != 1 || p[1] != 1 || p[2] != 6 || be32(p + 236) != 0x63825363) {
		return;
	}
	L(EU03);
	wanted = be32(p + 12);
	for (uint32 i = 240; i < size;) {
		uint32 tag = p[i++];

		if (tag == 255) {
			break;
		}
		if (!tag) {
			continue;
		}
		if (i == size || p[i] > size - i - 1) {
			return;
		}
		uint32 len = p[i++];

		if (tag == 53 && len == 1) {
			kind = p[i];
		} else if (tag == 50 && len == 4) {
			wanted = be32(p + i);
		} else if (tag == 54 && len == 4 && be32(p + i) != SERVER) {
			return;
		}
		i += len;
	}
	L(EU04);
	if (kind != 1 && kind != 3) {
		return;
	}
	L(EU05);
	uint8 answer = kind == 1 ? 2 : wanted == CLIENT ? 5 : 6;
	uint8 options[] = {53, 1, answer, 54, 4, 192, 168, 77, 1, 51, 4, 0, 1, 0x51, 0x80,
		1, 4, 255, 255, 255, 0, 3, 4, 192, 168, 77, 1, 255};

	put16(out + 34, 67);
	put16(out + 36, 68);
	put16(out + 38, 308);
	memcpy(reply, p, 8);
	reply[0] = 2;
	reply[3] = 0;
	memcpy(reply + 10, p + 10, 2);
	put32(reply + 20, SERVER);
	memcpy(reply + 28, p + 28, 16);
	put32(reply + 236, 0x63825363);
	if (answer == 6) {
		options[9] = 255;
	} else {
		put32(reply + 16, CLIENT);
	}
	memcpy(reply + 240, options, answer == 6 ? 10 : sizeof(options));
	echo_ip(f, context, 17, UINT32_MAX, out, 308);
}

static void udp(EchoF *f, void *context, const uint8 *ip, uint32 size)
{
	const uint8 *p = ip + 20;
	uint8 out[MAX_FRAME] = {0};

	L(EU01);
	if (size < 8 || be16(p + 4) != size || (be16(p + 6) && transport_sum(ip, size))) {
		return;
	}
	if (be16(p + 2) == 67) {
		dhcp(f, context, p + 8, size - 8);
	} else if (be16(p + 2) == 7 && be32(ip + 16) == SERVER) {
		L(EU02);
		put16(out + 34, 7);
		put16(out + 36, be16(p));
		put16(out + 38, size);
		memcpy(out + 42, p + 8, size - 8);
		echo_ip(f, context, 17, be32(ip + 12), out, size);
	}
}

static void segment(EchoF *f, void *context, const Connection *c, uint32 flags, uint32 size)
{
	uint8 out[MAX_FRAME] = {0};
	uint8 *p = out + 34;
	uint32 header = flags & SYN ? 24 : 20;

	put16(p, 7);
	put16(p + 2, c->port);
	put32(p + 4, c->una + c->sent + c->fin);
	put32(p + 8, c->next);
	p[12] = header << 2;
	p[13] = flags;
	put16(p + 14, ROOM - c->count);
	if (flags & SYN) {
		p[20] = 2;
		p[21] = 4;
		put16(p + 22, MAX_MSS);
	}
	memcpy(p + header, c->data + c->sent, size);
	echo_ip(f, context, 6, CLIENT, out, header + size);
}

static void reject(EchoF *f, void *context, const uint8 *ip, uint32 size)
{
	const uint8 *p = ip + 20;
	uint8 out[54] = {0};
	uint8 *r = out + 34;

	L(EX01);
	if (p[13] & RST) {
		return;
	}
	put16(r, be16(p + 2));
	put16(r + 2, be16(p));
	r[12] = 0x50;
	r[13] = RST;
	if (p[13] & ACK) {
		put32(r + 4, be32(p + 8));
	} else {
		r[13] |= ACK;
		put32(r + 8, be32(p + 4) + size + !!(p[13] & SYN) + !!(p[13] & FIN));
	}
	echo_ip(f, context, 6, be32(ip + 12), out, 20);
}

static uint32 max_segment(const uint8 *p, uint32 size)
{
	for (uint32 i = 20; i < size;) {
		uint32 tag = p[i++];

		if (!tag) {
			break;
		}
		if (tag == 1) {
			continue;
		}
		if (i == size || p[i] < 2 || p[i] > size - i + 1) {
			break;
		}
		if (tag == 2 && p[i] == 4) {
			uint32 mss = be16(p + i + 1);

			return mss && mss < MAX_MSS ? mss : MAX_MSS;
		}
		i += p[i] - 1;
	}
	return 536;
}

static std_bool send_data(EchoF *f, void *context, Connection *c)
{
	std_bool sent = FALSE;

	L(EO01);
	while (c->sent < c->count && c->sent < c->window) {
		uint32 n = c->count - c->sent;

		if (n > c->mss) {
			n = c->mss;
		}
		if (n > c->window - c->sent) {
			n = c->window - c->sent;
		}
		segment(f, context, c, ACK | PSH, n);
		c->sent += n;
		sent = TRUE;
	}
	if (c->ending && !c->fin && c->sent == c->count) {
		segment(f, context, c, FIN | ACK, 0);
		c->fin = sent = TRUE;
	}
	return sent;
}

static void receive_segment(EchoF *f, void *context, Connection *c, const uint8 *p,
	uint32 header, uint32 size, uint64 t)
{
	uint32 flags = p[13], a = be32(p + 8) - c->una;
	uint32 before = ROOM - c->count;
	std_bool changed = FALSE;

	L(ES05);
	if (flags & RST) {
		c->used = FALSE;
		return;
	}
	L(ES06);
	if (!(flags & ACK) || (flags & SYN)) {
		segment(f, context, c, c->syn ? SYN | ACK : ACK, 0);
		return;
	}
	L(ES07);
	if (a && a <= c->syn + c->sent + c->fin) {
		changed = TRUE;
		c->una += a;
		a -= c->syn;
		c->syn = FALSE;
		c->tries = 0;
		if (a > c->sent) {
			c->used = FALSE;
			return;
		}
		c->sent -= a;
		c->count -= a;
		memmove(c->data, c->data + a, c->count);
	}
	L(ES08);
	c->window = be16(p + 14);
	L(ES09);
	if (!c->syn && be32(p + 4) == c->next && !c->ending) {
		uint32 n = ROOM - c->count;

		if (n > size) {
			n = size;
		}
		memcpy(c->data + c->count, p + header, n);
		c->count += n;
		c->next += n;
		if (n == size && (flags & FIN)) {
			c->ending = TRUE;
			c->next++;
		}
	}
	L(ES10);
	if (c->syn) {
		return;
	}
	L(ES11);
	if (!send_data(f, context, c) && (size || (flags & FIN) ||
	    (before < MAX_MSS && ROOM - c->count >= MAX_MSS))) {
		segment(f, context, c, ACK, 0);
	}
	L(ES12);
	if (!c->sent && !c->fin) {
		c->due = 0;
	} else if (!c->due || changed) {
		c->due = t + ECHO_RATE;
	}
}

static void tcp(EchoF *f, void *context, const uint8 *ip, uint32 size, uint64 t)
{
	const uint8 *p = ip + 20;
	Connection *free_slot = NULL;
	uint32 header, port;

	L(ES01);
	if (size < 20 || (header = (p[12] >> 4) * 4) < 20 || header > size || transport_sum(ip, size)) {
		return;
	}
	size -= header;
	L(ES02);
	if (be16(p + 2) != 7 || be32(ip + 12) != CLIENT) {
		reject(f, context, ip, size);
		return;
	}
	L(ES03);
	port = be16(p);
	for (unsigned i = 0; i < PART_COUNT(f->connections); i++) {
		Connection *c = &f->connections[i];

		if (c->used && c->port == port) {
			receive_segment(f, context, c, p, header, size, t);
			return;
		}
		if (!c->used && !free_slot) {
			free_slot = c;
		}
	}
	if (!free_slot || (p[13] & (SYN | ACK | RST | FIN)) != SYN) {
		reject(f, context, ip, size);
		return;
	}
	L(ES04);
	*free_slot = (Connection){.used = TRUE, .syn = TRUE, .port = port, .una = port << 16,
		.next = be32(p + 4) + 1, .window = be16(p + 14), .mss = max_segment(p, header),
		.due = t + ECHO_RATE};
	segment(f, context, free_slot, SYN | ACK, 0);
}

static void echo_hear(EchoF *f, void *context, const uint8 *frame, uint32 size, uint64 t)
{
	const uint8 *ip = frame + 14;
	uint32 n;

	L(EE01);
	if (size < 14 || size > MAX_FRAME || (memcmp(frame, server_mac, 6) && memcmp(frame, broadcast, 6))) {
		return;
	}
	memcpy(f->guest, frame + 6, 6);
	L(EE02);
	if (be16(frame + 12) == 0x806) {
		arp(f, context, ip, size - 14);
		return;
	}
	if (be16(frame + 12) != 0x800) {
		return;
	}
	L(EI01);
	if (size < 34 || ip[0] != 0x45 || (be16(ip + 6) & 0x3fff) || checksum(ip, 20, 0) ||
	    be16(ip + 2) < 20 || be16(ip + 2) > size - 14 || (ip[9] != 17 && be32(ip + 16) != SERVER)) {
		return;
	}
	n = be16(ip + 2) - 20;
	if (ip[9] == 1) {
		uint8 out[MAX_FRAME] = {0};

		if (n >= 8 && ip[20] == 8 && !ip[21] && !checksum(ip + 20, n, 0)) {
			L(EG01);
			memcpy(out + 38, ip + 24, n - 4);
			echo_ip(f, context, 1, be32(ip + 12), out, n);
		}
	} else if (ip[9] == 17) {
		udp(f, context, ip, n);
	} else if (ip[9] == 6) {
		tcp(f, context, ip, n, t);
	}
}

static uint64 echo_due(const EchoF *f)
{
	uint64 due = PART_NO_CLOCK;

	for (unsigned i = 0; i < PART_COUNT(f->connections); i++) {
		const Connection *c = &f->connections[i];

		if (c->used && c->due && c->due < due) {
			due = c->due;
		}
	}
	return due;
}

static void echo_tick(EchoF *f, void *context, uint64 t)
{
	for (unsigned i = 0; i < PART_COUNT(f->connections); i++) {
		Connection *c = &f->connections[i];

		if (!c->used || !c->due || t < c->due) {
			continue;
		}
		L(ER01);
		if (c->tries == 7) {
			c->used = FALSE;
			continue;
		}
		c->tries++;
		c->due = t + ((uint64)ECHO_RATE << c->tries);
		if (c->syn) {
			segment(f, context, c, SYN | ACK, 0);
		} else {
			c->sent = c->fin = 0;
			send_data(f, context, c);
			if (!c->sent && !c->fin) {
				c->due = 0;
			}
		}
	}
}

static void echo_x(const EchoF *f, PartX *to)
{
	part_x_bytes(to, "guest", f->guest, sizeof(f->guest));
	part_x(to, "packets", f->packets);
	for (unsigned i = 0; i < PART_COUNT(f->connections); i++) {
		const Connection *c = &f->connections[i];
		char name[40];

#define FIELD(member) do { \
		snprintf(name, sizeof(name), "connections[%u]." #member, i); \
		part_x(to, name, c->member); \
	} while (0)
		FIELD(used);
		if (!c->used) {
			continue;
		}
		FIELD(syn);
		FIELD(ending);
		FIELD(fin);
		FIELD(port);
		FIELD(una);
		FIELD(next);
		FIELD(window);
		FIELD(mss);
		FIELD(count);
		FIELD(sent);
		FIELD(tries);
		FIELD(due);
#undef FIELD
		snprintf(name, sizeof(name), "connections[%u].data", i);
		part_x_bytes(to, name, c->data, c->count);
	}
}

/* PartX numbers the saved occurrences of each member. */
static uint64 connection_value(const PartX *saved, const char *member, unsigned index)
{
	char name[40];

	snprintf(name, sizeof(name), "connections.%s[%u]", member, index);
	return part_value(saved, name);
}

static void echo_conditions(const PartX *saved)
{
	unsigned index = 0;

	for (unsigned i = 0; i < 4; i++) {
		if (connection_value(saved, "used", i)) {
			PART_CHECK(connection_value(saved, "mss", index) != 0, "EC01");
			PART_CHECK(connection_value(saved, "sent", index) <= connection_value(saved, "count", index), "EC02");
			index++;
		}
	}
}

static uint64 frame_hash(const uint8 *p, uint32 size)
{
	uint64 hash = 14695981039346656037ULL;

	for (uint32 i = 0; i < size; i++) {
		hash = (hash ^ p[i]) * 1099511628211ULL;
	}
	return hash;
}

#endif
