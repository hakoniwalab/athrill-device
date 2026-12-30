/* docs/design/state/echo-host.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "echo_host_formula.h"
#include "echo_host.h"

#include <stdlib.h>

enum { RESET, TICK, FRAME, TCP };
enum { ARP, PING, UDP, NO_SUM, DISCOVER, REQUEST, RENEW, WRONG_IP, OTHER_SERVER, OTHER_KIND,
	BROKEN_OPTION, SHORT_OPTION, OTHER_TYPE, OTHER_MAC, OTHER_IP, IP_OPTIONS, FRAGMENT, BAD_IP,
	BAD_LENGTH, BAD_UDP, SHORT, LONG_FRAME, BAD_TCP, SHORT_TCP, WRONG_PORT, WRONG_SOURCE, KINDS };

static const uint8 guest[6] = {2, 0, 0, 0, 0, 2};

static void echo_answer(void *context, const uint8 *frame, uint32 size)
{
	(void)context;
	part_output('h', frame_hash(frame, size));
}

static void fields(void *context, const AthrillStateIo *io)
{
	echo_host_state(context, io);
}

static void *open_world(unsigned config, std_bool restoring)
{
	EchoHost *host = calloc(1, sizeof(*host));

	(void)config;
	(void)restoring;
	if (!host) {
		part_fail("no memory");
	}
	host->rate.hz = ECHO_RATE;
	host->send = echo_answer;
	host->context = host;
	echo_host_reset(host);
	return host;
}

static void *instance(void *world)
{
	return world;
}

static uint32 request(uint8 *p, unsigned kind)
{
	uint32 n = 240;

	p[0] = 1;
	p[1] = 1;
	p[2] = 6;
	put32(p + 4, 0x12345678);
	put16(p + 10, 0x8000);
	memcpy(p + 28, guest, 6);
	put32(p + 236, 0x63825363);
	p[n++] = 0;
	p[n++] = 53;
	p[n++] = 1;
	p[n++] = kind == DISCOVER ? 1 : kind == OTHER_KIND ? 4 : 3;
	if (kind == RENEW) {
		put32(p + 12, CLIENT);
		put16(p + 10, 0);
	} else if (kind != DISCOVER) {
		p[n++] = 50;
		p[n++] = 4;
		put32(p + n, kind == WRONG_IP ? CLIENT + 1 : CLIENT);
		n += 4;
		p[n++] = 54;
		p[n++] = 4;
		put32(p + n, kind == OTHER_SERVER ? SERVER + 1 : SERVER);
		n += 4;
	}
	if (kind == BROKEN_OPTION || kind == SHORT_OPTION) {
		p[n++] = 42;
		if (kind == BROKEN_OPTION) {
			p[n++] = 20;
		}
		return n;
	}
	p[n++] = 255;
	return n;
}

/* The event carries absolute numbers so both machines hear the same bytes. */
#define TCP_ARGS(port, flags, length, window, mss) \
	((uint64)(port) | (uint64)(flags) << 16 | (uint64)(length) << 24 | (uint64)(window) << 36 | (uint64)(mss) << 52)
#define NUMBERS(seq, ack) ((uint32)(seq) | (uint64)(uint32)(ack) << 32)

static uint32 tcp_input(uint8 *p, const PartEvent *e)
{
	uint32 mss = e->a >> 52;
	uint32 header = mss == 4095 ? 20 : 24;
	uint32 n = e->a >> 24 & 4095;

	put16(p, e->a);
	put16(p + 2, 7);
	put32(p + 4, e->b);
	put32(p + 8, e->b >> 32);
	p[12] = header << 2;
	p[13] = e->a >> 16;
	put16(p + 14, e->a >> 36);
	if (header == 24) {
		p[20] = 2;
		p[21] = 4;
		put16(p + 22, mss);
	}
	for (uint32 i = 0; i < n; i++) {
		p[header + i] = e->b + i;
	}
	return header + n;
}

static uint32 make_frame(uint8 *frame, const PartEvent *e)
{
	unsigned kind = e->op == TCP ? KINDS : (unsigned)e->a;
	uint8 *ip = frame + 14, *p = ip + 20;
	uint32 n = e->b & 0xffff, protocol = 17;
	uint32 src = CLIENT, dst = SERVER;
	std_bool bad = e->op == FRAME && (e->b >> 16);

	memset(frame, 0, MAX_FRAME + 1);
	memcpy(frame, server_mac, 6);
	memcpy(frame + 6, guest, 6);
	if (kind == SHORT || kind == LONG_FRAME) {
		return kind == SHORT ? n : MAX_FRAME + 1;
	}
	if (kind == ARP) {
		memcpy(frame, broadcast, 6);
		put16(frame + 12, 0x806);
		memcpy(ip, (uint8[]){0, 1, 8, 0, 6, 4, 0, 1}, 8);
		memcpy(ip + 8, guest, 6);
		put32(ip + 14, CLIENT);
		put32(ip + 24, SERVER + bad);
		return 42;
	}
	put16(frame + 12, kind == OTHER_TYPE ? 0x86dd : 0x800);
	if (kind == OTHER_MAC) {
		frame[5]++;
	}
	if (kind == OTHER_IP) {
		dst++;
	}
	if (kind == PING || kind == OTHER_IP) {
		protocol = 1;
		p[0] = 8;
		put32(p + 4, 0x12345678);
	} else if (kind == KINDS || kind >= BAD_TCP) {
		protocol = 6;
		if (kind == KINDS) {
			n = tcp_input(p, e);
		} else {
			n = 20;
			put16(p, 100);
			put16(p + 2, kind == WRONG_PORT ? 8 : 7);
			p[12] = kind == SHORT_TCP ? 0x40 : 0x50;
			p[13] = SYN;
			if (kind == WRONG_SOURCE) {
				src++;
			}
		}
	} else if (kind >= DISCOVER && kind <= SHORT_OPTION) {
		dst = UINT32_MAX;
		src = kind == RENEW ? CLIENT : 0;
		memcpy(frame, broadcast, 6);
		n = request(p + 8, kind);
		put16(p, 68);
		put16(p + 2, 67);
	} else {
		put16(p, 100);
		put16(p + 2, 7);
	}
	if (protocol != 6) {
		if (kind < DISCOVER || kind > SHORT_OPTION) {
			for (uint32 i = 0; i < n; i++) {
				p[8 + i] = i + 3;
			}
		}
		n += 8;
		if (protocol == 17) {
			put16(p + 4, n - (kind == BAD_UDP));
		}
	}
	ip_header(ip, protocol, n, 9, src, dst);
	if (kind == IP_OPTIONS || kind == FRAGMENT || kind == BAD_LENGTH) {
		ip[0] += kind == IP_OPTIONS;
		ip[6] = kind == FRAGMENT ? 0x20 : 0;
		put16(ip + 2, n + 20 + (kind == BAD_LENGTH));
		put16(ip + 10, 0);
		put16(ip + 10, checksum(ip, 20, 0));
	}
	if (protocol == 1) {
		put16(p + 2, checksum(p, n, 0));
	} else if (kind != NO_SUM && kind != BAD_UDP) {
		uint32 sum = transport_sum(ip, n);

		put16(p + (protocol == 6 ? 16 : 6), sum || protocol == 6 ? sum : 65535);
	}
	if (bad || kind == BAD_TCP) {
		p[n - 1] ^= 1;
	}
	if (kind == BAD_IP) {
		ip[8] ^= 1;
	}
	return n + 34;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	EchoHost *host = world;
	uint8 frame[MAX_FRAME + 1];

	if (e->op == RESET) {
		echo_host_reset(host);
	} else if (e->op == TICK) {
		echo_host_tick(host, clock);
	} else {
		uint32 size = make_frame(frame, e);

		echo_host_hear(host, frame, size, clock);
	}
	return echo_host_due(host);
}

static void start(void *context, unsigned config)
{
	(void)config;
	echo_reset(context);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	EchoF *f = context;
	uint8 frame[MAX_FRAME + 1];

	(void)known;
	if (e->op == RESET) {
		echo_reset(f);
	} else if (e->op == TICK) {
		echo_tick(f, NULL, clock);
	} else {
		uint32 size = make_frame(frame, e);

		echo_hear(f, NULL, frame, size, clock);
	}
	return echo_due(f);
}

static uint64 due(const void *context)
{
	return echo_due(context);
}

static void x(const void *context, PartX *to)
{
	echo_x(context, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	echo_conditions(saved);
}

static PartEvent event(PartRandom *r, const void *context)
{
	const EchoF *f = context;
	static const uint32 lengths[] = {0, 0, 1, 3, 12, 536, 1459, 1460};
	static const uint32 windows[] = {0, 1, 4, 536, 1460, 4096, 65535};
	static const uint32 limits[] = {0, 1, 8, 536, 1460, 2048, 4095};
	static const uint32 flags[] = {ACK, ACK, ACK, ACK | PSH, ACK | FIN, SYN, RST, 0};
	uint32 choice = part_random(r, 100);

	if (choice < 10) {
		return (PartEvent){choice ? TICK : RESET, 0, 0};
	}
	if (choice < 35) {
		uint32 kind = part_random(r, KINDS);
		uint32 n = kind == SHORT ? part_random(r, 14) : PART_PICK(r, lengths);

		return (PartEvent){FRAME, kind, n | (part_random(r, 5) == 0 ? 65536 : 0)};
	}
	const Connection *c = &f->connections[part_random(r, 4)];
	uint32 port = c->used ? c->port : 100 + part_random(r, 6);
	uint32 seq = c->used ? c->next : part_random(r, UINT32_MAX);
	uint32 ack = c->used ? c->una + c->syn + c->sent + c->fin : 0;
	uint32 flag = !c->used ? SYN : c->syn ? ACK : PART_PICK(r, flags);
	uint32 n = flag == SYN || flag == RST ? 0 : PART_PICK(r, lengths);
	uint32 window = PART_PICK(r, windows);
	uint32 mss = flag == SYN ? PART_PICK(r, limits) : 4095;

	if (c->used && !part_random(r, 5)) {
		seq += part_random(r, 2) ? 1 : -1;
	}
	if (c->used && !part_random(r, 4)) {
		ack = c->una + c->sent / 2;
	}
	return (PartEvent){TCP, TCP_ARGS(port, flag, n, window, mss), NUMBERS(seq, ack)};
}

#define Z {0, {RESET, 0, 0}, -1, ""}
#define T(seconds) {(uint64)(seconds) * ECHO_RATE, {TICK, 0, 0}, PART_ANY, NULL}
#define F(kind, n) {0, {FRAME, kind, n}, PART_ANY, NULL}
#define PAIR(kind, n) F(kind, n), F(kind, (n) + 65536)
#define SEG(port, flags, n, win, mss, seq, ack) \
	{0, {TCP, TCP_ARGS(port, flags, n, win, mss), NUMBERS(seq, ack)}, PART_ANY, NULL}
#define OPEN(port, mss) SEG(port, SYN, 0, 4096, mss, 99, 0)
#define S(port, flags, seq, ack, n, win) SEG(port, flags, n, win, 4095, seq, ((port) << 16) + (ack))
#define A(port, seq, ack) S(port, ACK, seq, ack, 0, 4096)
#define CONNECT(port, mss) OPEN(port, mss), A(port, 100, 1)
#define RETRIES T(1), T(2), T(4), T(8), T(16), T(32), T(64), T(128)

static const PartStep f01[] = {
	PAIR(ARP, 0), PAIR(PING, 0), PAIR(PING, 1), PAIR(PING, 1472),
	PAIR(UDP, 0), PAIR(UDP, 1), PAIR(UDP, 1472), F(NO_SUM, 3),
	F(SHORT, 0), F(SHORT, 13), F(SHORT, 14), F(SHORT, 33), F(LONG_FRAME, 0),
	F(OTHER_TYPE, 0), F(OTHER_MAC, 0), F(OTHER_IP, 0), F(IP_OPTIONS, 0), F(FRAGMENT, 0),
	F(BAD_IP, 0), F(BAD_LENGTH, 0), F(BAD_UDP, 1), F(BAD_TCP, 0), F(SHORT_TCP, 0), Z
};

static const PartStep f02[] = {
	F(DISCOVER, 0), F(REQUEST, 0), F(RENEW, 0), F(WRONG_IP, 0), F(OTHER_SERVER, 0),
	F(OTHER_KIND, 0), F(BROKEN_OPTION, 0), F(SHORT_OPTION, 0)
};

static const PartStep f03[] = {
	F(WRONG_PORT, 0), F(WRONG_SOURCE, 0), A(100, 100, 1), S(100, RST, 1, 0, 0, 0),
	CONNECT(100, 4), CONNECT(101, 4095), S(100, ACK, 100, 1, 9, 4096),
	S(101, ACK, 100, 1, 3, 4096), S(100, FIN | ACK, 109, 10, 0, 4096),
	A(100, 110, 11), S(101, RST, 7, 0, 0, 0), Z,
	OPEN(100, 0), OPEN(101, 2048), OPEN(102, 536), OPEN(103, 3), OPEN(104, 8),
	S(101, RST, 0, 0, 0, 0), OPEN(104, 8), T(1), A(104, 100, 1),
	S(100, ACK | FIN, 100, 1, 5, 2), S(104, ACK | FIN, 100, 1, 6, 3),
	S(102, ACK | FIN, 100, 1, 7, 4), S(103, ACK | FIN, 100, 1, 8, 5),
	T(1), T(2), A(100, 106, 3), A(104, 107, 4), A(102, 108, 5), A(103, 109, 6),
	T(1), A(100, 106, 7), A(104, 107, 8), A(102, 108, 9), A(103, 109, 10), Z,
	S(100, SYN | FIN, 0, 0, 0, 0), S(100, SYN | 0xc0, 7, 0, 0, 0), S(100, RST, 0, 0, 0, 0),
	SEG(100, SYN, 0, 1, 0, UINT32_MAX, 0), A(100, 0, 1), S(100, ACK, 0, 1, 2, 1)
};

static const PartStep f04[] = {
	CONNECT(100, 8), S(100, ACK, 100, 1, 12, 0), S(100, ACK, 112, 1, 0, 8),
	S(100, ACK, 112, 5, 0, 8), S(100, ACK, 112, 13, 0, 0),
	S(100, ACK, 112, 13, 5, 0), S(100, ACK, 117, 13, 0, 2), T(1),
	S(100, ACK, 117, 15, 0, 0), S(100, ACK, 117, 15, 0, 3), A(100, 117, 18), Z,
	CONNECT(100, 1460), S(100, ACK, 100, 1, 1460, 4096), S(100, ACK, 1560, 1, 1460, 4096),
	S(100, ACK | FIN, 3020, 1, 1460, 4096), A(100, 4196, 1461),
	S(100, ACK | FIN, 4196, 1461, 284, 4096), A(100, 4481, 4382)
};

static const PartStep f05[] = {
	OPEN(100, 8), RETRIES, CONNECT(100, 8), S(100, ACK, 100, 1, 9, 4096), RETRIES,
	CONNECT(100, 8), S(100, ACK | FIN, 100, 1, 0, 0), RETRIES,
	CONNECT(100, 8), S(100, ACK | FIN, 100, 1, 9, 4), T(1), S(100, ACK, 110, 5, 0, 8),
	T(1), A(100, 110, 11)
};

static const PartStep f06[] = {
	OPEN(100, 4), OPEN(100, 4), A(100, 100, 0), S(100, ACK, 100, 1, 4, 4),
	S(100, ACK, 100, 1, 4, 4), S(100, ACK, 108, 1, 4, 4), A(100, 104, 5),
	A(100, 104, 5), S(100, ACK, 104, 5, 4, 4), S(100, ACK, 108, 100, 4, 4),
	S(100, 0, 108, 5, 4, 4), A(100, 112, 9), A(100, 112, 13)
};

#define MOMENT(name, test) \
static std_bool name(const void *context, const PartEvent *last, uint64 clock) \
{ \
	const Connection *c = ((const EchoF *)context)->connections; \
	(void)last; \
	(void)clock; \
	return c->used && (test); \
}

MOMENT(unacknowledged, c->sent)
MOMENT(waiting, c->count > c->sent && !c->window)
MOMENT(ending, c->fin)

static std_bool connected(const void *context)
{
	return ((const EchoF *)context)->connections[0].used;
}

static std_bool empty(const void *context)
{
	const Connection *c = ((const EchoF *)context)->connections;

	return c->used && !c->count;
}

static const PartNeedless needless[] = {
	{"limit packets", "a number in a packet, of which only 16 bits are used"},
	{"limit connections.port", "it is only compared and sent, and 16 bits of it are used"},
	{"limit connections.window", "what is sent ends with count too"}
};

int main(int argc, char **argv)
{
	static const AthrillDeviceStateOps state = {
		ATHRILL_STATE_ABI, sizeof(state), "echo-host", 1, NULL, fields, NULL, NULL
	};
	static const uint32 waits[] = {0, 1, 20, 1000000, ECHO_RATE, 2 * ECHO_RATE};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03),
		PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06)
	};
	static const PartMoment moments[] = {
		{"Data not acknowledged", unacknowledged}, {"Waiting for a window", waiting},
		{"End not acknowledged", ending}
	};
	static const PartBad bad[] = {
		{"EC01", "connections.mss[0]", 0, connected}, {"EC02", "connections.sent[0]", 1, empty}
	};
	static const char *const each[] = {
		"connections.used", "connections.syn", "connections.ending", "connections.fin", "connections.port",
		"connections.una", "connections.next", "connections.window", "connections.mss", "connections.count",
		"connections.sent", "connections.tries", "connections.due", "connections.data", NULL
	};
	const PartCheck check = {
		.name = "echo-host", .state = &state, .configs = 1, .open = open_world, .close = free,
		.instance = instance, .model = call, .formula_size = sizeof(EchoF), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each
	};

	return part_check_main(&check, argc, argv);
}
