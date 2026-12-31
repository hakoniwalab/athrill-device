/* F of docs/design/state/bcm-bt.md and esp32-vhci.md. The world gives to_air, to_bus and, for the UART, to_uart and to_cts.
 * SPDX-License-Identifier: MIT
 */
#ifndef BCM_BT_FORMULA_H
#define BCM_BT_FORMULA_H

#include "part_check.h"

#include <string.h>

#ifdef VHCI
#define TRANSPORT(X) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07)
#else
#define TRANSPORT(X) X(Z01) X(U01) X(U02) X(U03) X(U04) X(H02) X(C01) X(C02) X(C03) X(C04)
#endif
#define LINES(X) TRANSPORT(X) X(Z02) X(H01) X(H03) X(H04) X(H05) X(H06) X(H07) X(H08) X(H09) X(H10) \
	X(C05) X(R01) X(R02) X(R03) X(R04) X(R05) X(E01) X(E02) X(E03) X(E04) X(E05) X(E06) X(E07) X(E08) X(E09) X(E10) X(E11) \
	X(E12) X(E13) X(E14) X(E15) X(E16) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(A07) X(A08) X(A09) X(A10) \
	X(L01) X(L02) X(L03) X(L04) X(L05) X(L06) X(L07) X(L08) X(L09) X(L10) X(L11) X(L12) X(L13) X(L14) X(L15) X(L16) X(L17) X(L18) X(L19) X(L20) X(L21) X(L22) \
	X(L23) X(L24) X(T01)
PART_LINES(LINES);

enum { OK = 0, NOT_KNOWN = 1, NO_LINK = 2, NOT_NOW = 12, WRONG = 0x12, OUT = 4096, REPLY = 258, PACKETS = 16, SEEN = 32 };
enum { ADVERTISING = 1, CONNECT = 2, CONNECTION = 3, HANDLE = 0x40 };

typedef struct { uint32 kind, size; uint8 b[27]; } Packet;
typedef struct { std_bool sent, asked, known; uint32 status; uint8 value[8]; } Asked;
typedef struct { uint32 interval, latency, timeout; } Timing;
typedef struct { uint32 type; uint8 b[6]; } Address;

typedef struct {
	uint64 hz;	/* P */
	uint8 own[6];
	std_bool bcm43455;
	uint32 status, remaining, words[4];
	std_bool sent;
	std_bool bus;
	void *world;
	uint32 rate;	/* the UART's, and whether it lets the chip send: from there */
	std_bool rts;

	uint64 clock;
	std_bool on;
	uint64 ready, byte_at, air;
	uint32 baud, next_baud;
	uint8 in[259], out[OUT];
	uint32 used, needed, count;
	std_bool loading;
	uint32 bytes, records, first_at, end_at;

	uint8 name[248], mask[8], class_[3], le_host[2], page[2], accept[2], iac[4], activity[4], scan_on, page_type;
	uint8 random[6], le_mask[8];
	uint32 rand_state;
	struct { uint32 interval, type, own, channels, size, more; uint8 b[31], more_b[31]; std_bool on; uint64 next; uint32 dice; } adv;
	struct { uint32 interval, window, active, own; std_bool on, once; uint64 since; uint32 count; struct { uint32 event; Address who; } seen[SEEN]; } scan;
	struct { uint32 connections; std_bool cancelled, on; uint32 interval, window, own; uint64 since; Address peer; Timing timing; } wish;
	struct {
		std_bool open, heard, ending, changing;
		uint32 role, access, silent, expected, ended, first, next, end;
		uint32 base_event, event, instant;
		uint64 base, anchor, heard_at;
		Timing timing, change;
		Asked version, features;
		Packet q[PACKETS];
	} c;
} F;

#ifndef VHCI
static void to_uart(void *world, uint8 byte);
static void to_cts(void *world, std_bool ready);
#endif
static void to_air(void *world, uint64 start, uint64 length, const uint8 *b, uint32 size);
static void to_bus(void *world, std_bool receives);

static uint32 le(const uint8 *b, uint32 n)
{
	uint32 v = 0;
	while (n--) {
		v = v << 8 | b[n];
	}
	return v;
}

static void put(uint8 *b, uint32 at, uint32 n, uint32 v)
{
	for (uint32 i = 0; i < n; i++) {
		b[at + i] = (uint8)(v >> 8 * i);
	}
}

static uint64 usec(const F *f, uint64 n) { return (n * f->hz + 999999U) / 1000000U; }

/* To the host */

static std_bool packet(F *f, uint32 type, const uint8 *b, uint32 n, std_bool may_be_lost)
{
	if (type == 4U && b[0] != 0x13U && !(b[0] <= 64U && (f->mask[(b[0] - 1U) / 8U] >> (b[0] - 1U) % 8U & 1U))) {
		L(H10);
		return TRUE;
	}
	if (f->count + 1U + n > OUT - 2U * REPLY - (may_be_lost ? 1024U : 0U)) {
		return FALSE;
	}
	L(H09);
	f->out[f->count] = (uint8)type;
	memcpy(f->out + f->count + 1, b, n);
	f->count += 1U + n;
	return TRUE;
}

static void tell(F *f, uint32 code, const uint8 *b, uint32 n)
{
	uint8 v[40] = {(uint8)code, (uint8)n};
	memcpy(v + 2, b, n);
	(void)packet(f, 4, v, n + 2U, FALSE);
}

static void le_tell(F *f, const uint8 *b, uint32 n)
{
	if (f->le_mask[0] >> (b[0] - 1U) & 1U) {
		tell(f, 0x3e, b, n);
	}
}

/* The connection */

static uint32 waits(const F *f) { return (f->c.end - f->c.first) & 255U; }

static std_bool add(F *f, uint32 kind, const uint8 *b, uint32 n)
{
	Packet *p = &f->c.q[f->c.end % PACKETS];
	if (waits(f) == PACKETS) {
		return FALSE;
	}
	L(L02);
	p->kind = kind;
	p->size = n;
	memcpy(p->b, b, n);
	f->c.end = (f->c.end + 1U) & 255U;
	return TRUE;
}

static std_bool timing_fits(Timing t)
{
	return t.interval >= 6U && t.interval <= 3200U && t.latency <= 499U && t.timeout >= 10U && t.timeout <= 3200U && t.timeout * 4U > (1U + t.latency) * t.interval;
}

static Timing timing_at(const uint8 *b, uint32 step) { return (Timing){le(b, 2), le(b + step, 2), le(b + step + 2, 2)}; }

static void put_timing(uint8 *b, Timing t)
{
	put(b, 0, 2, t.interval);
	put(b, 2, 2, t.latency);
	put(b, 4, 2, t.timeout);
}

static void opens(F *f, uint32 role, Address peer, uint32 access, Timing t, uint64 first)
{
	uint8 b[19] = {1, 0, HANDLE, 0, (uint8)role, (uint8)peer.type};
	L(L01);
	memset(&f->c, 0, sizeof(f->c));
	f->c.open = TRUE;
	f->c.role = role;
	f->c.access = access;
	f->c.timing = t;
	f->c.base = f->c.anchor = first;
	memcpy(b + 6, peer.b, 6);
	put_timing(b + 12, t);
	le_tell(f, b, 19);
}

static void closes(F *f, uint32 reason)
{
	f->c.open = FALSE;
	tell(f, 5, (uint8[]){0, HANDLE, 0, (uint8)reason}, 4);
}

static void send_version(F *f) { f->c.version.sent = add(f, 3, (const uint8 *)"\14\6\17\0\11\42", 6); }

static void answers(F *f)
{
	uint8 b[12] = {0};
	if (f->c.version.asked && f->c.version.known) {
		L(L24);
		b[0] = (uint8)f->c.version.status;
		b[1] = HANDLE;
		memcpy(b + 3, f->c.version.value, 5);
		f->c.version.asked = FALSE;
		tell(f, 0x0c, b, 8);
	}
	if (f->c.features.asked && f->c.features.known) {
		b[0] = 4;
		b[1] = (uint8)f->c.features.status;
		b[2] = HANDLE;
		b[3] = 0;
		memcpy(b + 4, f->c.features.value, 8);
		f->c.features.asked = FALSE;
		le_tell(f, b, 12);
	}
}

static void not_there(Asked *a)
{
	if (a->sent && !a->known) {
		L(L22);
		a->known = TRUE;
		a->status = 0x1a;
	}
}

/* A packet of LL Control */
static void control(F *f, const uint8 *b, uint32 n)
{
	uint32 what = n << 8 | b[0];
	if (what == 0xc00U && f->c.role && !f->c.changing && le(b + 2, 2) == 0U && timing_fits(timing_at(b + 4, 2))) {
		L(L20);
		f->c.change = timing_at(b + 4, 2);
		f->c.instant = le(b + 10, 2);
		if (((f->c.instant - f->c.event) & 0xffffU) >= 0x7fffU) {
			f->c.ended = 0x28;
		} else {
			f->c.changing = TRUE;
		}
	} else if (what == 0x202U) {
		L(L21);
		f->c.ended = b[1] ? b[1] : 0x13U;
	} else if (what == 0x207U || what == 0x311U) {
		if (b[1] == (f->c.role ? 14U : 8U)) {
			not_there(&f->c.features);
		} else if (b[1] == 12U) {
			not_there(&f->c.version);
		}
	} else if (what == (f->c.role ? 0x908U : 0x90eU)) {
		L(L18);
		add(f, 3, (uint8[9]){9, b[1] & 8U}, 9);
	} else if (what == 0x909U) {
		if (f->c.features.sent) {
			memcpy(f->c.features.value, b + 1, 8);
			f->c.features.known = TRUE;
		}
	} else if (what == 0x60cU) {
		L(L19);
		memcpy(f->c.version.value, b + 1, 5);
		f->c.version.known = TRUE;
		if (!f->c.version.sent) {
			send_version(f);
		}
	} else if (b[0] != 7U && b[0] != 13U && b[0] != 17U) {
		L(L23);
		add(f, 3, (uint8[]){7, b[0]}, 2);
	}
}

static void acknowledged(F *f, uint32 taken)
{
	uint32 packets = 0;
	std_bool end = FALSE;
	for (; f->c.first != taken; f->c.first = (f->c.first + 1U) & 255U) {
		const Packet *p = &f->c.q[f->c.first % PACKETS];
		L(L14);
		packets += p->kind != 3U;
		end |= p->kind == 3U && p->b[0] == 2U;
		f->c.silent = 0;
	}
	if (packets) {
		tell(f, 0x13, (uint8[]){1, HANDLE, 0, (uint8)packets, 0}, 5);
	}
	if (end) {
		L(L15);
		closes(f, 0x16);
	}
}

static std_bool hears_peer(F *f, uint64 start, const uint8 *b, uint32 n)
{
	if (n < 13U || b[6] > 1U || b[11] > 3U || b[12] > 27U || n != 13U + b[12] || (b[11] == 0U) != (b[12] == 0U)) {
		return FALSE;
	}
	if (!f->c.open || le(b + 2, 4) != f->c.access || b[6] == f->c.role) {
		L(L12);
		return TRUE;
	}
	if (((b[9] - f->c.first) & 255U) > ((f->c.next - f->c.first) & 255U)) {
		L(L13);
		return FALSE;
	}
	f->c.heard = TRUE;
	f->c.heard_at = start;
	acknowledged(f, b[9]);
	if (!f->c.open || b[11] == 0U || b[10] != f->c.expected) {
		return TRUE;
	}
	if (b[11] == 3U) {
		if (waits(f) == PACKETS) {
			return TRUE;
		}
		L(L17);
		control(f, b + 13, b[12]);
		answers(f);
	} else {
		L(L16);
		uint8 v[31] = {HANDLE, (uint8)(b[11] == 1U ? 0x10U : 0x20U), b[12]};
		memcpy(v + 4, b + 13, b[12]);
		if (!f->c.ending && !packet(f, 2, v, 4U + b[12], TRUE)) {
			return TRUE;
		}
	}
	f->c.expected = (f->c.expected + 1U) & 255U;
	return TRUE;
}

static uint64 sends(F *f, const uint8 *b, uint32 n, uint32 bytes)
{
	uint64 start = f->air > f->clock ? f->air : f->clock, length = usec(f, 8U * bytes);
	if (f->bus) {
		to_air(f->world, start, length, b, n);
	}
	f->air = start + length;
	return f->air;
}

static uint64 connection_tick(F *f)
{
	uint8 b[40] = {1, CONNECTION};
	uint32 n = 0;
	if (!f->c.open) {
		return UINT64_MAX;
	}
	answers(f);
	if (f->clock < f->c.anchor) {
		L(L04);
		return f->c.anchor;
	}
	if (!f->c.heard && f->c.event >= 6U) {
		L(L05);
		closes(f, 0x3e);
		return UINT64_MAX;
	}
	if (f->c.heard && f->clock > f->c.heard_at && f->clock - f->c.heard_at >= usec(f, f->c.timing.timeout * 10000U)) {
		L(L06);
		closes(f, f->c.ending ? 0x16 : 8);
		return UINT64_MAX;
	}
	if (f->c.changing && f->c.event == f->c.instant) {
		uint8 v[10] = {3, 0, HANDLE};
		L(L07);
		f->c.changing = FALSE;
		f->c.timing = f->c.change;
		f->c.base = f->c.anchor;
		f->c.base_event = f->c.event;
		put_timing(v + 4, f->c.timing);
		le_tell(f, v, 10);
	}
	L(L08);
	put(b, 2, 4, f->c.access);
	b[6] = (uint8)f->c.role;
	put(b, 7, 2, f->c.event);
	b[9] = (uint8)f->c.expected;
	if (f->c.first != f->c.next) {
		if (f->c.silent == 4U) {
			L(L09);
			f->c.next = f->c.first;
			f->c.silent = 0;
		} else {
			f->c.silent++;
		}
	}
	if (f->c.next != f->c.end) {
		const Packet *p = &f->c.q[f->c.next % PACKETS];
		n = p->size;
		b[10] = (uint8)f->c.next;
		b[11] = (uint8)p->kind;
		b[12] = (uint8)n;
		memcpy(b + 13, p->b, n);
		f->c.next = (f->c.next + 1U) & 255U;
	}
	sends(f, b, 13U + n, 10U + n);
	if (f->c.ended) {
		L(L10);
		closes(f, f->c.ended);
		return UINT64_MAX;
	}
	L(L11);
	f->c.event = (f->c.event + 1U) & 0xffffU;
	uint32 events = (f->c.event - f->c.base_event) & 0xffffU;
	f->c.anchor = f->c.base + usec(f, (uint64)events * f->c.timing.interval * 1250U);
	if (events == 0x8000U) {
		f->c.base = f->c.anchor;
		f->c.base_event = f->c.event;
	}
	return f->c.anchor;
}

/* The air outside of a connection */

static Address mine(const F *f, uint32 type)
{
	Address a = {type, {0}};
	memcpy(a.b, type ? f->random : f->own, 6);
	return a;
}

static std_bool is(Address a, uint32 type, const uint8 *b) { return a.type == type && memcmp(a.b, b, 6) == 0; }

static uint64 advertises(F *f)
{
	if (!f->adv.on) {
		return UINT64_MAX;
	}
	if (f->clock >= f->adv.next) {
		uint32 more = f->adv.type == 3U ? 0U : f->adv.more;
		Address own = mine(f, f->adv.own);
		uint8 b[80] = {1, ADVERTISING, 0, (uint8)f->adv.type, (uint8)own.type};
		L(A01);
		memcpy(b + 5, own.b, 6);
		b[11] = (uint8)f->adv.size;
		b[12] = (uint8)more;
		memcpy(b + 13, f->adv.b, f->adv.size);
		memcpy(b + 13 + f->adv.size, f->adv.more_b, more);
		for (uint32 i = 0; i < 3U; i++) {
			if (f->adv.channels >> i & 1U) {
				b[2] = (uint8)(37U + i);
				sends(f, b, 13U + f->adv.size + more, 16U + f->adv.size);
			}
		}
		L(A02);
		f->adv.dice ^= f->adv.dice << 13;
		f->adv.dice ^= f->adv.dice >> 17;
		f->adv.dice ^= f->adv.dice << 5;
		f->adv.next += usec(f, f->adv.interval * 625U + f->adv.dice % 10001U);
	}
	return f->adv.next;
}

static std_bool listens(const F *f, uint32 interval, uint32 window, uint64 since, uint64 start, uint32 channel)
{
	uint64 length = usec(f, interval * 625U);
	L(A04);
	return start >= since && (start - since) % length < usec(f, window * 625U) && (start - since) / length % 3U == channel - 37U;
}

static void report(F *f, Address who, uint32 event, const uint8 *b, uint32 n)
{
	uint8 v[50] = {0x3e, (uint8)(12U + n), 2, 1, (uint8)event, (uint8)who.type};
	if (!(f->le_mask[0] & 2U)) {
		return;
	}
	if (f->scan.once) {
		for (uint32 i = 0; i < f->scan.count && i < SEEN; i++) {
			if (f->scan.seen[i].event == event && is(who, f->scan.seen[i].who.type, f->scan.seen[i].who.b)) {
				L(A06);
				return;
			}
		}
		f->scan.seen[f->scan.count % SEEN].event = event;
		f->scan.seen[f->scan.count++ % SEEN].who = who;
	}
	L(A05);
	memcpy(v + 6, who.b, 6);
	v[12] = (uint8)n;
	memcpy(v + 13, b, n);
	v[13 + n] = (uint8)-50;
	(void)packet(f, 4, v, 14U + n, TRUE);
}

static void asks_for(F *f, uint32 channel)
{
	Address own = mine(f, f->wish.own);
	uint8 b[29] = {1, CONNECT, (uint8)channel, (uint8)own.type};
	uint32 access = 2166136261U + f->wish.connections++;
	L(A08);
	memcpy(b + 4, own.b, 6);
	b[10] = (uint8)f->wish.peer.type;
	memcpy(b + 11, f->wish.peer.b, 6);
	for (uint32 i = 3; i < 17U; i++) {
		access = (access ^ b[i]) * 16777619U;
	}
	put(b, 17, 4, access);
	put(b, 21, 2, 4);
	put_timing(b + 23, f->wish.timing);
	uint64 end = sends(f, b, 29, 44);
	f->wish.on = FALSE;
	opens(f, 0, f->wish.peer, access, f->wish.timing, end + usec(f, 6250));
}

static std_bool hears(F *f, uint64 start, const uint8 *b, uint32 n)
{
	if (n >= 2U && b[0] == 1U && b[1] == CONNECTION) {
		return hears_peer(f, start, b, n);
	}
	if (n >= 13U && b[0] == 1U && b[1] == ADVERTISING && b[2] >= 37U && b[2] < 40U && (b[3] == 0U || b[3] == 2U || b[3] == 3U) && b[4] <= 1U && b[11] <= 31U && b[12] <= 31U &&
		n == 13U + b[11] + b[12]) {
		Address who = {b[4], {0}};
		L(A03);
		memcpy(who.b, b + 5, 6);
		if (f->scan.on && listens(f, f->scan.interval, f->scan.window, f->scan.since, start, b[2])) {
			report(f, who, b[3], b + 13, b[11]);
			if (f->scan.active && b[3] != 3U) {
				L(A07);
				report(f, who, 4, b + 13 + b[11], b[12]);
			}
		}
		if (f->wish.on && b[3] == 0U && is(who, f->wish.peer.type, f->wish.peer.b) && listens(f, f->wish.interval, f->wish.window, f->wish.since, start, b[2])) {
			asks_for(f, b[2]);
		}
		return TRUE;
	}
	if (n == 29U && b[0] == 1U && b[1] == CONNECT && b[3] <= 1U && b[10] <= 1U && timing_fits(timing_at(b + 23, 2)) && le(b + 21, 2) <= le(b + 23, 2)) {
		if (f->adv.on && f->adv.type == 0U && is(mine(f, f->adv.own), b[10], b + 11)) {
			Address who = {b[3], {0}};
			L(A09);
			memcpy(who.b, b + 4, 6);
			f->adv.on = FALSE;
			opens(f, 1, who, le(b + 17, 4), timing_at(b + 23, 2), start + usec(f, 352) + usec(f, (1U + le(b + 21, 2)) * 1250U));
		}
		return TRUE;
	}
	L(A10);
	return FALSE;
}

/* The commands of the host */

typedef struct { uint32 status, only, n; uint8 b[256]; } Reply;

static void fresh(F *f)
{
	L(Z02);
	memset(f->name, 0, sizeof(f->name));
	memcpy(f->name, f->bcm43455 ? "BCM4345C0" : "BCM43430A1", 10U);
	memcpy(f->mask, "\377\377\377\377\377\37\0", 8);
	memset(f->class_, 0, 3);
	memset(f->le_host, 0, 2);
	memcpy(f->page, "\0\40", 2);
	memcpy(f->accept, "\0\37", 2);
	memcpy(f->iac, "\1\63\213\236", 4);
	memcpy(f->activity, "\0\10\22", 4);
	f->scan_on = f->page_type = 0;
	memset(f->random, 0, 6);
	f->rand_state = 2166136261U;
	for (unsigned i = 0; i < 6; i++) {
		f->rand_state = (f->rand_state ^ f->own[i]) * 16777619U;
	}
	f->rand_state |= 1U;
	memcpy(f->le_mask, "\37\0\0\0\0\0\0", 8);
	memset(&f->adv, 0, sizeof(f->adv));
	memset(&f->scan, 0, sizeof(f->scan));
	memset(&f->wish, 0, sizeof(f->wish));
	memset(&f->c, 0, sizeof(f->c));
	f->adv.interval = 0x800;
	f->adv.channels = 7;
	f->scan.interval = f->scan.window = 0x10;
}

static std_bool may_connect(const F *f) { return !f->c.open && !f->wish.on && !f->wish.cancelled; }
static std_bool has(const F *f, uint32 type) { return !type || memcmp(f->random, "\0\0\0\0\0", 6) != 0; }

static uint32 about_connection(F *f, uint32 command, const uint8 *b)
{
	if (!f->c.open || le(b, 2) != HANDLE) {
		L(E11);
		return NO_LINK;
	}
	if (command == 0x406U) {
		if (memchr("\5\23\24\25\32\51\73", b[2], 7) == NULL) {
			return WRONG;
		}
		if (f->c.ending) {
			return NOT_NOW;
		}
		L(E12);
		f->c.end = f->c.next;
		f->c.ending = add(f, 3, (uint8[]){2, b[2]}, 2);
		return f->c.ending ? OK : NOT_NOW;
	}
	if (command == 0x2013U) {
		uint8 v[12] = {0, 1};
		Timing t = timing_at(b + 2, 4);
		if (le(b + 4, 2) < t.interval || le(b + 4, 2) > 3200U || !timing_fits(t)) {
			return WRONG;
		}
		if (f->c.role || f->c.changing || f->c.ending) {
			return NOT_NOW;
		}
		L(E15);
		f->c.change = t;
		f->c.instant = (f->c.event + 20U) & 0xffffU;
		put_timing(v + 4, t);
		put(v, 10, 2, f->c.instant);
		f->c.changing = add(f, 3, v, 12);
		return f->c.changing ? OK : NOT_NOW;
	}
	Asked *a = command == 0x41dU ? &f->c.version : &f->c.features;
	a->asked = TRUE;
	if (a->known || a->sent) {
		return OK;
	}
	if (command == 0x41dU) {
		L(E13);
		send_version(f);
	} else {
		L(E14);
		a->sent = add(f, 3, (uint8[9]){f->c.role ? 14 : 8, 8}, 9);
	}
	return OK;
}

static uint32 le_command(F *f, uint32 command, const uint8 *b, Reply *r)
{
	uint32 least = le(b, 2), most = le(b + 2, 2);
	switch (command) {
	case 0x2001: memcpy(f->le_mask, b, 8); return OK;
	case 0x2005:
		if (f->adv.on || f->scan.on || f->wish.on) {
			return NOT_NOW;
		}
		L(E02);
		memcpy(f->random, b, 6);
		return OK;
	case 0x2006:
		if (f->adv.on) {
			return NOT_NOW;
		}
		if (least < 0x20U || most > 0x4000U || least > most || b[4] == 1U || b[4] > 3U || b[5] > 1U || b[13] == 0U || b[13] > 7U || b[14]) {
			return WRONG;
		}
		L(E03);
		f->adv.interval = least;
		f->adv.type = b[4];
		f->adv.own = b[5];
		f->adv.channels = b[13];
		return OK;
	case 0x2008: case 0x2009:
		if (b[0] > 31U) {
			return WRONG;
		}
		L(E04);
		*(command == 0x2008U ? &f->adv.size : &f->adv.more) = b[0];
		memcpy(command == 0x2008U ? f->adv.b : f->adv.more_b, b + 1, b[0]);
		return OK;
	case 0x200a:
		if (b[0] > 1U || (b[0] && !has(f, f->adv.own))) {
			return WRONG;
		}
		if (b[0] && !f->adv.on && f->adv.type == 0U && !may_connect(f)) {
			return NOT_NOW;
		}
		L(E09);
		if (b[0] && !f->adv.on) {
			Address own = mine(f, f->adv.own);
			f->adv.next = f->clock;
			f->adv.dice = 2166136261U;
			for (int i = 0; i < 6; i++) {
				f->adv.dice = (f->adv.dice ^ own.b[i]) * 16777619U;
			}
			f->adv.dice |= 1U;
		}
		f->adv.on = b[0];
		return OK;
	case 0x200b:
		if (f->scan.on) {
			return NOT_NOW;
		}
		if (b[0] > 1U || le(b + 1, 2) < 4U || le(b + 1, 2) > 0x4000U || le(b + 3, 2) < 4U || le(b + 3, 2) > le(b + 1, 2) || b[5] > 1U || b[6]) {
			return WRONG;
		}
		L(E05);
		f->scan.active = b[0];
		f->scan.interval = le(b + 1, 2);
		f->scan.window = le(b + 3, 2);
		f->scan.own = b[5];
		return OK;
	case 0x200c:
		if (b[0] > 1U || b[1] > 1U || (b[0] && !has(f, f->scan.own))) {
			return WRONG;
		}
		L(E10);
		if (b[0]) {
			f->scan.since = f->scan.on ? f->scan.since : f->clock;
			f->scan.count = 0;
		}
		f->scan.on = b[0];
		f->scan.once = b[1];
		return OK;
	case 0x200d: {
		Timing t = timing_at(b + 13, 4);
		if (!may_connect(f) || (f->adv.on && f->adv.type == 0U)) {
			return NOT_NOW;
		}
		if (least < 4U || least > 0x4000U || most < 4U || most > least || b[4] || b[5] > 1U || b[12] > 1U || !has(f, b[12]) || le(b + 15, 2) < t.interval || le(b + 15, 2) > 3200U ||
			!timing_fits(t)) {
			return WRONG;
		}
		L(E06);
		f->wish.on = TRUE;
		f->wish.interval = least;
		f->wish.window = most;
		f->wish.since = f->clock;
		f->wish.own = b[12];
		f->wish.peer.type = b[5];
		memcpy(f->wish.peer.b, b + 6, 6);
		f->wish.timing = t;
		return OK;
	}
	case 0x200e:
		if (!f->wish.on) {
			return NOT_NOW;
		}
		L(E07);
		f->wish.on = FALSE;
		f->wish.cancelled = TRUE;
		return OK;
	case 0x2013: case 0x2016: return about_connection(f, command, b);
	default: break;
	}
	if (command == 0x2018U) {
		L(E16);
		r->n = 8;
		for (unsigned i = 0; i < 8; i += 4) {
			f->rand_state ^= f->rand_state << 13;
			f->rand_state ^= f->rand_state >> 17;
			f->rand_state ^= f->rand_state << 5;
			put(r->b, i, 4, f->rand_state);
		}
		return OK;
	}
	L(E08);
	r->n = command == 0x2002U ? 3 : command == 0x2003U || command == 0x201cU ? 8 : 1;
	if (command == 0x2003U) {
		r->b[0] = 8;
	} else {
		memcpy(r->b, command == 0x2002U ? "\33\0\10" : command == 0x201cU ? "\367\167\377\17\0\0\0" : "", r->n);
	}
	return OK;
}

/* A setting: its command to write, the one to read (0: none), its size, and the most that its first byte may be */
static std_bool kept(F *f, uint32 command, const uint8 *b, uint32 n, Reply *r)
{
	const struct { uint32 write, read, size, most; uint8 *at; } all[] = {
		{0xc01, 0, 8, 255, f->mask}, {0xc13, 0xc14, 248, 255, f->name}, {0xc16, 0xc15, 2, 255, f->accept}, {0xc18, 0xc17, 2, 255, f->page}, {0xc1a, 0xc19, 1, 3, &f->scan_on},
		{0xc24, 0xc23, 3, 255, f->class_}, {0xc1c, 0xc1b, 4, 255, f->activity}, {0xc3a, 0xc39, 4, 1, f->iac}, {0xc47, 0xc46, 1, 1, &f->page_type}, {0xc6d, 0xc6c, 2, 1, f->le_host}
	};
	for (size_t i = 0; i < PART_COUNT(all); i++) {
		if (command == all[i].write) {
			if (n != all[i].size || b[0] > all[i].most || (command == 0xc3aU && b[0] != 1U) || (command == 0xc6dU && b[1] > 1U)) {
				r->status = WRONG;
			} else {
				L(R01);
				memcpy(all[i].at, b, n);
			}
			return TRUE;
		}
		if (command && command == all[i].read) {
			L(R02);
			r->n = all[i].size;
			memcpy(r->b, all[i].at, r->n);
			return TRUE;
		}
	}
	return FALSE;
}

static void basic(F *f, uint32 command, const uint8 *b, uint32 n, Reply *r)
{
	static const uint8 commands[64] = {[0] = 0x20, [2] = 0x80, [5] = 0xc0, [6] = 1, [7] = 0xff, [8] = 3, [9] = 7, [11] = 0x70, [13] = 3, [14] = 0xb8, [15] = 2, [24] = 0x60, [25] = 0xf7,
		[26] = 0x7f, [27] = 0xa4, [28] = 8};
	const struct { uint32 command, size; const void *b; } constants[] = {
		{0x1001, 8, f->bcm43455 ? "\7\0\0\7\17\0\31\141" : "\6\0\20\6\17\0\11\42"},
		{0x1002, 64, commands}, {0x1003, 8, "\0\0\0\0\140\0\0"}, {0x1005, 7, "\373\0\0\1\0\0"},
		{0x1009, 6, f->own}, {0xfc79, 6, f->bcm43455 ? "\153\0\0\0\0" : "\102\0\0\0\0"},
		{0xfc6e, 8, f->bcm43455 ? "\57\0\0\0\0\0\0" : "\0\0\0\0\0\0\0"}, {0xc25, 2, "\140"}, {0xc38, 1, "\1"}
	};
	static const struct { uint32 command, size; } sizes[] = {{0x2001, 8}, {0x2002, 0}, {0x2003, 0}, {0x2005, 6}, {0x2006, 15}, {0x2007, 0}, {0x2008, 32}, {0x2009, 32}, {0x200a, 1},
		{0x200b, 7}, {0x200c, 2}, {0x200d, 25}, {0x200e, 0}, {0x200f, 0}, {0x2013, 14}, {0x2016, 2}, {0x2018, 0}, {0x201c, 0}};
	if (command == 0xc03U) {
		L(R03);
		if (n) {
			r->status = WRONG;
		} else {
			fresh(f);
		}
		return;
	}
	if (command == 0xc05U) {
		r->status = n == 1U && b[0] == 0U ? OK : WRONG;
		return;
	}
	if (command == 0x406U || command == 0x41dU) {
		r->only = TRUE;
		r->status = n == (command == 0x406U ? 3U : 2U) ? about_connection(f, command, b) : WRONG;
		return;
	}
	for (size_t i = 0; i < PART_COUNT(sizes); i++) {
		if (command == sizes[i].command) {
			L(E01);
			r->only = command == 0x200dU || command == 0x2013U || command == 0x2016U;
			r->status = n == sizes[i].size ? le_command(f, command, b, r) : WRONG;
			return;
		}
	}
	std_bool known = kept(f, command, b, n, r);
	for (size_t i = 0; i < PART_COUNT(constants); i++) {
		if (command == constants[i].command) {
			L(R04);
			known = TRUE;
			r->n = constants[i].size;
			memcpy(r->b, constants[i].b, r->n);
		}
	}
	if (!known) {
		L(R05);
		r->status = NOT_KNOWN;
	} else if (r->n && n) {
		r->n = 0;
		r->status = WRONG;
	}
}

#ifndef VHCI
static uint32 patch(F *f, uint32 command, const uint8 *b, uint32 n)
{
	uint32 at = n >= 4U ? le(b, 4) : 0U;
	if (command == 0xfc2eU) {
		if (n) {
			return WRONG;
		}
		L(C02);
		f->loading = TRUE;
		f->bytes = f->records = f->end_at = 0;
		f->first_at = UINT32_MAX;
		return OK;
	}
	if (!f->loading) {
		return NOT_NOW;
	}
	if (command == 0xfc4cU) {
		uint32 past = at + n - 4U;
		if (n < 5U || !((at >= 0x200000U && past <= 0x240000U) ||
				(f->bcm43455 && at >= 0xd0000U && past <= 0xe0000U))) {
			return WRONG;
		}
		L(C03);
		n -= 4U;
		f->first_at = at < f->first_at ? at : f->first_at;
		f->end_at = at + n > f->end_at ? at + n : f->end_at;
		f->bytes += n;
		f->records++;
		return OK;
	}
	if (n != 4U || !f->records || (at != UINT32_MAX && (at < f->first_at || at >= f->end_at))) {
		return WRONG;
	}
	L(C04);
	f->loading = FALSE;
	f->next_baud = 115200;
	return OK;
}

#endif

static void does_command(F *f)
{
	Reply r = {0};
	const uint8 *b = f->in + 4;
	uint32 command = le(f->in + 1, 2), n = f->in[3];
	if (f->count > OUT - REPLY) {
		L(H06);
		return;
	}
	L(H05);
#ifdef VHCI
	if (command >= 0xfc00U) {
		r.status = NOT_KNOWN;
	} else {
#else
	if (command == 0xfc18U) {
		uint32 baud = n == 6U ? le(b + 2, 4) : 0U;
		r.status = WRONG;
		if (baud >= 9600U && baud <= 3000000U) {
			L(C01);
			f->next_baud = baud;
			r.status = OK;
		}
	} else if (command == 0xfc2eU || command == 0xfc4cU || command == 0xfc4eU) {
		r.status = patch(f, command, b, n);
	} else {
#endif
		L(C05);
		basic(f, command, b, n, &r);
	}
	uint8 *to = f->out + f->count;
	to[0] = 4;
	if (r.only) {
		memcpy(to + 1, (uint8[]){0x0f, 4, (uint8)r.status, 1, f->in[1], f->in[2]}, 6);
		f->count += 7U;
	} else {
		memcpy(to + 1, (uint8[]){0x0e, (uint8)(4U + r.n), 1, f->in[1], f->in[2], (uint8)r.status}, 6);
		memcpy(to + 7, r.b, r.n);
		f->count += 7U + r.n;
	}
}

static void does_data(F *f)
{
	const uint8 *b = f->in + 1;
	uint32 n = f->used - 1U, packets = 0;
	if (n < 5U || n > 31U || le(b + 2, 2) != n - 4U || !f->c.open || f->c.ending || (le(b, 2) & 0xfffU) != HANDLE || le(b, 2) >> 12 > 1U) {
		return;
	}
	for (uint32 i = 0; i < waits(f); i++) {
		packets += f->c.q[(f->c.first + i) % PACKETS].kind != 3U;
	}
	if (packets < 8U && add(f, le(b, 2) >> 12 ? 1 : 2, b + 4, n - 4U)) {
		L(L03);
	}
}

static uint64 from_host(F *f, uint8 byte)
{
	static const uint8 sizes[] = {0, 4, 5, 4, 3, 5};

	if (!f->on || f->ready) {
		L(H01);
		return UINT64_MAX;
	}
#ifndef VHCI
	uint32 difference = f->rate > f->baud ? f->rate - f->baud : f->baud - f->rate, before = f->count;
	if (difference > f->baud / 50U) {
		L(H02);
		f->used = 0;
		return UINT64_MAX;
	}
#endif
	if (!f->used) {
		if (byte == 0U || byte > 5U) {
			L(H03);
			return 0;
		}
		f->needed = sizes[byte];
	}
	L(H04);
	if (f->used < 259U) {
		f->in[f->used] = byte;
	}
	f->used++;
	const uint8 *b = f->in;
	if (f->used == sizes[b[0]]) {
		f->needed += b[0] == 2U ? le(b + 3, 2) : b[0] == 5U ? le(b + 3, 2) & 0x3fffU : b[b[0] == 4U ? 2 : 3];
	}
	if (f->used == f->needed) {
		if (b[0] == 1U) {
			does_command(f);
		} else if (b[0] == 2U && f->used <= 259U) {
			L(H07);
			does_data(f);
		} else {
			L(H08);
		}
		f->used = 0;
#ifdef VHCI
		f->sent = TRUE;
		L(V04);
#endif
	}
#ifndef VHCI
	if (f->count > before) {
		to_cts(f->world, FALSE);
	}
#endif
	return 0;
}

/* The chip */

#ifndef VHCI
static void power(F *f, std_bool on)
{
	L(Z01);
	f->on = on;
	f->baud = 115200;
	f->next_baud = 0;
	f->byte_at = f->air = 0;
	f->used = f->needed = f->count = 0;
	f->loading = FALSE;
	fresh(f);
	if (f->bus) {
		to_bus(f->world, on);
	}
	to_cts(f->world, FALSE);
	f->ready = on ? f->clock + usec(f, 1000) : 0U;
}

#endif

static uint64 tick(F *f)
{
	uint64 next = UINT64_MAX, other;
#ifndef VHCI
	if (f->ready && f->clock >= f->ready) {
		L(U01);
		f->ready = 0;
		to_cts(f->world, TRUE);
	}
	if (f->byte_at && f->clock >= f->byte_at) {
		L(U02);
		to_uart(f->world, f->out[0]);
		memmove(f->out, f->out + 1, --f->count);
		f->byte_at = 0;
		if (!f->count) {
			L(U04);
			f->baud = f->next_baud ? f->next_baud : f->baud;
			f->next_baud = 0;
			to_cts(f->world, TRUE);
		}
	}
	if (f->count && f->rts && !f->byte_at) {
		L(U03);
		f->byte_at = f->clock + (10U * f->hz + f->baud - 1U) / f->baud;
	}
	next = f->byte_at ? f->byte_at : f->ready ? f->ready : next;
#endif
	if (f->on) {
		if (f->wish.cancelled) {
			f->wish.cancelled = FALSE;
			le_tell(f, (uint8[19]){1, 2}, 19);
		}
		other = advertises(f);
		next = other < next ? other : next;
		other = connection_tick(f);
		next = other < next ? other : next;
	}
	L(T01);
	return next == UINT64_MAX ? next : next - f->clock;
}

static void x_asked(PartX *to, const Asked *a)
{
	part_x(to, "sent", a->sent);
	part_x(to, "asked", a->asked);
	part_x(to, "known", a->known);
	if (a->known) {
		part_x(to, "status", a->status);
		part_x_bytes(to, "value", a->value, 8);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
#ifdef VHCI
	part_x(to, "status", f->status);
	part_x(to, "sent", f->sent);
	part_x(to, "remaining", f->remaining);
	for (unsigned i = 0; i < 4; i++) {
		part_x(to, "words", f->words[i]);
	}
#else
	part_x(to, "powered", f->on);
	part_x(to, "ready", f->ready);
	part_x(to, "next_byte", f->byte_at);
#endif
	part_x(to, "radio.air_end", f->air);
#ifndef VHCI
	part_x(to, "baud", f->baud);
	part_x(to, "next_baud", f->next_baud);
#endif
	part_x(to, "used", f->used);
	if (f->used) {
		part_x(to, "needed", f->needed);
		part_x(to, "packet", f->in[0]);
		part_x_bytes(to, "packet", f->in + 1, (f->used < 259U ? f->used : 259U) - 1U);
	}
	part_x(to, "count", f->count);
	part_x_bytes(to, "output", f->out, f->count);
#ifndef VHCI
	part_x(to, "loading", f->loading);
	if (f->loading) {
		part_x(to, "bytes", f->bytes);
		part_x(to, "records", f->records);
		part_x(to, "first", f->first_at);
		part_x(to, "end", f->end_at);
	}
#endif
	part_x_bytes(to, "name", f->name, 248);
	part_x_bytes(to, "event_mask", f->mask, 8);
	part_x_bytes(to, "device_class", f->class_, 3);
	part_x_bytes(to, "le_host", f->le_host, 2);
	part_x_bytes(to, "page_timeout", f->page, 2);
	part_x_bytes(to, "accept_timeout", f->accept, 2);
	part_x(to, "scan_enable", f->scan_on);
	part_x_bytes(to, "iac", f->iac, 4);
	part_x_bytes(to, "page_scan", f->activity, 4);
	part_x(to, "page_type", f->page_type);
	part_x_bytes(to, "random_address", f->random, 6);
	part_x(to, "rand_state", f->rand_state);
	part_x_bytes(to, "event_mask", f->le_mask, 8);
	part_x(to, "advertiser.interval", f->adv.interval);
	part_x(to, "advertiser.type", f->adv.type);
	part_x(to, "advertiser.own_type", f->adv.own);
	part_x(to, "advertiser.channels", f->adv.channels);
	part_x(to, "advertiser.data.length", f->adv.size);
	part_x_bytes(to, "advertiser.data.bytes", f->adv.b, f->adv.size);
	part_x(to, "advertiser.response.length", f->adv.more);
	part_x_bytes(to, "advertiser.response.bytes", f->adv.more_b, f->adv.more);
	part_x(to, "advertiser.enabled", f->adv.on);
	if (f->adv.on) {
		part_x(to, "advertiser.next", f->adv.next);
		part_x(to, "advertiser.random", f->adv.dice);
	}
	part_x(to, "scanner.listening.interval", f->scan.interval);
	part_x(to, "scanner.listening.window", f->scan.window);
	part_x(to, "scanner.active", f->scan.active);
	part_x(to, "scanner.own_type", f->scan.own);
	part_x(to, "scanner.enabled", f->scan.on);
	if (f->scan.on) {
		part_x(to, "scanner.listening.since", f->scan.since);
		part_x(to, "scanner.filter", f->scan.once);
		if (f->scan.once) {
			part_x(to, "scanner.seen_count", f->scan.count);
			for (uint32 i = 0; i < f->scan.count && i < SEEN; i++) {
				part_x(to, "event", f->scan.seen[i].event);
				part_x(to, "address.type", f->scan.seen[i].who.type);
				part_x_bytes(to, "address.value", f->scan.seen[i].who.b, 6);
			}
		}
	}
	part_x(to, "initiator.connections", f->wish.connections);
	part_x(to, "initiator.cancelled", f->wish.cancelled);
	part_x(to, "initiator.enabled", f->wish.on);
	if (f->wish.on) {
		part_x(to, "initiator.listening.interval", f->wish.interval);
		part_x(to, "initiator.listening.window", f->wish.window);
		part_x(to, "initiator.listening.since", f->wish.since);
		part_x(to, "initiator.own_type", f->wish.own);
		part_x(to, "initiator.peer.type", f->wish.peer.type);
		part_x_bytes(to, "initiator.peer.value", f->wish.peer.b, 6);
		part_x(to, "initiator.timing.interval", f->wish.timing.interval);
		part_x(to, "initiator.timing.latency", f->wish.timing.latency);
		part_x(to, "initiator.timing.timeout", f->wish.timing.timeout);
	}
	part_x(to, "open", f->c.open);
	if (!f->c.open) {
		return;
	}
	part_x(to, "role", f->c.role);
	part_x(to, "access", f->c.access);
	part_x(to, "timing.interval", f->c.timing.interval);
	part_x(to, "timing.timeout", f->c.timing.timeout);
	part_x(to, "base", f->c.base);
	part_x(to, "base_event", f->c.base_event);
	part_x(to, "event", f->c.event);
	part_x(to, "anchor", f->c.anchor);
	part_x(to, "heard", f->c.heard);
	if (f->c.heard) {
		part_x(to, "heard_at", f->c.heard_at);
	}
	part_x(to, "silent_events", f->c.silent);
	part_x(to, "expected", f->c.expected);
	part_x(to, "ending", f->c.ending);
	part_x(to, "ended", f->c.ended);
	x_asked(to, &f->c.version);
	x_asked(to, &f->c.features);
	part_x(to, "changing", f->c.changing);
	if (f->c.changing) {
		part_x(to, "instant", f->c.instant);
		part_x(to, "change.interval", f->c.change.interval);
		part_x(to, "change.latency", f->c.change.latency);
		part_x(to, "change.timeout", f->c.change.timeout);
	}
	part_x(to, "first", f->c.first);
	part_x(to, "next", f->c.next);
	part_x(to, "end", f->c.end);
	for (uint32 i = 0; i < waits(f); i++) {
		const Packet *p = &f->c.q[(f->c.first + i) % PACKETS];
		part_x(to, "kind", p->kind);
		part_x(to, "length", p->size);
		part_x_bytes(to, "bytes", p->b, p->size);
	}
}

#endif
