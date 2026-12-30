/* F of docs/design/state/sdio-card.md: the Wi-Fi chip on an SDIO bus. The world gives cable_receive and cable_send.
 * SPDX-License-Identifier: MIT
 */
#ifndef SDIO_CARD_FORMULA_H
#define SDIO_CARD_FORMULA_H

#include "part_check.h"
#include "athrill_protocol_sd.h"

#include <stdio.h>
#include <string.h>

#define LINES(X) X(Z01) X(Z02) X(C01) X(C02) X(C03) X(C04) X(C05) X(C06) X(T01) X(T02) X(T03) X(T04) X(T05) X(I01) X(I02) X(I03) X(I04) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(B10) X(B11) X(B12) \
	X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(P07) X(P08) X(P09) X(P10) X(P11) X(P12) X(P13) \
	X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(S07) X(S08) X(S09) X(S10) X(S11) X(S12) \
	X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(M07) X(M08) X(M09) X(M10) X(M11) X(M12) X(M13) \
	X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) X(V11) X(V12) X(V13) X(V14) X(V15) X(V16) \
	X(J01) X(J02) X(J03) X(J04) X(J05) X(J06) X(J07) X(D01) X(D02) X(D03) X(D04) X(D05) X(K01) X(K02) X(K03) X(K04) X(K05) X(R01)
PART_LINES(LINES);

enum { RAM_SIZE = 800 * 1024, FRAME = 8204, FRAMES = 4, ETHERNET_MOST = 1518 };
enum { AUTH, WSEC, WPA, MPC, ALLMULTI, SLEEP, ROAM, BEACON, BAND, PROMISC, BURST, POWER, TIMES, ALIGN = TIMES + 3, SETTINGS };
typedef struct { uint32 type, status, reason, link; } Told;
typedef struct { uint32 size; uint8 b[FRAME]; } Queued;

typedef struct {
	const uint8 *ssid;	/* P: its size, and the bytes */
	uint32 ssid_size;
	uint8 own[6];
	uint64 hz;
	std_bool cable, cr4;
	void *world;

	uint64 clock, look;
	struct { uint32 fn, at, size; std_bool write, on, moved; } t;
	std_bool selected;
	uint32 enable, ready, ints, pend, bus, power, control, piece[3];

	uint32 image, vars, end;
	std_bool wrong, runs;
	uint32 status, mask, box, host, mark, wake, sr, window, hsi, dev, pulls, sleep, pmu, pda[8], bank, io[5], rst[5];
	uint32 vector, control_index, chip_control[8];
	uint8 ram[RAM_SIZE];

	Queued q[FRAMES], in;
	uint32 count, at;
	uint8 rx, tx, limit;
	std_bool synced;

	std_bool up, clm, loading;
	uint32 clm_size, clm_id;
	struct { std_bool on, begun, stop; uint32 sync, hit, end; uint64 start; } scan;
	Told told[4];
	uint32 tells;
	std_bool joined, allowed, ie;
	uint32 sent, got, many;
	uint64 sent_bytes, got_bytes;
	uint32 set[SETTINGS];
	uint8 mac[6], events[27], country[12], multi[196], prefer[12];
	uint32 multi_size, prefer_size;
} F;

static uint32 cable_receive(void *world, uint8 *frame);
static void cable_send(void *world, const uint8 *frame, uint32 size);
static void tell_line(void *world, std_bool level);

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

static void big(uint8 *b, uint32 at, uint32 n, uint32 v)
{
	for (uint32 i = 0; i < n; i++) {
		b[at + i] = (uint8)(v >> 8 * (n - 1U - i));
	}
}

static void pick(uint32 *reg, uint32 byte, uint8 v) { *reg = (*reg & ~(0xffU << 8 * byte)) | (uint32)v << 8 * byte; }

/* The access point: P */
static const uint8 point[6] = {2, 0, 0, 0, 0, 6}, rates[12] = {0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36, 48, 72, 96, 108}, all[6] = {255, 255, 255, 255, 255, 255};

static uint32 elements(const F *f, uint8 *b)
{
	uint32 n = f->ssid_size;
	b[0] = 0;
	b[1] = (uint8)n;
	memcpy(b + 2, f->ssid, n);
	memcpy(b + 2 + n, "\1\10", 2);
	memcpy(b + 4 + n, rates, 8);
	memcpy(b + 12 + n, "\3\1\6\5\4\0\1\0\0\62\4", 11);
	memcpy(b + 23 + n, rates + 8, 4);
	return 27 + n;
}

static uint32 network(const F *f, uint8 *b)
{
	uint32 n = elements(f, b + 128);
	put(b, 0, 4, 109);
	put(b, 4, 4, 128 + n);
	memcpy(b + 8, point, 6);
	put(b, 14, 2, 100);
	put(b, 16, 2, 1);
	b[18] = (uint8)f->ssid_size;
	memcpy(b + 19, f->ssid, f->ssid_size);
	put(b, 52, 4, 12);
	memcpy(b + 56, rates, 12);
	put(b, 72, 2, 0x1006);
	b[76] = 1;
	put(b, 78, 2, (uint32)-50);
	b[88] = 6;
	put(b, 116, 2, 128);
	put(b, 120, 4, n);
	return 128 + n;
}

static std_bool is_point(const uint8 *b) { return memcmp(b, point, 6) == 0; }

/* The frames between the chip and the driver */

static int push(F *f, uint32 channel, const uint8 *b, uint32 n)
{
	if (f->count == FRAMES || n > FRAME - 12U) {
		return -1;
	}
	L(S01);
	Queued *q = &f->q[f->count++];
	f->limit = (uint8)(f->tx + FRAMES);
	q->size = 12 + n;
	memset(q->b, 0, 12);
	put(q->b, 0, 2, q->size);
	put(q->b, 2, 2, ~q->size);
	q->b[4] = f->rx++;
	q->b[5] = (uint8)channel;
	q->b[7] = 12;
	q->b[9] = f->limit;
	if (n) {
		memcpy(q->b + 12, b, n);
	}
	return 0;
}

static void pop(F *f)
{
	L(S02);
	f->at = 0;
	f->count--;
	memmove(f->q, f->q + 1, f->count * sizeof(f->q[0]));
}

static void taken(F *f, uint32 before)
{
	if (f->count < before && (f->scan.on || f->tells || (f->cable && before >= 3U))) {
		L(S03);
		f->look = 0;
	}
}

static void fetch(F *f, uint8 *to, uint32 n)
{
	uint32 before = f->count;
	memset(to, 0, n);
	if (f->count) {
		L(S04);
		uint32 left = f->q[0].size - f->at;
		n = n < left ? n : left;
		memcpy(to, f->q[0].b + f->at, n);
		f->at += n;
		if (n == left) {
			pop(f);
		}
	}
	taken(f, before);
}

static void credit(F *f)
{
	if (f->count > 1U || (f->count && !f->at)) {
		L(S05);
		f->limit = (uint8)(f->tx + FRAMES);
		f->q[f->count - 1U].b[9] = f->limit;
	} else if ((uint8)(f->limit - f->tx) <= 2U) {
		L(S06);
		push(f, 2, NULL, 0);
	}
}

static void drop_data(F *f)
{
	uint32 kept = 0;
	L(S07);
	for (uint32 i = 0; i < f->count; i++) {
		if (f->q[i].b[5] == 2U && f->q[i].size > 12U && !(i == 0U && f->at)) {
			f->rx--;
			continue;
		}
		if (kept < i) {
			f->q[kept] = f->q[i];
			f->q[kept].b[4] -= (uint8)(i - kept);
		}
		kept++;
	}
	f->count = kept;
}

/* What the driver is told */

static int event(F *f, Told e, const uint8 *about, const uint8 *b, uint32 n)
{
	uint8 v[512] = {0};
	if (!(f->events[e.type / 8U] >> e.type % 8U & 1U)) {
		L(D01);
		return 0;
	}
	if (f->count >= 3U) {
		L(D02);
		return -1;
	}
	L(D03);
	v[0] = 0x20;
	memcpy(v + 4, f->mac, 6);
	memcpy(v + 10, f->mac, 6);
	v[10] ^= 2;
	memcpy(v + 16, "\x88\x6c\x80\x01", 4);
	big(v, 20, 2, 56 + n);
	memcpy(v + 24, "\x10\x18\0\1\0\2", 6);
	v[31] = e.link != 0U;
	big(v, 32, 4, e.type);
	big(v, 36, 4, e.status);
	big(v, 40, 4, e.reason);
	big(v, 48, 4, n);
	memcpy(v + 52, about, 6);
	memcpy(v + 58, "wlan0", 5);
	if (n) {
		memcpy(v + 76, b, n);
	}
	return push(f, 1, v, 78 + n);
}

static void leave(F *f, uint32 reason)
{
	L(J01);
	f->tells = 0;
	if (f->joined) {
		L(J02);
		f->joined = f->allowed = FALSE;
		f->told[0] = (Told){11, 0, reason, 0};
		f->told[1] = (Told){16, 0, 2, 0};
		f->tells = 2;
	}
}

static int no_table(F *f, int why)
{
	L(V05);
	f->clm = f->loading = f->up = FALSE;
	leave(f, 3);
	return why;
}

static int table(F *f, uint32 id, const uint8 *b, uint32 n)
{
	uint32 flags = n < 12U ? 0U : le(b, 2), size = n < 12U ? 0U : le(b + 4, 4);
	if (n < 12U) {
		return no_table(f, -14);
	}
	if ((flags & ~6U) != 0x1000U || le(b + 2, 2) != 2U || size != n - 12U || ((flags & 2U) && f->loading)) {
		return no_table(f, -2);
	}
	if (flags & 2U) {
		L(V03);
		f->loading = TRUE;
		f->clm_size = 0;
	} else if (!f->loading || (uint16)(f->clm_id + 1U) != id) {
		return no_table(f, -2);
	}
	if (!size || size > 1024U * 1024U - f->clm_size) {
		return no_table(f, -2);
	}
	L(V04);
	f->clm = FALSE;
	f->clm_size += size;
	f->clm_id = id;
	if (flags & 4U) {
		f->clm = TRUE;
		f->loading = FALSE;
	}
	return 0;
}

/* The answers: -2 wrong, -14 no room, -16 busy, -17 not connected, -23 unknown */

typedef struct {
	const uint8 *b;
	uint32 n;
	std_bool set;
	uint8 *to;
	uint32 *room;
} Asked;

static int give(const Asked *a, const void *b, uint32 n)
{
	if (*a->room < n) {
		return -14;
	}
	memcpy(a->to, b, n);
	*a->room = n;
	return 0;
}

static int number(const Asked *a, uint32 v)
{
	uint8 b[4];
	put(b, 0, 4, v);
	return give(a, b, 4);
}

static int setting(F *f, const Asked *a, uint32 which, uint32 most)
{
	if (!a->set) {
		L(M05);
		return number(a, f->set[which]);
	}
	if (a->n != 4U || le(a->b, 4) > most) {
		return -2;
	}
	L(M06);
	f->set[which] = le(a->b, 4);
	return 0;
}

static std_bool named(const F *f, const uint8 *ssid, uint32 n) { return !n || (n == f->ssid_size && memcmp(ssid, f->ssid, n) == 0); }

static int scan(F *f, const Asked *a)
{
	const uint8 *b = a->b;
	if (!f->up || a->n < 8U || le(b, 4) != 1U || b[5]) {
		return -2;
	}
	uint32 sync = le(b + 6, 2);
	if (b[4] == 3U) {
		if (a->n != 8U || !f->scan.on || sync != f->scan.sync) {
			return -2;
		}
		L(V11);
		f->scan.stop = TRUE;
		return 0;
	}
	if (b[4] != 1U) {
		return -2;
	}
	if (f->scan.on) {
		return -16;
	}
	if (a->n < 72U) {
		return -14;
	}
	b += 8;
	uint32 channels = le(b + 60, 2), names = le(b + 62, 2), first = 64U + (channels + 1U) / 2U * 4U;
	if (channels > 14U || names > 10U || a->n - 8U != first + names * 36U || b[43] > 1U || le(b, 4) > 32U) {
		return -2;
	}
	std_bool match = names ? FALSE : named(f, b + 4, le(b, 4));
	for (uint32 i = 0; i < names; i++) {
		const uint8 *name = b + first + 36U * i;
		if (le(name, 4) > 32U) {
			return -2;
		}
		match |= named(f, name + 4, le(name, 4));
	}
	match &= memcmp(b + 36, all, 6) == 0 || is_point(b + 36);
	uint32 passive = b[43], dwell = le(b + (passive ? 52 : 48), 4), end = 0, hit = 0;
	if (dwell == 0U || dwell == UINT32_MAX) {
		L(V12);
		dwell = f->set[TIMES + passive] ? f->set[TIMES + passive] : passive ? 110U : 40U;
	}
	if (dwell > 65535U) {
		return -2;
	}
	for (uint32 i = 0; i < (channels ? channels : 11U); i++) {
		uint32 channel = channels ? b[64U + 2U * i] : i + 1U;
		if (!channel || channel > 14U || (channels && b[65U + 2U * i] != 0x10U)) {
			return -2;
		}
		end += dwell;
		if (match && channel == 6U && !hit) {
			hit = end;
		}
	}
	L(V13);
	memset(&f->scan, 0, sizeof(f->scan));
	f->scan.on = TRUE;
	f->scan.sync = sync;
	f->scan.end = end;
	f->scan.hit = hit;
	return 0;
}

static int join(F *f, const Asked *a, uint32 fixed)
{
	const uint8 *b = a->b;
	if (!a->set || !f->up || a->n < fixed || !le(b, 4) || le(b, 4) > 32U) {
		return -2;
	}
	std_bool fits = named(f, b + 4, le(b, 4));
	if (a->n != 36U) {
		if (a->n < fixed + 12U) {
			return -14;
		}
		uint32 n = le(b + fixed + 8, 4), size = fixed + 12U + 2U * n;
		if (n > 11U || (a->n != size && (fixed != 36U || a->n != size + 2U))) {
			return -2;
		}
		std_bool here = n == 0U;
		for (uint32 i = 0; i < n; i++) {
			here |= le(b + fixed + 12U + 2U * i, 2) == 0x1006U;
		}
		fits &= here && (memcmp(b + fixed, all, 6) == 0 || is_point(b + fixed));
	}
	if (f->scan.on || f->tells || f->joined) {
		L(J03);
		return -16;
	}
	if (!fits) {
		L(J04);
		f->told[0] = (Told){0, 3, 0, 0};
		f->tells = 1;
	} else if (f->set[AUTH] == 1U || f->set[WSEC] || f->set[WPA] || f->ie) {
		L(J05);
		f->told[0] = (Told){3, 1, 13, 0};
		f->told[1] = (Told){0, 1, 0, 0};
		f->tells = 2;
	} else {
		L(J06);
		f->told[0] = (Told){3, 0, 0, 0};
		f->told[1] = (Told){7, 0, 0, 0};
		f->told[2] = (Told){16, 0, 0, 1};
		f->told[3] = (Told){0, 0, 0, 0};
		f->tells = 4;
		f->joined = f->allowed = TRUE;
		f->sent = f->got = f->many = 0;
		f->sent_bytes = f->got_bytes = 0;
	}
	return 0;
}

static int station(const F *f, const Asked *a)
{
	uint8 b[200] = {4, 0, 200, 0, 1};
	if (!f->joined || a->n < 6U || !is_point(a->b)) {
		return -17;
	}
	L(V07);
	put(b, 8, 4, 0x4018U | (f->allowed ? 32U : 0U));
	memcpy(b + 16, point, 6);
	put(b, 24, 4, 12);
	memcpy(b + 28, rates, 12);
	put(b, 52, 4, f->sent);
	put(b, 60, 4, f->got - f->many);
	put(b, 64, 4, f->many);
	put(b, 68, 4, 54000);
	put(b, 72, 4, 54000);
	put(b, 84, 4, f->sent);
	put(b, 88, 4, f->got);
	put(b, 96, 4, (uint32)f->sent_bytes);
	put(b, 100, 4, (uint32)(f->sent_bytes >> 32));
	put(b, 104, 4, (uint32)f->got_bytes);
	put(b, 108, 4, (uint32)(f->got_bytes >> 32));
	b[144] = (uint8)-50;
	b[152] = 1;
	return give(a, b, 200);
}

static std_bool one_of(const char *name, const char *names)	/* each with a space before and after */
{
	char key[64];
	if (strlen(name) > 60U) {
		return FALSE;
	}
	snprintf(key, sizeof(key), " %s ", name);
	return strstr(names, key) != NULL;
}

/* A list of up to most bytes that is given back as it was set */
static int list(const Asked *a, uint8 *kept, uint32 *size, uint32 most)
{
	if (!a->set) {
		return give(a, kept, *size);
	}
	if (a->n > most) {
		return -2;
	}
	L(V02);
	memcpy(kept, a->b, a->n);
	*size = a->n;
	return 0;
}

static int variable(F *f, uint32 id, Asked a)
{
	static const struct { const char *name; uint32 which, most; } settings[] = {
		{"auth", AUTH, 2}, {"wsec", WSEC, UINT32_MAX}, {"wpa_auth", WPA, UINT32_MAX}, {"mpc", MPC, 1}, {"allmulti", ALLMULTI, 1}, {"pm2_sleep_ret", SLEEP, 65535},
		{"roam_off", ROAM, 1}, {"bcn_timeout", BEACON, 255}
	};
	const char *name = (const char *)a.b;
	const uint8 *end = memchr(a.b, 0, a.n);
	uint8 b[64];
	uint32 size = 27;
	if (end == NULL || end == a.b) {
		return -2;
	}
	for (const uint8 *p = a.b; p < end; p++) {
		if (*p < 32U || *p > 126U) {
			return -2;
		}
	}
	L(M07);
	a.n -= (uint32)(end + 1 - a.b);
	a.b = end + 1;
	for (size_t i = 0; i < PART_COUNT(settings); i++) {
		if (strcmp(name, settings[i].name) == 0) {
			return setting(f, &a, settings[i].which, settings[i].most);
		}
	}
	if (one_of(name, " bus:rxglom txbf toe_ol arp_ol ndoe ")) {
		L(M08);
		return !a.set ? number(&a, 0) : a.n == 4U && le(a.b, 4) == 0U ? 0 : -2;
	}
	if (strcmp(name, "mcast_list") == 0) {
		L(V01);
		return a.set && (a.n < 4U || a.n > 196U || (a.n - 4U) % 6U || le(a.b, 4) != (a.n - 4U) / 6U) ? -2 : list(&a, f->multi, &f->multi_size, 196);
	}
	if (strcmp(name, "join_pref") == 0) {
		return list(&a, f->prefer, &f->prefer_size, 12);
	}
	if (strcmp(name, "cur_etheraddr") == 0) {
		size = 6;
		return a.set && (a.n != 6U || (a.b[0] & 1U) || memcmp(a.b, "\0\0\0\0\0", 6) == 0) ? -2 : list(&a, f->mac, &size, 6);
	}
	if (strcmp(name, "bw_cap") == 0) {
		L(M09);
		return !a.set ? number(&a, 1) : a.n == 8U && le(a.b, 4) == 2U && le(a.b + 4, 4) == 1U ? 0 : -2;
	}
	if (strcmp(name, "bus:txglomalign") == 0 && (!a.set || a.n == 4U)) {
		uint32 v = a.set ? le(a.b, 4) : 1U;
		return v == 0U || v > 512U || (v & (v - 1U)) ? -2 : setting(f, &a, ALIGN, 512);
	}
	if (strcmp(name, "event_msgs") == 0 && (!a.set || (a.n && a.n <= 27U))) {
		if (a.set) {
			L(V06);
			memset(f->events, 0, 27);
		}
		return list(&a, f->events, &size, 27);
	}
	if (strcmp(name, "country") == 0 && (!a.set || a.n == 12U)) {
		size = 12;
		return list(&a, f->country, &size, 12);
	}
	if (a.set) {
		if (strcmp(name, "clmload") == 0) {
			f->clm = FALSE;
			return table(f, id, a.b, a.n);
		}
		if (strcmp(name, "escan") == 0) {
			return scan(f, &a);
		}
		if (strcmp(name, "join") == 0) {
			return join(f, &a, 56);
		}
		if (strcmp(name, "wpaie") == 0) {
			if (a.n && (a.n < 2U || a.b[1] + 2U != a.n)) {
				return -2;
			}
			L(V14);
			f->ie = a.n != 0U;
			return 0;
		}
		L(M10);
		return -23;
	}
	if (strcmp(name, "sta_info") == 0) {
		return station(f, &a);
	}
	if (one_of(name, " wme_ac_sta assoc_info assoc_req_ies assoc_resp_ies ")) {
		if (!f->joined) {
			return -17;
		}
		L(V08);
		size = elements(f, b);
		if (name[0] == 'w') {
			memset(b, 0, 16);
			return give(&a, b, 16);
		}
		if (name[6] == 'i') {
			memset(b, 0, 12);
			put(b, 0, 4, f->ssid_size + 2U);
			put(b, 4, 4, size);
			return give(&a, b, 12);
		}
		return give(&a, b, name[8] == 'q' ? f->ssid_size + 2U : size);
	}
	if (strcmp(name, "clmver") == 0) {
		L(V09);
		return f->clm ? give(&a, "Athrill 2.4 GHz\n", 17) : -2;
	}
	if (strcmp(name, "chanspec") == 0) {
		L(V10);
		return number(&a, f->joined ? 0x1006 : 0x1001);
	}
	if (strcmp(name, "chanspecs") == 0) {
		put(b, 0, 4, 11);
		for (uint32 i = 1; i <= 11U; i++) {
			put(b, 4U * i, 4, 0x1000U | i);
		}
		L(M11);
		return give(&a, b, 48);
	}
	if (strcmp(name, "per_chan_info") == 0) {
		return a.n < 4U || a.b[0] < 1U || a.b[0] > 11U ? -2 : number(&a, 3);
	}
	if (strcmp(name, "ver") == 0) {
		return give(&a, f->cr4 ? "Athrill BCM43455 simulation 1.0\n" : "Athrill BCM43430 simulation 1.0\n", 33);
	}
	if (strcmp(name, "cap") == 0) {
		return give(&a, "sta", 4);
	}
	if (one_of(name, " qtxpower vhtmode nmode rxchain ")) {
		return number(&a, name[0] == 'r');
	}
	return -23;
}

static int request(F *f, uint32 command, uint32 id, uint32 interface, Asked a)
{
	uint8 b[256] = {0};
	uint32 n;
	if (interface) {
		return -2;
	}
	switch (command) {
	case 1: L(M04); return number(&a, 2);
	case 2: case 3:
		if (!a.set || a.n != 4U || (command == 2U && !f->clm)) {
			return -2;
		}
		L(V15);
		f->up = command == 2U;
		if (!f->up) {
			leave(f, 3);
			f->scan.stop = TRUE;
		}
		return 0;
	case 10: return setting(f, &a, PROMISC, 1);
	case 12: case 23: case 25: case 127: case 136:
		if (a.set || !f->joined) {
			return -17;
		}
		L(M12);
		if (command == 12U) {
			return number(&a, 108);
		}
		if (command == 23U) {
			return give(&a, point, 6);
		}
		if (command == 127U) {
			return number(&a, (uint32)-50);
		}
		if (command == 25U) {
			put(b, 0, 4, f->ssid_size);
			memcpy(b + 4, f->ssid, f->ssid_size);
			return give(&a, b, 36);
		}
		n = 4U + network(f, b + 4);
		put(b, 0, 4, n);
		return give(&a, b, n);
	case 20: return !a.set ? number(&a, 1) : a.n == 4U && le(a.b, 4) <= 1U ? 0 : -2;
	case 26: return join(f, &a, 36);
	case 50:
		if (!a.set || a.n != 68U || le(a.b + 60, 4) != 1U || le(a.b + 64, 2) != 0xffffU) {
			return -2;
		}
		L(V16);
		f->scan.stop = TRUE;
		return 0;
	case 52:
		if (!a.set || (a.n != 10U && a.n != 12U) || (f->joined && !is_point(a.b + 4) && memcmp(a.b + 4, "\0\0\0\0\0", 6) != 0)) {
			return -2;
		}
		leave(f, le(a.b, 4));
		return 0;
	case 55: case 57: return a.set && a.n == 8U ? 0 : -2;
	case 85: case 86: return setting(f, &a, POWER, 2);
	case 98:
		put(b, 0, 4, 0x14e4);
		put(b, 4, 4, f->cr4 ? 0x4345U : 0xa9a6U);
		b[12] = f->cr4 ? 6U : 2U;
		b[16] = 48;
		put(b, 44, 4, f->cr4 ? 0x4345U : 43430U);
		return give(&a, b, 68);
	case 121: case 122:
		if (!a.set || a.n != 6U || !f->joined || !is_point(a.b)) {
			return -2;
		}
		L(J07);
		f->allowed = command == 121U;
		return 0;
	case 140:
		b[0] = 1;
		b[4] = 2;
		return give(&a, b, 8);
	case 159:
		if (a.set || a.n < 4U) {
			return -14;
		}
		b[0] = f->joined && le(a.b, 4);
		memcpy(b + 4, point, 6);
		return give(&a, b, b[0] ? 10 : 4);
	case 185: return setting(f, &a, TIMES, 65535);
	case 187: return setting(f, &a, TIMES + 1, 65535);
	case 258: return setting(f, &a, TIMES + 2, 65535);
	case 205: return setting(f, &a, BAND, 2);
	case 219: return setting(f, &a, BURST, 1);
	case 262: case 263: return a.set != (command == 263U) ? -2 : variable(f, id, a);
	default: L(M13); return -23;
	}
}

/* Ethernet frames */

static void from_cable(F *f)
{
	uint8 v[4 + ETHERNET_MOST] = {0x20};
	for (uint32 i = 0; f->cable && i < 256U && (!f->joined || f->count < 3U); i++) {
		uint32 n = cable_receive(f->world, v + 4);
		const uint8 *to = v + 4;
		if (!n) {
			break;
		}
		std_bool mine = memcmp(to, to[0] & 1U ? all : f->mac, 6) == 0 || ((to[0] & 1U) && f->set[ALLMULTI]);
		for (uint32 j = 0; (to[0] & 1U) && j < (f->multi_size ? (f->multi_size - 4U) / 6U : 0U); j++) {
			mine |= memcmp(to, f->multi + 4U + 6U * j, 6) == 0;
		}
		if (!f->joined || n < 14U || n > ETHERNET_MOST || !mine) {
			L(D04);
			continue;
		}
		L(D05);
		push(f, 2, v, 4U + n);
		f->got++;
		f->got_bytes += n;
		f->many += to[0] & 1U;
	}
}

static int packet(F *f, const uint8 *b, uint32 n, uint32 channel)
{
	uint8 reply[FRAME] = {0};
	if (channel == 2U) {
		uint32 skip = n < 4U ? 0U : 4U + 4U * b[3];
		if (f->joined && n >= 4U && (b[0] & 0xf0U) == 0x20U && !(b[2] & 15U) && skip <= n && n - skip >= 14U && n - skip <= ETHERNET_MOST) {
			L(S08);
			f->sent++;
			f->sent_bytes += n - skip;
			if (f->cable) {
				cable_send(f->world, b + skip, n - skip);
			}
		}
		credit(f);
		f->status |= f->count ? 0x40U : 0U;
		return 0;
	}
	if (channel != 0U) {
		return -1;
	}
	std_bool joined = f->joined;
	if (!joined) {
		from_cable(f);
	}
	if (n < 16U) {
		L(M01);
		return -1;
	}
	L(M02);
	uint32 flags = le(b + 8, 4), size = le(b + 4, 4), room = 0;
	std_bool set = (flags & 2U) != 0U;
	int error = -2;
	if (set ? size <= n - 16U : size <= 8192U - 16U) {
		room = set ? 0U : size;
		error = request(f, le(b, 4), flags >> 16, flags >> 12 & 15U, (Asked){b + 16, set ? size : n - 16U, set, reply + 16, &room});
	}
	if (error || set) {
		L(M03);
		room = 0;
	}
	put(reply, 0, 4, le(b, 4));
	put(reply, 4, 4, room);
	put(reply, 8, 4, (flags & ~1U) | (error != 0));
	put(reply, 12, 4, (uint32)error);
	if (joined && !f->joined) {
		drop_data(f);
	}
	if (push(f, 0, reply, 16U + room) != 0) {
		return -1;
	}
	f->status |= 0x40U;
	return 0;
}

static uint32 framed(const uint8 *b) { return (le(b, 2) ^ le(b + 2, 2)) == 0xffffU ? le(b, 2) : 0U; }

static uint32 collect(F *f, const uint8 *b, uint32 n, uint32 most)
{
	uint32 left = most - f->in.size;
	n = n < left ? n : left;
	memcpy(f->in.b + f->in.size, b, n);
	f->in.size += n;
	return n;
}

static int packets(F *f, const uint8 *b, uint32 n)
{
	while (n) {
		uint32 used = 0;
		if (f->count == FRAMES) {
			return -1;
		}
		if (f->in.size < 4U) {
			used = collect(f, b, n, 4);
			if (f->in.size < 4U) {
				L(S09);
				return 0;
			}
		}
		uint32 size = framed(f->in.b);
		const uint8 *h = f->in.b;
		if (size < 12U || size > FRAME) {
			L(S10);
			f->in.size = 0;
			return -1;
		}
		used += collect(f, b + used, n - used, size);
		if (f->in.size < size) {
			L(S09);
			return 0;
		}
		f->in.size = 0;
		uint32 channel = h[5] & 15U;
		if (f->tx == f->limit || h[7] < 12U || h[7] > size || channel > 2U || (f->synced && h[4] != f->tx)) {
			L(S11);
			return -1;
		}
		L(S12);
		f->synced = TRUE;
		f->tx = (uint8)(h[4] + 1U);
		uint32 pad = -size & 3U;
		if (!(n - used >= 4U && framed(b + used))) {
			used = pad && n - used >= pad + 4U && framed(b + used + pad) ? used + pad : n;
		}
		if (packet(f, h + h[7], size - h[7], channel) != 0) {
			return -1;
		}
		n -= used;
		b += used;
	}
	return 0;
}

/* The chip behind function 1 */

static void line(F *f)
{
	if (f->runs) {
		L(I01);
		f->pend = f->status & f->mask ? 2U : 0U;
	}
	L(I02);
	tell_line(f->world, (f->ints & 1U) && (f->ints & f->pend));
}

static void fresh(F *f)
{
	L(Z02);
	f->count = f->at = f->in.size = 0;
	f->rx = f->tx = 0;
	f->limit = FRAMES;
	f->synced = FALSE;
	f->up = f->clm = f->loading = f->joined = f->allowed = f->ie = FALSE;
	memset(&f->scan, 0, sizeof(f->scan));
	f->tells = f->multi_size = f->prefer_size = 0;
	memset(f->set, 0, sizeof(f->set));
	memcpy(f->mac, f->own, 6);
	memset(f->events, 0, 27);
	memset(f->country, 0, 12);
}

static void refresh(F *f)
{
	uint32 ready = f->enable & (f->runs ? 6U : 2U);
	L(I03);
	if ((ready ^ f->ready) & 4U) {
		L(I04);
		fresh(f);
		if (ready & 4U) {
			f->host = 0x40008;
			f->status |= 0x80U;
		} else {
			f->status = f->pend = 0;
		}
	}
	f->ready = ready;
	line(f);
}

static void reset(F *f)
{
	L(Z01);
	memset(&f->t, 0, sizeof(f->t));
	f->selected = FALSE;
	f->look = 0;
	f->enable = f->ready = f->ints = f->pend = f->bus = f->control = 0;
	f->power = 1;
	memset(f->piece, 0, sizeof(f->piece));
	fresh(f);
	f->image = f->vars = f->end = 0;
	f->wrong = f->runs = FALSE;
	f->status = f->mask = f->box = f->host = f->mark = f->wake = f->sr = f->window = f->hsi = f->dev = f->pulls = f->sleep = f->pmu = f->bank = 0;
	f->vector = f->control_index = 0;
	memset(f->chip_control, 0, sizeof(f->chip_control));
	memset(f->pda, 0, sizeof(f->pda));
	memset(f->rst, 0, sizeof(f->rst));
	for (int i = 0; i < 5; i++) {
		f->io[i] = 1;
	}
	memset(f->ram, 0, RAM_SIZE);
	line(f);
}

static void loads(F *f, uint32 p)
{
	if (!f->vars && p == f->image) {
		L(P02);
		f->image++;
		return;
	}
	if (!f->vars && p > f->image) {
		L(P03);
		f->vars = f->end = p;
	}
	if (!f->vars || p != f->end) {
		L(P04);
		f->wrong = TRUE;
	} else {
		f->end++;
	}
}

static uint32 ram_size(const F *f) { return f->cr4 ? 0xc8000U : 0x80000U; }
static uint32 ram_base(const F *f) { return f->cr4 ? 0x198000U : 0U; }
static std_bool halted(const F *f) { return (f->rst[2] & 1U) || (f->cr4 && (f->io[2] & 0x20U)); }

static void release(F *f)
{
	uint32 size = ram_size(f);
	const uint8 *last = f->ram + size - 4;
	uint32 words = le(last, 2), shared = (f->image + 3U) & ~3U;
	f->runs = !f->wrong && f->image >= 4U && f->end == size && f->vars && size - f->vars >= 8U && (words ^ le(last + 2, 2)) == 0xffffU &&
		words * 4U == size - f->vars - 4U && last[-1] == 0U &&
		(!f->cr4 || le(f->ram, 4) == f->vector);
	if (f->runs && f->vars - shared >= 64U) {
		L(P05);
		memset(f->ram + shared, 0, 64);
		f->ram[shared] = 3;
		put(f->ram, size - 4, 4, ram_base(f) + shared);
	}
}

static uint32 byte_of(uint32 v, uint32 byte) { return v >> 8U * byte & 255U; }

/* An address inside the chip. The answer, or -1 */
static int inside(F *f, uint32 p, std_bool w, uint8 v)
{
	static const uint32 ids[] = {0x800U, 0x829U, 0x82aU, 0x80eU, 0x812U}, revision[] = {40U, 12U, 7U, 23U, 48U};
	static const uint32 cr4_ids[] = {0x800U, 0x829U, 0x83eU, 0x812U}, cr4_rev[] = {40U, 12U, 7U, 48U};
	uint32 cores = f->cr4 ? 4U : 5U;
	const uint32 *id = f->cr4 ? cr4_ids : ids, *rev = f->cr4 ? cr4_rev : revision;
	uint32 page = p >> 12, r = p & 0xffcU, i = p & 3U;
	uint32 *reg = NULL;
	if (p - ram_base(f) < ram_size(f)) {
		p -= ram_base(f);
		L(P01);
		if (w) {
			if (halted(f)) {
				loads(f, p);
			}
			f->ram[p] = v;
		}
		return f->ram[p];
	}
	if (f->cr4 && p < 4U) {
		reg = &f->vector;
	} else if (page == 0x18001U) {
		switch (r) {
		case 0x20:
			L(P06);
			f->status &= w ? ~((uint32)v << 8U * i) : UINT32_MAX;
			return (int)byte_of(f->status, i);
		case 0x40:
			L(P07);
			f->status &= w && i == 0U && (v & 2U) ? ~0x80U : UINT32_MAX;
			return 0;
		case 0x24: reg = &f->mask; break;
		case 0x48: reg = &f->box; break;
		case 0x4c: reg = &f->host; break;
		default: return -1;
		}
	} else if (page >= 0x18100U && page < 0x18100U + cores) {
		uint32 core = page - 0x18100U;
		if (r == 0x804U && !w) {
			return 0;
		}
		if (r != 0x408U && r != 0x800U) {
			return -1;
		}
		L(P08);
		reg = r == 0x408U ? &f->io[core] : &f->rst[core];
		L(P12);
		std_bool before = halted(f);
		if (w) {
			pick(reg, i, v);
		}
		if (before != halted(f)) {
			if (!before) {
				L(P09);
				f->image = f->vars = f->end = f->status = 0;
				f->wrong = f->runs = FALSE;
			} else {
				release(f);
			}
		}
		return (int)byte_of(*reg, i);
	} else if (page == 0x18000U && r == 0x508U) {
		reg = &f->sr;
	} else if (page == 0x18000U && r == 0x600U) {
		reg = &f->pmu;
	} else if (f->cr4 && page == 0x18000U && r == 0x650U) {
		if (w && (i ? v != 0U : v >= 8U)) {
			return -1;
		}
		reg = &f->control_index;
	} else if (f->cr4 && page == 0x18000U && r == 0x654U) {
		reg = &f->chip_control[f->control_index];
	} else if (!f->cr4 && page == 0x18003U && r == 0x44U) {
		L(P10);
		reg = &f->pda[f->bank];
	} else if (f->cr4 ? page == 0x18002U && r == 0x40U : page == 0x18003U && r == 0x10U) {
		if (w && (i ? v != 0U : v >= (f->cr4 ? 4U : 8U))) {
			return -1;
		}
		L(P11);
		if (w && !i) {
			f->bank = v;
		}
		return w ? v : i ? 0 : (int)f->bank;
	}
	if (reg != NULL) {
		L(P12);
		if (w) {
			pick(reg, i, v);
		}
		return (int)byte_of(*reg, i);
	}
	if (w) {
		return -1;
	}
	L(P13);
	if (page == 0x18010U) {
		uint32 n = r / 4U, core = n / 4U;
		const uint32 words[] = {core < cores ? 0x4bf00001U | id[core] << 8 : 0U, core < cores ? rev[core] << 24 | 0x80201U : 0U, 0x18000005U + 0x1000U * core,
			0x18100085U + 0x1000U * core};
		return (int)byte_of(core < cores ? words[n % 4U] : 15U, i);
	}
	if (page == 0x18000U) {
		return r == 0U ? (int)byte_of(f->cr4 ? 0x15264345U : 0x1002a9a6U, i) : r == 4U ? (int)byte_of(0x10000000, i) : r == 0xacU ? 0 : r == 0xfcU ? (int)byte_of(0x18010000, i) :
			r == 0x604U ? (int)byte_of(17, i) : -1;
	}
	if (f->cr4) {
		return page == 0x18002U && r == 4U ? (int)byte_of(4U, i) :
			page == 0x18002U && r == 0x44U ? (int)byte_of(24U, i) : -1;
	}
	return page == 0x18003U && r == 0U ? (int)byte_of(128, i) : page == 0x18003U && r == 0x40U ? (int)byte_of(7, i) : -1;
}

/* One byte of a function. Over 255: an error */

enum { NO_FUNCTION = 0x200, RANGE = 0x100, WRONG = 0x800 };

static void stop(F *f, uint32 what)
{
	uint32 before = f->count;
	if (what & 2U) {
		L(B09);
		f->in.size = 0;
	}
	if (what & 1U) {
		L(B10);
		if (f->at) {
			pop(f);
		}
		taken(f, before);
	}
}

static uint32 chip_byte(F *f, uint32 a, std_bool w, uint8 v)
{
	uint32 *reg = a == 0x10008U ? &f->mark : a == 0x10009U ? &f->dev : a == 0x1000eU ? &f->hsi : a == 0x1000fU ? &f->pulls : a == 0x1001eU ? &f->wake :
		a == 0x1001fU ? &f->sleep : NULL;
	if (a < 0x10000U) {
		L(B07);
		int to = inside(f, f->window | (a & 0x7fffU), w, v);
		return to < 0 ? RANGE : (uint32)to;
	}
	if (a == 0x1000dU) {
		if (w) {
			stop(f, v);
		}
		return 0;
	}
	if (a >= 0x10019U && a <= 0x1001cU) {
		if (w) {
			return WRONG;
		}
		L(B11);
		uint32 n = a < 0x1001bU ? f->in.size : f->at ? f->q[0].size - f->at : 0U;
		return byte_of(n, (a - 0x10019U) & 1U);
	}
	if (a >= 0x1000aU && a <= 0x1000cU) {
		L(B08);
		if (w) {
			pick(&f->window, a - 0x10009U, v);
			f->window &= 0xffff8000U;
		}
		return byte_of(f->window, a - 0x10009U);
	}
	if (reg == NULL) {
		return RANGE;
	}
	L(B12);
	if (w) {
		*reg = a == 0x1000eU ? (v & 0x3fU) | (v & 9U ? 0x40U : 0U) | (v & 0x12U ? 0xc0U : 0U) : a == 0x1001fU ? (v & 1U ? 3U : 0U) : v;
	}
	return *reg;
}

static uint32 common(F *f, uint32 r, std_bool w, uint8 v)
{
	if (w) {
		switch (r) {
		case 2: L(B01); f->enable = v & 6U; refresh(f); break;
		case 4: L(B02); f->ints = v & 7U; line(f); break;
		case 6:
			if (v & 8U) {
				reset(f);
			} else if ((v & 7U) > 2U) {
				return NO_FUNCTION;
			} else {
				L(B03);
				stop(f, (v & 7U) == 2U ? 3U : 0U);
				if ((v & 7U) == f->t.fn) {
					memset(&f->t, 0, sizeof(f->t));
				}
			}
			break;
		case 7:
			if (v & 1U) {
				return WRONG;
			}
			f->bus = v & 0x83U;
			break;
		case 0x13: f->power = 1U | (v & 2U); break;
		default: return WRONG;
		}
	}
	L(B04);
	switch (r) {
	case 0: return 0x22;
	case 1: case 8: return 2;
	case 2: return f->enable;
	case 3: return f->ready;
	case 4: return f->ints;
	case 5: return f->pend;
	case 7: return f->bus;
	case 0x13: return f->power;
	default: return 0;
	}
}

static uint32 one_byte(F *f, uint32 fn, uint32 a, std_bool w, uint8 v)
{
	static const uint32 most[] = {32, 64, 512};
	uint32 page = a >> 8, r = a & 255U;
	if (fn) {
		return !(f->ready >> fn & 1U) ? WRONG : fn == 1U ? chip_byte(f, a, w, v) : RANGE;
	}
	if (page < 3U && (r & ~1U) == 0x10U) {
		uint32 piece = f->piece[page];
		if (w) {
			pick(&piece, r & 1U, v);
			if (piece > most[page]) {
				return RANGE;
			}
			L(B05);
			f->piece[page] = piece;
		}
		return byte_of(f->piece[page], r & 1U);
	}
	if (page < 3U && r >= 9U && r <= 11U) {
		return w ? WRONG : byte_of(0x1000U + 0x100U * page, r - 9U);
	}
	if (a == 0xf1U) {
		f->control = w ? v : f->control;
		return f->control;
	}
	if (a < 0x20U) {
		return common(f, a, w, v);
	}
	if (page >= 0x10U && page < 0x13U) {
		static const uint8 start[] = {0x20, 4, 0xd0, 2, 0xa6, 0xa9, 0x22, 4, 0, 32, 0, 0x32}, function[] = {0x22, 42, 1, 1};
		L(B06);
		page -= 0x10U;
		if (w) {
			return WRONG;
		}
		if (f->cr4 && (r == 4U || r == 5U)) {
			return byte_of(0x4345U, r - 4U);
		}
		if (r < (page ? 6U : 12U)) {
			return start[r];
		}
		r -= 6U;
		return !page || r >= 44U ? 255U : r < 4U ? function[r] : r == 14U || r == 15U ? byte_of(most[page], r - 14U) : r == 30U ? 100U : 0U;
	}
	return page < 3U && !w ? 0U : RANGE;
}

/* The bus */

static uint32 extended(F *f, uint32 arg)
{
	uint32 fn = arg >> 28 & 7U, a = arg >> 9 & 0x1ffffU, n = arg & 511U;
	std_bool on = (arg >> 26 & 1U) != 0U, blocks = (arg >> 27 & 1U) != 0U;
	if (fn > 2U) {
		return NO_FUNCTION;
	}
	if (!f->selected || (fn && !(f->ready >> fn & 1U))) {
		return WRONG;
	}
	uint32 size = blocks ? n * f->piece[fn] : n ? n : 512U, end = on ? a + size : a;
	if (!size || end > 0x20000U || (fn == 2U && (a >= 0x10000U || end > 0x10000U)) || (fn == 1U && a < 0x10000U && end > 0x10000U)) {
		L(C05);
		return RANGE;
	}
	L(C06);
	f->t.fn = fn;
	f->t.at = a;
	f->t.size = size;
	f->t.on = on;
	f->t.write = arg >> 31;
	return 0;
}

static sint32 f_command(void *context, uint32 index, uint32 arg, AthrillSdResponse *to)
{
	F *f = context;
	uint32 v = 0;
	*to = (AthrillSdResponse){0};
	if (index != 52U) {
		L(C01);
		memset(&f->t, 0, sizeof(f->t));
	}
	switch (index) {
	case 0: reset(f); return 0;
	case 3: L(C02); v = 0x10500; break;
	case 5: L(C02); v = 0x20ff8000U | (arg & 0xff8000U ? 0x80000000U : 0U); break;
	case 7:
		L(C03);
		f->selected = arg >> 16 == 1U;
		if (!f->selected) {
			to->kind = ATHRILL_SD_RESPONSE_SHORT;
			return -1;
		}
		v = 0x900;
		break;
	case 52: {
		uint32 fn = arg >> 28 & 7U, a = arg >> 9 & 0x1ffffU, w = arg >> 31;
		if (fn > 2U || (!f->selected && (fn || a != 6U))) {
			v = fn > 2U ? NO_FUNCTION : WRONG;
			break;
		}
		L(C04);
		v = one_byte(f, fn, a, w != 0U, (uint8)arg);
		v = v < 256U && w && !(arg >> 27 & 1U) ? arg & 255U : v;
		break;
	}
	case 53:
		v = extended(f, arg);
		to->data = v ? ATHRILL_SD_DATA_NONE : arg >> 31 ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
		break;
	default: return -1;
	}
	to->kind = ATHRILL_SD_RESPONSE_SHORT;
	to->has_index = index != 5U;
	to->words[0] = v;
	return 0;
}

static sint32 f_move(F *f, uint8 *to, const uint8 *from, uint32 size)
{
	if (size != f->t.size || f->t.moved || (from != NULL) != f->t.write) {
		L(T01);
		return -1;
	}
	if (f->t.fn == 2U && to != NULL) {
		L(T02);
		fetch(f, to, size);
	} else if (f->t.fn == 2U) {
		L(T03);
		if (packets(f, from, size) != 0) {
			return -1;
		}
	} else {
		for (uint32 i = 0; i < size; i++) {
			L(T04);
			uint32 v = one_byte(f, f->t.fn, f->t.at + (f->t.on ? i : 0U), f->t.write, from ? from[i] : 0U);
			if (v > 255U) {
				return -1;
			}
			if (to) {
				to[i] = (uint8)v;
			}
		}
	}
	f->t.moved = TRUE;
	refresh(f);
	return 0;
}

static sint32 f_read(void *context, uint8 *to, uint32 size) { return f_move(context, to, NULL, size); }
static sint32 f_write(void *context, const uint8 *from, uint32 size) { return f_move(context, NULL, from, size); }

static sint32 f_done(void *context)
{
	F *f = context;
	if (!f->t.moved) {
		return -1;
	}
	L(T05);
	memset(&f->t, 0, sizeof(f->t));
	return 0;
}

static uint64 clocks(const F *f, uint32 ms) { return (ms * f->hz + 999U) / 1000U; }

/* The clocks until something happens by itself */
static uint64 passes(F *f)
{
	while (f->tells) {
		if (event(f, f->told[0], point, NULL, 0) != 0) {
			return UINT64_MAX;
		}
		L(K01);
		memmove(f->told, f->told + 1, --f->tells * sizeof(f->told[0]));
	}
	while (f->scan.on) {
		uint8 b[256] = {0};
		uint32 n = 12;
		if (!f->scan.begun) {
			L(K02);
			f->scan.begun = TRUE;
			f->scan.start = f->clock;
		}
		uint64 due = f->scan.start + clocks(f, f->scan.hit ? f->scan.hit : f->scan.end);
		uint32 status = f->scan.stop ? 4U : f->scan.hit ? 8U : 0U;
		if (!f->scan.stop && f->clock < due) {
			return due - f->clock;
		}
		if (status == 8U) {
			n += network(f, b + 12);
			b[10] = 1;
		}
		put(b, 0, 4, n);
		b[4] = 1;
		put(b, 8, 2, f->scan.sync);
		if (event(f, (Told){69, status, 0, 0}, f->mac, b, n) != 0) {
			return UINT64_MAX;
		}
		L(K03);
		f->scan.hit = 0;
		f->scan.on = status == 8U;
	}
	return UINT64_MAX;
}

static uint64 tick(F *f)
{
	uint32 before = f->count;
	uint64 next = passes(f);
	if (f->cable && f->count < 3U) {
		L(K04);
		if (f->clock >= f->look) {
			from_cable(f);
			f->look = f->clock + (f->hz + 9999U) / 10000U;
		}
		next = f->look - f->clock < next ? f->look - f->clock : next;
	}
	if (f->count != before) {
		L(K05);
		f->status |= 0x40U;
		line(f);
	}
	return next;
}

static void cut(F *f)
{
	if (f->cable && f->joined) {
		L(R01);
		leave(f, 3);
		drop_data(f);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "next_check", f->look);
	part_x(to, "transfer.moved", f->t.moved);
	part_x(to, "transfer.size", f->t.size);
	if (f->t.size) {
		part_x(to, "transfer.fn", f->t.fn);
		part_x(to, "transfer.address", f->t.at);
		part_x(to, "transfer.write", f->t.write);
		part_x(to, "transfer.increment", f->t.on);
	}
	part_x(to, "selected", f->selected);
	part_x(to, "cccr", f->enable);
	part_x(to, "cccr", f->ready);
	part_x(to, "cccr", f->ints);
	part_x(to, "cccr", f->pend);
	part_x(to, "cccr", f->bus);
	part_x(to, "cccr", f->power);
	part_x(to, "card_control", f->control);
	for (int i = 0; i < 3; i++) {
		part_x(to, "block_size", f->piece[i]);
	}
	part_x(to, "boot.image_size", f->image);
	part_x(to, "boot.variables", f->vars);
	part_x(to, "boot.end", f->end);
	part_x(to, "boot.invalid", f->wrong);
	part_x(to, "boot.ready", f->runs);
	part_x(to, "status", f->status);
	part_x(to, "mask", f->mask);
	part_x(to, "mailbox", f->box);
	part_x(to, "host_mailbox", f->host);
	part_x(to, "watermark", f->mark);
	part_x(to, "wakeup", f->wake);
	part_x(to, "sr_control", f->sr);
	part_x(to, "window", f->window);
	part_x(to, "clock", f->hsi);
	part_x(to, "device_control", f->dev);
	part_x(to, "pulls", f->pulls);
	part_x(to, "sleep", f->sleep);
	part_x(to, "pmu_control", f->pmu);
	if (!f->cr4) {
		for (int i = 0; i < 8; i++) {
			part_x(to, "bank_pda", f->pda[i]);
		}
	}
	part_x(to, "bank", f->bank);
	for (int i = 0; i < (f->cr4 ? 4 : 5); i++) {
		part_x(to, "io", f->io[i]);
		part_x(to, "reset", f->rst[i]);
	}
	if (f->cr4) {
		part_x(to, "vector", f->vector);
		part_x(to, "control_index", f->control_index);
		for (uint32 i = 0; i < 8U; i++) {
			part_x(to, "control", f->chip_control[i]);
		}
	}
	part_x_bytes(to, "ram", f->ram, ram_size(f));
	part_x(to, "count", f->count);
	part_x(to, "position", f->at);
	for (uint32 i = 0; i < f->count; i++) {
		uint32 from = i ? 0U : f->at;
		part_x(to, "length", f->q[i].size);
		part_x_bytes(to, "bytes", f->q[i].b + from, f->q[i].size - from);
	}
	part_x(to, "incoming.length", f->in.size);
	part_x_bytes(to, "incoming.bytes", f->in.b, f->in.size);
	part_x(to, "rx_sequence", f->rx);
	part_x(to, "tx_sequence", f->tx);
	part_x(to, "tx_limit", f->limit);
	part_x(to, "synchronized", f->synced);
	part_x(to, "up", f->up);
	part_x(to, "clm_loaded", f->clm);
	part_x(to, "clm_active", f->loading);
	if (f->loading) {
		part_x(to, "clm_size", f->clm_size);
		part_x(to, "clm_id", f->clm_id);
	}
	part_x(to, "scan.running", f->scan.on);
	if (f->scan.on) {
		part_x(to, "scan.sync", f->scan.sync);
		part_x(to, "scan.result_ms", f->scan.hit);
		part_x(to, "scan.end_ms", f->scan.end);
		part_x(to, "scan.aborted", f->scan.stop);
		part_x(to, "scan.started", f->scan.begun);
		if (f->scan.begun) {
			part_x(to, "scan.start", f->scan.start);
		}
	}
	part_x(to, "pending_count", f->tells);
	for (uint32 i = 0; i < f->tells; i++) {
		part_x(to, "type", f->told[i].type);
		part_x(to, "status", f->told[i].status);
		part_x(to, "reason", f->told[i].reason);
		part_x(to, "link", f->told[i].link);
	}
	part_x(to, "joined", f->joined);
	if (f->joined) {
		part_x(to, "authorized", f->allowed);
		part_x(to, "tx_packets", f->sent);
		part_x(to, "tx_bytes", f->sent_bytes);
	}
	static const char *const settings[] = {"auth", "wsec", "wpa_auth", "mpc", "allmulti", "sleep_timeout", "roam_off", "beacon_timeout", "preferred_band", "promiscuous",
		"frameburst", "power_mode", "scan_times", "scan_times", "scan_times", "alignment"};
	for (int i = 0; i < SETTINGS; i++) {
		part_x(to, settings[i], f->set[i]);
	}
	part_x(to, "security_ie", f->ie);
	part_x_bytes(to, "mac", f->mac, 6);
	part_x_bytes(to, "events", f->events, 27);
	part_x_bytes(to, "country", f->country, 12);
	part_x(to, "multicast_size", f->multi_size);
	part_x_bytes(to, "multicast", f->multi, f->multi_size);
	part_x(to, "preferences_size", f->prefer_size);
	part_x_bytes(to, "join_preferences", f->prefer, f->prefer_size);
}

#endif
