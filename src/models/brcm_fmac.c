/* Driver behaviour from OpenBSD sys/dev/ic/bwfm.c, sys/dev/ic/bwfmreg.h
 * and sys/dev/sdmmc/if_bwfm_sdio.c (ISC).
 * SPDX-License-Identifier: MIT
 */
#include "brcm_fmac.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <string.h>

enum {
	WLC_GET_VERSION = 1,
	WLC_UP = 2,
	WLC_DOWN = 3,
	WLC_SET_PROMISC = 10,
	WLC_GET_RATE = 12,
	WLC_SET_INFRA = 20,
	WLC_GET_BSSID = 23,
	WLC_GET_SSID = 25,
	WLC_SET_SSID = 26,
	WLC_SCAN = 50,
	WLC_DISASSOC = 52,
	WLC_SET_ROAM_TRIGGER = 55,
	WLC_SET_ROAM_DELTA = 57,
	WLC_GET_PM = 85,
	WLC_SET_PM = 86,
	WLC_GET_REVINFO = 98,
	WLC_SCB_AUTHORIZE = 121,
	WLC_SCB_DEAUTHORIZE = 122,
	WLC_GET_RSSI = 127,
	WLC_GET_BSS_INFO = 136,
	WLC_GET_BANDLIST = 140,
	WLC_GET_ASSOCLIST = 159,
	WLC_SET_SCAN_CHANNEL_TIME = 185,
	WLC_SET_SCAN_PASSIVE_TIME = 187,
	WLC_SET_ASSOC_PREFER = 205,
	WLC_SET_FAKEFRAG = 219,
	WLC_SET_SCAN_UNASSOC_TIME = 258,
	WLC_GET_VAR = 262,
	WLC_SET_VAR = 263,
};

enum {
	BAD_ARGUMENT = -2,
	TOO_SHORT = -14,
	BUSY = -16,
	NOT_ASSOCIATED = -17,
	UNSUPPORTED = -23
};

void brcm_fmac_reset(BrcmFmac *fmac, const uint8 *address)
{
	memset(fmac, 0, sizeof(*fmac));
	fmac->model = brcm_chip(43430U);
	memcpy(fmac->mac, address, 6);
	virtual_ap_init(&fmac->ap, (const uint8 *)"athrill", 7);
}

static uint32 word(const uint8 *bytes)
{
	return bytes[0] | (bytes[1] << 8) | (bytes[2] << 16) | ((uint32)bytes[3] << 24);
}

static void put_word(uint8 *bytes, uint32 value)
{
	for (uint32 i = 0; i < 4; i++) {
		bytes[i] = (uint8)(value >> (8 * i));
	}
}

static sint32 result(uint8 *answer, uint32 *size, const void *data, uint32 length)
{
	if (*size < length) {
		return TOO_SHORT;
	}
	memcpy(answer, data, length);
	*size = length;
	return 0;
}

static sint32 number(uint8 *answer, uint32 *size, uint32 value)
{
	if (*size < 4) {
		return TOO_SHORT;
	}
	put_word(answer, value);
	*size = 4;
	return 0;
}

static sint32 setting(const BcdcRequest *request, uint8 *answer, uint32 *size,
                     uint32 *value, uint32 maximum)
{
	if (!request->set) {
		return number(answer, size, *value);
	}
	if (request->size != 4 || word(request->data) > maximum) {
		return BAD_ARGUMENT;
	}
	*value = word(request->data);
	return 0;
}

static sint32 unsupported(BrcmFmac *fmac, uint32 command, const char *name)
{
	uint32 key = command;
	for (const char *p = name; *p; p++) {
		key = key * 31 + (uint8)*p;
	}
	for (uint32 i = 0; i < fmac->unknown_count; i++) {
		if (fmac->unknown[i] == key) {
			return UNSUPPORTED;
		}
	}
	if (fmac->unknown_count < sizeof(fmac->unknown) / sizeof(fmac->unknown[0])) {
		fmac->unknown[fmac->unknown_count++] = key;
		fprintf(stderr, "INFO: Wi-Fi unsupported command %u %.48s\n", command, name);
	}
	return UNSUPPORTED;
}

static std_bool optional_probe(const char *name)
{
	static const char *const absent[] = {
		"ulp_sdioctrl", "pfn", "rsdb_mode", "tdls_enable", "mfp", "dump_obss",
		"pfn_macaddr", "sup_wpa", "scan_ver", "wlc_ver", "event_msgs_ext", "tdls_sta_info", "arpoe"
	};
	for (uint32 i = 0; i < sizeof(absent) / sizeof(absent[0]); i++) {
		if (!strcmp(name, absent[i])) {
			return TRUE;
		}
	}
	return FALSE;
}

static void leave(BrcmFmac *fmac, uint32 reason)
{
	fmac->pending_count = 0;
	if (fmac->joined) {
		fmac->joined = FALSE;
		fmac->authorized = FALSE;
		fmac->pending[0] = (BrcmEvent){.type = BRCM_DISASSOC, .reason = reason};
		fmac->pending[1] = (BrcmEvent){.type = BRCM_LINK, .reason = 2};
		fmac->pending_count = 2;
	}
}

static sint32 invalid_clm(BrcmFmac *fmac, sint32 error)
{
	if (!fmac->clm_failed) {
		fprintf(stderr, "INFO: Wi-Fi invalid CLM download\n");
	}
	fmac->clm_failed = TRUE;
	fmac->clm_active = FALSE;
	fmac->clm_loaded = FALSE;
	fmac->up = FALSE;
	leave(fmac, 3);
	return error;
}

static sint32 clm(BrcmFmac *fmac, uint16 id, const uint8 *data, uint32 length)
{
	fmac->clm_loaded = FALSE;
	if (length < 12) {
		return invalid_clm(fmac, TOO_SHORT);
	}
	uint32 flags = data[0] | (data[1] << 8);
	uint32 bytes = word(data + 4);
	if ((flags & ~6U) != 0x1000 || data[2] != 2 || data[3] ||
	    bytes != length - 12 || (flags & 2 && fmac->clm_active)) {
		return invalid_clm(fmac, BAD_ARGUMENT);
	}
	if (flags & 2) {
		fmac->clm_failed = FALSE;
		fmac->clm_active = TRUE;
		fmac->clm_size = 0;
	} else if ((uint16)(fmac->clm_id + 1) != id) {
		return invalid_clm(fmac, BAD_ARGUMENT);
	}
	if (!fmac->clm_active || !bytes || bytes > 1024 * 1024 - fmac->clm_size) {
		return invalid_clm(fmac, BAD_ARGUMENT);
	}
	fmac->clm_size += bytes;
	fmac->clm_id = id;
	if (flags & 4) {
		fmac->clm_loaded = TRUE;
		fmac->clm_active = FALSE;
	}
	return 0;
}

static sint32 mcast_list(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!request->set) {
		return result(answer, size, fmac->multicast, fmac->multicast_size);
	}
	if (request->size < 4 || request->size > sizeof(fmac->multicast) ||
	    (request->size - 4) % 6 || word(request->data) != (request->size - 4) / 6) {
		return BAD_ARGUMENT;
	}
	memcpy(fmac->multicast, request->data, request->size);
	fmac->multicast_size = request->size;
	return 0;
}

static sint32 join_pref(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!request->set) {
		return result(answer, size, fmac->join_preferences, fmac->preferences_size);
	}
	if (request->size > sizeof(fmac->join_preferences)) {
		return BAD_ARGUMENT;
	}
	memcpy(fmac->join_preferences, request->data, request->size);
	fmac->preferences_size = request->size;
	return 0;
}

static sint32 cur_etheraddr(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!request->set) {
		return result(answer, size, fmac->mac, 6);
	}
	if (request->size != 6 || (request->data[0] & 1) || !memcmp(request->data, (uint8[6]){0}, 6)) {
		return BAD_ARGUMENT;
	}
	memcpy(fmac->mac, request->data, 6);
	return 0;
}

static sint32 bw_cap(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)fmac;
	if (!request->set) {
		return number(answer, size, 1);
	}
	if (request->size != 8 || word(request->data) != 2 || word(request->data + 4) != 1) {
		return BAD_ARGUMENT;
	}
	return 0;
}

static sint32 txglomalign(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!request->set) {
		return number(answer, size, fmac->alignment);
	}
	if (request->size != 4) {
		return unsupported(fmac, request->command, "bus:txglomalign");
	}
	uint32 align = word(request->data);
	if (!align || align > 512 || (align & (align - 1))) {
		return BAD_ARGUMENT;
	}
	fmac->alignment = align;
	return 0;
}

static sint32 event_msgs(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!request->set) {
		return result(answer, size, fmac->events, sizeof(fmac->events));
	}
	/* A driver sends a bit for each event that it knows: Linux 27 bytes, or 25 for a Cypress part. */
	if (!request->size || request->size > sizeof(fmac->events)) {
		return unsupported(fmac, request->command, "event_msgs");
	}
	memset(fmac->events, 0, sizeof(fmac->events));
	memcpy(fmac->events, request->data, request->size);
	return 0;
}

static sint32 country(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!request->set) {
		return result(answer, size, fmac->country, sizeof(fmac->country));
	}
	if (request->size != sizeof(fmac->country)) {
		return unsupported(fmac, request->command, "country");
	}
	memcpy(fmac->country, request->data, request->size);
	return 0;
}

static sint32 clmload(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)answer;
	(void)size;
	return clm(fmac, request->id, request->data, request->size);
}

static sint32 ver(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)request;
	const char *version = fmac->model->version;
	return result(answer, size, version, strlen(version) + 1U);
}

static sint32 clmver(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)request;
	if (!fmac->clm_loaded) {
		return BAD_ARGUMENT;
	}
	static const char version[] = "Athrill 2.4 GHz\n";
	return result(answer, size, version, sizeof(version));
}

static sint32 cap(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)fmac;
	(void)request;
	return result(answer, size, "sta", 4);
}

static sint32 chanspecs(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)fmac;
	(void)request;
	if (*size < 48) {
		return TOO_SHORT;
	}
	put_word(answer, 11);
	for (uint32 i = 1; i <= 11; i++) {
		put_word(answer + i * 4, 0x1000 | i);
	}
	*size = 48;
	return 0;
}

static sint32 per_chan_info(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)fmac;
	if (request->size < 4 || (word(request->data) & 0xff) < 1 || (word(request->data) & 0xff) > 11) {
		return BAD_ARGUMENT;
	}
	return number(answer, size, 3);
}

static sint32 scan_names(const VirtualAp *ap, const uint8 *names, uint32 count, std_bool *match)
{
	*match = FALSE;
	for (uint32 i = 0; i < count; i++, names += 36) {
		uint32 length = word(names);
		if (length > sizeof(ap->ssid)) {
			return BAD_ARGUMENT;
		}
		if (virtual_ap_matches(ap, names + 4, length)) {
			*match = TRUE;
		}
	}
	return 0;
}

static sint32 start_scan(BrcmFmac *fmac, const uint8 *params, uint32 size, uint16 sync)
{
	enum { FIXED = 64, CHANNELS = 11, MAX_CHANNEL = 14 };
	if (size < FIXED) {
		return TOO_SHORT;
	}
	uint32 count = word(params + 60) & 0xffff;
	uint32 names = word(params + 60) >> 16;
	uint32 offset = FIXED + ((count + 1) & ~1U) * 2;
	if (count > MAX_CHANNEL || names > 10 || size != offset + names * 36 ||
	    params[43] > 1 || word(params) > sizeof(fmac->ap.ssid)) {
		return BAD_ARGUMENT;
	}
	std_bool match;
	if (scan_names(&fmac->ap, names ? params + offset : params, names ? names : 1, &match)) {
		return BAD_ARGUMENT;
	}
	const uint8 broadcast[] = {255, 255, 255, 255, 255, 255};
	if (memcmp(params + 36, broadcast, 6) && memcmp(params + 36, fmac->ap.bssid, 6)) {
		match = FALSE;
	}
	std_bool passive = params[43] == 1;
	uint32 dwell = word(params + (passive ? 52 : 48));
	if (dwell == UINT32_MAX || !dwell) {
		dwell = fmac->scan_times[passive ? 1 : 0];
		if (!dwell) {
			dwell = passive ? 110 : 40;
		}
	}
	if (dwell > 65535) {
		return BAD_ARGUMENT;
	}
	BrcmScan scan = {.sync = sync, .running = TRUE};
	for (uint32 i = 0; i < (count ? count : CHANNELS); i++) {
		uint32 channel = count ? params[FIXED + i * 2] : i + 1;
		if (!channel || channel > MAX_CHANNEL || (count && params[FIXED + i * 2 + 1] != 0x10)) {
			return BAD_ARGUMENT;
		}
		scan.end_ms += dwell;
		if (match && channel == fmac->ap.channel && !scan.result_ms) {
			scan.result_ms = scan.end_ms;
		}
	}
	fmac->scan = scan;
	return 0;
}

static sint32 escan(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)answer;
	(void)size;
	const uint8 *data = request->data;
	if (!fmac->up || request->size < 8 || word(data) != 1 || data[5]) {
		return BAD_ARGUMENT;
	}
	uint16 sync = data[6] | (data[7] << 8);
	if (data[4] == 3) {
		if (request->size != 8 || !fmac->scan.running || sync != fmac->scan.sync) {
			return BAD_ARGUMENT;
		}
		fmac->scan.aborted = TRUE;
		return 0;
	}
	if (data[4] != 1) {
		return BAD_ARGUMENT;
	}
	if (fmac->scan.running) {
		return BUSY;
	}
	return start_scan(fmac, data + 8, request->size - 8, sync);
}

uint64 brcm_fmac_tick(BrcmFmac *fmac, Sdpcm *port, uint64 now, uint64 hz)
{
	while (fmac->pending_count) {
		if (brcm_link_event(port, fmac->events, fmac->mac, fmac->ap.bssid, fmac->pending[0])) {
			return ATHRILL_DEVICE_NO_EVENT;
		}
		fmac->pending_count--;
		memmove(fmac->pending, fmac->pending + 1, fmac->pending_count * sizeof(BrcmEvent));
	}
	BrcmScan *scan = &fmac->scan;
	if (!scan->running) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (!scan->started) {
		scan->start = now;
		scan->started = TRUE;
	}
	while (scan->running) {
		uint8 status = scan->result_ms ? SCAN_PARTIAL : SCAN_SUCCESS;
		if (scan->aborted) {
			status = SCAN_ABORT;
		}
		uint32 ms = scan->result_ms ? scan->result_ms : scan->end_ms;
		uint64 duration = athrill_clocks_of_counts_up((AthrillClockRate){hz}, ms, ATHRILL_MSEC_PER_SECOND);
		uint64 elapsed = now - scan->start;
		if (!scan->aborted && elapsed < duration) {
			return duration - elapsed;
		}
		if (brcm_scan_event(port, fmac->events, fmac->mac, scan->sync, status, &fmac->ap)) {
			/* A completed FIFO read wakes the card to retry this event. */
			return ATHRILL_DEVICE_NO_EVENT;
		}
		scan->result_ms = 0;
		scan->running = status == SCAN_PARTIAL;
	}
	return ATHRILL_DEVICE_NO_EVENT;
}

static sint32 wpaie(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)answer;
	(void)size;
	if (request->size && (request->size < 2 || request->data[1] + 2U != request->size)) {
		return BAD_ARGUMENT;
	}
	fmac->security_ie = request->size != 0;
	return 0;
}

static sint32 join(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)answer;
	(void)size;
	const uint8 *data = request->data;
	uint32 offset = request->command == WLC_SET_VAR ? 56 : 36;
	if (!request->set || !fmac->up || request->size < offset ||
	    !word(data) || word(data) > sizeof(fmac->ap.ssid)) {
		return BAD_ARGUMENT;
	}
	const uint8 *bssid = NULL;
	uint32 count = 0;
	const uint8 *channels = NULL;
	if (request->size != 36) {
		if (request->size < offset + 12) {
			return TOO_SHORT;
		}
		bssid = data + offset;
		count = word(bssid + 8);
		channels = bssid + 12;
		if (count > 11 || (request->size != offset + 12 + count * 2 &&
		    (request->command != WLC_SET_SSID || request->size != offset + 12 + count * 2 + 2))) {
			return BAD_ARGUMENT;
		}
	}
	if (fmac->scan.running || fmac->pending_count || fmac->joined) {
		return BUSY;
	}
	BrcmEvent *events = fmac->pending;
	if (!virtual_ap_join(&fmac->ap, data + 4, word(data), bssid, channels, count)) {
		events[0] = (BrcmEvent){.type = BRCM_SET_SSID, .status = 3};
		fmac->pending_count = 1;
	} else if (fmac->auth == 1 || fmac->wsec || fmac->wpa_auth || fmac->security_ie) {
		events[0] = (BrcmEvent){.type = BRCM_AUTH, .status = 1, .reason = 13};
		events[1] = (BrcmEvent){.type = BRCM_SET_SSID, .status = 1};
		fmac->pending_count = 2;
	} else {
		events[0] = (BrcmEvent){.type = BRCM_AUTH};
		events[1] = (BrcmEvent){.type = BRCM_ASSOC};
		events[2] = (BrcmEvent){.type = BRCM_LINK, .link = TRUE};
		events[3] = (BrcmEvent){.type = BRCM_SET_SSID};
		fmac->pending_count = 4;
		fmac->joined = TRUE;
		fmac->authorized = TRUE;
		fmac->tx_packets = 0;
		fmac->rx_packets = 0;
		fmac->rx_multicast = 0;
		fmac->tx_bytes = 0;
		fmac->rx_bytes = 0;
	}
	return 0;
}

static void put_bytes(uint8 *out, uint64 length)
{
	put_word(out, (uint32)length);
	put_word(out + 4, (uint32)(length >> 32));
}

static sint32 station(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	const VirtualAp *ap = &fmac->ap;
	if (!fmac->joined || request->size < 6 || memcmp(request->data, ap->bssid, 6)) {
		return NOT_ASSOCIATED;
	}
	enum { STA_SIZE = 200 };
	if (*size < STA_SIZE) {
		return TOO_SHORT;
	}
	/* Version 4 station record, including the extended counters. */
	answer[0] = 4;
	answer[2] = STA_SIZE;
	answer[4] = 1;
	enum { AUTHENTICATED = 8, ASSOCIATED = 16, AUTHORIZED = 32, COUNTERS = 0x4000 };
	const uint32 flags = COUNTERS | AUTHENTICATED | ASSOCIATED;
	put_word(answer + 8, flags | (fmac->authorized ? AUTHORIZED : 0));
	memcpy(answer + 16, ap->bssid, 6);
	put_word(answer + 24, sizeof(ap->rates));
	memcpy(answer + 28, ap->rates, sizeof(ap->rates));
	put_word(answer + 52, fmac->tx_packets);
	put_word(answer + 60, fmac->rx_packets - fmac->rx_multicast);
	put_word(answer + 64, fmac->rx_multicast);
	put_word(answer + 68, ap->rates[11] * 500U);
	put_word(answer + 72, ap->rates[11] * 500U);
	put_word(answer + 84, fmac->tx_packets);
	put_word(answer + 88, fmac->rx_packets);
	put_bytes(answer + 96, fmac->tx_bytes);
	put_bytes(answer + 104, fmac->rx_bytes);
	answer[144] = (uint8)ap->signal;
	answer[152] = 1;
	*size = STA_SIZE;
	return 0;
}

static sint32 wme_ac_sta(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)request;
	if (!fmac->joined) {
		return NOT_ASSOCIATED;
	}
	const uint8 parameters[16] = {0};
	return result(answer, size, parameters, sizeof(parameters));
}

static sint32 association(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	if (!fmac->joined) {
		return NOT_ASSOCIATED;
	}
	const VirtualAp *ap = &fmac->ap;
	uint32 length = ap->length + 2;
	(void)request;
	if (*size < 12) {
		return TOO_SHORT;
	}
	put_word(answer, length);
	put_word(answer + 4, ap->element_size);
	put_word(answer + 8, 0);
	*size = 12;
	return 0;
}

static sint32 request_ies(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)request;
	if (!fmac->joined) {
		return NOT_ASSOCIATED;
	}
	return result(answer, size, fmac->ap.elements, fmac->ap.length + 2);
}

static sint32 response_ies(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	(void)request;
	if (!fmac->joined) {
		return NOT_ASSOCIATED;
	}
	return result(answer, size, fmac->ap.elements, fmac->ap.element_size);
}

typedef sint32 (*VariableHandler)(BrcmFmac *, const BcdcRequest *, uint8 *, uint32 *);

static sint32 variable(BrcmFmac *fmac, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	const char *name = (const char *)request->data;
	const uint8 *end = memchr(name, 0, request->size);
	if (!end || end == request->data) {
		return BAD_ARGUMENT;
	}
	for (const uint8 *p = request->data; p < end; p++) {
		if (*p < 32 || *p > 126) {
			return BAD_ARGUMENT;
		}
	}
	if (optional_probe(name)) {
		return UNSUPPORTED;
	}
	BcdcRequest value = *request;
	value.data = end + 1;
	value.size -= (uint32)(value.data - request->data);
	uint32 disabled = 0;
	const struct {
		const char *name;
		VariableHandler get;
		VariableHandler set;
		uint32 *setting;
		uint32 maximum;
	} variables[] = {
		{"sta_info", station, NULL, NULL, 0},
		{"qtxpower", NULL, NULL, NULL, 0},
		{"wme_ac_sta", wme_ac_sta, NULL, NULL, 0},
		{"auth", NULL, NULL, &fmac->auth, 2},
		{"wsec", NULL, NULL, &fmac->wsec, UINT32_MAX},
		{"wpa_auth", NULL, NULL, &fmac->wpa_auth, UINT32_MAX},
		{"mpc", NULL, NULL, &fmac->mpc, 1},
		{"allmulti", NULL, NULL, &fmac->allmulti, 1},
		{"pm2_sleep_ret", NULL, NULL, &fmac->sleep_timeout, 65535},
		{"roam_off", NULL, NULL, &fmac->roam_off, 1},
		{"bcn_timeout", NULL, NULL, &fmac->beacon_timeout, 255},
		{"bus:rxglom", NULL, NULL, &disabled, 0},
		{"txbf", NULL, NULL, &disabled, 0},
		{"toe_ol", NULL, NULL, &disabled, 0},
		{"arp_ol", NULL, NULL, &disabled, 0},
		{"ndoe", NULL, NULL, &disabled, 0},
		{"mcast_list", mcast_list, mcast_list, NULL, 0},
		{"join_pref", join_pref, join_pref, NULL, 0},
		{"cur_etheraddr", cur_etheraddr, cur_etheraddr, NULL, 0},
		{"bw_cap", bw_cap, bw_cap, NULL, 0},
		{"bus:txglomalign", txglomalign, txglomalign, NULL, 0},
		{"event_msgs", event_msgs, event_msgs, NULL, 0},
		{"country", country, country, NULL, 0},
		{"clmload", NULL, clmload, NULL, 0},
		{"ver", ver, NULL, NULL, 0},
		{"clmver", clmver, NULL, NULL, 0},
		{"cap", cap, NULL, NULL, 0},
		{"chanspecs", chanspecs, NULL, NULL, 0},
		{"per_chan_info", per_chan_info, NULL, NULL, 0},
		{"escan", NULL, escan, NULL, 0},
		{"join", NULL, join, NULL, 0},
		{"wpaie", NULL, wpaie, NULL, 0},
		{"assoc_info", association, NULL, NULL, 0},
		{"assoc_req_ies", request_ies, NULL, NULL, 0},
		{"assoc_resp_ies", response_ies, NULL, NULL, 0},
		{"chanspec", NULL, NULL, NULL, fmac->joined ? 0x1000 | fmac->ap.channel : 0x1001},
		{"vhtmode", NULL, NULL, NULL, 0},
		{"nmode", NULL, NULL, NULL, 0},
		{"rxchain", NULL, NULL, NULL, 1},
	};

	for (uint32 i = 0; i < sizeof(variables) / sizeof(variables[0]); i++) {
		if (strcmp(name, variables[i].name)) {
			continue;
		}
		VariableHandler handler = value.set ? variables[i].set : variables[i].get;
		if (handler) {
			return handler(fmac, &value, answer, size);
		}
		if (variables[i].setting) {
			return setting(&value, answer, size, variables[i].setting, variables[i].maximum);
		}
		if (!value.set && !variables[i].set) {
			return number(answer, size, variables[i].maximum);
		}
		break;
	}
	return unsupported(fmac, request->command, name);
}

sint32 brcm_fmac_request(void *context, const BcdcRequest *request, uint8 *answer, uint32 *size)
{
	BrcmFmac *fmac = context;
	if (request->interface) {
		return BAD_ARGUMENT;
	}
	switch (request->command) {
	case WLC_GET_VERSION:
		return number(answer, size, 2);
	case WLC_UP:
	case WLC_DOWN:
		if (!request->set || request->size != 4 || (request->command == WLC_UP && !fmac->clm_loaded)) {
			return BAD_ARGUMENT;
		}
		fmac->up = request->command == WLC_UP;
		if (!fmac->up) {
			leave(fmac, 3);
			fmac->scan.aborted = fmac->scan.running;
		}
		return 0;
	case WLC_GET_RATE:
	case WLC_GET_BSSID:
	case WLC_GET_SSID:
	case WLC_GET_RSSI:
	case WLC_GET_BSS_INFO:
		if (request->set || !fmac->joined) {
			return NOT_ASSOCIATED;
		}
		if (request->command == WLC_GET_RATE) {
			return number(answer, size, fmac->ap.rates[11]);
		}
		if (request->command == WLC_GET_BSSID) {
			return result(answer, size, fmac->ap.bssid, 6);
		}
		if (request->command == WLC_GET_SSID) {
			if (*size < 36) {
				return TOO_SHORT;
			}
			put_word(answer, fmac->ap.length);
			memcpy(answer + 4, fmac->ap.ssid, fmac->ap.length);
			*size = 36;
			return 0;
		}
		if (request->command == WLC_GET_RSSI) {
			return number(answer, size, (uint32)fmac->ap.signal);
		}
		if (*size < 132U + fmac->ap.element_size) {
			return TOO_SHORT;
		}
		*size = 4 + brcm_bss_info(answer + 4, &fmac->ap);
		put_word(answer, *size);
		return 0;
	case WLC_SCB_AUTHORIZE:
	case WLC_SCB_DEAUTHORIZE:
		if (!request->set || request->size != 6 || !fmac->joined ||
		    memcmp(request->data, fmac->ap.bssid, 6)) {
			return BAD_ARGUMENT;
		}
		fmac->authorized = request->command == WLC_SCB_AUTHORIZE;
		return 0;
	case WLC_SET_ASSOC_PREFER:
		return setting(request, answer, size, &fmac->preferred_band, 2);
	case WLC_SET_SSID:
		return join(fmac, request, answer, size);
	case WLC_SCAN:
		/* The legacy scan command with a single -1 channel cancels an escan. */
		if (!request->set || request->size != 68 || word(request->data + 60) != 1 ||
		    request->data[64] != 255 || request->data[65] != 255) {
			return BAD_ARGUMENT;
		}
		fmac->scan.aborted = fmac->scan.running;
		return 0;
	case WLC_DISASSOC:
		if (!request->set || (request->size != 10 && request->size != 12)) {
			return BAD_ARGUMENT;
		}
		if (fmac->joined && memcmp(request->data + 4, fmac->ap.bssid, 6) &&
		    memcmp(request->data + 4, (uint8[6]){0}, 6)) {
			return BAD_ARGUMENT;
		}
		leave(fmac, word(request->data));
		return 0;
	case WLC_SET_PROMISC:
		return setting(request, answer, size, &fmac->promiscuous, 1);
	case WLC_SET_INFRA: {
		uint32 mode = 1;
		return setting(request, answer, size, &mode, mode);
	}
	case WLC_SET_ROAM_TRIGGER:
	case WLC_SET_ROAM_DELTA:
		if (!request->set || request->size != 8) {
			return BAD_ARGUMENT;
		}
		if (request->command == WLC_SET_ROAM_TRIGGER) {
			fmac->roam_trigger = word(request->data);
		} else {
			fmac->roam_delta = word(request->data);
		}
		return 0;
	case WLC_SET_FAKEFRAG:
		return setting(request, answer, size, &fmac->frameburst, 1);
	case WLC_GET_PM:
	case WLC_SET_PM:
		return setting(request, answer, size, &fmac->power_mode, 2);
	case WLC_SET_SCAN_CHANNEL_TIME:
	case WLC_SET_SCAN_PASSIVE_TIME:
	case WLC_SET_SCAN_UNASSOC_TIME: {
		uint32 index = request->command == WLC_SET_SCAN_CHANNEL_TIME ? 0 : request->command == WLC_SET_SCAN_PASSIVE_TIME ? 1 : 2;
		return setting(request, answer, size, &fmac->scan_times[index], 65535);
	}
	case WLC_GET_REVINFO:
		if (*size < 68) {
			return TOO_SHORT;
		}
		put_word(answer, 0x14e4);
		put_word(answer + 4, fmac->model->card_id);
		put_word(answer + 12, fmac->model->revision);
		put_word(answer + 16, 48);
		put_word(answer + 44, fmac->model->part);
		*size = 68;
		return 0;
	case WLC_GET_ASSOCLIST:
		if (request->set || request->size < 4 || *size < 4) {
			return TOO_SHORT;
		}
		if (!fmac->joined || !word(request->data)) {
			return number(answer, size, 0);
		}
		if (*size < 10) {
			return TOO_SHORT;
		}
		put_word(answer, 1);
		memcpy(answer + 4, fmac->ap.bssid, 6);
		*size = 10;
		return 0;
	case WLC_GET_BANDLIST:
		if (*size < 8) {
			return TOO_SHORT;
		}
		put_word(answer, 1);
		put_word(answer + 4, 2);
		*size = 8;
		return 0;
	case WLC_GET_VAR:
	case WLC_SET_VAR:
		if (request->set != (request->command == WLC_SET_VAR)) {
			return BAD_ARGUMENT;
		}
		return variable(fmac, request, answer, size);
	default:
		return unsupported(fmac, request->command, "");
	}
}

std_bool brcm_fmac_cut(BrcmFmac *fmac)
{
	if (!fmac->joined) {
		return FALSE;
	}
	leave(fmac, 3);
	return TRUE;
}

static void brcm_scan_state(BrcmFmac *fmac, const AthrillStateIo *io)
{
	if (!ATHRILL_STATE_BOOL(io, fmac, scan.running)) {
		return;
	}
	ATHRILL_STATE_U16(io, fmac, scan.sync, UINT16_MAX);
	ATHRILL_STATE_U32(io, fmac, scan.result_ms, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, scan.end_ms, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, fmac, scan.aborted);
	if (ATHRILL_STATE_BOOL(io, fmac, scan.started)) {
		ATHRILL_STATE_U64(io, fmac, scan.start);
	}
}

static void brcm_connection_state(BrcmFmac *fmac, const AthrillStateIo *io)
{
	uint32 count = ATHRILL_STATE_U32(io, fmac, pending_count, sizeof(fmac->pending) / sizeof(fmac->pending[0]));

	for (uint32 i = 0; i < count; i++) {
		BrcmEvent *event = &fmac->pending[i];
		ATHRILL_STATE_U8(io, event, type, sizeof(fmac->events) * 8U - 1U);
		ATHRILL_STATE_U8(io, event, status, UINT8_MAX);
		ATHRILL_STATE_U32(io, event, reason, UINT32_MAX);
		ATHRILL_STATE_BOOL(io, event, link);
	}
	if (!ATHRILL_STATE_BOOL(io, fmac, joined)) {
		return;
	}
	/* Frames come only from a cable, and with one a restore ends the connection. So those that came are not counted here. */
	ATHRILL_STATE_BOOL(io, fmac, authorized);
	ATHRILL_STATE_U32(io, fmac, tx_packets, UINT32_MAX);
	ATHRILL_STATE_U64(io, fmac, tx_bytes);
}

/* The access point is from the device tree. What was only noted for the person who watches is not saved. */
void brcm_fmac_state(BrcmFmac *fmac, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, fmac, up);
	ATHRILL_STATE_BOOL(io, fmac, clm_loaded);
	if (ATHRILL_STATE_BOOL(io, fmac, clm_active)) {
		ATHRILL_STATE_U32(io, fmac, clm_size, UINT32_MAX);
		ATHRILL_STATE_U16(io, fmac, clm_id, UINT16_MAX);
	}
	brcm_scan_state(fmac, io);
	brcm_connection_state(fmac, io);
	ATHRILL_STATE_U32(io, fmac, auth, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, wsec, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, wpa_auth, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, mpc, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, allmulti, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, sleep_timeout, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, roam_off, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, beacon_timeout, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, preferred_band, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, promiscuous, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, frameburst, UINT32_MAX);
	ATHRILL_STATE_U32(io, fmac, power_mode, UINT32_MAX);
	for (uint32 i = 0; i < 3; i++) {
		ATHRILL_STATE_U32(io, fmac, scan_times[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, fmac, alignment, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, fmac, security_ie);
	ATHRILL_STATE_BYTES(io, fmac, mac);
	ATHRILL_STATE_BYTES(io, fmac, events);
	ATHRILL_STATE_BYTES(io, fmac, country);
	uint32 multicast = ATHRILL_STATE_U32(io, fmac, multicast_size, sizeof(fmac->multicast));
	io->bytes(io->context, "multicast", fmac->multicast, multicast);
	uint32 preferences = ATHRILL_STATE_U32(io, fmac, preferences_size, sizeof(fmac->join_preferences));
	io->bytes(io->context, "join_preferences", fmac->join_preferences, preferences);
}
