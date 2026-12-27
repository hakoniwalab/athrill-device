/* SPDX-License-Identifier: MIT */
#include "brcm_fmac.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <string.h>

enum { BAD_ARGUMENT = -2, BUSY = -16, TOO_SHORT = -14, UNSUPPORTED = -23 };

void brcm_fmac_reset(BrcmFmac *fmac, const uint8 *address)
{
	memset(fmac, 0, sizeof(*fmac));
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
		"pfn_macaddr", "sup_wpa", "scan_ver", "wlc_ver", "event_msgs_ext"
	};
	for (uint32 i = 0; i < sizeof(absent) / sizeof(absent[0]); i++) {
		if (!strcmp(name, absent[i])) {
			return TRUE;
		}
	}
	return FALSE;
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
	if (request->size != sizeof(fmac->events)) {
		return unsupported(fmac, request->command, "event_msgs");
	}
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
	(void)fmac;
	(void)request;
	static const char version[] = "Athrill BCM43430 simulation 1.0\n";
	return result(answer, size, version, sizeof(version));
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
	enum { FIXED = 64, CHANNELS = 11 };
	if (size < FIXED) {
		return TOO_SHORT;
	}
	uint32 count = word(params + 60) & 0xffff;
	uint32 names = word(params + 60) >> 16;
	uint32 offset = FIXED + ((count + 1) & ~1U) * 2;
	if (count > CHANNELS || names > 10 || size != offset + names * 36 ||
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
		if (!channel || channel > CHANNELS || (count && params[FIXED + i * 2 + 1] != 0x10)) {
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
		{"chanspec", NULL, NULL, NULL, 0x1001},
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
	case 1:
		return number(answer, size, 2);
	case 2:
	case 3:
		if (!request->set || request->size != 4 || (request->command == 2 && !fmac->clm_loaded)) {
			return BAD_ARGUMENT;
		}
		fmac->up = request->command == 2;
		if (!fmac->up && fmac->scan.running) {
			fmac->scan.aborted = TRUE;
		}
		return 0;
	case 10:
		return setting(request, answer, size, &fmac->promiscuous, 1);
	case 20: {
		uint32 mode = 1;
		return setting(request, answer, size, &mode, mode);
	}
	case 55:
	case 57:
		if (!request->set || request->size != 8) {
			return BAD_ARGUMENT;
		}
		if (request->command == 55) {
			fmac->roam_trigger = word(request->data);
		} else {
			fmac->roam_delta = word(request->data);
		}
		return 0;
	case 219:
		return setting(request, answer, size, &fmac->frameburst, 1);
	case 85:
	case 86:
		return setting(request, answer, size, &fmac->power_mode, 2);
	case 185:
	case 187:
	case 258: {
		uint32 index = request->command == 185 ? 0 : request->command == 187 ? 1 : 2;
		return setting(request, answer, size, &fmac->scan_times[index], 65535);
	}
	case 98:
		if (*size < 68) {
			return TOO_SHORT;
		}
		put_word(answer, 0x14e4);
		put_word(answer + 4, 0xa9a6);
		put_word(answer + 12, 2);
		put_word(answer + 16, 48);
		put_word(answer + 44, 43430);
		*size = 68;
		return 0;
	case 140:
		if (*size < 8) {
			return TOO_SHORT;
		}
		put_word(answer, 1);
		put_word(answer + 4, 2);
		*size = 8;
		return 0;
	case 262:
	case 263:
		if (request->set != (request->command == 263)) {
			return BAD_ARGUMENT;
		}
		return variable(fmac, request, answer, size);
	default:
		return unsupported(fmac, request->command, "");
	}
}
