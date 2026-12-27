/* SPDX-License-Identifier: MIT */
#include "brcm_fmac.h"

#include <stdio.h>
#include <string.h>

enum { BAD_ARGUMENT = -2, TOO_SHORT = -14, UNSUPPORTED = -23 };

void brcm_fmac_reset(BrcmFmac *fmac, const uint8 *address)
{
	memset(fmac, 0, sizeof(*fmac));
	memcpy(fmac->mac, address, 6);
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
	const uint8 *data = end + 1;
	uint32 length = request->size - (uint32)(data - request->data);
	if (optional_probe(name)) {
		return UNSUPPORTED;
	}
	BcdcRequest value = *request;
	value.data = data;
	value.size = length;
	if (!strcmp(name, "mpc")) {
		return setting(&value, answer, size, &fmac->mpc, 1);
	}
	if (!strcmp(name, "allmulti")) {
		return setting(&value, answer, size, &fmac->allmulti, 1);
	}
	if (!strcmp(name, "pm2_sleep_ret")) {
		return setting(&value, answer, size, &fmac->sleep_timeout, 65535);
	}
	if (!strcmp(name, "mcast_list")) {
		if (!request->set) {
			return result(answer, size, fmac->multicast, fmac->multicast_size);
		}
		if (length < 4 || length > sizeof(fmac->multicast) ||
		    (length - 4) % 6 || word(data) != (length - 4) / 6) {
			return BAD_ARGUMENT;
		}
		memcpy(fmac->multicast, data, length);
		fmac->multicast_size = length;
		return 0;
	}
	if (!strcmp(name, "roam_off")) {
		return setting(&value, answer, size, &fmac->roam_off, 1);
	}
	if (!strcmp(name, "bcn_timeout")) {
		return setting(&value, answer, size, &fmac->beacon_timeout, 255);
	}
	if (!strcmp(name, "bus:rxglom") || !strcmp(name, "txbf") ||
	    !strcmp(name, "toe_ol") || !strcmp(name, "arp_ol") || !strcmp(name, "ndoe")) {
		uint32 disabled = 0;
		return setting(&value, answer, size, &disabled, 0);
	}
	if (!strcmp(name, "join_pref")) {
		if (!request->set) {
			return result(answer, size, fmac->join_preferences, fmac->preferences_size);
		}
		if (length > sizeof(fmac->join_preferences)) {
			return BAD_ARGUMENT;
		}
		memcpy(fmac->join_preferences, data, length);
		fmac->preferences_size = length;
		return 0;
	}
	if (request->set) {
		if (!strcmp(name, "cur_etheraddr")) {
			if (length != 6 || (data[0] & 1) || !memcmp(data, (uint8[6]){0}, 6)) {
				return BAD_ARGUMENT;
			}
			memcpy(fmac->mac, data, 6);
			return 0;
		}
		if (!strcmp(name, "bw_cap")) {
			if (length != 8 || word(data) != 2 || word(data + 4) != 1) {
				return BAD_ARGUMENT;
			}
			return 0;
		}
		if (!strcmp(name, "bus:txglomalign") && length == 4) {
			uint32 align = word(data);
			if (!align || align > 512 || (align & (align - 1))) {
				return BAD_ARGUMENT;
			}
			fmac->alignment = align;
			return 0;
		}
		if (!strcmp(name, "clmload")) {
			return clm(fmac, request->id, data, length);
		}
		if (!strcmp(name, "event_msgs") && length == sizeof(fmac->events)) {
			memcpy(fmac->events, data, length);
			return 0;
		}
		if (!strcmp(name, "country") && length == sizeof(fmac->country)) {
			memcpy(fmac->country, data, length);
			return 0;
		}
		return unsupported(fmac, request->command, name);
	}
	if (!strcmp(name, "bus:txglomalign")) {
		return number(answer, size, fmac->alignment);
	}
	if (!strcmp(name, "cur_etheraddr")) {
		return result(answer, size, fmac->mac, 6);
	}
	if (!strcmp(name, "ver")) {
		static const char version[] = "Athrill BCM43430 simulation 1.0\n";
		return result(answer, size, version, sizeof(version));
	}
	if (!strcmp(name, "clmver")) {
		if (!fmac->clm_loaded) {
			return BAD_ARGUMENT;
		}
		static const char version[] = "Athrill 2.4 GHz\n";
		return result(answer, size, version, sizeof(version));
	}
	if (!strcmp(name, "cap")) {
		return result(answer, size, "sta", 4);
	}
	if (!strcmp(name, "event_msgs")) {
		return result(answer, size, fmac->events, sizeof(fmac->events));
	}
	if (!strcmp(name, "country")) {
		return result(answer, size, fmac->country, sizeof(fmac->country));
	}
	if (!strcmp(name, "bw_cap")) {
		return number(answer, size, 1);
	}
	if (!strcmp(name, "chanspec")) {
		return number(answer, size, 0x1001);
	}
	if (!strcmp(name, "vhtmode") || !strcmp(name, "nmode")) {
		return number(answer, size, 0);
	}
	if (!strcmp(name, "rxchain")) {
		return number(answer, size, 1);
	}
	if (!strcmp(name, "per_chan_info")) {
		if (length < 4 || (word(data) & 0xff) < 1 || (word(data) & 0xff) > 11) {
			return BAD_ARGUMENT;
		}
		return number(answer, size, 3);
	}
	if (!strcmp(name, "chanspecs")) {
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
