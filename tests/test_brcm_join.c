/* SPDX-License-Identifier: MIT */
#include "brcm_fmac.h"
#include "test_check.h"

#include <string.h>

static BrcmFmac fmac;
static Sdpcm port;
static uint8 answer[512];
static uint8 params[96];
static const uint8 address[] = {2, 1, 2, 3, 4, 5};

static sint32 request(uint32 code, std_bool set, const uint8 *data, uint32 length)
{
	BcdcRequest req = {.command = code, .set = set, .data = data, .size = length};
	uint32 size = sizeof(answer);
	memset(answer, 0, size);
	return brcm_fmac_request(&fmac, &req, answer, &size);
}

static sint32 get(const char *name)
{
	uint8 data[64] = {0};
	memcpy(data, name, strlen(name));
	memcpy(data + strlen(name) + 1, fmac.ap.bssid, 6);
	return request(262, FALSE, data, sizeof(data));
}

static void prepare(void)
{
	memset(params, 0, sizeof(params));
	memcpy(params, "join", 5);
	params[5] = 7;
	memcpy(params + 9, "athrill", 7);
	memcpy(params + 61, fmac.ap.bssid, 6);
	params[69] = 1;
	params[73] = 6;
	params[74] = 0x10;
}

static void event(uint8 type, uint8 status, uint8 reason, uint8 link)
{
	brcm_fmac_tick(&fmac, &port, 0, 1000000);
	TEST_CHECK(port.count);
	sdpcm_read(&port, answer, sizeof(answer));
	TEST_CHECK(answer[5] == SDPCM_EVENT && answer[43] == link);
	TEST_CHECK(answer[47] == type && answer[51] == status && answer[55] == reason);
	TEST_CHECK(!memcmp(answer + 64, fmac.ap.bssid, 6));
}

static void check_link(std_bool joined)
{
	TEST_CHECK(fmac.joined == joined);
	TEST_CHECK((request(23, FALSE, NULL, 0) == 0) == joined);
	if (joined) {
		TEST_CHECK(!memcmp(answer, fmac.ap.bssid, 6));
	}
	TEST_CHECK((request(12, FALSE, NULL, 0) == 0) == joined);
	if (joined) {
		TEST_CHECK(answer[0] == 108);
	}
	TEST_CHECK((request(127, FALSE, NULL, 0) == 0) == joined);
	if (joined) {
		TEST_CHECK(answer[0] == 206 && answer[3] == 255);
	}
	TEST_CHECK((request(136, FALSE, NULL, 0) == 0) == joined);
	if (joined) {
		TEST_CHECK(answer[4] == 109 && answer[76] == 6);
	}
	TEST_CHECK(!get("chanspec") && answer[0] == (joined ? 6 : 1));
	TEST_CHECK((get("sta_info") == 0) == joined);
	if (joined) {
		TEST_CHECK(answer[0] == 4 && answer[2] == 200 && answer[144] == 206);
		TEST_CHECK(!memcmp(answer + 16, fmac.ap.bssid, 6));
	}
	TEST_CHECK(!request(159, FALSE, (const uint8[4]){128}, 4));
	TEST_CHECK(answer[0] == joined);
	if (joined) {
		TEST_CHECK(!memcmp(answer + 4, fmac.ap.bssid, 6));
	}
	TEST_CHECK((get("assoc_info") == 0) == joined);
	if (joined) {
		TEST_CHECK(answer[0] == 9 && answer[4] == 34);
	}
	TEST_CHECK((get("assoc_req_ies") == 0) == joined);
	if (joined) {
		TEST_CHECK(!memcmp(answer, "\0\7athrill", 9));
	}
	TEST_CHECK((get("assoc_resp_ies") == 0) == joined);
	if (joined) {
		TEST_CHECK(!memcmp(answer, fmac.ap.elements, fmac.ap.element_size));
	}
}

static void failures(void)
{
	TEST_CHECK(!request(263, TRUE, (const uint8 *)"wpa_auth\0\4\0\0\0", 13));
	TEST_CHECK(!request(205, TRUE, (const uint8[4]){2}, 4));
	TEST_CHECK(!get("wpa_auth") && answer[0] == 4);
	TEST_CHECK(!request(263, TRUE, (const uint8 *)"wpa_auth\0\0\0\0\0", 13));
	TEST_CHECK(!request(205, FALSE, NULL, 0) && answer[0] == 2);
	TEST_CHECK(request(205, TRUE, (const uint8[4]){3}, 4) == -2);
	TEST_CHECK(request(23, FALSE, NULL, 0) == -17);
	prepare();
	for (uint32 i = 0; i < 75; i++) {
		TEST_CHECK(request(263, TRUE, params, i));
	}
	TEST_CHECK(request(263, TRUE, params, 76));
	params[5] = 33;
	TEST_CHECK(request(263, TRUE, params, 75));
	prepare();
	params[9] = 'b';
	TEST_CHECK(!request(263, TRUE, params, 75));
	event(BRCM_SET_SSID, 3, 0, 0);
	prepare();
	params[66] = 2;
	TEST_CHECK(!request(263, TRUE, params, 75));
	event(BRCM_SET_SSID, 3, 0, 0);
	prepare();
	params[73] = 1;
	TEST_CHECK(!request(263, TRUE, params, 75));
	event(BRCM_SET_SSID, 3, 0, 0);
	prepare();
	TEST_CHECK(!request(263, TRUE, (const uint8 *)"wsec\0\4\0\0\0", 9));
	TEST_CHECK(!request(263, TRUE, params, 75));
	event(BRCM_AUTH, 1, 13, 0);
	event(BRCM_SET_SSID, 1, 0, 0);
	check_link(FALSE);
	TEST_CHECK(!request(263, TRUE, (const uint8 *)"wsec\0\0\0\0\0", 9));
}

static void scan(void)
{
	uint8 data[78] = {"escan"};
	data[6] = 1;
	data[10] = 1;
	memset(data + 50, 255, 6);
	TEST_CHECK(!request(263, TRUE, data, sizeof(data)));
	TEST_CHECK(request(263, TRUE, params, 75) == -16);
	TEST_CHECK(brcm_fmac_tick(&fmac, &port, 0, 1000000) == 240000);
	TEST_CHECK(brcm_fmac_tick(&fmac, &port, 440000, 1000000) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!fmac.scan.running && !port.count);
}

int main(void)
{
	brcm_fmac_reset(&fmac, address);
	sdpcm_reset(&port);
	memset(fmac.events, 255, sizeof(fmac.events));
	fmac.events[8] = 0;
	check_link(FALSE);
	prepare();
	TEST_CHECK(request(263, TRUE, params, 75));
	fmac.up = TRUE;
	failures();
	TEST_CHECK(!request(263, TRUE, params, 75));
	event(BRCM_AUTH, 0, 0, 0);
	event(BRCM_ASSOC, 0, 0, 0);
	event(BRCM_LINK, 0, 0, 1);
	event(BRCM_SET_SSID, 0, 0, 0);
	check_link(TRUE);
	scan();
	check_link(TRUE);
	uint8 disconnect[12] = {3};
	memcpy(disconnect + 4, fmac.ap.bssid, 6);
	TEST_CHECK(request(52, TRUE, disconnect, 9));
	TEST_CHECK(!request(52, TRUE, disconnect, sizeof(disconnect)));
	event(BRCM_DISASSOC, 0, 3, 0);
	event(BRCM_LINK, 0, 2, 0);
	check_link(FALSE);
	scan();
	memset(fmac.events, 0, sizeof(fmac.events));
	fmac.events[2] = 1;
	TEST_CHECK(!request(26, TRUE, params + 5, 36));
	event(BRCM_LINK, 0, 0, 1);
	TEST_CHECK(!port.count && !fmac.pending_count);
	check_link(TRUE);
	TEST_CHECK(!request(3, TRUE, (const uint8[4]){0}, 4));
	event(BRCM_LINK, 0, 2, 0);
	check_link(FALSE);
	fmac.up = TRUE;
	memset(fmac.events, 255, sizeof(fmac.events));
	TEST_CHECK(!request(263, TRUE, params, 75));
	TEST_CHECK(!request(52, TRUE, disconnect, 12));
	event(BRCM_DISASSOC, 0, 3, 0);
	event(BRCM_LINK, 0, 2, 0);
	TEST_CHECK(!fmac.pending_count && !port.count);
	return 0;
}
