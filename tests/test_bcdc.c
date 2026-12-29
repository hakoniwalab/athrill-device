/* SPDX-License-Identifier: MIT */
#include "brcm_fmac.h"
#include "test_check.h"

#include <string.h>

static BrcmFmac fmac;
static uint8 input[128];
static uint8 output[128];

static uint32 exchange(uint32 command, uint16 id, uint32 size)
{
	input[0] = (uint8)command;
	input[1] = (uint8)(command >> 8);
	input[4] = (uint8)size;
	input[8] = command == 263 || command == 2 ? 2 : 0;
	input[10] = (uint8)id;
	input[11] = (uint8)(id >> 8);
	uint32 length = bcdc_exchange(input, size + 16, output, sizeof(output), brcm_fmac_request, &fmac);
	TEST_CHECK(length >= 16 && !memcmp(input, output, 4));
	TEST_CHECK(output[10] == input[10] && output[11] == input[11]);
	return length;
}

static void chunk(uint16 id, uint8 flags, std_bool success)
{
	memcpy(input + 16, "clmload", 8);
	uint8 *data = input + 24;
	memset(data, 0, 16);
	data[0] = flags;
	data[1] = 0x10;
	data[2] = 2;
	data[4] = 4;
	TEST_CHECK(exchange(263, id, 24) == 16);
	TEST_CHECK((output[8] & 1) == !success);
}

int main(void)
{
	uint8 address[6] = {2, 3, 4, 5, 6, 7};
	brcm_fmac_reset(&fmac, address);
	TEST_CHECK(!bcdc_exchange(input, 15, output, sizeof(output), brcm_fmac_request, &fmac));
	TEST_CHECK(!bcdc_exchange(input, 16, output, 15, brcm_fmac_request, &fmac));
	input[7] = 0xff;
	TEST_CHECK(exchange(262, 7, 4) == 16 && (output[8] & 1));
	input[7] = 0;
	memcpy(input + 16, "abc", 3);
	TEST_CHECK(exchange(262, 8, 3) == 16 && (output[8] & 1));
	TEST_CHECK(exchange(98, 0x1234, 1) == 16 && (output[8] & 1));
	TEST_CHECK(exchange(0xffff, 0xabcd, 4) == 16 && (output[8] & 1));
	TEST_CHECK(output[12] == 0xe9 && output[15] == 0xff);
	TEST_CHECK(exchange(0xffff, 0xabce, 4) == 16 && fmac.unknown_count == 1);
	memcpy(input + 16, "escan", 6);
	TEST_CHECK(exchange(263, 4, 10) == 16 && (output[8] & 1));
	memcpy(input + 16, "country", 8);
	memset(input + 24, 0, 12);
	memcpy(input + 24, "JP", 2);
	TEST_CHECK(exchange(263, 5, 20) == 16 && !(output[8] & 1));
	TEST_CHECK(exchange(262, 6, 20) == 28 && !memcmp(output + 16, input + 24, 12));
	TEST_CHECK(exchange(263, 7, 19) == 16 && (output[8] & 1));
	memcpy(input + 16, "mcast_list", 11);
	memset(input + 27, 0, 16);
	input[27] = 2;
	input[31] = 1;
	input[37] = 1;
	TEST_CHECK(exchange(263, 8, 27) == 16 && !(output[8] & 1));
	TEST_CHECK(exchange(263, 9, 21) == 16 && (output[8] & 1));
	TEST_CHECK(exchange(262, 10, 27) == 32 && !memcmp(input + 27, output + 16, 16));
	memcpy(input + 16, "cur_etheraddr", 14);
	TEST_CHECK(exchange(262, 65535, 20) == 22 && !memcmp(output + 16, address, 6));
	memcpy(input + 30, address, 6);
	input[35] = 8;
	TEST_CHECK(exchange(263, 1, 20) == 16 && !(output[8] & 1));
	TEST_CHECK(exchange(262, 2, 20) == 22 && output[21] == 8);
	input[30] = 3;
	TEST_CHECK(exchange(263, 3, 20) == 16 && (output[8] & 1));
	input[9] = 0x10;
	TEST_CHECK(exchange(262, 1, 20) == 16 && (output[8] & 1) && output[9] == 0x10);
	input[9] = 0;
	memcpy(input + 16, "event_msgs", 11);
	memset(input + 27, 0x55, sizeof(fmac.events));
	TEST_CHECK(exchange(263, 2, 38) == 16 && !(output[8] & 1));
	TEST_CHECK(exchange(262, 3, 38) == 43 && !memcmp(output + 16, input + 27, sizeof(fmac.events)));
	/* fewer events: 25 bytes, and the rest is off */
	memset(input + 27, 0xAA, 28);
	TEST_CHECK(exchange(263, 4, 11 + 25) == 16 && !(output[8] & 1));
	TEST_CHECK(exchange(262, 5, 38) == 43 && !memcmp(output + 16, input + 27, 25) && !output[41] && !output[42]);
	/* none, and more than there are: the last setting stays */
	TEST_CHECK(exchange(263, 6, 11) == 16 && (output[8] & 1));
	TEST_CHECK(exchange(263, 7, 11 + 28) == 16 && (output[8] & 1));
	TEST_CHECK(fmac.events[24] == 0xAA && !fmac.events[25] && !fmac.events[26]);
	memcpy(input + 16, "bus:txglomalign", 16);
	memset(input + 32, 0, 4);
	input[32] = 4;
	TEST_CHECK(exchange(263, 4, 20) == 16 && !(output[8] & 1));
	TEST_CHECK(exchange(262, 5, 20) == 20 && output[16] == 4);
	input[32] = 3;
	TEST_CHECK(exchange(263, 6, 20) == 16 && (output[8] & 1));
	chunk(4, 2, TRUE);
	chunk(6, 4, FALSE);
	TEST_CHECK(!fmac.clm_loaded);
	TEST_CHECK(exchange(2, 7, 4) == 16 && (output[8] & 1) && !fmac.up);
	chunk(65535, 2, TRUE);
	chunk(0, 0, TRUE);
	chunk(1, 4, TRUE);
	TEST_CHECK(fmac.clm_loaded && fmac.clm_size == 12);
	TEST_CHECK(exchange(2, 2, 4) == 16 && !(output[8] & 1) && fmac.up);
	memcpy(input + 16, "clmload", 8);
	input[28] = 5;
	TEST_CHECK(exchange(263, 2, 24) == 16 && (output[8] & 1));
	TEST_CHECK(!fmac.clm_loaded && !fmac.up);
	uint8 large[1536] = {6, 1, 0, 0, 0, 8, 0, 0};
	memcpy(large + 16, "chanspecs", 10);
	uint8 response[4096];
	TEST_CHECK(bcdc_exchange(large, sizeof(large), response, sizeof(response),
	                         brcm_fmac_request, &fmac) == 64);
	TEST_CHECK(response[16] == 11 && response[20] == 1 && response[21] == 0x10);
	TEST_CHECK(bcdc_exchange(large, 26, response, sizeof(response),
	                         brcm_fmac_request, &fmac) == 64);
	TEST_CHECK(response[16] == 11 && response[60] == 11);
	TEST_CHECK(bcdc_exchange(large, 25, response, sizeof(response),
	                         brcm_fmac_request, &fmac) == 16 && (response[8] & 1));
	TEST_CHECK(bcdc_exchange(large, 26, response, 64,
	                         brcm_fmac_request, &fmac) == 16 && (response[8] & 1));
	large[8] = 2;
	TEST_CHECK(bcdc_exchange(large, sizeof(large), response, sizeof(response),
	                         brcm_fmac_request, &fmac) == 16 && (response[8] & 1));
	return 0;
}
