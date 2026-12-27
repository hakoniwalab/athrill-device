/* SPDX-License-Identifier: MIT */
#include "sdpcm.h"
#include "test_check.h"

#include <string.h>

static Sdpcm port;

static void round_trip(uint8 channel, uint8 sequence)
{
	uint8 payload[91];
	uint8 frame[128];
	SdpcmPacket packet;
	memset(payload, sequence, sizeof(payload));
	TEST_CHECK(sdpcm_send(&port, channel, payload, sizeof(payload)) == 0);
	sdpcm_read(&port, frame, 64);
	TEST_CHECK(port.count == 1 && frame[4] == sequence && frame[5] == channel);
	sdpcm_read(&port, frame + 64, 64);
	TEST_CHECK(port.count == 0 && frame[127] == 0);
	TEST_CHECK(sdpcm_receive(&port, frame, 64, &packet) != 0);
	frame[2] ^= 1;
	TEST_CHECK(sdpcm_receive(&port, frame, sizeof(frame), &packet) != 0);
	frame[2] ^= 1;
	TEST_CHECK(sdpcm_receive(&port, frame, sizeof(frame), &packet) == 0);
	TEST_CHECK(packet.channel == channel && packet.size == sizeof(payload));
	TEST_CHECK(!memcmp(packet.data, payload, sizeof(payload)));
	TEST_CHECK(sdpcm_receive(&port, frame, sizeof(frame), &packet) != 0);
}

int main(void)
{
	sdpcm_reset(&port);
	for (uint32 i = 0; i < 260; i++) {
		round_trip((uint8)(i % 3), (uint8)i);
	}
	TEST_CHECK(port.rx_sequence == 4 && port.tx_sequence == 4);
	uint8 frame[64];
	uint8 first = 1;
	uint8 second = 2;
	TEST_CHECK(sdpcm_send(&port, SDPCM_CONTROL, &first, 1) == 0);
	TEST_CHECK(sdpcm_send(&port, SDPCM_EVENT, &second, 1) == 0);
	sdpcm_read(&port, frame, sizeof(frame));
	TEST_CHECK(frame[12] == 1 && port.count == 1);
	sdpcm_read(&port, frame, sizeof(frame));
	TEST_CHECK(frame[12] == 2 && port.count == 0);
	SdpcmPacket packet;
	port.tx_sequence = frame[4];
	port.tx_limit = port.tx_sequence;
	TEST_CHECK(sdpcm_receive(&port, frame, sizeof(frame), &packet) != 0);
	sdpcm_read(&port, frame, sizeof(frame));
	TEST_CHECK(!memcmp(frame, (uint8[64]){0}, sizeof(frame)));
	sdpcm_reset(&port);
	TEST_CHECK(sdpcm_send(&port, SDPCM_CONTROL, &first, 1) == 0);
	sdpcm_read(&port, frame, sizeof(frame));
	frame[4] = 255;
	TEST_CHECK(sdpcm_receive(&port, frame, sizeof(frame), &packet) == 0);
	TEST_CHECK(port.tx_sequence == 0);
	frame[4] = 0;
	TEST_CHECK(sdpcm_receive(&port, frame, sizeof(frame), &packet) == 0);
	return 0;
}
