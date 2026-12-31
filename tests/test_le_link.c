/* The link layer of Bluetooth LE with the test as the air, the clock and the host. A clock is 1 us.
 * SPDX-License-Identifier: MIT
 */
#include "hci.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

enum { INTERVAL = 160, UNIT = 625, KEPT = 64 };

static uint64 clock_now;
static struct {
	uint8 bytes[80];
	uint32 size, usec;
	uint64 at;
} frames[KEPT];
static uint32 frame_count;
static uint8 events[KEPT][64];
static uint32 event_count, room;
static Hci hci;

static uint64 now(void *context)
{
	(void)context;
	return clock_now;
}

static uint64 send(void *context, const uint8 *frame, uint32 size, uint32 usec)
{
	(void)context;
	TEST_CHECK(frame_count < KEPT && size <= sizeof(frames[0].bytes));
	memcpy(frames[frame_count].bytes, frame, size);
	frames[frame_count].size = size;
	frames[frame_count].usec = usec;
	frames[frame_count++].at = clock_now;
	return clock_now + usec;
}

static std_bool event(void *context, uint8 type, const uint8 *data, uint32 size, std_bool may_be_lost)
{
	(void)context;
	TEST_CHECK(type == 4U && may_be_lost);
	TEST_CHECK(size == data[1] + 2U && size <= sizeof(events[0]));
	if (event_count >= room) {
		return FALSE;
	}
	memcpy(events[event_count++], data, size);
	return TRUE;
}

static void wake(void *context)
{
	(void)context;
}

static const LePortOps ops = {now, send, event, wake};

static uint8 command(uint16 opcode, const uint8 *data, uint8 length)
{
	HciReply reply;

	hci_command(&hci, opcode, data, length, &reply);
	return reply.status;
}

static void start(void)
{
	memset(&hci, 0, sizeof(hci));
	memcpy(hci.address, (uint8[]){1, 2, 3, 4, 5, 6}, 6);
	hci.le.port.ops = &ops;
	hci.le.port.rate.hz = 1000000U;
	hci_reset(&hci);
	clock_now = 1000U;
	frame_count = event_count = 0U;
	room = KEPT;
}

/* interval INTERVAL * 625 us */
static uint8 advertise(uint8 type, uint8 own, uint8 channels)
{
	const uint8 parameters[15] = {INTERVAL, 0, INTERVAL, 0, type, own, 0, 0, 0, 0, 0, 0, 0, channels, 0};
	const uint8 status = command(0x2006, parameters, sizeof(parameters));

	return status ? status : command(0x200a, (uint8[]){1}, 1);
}

static void set_data(uint16 opcode, uint8 length, uint8 first)
{
	uint8 data[32] = {length};

	for (uint8 i = 0; i < length; i++) {
		data[1 + i] = (uint8)(first + i);
	}
	TEST_CHECK(command(opcode, data, sizeof(data)) == HCI_OK);
}

static uint8 scan(uint8 active, uint8 interval, uint8 window, uint8 filter)
{
	const uint8 parameters[7] = {active, interval, 0, window, 0, 0, 0};
	const uint8 status = command(0x200b, parameters, sizeof(parameters));

	return status ? status : command(0x200c, (uint8[]){1, filter}, 2);
}

static void test_advertising(void)
{
	uint64 last = 0, delays = 0;

	start();
	TEST_CHECK(le_link_tick(&hci.le, clock_now) == ATHRILL_DEVICE_NO_EVENT);
	set_data(0x2008, 31, 10);
	set_data(0x2009, 5, 90);
	TEST_CHECK(advertise(0, 0, 7) == HCI_OK);
	for (uint32 i = 0; i < 20U; i++) {
		const uint64 next = le_link_tick(&hci.le, clock_now);

		TEST_CHECK(frame_count == 3U * (i + 1U));
		for (uint32 j = 0; j < 3U; j++) {
			const uint8 *frame = frames[3U * i + j].bytes;

			TEST_CHECK(frames[3U * i + j].size == 13U + 31U + 5U && frames[3U * i + j].usec == 8U * 47U);
			TEST_CHECK(!memcmp(frame, (uint8[]){1, 1, (uint8)(37U + j), 0, 0, 1, 2, 3, 4, 5, 6, 31, 5, 10}, 14));
			TEST_CHECK(frame[13 + 31] == 90U);
		}
		TEST_CHECK(le_link_tick(&hci.le, next - 1U) == next && frame_count == 3U * (i + 1U));
		TEST_CHECK(next - clock_now >= INTERVAL * UNIT && next - clock_now <= INTERVAL * UNIT + 10000U);
		delays += next - clock_now != last;
		last = next - clock_now;
		clock_now = next;
	}
	TEST_CHECK(delays > 15U);
	TEST_CHECK(command(0x200a, (uint8[]){0}, 1) == HCI_OK);
	TEST_CHECK(le_link_tick(&hci.le, clock_now + 1000000U) == ATHRILL_DEVICE_NO_EVENT && frame_count == 60U);
	frame_count = 0U;
	TEST_CHECK(advertise(3, 0, 4) == HCI_OK);
	(void)le_link_tick(&hci.le, clock_now);
	TEST_CHECK(frame_count == 1U && frames[0].bytes[2] == 39U && frames[0].bytes[12] == 0U);
}

/* Without a scan response there are 3 + data bytes behind the address. */
static void hear(uint64 at, uint8 channel, uint8 type, uint8 address)
{
	const uint8 frame[] = {1, 1, channel, type, 1, address, 9, 9, 9, 9, 9, 2, 1, 0x55, 0x66, 0x77};

	clock_now = at + 500U;
	le_link_receive(&hci.le, at, frame, sizeof(frame));
}

static void test_window(void)
{
	/* interval 10 ms, window 5 ms */
	start();
	TEST_CHECK(scan(0, 16, 8, 0) == HCI_OK);
	hear(999U, 37, 0, 1);
	TEST_CHECK(event_count == 0U);
	hear(1000U, 37, 0, 1);
	hear(5999U, 37, 0, 2);
	TEST_CHECK(event_count == 2U);
	hear(6000U, 37, 0, 3);
	hear(10999U, 38, 0, 3);
	hear(11000U, 37, 0, 3);
	TEST_CHECK(event_count == 2U);
	hear(11000U, 38, 0, 4);
	hear(21000U, 39, 0, 5);
	hear(31000U, 37, 0, 6);
	TEST_CHECK(event_count == 5U);
	TEST_CHECK(!memcmp(events[0], (uint8[]){0x3e, 14, 2, 1, 0, 1, 1, 9, 9, 9, 9, 9, 2, 0x55, 0x66, 0xce}, 16));
	TEST_CHECK(command(0x200c, (uint8[]){0, 0}, 2) == HCI_OK);
	hear(31001U, 37, 0, 6);
	TEST_CHECK(event_count == 5U);
}

static void test_reports(void)
{
	start();
	TEST_CHECK(scan(1, 16, 16, 1) == HCI_OK);
	/* before the scan began */
	for (uint8 channel = 37; channel < 40U; channel++) {
		hear(999U, channel, 0, 1);
	}
	TEST_CHECK(event_count == 0U);
	clock_now = 1000U;
	hear(1000U, 37, 0, 1);
	TEST_CHECK(event_count == 2U && events[1][4] == 4U && events[1][12] == 1U && events[1][13] == 0x77U);
	hear(1100U, 37, 0, 1);
	TEST_CHECK(event_count == 2U);
	hear(1200U, 37, 3, 2);
	TEST_CHECK(event_count == 3U && events[2][4] == 3U);
	for (uint8 i = 0; i < 40U; i++) {
		hear(1300U + i, 37, 3, (uint8)(100U + i));
	}
	TEST_CHECK(event_count == 43U);
	hear(1400U, 37, 3, 139);
	TEST_CHECK(event_count == 43U);
	hear(1401U, 37, 3, 100);
	TEST_CHECK(event_count == 44U);
	/* a new scan tells everything again */
	TEST_CHECK(command(0x200c, (uint8[]){0, 0}, 2) == HCI_OK && command(0x200c, (uint8[]){1, 1}, 2) == HCI_OK);
	hear(clock_now, 37, 3, 100);
	TEST_CHECK(event_count == 45U);
	room = event_count;
	hear(clock_now, 37, 3, 101);
	TEST_CHECK(event_count == 45U && hci.le.lost_reports == 1U);
	room = KEPT;
	TEST_CHECK(command(0x2001, (uint8[8]){0x1d}, 8) == HCI_OK);
	hear(clock_now, 37, 3, 102);
	TEST_CHECK(event_count == 45U);
}

/* What comes from the air may have any length and content. */
static void test_bad_frames(void)
{
	const uint8 good[] = {1, 1, 37, 0, 1, 1, 9, 9, 9, 9, 9, 2, 1, 0x55, 0x66, 0x77};
	const uint8 change[][2] = {{0, 2}, {1, 2}, {2, 36}, {2, 40}, {3, 1}, {3, 4}, {4, 2}, {11, 32}, {11, 1}, {12, 2}, {12, 255}};
	uint8 bad[sizeof(good) + 1U] = {0};
	uint8 large[13U + 32U + 1U] = {0};
	uint8 *exact;
	uint32 count = 0;

	start();
	TEST_CHECK(scan(1, 16, 16, 0) == HCI_OK);
	for (uint32 size = 0; size <= sizeof(bad); size++) {
		memcpy(bad, good, sizeof(good));
		if (size != sizeof(good)) {
			le_link_receive(&hci.le, clock_now, bad, size);
			count++;
		}
	}
	for (uint32 i = 0; i < sizeof(change) / sizeof(change[0]); i++) {
		memcpy(bad, good, sizeof(good));
		bad[change[i][0]] = change[i][1];
		le_link_receive(&hci.le, clock_now, bad, sizeof(good));
		count++;
	}
	for (uint8 i = 11; i <= 12U; i++) {
		memcpy(large, good, 13);
		large[11] = large[12] = 1U;
		large[i] = 32U;
		le_link_receive(&hci.le, clock_now, large, sizeof(large));
		count++;
	}
	/* a memory check sees a read behind the end */
	for (uint32 size = 1; size < 13U; size++) {
		exact = malloc(size);
		TEST_CHECK(exact != NULL);
		memcpy(exact, good, size);
		le_link_receive(&hci.le, clock_now, exact, size);
		free(exact);
		count++;
	}
	TEST_CHECK(event_count == 0U && hci.le.bad_frames == count);
	le_link_receive(&hci.le, clock_now, good, sizeof(good));
	TEST_CHECK(event_count == 2U);
}

static void test_commands(void)
{
	static const uint8 limits[][2] = {{0, 0x1f}, {2, 0x9f}, {4, 1}, {4, 4}, {5, 2}, {13, 0}, {13, 8}, {14, 1}};
	static const uint8 scans[][2] = {{0, 2}, {1, 3}, {3, 3}, {3, 17}, {5, 2}, {6, 1}};
	uint8 data[32] = {32};

	start();
	for (uint32 i = 0; i < sizeof(limits) / sizeof(limits[0]); i++) {
		uint8 parameters[15] = {INTERVAL, 0, INTERVAL, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0};

		parameters[limits[i][0]] = limits[i][1];
		TEST_CHECK(command(0x2006, parameters, sizeof(parameters)) == HCI_INVALID);
	}
	for (uint32 i = 0; i < sizeof(scans) / sizeof(scans[0]); i++) {
		uint8 parameters[7] = {0, 16, 0, 16, 0, 0, 0};

		parameters[scans[i][0]] = scans[i][1];
		TEST_CHECK(command(0x200b, parameters, sizeof(parameters)) == HCI_INVALID);
	}
	TEST_CHECK(command(0x2008, data, sizeof(data)) == HCI_INVALID && command(0x2009, data, sizeof(data)) == HCI_INVALID);
	TEST_CHECK(command(0x2008, data, 31) == HCI_INVALID && command(0x200a, data, 0) == HCI_INVALID);
	TEST_CHECK(command(0x200a, (uint8[]){2}, 1) == HCI_INVALID && command(0x200c, (uint8[]){1, 2}, 2) == HCI_INVALID);
	/* a random address has to be set first, and not while it is in use */
	TEST_CHECK(advertise(0, 1, 7) == HCI_INVALID);
	TEST_CHECK(command(0x2005, (uint8[]){9, 8, 7, 6, 5, 0xc4}, 6) == HCI_OK && advertise(0, 1, 7) == HCI_OK);
	(void)le_link_tick(&hci.le, clock_now);
	TEST_CHECK(!memcmp(frames[0].bytes + 4, (uint8[]){1, 9, 8, 7, 6, 5, 0xc4}, 7));
	TEST_CHECK(command(0x2005, (uint8[]){1, 1, 1, 1, 1, 0xc1}, 6) == HCI_DISALLOWED && advertise(0, 0, 7) == HCI_DISALLOWED);
	TEST_CHECK(scan(1, 16, 16, 0) == HCI_OK && scan(1, 16, 16, 0) == HCI_DISALLOWED);
	/* the reset ends everything */
	TEST_CHECK(command(0x0c03, NULL, 0) == HCI_OK && !hci.le.advertiser.enabled && !hci.le.scanner.enabled);
	TEST_CHECK(le_link_tick(&hci.le, clock_now) == ATHRILL_DEVICE_NO_EVENT && hci.le.public_address[0] == 1U);
	TEST_CHECK(!hci_event_enabled(&hci, 0x3e) && hci_event_enabled(&hci, 0x05));
	TEST_CHECK(hci_event_enabled(&hci, 0x0e) && hci_event_enabled(&hci, 0x0f) && hci_event_enabled(&hci, 0x13));
	TEST_CHECK(command(0x0c01, (uint8[8]){0, 0, 0, 0, 0, 0, 0, 0x20}, 8) == HCI_OK);
	TEST_CHECK(hci_event_enabled(&hci, 0x3e) && !hci_event_enabled(&hci, 0x05) && !hci_event_enabled(&hci, 0));
}

int main(void)
{
	test_advertising();
	test_window();
	test_reports();
	test_bad_frames();
	test_commands();
	return 0;
}
