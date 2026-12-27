/* SPDX-License-Identifier: MIT */
#include "h4.h"
#include "test_check.h"

#include <string.h>

static void dispatch(void *context, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	hci_command(context, opcode, data, length, reply);
}

static void no_data(void *context, const uint8 *packet, uint32 size)
{
	(void)context;
	TEST_CHECK(size == 8U && packet[2] == 4U && packet[7] == 0U);
}

static const H4Host host = {dispatch, no_data};

static void feed(H4 *wire, Hci *hci, const uint8 *bytes, uint32 count)
{
	for (uint32 i = 0; i < count; i++) {
		h4_receive(wire, bytes[i], &host, hci);
	}
}

static void check_command(const uint8 *bytes, uint8 status, uint32 reply_length)
{
	uint32 size = bytes[3] + 4U;

	for (uint32 split = 0; split <= size; split++) {
		Hci hci = {.address = {1, 2, 3, 4, 5, 6}};
		H4 wire = {0};

		hci_reset(&hci);
		feed(&wire, &hci, bytes, split);
		if (split < size) {
			TEST_CHECK(!wire.count);
		}
		feed(&wire, &hci, bytes + split, size - split);
		TEST_CHECK(!wire.used && wire.count == reply_length + 7U);
		TEST_CHECK(wire.output[0] == 4U && wire.output[1] == 14U && wire.output[2] == reply_length + 4U);
		TEST_CHECK(wire.output[3] == 1U && wire.output[4] == bytes[1] && wire.output[5] == bytes[2]);
		TEST_CHECK(wire.output[6] == status);
		if (bytes[1] == 9U) {
			TEST_CHECK(!memcmp(wire.output + 7, hci.address, 6));
		}
	}
}

int main(void)
{
	const uint8 reset[] = {1, 3, 12, 0};
	const uint8 version[] = {1, 1, 16, 0};
	const uint8 address[] = {1, 9, 16, 0};
	const uint8 name[] = {1, 20, 12, 0};
	const uint8 invalid[] = {1, 3, 12, 2, 3, 4};
	const uint8 unknown[] = {1, 0xff, 0xff, 0};
	const uint8 acl[] = {2, 0, 0, 4, 0, 1, 3, 12, 0};
	Hci hci = {0};
	H4 wire = {0};

	check_command(reset, HCI_OK, 0);
	check_command(version, HCI_OK, 8);
	check_command(address, HCI_OK, 6);
	check_command(name, HCI_OK, 248);
	check_command(invalid, HCI_INVALID, 0);
	check_command(unknown, HCI_UNKNOWN, 0);
	feed(&wire, &hci, acl, sizeof(acl));
	TEST_CHECK(!wire.count && !wire.used);
	feed(&wire, &hci, reset, 2);
	memset(&wire, 0, sizeof(wire));
	feed(&wire, &hci, version, sizeof(version));
	TEST_CHECK(wire.count == 15 && wire.output[4] == 1);
	feed(&wire, &hci, reset, sizeof(reset));
	TEST_CHECK(wire.count == 22 && wire.output[19] == 3);
	return 0;
}
