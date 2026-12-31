/* SPDX-License-Identifier: MIT */
#include "hci.h"
#include "test_check.h"

#include <string.h>

static Hci hci = {.address = {5, 4, 3, 2, 1, 2}};
static HciReply reply;

static void command(uint16 opcode, const uint8 *data, uint8 length, uint8 response)
{
	hci_command(&hci, opcode, data, length, &reply);
	TEST_CHECK(reply.status == HCI_OK && reply.length == response);
}

static void initialize(uint8 mask)
{
	uint8 events[8] = {mask};
	uint8 name[248] = "Test controller";

	command(0x0c03, NULL, 0, 0);
	TEST_CHECK(hci.event_mask[0] == 0xff && hci.le.event_mask[0] == 0x1f);
	command(0x1003, NULL, 0, 8);
	TEST_CHECK(reply.data[4] == 0x60 && reply.data[7] == 0);
	command(0x1001, NULL, 0, 8);
	TEST_CHECK(reply.data[4] == 15);
	command(0x1002, NULL, 0, 64);
	TEST_CHECK(reply.data[14] == 0xb8 && reply.data[15] == 2);
	TEST_CHECK(reply.data[25] == 0xf7 && reply.data[26] == 0x7f && reply.data[27] == 0xa4);
	command(0x1009, NULL, 0, 6);
	TEST_CHECK(!memcmp(reply.data, (uint8[]){5, 4, 3, 2, 1, 2}, 6));
	command(0x1005, NULL, 0, 7);
	TEST_CHECK(reply.data[0] == 251 && reply.data[3] == 1);
	command(0x0c23, NULL, 0, 3);
	command(0x0c25, NULL, 0, 2);
	command(0x0c38, NULL, 0, 1);
	TEST_CHECK(reply.data[0] == 1);
	command(0x0c39, NULL, 0, 4);
	TEST_CHECK(!memcmp(reply.data, (uint8[]){1, 0x33, 0x8b, 0x9e}, 4));
	command(0x0c05, (uint8[]){0}, 1, 0);
	command(0x0c16, (uint8[]){0, 0x7d}, 2, 0);
	command(0x0c15, NULL, 0, 2);
	TEST_CHECK(reply.data[1] == 0x7d);
	command(0x0c18, (uint8[]){0, 0x20}, 2, 0);
	command(0x0c1b, NULL, 0, 4);
	command(0x0c46, NULL, 0, 1);
	command(0x0c01, events, 8, 0);
	command(0x2001, events, 8, 0);
	TEST_CHECK(hci.event_mask[0] == mask && hci.le.event_mask[0] == mask);
	command(0x2002, NULL, 0, 3);
	TEST_CHECK(reply.data[0] == 27 && reply.data[2] == 8);
	command(0x2003, NULL, 0, 8);
	TEST_CHECK(!memcmp(reply.data, (uint8[8]){0}, 8));
	command(0x200f, NULL, 0, 1);
	TEST_CHECK(!reply.data[0]);
	command(0x201c, NULL, 0, 8);
	TEST_CHECK(!memcmp(reply.data, (uint8[8]){0xf7, 0x77, 0xff, 0x0f}, 8));
	command(0x0c6d, (uint8[]){1, 0}, 2, 0);
	command(0x0c6c, NULL, 0, 2);
	TEST_CHECK(reply.data[0] == 1 && !reply.data[1]);
	command(0x0c13, name, sizeof(name), 0);
	command(0x0c14, NULL, 0, sizeof(name));
	TEST_CHECK(!memcmp(name, reply.data, sizeof(name)));
	hci_command(&hci, 0x2001, events, 7, &reply);
	TEST_CHECK(reply.status == HCI_INVALID && hci.le.event_mask[0] == mask);
	hci_command(&hci, 0x200d, NULL, 0, &reply);
	TEST_CHECK(reply.status == HCI_INVALID && reply.only_status);
	hci_command(&hci, 0x2019, NULL, 0, &reply);
	TEST_CHECK(reply.status == HCI_UNKNOWN && !reply.only_status);
}

int main(void)
{
	initialize(0xff);
	initialize(0x01);
	return 0;
}
