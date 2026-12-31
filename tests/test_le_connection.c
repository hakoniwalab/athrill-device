/* Two controllers of Bluetooth LE with the test as the air, the clock and both hosts. A clock is 1 us.
 * SPDX-License-Identifier: MIT
 */
#include "hci.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

enum { CENTRAL, PERIPHERAL, SIDES = 2, LATE = 5000, KEPT = 4096, ANY = -1 };

typedef struct {
	uint8 bytes[64];
	uint32 size;
	uint64 start, end;
} Frame;

typedef struct {
	uint8 type;
	uint8 bytes[64];
	uint32 size;
	uint64 at;
} Packet;

typedef struct {
	Hci hci;
	uint64 air_end;
	Frame sent[KEPT];
	uint32 sent_count, given;	/* given: to the other side */
	Packet host[KEPT];
	uint32 host_count, read;
	uint32 room;			/* for data packets */
	std_bool deaf;
} Side;

static Side side[SIDES];
static uint64 clock_now;
static const uint8 feature_requests[SIDES] = {0x08, 0x0e};

static uint64 now(void *context)
{
	(void)context;
	return clock_now;
}

static uint64 send(void *context, const uint8 *bytes, uint32 size, uint32 usec)
{
	Side *s = context;
	Frame *frame = &s->sent[s->sent_count++];

	TEST_CHECK(s->sent_count < KEPT && size <= sizeof(frame->bytes));
	memcpy(frame->bytes, bytes, size);
	frame->size = size;
	frame->start = s->air_end > clock_now ? s->air_end : clock_now;
	s->air_end = frame->end = frame->start + usec;
	return frame->end;
}

static std_bool to_host(void *context, uint8 type, const uint8 *bytes, uint32 size, std_bool may_be_lost)
{
	Side *s = context;
	Packet *packet = &s->host[s->host_count];

	TEST_CHECK(size <= sizeof(packet->bytes) && s->host_count + 1U < KEPT && may_be_lost == (type == 2U));
	if (type == 2U) {
		if (!s->room) {
			return FALSE;
		}
		s->room--;
	}
	packet->type = type;
	memcpy(packet->bytes, bytes, size);
	packet->size = size;
	packet->at = clock_now;
	s->host_count++;
	return TRUE;
}

static void wake(void *context)
{
	(void)context;
}

static const LePortOps ops = {now, send, to_host, wake};

static uint8 command(int n, uint16 opcode, const uint8 *data, uint8 length)
{
	HciReply reply;

	hci_command(&side[n].hci, opcode, data, length, &reply);
	return reply.status;
}

/* Everything up to the clock end. A frame arrives late after its end. */
static void run(uint64 end)
{
	for (; clock_now < end; clock_now++) {
		for (int n = 0; n < SIDES; n++) {
			Side *from = &side[!n];

			while (from->given < from->sent_count && from->sent[from->given].end + LATE <= clock_now) {
				const Frame *frame = &from->sent[from->given++];
				uint8 *exact = malloc(frame->size);

				TEST_CHECK(exact != NULL);
				memcpy(exact, frame->bytes, frame->size);
				if (!side[n].deaf) {
					le_link_receive(&side[n].hci.le, frame->start, exact, frame->size);
				}
				free(exact);
			}
			(void)le_link_tick(&side[n].hci.le, clock_now);
		}
	}
}

/* The next packet for the host has to be this one. */
static const Packet *expect(int n, uint8 type, const uint8 *bytes, uint32 size)
{
	const Packet *packet = &side[n].host[side[n].read++];

	TEST_CHECK(side[n].read <= side[n].host_count);
	if (packet->type != type || packet->size != size || memcmp(packet->bytes, bytes, size)) {
		fprintf(stderr, "side %d, packet %u: type %u, %u bytes:", n, side[n].read, packet->type, packet->size);
		for (uint32 i = 0; i < packet->size; i++) {
			fprintf(stderr, " %02x", packet->bytes[i]);
		}
		fprintf(stderr, "\n");
	}
	TEST_CHECK(packet->type == type && packet->size == size && !memcmp(packet->bytes, bytes, size));
	return packet;
}

#define EXPECT(n, type, ...) expect(n, type, (const uint8[]){__VA_ARGS__}, sizeof((const uint8[]){__VA_ARGS__}))

static void nothing_more(void)
{
	TEST_CHECK(side[0].read == side[0].host_count && side[1].read == side[1].host_count);
}

static void start(void)
{
	memset(side, 0, sizeof(side));
	clock_now = 1000U;
	for (uint8 n = 0; n < SIDES; n++) {
		side[n].hci.le.port.ops = &ops;
		side[n].hci.le.port.context = &side[n];
		side[n].hci.le.port.rate.hz = 1000000U;
		memcpy(side[n].hci.address, (uint8[]){(uint8)(1U + n), 2, 3, 4, 5, 6}, 6);
		side[n].room = KEPT;
		hci_reset(&side[n].hci);
	}
}

static void advertise(void)
{
	const uint8 parameters[15] = {32, 0, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0};

	TEST_CHECK(command(PERIPHERAL, 0x2006, parameters, 15) == HCI_OK);
	TEST_CHECK(command(PERIPHERAL, 0x200a, (uint8[]){1}, 1) == HCI_OK);
}

/* interval 10 ms, timeout 200 ms */
static const uint8 create[25] = {16, 0, 16, 0, 0, 0, 2, 2, 3, 4, 5, 6, 0, 8, 0, 16, 0, 0, 0, 20, 0, 0, 0, 0, 0};

static void connect(void)
{
	start();
	advertise();
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_OK);
	run(100000U);
	EXPECT(CENTRAL, 4, 0x3e, 19, 1, 0, 0x40, 0, 0, 0, 2, 2, 3, 4, 5, 6, 8, 0, 0, 0, 20, 0, 0);
	EXPECT(PERIPHERAL, 4, 0x3e, 19, 1, 0, 0x40, 0, 1, 0, 1, 2, 3, 4, 5, 6, 8, 0, 0, 0, 20, 0, 0);
	nothing_more();
	TEST_CHECK(!side[1].hci.le.advertiser.enabled);
}

static void finish(uint8 central, uint8 peripheral)
{
	EXPECT(CENTRAL, 4, 5, 4, 0, 0x40, 0, central);
	EXPECT(PERIPHERAL, 4, 5, 4, 0, 0x40, 0, peripheral);
	nothing_more();
	TEST_CHECK(!side[0].hci.le.connection.open && !side[1].hci.le.connection.open);
	TEST_CHECK(command(CENTRAL, 0x0406, (uint8[]){0x40, 0, 0x13}, 3) == HCI_NO_CONNECTION);
}

/* Both sides send at the same clocks, one interval after the other, from 1.25 ms and the offset after the request on. */
static void test_anchors(void)
{
	const Frame *request = NULL;
	uint32 of[SIDES] = {0};
	uint64 first;

	connect();
	run(1000000U);
	for (uint32 i = 0; i < side[0].sent_count && !request; i++) {
		request = side[0].sent[i].bytes[1] == LE_FRAME_CONNECT ? &side[0].sent[i] : NULL;
	}
	TEST_CHECK(request != NULL && request->size == 29U && request->end - request->start == 352U);
	first = request->end + 1250U + 4U * 1250U;
	for (int n = 0; n < SIDES; n++) {
		for (uint32 i = 0; i < side[n].sent_count; i++) {
			const Frame *frame = &side[n].sent[i];

			if (frame->bytes[1] == LE_FRAME_CONNECTION) {
				TEST_CHECK(frame->start == first + 10000U * of[n] && frame->bytes[7] == (uint8)of[n]);
				TEST_CHECK(frame->bytes[6] == n && !memcmp(frame->bytes + 2, request->bytes + 17, 4));
				TEST_CHECK(frame->size == 13U && frame->end - frame->start == 80U);
				of[n]++;
			}
		}
	}
	TEST_CHECK(of[0] > 90U && of[0] == of[1]);
	nothing_more();
}

static void send_data(int n, uint32 number, uint8 length)
{
	uint8 acl[31] = {0x40, (uint8)(number % 3U ? 0x10U : 0U), length, 0};

	for (uint32 i = 0; i < length; i++) {
		acl[4 + i] = (uint8)(number + i);
	}
	TEST_CHECK(le_connection_send(&side[n].hci.le.connection, acl, 4U + length));
}

/* 200 packets each way, as many at once as the host may have here, and with frames that are lost on the air */
static void test_data(uint32 loss)
{
	uint32 random = 1U;
	uint32 sent[SIDES] = {0}, received[SIDES] = {0}, credits[SIDES] = {LE_ACL_PACKETS, LE_ACL_PACKETS};

	connect();
	while (received[0] < 200U || received[1] < 200U || credits[0] != LE_ACL_PACKETS || credits[1] != LE_ACL_PACKETS) {
		TEST_CHECK(clock_now < 30000000U);
		for (int n = 0; n < SIDES; n++) {
			for (; credits[n] && sent[n] < 200U; credits[n]--, sent[n]++) {
				send_data(n, sent[n], (uint8)(1U + sent[n] % 27U));
			}
			random = random * 1103515245U + 12345U;
			side[n].deaf = loss && (random >> 16U) % loss == 0U;
			side[n].room = loss && (random >> 20U) % 5U == 0U ? 0U : 1U;
		}
		run(clock_now + 10000U);
		for (int n = 0; n < SIDES; n++) {
			for (; side[n].read < side[n].host_count; side[n].read++) {
				const Packet *p = &side[n].host[side[n].read];

				if (p->type == 4U) {
					TEST_CHECK(p->bytes[0] == 0x13 && p->bytes[1] == 5 && p->bytes[2] == 1 && p->bytes[3] == 0x40);
					credits[n] += p->bytes[5];
					continue;
				}
				const uint32 number = received[n]++;
				TEST_CHECK(p->bytes[0] == 0x40 && p->bytes[1] == (number % 3U ? 0x10 : 0x20) && !p->bytes[3]);
				TEST_CHECK(p->bytes[2] == 1U + number % 27U && p->size == 4U + p->bytes[2]);
				for (uint32 i = 0; i < p->bytes[2]; i++) {
					TEST_CHECK(p->bytes[4 + i] == (uint8)(number + i));
				}
			}
		}
	}
	TEST_CHECK(received[0] == 200U && received[1] == 200U);
	/* without a loss about one packet in each event */
	TEST_CHECK(loss || clock_now < 3000000U);
	TEST_CHECK(!side[0].hci.le.bad_frames && !side[1].hci.le.bad_frames);
}

static void test_refused_data(void)
{
	uint8 acl[33] = {0x40, 0, 27};
	LeConnection *connection = &side[0].hci.le.connection;

	connect();
	for (uint32 size = 0; size <= 32U; size++) {
		TEST_CHECK(le_connection_send(connection, acl, size) == (size == 31U));
	}
	acl[2] = 28;
	TEST_CHECK(!le_connection_send(connection, acl, 32));
	acl[2] = 0;
	TEST_CHECK(!le_connection_send(connection, acl, 4));
	acl[2] = 27;
	acl[0] = 0x41;
	TEST_CHECK(!le_connection_send(connection, acl, 31));
	acl[0] = 0x40;
	acl[1] = 0x20;
	TEST_CHECK(!le_connection_send(connection, acl, 31));
	acl[1] = 0;
	for (uint32 i = 1; i < LE_ACL_PACKETS; i++) {
		TEST_CHECK(le_connection_send(connection, acl, 31));
	}
	TEST_CHECK(!le_connection_send(connection, acl, 31));
}

/* What was not on the air yet when the host ends the connection is given up. */
static void test_end_with_data(void)
{
	connect();
	for (uint32 i = 0; i < 5U; i++) {
		send_data(CENTRAL, i, 27);
	}
	TEST_CHECK(command(CENTRAL, 0x0406, (uint8[]){0x40, 0, 0x13}, 3) == HCI_OK);
	run(clock_now + 60000U);
	finish(0x16, 0x13);
}

static void test_timing(void)
{
	static const struct {
		LeTiming timing;
		std_bool valid;
	} cases[] = {{{6, 0, 10}, TRUE}, {{5, 0, 10}, FALSE}, {{3200, 0, 3200}, TRUE}, {{3201, 0, 3200}, FALSE}, {{6, 499, 3200}, TRUE},
		{{6, 500, 3200}, FALSE}, {{6, 0, 9}, FALSE}, {{6, 0, 3201}, FALSE}, {{40, 0, 10}, FALSE}, {{39, 0, 10}, TRUE},
		{{24, 3, 20}, FALSE}, {{24, 2, 20}, TRUE}};

	for (uint32 i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		TEST_CHECK(le_timing_is_valid(&cases[i].timing) == cases[i].valid);
	}
}

static void test_end(int n, uint8 reason)
{
	connect();
	TEST_CHECK(command(n, 0x0406, (uint8[]){0x40, 0, 0x16}, 3) == HCI_INVALID);
	TEST_CHECK(command(n, 0x0406, (uint8[]){0x41, 0, reason}, 3) == HCI_NO_CONNECTION);
	TEST_CHECK(command(n, 0x0406, (uint8[]){0x40, 0, reason}, 3) == HCI_OK);
	TEST_CHECK(command(n, 0x0406, (uint8[]){0x40, 0, reason}, 3) == HCI_DISALLOWED);
	run(clock_now + 60000U);
	finish(n ? reason : 0x16, n ? 0x16 : reason);
}

/* The other side is gone. */
static void test_timeout(void)
{
	uint64 since, heard_at;

	connect();
	since = clock_now;
	heard_at = side[0].hci.le.connection.heard_at;
	side[0].deaf = side[1].deaf = TRUE;
	run(since + 150000U);
	nothing_more();
	run(since + 230000U);
	TEST_CHECK(side[0].host[side[0].read].at == heard_at + 200000U);
	finish(0x08, 0x08);
	connect();
	side[0].deaf = side[1].deaf = TRUE;
	TEST_CHECK(command(CENTRAL, 0x0406, (uint8[]){0x40, 0, 0x13}, 3) == HCI_OK);
	run(clock_now + 230000U);
	finish(0x16, 0x08);
	/* It was never there: six events */
	start();
	advertise();
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_OK);
	side[1].deaf = TRUE;
	run(130000U);
	EXPECT(CENTRAL, 4, 0x3e, 19, 1, 0, 0x40, 0, 0, 0, 2, 2, 3, 4, 5, 6, 8, 0, 0, 0, 20, 0, 0);
	since = side[0].host[0].at;
	TEST_CHECK(EXPECT(CENTRAL, 4, 5, 4, 0, 0x40, 0, 0x3e)->at == since + 352U + 5U * 1250U + 60000U);
	nothing_more();
	TEST_CHECK(side[1].hci.le.advertiser.enabled);
}

static void test_control(void)
{
	connect();
	TEST_CHECK(command(CENTRAL, 0x2016, (uint8[]){0x40, 0}, 2) == HCI_OK);
	TEST_CHECK(command(CENTRAL, 0x041d, (uint8[]){0x40, 0}, 2) == HCI_OK);
	run(clock_now + 80000U);
	EXPECT(CENTRAL, 4, 0x3e, 12, 4, 0, 0x40, 0, 8, 0, 0, 0, 0, 0, 0, 0);
	EXPECT(CENTRAL, 4, 0x0c, 8, 0, 0x40, 0, 6, 15, 0, 9, 0x22);
	nothing_more();
	/* one packet each for the features and the version, in both directions */
	TEST_CHECK(side[0].hci.le.connection.end == 2U && side[1].hci.le.connection.end == 2U);
	TEST_CHECK(command(CENTRAL, 0x041d, (uint8[]){0x40, 0}, 1) == HCI_INVALID);
	/* The version is known already. The peripheral still has to ask for the features. */
	TEST_CHECK(command(PERIPHERAL, 0x041d, (uint8[]){0x40, 0}, 2) == HCI_OK);
	TEST_CHECK(command(PERIPHERAL, 0x2016, (uint8[]){0x40, 0}, 2) == HCI_OK);
	run(clock_now + 1U);
	EXPECT(PERIPHERAL, 4, 0x0c, 8, 0, 0x40, 0, 6, 15, 0, 9, 0x22);
	nothing_more();
	run(clock_now + 30000U);
	EXPECT(PERIPHERAL, 4, 0x3e, 12, 4, 0, 0x40, 0, 8, 0, 0, 0, 0, 0, 0, 0);
	nothing_more();
}

static void test_feature_exchange(void)
{
	uint32 first[SIDES];

	connect();
	for (int n = 0; n < SIDES; n++) {
		first[n] = side[n].sent_count;
		TEST_CHECK(command(n, 0x2016, (uint8[]){0x40, 0}, 2) == HCI_OK);
	}
	run(clock_now + 30000U);
	for (int n = 0; n < SIDES; n++) {
		const Frame *request = &side[n].sent[first[n]];
		const Frame *answer = request + 1;

		TEST_CHECK(request->size == 22U && request->bytes[11] == 3U && request->bytes[12] == 9U);
		TEST_CHECK(!memcmp(request->bytes + 13, (uint8[9]){feature_requests[n], 8}, 9));
		TEST_CHECK(answer->size == 22U && answer->bytes[11] == 3U && answer->bytes[12] == 9U);
		TEST_CHECK(!memcmp(answer->bytes + 13, (uint8[9]){9, 8}, 9));
		EXPECT(n, 4, 0x3e, 12, 4, 0, 0x40, 0, 8, 0, 0, 0, 0, 0, 0, 0);
	}
	nothing_more();
}

/* interval 30 ms, timeout 400 ms */
static void test_update(void)
{
	const uint8 update[14] = {0x40, 0, 24, 0, 40, 0, 0, 0, 40, 0};
	uint64 at, before = 0, last = 0;

	connect();
	TEST_CHECK(command(PERIPHERAL, 0x2013, update, 14) == HCI_DISALLOWED);
	TEST_CHECK(command(CENTRAL, 0x2013, (uint8[14]){0x40, 0, 24, 0, 23, 0, 0, 0, 40, 0}, 14) == HCI_INVALID);
	TEST_CHECK(command(CENTRAL, 0x2013, update, 14) == HCI_OK && command(CENTRAL, 0x2013, update, 14) == HCI_DISALLOWED);
	run(clock_now + 600000U);
	at = EXPECT(CENTRAL, 4, 0x3e, 10, 3, 0, 0x40, 0, 24, 0, 0, 0, 40, 0)->at;
	TEST_CHECK(EXPECT(PERIPHERAL, 4, 0x3e, 10, 3, 0, 0x40, 0, 24, 0, 0, 0, 40, 0)->at == at);
	nothing_more();
	for (uint32 i = 0; i < side[0].sent_count; i++) {
		const Frame *a = &side[0].sent[side[0].sent_count - 1U - i], *b = &side[1].sent[side[1].sent_count - 1U - i];

		if (a->bytes[1] != LE_FRAME_CONNECTION) {
			break;
		}
		TEST_CHECK(a->start == b->start);
		TEST_CHECK(!last || last - a->start == (a->start >= at ? 30000U : 10000U));
		before += a->start < at;
		last = a->start;
	}
	TEST_CHECK(before > 15U);
	side[0].deaf = side[1].deaf = TRUE;
	run(clock_now + 300000U);
	nothing_more();
	run(clock_now + 200000U);
	finish(0x08, 0x08);
}

static void test_cancel(void)
{
	start();
	TEST_CHECK(command(CENTRAL, 0x200e, NULL, 0) == HCI_DISALLOWED);
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_OK && command(CENTRAL, 0x200d, create, 25) == HCI_DISALLOWED);
	run(50000U);
	nothing_more();
	TEST_CHECK(command(CENTRAL, 0x2005, (uint8[]){1, 2, 3, 4, 5, 0xc6}, 6) == HCI_DISALLOWED);
	TEST_CHECK(command(CENTRAL, 0x200e, NULL, 0) == HCI_OK);
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_DISALLOWED);
	run(50001U);
	EXPECT(CENTRAL, 4, 0x3e, 19, 1, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
	advertise();
	run(200000U);
	nothing_more();
}

/* The initiator listens in its window only, and connects only to who can be connected to. */
static void test_initiator(void)
{
	uint8 parameters[25];
	uint8 frame[13] = {1, 1, 37, 3, 0, 2, 2, 3, 4, 5, 6};

	memcpy(parameters, create, 25);
	parameters[0] = 160;	/* 100 ms, and 10 ms of them */
	start();
	TEST_CHECK(command(CENTRAL, 0x200d, parameters, 25) == HCI_OK);
	le_link_receive(&side[0].hci.le, clock_now + 5000U, frame, 13);
	frame[3] = 0;
	le_link_receive(&side[0].hci.le, clock_now + 10000U, frame, 13);
	frame[2] = 38;
	le_link_receive(&side[0].hci.le, clock_now + 5000U, frame, 13);
	frame[2] = 37;
	frame[5] = 3;
	le_link_receive(&side[0].hci.le, clock_now + 5000U, frame, 13);
	TEST_CHECK(!side[0].hci.le.connection.open && !side[0].hci.le.bad_frames);
	frame[5] = 2;
	le_link_receive(&side[0].hci.le, clock_now + 9999U, frame, 13);
	TEST_CHECK(side[0].hci.le.connection.open);
}

/* The next connection of the same two has another access address, and the chip wakes for the connection. */
static void test_again(void)
{
	uint32 access;

	connect();
	TEST_CHECK(le_link_tick(&side[0].hci.le, clock_now) == side[0].hci.le.connection.anchor);
	access = side[0].hci.le.connection.access;
	TEST_CHECK(command(CENTRAL, 0x0406, (uint8[]){0x40, 0, 0x13}, 3) == HCI_OK);
	run(clock_now + 60000U);
	finish(0x16, 0x13);
	advertise();
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_OK);
	run(clock_now + 100000U);
	TEST_CHECK(side[1].hci.le.connection.open && side[0].hci.le.connection.access == side[1].hci.le.connection.access);
	TEST_CHECK(side[0].hci.le.connection.access != access);
}

static void test_limits(void)
{
	static const uint8 bad[][2] = {{0, 3}, {2, 3}, {2, 17}, {4, 1}, {5, 2}, {12, 1}, {12, 2}, {13, 5}, {13, 17}, {16, 13},
		{18, 2}, {19, 1}, {19, 9}, {20, 13}};
	uint8 parameters[25];

	start();
	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		memcpy(parameters, create, 25);
		parameters[bad[i][0]] = bad[i][1];
		TEST_CHECK(command(CENTRAL, 0x200d, parameters, 25) == HCI_INVALID);
	}
	advertise();
	TEST_CHECK(command(PERIPHERAL, 0x200d, create, 25) == HCI_DISALLOWED);
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_OK);
	TEST_CHECK(command(CENTRAL, 0x200a, (uint8[]){1}, 1) == HCI_DISALLOWED);
	run(100000U);
	TEST_CHECK(side[0].hci.le.connection.open && command(PERIPHERAL, 0x200a, (uint8[]){1}, 1) == HCI_DISALLOWED);
	TEST_CHECK(command(CENTRAL, 0x200d, create, 25) == HCI_DISALLOWED);
	/* An advertiser nobody can connect to is allowed. */
	TEST_CHECK(command(PERIPHERAL, 0x2006, (uint8[15]){32, 0, 32, 0, 3, [13] = 7}, 15) == HCI_OK);
	TEST_CHECK(command(PERIPHERAL, 0x200a, (uint8[]){1}, 1) == HCI_OK);
}

/* A frame made by the test for one side, in the name of the other */
static void inject(int n, uint8 kind, const uint8 *bytes, uint8 length)
{
	LeConnection *connection = &side[n].hci.le.connection;
	uint8 frame[13 + 255] = {1, 3, (uint8)connection->access, (uint8)(connection->access >> 8),
		(uint8)(connection->access >> 16), (uint8)(connection->access >> 24), (uint8)!n, 0, 0, connection->first,
		connection->expected, kind, length};

	memcpy(frame + 13, bytes, length);
	le_link_receive(&side[n].hci.le, clock_now, frame, 13U + length);
}

static const LePacket *last_packet(int n)
{
	return &side[n].hci.le.connection.queue[(uint8)(side[n].hci.le.connection.end - 1U) % LE_QUEUE];
}

static void test_feature_peer(void)
{
	for (int n = 0; n < SIDES; n++) {
		connect();
		inject(n, 3, (uint8[9]){feature_requests[!n], 0xff, 0xff}, 9);
		TEST_CHECK(last_packet(n)->length == 9 && !memcmp(last_packet(n)->bytes, (uint8[9]){9, 8}, 9));
		inject(n, 3, (uint8[9]){feature_requests[!n], 0xf7, 0xff}, 9);
		TEST_CHECK(last_packet(n)->length == 9 && !memcmp(last_packet(n)->bytes, (uint8[9]){9}, 9));
		for (int reject = 0; reject < 2; reject++) {
			connect();
			TEST_CHECK(command(n, 0x2016, (uint8[]){0x40, 0}, 2) == HCI_OK);
			run(clock_now + 10000U);
			inject(n, 3, (uint8[]){7, feature_requests[!n]}, 2);
			inject(n, 3, (uint8[]){0x11, feature_requests[!n], 0x1a}, 3);
			nothing_more();
			if (reject) {
				inject(n, 3, (uint8[]){0x11, feature_requests[n], 0x1a}, 3);
			}
			else {
				inject(n, 3, (uint8[]){7, feature_requests[n]}, 2);
			}
			EXPECT(n, 4, 0x3e, 12, 4, 0x1a, 0x40, 0, 0, 0, 0, 0, 0, 0, 0, 0);
			nothing_more();
		}
	}
}

static void test_other_control(void)
{
	const uint8 unknown[][13] = {{1, 0x55}, {23, 3}, {9, 0x14}, {1, 2}, {3, 2, 0x13}, {5, 12}, {8, 8}, {1, 0x12}, {9, 0x0e}};
	const uint8 silent[][13] = {{2, 7, 0x55}, {1, 7}, {2, 0x0d, 1}, {3, 0x11, 1, 1}, {1, 0x11}};
	uint8 update[12] = {0, 1, 0, 0, 24, 0, 0, 0, 40, 0};

	connect();
	for (uint32 i = 0; i < sizeof(unknown) / sizeof(unknown[0]); i++) {
		uint8 bytes[27] = {0};
		const uint8 end = side[1].hci.le.connection.end;

		memcpy(bytes, unknown[i] + 1, 12);
		inject(PERIPHERAL, 3, bytes, unknown[i][0]);
		TEST_CHECK((uint8)(end + 1U) == side[1].hci.le.connection.end);
		TEST_CHECK(last_packet(1)->kind == 3 && last_packet(1)->length == 2 && last_packet(1)->bytes[0] == 7 &&
			last_packet(1)->bytes[1] == unknown[i][1]);
	}
	connect();
	for (uint32 i = 0; i < sizeof(silent) / sizeof(silent[0]); i++) {
		inject(PERIPHERAL, 3, silent[i] + 1, silent[i][0]);
		TEST_CHECK(side[1].hci.le.connection.end == side[1].hci.le.connection.first);
	}
	/* only the peripheral takes an update */
	inject(CENTRAL, 3, update, 12);
	TEST_CHECK(last_packet(0)->bytes[0] == 7 && !side[0].hci.le.connection.changing);
	inject(CENTRAL, 3, (uint8[9]){8}, 9);
	TEST_CHECK(last_packet(0)->bytes[0] == 7 && last_packet(0)->bytes[1] == 8);
	update[4] = 5;
	inject(PERIPHERAL, 3, update, 12);
	TEST_CHECK(last_packet(1)->bytes[0] == 7 && !side[1].hci.le.connection.changing);
	update[4] = 24;
	le_put16(update + 10, (uint16)(side[1].hci.le.connection.event - 5U));
	inject(PERIPHERAL, 3, update, 12);
	run(clock_now + 20000U);
	EXPECT(PERIPHERAL, 4, 5, 4, 0, 0x40, 0, 0x28);
	/* more requests than there is room for: the peer has to send them again */
	connect();
	for (uint32 i = 0; i < 40U; i++) {
		inject(PERIPHERAL, 3, (uint8[]){0x55}, 1);
	}
	TEST_CHECK((uint8)(side[1].hci.le.connection.end - side[1].hci.le.connection.first) == LE_QUEUE);
	TEST_CHECK(side[1].hci.le.connection.expected == LE_QUEUE);
}

static void test_bad_frames(void)
{
	static const uint8 change[][2] = {{6, 2}, {9, 200}, {11, 0}, {11, 4}, {12, 0}, {12, 2}, {12, 28}};
	uint8 good[14];
	uint32 bad = 0;
	uint8 request[29] = {1, 2, 37, 0, 1, 2, 3, 4, 5, 6, 0, 2, 2, 3, 4, 5, 6, 9, 9, 9, 9, 4, 0, 8, 0, 0, 0, 20, 0};

	connect();
	const LeConnection *connection = &side[1].hci.le.connection;
	memcpy(good, (uint8[14]){1, 3, [6] = 0, [9] = connection->first, connection->expected, 2, 1, 0x77}, 14);
	le_put16(good + 2, (uint16)connection->access);
	le_put16(good + 4, (uint16)(connection->access >> 16));
	for (uint32 size = 1; size < 14U; size++) {
		uint8 *exact = malloc(size);

		TEST_CHECK(exact != NULL);
		memcpy(exact, good, size);
		le_link_receive(&side[1].hci.le, clock_now, exact, size);
		free(exact);
		bad++;
	}
	for (uint32 i = 0; i < sizeof(change) / sizeof(change[0]); i++) {
		uint8 frame[41] = {0};

		memcpy(frame, good, 14);
		frame[change[i][0]] = change[i][1];
		le_link_receive(&side[1].hci.le, clock_now, frame, change[i][1] == 28 ? 41U : 14U);
		bad++;
	}
	TEST_CHECK(side[1].hci.le.bad_frames == bad);
	/* of another connection, and its own */
	good[2] ^= 1U;
	le_link_receive(&side[1].hci.le, clock_now, good, 14);
	good[2] ^= 1U;
	good[6] = 1U;
	le_link_receive(&side[1].hci.le, clock_now, good, 14);
	good[6] = 0U;
	good[10]++;
	le_link_receive(&side[1].hci.le, clock_now, good, 14);
	nothing_more();
	good[10]--;
	le_link_receive(&side[1].hci.le, clock_now, good, 14);
	EXPECT(PERIPHERAL, 2, 0x40, 0x20, 1, 0, 0x77);
	TEST_CHECK(side[1].hci.le.bad_frames == bad);
	/* requests: nobody can connect to it yet */
	start();
	le_link_receive(&side[1].hci.le, clock_now, request, 29);
	TEST_CHECK(command(PERIPHERAL, 0x2006, (uint8[15]){32, 0, 32, 0, 3, [13] = 7}, 15) == HCI_OK);
	TEST_CHECK(command(PERIPHERAL, 0x200a, (uint8[]){1}, 1) == HCI_OK);
	le_link_receive(&side[1].hci.le, clock_now, request, 29);
	TEST_CHECK(command(PERIPHERAL, 0x200a, (uint8[]){0}, 1) == HCI_OK);
	TEST_CHECK(!side[1].hci.le.connection.open && !side[1].hci.le.bad_frames);
	advertise();
	for (uint32 i = 0; i < 6U; i++) {
		static const uint8 wrong[6][2] = {{3, 2}, {10, 2}, {21, 9}, {23, 5}, {27, 9}, {27, 1}};
		uint8 frame[29];

		memcpy(frame, request, 29);
		frame[wrong[i][0]] = wrong[i][1];
		le_link_receive(&side[1].hci.le, clock_now, frame, 29);
	}
	le_link_receive(&side[1].hci.le, clock_now, request, 28);
	TEST_CHECK(side[1].hci.le.bad_frames == 7U);
	request[11]++;	/* for another advertiser */
	le_link_receive(&side[1].hci.le, clock_now, request, 29);
	request[11]--;
	request[10] = 1;
	le_link_receive(&side[1].hci.le, clock_now, request, 29);
	TEST_CHECK(!side[1].hci.le.connection.open && side[1].hci.le.bad_frames == 7U);
	request[10] = 0;
	le_link_receive(&side[1].hci.le, clock_now, request, 29);
	TEST_CHECK(side[1].hci.le.connection.open);
}

/* The number of the event has 16 bits. The anchors go on in the same steps. */
static void test_many_events(void)
{
	uint64 anchor = 0;

	connect();
	for (int n = 0; n < SIDES; n++) {
		LeConnection *connection = &side[n].hci.le.connection;

		connection->event = 0xffd0U;
		connection->base_event = (uint16)(0xffd0U - 0x7ff0U);
		connection->base = connection->anchor - 0x7ff0U * 10000ULL;
		anchor = connection->anchor;
	}
	run(anchor + 1000001U);
	for (int n = 0; n < SIDES; n++) {
		TEST_CHECK(side[n].hci.le.connection.open && side[n].hci.le.connection.anchor == anchor + 1010000U);
		TEST_CHECK(side[n].hci.le.connection.base_event == 0xffe0U);
	}
	nothing_more();
}

int main(void)
{
	static const uint8 reasons[] = {0x05, 0x13, 0x14, 0x15, 0x1a, 0x29, 0x3b};

	test_anchors();
	test_data(0);
	test_data(7);
	test_refused_data();
	for (uint32 i = 0; i < sizeof(reasons); i++) {
		test_end(CENTRAL, reasons[i]);
		test_end(PERIPHERAL, reasons[i]);
	}
	test_end_with_data();
	test_timing();
	test_initiator();
	test_again();
	test_timeout();
	test_control();
	test_feature_exchange();
	test_feature_peer();
	test_update();
	test_cancel();
	test_limits();
	test_other_control();
	test_bad_frames();
	test_many_events();
	return 0;
}
