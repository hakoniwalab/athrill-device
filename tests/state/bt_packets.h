/* H4 packets and frames on the air for both Bluetooth controllers.
 * SPDX-License-Identifier: MIT
 */
/* What the host says. Bytes that are not here are 0. */
#define HCI(name, op, size, b) [name] = {sizeof("\1" op size b) - 1U, "\1" op size b}
#define ACL(name, b) [name] = {sizeof("\2" b) - 1U, "\2" b}
#define TIMING(interval, latency, timeout) interval "\0" interval "\0" latency "\0" timeout "\0"
#define TO_PEER(own) "\20\0\20\0\0\1\1\2\3\4\5\300" own
enum { RESET_, RESET_1, MASK, MASK_NONE, FILTER, FILTER_1, NAME, GET_NAME, ACCEPT, GET_ACCEPT, PAGE, GET_PAGE, SCAN_ON, SCAN_ON_4, GET_SCAN_ON, CLASS, GET_CLASS, ACTIVITY, GET_ACTIVITY,
	IAC, IAC_2, GET_IAC, PAGE_TYPE, PAGE_TYPE_2, GET_PAGE_TYPE, LE_HOST, LE_HOST_2, GET_LE_HOST, VOICE, IAC_COUNT, VERSION, COMMANDS, FEATURES, BUFFERS, ADDRESS, VENDOR_1, VENDOR_2,
	VERSION_1, NOBODY, BAUD_3M, BAUD_SLOW, BAUD_SHORT, LOAD, LOAD_1, WRITE_A, WRITE_B, WRITE_LOW, WRITE_HIGH, WRITE_NONE, WRITE_FIX, LAUNCH, LAUNCH_AT, LAUNCH_AWAY, LAUNCH_SHORT,
	LE_MASK, LE_MASK_NONE, LE_BUFFERS, LE_FEATURES, RAND, RANDOM, PARAMETERS, PARAMETERS_SCAN, PARAMETERS_NON, PARAMETERS_BAD, PARAMETERS_RANDOM, POWER_LEVEL, DATA, DATA_LONG, RESPONSE, ADVERTISE,
	ADVERTISE_NOT, ADVERTISE_2, SCANNING, SCANNING_PASSIVE, SCANNING_BAD, SCAN, SCAN_ONCE, SCAN_NOT, SCAN_2, FIND, FIND_RANDOM, FIND_BAD, FIND_NOT, LIST_SIZE, STATES, UPDATE_, UPDATE_BAD, PEER_FEATURES,
	PEER_VERSION, END, END_BAD, END_OTHER, END_SHORT, SHORT_LE, LE_UNKNOWN, SAY_FIRST, SAY_MORE, SAY_FULL, SAY_LONG, SAY_OTHER, SAY_EMPTY, SCO, EVENT_, ISO, ISO_LONG, BIG, PACKETS_ };
static const struct { uint32 size; const char *b; } packets[PACKETS_] = {
	HCI(RESET_, "\3\14", "\0", ""), HCI(RESET_1, "\3\14", "\1", ""), HCI(MASK, "\1\14", "\10", "\377\377\377\377\377\377\377\77"), HCI(MASK_NONE, "\1\14", "\10", ""),
	HCI(FILTER, "\5\14", "\1", ""), HCI(FILTER_1, "\5\14", "\1", "\1"), HCI(NAME, "\23\14", "\370", "athrill"), HCI(GET_NAME, "\24\14", "\0", ""), HCI(ACCEPT, "\26\14", "\2", "\1\2"),
	HCI(GET_ACCEPT, "\25\14", "\0", ""), HCI(PAGE, "\30\14", "\2", "\3\4"), HCI(GET_PAGE, "\27\14", "\0", ""), HCI(SCAN_ON, "\32\14", "\1", "\3"), HCI(SCAN_ON_4, "\32\14", "\1", "\4"),
	HCI(GET_SCAN_ON, "\31\14", "\0", ""), HCI(CLASS, "\44\14", "\3", "\1\2\3"), HCI(GET_CLASS, "\43\14", "\0", ""), HCI(ACTIVITY, "\34\14", "\4", "\1\2\3\4"),
	HCI(GET_ACTIVITY, "\33\14", "\0", ""), HCI(IAC, "\72\14", "\4", "\1\2\3\4"), HCI(IAC_2, "\72\14", "\4", "\2"), HCI(GET_IAC, "\71\14", "\0", ""), HCI(PAGE_TYPE, "\107\14", "\1", "\1"),
	HCI(PAGE_TYPE_2, "\107\14", "\1", "\2"), HCI(GET_PAGE_TYPE, "\106\14", "\0", ""), HCI(LE_HOST, "\155\14", "\2", "\1\1"), HCI(LE_HOST_2, "\155\14", "\2", "\1\2"),
	HCI(GET_LE_HOST, "\154\14", "\0", ""), HCI(VOICE, "\45\14", "\0", ""), HCI(IAC_COUNT, "\70\14", "\0", ""), HCI(VERSION, "\1\20", "\0", ""), HCI(COMMANDS, "\2\20", "\0", ""),
	HCI(FEATURES, "\3\20", "\0", ""), HCI(BUFFERS, "\5\20", "\0", ""), HCI(ADDRESS, "\11\20", "\0", ""), HCI(VENDOR_1, "\171\374", "\0", ""), HCI(VENDOR_2, "\156\374", "\0", ""),
	HCI(VERSION_1, "\1\20", "\1", "\7"), HCI(NOBODY, "\1\1", "\3", "abc"), HCI(BAUD_3M, "\30\374", "\6", "\0\0\300\306\55"), HCI(BAUD_SLOW, "\30\374", "\6", "\0\0\1"),
	HCI(BAUD_SHORT, "\30\374", "\4", ""), HCI(LOAD, "\56\374", "\0", ""), HCI(LOAD_1, "\56\374", "\1", ""), HCI(WRITE_A, "\114\374", "\10", "\0\1\41\0abcd"),
	HCI(WRITE_B, "\114\374", "\6", "\0\0\41\0ab"), HCI(WRITE_LOW, "\114\374", "\6", "\377\377\37"), HCI(WRITE_HIGH, "\114\374", "\6", "\377\377\43"), HCI(WRITE_NONE, "\114\374", "\4", "\0\0\41"), HCI(WRITE_FIX, "\114\374", "\6", "\0\2\15\0ab"),
	HCI(LAUNCH, "\116\374", "\4", "\377\377\377\377"), HCI(LAUNCH_AT, "\116\374", "\4", "\3\1\41"), HCI(LAUNCH_AWAY, "\116\374", "\4", "\4\1\41"), HCI(LAUNCH_SHORT, "\116\374", "\3", ""),
	HCI(LE_MASK, "\1\40", "\10", "\377"), HCI(LE_MASK_NONE, "\1\40", "\10", ""), HCI(LE_BUFFERS, "\2\40", "\0", ""), HCI(LE_FEATURES, "\3\40", "\0", ""),
	HCI(RAND, "\30\40", "\0", ""), HCI(RANDOM, "\5\40", "\6", "\11\10\7\6\5\304"), HCI(PARAMETERS, "\6\40", "\17", "\40\0\100\0\0\0\0\0\0\0\0\0\0\7"), HCI(PARAMETERS_SCAN, "\6\40", "\17", "\40\0\100\0\2\0\0\0\0\0\0\0\0\5"),
	HCI(PARAMETERS_NON, "\6\40", "\17", "\60\0\60\0\3\0\0\0\0\0\0\0\0\2"), HCI(PARAMETERS_BAD, "\6\40", "\17", "\40\0\100\0\1\0\0\0\0\0\0\0\0\7"),
	HCI(PARAMETERS_RANDOM, "\6\40", "\17", "\40\0\100\0\0\1\0\0\0\0\0\0\0\7"), HCI(POWER_LEVEL, "\7\40", "\0", ""), HCI(DATA, "\10\40", "\40", "\5\2\1\6\1\2"), HCI(DATA_LONG, "\10\40", "\40", "\40"),
	HCI(RESPONSE, "\11\40", "\40", "\37\36\11athrill"), HCI(ADVERTISE, "\12\40", "\1", "\1"), HCI(ADVERTISE_NOT, "\12\40", "\1", "\0"), HCI(ADVERTISE_2, "\12\40", "\1", "\2"),
	HCI(SCANNING, "\13\40", "\7", "\1\20\0\10\0\0"), HCI(SCANNING_PASSIVE, "\13\40", "\7", "\0\0\4\0\4\1"), HCI(SCANNING_BAD, "\13\40", "\7", "\1\20\0\21\0"), HCI(SCAN, "\14\40", "\2", "\1\0"),
	HCI(SCAN_ONCE, "\14\40", "\2", "\1\1"), HCI(SCAN_NOT, "\14\40", "\2", "\0\0"), HCI(SCAN_2, "\14\40", "\2", "\1\2"), HCI(FIND, "\15\40", "\31", TO_PEER("\0") TIMING("\6", "\0", "\12")),
	HCI(FIND_RANDOM, "\15\40", "\31", TO_PEER("\1") TIMING("\20", "\1", "\40")), HCI(FIND_BAD, "\15\40", "\31", TO_PEER("\0") TIMING("\5", "\0", "\12")), HCI(FIND_NOT, "\16\40", "\0", ""),
	HCI(LIST_SIZE, "\17\40", "\0", ""), HCI(STATES, "\34\40", "\0", ""), HCI(UPDATE_, "\23\40", "\16", "\100\0" TIMING("\10", "\1", "\24")), HCI(UPDATE_BAD, "\23\40", "\16", "\100\0" TIMING("\10", "\0", "\3")),
	HCI(PEER_FEATURES, "\26\40", "\2", "\100"), HCI(PEER_VERSION, "\35\4", "\2", "\100"), HCI(END, "\6\4", "\3", "\100\0\23"), HCI(END_BAD, "\6\4", "\3", "\100\0\24\0"), HCI(END_OTHER, "\6\4", "\3", "\101\0\23"),
	HCI(END_SHORT, "\6\4", "\2", "\100"), HCI(SHORT_LE, "\12\40", "\0", ""), HCI(LE_UNKNOWN, "\31\40", "\0", ""), ACL(SAY_FIRST, "\100\0\3\0abc"), ACL(SAY_MORE, "\100\20\5\0defgh"),
	ACL(SAY_FULL, "\100\0\33\0twenty-seven bytes of L2CAP"), ACL(SAY_LONG, "\100\0\34\0"), ACL(SAY_OTHER, "\101\0\3\0abc"), ACL(SAY_EMPTY, "\100\0\0\0"),
	[SCO] = {4, "\3\0\0\2"}, [EVENT_] = {3, "\4\1\2"}, [ISO] = {5, "\5\0\0\2\100"}, [ISO_LONG] = {5, "\5\0\0\0\2"}, ACL(BIG, "\100\0\0\2")
};

static uint32 write_packet(uint32 id, uint8 *b)
{
	const uint8 *from = (const uint8 *)packets[id % PACKETS_].b;
	uint32 n = packets[id % PACKETS_].size, more = from[0] == 1U ? 4U + from[3] : from[0] == 2U ? 5U + le(from + 3, 2) : from[0] == 3U ? 4U + from[3] : from[0] == 4U ? 3U + from[2] : 5U + (le(from + 3, 2) & 0x3fffU);
	memset(b, 0, 600);
	memcpy(b, from, n < more ? n : more);
	return more;
}

/* What a peer sends */
enum { AD, ASKS, SENDS, JUNK };
enum { NOTHING, PEER_SAYS, PEER_SAYS_MORE, PEER_SAYS_27, PEER_VERSION_IND, FEATURE_REQ, FEATURE_RSP, PEER_ENDS, PEER_ENDS_0, NOT_VERSION, NOT_FEATURES, REJECT, REJECT_FEATURES, TIMING_IND, STRANGE, KIND_4, LONG_28,
	EMPTY_CONTROL, PERIPHERAL_FEATURE_REQ, REJECT_PERIPHERAL_FEATURES, CONTENTS };
static const struct { uint32 kind, size; const char *b; } contents[CONTENTS] = {
	{0, 0, ""}, {2, 5, "\1\0\4\0x"}, {1, 2, "yz"}, {2, 27, "seven and twenty of a peer."}, {3, 6, "\14\11\1\0\2\0"}, {3, 9, "\10\11\2\3\4\5\6\7\10"}, {3, 9, "\11\10\0\0\0\0\0\0\0"}, {3, 2, "\2\23"}, {3, 2, "\2\0"},
	{3, 2, "\7\14"}, {3, 2, "\7\10"}, {3, 2, "\15\1"}, {3, 3, "\21\10\32"}, {3, 12, "\0\1\0\0\20\0\0\0\50\0\0\0"}, {3, 4, "\42\1\2\3"}, {4, 1, "a"}, {1, 28, "twenty-eight bytes are too man"}, {3, 0, ""},
	{3, 9, "\16\1\2\3\4\5\6\7\10"}, {3, 3, "\21\16\32"}
};
#define AD_FROM(who, channel, type, size, more) AD, (channel) | (type) << 2 | (who) << 4 | (size) << 10 | (uint64)(more) << 15
/* taken: what the peer has. number: of its own packet */
#define OTHER_TYPE | 1U << 20
#define PEER(role, what, taken, number) SENDS, (what) | (taken) << 8 | (number) << 16 | (uint64)(role) << 24
#define WANTS(random, timing, offset, access) ASKS, (random) | (timing) << 1 | (offset) << 3 | (access) << 8

/* What is around the chip, the same for the code and for F */
typedef struct { uint32 access; uint8 own[6]; } Around;

static uint32 write_frame(const Around *w, const PartEvent *e, uint8 *b)
{
	uint32 v = (uint32)e->b, n;
	memset(b, 0, 80);
	b[0] = 1;
	b[1] = (uint8)((e->a & 3U) + 1U);
	switch (e->a & 3U) {
	case AD:
		n = v >> 10 & 31U;
		b[2] = (uint8)(37U + (v & 3U));
		b[3] = (uint8)(v >> 2 & 3U);
		b[4] = (uint8)((v >> 4 ^ v >> 20) & 1U);
		memcpy(b + 5, "\0\2\3\4\5\300", 6);
		b[5] = (uint8)(v >> 4 & 63U);
		b[11] = (uint8)n;
		b[12] = (uint8)(v >> 15 & 31U);
		memset(b + 13, 'd', n);
		memset(b + 13 + n, 'r', b[12]);
		return 13U + n + b[12];
	case ASKS:
		b[2] = 37;
		b[3] = 1;
		memcpy(b + 4, "\1\2\3\4\5\300", 6);
		b[10] = (uint8)(v & 1U);
		memcpy(b + 11, v & 1U ? (const uint8 *)"\11\10\7\6\5\304" : w->own, 6);
		b[11] ^= (uint8)(v >> 7 & 1U);
		put(b, 17, 4, 0x1000U + (v >> 8 & 255U));
		b[21] = (uint8)(v >> 3 & 15U);
		put_timing(b + 23, (Timing[]){{6, 0, 10}, {16, 1, 32}, {5, 0, 10}, {40, 0, 11}}[v >> 1 & 3U]);
		return 29;
	case SENDS:
		n = (v & 255U) % CONTENTS;
		put(b, 2, 4, w->access ^ (v >> 25 & 1U));
		b[6] = (uint8)(v >> 24 & 1U);
		b[9] = (uint8)(v >> 8);
		b[10] = (uint8)(v >> 16);
		b[11] = (uint8)contents[n].kind;
		b[12] = (uint8)contents[n].size;
		memcpy(b + 13, contents[n].b, contents[n].size);
		if (n == TIMING_IND) {
			put(b, 23, 2, (uint32)(e->b >> 32));
		}
		return 13U + contents[n].size;
	default:
		b[0] = (uint8)v;
		b[1] = (uint8)(v >> 8);
		return v >> 16 & 63U;
	}
}

static uint32 sum_of(const uint8 *b, uint32 size)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 31U + b[i]) % 1000003U;
	}
	return sum;
}

static void on_air(Around *w, uint64 start, uint64 length, const uint8 *b, uint32 size)
{
	if (b[1] == CONNECT) {
		w->access = le(b + 17, 4);
	}
	part_output('a', start);
	part_output('l', length);
	part_output('=', sum_of(b, size));
}

static void heard(Around *w, const uint8 *b)
{
	if (b[1] == CONNECT) {
		w->access = le(b + 17, 4);
	}
}
