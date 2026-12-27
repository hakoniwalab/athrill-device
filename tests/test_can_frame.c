/*
 * The CAN helper against frames built here bit by bit: all bits of a frame are in a list, the CRC is a division of
 * that list, and the stuff bits are put in by looking at the five bits before.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_can_frame.h"
#include "test_check.h"

#include <string.h>

#define MOST_BITS 1024U

typedef struct {
	uint8_t bit[MOST_BITS];
	unsigned count;
} Bits;

static const uint8_t sizes[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

static void add(Bits *bits, uint32_t value, unsigned width)
{
	for (unsigned i = 0; i < width; i++) {
		TEST_CHECK(bits->count < MOST_BITS);
		bits->bit[bits->count++] = (value >> (width - 1U - i)) & 1U;
	}
}

/* The remainder of the bits and 15 zeros, divided by x^15+x^14+x^10+x^8+x^7+x^4+x^3+1. */
static uint32_t crc15(const Bits *bits)
{
	static const uint8_t divisor[16] = { 1, 1, 0, 0, 0, 1, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1 };
	Bits rest = *bits;
	uint32_t crc = 0;

	add(&rest, 0, 15);
	for (unsigned i = 0; i < bits->count; i++) {
		for (unsigned k = 0; rest.bit[i] != 0U && k < 16U; k++) {
			rest.bit[i + 15U - k] ^= divisor[15U - k];
		}
	}
	for (unsigned i = bits->count; i < rest.count; i++) {
		crc = crc << 1 | rest.bit[i];
	}
	return crc;
}

/* On the line: after five equal bits, stuff bits among them, comes the opposite one. */
static void stuff(const Bits *bits, Bits *line)
{
	line->count = 0;
	for (unsigned i = 0; i < bits->count; i++) {
		const uint8_t *last;

		add(line, bits->bit[i], 1);
		last = &line->bit[line->count - 1U];
		if (line->count >= 5U && last[0] == last[-1] && last[0] == last[-2] && last[0] == last[-3] &&
		    last[0] == last[-4]) {
			add(line, !last[0], 1);
		}
	}
}

static unsigned code_of(unsigned size)
{
	unsigned code = 0;

	while (sizes[code] != size) {
		code++;
	}
	return code;
}

/* The bits up to the CRC. *switched: how many of them come before the data bit rate. */
static void build(const AthrillDeviceBusFrame *frame, Bits *bits, unsigned *switched)
{
	const AthrillDeviceBusCan *can = &frame->as.can;

	bits->count = 0;
	add(bits, 0, 1);				/* start of frame */
	add(bits, can->extended ? can->id >> 18 : can->id, 11);
	if (can->extended) {
		add(bits, 3, 2);			/* SRR, IDE */
		add(bits, can->id & 0x3ffffU, 18);
		add(bits, can->remote, 1);
	} else {
		add(bits, can->remote, 1);
		add(bits, 0, 1);			/* IDE */
	}
	if (can->fd) {
		add(bits, 2, 2);			/* FDF, res */
		add(bits, can->bit_rate_switch, 1);
		*switched = bits->count;
		add(bits, 0, 1);			/* ESI */
	} else {
		add(bits, 0, can->extended ? 2 : 1);	/* reserved */
	}
	add(bits, code_of(can->remote ? can->length : frame->size), 4);
	for (unsigned i = 0; i < frame->size; i++) {
		add(bits, frame->data[i], 8);
	}
}

/* Bits at the nominal and at the data bit rate. */
static void count_bits(const AthrillDeviceBusFrame *frame, unsigned *nominal, unsigned *fast)
{
	Bits bits;
	Bits line;
	unsigned switched = 0;

	build(frame, &bits, &switched);
	*fast = 0;
	if (!frame->as.can.fd) {
		add(&bits, crc15(&bits), 15);
		stuff(&bits, &line);
		*nominal = line.count;
	} else {
		const unsigned crc = frame->size <= 16U ? 17U : 21U;
		const unsigned field = 4U + crc;	/* stuff count with its parity, CRC */

		stuff(&bits, &line);
		*nominal = line.count + field + (field + 3U) / 4U;	/* a fixed stuff bit before each four */
		if (frame->as.can.bit_rate_switch) {
			bits.count = switched;
			stuff(&bits, &line);
			*fast = *nominal - line.count;
			*nominal = line.count;
		}
	}
	*nominal += 1U + 1U + 1U + 7U + 3U;	/* CRC delimiter, ACK, its delimiter, end of frame, intermission */
}

static void check(const AthrillDeviceBusFrame *frame)
{
	unsigned nominal;
	unsigned fast;

	count_bits(frame, &nominal, &fast);
	/* 1 us and 250 ns for a bit: no rounding */
	if (athrill_can_frame_ns(frame, 1000000, 4000000) != nominal * 1000ULL + fast * 250ULL) {
		fprintf(stderr, "id %x extended %u remote %u fd %u brs %u size %u: %llu ns, expected %u + %u bits\n",
			(unsigned)frame->as.can.id, frame->as.can.extended, frame->as.can.remote, frame->as.can.fd,
			frame->as.can.bit_rate_switch, (unsigned)frame->size,
			(unsigned long long)athrill_can_frame_ns(frame, 1000000, 4000000), nominal, fast);
		exit(EXIT_FAILURE);
	}
}

static uint32_t next_random(void)
{
	static uint32_t x = 2463534242U;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return x;
}

/* Counted by hand: ID 0 without data has 1 + 11 + 3 + 4 zeros and a CRC of 15 zeros, and gets a 1 after each five. */
static void known_frame(void)
{
	const AthrillDeviceBusFrame zeros = { 0 };

	TEST_CHECK(athrill_can_frame_ns(&zeros, 1000000, 0) == (34U + 6U + 13U) * 1000ULL);
}

static void lengths(void)
{
	uint8_t data[64];
	AthrillDeviceBusFrame frame = { .data = data };

	/* A run of equal bits at every place of the data, and in the ID up to the CRC. */
	for (unsigned value = 0; value < 2U; value++) {
		for (unsigned at = 0; at < 60U; at++) {
			memset(data, 0xaa, sizeof(data));
			for (unsigned bit = at; bit < at + 5U && bit < 64U; bit++) {
				data[bit / 8U] = (uint8_t)((data[bit / 8U] & ~(0x80U >> bit % 8U)) |
					(value ? 0x80U >> bit % 8U : 0U));
			}
			frame.size = 8;
			frame.as.can = (AthrillDeviceBusCan){ .id = 0x555 };
			check(&frame);
			frame.as.can.fd = 1;
			check(&frame);
			frame.as.can.bit_rate_switch = 1;
			check(&frame);
		}
	}
	for (uint32_t id = 0; id < 0x800U; id++) {
		frame.size = 0;
		frame.as.can = (AthrillDeviceBusCan){ .id = id };
		check(&frame);
		frame.as.can.remote = 1;
		frame.as.can.length = id % 9U;
		check(&frame);
		frame.as.can = (AthrillDeviceBusCan){ .id = id, .fd = 1, .bit_rate_switch = 1 };
		check(&frame);
	}
	for (unsigned i = 0; i < 100000U; i++) {
		const uint32_t kind = next_random();
		const uint32_t mask = (kind & 1U) ? 0U : UINT32_MAX;	/* half of them with long runs */
		AthrillDeviceBusCan can = { .extended = (kind >> 1) & 1U, .fd = (kind >> 2) & 1U };

		for (unsigned k = 0; k < sizeof(data); k++) {
			data[k] = (uint8_t)(next_random() & mask);
			if (mask == 0U && next_random() % 4U == 0U) {
				data[k] = 0xff;
			}
		}
		can.id = next_random() & (can.extended ? 0x1fffffffU : 0x7ffU);
		can.bit_rate_switch = can.fd && ((kind >> 3) & 1U);
		can.remote = !can.fd && ((kind >> 4) & 1U);
		can.length = can.remote ? (kind >> 5) % 9U : 0U;
		frame.size = can.remote ? 0U : sizes[(kind >> 9) % (can.fd ? 16U : 9U)];
		frame.as.can = can;
		check(&frame);
	}
}

static void wrong_frames(void)
{
	uint8_t data[65] = { 0 };
	const AthrillDeviceBusFrame good = { .data = data, .size = 8, .as.can = { .id = 1 } };
	AthrillDeviceBusFrame bad;

	TEST_CHECK(athrill_can_frame_ns(&good, 500000, 0) != 0U);
	TEST_CHECK(athrill_can_frame_ns(&good, 0, 0) == 0U);
	bad = good;
	bad.as.can.id = 0x800;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);
	bad.as.can.extended = 1;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) != 0U);
	bad.as.can.id = 0x20000000;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);
	bad = good;
	bad.size = 12;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);
	bad.as.can.fd = 1;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) != 0U);
	bad.as.can.bit_rate_switch = 1;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);
	for (unsigned size = 0; size <= 65U; size++) {
		bad = good;
		bad.as.can.fd = 1;
		bad.size = size;
		TEST_CHECK((athrill_can_frame_ns(&bad, 500000, 0) == 0U) == (memchr(sizes, (int)size, sizeof(sizes)) == NULL));
	}
	bad = good;
	bad.data = NULL;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);
	bad = good;
	bad.as.can.remote = 1;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);	/* a remote frame has no data */
	bad.size = 0;
	bad.as.can.fd = 1;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 0) == 0U);	/* CAN FD has no remote frames */
	bad = good;
	bad.as.can.bit_rate_switch = 1;
	TEST_CHECK(athrill_can_frame_ns(&bad, 500000, 1000000) == 0U);
}

/* The first bit in which two frames differ decides, a dominant 0 wins. */
static int wins(const AthrillDeviceBusCan *a, const AthrillDeviceBusCan *b)
{
	const AthrillDeviceBusFrame frame_a = { .as.can = *a };
	const AthrillDeviceBusFrame frame_b = { .as.can = *b };
	Bits bits_a;
	Bits bits_b;
	unsigned unused;

	build(&frame_a, &bits_a, &unused);
	build(&frame_b, &bits_b, &unused);
	for (unsigned i = 0; i < (a->extended && b->extended ? 33U : 14U); i++) {
		if (bits_a.bit[i] != bits_b.bit[i]) {
			return bits_a.bit[i] < bits_b.bit[i] ? 1 : -1;
		}
	}
	return 0;
}

static void priorities(void)
{
	static const uint16_t bases[] = { 0, 1, 2, 0x123, 0x124, 0x3ff, 0x400, 0x7fe, 0x7ff };
	static const uint32_t rests[] = { 0, 1, 0x20000, 0x3ffff };
	AthrillDeviceBusCan all[128];
	unsigned count = 0;

	for (unsigned i = 0; i < sizeof(bases) / sizeof(bases[0]); i++) {
		for (uint8_t remote = 0; remote < 2U; remote++) {
			all[count++] = (AthrillDeviceBusCan){ .id = bases[i], .remote = remote };
			for (unsigned k = 0; k < 4U; k++) {
				all[count++] = (AthrillDeviceBusCan){
					.id = (uint32_t)bases[i] << 18 | rests[k], .extended = 1, .remote = remote };
			}
		}
	}
	for (unsigned i = 0; i < count; i++) {
		for (unsigned k = 0; k < count; k++) {
			const uint32_t a = athrill_can_priority(&all[i]);
			const uint32_t b = athrill_can_priority(&all[k]);

			TEST_CHECK((a < b) - (a > b) == wins(&all[i], &all[k]));
			TEST_CHECK((a == b) == (i == k));
		}
	}
}

static void codes_and_rates(void)
{
	for (unsigned code = 0; code < 16U; code++) {
		TEST_CHECK(athrill_can_dlc(sizes[code]) == code);
		TEST_CHECK(athrill_can_length((uint8_t)code, 1) == sizes[code]);
		TEST_CHECK(athrill_can_length((uint8_t)code, 0) == (code > 8U ? 8U : code));
	}
	for (uint32_t size = 0; size < 300U; size++) {
		TEST_CHECK((athrill_can_dlc(size) == 16U) == (size > 64U || memchr(sizes, (int)size, sizeof(sizes)) == NULL));
	}
	TEST_CHECK(athrill_can_bits_per_second(16000000, 2, 16) == 500000U);
	TEST_CHECK(athrill_can_bits_per_second(80000000, 1, 10) == 8000000U);
	TEST_CHECK(athrill_can_bits_per_second(80000000, 0, 10) == 0U);
	TEST_CHECK(athrill_can_bits_per_second(80000000, 1, 0) == 0U);
	TEST_CHECK(athrill_can_bits_per_second(1ULL << 40, 1, 1) == 0U);
}

int main(void)
{
	known_frame();
	lengths();
	wrong_frames();
	priorities();
	codes_and_rates();
	puts("test_can_frame: PASS");
	return 0;
}
