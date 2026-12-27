/* CAN 2.0 and ISO CAN FD frame timing.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_can_frame.h"

#include <stddef.h>

typedef struct {
	uint32_t bits;
	uint32_t crc;
	unsigned previous;
	unsigned run;
} Stream;

/* Feed the unstuffed bits to CRC-15, and count the bits actually sent. */
static void put(Stream *s, uint32_t value, unsigned width)
{
	while (width != 0U) {
		unsigned bit = (value >> --width) & 1U;
		unsigned feedback = bit ^ (s->crc >> 14);

		s->crc = (s->crc << 1) & 0x7fffU;
		if (feedback != 0U) {
			s->crc ^= 0x4599U;
		}
		s->bits++;
		s->run = bit == s->previous ? s->run + 1U : 1U;
		s->previous = bit;
		if (s->run == 5U) {
			s->bits++;
			s->previous ^= 1U;
			s->run = 1U;
		}
	}
}

static const uint8_t lengths[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };

uint8_t athrill_can_dlc(uint32_t length)
{
	uint8_t code = 0;

	while (code < 16U && lengths[code] != length) {
		code++;
	}
	return code;
}

uint32_t athrill_can_length(uint8_t dlc, uint8_t fd)
{
	const uint8_t code = dlc & 15U;

	return !fd && code > 8U ? 8U : lengths[code];
}

uint32_t athrill_can_priority(const AthrillDeviceBusCan *can)
{
	if (can->extended) {
		/* SRR and IDE are recessive. */
		return (can->id >> 18) << 21 | 3U << 19 | (can->id & 0x3ffffU) << 1 | (can->remote != 0U);
	}
	return can->id << 21 | (uint32_t)(can->remote != 0U) << 20;
}

uint32_t athrill_can_bits_per_second(uint64_t clock_hz, uint32_t prescaler, uint32_t time_quanta)
{
	const uint64_t divisor = (uint64_t)prescaler * time_quanta;
	const uint64_t rate = divisor == 0U ? 0U : clock_hz / divisor;

	return rate > UINT32_MAX ? 0U : (uint32_t)rate;
}

static void header(Stream *s, const AthrillDeviceBusCan *can)
{
	put(s, 0, 1);
	if (can->extended) {
		put(s, can->id >> 18, 11);
		put(s, 3, 2);		/* SRR, IDE */
		put(s, can->id, 18);
		put(s, can->remote, 1);
	} else {
		put(s, can->id, 11);
		put(s, can->remote, 1);
		put(s, 0, 1);
	}
	put(s, can->fd, 1);
	if (can->fd || can->extended) {
		put(s, 0, 1);
	}
}

static uint64_t duration(unsigned bits, uint32_t rate)
{
	return (bits * 1000000000ULL + rate - 1U) / rate;
}

uint64_t athrill_can_frame_ns(const AthrillDeviceBusFrame *frame, uint32_t nominal_bps, uint32_t data_bps)
{
	const AthrillDeviceBusCan *can = &frame->as.can;
	const unsigned code = athrill_can_dlc(can->remote ? can->length : frame->size);
	Stream s = {0};
	unsigned nominal = 0;

	if (nominal_bps == 0U || can->id > (can->extended ? 0x1fffffffU : 0x7ffU) ||
	    code > 15U || (!can->fd && code > 8U) || (can->remote && (can->fd || frame->size != 0U)) ||
	    (can->bit_rate_switch && (!can->fd || data_bps == 0U)) ||
	    (frame->size != 0U && frame->data == NULL)) {
		return 0;
	}
	header(&s, can);
	if (can->fd) {
		put(&s, can->bit_rate_switch, 1);
		if (can->bit_rate_switch) {
			nominal = s.bits;
		}
		put(&s, 0, 1);		/* error active */
	}
	put(&s, code, 4);
	for (unsigned i = 0; i < frame->size; i++) {
		put(&s, frame->data[i], 8);
	}
	if (can->fd) {
		/* Stuff count and parity, CRC-17 or CRC-21, and fixed stuff
		 * before the count and after each group of four bits. */
		s.bits += frame->size <= 16U ? 27U : 32U;
	} else {
		put(&s, s.crc, 15);
	}
	/* CRC delimiter, ACK and delimiter, EOF and intermission. */
	if (nominal == 0U) {
		return duration(s.bits + 13U, nominal_bps);
	}
	return duration(nominal + 13U, nominal_bps) + duration(s.bits - nominal, data_bps);
}
