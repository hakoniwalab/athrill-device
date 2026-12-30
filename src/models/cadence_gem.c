/*
 * The Ethernet MAC Cadence GEM with a PHY on its MDIO (ethernet_phy.c), as in the
 * Raspberry Pi 5's RP1 and in many processor chips. BSD, Linux and Zephyr have a
 * driver ("cdns,macb").
 *
 *   reg, interrupts
 *   athrill,phy-address = <1>		optional, this is the default
 *   athrill,phy-id = <0x600d84a2>	optional, registers 2 and 3 of the PHY
 *
 * The cable is a TCP connection (ethernet_link.h) on DEVICE_CONFIG_ETHERNET_TCP_PORT.
 * The link is up while a client is connected; without the key it is always down. On an
 * Ethernet bus (athrill,bus) it is always up, and the port is ignored.
 *
 * Frames are sent when the driver starts the transmitter. Received ones are taken from
 * the cable every 100 us of the virtual clock. One without a buffer waits, and all behind
 * it. When they come from outside depends on the host's time, so runs with a client are
 * not the same as each other, and runs without one are.
 *
 * The addresses in the descriptors go to the target as they are. A chip that has other
 * addresses for its devices than for its processor changes them in the target.
 *
 * Left out: other queues, checksums by the device, time stamps, pause frames, wake-up.
 * The design configuration registers tell the driver.
 *
 * Specification: docs/design/state/cadence-gem.md. It names the sources: AMD's UG1087 and
 * UG585, and the drivers of OpenBSD (ISC) and FreeBSD (BSD-2-Clause).
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "ethernet_phy.h"
#include "models.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WINDOW 0x1000U			/* the least; there is nothing behind it */
#define CONTROL 0x000U
#define CONTROL_RECEIVE (1U << 2)
#define CONTROL_TRANSMIT (1U << 3)
#define CONTROL_MDIO (1U << 4)
#define CONTROL_CLEAR_COUNTERS (1U << 5)
#define CONTROL_START (1U << 9)
#define CONTROL_FLUSH (1U << 18)
#define CONTROL_KEPT 0x01F9819EU	/* the others clear themselves */
#define CONFIG 0x004U
#define CONFIG_ALL (1U << 4)
#define CONFIG_NO_BROADCAST (1U << 5)
#define CONFIG_GROUP_HASH (1U << 6)
#define CONFIG_SINGLE_HASH (1U << 7)
#define CONFIG_1536 (1U << 8)
#define CONFIG_JUMBO (1U << 3)
#define CONFIG_NO_FCS (1U << 17)
#define STATUS 0x008U
#define STATUS_MDIO_DONE (1U << 2)
#define DMA 0x010U
#define DMA_64_BIT (1U << 30)
#define DMA_DISCARD (1U << 24)
#define DMA_NOT_THERE ((1U << 11) | (1U << 28) | (1U << 29))
#define TX_STATUS 0x014U
#define TX_USED (1U << 0)
#define TX_BROKEN (1U << 4)
#define TX_COMPLETE (1U << 5)
#define TX_MEMORY (1U << 8)
#define RX_BASE 0x018U
#define TX_BASE 0x01CU
#define RX_STATUS 0x020U
#define RX_NO_BUFFER (1U << 0)
#define RX_FRAME (1U << 1)
#define RX_MEMORY (1U << 3)
#define INTERRUPTS 0x024U
#define INT_MDIO_DONE (1U << 0)
#define INT_RX_FRAME (1U << 1)
#define INT_RX_NO_BUFFER (1U << 2)
#define INT_TX_USED (1U << 3)
#define INT_TX_BROKEN (1U << 6)
#define INT_TX_COMPLETE (1U << 7)
#define INT_MEMORY (1U << 11)
#define INT_ALL 0x3FFFFFFFU
#define INT_ENABLE 0x028U
#define INT_DISABLE 0x02CU
#define INT_MASK 0x030U
#define MANAGEMENT 0x034U
#define MANAGEMENT_CLAUSE_22 (1U << 30)
#define MANAGEMENT_WRITE 1U
#define MANAGEMENT_READ 2U
#define HASH_LOW 0x080U
#define HASH_HIGH 0x084U
#define ADDRESSES_FIRST 0x088U
#define ADDRESSES_END 0x0A8U
#define REVISION 0x0FCU
#define COUNT_TX_BYTES 0x100U
#define COUNT_TX_BYTES_HIGH 0x104U
#define COUNT_TX_FRAMES 0x108U
#define COUNT_RX_BYTES 0x150U
#define COUNT_RX_BYTES_HIGH 0x154U
#define COUNT_RX_FRAMES 0x158U
#define COUNT_NO_BUFFER 0x1A0U
#define DESIGN_1 0x280U
#define DESIGN_2 0x284U
#define DESIGN_5 0x290U
#define DESIGN_6 0x294U
#define TX_BASE_HIGH 0x4C8U
#define RX_BASE_HIGH 0x4D4U

/* Word 0 of a descriptor to receive, word 1 of one to send */
#define RX_USED 1U
#define RX_WRAP 2U
#define TX_DESC_USED (1U << 31)
#define TX_DESC_WRAP (1U << 30)
#define TX_DESC_NO_FCS (1U << 16)
#define TX_DESC_LAST (1U << 15)
#define TX_DESC_LENGTH 0x3FFFU
#define TX_DESC_RESULT 0x2C700000U
/* Word 1 of one received */
#define RX_START (1U << 14)
#define RX_END (1U << 15)
#define MATCH_BROADCAST (1U << 31)
#define MATCH_GROUP_HASH (1U << 30)
#define MATCH_SINGLE_HASH (1U << 29)
#define MATCH_ADDRESS (1U << 27)
#define MATCH_ADDRESS_SHIFT 25U

#define ADDRESSES 4U
#define KEPT 6U
#define TX_PIECES 128U
#define FCS_SIZE 4U
#define SHORTEST 60U			/* without the check sequence */
#define FRAME_SPACE (ETHERNET_FRAME_MAX + FCS_SIZE)
#define RX_UNIT 64U
#define RX_PIECES ((FRAME_SPACE + 3U + RX_UNIT - 1U) / RX_UNIT)
#define OCTETS_MAX 0xFFFFFFFFFFFFULL
#define POLLS_A_SECOND 10000U
#define TCP_PORT_KEY "DEVICE_CONFIG_ETHERNET_TCP_PORT"

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	uint64 base;
	uint64 size;
	AthrillDeviceIrqLine irq;
	EthernetLink *link;		/* TCP only */
	const AthrillDeviceResourceOps *resources;	/* on a bus only */
	void *context;
	uint64 bits_per_second;
	uint64 poll_clocks;
	uint32 phy_address;

	std_bool irq_level;
	uint32 control;
	uint32 config;
	uint32 dma;
	uint32 tx_status;
	uint32 rx_status;
	uint32 interrupts;
	uint32 mask;
	uint32 management;
	uint32 rx_base[2];		/* the lower and the upper half */
	uint32 tx_base[2];
	uint32 rx_next;			/* the number of a descriptor */
	uint32 tx_next;
	uint32 hash[2];
	uint32 address[2U * ADDRESSES];
	std_bool address_used[ADDRESSES];
	uint32 kept[KEPT];
	uint32 tx_frames;
	uint64 tx_bytes;
	uint32 rx_frames;
	uint64 rx_bytes;
	uint32 no_buffer;
	std_bool told_not_there;
	uint64 next_poll;
	uint32 held;			/* the size of a frame that waits for a buffer */
	uint8 held_frame[FRAME_SPACE];	/* and room for its check sequence */
	EthernetPhy phy;

	uint8 frame[FRAME_SPACE];	/* to send, only used within a call */
} CadenceGem;

typedef struct {
	uint64 at;
	uint32 word[2];
	uint64 data;			/* the address with its upper half */
} Descriptor;

typedef enum { STORED, NO_BUFFER, MEMORY_ERROR } Store;

/* Registers without an effect here, and their values after a reset */
static const struct { uint32 offset, value; } kept_registers[KEPT] = {
	{ 0x00CU, 0U }, { 0x03CU, 0xFFFFU }, { 0x040U, 0xFFFU }, { 0x044U, 0xFFFU }, { 0x048U, 0x3FFFU }, { 0x054U, 0x101U }
};

static void update_irq(CadenceGem *g)
{
	std_bool level = (g->interrupts != 0U) ? TRUE : FALSE;

	if (level != g->irq_level) {
		g->irq_level = level;
		(void)g->target_ops->irq_set(g->target, g->irq, level);
	}
}

static void interrupt(CadenceGem *g, uint32 reason)
{
	g->interrupts |= reason & ~g->mask;
	update_irq(g);
}

static uint32 count_up(uint32 count)
{
	return (count != UINT32_MAX) ? (count + 1U) : count;
}

static uint64 count_bytes(uint64 count, uint32 size)
{
	return ((OCTETS_MAX - count) > size) ? (count + size) : OCTETS_MAX;
}

static uint32 get_u32(const uint8 *data)
{
	return (uint32)data[0] | ((uint32)data[1] << 8U) | ((uint32)data[2] << 16U) | ((uint32)data[3] << 24U);
}

static void put_u32(uint8 *data, uint32 value)
{
	data[0] = (uint8)value;
	data[1] = (uint8)(value >> 8U);
	data[2] = (uint8)(value >> 16U);
	data[3] = (uint8)(value >> 24U);
}

/* IEEE 802.3's CRC-32 */
static uint32 check_sequence(const uint8 *data, uint32 size)
{
	uint32 crc = UINT32_MAX;
	uint32 i;
	uint32 bit;

	for (i = 0U; i < size; i++) {
		crc ^= data[i];
		for (bit = 0U; bit < 8U; bit++) {
			crc = (crc >> 1U) ^ (((crc & 1U) != 0U) ? 0xEDB88320U : 0U);
		}
	}
	return ~crc;
}

static uint64 descriptor_address(const CadenceGem *g, const uint32 base[2], uint32 number)
{
	uint64 start = base[0] | ((uint64)base[1] << 32U);

	return start + ((uint64)number * (((g->dma & DMA_64_BIT) != 0U) ? 16U : 8U));
}

static sint32 read_descriptor(const CadenceGem *g, const uint32 base[2], uint32 number, Descriptor *d)
{
	uint8 data[12] = { 0U };
	uint32 size = ((g->dma & DMA_64_BIT) != 0U) ? 12U : 8U;

	d->at = descriptor_address(g, base, number);
	if (g->target_ops->memory_read(g->target, d->at, data, size) != 0) {
		return -1;
	}
	d->word[0] = get_u32(&data[0]);
	d->word[1] = get_u32(&data[4]);
	d->data = d->word[0] | ((uint64)get_u32(&data[8]) << 32U);
	return 0;
}

static sint32 write_word(const CadenceGem *g, uint64 address, uint32 value)
{
	uint8 data[4];

	put_u32(data, value);
	return g->target_ops->memory_write(g->target, address, data, sizeof(data));
}

/* To send */

/* Only the time on the line includes preamble, check sequence and gap. */
static void bus_submit(CadenceGem *g, uint32 size)
{
	AthrillDeviceBusFrame frame = { 0 };
	AthrillClockRate rate = { g->target_ops->time_frequency_hz(g->target) };
	uint64 clocks = athrill_clocks_of_counts_up(rate, (24U + (uint64)size) * 8U, g->bits_per_second);

	frame.data = g->frame;
	frame.size = size;
	(void)g->resources->bus_submit(g->context, g->target_ops->time_now(g->target), (clocks != 0U) ? clocks : 1U, &frame);
}

static void send_to_cable(CadenceGem *g, uint32 size)
{
	if (!ethernet_phy_is_up(&g->phy) || (size < ETHERNET_FRAME_MIN) || (size > ETHERNET_FRAME_MAX)) {
		return;
	}
	if (g->resources != NULL) {
		bus_submit(g, size);
	} else if (g->link != NULL) {
		ethernet_link_send(g->link, g->frame, size);
	}
}

static void stop_sending(CadenceGem *g, uint32 status, uint32 reason)
{
	g->tx_status |= status;
	interrupt(g, reason);
}

/* One frame; FALSE when there is no more to do. What stops it leaves tx_next at the frame's first descriptor. */
static std_bool send_frame(CadenceGem *g)
{
	Descriptor first = { 0 };
	uint32 number = g->tx_next;
	uint32 size = 0U;
	uint32 pieces;

	for (pieces = 0U; pieces < TX_PIECES; pieces++) {
		Descriptor d;
		uint32 length;
		uint32 part;

		if (read_descriptor(g, g->tx_base, number, &d) != 0) {
			stop_sending(g, TX_MEMORY, INT_MEMORY);
			return FALSE;
		}
		if ((d.word[1] & TX_DESC_USED) != 0U) {
			if (pieces == 0U) {
				stop_sending(g, TX_USED, INT_TX_USED);
			} else {
				stop_sending(g, TX_BROKEN, INT_TX_BROKEN);
			}
			return FALSE;
		}
		if (pieces == 0U) {
			first = d;
		}
		length = d.word[1] & TX_DESC_LENGTH;
		part = (size < FRAME_SPACE) ? (FRAME_SPACE - size) : 0U;	/* what is too long only counts */
		part = (length < part) ? length : part;
		if ((part != 0U) && (g->target_ops->memory_read(g->target, d.data, &g->frame[size], part) != 0)) {
			stop_sending(g, TX_MEMORY, INT_MEMORY);
			return FALSE;
		}
		size += length;
		number = ((d.word[1] & TX_DESC_WRAP) != 0U) ? 0U : (number + 1U);
		if ((d.word[1] & TX_DESC_LAST) != 0U) {
			break;
		}
	}
	if (pieces == TX_PIECES) {
		stop_sending(g, TX_BROKEN, INT_TX_BROKEN);
		return FALSE;
	}
	if ((first.word[1] & TX_DESC_NO_FCS) != 0U) {
		size = (size > FCS_SIZE) ? (size - FCS_SIZE) : 0U;
	} else if (size < SHORTEST) {
		memset(&g->frame[size], 0, SHORTEST - size);
		size = SHORTEST;
	}
	if (write_word(g, first.at + 4U, (first.word[1] & ~TX_DESC_RESULT) | TX_DESC_USED) != 0) {
		stop_sending(g, TX_MEMORY, INT_MEMORY);
		return FALSE;
	}
	send_to_cable(g, size);
	g->tx_next = number;
	g->tx_frames = count_up(g->tx_frames);
	g->tx_bytes = count_bytes(g->tx_bytes, size + FCS_SIZE);
	g->tx_status |= TX_COMPLETE;
	interrupt(g, INT_TX_COMPLETE);
	return TRUE;
}

/* To receive */

static std_bool hash_has(const CadenceGem *g, const uint8 *address)
{
	uint32 index = 0U;
	uint32 bit;

	for (bit = 0U; bit < 48U; bit++) {
		index ^= (((uint32)address[bit / 8U] >> (bit % 8U)) & 1U) << (bit % 6U);
	}
	return (((g->hash[index / 32U] >> (index % 32U)) & 1U) != 0U) ? TRUE : FALSE;
}

/* Whether the frame is for this station, and the mark for its descriptor */
static std_bool passes(const CadenceGem *g, const uint8 *frame, uint32 size, uint32 *mark)
{
	static const uint8 broadcast[6] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU };
	std_bool group = ((frame[0] & 1U) != 0U) ? TRUE : FALSE;
	uint32 most = ((g->config & CONFIG_1536) != 0U) ? 1536U : 1518U;
	uint32 i;

	*mark = 0U;
	if (((size + FCS_SIZE) > most) && ((g->config & CONFIG_JUMBO) == 0U)) {
		return FALSE;
	}
	if (memcmp(frame, broadcast, sizeof(broadcast)) == 0) {
		*mark = ((g->config & CONFIG_NO_BROADCAST) == 0U) ? MATCH_BROADCAST : 0U;
	} else {
		for (i = 0U; i < ADDRESSES; i++) {
			if (g->address_used[i] && (get_u32(frame) == g->address[2U * i]) &&
			    (((uint32)frame[4] | ((uint32)frame[5] << 8U)) == g->address[(2U * i) + 1U])) {
				*mark = MATCH_ADDRESS | (i << MATCH_ADDRESS_SHIFT);
			}
		}
		if (((g->config & (group ? CONFIG_GROUP_HASH : CONFIG_SINGLE_HASH)) != 0U) && hash_has(g, frame)) {
			*mark |= group ? MATCH_GROUP_HASH : MATCH_SINGLE_HASH;
		}
	}
	return ((*mark != 0U) || ((g->config & CONFIG_ALL) != 0U)) ? TRUE : FALSE;
}

/* Writes `total` bytes of held_frame into the buffers, and tells the driver about each. */
static sint32 fill_buffers(CadenceGem *g, const Descriptor *d, uint32 pieces, uint32 total, uint32 mark)
{
	uint32 room = (((g->dma >> 16U) & 0xFFU) != 0U) ? (((g->dma >> 16U) & 0xFFU) * RX_UNIT) : RX_UNIT;
	uint32 skip = (g->config >> 14U) & 3U;
	uint32 done = 0U;
	uint32 i;

	for (i = 0U; i < pieces; i++) {
		uint32 part = ((total - done) < (room - skip)) ? (total - done) : (room - skip);
		uint32 status = (i == 0U) ? RX_START : 0U;

		if (g->target_ops->memory_write(g->target, (d[i].data & ~3ULL) + skip, &g->held_frame[done], part) != 0) {
			return -1;
		}
		done += part;
		skip = 0U;
		if (done == total) {
			status |= RX_END | mark | total;
		}
		if ((write_word(g, d[i].at + 4U, status) != 0) || (write_word(g, d[i].at, d[i].word[0] | RX_USED) != 0)) {
			return -1;
		}
	}
	return 0;
}

/* The frame in held_frame goes to the driver, if all the buffers for it are there. */
static Store store(CadenceGem *g, uint32 size, uint32 mark)
{
	uint32 total = size + (((g->config & CONFIG_NO_FCS) != 0U) ? 0U : FCS_SIZE);
	uint32 room = (((g->dma >> 16U) & 0xFFU) != 0U) ? (((g->dma >> 16U) & 0xFFU) * RX_UNIT) : RX_UNIT;
	uint32 pieces = (((g->config >> 14U) & 3U) + total + room - 1U) / room;
	uint32 number = g->rx_next;
	Descriptor d[RX_PIECES];
	uint32 i;

	for (i = 0U; i < pieces; i++) {
		if (read_descriptor(g, g->rx_base, number, &d[i]) != 0) {
			return MEMORY_ERROR;
		}
		if ((d[i].word[0] & RX_USED) != 0U) {
			return NO_BUFFER;
		}
		number = ((d[i].word[0] & RX_WRAP) != 0U) ? 0U : (number + 1U);
	}
	if (total != size) {
		put_u32(&g->held_frame[size], check_sequence(g->held_frame, size));
	}
	if (fill_buffers(g, d, pieces, total, mark) != 0) {
		return MEMORY_ERROR;
	}
	g->rx_next = number;
	g->rx_frames = count_up(g->rx_frames);
	g->rx_bytes = count_bytes(g->rx_bytes, size + FCS_SIZE);
	g->rx_status |= RX_FRAME;
	interrupt(g, INT_RX_FRAME);
	return STORED;
}

/* A frame of `size` bytes in held_frame. FALSE if it has to wait there. fresh: it was not tried before. */
static std_bool take_frame(CadenceGem *g, uint32 size, std_bool fresh)
{
	uint32 mark;
	Store result;

	if (size < SHORTEST) {
		memset(&g->held_frame[size], 0, SHORTEST - size);
		size = SHORTEST;
	}
	g->held = 0U;
	if (!ethernet_phy_is_up(&g->phy) || !passes(g, g->held_frame, size, &mark)) {
		return TRUE;
	}
	result = store(g, size, mark);
	if (result == MEMORY_ERROR) {
		g->rx_status |= RX_MEMORY;
		interrupt(g, INT_MEMORY);
	}
	if (result != NO_BUFFER) {
		return TRUE;
	}
	if (fresh) {
		g->no_buffer = count_up(g->no_buffer);
		g->rx_status |= RX_NO_BUFFER;
		interrupt(g, INT_RX_NO_BUFFER);
	}
	if ((g->resources != NULL) || ((g->dma & DMA_DISCARD) != 0U)) {
		return TRUE;
	}
	g->held = size;
	return FALSE;
}

static void receive(CadenceGem *g)
{
	uint32 size;

	if ((g->held != 0U) && !take_frame(g, g->held, FALSE)) {
		return;
	}
	do {
		size = ethernet_link_receive(g->link, g->held_frame);
	} while ((size != 0U) && take_frame(g, size, TRUE));
}

/* Frames that come while nobody listens are lost. */
static void drop_frames(CadenceGem *g)
{
	while (ethernet_link_receive(g->link, g->held_frame) != 0U) {
	}
}

static void bus_received(void *instance, uint64 clock, const AthrillDeviceBusFrame *frame)
{
	CadenceGem *g = instance;

	(void)clock;
	if (((g->control & CONTROL_RECEIVE) == 0U) || (frame->size > ETHERNET_FRAME_MAX)) {
		return;
	}
	memcpy(g->held_frame, frame->data, frame->size);
	(void)take_frame(g, frame->size, TRUE);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), bus_received, NULL
};

/* Registers */

static void tell_bus(CadenceGem *g)
{
	if (g->resources != NULL) {
		g->resources->bus_set_state(g->context, ((g->control & CONTROL_RECEIVE) != 0U) ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

static void write_control(CadenceGem *g, uint32 value)
{
	uint32 changed = g->control ^ value;

	g->control = value & CONTROL_KEPT;
	if ((value & CONTROL_CLEAR_COUNTERS) != 0U) {
		g->tx_frames = 0U;
		g->tx_bytes = 0U;
		g->rx_frames = 0U;
		g->rx_bytes = 0U;
		g->no_buffer = 0U;
	}
	if ((value & CONTROL_TRANSMIT) == 0U) {
		g->tx_next = 0U;
	}
	if (((value & CONTROL_RECEIVE) == 0U) || ((value & CONTROL_FLUSH) != 0U)) {
		g->held = 0U;
	}
	if ((changed & CONTROL_RECEIVE) != 0U) {
		tell_bus(g);
	}
	if ((value & (CONTROL_START | CONTROL_TRANSMIT)) == (CONTROL_START | CONTROL_TRANSMIT)) {
		while (send_frame(g)) {
		}
	}
}

/* The PHY answers at once. */
static void manage(CadenceGem *g, uint32 value)
{
	uint32 operation = (value >> 28U) & 3U;
	uint32 number = (value >> 18U) & 31U;
	std_bool there = (((g->control & CONTROL_MDIO) != 0U) && ((value & MANAGEMENT_CLAUSE_22) != 0U) &&
		(((value >> 23U) & 31U) == g->phy_address)) ? TRUE : FALSE;

	g->management = value;
	if (((value & MANAGEMENT_CLAUSE_22) != 0U) && (operation == MANAGEMENT_WRITE)) {
		if (there) {
			ethernet_phy_write(&g->phy, number, (uint16)value);
		}
	} else if (((value & MANAGEMENT_CLAUSE_22) == 0U) && (operation < MANAGEMENT_READ)) {
		/* an address or data for a PHY of clause 45 */
	} else {
		g->management |= 0xFFFFU;
		if (there && (operation == MANAGEMENT_READ)) {
			g->management = (value & 0xFFFF0000U) | ethernet_phy_read(&g->phy, number);
		}
	}
	interrupt(g, INT_MDIO_DONE);
}

static uint32 take_count(uint32 *count)
{
	uint32 value = *count;

	*count = 0U;
	return value;
}

static uint32 take_bytes(uint64 *count, std_bool high)
{
	uint64 part = high ? (*count & ~(uint64)UINT32_MAX) : (*count & UINT32_MAX);

	*count -= part;
	return high ? (uint32)(part >> 32U) : (uint32)part;
}

static uint32 read_count(CadenceGem *g, uint32 offset)
{
	switch (offset) {
	case COUNT_TX_BYTES:
	case COUNT_TX_BYTES_HIGH:
		return take_bytes(&g->tx_bytes, (offset == COUNT_TX_BYTES_HIGH) ? TRUE : FALSE);
	case COUNT_TX_FRAMES:
		return take_count(&g->tx_frames);
	case COUNT_RX_BYTES:
	case COUNT_RX_BYTES_HIGH:
		return take_bytes(&g->rx_bytes, (offset == COUNT_RX_BYTES_HIGH) ? TRUE : FALSE);
	case COUNT_RX_FRAMES:
		return take_count(&g->rx_frames);
	case COUNT_NO_BUFFER:
		return take_count(&g->no_buffer);
	default:
		return 0U;
	}
}

static uint32 *kept_register(CadenceGem *g, uint32 offset)
{
	uint32 i;

	for (i = 0U; i < KEPT; i++) {
		if (kept_registers[i].offset == offset) {
			return &g->kept[i];
		}
	}
	return NULL;
}

/* Those that a write only stores */
static uint32 *plain_register(CadenceGem *g, uint32 offset)
{
	switch (offset) {
	case CONFIG:
		return &g->config;
	case DMA:
		return &g->dma;
	case HASH_LOW:
		return &g->hash[0];
	case HASH_HIGH:
		return &g->hash[1];
	case TX_BASE_HIGH:
		return &g->tx_base[1];
	case RX_BASE_HIGH:
		return &g->rx_base[1];
	default:
		return kept_register(g, offset);
	}
}

static uint32 read_register(CadenceGem *g, uint32 offset)
{
	const uint32 *plain = plain_register(g, offset);

	if (plain != NULL) {
		return *plain;
	}
	if ((offset >= ADDRESSES_FIRST) && (offset < ADDRESSES_END)) {
		return g->address[(offset - ADDRESSES_FIRST) / 4U];
	}
	switch (offset) {
	case CONTROL:
		return g->control;
	case STATUS:
		return STATUS_MDIO_DONE;
	case TX_STATUS:
		return g->tx_status;
	case RX_BASE:
		return (uint32)descriptor_address(g, g->rx_base, g->rx_next);
	case TX_BASE:
		return (uint32)descriptor_address(g, g->tx_base, g->tx_next);
	case RX_STATUS:
		return g->rx_status;
	case INTERRUPTS:
		return g->interrupts;
	case INT_MASK:
		return g->mask;
	case MANAGEMENT:
		return g->management;
	case REVISION:
		return 0x00070109U;		/* of the RP1 */
	case DESIGN_1:
		return 0x0450011DU;		/* no PCS, a write clears an interrupt */
	case DESIGN_2:
		return 0x73013FFFU;		/* no packet buffers, so no checksums */
	case DESIGN_5:
		return 0x402F2644U;		/* no time stamps */
	case DESIGN_6:
		return 0x00800000U;		/* 64-bit addresses, one queue */
	default:
		return read_count(g, offset);
	}
}

static void write_register(CadenceGem *g, uint32 offset, uint32 value)
{
	uint32 *plain = plain_register(g, offset);

	if (plain != NULL) {
		*plain = value;
		if ((offset == DMA) && ((value & DMA_NOT_THERE) != 0U) && !g->told_not_there) {
			g->told_not_there = TRUE;
			fprintf(stderr, "WARNING: %s: no checksums or time stamps by the device (DMA configuration 0x%08x)\n",
				g->node->path, value);
		}
		return;
	}
	if ((offset >= ADDRESSES_FIRST) && (offset < ADDRESSES_END)) {
		uint32 number = (offset - ADDRESSES_FIRST) / 4U;

		g->address_used[number / 2U] = ((number % 2U) != 0U) ? TRUE : FALSE;
		g->address[number] = ((number % 2U) != 0U) ? (value & 0xFFFFU) : value;
		return;
	}
	switch (offset) {
	case CONTROL:
		write_control(g, value);
		break;
	case TX_STATUS:
		g->tx_status &= ~value;
		break;
	case RX_STATUS:
		g->rx_status &= ~value;
		break;
	case RX_BASE:
		if ((g->control & CONTROL_RECEIVE) == 0U) {
			g->rx_base[0] = value & ~3U;
			g->rx_next = 0U;
		}
		break;
	case TX_BASE:
		g->tx_base[0] = value & ~3U;
		g->tx_next = 0U;
		break;
	case INTERRUPTS:
		g->interrupts &= ~value;
		update_irq(g);
		break;
	case INT_ENABLE:
		g->mask &= ~value;
		break;
	case INT_DISABLE:
		g->mask |= value & INT_ALL;
		break;
	case MANAGEMENT:
		manage(g, value);
		break;
	default:
		break;
	}
}

static std_bool access_is_valid(const CadenceGem *g, uint64 address, uint32 size)
{
	return ((address >= g->base) && ((address - g->base) < g->size) && (size == 4U) &&
	        (((address - g->base) % 4U) == 0U)) ? TRUE : FALSE;
}

static sint32 cadence_gem_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	CadenceGem *g = instance;

	if ((value == NULL) || !access_is_valid(g, address, size)) {
		return -1;
	}
	*value = read_register(g, (uint32)(address - g->base));
	return 0;
}

static sint32 cadence_gem_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	CadenceGem *g = instance;
	std_bool level = g->irq_level;

	if (!access_is_valid(g, address, size)) {
		return -1;
	}
	write_register(g, (uint32)(address - g->base), (uint32)value);
	if (g->irq_level != level) {
		g->target_ops->end_batch(g->target);
	}
	return 0;
}

static const AthrillDeviceMmioOps cadence_gem_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), cadence_gem_read, cadence_gem_write
};

static sint32 cadence_gem_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	CadenceGem *g = instance;

	if (g->link == NULL) {
		result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
		return 0;
	}
	if (clock >= g->next_poll) {
		g->next_poll = clock + g->poll_clocks;
		ethernet_phy_set_cable(&g->phy, ethernet_link_is_up(g->link));
		if ((g->control & CONTROL_RECEIVE) != 0U) {
			receive(g);
		} else {
			drop_frames(g);
		}
	}
	result->next_event_interval = g->next_poll - clock;
	return 0;
}

static sint32 cadence_gem_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	AthrillClockRate rate;
	CadenceGem *g;

	if ((ops == NULL) || (ops->irq_set == NULL) || (ops->end_batch == NULL) || (ops->memory_read == NULL) ||
	    (ops->memory_write == NULL) || (ops->time_frequency_hz == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	g = calloc(1U, sizeof(*g));
	if (g == NULL) {
		return -1;
	}
	g->target_ops = ops;
	g->target = args->target;
	g->node = node;
	if ((node->ops->get_reg(node->context, 0U, &g->base, &g->size) != 0) || (g->size < WINDOW)) {
		fprintf(stderr, "%s: needs a reg of at least 0x1000 bytes\n", node->path);
		free(g);
		return -1;
	}
	if (node->ops->get_u32(node->context, "athrill,phy-address", 0U, &g->phy_address) != 0) {
		g->phy_address = 1U;
	}
	if (node->ops->get_u32(node->context, "athrill,phy-id", 0U, &g->phy.id) != 0) {
		g->phy.id = 0x600D84A2U;	/* BCM54213PE */
	}
	if (g->phy_address > 31U) {
		fprintf(stderr, "%s: athrill,phy-address is above 31\n", node->path);
		free(g);
		return -1;
	}
	rate.hz = ops->time_frequency_hz(args->target);
	g->poll_clocks = athrill_clocks_of_counts(rate, 1U, POLLS_A_SECOND);
	if (g->poll_clocks == 0U) {
		g->poll_clocks = 1U;
	}
	*instance = g;
	return 0;
}

static void cadence_gem_destroy(void *instance)
{
	CadenceGem *g = instance;

	ethernet_link_close(g->link);
	free(g);
}

/* The cable of the configuration; -1 when it cannot be plugged in */
static sint32 plug_in(CadenceGem *g)
{
	const char *text = NULL;
	char *end = NULL;
	unsigned long port;

	if ((g->target_ops->host_value == NULL) || (g->target_ops->host_value(g->target, TCP_PORT_KEY, &text) != 0)) {
		return 0;
	}
	if (g->resources != NULL) {
		fprintf(stderr, "WARNING: %s: ignoring " TCP_PORT_KEY " on a bus\n", g->node->path);
		return 0;
	}
	port = strtoul(text, &end, 10);
	if ((end == text) || (*end != '\0') || (port == 0U) || (port > 65535U)) {
		fprintf(stderr, "%s: " TCP_PORT_KEY " is not a port\n", g->node->path);
		return -1;
	}
	g->link = ethernet_link_open((uint32)port);
	return (g->link != NULL) ? 0 : -1;
}

static sint32 cadence_gem_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	CadenceGem *g = instance;
	const AthrillDeviceResourceOps *ops = args->resources;

	if (ops->get_interrupt(args->context, NULL, 0U, &g->irq) != 0) {
		return -1;
	}
	if ((ops->struct_size >= offsetof(AthrillDeviceResourceOps, bus_bits_per_second) + sizeof(ops->bus_bits_per_second)) &&
	    (ops->bus_connect != NULL)) {
		sint32 connected = ops->bus_connect(args->context, ATHRILL_DEVICE_BUS_ETHERNET, &bus_listener, g);

		if (connected < 0) {
			return -1;
		}
		if (connected == 1) {
			if ((ops->bus_bits_per_second == NULL) || (g->target_ops->time_now == NULL)) {
				return -1;
			}
			g->bits_per_second = ops->bus_bits_per_second(args->context);
			if (g->bits_per_second == 0U) {
				return -1;
			}
			g->resources = ops;
			g->context = args->context;
		}
	}
	return plug_in(g);
}

static sint32 cadence_gem_reset(void *instance)
{
	CadenceGem *g = instance;
	uint32 i;

	g->control = 0U;
	g->config = 0x00280000U;
	g->dma = 0x00020784U;
	g->tx_status = 0U;
	g->rx_status = 0U;
	g->interrupts = 0U;
	g->mask = INT_ALL;
	g->management = 0U;
	memset(g->rx_base, 0, sizeof(g->rx_base));
	memset(g->tx_base, 0, sizeof(g->tx_base));
	g->rx_next = 0U;
	g->tx_next = 0U;
	memset(g->hash, 0, sizeof(g->hash));
	memset(g->address, 0, sizeof(g->address));
	memset(g->address_used, 0, sizeof(g->address_used));
	for (i = 0U; i < KEPT; i++) {
		g->kept[i] = kept_registers[i].value;
	}
	g->tx_frames = 0U;
	g->tx_bytes = 0U;
	g->rx_frames = 0U;
	g->rx_bytes = 0U;
	g->no_buffer = 0U;
	g->next_poll = 0U;
	g->held = 0U;
	if (g->resources != NULL) {
		g->phy.cable = TRUE;
	}
	ethernet_phy_reset(&g->phy);
	tell_bus(g);
	g->irq_level = FALSE;
	(void)g->target_ops->irq_set(g->target, g->irq, FALSE);
	return 0;
}

/* A new connection after a restore: the PHY sees that the cable was pulled, and plugged in when a client comes. */
static void cadence_gem_ask(void *instance, const AthrillStateIo *io)
{
	const CadenceGem *g = instance;

	if (g->link != NULL) {
		io->outside(io->context, "Ethernet over TCP", TCP_PORT_KEY);
	}
}

static void cadence_gem_fields(void *instance, const AthrillStateIo *io)
{
	CadenceGem *g = instance;
	uint32 held;
	uint32 i;

	ATHRILL_STATE_BOOL(io, g, irq_level);
	ATHRILL_STATE_U32(io, g, control, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, config, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, dma, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, tx_status, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, rx_status, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, interrupts, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, mask, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, management, UINT32_MAX);
	for (i = 0U; i < 2U; i++) {
		ATHRILL_STATE_U32(io, g, rx_base[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, tx_base[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, hash[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, g, rx_next, UINT32_MAX);
	ATHRILL_STATE_U32(io, g, tx_next, UINT32_MAX);
	for (i = 0U; i < (2U * ADDRESSES); i++) {
		ATHRILL_STATE_U32(io, g, address[i], UINT32_MAX);
	}
	for (i = 0U; i < ADDRESSES; i++) {
		ATHRILL_STATE_BOOL(io, g, address_used[i]);
	}
	for (i = 0U; i < KEPT; i++) {
		ATHRILL_STATE_U32(io, g, kept[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, g, tx_frames, UINT32_MAX);
	ATHRILL_STATE_U64(io, g, tx_bytes);
	ATHRILL_STATE_U32(io, g, rx_frames, UINT32_MAX);
	ATHRILL_STATE_U64(io, g, rx_bytes);
	ATHRILL_STATE_U32(io, g, no_buffer, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, g, told_not_there);
	ATHRILL_STATE_U64(io, g, next_poll);
	held = ATHRILL_STATE_U32(io, g, held, ETHERNET_FRAME_MAX);
	io->bytes(io->context, "held_frame", g->held_frame, held);
	ethernet_phy_state(&g->phy, io);
}

static const AthrillDeviceStateOps cadence_gem_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "cdns,gem", 1, cadence_gem_ask, cadence_gem_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_cadence_gem_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "cadence-gem", "1", NULL,
	cadence_gem_create, cadence_gem_destroy, &cadence_gem_mmio, NULL, NULL, NULL,
	cadence_gem_connect, cadence_gem_reset, cadence_gem_tick, NULL, NULL, &cadence_gem_state
};
