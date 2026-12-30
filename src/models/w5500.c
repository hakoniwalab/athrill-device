/*
 * WIZnet's W5500, an Ethernet chip on SPI, as documented in its data sheet
 * (version 1.1.0), as far as a driver uses it that has its own TCP/IP: socket 0
 * in the MACRAW mode, which sends and receives whole Ethernet frames.
 *
 *   reg, int-gpios          INTn, low while there is an interrupt
 *
 * The cable is a TCP connection (ethernet_link.h) on
 * DEVICE_CONFIG_W5500_TCP_PORT; the link in PHYCFGR is up while a client is
 * connected, and without the key it is always down.
 *
 * A frame is sent as soon as the driver commands it. Received ones are taken from
 * the link every 100 us of the virtual clock as long as the buffer has room; when
 * they come from outside depends on the host's time. So runs with a client are
 * not the same as each other, and runs without one are.
 *
 * Left out: the TCP/IP of the chip (a message tells when a socket is opened in
 * another mode), the PPPoE, ping block and wake-up functions, and the times that
 * the chip takes.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* A frame on SPI: the address (2 bytes), the control byte, and the data */
#define HEADER_BYTES 3U
#define CONTROL_WRITE 0x04U
#define CONTROL_LENGTH 0x03U		/* 0: until the chip is deselected; else 1, 2 or 4 bytes */
#define CONTROL_BLOCK_SHIFT 3U

/* The blocks: the common registers, and for each socket its registers and buffers */
#define SOCKETS 8U
#define BLOCK_COMMON 0U
#define BLOCK_KIND(block) ((block) & 3U)
#define BLOCK_SOCKET(block) ((block) >> 2)
#define KIND_REGISTERS 1U
#define KIND_TX 2U
#define KIND_RX 3U

#define COMMON_REGISTERS 0x40U
#define MR 0x00U
#define MR_RESET 0x80U
#define SHAR 0x09U			/* the MAC address */
#define IR 0x15U
#define SIR 0x17U
#define SIMR 0x18U
#define RTR 0x19U
#define RCR 0x1BU
#define PTIMER 0x1CU
#define PMRU 0x26U
#define UIPR 0x28U
#define PHYCFGR 0x2EU
#define PHYCFGR_KEPT 0xF8U
#define PHYCFGR_UP 0x07U		/* full duplex, 100 Mbit/s, linked */
#define VERSIONR 0x39U
#define VERSION 0x04U

#define SOCKET_REGISTERS 0x30U
#define SN_MR 0x00U
#define SN_CR 0x01U
#define SN_IR 0x02U
#define SN_SR 0x03U
#define SN_DHAR 0x06U
#define SN_TTL 0x16U
#define SN_RXBUF_SIZE 0x1EU
#define SN_TXBUF_SIZE 0x1FU
#define SN_TX_FSR 0x20U
#define SN_TX_RD 0x22U
#define SN_TX_WR 0x24U
#define SN_RX_RSR 0x26U
#define SN_RX_RD 0x28U
#define SN_RX_WR 0x2AU
#define SN_IMR 0x2CU
#define SN_FRAG 0x2DU

#define MODE_PROTOCOL 0x0FU
#define MODE_MACRAW 0x04U
#define MODE_MAC_FILTER 0x80U
#define MODE_NO_BROADCAST 0x40U
#define MODE_NO_MULTICAST 0x20U
#define MODE_NO_IPV6 0x10U
#define COMMAND_OPEN 0x01U
#define COMMAND_CLOSE 0x10U
#define COMMAND_SEND 0x20U
#define COMMAND_RECV 0x40U
#define STATE_CLOSED 0x00U
#define STATE_MACRAW 0x42U
#define IR_SENT 0x10U
#define IR_RECEIVED 0x04U

#define BUFFER_MAX 0x4000U
#define BUFFER_UNIT 1024U
#define LENGTH_BYTES 2U			/* before each received frame; they count themselves */
#define MAC_SIZE 6U
#define POLLS_A_SECOND 10000U
#define TCP_PORT_KEY "DEVICE_CONFIG_W5500_TCP_PORT"

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceGpioLine int_line;
	std_bool int_level;		/* of the pin */
	EthernetLink *link;
	uint64 next_poll;
	uint64 poll_clocks;
	uint8 common[COMMON_REGISTERS];
	uint8 sockets[SOCKETS][SOCKET_REGISTERS];
	uint16 rx_read;			/* SN_RX_RD as the last RECV made it valid */
	uint8 tx[BUFFER_MAX];		/* of socket 0 */
	uint8 rx[BUFFER_MAX];
	uint32 header_count;		/* of the SPI frame: bytes that have come */
	uint16 address;
	uint8 control;
	uint32 data_left;
	std_bool told_mode;
	uint8 frame[ETHERNET_FRAME_MAX];
} W5500;

static uint16 get16(const uint8 *registers, uint32 at)
{
	return (uint16)(((uint32)registers[at] << 8) | registers[at + 1U]);
}

static void set16(uint8 *registers, uint32 at, uint16 value)
{
	registers[at] = (uint8)(value >> 8);
	registers[at + 1U] = (uint8)value;
}

/* The byte of a register of 16 bits at an even address */
static uint8 byte_of16(uint32 value, uint32 at)
{
	return (uint8)(((at & 1U) != 0U) ? value : (value >> 8));
}

/* The size of a buffer of socket 0: 0, 1, 2, 4, 8 or 16 KB */
static uint32 buffer_size(const W5500 *w, uint32 size_register)
{
	uint32 size = w->sockets[0][size_register] * BUFFER_UNIT;

	return (size > BUFFER_MAX) ? BUFFER_MAX : size;
}

static uint32 received_size(const W5500 *w)
{
	return (uint16)(get16(w->sockets[0], SN_RX_WR) - w->rx_read);
}

static void update_int(W5500 *w)
{
	uint8 sockets = 0U;
	uint32 i;
	std_bool level;

	for (i = 0U; i < SOCKETS; i++) {
		if ((w->sockets[i][SN_IR] & w->sockets[i][SN_IMR]) != 0U) {
			sockets |= (uint8)(1U << i);
		}
	}
	w->common[SIR] = sockets;
	level = ((sockets & w->common[SIMR]) == 0U) ? TRUE : FALSE;
	if (level != w->int_level) {
		w->int_level = level;
		(void)w->resources->gpio_drive(w->context, w->int_line, level);
	}
}

/* The registers after a reset; the buffers keep what they had. */
static void reset_registers(W5500 *w)
{
	uint32 i;

	memset(w->common, 0, sizeof(w->common));
	memset(w->sockets, 0, sizeof(w->sockets));
	set16(w->common, RTR, 2000U);		/* of 100 us */
	w->common[RCR] = 8U;
	w->common[PTIMER] = 0x28U;
	set16(w->common, PMRU, 0xFFFFU);
	w->common[PHYCFGR] = 0xB8U;
	w->common[VERSIONR] = VERSION;
	for (i = 0U; i < SOCKETS; i++) {
		memset(&w->sockets[i][SN_DHAR], 0xFF, MAC_SIZE);
		w->sockets[i][SN_TTL] = 0x80U;
		w->sockets[i][SN_RXBUF_SIZE] = 2U;
		w->sockets[i][SN_TXBUF_SIZE] = 2U;
		w->sockets[i][SN_IMR] = 0xFFU;
		set16(w->sockets[i], SN_FRAG, 0x4000U);
	}
	w->rx_read = 0U;
	update_int(w);
}

static void open_socket(W5500 *w, uint32 socket)
{
	uint8 *s = w->sockets[socket];

	if ((socket != 0U) || ((s[SN_MR] & MODE_PROTOCOL) != MODE_MACRAW)) {
		if (!w->told_mode) {
			w->told_mode = TRUE;
			fprintf(stderr, "WARNING: %s: the socket %u is opened with the mode 0x%02x; only socket 0 with MACRAW is there\n",
				w->node->path, socket, s[SN_MR]);
		}
		return;
	}
	s[SN_SR] = STATE_MACRAW;
	set16(s, SN_TX_RD, 0U);
	set16(s, SN_TX_WR, 0U);
	set16(s, SN_RX_RD, 0U);
	set16(s, SN_RX_WR, 0U);
	w->rx_read = 0U;
}

/* What is between the pointers of the buffer to transmit is one frame. */
static void send_frame(W5500 *w)
{
	uint8 *s = w->sockets[0];
	uint32 size = (uint16)(get16(s, SN_TX_WR) - get16(s, SN_TX_RD));
	uint32 room = buffer_size(w, SN_TXBUF_SIZE);
	uint32 i;

	if ((size > room) || (size > sizeof(w->frame))) {
		fprintf(stderr, "WARNING: %s: a frame of %u bytes is too long and is lost\n", w->node->path, size);
	} else if (w->link != NULL) {
		for (i = 0U; i < size; i++) {
			w->frame[i] = w->tx[(get16(s, SN_TX_RD) + i) % room];
		}
		ethernet_link_send(w->link, w->frame, size);
	}
	memcpy(&s[SN_TX_RD], &s[SN_TX_WR], 2U);
	s[SN_IR] |= IR_SENT;
}

/* A command is done at once: the register reads 0. */
static void execute(W5500 *w, uint32 socket, uint8 command)
{
	uint8 *s = w->sockets[socket];

	if (command == COMMAND_OPEN) {
		open_socket(w, socket);
	} else if (command == COMMAND_CLOSE) {
		s[SN_SR] = STATE_CLOSED;
	} else if (s[SN_SR] == STATE_MACRAW) {
		if (command == COMMAND_SEND) {
			send_frame(w);
		} else if (command == COMMAND_RECV) {
			w->rx_read = get16(s, SN_RX_RD);
		}
	}
	update_int(w);
}

static uint8 read_common(W5500 *w, uint32 at)
{
	if (at >= COMMON_REGISTERS) {
		return 0U;
	}
	if (at == PHYCFGR) {
		std_bool up = ((w->link != NULL) && ethernet_link_is_up(w->link)) ? TRUE : FALSE;

		return (uint8)((w->common[at] & PHYCFGR_KEPT) | (up ? PHYCFGR_UP : 0U));
	}
	return w->common[at];
}

static void write_common(W5500 *w, uint32 at, uint8 value)
{
	if ((at == MR) && ((value & MR_RESET) != 0U)) {
		reset_registers(w);
	} else if ((at < COMMON_REGISTERS) && (at != SIR) && (at != VERSIONR)) {
		w->common[at] = ((at == IR) || ((at >= UIPR) && (at < PHYCFGR))) ? 0U : value;
		update_int(w);
	}
}

static uint8 read_socket(W5500 *w, uint32 socket, uint32 at)
{
	uint8 *s = w->sockets[socket];

	if (at >= SOCKET_REGISTERS) {
		return 0U;
	}
	if ((socket == 0U) && ((at & ~1U) == SN_TX_FSR)) {
		uint32 waiting = (uint16)(get16(s, SN_TX_WR) - get16(s, SN_TX_RD));
		uint32 room = buffer_size(w, SN_TXBUF_SIZE);

		/* A frame is sent at once: only what is written for the next one takes room. */
		return byte_of16((waiting < room) ? (room - waiting) : 0U, at);
	}
	if ((socket == 0U) && ((at & ~1U) == SN_RX_RSR)) {
		return byte_of16(received_size(w), at);
	}
	return s[at];
}

static void write_socket(W5500 *w, uint32 socket, uint32 at, uint8 value)
{
	uint8 *s = w->sockets[socket];

	switch (at) {
	case SN_CR:
		execute(w, socket, value);
		break;
	case SN_IR:
		s[SN_IR] &= (uint8)~value;
		update_int(w);
		break;
	case SN_SR:
	case SN_TX_FSR:
	case SN_TX_FSR + 1U:
	case SN_TX_RD:
	case SN_TX_RD + 1U:
	case SN_RX_RSR:
	case SN_RX_RSR + 1U:
	case SN_RX_WR:
	case SN_RX_WR + 1U:
		break;			/* only for reading */
	default:
		if (at < SOCKET_REGISTERS) {
			s[at] = value;
			update_int(w);
		}
		break;
	}
}

/* A buffer of socket 0 repeats itself over all addresses; the others have none here. */
static uint8 *buffer_byte(W5500 *w, uint32 block, uint32 at)
{
	std_bool tx = (BLOCK_KIND(block) == KIND_TX) ? TRUE : FALSE;
	uint32 size = buffer_size(w, tx ? SN_TXBUF_SIZE : SN_RXBUF_SIZE);

	if ((BLOCK_SOCKET(block) != 0U) || (size == 0U)) {
		return NULL;
	}
	return tx ? &w->tx[at % size] : &w->rx[at % size];
}

/* One byte of data, to or from the address, which goes on */
static uint8 access_byte(W5500 *w, uint8 mosi)
{
	uint32 block = (uint32)w->control >> CONTROL_BLOCK_SHIFT;
	std_bool write = ((w->control & CONTROL_WRITE) != 0U) ? TRUE : FALSE;
	uint32 at = w->address;
	uint8 *byte;

	w->address++;
	if (block == BLOCK_COMMON) {
		if (!write) {
			return read_common(w, at);
		}
		write_common(w, at, mosi);
	} else if (BLOCK_KIND(block) == KIND_REGISTERS) {
		if (!write) {
			return read_socket(w, BLOCK_SOCKET(block), at);
		}
		write_socket(w, BLOCK_SOCKET(block), at, mosi);
	} else if (BLOCK_KIND(block) != 0U) {
		byte = buffer_byte(w, block, at);
		if ((byte != NULL) && !write) {
			return *byte;
		}
		if (byte != NULL) {
			*byte = mosi;
		}
	}
	return 0U;
}

static uint8 w5500_exchange(void *instance, uint8 mosi)
{
	static const uint32 lengths[] = { UINT32_MAX, 1U, 2U, 4U };
	W5500 *w = instance;

	if (w->header_count < HEADER_BYTES) {
		w->header_count++;
		if (w->header_count < HEADER_BYTES) {
			w->address = (uint16)((w->address << 8) | mosi);
		} else {
			w->control = mosi;
			w->data_left = lengths[mosi & CONTROL_LENGTH];
		}
		return w->header_count;		/* 1, 2, 3: as the chip does */
	}
	if (w->data_left == 0U) {
		return 0U;
	}
	w->data_left--;
	return access_byte(w, mosi);
}

/* Both edges of the chip select end a frame. */
static void w5500_select(void *instance, std_bool selected)
{
	W5500 *w = instance;

	(void)selected;
	w->header_count = 0U;
	w->address = 0U;
}

static const AthrillDeviceSpiPeripheralOps w5500_spi = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), w5500_select, w5500_exchange
};

/* The frame passes the filters of the socket's mode. */
static std_bool is_wanted(const W5500 *w, const uint8 *frame)
{
	static const uint8 broadcast[MAC_SIZE] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU };
	uint8 mode = w->sockets[0][SN_MR];

	if (((mode & MODE_NO_IPV6) != 0U) && (frame[12] == 0x86U) && (frame[13] == 0xDDU)) {
		return FALSE;
	}
	if (memcmp(frame, broadcast, MAC_SIZE) == 0) {
		return ((mode & MODE_NO_BROADCAST) == 0U) ? TRUE : FALSE;
	}
	if ((frame[0] & 1U) != 0U) {
		return ((mode & MODE_NO_MULTICAST) == 0U) ? TRUE : FALSE;
	}
	return (((mode & MODE_MAC_FILTER) == 0U) || (memcmp(frame, &w->common[SHAR], MAC_SIZE) == 0)) ? TRUE : FALSE;
}

static void put_received(W5500 *w, const uint8 *data, uint32 size)
{
	uint8 *s = w->sockets[0];
	uint32 room = buffer_size(w, SN_RXBUF_SIZE);
	uint16 at = get16(s, SN_RX_WR);
	uint32 i;

	for (i = 0U; i < size; i++) {
		w->rx[at % room] = data[i];
		at++;
	}
	set16(s, SN_RX_WR, at);
}

/* The frames that the link has, as long as the longest one has room. Without an open socket they are lost. */
static void receive(W5500 *w)
{
	uint8 *s = w->sockets[0];
	uint32 size;

	while ((s[SN_SR] != STATE_MACRAW) ||
	       ((received_size(w) + LENGTH_BYTES + ETHERNET_FRAME_MAX) <= buffer_size(w, SN_RXBUF_SIZE))) {
		uint8 length[LENGTH_BYTES];

		size = ethernet_link_receive(w->link, w->frame);
		if (size == 0U) {
			break;
		}
		if ((s[SN_SR] != STATE_MACRAW) || !is_wanted(w, w->frame)) {
			continue;
		}
		set16(length, 0U, (uint16)(size + LENGTH_BYTES));
		put_received(w, length, LENGTH_BYTES);
		put_received(w, w->frame, size);
		s[SN_IR] |= IR_RECEIVED;
	}
	update_int(w);
}

static sint32 w5500_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	W5500 *w = instance;

	if (w->link == NULL) {
		result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
		result->can_skip = TRUE;
		result->contract = ATHRILL_DEVICE_TICK_NONE;
		return 0;
	}
	if (clock >= w->next_poll) {
		w->next_poll = clock + w->poll_clocks;
		receive(w);
	}
	result->next_event_interval = w->next_poll - clock;
	return 0;
}

static sint32 w5500_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	AthrillClockRate rate;
	W5500 *w;

	if ((ops == NULL) || (ops->time_frequency_hz == NULL)) {
		return -1;
	}
	w = calloc(1U, sizeof(*w));
	if (w == NULL) {
		return -1;
	}
	w->node = args->node;
	w->target_ops = ops;
	w->target = args->target;
	rate.hz = ops->time_frequency_hz(args->target);
	w->poll_clocks = athrill_clocks_of_counts(rate, 1U, POLLS_A_SECOND);
	if (w->poll_clocks == 0U) {
		w->poll_clocks = 1U;
	}
	*instance = w;
	return 0;
}

static void w5500_destroy(void *instance)
{
	W5500 *w = instance;

	ethernet_link_close(w->link);
	free(w);
}

/* The cable of the configuration; -1 when it cannot be plugged in */
static sint32 plug_in(W5500 *w)
{
	static const char *const key = TCP_PORT_KEY;
	const char *text = NULL;
	char *end = NULL;
	unsigned long port;

	if ((w->target_ops->host_value == NULL) || (w->target_ops->host_value(w->target, key, &text) != 0)) {
		return 0;
	}
	port = strtoul(text, &end, 10);
	if ((end == text) || (*end != '\0') || (port == 0U) || (port > 65535U)) {
		fprintf(stderr, "%s: %s is not a port\n", w->node->path, key);
		return -1;
	}
	w->link = ethernet_link_open((uint32)port);
	return (w->link != NULL) ? 0 : -1;
}

static sint32 w5500_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	W5500 *w = instance;

	w->resources = args->resources;
	w->context = args->context;
	if (args->resources->get_gpio(args->context, "int-gpios", 0U, &w->int_line) != 0) {
		fprintf(stderr, "%s: needs int-gpios\n", w->node->path);
		return -1;
	}
	return plug_in(w);
}

static sint32 w5500_reset(void *instance)
{
	W5500 *w = instance;

	w->next_poll = 0U;
	w5500_select(w, FALSE);
	w->int_level = FALSE;		/* so that the high level is told */
	reset_registers(w);
	return 0;
}

/* A new connection after a restore: frames that wait in it are lost, as when the cable is pulled and plugged in again. */
static void w5500_ask(void *instance, const AthrillStateIo *io)
{
	const W5500 *w = instance;

	if (w->link != NULL) {
		io->outside(io->context, "Ethernet over TCP", TCP_PORT_KEY);
	}
}

static void w5500_fields(void *instance, const AthrillStateIo *io)
{
	W5500 *w = instance;

	ATHRILL_STATE_BOOL(io, w, int_level);
	ATHRILL_STATE_U64(io, w, next_poll);
	ATHRILL_STATE_BYTES(io, w, common);
	ATHRILL_STATE_BYTES(io, w, sockets);
	ATHRILL_STATE_U16(io, w, rx_read, UINT16_MAX);
	ATHRILL_STATE_BYTES(io, w, tx);
	ATHRILL_STATE_BYTES(io, w, rx);
	ATHRILL_STATE_U32(io, w, header_count, UINT32_MAX);
	ATHRILL_STATE_U16(io, w, address, UINT16_MAX);
	ATHRILL_STATE_U8(io, w, control, UINT8_MAX);
	ATHRILL_STATE_U32(io, w, data_left, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, w, told_mode);
}

static const AthrillDeviceStateOps w5500_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "wiznet,w5500", 1, w5500_ask, w5500_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_w5500_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "w5500", "1", NULL,
	w5500_create, w5500_destroy, NULL, &w5500_spi, NULL, NULL,
	w5500_connect, w5500_reset, w5500_tick, NULL, NULL, &w5500_state
};
