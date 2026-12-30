/*
 * A network card (virtio,mmio): the device 1 of OASIS's "Virtual I/O Device
 * (VIRTIO) Version 1.2", with the registers of its section 4.2 (version 2, not
 * the legacy ones) and split virtqueues (2.7). Linux and others have a driver.
 *
 *   reg, interrupts
 *   local-mac-address = [02 00 00 00 00 01]   optional, this is the default
 *
 * Queue 0 receives and queue 1 transmits. The cable is a TCP connection
 * (ethernet_link.h) on DEVICE_CONFIG_ETHERNET_TCP_PORT. The link is up while a
 * client is connected; without the key it is always down.
 *
 * A frame is sent when the driver notifies the queue. Received ones are taken
 * from the link every 100 us of the virtual clock, as long as there are buffers;
 * when they come from outside depends on the host's time. So runs with a client
 * are not the same as each other, and runs without one are.
 *
 * On an Ethernet bus (athrill,bus) the link is always up and the TCP port
 * is ignored. A notify books the frame at the speed of the bus. The time
 * includes the preamble, padding, check sequence and gap. At arrival the
 * driver must be ready and have a buffer free, or the frame is lost.
 *
 * Left out: checksums and segmentation by the device, merged buffers, indirect
 * descriptors, the control queue. The driver sees that they are not offered.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "models.h"
#include "virtio_mmio.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NETWORK_CARD 1U
#define FEATURE_MAC (1ULL << 5)
#define FEATURE_STATUS (1ULL << 16)
#define FEATURES (FEATURE_MAC | FEATURE_STATUS | FEATURE_VERSION_1)

#define QUEUES 2U
#define RECEIVE 0U
#define TRANSMIT 1U

#define MAC_SIZE 6U
#define CONFIG_SIZE 8U			/* the MAC address and the link's status */
#define HEADER_SIZE 12U
#define HEADER_NUM_BUFFERS 10U
#define PACKET_MAX (HEADER_SIZE + ETHERNET_FRAME_MAX)
#define POLLS_A_SECOND 10000U
#define TCP_PORT_KEY "DEVICE_CONFIG_ETHERNET_TCP_PORT"

typedef struct {
	VirtioMmio mmio;
	EthernetLink *link;		/* TCP only */
	const AthrillDeviceResourceOps *resources;	/* on a bus only */
	void *context;
	uint64 bits_per_second;
	uint64 lost;
	std_bool link_up;		/* as the driver knows it */
	uint8 mac[MAC_SIZE];
	uint64 next_poll;
	uint64 poll_clocks;
	VirtioQueue queues[QUEUES];
	uint8 packet[PACKET_MAX + 1U];	/* one more: a frame that is too long stays so */
} VirtioNet;

static void working_changed(VirtioMmio *mmio, std_bool working)
{
	VirtioNet *n = (VirtioNet *)mmio;

	if (n->resources != NULL) {
		n->resources->bus_set_state(n->context, working ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

/*
 * Copies between n->packet and the descriptors from `head` on: out of the memory
 * (writes FALSE) all that they have and that has room, the size is the result; or
 * into it `size` bytes. -1 when the descriptors are wrong or too small.
 */
static sint32 copy_buffer(VirtioNet *n, const VirtioQueue *q, uint16 head, std_bool writes, uint32 size)
{
	uint16 index = head;
	uint32 done = 0U;
	uint32 i;

	for (i = 0U; i < q->num; i++) {
		VirtioDescriptor d;
		uint32 part;

		if ((virtio_read_descriptor(&n->mmio, q, index, &d) != 0) || (((d.flags & DESC_WRITE) != 0U) != (writes != FALSE))) {
			return -1;
		}
		part = (d.length < (size - done)) ? d.length : (size - done);
		if ((part != 0U) &&
		    ((writes ? n->mmio.target_ops->memory_write(n->mmio.target, d.address, &n->packet[done], part)
		             : n->mmio.target_ops->memory_read(n->mmio.target, d.address, &n->packet[done], part)) != 0)) {
			return -1;
		}
		done += part;
		if ((d.flags & DESC_NEXT) == 0U) {
			return (writes && (done != size)) ? -1 : (sint32)done;
		}
		index = d.next;
	}
	return -1;		/* a circle */
}

/* Only the time on the line includes padding, preamble, check sequence and gap. */
static void bus_submit(VirtioNet *n, uint32 size)
{
	AthrillDeviceBusFrame frame = {0};
	AthrillClockRate rate = { n->mmio.target_ops->time_frequency_hz(n->mmio.target) };
	uint64 bytes = 8U + ((size < 60U) ? 60U : size) + 4U + 12U;
	uint64 clocks = athrill_clocks_of_counts_up(rate, bytes * 8U, n->bits_per_second);

	frame.data = &n->packet[HEADER_SIZE];
	frame.size = size;
	(void)n->resources->bus_submit(n->context, n->mmio.target_ops->time_now(n->mmio.target),
		(clocks != 0U) ? clocks : 1U, &frame);
}

static void transmit(VirtioNet *n)
{
	VirtioQueue *q = &n->queues[TRANSMIT];
	uint16 head;

	while (virtio_is_working(&n->mmio) && q->ready) {
		sint32 found = virtio_next_buffer(&n->mmio, q, &head);
		sint32 size;

		if (found == 0) {
			return;
		}
		size = (found < 0) ? -1 : copy_buffer(n, q, head, FALSE,
			(n->resources != NULL) ? sizeof(n->packet) : PACKET_MAX);
		if ((size < (sint32)HEADER_SIZE) || (virtio_return_buffer(&n->mmio, q, head, 0U) != 0)) {
			virtio_need_reset(&n->mmio, "a wrong buffer to transmit");
			return;
		}
		if (n->resources != NULL) {
			bus_submit(n, (uint32)size - HEADER_SIZE);
		}
		else if (n->link != NULL) {
			ethernet_link_send(n->link, &n->packet[HEADER_SIZE], (uint32)size - HEADER_SIZE);
		}
	}
}

/* Give the driver the frame in n->packet with its header. */
static sint32 deliver(VirtioNet *n, uint16 head, uint32 size)
{
	VirtioQueue *q = &n->queues[RECEIVE];

	size += HEADER_SIZE;
	memset(n->packet, 0, HEADER_SIZE);
	n->packet[HEADER_NUM_BUFFERS] = 1U;
	if ((copy_buffer(n, q, head, TRUE, size) < 0) || (virtio_return_buffer(&n->mmio, q, head, size) != 0)) {
		virtio_need_reset(&n->mmio, "a wrong buffer to receive");
		return -1;
	}
	return 0;
}

static void receive(VirtioNet *n)
{
	VirtioQueue *q = &n->queues[RECEIVE];
	uint16 head;

	while (virtio_is_working(&n->mmio) && q->ready) {
		sint32 found = virtio_next_buffer(&n->mmio, q, &head);
		uint32 size;

		if (found == 0) {
			return;
		}
		size = (found < 0) ? 0U : ethernet_link_receive(n->link, &n->packet[HEADER_SIZE]);
		if ((found > 0) && (size == 0U)) {
			return;
		}
		if (found < 0) {
			virtio_need_reset(&n->mmio, "a wrong buffer to receive");
			return;
		}
		if (deliver(n, head, size) != 0) {
			return;
		}
	}
}

/* The driver may have reset since the frame started. A frame cannot wait for a buffer here. */
static void bus_received(void *instance, uint64 clock, const AthrillDeviceBusFrame *frame)
{
	VirtioNet *n = instance;
	VirtioQueue *q = &n->queues[RECEIVE];
	uint16 head;
	sint32 found = 0;

	(void)clock;
	if (virtio_is_working(&n->mmio) && q->ready && (frame->size <= ETHERNET_FRAME_MAX)) {
		found = virtio_next_buffer(&n->mmio, q, &head);
	}
	if (found == 0) {
		if (n->lost == 0U) {
			fprintf(stderr, "WARNING: %s: lost a frame (driver not ready, no buffer or too large)\n",
				n->mmio.node->path);
		}
		n->lost++;
		return;
	}
	if (found < 0) {
		virtio_need_reset(&n->mmio, "a wrong buffer to receive");
		return;
	}
	memcpy(&n->packet[HEADER_SIZE], frame->data, frame->size);
	(void)deliver(n, head, frame->size);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), bus_received, NULL
};

/* Frames that come while nobody listens are lost. */
static void drop_frames(VirtioNet *n)
{
	while (ethernet_link_receive(n->link, &n->packet[HEADER_SIZE]) != 0U) {
	}
}

static void watch_link(VirtioNet *n)
{
	std_bool up = ethernet_link_is_up(n->link);

	if (up == n->link_up) {
		return;
	}
	n->link_up = up;
	n->mmio.generation++;
	if ((n->mmio.status & STATUS_DRIVER_OK) != 0U) {
		virtio_interrupt(&n->mmio, INT_CONFIG_CHANGE);
	}
}

static void notify(VirtioMmio *mmio, uint32 queue)
{
	if (queue == TRANSMIT) {
		transmit((VirtioNet *)mmio);
	}
}

static uint8 read_config(const VirtioMmio *mmio, uint32 index)
{
	const VirtioNet *n = (const VirtioNet *)mmio;

	if (index < MAC_SIZE) {
		return n->mac[index];
	}
	return ((index == MAC_SIZE) && n->link_up) ? 1U : 0U;
}

static sint32 virtio_net_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	VirtioNet *n = instance;

	if (n->link == NULL) {
		result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
		return 0;
	}
	if (clock >= n->next_poll) {
		n->next_poll = clock + n->poll_clocks;
		watch_link(n);
		if ((n->mmio.status & STATUS_DRIVER_OK) != 0U) {
			receive(n);
		} else {
			drop_frames(n);
		}
	}
	result->next_event_interval = n->next_poll - clock;
	return 0;
}

static sint32 virtio_net_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	static const uint8 default_mac[MAC_SIZE] = { 0x02U, 0U, 0U, 0U, 0U, 1U };
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	const void *mac;
	uint32 mac_size;
	AthrillClockRate rate;
	VirtioNet *n;

	if ((ops == NULL) || (ops->time_frequency_hz == NULL)) {
		return -1;
	}
	n = calloc(1U, sizeof(*n));
	if (n == NULL) {
		return -1;
	}
	n->mmio.device_id = NETWORK_CARD;
	n->mmio.features = FEATURES;
	n->mmio.queues = n->queues;
	n->mmio.queue_count = QUEUES;
	n->mmio.read_config = read_config;
	n->mmio.notify = notify;
	n->mmio.working_changed = working_changed;
	memcpy(n->mac, default_mac, MAC_SIZE);
	if (virtio_mmio_init(&n->mmio, args) != 0) {
		free(n);
		return -1;
	}
	if (node->ops->get_property(node->context, "local-mac-address", &mac, &mac_size) == 0) {
		if ((mac_size != MAC_SIZE) || ((((const uint8 *)mac)[0] & 1U) != 0U)) {
			fprintf(stderr, "%s: local-mac-address needs 6 bytes, and not those of a group\n", node->path);
			free(n);
			return -1;
		}
		memcpy(n->mac, mac, MAC_SIZE);
	}
	rate.hz = ops->time_frequency_hz(args->target);
	n->poll_clocks = athrill_clocks_of_counts(rate, 1U, POLLS_A_SECOND);
	if (n->poll_clocks == 0U) {
		n->poll_clocks = 1U;
	}
	*instance = n;
	return 0;
}

static void virtio_net_destroy(void *instance)
{
	VirtioNet *n = instance;

	if (n->lost != 0U) {
		fprintf(stderr, "INFO: %s: lost %llu frames on the bus\n", n->mmio.node->path, (unsigned long long)n->lost);
	}
	ethernet_link_close(n->link);
	free(n);
}

/* The cable of the configuration; -1 when it cannot be plugged in */
static sint32 plug_in(VirtioNet *n)
{
	const char *text = NULL;
	char *end = NULL;
	unsigned long port;

	if ((n->mmio.target_ops->host_value == NULL) ||
	    (n->mmio.target_ops->host_value(n->mmio.target, TCP_PORT_KEY, &text) != 0)) {
		return 0;
	}
	if (n->resources != NULL) {
		fprintf(stderr, "WARNING: %s: ignoring DEVICE_CONFIG_ETHERNET_TCP_PORT on a bus\n", n->mmio.node->path);
		return 0;
	}
	port = strtoul(text, &end, 10);
	if ((end == text) || (*end != '\0') || (port == 0U) || (port > 65535U)) {
		fprintf(stderr, "%s: DEVICE_CONFIG_ETHERNET_TCP_PORT is not a port\n", n->mmio.node->path);
		return -1;
	}
	n->link = ethernet_link_open((uint32)port);
	return (n->link != NULL) ? 0 : -1;
}

static sint32 virtio_net_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	VirtioNet *n = instance;
	const AthrillDeviceResourceOps *ops = args->resources;

	if (virtio_mmio_connect(&n->mmio, args) != 0) {
		return -1;
	}
	if ((ops->struct_size >= offsetof(AthrillDeviceResourceOps, bus_bits_per_second) +
	     sizeof(ops->bus_bits_per_second)) && (ops->bus_connect != NULL)) {
		sint32 connected = ops->bus_connect(args->context, ATHRILL_DEVICE_BUS_ETHERNET, &bus_listener, n);

		if (connected < 0) {
			return -1;
		}
		if (connected == 1) {
			if ((ops->bus_bits_per_second == NULL) || (n->mmio.target_ops->time_now == NULL)) {
				return -1;
			}
			n->bits_per_second = ops->bus_bits_per_second(args->context);
			if (n->bits_per_second == 0U) {
				return -1;
			}
			n->resources = ops;
			n->context = args->context;
			n->link_up = TRUE;
		}
	}
	return plug_in(n);
}

static sint32 virtio_net_reset(void *instance)
{
	VirtioNet *n = instance;

	virtio_mmio_reset(&n->mmio);
	n->link_up = (n->resources != NULL) ? TRUE : FALSE;
	n->next_poll = 0U;
	return 0;
}

/* A new connection after a restore: the driver sees that the cable was pulled, and plugged in when a client comes. */
static void virtio_net_ask(void *instance, const AthrillStateIo *io)
{
	const VirtioNet *n = instance;

	if (n->link != NULL) {
		io->outside(io->context, "Ethernet over TCP", TCP_PORT_KEY);
	}
}

static void virtio_net_fields(void *instance, const AthrillStateIo *io)
{
	VirtioNet *n = instance;

	virtio_mmio_state(&n->mmio, io);
	ATHRILL_STATE_BOOL(io, n, link_up);
	ATHRILL_STATE_U64(io, n, next_poll);
	ATHRILL_STATE_U64(io, n, lost);
}

static const AthrillDeviceStateOps virtio_net_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "virtio,mmio-net", 1, virtio_net_ask, virtio_net_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_virtio_net_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "virtio-net", "1", NULL,
	virtio_net_create, virtio_net_destroy, &virtio_mmio_ops, NULL, NULL, NULL,
	virtio_net_connect, virtio_net_reset, virtio_net_tick, NULL, NULL, &virtio_net_state
};
