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
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REGISTERS_SIZE 0x200U
#define MAGIC_VALUE 0x000U
#define VERSION 0x004U
#define DEVICE_ID 0x008U
#define VENDOR_ID 0x00CU
#define DEVICE_FEATURES 0x010U
#define DEVICE_FEATURES_SEL 0x014U
#define DRIVER_FEATURES 0x020U
#define DRIVER_FEATURES_SEL 0x024U
#define QUEUE_SEL 0x030U
#define QUEUE_NUM_MAX 0x034U
#define QUEUE_NUM 0x038U
#define QUEUE_READY 0x044U
#define QUEUE_NOTIFY 0x050U
#define INTERRUPT_STATUS 0x060U
#define INTERRUPT_ACK 0x064U
#define STATUS 0x070U
#define QUEUE_DESC_LOW 0x080U
#define QUEUE_DESC_HIGH 0x084U
#define QUEUE_DRIVER_LOW 0x090U
#define QUEUE_DRIVER_HIGH 0x094U
#define QUEUE_DEVICE_LOW 0x0A0U
#define QUEUE_DEVICE_HIGH 0x0A4U
#define CONFIG_GENERATION 0x0FCU
#define CONFIG 0x100U

#define MAGIC 0x74726976U		/* "virt" */
#define NETWORK_CARD 1U
#define VENDOR 0x52485441U		/* "ATHR" */

#define FEATURE_MAC (1ULL << 5)
#define FEATURE_STATUS (1ULL << 16)
#define FEATURE_VERSION_1 (1ULL << 32)
#define FEATURES (FEATURE_MAC | FEATURE_STATUS | FEATURE_VERSION_1)

#define STATUS_DRIVER_OK 4U
#define STATUS_FEATURES_OK 8U
#define STATUS_NEEDS_RESET 64U

#define INT_USED_BUFFER 1U
#define INT_CONFIG_CHANGE 2U

#define DESC_SIZE 16U
#define DESC_NEXT 1U
#define DESC_WRITE 2U
#define DESC_INDIRECT 4U
#define DRIVER_NO_INTERRUPT 1U

#define QUEUES 2U
#define RECEIVE 0U
#define TRANSMIT 1U
#define QUEUE_MAX 256U

#define MAC_SIZE 6U
#define CONFIG_SIZE 8U			/* the MAC address and the link's status */
#define HEADER_SIZE 12U
#define HEADER_NUM_BUFFERS 10U
#define PACKET_MAX (HEADER_SIZE + ETHERNET_FRAME_MAX)
#define POLLS_A_SECOND 10000U

typedef struct {
	uint32 num;
	std_bool ready;
	uint64 desc;
	uint64 driver;			/* the available ring */
	uint64 device;			/* the used ring */
	uint16 next;			/* of the available ring */
	uint16 used;
} Queue;

typedef struct {
	uint64 address;
	uint32 length;
	uint16 flags;
	uint16 next;
} Descriptor;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	EthernetLink *link;		/* TCP only */
	const AthrillDeviceResourceOps *resources;	/* on a bus only */
	void *context;
	uint64 bits_per_second;
	uint64 lost;
	std_bool link_up;		/* as the driver knows it */
	uint8 mac[MAC_SIZE];
	uint32 device_features_sel;
	uint32 driver_features_sel;
	uint64 driver_features;
	uint32 queue_sel;
	uint32 interrupts;
	uint32 status;
	uint32 generation;
	uint64 next_poll;
	uint64 poll_clocks;
	Queue queues[QUEUES];
	uint8 packet[PACKET_MAX + 1U];	/* one more: a frame that is too long stays so */
} VirtioNet;

static void update_irq(VirtioNet *n)
{
	std_bool level = (n->interrupts != 0U) ? TRUE : FALSE;

	if (level != n->irq_level) {
		n->irq_level = level;
		(void)n->target_ops->irq_set(n->target, n->irq, level);
	}
}

static void interrupt(VirtioNet *n, uint32 reason)
{
	n->interrupts |= reason;
	update_irq(n);
}

static std_bool is_working(const VirtioNet *n)
{
	return ((n->status & (STATUS_DRIVER_OK | STATUS_NEEDS_RESET)) == STATUS_DRIVER_OK) ? TRUE : FALSE;
}

static void set_status(VirtioNet *n, uint32 status)
{
	std_bool was_working = is_working(n);

	n->status = status;
	if ((n->resources != NULL) && (is_working(n) != was_working)) {
		n->resources->bus_set_state(n->context, is_working(n) ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

/* The driver has done what it must not: nothing goes on until it resets the device. */
static void need_reset(VirtioNet *n, const char *reason)
{
	fprintf(stderr, "%s: %s, needs a reset\n", n->node->path, reason);
	set_status(n, n->status | STATUS_NEEDS_RESET);
	interrupt(n, INT_CONFIG_CHANGE);
}

static sint32 read_memory(const VirtioNet *n, uint64 address, uint8 *data, uint32 size)
{
	return n->target_ops->memory_read(n->target, address, data, size);
}

static uint32 little_endian(const uint8 *data, uint32 size)
{
	uint32 value = 0U;
	uint32 i;

	for (i = 0U; i < size; i++) {
		value |= (uint32)data[i] << (8U * i);
	}
	return value;
}

static sint32 read_u16(const VirtioNet *n, uint64 address, uint16 *value)
{
	uint8 data[2];

	if (read_memory(n, address, data, sizeof(data)) != 0) {
		return -1;
	}
	*value = (uint16)little_endian(data, sizeof(data));
	return 0;
}

static sint32 read_descriptor(const VirtioNet *n, const Queue *q, uint16 index, Descriptor *d)
{
	uint8 data[DESC_SIZE];

	if ((index >= q->num) || (read_memory(n, q->desc + ((uint64)index * DESC_SIZE), data, sizeof(data)) != 0)) {
		return -1;
	}
	d->address = little_endian(&data[0], 4U) | ((uint64)little_endian(&data[4], 4U) << 32U);
	d->length = little_endian(&data[8], 4U);
	d->flags = (uint16)little_endian(&data[12], 2U);
	d->next = (uint16)little_endian(&data[14], 2U);
	return ((d->flags & DESC_INDIRECT) == 0U) ? 0 : -1;
}

/* The next buffer that the driver has made available; 1, 0 for none, or -1 */
static sint32 next_buffer(const VirtioNet *n, const Queue *q, uint16 *head)
{
	uint16 available;

	if (read_u16(n, q->driver + 2U, &available) != 0) {
		return -1;
	}
	if (available == q->next) {
		return 0;
	}
	return (read_u16(n, q->driver + 4U + (2U * (uint64)(q->next % q->num)), head) == 0) ? 1 : -1;
}

/* Gives the buffer back, with the number of bytes written into it. */
static sint32 return_buffer(VirtioNet *n, Queue *q, uint16 head, uint32 written)
{
	uint8 element[8] = { (uint8)head, (uint8)(head >> 8U), 0U, 0U,
		(uint8)written, (uint8)(written >> 8U), (uint8)(written >> 16U), (uint8)(written >> 24U) };
	uint8 index[2];
	uint16 flags;

	if (n->target_ops->memory_write(n->target, q->device + 4U + (8U * (uint64)(q->used % q->num)), element, sizeof(element)) != 0) {
		return -1;
	}
	q->next++;
	q->used++;
	index[0] = (uint8)q->used;
	index[1] = (uint8)(q->used >> 8U);
	if ((n->target_ops->memory_write(n->target, q->device + 2U, index, sizeof(index)) != 0) ||
	    (read_u16(n, q->driver, &flags) != 0)) {
		return -1;
	}
	if ((flags & DRIVER_NO_INTERRUPT) == 0U) {
		interrupt(n, INT_USED_BUFFER);
	}
	return 0;
}

/*
 * Copies between n->packet and the descriptors from `head` on: out of the memory
 * (writes FALSE) all that they have and that has room, the size is the result; or
 * into it `size` bytes. -1 when the descriptors are wrong or too small.
 */
static sint32 copy_buffer(VirtioNet *n, const Queue *q, uint16 head, std_bool writes, uint32 size)
{
	uint16 index = head;
	uint32 done = 0U;
	uint32 i;

	for (i = 0U; i < q->num; i++) {
		Descriptor d;
		uint32 part;

		if ((read_descriptor(n, q, index, &d) != 0) || (((d.flags & DESC_WRITE) != 0U) != (writes != FALSE))) {
			return -1;
		}
		part = (d.length < (size - done)) ? d.length : (size - done);
		if ((part != 0U) &&
		    ((writes ? n->target_ops->memory_write(n->target, d.address, &n->packet[done], part)
		             : read_memory(n, d.address, &n->packet[done], part)) != 0)) {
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
	AthrillClockRate rate = { n->target_ops->time_frequency_hz(n->target) };
	uint64 bytes = 8U + ((size < 60U) ? 60U : size) + 4U + 12U;
	uint64 clocks = athrill_clocks_of_counts_up(rate, bytes * 8U, n->bits_per_second);

	frame.data = &n->packet[HEADER_SIZE];
	frame.size = size;
	(void)n->resources->bus_submit(n->context, n->target_ops->time_now(n->target),
		(clocks != 0U) ? clocks : 1U, &frame);
}

static void transmit(VirtioNet *n)
{
	Queue *q = &n->queues[TRANSMIT];
	uint16 head;

	while (is_working(n) && q->ready) {
		sint32 found = next_buffer(n, q, &head);
		sint32 size;

		if (found == 0) {
			return;
		}
		size = (found < 0) ? -1 : copy_buffer(n, q, head, FALSE,
			(n->resources != NULL) ? sizeof(n->packet) : PACKET_MAX);
		if ((size < (sint32)HEADER_SIZE) || (return_buffer(n, q, head, 0U) != 0)) {
			need_reset(n, "a wrong buffer to transmit");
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
	Queue *q = &n->queues[RECEIVE];

	size += HEADER_SIZE;
	memset(n->packet, 0, HEADER_SIZE);
	n->packet[HEADER_NUM_BUFFERS] = 1U;
	if ((copy_buffer(n, q, head, TRUE, size) < 0) || (return_buffer(n, q, head, size) != 0)) {
		need_reset(n, "a wrong buffer to receive");
		return -1;
	}
	return 0;
}

static void receive(VirtioNet *n)
{
	Queue *q = &n->queues[RECEIVE];
	uint16 head;

	while (is_working(n) && q->ready) {
		sint32 found = next_buffer(n, q, &head);
		uint32 size;

		if (found == 0) {
			return;
		}
		size = (found < 0) ? 0U : ethernet_link_receive(n->link, &n->packet[HEADER_SIZE]);
		if ((found > 0) && (size == 0U)) {
			return;
		}
		if (found < 0) {
			need_reset(n, "a wrong buffer to receive");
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
	Queue *q = &n->queues[RECEIVE];
	uint16 head;
	sint32 found = 0;

	(void)clock;
	if (is_working(n) && q->ready && (frame->size <= ETHERNET_FRAME_MAX)) {
		found = next_buffer(n, q, &head);
	}
	if (found == 0) {
		if (n->lost == 0U) {
			fprintf(stderr, "WARNING: %s: lost a frame (driver not ready, no buffer or too large)\n",
				n->node->path);
		}
		n->lost++;
		return;
	}
	if (found < 0) {
		need_reset(n, "a wrong buffer to receive");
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
	n->generation++;
	if ((n->status & STATUS_DRIVER_OK) != 0U) {
		interrupt(n, INT_CONFIG_CHANGE);
	}
}

static void reset_device(VirtioNet *n)
{
	memset(n->queues, 0, sizeof(n->queues));
	n->device_features_sel = 0U;
	n->driver_features_sel = 0U;
	n->driver_features = 0U;
	n->queue_sel = 0U;
	n->interrupts = 0U;
	set_status(n, 0U);
	update_irq(n);
}

static void write_status(VirtioNet *n, uint32 value)
{
	if (value == 0U) {
		reset_device(n);
		return;
	}
	/* What the driver wants must have been offered; the legacy interface is not there. */
	if (((n->driver_features & ~FEATURES) != 0U) || ((n->driver_features & FEATURE_VERSION_1) == 0U)) {
		value &= ~STATUS_FEATURES_OK;
	}
	set_status(n, (value & 0xFFU) | (n->status & STATUS_NEEDS_RESET));
}

static uint32 read_register(const VirtioNet *n, uint32 offset)
{
	const Queue *q = (n->queue_sel < QUEUES) ? &n->queues[n->queue_sel] : NULL;

	switch (offset) {
	case MAGIC_VALUE:
		return MAGIC;
	case VERSION:
		return 2U;
	case DEVICE_ID:
		return NETWORK_CARD;
	case VENDOR_ID:
		return VENDOR;
	case DEVICE_FEATURES:
		return (n->device_features_sel < 2U) ? (uint32)(FEATURES >> (32U * n->device_features_sel)) : 0U;
	case QUEUE_NUM_MAX:
		return (q != NULL) ? QUEUE_MAX : 0U;
	case QUEUE_READY:
		return ((q != NULL) && q->ready) ? 1U : 0U;
	case INTERRUPT_STATUS:
		return n->interrupts;
	case STATUS:
		return n->status;
	case CONFIG_GENERATION:
		return n->generation;
	default:
		return 0U;
	}
}

static void set_half(uint64 *value, uint32 half, uint32 data)
{
	*value &= ~(0xFFFFFFFFULL << (32U * half));
	*value |= (uint64)data << (32U * half);
}

static void write_queue(VirtioNet *n, uint32 offset, uint32 value)
{
	Queue *q;

	if (n->queue_sel >= QUEUES) {
		return;
	}
	q = &n->queues[n->queue_sel];
	switch (offset) {
	case QUEUE_NUM:
		q->num = value;
		break;
	case QUEUE_READY:
		q->next = 0U;
		q->used = 0U;
		/* a power of two */
		q->ready = ((value == 1U) && (q->num != 0U) && (q->num <= QUEUE_MAX) && ((q->num & (q->num - 1U)) == 0U)) ? TRUE : FALSE;
		break;
	case QUEUE_DESC_LOW:
	case QUEUE_DESC_HIGH:
		set_half(&q->desc, (offset - QUEUE_DESC_LOW) / 4U, value);
		break;
	case QUEUE_DRIVER_LOW:
	case QUEUE_DRIVER_HIGH:
		set_half(&q->driver, (offset - QUEUE_DRIVER_LOW) / 4U, value);
		break;
	case QUEUE_DEVICE_LOW:
	case QUEUE_DEVICE_HIGH:
		set_half(&q->device, (offset - QUEUE_DEVICE_LOW) / 4U, value);
		break;
	default:
		break;
	}
}

static void write_register(VirtioNet *n, uint32 offset, uint32 value)
{
	switch (offset) {
	case DEVICE_FEATURES_SEL:
		n->device_features_sel = value;
		break;
	case DRIVER_FEATURES:
		if (n->driver_features_sel < 2U) {
			set_half(&n->driver_features, n->driver_features_sel, value);
		}
		break;
	case DRIVER_FEATURES_SEL:
		n->driver_features_sel = value;
		break;
	case QUEUE_SEL:
		n->queue_sel = value;
		break;
	case QUEUE_NOTIFY:
		if (value == TRANSMIT) {
			transmit(n);
		}
		break;
	case INTERRUPT_ACK:
		n->interrupts &= ~value;
		update_irq(n);
		break;
	case STATUS:
		write_status(n, value);
		break;
	default:
		write_queue(n, offset, value);
		break;
	}
}

static uint8 read_config(const VirtioNet *n, uint32 index)
{
	if (index < MAC_SIZE) {
		return n->mac[index];
	}
	return ((index == MAC_SIZE) && n->link_up) ? 1U : 0U;
}

/* The registers have 32 bits, the configuration any naturally aligned size. */
static std_bool access_is_valid(const VirtioNet *n, uint64 address, uint32 size)
{
	uint64 offset = address - n->base;

	if ((address < n->base) || (offset >= REGISTERS_SIZE) || ((offset % size) != 0U)) {
		return FALSE;
	}
	return (offset < CONFIG) ? (size == 4U) : ((size == 1U) || (size == 2U) || (size == 4U));
}

static sint32 virtio_net_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	VirtioNet *n = instance;
	uint32 offset = (uint32)(address - n->base);
	uint32 i;

	if ((result == NULL) || (size == 0U) || !access_is_valid(n, address, size)) {
		return -1;
	}
	if (offset < CONFIG) {
		*result = read_register(n, offset);
		return 0;
	}
	*result = 0U;
	for (i = 0U; i < size; i++) {
		*result |= (uint64)read_config(n, offset - CONFIG + i) << (8U * i);
	}
	return 0;
}

static sint32 virtio_net_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	VirtioNet *n = instance;
	uint32 offset = (uint32)(address - n->base);

	if ((size == 0U) || !access_is_valid(n, address, size)) {
		return -1;
	}
	if (offset < CONFIG) {			/* the driver cannot write the configuration */
		write_register(n, offset, (uint32)data);
		n->target_ops->end_batch(n->target);
	}
	return 0;
}

static const AthrillDeviceMmioOps virtio_net_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), virtio_net_read, virtio_net_write
};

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
		if ((n->status & STATUS_DRIVER_OK) != 0U) {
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
	uint64 size;
	AthrillClockRate rate;
	VirtioNet *n;

	if ((ops == NULL) || (ops->time_frequency_hz == NULL) || (ops->irq_set == NULL) || (ops->end_batch == NULL) ||
	    (ops->memory_read == NULL) || (ops->memory_write == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	n = calloc(1U, sizeof(*n));
	if (n == NULL) {
		return -1;
	}
	n->target_ops = ops;
	n->target = args->target;
	n->node = node;
	memcpy(n->mac, default_mac, MAC_SIZE);
	if ((node->ops->get_reg(node->context, 0U, &n->base, &size) != 0) || (size < REGISTERS_SIZE)) {
		fprintf(stderr, "%s: needs a reg of at least 0x200 bytes\n", node->path);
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
		fprintf(stderr, "INFO: %s: lost %llu frames on the bus\n", n->node->path, (unsigned long long)n->lost);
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

	if ((n->target_ops->host_value == NULL) ||
	    (n->target_ops->host_value(n->target, "DEVICE_CONFIG_ETHERNET_TCP_PORT", &text) != 0)) {
		return 0;
	}
	if (n->resources != NULL) {
		fprintf(stderr, "WARNING: %s: ignoring DEVICE_CONFIG_ETHERNET_TCP_PORT on a bus\n", n->node->path);
		return 0;
	}
	port = strtoul(text, &end, 10);
	if ((end == text) || (*end != '\0') || (port == 0U) || (port > 65535U)) {
		fprintf(stderr, "%s: DEVICE_CONFIG_ETHERNET_TCP_PORT is not a port\n", n->node->path);
		return -1;
	}
	n->link = ethernet_link_open((uint32)port);
	return (n->link != NULL) ? 0 : -1;
}

static sint32 virtio_net_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	VirtioNet *n = instance;
	const AthrillDeviceResourceOps *ops = args->resources;

	if (ops->get_interrupt(args->context, NULL, 0U, &n->irq) != 0) {
		return -1;
	}
	if ((ops->struct_size >= offsetof(AthrillDeviceResourceOps, bus_bits_per_second) +
	     sizeof(ops->bus_bits_per_second)) && (ops->bus_connect != NULL)) {
		sint32 connected = ops->bus_connect(args->context, ATHRILL_DEVICE_BUS_ETHERNET, &bus_listener, n);

		if (connected < 0) {
			return -1;
		}
		if (connected == 1) {
			if ((ops->bus_bits_per_second == NULL) || (n->target_ops->time_now == NULL)) {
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

	reset_device(n);
	n->irq_level = FALSE;
	(void)n->target_ops->irq_set(n->target, n->irq, FALSE);
	n->link_up = (n->resources != NULL) ? TRUE : FALSE;
	n->generation = 0U;
	n->next_poll = 0U;
	return 0;
}

const AthrillDeviceModelOps athrill_device_virtio_net_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "virtio-net", "1", NULL,
	virtio_net_create, virtio_net_destroy, &virtio_net_mmio, NULL, NULL, NULL,
	virtio_net_connect, virtio_net_reset, virtio_net_tick
};
