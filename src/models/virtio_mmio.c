/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "virtio_mmio.h"

#include <stdio.h>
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
#define VENDOR 0x52485441U		/* "ATHR" */

#define STATUS_FEATURES_OK 8U
#define STATUS_NEEDS_RESET 64U

#define INT_USED_BUFFER 1U

#define DESC_SIZE 16U
#define DESC_INDIRECT 4U
#define DRIVER_NO_INTERRUPT 1U

static void update_irq(VirtioMmio *mmio)
{
	std_bool level = (mmio->interrupts != 0U) ? TRUE : FALSE;

	if (level != mmio->irq_level) {
		mmio->irq_level = level;
		(void)mmio->target_ops->irq_set(mmio->target, mmio->irq, level);
	}
}

void virtio_interrupt(VirtioMmio *mmio, uint32 reason)
{
	mmio->interrupts |= reason;
	update_irq(mmio);
}

std_bool virtio_is_working(const VirtioMmio *mmio)
{
	return ((mmio->status & (STATUS_DRIVER_OK | STATUS_NEEDS_RESET)) == STATUS_DRIVER_OK) ? TRUE : FALSE;
}

static void set_status(VirtioMmio *mmio, uint32 status)
{
	std_bool was_working = virtio_is_working(mmio);

	mmio->status = status;
	if ((mmio->working_changed != NULL) && (virtio_is_working(mmio) != was_working)) {
		mmio->working_changed(mmio, virtio_is_working(mmio));
	}
}

/* Stop until the driver resets the device. */
void virtio_need_reset(VirtioMmio *mmio, const char *reason)
{
	fprintf(stderr, "%s: %s, needs a reset\n", mmio->node->path, reason);
	set_status(mmio, mmio->status | STATUS_NEEDS_RESET);
	virtio_interrupt(mmio, INT_CONFIG_CHANGE);
}

static sint32 read_memory(const VirtioMmio *mmio, uint64 address, uint8 *data, uint32 size)
{
	return mmio->target_ops->memory_read(mmio->target, address, data, size);
}

uint32 virtio_little_endian(const uint8 *data, uint32 size)
{
	uint32 value = 0U;
	uint32 i;

	for (i = 0U; i < size; i++) {
		value |= (uint32)data[i] << (8U * i);
	}
	return value;
}

static sint32 read_u16(const VirtioMmio *mmio, uint64 address, uint16 *value)
{
	uint8 data[2];

	if (read_memory(mmio, address, data, sizeof(data)) != 0) {
		return -1;
	}
	*value = (uint16)virtio_little_endian(data, sizeof(data));
	return 0;
}

sint32 virtio_read_descriptor(const VirtioMmio *mmio, const VirtioQueue *q, uint16 index, VirtioDescriptor *d)
{
	uint8 data[DESC_SIZE];

	if ((index >= q->num) || (read_memory(mmio, q->desc + ((uint64)index * DESC_SIZE), data, sizeof(data)) != 0)) {
		return -1;
	}
	d->address = virtio_little_endian(&data[0], 4U) | ((uint64)virtio_little_endian(&data[4], 4U) << 32U);
	d->length = virtio_little_endian(&data[8], 4U);
	d->flags = (uint16)virtio_little_endian(&data[12], 2U);
	d->next = (uint16)virtio_little_endian(&data[14], 2U);
	return ((d->flags & DESC_INDIRECT) == 0U) ? 0 : -1;
}

/* Return 1 for a buffer, 0 for none or -1 on error. */
sint32 virtio_next_buffer(const VirtioMmio *mmio, const VirtioQueue *q, uint16 *head)
{
	uint16 available;

	if (read_u16(mmio, q->driver + 2U, &available) != 0) {
		return -1;
	}
	if (available == q->next) {
		return 0;
	}
	return (read_u16(mmio, q->driver + 4U + (2U * (uint64)(q->next % q->num)), head) == 0) ? 1 : -1;
}

/* Publish the length before the index so the driver sees both. */
sint32 virtio_return_buffer(VirtioMmio *mmio, VirtioQueue *q, uint16 head, uint32 written)
{
	uint8 element[8] = { (uint8)head, (uint8)(head >> 8U), 0U, 0U,
		(uint8)written, (uint8)(written >> 8U), (uint8)(written >> 16U), (uint8)(written >> 24U) };
	uint8 index[2];
	uint16 flags;

	if (mmio->target_ops->memory_write(mmio->target, q->device + 4U + (8U * (uint64)(q->used % q->num)),
	    element, sizeof(element)) != 0) {
		return -1;
	}
	q->next++;
	q->used++;
	index[0] = (uint8)q->used;
	index[1] = (uint8)(q->used >> 8U);
	if ((mmio->target_ops->memory_write(mmio->target, q->device + 2U, index, sizeof(index)) != 0) ||
	    (read_u16(mmio, q->driver, &flags) != 0)) {
		return -1;
	}
	if ((flags & DRIVER_NO_INTERRUPT) == 0U) {
		virtio_interrupt(mmio, INT_USED_BUFFER);
	}
	return 0;
}

static void reset_device(VirtioMmio *mmio)
{
	memset(mmio->queues, 0, mmio->queue_count * sizeof(*mmio->queues));
	mmio->device_features_sel = 0U;
	mmio->driver_features_sel = 0U;
	mmio->driver_features = 0U;
	mmio->queue_sel = 0U;
	mmio->interrupts = 0U;
	set_status(mmio, 0U);
	update_irq(mmio);
}

static void write_status(VirtioMmio *mmio, uint32 value)
{
	if (value == 0U) {
		reset_device(mmio);
		return;
	}
	/* The driver must use the modern interface. */
	if (((mmio->driver_features & ~mmio->features) != 0U) || ((mmio->driver_features & FEATURE_VERSION_1) == 0U)) {
		value &= ~STATUS_FEATURES_OK;
	}
	set_status(mmio, (value & 0xFFU) | (mmio->status & STATUS_NEEDS_RESET));
}

static uint32 read_register(const VirtioMmio *mmio, uint32 offset)
{
	const VirtioQueue *q = (mmio->queue_sel < mmio->queue_count) ? &mmio->queues[mmio->queue_sel] : NULL;

	switch (offset) {
	case MAGIC_VALUE:
		return MAGIC;
	case VERSION:
		return 2U;
	case DEVICE_ID:
		return mmio->device_id;
	case VENDOR_ID:
		return VENDOR;
	case DEVICE_FEATURES:
		return (mmio->device_features_sel < 2U) ? (uint32)(mmio->features >> (32U * mmio->device_features_sel)) : 0U;
	case QUEUE_NUM_MAX:
		return (q != NULL) ? QUEUE_MAX : 0U;
	case QUEUE_READY:
		return ((q != NULL) && q->ready) ? 1U : 0U;
	case INTERRUPT_STATUS:
		return mmio->interrupts;
	case STATUS:
		return mmio->status;
	case CONFIG_GENERATION:
		return mmio->generation;
	default:
		return 0U;
	}
}

static void set_half(uint64 *value, uint32 half, uint32 data)
{
	*value &= ~(0xFFFFFFFFULL << (32U * half));
	*value |= (uint64)data << (32U * half);
}

static void write_queue(VirtioMmio *mmio, uint32 offset, uint32 value)
{
	VirtioQueue *q;

	if (mmio->queue_sel >= mmio->queue_count) {
		return;
	}
	q = &mmio->queues[mmio->queue_sel];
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

static void write_register(VirtioMmio *mmio, uint32 offset, uint32 value)
{
	switch (offset) {
	case DEVICE_FEATURES_SEL:
		mmio->device_features_sel = value;
		break;
	case DRIVER_FEATURES:
		if (mmio->driver_features_sel < 2U) {
			set_half(&mmio->driver_features, mmio->driver_features_sel, value);
		}
		break;
	case DRIVER_FEATURES_SEL:
		mmio->driver_features_sel = value;
		break;
	case QUEUE_SEL:
		mmio->queue_sel = value;
		break;
	case QUEUE_NOTIFY:
		if (value < mmio->queue_count) {
			mmio->notify(mmio, value);
		}
		break;
	case INTERRUPT_ACK:
		mmio->interrupts &= ~value;
		update_irq(mmio);
		break;
	case STATUS:
		write_status(mmio, value);
		break;
	default:
		write_queue(mmio, offset, value);
		break;
	}
}

/* Only the configuration allows short reads. */
static std_bool access_is_valid(const VirtioMmio *mmio, uint64 address, uint32 size)
{
	uint64 offset = address - mmio->base;

	if ((address < mmio->base) || (offset >= REGISTERS_SIZE) || ((offset % size) != 0U)) {
		return FALSE;
	}
	return (offset < CONFIG) ? (size == 4U) : ((size == 1U) || (size == 2U) || (size == 4U));
}

static sint32 virtio_mmio_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	VirtioMmio *mmio = instance;
	uint32 offset = (uint32)(address - mmio->base);
	uint32 i;

	if ((result == NULL) || (size == 0U) || !access_is_valid(mmio, address, size)) {
		return -1;
	}
	if (offset < CONFIG) {
		*result = read_register(mmio, offset);
		return 0;
	}
	*result = 0U;
	for (i = 0U; i < size; i++) {
		*result |= (uint64)mmio->read_config(mmio, offset - CONFIG + i) << (8U * i);
	}
	return 0;
}

static sint32 virtio_mmio_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	VirtioMmio *mmio = instance;
	uint32 offset = (uint32)(address - mmio->base);

	if ((size == 0U) || !access_is_valid(mmio, address, size)) {
		return -1;
	}
	if (offset < CONFIG) {			/* the driver cannot write the configuration */
		write_register(mmio, offset, (uint32)data);
		mmio->target_ops->end_batch(mmio->target);
	}
	return 0;
}

const AthrillDeviceMmioOps virtio_mmio_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), virtio_mmio_read, virtio_mmio_write
};

sint32 virtio_mmio_init(VirtioMmio *mmio, const AthrillDeviceCreateArgs *args)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	uint64 size;

	if ((ops == NULL) || (ops->irq_set == NULL) || (ops->end_batch == NULL) ||
	    (ops->memory_read == NULL) || (ops->memory_write == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	mmio->target_ops = ops;
	mmio->target = args->target;
	mmio->node = node;
	if ((node->ops->get_reg(node->context, 0U, &mmio->base, &size) != 0) || (size < REGISTERS_SIZE)) {
		fprintf(stderr, "%s: needs a reg of at least 0x200 bytes\n", node->path);
		return -1;
	}
	return 0;
}

sint32 virtio_mmio_connect(VirtioMmio *mmio, const AthrillDeviceConnectArgs *args)
{
	return args->resources->get_interrupt(args->context, NULL, 0U, &mmio->irq);
}

void virtio_mmio_reset(VirtioMmio *mmio)
{
	reset_device(mmio);
	mmio->irq_level = FALSE;
	(void)mmio->target_ops->irq_set(mmio->target, mmio->irq, FALSE);
	mmio->generation = 0U;
}

static void virtio_queue_state(VirtioQueue *q, const AthrillStateIo *io)
{
	uint32 num = ATHRILL_STATE_U32(io, q, num, UINT32_MAX);
	std_bool ready = ATHRILL_STATE_BOOL(io, q, ready);

	if ((io->mode == ATHRILL_STATE_CHECK) && ready && ((num == 0U) || (num > QUEUE_MAX))) {
		io->refuse(io->context, "a queue that is ready has a wrong size");
	}
	ATHRILL_STATE_U64(io, q, desc);
	ATHRILL_STATE_U64(io, q, driver);
	ATHRILL_STATE_U64(io, q, device);
	ATHRILL_STATE_U16(io, q, next, UINT16_MAX);
	ATHRILL_STATE_U16(io, q, used, UINT16_MAX);
}

void virtio_mmio_state(VirtioMmio *mmio, const AthrillStateIo *io)
{
	uint32 i;

	ATHRILL_STATE_BOOL(io, mmio, irq_level);
	ATHRILL_STATE_U32(io, mmio, device_features_sel, UINT32_MAX);
	ATHRILL_STATE_U32(io, mmio, driver_features_sel, UINT32_MAX);
	ATHRILL_STATE_U64(io, mmio, driver_features);
	ATHRILL_STATE_U32(io, mmio, queue_sel, UINT32_MAX);
	ATHRILL_STATE_U32(io, mmio, interrupts, UINT32_MAX);
	ATHRILL_STATE_U32(io, mmio, status, UINT32_MAX);
	ATHRILL_STATE_U32(io, mmio, generation, UINT32_MAX);
	for (i = 0U; i < mmio->queue_count; i++) {
		virtio_queue_state(&mmio->queues[i], io);
	}
}
