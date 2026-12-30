/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_VIRTIO_MMIO_H
#define ATHRILL_DEVICE_VIRTIO_MMIO_H

#include "athrill_device_if.h"
#include "athrill_state.h"

#define FEATURE_VERSION_1 (1ULL << 32)
#define STATUS_DRIVER_OK 4U
#define INT_CONFIG_CHANGE 2U
#define DESC_NEXT 1U
#define DESC_WRITE 2U
#define QUEUE_MAX 256U

typedef struct {
	uint32 num;
	std_bool ready;
	uint64 desc;
	uint64 driver;			/* the available ring */
	uint64 device;			/* the used ring */
	uint16 next;			/* of the available ring */
	uint16 used;
} VirtioQueue;

typedef struct {
	uint64 address;
	uint32 length;
	uint16 flags;
	uint16 next;
} VirtioDescriptor;

/* The first member of each model, so the callbacks can reach the device. */
typedef struct VirtioMmio VirtioMmio;
struct VirtioMmio {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 device_id;
	uint64 features;
	VirtioQueue *queues;
	uint32 queue_count;
	uint8 (*read_config)(const VirtioMmio *mmio, uint32 index);
	void (*notify)(VirtioMmio *mmio, uint32 queue);
	void (*working_changed)(VirtioMmio *mmio, std_bool working);
	uint32 device_features_sel;
	uint32 driver_features_sel;
	uint64 driver_features;
	uint32 queue_sel;
	uint32 interrupts;
	uint32 status;
	uint32 generation;
};

extern const AthrillDeviceMmioOps virtio_mmio_ops;
sint32 virtio_mmio_init(VirtioMmio *mmio, const AthrillDeviceCreateArgs *args);
sint32 virtio_mmio_connect(VirtioMmio *mmio, const AthrillDeviceConnectArgs *args);
void virtio_mmio_reset(VirtioMmio *mmio);
void virtio_mmio_state(VirtioMmio *mmio, const AthrillStateIo *io);
std_bool virtio_is_working(const VirtioMmio *mmio);
void virtio_interrupt(VirtioMmio *mmio, uint32 reason);
void virtio_need_reset(VirtioMmio *mmio, const char *reason);
uint32 virtio_little_endian(const uint8 *data, uint32 size);
sint32 virtio_read_descriptor(const VirtioMmio *mmio, const VirtioQueue *q, uint16 index, VirtioDescriptor *d);
sint32 virtio_next_buffer(const VirtioMmio *mmio, const VirtioQueue *q, uint16 *head);
sint32 virtio_return_buffer(VirtioMmio *mmio, VirtioQueue *q, uint16 head, uint32 written);

#endif
