/*
 * A disk (virtio,mmio): the device 2 of OASIS's "Virtual I/O Device (VIRTIO)
 * Version 1.2", section 5.2. The registers and queues are in virtio_mmio.c.
 *
 *   compatible = "athrill,virtio-block", "virtio,mmio"
 *   reg, interrupts
 *   athrill,disk = "<name>"   the image is DEVICE_CONFIG_DISK_<name>. In a run
 *                             with snapshots it is only read, and what the
 *                             program writes is in the snapshot
 *   read-only                 optional
 *
 * A request is over when the driver has notified the queue: the disk takes no
 * virtual time, so every run with the same image is the same.
 *
 * Left out: discard, write zeroes, several queues, indirect descriptors.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#if !defined(_WIN32) && !defined(_FILE_OFFSET_BITS)
#define _FILE_OFFSET_BITS 64
#endif

#include "disk_changes.h"
#include "models.h"
#include "virtio_mmio.h"

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <io.h>
#include <share.h>
#else
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#define BLOCK_DEVICE 2U
#define FEATURE_RO (1ULL << 5)
#define FEATURE_FLUSH (1ULL << 9)
#define SECTOR_SIZE 512U
#define NAME_MAX_LEN 16U
#define ID_SIZE 20U
#define SETTING "DEVICE_CONFIG_DISK_"
#define HEADER_SIZE 16U

#define READ 0U
#define WRITE 1U
#define FLUSH 4U
#define GET_ID 8U
#define OK 0U
#define IOERR 1U
#define UNSUPP 2U

typedef struct {
	VirtioMmio mmio;
	VirtioQueue queue;
	int fd;				/* -1 with changes */
	DiskChanges *changes;		/* in a run with snapshots: the image is only read */
	const char *path;
	char setting[sizeof(SETTING) + NAME_MAX_LEN];
	std_bool read_only;
	uint64 capacity;
	uint8 id[ID_SIZE];
} VirtioBlock;

typedef struct {
	uint32 type;
	uint64 sector;
	VirtioDescriptor data[QUEUE_MAX];
	uint32 count;
	uint64 length;
	uint64 status;
	uint32 written;
} Request;

static uint8 read_config(const VirtioMmio *mmio, uint32 index)
{
	const VirtioBlock *disk = (const VirtioBlock *)mmio;

	return (index < 8U) ? (uint8)(disk->capacity >> (8U * index)) : 0U;
}

/* Keep the lock on the open file so aliases also share it. */
static int open_image(const char *path, std_bool read_only)
{
#ifdef _WIN32
	int mode = read_only ? _O_RDONLY : _O_RDWR;
	int share = read_only ? _SH_DENYWR : _SH_DENYRW;

	return _sopen(path, mode | _O_BINARY | _O_NOINHERIT, share);
#else
	int fd = open(path, (read_only ? O_RDONLY : O_RDWR) | O_CLOEXEC);
	int lock = read_only ? LOCK_SH : LOCK_EX;

	if ((fd >= 0) && (flock(fd, lock | LOCK_NB) != 0)) {
		int error = errno;

		close(fd);
		errno = error;
		return -1;
	}
	return fd;
#endif
}

static int64_t image_size(int fd)
{
#ifdef _WIN32
	return _filelengthi64(fd);
#else
	struct stat st;

	if ((fstat(fd, &st) != 0) || !S_ISREG(st.st_mode)) {
		return -1;
	}
	return st.st_size;
#endif
}

static void close_image(int fd)
{
#ifdef _WIN32
	_close(fd);
#else
	close(fd);
#endif
}

static sint32 read_name(VirtioBlock *disk)
{
	const AthrillDeviceNode *node = disk->mmio.node;
	const void *data;
	const char *name;
	uint32 size;
	uint32 i;

	if ((node->ops->get_property == NULL) ||
	    (node->ops->get_property(node->context, "athrill,disk", &data, &size) != 0)) {
		fprintf(stderr, "%s: missing athrill,disk\n", node->path);
		return -1;
	}
	name = data;
	if ((name == NULL) || (size < 2U) || (size > NAME_MAX_LEN + 1U) || (name[size - 1U] != '\0')) {
		fprintf(stderr, "%s: athrill,disk needs a name of 1 to 16 characters\n", node->path);
		return -1;
	}
	for (i = 0U; i < size - 1U; i++) {
		char c = name[i];

		if (!(((c >= 'a') && (c <= 'z')) || ((c >= 'A') && (c <= 'Z')) ||
		      ((c >= '0') && (c <= '9')) || (c == '_'))) {
			fprintf(stderr, "%s: athrill,disk allows only letters, digits and underscores\n", node->path);
			return -1;
		}
	}
	memcpy(disk->id, name, size);
	return 0;
}

/* The size of the image, or -1 */
static int64_t open_changes(VirtioBlock *disk, const char *directory)
{
	uint64_t bytes = 0U;

	disk->fd = -1;
	disk->changes = disk_changes_open(disk->path, directory, disk->setting, &bytes);
	if (disk->changes == NULL) {
		fprintf(stderr, "%s: cannot open %s or its changes file\n", disk->mmio.node->path, disk->setting);
		return -1;
	}
	return (int64_t)bytes;
}

static void close_disk(VirtioBlock *disk)
{
	if (disk->fd >= 0) {
		close_image(disk->fd);
	}
	disk_changes_close(disk->changes);
}

static sint32 load_image(VirtioBlock *disk)
{
	const VirtioMmio *mmio = &disk->mmio;
	const AthrillDeviceTargetOps *ops = mmio->target_ops;
	const AthrillDeviceNode *node = mmio->node;
	const char *key = disk->setting;
	const char *path = NULL;
	const char *directory = NULL;
	const void *property;
	uint32 size;
	int64_t bytes;

	if (read_name(disk) != 0) {
		return -1;
	}
	snprintf(disk->setting, sizeof(disk->setting), SETTING "%.16s", (const char *)disk->id);
	if ((mmio->target_ops->host_value == NULL) ||
	    (mmio->target_ops->host_value(mmio->target, key, &path) != 0) || (path == NULL) || (*path == '\0')) {
		fprintf(stderr, "%s: missing %s\n", node->path, key);
		return -1;
	}
	disk->read_only = node->ops->get_property(node->context, "read-only", &property, &size) == 0;
	disk->path = path;
	if ((ops->abi_minor >= 36U) && (ops->struct_size >= sizeof(*ops)) && (ops->changes_directory != NULL)) {
		directory = ops->changes_directory(mmio->target);
	}
	if (directory != NULL) {
		bytes = open_changes(disk, directory);
		if (bytes < 0) {
			return -1;
		}
	}
	else {
		disk->fd = open_image(path, disk->read_only);
		if (disk->fd < 0) {
			fprintf(stderr, "%s: cannot open or lock %s: %s\n", node->path, key, strerror(errno));
			return -1;
		}
		bytes = image_size(disk->fd);
	}
	if ((bytes <= 0) || ((bytes % SECTOR_SIZE) != 0)) {
		fprintf(stderr, "%s: %s needs a file with a positive size in multiples of 512 bytes\n", node->path, key);
		close_disk(disk);
		return -1;
	}
	disk->capacity = (uint64)bytes / SECTOR_SIZE;
	return 0;
}

/* Check the whole chain before a write can change the image. */
static sint32 read_request(const VirtioBlock *disk, uint16 head, Request *request)
{
	const VirtioMmio *mmio = &disk->mmio;
	uint8 header[HEADER_SIZE];
	uint32 filled = 0U;
	uint16 index = head;
	uint32 i;
	std_bool writable = FALSE;

	for (i = 0U; i < disk->queue.num; i++) {
		VirtioDescriptor d;
		std_bool last;

		if ((virtio_read_descriptor(mmio, &disk->queue, index, &d) != 0) ||
		    (d.address > UINT64_MAX - d.length) || ((d.flags & ~(DESC_NEXT | DESC_WRITE)) != 0U)) {
			return -1;
		}
		last = (d.flags & DESC_NEXT) == 0U;
		if ((d.flags & DESC_WRITE) != 0U) {
			writable = TRUE;
		}
		else if (writable) {
			return -1;
		}
		/* The last byte may share a descriptor with the data. */
		if (last) {
			if (!writable || (d.length == 0U)) {
				return -1;
			}
			d.length--;
			request->status = d.address + d.length;
		}
		if (filled < HEADER_SIZE) {
			uint32 part = HEADER_SIZE - filled;

			if (writable) {
				return -1;
			}
			if (part > d.length) {
				part = d.length;
			}
			if ((part != 0U) && (mmio->target_ops->memory_read(mmio->target, d.address, header + filled, part) != 0)) {
				return -1;
			}
			filled += part;
			d.address += part;
			d.length -= part;
			if (filled == HEADER_SIZE) {
				request->type = virtio_little_endian(header, 4U);
				request->sector = virtio_little_endian(header + 8U, 4U) |
					((uint64)virtio_little_endian(header + 12U, 4U) << 32U);
			}
		}
		if (d.length != 0U) {
			if (((request->type == READ || request->type == GET_ID) && !writable) ||
			    ((request->type == WRITE) && writable)) {
				return -1;
			}
			request->data[request->count] = d;
			request->count++;
			request->length += d.length;
		}
		if (last) {
			return 0;
		}
		index = d.next;
	}
	return -1;
}

static sint32 get_id(const VirtioBlock *disk, Request *request)
{
	const VirtioMmio *mmio = &disk->mmio;
	uint32 i;

	if (request->length < ID_SIZE) {
		return IOERR;
	}
	for (i = 0U; request->written < ID_SIZE; i++) {
		const VirtioDescriptor *d = &request->data[i];
		uint32 part = ID_SIZE - request->written;

		if (part > d->length) {
			part = d->length;
		}
		if (mmio->target_ops->memory_write(mmio->target, d->address, disk->id + request->written, part) != 0) {
			return -1;
		}
		request->written += part;
	}
	return OK;
}

static sint32 flush_image(const VirtioBlock *disk)
{
	if (disk->read_only || (disk->changes != NULL)) {
		return OK;
	}
#ifdef _WIN32
	return (_commit(disk->fd) == 0) ? OK : IOERR;
#else
	return (fsync(disk->fd) == 0) ? OK : IOERR;
#endif
}

static sint32 image_io(const VirtioBlock *disk, uint64 offset, uint8 *buffer, uint32 size, std_bool writing)
{
	int fd = disk->fd;

	if (disk->changes != NULL) {
		if (writing) {
			disk_changes_write(disk->changes, offset, buffer, size);
		}
		else {
			disk_changes_read(disk->changes, offset, buffer, size);
		}
		return (sint32)size;
	}
#ifdef _WIN32
	if (_lseeki64(fd, (int64_t)offset, SEEK_SET) < 0) {
		return -1;
	}
	return writing ? _write(fd, buffer, size) : _read(fd, buffer, size);
#else
	if (writing) {
		return (sint32)pwrite(fd, buffer, size, (off_t)offset);
	}
	return (sint32)pread(fd, buffer, size, (off_t)offset);
#endif
}

/* Limit scratch space even when a guest asks for a large transfer. */
static sint32 transfer(const VirtioBlock *disk, Request *request)
{
	const VirtioMmio *mmio = &disk->mmio;
	uint8 buffer[4096];
	uint32 i;
	uint64 offset;
	std_bool writing = request->type == WRITE;

	if ((writing && disk->read_only) || (request->length == 0U) ||
	    (request->length % SECTOR_SIZE != 0U) || (request->length >= UINT32_MAX) ||
	    (request->sector >= disk->capacity) ||
	    (request->length / SECTOR_SIZE > disk->capacity - request->sector)) {
		return IOERR;
	}
	offset = request->sector * SECTOR_SIZE;
	for (i = 0U; i < request->count; i++) {
		const VirtioDescriptor *d = &request->data[i];
		uint32 done = 0U;

		while (done < d->length) {
			uint32 part = d->length - done;
			uint64 address = d->address + done;

			if (part > sizeof(buffer)) {
				part = sizeof(buffer);
			}
			if (writing && (mmio->target_ops->memory_read(mmio->target, address, buffer, part) != 0)) {
				return -1;
			}
			if (image_io(disk, offset, buffer, part, writing) != (sint32)part) {
				return IOERR;
			}
			if (!writing) {
				if (mmio->target_ops->memory_write(mmio->target, address, buffer, part) != 0) {
					return -1;
				}
				request->written += part;
			}
			offset += part;
			done += part;
		}
	}
	return OK;
}

static sint32 execute(const VirtioBlock *disk, Request *request)
{
	switch (request->type) {
	case READ:
	case WRITE:
		return transfer(disk, request);
	case FLUSH:
		return flush_image(disk);
	case GET_ID:
		return get_id(disk, request);
	default:
		return UNSUPP;
	}
}

static sint32 complete(VirtioBlock *disk, uint16 head)
{
	VirtioMmio *mmio = &disk->mmio;
	Request request = {0};
	sint32 result;
	uint8 status;

	if (read_request(disk, head, &request) != 0) {
		return -1;
	}
	result = execute(disk, &request);
	if (result < 0) {
		return -1;
	}
	status = (uint8)result;
	if (mmio->target_ops->memory_write(mmio->target, request.status, &status, 1U) != 0) {
		return -1;
	}
	return virtio_return_buffer(mmio, &disk->queue, head, request.written + 1U);
}

/* Finish in the notifying access so host time cannot move the virtual clock. */
static void notify(VirtioMmio *mmio, uint32 queue)
{
	VirtioBlock *disk = (VirtioBlock *)mmio;
	VirtioQueue *q = &disk->queue;
	uint16 head;
	uint32 processed = 0U;

	(void)queue;
	if (!virtio_is_working(mmio) || !q->ready) {
		return;
	}
	if ((q->num == 0U) || (q->num > QUEUE_MAX) ||
	    (q->desc > UINT64_MAX - 16U * q->num) ||
	    (q->driver > UINT64_MAX - 4U - 2U * q->num) ||
	    (q->device > UINT64_MAX - 4U - 8U * q->num)) {
		virtio_need_reset(mmio, "a wrong disk queue");
		return;
	}
	while (virtio_is_working(mmio) && q->ready) {
		sint32 found = virtio_next_buffer(mmio, q, &head);

		if (found == 0) {
			return;
		}
		if ((found < 0) || (processed >= q->num) || (complete(disk, head) != 0)) {
			virtio_need_reset(mmio, "a wrong disk request");
			return;
		}
		processed++;
	}
}

static sint32 virtio_block_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	VirtioBlock *disk = calloc(1U, sizeof(*disk));

	if (disk == NULL) {
		return -1;
	}
	if ((virtio_mmio_init(&disk->mmio, args) != 0) || (load_image(disk) != 0)) {
		free(disk);
		return -1;
	}
	disk->mmio.device_id = BLOCK_DEVICE;
	disk->mmio.features = FEATURE_VERSION_1 | FEATURE_FLUSH | (disk->read_only ? FEATURE_RO : 0U);
	disk->mmio.queues = &disk->queue;
	disk->mmio.queue_count = 1U;
	disk->mmio.read_config = read_config;
	disk->mmio.notify = notify;
	*instance = disk;
	return 0;
}

static void virtio_block_destroy(void *instance)
{
	VirtioBlock *disk = instance;

	close_disk(disk);
	free(disk);
}

static sint32 virtio_block_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return virtio_mmio_connect(instance, args);
}

static sint32 virtio_block_reset(void *instance)
{
	virtio_mmio_reset(instance);
	return 0;
}

static sint32 virtio_block_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)clock;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static void virtio_block_fields(void *instance, const AthrillStateIo *io)
{
	VirtioBlock *disk = instance;

	virtio_mmio_state(&disk->mmio, io);
	disk_changes_state(disk->changes, io, disk->setting, disk->path);
}

static const AthrillDeviceStateOps virtio_block_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,virtio-block", 1, NULL, virtio_block_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_virtio_block_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "virtio-block",
	.model_version = "1",
	.create = virtio_block_create,
	.destroy = virtio_block_destroy,
	.mmio = &virtio_mmio_ops,
	.connect = virtio_block_connect,
	.reset = virtio_block_reset,
	.tick = virtio_block_tick,
	.state = &virtio_block_state
};
