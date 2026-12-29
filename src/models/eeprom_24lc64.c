/*
 * Microchip 24LC64 I2C EEPROM model.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#if !defined(_WIN32) && !defined(_FILE_OFFSET_BITS)
#define _FILE_OFFSET_BITS 64
#endif

#include "models.h"

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <io.h>
#include <share.h>
#else
#include <unistd.h>
#endif

#define EEPROM_SIZE 8192U
#define EEPROM_PAGE_SIZE 32U
#define NAME_MAX_LEN 16U

typedef enum {
	IDLE,
	READING,
	ADDRESS_HIGH,
	ADDRESS_LOW,
	WRITE_DATA,
	PAGE_PENDING
} Phase;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint64 write_clocks;
	uint64 write_started;
	std_bool busy;
	uint8 data[EEPROM_SIZE];
	uint8 page[EEPROM_PAGE_SIZE];
	uint32 pointer;
	uint8 high;
	Phase phase;
	int fd;
} Eeprom24lc64;

/* [ADV-CHIP-24LC64-001] The controller selects the chip by its 7-bit address. */
static sint32 validate(const AthrillDeviceNode *node, char *error,
	uint32 error_size)
{
	uint32 address;
	if (node->ops->get_u32(node->context, "reg", 0U, &address) != 0 ||
	    address < 0x50U || address > 0x57U) {
		(void)snprintf(error, error_size, "reg-must-be-0x50-to-0x57");
		return -1;
	}
	return 0;
}

static std_bool valid_name(const char *name, uint32 size)
{
	uint32 i;
	if (name == NULL || size < 2U || size > NAME_MAX_LEN + 1U ||
	    name[size - 1U] != '\0') {
		return FALSE;
	}
	for (i = 0U; i < size - 1U; i++) {
		char c = name[i];
		if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
		      (c >= '0' && c <= '9') || c == '_')) {
			return FALSE;
		}
	}
	return TRUE;
}

static int64_t image_size(int fd)
{
#ifdef _WIN32
	return _filelengthi64(fd);
#else
	struct stat st;
	if (fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
		return -1;
	}
	return st.st_size;
#endif
}

static std_bool write_image(int fd, uint32 offset, const uint8 *data, uint32 size)
{
#ifdef _WIN32
	return _lseeki64(fd, offset, SEEK_SET) >= 0 &&
		_write(fd, data, size) == (int)size;
#else
	return pwrite(fd, data, size, (off_t)offset) == (ssize_t)size;
#endif
}

static void close_image(Eeprom24lc64 *chip)
{
	if (chip->fd >= 0) {
#ifdef _WIN32
		(void)_close(chip->fd);
#else
		(void)close(chip->fd);
#endif
	}
	chip->fd = -1;
}

/* With snapshots the file is only read: every byte is in the snapshot. */
static std_bool open_image(Eeprom24lc64 *chip, const char *path, std_bool snapshots)
{
	int64_t size;
#ifdef _WIN32
	chip->fd = _sopen(path, (snapshots ? _O_RDONLY : _O_RDWR | _O_CREAT) | _O_BINARY | _O_NOINHERIT,
		_SH_DENYWR, _S_IREAD | _S_IWRITE);
#else
	chip->fd = open(path, (snapshots ? O_RDONLY : O_RDWR | O_CREAT) | O_CLOEXEC, 0644);
#endif
	if (chip->fd < 0) {
		return snapshots && errno == ENOENT;
	}
	size = image_size(chip->fd);
	if (size == 0) {
		return snapshots || write_image(chip->fd, 0U, chip->data, EEPROM_SIZE);
	}
	if (size != EEPROM_SIZE) {
		return FALSE;
	}
#ifdef _WIN32
	return _read(chip->fd, chip->data, EEPROM_SIZE) == (int)EEPROM_SIZE;
#else
	return pread(chip->fd, chip->data, EEPROM_SIZE, 0) == (ssize_t)EEPROM_SIZE;
#endif
}

/* [ADV-CHIP-24LC64-006] Each named chip can have its own backing file. */
static sint32 load_image(Eeprom24lc64 *chip, const AthrillDeviceNode *node)
{
	char key[sizeof("DEVICE_CONFIG_EEPROM_") + NAME_MAX_LEN];
	const void *property;
	uint32 size;
	const char *path = NULL;

	memset(chip->data, 0xff, sizeof(chip->data));
	if (node->ops->get_property == NULL ||
	    node->ops->get_property(node->context, "athrill,eeprom", &property, &size) != 0) {
		return 0;
	}
	if (!valid_name(property, size)) {
		fprintf(stderr, "%s: athrill,eeprom must be 1 to 16 letters, digits or underscores\n",
			node->path);
		return -1;
	}
	(void)snprintf(key, sizeof(key), "DEVICE_CONFIG_EEPROM_%s", (const char *)property);
	if (chip->target_ops->host_value == NULL ||
	    chip->target_ops->host_value(chip->target, key, &path) != 0 || path == NULL) {
		return 0;
	}
	const AthrillDeviceTargetOps *ops = chip->target_ops;
	std_bool snapshots = ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) &&
		ops->changes_directory != NULL && ops->changes_directory(chip->target) != NULL;
	if (!open_image(chip, path, snapshots)) {
		fprintf(stderr, "%s: %s needs a readable, writable 8192-byte EEPROM image\n",
			node->path, key);
		return -1;
	}
	if (snapshots) {
		close_image(chip);
	}
	return 0;
}

static void destroy(void *instance)
{
	Eeprom24lc64 *chip = instance;
	if (chip == NULL) {
		return;
	}
	close_image(chip);
	free(chip);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Eeprom24lc64 *chip;
	uint64 frequency;
	if (args->target_ops == NULL || args->target_ops->time_now == NULL ||
	    args->target_ops->time_frequency_hz == NULL) {
		return -1;
	}
	frequency = args->target_ops->time_frequency_hz(args->target);
	if (frequency == 0U) {
		return -1;
	}
	chip = calloc(1U, sizeof(*chip));
	if (chip == NULL) {
		return -1;
	}
	chip->target_ops = args->target_ops;
	chip->target = args->target;
	/* Round 5 ms up to whole clocks without overflowing the frequency. */
	chip->write_clocks = (frequency - 1U) / 200U + 1U;
	chip->fd = -1;
	if (load_image(chip, args->node) != 0) {
		destroy(chip);
		return -1;
	}
	*instance = chip;
	return 0;
}

/* [ADV-CHIP-24LC64-006] Reset only the bus and write cycle state. */
static sint32 reset(void *instance)
{
	Eeprom24lc64 *chip = instance;
	chip->pointer = 0U;
	chip->phase = IDLE;
	chip->busy = FALSE;
	return 0;
}

/* [ADV-CHIP-24LC64-001] [ADV-CHIP-24LC64-005] [ADV-CHIP-24LC64-007] */
static std_bool start(void *instance, std_bool read)
{
	Eeprom24lc64 *chip = instance;
	if (chip->busy) {
		uint64 now = chip->target_ops->time_now(chip->target);
		if (now - chip->write_started < chip->write_clocks) {
			return FALSE;
		}
		chip->busy = FALSE;
	}
	chip->phase = read ? READING : ADDRESS_HIGH;
	return TRUE;
}

/* [ADV-CHIP-24LC64-002] A partial address leaves the pointer alone. */
static void set_address(Eeprom24lc64 *chip, uint8 low)
{
	chip->pointer = ((chip->high << 8) | low) & (EEPROM_SIZE - 1U);
	chip->phase = WRITE_DATA;
}

/* [ADV-CHIP-24LC64-003] [ADV-CHIP-24LC64-004] Only the page offset wraps. */
static void buffer_byte(Eeprom24lc64 *chip, uint8 data)
{
	uint32 base = chip->pointer & ~(EEPROM_PAGE_SIZE - 1U);
	uint32 offset = chip->pointer - base;
	if (chip->phase == WRITE_DATA) {
		memcpy(chip->page, &chip->data[base], EEPROM_PAGE_SIZE);
		chip->phase = PAGE_PENDING;
	}
	chip->page[offset] = data;
	chip->pointer = base + (offset + 1U) % EEPROM_PAGE_SIZE;
}

static void write_byte(void *instance, uint8 data)
{
	Eeprom24lc64 *chip = instance;
	switch (chip->phase) {
	case ADDRESS_HIGH:
		chip->high = data;
		chip->phase = ADDRESS_LOW;
		break;
	case ADDRESS_LOW:
		set_address(chip, data);
		break;
	case WRITE_DATA:
	case PAGE_PENDING:
		buffer_byte(chip, data);
		break;
	default:
		break;
	}
}

/* [ADV-CHIP-24LC64-001] [ADV-CHIP-24LC64-004] */
static uint8 read_byte(void *instance)
{
	Eeprom24lc64 *chip = instance;
	uint8 data;
	if (chip->phase != READING) {
		return 0xffU;
	}
	data = chip->data[chip->pointer];
	chip->pointer = (chip->pointer + 1U) % EEPROM_SIZE;
	return data;
}

/* [ADV-CHIP-24LC64-005] [ADV-CHIP-24LC64-006] Only STOP commits a page. */
static void stop(void *instance)
{
	Eeprom24lc64 *chip = instance;
	if (chip->phase == PAGE_PENDING) {
		uint32 base = chip->pointer & ~(EEPROM_PAGE_SIZE - 1U);
		memcpy(&chip->data[base], chip->page, EEPROM_PAGE_SIZE);
		chip->write_started = chip->target_ops->time_now(chip->target);
		chip->busy = TRUE;
		if (chip->fd >= 0 && !write_image(chip->fd, base, chip->page, EEPROM_PAGE_SIZE)) {
			printf("WARNING: cannot write the 24LC64 EEPROM file\n");
		}
	}
	chip->phase = IDLE;
}

static sint32 transfer(void *instance, AthrillDeviceI2cMessage *messages,
	uint32 message_count)
{
	uint32 i, byte;
	if (messages == NULL && message_count != 0U) {
		return -1;
	}
	for (i = 0U; i < message_count; i++) {
		AthrillDeviceI2cMessage *message = &messages[i];
		if (message->size != 0U && message->data == NULL) {
			return -1;
		}
		if (!start(instance, message->read)) {
			return -1;
		}
		if (message->read) {
			for (byte = 0U; byte < message->size; byte++) {
				message->data[byte] = read_byte(instance);
			}
		} else {
			for (byte = 0U; byte < message->size; byte++) {
				write_byte(instance, message->data[byte]);
			}
		}
		if (message->stop) {
			stop(instance);
		}
	}
	return 0;
}

static const AthrillDeviceI2cPeripheralOps i2c_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceI2cPeripheralOps), transfer,
	start, write_byte, read_byte, stop
};

static void eeprom_24lc64_fields(void *instance, const AthrillStateIo *io)
{
	Eeprom24lc64 *chip = instance;

	ATHRILL_STATE_BYTES(io, chip, data);
	ATHRILL_STATE_U32(io, chip, pointer, EEPROM_SIZE - 1U);
	uint32 phase = ATHRILL_STATE_U32(io, chip, phase, UINT32_MAX);
	if (phase == ADDRESS_LOW) {
		ATHRILL_STATE_U8(io, chip, high, UINT8_MAX);
	}
	if (phase == PAGE_PENDING) {
		ATHRILL_STATE_BYTES(io, chip, page);
	}
	if (ATHRILL_STATE_BOOL(io, chip, busy)) {
		ATHRILL_STATE_U64(io, chip, write_started);
	}
}

static const AthrillDeviceStateOps eeprom_24lc64_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "microchip,24lc64", 1, NULL,
	eeprom_24lc64_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_eeprom_24lc64_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "eeprom_24lc64",
	.model_version = "1",
	.validate = validate,
	.create = create,
	.destroy = destroy,
	.i2c = &i2c_ops,
	.reset = reset,
	.state = &eeprom_24lc64_state
};
