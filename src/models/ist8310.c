/*
 * iSentek IST8310 magnetometer model.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "mount_rotation.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define REG_WAI        0x00U
#define REG_STAT1      0x02U
#define REG_DATAXL     0x03U
#define REG_CNTL1      0x0aU
#define REG_CNTL2      0x0bU
#define REG_CNTL3      0x0dU
#define WAI_VALUE      0x10U
#define STAT1_DRDY     (1U << 0)
#define CNTL1_SINGLE   0x01U
#define REG_STAT2      0x09U
#define REG_AVGCNTL    0x41U
#define AVG_16         0x24U
#define CNTL2_SRST     (1U << 0)
#define CNTL3_16BIT_X  (1U << 4)
#define CNTL3_16BIT_MASK (7U << 4)
#define LSB_PER_GAUSS_DEFAULT (100.0F / 0.3F)
#define LSB_PER_GAUSS_16BIT 1320.0F

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	AthrillDeviceValueSource source;
	uint8 registers[256];
	uint8 pointer;
	std_bool address_next;
	AthrillMountRotation mount_rotation;
	std_bool measuring;
	uint64 ready_at;
	uint8 measured[6];	/* the data registers from ready_at on, taken at the command */
} Ist8310;

static int16_t saturate(float32 value)
{
	if (value >= 32767.0F) {
		return 32767;
	}
	if (value <= -32768.0F) {
		return -32768;
	}
	return (int16_t)(value < 0.0F ? value - 0.5F : value + 0.5F);
}

static void reset_registers(Ist8310 *chip)
{
	memset(chip->registers, 0, sizeof(chip->registers));
	chip->registers[REG_WAI] = WAI_VALUE;
	chip->measuring = FALSE;
}

static sint32 reset(void *instance)
{
	Ist8310 *chip = instance;
	reset_registers(chip);
	chip->pointer = 0U;
	chip->address_next = FALSE;
	return 0;
}

static void measure(Ist8310 *chip)
{
	AthrillDeviceSensorSample sample = {0};
	float32 mounted[3];
	float32 raw[3];
	uint32 i;
	if (chip->source.ops != NULL) {
		(void)chip->source.ops->sensor_sample(chip->source.instance, &sample);
	}
	athrill_mount_rotation_to_sensor(&chip->mount_rotation,
		sample.magnetic_field, mounted);
	raw[0] = mounted[0];
	raw[1] = mounted[1];
	raw[2] = -mounted[2];
	for (i = 0U; i < 3U; i++) {
		float32 scale =
			(chip->registers[REG_CNTL3] & (CNTL3_16BIT_X << i)) != 0U ?
			LSB_PER_GAUSS_16BIT : LSB_PER_GAUSS_DEFAULT;
		uint16 value = (uint16)saturate(raw[i] * scale);
		chip->measured[2U * i] = (uint8)value;
		chip->measured[2U * i + 1U] = (uint8)(value >> 8);
	}
	/* [ADV-CHIP-IST8310-002] The manual (1.5, 3.1.2) gives the shortest interval between two measurements,
	 * 5 ms, and 6 ms with 16 averages. That is the longest a measurement can take. It gives neither the
	 * time of the measurement itself nor the interval for other averages, which take 5 ms here. */
	chip->ready_at = chip->target_ops->time_now(chip->target) +
		chip->target_ops->time_frequency_hz(chip->target) *
		(chip->registers[REG_AVGCNTL] == AVG_16 ? 6U : 5U) / 1000U;
	chip->measuring = TRUE;
}

/* Without a tick: what a finished measurement gives is put in place before the next access. */
static void finish(Ist8310 *chip)
{
	if (!chip->measuring || chip->target_ops->time_now(chip->target) < chip->ready_at) {
		return;
	}
	memcpy(&chip->registers[REG_DATAXL], chip->measured, sizeof(chip->measured));
	chip->registers[REG_STAT1] = STAT1_DRDY;
	chip->registers[REG_CNTL1] = 0U;
	chip->measuring = FALSE;
}

static void write_register(Ist8310 *chip, uint8 value)
{
	uint8 address = chip->pointer++;
	finish(chip);
	switch (address) {
	case REG_CNTL1:
		chip->registers[address] = value;
		if ((value & 0x0fU) == CNTL1_SINGLE) {
			measure(chip);
		}
		break;
	case REG_CNTL2:
		if ((value & CNTL2_SRST) != 0U) {
			reset_registers(chip);
		} else {
			chip->registers[address] = value;
		}
		break;
	case REG_CNTL3:
		chip->registers[address] = value & CNTL3_16BIT_MASK;
		break;
	case REG_WAI:
	case REG_STAT1:
		break;
	default:
		chip->registers[address] = value;
		break;
	}
}

/* [ADV-CHIP-IST8310-001] expose WAI value 0x10 at register 0x00 */
static uint8 read_register(Ist8310 *chip)
{
	uint8 address = chip->pointer++;
	uint8 value;
	finish(chip);
	value = chip->registers[address];
	if (address >= REG_DATAXL && address <= REG_STAT2) {	/* manual 3.1.2 */
		chip->registers[REG_STAT1] &= (uint8)~STAT1_DRDY;
	}
	return value;
}

static std_bool start(void *instance, std_bool read)
{
	Ist8310 *chip = instance;
	chip->address_next = !read;
	return TRUE;
}

static void write_byte(void *instance, uint8 data)
{
	Ist8310 *chip = instance;
	if (chip->address_next) {
		chip->pointer = data;
		chip->address_next = FALSE;
		return;
	}
	write_register(chip, data);
}

static uint8 read_byte(void *instance)
{
	return read_register(instance);
}

static void stop(void *instance)
{
	(void)instance;
}

static sint32 transfer(void *instance, AthrillDeviceI2cMessage *messages,
	uint32 message_count)
{
	Ist8310 *chip = instance;
	uint32 i, byte;
	if (messages == NULL && message_count != 0U) {
		return -1;
	}
	for (i = 0U; i < message_count; i++) {
		AthrillDeviceI2cMessage *message = &messages[i];
		if (message->size != 0U && message->data == NULL) {
			return -1;
		}
		if (!start(chip, message->read)) {
			return -1;
		}
		if (message->read) {
			for (byte = 0U; byte < message->size; byte++) {
				message->data[byte] = read_byte(chip);
			}
		} else {
			for (byte = 0U; byte < message->size; byte++) {
				write_byte(chip, message->data[byte]);
			}
		}
		if (message->stop) {
			stop(chip);
		}
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Ist8310 *chip;
	if (args->target_ops == NULL || args->target_ops->time_now == NULL ||
	    args->target_ops->time_frequency_hz == NULL) {
		return -1;
	}
	chip = calloc(1U, sizeof(*chip));
	if (chip == NULL) {
		return -1;
	}
	chip->target_ops = args->target_ops;
	chip->target = args->target;
	chip->node = args->node;
	if (athrill_mount_rotation_parse(args->node,
		&chip->mount_rotation) != 0) {
		free(chip);
		return -1;
	}
	*instance = chip;
	return 0;
}

static sint32 connect_model(void *instance,
	const AthrillDeviceConnectArgs *args)
{
	Ist8310 *chip = instance;
	return athrill_device_connect_value_source(chip->node, args,
		&chip->source);
}

static sint32 tick(void *instance, uint64 now,
	AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;	/* ABI 1.19: this tick never does anything */
	return 0;
}

static const AthrillDeviceI2cPeripheralOps i2c_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceI2cPeripheralOps), transfer,
	start, write_byte, read_byte, stop
};

static void ist8310_fields(void *instance, const AthrillStateIo *io)
{
	Ist8310 *chip = instance;

	for (uint32 i = 1U; i < sizeof(chip->registers); i++) {
		ATHRILL_STATE_U8(io, chip, registers[i], UINT8_MAX);
	}
	ATHRILL_STATE_U8(io, chip, pointer, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, chip, address_next);
	if (ATHRILL_STATE_BOOL(io, chip, measuring)) {
		ATHRILL_STATE_U64(io, chip, ready_at);
		ATHRILL_STATE_BYTES(io, chip, measured);
	}
}

static const AthrillDeviceStateOps ist8310_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "isentek,ist8310", 2, NULL, ist8310_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_ist8310_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "ist8310", "1", NULL,
	create, free, NULL, NULL, &i2c_ops, NULL, connect_model, reset, tick, NULL, NULL, &ist8310_state
};
