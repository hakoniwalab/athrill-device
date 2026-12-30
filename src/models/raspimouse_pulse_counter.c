/*
 * A pulse counter of the Raspberry Pi Mouse (athrill,raspimouse-pulse-counter):
 * a chip on I2C that counts the pulses to a wheel's motor driver, up only and
 * from 65535 to 0. What is known of it is how the mouse's driver uses it:
 * register 0x10 is the high byte of the count and 0x11 the low one, both to
 * read and to write; a write sends the register's number and the byte, a read
 * the number, a repeated START, and takes the byte.
 *
 * It counts the rising edges of `pulse-gpios`, the motor driver's clock.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>

#define REGISTER_HIGH 0x10U
#define REGISTER_LOW 0x11U

typedef struct {
	const AthrillDeviceNode *node;
	uint16 count;
	uint8 selected;			/* the register's number */
	std_bool number_received;
} PulseCounter;

static std_bool counter_start(void *instance, std_bool read)
{
	PulseCounter *p = instance;

	(void)read;
	p->number_received = FALSE;
	return TRUE;
}

static void counter_write(void *instance, uint8 data)
{
	PulseCounter *p = instance;

	if (!p->number_received) {
		p->number_received = TRUE;
		p->selected = data;
	} else if (p->selected == REGISTER_HIGH) {
		p->count = (uint16)(((uint32)data << 8) | (p->count & 0xFFU));
	} else if (p->selected == REGISTER_LOW) {
		p->count = (uint16)((p->count & 0xFF00U) | data);
	}
}

static uint8 counter_read(void *instance)
{
	const PulseCounter *p = instance;

	if (p->selected == REGISTER_HIGH) {
		return (uint8)(p->count >> 8);
	}
	if (p->selected == REGISTER_LOW) {
		return (uint8)p->count;
	}
	return 0U;
}

static void counter_stop(void *instance)
{
	(void)instance;
}

static const AthrillDeviceI2cPeripheralOps counter_i2c = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceI2cPeripheralOps), NULL,
	counter_start, counter_write, counter_read, counter_stop
};

static void pulse(void *instance, std_bool level)
{
	PulseCounter *p = instance;

	if (level) {
		p->count++;
	}
}

static sint32 counter_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	PulseCounter *p = calloc(1U, sizeof(*p));

	if (p == NULL) {
		return -1;
	}
	p->node = args->node;
	*instance = p;
	return 0;
}

static sint32 counter_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	PulseCounter *p = instance;
	AthrillDeviceGpioLine line;

	if ((args->resources->get_gpio(args->context, "pulse-gpios", 0U, &line) != 0) ||
	    (args->resources->watch_gpio(args->context, line, pulse, p) != 0)) {
		fprintf(stderr, "%s: needs pulse-gpios\n", p->node->path);
		return -1;
	}
	return 0;
}

static sint32 counter_reset(void *instance)
{
	PulseCounter *p = instance;

	p->count = 0U;
	p->selected = 0U;
	p->number_received = FALSE;
	return 0;
}

static sint32 counter_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void counter_fields(void *instance, const AthrillStateIo *io)
{
	PulseCounter *p = instance;

	ATHRILL_STATE_U16(io, p, count, UINT16_MAX);
	ATHRILL_STATE_U8(io, p, selected, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, p, number_received);
}

static const AthrillDeviceStateOps counter_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,raspimouse-pulse-counter", 1, NULL, counter_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_raspimouse_pulse_counter_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "raspimouse-pulse-counter", "1", NULL,
	counter_create, free, NULL, NULL, &counter_i2c, NULL,
	counter_connect, counter_reset, counter_tick, NULL, NULL, &counter_state
};
