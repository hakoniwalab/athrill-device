/*
 * Microchip's MCP3204, a 12-bit A/D converter with four inputs, as documented
 * in its data sheet DS21298, sections 4 to 6.
 *
 * The chip works bit by bit, wherever the start bit is in the first byte:
 * clock 1 is the start bit, 2 single-ended or differential, 3 to 5 the
 * channel (D2 is not used), 6 ends the sample, 7 gives a 0, 8 to 19 the
 * result from its highest bit, then the result again from its bit 1 upwards,
 * and then zeros. While the chip does not drive its output it reads as 0.
 *
 * The voltages come from the node of `value-source` (analog_input, ABI 1.26),
 * the reference voltage from `athrill,vref-microvolt`.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#define CHANNELS 4U
#define RESULT_BITS 12U
#define RESULT_MAX 4095U
#define CLOCK_START 1U
#define CLOCK_LAST_COMMAND 5U
#define CLOCK_SAMPLE 6U
#define CLOCK_RESULT 8U
#define CLOCK_RESULT_END (CLOCK_RESULT + RESULT_BITS)
#define CLOCK_REPEAT_END (CLOCK_RESULT_END + RESULT_BITS - 1U)
#define COMMAND_SINGLE_ENDED 8U

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceAnalogInputOps *inputs;
	void *inputs_instance;
	uint32 vref;			/* microvolts */
	uint32 clock;			/* since the start bit, which is 1; 0: waiting for it */
	uint32 command;			/* SGL, D2, D1, D0 */
	uint32 result;
} Mcp3204;

static uint32 voltage(const Mcp3204 *chip, uint32 channel)
{
	uint32 microvolts = 0U;

	if (chip->inputs->analog_input(chip->inputs_instance, channel, &microvolts) != 0) {
		return 0U;
	}
	return microvolts;
}

/* The result for the command that was received */
static uint32 convert(const Mcp3204 *chip)
{
	uint32 channel = chip->command % CHANNELS;
	uint64 input = voltage(chip, channel);
	uint64 code;

	if ((chip->command & COMMAND_SINGLE_ENDED) == 0U) {
		uint64 minus = voltage(chip, channel ^ 1U);	/* the other one of the pair */

		input = (input > minus) ? (input - minus) : 0U;
	}
	code = (input << RESULT_BITS) / chip->vref;
	return (code > RESULT_MAX) ? RESULT_MAX : (uint32)code;
}

/* One clock: takes the bit from the controller, gives the one to it. */
static uint32 exchange_bit(Mcp3204 *chip, uint32 in)
{
	if (chip->clock == 0U) {
		chip->clock = in;
		chip->command = 0U;
		return 0U;
	}
	if (chip->clock >= CLOCK_REPEAT_END) {
		return 0U;
	}
	chip->clock++;
	if (chip->clock <= CLOCK_LAST_COMMAND) {
		chip->command = (chip->command << 1) | in;
		return 0U;
	}
	if (chip->clock == CLOCK_SAMPLE) {
		chip->result = convert(chip);
		return 0U;
	}
	if (chip->clock < CLOCK_RESULT) {
		return 0U;
	}
	if (chip->clock < CLOCK_RESULT_END) {
		return (chip->result >> (CLOCK_RESULT_END - 1U - chip->clock)) & 1U;
	}
	if (chip->clock < CLOCK_REPEAT_END) {
		return (chip->result >> (chip->clock - CLOCK_RESULT_END + 1U)) & 1U;
	}
	return 0U;
}

static uint8 mcp3204_exchange(void *instance, uint8 mosi)
{
	Mcp3204 *chip = instance;
	uint32 miso = 0U;
	uint32 bit;

	for (bit = 0U; bit < 8U; bit++) {
		miso = (miso << 1) | exchange_bit(chip, ((uint32)mosi >> (7U - bit)) & 1U);
	}
	return (uint8)miso;
}

/* Both edges of the chip select end a conversion. */
static void mcp3204_select(void *instance, std_bool selected)
{
	Mcp3204 *chip = instance;

	(void)selected;
	chip->clock = 0U;
}

static const AthrillDeviceSpiPeripheralOps mcp3204_spi = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), mcp3204_select, mcp3204_exchange
};

static sint32 mcp3204_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	Mcp3204 *chip = calloc(1U, sizeof(*chip));

	if (chip == NULL) {
		return -1;
	}
	chip->node = node;
	if ((node->ops->get_u32(node->context, "athrill,vref-microvolt", 0U, &chip->vref) != 0) || (chip->vref == 0U)) {
		fprintf(stderr, "%s: needs athrill,vref-microvolt\n", node->path);
		free(chip);
		return -1;
	}
	*instance = chip;
	return 0;
}

static sint32 mcp3204_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Mcp3204 *chip = instance;
	const AthrillDeviceResourceOps *resources = args->resources;

	if ((resources->struct_size < (offsetof(AthrillDeviceResourceOps, get_analog_input) + sizeof(resources->get_analog_input))) ||
	    (resources->get_analog_input == NULL) ||
	    (resources->get_analog_input(args->context, "value-source", &chip->inputs, &chip->inputs_instance) != 0)) {
		fprintf(stderr, "%s: value-source names no node with analog inputs\n", chip->node->path);
		return -1;
	}
	return 0;
}

static sint32 mcp3204_reset(void *instance)
{
	Mcp3204 *chip = instance;

	chip->clock = 0U;
	return 0;
}

static sint32 mcp3204_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void mcp3204_fields(void *instance, const AthrillStateIo *io)
{
	Mcp3204 *chip = instance;
	uint32 clock = ATHRILL_STATE_U32(io, chip, clock, UINT32_MAX);

	if ((clock != 0U) && (clock < CLOCK_SAMPLE)) {
		ATHRILL_STATE_U32(io, chip, command, UINT32_MAX);
	} else if ((clock >= CLOCK_SAMPLE) && (clock < CLOCK_REPEAT_END)) {
		ATHRILL_STATE_U32(io, chip, result, UINT32_MAX);
	}
}

static const AthrillDeviceStateOps mcp3204_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "microchip,mcp3204", 1, NULL, mcp3204_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_mcp3204_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "mcp3204", "1", NULL,
	mcp3204_create, free, NULL, &mcp3204_spi, NULL, NULL,
	mcp3204_connect, mcp3204_reset, mcp3204_tick, NULL, NULL, &mcp3204_state
};
