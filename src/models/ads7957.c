/* SPDX-License-Identifier: MIT
 * SLAS605C §§8.3, 8.4.4–8.4.7, 8.5.1–8.5.2.
 */
#include "models.h"

#include <stddef.h>
#include <stdlib.h>

enum { CHANNELS = 16, MANUAL = 1, AUTO_1, AUTO_2, GPIO = 4 };
enum { UPDATE = 0x800, RESTART = 0x400, DOUBLE_RANGE = 0x40, POWER_DOWN = 0x20, READ_GPIO = 0x10 };

typedef struct {
	const AthrillDeviceAnalogInputOps *ops;
	void *instance;
	uint32 channel;
} Input;

typedef struct {
	Input inputs[CHANNELS];
	uint32 reference;
	uint16 command, reply;
	uint16 enabled;
	uint8 mode, last, control, direction;
	uint8 channel, sampled, sampled_range;
	std_bool program_mask, reset_pending, asleep, second_byte;
} Converter;

static void reset_registers(Converter *chip)
{
	chip->mode = MANUAL;
	chip->enabled = 0xffff;
	chip->last = 15;
	chip->channel = chip->sampled = chip->sampled_range = chip->control = 0;
	chip->direction = 0;
	chip->program_mask = chip->asleep = chip->reset_pending = FALSE;
}

static uint16 convert(const Converter *chip)
{
	const Input *input = &chip->inputs[chip->sampled];
	uint32 voltage = 0;
	if (input->ops && input->ops->analog_input(input->instance, input->channel, &voltage) != 0) {
		voltage = 0;
	}
	uint64 range = chip->reference;
	if (chip->sampled_range) {
		range *= 2;
	}
	uint32 code = (uint64)voltage * 1024 / range;
	if (code > 1023) {
		code = 1023;
	}
	/* Unconnected GPIO inputs read low. */
	unsigned tag = (chip->control & READ_GPIO) ? chip->control & chip->direction : chip->sampled;
	return (tag << 12) | (code << 2);
}

static void advance_channel(Converter *chip, std_bool restart)
{
	if (chip->mode == AUTO_2) {
		chip->channel = restart || chip->channel >= chip->last ? 0 : chip->channel + 1;
	} else if (chip->mode == AUTO_1) {
		unsigned first = restart ? 0 : chip->channel + 1;
		for (unsigned i = 0; i < CHANNELS; i++) {
			unsigned channel = (first + i) % CHANNELS;
			if (chip->enabled & (1U << channel)) {
				chip->channel = channel;
				break;
			}
		}
	}
}

static void program(Converter *chip, uint16 word)
{
	unsigned mode = word >> 12;
	std_bool restart = FALSE;
	if (chip->program_mask) {
		chip->enabled = word;
		chip->program_mask = FALSE;
		restart = TRUE;
	} else if (mode == 8) {
		chip->program_mask = TRUE;
	} else if (mode == 9) {
		chip->last = (word >> 6) & 15;
		restart = TRUE;
	} else if (mode == GPIO) {
		chip->reset_pending = (word & 0x200) != 0;
		chip->direction = word & 15;
	} else if (mode >= MANUAL && mode <= AUTO_2) {
		restart = mode != chip->mode;
		chip->mode = mode;
		if (mode == MANUAL) {
			chip->channel = (word >> 7) & 15;
		}
		if (word & UPDATE) {
			chip->control = word & 0x7f;
			restart |= (word & RESTART) != 0;
		}
	}
	advance_channel(chip, restart);
}

static void select_chip(void *instance, std_bool selected)
{
	Converter *chip = instance;
	chip->second_byte = FALSE;
	if (!selected) {
		return;
	}
	if (chip->reset_pending) {
		reset_registers(chip);
	}
	/* The mux acquired the previous command's channel during the last
	 * frame. GPIO data has only one frame of delay. */
	chip->reply = chip->asleep ? 0 : convert(chip);
}

static uint8 exchange(void *instance, uint8 byte)
{
	Converter *chip = instance;
	if (!chip->second_byte) {
		chip->command = (uint16)byte << 8;
		chip->second_byte = TRUE;
		return chip->reply >> 8;
	}
	chip->second_byte = FALSE;
	chip->sampled = chip->channel;
	chip->sampled_range = chip->control & DOUBLE_RANGE;
	chip->asleep = (chip->control & POWER_DOWN) != 0;
	program(chip, chip->command | byte);
	return chip->reply;
}

static const AthrillDeviceSpiPeripheralOps spi = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(spi), select_chip, exchange
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Converter *chip = calloc(1, sizeof(*chip));
	if (!chip) {
		return -1;
	}
	const AthrillDeviceNode *node = args->node;
	if (node->ops->get_u32(node->context, "athrill,vref-microvolt", 0, &chip->reference) != 0 ||
	    !chip->reference) {
		free(chip);
		return -1;
	}
	*instance = chip;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Converter *chip = instance;
	const AthrillDeviceResourceOps *resources = args->resources;
	if (resources->abi_minor < 35 ||
	    resources->struct_size < offsetof(AthrillDeviceResourceOps, get_analog_channel) +
		sizeof(resources->get_analog_channel) ||
	    !resources->get_analog_channel) {
		return -1;
	}
	for (unsigned i = 0; i < CHANNELS; i++) {
		Input *input = &chip->inputs[i];
		sint32 status = resources->get_analog_channel(args->context, i, &input->channel, &input->ops, &input->instance);
		if (status < 0) {
			return -1;
		}
		if (status > 0) {
			break;
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Converter *chip = instance;
	reset_registers(chip);
	chip->second_byte = FALSE;
	return 0;
}

static void converter_fields(void *instance, const AthrillStateIo *io)
{
	Converter *chip = instance;

	ATHRILL_STATE_U16(io, chip, command, UINT16_MAX);
	ATHRILL_STATE_U16(io, chip, reply, UINT16_MAX);
	ATHRILL_STATE_U16(io, chip, enabled, UINT16_MAX);
	ATHRILL_STATE_U8(io, chip, mode, AUTO_2);
	ATHRILL_STATE_U8(io, chip, last, CHANNELS - 1);
	ATHRILL_STATE_U8(io, chip, control, 0x7f);
	ATHRILL_STATE_U8(io, chip, direction, 15);
	ATHRILL_STATE_U8(io, chip, channel, CHANNELS - 1);
	ATHRILL_STATE_U8(io, chip, sampled, CHANNELS - 1);
	ATHRILL_STATE_U8(io, chip, sampled_range, DOUBLE_RANGE);
	ATHRILL_STATE_BOOL(io, chip, program_mask);
	ATHRILL_STATE_BOOL(io, chip, reset_pending);
	ATHRILL_STATE_BOOL(io, chip, asleep);
	ATHRILL_STATE_BOOL(io, chip, second_byte);
}

static const AthrillDeviceStateOps converter_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,ads7957", 1, NULL, converter_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_ads7957_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "ads7957", .model_version = "1", .create = create, .destroy = free,
	.spi = &spi, .connect = connect, .reset = reset, .state = &converter_state
};
