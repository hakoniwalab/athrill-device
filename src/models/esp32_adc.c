/* ESP32-C3 and ESP32-S3 A/D converters. See docs/design/state/esp32-adc.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { UNITS = 2, INPUTS = 20, KEPT = 18 };
enum { CTRL, CTRL2, ONETIME = 6, CLKM = 13 };
enum { READER1, MEAS1 = 2, ATTEN1 = 4, READER2 = 8, MEAS2 = 10, ATTEN2 = 12 };
enum { INT_ENA = 0x40, INT_RAW = 0x44, INT_ST = 0x48, INT_CLR = 0x4c };

#define INT_MASK 0xfc000000U
#define TIMER_EN (1U << 24)
#define START_FORCE (1U << 18)

typedef struct {
	uint32 offset, mask, reset;
} Register;

typedef struct {
	uint32 window, clocks, channels[UNITS];
	uint32 count;
	Register reg[KEPT];
	uint32 start[UNITS], start_bit;
	uint32 reader[UNITS], divider_shift;
	uint32 invert[UNITS], invert_bit[UNITS];
} Chip;

static const Chip c3 = {
	.window = 0x400, .clocks = 2, .channels = {5, 1}, .count = KEPT,
	.reg = {
		{0x00, 0xd883ffc3, 0x40038240},
		{0x04, 0x01fff7ff, 0x0000a1fe},
		{0x08, 0xfc000000, 0},
		{0x0c, 0x00ffffff, 0x00ff0808},
		{0x18, 0x00ffffff, 0},
		{0x1c, 0x00ffffff, 0},
		{0x20, 0xff800000, 0x1a000000},
		{0x24, 0x00001ffc, 0x00000900},
		{0x28, 0x83fc0000, 0x03740000},
		{0x34, 0x7fffffef, 0x0003ffed},
		{0x38, 0x7fffffef, 0x0003ffed},
		{0x3c, 0xc8000000, 0},
		{0x50, 0xc000ffff, 0x000000ff},
		{0x54, 0x007fffff, 4},
		{0x58, 0x007fe000, 0x00018000},
		{0x5c, 0x0000ffff, 0x00004002},
		{0x60, 0x0001ffff, 0x00008000},
		{0x3fc, UINT32_MAX, 0x02007171}
	},
	.start = {ONETIME, ONETIME}, .start_bit = 29,
	.reader = {CTRL, CTRL}, .divider_shift = 7,
	.invert = {CTRL2, CTRL2}, .invert_bit = {9, 10}
};

static const Chip s3 = {
	.window = 0x40, .clocks = 1, .channels = {10, 10}, .count = 14,
	.reg = {
		{0x00, 0x37fc00ff, 0x20040002},
		{0x08, 0xff000000, 0},
		{0x0c, 0xfffe0000, 0},
		{0x10, 0x80000000, 0},
		{0x14, UINT32_MAX, UINT32_MAX},
		{0x18, UINT32_MAX, 0x000a000a},
		{0x1c, 0xffff007f, 0x000a0000},
		{0x20, 0x0fffffff, 0x007338f3},
		{0x24, 0x67ff00ff, 0x40050002},
		{0x2c, 0xfffffff8, 0x07020200},
		{0x30, 0xfffe0000, 0},
		{0x34, 0xf0000000, 0},
		{0x38, UINT32_MAX, UINT32_MAX},
		{0x3c, 0xe0000000, 0}
	},
	.start = {MEAS1, MEAS2}, .start_bit = 17,
	.reader = {READER1, READER2}, .divider_shift = 0,
	.invert = {READER1, READER2}, .invert_bit = {28, 29}
};

typedef struct {
	const AthrillDeviceAnalogInputOps *ops;
	void *instance;
	uint32 channel;
} Input;

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size;
	AthrillClockRate rate;
	uint32 src[2];
	std_bool has_line;
	AthrillDeviceIrqLine line;
	Input inputs[INPUTS];
	uint32 full[4];

	uint32 kept[KEPT], raw, ena;
	uint16 data[UNITS];
	std_bool done[UNITS];
	uint64 due[UNITS];
	uint8 chan[UNITS], att[UNITS];
	std_bool irq;
} Esp32Adc;

static uint64 length(const Esp32Adc *adc, uint32 u)
{
	const Chip *chip = adc->chip;
	uint32 div = (adc->kept[chip->reader[u]] >> chip->divider_shift) & 255U;
	uint64 counts = 25U * (div < 2 ? 2 : div);
	uint64 hz = adc->src[0];

	if (chip == &c3 && (adc->kept[CLKM] >> 21) == 1U) {
		uint32 clock = adc->kept[CLKM];
		uint32 num = (clock & 255U) + 1U;
		uint32 b = (clock >> 8) & 63U;
		uint32 a = (clock >> 14) & 63U;

		/* Scale both sides so the PLL fraction survives until the final rounding. */
		hz = adc->src[1];
		if (a) {
			hz *= a;
			counts *= num * a + b;
		} else {
			counts *= num;
		}
	}
	return athrill_clocks_until_counts_up(adc->rate, counts, hz, 0);
}

static void start(Esp32Adc *adc, uint32 u, uint32 channel, uint32 attenuation, uint64 now)
{
	uint64 delay = length(adc, u);

	adc->chan[u] = channel;
	adc->att[u] = attenuation;
	adc->done[u] = FALSE;
	adc->due[u] = delay > UINT64_MAX - now ? UINT64_MAX : now + delay;
}

static uint16 sample(const Esp32Adc *adc, uint32 u)
{
	const Chip *chip = adc->chip;
	uint32 voltage = 0;
	uint32 channel = adc->chan[u];

	if (channel < chip->channels[u]) {
		const Input *input = &adc->inputs[channel + u * chip->channels[0]];

		if (input->ops && input->ops->analog_input(input->instance, input->channel, &voltage) != 0) {
			voltage = 0;
		}
	}
	uint64 code = (uint64)voltage * 4096U / adc->full[adc->att[u]];

	if (code > 4095U) {
		code = 4095U;
	}
	if (adc->kept[chip->invert[u]] & (1U << chip->invert_bit[u])) {
		code = 4095U - code;
	}
	return (uint16)code;
}

static std_bool interrupt(Esp32Adc *adc)
{
	std_bool high = (adc->raw & adc->ena) != 0;

	if (high == adc->irq) {
		return FALSE;
	}
	adc->irq = high;
	if (adc->has_line) {
		adc->ops->irq_set(adc->target, adc->line, high);
	}
	return adc->has_line;
}

static std_bool advance(Esp32Adc *adc, uint64 now)
{
	/* Finish both conversions before a listener can read either result. */
	for (uint32 u = 0; u < UNITS; u++) {
		if (!adc->due[u] || adc->due[u] > now) {
			continue;
		}
		adc->data[u] = sample(adc, u);
		adc->due[u] = 0;
		adc->chan[u] = 0;
		adc->att[u] = 0;
		if (adc->chip == &c3) {
			adc->raw |= 1U << (31U - u);
		} else {
			adc->done[u] = TRUE;
		}
	}
	return interrupt(adc);
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Esp32Adc *adc = instance;
	uint64 next = ATHRILL_DEVICE_NO_EVENT;

	advance(adc, now);
	for (uint32 u = 0; u < UNITS; u++) {
		if (adc->due[u] && adc->due[u] - now < next) {
			next = adc->due[u] - now;
		}
	}
	result->next_event_interval = next;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static std_bool valid(const Esp32Adc *adc, uint64 address, uint32 size)
{
	return size == 4U && !(address & 3U) && address - adc->base <= adc->size - 4U;
}

static uint32 index_of(const Chip *chip, uint64 offset)
{
	for (uint32 k = 0; k < chip->count; k++) {
		if (chip->reg[k].offset == offset) {
			return k;
		}
	}
	return chip->count;
}

static uint32 read_word(const Esp32Adc *adc, uint64 offset)
{
	const Chip *chip = adc->chip;
	uint32 k = index_of(chip, offset);

	if (chip == &c3) {
		switch (offset) {
		case INT_ENA:
			return adc->ena;
		case INT_RAW:
			return adc->raw;
		case INT_ST:
			return adc->raw & adc->ena;
		case 0x2c:
			return adc->data[0];
		case 0x30:
			return adc->data[1];
		}
	} else {
		for (uint32 u = 0; u < UNITS; u++) {
			if (k == chip->start[u]) {
				return adc->kept[k] | (adc->done[u] << 16) | adc->data[u];
			}
		}
	}
	return k < chip->count ? adc->kept[k] : 0;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32Adc *adc = instance;

	if (!valid(adc, address, size)) {
		return -1;
	}
	advance(adc, adc->ops->time_now(adc->target));
	*value = read_word(adc, address - adc->base);
	return 0;
}

static void trigger(Esp32Adc *adc, uint32 k, uint32 value, uint64 now)
{
	const Chip *chip = adc->chip;

	for (uint32 u = 0; u < UNITS; u++) {
		if (k != chip->start[u]) {
			continue;
		}
		if (chip == &c3) {
			if (value & (1U << (31U - u))) {
				start(adc, u, (value >> 25) & 15U, (value >> 23) & 3U, now);
			}
		} else if (value & START_FORCE) {
			uint32 pads = (value >> 19) & 0xfffU;
			uint32 channel = pads ? (uint32)__builtin_ctz(pads) : 15U;
			uint32 atten = adc->kept[u ? ATTEN2 : ATTEN1];

			start(adc, u, channel, (atten >> (2U * channel)) & 3U, now);
		}
	}
}

static void write_word(Esp32Adc *adc, uint64 offset, uint32 value, uint64 now)
{
	const Chip *chip = adc->chip;
	uint32 k = index_of(chip, offset);

	if (k < chip->count) {
		uint32 old = adc->kept[k];

		adc->kept[k] = value & chip->reg[k].mask;
		uint32 rising = adc->kept[k] & ~old;

		if (rising & (1U << chip->start_bit)) {
			trigger(adc, k, value, now);
		}
		if (chip == &c3 && k == CTRL2 && (rising & TIMER_EN)) {
			fprintf(stderr, "esp32c3-saradc: scanning by the timer gives no samples. "
				"ESP-IDF's bootloader starts it for random numbers, and does not need them\n");
		}
	} else if (chip == &c3 && offset == INT_ENA) {
		adc->ena = value & INT_MASK;
	} else if (chip == &c3 && offset == INT_CLR) {
		adc->raw &= ~value;
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32Adc *adc = instance;

	if (!valid(adc, address, size)) {
		return -1;
	}
	uint64 now = adc->ops->time_now(adc->target);
	std_bool changed = advance(adc, now);
	uint64 before[UNITS] = {adc->due[0], adc->due[1]};

	write_word(adc, address - adc->base, (uint32)value, now);
	if (interrupt(adc) || changed) {
		adc->ops->end_batch(adc->target);
	}
	if (adc->due[0] != before[0] || adc->due[1] != before[1]) {
		adc->resources->request_tick(adc->context);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *chip)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const char *clocks = "athrill,clock-frequencies";
	const char *scale = "athrill,full-scale-microvolt";
	const void *data;
	uint32 length, src[2] = {0};
	uint32 full[4] = {1100000, 1466667, 2200000, 4400000};
	uint64 base, size, extra, extra_size;

	if (!args->target_ops || !args->target_ops->time_now || !args->target_ops->time_frequency_hz ||
	    !ops->get_reg || !ops->get_property || !ops->get_u32 ||
	    ops->get_reg(node->context, 0, &base, &size) != 0 || (base & 3U) || size < chip->window ||
	    (chip == &s3 && size != chip->window) || ops->get_reg(node->context, 1, &extra, &extra_size) == 0 ||
	    ops->get_property(node->context, clocks, &data, &length) != 0 || length != 4U * chip->clocks) {
		return -1;
	}
	for (uint32 i = 0; i < chip->clocks; i++) {
		if (ops->get_u32(node->context, clocks, i, &src[i]) != 0 || !src[i]) {
			return -1;
		}
	}
	if (ops->get_property(node->context, scale, &data, &length) == 0) {
		if (length != sizeof(full)) {
			return -1;
		}
		for (uint32 i = 0; i < 4; i++) {
			if (ops->get_u32(node->context, scale, i, &full[i]) != 0 || !full[i]) {
				return -1;
			}
		}
	}
	uint64 hz = args->target_ops->time_frequency_hz(args->target);
	std_bool has_line = ops->get_property(node->context, "interrupts", &data, &length) == 0;

	if (!hz || (has_line && (chip == &s3 || !length || !args->target_ops->irq_set ||
	    !args->target_ops->end_batch)) ||
	    ops->get_property(node->context, "interrupts-extended", &data, &length) == 0) {
		return -1;
	}
	Esp32Adc *adc = calloc(1, sizeof(*adc));

	if (!adc) {
		return -1;
	}
	adc->chip = chip;
	adc->ops = args->target_ops;
	adc->target = args->target;
	adc->base = base;
	adc->size = size;
	adc->rate.hz = hz;
	adc->src[0] = src[0];
	adc->src[1] = src[1];
	adc->has_line = has_line;
	memcpy(adc->full, full, sizeof(full));
	*instance = adc;
	return 0;
}

static sint32 create_c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &c3);
}

static sint32 create_s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &s3);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Esp32Adc *adc = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceIrqLine extra;

	if (!ops->request_tick || ops->abi_minor < 35 ||
	    ops->struct_size < offsetof(AthrillDeviceResourceOps, get_analog_channel) + sizeof(ops->get_analog_channel) ||
	    !ops->get_analog_channel ||
	    (adc->has_line && (!ops->get_interrupt || ops->get_interrupt(args->context, NULL, 0, &adc->line) != 0 ||
	     ops->get_interrupt(args->context, NULL, 1, &extra) == 0))) {
		return -1;
	}
	adc->resources = ops;
	adc->context = args->context;
	uint32 count = adc->chip->channels[0] + adc->chip->channels[1];

	for (uint32 i = 0; i <= count; i++) {
		Input input;
		sint32 status = ops->get_analog_channel(args->context, i, &input.channel, &input.ops, &input.instance);

		if (status > 0) {
			return 0;
		}
		if (status < 0 || i == count || (input.ops && !input.ops->analog_input)) {
			return -1;
		}
		adc->inputs[i] = input;
	}
	return -1;
}

static sint32 reset(void *instance)
{
	Esp32Adc *adc = instance;

	for (uint32 k = 0; k < adc->chip->count; k++) {
		adc->kept[k] = adc->chip->reg[k].reset;
	}
	adc->raw = 0;
	adc->ena = 0;
	memset(adc->data, 0, sizeof(adc->data));
	memset(adc->done, 0, sizeof(adc->done));
	memset(adc->due, 0, sizeof(adc->due));
	memset(adc->chan, 0, sizeof(adc->chan));
	memset(adc->att, 0, sizeof(adc->att));
	interrupt(adc);
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32Adc *adc = instance;
	const Chip *chip = adc->chip;

	for (uint32 k = 0; k < chip->count; k++) {
		uint32 mask = chip->reg[k].mask;
		uint32 value = ATHRILL_STATE_U32(io, adc, kept[k], mask);

		if (value & ~mask) {
			io->refuse(io->context, "reserved ADC register bits");
		}
	}
	uint32 raw = ATHRILL_STATE_U32(io, adc, raw, INT_MASK);
	uint32 ena = ATHRILL_STATE_U32(io, adc, ena, INT_MASK);

	if ((raw | ena) & ~INT_MASK) {
		io->refuse(io->context, "reserved ADC interrupt bits");
	}
	for (uint32 u = 0; u < UNITS; u++) {
		ATHRILL_STATE_U16(io, adc, data[u], 4095);
		std_bool done = ATHRILL_STATE_BOOL(io, adc, done[u]);
		uint64 due = ATHRILL_STATE_U64(io, adc, due[u]);
		uint8 channel = ATHRILL_STATE_U8(io, adc, chan[u], 15);
		uint8 attenuation = ATHRILL_STATE_U8(io, adc, att[u], 3);

		if ((!due && (channel || attenuation)) || (due && done)) {
			io->refuse(io->context, "inconsistent ADC conversion");
		}
		if (chip == &c3 ? done : (raw || ena)) {
			io->refuse(io->context, "ADC state belongs to the other chip");
		}
	}
	std_bool irq = ATHRILL_STATE_BOOL(io, adc, irq);

	if (irq != ((raw & ena) != 0)) {
		io->refuse(io->context, "ADC interrupt disagrees with status");
	}
}

static const AthrillDeviceStateOps state_c3 = {
	ATHRILL_STATE_ABI, sizeof(state_c3), "espressif,esp32c3-saradc", 1, NULL, fields, NULL, NULL
};

static const AthrillDeviceStateOps state_s3 = {
	ATHRILL_STATE_ABI, sizeof(state_s3), "espressif,esp32s3-sens-adc", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_saradc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-saradc", "1", NULL,
	create_c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_c3
};

const AthrillDeviceModelOps athrill_device_esp32s3_sens_adc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-sens-adc", "1", NULL,
	create_s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_s3
};
