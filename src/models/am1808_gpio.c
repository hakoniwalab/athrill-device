/* AM1808 GPIO, SPRUH82C 20.2-20.3.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"

#include <stdlib.h>

#define BANKS 9
#define PINS (BANKS * 16)
#define PAIRS 5
#define STRIDE 0x28

typedef struct {
	uint32 direction, output, input, rising, falling, status;
} Pair;

typedef struct Gpio Gpio;
typedef struct {
	Gpio *gpio;
	unsigned number;
	void (*changed)(void *, std_bool, std_bool);
	void *listener;
} Pin;

struct Gpio {
	Am1808Device device;
	Pair pairs[PAIRS];
	uint32 bank_enable;
	AthrillDeviceIrqLine irq[BANKS];
	AthrillDeviceGpioLine lines[PINS];
	Pin pins[PINS];
};

static uint32 levels(const Pair *pair)
{
	return (pair->input & pair->direction) | (pair->output & ~pair->direction);
}

static void update_irqs(Gpio *g, unsigned index)
{
	for (unsigned bank = 2 * index; bank < 2 * index + 2 && bank < BANKS; bank++) {
		uint32 bits = g->pairs[index].status >> (16 * (bank % 2));
		std_bool active = (g->bank_enable & (1U << bank)) && (bits & 0xffff);
		g->device.target_ops->irq_set(g->device.target, g->irq[bank], active);
	}
}

static void detect_edges(Gpio *g, unsigned index, uint32 before)
{
	Pair *pair = &g->pairs[index];
	uint32 after = levels(pair);
	pair->status |= (after & ~before & pair->rising) | (before & ~after & pair->falling);
	update_irqs(g, index);
}

static void driven(void *instance, std_bool high)
{
	Pin *pin = instance;
	Gpio *g = pin->gpio;
	unsigned index = pin->number / 32;
	Pair *pair = &g->pairs[index];
	uint32 bit = 1U << (pin->number % 32);
	uint32 before = levels(pair);
	if (high) {
		pair->input |= bit;
	} else {
		pair->input &= ~bit;
	}
	if (before != levels(pair)) {
		detect_edges(g, index, before);
	}
}

static void report_drive(Pin *pin)
{
	const Pair *pair = &pin->gpio->pairs[pin->number / 32];
	uint32 bit = 1U << (pin->number % 32);
	std_bool output = !(pair->direction & bit);
	pin->changed(pin->listener, output, output && (pair->output & bit));
}

sint32 am1808_gpio_watch(void *instance, uint32 number,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	Gpio *g = instance;
	if (number >= PINS || !changed || g->pins[number].changed) {
		return -1;
	}
	Pin *pin = &g->pins[number];
	pin->changed = changed;
	pin->listener = listener;
	report_drive(pin);
	return 0;
}

static void publish(Gpio *g, unsigned index, uint32 changed)
{
	AthrillDeviceGpioLine lines[32];
	uint32 count = 0, values = 0;
	Pair *pair = &g->pairs[index];
	for (unsigned bit = 0; bit < 32 && 32 * index + bit < PINS; bit++) {
		if (changed & (1U << bit)) {
			Pin *pin = &g->pins[32 * index + bit];
			if (pin->changed) {
				report_drive(pin);
			}
			lines[count] = g->lines[pin->number];
			values |= ((levels(pair) >> bit) & 1U) << count;
			count++;
		}
	}
	if (count) {
		g->device.resources->publish_gpio_outputs(g->device.context, lines, count, values);
	}
}

static uint32 read_pair(const Pair *pair, unsigned offset)
{
	switch (offset) {
	case 0x00:
		return pair->direction;
	case 0x04:
	case 0x08:
	case 0x0c:
		return pair->output;
	case 0x10:
		return levels(pair);
	case 0x14:
	case 0x18:
		return pair->rising;
	case 0x1c:
	case 0x20:
		return pair->falling;
	case 0x24:
		return pair->status;
	default:
		return 0;
	}
}

static sint32 gpio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Gpio *g = instance;
	if (!value || !am1808_access(&g->device, address, size, 0x1000)) {
		return -1;
	}
	uint32 offset = (uint32)(address - g->device.base) & ~3U;
	uint32 word = 0;
	if (offset == 0) {
		word = 0x44830105;
	} else if (offset == 8) {
		word = g->bank_enable;
	} else if (offset >= 0x10 && offset < 0x10 + PAIRS * STRIDE) {
		offset -= 0x10;
		word = read_pair(&g->pairs[offset / STRIDE], offset % STRIDE);
	}
	*value = am1808_extract(word, address, size);
	return 0;
}

static void write_pair(Gpio *g, unsigned index, unsigned offset, uint32 value, uint32 mask)
{
	Pair *pair = &g->pairs[index];
	uint32 before = levels(pair);
	uint32 direction = pair->direction;
	switch (offset) {
	case 0x00:
		pair->direction = (direction & ~mask) | value;
		break;
	case 0x04:
		pair->output = (pair->output & ~mask) | value;
		break;
	case 0x08:
		pair->output |= value;
		break;
	case 0x0c:
		pair->output &= ~value;
		break;
	case 0x14:
		pair->rising |= value;
		break;
	case 0x18:
		pair->rising &= ~value;
		break;
	case 0x1c:
		pair->falling |= value;
		break;
	case 0x20:
		pair->falling &= ~value;
		break;
	case 0x24:
		pair->status &= ~value;
		break;
	default:
		return;
	}
	detect_edges(g, index, before);
	publish(g, index, (direction ^ pair->direction) | ((before ^ levels(pair)) & ~pair->direction));
}

static sint32 gpio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Gpio *g = instance;
	if (!am1808_access(&g->device, address, size, 0x1000)) {
		return -1;
	}
	uint32 offset = (uint32)(address - g->device.base) & ~3U;
	if (offset == 8) {
		g->bank_enable = am1808_merge(g->bank_enable, address, size, (uint32)value) & 0x1ff;
		for (unsigned index = 0; index < PAIRS; index++) {
			update_irqs(g, index);
		}
	} else if (offset >= 0x10 && offset < 0x10 + PAIRS * STRIDE) {
		offset -= 0x10;
		unsigned index = offset / STRIDE;
		uint32 mask = am1808_merge(0, address, size, UINT32_MAX);
		if (index == PAIRS - 1) {
			mask &= 0xffff;
		}
		write_pair(g, index, offset % STRIDE, am1808_merge(0, address, size, (uint32)value) & mask, mask);
	}
	return 0;
}

static sint32 gpio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Gpio *g = calloc(1, sizeof(*g));
	if (!g || am1808_init(&g->device, args, 0xd8) != 0) {
		free(g);
		return -1;
	}
	for (unsigned i = 0; i < PAIRS; i++) {
		g->pairs[i].direction = i == PAIRS - 1 ? 0xffff : UINT32_MAX;
	}
	*instance = g;
	return 0;
}

static sint32 gpio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Gpio *g = instance;
	am1808_connect(&g->device, args);
	const AthrillDeviceNode *node = g->device.node;
	const AthrillDeviceResourceOps *resources = args->resources;
	for (unsigned i = 0; i < BANKS; i++) {
		if (resources->get_interrupt(args->context, NULL, i, &g->irq[i]) != 0) {
			return -1;
		}
	}
	for (unsigned i = 0; i < PINS; i++) {
		AthrillDeviceSpecifier spec = { .provider = node->id, .provider_path = node->path,
			.provider_compatible = node->matched_compatible, .cell_count = 2, .cells = { i, 0 } };
		g->pins[i] = (Pin){ .gpio = g, .number = i };
		std_bool high;
		if (resources->gpio_resolve(args->context, &spec, &g->lines[i]) != 0 ||
		    resources->gpio_subscribe(args->context, g->lines[i], driven, &g->pins[i]) != 0 ||
		    resources->gpio_read(args->context, g->lines[i], &high) != 0) {
			return -1;
		}
		driven(&g->pins[i], high);
	}
	uint32 pin;
	for (unsigned i = 0; node->ops->get_u32 &&
	     node->ops->get_u32(node->context, "athrill,pull-up", i, &pin) == 0; i++) {
		if (pin >= PINS || resources->gpio_drive(args->context, g->lines[pin], TRUE) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 gpio_reset(void *instance)
{
	Gpio *g = instance;
	g->bank_enable = 0;
	for (unsigned i = 0; i < PAIRS; i++) {
		Pair *pair = &g->pairs[i];
		uint32 direction = i == PAIRS - 1 ? 0xffff : UINT32_MAX;
		uint32 released = direction & ~pair->direction;
		*pair = (Pair){ .direction = direction, .input = pair->input };
		update_irqs(g, i);
		publish(g, i, released);
	}
	return 0;
}

static sint32 gpio_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void gpio_fields(void *instance, const AthrillStateIo *io)
{
	Gpio *g = instance;

	for (unsigned i = 0; i < PAIRS; i++) {
		uint32 mask = i == PAIRS - 1 ? 0xffff : UINT32_MAX;
		ATHRILL_STATE_U32(io, g, pairs[i].direction, mask);
		ATHRILL_STATE_U32(io, g, pairs[i].output, mask);
		ATHRILL_STATE_U32(io, g, pairs[i].input, mask);
		ATHRILL_STATE_U32(io, g, pairs[i].rising, mask);
		ATHRILL_STATE_U32(io, g, pairs[i].falling, mask);
		ATHRILL_STATE_U32(io, g, pairs[i].status, mask);
	}
	ATHRILL_STATE_U32(io, g, bank_enable, 0x1ff);
}

static const AthrillDeviceStateOps gpio_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,dm6441-gpio", 1, NULL, gpio_fields, NULL, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), gpio_read, gpio_write
};

const AthrillDeviceModelOps athrill_device_am1808_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-gpio", "1", NULL,
	gpio_create, free, &mmio, NULL, NULL, NULL, gpio_connect, gpio_reset, gpio_tick, NULL, NULL, &gpio_state
};
