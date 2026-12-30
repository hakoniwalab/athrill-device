/*
 * The BCM2712 GPIO controller (brcm,brcmstb-gpio) for the Raspberry Pi 5
 * SD slot's card detect and power. Register description from OpenBSD
 * sys/dev/fdt/bcmstbgpio.c (ISC). There is no public BCM2712 manual.
 *
 * Each cell of brcm,gpio-bank-widths gives 1 to 32 pins in a 0x20 byte
 * bank. The two GPIO cells give the pin (bank * 32 + bit) and flags
 * (bit 0 active low). The controller deals in physical levels.
 *
 * 0x00 keeps what is written. DATA at 0x04 sets the latch for every pin.
 * It reads the latch for outputs and the level from outside for inputs.
 * IODIR at 0x08 selects inputs with ones. At reset all pins are inputs
 * and the other registers are zero. Bits beyond the width read as zero.
 *
 * The first block on the Raspberry Pi 5 has no interrupt. There are no
 * events here. EC (0x0C, polarity), EI (0x10, both edges), MASK (0x14,
 * enable) and LEVEL (0x18) keep their values. STAT (0x1C, write one to
 * clear) reads zero. The first nonzero MASK gives a warning.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>

#define BANK_SIZE 0x20U
#define PINS_PER_BANK 32U
#define DATA 0x04U
#define IODIR 0x08U
#define EC 0x0CU
#define EI 0x10U
#define MASK 0x14U
#define LEVEL 0x18U
#define STAT 0x1CU

struct Bank;

typedef struct {
	struct Bank *bank;
	uint32 bit;
} Pin;

typedef struct Bank {
	uint32 valid;
	Pin pins[PINS_PER_BANK];
	AthrillDeviceGpioLine lines[PINS_PER_BANK];
	uint32 word0;
	uint32 latch;
	uint32 driven;
	uint32 direction;
	uint32 ec;
	uint32 ei;
	uint32 mask;
	uint32 level;
} Bank;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *resource_context;
	uint64 base;
	uint32 bank_count;
	std_bool told_events;
	Bank banks[];
} BrcmstbGpio;

static void line_driven(void *context, std_bool level)
{
	const Pin *pin = context;

	if (level) {
		pin->bank->driven |= pin->bit;
	} else {
		pin->bank->driven &= ~pin->bit;
	}
}

/* The runtime takes a packed list of the pins that drive. */
static sint32 publish(const BrcmstbGpio *g, const Bank *bank)
{
	AthrillDeviceGpioLine lines[PINS_PER_BANK];
	uint32 outputs = bank->valid & ~bank->direction;
	uint32 levels = 0U;
	uint32 count = 0U;

	for (uint32 i = 0U; i < PINS_PER_BANK; i++) {
		if ((outputs & (1U << i)) != 0U) {
			lines[count] = bank->lines[i];
			levels |= ((bank->latch >> i) & 1U) << count;
			count++;
		}
	}
	if (count == 0U) {
		return 0;
	}
	return g->resources->publish_gpio_outputs(g->resource_context, lines, count, levels);
}

static Bank *word_bank(BrcmstbGpio *g, uint64 address, uint32 size, uint32 *offset)
{
	uint64 distance = address - g->base;

	if ((size != 4U) || ((address & 3U) != 0U) || (address < g->base) || (distance / BANK_SIZE >= g->bank_count)) {
		return NULL;
	}
	*offset = (uint32)(distance % BANK_SIZE);
	return &g->banks[distance / BANK_SIZE];
}

static sint32 gpio_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	uint32 offset;
	const Bank *bank = word_bank(instance, address, size, &offset);

	if (bank == NULL) {
		return -1;
	}
	switch (offset) {
	case DATA:
		*value = (bank->latch & ~bank->direction) | (bank->driven & bank->direction);
		break;
	case IODIR:
		*value = bank->direction;
		break;
	case EC:
		*value = bank->ec;
		break;
	case EI:
		*value = bank->ei;
		break;
	case MASK:
		*value = bank->mask;
		break;
	case LEVEL:
		*value = bank->level;
		break;
	case STAT:
		*value = 0U;
		break;
	default:
		*value = bank->word0;
		break;
	}
	return 0;
}

static sint32 gpio_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	BrcmstbGpio *g = instance;
	uint32 offset;
	Bank *bank = word_bank(g, address, size, &offset);
	uint32 bits;

	if (bank == NULL) {
		return -1;
	}
	bits = (uint32)value & bank->valid;
	switch (offset) {
	case DATA:
		if (bits != bank->latch) {
			bank->latch = bits;
			return publish(g, bank);
		}
		break;
	case IODIR:
		if (bits != bank->direction) {
			bank->direction = bits;
			return publish(g, bank);
		}
		break;
	case EC:
		bank->ec = bits;
		break;
	case EI:
		bank->ei = bits;
		break;
	case MASK:
		bank->mask = bits;
		if ((bits != 0U) && !g->told_events) {
			g->told_events = TRUE;
			fprintf(stderr, "WARNING: %s: firmware enables GPIO events, for which the node has no interrupts\n",
				g->node->path);
		}
		break;
	case LEVEL:
		bank->level = bits;
		break;
	case STAT:
		break;
	default:
		bank->word0 = bits;
		break;
	}
	return 0;
}

static const AthrillDeviceMmioOps gpio_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), gpio_mmio_read, gpio_mmio_write
};

static sint32 gpio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	uint64 base;
	uint64 size;
	uint32 cells;
	size_t count = 0U;
	uint32 width;
	BrcmstbGpio *g;

	if ((ops->struct_size < sizeof(*ops)) || (ops->get_reg == NULL) || (ops->get_u32 == NULL) ||
	    (ops->get_reg(node->context, 0U, &base, &size) != 0) || ((base & 3U) != 0U) ||
	    (ops->get_u32(node->context, "#gpio-cells", 0U, &cells) != 0) || (cells != 2U)) {
		return -1;
	}
	while (ops->get_u32(node->context, "brcm,gpio-bank-widths", (uint32)count, &width) == 0) {
		if ((width == 0U) || (width > PINS_PER_BANK) || (count >= size / BANK_SIZE) ||
		    (count > UINT32_MAX / PINS_PER_BANK)) {
			return -1;
		}
		count++;
	}
	if ((count == 0U) || (count > (SIZE_MAX - sizeof(*g)) / sizeof(Bank))) {
		return -1;
	}
	g = calloc(1U, sizeof(*g) + count * sizeof(Bank));
	if (g == NULL) {
		return -1;
	}
	g->node = node;
	g->base = base;
	g->bank_count = (uint32)count;
	for (uint32 i = 0U; i < g->bank_count; i++) {
		if (ops->get_u32(node->context, "brcm,gpio-bank-widths", i, &width) != 0) {
			free(g);
			return -1;
		}
		g->banks[i].valid = UINT32_MAX >> (PINS_PER_BANK - width);
	}
	*instance = g;
	return 0;
}

static sint32 gpio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	BrcmstbGpio *g = instance;
	const AthrillDeviceResourceOps *resources = args->resources;
	AthrillDeviceSpecifier spec = {0};

	g->resources = resources;
	g->resource_context = args->context;
	spec.provider = g->node->id;
	spec.provider_path = g->node->path;
	spec.provider_compatible = g->node->matched_compatible;
	spec.cell_count = 2U;
	for (uint32 i = 0U; i < g->bank_count; i++) {
		Bank *bank = &g->banks[i];

		for (uint32 j = 0U; j < PINS_PER_BANK && (bank->valid & (1U << j)) != 0U; j++) {
			Pin *pin = &bank->pins[j];

			pin->bank = bank;
			pin->bit = 1U << j;
			spec.cells[0] = i * PINS_PER_BANK + j;
			if ((resources->gpio_resolve(args->context, &spec, &bank->lines[j]) != 0) ||
			    (resources->gpio_subscribe(args->context, bank->lines[j], line_driven, pin) != 0)) {
				return -1;
			}
		}
	}
	return 0;
}

static sint32 gpio_reset(void *instance)
{
	BrcmstbGpio *g = instance;

	/* The levels from outside and the warning already given survive reset. */
	for (uint32 i = 0U; i < g->bank_count; i++) {
		Bank *bank = &g->banks[i];

		bank->word0 = 0U;
		bank->latch = 0U;
		bank->direction = bank->valid;
		bank->ec = 0U;
		bank->ei = 0U;
		bank->mask = 0U;
		bank->level = 0U;
	}
	return 0;
}

static sint32 gpio_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void gpio_fields(void *instance, const AthrillStateIo *io)
{
	BrcmstbGpio *g = instance;

	for (uint32 i = 0U; i < g->bank_count; i++) {
		ATHRILL_STATE_U32(io, g, banks[i].word0, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].latch, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].driven, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].direction, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].ec, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].ei, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].mask, UINT32_MAX);
		ATHRILL_STATE_U32(io, g, banks[i].level, UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, g, told_events);
}

static const AthrillDeviceStateOps gpio_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,brcmstb-gpio", 1, NULL, gpio_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_brcmstb_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "brcmstb-gpio", "1", NULL,
	gpio_create, free, &gpio_mmio, NULL, NULL, NULL,
	gpio_connect, gpio_reset, gpio_tick, NULL, NULL, &gpio_state
};
