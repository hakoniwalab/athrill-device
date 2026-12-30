/* ESP32-C3 system registers. See docs/design/state/esp32c3-system.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { CPU_PER_CONF = 0x08 / 4, SYSCLK_CONF = 0x58 / 4, WORDS = 0x1000 / 4 };
#define SYSCLK_MASK 0xfffU

/* The former register block's reset image, indexed by word offset. */
static const uint32 initial[WORDS] = {
	[0x04 / 4] = 0xc0, [CPU_PER_CONF] = 0xc, [0x0c / 4] = 1,
	[0x10 / 4] = 0xf9c1e06f, [0x14 / 4] = 0x200, [0x1c / 4] = 0x1fe,
	[0x20 / 4] = 0xff, [0x24 / 4] = 0x2001001, [0x38 / 4] = 1,
	[0x3c / 4] = 1, [0x40 / 4] = 5, [0x48 / 4] = 0x7ff00000,
	[0x54 / 4] = 1, [SYSCLK_CONF] = 1, [0x5c / 4] = 3, [0x60 / 4] = 3,
	[0x64 / 4] = 3, [0x68 / 4] = 3, [0xffc / 4] = 0x2007150
};

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	uint64 base;
	uint32 clocks[2];
	uint32 reg[WORDS];
	uint32 hz;
	std_bool warned;
} System;

/* TRM 1.4, table 6.2-2. Both PLL settings give the same two CPU rates. */
static uint64 frequency(const System *s, uint32 sysclk, uint32 cpu)
{
	uint32 source = (sysclk >> 10) & 3U;
	uint32 divider = (sysclk & 1023U) + 1U;
	uint32 period = cpu & 3U;

	if (source == 0 || source == 2) {
		return s->clocks[source / 2] / divider;
	}
	if (source == 1 && period < 2) {
		return period == 0 ? 80000000U : 160000000U;
	}
	return ATHRILL_DEVICE_NO_EVENT;
}

static void tell(System *s)
{
	s->ops->set_cpu_clock(s->target, s->hz);
}

static sint32 reset(void *instance)
{
	System *s = instance;

	memcpy(s->reg, initial, sizeof(initial));
	if (s->ops) {
		s->hz = s->clocks[0] / 2;
		tell(s);
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	const char *name = "athrill,clock-frequencies";
	const void *data;
	uint32 length;
	uint64 base, second, size;
	System *s = calloc(1, sizeof(*s));

	if (!s) {
		return -1;
	}
	if (node->ops->get_reg(node->context, 0, &base, &size) || size != 0x28 ||
	    node->ops->get_reg(node->context, 1, &second, &size) || second != base + 0x38 ||
	    size != 0xfc8 || node->ops->get_reg(node->context, 2, &second, &size) == 0 ||
	    node->ops->get_property(node->context, name, &data, &length) || length != 8 ||
	    node->ops->get_u32(node->context, name, 0, &s->clocks[0]) || !s->clocks[0] ||
	    node->ops->get_u32(node->context, name, 1, &s->clocks[1]) || !s->clocks[1]) {
		free(s);
		return -1;
	}
	s->base = base;
	if (ops && ops->abi_minor >= 39 &&
	    ops->struct_size >= offsetof(AthrillDeviceTargetOps, set_cpu_clock) + sizeof(ops->set_cpu_clock) &&
	    ops->set_cpu_clock) {
		if (!ops->end_batch) {
			free(s);
			return -1;
		}
		s->ops = ops;
		s->target = args->target;
	}
	*instance = s;
	return 0;
}

static std_bool valid(uint64 offset, uint32 size)
{
	return (size == 1 || size == 2 || size == 4) &&
	       (offset <= 0x28 - size || (offset >= 0x38 && offset <= 0x1000 - size));
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *result)
{
	System *s = instance;
	uint64 offset = address - s->base;

	if (!result || !valid(offset, size)) {
		return -1;
	}
	/* As in register-block, a read selects lanes from the aligned word. */
	uint32 value = s->reg[offset / 4] >> (8 * (offset % 4));
	*result = value & (UINT32_MAX >> (32 - 8 * size));
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	System *s = instance;
	uint64 offset = address - s->base;

	if (!valid(offset, size)) {
		return -1;
	}
	std_bool clock_write = FALSE;
	for (unsigned i = 0; i < size; i++) {
		uint32 word = (offset + i) / 4;
		if (word == SYSCLK_CONF || word == CPU_PER_CONF) {
			clock_write = TRUE;
		}
		uint32 shift = 8 * ((offset + i) % 4);
		uint32 mask = 0xffU << shift;

		if (word == SYSCLK_CONF) {
			mask &= SYSCLK_MASK;
		}
		s->reg[word] = (s->reg[word] & ~mask) | (((uint32)value << shift) & mask);
		value >>= 8;
	}
	if (clock_write && s->ops) {
		uint64 hz = frequency(s, s->reg[SYSCLK_CONF], s->reg[CPU_PER_CONF]);

		if (hz == ATHRILL_DEVICE_NO_EVENT && !s->warned) {
			fprintf(stderr, "esp32c3-system: reserved CPU clock selection, keeping the previous rate\n");
			s->warned = TRUE;
		}
		if (hz != ATHRILL_DEVICE_NO_EVENT && hz != s->hz) {
			s->hz = (uint32)hz;
			tell(s);
			s->ops->end_batch(s->target);
		}
	}
	return 0;
}

static void system_fields(void *instance, const AthrillStateIo *io)
{
	System *s = instance;
	uint32 cpu = 0, sysclk = 0;

	for (unsigned i = 0; i < WORDS; i++) {
		if (i >= 0x28 / 4 && i < 0x38 / 4) {
			continue;
		}
		uint32 word = ATHRILL_STATE_U32(io, s, reg[i], UINT32_MAX);
		if (i == SYSCLK_CONF) {
			sysclk = word;
		} else if (i == CPU_PER_CONF) {
			cpu = word;
		}
	}
	if (sysclk & ~SYSCLK_MASK) {
		io->refuse(io->context, "read-only SYSCLK_CONF bits");
	}
	if (!s->ops) {
		return;
	}
	uint32 hz = ATHRILL_STATE_U32(io, s, hz, UINT32_MAX);
	uint64 selected = frequency(s, sysclk, cpu);
	if (selected != ATHRILL_DEVICE_NO_EVENT && hz != selected) {
		io->refuse(io->context, "inconsistent CPU clock");
	}
}

static void loaded(void *instance)
{
	System *s = instance;

	if (s->ops) {
		tell(s);
	}
}

static const AthrillDeviceStateOps system_state = {
	ATHRILL_STATE_ABI, sizeof(system_state), "espressif,esp32c3-system", 1, NULL,
	system_fields, loaded, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

const AthrillDeviceModelOps athrill_device_esp32c3_system_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-system", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, NULL, reset, NULL, NULL, NULL, &system_state
};
