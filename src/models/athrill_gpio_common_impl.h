/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_GPIO_COMMON_IMPL_H
#define ATHRILL_GPIO_COMMON_IMPL_H

#include "athrill_device_if.h"

/* One bank. A set direction bit drives the latch. The outside sample survives
 * output mode and reset. Trigger masks may overlap, including both edges. */
typedef struct {
	uint32 low, high, rising, falling;
} AthrillGpioTriggers;

typedef struct {
	uint32 outputs, levels;
} AthrillGpioSample;

typedef struct AthrillGpioBank AthrillGpioBank;

typedef struct {
	AthrillGpioBank *bank;
	uint32 bit;
} AthrillGpioPin;

struct AthrillGpioBank {
	uint32 inputs, outputs, latch, pending, enabled;
	AthrillGpioTriggers triggers;
	uint32 valid, asserted, irq_count;
	uint32 routes[2];
	AthrillDeviceIrqLine irqs[2];
	AthrillDeviceGpioLine lines[32];
	AthrillGpioPin pins[32];
	const AthrillDeviceTargetOps *target_ops;
	const AthrillDeviceResourceOps *resources;
	void *target, *context;
};

static inline uint32 athrill_gpio_levels(const AthrillGpioBank *bank)
{
	return (bank->latch & bank->outputs) | (bank->inputs & ~bank->outputs);
}

static inline AthrillGpioSample athrill_gpio_sample(const AthrillGpioBank *bank)
{
	return (AthrillGpioSample){ bank->outputs, athrill_gpio_levels(bank) };
}

/* Compact the even bits of a word into a 16-bit pin mask. Shift the word
 * right once before calling for the other plane of two-bit fields. */
static inline uint32 athrill_gpio_unpack(uint32 bits)
{
	bits &= 0x55555555U;
	bits = (bits | (bits >> 1)) & 0x33333333U;
	bits = (bits | (bits >> 2)) & 0x0f0f0f0fU;
	bits = (bits | (bits >> 4)) & 0x00ff00ffU;
	return (bits | (bits >> 8)) & 0xffffU;
}

/* Pack only changed pins in ascending order. The runtime takes one bit per
 * entry, even when the physical pin numbers are far apart. */
static inline sint32 athrill_gpio_publish(AthrillGpioBank *bank, uint32 changed)
{
	AthrillDeviceGpioLine lines[32];
	uint32 count = 0U, values = 0U;
	uint32 levels = athrill_gpio_levels(bank);

	while (changed) {
		uint32 pin = (uint32)__builtin_ctz(changed);
		lines[count] = bank->lines[pin];
		values |= ((levels >> pin) & 1U) << count++;
		changed &= changed - 1U;
	}
	return count ? bank->resources->publish_gpio_outputs(bank->context, lines, count, values) : 0;
}

static inline uint32 athrill_gpio_active(const AthrillGpioBank *bank)
{
	uint32 active = 0U;
	for (uint32 i = 0U; i < bank->irq_count; i++) {
		if (bank->pending & bank->enabled & bank->routes[i]) {
			active |= 1U << i;
		}
	}
	return active;
}

/* The target can finish an interrupt without notifying the device. Raise it
 * again on a tick if the cause still holds and the handler has finished. */
static inline void athrill_gpio_interrupts(AthrillGpioBank *bank, std_bool tick)
{
	uint32 active = athrill_gpio_active(bank);
	uint32 changed = active ^ bank->asserted;
	bank->asserted = active;
	for (uint32 i = 0U; i < bank->irq_count; i++) {
		uint32 bit = 1U << i;
		if ((changed & bit) || (tick && (active & bit) &&
		    !bank->target_ops->irq_is_active(bank->target, bank->irqs[i]))) {
			(void)bank->target_ops->irq_set(bank->target, bank->irqs[i], (active & bit) != 0U);
		}
	}
	if (changed && active && bank->resources->request_tick) {
		bank->resources->request_tick(bank->context);
	}
}

static inline sint32 athrill_gpio_update(AthrillGpioBank *bank, AthrillGpioSample before, uint32 clear)
{
	uint32 levels = athrill_gpio_levels(bank);
	uint32 changed = levels ^ before.levels;
	const AthrillGpioTriggers *t = &bank->triggers;
	uint32 events = (levels & t->high) | (~levels & t->low) |
		(changed & ((levels & t->rising) | (~levels & t->falling)));

	bank->pending = (bank->pending & ~clear) | (events & bank->valid);
	athrill_gpio_interrupts(bank, FALSE);
	return athrill_gpio_publish(bank, (before.outputs ^ bank->outputs) | (changed & bank->outputs));
}

static inline void athrill_gpio_input(void *context, std_bool high)
{
	AthrillGpioPin *pin = context;
	AthrillGpioBank *bank = pin->bank;
	AthrillGpioSample before = athrill_gpio_sample(bank);
	if (high) {
		bank->inputs |= pin->bit;
	} else {
		bank->inputs &= ~pin->bit;
	}
	if (bank->outputs & pin->bit) {
		/* The runtime just put the outside level on the line. */
		(void)athrill_gpio_publish(bank, pin->bit);
	} else if ((before.levels ^ bank->inputs) & pin->bit) {
		(void)athrill_gpio_update(bank, before, 0U);
	}
}

/* A bank may have a single combined interrupt, or two separately routed
 * lines. The caller supplies the two groups and whether combining is allowed. */
static inline sint32 athrill_gpio_connect(AthrillGpioBank *bank, const AthrillDeviceCreateArgs *create,
	const AthrillDeviceConnectArgs *args, uint32 valid, uint32 first, std_bool combined)
{
	const AthrillDeviceNode *node = create->node;
	const AthrillDeviceResourceOps *ops = args->resources;
	void *context = args->context;

	if (!ops->gpio_resolve || !ops->gpio_subscribe || !ops->gpio_read || !ops->publish_gpio_outputs ||
	    !ops->get_interrupt || !create->target_ops->irq_set || !create->target_ops->irq_is_active ||
	    ops->get_interrupt(context, NULL, 0U, &bank->irqs[0]) != 0) {
		return -1;
	}
	bank->valid = valid;
	bank->resources = ops;
	bank->context = context;
	bank->target_ops = create->target_ops;
	bank->target = create->target;
	bank->routes[0] = first & valid;
	bank->routes[1] = valid & ~first;
	bank->irq_count = 2U;
	if (ops->get_interrupt(context, NULL, 1U, &bank->irqs[1]) != 0) {
		if (!combined) {
			return -1;
		}
		bank->routes[0] = valid;
		bank->irq_count = 1U;
	}
	for (uint32 i = 0U; i < 32U; i++) {
		uint32 bit = 1U << i;
		if (!(valid & bit)) {
			continue;
		}
		AthrillDeviceSpecifier spec = { .provider = node->id, .provider_path = node->path,
			.provider_compatible = node->matched_compatible, .cell_count = 2U, .cells = { i, 0U } };
		std_bool high;
		bank->pins[i] = (AthrillGpioPin){ bank, bit };
		if (ops->gpio_resolve(context, &spec, &bank->lines[i]) != 0 ||
		    ops->gpio_subscribe(context, bank->lines[i], athrill_gpio_input, &bank->pins[i]) != 0 ||
		    ops->gpio_read(context, bank->lines[i], &high) != 0) {
			return -1;
		}
		if (high) {
			bank->inputs |= bit;
		}
	}
	return 0;
}

static inline sint32 athrill_gpio_reset(AthrillGpioBank *bank)
{
	uint32 released = bank->outputs;
	bank->outputs = bank->latch = bank->pending = bank->enabled = 0U;
	athrill_gpio_interrupts(bank, FALSE);
	return athrill_gpio_publish(bank, released);
}

static inline void athrill_gpio_tick(AthrillGpioBank *bank, AthrillDeviceTickResult *result)
{
	athrill_gpio_interrupts(bank, TRUE);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = bank->asserted ? 1U : ATHRILL_DEVICE_NO_EVENT;
}

static inline void athrill_gpio_state(AthrillGpioBank *bank, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, bank, inputs, bank->valid);
	ATHRILL_STATE_U32(io, bank, outputs, bank->valid);
	ATHRILL_STATE_U32(io, bank, latch, bank->valid);
	ATHRILL_STATE_U32(io, bank, pending, bank->valid);
	ATHRILL_STATE_U32(io, bank, enabled, bank->valid);
}

/* The runtime restores the lines too. Rebuild the cached condition quietly. */
static inline void athrill_gpio_loaded(AthrillGpioBank *bank)
{
	bank->asserted = athrill_gpio_active(bank);
}

#endif
