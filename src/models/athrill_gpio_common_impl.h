/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_GPIO_COMMON_IMPL_H
#define ATHRILL_GPIO_COMMON_IMPL_H

#include "athrill_device_if.h"

#include <stddef.h>
#include <stdlib.h>

static inline sint32 athrill_gpio_create(const AthrillDeviceCreateArgs *args, void **instance,
	size_t bytes, uint64 minimum, size_t base_offset, void (*init)(void *, const AthrillDeviceCreateArgs *))
{
	const AthrillDeviceNode *node = args->node;
	void *object = calloc(1U, bytes);
	uint64 base, size;
	if (!object || !node->ops->get_reg ||
	    node->ops->get_reg(node->context, 0U, &base, &size) != 0 ||
	    size < minimum || (base & 3U)) {
		free(object);
		return -1;
	}
	*(uint64 *)((unsigned char *)object + base_offset) = base;
	init(object, args);
	*instance = object;
	return 0;
}

static inline uint32 athrill_gpio_mask(uint32 bits)
{
	return UINT32_MAX >> (32U - bits);
}

static inline uint32 athrill_gpio_valid(uint32 count, uint32 word)
{
	uint32 left = count - 32U * word;
	return left < 32U ? athrill_gpio_mask(left) : UINT32_MAX;
}

typedef struct {
	uint32 offset, shift, mask;
} AthrillGpioAccess;

static inline std_bool athrill_gpio_access(uint64 base, uint64 address, uint32 size,
	uint32 window, uint32 sizes, AthrillGpioAccess *access)
{
	uint64 offset = address - base;
	/* A single full-word access has no byte lanes to select. */
	if (sizes == (1U << 4)) {
		if (size != 4U || address < base || offset > window - size || (address & 3U) + size > 4U) {
			return FALSE;
		}
		access->offset = (uint32)offset & ~3U;
		access->shift = ((uint32)offset & 3U) * 8U;
		access->mask = UINT32_MAX;
		return TRUE;
	}
	if (address < base || offset >= window || size > 4U ||
	    !(sizes & (1U << size)) || (address & 3U) + size > 4U) {
		return FALSE;
	}
	access->offset = (uint32)offset & ~3U;
	access->shift = ((uint32)address & 3U) * 8U;
	access->mask = athrill_gpio_mask(size * 8U);
	return TRUE;
}

static inline sint32 athrill_gpio_read(void *instance, uint64 base, uint64 address, uint32 size,
	uint64 *result, uint32 window, uint32 sizes, uint32 (*read)(void *, uint32))
{
	AthrillGpioAccess access;
	if (!result || !athrill_gpio_access(base, address, size, window, sizes, &access)) {
		return -1;
	}
	*result = (read(instance, access.offset) >> access.shift) & access.mask;
	return 0;
}

static inline sint32 athrill_gpio_write(void *instance, uint64 base, uint64 address, uint32 size,
	uint64 data, uint32 window, uint32 sizes, sint32 (*write)(void *, uint32, uint32, uint32))
{
	AthrillGpioAccess access;
	if (!athrill_gpio_access(base, address, size, window, sizes, &access)) {
		return -1;
	}
	uint32 word = ((uint32)data & access.mask) << access.shift;
	return write(instance, access.offset, word, access.mask << access.shift);
}

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
} AthrillGpioConnection;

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

/* A group owns consecutive words, with one enable bit per interrupt.
 * The links point into the instance and are established before connection. */
typedef struct {
	uint32 direction, output, input, rising, falling, status;
} AthrillGpioWord;

typedef struct AthrillGpioGroup AthrillGpioGroup;
typedef struct {
	AthrillGpioGroup *gpio;
	uint32 number;
	void (*changed)(void *, std_bool, std_bool);
	void *listener;
} AthrillGpioDrivePin;

struct AthrillGpioGroup {
	AthrillGpioConnection *device;
	AthrillGpioWord *pairs;
	uint32 *bank_enable;
	AthrillDeviceIrqLine *irq;
	AthrillDeviceGpioLine *lines;
	AthrillGpioDrivePin *pins;
	uint32 count, split, irqs, per_word;
};

/* Pin levels and output changes are independent of the interrupt policy. */
static inline uint32 athrill_gpio_mix(uint32 inputs, uint32 outputs, uint32 latch)
{
	return (latch & outputs) | (inputs & ~outputs);
}

static inline uint32 athrill_gpio_levels(const AthrillGpioBank *bank)
{
	return athrill_gpio_mix(bank->inputs, bank->outputs, bank->latch);
}

static inline uint32 athrill_gpio_changes(uint32 old_outputs, uint32 outputs, uint32 changed)
{
	return (old_outputs ^ outputs) | (changed & outputs);
}

static inline void athrill_gpio_report(uint32 outputs, uint32 latch, uint32 bit,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	std_bool output = (outputs & bit) != 0U;
	changed(listener, output, output && (latch & bit));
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

static inline uint32 athrill_gpio_code(uint32 a, uint32 b, uint32 code)
{
	return (code & 1U ? a : ~a) & (code & 2U ? b : ~b);
}

static inline void athrill_gpio_configure(AthrillGpioBank *bank, uint32 first, uint32 second,
	uint32 both, uint32 low, uint32 high, uint32 rising, uint32 falling)
{
	uint32 a = athrill_gpio_unpack(first) | (athrill_gpio_unpack(second) << 16);
	uint32 b = athrill_gpio_unpack(first >> 1) | (athrill_gpio_unpack(second >> 1) << 16);
	bank->triggers = (AthrillGpioTriggers){
		.low = athrill_gpio_code(a, b, low) & ~both,
		.high = athrill_gpio_code(a, b, high) & ~both,
		.rising = athrill_gpio_code(a, b, rising) | both,
		.falling = athrill_gpio_code(a, b, falling) | both,
	};
}

static inline uint32 athrill_gpio_word_levels(const AthrillGpioWord *word)
{
	return athrill_gpio_mix(word->input, ~word->direction, word->output);
}

static inline uint32 athrill_gpio_pin_bit(uint32 number)
{
	return 1U << (number % 32U);
}

static inline void athrill_gpio_report_drive(AthrillGpioDrivePin *pin)
{
	const AthrillGpioWord *word = &pin->gpio->pairs[pin->number / 32U];
	athrill_gpio_report(~word->direction, word->output, athrill_gpio_pin_bit(pin->number),
		pin->changed, pin->listener);
}

static inline sint32 athrill_gpio_watch(AthrillGpioGroup *group, uint32 number,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	if (number >= group->count || !changed || group->pins[number].changed) {
		return -1;
	}
	AthrillGpioDrivePin *pin = &group->pins[number];
	pin->changed = changed;
	pin->listener = listener;
	athrill_gpio_report_drive(pin);
	return 0;
}

/* Notify listeners before the batch, in the same order as the packed
 * line handles. The caller supplies a constant observer step or NULL.
 * A listener can move other pins of the word, so the step returns the
 * levels as they are after it. */
static inline uint32 athrill_gpio_observe(AthrillGpioDrivePin *pin)
{
	if (pin->changed) {
		athrill_gpio_report_drive(pin);
	}
	return athrill_gpio_word_levels(&pin->gpio->pairs[pin->number / 32U]);
}

static inline sint32 athrill_gpio_pack(const AthrillDeviceResourceOps *ops, void *context,
	const AthrillDeviceGpioLine *source, uint32 levels, uint32 changed, AthrillGpioDrivePin *observers,
	uint32 (*observe)(AthrillGpioDrivePin *))
{
	AthrillDeviceGpioLine lines[32];
	uint32 count = 0U, values = 0U;
	while (changed) {
		uint32 pin = (uint32)__builtin_ctz(changed);
		if (observe) {
			levels = observe(&observers[pin]);
		}
		lines[count] = source[pin];
		values |= ((levels >> pin) & 1U) << count++;
		changed &= changed - 1U;
	}
	return count ? ops->publish_gpio_outputs(context, lines, count, values) : 0;
}

static inline sint32 athrill_gpio_publish(AthrillGpioBank *bank, uint32 changed)
{
	return athrill_gpio_pack(bank->resources, bank->context, bank->lines,
		athrill_gpio_levels(bank), changed, NULL, NULL);
}

static inline void athrill_gpio_group_publish(AthrillGpioGroup *group, uint32 index, uint32 changed)
{
	uint32 first = index * 32U;
	(void)athrill_gpio_pack(group->device->resources, group->device->context, &group->lines[first],
		athrill_gpio_word_levels(&group->pairs[index]), changed & athrill_gpio_valid(group->count, index),
		&group->pins[first], athrill_gpio_observe);
}

/* Detection and delivery. A group can forward every evaluation, or a
 * target can cache line levels and poll for completed handlers. */
static inline uint32 athrill_gpio_edges(uint32 before, uint32 after, uint32 rising, uint32 falling)
{
	return (after & ~before & rising) | (before & ~after & falling);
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
		athrill_gpio_edges(before.levels, levels, t->rising, t->falling);

	bank->pending = (bank->pending & ~clear) | (events & bank->valid);
	athrill_gpio_interrupts(bank, FALSE);
	return athrill_gpio_publish(bank, athrill_gpio_changes(before.outputs, bank->outputs, changed));
}

/* A sampled input is retained even while the latch drives the pin. */
/* The caller selects the word and decides whether the sample is visible. */
static inline uint32 athrill_gpio_input_bit(uint32 *inputs, uint32 bit, std_bool high)
{
	uint32 old = *inputs;
	*inputs = (old & ~bit) | (high ? bit : 0U);
	return old ^ *inputs;
}

static inline void athrill_gpio_bank_input(void *context, std_bool high, std_bool republish)
{
	AthrillGpioPin *pin = context;
	AthrillGpioBank *bank = pin->bank;
	AthrillGpioSample before = athrill_gpio_sample(bank);
	uint32 changed = athrill_gpio_input_bit(&bank->inputs, pin->bit, high);
	if (bank->outputs & pin->bit) {
		/* The runtime just put the outside level on the line. */
		if (republish) {
			(void)athrill_gpio_publish(bank, pin->bit);
		}
	} else if (changed) {
		(void)athrill_gpio_update(bank, before, 0U);
	}
}

static inline void athrill_gpio_input(void *context, std_bool high)
{
	athrill_gpio_bank_input(context, high, TRUE);
}

static inline void athrill_gpio_sample_input(void *context, std_bool high)
{
	athrill_gpio_bank_input(context, high, FALSE);
}

/* Deliver the interrupts of some words. Raising one can move a pin, so the
 * enable and the cause are read again for each. */
static inline void athrill_gpio_send_words(AthrillGpioGroup *group, uint32 index, uint32 words)
{
	const AthrillDeviceTargetOps *ops = group->device->target_ops;
	void *target = group->device->target;
	const AthrillGpioWord *word = &group->pairs[index];
	uint32 split = group->split, mask = UINT32_MAX >> (32U - split);
	uint32 irq = index * group->per_word;
	for (; words; words--, word++) {
		for (uint32 shift = 0U; shift < 32U && irq < group->irqs; shift += split, irq++) {
			std_bool active = ((*group->bank_enable >> irq) & 1U) && ((word->status >> shift) & mask);
			(void)ops->irq_set(target, group->irq[irq], active);
		}
	}
}

static inline void athrill_gpio_detect(AthrillGpioGroup *group, uint32 index, uint32 before, uint32 after)
{
	AthrillGpioWord *word = &group->pairs[index];
	word->status |= athrill_gpio_edges(before, after, word->rising, word->falling);
	athrill_gpio_send_words(group, index, 1U);
}

static inline void athrill_gpio_group_sample(void *context, std_bool high, std_bool republish)
{
	AthrillGpioDrivePin *pin = context;
	uint32 index = pin->number / 32U;
	AthrillGpioWord *word = &pin->gpio->pairs[index];
	uint32 before = athrill_gpio_word_levels(word);
	uint32 bit = athrill_gpio_pin_bit(pin->number);
	uint32 changed = athrill_gpio_input_bit(&word->input, bit, high);
	if (!(word->direction & bit)) {
		if (republish) {
			athrill_gpio_group_publish(pin->gpio, index, bit);
		}
	} else if (changed) {
		athrill_gpio_detect(pin->gpio, index, before, before ^ changed);
	}
}

static inline void athrill_gpio_group_input(void *context, std_bool high)
{
	athrill_gpio_group_sample(context, high, FALSE);
}

static inline void athrill_gpio_group_republish(void *context, std_bool high)
{
	athrill_gpio_group_sample(context, high, TRUE);
}

static inline sint32 athrill_gpio_enable(AthrillGpioGroup *group, uint32 value, uint32 mask, uint32 limit)
{
	*group->bank_enable = ((*group->bank_enable & ~mask) | value) & limit;
	athrill_gpio_send_words(group, 0U, (group->count + 31U) / 32U);
	return 0;
}

/* Return the register offset within the first window. A hole must never
 * select a word outside the array, even for a speculative sample. */
static inline uint32 athrill_gpio_select(uint32 offset, uint32 start, uint32 stride,
	uint32 count, uint32 *index)
{
	uint32 local = offset - start;
	if (local >= stride * count) {
		*index = 0U;
		return UINT32_MAX;
	}
	*index = local / stride;
	return (local % stride) / 4U;
}

static inline sint32 athrill_gpio_group_update(AthrillGpioGroup *group, uint32 index, AthrillGpioSample before)
{
	AthrillGpioWord *word = &group->pairs[index];
	uint32 after = athrill_gpio_word_levels(word);
	athrill_gpio_detect(group, index, before.levels, after);
	after = athrill_gpio_word_levels(word); /* Raising an interrupt can move a pin. */
	athrill_gpio_group_publish(group, index,
		athrill_gpio_changes(before.outputs, ~word->direction, before.levels ^ after));
	return 0;
}

static inline AthrillGpioSample athrill_gpio_word_sample(const AthrillGpioWord *word)
{
	return (AthrillGpioSample){ ~word->direction, athrill_gpio_word_levels(word) };
}

static inline uint32 athrill_gpio_merge(uint32 old, uint32 value, uint32 mask)
{
	return (old & ~mask) | value;
}

/* Interrupts are acquired before any input callback can run. */
static inline sint32 athrill_gpio_irqs(const AthrillDeviceConnectArgs *args,
	AthrillDeviceIrqLine *lines, uint32 count)
{
	for (uint32 i = 0; i < count; i++) {
		if (args->resources->get_interrupt(args->context, NULL, i, &lines[i]) != 0) {
			return -1;
		}
	}
	return 0;
}

static inline void *athrill_gpio_bank_pin(void *owner, uint32 number)
{
	AthrillGpioBank *bank = owner;
	bank->pins[number] = (AthrillGpioPin){ bank, athrill_gpio_pin_bit(number) };
	return &bank->pins[number];
}

static inline void *athrill_gpio_group_pin(void *owner, uint32 number)
{
	AthrillGpioGroup *group = owner;
	group->pins[number] = (AthrillGpioDrivePin){ .gpio = group, .number = number };
	return &group->pins[number];
}

static inline void athrill_gpio_first_sample(void *context, std_bool high)
{
	AthrillGpioPin *pin = context;
	athrill_gpio_input_bit(&pin->bank->inputs, pin->bit, high);
}

static inline sint32 athrill_gpio_bind(const AthrillDeviceNode *node, const AthrillDeviceConnectArgs *args,
	AthrillDeviceGpioLine *lines, uint32 count, void *owner, void *(*prepare)(void *, uint32),
	AthrillDeviceGpioEdge input, AthrillDeviceGpioEdge sample)
{
	const AthrillDeviceResourceOps *ops = args->resources;
	void *context = args->context;
	for (uint32 word = 0; word * 32U < count; word++) {
		uint32 valid = athrill_gpio_valid(count, word);
		while (valid) {
			uint32 i = 32U * word + (uint32)__builtin_ctz(valid);
			AthrillDeviceSpecifier spec = { .provider = node->id, .provider_path = node->path,
				.provider_compatible = node->matched_compatible, .cell_count = 2U, .cells = { i, 0U } };
			void *pin = prepare(owner, i);
			std_bool high;
			if (ops->gpio_resolve(context, &spec, &lines[i]) != 0 ||
			    ops->gpio_subscribe(context, lines[i], input, pin) != 0 ||
			    ops->gpio_read(context, lines[i], &high) != 0) {
				return -1;
			}
			sample(pin, high);
			valid &= valid - 1U;
		}
	}
	return 0;
}

static inline sint32 athrill_gpio_connect(AthrillGpioBank *bank, const AthrillDeviceCreateArgs *create,
	const AthrillDeviceConnectArgs *args, uint32 count, uint32 split, uint32 minimum_irqs,
	AthrillDeviceGpioEdge input)
{
	const AthrillDeviceResourceOps *ops = args->resources;
	if (!ops->gpio_resolve || !ops->gpio_subscribe || !ops->gpio_read || !ops->publish_gpio_outputs ||
	    !ops->get_interrupt || !create->target_ops->irq_set || !create->target_ops->irq_is_active ||
	    athrill_gpio_irqs(args, bank->irqs, 1U) != 0) {
		return -1;
	}
	bank->valid = athrill_gpio_mask(count);
	bank->resources = ops;
	bank->context = args->context;
	bank->target_ops = create->target_ops;
	bank->target = create->target;
	bank->routes[0] = athrill_gpio_mask(split);
	bank->routes[1] = bank->valid & ~bank->routes[0];
	bank->irq_count = 2U;
	if (ops->get_interrupt(args->context, NULL, 1U, &bank->irqs[1]) != 0) {
		if (minimum_irqs > 1U) {
			return -1;
		}
		bank->routes[0] = bank->valid;
		bank->irq_count = 1U;
	}
	return athrill_gpio_bind(create->node, args, bank->lines, count, bank,
		athrill_gpio_bank_pin, input, athrill_gpio_first_sample);
}

static inline sint32 athrill_gpio_pull_up(AthrillGpioGroup *group, const char *property)
{
	const AthrillDeviceNode *node = group->device->node;
	uint32 pin;
	for (uint32 i = 0; node->ops->get_u32 &&
	     node->ops->get_u32(node->context, property, i, &pin) == 0; i++) {
		if (pin >= group->count ||
		    group->device->resources->gpio_drive(group->device->context, group->lines[pin], TRUE) != 0) {
			return -1;
		}
	}
	return 0;
}

static inline sint32 athrill_gpio_group_connect(AthrillGpioGroup *group, const AthrillDeviceConnectArgs *args,
	AthrillDeviceGpioEdge input, const char *pull_up)
{
	group->device->resources = args->resources;
	group->device->context = args->context;
	if (athrill_gpio_irqs(args, group->irq, group->irqs) ||
	    athrill_gpio_bind(group->device->node, args, group->lines, group->count, group,
		athrill_gpio_group_pin, input, athrill_gpio_group_input)) {
		return -1;
	}
	return pull_up ? athrill_gpio_pull_up(group, pull_up) : 0;
}

static inline uint32 athrill_gpio_release(uint32 outputs, uint32 valid, uint32 *latch, uint32 *pending)
{
	*latch = 0U;
	*pending = 0U;
	return outputs & valid;
}

static inline sint32 athrill_gpio_reset(AthrillGpioBank *bank)
{
	uint32 released = athrill_gpio_release(bank->outputs, bank->valid, &bank->latch, &bank->pending);
	bank->outputs = bank->enabled = 0U;
	athrill_gpio_interrupts(bank, FALSE);
	return athrill_gpio_publish(bank, released);
}

static inline void athrill_gpio_group_init(AthrillGpioGroup *group, const AthrillDeviceCreateArgs *args)
{
	group->per_word = 32U / group->split;
	group->irqs = (group->count + group->split - 1U) / group->split;
	group->device->node = args->node;
	group->device->target_ops = args->target_ops;
	group->device->target = args->target;
	for (uint32 i = 0; i * 32U < group->count; i++) {
		group->pairs[i].direction = athrill_gpio_valid(group->count, i);
	}
}

static inline sint32 athrill_gpio_group_reset(AthrillGpioGroup *group)
{
	*group->bank_enable = 0U;
	for (uint32 i = 0; i * 32U < group->count; i++) {
		AthrillGpioWord *word = &group->pairs[i];
		uint32 valid = athrill_gpio_valid(group->count, i);
		uint32 released = athrill_gpio_release(~word->direction, valid, &word->output, &word->status);
		word->direction = valid;
		word->rising = word->falling = 0U;
		athrill_gpio_send_words(group, i, 1U);
		athrill_gpio_group_publish(group, i, released);
	}
	return 0;
}

static inline void athrill_gpio_idle(AthrillDeviceTickResult *result)
{
	result->contract = ATHRILL_DEVICE_TICK_NONE;
}

static inline void athrill_gpio_tick(AthrillGpioBank *bank, AthrillDeviceTickResult *result)
{
	athrill_gpio_interrupts(bank, TRUE);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = bank->asserted ? 1U : ATHRILL_DEVICE_NO_EVENT;
}

/* Keep the member expressions visible to the state checker and to the
 * stringification in ATHRILL_STATE_U32, including the literal [i]. */
#define ATHRILL_GPIO_ARRAY_STATE(count, last, i, mask, ...) \
	do { \
		for (uint32 i = 0; i < (count); i++) { \
			uint32 mask = i + 1U == (count) ? athrill_gpio_mask(last) : UINT32_MAX; \
			__VA_ARGS__ \
		} \
	} while (0)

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
