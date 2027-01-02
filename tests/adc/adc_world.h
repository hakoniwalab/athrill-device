/* SPDX-License-Identifier: MIT */
/* An ADC and what it sees around it. */
#ifndef ADC_WORLD_H
#define ADC_WORLD_H

#include "athrill_adc_impl.h"
#include "state_image.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

enum { CLOCK = 144, TARGET = 576, LINE = 34, REFERENCE = 2000000 };

typedef struct {
	size_t offset;
	uint32 value;
} AdcSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic;
} AdcRegister;

typedef struct {
	AthrillDeviceNode node;
	uint64 base, clock;
	void *instance;
	uint32 calls, ticks;
	std_bool irq;
} AdcWorld;

static inline sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = ((AdcWorld *)context)->base;
	*size = 0x1000;
	return n ? -1 : 0;
}

/* Channel 2 has half of the reference. */
static inline sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (!strcmp(name, "athrill,adc-channel-microvolts")) {
		*value = index ? REFERENCE / 2 : 2;
		return index < 2U ? 0 : -1;
	}
	*value = !strcmp(name, "clock-frequency") ? CLOCK : REFERENCE;
	return index ? -1 : 0;
}

static inline sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && !n);
	line->value = LINE;
	return 0;
}

static inline sint32 set_line(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	AdcWorld *w = context;
	TEST_CHECK(line.value == LINE);
	w->irq = high;
	w->calls++;
	return 0;
}

static inline std_bool active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	(void)line;
	return FALSE;
}

static inline uint64 now(void *context) { return ((AdcWorld *)context)->clock; }

static inline uint64 frequency(void *context)
{
	(void)context;
	return TARGET;
}

static inline void wake(void *context) { ((AdcWorld *)context)->ticks++; }

static inline void start_world(AdcWorld *w, const AthrillDeviceModelOps *model, uint64 base)
{
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.irq_set = set_line, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake
	};
	static const AthrillDeviceNodeOps node = {.get_reg = region, .get_u32 = number};
	AthrillDeviceConnectArgs connect = {&resources, w};

	memset(w, 0, sizeof(*w));
	w->base = base;
	w->node = (AthrillDeviceNode){.ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	TEST_CHECK(!model->create(&create, &w->instance) && !model->connect(w->instance, &connect) && !model->reset(w->instance));
}

static inline uint32 get(AdcWorld *w, const AthrillDeviceModelOps *model, uint32 offset)
{
	uint64 value = 0;
	TEST_CHECK(!model->mmio->read(w->instance, w->base + offset, 4, &value));
	return (uint32)value;
}

static inline sint32 put(AdcWorld *w, const AthrillDeviceModelOps *model, uint32 offset, uint32 word)
{
	return model->mmio->write(w->instance, w->base + offset, 4, word);
}

static inline uint64 tick(AdcWorld *w, const AthrillDeviceModelOps *model)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, w->clock, &result));
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

/* The bits of a field that stand for this number. */
static inline uint32 place(uint32 field, uint32 value)
{
	uint32 word = 0;
	for (; field; field &= field - 1U, value >>= 1) {
		word |= value & 1U ? field & (0U - field) : 0U;
	}
	return word;
}

/* Channel 2 with the interrupt. */
static inline void convert(AdcWorld *w, const AthrillDeviceModelOps *model, const AthrillAdcLayout *l)
{
	uint32 word = get(w, model, l->start.offset) & ~(l->channel.field | l->start.field);
	if (l->enable.offset != l->start.offset) {
		TEST_CHECK(!put(w, model, l->enable.offset, l->enable.field));
	} else {
		word |= l->enable.field;
	}
	TEST_CHECK(!l->start.field || !put(w, model, l->start.offset, word));
	TEST_CHECK(!put(w, model, l->start.offset, word | place(l->channel.field, 2) | l->start.field));
}

#endif
