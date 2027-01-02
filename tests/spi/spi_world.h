/* SPDX-License-Identifier: MIT */
#ifndef SPI_WORLD_H
#define SPI_WORLD_H

#include "athrill_device_if.h"
#include "athrill_spi_fifo_impl.h"
#include "../test_check.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	size_t offset;
	uint32 value;
} SpiSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic;
} SpiRegister;

enum {
	REG_VERID, REG_PARAM, REG_CR, REG_SR, REG_IER, REG_DER, REG_CFGR0, REG_CFGR1, REG_DMR0, REG_DMR1,
	REG_CCR, REG_FCR, REG_FSR, REG_TCR, REG_TDR, REG_RSR, REG_RDR
};

#include GLUE

typedef struct SpiWorld SpiWorld;

typedef struct {
	SpiWorld *world;
	uint32 selected, bytes, selects;
	uint8 seen[64];
	AthrillDeviceGpioEdge edge;
	void *watcher;
} SpiChip;

struct SpiWorld {
	AthrillDeviceNode node;
	uint64 size;
	void *instance;
	SpiChip chips[2];
	uint32 ticks, calls, handling;
	std_bool rx, tx, irq;
};

static inline sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = regions[0];
	*size = ((SpiWorld *)context)->size;
	return n ? -1 : 0;
}

static inline sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && !n);
	line->value = 34;
	return 0;
}

static inline sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	SpiWorld *w = context;
	TEST_CHECK(line.value == 34);
	w->irq = high;
	w->calls++;
	return 0;
}

static inline std_bool active(void *context, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == 34);
	return ((SpiWorld *)context)->handling != 0U;
}

static inline sint32 request(void *context, const char *name, std_bool high)
{
	SpiWorld *w = context;
	std_bool *level = strcmp(name, "rx") ? &w->tx : &w->rx;
	TEST_CHECK(level == &w->rx || !strcmp(name, "tx"));
	TEST_CHECK(*level != high);
	*level = high;
	return 0;
}

static inline void wake(void *context)
{
	((SpiWorld *)context)->ticks++;
}

static inline uint64 now(void *context)
{
	(void)context;
	return 7;
}

static inline void chip_select(void *instance, std_bool selected)
{
	SpiChip *c = instance;
	c->selected = selected;
	c->selects += selected ? 1U : 0U;
}

/* Each byte comes back turned over, so that the two directions cannot be mixed up. */
static inline uint8 chip_byte(void *instance, uint8 mosi)
{
	SpiChip *c = instance;
	TEST_CHECK(c->selected && c->bytes < sizeof(c->seen));
	c->seen[c->bytes++] = mosi;
	return (uint8)~mosi;
}

static inline sint32 child(void *context, uint32 number, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceSpiPeripheralOps chip_ops = {
		.struct_size = sizeof(chip_ops), .set_chip_select = chip_select, .exchange_byte = chip_byte
	};
	SpiWorld *w = context;
	if (number >= COUNT(w->chips)) {
		return -1;
	}
	*ops = &chip_ops;
	*instance = &w->chips[number];
	return 0;
}

static inline sint32 pin(void *context, const char *property, uint32 n, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(!strcmp(property, "cs-gpios"));
	line->value = 60U + n;
	return 0;
}

static inline sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *watcher)
{
	SpiWorld *w = context;
	TEST_CHECK(line.value >= 60U && line.value < 62U);
	w->chips[line.value - 60U].edge = edge;
	w->chips[line.value - 60U].watcher = watcher;
	return 0;
}

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .time_now = now
};

static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt,
	.dma_request = request, .request_tick = wake, .get_spi_peripheral = child, .get_gpio = pin, .watch_gpio = watch
};

static inline void select_line(SpiWorld *w, uint32 n, std_bool level)
{
	w->chips[n].edge(w->chips[n].watcher, level);
}

static inline void start_world(SpiWorld *w)
{
	static const AthrillDeviceNodeOps ops = {.get_reg = region};
	*w = (SpiWorld){.size = TEST_MINIMUM_REGION};
	w->node = (AthrillDeviceNode){.ops = &ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	w->size--;
	TEST_CHECK(model->create(&create, &w->instance) == -1);
	w->size++;
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect));
	TEST_CHECK(!model->reset(w->instance));
}

static inline uint32 get(SpiWorld *w, uint32 reg)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, regions[0] + registers[reg].offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static inline sint32 put(SpiWorld *w, uint32 reg, uint64 value)
{
	return model->mmio->write(w->instance, regions[0] + registers[reg].offset, 4, value);
}

static inline uint64 tick(SpiWorld *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, 0, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

/* A value for one field of a register. */
static inline uint32 field(uint32 mask, uint32 value)
{
	return (mask & (0U - mask)) * value;
}

/* As a master that runs, with frames of 8 bits. */
static inline void start_master(SpiWorld *w)
{
	TEST_CHECK(!put(w, REG_CFGR1, TEST_MASTER) && !put(w, REG_TCR, field(TEST_FRAMESZ, 7)) && !put(w, REG_CR, TEST_MEN));
}

#endif
