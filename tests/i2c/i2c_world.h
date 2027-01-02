/* SPDX-License-Identifier: MIT */
#ifndef I2C_WORLD_H
#define I2C_WORLD_H

#include "athrill_i2c_fifo_impl.h"
#include "../state_image.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	size_t offset;
	uint32 value;
} I2cSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic;
} I2cRegister;

enum {
	REG_VERID, REG_PARAM, REG_CR, REG_SR, REG_IER, REG_DER, REG_CFGR0, REG_CFGR1, REG_CFGR2, REG_CFGR3, REG_DMR,
	REG_CCR0, REG_CCR1, REG_FCR, REG_FSR, REG_TDR, REG_RDR
};

#include GLUE

enum { SEND = 0, RECEIVE = 0x100, STOP = 0x200, START = 0x400, CHIP = 0x2a, CLOCK = 1000, NO_CLOCK = 77 };

typedef struct {
	AthrillDeviceNode node;
	uint64 size, now;
	void *instance;
	uint32 clock, calls, ticks, handling, starts, stops, sent, read;
	uint8 seen[16];
	std_bool dma, irq;
} I2cWorld;

static inline sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = regions[0];
	*size = ((I2cWorld *)context)->size;
	return n ? -1 : 0;
}

static inline sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = ((I2cWorld *)context)->clock;
	return strcmp(name, "clock-frequency") || index || *value == NO_CLOCK ? -1 : 0;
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
	I2cWorld *w = context;
	TEST_CHECK(line.value == 34);
	w->irq = high;
	w->calls++;
	return 0;
}

static inline std_bool active(void *context, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == 34);
	return ((I2cWorld *)context)->handling != 0U;
}

static inline sint32 request(void *context, const char *name, std_bool high)
{
	I2cWorld *w = context;
	TEST_CHECK(!strcmp(name, "rx-tx") && w->dma != high);
	w->dma = high;
	return 0;
}

static inline void wake(void *context) { ((I2cWorld *)context)->ticks++; }
static inline uint64 now(void *context) { return ((I2cWorld *)context)->now; }
static inline uint64 frequency(void *context) { (void)context; return 2U * CLOCK; }

static inline std_bool chip_start(void *instance, std_bool read)
{
	((I2cWorld *)instance)->starts += read ? 0x100U : 1U;
	return TRUE;
}

static inline void chip_write(void *instance, uint8 data)
{
	I2cWorld *w = instance;
	TEST_CHECK(w->sent < sizeof(w->seen));
	w->seen[w->sent++] = data;
}

static inline uint8 chip_read(void *instance) { return (uint8)(0xa0U + ((I2cWorld *)instance)->read++); }
static inline void chip_stop(void *instance) { ((I2cWorld *)instance)->stops++; }

static inline sint32 child(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceI2cPeripheralOps chip = {
		.struct_size = sizeof(chip), .start = chip_start, .write_byte = chip_write, .read_byte = chip_read, .stop = chip_stop
	};
	*ops = &chip;
	*instance = context;
	return address == CHIP ? 0 : -1;
}

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
};

static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt,
	.dma_request = request, .request_tick = wake, .get_i2c_peripheral = child
};

static inline void start_world(I2cWorld *w)
{
	static const AthrillDeviceNodeOps ops = {.get_reg = region, .get_u32 = number};
	*w = (I2cWorld){.size = TEST_MINIMUM_REGION, .clock = CLOCK};
	w->node = (AthrillDeviceNode){.ops = &ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect));
	TEST_CHECK(!model->reset(w->instance));
}

static inline uint32 get(I2cWorld *w, uint32 reg)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, regions[0] + registers[reg].offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static inline sint32 put(I2cWorld *w, uint32 reg, uint64 value)
{
	return model->mmio->write(w->instance, regions[0] + registers[reg].offset, 4, value);
}

static inline uint64 tick(I2cWorld *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, w->now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

/* A value for one field of a register. */
static inline uint32 field(uint32 mask, uint32 value)
{
	return (mask & (0U - mask)) * value;
}

/* Each period is 3 + 2 + 2 + (2 + 2) / 2 = 9 times 2 clocks of the part, so 36 of the target. */
enum { PERIOD = 36 };

static inline void start_master(I2cWorld *w, uint32 settings)
{
	TEST_CHECK(!put(w, REG_CCR0, field(TEST_CLKLO, 3) | field(TEST_CLKHI, 2)) && !put(w, REG_CFGR2, field(TEST_FILTSCL, 2)));
	TEST_CHECK(!put(w, REG_CFGR1, settings | field(TEST_PRESCALE, 1)) && !put(w, REG_CR, TEST_MEN));
}

#endif
