/* SPDX-License-Identifier: MIT */
#ifndef SDHCI_WORLD_H
#define SDHCI_WORLD_H

#include "athrill_device_if.h"
#include "athrill_sdhci_impl.h"
#include "../test_check.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	size_t offset;
	uint32 value;
} SdhciSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic;
} SdhciRegister;

enum {
	REG_SDMA, REG_BLOCK, REG_ARGUMENT, REG_COMMAND, REG_RESPONSE, REG_RESPONSE1, REG_RESPONSE2, REG_RESPONSE3, REG_DATA,
	REG_PRESENT, REG_CONTROL, REG_CLOCK, REG_STATUS, REG_ENABLE, REG_SIGNAL, REG_AUTO_ERROR, REG_CAPABILITIES, REG_WATERMARK,
	REG_MODE, REG_FORCE, REG_ADMA_ERROR, REG_ADMA, REG_DLL, REG_DLL_STATUS, REG_TUNE, REG_VENDOR, REG_BOOT, REG_VENDOR2,
	REG_TUNING_CONTROL
};

#include GLUE

enum { CARD_BLOCKS = 16, BLOCK = 512, MEMORY = 0x20000000, MEMORY_SIZE = 65536, LONG = 1, SHORT = 2, BUSY = 3 };

/* Blocks are numbered. It keeps what the host asked, and can be told not to answer a command or to fail at a block. */
typedef struct {
	uint8 data[CARD_BLOCKS][BLOCK];
	uint32 block, offset, multi;
	uint32 mute, broken;		/* index + 1, block + 1. 0: none */
	uint32 count, indexes[64], arguments[64];
} SdhciCard;

typedef struct {
	AthrillDeviceNode node;
	uint64 size;
	void *instance;
	SdhciCard card;
	uint8 memory[MEMORY_SIZE];
	uint32 ticks, calls, handling;
	std_bool detects, empty, no_line, irq;
} SdhciWorld;

static inline sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = regions[0];
	*size = ((SdhciWorld *)context)->size;
	return n ? -1 : 0;
}

static inline sint32 property(void *context, const char *name, const void **data, uint32 *length)
{
	if (strcmp(name, "detect-cd") || !((SdhciWorld *)context)->detects) {
		return -1;
	}
	*data = name;
	*length = 0;
	return 0;
}

static inline sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	TEST_CHECK(!name && !n);
	line->value = 110;
	return ((SdhciWorld *)context)->no_line ? -1 : 0;
}

static inline sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	SdhciWorld *w = context;
	TEST_CHECK(line.value == 110);
	w->irq = high;
	w->calls++;
	return 0;
}

static inline std_bool active(void *context, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == 110);
	return ((SdhciWorld *)context)->handling != 0U;
}

static inline void wake(void *context)
{
	((SdhciWorld *)context)->ticks++;
}

static inline uint8 *place(SdhciWorld *w, uint64 address, uint32 size)
{
	return address >= MEMORY && address - MEMORY <= MEMORY_SIZE && size <= MEMORY_SIZE - (address - MEMORY) ?
		&w->memory[address - MEMORY] : NULL;
}

static inline sint32 load(void *context, uint64 address, void *data, uint32 size)
{
	uint8 *from = place(context, address, size);
	if (!from) {
		return -1;
	}
	memcpy(data, from, size);
	return 0;
}

static inline sint32 store(void *context, uint64 address, const void *data, uint32 size)
{
	uint8 *to = place(context, address, size);
	if (!to) {
		return -1;
	}
	memcpy(to, data, size);
	return 0;
}

static inline sint32 card_command(void *context, uint32 index, uint32 argument, AthrillSdResponse *response)
{
	SdhciCard *c = context;
	TEST_CHECK(c->count < COUNT(c->indexes));
	c->indexes[c->count] = index;
	c->arguments[c->count++] = argument;
	*response = (AthrillSdResponse){.kind = ATHRILL_SD_RESPONSE_SHORT, .has_index = TRUE, .words = {0x100U + index}};
	if (index == 0U || index + 1U == c->mute) {
		response->kind = ATHRILL_SD_RESPONSE_NONE;
	} else if (index == 2U) {
		*response = (AthrillSdResponse){ATHRILL_SD_RESPONSE_LONG, FALSE, {0x11223344, 0x55667788, 0x99aabbcc, 0xddeeff01}, 0};
	} else if (index == 41U) {
		response->has_index = FALSE;
	} else if (index == 17U || index == 18U || index == 24U || index == 25U) {
		c->block = argument;
		c->offset = 0;
		c->multi = index == 18U || index == 25U;
		response->data = index < 20U ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
	}
	return 0;
}

static inline uint8 *card_place(SdhciCard *c, uint32 length)
{
	TEST_CHECK(c->offset + length <= BLOCK);
	if (c->block >= CARD_BLOCKS || c->block + 1U == c->broken) {
		return NULL;
	}
	return &c->data[c->block][c->offset];
}

static inline sint32 card_read(void *context, uint8 *data, uint32 length)
{
	uint8 *from = card_place(context, length);
	if (!from) {
		return -1;
	}
	memcpy(data, from, length);
	return 0;
}

static inline sint32 card_write(void *context, const uint8 *data, uint32 length)
{
	uint8 *to = card_place(context, length);
	if (!to) {
		return -1;
	}
	memcpy(to, data, length);
	return 0;
}

static inline sint32 card_done(void *context)
{
	((SdhciCard *)context)->block++;
	return 0;
}

static inline sint32 find_card(void *context, const void **ops, void **instance)
{
	static const AthrillSdCardOps card_ops = {card_command, card_read, card_write, card_done};
	SdhciWorld *w = context;
	if (w->empty) {
		return -1;
	}
	*ops = &card_ops;
	*instance = &w->card;
	return 0;
}

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .memory_read = load, .memory_write = store
};

static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
	.get_interrupt = interrupt, .request_tick = wake, .get_sd_card = find_card
};

static inline uint8 pattern(uint32 block, uint32 at)
{
	return (uint8)(block * 37U + at * 7U + at / 256U);
}

static inline void start_world(SdhciWorld *w, std_bool detects, std_bool empty)
{
	static const AthrillDeviceNodeOps ops = {.get_reg = region, .get_property = property};
	memset(w, 0, sizeof(*w));
	w->size = TEST_MINIMUM_REGION;
	w->detects = detects;
	w->empty = empty;
	for (uint32 block = 0; block < CARD_BLOCKS; block++) {
		for (uint32 at = 0; at < BLOCK; at++) {
			w->card.data[block][at] = pattern(block, at);
		}
	}
	w->node = (AthrillDeviceNode){.ops = &ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	w->size--;
	TEST_CHECK(model->create(&create, &w->instance) == -1);
	w->size++;
	TEST_CHECK(!model->create(&create, &w->instance));
	AthrillDeviceResourceOps less = resources;
	AthrillDeviceConnectArgs lacks = {&less, w};
	less.struct_size = offsetof(AthrillDeviceResourceOps, get_sd_card);
	TEST_CHECK(model->connect(w->instance, &lacks) == -1);
	less = resources;
	less.get_sd_card = NULL;
	TEST_CHECK(model->connect(w->instance, &lacks) == -1);
	less = resources;
	less.request_tick = NULL;
	TEST_CHECK(model->connect(w->instance, &lacks) == -1);
	w->no_line = TRUE;
	TEST_CHECK(model->connect(w->instance, &connect) == -1);
	w->no_line = FALSE;
	TEST_CHECK(!model->connect(w->instance, &connect));
	TEST_CHECK(!model->reset(w->instance));
}

static inline uint32 get(SdhciWorld *w, uint32 reg)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, regions[0] + registers[reg].offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static inline sint32 put(SdhciWorld *w, uint32 reg, uint64 value)
{
	return model->mmio->write(w->instance, regions[0] + registers[reg].offset, 4, value);
}

static inline uint64 tick(SdhciWorld *w)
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

/* All events can be seen. */
static inline void listen(SdhciWorld *w)
{
	TEST_CHECK(!put(w, REG_ENABLE, registers[REG_ENABLE].keep));
}

static inline uint32 taken(SdhciWorld *w)
{
	uint32 status = get(w, REG_STATUS);
	TEST_CHECK(!put(w, REG_STATUS, status) && !get(w, REG_STATUS));
	return status & ~TEST_SUMMARY;
}

static inline sint32 send(SdhciWorld *w, uint32 index, uint32 argument, uint32 bits)
{
	TEST_CHECK(!put(w, REG_ARGUMENT, argument));
	return put(w, REG_COMMAND, field(TEST_INDEX, index) | bits);
}

static inline uint32 answered(uint32 kind)
{
	return field(TEST_ANSWER, kind);
}

static inline sint32 transfer(SdhciWorld *w, uint32 index, uint32 first, uint32 size, uint32 blocks, uint32 mode)
{
	TEST_CHECK(!put(w, REG_BLOCK, field(TEST_SIZE, size) | field(TEST_BLOCKS, blocks)) && !put(w, REG_MODE, mode));
	return send(w, index, first, answered(SHORT) | TEST_WITH_DATA);
}

static inline void stop(SdhciWorld *w)
{
	TEST_CHECK(!send(w, 12, 0, answered(BUSY) | TEST_TYPE));
}

static inline uint32 pattern_word(uint32 block, uint32 at)
{
	return pattern(block, at) | (uint32)pattern(block, at + 1U) << 8 | (uint32)pattern(block, at + 2U) << 16 |
		(uint32)pattern(block, at + 3U) << 24;
}

static inline void descriptor(SdhciWorld *w, uint32 at, uint32 bits, uint32 length, uint32 address)
{
	uint32 words[2] = {bits | field(TEST_LENGTH, length), address};
	memcpy(&w->memory[at], words, sizeof(words));
}

#endif
