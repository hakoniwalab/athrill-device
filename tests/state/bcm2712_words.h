/* Word accesses and ticks for the BCM2712 resets and MSI controller.
 * SPDX-License-Identifier: MIT
 */
#ifndef BCM2712_WORDS_H
#define BCM2712_WORDS_H

#include "part_check.h"
#include "models.h"

#define BASE 0x100000000ULL
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | ((uint64)(size) << 32))
enum { TICK, READ, WRITE, RESET };

#define R(offset, result) { 0U, { READ, AT_SIZE(offset, 4U), 0U }, result, "" }
#define W(offset, value, outputs) { 0U, { WRITE, AT_SIZE(offset, 4U), value }, 0, outputs }
#define BAD(op, offset, size) { 0U, { op, AT_SIZE(offset, size), 0U }, -1, "" }
#define DO_RESET { 0U, { RESET, 0U, 0U }, 0, "" }
#define DO_TICK { 0U, { TICK, 0U, 0U }, -1, "" }

static const uint32 waits[] = { 0U, 1U };

static uint64 offset_of(const PartEvent *e)
{
	return (uint64)(int64_t)(int32_t)(uint32)e->a;
}

static uint64 access_word(const AthrillDeviceModelOps *model, void *dev, const PartEvent *e, uint64 clock)
{
	uint64 address = BASE + offset_of(e);
	uint32 size = (uint32)(e->a >> 32);
	uint64 value;
	AthrillDeviceTickResult result = {0};

	switch (e->op) {
	case TICK:
		if (model->tick(dev, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE ||
		    !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case RESET:
		return (uint64)model->reset(dev);
	case READ:
		return model->mmio->read(dev, address, size, &value) == 0 ? value : UINT64_MAX;
	default:
		return (uint64)model->mmio->write(dev, address, size, e->b);
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent word_event(PartRandom *random, uint32 length)
{
	static const uint32 sizes[] = { 4U, 4U, 4U, 4U, 1U, 2U, 8U };
	uint32 what = part_random(random, 100U);
	uint32 offset = 4U * part_random(random, length / 4U);
	uint32 value = part_random(random, UINT32_MAX);

	if (what < 50U) {
		return (PartEvent){ WRITE, AT_SIZE(offset, 4U), value };
	}
	if (what < 90U) {
		return (PartEvent){ READ, AT_SIZE(offset, 4U), 0U };
	}
	if (what < 98U) {
		offset += part_random(random, 4U);
		return (PartEvent){ WRITE, AT_SIZE(offset, PART_PICK(random, sizes)), value };
	}
	return (PartEvent){ what == 98U ? RESET : TICK, 0U, 0U };
}

#endif
