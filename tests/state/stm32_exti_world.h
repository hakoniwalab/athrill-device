/* EXTI and SYSCFG share the choice of the ports through the board. Here a node leads to that place.
 * SPDX-License-Identifier: MIT
 */
#ifndef STM32_EXTI_WORLD_H
#define STM32_EXTI_WORLD_H

#include "part_check.h"

#include <stddef.h>

#define athrill_device_exti_fabrics test_exti_fabrics
#define athrill_device_gpio_follow_output test_follow_output
#include "../../src/models/stm32_exti.c"

typedef struct {
	const AthrillDeviceModelOps *model;
	void *instance;
	uint32 base;
	struct Stm32ExtiFabric **fabrics;
	AthrillDeviceNode node;
} Part;

struct Stm32ExtiFabric **test_exti_fabrics(const AthrillDeviceNode *node)
{
	part_touch();
	return ((Part *)node->context)->fabrics;
}

static sint32 part_get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	*value = ((Part *)context)->base;
	return index == 0U && strcmp(name, "reg") == 0 ? 0 : -1;
}

static sint32 part_create(Part *p, const AthrillDeviceModelOps *model, uint32 base, struct Stm32ExtiFabric **fabrics,
	const AthrillDeviceTargetOps *target, void *context)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = part_get_u32 };
	char error[64];
	*p = (Part){ .model = model, .base = base, .fabrics = fabrics };
	p->node = (AthrillDeviceNode){ .path = "/part", .ops = &node, .context = p };
	AthrillDeviceCreateArgs create = {target, context, &p->node};
	return model->validate(&p->node, error, sizeof(error)) != 0 ? -1 : model->create(&create, &p->instance);
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 part_read(const Part *p, uint64 base, const PartEvent *e, std_bool slot)
{
	uint64 value = 0;
	return p->model->mmio->read(p->instance, base + offset_of(e), size_of(e), slot ? &value : NULL) == 0 ? value : UINT64_MAX;
}

static uint64 part_write(const Part *p, uint64 base, const PartEvent *e)
{
	return (uint64)(int64_t)p->model->mmio->write(p->instance, base + offset_of(e), size_of(e), e->b);
}

#endif
