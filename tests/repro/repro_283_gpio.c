/* Issue 283: the GPIO port and the EXTI. SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"
#include "repro.h"

#define EXTI	0x40013C00U
#define IMR	0x00U
#define RTSR	0x08U
#define PR	0x14U

static uint32 base;

/* The runtime's list, for a node that is not one of its own */
struct Stm32ExtiFabric **__wrap_athrill_device_exti_fabrics(const AthrillDeviceNode *node);
struct Stm32ExtiFabric **__wrap_athrill_device_exti_fabrics(const AthrillDeviceNode *node)
{
	static struct Stm32ExtiFabric *fabrics;

	(void)node;
	return &fabrics;
}
static uint32 raised[7];
static struct { AthrillDeviceGpioEdge callback; void *instance; } pins[11U * 16U];

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	if ((strcmp(name, "reg") != 0) || (index > 1U)) {
		return -1;
	}
	*value = (index == 0U) ? base : 0x400U;
	return 0;
}
static sint32 resolve(void *c, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	static uint32 count;

	(void)c; (void)spec;
	line->value = count++;		/* the ports in order, 16 pins each */
	return 0;
}
static sint32 subscribe(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	pins[line.value].callback = callback;
	pins[line.value].instance = instance;
	return 0;
}
static sint32 publish(void *c, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	(void)c; (void)lines; (void)count; (void)levels;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	static const char *const names[7] = { "line0", "line1", "line2", "line3", "line4", "line5-9", "line10-15" };
	uint32 i;

	(void)c; (void)index;
	for (i = 0U; i < 7U; i++) {
		if (strcmp(name, names[i]) == 0) {
			line->value = i;
			return 0;
		}
	}
	return -1;
}
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool on)
{
	(void)t;
	raised[line.value] += on ? 1U : 0U;
	return 0;
}

static void *make(const AthrillDeviceModelOps *model, uint32 at)
{
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceNodeOps node_ops;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode node = { 0U, "/soc/part", "st,stm32", &node_ops, NULL };
	const AthrillDeviceCreateArgs args = { .target_ops = &target_ops, .node = &node };
	const AthrillDeviceConnectArgs connect = { .resources = &resources };
	void *instance = NULL;

	base = at;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.irq_set = irq_set;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.gpio_resolve = resolve;
	resources.gpio_subscribe = subscribe;
	resources.publish_gpio_outputs = publish;
	TEST_CHECK(model->validate(&node, NULL, 0U) == 0 && model->create(&args, &instance) == 0 &&
		model->connect(instance, &connect) == 0 && model->reset(instance) == 0);
	return instance;
}
static uint32 rd(const AthrillDeviceModelOps *model, void *instance, uint32 offset)
{
	uint64 value = 0U;

	TEST_CHECK(model->mmio->read(instance, base + offset, 4U, &value) == 0);
	return (uint32)value;
}
static const AthrillDeviceModelOps *exti = &athrill_device_stm32_exti_model;
static void wr(void *instance, uint32 offset, uint32 value)
{
	TEST_CHECK(exti->mmio->write(instance, base + offset, 4U, value) == 0);
}

/* All pins of the H7 are analog (3) after a reset, but for the debug pins. */
static int h7_moder(void)
{
	void *a = make(&athrill_device_stm32_gpio_model, 0x58020000U);
	uint32 port_a = rd(&athrill_device_stm32_gpio_model, a, 0U);

	return repro_result(port_a != 0xABFFFFFFU, "MODER of the H7's port A after a reset: 0x%08x (0xabffffff on the H7, 0xa8000000 on the F7)", port_a);
}

static int imr_later(void)
{
	void *e = make(exti, EXTI);

	wr(e, RTSR, 1U << 3);
	pins[3].callback(pins[3].instance, TRUE);
	wr(e, IMR, 1U << 3);
	return repro_result(((rd(exti, e, PR) & 8U) != 0U) && (raised[3] == 0U), "an edge with IMR 0, then IMR 1: PR 0x%x, %u interrupts", rd(exti, e, PR), raised[3]);
}

/* Lines 5 and 6 share an interrupt. The handler clears line 5 and returns. */
static int two_lines(void)
{
	void *e = make(exti, EXTI);

	wr(e, RTSR, 3U << 5);
	wr(e, IMR, 3U << 5);
	pins[5].callback(pins[5].instance, TRUE);
	pins[6].callback(pins[6].instance, TRUE);
	raised[5] = 0U;				/* the one entry of the handler */
	wr(e, PR, 1U << 5);
	return repro_result(((rd(exti, e, PR) & 0x40U) != 0U) && (raised[5] == 0U),
		"lines 5 and 6 pending, 5 cleared: PR 0x%x, the interrupt comes %u times again", rd(exti, e, PR), raised[5]);
}

static const ReproCase cases[] = { { "h7-moder", h7_moder }, { "imr-later", imr_later }, { "two-lines", two_lines } };
REPRO_MAIN(cases)
