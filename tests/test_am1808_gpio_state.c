/* SPDX-License-Identifier: MIT */
#include "model_state.h"
/* The input latch can be hidden by the output latch. */
#include "am1808_gpio.c"

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)target(context);
	if (index || strcmp(name, "athrill,pull-up")) {
		return -1;
	}
	*value = 143;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	TEST_CHECK(!name && index < AM1808_GPIO_IRQS);
	line->value = 42 + index;
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)target(context);
	line->value = spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *pin)
{
	Target *t = target(context);
	TEST_CHECK(line.value < COUNT(t->edges));
	t->edges[line.value] = edge;
	t->pins[line.value] = pin;
	return 0;
}

static sint32 read_level(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	Target *t = target(context);
	*high = t->levels[line.value];
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	Target *t = target(context);
	if (t->levels[line.value] != high) {
		t->levels[line.value] = high;
		t->edges[line.value](t->pins[line.value], high);
	}
	return 0;
}

static sint32 outputs(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 values)
{
	Target *t = target(context);
	record(t, 'P', count, values);
	for (uint32 i = 0; i < count; i++) {
		record(t, 'L', lines[i].value, (values >> i) & 1U);
		t->levels[lines[i].value] = (values >> i) & 1U;
	}
	return 0;
}

static void watch(void *context, std_bool output, std_bool high)
{
	record(target(context), 'D', output, high);
}

static void open_model(Target *t, const char *name, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_u32 = number, .get_reg = get_reg
	};
	static const AthrillDeviceTargetOps ops = {
		.struct_size = sizeof(ops), .irq_set = irq_set, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.gpio_read = read_level, .gpio_drive = drive, .publish_gpio_outputs = outputs
	};
	start(t, &athrill_device_am1808_gpio_model, name, &node, &ops, &resources, restore);
	TEST_CHECK(am1808_gpio_watch(t->device, 102, watch, t) == 0);
}

static void compare(const Target *a, const Target *b)
{
	const Gpio *x = a->device, *y = b->device;
	TEST_CHECK(x->bank_enable == y->bank_enable);
	for (unsigned i = 0; i < AM1808_GPIO_COUNT; i++) {
		const AthrillGpioWord *p = &x->pairs[i], *q = &y->pairs[i];
		TEST_CHECK(p->direction == q->direction && p->input == q->input && p->output == q->output);
		TEST_CHECK(p->rising == q->rising && p->falling == q->falling && p->status == q->status);
	}
}

static void step(Target *t, const Step *s)
{
	t->clock = s->clock;
	switch (s->op) {
	case WRITE:
		write_reg(t, s->offset, 4, (uint32)s->value);
		break;
	case READ:
		TEST_CHECK(read_reg(t, s->offset, 4) == s->value);
		break;
	case DRIVE:
		TEST_CHECK(drive(t, (AthrillDeviceGpioLine){s->offset}, (std_bool)s->value) == 0);
		break;
	case ACK:
		athrill_aintc_write(&t->irq, 0x24, 4, s->offset);
		break;
	case CHECK_IRQ:
		TEST_CHECK(t->irq.levels[1] == s->offset && t->irq.raw[1] == s->value);
		break;
	default:
		TEST_CHECK(0);
	}
}

int main(void)
{
	/* Hold bank 6 high after acknowledging input 48. Drive pin 102
	 * low under a high output, then release it to expose the input. */
	static const Step steps[] = {
		{WRITE, 0x9c, 0x40, 0}, {WRITE, 0xa4, 0x40, 0},
		{DRIVE, 102, 1, 10}, {READ, 0xac, 0x40, 10}, {CHECK_IRQ, 0, 0, 10},
		{WRITE, 8, 0x40, 11}, {CHECK_IRQ, 0x10000, 0x10000, 11},
		{ACK, 48, 0, 12}, {CHECK_IRQ, 0x10000, 0, 12},
		{WRITE, 0x90, 0x40, 13}, {WRITE, 0x88, ~0x40U, 14},
		{DRIVE, 102, 0, 15}, {READ, 0x98, 0x40, 15}, {CHECK_IRQ, 0x10000, 0, 15},
		{WRITE, 0xac, 0x40, 16}, {CHECK_IRQ, 0, 0, 16},
		{WRITE, 0x88, UINT32_MAX, 17}, {READ, 0x98, 0, 17},
		{READ, 0xac, 0x40, 17}, {CHECK_IRQ, 0x10000, 0x10000, 17},
		{WRITE, 0xac, 0x40, 18}, {ACK, 48, 0, 18},
		{WRITE, 0xcc, 0x8000, 19}, {WRITE, 8, 0x100, 20},
		{DRIVE, 143, 0, 21}, {READ, 0xd4, 0x8000, 21}, {CHECK_IRQ, 0x40000, 0x40000, 21},
		{WRITE, 0xb8, UINT32_MAX, 22}, {WRITE, 0xb0, 0, 23},
		{READ, 0xc0, 0xffff, 23}, {WRITE, 0xd4, UINT32_MAX, 24},
		{CHECK_IRQ, 0, 0x40000, 24}
	};
	run("ti,dm6441-gpio", steps, COUNT(steps));
	return 0;
}
