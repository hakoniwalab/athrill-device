/* SPDX-License-Identifier: MIT */
#include "model_state.h"
/* Compare even the bytes hidden by a read rule. */
#include "register_block.c"

static sint32 window(void *context, uint32 index, uint64 *address, uint64 *size)
{
	static const uint32 sizes[] = { 0x80, 4, 0x10, 8 };
	(void)target(context);
	if (index >= COUNT(sizes)) {
		return -1;
	}
	*address = BASE + index * 0x1000;
	*size = sizes[index];
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 random_offset[] = { 0x04 };
	static const uint32 seed[] = { 1 };
	static const uint32 resets[] = { 0x1000, 0x12345678 };
	static const uint32 adc[] = { 15, 0xffff, 0x1234 };
	(void)target(context);
	if (!strcmp(name, "athrill,read-random")) {
		*data = random_offset;
		*size = sizeof(random_offset);
	} else if (!strcmp(name, "athrill,random-seed")) {
		*data = seed;
		*size = sizeof(seed);
	} else if (!strcmp(name, "athrill,reset-values")) {
		*data = resets;
		*size = sizeof(resets);
	} else if (!strcmp(name, "athrill,adc-channel-values")) {
		*data = adc;
		*size = sizeof(adc);
	} else {
		return -1;
	}
	return 0;
}

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	const void *data;
	uint32 size;
	if (property(context, name, &data, &size) != 0 || index >= size / 4) {
		return -1;
	}
	*value = ((const uint32 *)data)[index];
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	(void)name;
	(void)index;
	(void)line;
	return -1;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)target(context);
	TEST_CHECK(!strcmp(name, "athrill,adc-select-gpios") && index == 0);
	line->value = 7;
	return 0;
}

static sint32 read_level(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	Target *t = target(context);
	TEST_CHECK(line.value == 7);
	*high = t->levels[7];
	record(t, 'G', line.value, *high);
	return 0;
}

static void end_batch(void *context)
{
	record(target(context), 'B', 0, 0);
}

static void open_model(Target *t, const char *name, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = window, .get_property = property, .get_u32 = number
	};
	static const AthrillDeviceTargetOps ops = {
		.struct_size = sizeof(ops), .end_batch = end_batch, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .get_gpio = get_gpio, .gpio_read = read_level
	};
	start(t, &athrill_device_register_block_model, name, &node, &ops, &resources, restore);
}

static void compare(const Target *a, const Target *b)
{
	const RegisterBlock *x = a->device, *y = b->device;
	TEST_CHECK(x->random == y->random && x->window_count == y->window_count);
	for (uint32 i = 0; i < x->window_count; i++) {
		TEST_CHECK(x->windows[i].size == y->windows[i].size);
		TEST_CHECK(memcmp(x->windows[i].data, y->windows[i].data, x->windows[i].size) == 0);
	}
}

static void step(Target *t, const Step *s)
{
	switch (s->op) {
	case WRITE:
	case WRITE_BYTE:
		write_reg(t, s->offset, s->op == WRITE ? 4 : 1, (uint32)s->value);
		break;
	case READ:
		TEST_CHECK(read_reg(t, s->offset, 4) == s->value);
		break;
	case SELECT:
		t->levels[7] = (std_bool)s->value;
		break;
	default:
		TEST_CHECK(0);
	}
}

int main(void)
{
	static const Step steps[] = {
		{WRITE, 4, 0xfeedface, 0}, {READ, 4, 1015568748, 0},
		{WRITE_BYTE, 0x1003, 0xab, 0}, {WRITE, 0x200c, 0x87654321, 0},
		{WRITE_BYTE, 0x3007, 0xcd, 0}, {WRITE, 0x30, 15 << 6, 0},
		{WRITE, 0x08, 4, 0}, {SELECT, 0, 1, 0}, {READ, 0x40, 0xffff, 0},
		{READ, 4, 1586005467, 0}, {READ, 0x1000, 0xab345678, 0},
		{READ, 0x200c, 0x87654321, 0}, {READ, 0x3004, 0xcd000000, 0},
		{SELECT, 0, 0, 0}, {READ, 0x40, 0x1234, 0}, {READ, 4, 2165703038U, 0}
	};
	run("athrill,register-block", steps, COUNT(steps));
	return 0;
}
