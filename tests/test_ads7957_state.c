/* SPDX-License-Identifier: MIT */
#include "state_check.h"
#include "test_check.h"
#include "ads7957.c"

#include <string.h>

typedef struct {
	void *chip;
	std_bool checking, restoring;
	uint32 voltage, channels[24];
	unsigned samples;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static sint32 voltage(void *context, uint32 channel, uint32 *value)
{
	Target *t = target(context);
	TEST_CHECK(t->samples < sizeof(t->channels) / sizeof(t->channels[0]));
	t->channels[t->samples++] = channel;
	*value = t->voltage + channel * 1000;
	return 0;
}

static sint32 input(void *context, uint32 index, uint32 *channel, const AthrillDeviceAnalogInputOps **ops,
	void **instance)
{
	static const AthrillDeviceAnalogInputOps analog = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(analog), voltage
	};
	*channel = index;
	*ops = &analog;
	*instance = target(context);
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "athrill,vref-microvolt") && index == 0);
	*value = 1024000;
	return 0;
}

static const AthrillDeviceModelOps *model = &athrill_device_ads7957_model;

static void setup(Target *t, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {.get_u32 = property};
	static const AthrillDeviceNode node = {.path = "/adc", .ops = &node_ops};
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops), .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_analog_channel = input
	};
	AthrillDeviceCreateArgs create_args = {&ops, t, &node};
	AthrillDeviceConnectArgs connect_args = {&resources, t};
	t->restoring = restore;
	t->voltage = 257000;
	TEST_CHECK(model->create(&create_args, &t->chip) == 0);
	TEST_CHECK(model->connect(t->chip, &connect_args) == 0);
	TEST_CHECK(model->reset(t->chip) == 0);
}

/* The voltage changes while CS is held. The next word still has the old
 * mux channel. Then program both scan modes, GPIO, sleep and reset. */
static const struct {
	enum { SELECT, BYTE, CHANGE, RELEASE } op;
	uint8 data, reply;
} steps[] = {
	{SELECT, 0, 0}, {BYTE, 0x18, 0x04}, {CHANGE, 0, 0}, {BYTE, 0xc0, 0x04}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x80, 0x08}, {BYTE, 0x00, 0x00}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x00, 0x14}, {BYTE, 0x0a, 0x00}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x28, 0x14}, {BYTE, 0x00, 0x00}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x00, 0x14}, {BYTE, 0x00, 0x00}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x90, 0x18}, {BYTE, 0x80, 0x04}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x30, 0x38}, {BYTE, 0x00, 0x0c}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x40, 0x18}, {BYTE, 0x05, 0x04}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x38, 0x08}, {BYTE, 0x15, 0x00}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x38, 0x58}, {BYTE, 0x20, 0x04}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x18, 0x28}, {BYTE, 0x00, 0x08}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x42, 0x00}, {BYTE, 0x00, 0x00}, {RELEASE, 0, 0},
	{SELECT, 0, 0}, {BYTE, 0x00, 0x08}, {RELEASE, 0, 0}
};

static void step(Target *t, size_t index)
{
	switch (steps[index].op) {
	case SELECT:
	case RELEASE:
		model->spi->set_chip_select(t->chip, steps[index].op == SELECT);
		break;
	case BYTE:
		TEST_CHECK(model->spi->exchange_byte(t->chip, steps[index].data) == steps[index].reply);
		break;
	case CHANGE:
		t->voltage = 512000;
		break;
	}
}

static void compare(const Target *a, const Target *b)
{
	const Converter *x = a->chip, *y = b->chip;
	TEST_CHECK(a->samples == b->samples && !memcmp(a->channels, b->channels, sizeof(a->channels)));
	TEST_CHECK(x->command == y->command && x->reply == y->reply && x->enabled == y->enabled);
	TEST_CHECK(x->mode == y->mode && x->last == y->last && x->control == y->control);
	TEST_CHECK(x->direction == y->direction && x->channel == y->channel);
	TEST_CHECK(x->sampled == y->sampled && x->sampled_range == y->sampled_range);
	TEST_CHECK(x->program_mask == y->program_mask && x->reset_pending == y->reset_pending);
	TEST_CHECK(x->asleep == y->asleep && x->second_byte == y->second_byte);
}

int main(void)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		setup(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, i);
		}
		setup(&b, TRUE);
		b.voltage = a.voltage;
		b.samples = a.samples;
		memcpy(b.channels, a.channels, sizeof(a.channels));
		a.checking = b.checking = TRUE;
		state_check(model->state, a.chip, b.chip);
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, i);
			step(&b, i);
			compare(&a, &b);
		}
		TEST_CHECK(a.samples == 12);
		model->destroy(a.chip);
		model->destroy(b.chip);
	}
	return 0;
}
