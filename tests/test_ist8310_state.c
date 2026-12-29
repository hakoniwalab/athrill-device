/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_ist8310_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	std_bool restoring, checking;
	unsigned samples;
	uint64 now;
	float32 field;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static uint64 time_now(void *context)
{
	return host(context)->now;
}

static uint64 frequency(void *context)
{
	(void)host(context);
	return 100000U;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static sint32 sample(void *context, AthrillDeviceSensorSample *value)
{
	Host *h = host(context);
	h->samples++;
	value->magnetic_field[0] = h->field;
	value->magnetic_field[1] = 2.0F;
	value->magnetic_field[2] = 3.0F;
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	(void)host(context);
	TEST_CHECK(!strcmp(name, "value-source"));
	*data = &source;
	*size = sizeof(source);
	return 0;
}

static sint32 link_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {
		.struct_size = sizeof(ops), .sensor_sample = sample
	};
	TEST_CHECK(!strcmp(name, "value-source"));
	source->instance = host(context);
	source->ops = &ops;
	return 0;
}

static void wake(void *context)
{
	(void)context;
	TEST_CHECK(0);
}

static sint32 rotation(void *context, const char *name, uint32 index, const char **value)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "athrill,mount-rotation") && index == 0);
	*value = "yaw-90";
	return 0;
}

static void start(Host *h, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = property, .get_string = rotation
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .restoring = restoring,
		.time_now = time_now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = link_source, .request_tick = wake
	};
	h->restoring = restore;
	h->node = (AthrillDeviceNode){.path = "/ist8310", .ops = &node, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	TEST_CHECK(model->create(&create, &h->chip) == 0);
	TEST_CHECK(model->connect(h->chip, &connect) == 0);
	TEST_CHECK(model->reset(h->chip) == 0);
	TEST_CHECK(h->samples == 0);
	h->field = 1.0F;
}

static void restore(Host *a, Host *b)
{
	start(b, TRUE);
	b->now = a->now;
	b->field = a->field;
	a->checking = b->checking = TRUE;
	state_check(model->state, a->chip, b->chip);
	a->checking = b->checking = b->restoring = FALSE;
}

static void save(Host *h, StateBuffer *buffer)
{
	AthrillStateIo io = state_io(buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h->chip, &io);
}

static void compare(Host *a, Host *b)
{
	StateBuffer first = {0}, second = {0};
	save(a, &first);
	save(b, &second);
	TEST_CHECK(first.size == second.size && !memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

typedef struct {
	enum { START, WRITE, MEASURE, READ, STOP, CHANGE, RESET } op;
	uint8 value;
} Step;

#define W(v) {WRITE, v}
#define R(v) {READ, v}
#define SET(a) {START, FALSE}, W(a)
#define GET(a) SET(a), {START, TRUE}
#define END {STOP, 0}

static const Step steps[] = {
	SET(0), W(0xff), W(0x33), W(0xff), END,
	SET(0x0a), W(2), W(0xfe), W(0x55), W(0xdf), END,
	GET(0), R(0x10), R(0x33), R(0), END,
	GET(0x0a), R(2), R(0xfe), R(0x55), R(0x50), END,
	SET(0x0a), {MEASURE, 0xf1}, END, {CHANGE, 9},
	GET(2), R(1), R(0x50), R(0x0a), R(0xb3), R(0xfe), R(0x88), R(0xf0), END,
	GET(2), R(0), END, GET(0x0a), R(0), END,
	{CHANGE, 1}, SET(0x0a), {MEASURE, 1}, END,
	GET(8), R(0xf0), END, GET(2), R(0), END,
	SET(0x0b), W(1), W(0x77), END, GET(0x0c), R(0x77), R(0), END,
	GET(2), R(0), R(0), END,
	SET(0xff), W(0x12), W(0x34), W(0x56), END,
	GET(0xff), R(0x12), R(0x10), R(0x56), END,
	{START, FALSE}, END, W(7), W(0x99), END, GET(7), R(0x99), END,
	{RESET, 0}, {START, TRUE}, R(0x10), R(0), END
};

static unsigned step(Host *h, Step s)
{
	const AthrillDeviceI2cPeripheralOps *bus = model->i2c;
	h->samples = 0;
	switch (s.op) {
	case START:
		TEST_CHECK(bus->start(h->chip, s.value));
		break;
	case WRITE:
	case MEASURE:
		bus->write_byte(h->chip, s.value);
		break;
	case READ:
		TEST_CHECK(bus->read_byte(h->chip) == s.value);
		break;
	case STOP:
		bus->stop(h->chip);
		h->now += 600U;	/* longer than a measurement */
		break;
	case CHANGE:
		h->field = s.value;
		break;
	case RESET:
		TEST_CHECK(model->reset(h->chip) == 0);
		break;
	}
	TEST_CHECK(h->samples == (unsigned)(s.op == MEASURE));
	return h->samples;
}

static void replay(void)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			unsigned calls = step(&a, steps[i]);
			TEST_CHECK(step(&b, steps[i]) == calls);
			compare(&a, &b);
		}
		model->destroy(a.chip);
		model->destroy(b.chip);
	}
}

static void register_map(void)
{
	Host a = {0}, b = {0};
	start(&a, FALSE);
	uint8 data[257] = {0};
	for (unsigned i = 0; i < 256; i++) {
		data[i + 1] = (uint8)(i % 254 + 1);
	}
	data[0x0b + 1] = 0xfe;
	data[0x0d + 1] = 0x70;
	AthrillDeviceI2cMessage write = {data, sizeof(data), FALSE, TRUE};
	TEST_CHECK(model->i2c->transfer(a.chip, &write, 1) == 0 && a.samples == 0);
	restore(&a, &b);
	data[1] = 0x10;
	data[3] = 0;
	for (unsigned i = 1; i <= 256; i++) {
		TEST_CHECK(model->i2c->read_byte(a.chip) == data[i]);
		TEST_CHECK(model->i2c->read_byte(b.chip) == data[i]);
	}
	compare(&a, &b);
	model->destroy(a.chip);
	model->destroy(b.chip);
}

static void limits(void)
{
	Host h = {0};
	start(&h, TRUE);
	StateBuffer before = {0}, image = {0}, after = {0};
	h.checking = TRUE;
	save(&h, &before);
	save(&h, &image);
	TEST_CHECK(image.size == 258);
	memset(image.data, 0xff, image.size);
	image.data[257] = 0;
	for (uint8 bit = 1; bit <= 2; bit++) {
		image.data[256] = bit;
		image.expect_refusal = bit == 2;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.chip, &io);
		TEST_CHECK(image.refused == image.expect_refusal && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(before.data, after.data, before.size));
	}
	free(before.data);
	free(image.data);
	free(after.data);
	model->destroy(h.chip);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 2);
	replay();
	register_map();
	limits();
	return 0;
}
