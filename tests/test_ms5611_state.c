/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_ms5611_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	std_bool restoring, checking;
	unsigned samples;
	uint64 now;
	float32 temperature;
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
	value->pressure_hpa = 1000.0F;
	value->temperature_c = h->temperature;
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

static void start(Host *h, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = property
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .restoring = restoring,
		.time_now = time_now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = link_source, .request_tick = wake
	};
	h->restoring = restore;
	h->node = (AthrillDeviceNode){.path = "/ms5611", .ops = &node, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	TEST_CHECK(model->create(&create, &h->chip) == 0);
	TEST_CHECK(model->connect(h->chip, &connect) == 0);
	TEST_CHECK(model->reset(h->chip) == 0);
	TEST_CHECK(h->samples == 0);
	h->temperature = 20.0F;
}

static void restore(Host *a, Host *b)
{
	start(b, TRUE);
	b->now = a->now;
	b->temperature = a->temperature;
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
	enum { BEGIN, WRITE, READ_START, READ, END, TEMP, RESET } op;
	uint8 value;
} Step;

#define CMD(v) {BEGIN, 0}, {WRITE, v}
#define SEND(v) CMD(v), {END, 0}
#define R(v) {READ, v}
#define ANSWER(v) CMD(v), {READ_START, 0}
#define PROM(v, a, b) ANSWER(v), R(a), R(b), R(0), {END, 0}
#define ADC(a, b, c) ANSWER(0), R(a), R(b), R(c), R(0), {END, 0}

static const Step steps[] = {
	SEND(0x1e), ADC(0, 0, 0),
	PROM(0xa0, 0, 0), PROM(0xa2, 0x9c, 0xbf), PROM(0xa4, 0x90, 0x3c),
	PROM(0xa6, 0x5b, 0x15), PROM(0xa8, 0x5a, 0xf2), PROM(0xaa, 0x82, 0xb8),
	PROM(0xac, 0x6e, 0x98), PROM(0xae, 0, 0), PROM(0xaf, 0, 0),
	CMD(0xff), {WRITE, 0xa3}, {READ_START, 0}, R(0x9c), R(0xbf), {END, 0},
	ANSWER(0x77), R(0), {END, 0},
	SEND(0x40), ADC(0x8a, 0xa2, 0xc6),
	SEND(0x40), ADC(0x8a, 0xa4, 0x00),
	SEND(0x40), ADC(0x8a, 0xa1, 0x58),
	{RESET, 0}, SEND(0x50), ADC(0x82, 0xb6, 0xd8),
	{TEMP, 25}, SEND(0x5a), ADC(0x84, 0xfa, 0xb2),
	{TEMP, 20}, SEND(0x4a), ADC(0x89, 0xe1, 0x0c),
	SEND(0x1e), ADC(0, 0, 0), SEND(0x4a), ADC(0x89, 0xe1, 0x0c),
	{RESET, 0}, SEND(0x4a), ADC(0x8a, 0xa3, 0x63),
	{TEMP, 0}, SEND(0x5a), ADC(0x7a, 0x50, 0x6a),
	SEND(0x4a), ADC(0x8d, 0xde, 0x67)
};

static unsigned step(Host *h, Step s, std_bool spi)
{
	const AthrillDeviceI2cPeripheralOps *i2c = model->i2c;
	void *chip = h->chip;
	h->samples = 0;
	switch (s.op) {
	case BEGIN:
		if (spi) {
			model->spi->set_chip_select(chip, TRUE);
		} else {
			TEST_CHECK(i2c->start(chip, FALSE));
		}
		break;
	case WRITE:
		if (spi) {
			TEST_CHECK(model->spi->exchange_byte(chip, s.value) == 0);
		} else {
			i2c->write_byte(chip, s.value);
		}
		break;
	case READ_START:
		if (!spi) {
			TEST_CHECK(i2c->start(chip, TRUE));
		}
		break;
	case READ:
		TEST_CHECK((spi ? model->spi->exchange_byte(chip, 0) : i2c->read_byte(chip)) == s.value);
		break;
	case END:
		if (spi) {
			model->spi->set_chip_select(chip, FALSE);
		} else {
			i2c->stop(chip);
		}
		h->now += 904U;	/* the longest conversion */
		break;
	case TEMP:
		h->temperature = s.value;
		break;
	case RESET:
		TEST_CHECK(model->reset(chip) == 0);
		break;
	}
	TEST_CHECK(h->samples == (unsigned)(s.op == WRITE && s.value >= 0x40 && s.value < 0x60));
	return h->samples;
}

static void replay(std_bool spi)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i], spi);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			unsigned calls = step(&a, steps[i], spi);
			TEST_CHECK(step(&b, steps[i], spi) == calls);
			compare(&a, &b);
		}
		model->destroy(a.chip);
		model->destroy(b.chip);
	}
}

static void limits(void)
{
	Host h = {0};
	start(&h, TRUE);
	StateBuffer before = {0}, image = {0}, after = {0};
	h.checking = TRUE;
	save(&h, &before);
	save(&h, &image);
	TEST_CHECK(image.size == 15);
	memset(image.data, 0xff, image.size);
	image.data[0] = 0xa2;
	image.data[5] = 2;
	image.data[14] = 0;
	image.expect_refusal = 1;
	AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
	model->state->fields(h.chip, &io);
	TEST_CHECK(image.refused && image.position == image.size);
	save(&h, &after);
	TEST_CHECK(after.size == before.size && !memcmp(before.data, after.data, before.size));

	h.checking = FALSE;
	step(&h, (Step){WRITE, 0x50}, TRUE);
	h.checking = TRUE;
	save(&h, &before);
	save(&h, &image);
	TEST_CHECK(image.size == 31);
	memset(image.data, 0xff, image.size);
	image.data[0] = 0xa2;
	image.data[5] = image.data[18] = 1;
	for (uint8 top = 0; top <= 1; top++) {
		image.data[9] = image.data[30] = top;	/* more than 24 bits do no harm */
		io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.chip, &io);
		TEST_CHECK(!image.refused && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(before.data, after.data, before.size));
	}
	image.data[9] = image.data[30] = 0;
	io = state_io(&image, ATHRILL_STATE_LOAD);
	model->state->fields(h.chip, &io);
	model->state->loaded(h.chip);
	h.checking = FALSE;
	TEST_CHECK(model->spi->exchange_byte(h.chip, 0) == 0);
	free(before.data);
	free(image.data);
	free(after.data);
	model->destroy(h.chip);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 2);
	replay(TRUE);
	replay(FALSE);
	limits();
	return 0;
}
