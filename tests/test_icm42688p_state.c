/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

typedef struct {
	const AthrillDeviceModelOps *model;
	const char *compatible;
	uint32 registers, store, op, hi, sections;
	uint64 frequency;
} Chip;

typedef struct {
	const Chip *chip;
	AthrillDeviceNode node;
	void *device;
	uint64 now, oldest;
	std_bool ideal, history, checking, restoring;
	uint64 calls[4096][3];
	unsigned count;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static void log_call(Host *h, char op, uint64 arg, uint64 value)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count++];
	call[0] = op;
	call[1] = arg;
	call[2] = value;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	log_call(h, 'C', h->now, 0);
	return h->now;
}

static uint64 frequency(void *context)
{
	return host(context)->chip->frequency;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 phandle = 1;
	Host *h = host(context);
	if (!strcmp(name, "value-source")) {
		*data = &phandle;
		*size = sizeof(phandle);
		return 0;
	}
	*data = NULL;
	*size = 0;
	return h->ideal && !strcmp(name, "athrill,ideal-filters") ? 0 : -1;
}

static void sample(uint64 time, AthrillDeviceSensorSample *s)
{
	float32 n = (float32)((time / 1000) % 113);
	for (unsigned i = 0; i < 3; i++) {
		s->acceleration[i] = (n - 50.0F) * (0.03F + 0.012F * i);
		s->angular_velocity[i] = (n - 30.0F) * (0.001F + 0.003F * i);
	}
	s->temperature_c = 25.0F + n * 0.1F;
}

static sint32 at(void *context, uint64 time, AthrillDeviceSensorSample *s)
{
	Host *h = host(context);
	log_call(h, 'H', time, h->now);
	if (time < h->oldest || time > h->now) {
		return -1;
	}
	sample(time, s);
	return 0;
}

static sint32 latest(void *context, AthrillDeviceSensorSample *s)
{
	Host *h = host(context);
	log_call(h, 'L', h->now, 0);
	sample(h->now, s);
	return 0;
}

static sint32 source(void *context, const char *name, AthrillDeviceValueSource *value)
{
	static const AthrillDeviceValueProviderOps ops[] = {
		{ATHRILL_DEVICE_ABI_MAJOR, 23, offsetof(AthrillDeviceValueProviderOps, sensor_sample_at), latest},
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(ops[0]), latest, NULL, NULL, at}
	};
	Host *h = host(context);
	TEST_CHECK(!strcmp(name, "value-source"));
	value->ops = &ops[h->history];
	value->instance = h;
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "int-gpios") && index == 0);
	line->value = 1;
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	log_call(host(context), 'G', line.value, level);
	return 0;
}

static void wake(void *context)
{
	log_call(host(context), 'W', 0, 0);
}

static sint32 period(void *context, uint32 kind, uint64 ns)
{
	log_call(host(context), 'P', kind, ns);
	return 0;
}

static sint32 periods(void *context, const char *name, const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	static const AthrillDeviceSamplePeriodOps provider = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(provider), period
	};
	TEST_CHECK(!strcmp(name, "value-source"));
	*ops = &provider;
	*instance = host(context);
	return 0;
}

static void start(Host *h)
{
	static const AthrillDeviceNodeOps node = {.get_property = property};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = frequency, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = source, .get_gpio = gpio,
		.gpio_drive = drive, .request_tick = wake, .get_sample_period = periods
	};
	h->node = (AthrillDeviceNode){.path = "/imu", .matched_compatible = h->chip->compatible,
		.ops = &node, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	const AthrillDeviceModelOps *model = h->chip->model;
	TEST_CHECK(model->state && model->state->version == 1);
	TEST_CHECK(model->create(&create, &h->device) == 0);
	TEST_CHECK(model->connect(h->device, &connect) == 0);
	TEST_CHECK(model->reset(h->device) == 0);
	h->count = 0;
}

typedef struct {
	enum { TIME, TICK, WRITE, READ, BYTE, BURST, OLDEST, RESET } op;
	uint64 arg;
	int value;
} Step;

#define AT(t) {TIME, t, 0}
#define T(t, n) {TICK, t, n}
#define W(r, v) {WRITE, r, v}
#define R(r) {READ, r, -1}
#define V(r, v) {READ, r, v}
#define X(v) {BYTE, v, -1}
#define E(v) {BYTE, 0, v}
#define B(n) {BURST, n, 0}
#define SIZE(a) (sizeof(a) / sizeof((a)[0]))

static uint8 exchange(Host *h, uint8 mosi)
{
	uint8 byte = h->chip->model->spi->exchange_byte(h->device, mosi);
	log_call(h, 'S', mosi, byte);
	return byte;
}

static void expect(Host *h, int value)
{
	uint8 byte = exchange(h, 0);
	TEST_CHECK(byte == value);
}

static void step(Host *h, Step s)
{
	const AthrillDeviceModelOps *model = h->chip->model;
	h->count = 0;
	switch (s.op) {
	case TIME:
		h->now = s.arg;
		break;
	case OLDEST:
		h->oldest = s.arg;
		break;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		h->now = s.arg;
		TEST_CHECK(model->tick(h->device, h->now, &result) == 0);
		TEST_CHECK(result.can_skip && (s.value < 0 || result.next_event_interval == (uint64)s.value));
		log_call(h, 'T', result.contract, result.next_event_interval);
		break;
	}
	case RESET:
		TEST_CHECK(model->reset(h->device) == 0);
		break;
	case WRITE:
	case READ:
		model->spi->set_chip_select(h->device, TRUE);
		TEST_CHECK(exchange(h, (uint8)s.arg | (s.op == READ ? 0x80 : 0)) == 0);
		if (s.op == WRITE) {
			TEST_CHECK(exchange(h, (uint8)s.value) == 0);
		} else if (s.value >= 0) {
			expect(h, s.value);
		}
		break;
	case BYTE:
		if (s.value < 0) {
			(void)exchange(h, (uint8)s.arg);
		} else {
			expect(h, s.value);
		}
		break;
	case BURST:
		for (uint64 i = 0; i < s.arg; i++) {
			(void)exchange(h, 0);
		}
		break;
	}
}

static void save(Host *h, StateBuffer *image)
{
	AthrillStateIo io = state_io(image, ATHRILL_STATE_SAVE);
	h->chip->model->state->fields(h->device, &io);
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	StateBuffer x = {0}, y = {0};
	a->checking = b->checking = TRUE;
	save(a, &x);
	save(b, &y);
	a->checking = b->checking = FALSE;
	TEST_CHECK(x.size == y.size && !memcmp(x.data, y.data, x.size));
	free(x.data);
	free(y.data);
}

static void run(const Chip *chip, const Step *steps, size_t count)
{
	for (unsigned mode = 0; mode < 4; mode++) {
		for (size_t cut = 0; cut <= count; cut++) {
			Host a = {.chip = chip, .ideal = mode & 1, .history = mode >> 1};
			Host b = {.chip = chip, .ideal = a.ideal, .history = a.history, .restoring = TRUE};
			start(&a);
			for (size_t i = 0; i < cut; i++) {
				step(&a, steps[i]);
			}
			start(&b);
			b.now = a.now;
			b.oldest = a.oldest;
			a.checking = b.checking = TRUE;
			state_check(chip->model->state, a.device, b.device);
			a.checking = b.checking = b.restoring = FALSE;
			for (size_t i = cut; i < count; i++) {
				step(&a, steps[i]);
				step(&b, steps[i]);
				compare(&a, &b);
			}
			for (uint32 i = 0; i < chip->registers; i++) {
				Step read = {READ, i, -1};
				step(&a, read);
				step(&b, read);
				compare(&a, &b);
			}
			chip->model->destroy(a.device);
			chip->model->destroy(b.device);
		}
	}
}

static void refuse(void *context, const char *reason)
{
	(void)reason;
	((StateBuffer *)context)->refused = 1;
}

static void reject(Host *h, StateBuffer *image, size_t offset, uint8 value)
{
	StateBuffer before = {0}, after = {0};
	save(h, &before);
	uint8 previous = image->data[offset];
	image->data[offset] = value;
	image->expect_refusal = 1;
	AthrillStateIo io = state_io(image, ATHRILL_STATE_CHECK);
	io.refuse = refuse;
	h->chip->model->state->fields(h->device, &io);
	TEST_CHECK(image->refused && image->position == image->size);
	save(h, &after);
	TEST_CHECK(before.size == after.size && !memcmp(before.data, after.data, before.size));
	image->data[offset] = previous;
	free(before.data);
	free(after.data);
}

static void limits(const Chip *chip)
{
	Host h = {.chip = chip, .history = TRUE};
	start(&h);
	step(&h, (Step)R(0));
	h.checking = TRUE;
	StateBuffer image = {0};
	save(&h, &image);
	size_t op = chip->op;
	size_t hi = chip->hi;
	if (chip->store == 2048) {
		reject(&h, &image, op - 1, 5);
		reject(&h, &image, op + 2, 128);
	}
	reject(&h, &image, op, 2);
	reject(&h, &image, op + 1, 2);
	reject(&h, &image, hi + 1, 255);
	reject(&h, &image, hi + 4, 1);
	size_t filter = hi + 8 + chip->store;
	reject(&h, &image, filter + 8, 2);
	if (chip->sections) {
		reject(&h, &image, filter + 17 + 48 * chip->sections + 8, 2);
	}
	if (chip->store == 2048) {
		h.checking = FALSE;
		step(&h, (Step)W(0x4f, 0));
		step(&h, (Step)W(0x60, 32));
		h.checking = TRUE;
		save(&h, &image);
		memset(image.data + filter, 0, 8);
		reject(&h, &image, filter, 0);
		reject(&h, &image, filter + 7, 0x80);
	}
	free(image.data);
	chip->model->destroy(h.device);
}

#ifndef IMU_TEST_SHARED
static const Chip chips[] = {
	{&athrill_device_icm42688p_model, "invensense,icm42688", 128, 2048, 641, 704, 2, 8000000},
	{&athrill_device_iim42652_model, "invensense,iim42652", 128, 2048, 641, 704, 2, 8000000}
};

static const Step steps[] = {
	AT(1000), R(0x1f), X(0), AT(9000), X(0), V(0x2d, 0x10),
	{OLDEST, 11000, 0}, AT(19000), R(0x1f), X(0), {OLDEST, 0, 0},
	W(0x76, 4), W(0x7f, 0x77), V(0x7f, 0x77), X(0), W(0x76, 0),
	W(0x4f, 3), W(0x50, 3), W(0x51, 8), W(0x53, 16), W(0x52, 0x42),
	W(0x4e, 15), W(0x60, 32), W(0x65, 4), W(0x5f, 3),
	T(20000, 2000), T(21999, 1), T(22000, 2000), T(22001, 1999),
	AT(30000), R(0x30), E(0x68), X(0), X(0), B(13), X(0), X(0),
	W(0x52, 0x33), R(0x30), X(0), X(0), AT(35000), W(0x4f, 0x25),
	AT(47000), W(0x50, 0x25), R(0x30), B(16), R(0x25), X(0), X(0),
	W(0x76, 1), W(0x0b, 2), W(0x76, 2), W(3, 1), W(0x76, 0),
	W(0x5f, 0x13), AT(500000), V(0x2d, 0x14), R(0x30), B(19), X(0),
	W(0x5f, 0), W(0x51, 0), W(0x53, 0), W(0x5f, 3), AT(520000),
	R(0x1f), X(0), AT(522000), X(0), W(0x4f, 0), AT(524000),
	R(0x2e), X(0), X(0), R(0x30), E(0x68), X(0), W(0x4f, 3),
	W(0x50, 14), W(0x4b, 2), AT(525000), W(0x52, 0x77), W(0x4b, 2),
	AT(526000), R(0x30), E(0x68), W(0x52, 0x55), R(0x30), E(0x68),
	W(0x50, 3), W(0x4f, 3),
	W(0x51, 4), W(0x53, 8), AT(538000), R(0x1f), X(0), AT(539000), X(0),
	W(0x76, 3), W(0x7f, 0x99), V(0x7f, 0x99), W(0x76, 0)
};

int main(void)
{
	for (size_t i = 0; i < SIZE(chips); i++) {
		limits(&chips[i]);
		run(&chips[i], steps, SIZE(steps));
	}
	return 0;
}
#endif
