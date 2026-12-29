/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_bench_sensor_model;

typedef struct {
	void *device;
	std_bool bench, checking;
	uint64 clock;
	char calls[8];
	unsigned count;
} Host;

static Host *record(void *context, char call)
{
	Host *h = context;
	TEST_CHECK(!h->checking && h->count < sizeof(h->calls));
	h->calls[h->count++] = call;
	return h;
}

static uint64 frequency(void *context)
{
	record(context, 'F');
	return 2000000;
}

static uint64 now(void *context)
{
	return record(context, 'C')->clock;
}

static sint32 setting(void *context, const char *key, const char **value)
{
	TEST_CHECK(!strcmp(key, "DEVICE_CONFIG_STM32_SENSOR_BENCH"));
	*value = record(context, 'B')->bench ? "1" : "0";
	return 0;
}

static void start(Host *h, std_bool bench)
{
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_frequency_hz = frequency,
		.time_now = now, .host_value = setting
	};
	AthrillDeviceCreateArgs args = {&target, h, NULL};
	h->bench = bench;
	TEST_CHECK(model->create(&args, &h->device) == 0);
	TEST_CHECK(model->reset(h->device) == 0);
	TEST_CHECK(h->count == 2 && !memcmp(h->calls, "FB", 2));
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count && !memcmp(a->calls, b->calls, a->count));
	StateBuffer x = {0}, y = {0};
	AthrillStateIo io = state_io(&x, ATHRILL_STATE_SAVE);
	model->state->fields(a->device, &io);
	io = state_io(&y, ATHRILL_STATE_SAVE);
	model->state->fields(b->device, &io);
	TEST_CHECK(x.size == 8 && y.size == 8 && !memcmp(x.data, y.data, 8));
	free(x.data);
	free(y.data);
}

typedef struct {
	AthrillDeviceSensorSample sensor;
	AthrillDeviceGpsSample gps;
	sint32 status;
} Reply;

static void step(Host *h, char op, Reply *reply)
{
	const AthrillDeviceValueProviderOps *values = model->values;
	const float32 command = 0.5F;
	h->clock += 1234;
	h->count = 0;
	memset(reply, 0, sizeof(*reply));
	switch (op) {
	case 'S':
		reply->status = values->sensor_sample(h->device, &reply->sensor);
		TEST_CHECK(reply->status == 0 && h->count == 0);
		break;
	case 'G':
		reply->status = values->gps_sample(h->device, &reply->gps);
		TEST_CHECK(reply->status == (h->bench ? 0 : -1));
		TEST_CHECK(h->count == (unsigned)h->bench);
		if (h->bench) {
			TEST_CHECK(h->calls[0] == 'C' && reply->gps.time_usec == h->clock / 2 + 1);
		}
		break;
	case 'A':
		reply->status = values->actuator_output(h->device, &command, 1);
		TEST_CHECK(reply->status == 0 && h->count == 0);
		break;
	}
}

static void run(std_bool bench)
{
	static const char steps[] = "SSGASGSS";
	size_t count = sizeof(steps) - 1;
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		Reply x, y;
		start(&a, bench);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i], &x);
		}
		start(&b, bench);
		b.clock = a.clock;
		a.checking = b.checking = TRUE;
		state_check(model->state, a.device, b.device);
		a.checking = b.checking = FALSE;
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i], &x);
			step(&b, steps[i], &y);
			TEST_CHECK(!memcmp(&x, &y, sizeof(x)));
			compare(&a, &b);
		}
		model->destroy(a.device);
		model->destroy(b.device);
	}
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	run(FALSE);
	run(TRUE);
	return 0;
}
