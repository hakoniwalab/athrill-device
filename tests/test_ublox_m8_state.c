/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_ublox_m8_model;
enum { SAMPLE = 256, WAKE, MAX_STEPS = 1024 };

typedef struct {
	void *device;
	AthrillDeviceNode node;
	std_bool checking, restoring;
	uint64 stamp;
	uint16 calls[128];
	size_t count;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static Host *record(void *context, uint16 call)
{
	Host *h = host(context);
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	h->calls[h->count++] = call;
	return h;
}

static sint32 send_byte(void *context, uint8 byte)
{
	record(context, byte);
	return 0;
}

static void wake(void *context)
{
	record(context, WAKE);
}

static sint32 sample(void *context, AthrillDeviceGpsSample *gps)
{
	Host *h = record(context, SAMPLE);
	memset(gps, 0, sizeof(*gps));
	gps->time_usec = h->stamp;
	gps->latitude_deg_e7 = 356812360;
	gps->longitude_deg_e7 = 1397671250;
	gps->fix_type = 3;
	gps->satellites = 12;
	return 0;
}

static sint32 source(void *context, const char *key, AthrillDeviceValueSource *out)
{
	static const AthrillDeviceValueProviderOps ops = {.gps_sample = sample};
	TEST_CHECK(!strcmp(key, "value-source"));
	*out = (AthrillDeviceValueSource){&ops, host(context)};
	return 0;
}

static sint32 property(void *context, const char *key, const void **value, uint32 *size)
{
	static const uint32 phandle = 1;
	host(context);
	TEST_CHECK(!strcmp(key, "value-source"));
	*value = &phandle;
	*size = sizeof(phandle);
	return 0;
}

static uint64 frequency(void *context)
{
	host(context);
	return 1000000;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static void start(Host *h, std_bool restore)
{
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_frequency_hz = frequency, .restoring = restoring
	};
	static const AthrillDeviceNodeOps node_ops = {.get_property = property};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = source,
		.uart_send = send_byte, .request_tick = wake
	};
	h->node = (AthrillDeviceNode){.ops = &node_ops, .context = h};
	AthrillDeviceCreateArgs args = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->restoring = restore;
	TEST_CHECK(model->create(&args, &h->device) == 0);
	TEST_CHECK(model->connect(h->device, &connect) == 0);
	TEST_CHECK(model->reset(h->device) == 0 && h->count == 0);
}

static void save(Host *h, StateBuffer *image)
{
	AthrillStateIo io = state_io(image, ATHRILL_STATE_SAVE);
	model->state->fields(h->device, &io);
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count && !memcmp(a->calls, b->calls, a->count * sizeof(uint16)));
	StateBuffer x = {0}, y = {0};
	save(a, &x);
	save(b, &y);
	TEST_CHECK(x.size == y.size && !memcmp(x.data, y.data, x.size));
	free(x.data);
	free(y.data);
}

typedef struct {
	uint64 time, interval;
	uint16 byte, reply;
} Step;

typedef struct {
	Step steps[MAX_STEPS];
	size_t count;
} Scenario;

static void packet(Scenario *s, uint8 cls, uint8 id, const uint8 *payload, uint32 length, int reply)
{
	uint8 data[513] = {0xb5, 0x62, cls, id, (uint8)length, (uint8)(length >> 8)};
	uint8 a = 0, b = 0;
	if (length) {
		memcpy(data + 6, payload, length);
	}
	for (uint32 i = 2; i < length + 6; i++) {
		a += data[i];
		b += a;
	}
	data[length + 6] = a;
	data[length + 7] = b ^ (reply < 0);
	for (uint32 i = 0; i < length + 8; i++) {
		s->steps[s->count++] = (Step){.byte = data[i]};
	}
	s->steps[s->count - 1].reply = reply > 0 ? (uint16)reply : 0;
}

static void step(Host *h, Step s)
{
	h->count = 0;
	if (s.interval) {
		AthrillDeviceTickResult result = {0};
		h->stamp = s.time + 123;
		TEST_CHECK(model->tick(h->device, s.time, &result) == 0);
		TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		TEST_CHECK(result.next_event_interval == s.interval);
		TEST_CHECK(h->count == s.reply);
		if (h->count) {
			TEST_CHECK(h->calls[0] == SAMPLE);
			if (s.reply >= 101) {
				TEST_CHECK(h->calls[4] == 7 && h->calls[11] == 0xea && h->calls[12] == 7);
				TEST_CHECK(h->calls[13] == 11 && h->calls[14] == 4);
			}
		}
	} else {
		TEST_CHECK(model->uart->receive_byte(h->device, (uint8)s.byte) == 0);
		TEST_CHECK(h->count == s.reply);
		if (h->count) {
			TEST_CHECK(h->calls[h->count - 1] == WAKE);
			if (s.reply == 29) {
				TEST_CHECK(h->calls[14] == 0 && h->calls[15] == 0x84 && h->calls[16] == 3);
			}
			if (s.reply == 11 && h->calls[7] == 0x67) {
				TEST_CHECK(h->calls[2] == 5 && h->calls[3] == 1);
			}
		}
	}
}

static void run(const Scenario *s)
{
	for (size_t remaining = 0; remaining <= s->count; remaining++) {
		size_t cut = s->count - remaining;
		Host a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, s->steps[i]);
		}
		start(&b, TRUE);
		a.checking = b.checking = TRUE;
		state_check(model->state, a.device, b.device);
		a.checking = b.checking = b.restoring = FALSE;
		for (size_t i = cut; i < s->count; i++) {
			step(&a, s->steps[i]);
			step(&b, s->steps[i]);
			compare(&a, &b);
		}
		model->destroy(a.device);
		model->destroy(b.device);
	}
}

static void messages(void)
{
	static const struct {
		uint8 cls, id, length, payload[20];
		int reply;
	} cases[] = {
		{6, 0, 20, {1, 0, 0, 0, 0xd0, 8, 0, 0, 0x80, 0x25}, 11},
		{6, 0, 0, {0}, 29}, {6, 1, 3, {1, 7, 2}, 11},
		{6, 1, 8, {1, 4, 0, 3, 0, 0, 0, 0}, 11},
		{6, 1, 2, {1, 7}, 17}, {6, 1, 2, {1, 4}, 17}, {6, 1, 2, {1, 1}, 17},
		{6, 8, 6, {200, 0, 1, 0, 1, 0}, 11}, {6, 8, 2, {0, 0}, 11},
		{6, 0x8a, 4, {0, 1, 0, 0}, 11}, {6, 0x67, 1, {1}, 11},
		{10, 4, 0, {0}, 79}, {6, 1, 3, {1, 7, 1}, -1}
	};
	Scenario s = {0};
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		packet(&s, cases[i].cls, cases[i].id, cases[i].payload, cases[i].length, cases[i].reply);
	}
	run(&s);

	uint8 payload[505];
	memset(payload, 0x7e, sizeof(payload));
	for (unsigned length = 504; length <= 505; length++) {
		s.count = 0;
		packet(&s, 6, 1, payload, length, length == 504 ? 11 : 0);
		packet(&s, 6, 0, NULL, 0, 29);
		run(&s);
	}
}

static void fixes(void)
{
	Scenario s = {0};
	static const Step times[] = {
		{10, 1000000, 0, 0}, {1000009, 1, 0, 0}, {1000010, 1000000, 0, 127},
		{1000011, 999999, 0, 0}, {2000010, 1000000, 0, 1}
	};
	packet(&s, 6, 1, (uint8[]){1, 7, 2}, 3, 11);
	packet(&s, 6, 1, (uint8[]){1, 4, 3}, 3, 11);
	for (size_t i = 0; i < sizeof(times) / sizeof(times[0]); i++) {
		s.steps[s.count++] = times[i];
	}
	packet(&s, 6, 8, (uint8[]){100, 0}, 2, 11);
	s.steps[s.count++] = (Step){3000009, 1, 0, 0};
	s.steps[s.count++] = (Step){3000010, 100000, 0, 101};
	s.steps[s.count++] = (Step){3300011, 99999, 0, 27};
	packet(&s, 6, 1, (uint8[]){1, 7, 0}, 3, 11);
	packet(&s, 6, 1, (uint8[]){1, 4, 0}, 3, 11);
	s.steps[s.count++] = (Step){3400010, ATHRILL_DEVICE_NO_EVENT, 0, 0};
	packet(&s, 6, 1, (uint8[]){1, 7, 2}, 3, 11);
	s.steps[s.count++] = (Step){3500010, 100000, 0, 0};
	s.steps[s.count++] = (Step){3600010, 100000, 0, 101};
	run(&s);
	Host a = {0}, b = {0};
	start(&a, FALSE);
	start(&b, FALSE);
	for (size_t i = 0; i < s.count; i++) {
		step(&a, s.steps[i]);
		if (s.steps[i].reply == 127) {
			b.stamp = UINT64_MAX;
			AthrillDeviceTickResult result = {0};
			TEST_CHECK(model->tick(b.device, s.steps[i].time, &result) == 0);
			compare(&a, &b);
			break;
		}
		step(&b, s.steps[i]);
	}
	model->destroy(a.device);
	model->destroy(b.device);
}

static void refuse(void *context, const char *reason)
{
	StateBuffer *image = context;
	TEST_CHECK(reason && image->expect_refusal);
	image->refused = 1;
}

static void limits(void)
{
	Host h = {0};
	start(&h, TRUE);
	step(&h, (Step){.byte = 0xb5});
	h.checking = TRUE;
	StateBuffer before = {0}, image = {0}, after = {0};
	save(&h, &before);
	TEST_CHECK(before.size == 33);
	image.size = 32;
	image.data = calloc(image.size, 1);
	TEST_CHECK(image.data);
	image.expect_refusal = 1;
	image.data[4] = 1;
	for (unsigned i = 0; i < 2; i++) {
		image.data[1] = i ? 0 : 2;
		image.data[12] = i ? 0 : 1;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		io.refuse = refuse;
		model->state->fields(h.device, &io);
		TEST_CHECK(image.refused && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(after.data, before.data, before.size));
	}
	free(after.data);
	free(image.data);
	free(before.data);
	model->destroy(h.device);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	messages();
	fixes();
	limits();
	return 0;
}
