/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#ifdef _WIN32
#define close _close
#else
#include <unistd.h>
#endif

static const AthrillDeviceModelOps *model = &athrill_device_pwm_actuator_model;
static const AthrillDeviceModelOps *timer = &athrill_device_stm32_tim_model;
enum { OUTPUTS = 16, BASE = 0x40000000 };

typedef struct {
	void *device, *tim;
	AthrillDeviceNode node;
	std_bool checking, restoring, fail;
	uint64 clock, pulses[OUTPUTS];
	char path[64], calls[OUTPUTS + 1];
	float32 commands[OUTPUTS];
	unsigned count;
	long offset;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static uint64 frequency(void *context)
{
	host(context);
	return 1000000;
}

static sint32 setting(void *context, const char *key, const char **value)
{
	TEST_CHECK(!strcmp(key, "DEVICE_CONFIG_STM32_ACTUATOR_FILE"));
	*value = host(context)->path;
	return **value ? 0 : -1;
}

static sint32 property(void *context, const char *key, const void **value, uint32 *size)
{
	static const uint32 phandle = 1;
	host(context);
	if (strcmp(key, "value-source")) {
		return -1;
	}
	*value = &phandle;
	*size = sizeof(phandle);
	return 0;
}

static sint32 sample(void *context, uint32 channel, AthrillDevicePwmSample *out)
{
	Host *h = host(context);
	TEST_CHECK(h->count < OUTPUTS && channel == (h->tim ? 1 : OUTPUTS - h->count));
	h->calls[h->count++] = (char)channel;
	if (h->tim) {
		return timer->pwm->sample(h->tim, channel, out);
	}
	*out = (AthrillDevicePwmSample){TRUE, 20000, h->pulses[OUTPUTS - channel]};
	return 0;
}

static sint32 pwm(void *context, const char *key, uint32 index, AthrillDevicePwmChannel *out)
{
	static const AthrillDevicePwmProviderOps ops = {.sample = sample};
	Host *h = host(context);
	TEST_CHECK(!strcmp(key, "pwms"));
	if (h->tim && index != 0) {
		return -1;
	}
	*out = (AthrillDevicePwmChannel){&ops, h, h->tim ? 1 : OUTPUTS - index};
	return 0;
}

static sint32 output(void *context, const float32 *values, uint32 count)
{
	Host *h = host(context);
	TEST_CHECK(count == (h->tim ? 1 : OUTPUTS) && h->count == count);
	h->calls[h->count++] = 'S';
	memcpy(h->commands, values, count * sizeof(float32));
	return h->fail ? -1 : 0;
}

static sint32 source(void *context, const char *key, AthrillDeviceValueSource *out)
{
	static const AthrillDeviceValueProviderOps ops = {.actuator_output = output};
	TEST_CHECK(!strcmp(key, "value-source"));
	*out = (AthrillDeviceValueSource){&ops, host(context)};
	return 0;
}

static void start(Host *h, std_bool trace, std_bool restore)
{
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .time_frequency_hz = frequency, .host_value = setting
	};
	static const AthrillDeviceNodeOps node_ops = {.get_property = property};
	static const AthrillDeviceResourceOps resources = {.get_value_source = source, .get_pwm = pwm};
	h->node = (AthrillDeviceNode){.ops = &node_ops, .context = h};
	AthrillDeviceCreateArgs args = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->restoring = restore;
	if (trace) {
		strcpy(h->path, TEST_TMP_DIR "/actuator-XXXXXX");
		TEST_CHECK(!close(mkstemp(h->path)));
		FILE *file = fopen(h->path, "w");
		TEST_CHECK(file && fputs("old", file) >= 0 && !fclose(file));
	}
	TEST_CHECK(model->create(&args, &h->device) == 0);
	TEST_CHECK(model->connect(h->device, &connect) == 0);
	TEST_CHECK(model->reset(h->device) == 0 && h->count == 0);
}

static void stop(Host *h)
{
	model->destroy(h->device);
	if (*h->path) {
		TEST_CHECK(!remove(h->path));
	}
}

static size_t read_trace(Host *h, char *data, size_t size)
{
	FILE *file = fopen(h->path, "rb");
	TEST_CHECK(file && !fseek(file, h->offset, SEEK_SET));
	size_t n = fread(data, 1, size, file);
	TEST_CHECK(n < size && !ferror(file) && !fclose(file));
	h->offset += (long)n;
	return n;
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count && !memcmp(a->calls, b->calls, a->count));
	TEST_CHECK(!memcmp(a->commands, b->commands, sizeof(a->commands)));
	StateBuffer x = {0}, y = {0};
	AthrillStateIo io = state_io(&x, ATHRILL_STATE_SAVE);
	model->state->fields(a->device, &io);
	io = state_io(&y, ATHRILL_STATE_SAVE);
	model->state->fields(b->device, &io);
	TEST_CHECK(x.size == 12 * OUTPUTS && y.size == x.size && !memcmp(x.data, y.data, x.size));
	free(x.data);
	free(y.data);
	if (*a->path) {
		char first[2048], second[2048];
		size_t n = read_trace(a, first, sizeof(first));
		TEST_CHECK(n == read_trace(b, second, sizeof(second)) && !memcmp(first, second, n));
	}
}

typedef struct {
	uint32 first, last;
	int set;
} Step;

static void step(Host *h, Step s)
{
	h->count = 0;
	h->fail = s.set < 0;
	for (unsigned i = 0; i < OUTPUTS; i++) {
		h->pulses[i] = s.first ? s.first + i : 0;
	}
	h->pulses[OUTPUTS - 1] = s.last;
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(model->tick(h->device, 0, &result) == (h->fail ? -1 : 0));
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(h->count == OUTPUTS + (s.set != 0));
}

static void run(std_bool trace)
{
	static const Step steps[] = {
		{0, 0, 0}, {0, 0, 0}, {900, 1000, 0}, {1200, 1700, 1}, {1200, 1700, 0},
		{1300, 1800, -1}, {1300, 1800, 0}, {1300, 1900, 1}, {2000, 2100, 1},
		{2100, 2200, 0}, {0, 0, 1}, {0, 0, 0}
	};
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, trace, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		start(&b, trace, TRUE);
		if (trace) {
			char data[16384];
			TEST_CHECK(read_trace(&b, data, sizeof(data)) == 3 && !memcmp(data, "old", 3));
			b.offset = 0;
			read_trace(&a, data, sizeof(data));
		}
		a.checking = b.checking = TRUE;
		state_check(model->state, a.device, b.device);
		a.checking = b.checking = b.restoring = FALSE;
		memcpy(b.commands, a.commands, sizeof(a.commands));
		b.count = a.count = 0;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b);
		}
		stop(&a);
		stop(&b);
	}
}

static sint32 reg(void *context, const char *key, uint32 index, uint32 *value)
{
	host(context);
	TEST_CHECK(!strcmp(key, "reg") && !index);
	*value = BASE;
	return 0;
}

static sint32 interrupt(void *context, const char *key, uint32 index, AthrillDeviceIrqLine *line)
{
	host(context);
	TEST_CHECK(!strcmp(key, "global") && !index);
	line->value = 28;
	return 0;
}

static uint64 now(void *context)
{
	return host(context)->clock;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	(void)line;
	host(context);
	return FALSE;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)line;
	(void)level;
	host(context);
	return 0;
}

static void wake(void *context)
{
	host(context);
}

static void update(void)
{
	static const AthrillDeviceTargetOps target = {.time_now = now, .irq_set = irq, .irq_is_active = active};
	static const AthrillDeviceNodeOps node_ops = {.get_property = property, .get_u32 = reg};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake
	};
	Host h = {0};
	AthrillDeviceNode node = {.ops = &node_ops, .context = &h};
	AthrillDeviceCreateArgs args = {&target, &h, &node};
	AthrillDeviceConnectArgs connect = {&resources, &h};
	TEST_CHECK(timer->create(&args, &h.tim) == 0);
	TEST_CHECK(timer->connect(h.tim, &connect) == 0 && timer->reset(h.tim) == 0);
	start(&h, FALSE, FALSE);
	static const uint32 writes[][2] = {
		{44, 9999}, {24, 0x68}, {32, 1}, {52, 600}, {20, 1}, {0, 1}, {52, 900}
	};
	for (size_t i = 0; i < sizeof(writes) / sizeof(writes[0]); i++) {
		TEST_CHECK(timer->mmio->write(h.tim, BASE + writes[i][0], 4, writes[i][1]) == 0);
	}
	AthrillDeviceTickResult result = {0};
	for (unsigned i = 0; i < 2; i++) {
		h.count = 0;
		h.clock = 19999 + i;
		TEST_CHECK(timer->tick(h.tim, h.clock, &result) == 0);
		TEST_CHECK(model->tick(h.device, h.clock, &result) == 0);
		TEST_CHECK(h.commands[0] == (i ? 0.8F : 0.2F));
	}
	stop(&h);
	timer->destroy(h.tim);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	run(FALSE);
	run(TRUE);
	update();
	return 0;
}
