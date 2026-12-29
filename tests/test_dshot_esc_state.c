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

static const AthrillDeviceModelOps *model = &athrill_device_dshot_esc_model;
static const AthrillDeviceModelOps *schedule = &athrill_device_esc_fault_schedule_model;
enum { MOTORS = 8, MS = 12000, PERIOD = 40, LOSS = 360 * MS };

typedef struct {
	void *device, *fault, *listener[MOTORS];
	AthrillDeviceNode node;
	AthrillDevicePwmPeriodCallback period[MOTORS];
	const AthrillDeviceEscFaultOps *hooks;
	std_bool checking, restoring, status;
	const char *path;
	uint64 calls[32][12];
	size_t count;
	uint8 wire[10];
	unsigned sent;
	float32 commands[MOTORS];
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static uint64 *record(Host *h, char op, uint32 motor, uint64 time)
{
	TEST_CHECK(h->count < sizeof(h->calls) / sizeof(h->calls[0]));
	uint64 *call = h->calls[h->count++];
	call[0] = op;
	call[1] = motor;
	call[2] = time;
	return call;
}

static sint32 output(void *context, const float32 *values, uint32 count)
{
	Host *h = host(context);
	TEST_CHECK(count == MOTORS);
	memcpy(h->commands, values, sizeof(h->commands));
	memcpy(record(h, 'S', 0, 0) + 3, values, sizeof(h->commands));
	return 0;
}

static sint32 send_byte(void *context, uint8 byte)
{
	Host *h = host(context);
	TEST_CHECK(h->sent < sizeof(h->wire));
	h->wire[h->sent++] = byte;
	record(h, 'U', byte, 0);
	return 0;
}

static sint32 status(void *context, uint32 motor, AthrillDeviceMotorStatus *out)
{
	record(host(context), 'M', motor, 0);
	*out = (AthrillDeviceMotorStatus){1000, 30, 0, 0, TRUE};
	return 0;
}

static sint32 command(void *context, uint32 motor, uint64 time,
	AthrillDeviceEscCommand *cmd, AthrillDeviceEscFaultAction *action)
{
	Host *h = host(context);
	uint64 *call = record(h, 'C', motor, time);
	call[3] = cmd->frame;
	call[4] = cmd->valid;
	call[5] = cmd->value;
	call[6] = cmd->telemetry_request;
	sint32 result = h->hooks->command(h->fault, motor, time, cmd, action);
	call[7] = *action;
	call[8] = cmd->value;
	return result;
}

static sint32 telemetry(void *context, uint32 motor, uint64 time,
	AthrillDeviceEscTelemetry *tel, AthrillDeviceEscFaultAction *action)
{
	Host *h = host(context);
	uint64 *call = record(h, 'T', motor, time);
	const float32 values[] = {tel->temperature_c, tel->voltage_v, tel->current_a, tel->consumption_mah, tel->erpm};
	memcpy(call + 3, values, sizeof(values));
	return h->hooks->telemetry(h->fault, motor, time, tel, action);
}

static sint32 provide(void *context, const AthrillDeviceEscFaultOps *ops, void *instance)
{
	Host *h = host(context);
	TEST_CHECK(instance == h->fault);
	h->hooks = ops;
	return 0;
}

static sint32 fault(void *context, const char *key, const AthrillDeviceEscFaultOps **ops, void **instance)
{
	static const AthrillDeviceEscFaultOps hooks = {.command = command, .telemetry = telemetry};
	TEST_CHECK(!strcmp(key, "fault-model"));
	*ops = &hooks;
	*instance = host(context);
	return 0;
}

static sint32 motor_status(void *context, const char *key, const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	static const AthrillDeviceMotorStatusOps provider = {.motor_status = status};
	TEST_CHECK(!strcmp(key, "value-source"));
	*ops = &provider;
	*instance = host(context);
	return host(context)->status ? 0 : -1;
}

static sint32 source(void *context, const char *key, AthrillDeviceValueSource *out)
{
	static const AthrillDeviceValueProviderOps ops = {.actuator_output = output};
	TEST_CHECK(!strcmp(key, "value-source"));
	*out = (AthrillDeviceValueSource){&ops, host(context)};
	return 0;
}

static sint32 watch(void *context, uint32 channel, AthrillDevicePwmPeriodCallback cb, void *listener)
{
	Host *h = host(context);
	TEST_CHECK(channel < MOTORS && !h->period[channel]);
	h->period[channel] = cb;
	h->listener[channel] = listener;
	return 0;
}

static sint32 pwm(void *context, const char *key, uint32 index, AthrillDevicePwmChannel *out)
{
	static const AthrillDevicePwmProviderOps ops = {.struct_size = sizeof(ops), .watch = watch};
	TEST_CHECK(!strcmp(key, "pwms") && index < MOTORS);
	*out = (AthrillDevicePwmChannel){&ops, host(context), index};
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

static sint32 setting(void *context, const char *key, const char **value)
{
	Host *h = host(context);
	if (!strcmp(key, "DEVICE_CONFIG_DSHOT_ESC_FILE") && h->path) {
		*value = h->path;
		return 0;
	}
	if (!strcmp(key, "DEVICE_CONFIG_ESC_MOTOR_STOP")) {
		*value = "1@1000";
		return 0;
	}
	return -1;
}

static sint32 config(void *context, const char *key, uint32 index, uint32 *value)
{
	host(context);
	TEST_CHECK(!index);
	if (strcmp(key, "athrill,signal-timeout-us")) {
		return -1;
	}
	*value = 360000;
	return 0;
}

static uint64 frequency(void *context)
{
	host(context);
	return MS * 1000;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static void start(Host *h, std_bool status_on, std_bool restore)
{
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .time_frequency_hz = frequency, .host_value = setting
	};
	static const AthrillDeviceNodeOps node_ops = {.get_property = property, .get_u32 = config};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_pwm = pwm, .get_value_source = source,
		.esc_fault_provide = provide, .get_esc_fault = fault, .get_motor_status = motor_status,
		.uart_send = send_byte
	};
	h->node = (AthrillDeviceNode){.ops = &node_ops, .context = h};
	AthrillDeviceCreateArgs args = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->restoring = restore;
	h->status = status_on;
	TEST_CHECK(schedule->create(&args, &h->fault) == 0);
	TEST_CHECK(schedule->connect(h->fault, &connect) == 0 && schedule->reset(h->fault) == 0);
	TEST_CHECK(model->create(&args, &h->device) == 0);
	TEST_CHECK(model->connect(h->device, &connect) == 0);
	TEST_CHECK(model->reset(h->device) == 0 && !h->count);
}

static void stop(Host *h)
{
	model->destroy(h->device);
	schedule->destroy(h->fault);
}

static void save(Host *h, StateBuffer *image)
{
	AthrillStateIo io = state_io(image, ATHRILL_STATE_SAVE);
	model->state->fields(h->device, &io);
}

static void compare(Host *a, Host *b)
{
	TEST_CHECK(a->count == b->count && !memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	TEST_CHECK(!memcmp(a->commands, b->commands, sizeof(a->commands)));
	StateBuffer x = {0}, y = {0};
	save(a, &x);
	save(b, &y);
	TEST_CHECK(x.size == 32 * MOTORS && y.size == x.size && !memcmp(x.data, y.data, x.size));
	free(x.data);
	free(y.data);
}

typedef struct {
	uint64 time, interval;
	uint32 motor, high, periods;
} Step;

typedef struct {
	Step steps[704];
	size_t count;
} Scenario;

static void frame(Scenario *s, uint32 motor, uint64 end, uint16 word, std_bool gap)
{
	uint64 time = end - 16 * PERIOD;
	if (gap) {
		s->steps[s->count++] = (Step){time - PERIOD, 0, motor, 0, 1};
	}
	for (unsigned i = 0; i < 16; i++) {
		uint32 high = word & (0x8000U >> i) ? 30 : 15;
		s->steps[s->count++] = (Step){time + i * PERIOD, 0, motor, high, 1};
	}
}

static void step(Host *h, Step s)
{
	h->sent = h->count = 0;
	memset(h->calls, 0, sizeof(h->calls));
	if (s.periods) {
		AthrillDevicePwmSample sample = {TRUE, PERIOD, s.high};
		h->period[s.motor](h->listener[s.motor], s.motor, s.time, s.periods, &sample);
	} else {
		AthrillDeviceTickResult result = {0};
		TEST_CHECK(model->tick(h->device, s.time, &result) == 0);
		TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
		TEST_CHECK(result.next_event_interval == s.interval);
	}
	if (h->sent) {
		TEST_CHECK(h->sent == 10 && h->wire[1] == 0x06 && h->wire[2] == 0x40);
		if (s.time + PERIOD == MS + 2 * LOSS + 1000) {
			TEST_CHECK(h->wire[5] == 0 && h->wire[6] == (h->status ? 6 : 3));
		}
		if (s.time + PERIOD == 1000 * MS) {
			TEST_CHECK(h->calls[0][7] == ATHRILL_DEVICE_ESC_FAULT_REPLACE && h->commands[1] == 0);
		}
	}
}

static void run(const Scenario *s, std_bool status_on)
{
	for (size_t cut = 0; cut <= s->count; cut++) {
		Host a = {0}, b = {0};
		start(&a, status_on, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, s->steps[i]);
		}
		start(&b, status_on, TRUE);
		a.checking = b.checking = TRUE;
		state_check(model->state, a.device, b.device);
		a.checking = b.checking = b.restoring = FALSE;
		memcpy(b.commands, a.commands, sizeof(a.commands));
		for (size_t i = cut; i < s->count; i++) {
			step(&a, s->steps[i]);
			step(&b, s->steps[i]);
			compare(&a, &b);
		}
		stop(&a);
		stop(&b);
	}
}

static void motors(void)
{
	Scenario s = {0};
	for (unsigned i = 0; i < MOTORS; i++) {
		frame(&s, i, (i + 1) * MS, 0xffff, FALSE);
		frame(&s, i, (i + 1) * MS + 1000, 0xfffe, TRUE);
		frame(&s, i, (i + 1) * MS + 2000, 0xffff, FALSE);
		frame(&s, i, (i + 1) * MS + 3000, 0xffff, FALSE);
		frame(&s, i, (i + 1) * MS + 4000, 0xffff, TRUE);
	}
	s.steps[s.count++] = (Step){MS + 4000 + LOSS - 1, 1};
	s.steps[s.count++] = (Step){MS + 4000 + LOSS, MS};
	s.steps[s.count++] = (Step){8 * MS + 4000 + LOSS, ATHRILL_DEVICE_NO_EVENT};
	run(&s, FALSE);
}

static void charge(std_bool status_on)
{
	Scenario s = {0};
	frame(&s, 0, MS, 0xffff, FALSE);
	frame(&s, 0, MS + LOSS, 0xffff, TRUE);
	s.steps[s.count++] = (Step){MS + 2 * LOSS, ATHRILL_DEVICE_NO_EVENT};
	frame(&s, 0, MS + 2 * LOSS + 1000, 0x0011, TRUE);
	frame(&s, 1, 999 * MS, 0xffff, FALSE);
	frame(&s, 1, 1000 * MS, 0xffff, TRUE);
	run(&s, status_on);
}

static void burst(void)
{
	char path[] = TEST_TMP_DIR "/esc-XXXXXX";
	TEST_CHECK(!close(mkstemp(path)));
	Host a = {0}, b = {.path = path};
	start(&a, FALSE, FALSE);
	start(&b, FALSE, TRUE);
	a.checking = b.checking = TRUE;
	state_check(model->state, a.device, b.device);
	a.checking = b.checking = b.restoring = FALSE;
	step(&a, (Step){0, 0, 0, 15, 32});
	step(&b, (Step){0, 0, 0, 15, 32});
	TEST_CHECK(a.count == 1 && a.calls[0][0] == 'C');
	compare(&a, &b);
	stop(&a);
	stop(&b);
	FILE *file = fopen(path, "r");
	char line[128];
	TEST_CHECK(file && fgets(line, sizeof(line), file) && strstr(line, "frame=0x0000"));
	TEST_CHECK(!fgets(line, sizeof(line), file) && !fclose(file) && !remove(path));
}

static void limits(void)
{
	Host h = {0};
	start(&h, FALSE, TRUE);
	step(&h, (Step){0, 0, 0, 30, 3});
	h.checking = TRUE;
	StateBuffer before = {0}, image = {0}, after = {0};
	save(&h, &before);
	save(&h, &image);
	for (size_t i = 2; i <= 7; i++) {
		if (i > 2 && i < 6) {
			continue;
		}
		image.data[i] = i == 2 ? 16 : 2;
		image.expect_refusal = 1;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.device, &io);
		TEST_CHECK(image.refused && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(before.data, after.data, before.size));
		image.data[i] = before.data[i];
	}
	free(before.data);
	free(image.data);
	free(after.data);
	stop(&h);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	motors();
	charge(FALSE);
	charge(TRUE);
	burst();
	limits();
	return 0;
}
