/* Issue 282: the DShot ESC, its fault schedule and the PWM actuator. SPDX-License-Identifier: MIT */
#include "models.h"
#include "repro.h"

#define HZ	216000000ULL
#define BIT	360U			/* DShot600: 5/3 us */

static AthrillDevicePwmPeriodCallback callback[16];
static void *listener[16];
static uint32 pwms = 4U;
static uint32 sink_calls, sink_refuses, sample_fails = 99U;
static float32 sink_last[16];
static uint64 pulse_us[16];
static uint8 line[64];
static uint32 line_len;
static uint32 fault_frames;
static const char *stops;
static const AthrillDeviceEscFaultOps *schedule_ops;

static uint64 frequency(void *t) { (void)t; return HZ; }
static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	if ((stops != NULL) && (strcmp(key, "DEVICE_CONFIG_ESC_MOTOR_STOP") == 0)) {
		*value = stops;
		return 0;
	}
	return -1;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c; (void)index;
	if (strcmp(name, "athrill,signal-timeout-us") == 0) {
		*value = 500000U;
		return 0;
	}
	return -1;
}
static const uint32 phandle = 1U;
static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	(void)c;
	if (strcmp(name, "value-source") != 0) {
		return -1;
	}
	*data = &phandle;
	*size = sizeof(phandle);
	return 0;
}
static sint32 sample(void *i, uint32 channel, AthrillDevicePwmSample *s)
{
	(void)i;
	if (channel == sample_fails) {
		return -1;
	}
	s->enabled = TRUE;
	s->period_clocks = 2500U * (HZ / 1000000U);
	s->high_clocks = pulse_us[channel] * (HZ / 1000000U);
	return 0;
}
static sint32 watch(void *i, uint32 channel, AthrillDevicePwmPeriodCallback call, void *l)
{
	(void)i;
	callback[channel] = call;
	listener[channel] = l;
	return 0;
}
static const AthrillDevicePwmProviderOps pwm_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDevicePwmProviderOps), .sample = sample, .watch = watch,
};
static sint32 get_pwm(void *c, const char *property, uint32 index, AthrillDevicePwmChannel *channel)
{
	(void)c; (void)property;
	if (index >= pwms) {
		return -1;
	}
	channel->ops = &pwm_ops;
	channel->instance = NULL;
	channel->channel = index;
	return 0;
}
static sint32 output(void *i, const float32 *values, uint32 count)
{
	(void)i;
	sink_calls++;
	if (sink_refuses != 0U) {
		sink_refuses--;
		return -1;
	}
	memcpy(sink_last, values, count * sizeof(values[0]));
	return 0;
}
static const AthrillDeviceValueProviderOps sink_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceValueProviderOps), NULL, NULL, output
};
static sint32 get_value_source(void *c, const char *property, AthrillDeviceValueSource *source)
{
	(void)c; (void)property;
	source->ops = &sink_ops;
	source->instance = NULL;
	return 0;
}
static sint32 fault_command(void *i, uint32 motor, uint64 time, AthrillDeviceEscCommand *c, AthrillDeviceEscFaultAction *action)
{
	(void)i; (void)motor; (void)time; (void)c;
	fault_frames++;
	*action = ATHRILL_DEVICE_ESC_FAULT_PASS;
	return 0;
}
static sint32 fault_telemetry(void *i, uint32 motor, uint64 time, AthrillDeviceEscTelemetry *t, AthrillDeviceEscFaultAction *action)
{
	(void)i; (void)motor; (void)time; (void)t;
	*action = ATHRILL_DEVICE_ESC_FAULT_PASS;
	return 0;
}
static const AthrillDeviceEscFaultOps fault_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceEscFaultOps), fault_command, fault_telemetry
};
static sint32 get_esc_fault(void *c, const char *property, const AthrillDeviceEscFaultOps **ops, void **instance)
{
	(void)c; (void)property;
	*ops = &fault_ops;
	*instance = NULL;
	return 0;
}
static sint32 esc_fault_provide(void *c, const AthrillDeviceEscFaultOps *ops, void *instance)
{
	(void)c; (void)instance;
	schedule_ops = ops;
	return 0;
}
static sint32 uart_send(void *c, uint8 data)
{
	(void)c;
	if (line_len < sizeof(line)) {
		line[line_len++] = data;
	}
	return 0;
}

static sint32 make(const AthrillDeviceModelOps *model, void **instance)
{
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceNodeOps node_ops;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode node;
	AthrillDeviceCreateArgs args;
	AthrillDeviceConnectArgs connect;

	target_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_frequency_hz = frequency;
	target_ops.host_value = host_value;
	node_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	node_ops.get_property = get_property;
	resources.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	resources.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	resources.struct_size = sizeof(resources);
	resources.get_pwm = get_pwm;
	resources.get_value_source = get_value_source;
	resources.get_esc_fault = get_esc_fault;
	resources.esc_fault_provide = esc_fault_provide;
	resources.uart_send = uart_send;
	node.path = "/motors";
	node.ops = &node_ops;
	memset(&args, 0, sizeof(args));
	args.target_ops = &target_ops;
	args.node = &node;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	if ((model->create(&args, instance) != 0) || (model->connect(*instance, &connect) != 0)) {
		return -1;
	}
	return model->reset(*instance);
}

static void bits(uint32 motor, uint64 time, uint64 periods, int one)
{
	AthrillDevicePwmSample s = { TRUE, BIT, (one != 0) ? (BIT * 2U / 3U) : (BIT / 3U) };

	callback[motor](listener[motor], motor, time, periods, &s);
}
static void idle(uint32 motor, uint64 time)
{
	AthrillDevicePwmSample s = { TRUE, BIT, 0U };

	callback[motor](listener[motor], motor, time, 1U, &s);
}
static void send(uint32 motor, uint64 time, uint32 value, uint32 request)
{
	uint32 data = (value << 1) | request, frame = (data << 4) | ((data ^ (data >> 4) ^ (data >> 8)) & 0xFU), i;

	for (i = 0U; i < 16U; i++) {
		bits(motor, time + (i * BIT), 1U, (int)((frame >> (15U - i)) & 1U));
	}
	idle(motor, time + (16U * BIT));
}

/* Full throttle, 30 A; the signal is lost after 0.5 s: 30 A * 0.5 s = 4.17 mAh. */
static int consumption(void)
{
	AthrillDeviceTickResult result = {0};
	void *esc;

	if (make(&athrill_device_dshot_esc_model, &esc) != 0) {
		return 2;
	}
	send(0U, 1000U, 2047U, 0U);
	if ((athrill_device_dshot_esc_model.tick(esc, HZ, &result) != 0) || (sink_calls != 2U)) {
		return 2;	/* on and off */
	}
	send(0U, HZ + 1000U, 0U, 1U);
	if (line_len != 10U) {
		return 2;
	}
	return repro_result(((line[5] << 8) | line[6]) < 4, "30 A until the signal is lost after 0.5 s: consumption %u mAh, 4 expected",
		(line[5] << 8) | line[6]);
}

static int nine_motors(void)
{
	void *esc;
	sint32 result;

	pwms = 9U;
	result = make(&athrill_device_dshot_esc_model, &esc);
	return repro_result((result == 0) && (callback[8] == NULL), "9 pwms: connect gives %d, the ninth is %s", result,
		(callback[8] == NULL) ? "not used" : "used");
}

static int nine_stops(void)
{
	AthrillDeviceEscFaultAction action = ATHRILL_DEVICE_ESC_FAULT_PASS;
	AthrillDeviceEscCommand command = {0};
	void *schedule;
	sint32 result;

	stops = "0@1+1@1+2@1+3@1+4@1+5@1+6@1+7@1+8@1";
	result = make(&athrill_device_esc_fault_schedule_model, &schedule);
	if (result != 0) {
		return repro_result(0, "9 stops are refused");
	}
	command.value = 1000U;
	command.valid = TRUE;
	(void)schedule_ops->command(schedule, 8U, HZ, &command, &action);
	return repro_result(command.value != 0U, "9 stops: taken, the ninth motor's command after its time is %u", command.value);
}

/* 40 equal bits: two frames, both not valid */
static int equal_bits(void)
{
	void *esc;
	uint32 i, one_by_one, at_once;

	if (make(&athrill_device_dshot_esc_model, &esc) != 0) {
		return 2;
	}
	for (i = 0U; i < 40U; i++) {
		bits(0U, 1000U + (i * BIT), 1U, 1);
	}
	one_by_one = fault_frames;
	fault_frames = 0U;
	bits(1U, 1000U, 40U, 1);
	at_once = fault_frames;
	return repro_result(one_by_one != at_once, "40 equal bits: %u frames one by one, %u at once", one_by_one, at_once);
}

/* Output 1 goes to 1500 us; for one tick output 2 has no sample, or the receiver refuses. */
static int again(uint32 no_sample, uint32 refuses, const char *what)
{
	const AthrillDeviceModelOps *model = &athrill_device_pwm_actuator_model;
	AthrillDeviceTickResult result = {0};
	void *actuator;

	pwms = 2U;
	pulse_us[0] = 1000U;
	pulse_us[1] = 1000U;
	if ((make(model, &actuator) != 0) || (model->tick(actuator, 1U, &result) != 0)) {
		return 2;
	}
	pulse_us[0] = 1500U;
	sample_fails = no_sample;
	sink_refuses = refuses;
	if (model->tick(actuator, 2U, &result) == 0) {
		return 2;
	}
	sample_fails = 99U;
	(void)model->tick(actuator, 3U, &result);
	(void)model->tick(actuator, 4U, &result);
	return repro_result(sink_last[0] != 0.5F, "%s when output 1 went to 1500 us: two ticks later the receiver has %.1f, 0.5 expected",
		what, sink_last[0]);
}
static int sample_failed(void) { return again(1U, 0U, "output 2 had no sample"); }
static int refused(void) { return again(99U, 1U, "the receiver refused"); }

static const ReproCase cases[] = {
	{ "consumption", consumption }, { "nine-motors", nine_motors }, { "nine-stops", nine_stops },
	{ "equal-bits", equal_bits }, { "sample-failed", sample_failed }, { "refused", refused },
};
REPRO_MAIN(cases)
