/* SPDX-License-Identifier: MIT */
#include "ev3_motors.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define MOST_PHASE ((int64_t)1 << 62)

/* Bit 0 is IN0, bit 1 is IN1. Both released inputs share one PWM net. */
static unsigned bridge(const Ev3Motor *motor, std_bool pwm)
{
	unsigned state = 0;
	for (unsigned i = 0; i < 2; i++) {
		const Ev3BridgeInput *input = &motor->inputs[i];
		if (input->output ? input->high : pwm) {
			state |= 1U << i;
		}
	}
	return state;
}

static void accumulate(Ev3Motor *motor, uint64 end, std_bool boundary)
{
	if (end <= motor->since || !motor->present || motor->failed) {
		return;
	}
	unsigned low = bridge(motor, FALSE);
	unsigned high = bridge(motor, TRUE);
	uint64 on = 0;
	const AthrillDevicePwmProviderOps *ops = motor->pwm.ops;
	sint32 (*count)(void *, uint32, uint64, uint64, uint64 *) =
		boundary ? ops->high_time_at_boundary : ops->high_time;
	if (low != high && count(motor->pwm.instance,
	    motor->pwm.channel, motor->since, end, &on) != 0) {
		motor->failed = TRUE;
		return;
	}
	motor->clocks[low] += end - motor->since - on;
	motor->clocks[high] += on;
	motor->since = end;
}

static void input_changed(void *instance, std_bool output, std_bool high)
{
	Ev3BridgeInput *input = instance;
	Ev3Motor *motor = input->motor;
	accumulate(motor, motor->target_ops->time_now(motor->target), FALSE);
	input->output = output;
	input->high = high;
}

sint32 ev3_motor_command(Ev3Motor *motor, uint64 end, uint64 duration, std_bool boundary,
	Ev3Drive *command)
{
	*command = (Ev3Drive){ 0 };
	if (!motor->present) {
		return 0;
	}
	accumulate(motor, end, boundary);
	if (motor->failed) {
		return -1;
	}
	double forward = (double)motor->clocks[1 + motor->forward_input];
	double reverse = (double)motor->clocks[2 - motor->forward_input];
	command->duty = (forward - reverse) / (double)duration;
	command->brake = (double)motor->clocks[3] / duration;
	command->coast = (double)motor->clocks[0] / duration;
	memset(motor->clocks, 0, sizeof(motor->clocks));
	return 0;
}

/* Hardware Developer Kit, no-load speed and current and stall current at 9 V. */
double ev3_motor_target(MotorKind kind, uint32 battery_mv, const Ev3Drive *drive, double speed)
{
	double rpm = kind == LARGE ? 175 : 260;
	double no_load = kind == LARGE ? 0.060 : 0.080;
	double stall = kind == LARGE ? 1.8 : 0.8;
	double w0 = rpm * (2 * 3.14159265358979323846 / 60);
	double ke = (9 - no_load * 9 / stall) / w0;
	return drive->duty * (battery_mv / 1000.0) / ke + drive->coast * speed;
}

/* After inversion, positive motion goes through 00, 10, 11, 01
 * (INT, DIR). Each successive half degree changes just one line. */
static sint32 drive_tacho(Ev3Motor *motor)
{
	unsigned phase = (unsigned)motor->phase & 3U;
	std_bool interrupt = phase == 1 || phase == 2;
	std_bool direction = (phase >= 2) != motor->equal_on_forward;
	if (motor->resources->gpio_drive(motor->context, motor->direction, direction) != 0) {
		return -1;
	}
	return motor->resources->gpio_drive(motor->context, motor->tacho, motor->detect || interrupt);
}

static void detect_changed(void *instance, std_bool output, std_bool high)
{
	Ev3Motor *motor = instance;
	motor->detect = output && high;
	if (motor->present && drive_tacho(motor) != 0) {
		motor->failed = TRUE;
	}
}

sint32 ev3_motor_connect(Ev3Motor *motor, const AthrillDeviceConnectArgs *args,
	const AthrillDeviceNode *node, uint32 index)
{
	const AthrillDeviceResourceOps *resources = args->resources;
	void *context = args->context;
	motor->resources = resources;
	motor->context = context;
	if (resources->struct_size < offsetof(AthrillDeviceResourceOps, watch_gpio_drive) +
	    sizeof(resources->watch_gpio_drive) || !resources->watch_gpio_drive ||
	    resources->get_pwm(context, "pwms", index, &motor->pwm) != 0 ||
	    motor->pwm.ops->abi_minor < 35 ||
	    motor->pwm.ops->struct_size < offsetof(AthrillDevicePwmProviderOps, high_time_at_boundary) +
	    sizeof(motor->pwm.ops->high_time_at_boundary) || !motor->pwm.ops->high_time ||
	    !motor->pwm.ops->high_time_at_boundary ||
	    resources->get_gpio(context, "tacho-gpios", index, &motor->tacho) != 0 ||
	    resources->get_gpio(context, "dir-gpios", index, &motor->direction) != 0 ||
	    node->ops->get_u32(node->context, "athrill,forward-inputs", index, &motor->forward_input) != 0 ||
	    motor->forward_input > 1 ||
	    node->ops->get_u32(node->context, "athrill,dir-equals-tacho-on-forward", index,
		&motor->equal_on_forward) != 0 || motor->equal_on_forward > 1) {
		return -1;
	}
	motor->inputs[0].motor = motor;
	motor->inputs[1].motor = motor;
	if (resources->watch_gpio_drive(context, "in0-gpios", index, input_changed, &motor->inputs[0]) != 0 ||
	    resources->watch_gpio_drive(context, "in1-gpios", index, input_changed, &motor->inputs[1]) != 0) {
		return -1;
	}
	return resources->watch_gpio_drive(context, "det-gpios", index, detect_changed, motor);
}

sint32 ev3_motor_reset(Ev3Motor *motor, uint64 now, double angle)
{
	motor->since = now;
	motor->failed = FALSE;
	memset(motor->clocks, 0, sizeof(motor->clocks));
	motor->origin = angle;
	motor->phase = 0;
	motor->destination = 0;
	motor->transitions = 0;
	motor->emitted = 0;
	return motor->present ? drive_tacho(motor) : 0;
}

sint32 ev3_motor_schedule(Ev3Motor *motor, uint64 start, uint64 duration, double angle)
{
	if (!motor->present) {
		return 0;
	}
	/* Use the absolute position so crossing the same boundary backwards
	 * undoes exactly the same transition, even after a sub-degree move. */
	double phase = floor((angle - motor->origin) * (360.0 / 3.14159265358979323846));
	if (!isfinite(phase) || fabs(phase) >= MOST_PHASE || motor->emitted != motor->transitions) {
		return -1;
	}
	motor->destination = (int64_t)phase;
	motor->transitions = (uint64)llabs(motor->destination - motor->phase);
	motor->emitted = 0;
	motor->start = start;
	motor->duration = duration;
	return motor->transitions <= duration ? 0 : -1;
}

uint64 ev3_motor_next(const Ev3Motor *motor)
{
	if (motor->emitted == motor->transitions) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	/* Centres of equal subdivisions, computed from the start each time. */
	return motor->start + motor->duration * (2 * motor->emitted + 1) / (2 * motor->transitions);
}

sint32 ev3_motor_emit(Ev3Motor *motor, uint64 now)
{
	while (motor->emitted < motor->transitions && ev3_motor_next(motor) <= now) {
		motor->phase += motor->destination > motor->phase ? 1 : -1;
		motor->emitted++;
		if (drive_tacho(motor) != 0) {
			return -1;
		}
	}
	return 0;
}

void ev3_motor_fields(Ev3Motor *motor, uint64 deadline, uint64 duration, const AthrillStateIo *io)
{
	for (unsigned i = 0; i < 2; i++) {
		if (ATHRILL_STATE_BOOL(io, motor, inputs[i].output)) {
			ATHRILL_STATE_BOOL(io, motor, inputs[i].high);
		}
	}
	ATHRILL_STATE_BOOL(io, motor, detect);
	uint64 counted = 0;
	for (unsigned i = 0; i < 4; i++) {
		counted += ATHRILL_STATE_U64(io, motor, clocks[i]);
	}
	ATHRILL_STATE_F64(io, motor, origin);
	int64_t phase = ATHRILL_STATE_S64(io, motor, phase);
	int64_t destination = ATHRILL_STATE_S64(io, motor, destination);
	ATHRILL_STATE_U64(io, motor, start);
	uint64 emitted = ATHRILL_STATE_U64(io, motor, emitted);
	uint64 left = phase < destination ? (uint64)destination - (uint64)phase : (uint64)phase - (uint64)destination;
	if (emitted > duration || left > duration - emitted || destination >= MOST_PHASE || destination <= -MOST_PHASE) {
		io->refuse(io->context, "more tacho edges than fit into a step");
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		motor->since = deadline - duration + counted;
		motor->duration = duration;
		motor->transitions = emitted + left;
	}
}
