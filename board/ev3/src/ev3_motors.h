/* SPDX-License-Identifier: MIT */
#ifndef EV3_MOTORS_H
#define EV3_MOTORS_H

#include "ev3_config.h"

typedef struct {
	double duty, brake, coast;
} Ev3Drive;

double ev3_motor_target(MotorKind kind, uint32 battery_mv, const Ev3Drive *drive, double speed);

typedef struct Ev3Motor Ev3Motor;

typedef struct {
	Ev3Motor *motor;
	std_bool output, high;
} Ev3BridgeInput;

struct Ev3Motor {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDevicePwmChannel pwm;
	AthrillDeviceGpioLine tacho, direction;
	Ev3BridgeInput inputs[2];
	uint32 forward_input, equal_on_forward;
	std_bool present, detect, failed;
	uint64 since, clocks[4];
	double origin;
	int64_t phase, destination;
	uint64 start, duration, transitions, emitted;
};

sint32 ev3_motor_connect(Ev3Motor *motor, const AthrillDeviceConnectArgs *args,
	const AthrillDeviceNode *node, uint32 index);
sint32 ev3_motor_reset(Ev3Motor *motor, uint64 now, double angle);
sint32 ev3_motor_command(Ev3Motor *motor, uint64 end, uint64 duration, std_bool boundary,
	Ev3Drive *command);
sint32 ev3_motor_schedule(Ev3Motor *motor, uint64 start, uint64 duration, double angle);
uint64 ev3_motor_next(const Ev3Motor *motor);
sint32 ev3_motor_emit(Ev3Motor *motor, uint64 now);
/* deadline: when the present step of duration clocks ends */
void ev3_motor_fields(Ev3Motor *motor, uint64 deadline, uint64 duration, const AthrillStateIo *io);

#endif
