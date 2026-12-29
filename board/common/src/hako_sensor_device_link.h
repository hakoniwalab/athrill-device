/*
 * Hakoniwa link of the sensor device: the device is a Hakoniwa polling asset
 * that reads hil_sensor / hil_gps and writes hil_actuator (PDU), moving on
 * when data arrives (README.md).
 */
#ifndef HAKO_SENSOR_DEVICE_LINK_H
#define HAKO_SENSOR_DEVICE_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "hako_sensor_device.h"
#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
#include "athrill_state.h"
#endif

typedef void HakoSensorLink;

typedef struct {
	const char *asset_name;
	const char *robot_name;
	const char *aircraft_config_path;
	uint32_t sensor_channel;
	uint32_t gps_channel;
	uint32_t actuator_channel;
	bool aircraft_worker;
	uint32_t aircraft_index;
	bool independent_machine;
	bool (*stop_requested)(void *context);
	void *stop_context;
	/* in process with the worker: how long [us] each side of the handoff spins before it sleeps
	 * (HAKO_AIRCRAFT_WORKER_SPIN_USEC, 0: never); faster, but a host core stays busy */
	uint32_t worker_spin_usec;
	/* in process: the physics step [us] set over the airframe's own (0: the airframe's),
	 * HAKO_AIRCRAFT_PHYSICS_STEP_USEC; it also replaces the MuJoCo model's timestep */
	uint64_t physics_step_usec;
	/* in process: the wind over time (HAKO_AIRCRAFT_WIND, docs/in-process-aircraft.md), or NULL */
	const char *wind;
	/* in process: athrill3's conductor takes the physics on (--physics), one thread at a time */
	bool conductor_steps;
	/* in process with the sensor host (HAKO_SENSOR_DEVICE_SENSOR_HOST): a file the
	 * truth check is written to (HAKO_SENSOR_DEVICE_TRUTH_LOG), or NULL */
	const char *truth_log_path;
	/* in process with the sensor host: the sensor instances' configuration (a JSON file,
	 * HAKO_SENSOR_DEVICE_SENSORS), or NULL */
	const char *sensors_config_path;
	/* Robot Runtime (board/robot-runtime): the body whose pose hako_sensor_link_read_pose gives, and
	 * a library with sensor implementations and its function that registers them; or NULL */
	const char *pose_body;
	const char *sensor_library_path;
	const char *sensor_library_function;
	/* Optional host values, parsed when the Runtime opens. */
	const char *runtime_commands;
	const char *runtime_send;
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	const char *(*host_value)(void *context, const char *key);
	void *host_context;
#endif
	bool restoring;
} HakoSensorLinkConfig;

/* One motor's state at the last sample read (hako_sensor_link_read_motor_status). */
typedef struct {
	float rpm;		/* mechanical rev/min */
	float current_a;	/* 0 with has_current false: no current model */
	float voltage_v;	/* the supply the motor ran with */
	float duty;		/* the command it ran with, 0..1 */
	bool has_current;
} HakoMotorStatusSample;

/* The vehicle's pose at the last sample read, in Hakoniwa's world frame
 * (ROS: x north, y west, z up; roll, pitch, yaw in rad), as the aircraft
 * service writes its pos PDU. */
typedef struct {
	double x, y, z;
	double roll, pitch, yaw;
} HakoVehiclePoseSample;

#ifdef __cplusplus
extern "C" {
#endif

/* Registers the asset; false on failure. */
bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle);
#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
/* The state of the link's vehicle and of the hand-over to it. All machines wait. */
void hako_sensor_link_state_parts(HakoSensorLink *handle, const AthrillStateParts *parts);
#endif
#ifdef HAKO_SENSOR_DEVICE_DRONE
bool hako_sensor_link_parse_index(const char *text, uint32_t *index);
#endif

/* Handles START/STOP/RESET; returns true while the simulation runs. */
bool hako_sensor_link_poll_events(HakoSensorLink *handle);

/*
 * Takes the physics on, with the last actuator, until it has a sample newer than
 * last_time_usec that was not read yet, and returns true. Nothing happens when there
 * is one already. False: hako_sensor_link_state tells whether one can still come.
 * This is the only function that takes the physics on. Over Hakoniwa another asset
 * does that: then it only returns true, and hako_sensor_link_read may give no sample.
 */
bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec);

/*
 * Reads the sample that hako_sensor_link_advance left, hil_sensor (and hil_gps); true
 * when it is newer than last_time_usec. has_gps tells whether hil_gps changed as well.
 */
bool hako_sensor_link_read(HakoSensorLink *handle, uint64_t last_time_usec, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps);

/* Whether a sample can still come when hako_sensor_link_read gave none (#165). */
typedef enum {
	HAKO_SENSOR_LINK_RUNNING = 0,	/* not yet: a later read may give one */
	HAKO_SENSOR_LINK_STOPPED,	/* the link is shut down: none will come */
	HAKO_SENSOR_LINK_FAILED		/* a physics step failed: none will come */
} HakoSensorLinkState;

/*
 * The link's state, for a reader that got no sample. With STOPPED or FAILED and
 * reason not NULL, *reason names the cause (a string the link owns, valid until
 * hako_sensor_link_cleanup). A failure is final: later reads give no sample.
 */
HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason);

/* The command from now on: the next hako_sensor_link_advance uses it. */
bool hako_sensor_link_write_actuator(HakoSensorLink *handle, const HakoActuatorSample *actuator);

#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
/* Run the extension while the aircraft waits for its next actuator. Zero means no deadline. */
bool hako_sensor_link_before_actuator(HakoSensorLink *handle, uint64_t time_usec, uint64_t *next_usec);
#endif

/* Nonzero when an in-process worker can run until this next sample period. */
uint64_t hako_sensor_link_async_sample_period_usec(HakoSensorLink *handle);

void hako_sensor_link_notify_time(HakoSensorLink *handle, uint64_t time_usec);
/*
 * The state of motor index (the actuator channel) as the aircraft left it
 * at the last sample hako_sensor_link_read returned; false when this link
 * has no motor state (only the in-process link with motor status has).
 */
bool hako_sensor_link_read_motor_status(HakoSensorLink *handle, uint32_t index, HakoMotorStatusSample *status);
/* The vehicle's pose with the last sample read; false when this link has none. */
bool hako_sensor_link_read_pose(HakoSensorLink *handle, HakoVehiclePoseSample *pose);

/*
 * The sensor instance name in the sensor host's configuration: true with its type
 * ("imu", "mag", "baro" or "gps"); false when the link has no such instance (or no
 * sensor host).
 */
/* The sensor host's instance of this name (HAKO_SENSOR_DEVICE_SENSORS): its type and
 * index; false when there is none. */
bool hako_sensor_link_sensor_instance(HakoSensorLink *handle, const char *name, const char **type, uint32_t *index);

/* The value of sensor instance index with the sample hako_sensor_link_read gave last, in
 * the units of that sample (body FRD axes are the instance's sensor axes in FRD): an IMU
 * fills acc and gyro (and temperature), a magnetometer mag, a barometer abs_pressure,
 * pressure_alt and temperature, a GPS receiver *gps with *has_gps true. False when the
 * index is out of range. */
bool hako_sensor_link_read_instance(HakoSensorLink *handle, uint32_t index, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps);

/* The kinds of chip samples: the values of ATHRILL_DEVICE_SAMPLE_* (athrill_device_if.h). */
#define HAKO_SENSOR_SAMPLE_ACCEL 0U
#define HAKO_SENSOR_SAMPLE_GYRO  1U

/* A chip of sensor instance index now produces samples of kind (HAKO_SENSOR_SAMPLE_*)
 * every period_ns (its output data rate as the firmware programmed it). The sensor host
 * checks it against the instance's adapter before the next physics step and reports the
 * result (docs/sensor-host.md, Chip rates). False when there is no such instance. */
bool hako_sensor_link_instance_sample_period(HakoSensorLink *handle, uint32_t index, uint32_t kind, uint64_t period_ns);

/* One scan of a LiDAR in the world: AthrillDeviceRangeScan (athrill_device_if.h). */
typedef struct {
	uint64_t sequence;
	uint64_t sample_time_ns;
	uint32_t horizontal_count;
	uint32_t vertical_count;
	float angle_min;
	float angle_increment;
	float vertical_angle_min;
	float vertical_angle_increment;
	float range_min;
	float range_max;
} HakoRangeScan;

/*
 * The world's LiDAR of this name. Every machine of the process may read it, not only
 * the one with the vehicle, so there is no handle, and any thread may call these.
 * read_range_scan gives 1, 0 or -1 as AthrillDeviceRangeScanOps says.
 */
bool hako_sensor_link_has_range_scan(const char *name);
int hako_sensor_link_read_range_scan(const char *name, uint64_t sequence, HakoRangeScan *scan, float *ranges, uint32_t capacity);

/*
 * A robot without a flight controller has actuators and distance sensors with names of
 * their own, in physical units. Only the Robot Runtime's link has these functions.
 */
/* The length of a step of the physics. */
uint32_t hako_sensor_link_step_usec(HakoSensorLink *handle);
/* The velocity actuator of this name; false when there is none. */
bool hako_sensor_link_find_wheel(HakoSensorLink *handle, const char *name, uint32_t *index);
/* Its speed in rad/s from now on, as hako_sensor_link_write_actuator. */
bool hako_sensor_link_write_wheel(HakoSensorLink *handle, uint32_t index, double speed);
/* The angle in rad that it has turned, with the last step. */
bool hako_sensor_link_read_wheel(HakoSensorLink *handle, uint32_t index, double *angle);
/* The distance sensor of this name; false when there is none. */
bool hako_sensor_link_find_range(HakoSensorLink *handle, const char *name, uint32_t *index);
/* Its last distance in m; infinity for nothing, also before its first sample. */
bool hako_sensor_link_read_range(HakoSensorLink *handle, uint32_t index, double *distance);

void hako_sensor_link_cleanup(HakoSensorLink *handle);

/* Stop participating in exchanges, retaining the last command in the world. */
#ifdef HAKO_SENSOR_DEVICE_DRONE
void hako_sensor_link_finish(HakoSensorLink *handle);
#endif

#ifdef __cplusplus
}
#endif

#endif
