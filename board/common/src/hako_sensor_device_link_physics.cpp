/*
 * The link (hako_sensor_device_link.h) to a physics (hako_physics.hpp): gives it the commands, takes it one step on,
 * and passes its true motion to the sensors (hako_sensor_host_runtime.hpp). It is the same for every physics and
 * every sensor implementation: nothing here names one.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_sensor_device_link.h"

#include "hako_lidar_host.hpp"
#include "hako_physics.hpp"
#include "hako_sensor_host_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace {

using namespace hako::sensor_device;
namespace host = hakoniwa::sensor_adapter::host;

constexpr double kPi = 3.14159265358979323846;

struct PhysicsLink {
	std::unique_ptr<IPhysics> physics;
	SensorHostRuntime sensors;
	LidarHost lidars;
	BodyId vehicle{0U};
	std::vector<MotorId> motors;
	std::uint64_t step_usec{0U};
	std::uint64_t step_count{0U};
	bool unread{false};		/* the last step's sample */
	std::uint64_t gps_time_usec{0U};
	std::vector<HakoMotorStatusSample> read_motors;
	HakoVehiclePoseSample read_pose{};
	bool has_pose{false};
	std::string failure;		/* why a step failed; then no more steps */
};

/* So far a process has one physics, with one vehicle. */
std::unique_ptr<PhysicsLink> physics_link;

bool refuse(const std::string& why)
{
	std::cerr << "ERROR: hako_sensor_device: " << why << std::endl;
	return false;
}

bool open(const HakoSensorLinkConfig& config, PhysicsLink& link)
{
	const PhysicsImplementation& implementation = hako_physics_implementation();
	std::string error;

	if (config.sensors_config_path == nullptr) {
		return refuse("HAKO_SENSOR_DEVICE_SENSORS is needed");
	}
	if (!link.sensors.loadConfiguration(config.sensors_config_path, true)) {
		return false;	/* it told why */
	}
	link.physics = implementation.create({config.aircraft_config_path, config.physics_step_usec * 1000U,
		!link.sensors.lidars().empty()}, error);
	if (!link.physics) {
		return refuse(error);
	}
	link.step_usec = link.physics->step_ns() / 1000U;
	if (link.step_usec == 0U || link.step_usec * 1000U != link.physics->step_ns()) {
		return refuse("a step of the physics must be whole microseconds");
	}
	if (!link.physics->find_body("vehicle", link.vehicle)) {
		return refuse("the physics has no body \"vehicle\"");
	}
	for (MotorId id = 0U; link.motors.size() < HAKO_ACTUATOR_CHANNELS; link.motors.push_back(id)) {
		if (!link.physics->find_motor("motor" + std::to_string(link.motors.size()), id)) {
			break;
		}
	}
	std::cout << "INFO: hako_sensor_device: the physics is " << implementation.name << ", a step is "
		<< link.step_usec << " us, " << link.motors.size() << " motors" << std::endl;
	return link.sensors.initialize(link.step_usec, link.physics->environment())
		&& (link.lidars.open(link.sensors, *link.physics, error) || refuse(error));
}

/* One step: the physics, then each sensor with the true motion that the step left. */
bool stepOnce(PhysicsLink& link)
{
	host::RigidBodyMotion motion{};
	host::ImuVibration vibration{};

	if (!link.physics->step(link.failure)) {
		return refuse("the physics did not step: " + link.failure);
	}
	link.physics->body_motion(link.vehicle, motion);
	(void)link.physics->vibration(link.vehicle, vibration);
	if (!link.sensors.step(link.step_count * link.step_usec * 1000U, motion, vibration)) {
		link.failure = "a sensor could not step";
		return false;
	}
	link.step_count++;
	if (!link.lidars.step(link.step_count * link.step_usec * 1000U, link.failure)) {
		return refuse(link.failure);
	}
	return true;
}

HakoVehiclePoseSample readPose(const PhysicsLink& link)
{
	host::RigidBodyMotion motion{};
	HakoVehiclePoseSample pose{};

	link.physics->body_motion(link.vehicle, motion);
	const auto& q = motion.orientation_world_to_body;
	const double w = q.w;
	const double x = -q.x;
	const double y = -q.y;
	const double z = -q.z;
	pose.x = motion.position_nwu.x;
	pose.y = motion.position_nwu.y;
	pose.z = motion.position_nwu.z;
	pose.roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
	pose.pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
	pose.yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
	return pose;
}

std::vector<HakoMotorStatusSample> readMotors(const PhysicsLink& link)
{
	std::vector<HakoMotorStatusSample> motors;

	for (const MotorId id : link.motors) {
		MotorState state{};
		HakoMotorStatusSample motor{};
		if (!link.physics->motor_state(id, state)) {
			break;
		}
		motor.rpm = static_cast<float>(state.speed_rad_s * (60.0 / (2.0 * kPi)));
		motor.current_a = static_cast<float>(state.current_a);
		motor.voltage_v = static_cast<float>(state.voltage_v);
		motor.duty = static_cast<float>(state.command);
		motor.has_current = state.has_current;
		motors.push_back(motor);
	}
	return motors;
}

/* The base sample, for chips without a sensor of their own: the first sensor of each type. */
void baseSample(PhysicsLink& link, std::uint64_t time_usec, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	bool have_imu = false;
	bool have_mag = false;
	bool have_baro = false;
	bool have_gps = false;
	HakoSensorSample value{};
	HakoGpsSample gps_value{};
	bool value_has_gps = false;

	*sensor = HakoSensorSample{};
	sensor->time_usec = time_usec;
	*has_gps = false;
	for (std::uint32_t i = 0U; link.sensors.read(i, &value, &gps_value, &value_has_gps); i++) {
		const char *type = link.sensors.type(i);
		if (!have_imu && std::strcmp(type, "imu") == 0) {
			std::copy(value.acc, value.acc + 3, sensor->acc);
			std::copy(value.gyro, value.gyro + 3, sensor->gyro);
			have_imu = true;
		}
		else if (!have_mag && std::strcmp(type, "mag") == 0) {
			std::copy(value.mag, value.mag + 3, sensor->mag);
			have_mag = true;
		}
		else if (!have_baro && std::strcmp(type, "baro") == 0) {
			sensor->abs_pressure = value.abs_pressure;
			sensor->pressure_alt = value.pressure_alt;
			sensor->temperature = value.temperature;
			have_baro = true;
		}
		else if (!have_gps && std::strcmp(type, "gps") == 0) {
			have_gps = true;
			if (value_has_gps && gps_value.time_usec != link.gps_time_usec) {
				*gps = gps_value;
				*has_gps = true;
				link.gps_time_usec = gps_value.time_usec;
			}
		}
	}
}

}  // namespace

extern "C" bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	*handle = &physics_link;
	if (config == nullptr || config->aircraft_config_path == nullptr) {
		return false;
	}
	if (physics_link) {
		return refuse("a process has one physics with one vehicle so far");
	}
	if (config->truth_log_path != nullptr) {
		return refuse("HAKO_SENSOR_DEVICE_TRUTH_LOG is not available with this library");
	}
	try {
		auto link = std::make_unique<PhysicsLink>();
		if (!open(*config, *link)) {
			return false;
		}
		physics_link = std::move(link);
		/* A physics ends before the libraries it uses do: they were loaded after this one. */
		static const bool ends_at_exit = std::atexit([] { hako_sensor_link_cleanup(nullptr); }) == 0;
		return ends_at_exit;
	}
	catch (const std::exception& error) {
		return refuse(error.what());
	}
}

extern "C" bool hako_sensor_link_poll_events(HakoSensorLink *)
{
	return physics_link != nullptr;
}

/* One step with the commands given last. */
extern "C" bool hako_sensor_link_advance(HakoSensorLink *, uint64_t last_time_usec)
{
	if (!physics_link || !physics_link->failure.empty()) {
		return false;	/* final: hako_sensor_link_state tells why */
	}
	if (physics_link->unread && physics_link->step_count * physics_link->step_usec > last_time_usec) {
		return true;
	}
	physics_link->unread = stepOnce(*physics_link);
	return physics_link->unread;
}

/* The sample at the last step's end */
extern "C" bool hako_sensor_link_read(HakoSensorLink *, uint64_t last_time_usec, HakoSensorSample *sensor,
	HakoGpsSample *gps, bool *has_gps)
{
	if (!physics_link || sensor == nullptr || gps == nullptr || has_gps == nullptr) {
		return false;
	}
	PhysicsLink& link = *physics_link;
	const std::uint64_t time_usec = link.step_count * link.step_usec;
	if (!link.unread || time_usec <= last_time_usec) {
		return false;
	}
	link.unread = false;
	link.sensors.prepare(time_usec);
	link.sensors.latch();
	baseSample(link, time_usec, sensor, gps, has_gps);
	link.read_motors = readMotors(link);
	link.read_pose = readPose(link);
	link.has_pose = true;
	return true;
}

extern "C" HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *, const char **reason)
{
	HakoSensorLinkState state = HAKO_SENSOR_LINK_RUNNING;
	const char *why = nullptr;

	if (!physics_link) {
		state = HAKO_SENSOR_LINK_STOPPED;
		why = "the physics is not open";
	}
	else if (!physics_link->failure.empty()) {
		state = HAKO_SENSOR_LINK_FAILED;
		why = physics_link->failure.c_str();
	}
	if (reason != nullptr) {
		*reason = why;
	}
	return state;
}

extern "C" bool hako_sensor_link_write_actuator(HakoSensorLink *, const HakoActuatorSample *actuator)
{
	if (!physics_link || actuator == nullptr) {
		return false;
	}
	for (std::size_t i = 0U; i < physics_link->motors.size(); i++) {
		physics_link->physics->command(physics_link->motors[i], actuator->controls[i]);
	}
	return true;
}

extern "C" uint64_t hako_sensor_link_async_sample_period_usec(HakoSensorLink *)
{
	return 0U;
}

extern "C" void hako_sensor_link_notify_time(HakoSensorLink *, uint64_t)
{
}

extern "C" bool hako_sensor_link_read_motor_status(HakoSensorLink *, uint32_t index, HakoMotorStatusSample *status)
{
	if (!physics_link || status == nullptr || index >= physics_link->read_motors.size()) {
		return false;
	}
	*status = physics_link->read_motors[index];
	return true;
}

extern "C" bool hako_sensor_link_read_pose(HakoSensorLink *, HakoVehiclePoseSample *pose)
{
	if (!physics_link || pose == nullptr || !physics_link->has_pose) {
		return false;
	}
	*pose = physics_link->read_pose;
	return true;
}

extern "C" bool hako_sensor_link_sensor_instance(HakoSensorLink *, const char *name, const char **type, uint32_t *index)
{
	return physics_link && physics_link->sensors.find(name, type, index);
}

extern "C" bool hako_sensor_link_read_instance(HakoSensorLink *, uint32_t index, HakoSensorSample *sensor,
	HakoGpsSample *gps, bool *has_gps)
{
	return physics_link && physics_link->sensors.read(index, sensor, gps, has_gps);
}

extern "C" bool hako_sensor_link_instance_sample_period(HakoSensorLink *, uint32_t index, uint32_t kind,
	uint64_t period_ns)
{
	return physics_link && physics_link->sensors.reportPeriod(index, kind, period_ns);
}

extern "C" void hako_sensor_link_cleanup(HakoSensorLink *)
{
	physics_link.reset();
}

extern "C" bool hako_sensor_link_has_range_scan(const char *name)
{
	return hako_lidar_has_scans(name);
}

extern "C" int hako_sensor_link_read_range_scan(const char *name, uint64_t sequence, HakoRangeScan *scan, float *ranges,
	uint32_t capacity)
{
	return hako_lidar_read_scan(name, sequence, scan, ranges, capacity);
}
