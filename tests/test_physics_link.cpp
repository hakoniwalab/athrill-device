/*
 * The link to a physics (hako_sensor_device_link_physics.cpp), with a made-up physics and an IMU that repeats the
 * truth: ADV-PHYSICS-001 to 003.
 */
#include "hako_physics.hpp"
#include "hako_sensor_device_link.h"

#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace sa = hakoniwa::sensor_adapter;
using namespace hako::sensor_device;

constexpr double VIBRATION = 0.25;

/* What the test asks of the physics, and what the link did with it */
struct {
	std::uint64_t step_ns{1000000U};
	bool has_vehicle{true};
	unsigned fail_at{0U};
	unsigned steps{0U};
} made_up;

class MadeUpPhysics final : public IPhysics {
public:
	std::uint64_t step_ns() const override { return made_up.step_ns; }
	const sa::host::World& environment() const override { return environment_; }
	bool find_body(const std::string& name, BodyId& id) const override
	{
		id = 0U;
		return made_up.has_vehicle && name == "vehicle";
	}
	bool find_motor(const std::string& name, MotorId& id) const override
	{
		id = 0U;
		return name == "motor0";
	}
	void command(MotorId, double value) override { command_ = value; }
	bool step(std::string& error) override
	{
		made_up.steps++;
		if (made_up.steps == made_up.fail_at) {
			error = "it fell over";
			return false;
		}
		acceleration_ = command_ + made_up.steps;
		return true;
	}
	void body_motion(BodyId, sa::host::RigidBodyMotion& motion) const override
	{
		motion.position_nwu = {acceleration_, 0.0, 0.0};
		motion.linear_acceleration_nwu = {acceleration_, 0.0, 0.0};
	}
	bool vibration(BodyId, sa::host::ImuVibration& vibration) const override
	{
		vibration.acceleration_body = {VIBRATION, 0.0, 0.0};
		return true;
	}
	bool motor_state(MotorId, MotorState&) const override { return false; }

private:
	sa::host::World environment_{};
	double command_{0.0};
	double acceleration_{0.0};
};

std::unique_ptr<IPhysics> createPhysics(const std::string& path, std::uint64_t, std::string& error)
{
	if (path == "missing") {
		error = "missing: there is no such world";
		return nullptr;
	}
	return std::make_unique<MadeUpPhysics>();
}

class EchoImu final : public sa::IImuSensorAdapter {
public:
	bool step(const sa::ImuTruth& truth, sa::ImuSample& output, std::string&) override
	{
		output.accel.updated = true;
		output.accel.value = truth.specific_force;
		output.gyro.updated = true;
		output.gyro.value = truth.angular_velocity;
		return true;
	}
	bool reset(std::string&) override { return true; }
	sa::ImuAdapterCapabilities capabilities() const override { return {}; }
	const std::vector<sa::LogColumn>& log_columns() const override { return columns_; }
	void log_values(std::vector<double>& values) const override { values.clear(); }
	bool calibration(sa::ImuCalibration&) const override { return false; }

private:
	std::vector<sa::LogColumn> columns_;
};

int failures;

void check(bool ok, const std::string& what)
{
	if (!ok) {
		std::fprintf(stderr, "FAIL: %s\n", what.c_str());
		failures++;
	}
}

/* Starts the link; what it wrote to std::cerr is in errors. */
bool start(const char *physics, const char *sensors, HakoSensorLink **link, std::string& errors)
{
	HakoSensorLinkConfig config{};
	std::ostringstream captured;
	std::streambuf *previous = std::cerr.rdbuf(captured.rdbuf());
	config.aircraft_config_path = physics;
	config.sensors_config_path = sensors;
	const bool started = hako_sensor_link_initialize(&config, link);
	std::cerr.rdbuf(previous);
	errors = captured.str();
	return started;
}

const char *writeSensors()
{
	static const char *file = "physics-link-sensors.json";
	std::ofstream("physics-link-imu.json") << "{}\n";
	std::ofstream(file) << "{\"sensors\": [{\"name\": \"imu0\", \"type\": \"imu\", \"implementation\": \"echo\","
		" \"config\": \"physics-link-imu.json\"}]}\n";
	return file;
}

void checkOrder()
{
	HakoSensorLink *link = nullptr;
	std::string errors;
	std::uint64_t last_usec = 0U;
	check(start("world", writeSensors(), &link, errors), "it starts: " + errors);
	for (unsigned step = 1U; step <= 3U; step++) {
		HakoActuatorSample actuator{};
		HakoSensorSample sensor{};
		HakoGpsSample gps{};
		HakoVehiclePoseSample pose{};
		bool has_gps = false;
		const double command = 0.125 * step;
		actuator.controls[0] = static_cast<float>(command);
		check(hako_sensor_link_write_actuator(link, &actuator), "the command is taken");
		check(hako_sensor_link_advance(link, last_usec) && hako_sensor_link_advance(link, last_usec), "it advances");
		check(made_up.steps == step, "one step for a sample, not " + std::to_string(made_up.steps));
		check(hako_sensor_link_read(link, last_usec, &sensor, &gps, &has_gps) && !has_gps, "there is a sample");
		check(sensor.time_usec == step * 1000U, "the time is " + std::to_string(sensor.time_usec));
		check(std::fabs(sensor.acc[0] - (command + step + VIBRATION)) < 1.0e-6,
			"the acceleration is " + std::to_string(sensor.acc[0]));
		check(hako_sensor_link_read_pose(link, &pose) && pose.x == command + step, "the pose has no vibration");
		check(!hako_sensor_link_read(link, last_usec, &sensor, &gps, &has_gps), "a sample is read once");
		last_usec = step * 1000U;
	}
	hako_sensor_link_cleanup(link);
}

void checkFailure()
{
	HakoSensorLink *link = nullptr;
	std::string errors;
	HakoSensorSample sensor{};
	HakoGpsSample gps{};
	HakoMotorStatusSample motor{};
	bool has_gps = false;
	const char *reason = nullptr;
	made_up.fail_at = 3U;
	check(start("world", writeSensors(), &link, errors), "it starts: " + errors);
	for (std::uint64_t usec = 0U; usec < 2000U; usec += 1000U) {
		check(hako_sensor_link_advance(link, usec), "it advances");
		check(hako_sensor_link_read(link, usec, &sensor, &gps, &has_gps), "there is a sample");
	}
	check(!hako_sensor_link_read_motor_status(link, 0U, &motor), "there is no motor state");
	check(hako_sensor_link_state(link, &reason) == HAKO_SENSOR_LINK_RUNNING, "it runs");
	for (int i = 0; i < 3; i++) {
		check(!hako_sensor_link_advance(link, 2000U), "it does not advance");
		check(!hako_sensor_link_read(link, 2000U, &sensor, &gps, &has_gps), "there is no sample");
	}
	check(made_up.steps == 3U, "no step after the failure");
	check(hako_sensor_link_state(link, &reason) == HAKO_SENSOR_LINK_FAILED && std::string(reason) == "it fell over",
		"the reason is the physics' own");
	hako_sensor_link_cleanup(link);
}

void checkRefused()
{
	const struct {
		const char *physics;
		const char *sensors;
		std::uint64_t step_ns;
		bool has_vehicle;
		const char *expected;
	} cases[] = {
		{"world", nullptr, 1000000U, true, "HAKO_SENSOR_DEVICE_SENSORS is needed"},
		{"missing", writeSensors(), 1000000U, true, "missing: there is no such world"},
		{"world", writeSensors(), 1000000U, false, "no body \"vehicle\""},
		{"world", writeSensors(), 1500U, true, "whole microseconds"},
	};
	for (const auto& c : cases) {
		HakoSensorLink *link = nullptr;
		std::string errors;
		made_up.step_ns = c.step_ns;
		made_up.has_vehicle = c.has_vehicle;
		check(!start(c.physics, c.sensors, &link, errors), std::string(c.expected) + ": it must not start");
		check(errors.find(c.expected) != std::string::npos, std::string(c.expected) + " is not in: " + errors);
	}
}

}  // namespace

const PhysicsImplementation& hako::sensor_device::hako_physics_implementation()
{
	static const PhysicsImplementation implementation{"made up", &createPhysics};
	return implementation;
}

HAKO_SENSOR_ADAPTER_DEFINE_IMPLEMENTATION(echo)
{
	static const sa::SensorAdapterImplementation implementation = [] {
		sa::SensorAdapterImplementation value;
		value.name = "echo";
		value.create_imu = [](const sa::ImuAdapterSetup&, std::string&) -> std::unique_ptr<sa::IImuSensorAdapter> {
			return std::make_unique<EchoImu>();
		};
		return value;
	}();
	return &implementation;
}

int main(int argc, char **argv)
{
	switch (argc == 2 ? std::atoi(argv[1]) : 0) {
	case 1: checkOrder(); break;
	case 2: checkFailure(); break;
	case 3: checkRefused(); break;
	default: std::fprintf(stderr, "usage: %s <1|2|3>\n", argv[0]); return 2;
	}
	return failures == 0 ? 0 : 1;
}
