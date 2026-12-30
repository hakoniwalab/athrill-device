/*
 * The link to a physics (hako_sensor_device_link_physics.cpp), with a made-up physics and an IMU that repeats the
 * truth, or the reference LiDAR of hakoniwa-sensor-adapter: ADV-PHYSICS-001 to 004.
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

/* The start of the names of this test's files: CTest runs the tests at the same time */
std::string scratch, sensors_file;

namespace sa = hakoniwa::sensor_adapter;
using namespace hako::sensor_device;

constexpr double VIBRATION = 0.25;

/* What the test asks of the physics, and what the link did with it */
struct {
	std::uint64_t step_ns{1000000U};
	bool has_vehicle{true};
	unsigned fail_at{0U};
	unsigned steps{0U};
	bool casts_rays{true};
} made_up;

constexpr double WALL = 10.0;

class MadeUpPhysics final : public IPhysics {
public:
	std::uint64_t step_ns() const override { return made_up.step_ns; }
	const sa::host::World& environment() const override { return environment_; }
	bool find_body(const std::string& name, BodyId& id) override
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
	std::unique_ptr<sa::IRayCaster> create_ray_caster(BodyId body, const sa::host::MountPose& mount,
		const sa::RayCasterProvider *provider, std::string& error) override
	{
		/* every ray ends at a wall at x = WALL */
		struct Caster final : sa::IRayCaster {
			const double& x;
			double mounted;
			Caster(const double& vehicle_x, double at) : x(vehicle_x), mounted(at) {}
			bool cast(const sa::Ray *, std::size_t count, double, sa::RayHit *hits, std::string&) override
			{
				for (std::size_t i = 0U; i < count; i++) {
					hits[i].hit = true;
					hits[i].distance = WALL - x - mounted;
				}
				return true;
			}
		};
		if (!made_up.casts_rays) {
			return IPhysics::create_ray_caster(body, mount, provider, error);
		}
		return std::make_unique<Caster>(acceleration_, mount.position_body_m.x);
	}

private:
	sa::host::World environment_{};
	double command_{0.0};
	double acceleration_{0.0};
};

std::unique_ptr<IPhysics> createPhysics(const PhysicsSetup& setup, std::string& error)
{
	if (setup.config_path == "missing") {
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
	const std::string imu = scratch + "imu.json";
	std::ofstream(imu) << "{}\n";
	std::ofstream(sensors_file) << "{\"sensors\": [{\"name\": \"imu0\", \"type\": \"imu\", \"implementation\": \"echo\","
		" \"config\": \"" << imu << "\"}]}\n";
	return sensors_file.c_str();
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

const char *writeLidar(const char *body)
{
	const std::string lidar = scratch + "lidar.json";
	std::ofstream(lidar) << "{\"type\": \"lidar\", \"update_rate\": 500, \"scan_mode\": \"instant\","
		" \"scan\": {\"horizontal\": {\"samples\": 3, \"min_angle\": -0.5, \"max_angle\": 0.5}},"
		" \"range\": {\"min\": 0.1, \"max\": 30}}\n";
	std::ofstream(sensors_file) << "{\"sensors\": [{\"name\": \"front\", \"type\": \"lidar\", \"implementation\": \"reference\","
		" \"config\": \"" << lidar << "\", \"body\": \"" << body << "\", \"mount\": {\"positionM\": [0.5, 0, 0]}}]}\n";
	return sensors_file.c_str();
}

void checkLidar()
{
	HakoSensorLink *link = nullptr;
	std::string errors;
	HakoRangeScan scan{};
	float ranges[3] = {};
	const auto read = [&](std::uint64_t sequence, std::uint32_t capacity = 3U) {
		return hako_sensor_link_read_range_scan("front", sequence, &scan, ranges, capacity);
	};
	check(!hako_sensor_link_has_range_scan("front"), "there is no LiDAR before the start");
	check(start("world", writeLidar("vehicle"), &link, errors), "it starts: " + errors);
	check(hako_sensor_link_has_range_scan("front") && !hako_sensor_link_has_range_scan("rear"), "it has its name");
	check(read(0U) == 0, "no scan before the first step");
	for (std::uint64_t step = 1U; step <= 40U; step++) {
		HakoSensorSample sensor{};
		HakoGpsSample gps{};
		bool has_gps = false;
		check(hako_sensor_link_advance(link, (step - 1U) * 1000U), "it advances");
		check(hako_sensor_link_read(link, (step - 1U) * 1000U, &sensor, &gps, &has_gps), "there is a sample");
		check(made_up.steps == step, "a scan makes no step");
		const std::uint64_t scans = step / 2U;		/* a scan every second step */
		check(read(scans) == 0, "no scan before its time");
		if (step % 2U == 0U) {
			const float distance = static_cast<float>(WALL - 0.5 - static_cast<double>(step));
			check(read(scans - 1U) == 1 && scan.sequence == scans - 1U, "there is scan " + std::to_string(scans - 1U));
			check(scan.sample_time_ns == step * 1000000U, "it has the time of the step's end");
			check(scan.horizontal_count == 3U && scan.vertical_count == 1U, "it has the size of the configuration");
			/* the wall is behind the sensor's shortest range from step 10 on */
			check(ranges[2] == (distance > 0.1F ? distance : -INFINITY), "the distance is " + std::to_string(ranges[2]));
		}
	}
	check(read(3U) == -1 && read(4U) == 1, "the last 16 scans are kept");
	check(read(19U, 2U) == -1, "no scan without room for it");
	hako_sensor_link_cleanup(link);
	check(!hako_sensor_link_has_range_scan("front") && read(19U) == -1, "no LiDAR after the end");

	check(!start("world", writeLidar("tail"), &link, errors)
		&& errors.find("sensor front: the physics has no body \"tail\"") != std::string::npos, "no such body: " + errors);
	made_up.casts_rays = false;
	check(!start("world", writeLidar("vehicle"), &link, errors)
		&& errors.find("sensor front: this physics casts no rays") != std::string::npos, "no rays: " + errors);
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
	if (argc == 2) {
		scratch = std::string("physics-link-") + argv[1] + "-";
		sensors_file = scratch + "sensors.json";
	}
	switch (argc == 2 ? std::atoi(argv[1]) : 0) {
	case 1: checkOrder(); break;
	case 2: checkFailure(); break;
	case 3: checkRefused(); break;
	case 4: checkLidar(); break;
	default: std::fprintf(stderr, "usage: %s <1|2|3|4>\n", argv[0]); return 2;
	}
	return failures == 0 ? 0 : 1;
}
