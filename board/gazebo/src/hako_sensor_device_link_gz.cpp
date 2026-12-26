/*
 * Gazebo link of the sensor device: a gz-sim server inside the Athrill process is the
 * vehicle's physics (docs/gazebo-link.md). One physics step per sample: the device's
 * actuator values set the x500's rotor speeds through the model's Actuators component
 * (no gz-transport), Server::RunOnce(false) advances one step, and the base link's true
 * motion, read from the ECM right after the step, feeds the sensor host.
 * SPDX-License-Identifier: MIT
 */
#include "hako_sensor_device_link.h"
#include "hako_sensor_host_runtime.hpp"

#include <gz/msgs/actuators.pb.h>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/RaycastData.hh>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <signal.h>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace host = hakoniwa::sensor_adapter::host;

/* Keeps the host's SIGINT and SIGTERM actions and puts them back at the end of the scope. */
class SavedSignals {
public:
	SavedSignals()
	{
		(void)sigaction(SIGINT, nullptr, &interrupt_);
		(void)sigaction(SIGTERM, nullptr, &terminate_);
	}
	~SavedSignals()
	{
		(void)sigaction(SIGINT, &interrupt_, nullptr);
		(void)sigaction(SIGTERM, &terminate_, nullptr);
	}
	SavedSignals(const SavedSignals&) = delete;
	SavedSignals& operator=(const SavedSignals&) = delete;

private:
	struct sigaction interrupt_{};
	struct sigaction terminate_{};
};

constexpr uint32_t LIDAR_MAX_SAMPLES = 4096U;	/* in a turn */
constexpr uint32_t LIDAR_MAX_CHANNELS = 128U;
constexpr uint32_t LIDAR_MAX_RAYS = 65536U;	/* samples times channels */

/* A LiDAR on one of the vehicle's links. With one channel it is a 2D one: its rays are in the plane z = position z. */
struct LidarConfig {
	bool enabled{false};
	std::string name{"lidar"};		/* of the hakoniwa,sensor-instance node that reads it */
	std::string link_name;			/* default: the vehicle's linkName */
	std::array<double, 3> position{};	/* of the sensor in the link's frame [m] */
	uint32_t samples{1081U};
	double min_angle_rad{0.0};
	double max_angle_rad{0.0};
	uint32_t channels{1U};
	double min_elevation_rad{0.0};
	double max_elevation_rad{0.0};
	double min_range_m{0.1};
	double max_range_m{30.0};
	double noise_m{0.0};			/* standard deviation of a measured distance */
	uint64_t period_usec{100000U};
};

/* A box that stands in the world, for the vehicle and the LiDAR to meet. */
struct Obstacle {
	std::array<double, 3> center{};
	std::array<double, 3> size{};
	double yaw_rad{0.0};
};

/* The link's configuration file (HAKO_AIRCRAFT_CONFIG_PATH). */
struct GzLinkConfig {
	std::string resource_path;		/* GZ_SIM_RESOURCE_PATH for the model */
	std::string model_uri{"model://x500"};
	std::string model_name{"x500"};
	std::string link_name{"base_link"};
	double spawn_z{0.0};
	double gravity{9.80665};		/* the sensor host's g0, so a vehicle at rest reads 1 g */
	unsigned int seed{1U};
	std::string log_record_path;		/* non-empty: gz-sim records the world state there (LogRecord) */
	double log_record_period_s{0.02};	/* the state at most this often [s] of simulation time */
	std::string state_log_path;		/* non-empty: a text line of the vehicle's state, for tail -f ("-": stdout) */
	double state_log_period_s{0.1};		/* every this much simulation time [s] */
	uint32_t motor_count{4U};
	double motor_min_rad_s{150.0};		/* PX4 gz_x500: SIM_GZ_EC_MIN */
	double motor_max_rad_s{1000.0};		/* PX4 gz_x500: SIM_GZ_EC_MAX */
	host::World world{};
	LidarConfig lidar{};
	std::vector<Obstacle> obstacles;
};

/* The LiDAR's last scans, read by other machines' devices on their own threads. */
class ScanHistory {
public:
	/* An empty name: no LiDAR */
	void open(const std::string& name)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		name_ = name;
		next_ = 0U;
	}
	bool has(const char *name)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		return isOpen(name);
	}
	void add(HakoRangeScan& scan, const std::vector<float>& ranges)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		scan.sequence = next_;
		scans_[next_ % scans_.size()] = {scan, ranges};
		next_++;
	}
	int read(const char *name, uint64_t sequence, HakoRangeScan *scan, float *ranges, uint32_t capacity)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		if (!isOpen(name) || scan == nullptr || ranges == nullptr || sequence + scans_.size() < next_) {
			return -1;
		}
		if (sequence >= next_) {
			return 0;
		}
		const Entry& entry = scans_[sequence % scans_.size()];
		if (entry.ranges.size() > capacity) {
			return -1;
		}
		*scan = entry.scan;
		std::copy(entry.ranges.begin(), entry.ranges.end(), ranges);
		return 1;
	}

private:
	bool isOpen(const char *name) const { return name != nullptr && !name_.empty() && name_ == name; }

	struct Entry {
		HakoRangeScan scan{};
		std::vector<float> ranges;
	};

	std::mutex mutex_;
	std::array<Entry, 16> scans_{};
	uint64_t next_{0U};
	std::string name_;
};

ScanHistory scan_history;

/* The vehicle's state after the last step, as the system copied it. */
struct Truth {
	host::RigidBodyMotion motion{};
	HakoVehiclePoseSample pose{};
	bool valid{false};
};

/* Gives the rotor speeds before the step and copies the base link's motion after it.
 * The world frame is read as NWU (x north, y west, z up) and the body as FLU. */
class BridgeSystem final : public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate,
	public gz::sim::ISystemPostUpdate {
public:
	BridgeSystem(const GzLinkConfig& config) : config_(config), speeds_(config.motor_count, 0.0),
		lidar_random_(config.seed) {}

	void Configure(const gz::sim::Entity&, const std::shared_ptr<const sdf::Element>&,
		gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
	{
		model_ = ecm.EntityByComponents(gz::sim::components::Model(),
			gz::sim::components::Name(config_.model_name));
		if (model_ == gz::sim::kNullEntity) {
			error_ = "model " + config_.model_name + " not found";
			return;
		}
		link_ = gz::sim::Model(model_).LinkByName(ecm, config_.link_name);
		if (link_ == gz::sim::kNullEntity) {
			error_ = "link " + config_.link_name + " not found";
			return;
		}
		const gz::sim::Link link(link_);
		link.EnableVelocityChecks(ecm);
		link.EnableAccelerationChecks(ecm);
		if (config_.lidar.enabled) {
			configureLidar(ecm);
		}
	}

	void PreUpdate(const gz::sim::UpdateInfo&, gz::sim::EntityComponentManager& ecm) override
	{
		if (!error_.empty()) {
			return;
		}
		gz::msgs::Actuators command;
		for (const double speed : speeds_) {
			command.add_velocity(speed);
		}
		if (ecm.Component<gz::sim::components::Actuators>(model_) == nullptr) {
			ecm.CreateComponent(model_, gz::sim::components::Actuators(command));
		}
		else {
			ecm.SetComponentData<gz::sim::components::Actuators>(model_, command);
		}
		if (config_.lidar.enabled) {
			setRays(ecm);
		}
	}

	void PostUpdate(const gz::sim::UpdateInfo&, const gz::sim::EntityComponentManager& ecm) override
	{
		if (!error_.empty()) {
			return;
		}
		const gz::sim::Link link(link_);
		const auto pose = link.WorldPose(ecm);
		const auto velocity = link.WorldLinearVelocity(ecm);
		const auto rate = link.WorldAngularVelocity(ecm);
		const auto acceleration = link.WorldLinearAcceleration(ecm);
		const auto alpha = link.WorldAngularAcceleration(ecm);
		if (!pose || !velocity || !rate || !acceleration || !alpha) {
			error_ = "base link state unavailable";
			return;
		}
		const auto& q = pose->Rot();	/* body to world */
		const auto rate_body = q.RotateVectorReverse(*rate);
		const auto alpha_body = q.RotateVectorReverse(*alpha);
		auto& m = truth_.motion;
		m.position_nwu = {pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z()};
		m.velocity_nwu = {velocity->X(), velocity->Y(), velocity->Z()};
		m.linear_acceleration_nwu = {acceleration->X(), acceleration->Y(), acceleration->Z()};
		m.angular_velocity_body = {rate_body.X(), rate_body.Y(), rate_body.Z()};
		m.angular_acceleration_body = {alpha_body.X(), alpha_body.Y(), alpha_body.Z()};
		/* the coordinate rotation from world axes into body axes: the inverse of body to world */
		m.orientation_world_to_body = {q.W(), -q.X(), -q.Y(), -q.Z()};
		const auto euler = q.Euler();
		truth_.pose = {pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z(), euler.X(), euler.Y(), euler.Z()};
		truth_.valid = true;
		if (scanning_) {
			readRays(ecm);
		}
	}

	/* The step that ends at time_usec casts the LiDAR's rays when a scan is due. */
	void setStepEnd(uint64_t time_usec)
	{
		step_end_usec_ = time_usec;
		scanning_ = config_.lidar.enabled && time_usec % config_.lidar.period_usec == 0U;
	}

	void setSpeeds(const std::vector<double>& speeds) { speeds_ = speeds; }
	const Truth& truth() const { return truth_; }
	const std::string& error() const { return error_; }

private:
	void configureLidar(gz::sim::EntityComponentManager& ecm)
	{
		const LidarConfig& lidar = config_.lidar;
		const double step = (lidar.max_angle_rad - lidar.min_angle_rad) / (lidar.samples - 1U);
		const double rise = lidar.channels == 1U ? 0.0
			: (lidar.max_elevation_rad - lidar.min_elevation_rad) / (lidar.channels - 1U);
		lidar_link_ = gz::sim::Model(model_).LinkByName(ecm, lidar.link_name);
		if (lidar_link_ == gz::sim::kNullEntity) {
			error_ = "the LiDAR's link " + lidar.link_name + " not found";
			return;
		}
		/* a ray starts at the shortest range, so it does not hit the sensor's own housing */
		const gz::math::Vector3d position(lidar.position[0], lidar.position[1], lidar.position[2]);
		for (uint32_t i = 0U; i < lidar.samples * lidar.channels; i++) {
			const double angle = lidar.min_angle_rad + step * (i % lidar.samples);
			const double elevation = lidar.min_elevation_rad + rise * (i / lidar.samples);
			const gz::math::Vector3d direction(std::cos(elevation) * std::cos(angle),
				std::cos(elevation) * std::sin(angle), std::sin(elevation));
			rays_.rays.push_back({position + direction * lidar.min_range_m, position + direction * lidar.max_range_m});
		}
		ecm.CreateComponent(lidar_link_, gz::sim::components::RaycastData());
		ranges_.resize(rays_.rays.size());
		scan_.horizontal_count = lidar.samples;
		scan_.vertical_count = lidar.channels;
		scan_.angle_min = static_cast<float>(lidar.min_angle_rad);
		scan_.angle_increment = static_cast<float>(step);
		scan_.vertical_angle_min = static_cast<float>(lidar.min_elevation_rad);
		scan_.vertical_angle_increment = static_cast<float>(rise);
		scan_.range_min = static_cast<float>(lidar.min_range_m);
		scan_.range_max = static_cast<float>(lidar.max_range_m);
	}
	/* Rays only for the step of a scan: Physics casts every ray it finds in every step. */
	void setRays(gz::sim::EntityComponentManager& ecm)
	{
		if (scanning_ != rays_are_set_) {
			ecm.SetComponentData<gz::sim::components::RaycastData>(lidar_link_,
				scanning_ ? rays_ : gz::sim::components::RaycastDataInfo());
			rays_are_set_ = scanning_;
		}
	}
	void readRays(const gz::sim::EntityComponentManager& ecm)
	{
		const LidarConfig& lidar = config_.lidar;
		const auto *data = ecm.Component<gz::sim::components::RaycastData>(lidar_link_);
		if (data == nullptr || data->Data().results.size() != ranges_.size()) {
			error_ = "Gazebo's physics engine gave no result for the LiDAR's rays";
			return;
		}
		std::normal_distribution<double> noise(0.0, lidar.noise_m > 0.0 ? lidar.noise_m : 1.0);
		for (size_t i = 0U; i < ranges_.size(); i++) {
			const double fraction = data->Data().results[i].fraction;
			double range = std::numeric_limits<double>::infinity();
			if (std::isfinite(fraction) && fraction < 1.0) {
				range = lidar.min_range_m + (lidar.max_range_m - lidar.min_range_m) * fraction;
				range += lidar.noise_m > 0.0 ? noise(lidar_random_) : 0.0;
			}
			ranges_[i] = static_cast<float>(range);
		}
		scan_.sample_time_ns = step_end_usec_ * 1000U;
		scan_history.add(scan_, ranges_);
	}

	GzLinkConfig config_;
	std::vector<double> speeds_;
	gz::sim::Entity model_{gz::sim::kNullEntity};
	gz::sim::Entity link_{gz::sim::kNullEntity};
	Truth truth_{};
	std::string error_;
	gz::sim::Entity lidar_link_{gz::sim::kNullEntity};
	gz::sim::components::RaycastDataInfo rays_{};
	std::mt19937 lidar_random_;
	HakoRangeScan scan_{};
	std::vector<float> ranges_;
	uint64_t step_end_usec_{0U};
	bool scanning_{false};
	bool rays_are_set_{false};
};

struct GzLink {
	GzLinkConfig config;
	uint64_t physics_step_usec{0};
	uint64_t step_count{0};
	bool unread{false};			/* the last step's sample */
	std::unique_ptr<gz::sim::Server> server;
	std::shared_ptr<BridgeSystem> bridge;
	SensorHostRuntime sensor_host;
	std::vector<double> speeds;
	uint64_t gps_time_usec{0};
	FILE *state_log{nullptr};
	uint64_t state_log_next_usec{0};
	HakoVehiclePoseSample read_pose{};
	bool has_pose{false};
	/* why a step failed; then no more steps (#165); nullptr: no failure */
	const char *failure{nullptr};
};

std::unique_ptr<GzLink> gz_link;

bool loadLidar(const nlohmann::json& j, GzLinkConfig& config)
{
	constexpr double kRadian = 3.14159265358979323846 / 180.0;
	LidarConfig& lidar = config.lidar;
	lidar.enabled = true;
	lidar.name = j.value("name", lidar.name);
	lidar.link_name = j.value("linkName", config.link_name);
	lidar.position = j.value("position", lidar.position);
	lidar.samples = j.value("samples", lidar.samples);
	lidar.min_angle_rad = j.value("minAngleDeg", -135.0) * kRadian;
	lidar.max_angle_rad = j.value("maxAngleDeg", 135.0) * kRadian;
	lidar.channels = j.value("channels", lidar.channels);
	lidar.min_elevation_rad = j.value("minElevationDeg", 0.0) * kRadian;
	lidar.max_elevation_rad = j.value("maxElevationDeg", 0.0) * kRadian;
	lidar.min_range_m = j.value("minRangeM", lidar.min_range_m);
	lidar.max_range_m = j.value("maxRangeM", lidar.max_range_m);
	lidar.noise_m = j.value("noiseM", lidar.noise_m);
	lidar.period_usec = j.value("periodUsec", lidar.period_usec);
	const bool channels_are_right = lidar.channels >= 1U && lidar.channels <= LIDAR_MAX_CHANNELS
		&& lidar.samples * lidar.channels <= LIDAR_MAX_RAYS && std::fabs(lidar.min_elevation_rad) < 90.0 * kRadian
		&& std::fabs(lidar.max_elevation_rad) < 90.0 * kRadian
		&& (lidar.channels == 1U || lidar.max_elevation_rad > lidar.min_elevation_rad);
	if (!channels_are_right || lidar.samples < 2U || lidar.samples > LIDAR_MAX_SAMPLES || lidar.max_angle_rad <= lidar.min_angle_rad
		|| lidar.min_range_m < 0.0 || lidar.max_range_m <= lidar.min_range_m || lidar.noise_m < 0.0
		|| lidar.period_usec == 0U) {
		std::cerr << "ERROR: hako_sensor_device_gz: a value of the lidar is out of range" << std::endl;
		return false;
	}
	return true;
}

bool loadConfig(const std::string& path, GzLinkConfig& config)
{
	std::ifstream file(path);
	if (!file) {
		std::cerr << "ERROR: hako_sensor_device_gz: can not read " << path << std::endl;
		return false;
	}
	const auto j = nlohmann::json::parse(file);
	config.resource_path = j.value("resourcePath", config.resource_path);
	config.model_uri = j.value("modelUri", config.model_uri);
	config.model_name = j.value("modelName", config.model_name);
	config.link_name = j.value("linkName", config.link_name);
	config.spawn_z = j.value("spawnZ", config.spawn_z);
	config.seed = j.value("seed", config.seed);
	if (j.contains("logRecord")) {
		const auto& r = j["logRecord"];
		config.log_record_path = r.value("path", config.log_record_path);
		config.log_record_period_s = r.value("periodSec", config.log_record_period_s);
	}
	if (const char *path = getenv("HAKO_GZ_LOG_RECORD_PATH")) {	/* the run's own place, over the file's */
		config.log_record_path = path;
	}
	if (j.contains("stateLog")) {
		const auto& l = j["stateLog"];
		config.state_log_path = l.value("path", config.state_log_path);
		config.state_log_period_s = l.value("periodSec", config.state_log_period_s);
	}
	if (const char *path = getenv("HAKO_GZ_STATE_LOG")) {
		config.state_log_path = path;
	}
	if (j.contains("motor")) {
		const auto& m = j["motor"];
		config.motor_count = m.value("count", config.motor_count);
		config.motor_min_rad_s = m.value("minRadPerSec", config.motor_min_rad_s);
		config.motor_max_rad_s = m.value("maxRadPerSec", config.motor_max_rad_s);
	}
	if (j.contains("origin")) {
		const auto& o = j["origin"];
		config.world.origin = {o.at("latitudeDeg").get<double>(), o.at("longitudeDeg").get<double>(),
			o.at("altitudeM").get<double>()};
	}
	if (j.contains("geomagneticField")) {
		const auto& f = j["geomagneticField"];
		config.world.geomagnetic_field = {f.at("intensityNanoTesla").get<double>(),
			f.at("declinationDeg").get<double>(), f.at("inclinationDeg").get<double>()};
	}
	if (j.contains("obstacles")) {
		for (const auto& o : j["obstacles"]) {
			config.obstacles.push_back({o.at("center").get<std::array<double, 3>>(),
				o.at("size").get<std::array<double, 3>>(),
				o.value("yawDeg", 0.0) * 3.14159265358979323846 / 180.0});
		}
	}
	if (j.contains("lidar")) {
		return loadLidar(j["lidar"], config);
	}
	return true;
}

void addObstacle(std::ostream& sdf, size_t number, const Obstacle& obstacle)
{
	std::ostringstream box;
	box << std::setprecision(17) << "<geometry><box><size>" << obstacle.size[0] << " " << obstacle.size[1] << " "
		<< obstacle.size[2] << "</size></box></geometry>";
	sdf << "<model name='obstacle_" << number << "'><static>true</static><pose>" << obstacle.center[0] << " "
		<< obstacle.center[1] << " " << obstacle.center[2] << " 0 0 " << obstacle.yaw_rad << "</pose><link name='link'>"
		<< "<collision name='collision'>" << box.str() << "</collision>"
		<< "<visual name='visual'>" << box.str() << "</visual></link></model>";
}

/* The ground's collision shapes. Gazebo makes one huge box of a plane, and Bullet's rays end anywhere above that:
 * under a LiDAR the ground is of boxes, small enough for distances that are right to about a centimetre. */
void addGround(std::ostream& sdf, bool with_lidar)
{
	constexpr int kTile = 60;		/* [m]; the vehicle starts in the middle of one */
	if (!with_lidar) {
		sdf << "<collision name='collision'><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>"
			<< "</collision>";
		return;
	}
	for (int i = 0; i < 9; i++) {
		sdf << "<collision name='collision_" << i << "'><pose>" << (i % 3 - 1) * kTile << " " << (i / 3 - 1) * kTile
			<< " -0.5 0 0 0</pose><geometry><box><size>" << kTile << " " << kTile << " 1</size></box></geometry></collision>";
	}
}

/* The world: a ground plane, the obstacles and the vehicle, Physics only (no sensors, rendering or
 * scene broadcaster), at the given step, as fast as it can run. */
std::string makeWorld(const GzLinkConfig& config, uint64_t step_usec)
{
	std::ostringstream sdf;
	sdf << std::setprecision(17)
		<< "<?xml version='1.0'?><sdf version='1.9'><world name='athrill_gz'>"
		<< "<gravity>0 0 " << -config.gravity << "</gravity>"
		<< "<physics name='step' type='ignored'><max_step_size>" << (static_cast<double>(step_usec) * 1e-6)
		<< "</max_step_size><real_time_factor>0</real_time_factor>"
		/* of DART's collision detectors only Bullet's casts rays */
		<< (config.lidar.enabled ? "<dart><collision_detector>bullet</collision_detector></dart>" : "")
		<< "</physics>"
		<< "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>";
	for (size_t i = 0U; i < config.obstacles.size(); i++) {
		addObstacle(sdf, i, config.obstacles[i]);
	}
	sdf
		<< "<model name='ground_plane'><static>true</static><link name='link'>";
	addGround(sdf, config.lidar.enabled);
	sdf
		<< "<visual name='visual'><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></visual></link></model>"
		<< "<include><uri>" << config.model_uri << "</uri><name>" << config.model_name << "</name>"
		<< "<pose>0 0 " << config.spawn_z << " 0 0 0</pose></include>"
		<< "</world></sdf>";
	return sdf.str();
}

/* Normalised motor command (0 off, 0..1 the PWM range) to rotor speed, as PX4's gz bridge maps it. */
double rotorSpeed(const GzLinkConfig& config, float command)
{
	if (!(command > 0.0F)) {
		return 0.0;
	}
	const double u = command > 1.0F ? 1.0 : static_cast<double>(command);
	return config.motor_min_rad_s + (config.motor_max_rad_s - config.motor_min_rad_s) * u;
}

/* One line of the vehicle's state after a step, every state_log_period_s of simulation time:
 * written and flushed only, so tail -f shows the flight as it runs and the flight does not depend on it. */
void writeStateLog(GzLink& state)
{
	if (state.state_log == nullptr) {
		return;
	}
	const uint64_t time_usec = state.step_count * state.physics_step_usec;
	if (time_usec < state.state_log_next_usec) {
		return;
	}
	state.state_log_next_usec = time_usec
		+ static_cast<uint64_t>(std::llround(state.config.state_log_period_s * 1e6));
	const auto& truth = state.bridge->truth();
	const auto& m = truth.motion;
	constexpr double kDeg = 180.0 / 3.14159265358979323846;
	std::fprintf(state.state_log, "GZ %9.3f %8.3f %8.3f %8.3f %7.3f %7.3f %7.3f %7.2f %7.2f %8.2f",
		static_cast<double>(time_usec) * 1e-6,
		m.position_nwu.x, m.position_nwu.y, m.position_nwu.z,
		m.velocity_nwu.x, m.velocity_nwu.y, m.velocity_nwu.z,
		truth.pose.roll * kDeg, truth.pose.pitch * kDeg, truth.pose.yaw * kDeg);
	for (const double speed : state.speeds) {
		std::fprintf(state.state_log, " %6.1f", speed);
	}
	std::fputc('\n', state.state_log);
	std::fflush(state.state_log);
}

/* One physics step with the rotor speeds held, then the sensor host's step on the new truth:
 * nullptr when it ran, else why it failed (#165; the read then stops stepping, so each
 * failure is reported once). */
const char *stepOnce(GzLink& state)
{
	state.bridge->setSpeeds(state.speeds);
	state.bridge->setStepEnd((state.step_count + 1U) * state.physics_step_usec);
	if (!state.server->RunOnce(false)) {
		std::cerr << "ERROR: hako_sensor_device_gz: RunOnce failed" << std::endl;
		return "the Gazebo server's RunOnce failed";
	}
	if (!state.bridge->error().empty()) {
		std::cerr << "ERROR: hako_sensor_device_gz: " << state.bridge->error() << std::endl;
		return "the Gazebo bridge reported an error (printed above)";
	}
	const uint64_t time_ns = state.step_count * state.physics_step_usec * 1000U;
	if (!state.sensor_host.step(time_ns, state.bridge->truth().motion, host::ImuVibration{})) {
		return "the sensor host could not step";
	}
	state.step_count++;
	writeStateLog(state);
	return nullptr;
}

/* The base sample from the instances (the first of each type), for chips without an instance. */
void baseSample(GzLink& state, uint64_t time_usec, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	*sensor = HakoSensorSample{};
	sensor->time_usec = time_usec;
	*has_gps = false;
	bool have_imu = false, have_mag = false, have_baro = false;
	for (uint32_t i = 0U;; i++) {
		HakoSensorSample value{};
		HakoGpsSample gps_value{};
		bool value_has_gps = false;
		if (!state.sensor_host.read(i, &value, &gps_value, &value_has_gps)) {
			break;
		}
		if (value_has_gps) {
			if (!*has_gps && gps_value.time_usec != state.gps_time_usec) {
				*gps = gps_value;
				*has_gps = true;
				state.gps_time_usec = gps_value.time_usec;
			}
			continue;
		}
		if (!have_imu && (value.acc[2] != 0.0F || value.gyro[0] != 0.0F || value.gyro[1] != 0.0F)) {
			std::copy(value.acc, value.acc + 3, sensor->acc);
			std::copy(value.gyro, value.gyro + 3, sensor->gyro);
			have_imu = true;
		}
		else if (!have_mag && (value.mag[0] != 0.0F || value.mag[1] != 0.0F || value.mag[2] != 0.0F)) {
			std::copy(value.mag, value.mag + 3, sensor->mag);
			have_mag = true;
		}
		else if (!have_baro && value.abs_pressure != 0.0F) {
			sensor->abs_pressure = value.abs_pressure;
			sensor->pressure_alt = value.pressure_alt;
			sensor->temperature = value.temperature;
			have_baro = true;
		}
	}
}

}  // namespace

extern "C" bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	*handle = &gz_link;
	if (config == nullptr || config->aircraft_config_path == nullptr) {
		return false;
	}
	if (gz_link) {
		std::cerr << "ERROR: hako_sensor_device_gz: one process has one Gazebo vehicle" << std::endl;
		return false;
	}
	try {
		auto state = std::make_unique<GzLink>();
		if (!loadConfig(config->aircraft_config_path, state->config)) {
			return false;
		}
		state->physics_step_usec = config->physics_step_usec != 0U ? config->physics_step_usec : 500U;
		state->speeds.assign(state->config.motor_count, 0.0);
		if (!state->config.resource_path.empty()) {
			(void)setenv("GZ_SIM_RESOURCE_PATH", state->config.resource_path.c_str(), 1);
		}
		/* gz-sim opens its own transport node; keep it on this host */
		(void)setenv("GZ_IP", "127.0.0.1", 0);
		if (getenv("GZ_PARTITION") == nullptr) {
			(void)setenv("GZ_PARTITION", ("athrill_gz_" + std::to_string(static_cast<long>(getpid()))).c_str(), 1);
		}
		if (config->sensors_config_path == nullptr
			|| !state->sensor_host.loadConfiguration(config->sensors_config_path)) {
			std::cerr << "ERROR: hako_sensor_device_gz: HAKO_SENSOR_DEVICE_SENSORS is needed" << std::endl;
			return false;
		}
		state->config.world.gravity_nwu = {0.0, 0.0, -state->config.gravity};
		if (!state->sensor_host.initialize(state->physics_step_usec, state->config.world)) {
			return false;
		}
		gz::sim::ServerConfig server_config;
		if (!server_config.SetSdfString(makeWorld(state->config, state->physics_step_usec))) {
			std::cerr << "ERROR: hako_sensor_device_gz: the world was not accepted" << std::endl;
			return false;
		}
		server_config.SetSeed(state->config.seed);
		if (!state->config.log_record_path.empty()) {
			/* Gazebo's own log of the world state (gz-sim LogRecord), for playback in Gazebo
			 * (gz sim -g); it is only written, nothing of it goes back into the flight */
			server_config.SetUseLogRecord(true);
			server_config.SetLogRecordPath(state->config.log_record_path);
			server_config.SetLogRecordResources(true);
			server_config.SetLogRecordPeriod(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
				std::chrono::duration<double>(state->config.log_record_period_s)));
		}
		/* gz-sim's Server catches SIGINT and SIGTERM to stop itself, so Ctrl+C and a terminate request no
		 * longer ended the Athrill process: Athrill kept stepping a stopped server. Give both signals back
		 * what the host had: the default action, or the handler that ends several machines in order. */
		{
			SavedSignals host_signals;
			state->server = std::make_unique<gz::sim::Server>(server_config);
		}
		state->bridge = std::make_shared<BridgeSystem>(state->config);
		const auto added = state->server->AddSystem(state->bridge);
		if (!added || !*added) {
			std::cerr << "ERROR: hako_sensor_device_gz: can not add the bridge system" << std::endl;
			return false;
		}
		if (!state->config.state_log_path.empty()) {
			state->state_log = state->config.state_log_path == "-" ? stdout
				: std::fopen(state->config.state_log_path.c_str(), "w");
			if (state->state_log == nullptr) {
				std::cerr << "ERROR: hako_sensor_device_gz: can not write " << state->config.state_log_path << std::endl;
				return false;
			}
			std::fprintf(state->state_log, "GZ # Gazebo x500, world NWU (x north, y west, z up), body FLU; rotor speeds as given\n"
				"GZ #   time_s    x_m      y_m      z_m    vx_m/s  vy_m/s  vz_m/s  roll_deg pitch_deg yaw_deg  rotor_rad/s\n");
			std::fflush(state->state_log);
		}
		std::cout << "INFO: hako_sensor_device_gz: gz-sim world with " << state->config.model_uri
			<< ", physics step " << state->physics_step_usec << " us, seed " << state->config.seed
			<< ", rotor speed " << state->config.motor_min_rad_s << ".." << state->config.motor_max_rad_s
			<< " rad/s" << (state->config.log_record_path.empty() ? std::string()
				: ", Gazebo log to " + state->config.log_record_path) << std::endl;
		scan_history.open(state->config.lidar.enabled ? state->config.lidar.name : std::string());
		gz_link = std::move(state);
		static bool exit_cleanup_registered = false;
		if (!exit_cleanup_registered) {
			exit_cleanup_registered = std::atexit([] { hako_sensor_link_cleanup(nullptr); }) == 0;
		}
		return true;
	}
	catch (const std::exception& error) {
		std::cerr << "ERROR: hako_sensor_device_gz: " << error.what() << std::endl;
		return false;
	}
}

extern "C" bool hako_sensor_link_poll_events(HakoSensorLink *handle)
{
	(void)handle;
	return gz_link != nullptr;
}

/* One physics step with the motors the device gave last. */
extern "C" bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec)
{
	(void)handle;
	if (!gz_link || gz_link->failure != nullptr) {
		return false;	/* final: hako_sensor_link_state tells why */
	}
	if (gz_link->unread && gz_link->step_count * gz_link->physics_step_usec > last_time_usec) {
		return true;
	}
	gz_link->failure = stepOnce(*gz_link);
	gz_link->unread = gz_link->failure == nullptr;
	return gz_link->unread;
}

/* The sample at the last step's end */
extern "C" bool hako_sensor_link_read(HakoSensorLink *handle, uint64_t last_time_usec, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	(void)handle;
	if (!gz_link || sensor == nullptr || gps == nullptr || has_gps == nullptr) {
		return false;
	}
	const uint64_t time_usec = gz_link->step_count * gz_link->physics_step_usec;
	if (!gz_link->unread || time_usec <= last_time_usec) {
		return false;
	}
	gz_link->unread = false;
	gz_link->sensor_host.prepare(time_usec);
	gz_link->sensor_host.latch();
	baseSample(*gz_link, time_usec, sensor, gps, has_gps);
	gz_link->read_pose = gz_link->bridge->truth().pose;
	gz_link->has_pose = true;
	return true;
}

extern "C" HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason)
{
	(void)handle;
	HakoSensorLinkState state = HAKO_SENSOR_LINK_RUNNING;
	const char *why = nullptr;

	if (!gz_link) {
		state = HAKO_SENSOR_LINK_STOPPED;
		why = "the Gazebo link is not initialized or was cleaned up";
	}
	else if (gz_link->failure != nullptr) {
		state = HAKO_SENSOR_LINK_FAILED;
		why = gz_link->failure;
	}
	if (reason != nullptr) {
		*reason = why;
	}
	return state;
}

extern "C" bool hako_sensor_link_write_actuator(HakoSensorLink *handle, const HakoActuatorSample *actuator)
{
	(void)handle;
	if (!gz_link || actuator == nullptr) {
		return false;
	}
	for (uint32_t i = 0U; i < gz_link->config.motor_count && i < HAKO_ACTUATOR_CHANNELS; i++) {
		gz_link->speeds[i] = rotorSpeed(gz_link->config, actuator->controls[i]);
	}
	return true;
}

extern "C" uint64_t hako_sensor_link_async_sample_period_usec(HakoSensorLink *handle)
{
	(void)handle;
	return 0U;
}

extern "C" void hako_sensor_link_notify_time(HakoSensorLink *handle, uint64_t)
{
	(void)handle;
}

extern "C" bool hako_sensor_link_read_motor_status(HakoSensorLink *handle, uint32_t, HakoMotorStatusSample *)
{
	(void)handle;
	return false;
}

extern "C" bool hako_sensor_link_read_pose(HakoSensorLink *handle, HakoVehiclePoseSample *pose)
{
	(void)handle;
	if (!gz_link || pose == nullptr || !gz_link->has_pose) {
		return false;
	}
	*pose = gz_link->read_pose;
	return true;
}

extern "C" bool hako_sensor_link_sensor_instance(HakoSensorLink *handle, const char *name, const char **type, uint32_t *index)
{
	(void)handle;
	return gz_link && gz_link->sensor_host.find(name, type, index);
}

extern "C" bool hako_sensor_link_read_instance(HakoSensorLink *handle, uint32_t index, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	(void)handle;
	return gz_link && gz_link->sensor_host.read(index, sensor, gps, has_gps);
}

extern "C" bool hako_sensor_link_instance_sample_period(HakoSensorLink *handle, uint32_t index, uint32_t kind, uint64_t period_ns)
{
	(void)handle;
	return gz_link && gz_link->sensor_host.reportPeriod(index, kind, period_ns);
}

extern "C" void hako_sensor_link_cleanup(HakoSensorLink *handle)
{
	(void)handle;
	if (!gz_link) {
		return;
	}
	gz_link->sensor_host.cleanup();
	scan_history.open(std::string());
	if (gz_link->state_log != nullptr && gz_link->state_log != stdout) {
		std::fclose(gz_link->state_log);
		gz_link->state_log = nullptr;
	}
	gz_link.reset();
}

extern "C" bool hako_sensor_link_has_range_scan(const char *name)
{
	return scan_history.has(name);
}

extern "C" int hako_sensor_link_read_range_scan(const char *name, uint64_t sequence, HakoRangeScan *scan, float *ranges, uint32_t capacity)
{
	return scan_history.read(name, sequence, scan, ranges, capacity);
}
