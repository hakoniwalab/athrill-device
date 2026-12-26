/*
 * The physics of Gazebo as an IPhysics (hako_physics.hpp): a gz-sim server inside the Athrill process. The motors'
 * commands become the rotor speeds of the model's Actuators component (no gz-transport), Server::RunOnce goes one step
 * on, and the true motion is read from the ECM right after it. Gazebo's own sensors are not used.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_physics.hpp"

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

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <signal.h>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

using namespace hako::sensor_device;
namespace sa = hakoniwa::sensor_adapter;

constexpr double kPi = 3.14159265358979323846;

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

/* A box that stands in the world, for the vehicle and the LiDAR to meet. */
struct Obstacle {
	std::array<double, 3> center{};
	std::array<double, 3> size{};
	double yaw_rad{0.0};
};

/* The configuration file (HAKO_AIRCRAFT_CONFIG_PATH) */
struct GazeboConfig {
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
	/* Gazebo cannot leave the vehicle out of its rays, so they start this far from the sensor [m] */
	double ray_start_m{0.1};
	sa::host::World world{};
	std::vector<Obstacle> obstacles;
};

/* A body that the sensors use, and its motion after the last step */
struct Body {
	std::string name;
	gz::sim::Entity link{gz::sim::kNullEntity};
	sa::host::RigidBodyMotion motion{};
	gz::math::Pose3d pose;
};

/* Gazebo's side of a step: gives the rotor speeds and the rays before it, and takes the motion and the distances
 * after it. Gazebo's world is read as NWU (x north, y west, z up) and a body as FLU. */
class BridgeSystem final : public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate,
	public gz::sim::ISystemPostUpdate {
public:
	explicit BridgeSystem(const GazeboConfig& config) : config_(config), speeds_(config.motor_count, 0.0) {}

	void Configure(const gz::sim::Entity&, const std::shared_ptr<const sdf::Element>&,
		gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
	{
		ecm_ = &ecm;
		model_ = ecm.EntityByComponents(gz::sim::components::Model(),
			gz::sim::components::Name(config_.model_name));
		if (model_ == gz::sim::kNullEntity) {
			error_ = "model " + config_.model_name + " not found";
			return;
		}
		if (!addBody("vehicle", config_.link_name)) {
			error_ = "link " + config_.link_name + " not found";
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
		setRays(ecm);
	}

	void PostUpdate(const gz::sim::UpdateInfo&, const gz::sim::EntityComponentManager& ecm) override
	{
		if (!error_.empty()) {
			return;
		}
		for (Body& body : bodies_) {
			if (!readMotion(ecm, body)) {
				error_ = "the state of link " + body.name + " is not available";
				return;
			}
		}
		if (rays_link_ != gz::sim::kNullEntity) {
			const auto *data = ecm.Component<gz::sim::components::RaycastData>(rays_link_);
			results_ = data == nullptr ? std::vector<gz::sim::components::RaycastResultInfo>() : data->Data().results;
		}
	}

	bool findBody(const std::string& name, BodyId& id)
	{
		for (id = 0U; id < bodies_.size(); id++) {
			if (bodies_[id].name == name) {
				return true;
			}
		}
		return addBody(name, name);
	}

	/* The rays of the next update, in the frame of the body; it casts them after its step, if it makes one. */
	void castNext(BodyId id, std::vector<gz::sim::components::RayInfo> rays)
	{
		rays_link_ = bodies_[id].link;
		rays_.rays = std::move(rays);
		results_.clear();
	}
	const std::vector<gz::sim::components::RaycastResultInfo>& results() const { return results_; }

	void setSpeed(MotorId id, double speed) { speeds_[id] = speed; }
	const std::vector<double>& speeds() const { return speeds_; }
	const Body& body(BodyId id) const { return bodies_[id]; }
	const std::string& error() const { return error_; }

private:
	bool addBody(const std::string& name, const std::string& link_name)
	{
		Body body;
		body.name = name;
		body.link = gz::sim::Model(model_).LinkByName(*ecm_, link_name);
		if (body.link == gz::sim::kNullEntity) {
			return false;
		}
		const gz::sim::Link link(body.link);
		link.EnableVelocityChecks(*ecm_);
		link.EnableAccelerationChecks(*ecm_);
		bodies_.push_back(body);
		return true;
	}

	/* Physics casts every ray it finds in every update: they stay for one. */
	void setRays(gz::sim::EntityComponentManager& ecm)
	{
		if (cast_link_ != gz::sim::kNullEntity) {
			ecm.SetComponentData<gz::sim::components::RaycastData>(cast_link_, gz::sim::components::RaycastDataInfo());
			cast_link_ = gz::sim::kNullEntity;
		}
		if (rays_.rays.empty()) {
			rays_link_ = gz::sim::kNullEntity;
			return;
		}
		if (ecm.Component<gz::sim::components::RaycastData>(rays_link_) == nullptr) {
			ecm.CreateComponent(rays_link_, gz::sim::components::RaycastData());
		}
		ecm.SetComponentData<gz::sim::components::RaycastData>(rays_link_, rays_);
		cast_link_ = rays_link_;
		rays_.rays.clear();
	}

	static bool readMotion(const gz::sim::EntityComponentManager& ecm, Body& body)
	{
		const gz::sim::Link link(body.link);
		const auto pose = link.WorldPose(ecm);
		const auto velocity = link.WorldLinearVelocity(ecm);
		const auto rate = link.WorldAngularVelocity(ecm);
		const auto acceleration = link.WorldLinearAcceleration(ecm);
		const auto alpha = link.WorldAngularAcceleration(ecm);
		if (!pose || !velocity || !rate || !acceleration || !alpha) {
			return false;
		}
		const auto& q = pose->Rot();	/* body to world */
		const auto rate_body = q.RotateVectorReverse(*rate);
		const auto alpha_body = q.RotateVectorReverse(*alpha);
		auto& m = body.motion;
		m.position_nwu = {pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z()};
		m.velocity_nwu = {velocity->X(), velocity->Y(), velocity->Z()};
		m.linear_acceleration_nwu = {acceleration->X(), acceleration->Y(), acceleration->Z()};
		m.angular_velocity_body = {rate_body.X(), rate_body.Y(), rate_body.Z()};
		m.angular_acceleration_body = {alpha_body.X(), alpha_body.Y(), alpha_body.Z()};
		/* the coordinate rotation from world axes into body axes: the inverse of body to world */
		m.orientation_world_to_body = {q.W(), -q.X(), -q.Y(), -q.Z()};
		body.pose = *pose;
		return true;
	}

	const GazeboConfig& config_;
	gz::sim::EntityComponentManager *ecm_{nullptr};
	std::vector<double> speeds_;
	gz::sim::Entity model_{gz::sim::kNullEntity};
	std::vector<Body> bodies_;
	std::string error_;
	gz::sim::components::RaycastDataInfo rays_{};		/* of the next update */
	gz::sim::Entity rays_link_{gz::sim::kNullEntity};
	gz::sim::Entity cast_link_{gz::sim::kNullEntity};	/* that has the rays of the last update */
	std::vector<gz::sim::components::RaycastResultInfo> results_;
};

bool loadConfig(const std::string& path, GazeboConfig& config, std::string& error)
{
	std::ifstream file(path);
	if (!file) {
		error = "can not read " + path;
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
				o.value("yawDeg", 0.0) * kPi / 180.0});
		}
	}
	config.ray_start_m = j.value("rayStartM", config.ray_start_m);
	if (config.ray_start_m < 0.0) {
		error = path + ": rayStartM must not be negative";
		return false;
	}
	if (j.contains("lidar")) {
		error = path + ": the LiDAR is a sensor: give it in the file of"
			" HAKO_SENSOR_DEVICE_SENSORS (board/gazebo/README.md, A LiDAR)";
		return false;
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
void addGround(std::ostream& sdf, bool casts_rays)
{
	constexpr int kTile = 60;		/* [m]; the vehicle starts in the middle of one */
	if (!casts_rays) {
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
std::string makeWorld(const GazeboConfig& config, uint64_t step_usec, bool casts_rays)
{
	std::ostringstream sdf;
	sdf << std::setprecision(17)
		<< "<?xml version='1.0'?><sdf version='1.9'><world name='athrill_gz'>"
		<< "<gravity>0 0 " << -config.gravity << "</gravity>"
		<< "<physics name='step' type='ignored'><max_step_size>" << (static_cast<double>(step_usec) * 1e-6)
		<< "</max_step_size><real_time_factor>0</real_time_factor>"
		/* of DART's collision detectors only Bullet's casts rays */
		<< (casts_rays ? "<dart><collision_detector>bullet</collision_detector></dart>" : "")
		<< "</physics>"
		<< "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>";
	for (size_t i = 0U; i < config.obstacles.size(); i++) {
		addObstacle(sdf, i, config.obstacles[i]);
	}
	sdf
		<< "<model name='ground_plane'><static>true</static><link name='link'>";
	addGround(sdf, casts_rays);
	sdf
		<< "<visual name='visual'><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></visual></link></model>"
		<< "<include><uri>" << config.model_uri << "</uri><name>" << config.model_name << "</name>"
		<< "<pose>0 0 " << config.spawn_z << " 0 0 0</pose></include>"
		<< "</world></sdf>";
	return sdf.str();
}

/* Normalised motor command (0 off, 0..1 the PWM range) to rotor speed, as PX4's gz bridge maps it. */
double rotorSpeed(const GazeboConfig& config, double command)
{
	if (!(command > 0.0)) {
		return 0.0;
	}
	const double u = command > 1.0 ? 1.0 : command;
	return config.motor_min_rad_s + (config.motor_max_rad_s - config.motor_min_rad_s) * u;
}

class GazeboPhysics final : public IPhysics {
public:
	~GazeboPhysics() override
	{
		if (state_log_ != nullptr && state_log_ != stdout) {
			std::fclose(state_log_);
		}
	}

	bool open(const PhysicsSetup& setup, std::string& error)
	{
		if (!loadConfig(setup.config_path, config_, error)) {
			return false;
		}
		step_usec_ = setup.step_ns != 0U ? setup.step_ns / 1000U : 500U;
		config_.world.gravity_nwu = {0.0, 0.0, -config_.gravity};
		if (!config_.resource_path.empty()) {
			(void)setenv("GZ_SIM_RESOURCE_PATH", config_.resource_path.c_str(), 1);
		}
		/* gz-sim opens its own transport node; keep it on this host */
		(void)setenv("GZ_IP", "127.0.0.1", 0);
		if (getenv("GZ_PARTITION") == nullptr) {
			(void)setenv("GZ_PARTITION", ("athrill_gz_" + std::to_string(static_cast<long>(getpid()))).c_str(), 1);
		}
		if (!startServer(setup.casts_rays, error) || !openStateLog(error)) {
			return false;
		}
		std::cout << "INFO: hako_sensor_device_gz: gz-sim world with " << config_.model_uri
			<< ", physics step " << step_usec_ << " us, seed " << config_.seed
			<< ", rotor speed " << config_.motor_min_rad_s << ".." << config_.motor_max_rad_s
			<< " rad/s" << (config_.log_record_path.empty() ? std::string()
				: ", Gazebo log to " + config_.log_record_path) << std::endl;
		return true;
	}

	std::uint64_t step_ns() const override { return step_usec_ * 1000U; }
	const sa::host::World& environment() const override { return config_.world; }

	/* "vehicle" is the link of the configuration; the others are the model's links by their own names. */
	bool find_body(const std::string& name, BodyId& id) override
	{
		std::string error;
		return bridge_->findBody(name, id) && update(true, error);	/* its motion, before the first step too */
	}

	bool find_motor(const std::string& name, MotorId& id) const override
	{
		for (id = 0U; id < config_.motor_count; id++) {
			if (name == "motor" + std::to_string(id)) {
				return true;
			}
		}
		return false;
	}

	void command(MotorId id, double value) override { bridge_->setSpeed(id, rotorSpeed(config_, value)); }

	bool step(std::string& error) override
	{
		if (!update(false, error)) {
			return false;
		}
		time_usec_ += step_usec_;
		writeStateLog();
		return true;
	}

	void body_motion(BodyId id, sa::host::RigidBodyMotion& motion) const override { motion = bridge_->body(id).motion; }
	bool vibration(BodyId, sa::host::ImuVibration&) const override { return false; }
	bool motor_state(MotorId, MotorState&) const override { return false; }

	std::unique_ptr<sa::IRayCaster> create_ray_caster(BodyId body, const sa::host::MountPose& mount, std::string& error) override;

	/* Casts rays that are in the frame of the body, while the time stands still. */
	bool cast(BodyId body, std::vector<gz::sim::components::RayInfo> rays, std::string& error)
	{
		const std::size_t count = rays.size();
		bridge_->castNext(body, std::move(rays));
		if (!update(true, error)) {
			return false;
		}
		if (bridge_->results().size() != count) {
			error = "Gazebo's physics engine gave no result for the rays";
			return false;
		}
		return true;
	}
	const std::vector<gz::sim::components::RaycastResultInfo>& results() const { return bridge_->results(); }
	double ray_start_m() const { return config_.ray_start_m; }

private:
	bool startServer(bool casts_rays, std::string& error)
	{
		gz::sim::ServerConfig server_config;
		if (!server_config.SetSdfString(makeWorld(config_, step_usec_, casts_rays))) {
			error = "Gazebo did not accept the world";
			return false;
		}
		server_config.SetSeed(config_.seed);
		if (!config_.log_record_path.empty()) {
			/* Gazebo's own log of the world state (gz-sim LogRecord), for playback in Gazebo
			 * (gz sim -g); it is only written, nothing of it goes back into the flight */
			server_config.SetUseLogRecord(true);
			server_config.SetLogRecordPath(config_.log_record_path);
			server_config.SetLogRecordResources(true);
			server_config.SetLogRecordPeriod(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
				std::chrono::duration<double>(config_.log_record_period_s)));
		}
		/* gz-sim's Server catches SIGINT and SIGTERM to stop itself, so Ctrl+C and a terminate request no
		 * longer ended the Athrill process: Athrill kept stepping a stopped server. Give both signals back
		 * what the host had: the default action, or the handler that ends several machines in order. */
		{
			SavedSignals host_signals;
			server_ = std::make_unique<gz::sim::Server>(server_config);
		}
		bridge_ = std::make_shared<BridgeSystem>(config_);
		const auto added = server_->AddSystem(bridge_);
		if (!added || !*added) {
			error = "Gazebo did not take the bridge system";
			return false;
		}
		error = bridge_->error();
		return error.empty();
	}

	/* One update of the server; paused: the time stands still, and only rays are cast. */
	bool update(bool paused, std::string& error)
	{
		if (!server_->RunOnce(paused)) {
			error = "the Gazebo server's RunOnce failed";
			return false;
		}
		error = bridge_->error();
		return error.empty();
	}

	bool openStateLog(std::string& error)
	{
		if (config_.state_log_path.empty()) {
			return true;
		}
		state_log_ = config_.state_log_path == "-" ? stdout : std::fopen(config_.state_log_path.c_str(), "w");
		if (state_log_ == nullptr) {
			error = "can not write " + config_.state_log_path;
			return false;
		}
		std::fprintf(state_log_, "GZ # Gazebo x500, world NWU (x north, y west, z up), body FLU; rotor speeds as given\n"
			"GZ #   time_s    x_m      y_m      z_m    vx_m/s  vy_m/s  vz_m/s  roll_deg pitch_deg yaw_deg  rotor_rad/s\n");
		std::fflush(state_log_);
		return true;
	}

	/* One line of the vehicle's state after a step, every state_log_period_s of simulation time:
	 * written and flushed only, so tail -f shows the flight as it runs and the flight does not depend on it. */
	void writeStateLog()
	{
		if (state_log_ == nullptr || time_usec_ < state_log_next_usec_) {
			return;
		}
		state_log_next_usec_ = time_usec_ + static_cast<uint64_t>(std::llround(config_.state_log_period_s * 1e6));
		const Body& vehicle = bridge_->body(0U);
		const auto& m = vehicle.motion;
		const auto euler = vehicle.pose.Rot().Euler();
		constexpr double kDeg = 180.0 / kPi;
		std::fprintf(state_log_, "GZ %9.3f %8.3f %8.3f %8.3f %7.3f %7.3f %7.3f %7.2f %7.2f %8.2f",
			static_cast<double>(time_usec_) * 1e-6,
			m.position_nwu.x, m.position_nwu.y, m.position_nwu.z,
			m.velocity_nwu.x, m.velocity_nwu.y, m.velocity_nwu.z,
			euler.X() * kDeg, euler.Y() * kDeg, euler.Z() * kDeg);
		for (const double speed : bridge_->speeds()) {
			std::fprintf(state_log_, " %6.1f", speed);
		}
		std::fputc('\n', state_log_);
		std::fflush(state_log_);
	}

	GazeboConfig config_;
	uint64_t step_usec_{0U};
	uint64_t time_usec_{0U};
	std::shared_ptr<BridgeSystem> bridge_;
	std::unique_ptr<gz::sim::Server> server_;	/* goes before the bridge, which it uses */
	FILE *state_log_{nullptr};
	uint64_t state_log_next_usec_{0U};
};

/* The physics engine casts the rays against the collision shapes; nothing is rendered. */
class GazeboRayCaster final : public sa::IRayCaster {
public:
	GazeboRayCaster(GazeboPhysics& physics, BodyId body, const sa::host::MountPose& mount) : physics_(physics), body_(body),
		position_(mount.position_body_m.x, mount.position_body_m.y, mount.position_body_m.z),
		to_body_(gz::math::Quaterniond(mount.orientation_body_to_sensor.w, mount.orientation_body_to_sensor.x,
			mount.orientation_body_to_sensor.y, mount.orientation_body_to_sensor.z).Inverse()) {}

	bool cast(const sa::Ray *rays, std::size_t count, double max_distance, sa::RayHit *hits, std::string& error) override
	{
		const double start_m = physics_.ray_start_m();
		std::vector<gz::sim::components::RayInfo> in_body(count);
		if (max_distance <= start_m) {
			error = "a range of " + std::to_string(max_distance) + " m ends before the rays start (rayStartM)";
			return false;
		}
		for (std::size_t i = 0U; i < count; i++) {
			const auto origin = position_ + to_body_.RotateVector({rays[i].origin.x, rays[i].origin.y, rays[i].origin.z});
			const auto direction = to_body_.RotateVector({rays[i].direction.x, rays[i].direction.y, rays[i].direction.z});
			in_body[i] = {origin + direction * start_m, origin + direction * max_distance};
		}
		if (!physics_.cast(body_, std::move(in_body), error)) {
			return false;
		}
		for (std::size_t i = 0U; i < count; i++) {
			const auto& result = physics_.results()[i];
			hits[i] = sa::RayHit{};
			if (std::isfinite(result.fraction) && result.fraction < 1.0) {
				const auto normal = to_body_.RotateVectorReverse(result.normal);
				hits[i].hit = true;
				hits[i].distance = start_m + (max_distance - start_m) * result.fraction;
				hits[i].normal = {normal.X(), normal.Y(), normal.Z()};
			}
		}
		return true;
	}

private:
	GazeboPhysics& physics_;
	BodyId body_;
	gz::math::Vector3d position_;
	gz::math::Quaterniond to_body_;		/* from the sensor's axes */
};

std::unique_ptr<sa::IRayCaster> GazeboPhysics::create_ray_caster(BodyId body, const sa::host::MountPose& mount, std::string&)
{
	return std::make_unique<GazeboRayCaster>(*this, body, mount);
}

std::unique_ptr<IPhysics> create(const PhysicsSetup& setup, std::string& error)
{
	auto physics = std::make_unique<GazeboPhysics>();
	if (!physics->open(setup, error)) {
		return nullptr;
	}
	return physics;
}

}  // namespace

const PhysicsImplementation& hako::sensor_device::hako_physics_implementation()
{
	static const PhysicsImplementation implementation{"Gazebo", &create};
	return implementation;
}
