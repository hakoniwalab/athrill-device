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

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace host = hakoniwa::sensor_adapter::host;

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
};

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
	BridgeSystem(const GzLinkConfig& config) : config_(config), speeds_(config.motor_count, 0.0) {}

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
	}

	void setSpeeds(const std::vector<double>& speeds) { speeds_ = speeds; }
	const Truth& truth() const { return truth_; }
	const std::string& error() const { return error_; }

private:
	GzLinkConfig config_;
	std::vector<double> speeds_;
	gz::sim::Entity model_{gz::sim::kNullEntity};
	gz::sim::Entity link_{gz::sim::kNullEntity};
	Truth truth_{};
	std::string error_;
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
	return true;
}

/* The world: a ground plane and the vehicle, Physics only (no sensors, rendering or
 * scene broadcaster), at the given step, as fast as it can run. */
std::string makeWorld(const GzLinkConfig& config, uint64_t step_usec)
{
	std::ostringstream sdf;
	sdf << std::setprecision(17)
		<< "<?xml version='1.0'?><sdf version='1.9'><world name='athrill_gz'>"
		<< "<gravity>0 0 " << -config.gravity << "</gravity>"
		<< "<physics name='step' type='ignored'><max_step_size>" << (static_cast<double>(step_usec) * 1e-6)
		<< "</max_step_size><real_time_factor>0</real_time_factor></physics>"
		<< "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>";
	sdf
		<< "<model name='ground_plane'><static>true</static><link name='link'><collision name='collision'>"
		<< "<geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>"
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
	if (config == nullptr || config->aircraft_config_path == nullptr || gz_link) {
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
		state->server = std::make_unique<gz::sim::Server>(server_config);
		/* gz-sim's Server catches SIGINT and SIGTERM to stop itself, so Ctrl+C and a terminate request no
		 * longer ended the Athrill process: Athrill kept stepping a stopped server. Athrill has no handler
		 * of its own, so give both signals back their default action and let them end the process as with
		 * every other board. */
		std::signal(SIGINT, SIG_DFL);
		std::signal(SIGTERM, SIG_DFL);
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
	if (gz_link->state_log != nullptr && gz_link->state_log != stdout) {
		std::fclose(gz_link->state_log);
		gz_link->state_log = nullptr;
	}
	gz_link.reset();
}
