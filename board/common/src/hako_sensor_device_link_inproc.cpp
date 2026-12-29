#include "hako_sensor_device_link.h"
#include "hako_aircraft_round.hpp"
#include "hako_sensor_device_link_mavlink.h"

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
#include "hako_runtime_state.h"
#include "../../../src/models/input_list.h"
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif
#endif

#include "service.hpp"
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
#include "hako_sensor_device_aircraft_extension.hpp"
#define AIRCRAFT_EXTENSION_ENTRY(name) HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_ENTRY(name)
std::unique_ptr<hako::sensor_device::AircraftExtension>
AIRCRAFT_EXTENSION_ENTRY(HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME)(
	const hako::sensor_device::AircraftExtensionContext& context);
#endif
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
#include "hako_sensor_host_runtime.hpp"
#endif

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using hako::aircraft::IAirCraftContainer;
using hako::config::DroneConfig;
using hako::config::DroneConfigManager;
using hako::mavlink::IMavLinkService;
using hako::mavlink::IMavLinkServiceCallback;
using hako::mavlink::MavlinkHakoMessage;
using hako::mavlink::MavlinkMsgType;
using hako::mavlink::MavLinkServiceDesitinationType;
using hako::mavlink::MavLinkServiceContainer;
using hako::mavlink::MavLinkUserCustomDecoderType;
using hako::mavlink::MavlinkServiceIoType;
using hako::mavlink::IMavlinkCommEndpointType;
using hako::service::IAircraftServiceContainer;
using hako::service::IServicePduSyncher;
using hako::service::ServicePduDataType;

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
static bool state_bool(const AthrillStateIo *io, const char *name, bool *field)
{
	int flag = io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE ? *field : 0;
	uint64_t bits = io->value(io->context, name, ATHRILL_STATE_TYPE_BOOL, &flag, 1U);
	if (io->mode == ATHRILL_STATE_LOAD) {
		*field = flag != 0;
	}
	return bits != 0U;
}

#define LINK_BOOL(io, object, member) state_bool(io, #member, &(object)->member)
#endif

class InProcessMavLinkService final : public IMavLinkService {
public:
	explicit InProcessMavLinkService(uint32_t index) : index_(index) {}
#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
	void fields(const AthrillStateIo *io);
#endif
	bool addMavProxyClient(MavlinkServiceIoType, const IMavlinkCommEndpointType&) override
	{
		return false;
	}

	bool setReceiverCallback(IMavLinkServiceCallback& callback) override
	{
		callback_ = &callback;
		return true;
	}

	bool sendMessage(MavLinkServiceDesitinationType, MavlinkHakoMessage& message) override
	{
		return storeMessage(message);
	}

	bool sendMessage(MavlinkHakoMessage& message) override
	{
		return storeMessage(message);
	}

	bool readMessage(MavlinkHakoMessage& message, bool& is_dirty) override
	{
		if (message.type != MavlinkMsgType::HIL_ACTUATOR_CONTROLS || !has_actuator_) {
			is_dirty = false;
			return false;
		}
		message = actuator_;
		is_dirty = actuator_dirty_;
		actuator_dirty_ = false;
		return true;
	}

	bool startService() override
	{
		started_ = true;
		return true;
	}

	void stopService() override
	{
		started_ = false;
	}

	bool setUserCustomDecoder(MavLinkUserCustomDecoderType) override
	{
		return true;
	}

	bool deliverActuator(const HakoActuatorSample& actuator)
	{
		if (!started_ || callback_ == nullptr) {
			return false;
		}
		actuator_ = {};
		actuator_.type = MavlinkMsgType::HIL_ACTUATOR_CONTROLS;
		hako_sensor_link_encode_actuator(&actuator, &actuator_.data.hil_actuator_controls);
		has_actuator_ = true;
		actuator_dirty_ = true;
		callback_->onReceiveMessage(index_);
		return true;
	}

	bool readSensor(Hako_HakoHilSensor& sensor, Hako_HakoHilGps& gps, bool& has_gps) const
	{
		if (!has_sensor_) {
			return false;
		}
		sensor = sensor_;
		has_gps = has_gps_;
		if (has_gps) {
			gps = gps_;
		}
		return true;
	}

private:
	bool storeMessage(const MavlinkHakoMessage& message)
	{
		switch (message.type) {
		case MavlinkMsgType::HIL_SENSOR:
			sensor_ = message.data.hil_sensor;
			has_sensor_ = true;
			return true;
		case MavlinkMsgType::HIL_GPS:
			gps_ = message.data.hil_gps;
			has_gps_ = true;
			return true;
		default:
			return true;
		}
	}

	uint32_t index_;
	IMavLinkServiceCallback *callback_{nullptr};
	MavlinkHakoMessage actuator_{};
	Hako_HakoHilSensor sensor_{};
	Hako_HakoHilGps gps_{};
	bool started_{false};
	bool has_actuator_{false};
	bool actuator_dirty_{false};
	bool has_sensor_{false};
	bool has_gps_{false};
};

class InProcessPduSyncher final : public IServicePduSyncher {
public:
	bool flush(uint32_t, ServicePduDataType&) override { return true; }
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	bool load(uint32_t, ServicePduDataType& data) override
	{
		if (data.id == hako::service::SERVICE_PDU_DATA_ID_TYPE_DISTURBANCE) {
			data.pdu.disturbance = disturbance;
		}
		return true;
	}
	HakoCpp_Disturbance disturbance{};
#else
	bool load(uint32_t index, ServicePduDataType& data) override
	{
		if (data.id == hako::service::SERVICE_PDU_DATA_ID_TYPE_DISTURBANCE && index < wind.size() && wind[index]) {
			data.pdu.disturbance.d_wind.value = *wind[index];
		}
		return true;
	}
	/* of each aircraft with HAKO_AIRCRAFT_WIND, once its first entry has come */
	std::vector<std::optional<HakoCpp_Vector3>> wind;
#endif
	bool reset_data() override { return true; }
	void sync_time(uint64_t) override {}
};

struct AircraftWorld;

struct WindEntry {
	uint64_t usec;
	HakoCpp_Vector3 velocity;	/* as the aircraft service takes it: north, west, up */
};

struct InProcessLink {
	AircraftWorld *world{nullptr};
	uint32_t index{0};
	bool (*stop_requested)(void *){nullptr};
	void *stop_context{nullptr};
	std::shared_ptr<IAirCraftContainer> aircraft_container;
	std::shared_ptr<InProcessMavLinkService> mavlink_service;
	std::shared_ptr<IAircraftServiceContainer> aircraft_service;
	std::shared_ptr<InProcessPduSyncher> pdu_syncher;
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	std::unique_ptr<hako::sensor_device::AircraftExtension> extension;
	std::string extension_failure;
#endif
	HakoActuatorSample actuator{};
	uint64_t configured_step_usec{0};
	uint64_t physics_step_usec{0};
	uint64_t sensor_period_usec{0};
	uint64_t gps_time_usec{0};
	bool has_actuator{false};
	bool worker_enabled{true};
	uint64_t worker_after_usec{0};
	/* The first sample is of the machine's time 0. The aircraft adds an epoch of its own to its times. */
	uint64_t first_usec{0};
	/* the machine's time at which the steps of the last sensor period began, with the wind of that time */
	uint64_t round_usec{0};
	std::string wind_list;
	std::vector<WindEntry> wind;
	bool worker_sample_ready{false};
	bool finished{false};
	const char *failure{nullptr};
	std::atomic<bool> spin_ready{false};
	uint32_t spin_usec{0};
	/* the rotors as the aircraft left them with the sample being prepared,
	 * and with the sample the device read last (hako_sensor_link_read) */
	std::vector<HakoMotorStatusSample> worker_motors;
	std::vector<HakoMotorStatusSample> read_motors;
	HakoVehiclePoseSample worker_pose{};
	HakoVehiclePoseSample read_pose{};
	bool has_pose{false};
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	SensorHostRuntime sensor_host;
	uint64_t sensor_host_step_count{0};
	/* the vehicle's true motion after the last physics step */
	hakoniwa::sensor_adapter::host::RigidBodyMotion motion{};
	hakoniwa::sensor_adapter::host::ImuVibration vibration{};
	bool has_motion{false};
	bool truth_requested{false};
	FILE *truth_log{nullptr};
#endif
};

struct AircraftWorld {
	explicit AircraftWorld(std::size_t count)
		: round(count), aircraft(count) {}

	~AircraftWorld();
	DroneConfigManager config_manager;
	std::string path;
	std::shared_ptr<IAirCraftContainer> aircraft_container;
	std::shared_ptr<MavLinkServiceContainer> mavlink_container;
	std::shared_ptr<IAircraftServiceContainer> aircraft_service;
	std::shared_ptr<InProcessPduSyncher> pdu_syncher;
	HakoAircraftRound round;
	std::vector<std::unique_ptr<InProcessLink>> aircraft;
	std::mutex mutex;
	std::condition_variable condition;
	std::thread worker;
	std::atomic<bool> pending{false};
	std::atomic<bool> stopping{false};
	bool restoring{false};
	bool warned{false};
	std::size_t users{0};
	uint32_t spin_usec{0};
};

std::mutex owner_mutex;
std::unique_ptr<AircraftWorld> owner;

#ifndef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
/* One "ms north east down", in m/s */
bool parseWindEntry(const std::string& text, WindEntry& entry)
{
	const std::size_t digits = text.find_first_not_of("0123456789");
	char *end = nullptr;
	errno = 0;
	const unsigned long long msec = std::strtoull(text.c_str(), &end, 10);
	if (digits == 0U || digits == std::string::npos || errno != 0 || msec > UINT64_MAX / 1000U) {
		return false;
	}
	double value[3];
	for (double& v : value) {
		if (end[0] != ' ' || std::string("+-.0123456789").find(end[1]) == std::string::npos || end[1] == '\0') {
			return false;
		}
		const char *begin = end + 1;
		v = std::strtod(begin, &end);
		if (end == begin || !std::isfinite(v)) {
			return false;
		}
	}
	entry = {msec * 1000U, {value[0], -value[1], -value[2]}};
	return *end == '\0';
}
#endif

bool loadWind(InProcessLink& state, const char *text)
{
	state.wind.clear();
	state.wind_list = text != nullptr ? text : "";
	if (text == nullptr) {
		return true;
	}
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	std::fprintf(stderr, "ERROR: HAKO_AIRCRAFT_WIND is unavailable with an aircraft extension\n");
	return false;
#else
	auto aircraft = state.aircraft_container->getAirCraft(state.index);
	if (!aircraft || !aircraft->is_enabled_disturbance()) {
		std::fprintf(stderr, "ERROR: HAKO_AIRCRAFT_WIND needs components.droneDynamics.enable_disturbance=true\n");
		return false;
	}
	for (std::size_t begin = 0U;;) {
		const std::size_t end = std::min(state.wind_list.find(',', begin), state.wind_list.size());
		const std::string item = state.wind_list.substr(begin, end - begin);
		WindEntry entry{};
		if (!parseWindEntry(item, entry) || (!state.wind.empty() && entry.usec <= state.wind.back().usec)) {
			std::fprintf(stderr, "ERROR: HAKO_AIRCRAFT_WIND: invalid entry %zu (%s)\n",
				state.wind.size() + 1U, item.c_str());
			return false;
		}
		state.wind.push_back(entry);
		if (end == state.wind_list.size()) {
			return true;
		}
		begin = end + 1U;
	}
#endif
}

/* The wind for the steps that begin now */
void startRound(InProcessLink& state)
{
	state.round_usec = state.first_usec != 0U ? state.worker_after_usec - state.first_usec : 0U;
#ifndef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	auto& wind = state.pdu_syncher->wind;
	wind.resize(state.world->aircraft.size());
	for (auto entry = state.wind.rbegin(); entry != state.wind.rend(); ++entry) {
		if (entry->usec <= state.round_usec) {
			wind[state.index] = entry->velocity;
			break;
		}
	}
#endif
}

uint64_t usecFromMsec(const std::optional<uint64_t>& msec)
{
	return msec ? *msec * 1000U : 0U;
}

bool configureSensorPeriods(InProcessLink& state, DroneConfig& config)
{
	const auto acc_msec = config.getCompSensorUpdatePeriodMsec("acc");
	const auto gyro_msec = config.getCompSensorUpdatePeriodMsec("gyro");
	if (acc_msec.has_value() != gyro_msec.has_value()
		|| (acc_msec && *acc_msec != *gyro_msec)) {
		std::cerr << "ERROR: hako_sensor_device: acc and gyro update periods must match" << std::endl;
		return false;
	}

	const auto sitl = config.getSimSitlConfig();
	state.sensor_period_usec = acc_msec ? *acc_msec * 1000U : sitl.sensor_period_msec * 1000U;
	if (state.sensor_period_usec != 0U
		&& !state.aircraft_service->setSitlSensorPeriodUsec(state.index, state.sensor_period_usec)) {
		return false;
	}
	return state.aircraft_service->setSitlSensorUpdatePeriodsUsec(
		state.index,
		usecFromMsec(config.getCompSensorUpdatePeriodMsec("baro")),
		usecFromMsec(config.getCompSensorUpdatePeriodMsec("mag")),
		usecFromMsec(config.getCompSensorUpdatePeriodMsec("gps")));
}

bool loadAircraftConfig(DroneConfigManager& config_manager, const std::string& path)
{
	if (std::filesystem::is_directory(path)) {
		config_manager.loadConfigsFromDirectory(path);
	}
	else if (!config_manager.loadConfigFromFile(path)) {
		return false;
	}
	if (config_manager.getConfigCount() <= 0) {
		std::cerr << "ERROR: hako_sensor_device: in-process mode needs an aircraft config" << std::endl;
		return false;
	}
	return true;
}

#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
namespace host = hakoniwa::sensor_adapter::host;

/* Hakoniwa Drone's world NED and body FRD to the sensor adapters' world NWU and body FLU. */
hakoniwa::sensor_adapter::Vector3 nedToNwu(double x, double y, double z)
{
	return {x, -y, -z};
}

/* The vehicle's true motion now, as the host helpers take it (sensor spec 2.4:
 * the body origin's motion; MuJoCo's free-joint body). The world acceleration
 * is used, not get_acc_body_frame (that is d(v_body)/dt, without w x v). */
bool captureTruth(InProcessLink& state)
{
	auto aircraft = state.aircraft_container->getAirCraft(state.index);
	if (aircraft != nullptr) {
		auto& dynamics = aircraft->get_drone_dynamics();
		const auto pos = dynamics.get_pos();
		const auto vel = dynamics.get_vel();
		const auto acc = dynamics.get_acc();
		const auto angle = dynamics.get_angle();
		const auto rate = dynamics.get_angular_vel_body_frame();
		const auto alpha = dynamics.get_angular_acc_body_frame();
		constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
		state.motion.position_nwu = nedToNwu(pos.data.x, pos.data.y, pos.data.z);
		state.motion.velocity_nwu = nedToNwu(vel.data.x, vel.data.y, vel.data.z);
		state.motion.linear_acceleration_nwu = nedToNwu(acc.data.x, acc.data.y, acc.data.z);
		state.motion.angular_velocity_body = nedToNwu(rate.data.x, rate.data.y, rate.data.z);
		state.motion.angular_acceleration_body = nedToNwu(alpha.data.x, alpha.data.y, alpha.data.z);
		/* The body's attitude in NWU/FLU (roll kept, pitch and yaw negated, as capturePose);
		 * mount_from_rpy_deg's quaternion is the coordinate rotation from the outer frame
		 * (here the world) into the rotated one (here the body). */
		state.motion.orientation_world_to_body = host::mount_from_rpy_deg({}, angle.data.x * kRadToDeg,
			-angle.data.y * kRadToDeg, -angle.data.z * kRadToDeg).orientation_body_to_sensor;
		std::array<double, 3> vib_acc{};
		std::array<double, 3> vib_gyro{};
		if (aircraft->get_rotor_vibration(vib_acc, vib_gyro)) {
			state.vibration.acceleration_body = nedToNwu(vib_acc[0], vib_acc[1], vib_acc[2]);
			state.vibration.angular_velocity_body = nedToNwu(vib_gyro[0], vib_gyro[1], vib_gyro[2]);
		}
		state.has_motion = true;
	}
	const uint64_t time_ns = state.sensor_host_step_count * state.physics_step_usec * 1000U;
	if (!state.sensor_host.step(time_ns, state.motion, state.vibration)) {
		return false;
	}
	if (!state.sensor_host.empty()) {
		state.sensor_host_step_count++;
	}
	return true;
}

/* The truth check: Hakoniwa Drone's accelerometer and gyro (its sensor models, FRD) beside
 * the host helpers' ideal IMU at the body origin from the captured truth (FRD). With an
 * error-free airframe the two must agree. */
void logTruth(InProcessLink& state, const Hako_HakoHilSensor& sensor)
{
	if (state.truth_log == nullptr || !state.has_motion) {
		return;
	}
	const host::World world{};
	const auto imu = host::imu_truth(0U, state.motion, host::MountPose{}, world, state.vibration);
	std::fprintf(state.truth_log,
		"%llu %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n",
		static_cast<unsigned long long>(sensor.time_usec),
		sensor.xacc, sensor.yacc, sensor.zacc, sensor.xgyro, sensor.ygyro, sensor.zgyro,
		imu.specific_force.x, -imu.specific_force.y, -imu.specific_force.z,
		imu.angular_velocity.x, -imu.angular_velocity.y, -imu.angular_velocity.z);
}
#endif

/* Steps the aircraft until it has a sensor sample newer than last_time_usec:
 * nullptr when it has, else why it cannot (#165). */
const char *stepUntilSensor(AircraftWorld& world)
{
	const auto& first = *world.aircraft[0];
	const uint64_t period = first.sensor_period_usec != 0U
		? first.sensor_period_usec : first.physics_step_usec * 3U;
	const uint64_t max_steps = (period + first.physics_step_usec - 1U) / first.physics_step_usec + 1U;

	for (auto& state : world.aircraft) {
		startRound(*state);
	}
	for (uint64_t step = 0U; step <= max_steps; ++step) {
		bool all_ready = true;
		for (const auto& state : world.aircraft) {
			Hako_HakoHilSensor sensor{};
			Hako_HakoHilGps gps{};
			bool has_gps = false;
			if (!state->mavlink_service->readSensor(sensor, gps, has_gps)
				|| sensor.time_usec <= state->worker_after_usec) {
				all_ready = false;
			}
			else if (state->first_usec == 0U) {
				state->first_usec = sensor.time_usec;
			}
		}
		if (all_ready) {
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
			for (auto& state : world.aircraft) {
				Hako_HakoHilSensor sensor{};
				Hako_HakoHilGps gps{};
				bool has_gps = false;
				state->mavlink_service->readSensor(sensor, gps, has_gps);
				if (step < max_steps) {
					logTruth(*state, sensor);
				}
				state->sensor_host.prepare(sensor.time_usec);
			}
#endif
			return nullptr;
		}
		if (step == max_steps) {
			break;
		}
		const char *failure = nullptr;
		world.round.ordered([&](std::size_t index) {
			auto& state = *world.aircraft[index];
			if (failure != nullptr) {
				return;
			}
			if (state.has_actuator) {
				if (!state.mavlink_service->deliverActuator(state.actuator)) {
					failure = "the aircraft did not take the actuator command (deliverActuator)";
				}
			}
			else if (!state.aircraft_service->flushSensorData(state.index)) {
				failure = "the aircraft did not step without an actuator command (flushSensorData)";
			}
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
			if (!captureTruth(state)) {
				failure = "the sensor host could not capture the vehicle's true motion";
			}
#endif
		});
		if (failure != nullptr) {
			return failure;
		}
	}
	return "no new sensor sample after one sensor period of physics steps";
}

/* The vehicle's pose now, in Hakoniwa's world frame (as the aircraft
 * service's pos PDU: NED to ROS, y and z and their angles negated). */
HakoVehiclePoseSample capturePose(InProcessLink& state)
{
	HakoVehiclePoseSample pose{};
	auto aircraft = state.aircraft_container->getAirCraft(state.index);
	if (aircraft != nullptr) {
		const auto pos = aircraft->get_drone_dynamics().get_pos();
		const auto angle = aircraft->get_drone_dynamics().get_angle();
		pose.x = pos.data.x;
		pose.y = -pos.data.y;
		pose.z = -pos.data.z;
		pose.roll = angle.data.x;
		pose.pitch = -angle.data.y;
		pose.yaw = -angle.data.z;
	}
	return pose;
}

/* The aircraft's rotors now, in the thread that steps it. */
std::vector<HakoMotorStatusSample> captureMotors(InProcessLink& state)
{
	std::vector<HakoMotorStatusSample> motors;
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
	auto aircraft = state.aircraft_container->getAirCraft(state.index);
	if (aircraft == nullptr) {
		return motors;
	}
	for (std::size_t i = 0U; i < aircraft->get_rotor_count(); ++i) {
		hako::aircraft::RotorStatusType rotor{};
		HakoMotorStatusSample motor{};
		if (!aircraft->get_rotor_status(i, rotor)) {
			break;
		}
		motor.rpm = static_cast<float>(rotor.rpm);
		motor.current_a = static_cast<float>(rotor.current);
		motor.voltage_v = static_cast<float>(rotor.voltage);
		motor.duty = static_cast<float>(rotor.duty);
		motor.has_current = rotor.has_current;
		motors.push_back(motor);
	}
#else
	(void)state;
#endif
	return motors;
}

/* spin until done() or about usec have passed; the caller then waits on the condition as before */
template <typename Done>
static void spinBriefly(uint32_t usec, Done done)
{
	if (usec == 0U) {
		return;
	}
	const auto until = std::chrono::steady_clock::now() + std::chrono::microseconds(usec);
	for (uint32_t i = 0U;; i++) {
		if (done()) {
			return;
		}
#if defined(__aarch64__)
		__asm__ __volatile__("yield");
#elif defined(__x86_64__) || defined(__i386__)
		__builtin_ia32_pause();
#endif
		if (((i & 63U) == 63U) && (std::chrono::steady_clock::now() >= until)) {
			return;
		}
	}
}

void prepareRound(AircraftWorld& world)
{
	const char *failure = stepUntilSensor(world);
	for (auto& state : world.aircraft) {
		state->worker_motors = captureMotors(*state);
		state->worker_pose = capturePose(*state);
		Hako_HakoHilSensor sensor{};
		Hako_HakoHilGps gps{};
		bool has_gps = false;
		if (state->mavlink_service->readSensor(sensor, gps, has_gps)) {
			state->worker_after_usec = sensor.time_usec;
		}
		state->failure = failure;
		state->worker_sample_ready = failure == nullptr;
		state->spin_ready.store(true, std::memory_order_release);
	}
	world.round.complete();
	world.pending.store(false, std::memory_order_release);
	world.condition.notify_all();
}

void runAircraftWorker(AircraftWorld *world)
{
	std::unique_lock<std::mutex> lock(world->mutex);
	/* The first round is ready on attachment. A restore supplies its result. */
	if (world->restoring) {
		world->condition.wait(lock, [world] { return world->stopping || !world->restoring; });
	}
	for (;;) {
		if (!world->stopping && !world->round.ready()) {
			lock.unlock();
			spinBriefly(world->spin_usec, [world] {
				return world->pending.load(std::memory_order_acquire)
					|| world->stopping.load(std::memory_order_acquire);
			});
			lock.lock();
		}
		world->condition.wait(lock, [world] {
			return world->stopping || world->round.ready();
		});
		if (world->stopping) {
			return;
		}
		prepareRound(*world);
	}
}

static void notifyRound(AircraftWorld& world)
{
	if (world.round.ready()) {
		world.pending.store(true, std::memory_order_release);
	}
	world.condition.notify_all();
}

static void retire(InProcessLink& state)
{
	auto& world = *state.world;
	world.round.retire(state.index);
	state.finished = true;
	notifyRound(world);
}

/* Waits for the sample that the worker makes. */
bool waitForWorkerSample(InProcessLink& state)
{
	auto& world = *state.world;
	spinBriefly(state.spin_usec, [&state] {
		return state.spin_ready.load(std::memory_order_acquire);
	});
	std::unique_lock<std::mutex> lock(world.mutex);
	while (!state.finished && !state.failure && !state.worker_sample_ready) {
		if (state.stop_requested && state.stop_requested(state.stop_context)) {
			retire(state);
			break;
		}
		if (!world.warned && !world.round.all_attached()) {
			for (std::size_t i = 0; i < world.aircraft.size(); ++i) {
				if (!world.round.attached(i)) {
					std::fprintf(stderr, "hako_sensor_device: waiting for aircraft %zu\n", i);
					world.warned = true;
					break;
				}
			}
		}
		if (state.stop_requested) {
			world.condition.wait_for(lock, std::chrono::milliseconds(20));
		}
		else {
			world.condition.wait(lock);
		}
	}
	return !state.finished && !state.failure;
}

bool readWorkerSample(
	InProcessLink& state, uint64_t last_time_usec,
	HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	std::lock_guard<std::mutex> lock(state.world->mutex);
	if (state.finished || state.failure || !state.worker_sample_ready) {
		return false;
	}

	Hako_HakoHilSensor source_sensor{};
	Hako_HakoHilGps source_gps{};
	bool source_has_gps = false;
	if (!state.mavlink_service->readSensor(source_sensor, source_gps, source_has_gps)
		|| source_sensor.time_usec <= last_time_usec) {
		return false;
	}
	hako_sensor_link_decode_sensor(&source_sensor, sensor);
	*has_gps = source_has_gps && source_gps.time_usec != state.gps_time_usec;
	if (*has_gps) {
		state.gps_time_usec = source_gps.time_usec;
		hako_sensor_link_decode_gps(&source_gps, gps);
	}
	state.read_motors = state.worker_motors;	/* with this sample */
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	state.sensor_host.latch();
#endif
	state.read_pose = state.worker_pose;
	state.has_pose = true;
	state.worker_sample_ready = false;
	state.spin_ready.store(false, std::memory_order_release);
	return true;
}

AircraftWorld::~AircraftWorld()
{
	{
		std::lock_guard<std::mutex> lock(mutex);
		stopping.store(true, std::memory_order_release);
		condition.notify_all();
	}
	if (worker.joinable()) {
		worker.join();
	}
	for (auto& state : aircraft) {
		if (!state) {
			continue;
		}
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
		state->extension.reset();
#endif
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
		if (state->truth_log != nullptr) {
			std::fclose(state->truth_log);
		}
		state->sensor_host.cleanup();
#endif
	}
	if (aircraft_service) {
		aircraft_service->stopService();
	}
	for (auto& state : aircraft) {
		if (state && state->mavlink_service) {
			state->mavlink_service->stopService();
		}
	}
}

bool createWorld(const HakoSensorLinkConfig *config, std::unique_ptr<AircraftWorld>& world)
{
	DroneConfigManager manager;
	if (!loadAircraftConfig(manager, config->aircraft_config_path)) {
		return false;
	}
	const auto count = static_cast<std::size_t>(manager.getConfigCount());
	if (!config->independent_machine && count != 1) {
		std::fprintf(stderr, "ERROR: hako_sensor_device: in-process mode needs exactly one aircraft config\n");
		return false;
	}
	world = std::make_unique<AircraftWorld>(count);
	world->restoring = config->restoring;
	world->path = config->aircraft_config_path;
	world->spin_usec = config->worker_spin_usec;
	world->config_manager = std::move(manager);
	for (std::size_t index = 0; index < count; ++index) {
		auto state = std::make_unique<InProcessLink>();
		state->world = world.get();
		state->index = static_cast<uint32_t>(index);
		state->spin_usec = config->worker_spin_usec;
		state->worker_enabled = config->aircraft_worker;
		auto& aircraft_config = world->config_manager.getConfig(index);
		state->configured_step_usec = static_cast<uint64_t>(std::llround(aircraft_config.getSimTimeStep() * 1000000.0));
		if (config->physics_step_usec != 0U) {
			aircraft_config.setSimTimeStep(static_cast<double>(config->physics_step_usec) / 1000000.0);
		}
		const double step_usec = aircraft_config.getSimTimeStep() * 1000000.0;
		state->physics_step_usec = static_cast<uint64_t>(std::llround(step_usec));
		if (state->physics_step_usec == 0U ||
			std::fabs(step_usec - static_cast<double>(state->physics_step_usec)) > 1e-6) {
			std::cerr << "ERROR: hako_sensor_device: simulation.timeStep must be whole microseconds" << std::endl;
			return false;
		}
		if (index != 0 && state->physics_step_usec != world->aircraft[0]->physics_step_usec) {
			std::fprintf(stderr, "ERROR: hako_sensor_device: physics steps differ: %llu and %llu us\n",
				(unsigned long long)world->aircraft[0]->physics_step_usec, (unsigned long long)state->physics_step_usec);
			return false;
		}
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
		state->truth_requested = config->truth_log_path != nullptr;
		if (state->truth_requested && !config->restoring) {
			std::cout << "INFO: hako_sensor_device: truth check written to " << config->truth_log_path << std::endl;
			state->truth_log = std::fopen(config->truth_log_path, "w");
			if (state->truth_log == nullptr) {
				std::cerr << "ERROR: hako_sensor_device: can not write " << config->truth_log_path << std::endl;
				return false;
			}
			std::fprintf(state->truth_log,
				"# time_usec hil_acc_x y z hil_gyro_x y z host_acc_x y z host_gyro_x y z (FRD)\n");
		}
		if (config->sensors_config_path != nullptr
				&& !state->sensor_host.loadConfiguration(config->sensors_config_path)) {
			return false;
		}
#endif
		world->aircraft[index] = std::move(state);
	}
	world->aircraft_container = IAirCraftContainer::create();
	world->aircraft_container->createAirCrafts(world->config_manager);
	world->mavlink_container = std::make_shared<MavLinkServiceContainer>();
	for (auto& state : world->aircraft) {
		state->aircraft_container = world->aircraft_container;
		state->mavlink_service = std::make_shared<InProcessMavLinkService>(state->index);
		world->mavlink_container->addService(state->mavlink_service);
		auto& aircraft_config = world->config_manager.getConfig(state->index);
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
		if (!state->sensor_host.empty()) {
			host::World world{};
			world.origin = {aircraft_config.getSimLatitude(), aircraft_config.getSimLongitude(),
				aircraft_config.getSimAltitude()};
			const auto field = aircraft_config.getSimMagneticField();
			world.geomagnetic_field = {field.intensity_nT, field.declination_deg, field.inclination_deg};
			if (!state->sensor_host.initialize(state->physics_step_usec, world)) {
				return false;
			}
		}
#endif
	}
	world->aircraft_service = IAircraftServiceContainer::create(world->mavlink_container, world->aircraft_container);
	world->pdu_syncher = std::make_shared<InProcessPduSyncher>();
	world->aircraft_service->setPduSyncher(world->pdu_syncher);
	world->aircraft_service->setSitlConfig(world->config_manager.getConfig(0U).getSimSitlConfig());
	world->aircraft_service->setRealTimeStepUsec(0U);
	for (auto& state : world->aircraft) {
		state->aircraft_service = world->aircraft_service;
		state->pdu_syncher = world->pdu_syncher;
		auto& aircraft_config = world->config_manager.getConfig(state->index);
		if (!configureSensorPeriods(*state, aircraft_config)) {
			std::cerr << "ERROR: hako_sensor_device: invalid sensor update periods" << std::endl;
			return false;
		}
		if (state->sensor_period_usec != world->aircraft[0]->sensor_period_usec) {
			std::fprintf(stderr, "ERROR: hako_sensor_device: sensor periods differ: %llu and %llu us\n",
				(unsigned long long)world->aircraft[0]->sensor_period_usec, (unsigned long long)state->sensor_period_usec);
			return false;
		}
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
		if (!state->sensor_host.empty()) {
			/* The chips see each instance's measurement in the physics step it is made:
			 * the sensor device takes a sample, and gives the motors, every physics step. */
			if (state->sensor_period_usec != state->physics_step_usec) {
				std::cout << "INFO: hako_sensor_device: sensor instances: the sensor device samples every physics step ("
					<< state->physics_step_usec << " us) in place of the aircraft's sensor period ("
					<< state->sensor_period_usec << " us)" << std::endl;
			}
			state->sensor_period_usec = state->physics_step_usec;
			if (!state->aircraft_service->setSitlSensorPeriodUsec(0U, state->physics_step_usec)) {
				return false;
			}
		}
#endif
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
		try {
			auto aircraft = state->aircraft_container->getAirCraft(state->index);
			if (!aircraft || config->host_value == nullptr) {
				throw std::runtime_error("missing aircraft or device configuration lookup");
			}
			/* Sensor output is quantized to physics steps. The service's default is 3 ms. */
			const uint64_t period = state->sensor_period_usec == 0U ? 3000U : state->sensor_period_usec;
			const uint64_t step = state->physics_step_usec;
			const hako::sensor_device::AircraftExtensionContext context{
				*aircraft, step, ((period - 1U) / step + 1U) * step,
				config->host_value, config->host_context
			};
			state->extension = AIRCRAFT_EXTENSION_ENTRY(HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME)(context);
			if (!state->extension) {
				throw std::runtime_error("factory returned no extension");
			}
		}
		catch (const std::exception& error) {
			std::fprintf(stderr, "ERROR: hako_sensor_device: can not create aircraft extension: %s\n", error.what());
			return false;
		}
		catch (...) {
			std::fprintf(stderr, "ERROR: hako_sensor_device: can not create aircraft extension: unknown exception\n");
			return false;
		}
#endif
		state->aircraft_service->enableReceiveEvent(state->index);
	}
	return world->aircraft_service->startService(true, world->aircraft[0]->physics_step_usec);
}

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
void InProcessMavLinkService::fields(const AthrillStateIo *io)
{
	if (LINK_BOOL(io, this, has_actuator_)) {
		if (io->mode == ATHRILL_STATE_LOAD) {
			actuator_.type = MavlinkMsgType::HIL_ACTUATOR_CONTROLS;
		}
		ATHRILL_STATE_U64(io, this, actuator_.data.hil_actuator_controls.time_usec);
		for (uint32_t i = 0; i < HAKO_ACTUATOR_CHANNELS; ++i) {
			ATHRILL_STATE_F32(io, this, actuator_.data.hil_actuator_controls.controls[i]);
		}
		ATHRILL_STATE_U8(io, this, actuator_.data.hil_actuator_controls.mode, UINT8_MAX);
		ATHRILL_STATE_U64(io, this, actuator_.data.hil_actuator_controls.flags);
	}
	LINK_BOOL(io, this, actuator_dirty_);
	if (LINK_BOOL(io, this, has_sensor_)) {
		ATHRILL_STATE_U64(io, this, sensor_.time_usec);
		ATHRILL_STATE_F32(io, this, sensor_.xacc);
		ATHRILL_STATE_F32(io, this, sensor_.yacc);
		ATHRILL_STATE_F32(io, this, sensor_.zacc);
		ATHRILL_STATE_F32(io, this, sensor_.xgyro);
		ATHRILL_STATE_F32(io, this, sensor_.ygyro);
		ATHRILL_STATE_F32(io, this, sensor_.zgyro);
		ATHRILL_STATE_F32(io, this, sensor_.xmag);
		ATHRILL_STATE_F32(io, this, sensor_.ymag);
		ATHRILL_STATE_F32(io, this, sensor_.zmag);
		ATHRILL_STATE_F32(io, this, sensor_.abs_pressure);
		ATHRILL_STATE_F32(io, this, sensor_.diff_pressure);
		ATHRILL_STATE_F32(io, this, sensor_.pressure_alt);
		ATHRILL_STATE_F32(io, this, sensor_.temperature);
		ATHRILL_STATE_U32(io, this, sensor_.fields_updated, UINT32_MAX);
		ATHRILL_STATE_U8(io, this, sensor_.id, UINT8_MAX);
	}
	if (LINK_BOOL(io, this, has_gps_)) {
		ATHRILL_STATE_U64(io, this, gps_.time_usec);
		ATHRILL_STATE_S32(io, this, gps_.lat);
		ATHRILL_STATE_S32(io, this, gps_.lon);
		ATHRILL_STATE_S32(io, this, gps_.alt);
		ATHRILL_STATE_U16(io, this, gps_.eph, UINT16_MAX);
		ATHRILL_STATE_U16(io, this, gps_.epv, UINT16_MAX);
		ATHRILL_STATE_U16(io, this, gps_.vel, UINT16_MAX);
		ATHRILL_STATE_U16(io, this, gps_.vn, UINT16_MAX);
		ATHRILL_STATE_U16(io, this, gps_.ve, UINT16_MAX);
		ATHRILL_STATE_U16(io, this, gps_.vd, UINT16_MAX);
		ATHRILL_STATE_U16(io, this, gps_.cog, UINT16_MAX);
		ATHRILL_STATE_U8(io, this, gps_.satellites_visible, UINT8_MAX);
		ATHRILL_STATE_U8(io, this, gps_.id, UINT8_MAX);
		ATHRILL_STATE_U8(io, this, gps_.yaw, UINT8_MAX);
		ATHRILL_STATE_U8(io, this, gps_.fix_type, UINT8_MAX);
	}
}

void motor_list(const AthrillStateIo *io, uint32_t count, std::vector<HakoMotorStatusSample>& motors)
{
	if (io->mode == ATHRILL_STATE_LOAD) {
		motors.resize(count);
	}
	HakoMotorStatusSample scratch{};
	for (uint32_t i = 0; i < count; ++i) {
		auto *motor = io->mode == ATHRILL_STATE_CHECK ? &scratch : &motors[i];
		ATHRILL_STATE_F32(io, motor, rpm);
		ATHRILL_STATE_F32(io, motor, current_a);
		ATHRILL_STATE_F32(io, motor, voltage_v);
		ATHRILL_STATE_F32(io, motor, duty);
		LINK_BOOL(io, motor, has_current);
	}
}

#define LINK_POSE(io, link, pose) \
	ATHRILL_STATE_F64(io, link, pose.x); \
	ATHRILL_STATE_F64(io, link, pose.y); \
	ATHRILL_STATE_F64(io, link, pose.z); \
	ATHRILL_STATE_F64(io, link, pose.roll); \
	ATHRILL_STATE_F64(io, link, pose.pitch); \
	ATHRILL_STATE_F64(io, link, pose.yaw)

void link_fields(const AthrillStateIo *io, InProcessLink *link)
{
	int worker = link->worker_enabled;
	uint64_t step = link->physics_step_usec;
	uint64_t period = link->sensor_period_usec;
	if (io->value(io->context, "worker_enabled", ATHRILL_STATE_TYPE_BOOL, &worker, 1U) != link->worker_enabled) {
		io->refuse(io->context, "the aircraft worker setting differs");
	}
	if (io->value(io->context, "physics_step_usec", ATHRILL_STATE_TYPE_U64, &step, UINT64_MAX)
		!= link->physics_step_usec) {
		io->refuse(io->context, "the physics step differs");
	}
	if (io->value(io->context, "sensor_period_usec", ATHRILL_STATE_TYPE_U64, &period, UINT64_MAX)
		!= link->sensor_period_usec) {
		io->refuse(io->context, "the sensor period differs");
	}
	ATHRILL_STATE_U64(io, link, actuator.time_usec);
	for (uint32_t i = 0; i < HAKO_ACTUATOR_CHANNELS; ++i) {
		ATHRILL_STATE_F32(io, link, actuator.controls[i]);
	}
	ATHRILL_STATE_U8(io, link, actuator.mode, UINT8_MAX);
	ATHRILL_STATE_U64(io, link, actuator.flags);
	LINK_BOOL(io, link, has_actuator);
	ATHRILL_STATE_U64(io, link, gps_time_usec);
	ATHRILL_STATE_U64(io, link, worker_after_usec);
	input_list_state(io, "HAKO_AIRCRAFT_WIND", link->wind_list.c_str(), link->round_usec);
	ATHRILL_STATE_U64(io, link, round_usec);
	ATHRILL_STATE_U64(io, link, first_usec);
	bool ready = LINK_BOOL(io, link, worker_sample_ready);
	uint32_t count = static_cast<uint32_t>(link->worker_motors.size());
	count = athrill_state_u32(io->value(io->context, "worker_motors", ATHRILL_STATE_TYPE_U32, &count, 64U));
	motor_list(io, count, link->worker_motors);
	count = static_cast<uint32_t>(link->read_motors.size());
	count = athrill_state_u32(io->value(io->context, "read_motors", ATHRILL_STATE_TYPE_U32, &count, 64U));
	motor_list(io, count, link->read_motors);
	bool has_pose = LINK_BOOL(io, link, has_pose);
	/* Before the first read only the worker's pose can be ready. */
	if (ready || (has_pose && link->worker_enabled)) {
		LINK_POSE(io, link, worker_pose);
	}
	if (has_pose) {
		LINK_POSE(io, link, read_pose);
	}
	InProcessMavLinkService *service = link->mavlink_service.get();
	service->fields(io);
	if (io->mode == ATHRILL_STATE_LOAD) {
		/* The saved round has ended, even if its sample is still unread. */
		link->world->round.complete();
		link->world->pending.store(false, std::memory_order_release);
		link->spin_ready.store(ready, std::memory_order_release);
	}
}

extern "C" typedef int32_t (*AircraftState)(IAircraftServiceContainer *, const HakoRobotRuntimeStateParts *);

AircraftState aircraft_state()
{
#ifdef _WIN32
	auto library = GetModuleHandleW(L"hako_service_c.dll");
	return library ? reinterpret_cast<AircraftState>(GetProcAddress(library, "hako_aircraft_service_state"))
		: nullptr;
#else
	Dl_info info{};
	if (!dladdr(reinterpret_cast<const void *>(&IAircraftServiceContainer::create), &info)) {
		return nullptr;
	}
	auto library = dlopen(info.dli_fname, RTLD_NOLOAD | RTLD_LAZY);
	if (!library) {
		return nullptr;
	}
	auto state = reinterpret_cast<AircraftState>(dlsym(library, "hako_aircraft_service_state"));
	dlclose(library);
	return state;
#endif
}

const char *state_error(const InProcessLink& link)
{
	if (link.world->aircraft.size() != 1) {
		return "more than one aircraft in the world";
	}
	if (link.finished) {
		return "the vehicle has ended";
	}
	if (link.failure) {
		return link.failure;
	}
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	if (!link.sensor_host.empty()) {
		return "the sensor host has instances";
	}
	if (link.truth_requested) {
		return "a truth log is in use";
	}
#endif
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	if (link.extension) {
		return "an aircraft extension is in use";
	}
#endif
	return nullptr;
}
#endif

}  // namespace

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
extern "C" void hako_sensor_link_state_parts(HakoSensorLink *handle, const AthrillStateParts *parts)
{
	auto *link = static_cast<InProcessLink *>(handle);
	char name[16];
	std::snprintf(name, sizeof(name), "%u", link->index);
	try {
		auto& world = *link->world;
		std::unique_lock<std::mutex> lock(world.mutex);
		if (world.aircraft.size() == 1 && world.worker.joinable() &&
			(parts->mode == ATHRILL_STATE_ASK || parts->mode == ATHRILL_STATE_SAVE)) {
			world.condition.wait(lock, [&world] { return !world.round.ready(); });
		}
		if (const char *reason = state_error(*link)) {
			parts->refuse(parts->context, "link", name, reason);
			return;
		}
		auto state = aircraft_state();
		if (!state) {
			parts->refuse(parts->context, "link", name, "the vehicle library lacks hako_aircraft_service_state");
			return;
		}
		const auto *io = parts->begin(parts->context, "link", name, "hakoniwa,in-process-link", 2);
		if (io) {
			link_fields(io, link);
			parts->end(parts->context);
		}
		HakoRuntimeState bridge;
		hako_runtime_state_begin(&bridge, parts);
		if (state(link->aircraft_service.get(), &bridge.parts) != 0) {
			parts->refuse(parts->context, "link", name, "the vehicle's state function failed");
			return;
		}
		if (parts->mode == ATHRILL_STATE_LOADED) {
			world.restoring = false;
			world.condition.notify_all();
		}
	}
	catch (...) {
		parts->refuse(parts->context, "link", name, "exception saving or restoring the link");
	}
}
#endif

extern "C" bool hako_sensor_link_parse_index(const char *text, uint32_t *index)
{
	if (text == nullptr) {
		*index = 0U;
		return true;
	}
	char *end = nullptr;
	const auto value = std::strtoull(text, &end, 10);
	if (text[0] == '-' || end == text || *end != '\0' || value > UINT32_MAX) {
		std::fprintf(stderr, "ERROR: invalid HAKO_AIRCRAFT_INDEX: %s\n", text);
		return false;
	}
	*index = static_cast<uint32_t>(value);
	return true;
}

extern "C" bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	if (!config || !config->aircraft_config_path || !handle) {
		return false;
	}
	*handle = nullptr;
	if (config->independent_machine && (config->truth_log_path || config->sensors_config_path)) {
		std::fprintf(stderr, "ERROR: %s is unavailable for multiple machines\n",
			config->truth_log_path ? "HAKO_SENSOR_DEVICE_TRUTH_LOG" : "HAKO_SENSOR_DEVICE_SENSORS");
		return false;
	}
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	if (config->independent_machine) {
		std::fprintf(stderr, "ERROR: HAKO_SENSOR_DEVICE_SENSOR_HOST is unavailable for multiple machines\n");
		return false;
	}
#endif
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	if (config->independent_machine) {
		std::fprintf(stderr, "ERROR: HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION is unavailable for multiple machines\n");
		return false;
	}
#endif
	std::lock_guard<std::mutex> guard(owner_mutex);
	try {
		if (!owner) {
			std::unique_ptr<AircraftWorld> world;
			if (!createWorld(config, world)) {
				return false;
			}
			owner = std::move(world);
		}
		auto& world = *owner;
		std::unique_lock<std::mutex> lock(world.mutex);
		if (world.path != config->aircraft_config_path) {
			std::fprintf(stderr, "ERROR: HAKO_AIRCRAFT_CONFIG_PATH differs: %s and %s\n",
				world.path.c_str(), config->aircraft_config_path);
			return false;
		}
		if (config->aircraft_index >= world.aircraft.size() || world.round.attached(config->aircraft_index)) {
			std::fprintf(stderr, "ERROR: HAKO_AIRCRAFT_INDEX %u is out of range or already attached\n", config->aircraft_index);
			lock.unlock();
			if (world.users == 0) {
				owner.reset();
			}
			return false;
		}
		auto& state = *world.aircraft[config->aircraft_index];
		const uint64_t requested_step = config->physics_step_usec != 0 ?
			config->physics_step_usec : state.configured_step_usec;
		if (requested_step != state.physics_step_usec) {
			std::fprintf(stderr, "ERROR: HAKO_AIRCRAFT_PHYSICS_STEP_USEC differs: %llu and %llu us\n",
				(unsigned long long)state.physics_step_usec, (unsigned long long)requested_step);
			return false;
		}
		if (!loadWind(state, config->wind)) {
			lock.unlock();
			if (world.users == 0) {
				owner.reset();
			}
			return false;
		}
		if (config->conductor_steps && world.aircraft.size() > 1) {
			std::fputs("ERROR: hako_sensor_device: --physics takes a world with one vehicle so far\n", stderr);
			lock.unlock();
			if (world.users == 0) {
				owner.reset();
			}
			return false;
		}
		world.round.attach(config->aircraft_index);
		state.spin_usec = config->worker_spin_usec;
		state.worker_enabled = config->aircraft_worker && !config->conductor_steps;
		state.stop_requested = config->stop_requested;
		state.stop_context = config->stop_context;
		if (!world.worker.joinable() && (world.aircraft.size() > 1 || state.worker_enabled)) {
			world.worker = std::thread(runAircraftWorker, &world);
		}
		++world.users;
		*handle = &state;
		notifyRound(world);
		/* The CLI exit handler precedes the Drone library's static teardown.
		 * Independent models release the world before their plugin can be unloaded. */
		static bool exit_cleanup_registered = false;
		if (!config->independent_machine && !exit_cleanup_registered) {
			exit_cleanup_registered = std::atexit([] {
				std::lock_guard<std::mutex> guard(owner_mutex);
				owner.reset();
			}) == 0;
		}
		return true;
	}
	catch (const std::exception& error) {
		std::cerr << "ERROR: hako_sensor_device: can not create in-process aircraft: "
			<< error.what() << std::endl;
		if (owner && owner->users == 0) {
			owner.reset();
		}
		return false;
	}
}

extern "C" bool hako_sensor_link_poll_events(HakoSensorLink *handle)
{
	auto *link = static_cast<InProcessLink *>(handle);
	return link != nullptr;
}

extern "C" bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec)
{
	auto *link = static_cast<InProcessLink *>(handle);
	if (!link) {
		return false;
	}
	if (link->world->worker.joinable()) {
		return waitForWorkerSample(*link);
	}
	if (link->failure == nullptr) {		/* final, as with the worker */
		link->worker_after_usec = last_time_usec;
		link->failure = stepUntilSensor(*link->world);
	}
	return link->failure == nullptr;
}

extern "C" bool hako_sensor_link_read(HakoSensorLink *handle,
	uint64_t last_time_usec, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	auto *link = static_cast<InProcessLink *>(handle);
	if (!link || sensor == nullptr || gps == nullptr || has_gps == nullptr) {
		return false;
	}
	if (link->world->worker.joinable()) {
		return readWorkerSample(*link, last_time_usec, sensor, gps, has_gps);
	}
	if (link->failure != nullptr) {
		return false;
	}
	link->read_motors = captureMotors(*link);
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	link->sensor_host.latch();
#endif
	link->read_pose = capturePose(*link);
	link->has_pose = true;
	Hako_HakoHilSensor source_sensor{};
	Hako_HakoHilGps source_gps{};
	bool source_has_gps = false;
	if (!link->mavlink_service->readSensor(source_sensor, source_gps, source_has_gps)
		|| source_sensor.time_usec <= last_time_usec) {
		return false;
	}
	hako_sensor_link_decode_sensor(&source_sensor, sensor);
	*has_gps = source_has_gps && source_gps.time_usec != link->gps_time_usec;
	if (*has_gps) {
		link->gps_time_usec = source_gps.time_usec;
		hako_sensor_link_decode_gps(&source_gps, gps);
	}
	return true;
}

extern "C" HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason)
{
	auto *link = static_cast<InProcessLink *>(handle);
	HakoSensorLinkState state = HAKO_SENSOR_LINK_RUNNING;
	const char *why = nullptr;

	if (!link) {
		state = HAKO_SENSOR_LINK_STOPPED;
		why = "the in-process link is not initialized or was cleaned up";
	}
	else {
		std::lock_guard<std::mutex> lock(link->world->mutex);
		if (link->failure != nullptr) {
			state = HAKO_SENSOR_LINK_FAILED;
			why = link->failure;
		}
		else if (link->finished) {
			state = HAKO_SENSOR_LINK_STOPPED;
			why = "the aircraft worker was stopped";
		}
	}
	if (reason != nullptr) {
		*reason = why;
	}
	return state;
}

#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
extern "C" bool hako_sensor_link_before_actuator(HakoSensorLink *handle, uint64_t time_usec, uint64_t *next_usec)
{
	auto *link = static_cast<InProcessLink *>(handle);
	/* The device has consumed the sample. The worker waits until write_actuator. */
	try {
		*next_usec = link->extension->before_actuator(time_usec, link->pdu_syncher->disturbance).value_or(0U);
		return true;
	}
	catch (const std::exception& error) {
		link->extension_failure = error.what();
	}
	catch (...) {
		link->extension_failure = "unknown exception";
	}
	std::fprintf(stderr, "ERROR: hako_sensor_device: aircraft extension failed: %s\n",
		link->extension_failure.c_str());
	std::lock_guard<std::mutex> lock(link->world->mutex);
	link->failure = link->extension_failure.c_str();
	return false;
}
#endif

extern "C" bool hako_sensor_link_write_actuator(HakoSensorLink *handle, const HakoActuatorSample *actuator)
{
	auto *link = static_cast<InProcessLink *>(handle);
	if (!link || actuator == nullptr) {
		return false;
	}
	if (link->world->worker.joinable()) {
		auto& world = *link->world;
		std::lock_guard<std::mutex> lock(world.mutex);
		if (link->finished || link->failure || link->worker_sample_ready ||
			!world.round.submit(link->index)) {
			return false;
		}
		link->actuator = *actuator;
		link->has_actuator = true;
		notifyRound(world);
		return true;
	}
	link->actuator = *actuator;
	link->has_actuator = true;
	return true;
}

extern "C" uint64_t hako_sensor_link_async_sample_period_usec(HakoSensorLink *handle)
{
	auto *link = static_cast<InProcessLink *>(handle);
	return link && link->worker_enabled ? link->sensor_period_usec : 0U;
}

extern "C" void hako_sensor_link_notify_time(HakoSensorLink *, uint64_t)
{
}

extern "C" bool hako_sensor_link_read_pose(HakoSensorLink *handle, HakoVehiclePoseSample *pose)
{
	auto *link = static_cast<InProcessLink *>(handle);
	if (!link || pose == nullptr || !link->has_pose) {
		return false;
	}
	*pose = link->read_pose;
	return true;
}

extern "C" bool hako_sensor_link_read_motor_status(HakoSensorLink *handle, uint32_t index, HakoMotorStatusSample *status)
{
	auto *link = static_cast<InProcessLink *>(handle);
	if (!link || status == nullptr || index >= link->read_motors.size()) {
		return false;
	}
	*status = link->read_motors[index];	/* read in the device's thread */
	return true;
}

extern "C" bool hako_sensor_link_sensor_instance(HakoSensorLink *handle, const char *name, const char **type, uint32_t *index)
{
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	auto *link = static_cast<InProcessLink *>(handle);
	return link && link->sensor_host.find(name, type, index);
#else
	(void)handle;
	(void)name;
	(void)type;
	(void)index;
	return false;
#endif
}

extern "C" bool hako_sensor_link_instance_sample_period(HakoSensorLink *handle, uint32_t index, uint32_t kind, uint64_t period_ns)
{
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	auto *link = static_cast<InProcessLink *>(handle);
	return link && link->sensor_host.reportPeriod(index, kind, period_ns);
#else
	(void)handle;
	(void)index;
	(void)kind;
	(void)period_ns;
	return false;
#endif
}

extern "C" bool hako_sensor_link_read_instance(HakoSensorLink *handle, uint32_t index, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
#ifdef HAKO_SENSOR_DEVICE_SENSOR_HOST
	auto *link = static_cast<InProcessLink *>(handle);
	return link && link->sensor_host.read(index, sensor, gps, has_gps);
#else
	(void)handle;
	(void)index;
	(void)sensor;
	(void)gps;
	(void)has_gps;
	return false;
#endif
}

extern "C" void hako_sensor_link_finish(HakoSensorLink *handle)
{
	auto *link = static_cast<InProcessLink *>(handle);
	if (link) {
		std::lock_guard<std::mutex> lock(link->world->mutex);
		retire(*link);
	}
}

extern "C" void hako_sensor_link_cleanup(HakoSensorLink *handle)
{
	std::lock_guard<std::mutex> guard(owner_mutex);
	if (!owner || !handle) {
		return;
	}
	auto *link = static_cast<InProcessLink *>(handle);
	{
		std::lock_guard<std::mutex> lock(owner->mutex);
		retire(*link);
	}
	if (--owner->users == 0) {
		owner.reset();
	}
}

/* No LiDAR in this world yet */
extern "C" bool hako_sensor_link_has_range_scan(const char *)
{
	return false;
}

extern "C" int hako_sensor_link_read_range_scan(const char *, uint64_t, HakoRangeScan *,
	float *, uint32_t)
{
	return -1;
}
