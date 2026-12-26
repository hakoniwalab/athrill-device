#include "hako_sensor_host_runtime.hpp"

#include "hako_sensor_period_check.h"

#include "hakoniwa/sensor_adapter/host/implementation_loader.hpp"
#include "hakoniwa/sensor_adapter/host/sensor_log.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <nlohmann/json.hpp>
#include <utility>
#include <vector>

namespace host = hakoniwa::sensor_adapter::host;

struct SensorHostRuntimeState {
	/* one sensor instance of the configuration (HAKO_SENSOR_DEVICE_SENSORS) */
	struct SensorInstance {
		std::string name;
		std::string type;		/* imu, mag, baro, gps */
		std::string implementation;	/* the adapters' implementation name */
		std::string config_path;	/* the adapter's configuration, absolute */
		host::MountPose mount;	/* FLU, from the FRD mount */
		std::unique_ptr<hakoniwa::sensor_adapter::IImuSensorAdapter> imu;
		std::unique_ptr<hakoniwa::sensor_adapter::IMagSensorAdapter> mag;
		std::unique_ptr<hakoniwa::sensor_adapter::IBaroSensorAdapter> baro;
		std::unique_ptr<hakoniwa::sensor_adapter::IGpsSensorAdapter> gps;
		HakoSensorPeriodState chip_periods{};
		/* the adapter's output after the last physics step */
		hakoniwa::sensor_adapter::ImuSample imu_out{};
		hakoniwa::sensor_adapter::MagSample mag_out{};
		hakoniwa::sensor_adapter::BaroSample baro_out{};
		hakoniwa::sensor_adapter::GpsSample gps_out{};
	};
	/* one instance's value as the device takes it (hako_sensor_link_read_instance) */
	struct InstanceValue {
		HakoSensorSample sensor{};
		HakoGpsSample gps{};
		bool has_gps{false};
	};
	host::ImplementationLoader implementations;	/* the adapters' implementations, by name */
	std::vector<SensorInstance> sensors;
	std::vector<SensorHostLidar> lidars;
	host::World world{};
	uint64_t physics_step_usec{0};
	uint64_t host_step_count{0};	/* physics steps the adapters have taken */
	/* the instances' values with the sample prepared last (stepUntilSensor) and with
	 * the sample the device read last (hako_sensor_link_read) */
	std::vector<InstanceValue> prepared_values;
	std::vector<InstanceValue> read_values;
	/* chips' sample periods, from the CPU's thread, checked before the next physics step */
	struct PeriodReport {
		uint32_t index;
		uint32_t kind;
		uint64_t period_ns;
	};
	std::mutex period_mutex;
	std::vector<PeriodReport> period_reports;
};

namespace {

struct PeriodAdapterContext {
	SensorHostRuntimeState::SensorInstance *sensor;
};

bool getAdapterPartPeriod(void *context, uint32_t kind, uint64_t *period_ns)
{
	auto *adapter = static_cast<PeriodAdapterContext *>(context);
	const auto part = kind == HAKO_SENSOR_PERIOD_GYRO ?
		hakoniwa::sensor_adapter::ImuPart::gyro :
		hakoniwa::sensor_adapter::ImuPart::accel;
	return adapter->sensor->imu->part_update_period_ns(part, *period_ns);
}

bool setAdapterPartPeriod(void *context, uint32_t kind, uint64_t period_ns,
	char *message, size_t message_size)
{
	auto *adapter = static_cast<PeriodAdapterContext *>(context);
	const auto part = kind == HAKO_SENSOR_PERIOD_GYRO ?
		hakoniwa::sensor_adapter::ImuPart::gyro :
		hakoniwa::sensor_adapter::ImuPart::accel;
	std::string error;
	const bool result = adapter->sensor->imu->set_part_update_period_ns(
		part, period_ns, error);
	(void)std::snprintf(message, message_size, "%s", error.c_str());
	return result;
}

bool setAdapterSharedPeriod(void *context, uint64_t period_ns,
	char *message, size_t message_size)
{
	auto *adapter = static_cast<PeriodAdapterContext *>(context);
	std::string error;
	const bool result = adapter->sensor->imu->set_update_period_ns(
		period_ns, error);
	(void)std::snprintf(message, message_size, "%s", error.c_str());
	return result;
}

/* [ADV-SENSOR-HOST-003] A chip's output data rate as its firmware programmed it, against the
 * instance's adapter (docs/sensor-host.md). The physics step is fixed for the run: a
 * chip faster than it is an error. A whole-step chip period makes the adapter follow;
 * a period between steps keeps the adapter on the physics cadence and interpolates the
 * chip values. */
void checkChipPeriods(SensorHostRuntimeState& state)
{
	std::vector<SensorHostRuntimeState::PeriodReport> reports;
	{
		std::lock_guard<std::mutex> lock(state.period_mutex);
		reports.swap(state.period_reports);
	}
	for (const auto& report : reports) {
		auto& sensor = state.sensors[report.index];
		if (report.kind != HAKO_SENSOR_PERIOD_ACCEL &&
			report.kind != HAKO_SENSOR_PERIOD_GYRO) {
			const char *part = report.kind == HAKO_SENSOR_PERIOD_PRESSURE ? "pressure" :
				report.kind == HAKO_SENSOR_PERIOD_MAG ? "magnetometer" : "unknown";
			std::cout << "INFO: hako_sensor_device: sensor " << sensor.name << " " << part
				<< ": chip every " << (static_cast<double>(report.period_ns) / 1000.0)
				<< " us; non-IMU period is informational and ignored" << std::endl;
			continue;
		}
		if (!sensor.imu) {
			std::cerr << "WARNING: hako_sensor_device: sensor " << sensor.name << " (" << sensor.type
				<< ") got an IMU chip's sample period; not checked" << std::endl;
			continue;
		}
		PeriodAdapterContext context{&sensor};
		const HakoSensorPeriodAdapterOps adapter{
			getAdapterPartPeriod, setAdapterPartPeriod,
			setAdapterSharedPeriod, &context
		};
		const HakoSensorPeriodCheck check{
			sensor.name.c_str(), state.physics_step_usec * 1000U,
			report.kind, report.period_ns
		};
		HakoSensorPeriodResult result{};
		hako_sensor_period_check(&sensor.chip_periods, &check,
			&adapter, &result);
		if (result.error) {
			std::cerr << "ERROR: hako_sensor_device: " << result.message << std::endl;
		}
		else {
			std::cout << "INFO: hako_sensor_device: " << result.message << std::endl;
		}
	}
}

/* A FLU vector in the FRD axes of the same sensor. */
void toFrd(const hakoniwa::sensor_adapter::Vector3& flu, double scale, float out[3])
{
	out[0] = static_cast<float>(flu.x * scale);
	out[1] = static_cast<float>(-flu.y * scale);
	out[2] = static_cast<float>(-flu.z * scale);
}

#ifdef HAKO_SENSOR_DEVICE_WITH_REFERENCE
HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(reference);
#endif
#ifdef HAKO_SENSOR_DEVICE_WITH_AIRSIM
HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(airsim);
#endif
/* the implementations built in by name (HAKO_SENSOR_DEVICE_IMPLEMENTATIONS) */
#ifdef HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST
#define HAKO_SENSOR_DEVICE_IMPLEMENTATION(name) HAKO_SENSOR_ADAPTER_DECLARE_IMPLEMENTATION(name);
HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST
#undef HAKO_SENSOR_DEVICE_IMPLEMENTATION
#endif
/* those of them that bring rays for a physics (hakoniwa-sensor-adapter's ray caster provider) */
#ifdef HAKO_SENSOR_DEVICE_RAYS_LIST
#define HAKO_SENSOR_DEVICE_RAYS(name) HAKO_RAY_CASTER_PROVIDER_DECLARE(name);
HAKO_SENSOR_DEVICE_RAYS_LIST
#undef HAKO_SENSOR_DEVICE_RAYS
#endif

/* The implementations a sensor instance may name: those built into this plugin, and the shared
 * libraries listed in the configuration, which are opened when an instance asks for them. */
bool registerImplementations(const std::string& path, host::ImplementationLoader& loader)
{
	std::vector<const hakoniwa::sensor_adapter::SensorAdapterImplementation *> built;
#ifdef HAKO_SENSOR_DEVICE_WITH_REFERENCE
	built.push_back(HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(reference)());
#endif
#ifdef HAKO_SENSOR_DEVICE_WITH_AIRSIM
	built.push_back(HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(airsim)());
#endif
#ifdef HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST
#define HAKO_SENSOR_DEVICE_IMPLEMENTATION(name) built.push_back(HAKO_SENSOR_ADAPTER_IMPLEMENTATION_ENTRY(name)());
	HAKO_SENSOR_DEVICE_IMPLEMENTATION_LIST
#undef HAKO_SENSOR_DEVICE_IMPLEMENTATION
#endif
	std::string error;
	for (const auto *implementation : built) {
		const hakoniwa::sensor_adapter::RayCasterProvider *rays = nullptr;
#ifdef HAKO_SENSOR_DEVICE_RAYS_LIST
#define HAKO_SENSOR_DEVICE_RAYS(id) \
		if (std::string(implementation->name) == #id) { \
			rays = HAKO_RAY_CASTER_PROVIDER_ENTRY(id)(); \
		}
		HAKO_SENSOR_DEVICE_RAYS_LIST
#undef HAKO_SENSOR_DEVICE_RAYS
#endif
		if (!loader.add_linked({implementation, rays, nullptr}, error)) {
			std::cerr << "ERROR: hako_sensor_device: " << error << std::endl;
			return false;
		}
	}
	if (!loader.add_config(path, error)) {
		std::cerr << "ERROR: hako_sensor_device: " << error << std::endl;
		return false;
	}
	return true;
}

/* A seed from the instance's name (32-bit FNV-1a, which every adapter takes), so each chip
 * has its own stream and a run repeats with the same configuration. */
uint64_t seedFromName(const std::string& name)
{
	uint32_t hash = 2166136261U;
	for (const unsigned char c : name) {
		hash = (hash ^ c) * 16777619U;
	}
	return hash;
}

}  // namespace

SensorHostRuntime::SensorHostRuntime()
	: state_(std::make_unique<SensorHostRuntimeState>())
{
}

SensorHostRuntime::~SensorHostRuntime() = default;

/* The sensor instances (docs/sensor-host.md, Configuration). The mount is written as
 * Hakoniwa Drone's (positionM in body FRD, orientationDeg); absent, at the origin. */
bool SensorHostRuntime::loadConfiguration(const std::string& path, bool with_lidars)
{
	auto& state = *state_;
	std::ifstream file(path);
	if (!file) {
		std::cerr << "ERROR: hako_sensor_device: can not read " << path << std::endl;
		return false;
	}
	const auto root = nlohmann::json::parse(file);
	if (!root.contains("sensors") || !root["sensors"].is_array()) {
		std::cerr << "ERROR: hako_sensor_device: " << path << ": sensors must be an array" << std::endl;
		return false;
	}
	state.implementations = host::ImplementationLoader();
	if (!registerImplementations(path, state.implementations)) {
		return false;
	}
	const std::filesystem::path base = std::filesystem::absolute(path).parent_path();
	for (const auto& entry : root["sensors"]) {
		SensorHostRuntimeState::SensorInstance sensor;
		sensor.name = entry.at("name").get<std::string>();
		sensor.type = entry.at("type").get<std::string>();
		sensor.implementation = entry.at("implementation").get<std::string>();
		const std::filesystem::path config = entry.at("config").get<std::string>();
		sensor.config_path = (config.is_absolute() ? config : base / config).lexically_normal().string();
		const bool is_lidar = sensor.type == "lidar";
		if (is_lidar && !with_lidars) {
			std::cerr << "ERROR: hako_sensor_device: " << path << ": " << sensor.name
				<< ": this library has no LiDAR (docs/physics-interface.md)" << std::endl;
			return false;
		}
		if (!is_lidar && sensor.type != "imu" && sensor.type != "mag" && sensor.type != "baro" && sensor.type != "gps") {
			std::cerr << "ERROR: hako_sensor_device: " << path << ": " << sensor.name
				<< ": type must be imu, mag, baro, gps or lidar" << std::endl;
			return false;
		}
		const auto is_same = [&sensor](const auto& other) { return other.name == sensor.name; };
		if (std::any_of(state.sensors.begin(), state.sensors.end(), is_same)
			|| std::any_of(state.lidars.begin(), state.lidars.end(), is_same)) {
			std::cerr << "ERROR: hako_sensor_device: " << path << ": " << sensor.name
				<< " is there twice" << std::endl;
			return false;
		}
		hakoniwa::sensor_adapter::Vector3 position{};
		double roll = 0.0, pitch = 0.0, yaw = 0.0;
		if (entry.contains("mount")) {
			const auto& mount = entry["mount"];
			if (mount.contains("positionM")) {
				const auto p = mount["positionM"].get<std::vector<double>>();
				if (p.size() != 3U) {
					std::cerr << "ERROR: hako_sensor_device: " << path << ": " << sensor.name
						<< ": mount.positionM must have 3 values" << std::endl;
					return false;
				}
				position = {p[0], p[1], p[2]};
			}
			if (mount.contains("orientationDeg")) {
				const auto& o = mount["orientationDeg"];
				roll = o.value("roll", 0.0);
				pitch = o.value("pitch", 0.0);
				yaw = o.value("yaw", 0.0);
			}
		}
		sensor.mount = host::mount_from_frd_rpy_deg(position, roll, pitch, yaw);
		std::cout << "INFO: hako_sensor_device: sensor " << sensor.name << " (" << sensor.type << ", "
			<< sensor.implementation << ", " << sensor.config_path << ") mounted at FRD ["
			<< position.x << ", " << position.y << ", " << position.z << "] m, roll " << roll
			<< " pitch " << pitch << " yaw " << yaw << " deg" << std::endl;
		if (is_lidar) {
			state.lidars.push_back({sensor.name, sensor.implementation, sensor.config_path,
				entry.value("body", std::string("vehicle")), sensor.mount, seedFromName(sensor.name)});
			continue;
		}
		state.sensors.push_back(std::move(sensor));
	}
	if (state.sensors.size() > 16U) {	/* HAKO_SENSOR_INSTANCE_MAX of the device model */
		std::cerr << "ERROR: hako_sensor_device: " << path << ": at most 16 sensors" << std::endl;
		return false;
	}
	return true;
}

const std::vector<SensorHostLidar>& SensorHostRuntime::lidars() const
{
	return state_->lidars;
}

const host::LoadedImplementation *SensorHostRuntime::implementation(const std::string& name, std::string& error)
{
	return state_->implementations.find(name, error);
}

/* The world of the airframe and every instance's adapter, with its sensor log when its
 * configuration asks for one (hakoniwa-sensor-adapter docs/spec/sensor-log.md). */
bool SensorHostRuntime::initialize(uint64_t physics_step_usec, const host::World& world)
{
	auto& state = *state_;
	state.physics_step_usec = physics_step_usec;
	state.world = world;
	if (state.sensors.empty()) {
		return true;
	}
	for (auto& sensor : state.sensors) {
		std::string error;
		const auto *found = state.implementations.find(sensor.implementation, error);
		if (found == nullptr) {
			std::cerr << "ERROR: hako_sensor_device: sensor " << sensor.name << ": " << error << std::endl;
			return false;
		}
		const auto *implementation = found->adapters;
		const auto setup = [&](auto& value) {
			value.config_path = sensor.config_path;
			value.vehicle_name = "aircraft0";
			value.vehicle_index = 0U;
			value.sensor_name = sensor.name;
			value.physics_step_ns = state.physics_step_usec * 1000U;
			value.has_random_seed = true;
			value.random_seed = seedFromName(sensor.name);
		};
		bool provided = true;
		if (sensor.type == "imu") {
			hakoniwa::sensor_adapter::ImuAdapterSetup value;
			setup(value);
			provided = implementation->create_imu != nullptr;
			if (provided) sensor.imu = host::create_logged_imu_sensor_adapter(value, error, implementation->create_imu);
		}
		else if (sensor.type == "mag") {
			hakoniwa::sensor_adapter::MagAdapterSetup value;
			setup(value);
			provided = implementation->create_mag != nullptr;
			if (provided) sensor.mag = host::create_logged_mag_sensor_adapter(value, error, implementation->create_mag);
		}
		else if (sensor.type == "baro") {
			hakoniwa::sensor_adapter::BaroAdapterSetup value;
			setup(value);
			provided = implementation->create_baro != nullptr;
			if (provided) sensor.baro = host::create_logged_baro_sensor_adapter(value, error, implementation->create_baro);
		}
		else {
			hakoniwa::sensor_adapter::GpsAdapterSetup value;
			setup(value);
			value.origin = state.world.origin;
			provided = implementation->create_gps != nullptr;
			if (provided) sensor.gps = host::create_logged_gps_sensor_adapter(value, error, implementation->create_gps);
		}
		if (!provided) {
			std::cerr << "ERROR: hako_sensor_device: sensor " << sensor.name << ": implementation "
				<< sensor.implementation << " has no " << sensor.type << " adapter" << std::endl;
			return false;
		}
		if (!sensor.imu && !sensor.mag && !sensor.baro && !sensor.gps) {
			std::cerr << "ERROR: hako_sensor_device: sensor " << sensor.name << ": " << error << std::endl;
			return false;
		}
	}
	std::cout << "INFO: hako_sensor_device: " << state.sensors.size()
		<< " sensor instances measure every physics step of " << state.physics_step_usec << " us" << std::endl;
	return true;
}

/* Every instance's adapter, one physics step: the truth at its mount from the motion
 * just captured, then its own errors and timing (docs/sensor-host.md, The pipeline). */
bool SensorHostRuntime::step(uint64_t time_ns, const host::RigidBodyMotion& motion,
	const host::ImuVibration& vibration)
{
	auto& state = *state_;
	if (state.sensors.empty()) {
		return true;
	}
	checkChipPeriods(state);
	std::string error;
	for (auto& sensor : state.sensors) {
		bool ok = true;
		if (sensor.imu) {
			ok = sensor.imu->step(host::imu_truth(time_ns, motion, sensor.mount, state.world,
				vibration), sensor.imu_out, error);
		}
		else if (sensor.mag) {
			ok = sensor.mag->step(host::mag_truth(time_ns, motion, sensor.mount, state.world),
				sensor.mag_out, error);
		}
		else if (sensor.baro) {
			ok = sensor.baro->step(host::baro_truth(time_ns, motion, sensor.mount, state.world),
				sensor.baro_out, error);
		}
		else if (sensor.gps) {
			ok = sensor.gps->step(host::gps_truth(time_ns, motion, sensor.mount, state.world),
				sensor.gps_out, error);
		}
		if (!ok) {
			std::cerr << "ERROR: hako_sensor_device: sensor " << sensor.name << ": " << error << std::endl;
			return false;
		}
	}
	state.host_step_count++;
	return true;
}

/* The instances' outputs now, in the units of the HIL sample of time hil_time_usec. */
void SensorHostRuntime::prepare(uint64_t hil_time_usec)
{
	auto& state = *state_;
	if (state.sensors.empty()) {
		return;
	}
	/* HIL time = host time + base: the adapters' times start at the first physics step */
	const uint64_t host_time_usec = state.host_step_count * state.physics_step_usec;
	const int64_t base_usec = static_cast<int64_t>(hil_time_usec) - static_cast<int64_t>(host_time_usec);
	state.prepared_values.assign(state.sensors.size(), SensorHostRuntimeState::InstanceValue{});
	for (std::size_t i = 0U; i < state.sensors.size(); ++i) {
		const auto& sensor = state.sensors[i];
		auto& value = state.prepared_values[i];
		value.sensor.time_usec = hil_time_usec;
		/* no thermal model: a die at the sea-level temperature */
		value.sensor.temperature = static_cast<float>(state.world.sea_level_temperature_c);
		if (sensor.imu) {
			toFrd(sensor.imu_out.accel.value, 1.0, value.sensor.acc);
			toFrd(sensor.imu_out.gyro.value, 1.0, value.sensor.gyro);
		}
		else if (sensor.mag) {
			toFrd(sensor.mag_out.value, 1.0e-5, value.sensor.mag);	/* nT to gauss */
		}
		else if (sensor.baro) {
			value.sensor.abs_pressure = static_cast<float>(sensor.baro_out.pressure_pa / 100.0);
			value.sensor.pressure_alt = static_cast<float>(sensor.baro_out.pressure_altitude_m);
			if (sensor.baro->capabilities().temperature) {
				value.sensor.temperature = static_cast<float>(sensor.baro_out.temperature_c);
			}
		}
		else if (sensor.gps && sensor.gps_out.fix_type != 0U) {
			const auto& out = sensor.gps_out;
			auto& gps = value.gps;
			gps.time_usec = static_cast<uint64_t>(static_cast<int64_t>(out.sample_time_ns / 1000U) + base_usec);
			gps.lat = static_cast<int32_t>(std::llround(out.position.latitude_deg * 1e7));
			gps.lon = static_cast<int32_t>(std::llround(out.position.longitude_deg * 1e7));
			/* mean sea level, as HIL_GPS */
			gps.alt = static_cast<int32_t>(std::llround((out.position.altitude_m - state.world.geoid_height_m) * 1000.0));
			const auto cm = [](double m) {
				return static_cast<uint16_t>(std::min(65535.0, std::max(0.0, std::round(m * 100.0))));
			};
			const auto cms = [](double mps) {
				return static_cast<int16_t>(std::min(32767.0, std::max(-32767.0, std::round(mps * 100.0))));
			};
			gps.eph = cm(out.horizontal_accuracy_m);
			gps.epv = cm(out.vertical_accuracy_m);
			gps.vel = cm(out.ground_speed_mps);
			gps.vn = cms(out.velocity_nwu.x);
			gps.ve = cms(-out.velocity_nwu.y);
			gps.vd = cms(-out.velocity_nwu.z);
			gps.cog = out.course_valid ? static_cast<uint16_t>(std::llround(out.course_deg * 100.0)) % 36000U : 65535U;
			/* an adapter without a receiver status gives no satellite count: a 3D fix as 10 */
			gps.satellites_visible = (out.satellites_visible != 0U) ? static_cast<uint8_t>(out.satellites_visible)
				: (out.fix_type >= 3U ? 10U : 0U);
			gps.fix_type = static_cast<uint8_t>(out.fix_type);
			value.has_gps = true;
		}
	}
}

void SensorHostRuntime::latch()
{
	state_->read_values = state_->prepared_values;
}

bool SensorHostRuntime::find(const char *name, const char **type, uint32_t *index) const
{
	if (name != nullptr && type != nullptr && index != nullptr) {
		for (std::size_t i = 0U; i < state_->sensors.size(); ++i) {
			if (state_->sensors[i].name == name) {
				*type = state_->sensors[i].type.c_str();
				*index = static_cast<uint32_t>(i);
				return true;
			}
		}
	}
	return false;
}

const char *SensorHostRuntime::type(uint32_t index) const
{
	return state_->sensors.at(index).type.c_str();
}

bool SensorHostRuntime::read(uint32_t index, HakoSensorSample *sensor, HakoGpsSample *gps,
	bool *has_gps) const
{
	if (sensor == nullptr || gps == nullptr || has_gps == nullptr
		|| index >= state_->read_values.size()) {
		return false;
	}
	const auto& value = state_->read_values[index];
	*sensor = value.sensor;
	*gps = value.gps;
	*has_gps = value.has_gps;
	return true;
}

bool SensorHostRuntime::reportPeriod(uint32_t index, uint32_t kind, uint64_t period_ns)
{
	if (index >= state_->sensors.size()) {
		return false;
	}
	std::lock_guard<std::mutex> lock(state_->period_mutex);
	state_->period_reports.push_back({index, kind, period_ns});
	return true;
}

bool SensorHostRuntime::empty() const
{
	return state_->sensors.empty();
}

void SensorHostRuntime::cleanup()
{
	state_->period_reports.clear();
	state_->read_values.clear();
	state_->prepared_values.clear();
	state_->sensors.clear();
	state_->lidars.clear();
}
