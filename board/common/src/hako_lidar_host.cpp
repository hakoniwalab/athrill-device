/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_lidar_host.hpp"

#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <algorithm>
#include <array>
#include <iostream>
#include <map>
#include <mutex>

namespace {

namespace sa = hakoniwa::sensor_adapter;
using namespace hako::sensor_device;

constexpr std::uint32_t MAX_RAYS = 65536U;	/* of one scan */

/* The last scans of every open LiDAR, by its name */
class ScanHistory {
public:
	void open(const std::string& name)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		lidars_[name] = Scans{};
	}
	void close(const std::string& name)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		lidars_.erase(name);
	}
	bool has(const char *name)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		return name != nullptr && lidars_.count(name) != 0U;
	}
	void add(const std::string& name, const sa::LidarScan& from)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		Scans& scans = lidars_.at(name);
		Entry& entry = scans.last[scans.next % scans.last.size()];
		entry.scan = HakoRangeScan{};
		entry.scan.sequence = scans.next++;
		entry.scan.sample_time_ns = from.sample_time_ns;
		entry.scan.horizontal_count = from.horizontal_count;
		entry.scan.vertical_count = from.vertical_count;
		entry.scan.angle_min = static_cast<float>(from.angle_min);
		entry.scan.angle_increment = static_cast<float>(from.angle_increment);
		entry.scan.vertical_angle_min = static_cast<float>(from.vertical_angle_min);
		entry.scan.vertical_angle_increment = static_cast<float>(from.vertical_angle_increment);
		entry.scan.range_min = static_cast<float>(from.range_min);
		entry.scan.range_max = static_cast<float>(from.range_max);
		entry.ranges.assign(from.ranges, from.ranges + from.horizontal_count * from.vertical_count);
	}
	int read(const char *name, std::uint64_t sequence, HakoRangeScan *scan, float *ranges, std::uint32_t capacity)
	{
		const std::lock_guard<std::mutex> lock(mutex_);
		if (name == nullptr || scan == nullptr || ranges == nullptr) {
			return -1;
		}
		const auto found = lidars_.find(name);
		if (found == lidars_.end() || sequence + found->second.last.size() < found->second.next) {
			return -1;
		}
		if (sequence >= found->second.next) {
			return 0;
		}
		const Entry& entry = found->second.last[sequence % found->second.last.size()];
		if (entry.ranges.size() > capacity) {
			return -1;
		}
		*scan = entry.scan;
		std::copy(entry.ranges.begin(), entry.ranges.end(), ranges);
		return 1;
	}

private:
	struct Entry {
		HakoRangeScan scan{};
		std::vector<float> ranges;
	};
	struct Scans {
		std::array<Entry, 16> last{};
		std::uint64_t next{0U};
	};

	std::mutex mutex_;
	std::map<std::string, Scans> lidars_;
};

ScanHistory history;

sa::Quaternion inverse(const sa::Quaternion& q)
{
	return {q.w, -q.x, -q.y, -q.z};
}

sa::Quaternion multiply(const sa::Quaternion& a, const sa::Quaternion& b)
{
	return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
		a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

/* Where the sensor is and looks, from the motion of the body that carries it */
sa::SensorPoseTruth poseTruth(std::uint64_t time_ns, const sa::host::RigidBodyMotion& motion,
	const sa::host::MountPose& mount)
{
	const sa::Quaternion& to_body = motion.orientation_world_to_body;
	const sa::Vector3& p = mount.position_body_m;
	const sa::Quaternion offset = multiply(multiply(inverse(to_body), {0.0, p.x, p.y, p.z}), to_body);
	sa::SensorPoseTruth truth;
	truth.sim_time_ns = time_ns;
	truth.position_world = {motion.position_nwu.x + offset.x, motion.position_nwu.y + offset.y,
		motion.position_nwu.z + offset.z};
	truth.orientation_world_to_sensor = multiply(mount.orientation_body_to_sensor, to_body);
	return truth;
}

}  // namespace

struct LidarHost::Lidar {
	~Lidar() { history.close(name); }

	std::string name;
	BodyId body{0U};
	sa::host::MountPose mount{};
	std::unique_ptr<sa::IRayCaster> caster;		/* the adapter uses it: it goes last */
	std::unique_ptr<sa::ILidarSensorAdapter> adapter;
};

LidarHost::LidarHost() = default;
LidarHost::~LidarHost() = default;

bool LidarHost::open(SensorHostRuntime& sensors, IPhysics& physics, std::string& error)
{
	physics_ = &physics;
	for (const SensorHostLidar& config : sensors.lidars()) {
		auto lidar = std::make_unique<Lidar>();
		std::string why;
		lidar->name = config.name;
		lidar->mount = config.mount;
		error = "sensor " + config.name + ": ";
		if (!physics.find_body(config.body, lidar->body)) {
			error += "the physics has no body \"" + config.body + "\"";
			return false;
		}
		const auto *implementation = sensors.implementation(config.implementation, why);
		if (implementation == nullptr) {
			error += why;
			return false;
		}
		if (implementation->adapters->create_lidar == nullptr) {
			error += "implementation " + config.implementation + " has no lidar adapter";
			return false;
		}
		const sa::RayCasterProvider *rays = implementation->ray_caster;
		if (physics.rays_implementation() != nullptr) {
			const auto *with_rays = sensors.implementation(physics.rays_implementation(), why);
			if (with_rays == nullptr || with_rays->ray_caster == nullptr) {
				error += std::string("the physics takes its rays from the implementation \"") + physics.rays_implementation()
					+ "\": " + (with_rays == nullptr ? why : "it has none in this build");
				return false;
			}
			rays = with_rays->ray_caster;
		}
		lidar->caster = physics.create_ray_caster(lidar->body, lidar->mount, rays, why);
		if (!lidar->caster) {
			error += why;
			return false;
		}
		sa::LidarAdapterSetup setup;
		setup.config_path = config.config_path;
		setup.vehicle_name = "aircraft0";
		setup.sensor_name = config.name;
		setup.physics_step_ns = physics.step_ns();
		setup.has_random_seed = true;
		setup.random_seed = config.seed;
		setup.ray_caster = lidar->caster.get();
		lidar->adapter = implementation->adapters->create_lidar(setup, why);
		if (!lidar->adapter) {
			error += why;
			return false;
		}
		history.open(lidar->name);
		lidars_.push_back(std::move(lidar));
	}
	error.clear();
	/* The adapters count the time from 0, where the vehicle has not moved yet. */
	return lidars_.empty() || step(0U, error);
}

bool LidarHost::step(std::uint64_t time_ns, std::string& error)
{
	for (const auto& lidar : lidars_) {
		sa::host::RigidBodyMotion motion{};
		sa::LidarScan scan{};
		std::string why;
		physics_->body_motion(lidar->body, motion);
		if (!lidar->adapter->step(poseTruth(time_ns, motion, lidar->mount), scan, why)) {
			error = "sensor " + lidar->name + ": " + why;
			return false;
		}
		if (static_cast<std::uint64_t>(scan.horizontal_count) * scan.vertical_count > MAX_RAYS) {
			error = "sensor " + lidar->name + ": a scan has at most " + std::to_string(MAX_RAYS) + " rays";
			return false;
		}
		/* the first scan that the machines get is the first one that ends after the start */
		if (scan.updated && time_ns != 0U) {
			history.add(lidar->name, scan);
		}
	}
	return true;
}

bool hako_lidar_has_scans(const char *name)
{
	return history.has(name);
}

int hako_lidar_read_scan(const char *name, std::uint64_t sequence, HakoRangeScan *scan, float *ranges, std::uint32_t capacity)
{
	return history.read(name, sequence, scan, ranges, capacity);
}
