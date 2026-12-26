/*
 * The LiDARs of the world: adapters of hakoniwa-sensor-adapter that cast their rays with the physics (IPhysics), and
 * the last scans of each, which any machine of the process may read.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef HAKO_LIDAR_HOST_HPP
#define HAKO_LIDAR_HOST_HPP

#include "hako_physics.hpp"
#include "hako_sensor_device_link.h"
#include "hako_sensor_host_runtime.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class LidarHost {
public:
	LidarHost();
	~LidarHost();

	LidarHost(const LidarHost&) = delete;
	LidarHost& operator=(const LidarHost&) = delete;

	/* The LiDARs of the sensors' configuration. The physics must outlive them. */
	bool open(SensorHostRuntime& sensors, hako::sensor_device::IPhysics& physics, std::string& error);
	/* After each step of the physics, with the time at its end */
	bool step(std::uint64_t time_ns, std::string& error);

private:
	struct Lidar;
	std::vector<std::unique_ptr<Lidar>> lidars_;
	hako::sensor_device::IPhysics *physics_{nullptr};
};

/* For any thread, also while no LiDAR is open (hako_sensor_device_link.h) */
bool hako_lidar_has_scans(const char *name);
int hako_lidar_read_scan(const char *name, std::uint64_t sequence, HakoRangeScan *scan, float *ranges, std::uint32_t capacity);

#endif
