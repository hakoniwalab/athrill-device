#ifndef HAKO_SENSOR_HOST_RUNTIME_HPP
#define HAKO_SENSOR_HOST_RUNTIME_HPP

#include "hako_sensor_device_link.h"

#include "hakoniwa/sensor_adapter/host/sensor_host.hpp"
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

struct SensorHostRuntimeState;

/* A sensor of type "lidar" in the configuration; hako_lidar_host.hpp makes it */
struct SensorHostLidar {
	std::string name;
	std::string implementation;
	std::string config_path;	/* absolute */
	std::string body;		/* that carries it */
	hakoniwa::sensor_adapter::host::MountPose mount;
	uint64_t seed;
};

class SensorHostRuntime {
public:
	SensorHostRuntime();
	~SensorHostRuntime();

	SensorHostRuntime(const SensorHostRuntime&) = delete;
	SensorHostRuntime& operator=(const SensorHostRuntime&) = delete;

	/* with_lidars false: a LiDAR in the configuration is refused */
	bool loadConfiguration(const std::string& path, bool with_lidars = false);
	const std::vector<SensorHostLidar>& lidars() const;
	/* The implementation of this name, opened if need be; nullptr with the reason in error */
	const hakoniwa::sensor_adapter::SensorAdapterImplementation *implementation(const std::string& name,
		std::string& error);
	bool initialize(uint64_t physics_step_usec,
		const hakoniwa::sensor_adapter::host::World& world);
	bool step(uint64_t time_ns,
		const hakoniwa::sensor_adapter::host::RigidBodyMotion& motion,
		const hakoniwa::sensor_adapter::host::ImuVibration& vibration);
	void prepare(uint64_t sample_time_usec);
	void latch();
	bool find(const char *name, const char **type, uint32_t *index) const;
	/* The type of the instance that read takes */
	const char *type(uint32_t index) const;
	bool read(uint32_t index, HakoSensorSample *sensor, HakoGpsSample *gps,
		bool *has_gps) const;
	bool reportPeriod(uint32_t index, uint32_t kind, uint64_t period_ns);
	bool empty() const;
	void cleanup();

private:
	std::unique_ptr<SensorHostRuntimeState> state_;
};

#endif
