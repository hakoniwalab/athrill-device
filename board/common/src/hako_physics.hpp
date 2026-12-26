/*
 * The physics behind the sensor device: it takes the motors' commands, goes one step on, and tells the true motion.
 * It knows no sensor. Each physics implements this with functions of its own; hako_sensor_device_link_physics.cpp
 * does the rest, the same for all of them (docs/physics-interface.md).
 *
 * Axes and units are hakoniwa-sensor-adapter's: the world is NWU, a body FLU, in SI units.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef HAKO_PHYSICS_HPP
#define HAKO_PHYSICS_HPP

#include "hakoniwa/sensor_adapter/host/sensor_host.hpp"
#include "hakoniwa/sensor_adapter/range_image_sensor_adapter.hpp"
#include "hakoniwa/sensor_adapter/ray_caster_provider.hpp"

#include <cstdint>
#include <memory>
#include <string>

namespace hako::sensor_device {

using BodyId = std::uint32_t;
using MotorId = std::uint32_t;

struct MotorState {
	double command{0.0};		/* that the last step ran with, 0 to 1 */
	double speed_rad_s{0.0};
	double voltage_v{0.0};
	double current_a{0.0};
	bool has_current{false};
};

class IPhysics {
public:
	virtual ~IPhysics() = default;

	virtual std::uint64_t step_ns() const = 0;
	/* Gravity, the magnetic field, and the origin of latitude and longitude */
	virtual const hakoniwa::sensor_adapter::host::World& environment() const = 0;

	/* False when there is none of this name. The motion of a body that was found is told from then on. */
	virtual bool find_body(const std::string& name, BodyId& id) = 0;
	virtual bool find_motor(const std::string& name, MotorId& id) const = 0;

	/* The command from now on, 0 to 1: the next step uses it. */
	virtual void command(MotorId id, double value) = 0;
	/* One step of every body. False is final: no step comes after it, and error tells why. */
	virtual bool step(std::string& error) = 0;

	/* As the last step left them. False: this physics has no such value. It never makes one up. */
	virtual void body_motion(BodyId id, hakoniwa::sensor_adapter::host::RigidBodyMotion& motion) const = 0;
	virtual bool vibration(BodyId id, hakoniwa::sensor_adapter::host::ImuVibration& vibration) const = 0;
	virtual bool motor_state(MotorId id, MotorState& state) const = 0;

	/*
	 * Casts rays from a sensor on a body, into the world as the last step left it, and gives the true distances.
	 * A cast does not move anything and takes no time. The physics must outlive the caster.
	 * provider: the rays of rays_implementation(), else those that the LiDAR's implementation has, or nullptr. A physics
	 * hands its world to them when they are for its engine.
	 */
	/* The implementation of sensors that has the rays for this physics' world, or nullptr: the LiDAR's own. */
	virtual const char *rays_implementation() const { return nullptr; }
	virtual std::unique_ptr<hakoniwa::sensor_adapter::IRayCaster> create_ray_caster(BodyId,
		const hakoniwa::sensor_adapter::host::MountPose&, const hakoniwa::sensor_adapter::RayCasterProvider *,
		std::string& error)
	{
		error = "this physics casts no rays";
		return nullptr;
	}
};

struct PhysicsSetup {
	std::string config_path;
	std::uint64_t step_ns{0U};	/* 0: the step of the configuration */
	bool casts_rays{false};		/* there will be ray casters: a world may have to be made for them */
};

/* The one physics of a plugin, which defines hako_physics_implementation. */
struct PhysicsImplementation {
	const char *name;
	/* nullptr on a failure, and error tells why. */
	std::unique_ptr<IPhysics> (*create)(const PhysicsSetup& setup, std::string& error);
};

const PhysicsImplementation& hako_physics_implementation();

}  // namespace hako::sensor_device

#endif
