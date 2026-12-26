/*
 * The physics of Hakoniwa Drone (MuJoCo) as an IPhysics (hako_physics.hpp). Only the physics is used: IAirCraft::run
 * goes one step on, and get_drone_dynamics tells the true motion. The aircraft's own sensors and its MAVLink service
 * are not used.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_physics.hpp"

#include "service.hpp"

#include <array>
#include <cmath>
#include <exception>
#include <filesystem>
#include <vector>

#ifndef _WIN32
/* MuJoCo's world of an aircraft, as aircraft.hpp of Hakoniwa Drone declares it. Here it is only handed on, so MuJoCo's
 * headers, which the Drone release does not bring, are not needed. */
struct mjModel_;
struct mjData_;
extern "C" int mj_version(void);
namespace hako::aircraft::mujoco {
extern mjModel_ *getMuJoCoModel(int index);
extern mjData_ *getMuJoCoData(int index);
}
#endif

namespace {

using namespace hako::sensor_device;
namespace sa = hakoniwa::sensor_adapter;
using hako::aircraft::IAirCraft;
using hako::aircraft::IAirCraftContainer;
using hako::config::DroneConfigManager;

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

/* NED to NWU, and FRD to FLU */
sa::Vector3 flip(double x, double y, double z)
{
	return {x, -y, -z};
}

class HakoniwaDronePhysics final : public IPhysics {
public:
	bool open(const std::string& config_path, std::uint64_t step_ns, std::string& error)
	{
		const bool loaded = std::filesystem::is_directory(config_path)
			? (config_.loadConfigsFromDirectory(config_path), true) : config_.loadConfigFromFile(config_path);
		if (!loaded || config_.getConfigCount() != 1) {
			error = config_path + ": one aircraft is needed";
			return false;
		}
		auto& config = config_.getConfig(0U);
		if (config.getSimSensorModels()) {
			error = config_path + ": simulation.sensorModels must be false: the sensors are not the aircraft's";
			return false;
		}
		if (step_ns != 0U) {
			config.setSimTimeStep(static_cast<double>(step_ns) / 1.0e9);
		}
		const double step_usec = config.getSimTimeStep() * 1.0e6;
		const auto usec = static_cast<std::uint64_t>(std::llround(step_usec));
		if (usec == 0U || std::fabs(step_usec - static_cast<double>(usec)) > 1.0e-6) {
			error = config_path + ": simulation.timeStep must be whole microseconds";
			return false;
		}
		step_ns_ = usec * 1000U;
		environment_.origin = {config.getSimLatitude(), config.getSimLongitude(), config.getSimAltitude()};
		const auto field = config.getSimMagneticField();
		environment_.geomagnetic_field = {field.intensity_nT, field.declination_deg, field.inclination_deg};
		container_ = IAirCraftContainer::create();
		container_->createAirCrafts(config_);
		aircraft_ = container_->getAirCraft(0U);
		if (aircraft_ == nullptr) {
			error = config_path + ": the aircraft was not made";
			return false;
		}
		aircraft_->set_delta_time_usec(usec);
		aircraft_->reset();
		return true;
	}

	std::uint64_t step_ns() const override { return step_ns_; }
	const sa::host::World& environment() const override { return environment_; }

	bool find_body(const std::string& name, BodyId& id) override
	{
		id = 0U;
		return name == "vehicle";
	}

	/* motor0, motor1, ... in the order of the airframe's rotors */
	bool find_motor(const std::string& name, MotorId& id) const override
	{
		for (std::size_t i = 0U; i < aircraft_->get_rotor_count(); i++) {
			if (name == "motor" + std::to_string(i)) {
				id = static_cast<MotorId>(i);
				return true;
			}
		}
		return false;
	}

	void command(MotorId id, double value) override
	{
		input_.controls[id] = value;
	}

	bool step(std::string& error) override
	{
		try {
			aircraft_->run(input_);
			return ray_world_ == nullptr || ray_world_->begin_step(error);
		}
		catch (const std::exception& e) {
			error = e.what();
			return false;
		}
	}

	/* The world acceleration, not get_acc_body_frame (that is d(v_body)/dt, without w x v). */
	void body_motion(BodyId, sa::host::RigidBodyMotion& motion) const override
	{
		auto& dynamics = aircraft_->get_drone_dynamics();
		const auto position = dynamics.get_pos();
		const auto velocity = dynamics.get_vel();
		const auto acceleration = dynamics.get_acc();
		const auto angle = dynamics.get_angle();
		const auto rate = dynamics.get_angular_vel_body_frame();
		const auto alpha = dynamics.get_angular_acc_body_frame();
		motion.position_nwu = flip(position.data.x, position.data.y, position.data.z);
		motion.velocity_nwu = flip(velocity.data.x, velocity.data.y, velocity.data.z);
		motion.linear_acceleration_nwu = flip(acceleration.data.x, acceleration.data.y, acceleration.data.z);
		motion.angular_velocity_body = flip(rate.data.x, rate.data.y, rate.data.z);
		motion.angular_acceleration_body = flip(alpha.data.x, alpha.data.y, alpha.data.z);
		motion.orientation_world_to_body = sa::host::mount_from_rpy_deg({}, angle.data.x * kRadToDeg,
			-angle.data.y * kRadToDeg, -angle.data.z * kRadToDeg).orientation_body_to_sensor;
	}

	bool motor_state(MotorId id, MotorState& state) const override
	{
		hako::aircraft::RotorStatusType rotor{};
		if (!aircraft_->get_rotor_status(id, rotor)) {
			return false;
		}
		state.command = rotor.duty;
		state.speed_rad_s = rotor.rad_per_sec;
		state.has_current = rotor.has_current;
		state.current_a = rotor.current;
		state.voltage_v = rotor.voltage;
		return true;
	}

	bool vibration(BodyId, sa::host::ImuVibration& vibration) const override
	{
		std::array<double, 3> acceleration{};
		std::array<double, 3> rate{};
		if (!aircraft_->get_rotor_vibration(acceleration, rate)) {
			return false;
		}
		vibration.acceleration_body = flip(acceleration[0], acceleration[1], acceleration[2]);
		vibration.angular_velocity_body = flip(rate[0], rate[1], rate[2]);
		return true;
	}

	/*
	 * This physics casts no ray itself: it hands MuJoCo's world to the rays that the LiDAR's implementation brings
	 * (hakoniwa-sensor-adapter, RayCastPhysics::kMujoco).
	 */
	std::unique_ptr<sa::IRayCaster> create_ray_caster(BodyId, const sa::host::MountPose& mount,
		const sa::RayCasterProvider *provider, std::string& error) override
	{
		if (provider == nullptr || provider->create_world == nullptr) {
			error = "the implementation of this LiDAR brings no rays, which a LiDAR in Hakoniwa Drone's world needs";
			return nullptr;
		}
		if (ray_provider_ != nullptr && ray_provider_ != provider) {
			error = "all LiDARs of Hakoniwa Drone's world must be of one implementation";
			return nullptr;
		}
		if (ray_world_ == nullptr && !handOverWorld(*provider, error)) {
			return nullptr;
		}
		hako::config::MuJoCoParameters model;
		config_.getConfig(0U).getCompDroneDynamicsMuJoCoParameters(model);
		const sa::Quaternion& q = mount.orientation_body_to_sensor;
		sa::RayCasterMount at;
		at.body = model.modelName;
		at.position_m = {mount.position_body_m.x, mount.position_body_m.y, mount.position_body_m.z};
		at.orientation_wxyz = {q.w, -q.x, -q.y, -q.z};		/* the sensor's axes in the body's */
		return ray_world_->create_caster(at, error);
	}

private:
	bool handOverWorld(const sa::RayCasterProvider& provider, std::string& error)
	{
#ifdef _WIN32
		(void)provider;
		error = "Hakoniwa Drone's world is not handed to a LiDAR on Windows yet";
		return false;
#else
		sa::RayCastWorldSetup setup;
		setup.physics = sa::RayCastPhysics::kMujoco;
		setup.physics_version = static_cast<std::uint32_t>(mj_version());
		setup.model = hako::aircraft::mujoco::getMuJoCoModel(0);
		setup.data = hako::aircraft::mujoco::getMuJoCoData(0);
		setup.threads = 1U;		/* the machines have the others */
		if (setup.model == nullptr || setup.data == nullptr) {
			error = "only an airframe with MuJoCo's physics has a world for a LiDAR";
			return false;
		}
		ray_world_ = provider.create_world(setup, error);
		ray_provider_ = &provider;
		return ray_world_ != nullptr;
#endif
	}

	DroneConfigManager config_;
	std::shared_ptr<IAirCraftContainer> container_;
	std::shared_ptr<IAirCraft> aircraft_;
	const sa::RayCasterProvider *ray_provider_{nullptr};
	std::unique_ptr<sa::IRayCastWorld> ray_world_;	/* goes before the aircraft, whose world it reads */
	hako::aircraft::AircraftInputType input_{};
	sa::host::World environment_{};
	std::uint64_t step_ns_{0U};
};

std::unique_ptr<IPhysics> create(const PhysicsSetup& setup, std::string& error)
{
	auto physics = std::make_unique<HakoniwaDronePhysics>();
	if (!physics->open(setup.config_path, setup.step_ns, error)) {
		return nullptr;
	}
	return physics;
}

}  // namespace

const PhysicsImplementation& hako::sensor_device::hako_physics_implementation()
{
	static const PhysicsImplementation implementation{"Hakoniwa Drone", &create};
	return implementation;
}
