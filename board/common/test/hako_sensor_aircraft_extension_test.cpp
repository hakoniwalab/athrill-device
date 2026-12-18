/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "hako_sensor_device_aircraft_extension.hpp"
#include "hako_sensor_device_link.h"
extern "C" HakoSensorLink *hako_sensor_device_model_link(void *instance);
#include "aircraft/iaircraft.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

extern "C" const AthrillDevicePlugin athrill_device_plugin_v1;

namespace {

using hako::sensor_device::AircraftExtension;
using hako::sensor_device::AircraftExtensionContext;

constexpr uint64_t clocks_per_usec = 32;
constexpr uint64_t first_sample = 6000;
constexpr uint64_t period = 4000;

void check(bool value, const char *message)
{
	if (!value) {
		throw std::runtime_error(message);
	}
}

struct Host {
	const char *airframe;
	const char *worker;
	bool reject{false};
	bool destroyed{false};
	uint64_t calls{0};
};

Host *fixture_host;

class Fixture final : public AircraftExtension {
public:
	explicit Fixture(const AircraftExtensionContext& context)
		: aircraft_(context.aircraft), host_(*fixture_host)
	{
		check(context.physics_step_usec == period && context.sensor_period_usec == period, "unexpected periods");
		const char *value = context.host_value(context.host_context, "EXTENSION_TEST");
		check(value != nullptr && std::strcmp(value, "enabled") == 0, "configuration lookup failed");
		check(context.host_value(context.host_context, "ABSENT_KEY") == nullptr, "missing key returned a value");
		if (host_.reject) {
			throw std::runtime_error("fixture refused creation");
		}
	}

	~Fixture() override
	{
		host_.destroyed = aircraft_.get_rotor_count() == 4 &&
			aircraft_.get_simulation_time_usec() == first_aircraft_time_ + 2 * period;
	}

	std::optional<uint64_t> before_actuator(uint64_t time_usec, HakoCpp_Disturbance& disturbance) override
	{
		const auto call = host_.calls++;
		check(time_usec == first_sample + call * period, "extension called away from a sample");
		const auto velocity = aircraft_.get_drone_dynamics().get_vel().data;
		hako::aircraft::RotorStatusType rotor{};
		check(aircraft_.get_rotor_status(0, rotor), "test aircraft has no rotor state");
		if (call == 0) {
			check(rotor.duty == 0, "first command was delivered before the extension");
			check(disturbance.d_user_custom.empty() && disturbance.d_wind.value.x == 0 &&
				disturbance.d_wind.value.y == 0 && disturbance.d_wind.value.z == 0 &&
				std::abs(velocity.x) < 1e-6 && std::abs(velocity.y) < 1e-6,
				"the first step did not see a zero disturbance");
			disturbance.d_wind.value = {1.0, 2.0, -3.0};
			disturbance.d_user_custom.resize(2);
			disturbance.d_user_custom[1].data = {0.5, 1, 1, 1};
			first_aircraft_time_ = aircraft_.get_simulation_time_usec();
			return time_usec + period / 2;
		}
		check(aircraft_.get_simulation_time_usec() == first_aircraft_time_ + call * period, "unexpected physics step");
		check(velocity.x > 0.0001 && velocity.y < -0.0001,
			"the next step did not see the wind");
		const double command = call == 1 ? 0.75 : 0.5;
		check(std::abs(rotor.duty - command * 0.5) < 1e-6, "unexpected actuator order or rotor duty");
		if (call == 2) {
			throw std::runtime_error("fixture refused sample");
		}
		return time_usec;	/* a deadline at the current sample has already passed */
	}

private:
	hako::aircraft::IAirCraft& aircraft_;
	Host& host_;
	uint64_t first_aircraft_time_{0};
};

sint32 host_value(void *context, const char *key, const char **value)
{
	const auto& host = *static_cast<Host *>(context);
	if (std::strcmp(key, "HAKO_AIRCRAFT_CONFIG_PATH") == 0) {
		*value = host.airframe;
	} else if (std::strcmp(key, "HAKO_AIRCRAFT_WORKER") == 0) {
		*value = host.worker;
	} else if (std::strcmp(key, "HAKO_AIRCRAFT_PHYSICS_STEP_USEC") == 0) {
		*value = "4000";
	} else if (std::strcmp(key, "EXTENSION_TEST") == 0) {
		*value = "enabled";
	} else {
		return -1;
	}
	return 0;
}

void run(const char *airframe, const char *worker)
{
	Host host{airframe, worker};
	fixture_host = &host;
	AthrillDeviceTargetOps target{};
	target.host_value = host_value;
	target.time_frequency_hz = [](void *) -> uint64 { return clocks_per_usec * 1000000; };
	const AthrillDeviceCreateArgs args{&target, &host, nullptr};
	const auto& ops = *athrill_device_plugin_v1.models[0].ops;
	void *instance = nullptr;
	host.reject = true;
	check(ops.create(&args, &instance) == -1 && instance == nullptr, "creation failure was not propagated");
	host.reject = false;
	check(ops.create(&args, &instance) == 0, "device creation failed");
	std::unique_ptr<void, decltype(ops.destroy)> device(instance, ops.destroy);
	check(ops.reset(instance) == 0, "reset failed");

	AthrillDeviceTickResult result{};
	float command = 0.75;
	check(ops.values->actuator_output(instance, &command, 1) == 0, "first command failed");
	check(ops.tick(instance, first_sample * clocks_per_usec, &result) == 0 && host.calls == 1 &&
		result.next_event_interval == period / 2 * clocks_per_usec, "earlier extension deadline was not reported");
	check(ops.tick(instance, (first_sample + period / 2) * clocks_per_usec, &result) == 0 && host.calls == 1 &&
		result.next_event_interval == period / 2 * clocks_per_usec, "between-sample deadline blocked the next sample");

	command = 0.5;
	check(ops.values->actuator_output(instance, &command, 1) == 0, "second command failed");
	check(ops.tick(instance, (first_sample + period) * clocks_per_usec, &result) == 0 && host.calls == 2 &&
		result.next_event_interval == period * clocks_per_usec, "deadline at the sample was not ignored");
	check(ops.tick(instance, (first_sample + 2 * period) * clocks_per_usec, &result) == -1 && host.calls == 3,
		"extension failure did not fail the tick");
	const char *reason = nullptr;
	check(hako_sensor_link_state(hako_sensor_device_model_link(instance), &reason) == HAKO_SENSOR_LINK_FAILED &&
		reason != nullptr && std::strcmp(reason, "fixture refused sample") == 0, "link did not retain the failure reason");
	device.reset();
	check(host.destroyed, "extension was not destroyed with a live aircraft");
}

}

std::unique_ptr<AircraftExtension>
HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_ENTRY(fixture)(const AircraftExtensionContext& context)
{
	return std::make_unique<Fixture>(context);
}

int main(int argc, char **argv)
{
	if (argc != 3 || (std::strcmp(argv[2], "0") != 0 && std::strcmp(argv[2], "1") != 0)) {
		std::fprintf(stderr, "usage: %s AIRFRAME_PATH WORKER (0 or 1)\n", argv[0]);
		return 2;
	}
	const auto *worker = argv[2];
	try {
		run(argv[1], worker);
		std::printf("aircraft extension: HAKO_AIRCRAFT_WORKER=%s passed\n", worker);
	}
	catch (const std::exception& error) {
		std::fprintf(stderr, "aircraft extension: HAKO_AIRCRAFT_WORKER=%s: %s\n", worker, error.what());
		return 1;
	}
}
