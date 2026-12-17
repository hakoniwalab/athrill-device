/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#pragma once

#include "hako_msgs/pdu_cpptype_Disturbance.hpp"

#include <cstdint>
#include <memory>
#include <optional>

namespace hako::aircraft {
class IAirCraft;
}

namespace hako::sensor_device {

struct AircraftExtensionContext {
	aircraft::IAirCraft& aircraft;
	uint64_t physics_step_usec;
	uint64_t sensor_period_usec;
	/* Device configuration, or nullptr for a missing key. Copy values to keep them. */
	const char *(*host_value)(void *context, const char *key);
	void *host_context;
};

class AircraftExtension {
public:
	virtual ~AircraftExtension() = default;

	/* Runs on the device thread with the aircraft idle, before it gets the motor command.
	 * time_usec is the sample time on the device clock. The zero-initialized disturbance
	 * persists between calls. Return an absolute future time on that clock, or std::nullopt.
	 * The device calls this only at a sample. An exception ends the run. */
	virtual std::optional<uint64_t> before_actuator(uint64_t time_usec,
		HakoCpp_Disturbance& disturbance) = 0;
};

}

/* Define a factory with this name, taking const AircraftExtensionContext& and returning
 * std::unique_ptr<AircraftExtension>. The aircraft outlives the extension. */
#define HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_ENTRY(name) hako_sensor_device_aircraft_extension_##name
