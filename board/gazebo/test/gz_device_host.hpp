/*
 * The least of a machine that the tests of the built Gazebo sensor device need.
 * SPDX-License-Identifier: MIT
 */
#ifndef GZ_DEVICE_HOST_HPP
#define GZ_DEVICE_HOST_HPP

#include "athrill_device_if.h"

#include <dlfcn.h>

#include <cstdio>
#include <map>
#include <string>

namespace {

constexpr uint64 clocks_per_usec = 216;

using Settings = std::map<std::string, std::string>;

int failures;

void check(bool value, const char *what)
{
	std::printf("%s: %s\n", value ? "ok" : "FAILED", what);
	if (!value) {
		failures++;
	}
}

sint32 host_value(void *target, const char *key, const char **value)
{
	const Settings& settings = *static_cast<Settings *>(target);
	const auto found = settings.find(key);
	if (found == settings.end()) {
		return -1;
	}
	*value = found->second.c_str();
	return 0;
}

uint64 time_frequency_hz(void *)
{
	return clocks_per_usec * 1000000U;
}

/* The device takes samples: every tick up to the end succeeds. */
bool runs(const AthrillDeviceModelOps& ops, void *instance, uint64 begin_usec, uint64 end_usec)
{
	for (uint64 time_usec = begin_usec; time_usec < end_usec; time_usec += 500U) {
		AthrillDeviceTickResult result{};
		if (ops.tick(instance, time_usec * clocks_per_usec, &result) != 0) {
			return false;
		}
	}
	return true;
}

AthrillDeviceTargetOps targetOps()
{
	AthrillDeviceTargetOps target{};
	target.host_value = host_value;
	target.time_frequency_hz = time_frequency_hz;
	return target;
}

}  // namespace

#endif
