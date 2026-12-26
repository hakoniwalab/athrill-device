/*
 * The Gazebo sensor device as one machine's device among several machines in one process:
 *   hako_sensor_gz_machine_test <libhako_sensor_device_gz> <link configuration> <sensors.json>
 * It loads the plugin as Athrill does, and checks what the plugin declares, the settings it
 * refuses, that a second vehicle is refused without harm to the first, and that the host's
 * signal handlers are still there once Gazebo runs.
 * SPDX-License-Identifier: MIT
 */
#include "gz_device_host.hpp"

#include <signal.h>

namespace {

bool declares(void *library, const char *symbol)
{
	const auto *value = static_cast<const uint32 *>(dlsym(library, symbol));
	return value != nullptr && *value == 1U;
}

void on_signal(int)
{
}

/* A handler with a flag, so that a handler put back without its flags is noticed. */
bool install_handler(int number)
{
	struct sigaction action{};
	action.sa_handler = on_signal;
	action.sa_flags = SA_NODEFER;
	sigemptyset(&action.sa_mask);
	return sigaction(number, &action, nullptr) == 0;
}

bool handler_is_kept(int number)
{
	struct sigaction action{};
	return sigaction(number, nullptr, &action) == 0 && action.sa_handler == on_signal
		&& (action.sa_flags & SA_NODEFER) != 0;
}

}  // namespace

int main(int argc, char *argv[])
{
	if (argc != 4) {
		std::fprintf(stderr, "usage: %s <libhako_sensor_device_gz> <link configuration> <sensors.json>\n", argv[0]);
		return 2;
	}
	void *library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
	if (library == nullptr) {
		std::fprintf(stderr, "%s\n", dlerror());
		return 2;
	}
	const auto *plugin = static_cast<const AthrillDevicePlugin *>(dlsym(library, "athrill_device_plugin_v1"));
	if (plugin == nullptr) {
		std::fprintf(stderr, "%s\n", dlerror());
		return 2;
	}
	check(declares(library, ATHRILL_DEVICE_MULTI_INSTANCE_SYMBOL), "declares support for several machines");
	check(declares(library, ATHRILL_DEVICE_PROCESS_STATE_SYMBOL), "declares state shared in the process");

	Settings settings{
		{"HAKO_AIRCRAFT_CONFIG_PATH", argv[2]},
		{"HAKO_SENSOR_DEVICE_SENSORS", argv[3]},
		{"HAKO_AIRCRAFT_PHYSICS_STEP_USEC", "500"},
		{ATHRILL_DEVICE_INDEPENDENT_HOST_VALUE, "1"},
	};
	const AthrillDeviceTargetOps target = targetOps();
	const AthrillDeviceCreateArgs args{&target, &settings, nullptr};
	const AthrillDeviceModelOps& ops = *plugin->models[0].ops;

	Settings publishing = settings;
	publishing["HAKO_SENSOR_DEVICE_PUBLISH_ASSET"] = "athrill";
	const AthrillDeviceCreateArgs publishing_args{&target, &publishing, nullptr};
	void *refused = nullptr;
	check(ops.create(&publishing_args, &refused) != 0 && refused == nullptr,
		"refuses the Hakoniwa output with several machines");

	check(install_handler(SIGINT) && install_handler(SIGTERM), "the host installs its handlers");
	void *vehicle = nullptr;
	check(ops.create(&args, &vehicle) == 0 && vehicle != nullptr, "creates the vehicle");
	if (vehicle == nullptr) {
		return 1;
	}
	check(handler_is_kept(SIGINT), "the host's SIGINT handler is kept");
	check(handler_is_kept(SIGTERM), "the host's SIGTERM handler is kept");
	check(ops.reset(vehicle) == 0 && runs(ops, vehicle, 0U, 20000U), "the vehicle runs");

	void *second = nullptr;
	check(ops.create(&args, &second) != 0 && second == nullptr, "refuses a second vehicle");
	check(runs(ops, vehicle, 20000U, 40000U), "the first vehicle still runs");
	ops.destroy(vehicle);

	std::printf("%d failure(s)\n", failures);
	return failures == 0 ? 0 : 1;
}
