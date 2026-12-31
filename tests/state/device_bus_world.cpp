/*
 * The bus of tests/state/device_bus.c: the module itself, without its configuration file and without its messages.
 * SPDX-License-Identifier: MIT
 */
#include <cstdio>

namespace {
char quiet[1024];
}
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic ignored "-Wsubobject-linkage"	/* the module is included, not compiled as the main file */
#endif
#define fprintf(stream, ...) snprintf(quiet, sizeof(quiet), __VA_ARGS__)
#include "../../src/bus/device_bus.cpp"
#undef fprintf

bool read_bus_config(const char *, uint64_t, std::vector<BusConfig> &)
{
	return false;
}

extern "C" {
/* For the sanitizer: a frame of gigabytes is an error. No test has one that large by intention. */
const char *__asan_default_options(void)
{
	return "max_allocation_size_mb=1024";
}

AthrillDeviceBus *bus_world_open(AthrillDeviceBusKind kind, uint64_t cycle_us, uint64_t delay_us, uint32_t ports)
{
	auto all = std::make_unique<AthrillDeviceBus>();
	auto bus = std::make_unique<Bus>();

	bus->config.name = "line";
	bus->config.kind = kind;
	bus->config.cycle_us = cycle_us;
	bus->config.delay_us = delay_us;
	bus->common_time = true;
	all->machine_num = ports;
	all->buses.push_back(std::move(bus));
	return all.release();
}

void bus_world_fault(AthrillDeviceBus *all, uint64_t at_us, unsigned from_port, int cut)
{
	all->buses[0]->config.faults.push_back({at_us * 1000U, from_port == 2U ? 3U : 1U << from_port, cut != 0});
}

void bus_world_close(AthrillDeviceBus *all)
{
	delete all;
}
}
