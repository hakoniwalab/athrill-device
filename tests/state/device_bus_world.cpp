/*
 * The bus of tests/state/device_bus.c: the module itself, without its configuration file and without its messages.
 * SPDX-License-Identifier: MIT
 */
#include <cstdio>

namespace {
char quiet[1024];
}
#define fprintf(stream, ...) snprintf(quiet, sizeof(quiet), __VA_ARGS__)
#include "../../src/bus/device_bus.cpp"
#undef fprintf

bool read_bus_config(const char *, uint64_t, std::vector<BusConfig> &)
{
	return false;
}

extern "C" {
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

void bus_world_close(AthrillDeviceBus *all)
{
	delete all;
}
}
