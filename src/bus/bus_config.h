/*
 * The definition of the buses: one JSON file (docs/device-bus.md, "Configuration").
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_BUS_CONFIG_H
#define ATHRILL_BUS_CONFIG_H

#include <cstdint>
#include <string>
#include <vector>

#include "athrill_device_bus.h"

struct Fault {
	uint64_t time;
	uint32_t ports;
	bool cut;
};

struct BusConfig {
	std::string name;
	AthrillDeviceBusKind kind = ATHRILL_DEVICE_BUS_SERIAL;
	uint64_t cycle_us = 1000;
	uint64_t delay_us = 1000;	// radio: 0
	uint64_t bits_per_second = 500000;	// CAN only
	uint64_t speed_mbps = 1000;	// Ethernet only
	std::string faults_file;
	std::vector<Fault> faults;
};

// Returns false after telling on stderr what is wrong. window_ns: of the conductor, 0 without a common time.
bool read_bus_config(const char *path, uint64_t window_ns, std::vector<BusConfig> &buses);

#endif
