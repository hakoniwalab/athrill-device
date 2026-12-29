// Issue 297: an MCP2515 on a CAN bus without a common time, whose port is full (DB-31). SPDX-License-Identifier: MIT
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <string>

#include <dlfcn.h>
#define private public		// the parts of Line
#define main mcp2515_bus_test_main
#include "../test_mcp2515_bus.cpp"
#undef main
#undef private
#include "repro.h"

namespace {
constexpr uint8_t TXB0CTRL = 0x30;
constexpr uint8_t TXREQ = 8;

// The chip sends one frame while count frames of the other node wait for it. How long until TXREQ is 0?
uint64_t send_one(uint64_t count, uint8_t &control, uint8_t &later, std::string &others)
{
	const char *config = "repro-297-can.json";

	std::ofstream(config) << R"({"buses": [{"name": "can0", "type": "can", "cycle_us": 10, "delay_us": 0}]})";
	Line line(config, 0);
	line.resources.bus_submit = [](void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame) -> uint64 {
		Line &self = *static_cast<Line *>(context);
		return athrill_bus_ports_submit(&self.ports, self.port, self.now, from, length, frame);
	};
	line.mode(CONFIG);
	line.write(0x2a, 0x01);		// CNF1 to CNF3: 250 kbit/s with 16 MHz
	line.write(0x29, 0xb1);
	line.write(0x28, 0x05);
	line.mode(NORMAL);
	module->ops->set_state(line.other, {0}, ATHRILL_DEVICE_BUS_CAN_RECEIVE | ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE);
	for (uint64_t i = 0; i < count; i++) {
		line.send(0, 1);
	}
	line.write(0x35, 0);		// no data
	line.write(TXB0CTRL, TXREQ);
	uint64_t cleared = 0;
	for (uint64_t steps = 0; steps < count * 2U + 1000U; steps++) {
		AthrillDeviceTickResult result;

		line.now += FRAME;
		athrill_bus_ports_deliver(&line.ports, line.now);
		TEST_CHECK(model.tick(line.chip, line.now, &result) == 0);
		if ((line.read(TXB0CTRL) & TXREQ) == 0) {
			cleared = line.now;
			break;
		}
	}
	control = line.read(TXB0CTRL);
	// the line is quiet and nothing waits: a second message in the next buffer
	line.write(0x45, 0);
	line.write(0x40, TXREQ);
	for (unsigned i = 0; i < 1000; i++) {
		AthrillDeviceTickResult result;

		line.now += FRAME;
		athrill_bus_ports_deliver(&line.ports, line.now);
		TEST_CHECK(model.tick(line.chip, line.now, &result) == 0);
	}
	later = line.read(0x40);
	AthrillDeviceBusEvent event;
	unsigned received = 0;
	while (module->ops->take(line.other, {line.now * US * 1000}, &event) != 0) {
		received += event.kind == ATHRILL_DEVICE_BUS_RECEIVED;
	}
	others = std::to_string(received);
	return cleared;
}

int full_queue()
{
	void *library = dlopen(BUS_MODULE, RTLD_NOW);
	TEST_CHECK(library != nullptr);
	module = reinterpret_cast<AthrillDeviceBusModuleFunction>(dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL))();
	int happens = 0;
	uint8_t control = 0;
	uint8_t later = 0;
	std::string others;

	const uint64_t few = send_one(100, control, later, others);
	printf("REPRO full-queue: 100 waiting: TXB0CTRL 0x%02x, TXB1CTRL 0x%02x, the other node has %s frames of the chip\n",
		control, later, others.c_str());
	TEST_CHECK(few != 0 && (control & TXREQ) == 0 && (later & TXREQ) == 0);
	const uint64_t many = send_one(65536, control, later, others);
	happens = many == 0 && (control & TXREQ) != 0;
	return repro_result(happens, "65536 waiting: TXB0CTRL 0x%02x after all were taken, TXB1CTRL 0x%02x, the other node has %s",
		control, later, others.c_str());
}

const ReproCase cases[] = { { "full-queue", full_queue } };
}
REPRO_MAIN(cases)
