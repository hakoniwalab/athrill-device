/*
 * For tests of CAN controllers on athrill-device-bus: machines with controllers, on the bus module as athrill3 loads it.
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_CAN_LINE_HPP
#define ATHRILL_CAN_LINE_HPP

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <dlfcn.h>

extern "C" {
#include "athrill_device_if.h"
#include "bus_ports.h"
}
#include "test_check.h"

namespace {
constexpr uint64_t US = 1000;
constexpr uint32_t MESSAGE_RAM = 0x4000AC00;		// of the FDCANs of an STM32H7

const AthrillDeviceBusModule *module;
std::string scratch;

struct Frame {
	uint64_t clock;
	uint32_t identifier;		// as the controller has it
	std::string data;
	bool operator==(const Frame &other) const
	{
		return clock == other.clock && identifier == other.identifier && data == other.data;
	}
};

class Machine;

// A device with its port. The machine is what a device runtime is for it.
struct Device {
	Machine *machine;
	const AthrillDeviceModelOps *model;
	uint32_t base;
	uint32_t master;		// master-can-reg, or 0
	uint32_t size;			// of the registers
	void *instance = nullptr;
	uint32_t port = 0;
	std::vector<Frame> seen;
	uint32_t sent = 0;		// frames, of the program
	std::vector<Frame> to_send;	// clock: not before it
	AthrillDeviceNode node{};
};

class Machine {
public:
	Machine(AthrillDeviceBus *bus, uint32_t number, uint64_t its_hz) : hz(its_hz)
	{
		const AthrillDeviceMachineBus its_bus = {module->ops, bus, number};

		athrill_bus_ports_init(&ports, &its_bus, hz);
	}
	~Machine()
	{
		for (auto &device : devices) {
			device->model->destroy(device->instance);
		}
		athrill_bus_ports_free(&ports);
	}
	Device &add(const AthrillDeviceModelOps &model, uint32_t base, uint32_t master = 0,
		uint32_t size = 0x400)
	{
		devices.push_back(std::make_unique<Device>(Device{this, &model, base, master, size}));
		Device &device = *devices.back();
		const AthrillDeviceCreateArgs create = {&target, &device, &device.node};
		const AthrillDeviceConnectArgs connect = {&resources, &device};

		device.node.path = "/can";
		device.node.context = &device;
		device.node.ops = &node_ops;
		TEST_CHECK(model.create(&create, &device.instance) == 0);
		TEST_CHECK(model.connect(device.instance, &connect) == 0 && model.reset(device.instance) == 0);
		return device;
	}
	void run_to(uint64_t boundary_ns)
	{
		const uint64_t end = athrill_clock_at_time_up({hz}, {boundary_ns});

		while (now < end) {
			uint64_t next = end;

			athrill_bus_ports_deliver(&ports, now);
			const auto action = plan.find(now);
			if (action != plan.end()) {
				action->second();
			}
			for (auto &device : devices) {
				if (program) {
					program(*device);
				}
			}
			for (auto &device : devices) {
				AthrillDeviceTickResult result{};

				result.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
				TEST_CHECK(device->model->tick(device->instance, now, &result) == 0);
				if (result.next_event_interval < next - now) {
					next = now + result.next_event_interval;
				}
			}
			const uint64_t event = athrill_bus_ports_next(&ports, now);
			if (event < next - now) {
				next = now + event;
			}
			const auto later = plan.upper_bound(now);
			if (later != plan.end()) {
				next = std::min(next, later->first);
			}
			now = next;
		}
	}

	uint64_t hz;
	uint64_t now = 0;
	std::map<uint64_t, std::function<void()>> plan;		// by clock
	std::function<void(Device &)> program;
	std::vector<std::unique_ptr<Device>> devices;
	BusPorts ports{};
	std::vector<uint8_t> ram = std::vector<uint8_t>(0x2800);	// at MESSAGE_RAM

private:
	static const AthrillDeviceTargetOps target;
	static const AthrillDeviceNodeOps node_ops;
	static const AthrillDeviceResourceOps resources;
};

Device &of(void *context)
{
	return *static_cast<Device *>(context);
}

const AthrillDeviceTargetOps Machine::target = [] {
	AthrillDeviceTargetOps ops{};

	ops.struct_size = sizeof(ops);
	ops.time_now = [](void *context) -> uint64 { return of(context).machine->now; };
	ops.time_frequency_hz = [](void *context) -> uint64 { return of(context).machine->hz; };
	ops.irq_set = [](void *, AthrillDeviceIrqLine, std_bool) -> sint32 { return 0; };
	ops.irq_is_active = [](void *, AthrillDeviceIrqLine) -> std_bool { return FALSE; };
	// The way of the CPU: it reaches the message RAM, and the registers of another device.
	ops.memory_read = [](void *context, uint64 address, void *data, uint32 size) -> sint32 {
		const std::vector<uint8_t> &ram = of(context).machine->ram;

		if (address >= MESSAGE_RAM && address + size <= MESSAGE_RAM + ram.size()) {
			std::memcpy(data, &ram[address - MESSAGE_RAM], size);
			return 0;
		}
		for (auto &device : of(context).machine->devices) {
			uint64 value;

			if (device->model->mmio->read(device->instance, address, size, &value) == 0) {
				const uint32_t word = static_cast<uint32_t>(value);
				std::memcpy(data, &word, size);
				return 0;
			}
		}
		return -1;
	};
	ops.memory_write = [](void *context, uint64 address, const void *data, uint32 size) -> sint32 {
		std::vector<uint8_t> &ram = of(context).machine->ram;

		if (address < MESSAGE_RAM || address + size > MESSAGE_RAM + ram.size()) {
			return -1;
		}
		std::memcpy(&ram[address - MESSAGE_RAM], data, size);
		return 0;
	};
	return ops;
}();

const AthrillDeviceNodeOps Machine::node_ops = [] {
	AthrillDeviceNodeOps ops{};

	ops.struct_size = sizeof(ops);
	ops.get_u32 = [](void *context, const char *name, uint32, uint32 *value) -> sint32 {
		if (std::strcmp(name, "message-ram-reg") == 0) {
			*value = MESSAGE_RAM;
			return 0;
		}
		if (std::strcmp(name, "clock-frequency") == 0) {
			*value = 80000000;		// of the FlexCAN
			return 0;
		}
		*value = of(context).master;
		return std::strcmp(name, "master-can-reg") == 0 && *value != 0U ? 0 : -1;
	};
	ops.get_reg = [](void *context, uint32, uint64 *address, uint64 *size) -> sint32 {
		*address = of(context).base;
		*size = of(context).size;
		return 0;
	};
	return ops;
}();

const AthrillDeviceResourceOps Machine::resources = [] {
	AthrillDeviceResourceOps ops{};

	ops.struct_size = sizeof(ops);
	ops.get_interrupt = [](void *, const char *, uint32 index, AthrillDeviceIrqLine *line) -> sint32 {
		line->value = index;
		return 0;
	};
	ops.get_gpio = [](void *, const char *, uint32, AthrillDeviceGpioLine *) -> sint32 { return 0; };
	ops.gpio_drive = [](void *, AthrillDeviceGpioLine, std_bool) -> sint32 { return 0; };
	ops.get_fixed_clock = [](void *, uint32, uint64 *hz) -> sint32 {
		*hz = 16000000;
		return 0;
	};
	ops.request_tick = [](void *) {};
	ops.bus_connect = [](void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener,
		void *instance) -> sint32 {
		Device &device = of(context);

		return athrill_bus_ports_open(&device.machine->ports, "can", device.base, kind, listener, instance,
			&device.port) == 0 ? 1 : -1;
	};
	ops.bus_set_state = [](void *context, uint32 state) {
		athrill_bus_ports_set_state(&of(context).machine->ports, of(context).port, of(context).machine->now, state);
	};
	ops.bus_submit = [](void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame) -> uint64 {
		return athrill_bus_ports_submit(&of(context).machine->ports, of(context).port, of(context).machine->now, from,
			clocks, frame);
	};
	ops.bus_cancel = [](void *context, uint64 request) {
		BusPorts &ports = of(context).machine->ports;

		ports.bus.ops->cancel(ports.ports[of(context).port].port,
			athrill_clock_to_time(ports.rate, of(context).machine->now), request);
	};
	return ops;
}();

struct Line {
	uint64_t cycle_us;
	AthrillDeviceBus *bus;
	std::vector<std::unique_ptr<Machine>> machines;
	uint64_t boundary = 0;
	bool backwards = false;		// the order in which the host runs the machines

	Line(uint64_t cycle, uint32_t machine_num, uint64_t delay = 0) : cycle_us(cycle)
	{
		const std::string path = scratch + ".json";
		std::FILE *file = std::fopen(path.c_str(), "wb");

		TEST_CHECK(file != nullptr);
		std::fprintf(file, "{\"buses\": [{\"name\": \"can\", \"type\": \"can\", \"cycle_us\": %llu, \"delay_us\": %llu}]}",
			static_cast<unsigned long long>(cycle), static_cast<unsigned long long>(delay));
		std::fclose(file);
		bus = module->create(path.c_str(), machine_num, cycle * US);
		TEST_CHECK(bus != nullptr);
		std::remove(path.c_str());
	}
	~Line()
	{
		machines.clear();
		module->destroy(bus);
	}
	Machine &machine(uint64_t hz = 216000000)
	{
		machines.push_back(std::make_unique<Machine>(bus, static_cast<uint32_t>(machines.size()), hz));
		return *machines.back();
	}
	void run(uint64_t until_us)
	{
		if (boundary == 0U) {
			TEST_CHECK(module->ready(bus) == 1);
		}
		while (boundary < until_us * US) {
			boundary += cycle_us * US;
			for (size_t i = 0; i < machines.size(); i++) {
				machines[backwards ? machines.size() - 1U - i : i]->run_to(boundary);
			}
			module->work(bus, {boundary});
		}
	}
};

// The MCP2515, over its SPI commands (DS20001801J, chapter 12)
uint8_t spi(Device &chip, std::vector<uint8_t> bytes)
{
	uint8_t last = 0;

	chip.model->spi->set_chip_select(chip.instance, TRUE);
	for (const uint8_t byte : bytes) {
		last = chip.model->spi->exchange_byte(chip.instance, byte);
	}
	chip.model->spi->set_chip_select(chip.instance, FALSE);
	return last;
}

std::string text(const Device &can)
{
	std::string all;

	for (const auto &frame : can.seen) {
		all += frame.data + " ";
	}
	return all;
}

// The arguments: the bus module, and which case to run
int run_case(int argc, char **argv, const char *name, const std::map<std::string, void (*)()> &cases)
{
	TEST_CHECK(argc == 3 && cases.count(argv[2]) == 1U);
	void *library = dlopen(argv[1], RTLD_NOW);
	TEST_CHECK(library != nullptr);
	const auto get = reinterpret_cast<AthrillDeviceBusModuleFunction>(dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL));
	TEST_CHECK(get != nullptr);
	module = get();
	scratch = std::string(name) + "_" + argv[2];
	cases.at(argv[2])();
	return 0;
}
}

#endif
