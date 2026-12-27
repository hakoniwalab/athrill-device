/*
 * When the MCP2515 begins to listen while another node's frame is on the line: the chip on the bus module as athrill3
 * loads it, with the ports of the device runtime between them. One clock is 1 us.
 * SPDX-License-Identifier: MIT
 */
#include <cstdio>
#include <fstream>
#include <string>

#include <dlfcn.h>

extern "C" {
#include "bus_ports.h"
#include "models.h"
}
#include "test_check.h"

namespace {
constexpr uint64_t US = 1000;
constexpr uint64_t FRAME = 100;
constexpr uint8_t NORMAL = 0;
constexpr uint8_t LOOPBACK = 0x40;
constexpr uint8_t LISTEN = 0x60;
constexpr uint8_t CONFIG = 0x80;
constexpr uint8_t REC = 0x1d;
constexpr uint8_t CANINTF = 0x2c;

const AthrillDeviceBusModule *module;
const AthrillDeviceModelOps &model = athrill_device_mcp2515_model;

// A chip in machine 0 and another node in machine 1.
class Line {
public:
	Line(const std::string &config, uint64_t cycle) : cycle(cycle), bus(module->create(config.c_str(), 2, cycle * US))
	{
		TEST_CHECK(bus != nullptr);
		const AthrillDeviceMachineBus machine{module->ops, bus, 0};
		athrill_bus_ports_init(&ports, &machine, 1000000);

		target.time_now = [](void *line) { return static_cast<Line *>(line)->now; };
		target.time_frequency_hz = [](void *) -> uint64 { return 1000000; };
		resources.struct_size = sizeof(resources);
		resources.get_fixed_clock = [](void *, uint32, uint64 *hz) -> sint32 { *hz = 16000000; return 0; };
		resources.get_gpio = [](void *, const char *, uint32, AthrillDeviceGpioLine *) -> sint32 { return 0; };
		resources.gpio_drive = [](void *, AthrillDeviceGpioLine, std_bool) -> sint32 { return 0; };
		resources.request_tick = [](void *) {};
		resources.bus_cancel = [](void *, uint64) {};
		resources.bus_connect = [](void *line, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops,
			void *instance) -> sint32 {
			Line &self = *static_cast<Line *>(line);
			return athrill_bus_ports_open(&self.ports, "can0", 0, kind, ops, instance, &self.port) == 0 ? 1 : -1;
		};
		resources.bus_set_state = [](void *line, uint32 state) {
			Line &self = *static_cast<Line *>(line);
			athrill_bus_ports_set_state(&self.ports, self.port, self.now, state);
		};
		node.path = "/spi/mcp2515@1";
		const AthrillDeviceCreateArgs create{&target, this, &node};
		const AthrillDeviceConnectArgs connect{&resources, this};
		TEST_CHECK(model.create(&create, &chip) == 0 && model.connect(chip, &connect) == 0);
		other = module->ops->open(bus, 1, "can0", 0, ATHRILL_DEVICE_BUS_CAN);
		TEST_CHECK(other != nullptr && module->ready(bus) == 1 && model.reset(chip) == 0);
	}
	~Line()
	{
		model.destroy(chip);
		athrill_bus_ports_free(&ports);
		module->destroy(bus);
	}
	Line(const Line &) = delete;
	Line &operator=(const Line &) = delete;

	void run(uint64_t until)
	{
		for (;; now++) {
			AthrillDeviceTickResult result;

			if (now % cycle == 0) {
				module->work(bus, {now * US});
			}
			athrill_bus_ports_deliver(&ports, now);
			TEST_CHECK(model.tick(chip, now, &result) == 0);
			if (now == until) {
				return;
			}
		}
	}
	void send(uint64_t from, uint8_t id, bool fd = false)
	{
		AthrillDeviceBusFrame frame{};

		frame.as.can.id = id;
		frame.as.can.fd = fd;
		module->ops->submit(other, {now * US}, {from * US}, FRAME * US, &frame);
	}
	uint8_t read(uint8_t address)
	{
		model.spi->set_chip_select(chip, TRUE);
		model.spi->exchange_byte(chip, 3);
		model.spi->exchange_byte(chip, address);
		const uint8_t value = model.spi->exchange_byte(chip, 0);
		model.spi->set_chip_select(chip, FALSE);
		return value;
	}
	void write(uint8_t address, uint8_t value)
	{
		model.spi->set_chip_select(chip, TRUE);
		for (const uint8_t byte : {uint8_t{2}, address, value}) {
			model.spi->exchange_byte(chip, byte);
		}
		model.spi->set_chip_select(chip, FALSE);
	}
	void mode(uint8_t value) { write(0x0f, value); }
	uint8_t flags() { return read(CANINTF); }
	uint8_t id() { return static_cast<uint8_t>((read(0x61) << 3) | (read(0x62) >> 5)); }
	// How the other node's transmissions ended, in the order of time.
	std::string results()
	{
		AthrillDeviceBusEvent event;
		std::string text;

		while (module->ops->take(other, {now * US}, &event) != 0) {
			text += event.kind == ATHRILL_DEVICE_BUS_SENT ? "S" :
				event.kind == ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED ? "N" : "";
		}
		return text;
	}

private:
	uint64_t now = 0;
	uint64_t cycle;
	AthrillDeviceBus *bus;
	AthrillDeviceBusPort *other = nullptr;
	BusPorts ports{};
	uint32 port = 0;
	void *chip = nullptr;
	AthrillDeviceNode node{};
	AthrillDeviceTargetOps target{};
	AthrillDeviceResourceOps resources{};
};

// One frame is on the line from 100 to 200, the next from 300 to 400. The chip changes its mode at the clock at. By DB-13
// and DB-14 a change at the very start of a frame still counts for it, and one clock later it does not.
void enter(const std::string &config, uint64_t cycle, uint8_t from, uint8_t to, uint64_t at, bool fd)
{
	Line line(config, cycle);
	const bool whole = at <= 100;
	const std::string ack = to == NORMAL ? "S" : "N";

	line.mode(from);
	line.send(100, 1, fd);
	line.send(300, 2);
	line.run(at);
	line.mode(to);
	line.run(280);
	TEST_CHECK(line.flags() == (!whole ? 0 : fd ? 0x80 : 1));	// neither a message nor MERRF of half a frame
	TEST_CHECK(line.read(REC) == (whole && fd && to == NORMAL ? 1 : 0));
	TEST_CHECK(!whole || fd || line.id() == 1);
	line.write(CANINTF, 0);
	line.run(480);
	TEST_CHECK(line.flags() == 1 && line.id() == 2);		// once, not in the second buffer too
	TEST_CHECK(line.results() == (whole ? ack : "N") + ack);
}
}

int main(int argc, char *argv[])
{
	TEST_CHECK(argc == 3);
	void *library = dlopen(argv[1], RTLD_NOW);
	TEST_CHECK(library != nullptr);
	module = reinterpret_cast<AthrillDeviceBusModuleFunction>(dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL))();
	for (const uint64_t cycle : {10, 40}) {
		for (const int delay : {0, 40}) {
			std::ofstream(argv[2]) << R"({"buses": [{"name": "can0", "type": "can", "cycle_us": )" << cycle
				<< R"(, "delay_us": )" << delay << "}]}";
			for (const uint8_t from : {CONFIG, LOOPBACK}) {
				for (const uint8_t to : {NORMAL, LISTEN}) {
					for (const uint64_t at : {99, 100, 101, 150, 199, 200}) {
						enter(argv[2], cycle, from, to, at, false);
						enter(argv[2], cycle, from, to, at, true);
					}
				}
			}
		}
	}
	std::puts("test_mcp2515_bus: PASS");
	return 0;
}
