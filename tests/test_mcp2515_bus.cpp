/*
 * When the MCP2515 begins to listen while another node's frame is on the line: the chip on the bus module as athrill3
 * loads it, with the ports of the device runtime between them. One clock is 1 us. And what the runtime tells a listener
 * about a frame's start.
 * SPDX-License-Identifier: MIT
 */
#include <cstddef>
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
constexpr uint8_t SLEEP = 0x20;
constexpr uint8_t LOOPBACK = 0x40;
constexpr uint8_t LISTEN = 0x60;
constexpr uint8_t CONFIG = 0x80;
constexpr uint8_t REC = 0x1d;
constexpr uint8_t CANSTAT = 0x0e;
constexpr uint8_t CANINTE = 0x2b;
constexpr uint8_t CANINTF = 0x2c;
constexpr uint8_t WAKIF = 0x40;

const AthrillDeviceBusModule *module;
const AthrillDeviceModelOps &model = athrill_device_mcp2515_model;

// A chip in machine 0 and another node in machine 1.
class Line {
public:
	Line(const std::string &config, uint64_t cycle, bool known = true) : cycle(cycle), bus(module->create(config.c_str(), 2, cycle * US))
	{
		TEST_CHECK(bus != nullptr);
		const AthrillDeviceMachineBus machine{module->ops, bus, 0};
		athrill_bus_ports_init(&ports, &machine, 1000000);

		target.time_now = [](void *line) { return static_cast<Line *>(line)->now; };
		target.time_frequency_hz = [](void *) -> uint64 { return 1000000; };
		// Without it the host is one of ABI 1.31, whose table ends before the function.
		resources.struct_size = known ? sizeof(resources) : offsetof(AthrillDeviceResourceOps, bus_frame_start);
		resources.bus_frame_start = [](void *line) -> uint64 {
			Line &self = *static_cast<Line *>(line);
			TEST_CHECK(self.resources.struct_size == sizeof(self.resources));
			return athrill_bus_ports_frame_start(&self.ports, self.port);
		};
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

// How the chip comes to a listening mode at a clock: from a mode without listening, or by leaving a listening one and
// returning at once.
struct Change {
	uint8_t from;
	uint8_t leave;	// the mode in between; from itself: none
	uint8_t to;
	bool known = true;	// the host tells when a frame started (ABI 1.32)
};

// One frame is on the line from 100 to 200, the next from 300 to 400. The chip changes its mode at the clock at. By DB-13
// and DB-14 a change at the very start of a frame still counts for it, and one clock later it does not.
void enter(const std::string &config, uint64_t cycle, uint64_t delay, const Change &change, uint64_t at, bool fd)
{
	Line line(config, cycle, change.known);
	const bool leaves = change.leave != change.from;
	const bool arrived = at >= 200 + delay;	// before the change
	const bool whole = at <= 100 || (arrived ? leaves : !change.known && (leaves || change.from == SLEEP));
	const bool acknowledged = at <= 100 ? change.to == NORMAL : change.from == NORMAL;

	line.mode(change.from);
	line.send(100, 1, fd);
	line.send(300, 2);
	line.run(at);
	line.mode(change.leave);	// entering the configuration mode clears REC
	line.mode(change.to);
	line.run(280);
	TEST_CHECK(line.flags() == (!whole ? 0 : fd ? 0x80 : 1));	// neither a message nor MERRF of half a frame
	TEST_CHECK(line.read(REC) == (whole && fd && !(arrived && change.leave == CONFIG) &&
		(arrived ? change.from : change.to) == NORMAL ? 1 : 0));
	TEST_CHECK(!whole || fd || line.id() == 1);
	line.write(CANINTF, 0);
	line.run(480);
	TEST_CHECK(line.flags() == 1 && line.id() == 2);		// once, not in the second buffer too
	TEST_CHECK(line.results() == std::string(acknowledged ? "S" : "N") + (change.to == NORMAL ? "S" : "N"));
}

// The frame that wakes the chip sets WAKIF only: no message, no error. 128 periods of the oscillator (8 us) later the
// chip listens; a frame that started before that is lost too, one that starts at that clock is received.
void wake(const std::string &config, uint64_t cycle, uint64_t delay, bool fd, bool awake)
{
	Line line(config, cycle);

	line.mode(SLEEP);
	line.write(CANINTE, WAKIF);
	line.send(100, 1, fd);
	line.send(207 + delay + (awake ? 1 : 0), 2);
	line.run(200 + delay);
	TEST_CHECK(line.flags() == WAKIF && line.read(CANSTAT) == (SLEEP | 4));
	line.run(207 + delay);
	TEST_CHECK((line.read(CANSTAT) & 0xe0) == SLEEP);
	line.run(208 + delay);
	TEST_CHECK((line.read(CANSTAT) & 0xe0) == LISTEN);
	line.run(480);
	TEST_CHECK(line.flags() == (WAKIF | (awake ? 1 : 0)) && line.read(REC) == 0);
	TEST_CHECK(!awake || line.id() == 2);
	TEST_CHECK(line.results() == "NN");
}

// What the runtime tells a listener: the start in clocks of its machine, during received() only.
struct Listener {
	BusPorts ports{};
	uint32 port = 0;
	uint64_t start = 0;
	unsigned frames = 0;
};

void frame_start(const std::string &config, bool common_time)
{
	AthrillDeviceBus *bus = module->create(config.c_str(), 2, common_time ? 10 * US : 0);
	TEST_CHECK(bus != nullptr);
	const AthrillDeviceMachineBus machine{module->ops, bus, 0};
	AthrillDeviceBusListenerOps ops{};
	Listener listener;

	ops.received = [](void *instance, uint64, const AthrillDeviceBusFrame *) {
		Listener &self = *static_cast<Listener *>(instance);
		self.start = athrill_bus_ports_frame_start(&self.ports, self.port);
		self.frames++;
	};
	athrill_bus_ports_init(&listener.ports, &machine, 3000000);	// a clock is 333.3 ns
	TEST_CHECK(athrill_bus_ports_open(&listener.ports, "can0", 0, ATHRILL_DEVICE_BUS_CAN, &ops, &listener,
		&listener.port) == 0);
	AthrillDeviceBusPort *other = module->ops->open(bus, 1, "can0", 0, ATHRILL_DEVICE_BUS_CAN);
	TEST_CHECK(other != nullptr && module->ready(bus) == 1);
	athrill_bus_ports_set_state(&listener.ports, listener.port, 0, ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	// 20666 ns is where clock 62 begins; 20665 ns is still in clock 61.
	unsigned frames = 0;
	for (const uint64_t start : {20666, 40665, 60999, 81000}) {
		const uint64_t clock = start == 20666 ? 62 : start == 40665 ? 121 : start == 60999 ? 182 : 243;
		AthrillDeviceBusFrame frame{};

		module->ops->submit(other, {0}, {start}, US, &frame);
		if (common_time) {
			for (uint64_t now = start / 10000 * 10000; now <= start + 20000; now += 10000) {
				module->work(bus, {now});
			}
		}
		athrill_bus_ports_deliver(&listener.ports, start / 333 + 90);
		frames++;
		TEST_CHECK(listener.frames == frames);
		TEST_CHECK(listener.start == (common_time ? clock : ATHRILL_DEVICE_NO_EVENT));
		TEST_CHECK(athrill_bus_ports_frame_start(&listener.ports, listener.port) == ATHRILL_DEVICE_NO_EVENT);
	}
	athrill_bus_ports_free(&listener.ports);
	module->destroy(bus);
}
}

int main(int argc, char *argv[])
{
	TEST_CHECK(argc == 3);
	void *library = dlopen(argv[1], RTLD_NOW);
	TEST_CHECK(library != nullptr);
	module = reinterpret_cast<AthrillDeviceBusModuleFunction>(dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL))();
	for (const uint64_t cycle : {10, 40}) {
		for (const uint64_t delay : {0, 40}) {
			std::ofstream(argv[2]) << R"({"buses": [{"name": "can0", "type": "can", "cycle_us": )" << cycle
				<< R"(, "delay_us": )" << delay << "}]}";
			for (const uint8_t to : {NORMAL, LISTEN}) {
				for (const Change change : {Change{CONFIG, CONFIG, to}, Change{LOOPBACK, LOOPBACK, to},
						Change{SLEEP, SLEEP, to}, Change{NORMAL, CONFIG, to}, Change{NORMAL, LOOPBACK, to},
						Change{LISTEN, CONFIG, to}, Change{SLEEP, SLEEP, to, false},
						Change{NORMAL, CONFIG, to, false}}) {
					for (const uint64_t at : {99, 100, 101, 150, 199, 200, 240}) {
						enter(argv[2], cycle, delay, change, at, false);
						enter(argv[2], cycle, delay, change, at, true);
					}
				}
			}
			for (const bool fd : {false, true}) {
				wake(argv[2], cycle, delay, fd, false);
				wake(argv[2], cycle, delay, fd, true);
			}
		}
	}
	std::ofstream(argv[2]) << R"({"buses": [{"name": "can0", "type": "can", "cycle_us": 10, "delay_us": 0}]})";
	frame_start(argv[2], true);
	frame_start(argv[2], false);
	std::puts("test_mcp2515_bus: PASS");
	return 0;
}
