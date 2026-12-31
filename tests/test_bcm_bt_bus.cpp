// Bluetooth controllers of several machines on one air, over UARTs or registers.
// SPDX-License-Identifier: MIT
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <dlfcn.h>

extern "C" {
#include "bus_ports.h"
#include "models.h"
#include "uart_flow.h"
}
#include "test_check.h"

namespace {
using Bytes = std::vector<uint8_t>;
constexpr uint64_t US = 1000;
constexpr uint64_t MS = 1000 * US;
constexpr uint64_t base = 0x600f0000;
const AthrillDeviceBusModule *module;
std::string scratch;

struct Packet {
	uint64_t clock;
	Bytes bytes;
};

// The host sends its commands at planned times.
class Machine {
public:
	Machine(AthrillDeviceBus *bus, uint32_t number, uint64_t its_hz, bool vhci)
		: hz(its_hz), address(static_cast<uint8_t>(number + 1U)),
		  model(vhci ? athrill_device_esp32_vhci_model : athrill_device_bcm_bt_model)
	{
		const AthrillDeviceMachineBus its_bus = {module->ops, bus, number};
		const AthrillDeviceCreateArgs create = {&target, this, &node};
		const AthrillDeviceConnectArgs connect = {&resources, this};

		athrill_bus_ports_init(&ports, &its_bus, hz);
		node.context = this;
		node.ops = &node_ops;
		flow.set_cts = [](void *, std_bool) {};
		flow.rts = TRUE;
		flow.baud = 115200;
		TEST_CHECK(model.create(&create, &chip) == 0);
		if (model.uart) {
			reinterpret_cast<const UartFlowOps *>(model.uart)->bind(chip, &flow);
		}
		TEST_CHECK(model.connect(chip, &connect) == 0 && model.reset(chip) == 0);
		plan[1] = [this] {
			if (model.uart) {
				shutdown(chip, TRUE);
			}
			else {
				TEST_CHECK(model.mmio->write(chip, base, 4, 1) == 0);
				TEST_CHECK(model.mmio->write(chip, base, 4, 2) == 0);
			}
		};
		command(5 * MS, 0x0c03, {});
		command(10 * MS, 0x0c01, {0xff, 0xff, 0xff, 0xff, 0xff, 0x1f, 0, 0x20});
	}
	Machine(const Machine &) = delete;
	Machine &operator=(const Machine &) = delete;
	~Machine()
	{
		model.destroy(chip);
		athrill_bus_ports_free(&ports);
	}
	void command(uint64_t ns, uint16_t opcode, const Bytes &parameters)
	{
		Bytes bytes = {1, static_cast<uint8_t>(opcode), static_cast<uint8_t>(opcode >> 8), static_cast<uint8_t>(parameters.size())};

		bytes.insert(bytes.end(), parameters.begin(), parameters.end());
		plan[athrill_clock_at_time_up({hz}, {ns})] = [this, bytes] {
			send(bytes);
		};
	}
	void power(uint64_t ns, bool on) { plan[athrill_clock_at_time_up({hz}, {ns})] = [this, on] { shutdown(chip, on); }; }
	void advertise(uint64_t ns, uint16_t interval, const Bytes &data, const Bytes &response)
	{
		const uint8_t low = static_cast<uint8_t>(interval), high = static_cast<uint8_t>(interval >> 8);

		command(ns, 0x2006, {low, high, low, high, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0});
		command(ns + 5 * MS, 0x2008, padded(data));
		command(ns + 10 * MS, 0x2009, padded(response));
		command(ns + 15 * MS, 0x200a, {1});
	}
	void scan(uint64_t ns, uint8_t filter, uint8_t window = 18)
	{
		command(ns, 0x200b, {1, 18, 0, window, 0, 0, 0});
		command(ns + 5 * MS, 0x200c, {1, filter});
	}
	// connects to machine other: 50 ms, 420 ms without the other are the end
	void connect(uint64_t ns, uint8_t other)
	{
		command(ns, 0x200d, {18, 0, 18, 0, 0, 0, static_cast<uint8_t>(other + 1U), 0, 0, 0, 0, 2, 0, 40, 0, 40, 0, 0, 0, 42, 0, 0, 0, 0, 0});
	}
	// A packet with data, of the length of L2CAP's smallest fragment
	void data(uint64_t ns, const std::string &text)
	{
		Bytes bytes = {2, 0x40, 0, static_cast<uint8_t>(text.size()), 0};

		bytes.insert(bytes.end(), text.begin(), text.end());
		plan[athrill_clock_at_time_up({hz}, {ns})] = [this, bytes] {
			send(bytes);
		};
	}
	// what happened to the connection: C with the role, D with the reason, and the data
	std::string story() const
	{
		std::string all;

		for (const Packet &packet : seen) {
			const Bytes &b = packet.bytes;

			if (b[0] == 2U) {
				all += std::string(b.begin() + 5, b.end()) + " ";
			}
			else if (b[1] == 0x3eU && b[3] == 1U) {
				all += "C" + std::to_string(b[7]) + " ";
			}
			else if (b[1] == 5U) {
				all += "D" + std::to_string(b[6]) + " ";
			}
		}
		return all;
	}
	void run_to(uint64_t boundary_ns)
	{
		const uint64_t end = athrill_clock_at_time_up({hz}, {boundary_ns});

		while (now < end) {
			AthrillDeviceTickResult result{};
			uint64_t next = end;

			athrill_bus_ports_deliver(&ports, now);
			if (plan.count(now) != 0U) {
				plan[now]();
			}
			TEST_CHECK(model.tick(chip, now, &result) == 0);
			if (model.mmio) {
				read_packets();
			}
			next = std::min(next, now + std::min(result.next_event_interval, end - now));
			next = std::min(next, now + std::min<uint64_t>(athrill_bus_ports_next(&ports, now), end - now));
			const auto later = plan.upper_bound(now);
			if (later != plan.end()) {
				next = std::min(next, later->first);
			}
			TEST_CHECK(next > now);
			now = next;
		}
	}
	// the advertising reports: event type, address, data
	std::string reports() const
	{
		std::string all;

		for (const Packet &packet : seen) {
			if (packet.bytes[1] == 0x3eU && packet.bytes[3] == 2U) {
				all += std::to_string(packet.bytes[5]) + ":" + std::to_string(packet.bytes[7]) + ":" +
					std::string(packet.bytes.begin() + 14, packet.bytes.end() - 1) + " ";
			}
		}
		return all;
	}
	std::string record() const
	{
		std::string all;

		for (const Packet &packet : seen) {
			all += std::to_string(packet.clock) + ":" + std::string(packet.bytes.begin(), packet.bytes.end()) + "\n";
		}
		return all;
	}

	uint64_t hz;
	uint8_t address;
	std::vector<Packet> seen;

private:
	void send(const Bytes &bytes)
	{
		for (const uint8_t byte : bytes) {
			if (model.uart) {
				TEST_CHECK(model.uart->receive_byte(chip, byte) == 0);
			}
			else {
				TEST_CHECK(model.mmio->write(chip, base + 4, 4, byte) == 0);
			}
		}
	}
	void read_packets()
	{
		uint64 length, byte;

		for (;;) {
			TEST_CHECK(model.mmio->read(chip, base + 12, 4, &length) == 0);
			if (!length) {
				return;
			}
			for (uint64 i = 0; i < length; i++) {
				TEST_CHECK(model.mmio->read(chip, base + 16, 4, &byte) == 0);
				from_chip(static_cast<uint8_t>(byte));
			}
			TEST_CHECK(packet.empty());
		}
	}
	static Bytes padded(const Bytes &data)
	{
		Bytes all = {static_cast<uint8_t>(data.size())};

		all.insert(all.end(), data.begin(), data.end());
		all.resize(32);
		return all;
	}
	void from_chip(uint8_t byte)
	{
		if (packet.empty()) {
			TEST_CHECK(byte == 4U || byte == 2U);
		}
		packet.push_back(byte);
		const size_t header = packet[0] == 2U ? 5U : 3U;
		if (packet.size() >= header && packet.size() == packet[header == 5U ? 3U : 2U] + header) {
			if (packet[0] == 4U && packet[1] == 0x0eU) {
				TEST_CHECK(packet[6] == 0U);
			}
			if (packet[0] == 4U && packet[1] == 0x0fU) {
				TEST_CHECK(packet[3] == 0U);
			}
			seen.push_back({now, packet});
			packet.clear();
		}
	}
	static Machine &of(void *context) { return *static_cast<Machine *>(context); }

	const AthrillDeviceModelOps &model;
	uint64_t now = 0;
	void *chip = nullptr;
	Bytes packet;
	UartFlow flow{};
	AthrillDeviceNode node{};
	BusPorts ports{};
	uint32_t port = 0;
	AthrillDeviceGpioEdge shutdown = nullptr;
	std::map<uint64_t, std::function<void()>> plan;
	static const AthrillDeviceTargetOps target;
	static const AthrillDeviceNodeOps node_ops;
	static const AthrillDeviceResourceOps resources;
};

const AthrillDeviceTargetOps Machine::target = [] {
	AthrillDeviceTargetOps ops{};

	ops.struct_size = sizeof(ops);
	ops.time_now = [](void *context) -> uint64 { return of(context).now; };
	ops.time_frequency_hz = [](void *context) -> uint64 { return of(context).hz; };
	return ops;
}();

const AthrillDeviceNodeOps Machine::node_ops = [] {
	AthrillDeviceNodeOps ops{};

	ops.struct_size = sizeof(ops);
	ops.get_reg = [](void *, uint32 index, uint64 *address, uint64 *size) -> sint32 {
		*address = base;
		*size = 0x28;
		return index ? -1 : 0;
	};
	ops.get_property = [](void *context, const char *, const void **data, uint32 *size) -> sint32 {
		thread_local uint8 address[6];

		std::memset(address, 0, sizeof(address));
		address[0] = 2;
		address[5] = of(context).address;
		*data = address;
		*size = sizeof(address);
		return 0;
	};
	return ops;
}();

const AthrillDeviceResourceOps Machine::resources = [] {
	AthrillDeviceResourceOps ops{};

	ops.struct_size = sizeof(ops);
	ops.get_gpio = [](void *, const char *, uint32, AthrillDeviceGpioLine *) -> sint32 { return 0; };
	ops.watch_gpio = [](void *context, AthrillDeviceGpioLine, AthrillDeviceGpioEdge edge, void *) -> sint32 {
		of(context).shutdown = edge;
		return 0;
	};
	ops.request_tick = [](void *) {};
	ops.uart_send = [](void *context, uint8 data) -> sint32 {
		of(context).from_chip(data);
		return 0;
	};
	ops.bus_connect = [](void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener,
		void *instance) -> sint32 {
		return athrill_bus_ports_open(&of(context).ports, "air", 1, kind, listener, instance, &of(context).port) == 0 ? 1 : -1;
	};
	ops.bus_set_state = [](void *context, uint32 state) {
		athrill_bus_ports_set_state(&of(context).ports, of(context).port, of(context).now, state);
	};
	ops.bus_submit = [](void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame) -> uint64 {
		return athrill_bus_ports_submit(&of(context).ports, of(context).port, of(context).now, from, clocks, frame);
	};
	ops.bus_frame_start = [](void *context) -> uint64 {
		return athrill_bus_ports_frame_start(&of(context).ports, of(context).port);
	};
	return ops;
}();

struct Air {
	uint64_t cycle;
	AthrillDeviceBus *bus;
	std::vector<std::unique_ptr<Machine>> machines;

	Air(uint64_t cycle_us, const std::vector<uint64_t> &clocks, bool vhci = false) : cycle(cycle_us * US)
	{
		std::FILE *file = std::fopen(scratch.c_str(), "wb");

		TEST_CHECK(file != nullptr);
		std::fprintf(file, "{\"buses\": [{\"name\": \"air\", \"type\": \"radio\", \"cycle_us\": %u}]}", static_cast<unsigned>(cycle_us));
		std::fclose(file);
		bus = module->create(scratch.c_str(), static_cast<uint32_t>(clocks.size()), cycle);
		std::remove(scratch.c_str());
		TEST_CHECK(bus != nullptr);
		for (const uint64_t hz : clocks) {
			machines.push_back(std::make_unique<Machine>(bus, static_cast<uint32_t>(machines.size()), hz, vhci));
		}
		TEST_CHECK(module->ready(bus) == 1);
	}
	Air(const Air &) = delete;
	Air &operator=(const Air &) = delete;
	~Air()
	{
		machines.clear();
		module->destroy(bus);
	}
	void run(uint64_t until_ns) const
	{
		for (uint64_t boundary = cycle; boundary <= until_ns; boundary += cycle) {
			for (const auto &machine : machines) {
				machine->run_to(boundary);
			}
			module->work(bus, {boundary});
		}
	}
	// Each machine in a thread of its own, held up at random
	void run_threads(uint64_t until_ns, unsigned seed)
	{
		std::mutex mutex;
		std::condition_variable all;
		size_t waiting = 0;
		uint64_t round = 0;
		std::vector<std::thread> threads;

		for (size_t n = 0; n < machines.size(); n++) {
			threads.emplace_back([&, n] {
				std::mt19937 random(static_cast<unsigned>(100U * seed + n));

				for (uint64_t boundary = cycle; boundary <= until_ns; boundary += cycle) {
					for (unsigned i = random() % 5U; i != 0U; i--) {
						std::this_thread::yield();
					}
					machines[n]->run_to(boundary);
					std::unique_lock<std::mutex> lock(mutex);
					const uint64_t mine = round;

					if (++waiting == machines.size()) {
						module->work(bus, {boundary});
						waiting = 0;
						round++;
						all.notify_all();
					}
					else {
						all.wait(lock, [&] { return round != mine; });
					}
				}
			});
		}
		for (auto &thread : threads) {
			thread.join();
		}
	}
};

// Two machines with different clocks find each other: the data and the scan response, once each.
void find()
{
	Air air(1000, {300000000, 19200000});

	air.machines[0]->advertise(20 * MS, 160, {'o', 'n', 'e'}, {'1'});
	air.machines[1]->advertise(20 * MS, 160, {'t', 'w', 'o'}, {});
	air.machines[0]->scan(50 * MS, 1);
	air.machines[1]->scan(50 * MS, 1);
	air.run(1000 * MS);
	TEST_CHECK(air.machines[0]->reports() == "0:2:two 4:2: ");
	TEST_CHECK(air.machines[1]->reports() == "0:1:one 4:1:1 ");
}

void vhci()
{
	Air air(1000, {160000000, 240000000}, true);

	air.machines[0]->advertise(20 * MS, 160, {'o', 'n', 'e'}, {'1'});
	air.machines[1]->scan(20 * MS, 1);
	air.run(500 * MS);
	TEST_CHECK(air.machines[0]->reports().empty());
	TEST_CHECK(air.machines[1]->reports() == "0:1:one 4:1:1 ");
}

// Every event of the other is heard once while the scanner listens all the time.
void every_event()
{
	Air air(1000, {300000000, 300000000});
	std::string expected;

	air.machines[0]->advertise(20 * MS, 160, {'x'}, {'y'});
	air.machines[1]->scan(20 * MS, 0);
	air.run(2000 * MS);
	const std::string reports = air.machines[1]->reports();
	while (expected.size() < reports.size()) {
		expected += "0:1:x 4:1:y ";
	}
	// 100 to 110 ms between the events
	TEST_CHECK(reports == expected && reports.size() / 12U >= 17U && reports.size() / 12U <= 20U);
}

// Which frames a scanner hears does not depend on the cycle, although they are told later.
void cycles()
{
	std::string reference;

	for (const uint64_t cycle : {100U, 1000U, 5000U}) {
		Air air(cycle, {300000000, 19200000, 54000000});

		air.machines[0]->advertise(20 * MS, 32, {'a'}, {});
		air.machines[1]->advertise(20 * MS, 50, {'b'}, {});
		air.machines[2]->scan(20 * MS, 0, 9);
		air.machines[0]->command(2900 * MS, 0x200a, {0});
		air.machines[1]->command(2900 * MS, 0x200a, {0});
		air.run(3000 * MS);
		const std::string reports = air.machines[2]->reports();
		if (reference.empty()) {
			reference = reports;
		}
		TEST_CHECK(reports.size() > 300U && reports == reference);
	}
}

void repeat()
{
	std::string reference;

	for (unsigned i = 0; i <= 10U; i++) {
		Air air(1000, {300000000, 300000000, 19200000});

		air.machines[0]->advertise(20 * MS, 32, {'a'}, {'r'});
		air.machines[1]->advertise(21 * MS, 32, {'b'}, {});
		for (const auto &machine : air.machines) {
			machine->scan(50 * MS, 0);
		}
		if (i == 0U) {
			air.run(1000 * MS);
		}
		else {
			air.run_threads(1000 * MS, i);
		}
		std::string record;
		for (const auto &machine : air.machines) {
			record += machine->record() + "--\n";
		}
		if (i == 0U) {
			reference = record;
		}
		TEST_CHECK(record.size() > 2000U && record == reference);
	}
}

void talk(const Air &air)
{
	Machine &a = *air.machines[0], &b = *air.machines[1];

	a.advertise(20 * MS, 32, {'a'}, {});
	b.connect(50 * MS, 0);
	for (unsigned i = 0; i < 20U; i++) {
		a.data((300 + 55 * i) * MS, "a" + std::to_string(i));
		b.data((305 + 60 * i) * MS, "b" + std::to_string(i));
	}
	b.command(1800 * MS, 0x0406, {0x40, 0, 0x13});
}

void connect()
{
	std::string from_a, from_b;

	for (unsigned i = 0; i < 20U; i++) {
		from_a += "a" + std::to_string(i) + " ";
		from_b += "b" + std::to_string(i) + " ";
	}
	for (const uint64_t cycle : {100U, 1000U, 5000U}) {
		Air air(cycle, {300000000, 19200000});

		talk(air);
		air.run(2200 * MS);
		TEST_CHECK(air.machines[0]->story() == "C1 " + from_b + "D19 ");
		TEST_CHECK(air.machines[1]->story() == "C0 " + from_a + "D22 ");
	}
}

// The same two connect three times with other data each time. The central ends the first and the last connection, the
// peripheral the second one.
void connect_again()
{
	for (const uint64_t cycle : {100U, 1000U, 5000U}) {
		Air air(cycle, {300000000, 19200000});
		Machine &a = *air.machines[0], &b = *air.machines[1];

		for (unsigned i = 0; i < 3U; i++) {
			const uint64_t begin = (20U + 700U * i) * MS;
			const std::string number = std::to_string(i);

			a.advertise(begin, 32, {'a'}, {});
			b.connect(begin + 30 * MS, 0);
			a.data(begin + 300 * MS, "a" + number);
			b.data(begin + 300 * MS, "b" + number);
			(i == 1U ? a : b).command(begin + 450 * MS, 0x0406, {0x40, 0, 0x13});
		}
		air.run(2100 * MS);
		TEST_CHECK(a.story() == "C1 b0 D19 C1 b1 D22 C1 b2 D19 ");
		TEST_CHECK(b.story() == "C0 a0 D22 C0 a1 D19 C0 a2 D22 ");
	}
}

// The power of one ends: the other hears nothing any more, and both can connect again.
void connection_power()
{
	Air air(1000, {300000000, 300000000});
	Machine &a = *air.machines[0], &b = *air.machines[1];

	a.advertise(20 * MS, 32, {'a'}, {});
	b.connect(50 * MS, 0);
	a.power(400 * MS, false);
	a.power(1000 * MS, true);
	a.command(1010 * MS, 0x0c01, {0xff, 0xff, 0xff, 0xff, 0xff, 0x1f, 0, 0x20});
	a.advertise(1020 * MS, 32, {'a'}, {});
	b.connect(1100 * MS, 0);
	a.data(1500 * MS, "again");
	air.run(1700 * MS);
	TEST_CHECK(a.story() == "C1 C1 ");
	TEST_CHECK(b.story() == "C0 D8 C0 again ");
}

// Two pairs at once, each machine in a thread of its own
void connection_repeat()
{
	std::string reference;

	for (unsigned i = 0; i <= 10U; i++) {
		Air air(1000, {300000000, 19200000, 300000000, 54000000});
		std::string record;

		talk(air);
		air.machines[2]->advertise(25 * MS, 50, {'c'}, {});
		air.machines[3]->connect(60 * MS, 2);
		air.machines[3]->data(500 * MS, "other");
		if (i == 0U) {
			air.run(2200 * MS);
		}
		else {
			air.run_threads(2200 * MS, i);
		}
		for (const auto &machine : air.machines) {
			record += machine->record() + "--\n";
		}
		if (i == 0U) {
			reference = record;
			TEST_CHECK(air.machines[2]->story() == "C1 other " && air.machines[3]->story() == "C0 ");
		}
		TEST_CHECK(record == reference);
	}
}

// A chip without power neither sends nor hears, and starts anew.
void power()
{
	Air air(1000, {300000000, 300000000});

	air.machines[0]->advertise(20 * MS, 32, {'a'}, {});
	air.machines[1]->scan(20 * MS, 1);
	air.machines[1]->power(100 * MS, false);
	air.machines[0]->power(200 * MS, false);
	air.machines[1]->power(210 * MS, true);
	air.machines[1]->command(220 * MS, 0x0c01, {0xff, 0xff, 0xff, 0xff, 0xff, 0x1f, 0, 0x20});
	air.machines[1]->scan(230 * MS, 1);
	air.run(500 * MS);
	TEST_CHECK(air.machines[1]->reports() == "0:1:a 4:1: ");
}
}

int main(int argc, char **argv)
{
	const std::map<std::string, void (*)()> cases = {
		{"vhci", vhci}, {"find", find}, {"every-event", every_event}, {"cycles", cycles}, {"repeat", repeat}, {"power", power},
		{"connect", connect}, {"connect-again", connect_again}, {"connection-power", connection_power},
		{"connection-repeat", connection_repeat}
	};

	TEST_CHECK(argc == 3 && cases.count(argv[2]) == 1U);
	void *library = dlopen(argv[1], RTLD_NOW);
	TEST_CHECK(library != nullptr);
	module = reinterpret_cast<AthrillDeviceBusModuleFunction>(dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL))();
	scratch = std::string("bluetooth-") + argv[2] + ".json";
	cases.at(argv[2])();
	return 0;
}
