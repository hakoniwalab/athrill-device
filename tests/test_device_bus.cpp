/*
 * The bus between machines, by the numbers of the rules in docs/device-bus.md. Runs the case given as argument on the
 * module, loaded as athrill3 does it.
 * SPDX-License-Identifier: MIT
 */
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <dlfcn.h>

#include "athrill_device_bus.h"
#include "athrill_state.h"
#include "test_check.h"

namespace {
constexpr uint64_t US = 1000;
constexpr uint64_t NEVER = UINT64_MAX;
constexpr uint32_t RECEIVES = ATHRILL_DEVICE_BUS_CAN_RECEIVE;
const AthrillDeviceBusModule *module;
AthrillDeviceBusState save_bus;
std::string scratch;			// the JSON file of this case

void write_file(const std::string &name, const std::string &json)
{
	std::FILE *file = std::fopen(name.c_str(), "wb");

	TEST_CHECK(file != nullptr);
	std::fputs(json.c_str(), file);
	std::fclose(file);
}

AthrillDeviceBus *create(const std::string &json, uint32_t machines = 2, uint64_t window_us = 10)
{
	write_file(scratch, json);
	AthrillDeviceBus *bus = module->create(scratch.c_str(), machines, window_us * US);
	std::remove(scratch.c_str());
	return bus;
}

std::string serial(uint64_t cycle_us, uint64_t delay_us, const std::string &faults = "")
{
	return "{\"buses\": [{\"name\": \"line\", \"type\": \"serial\", \"cycle_us\": " + std::to_string(cycle_us) +
		", \"delay_us\": " + std::to_string(delay_us) +
		(faults.empty() ? "" : ", \"faults\": \"" + faults + "\"") + "}]}";
}

struct Seen {
	AthrillDeviceBusEvent event;
	std::string data;
};

// One port, with times in us.
struct Port {
	AthrillDeviceBusPort *port;

	Port(AthrillDeviceBus *bus, uint32_t machine, uint64_t address = 0x1000,
		AthrillDeviceBusKind kind = ATHRILL_DEVICE_BUS_SERIAL)
		: port(module->ops->open(bus, machine, "line", address, kind))
	{
		TEST_CHECK(port != nullptr);
	}
	uint64_t submit(uint64_t now, uint64_t from, uint64_t length, const std::string &data = "x") const
	{
		AthrillDeviceBusFrame frame{};

		frame.data = reinterpret_cast<const uint8_t *>(data.data());
		frame.size = static_cast<uint32_t>(data.size());
		frame.as.serial = {57600, 8, 0, 2, 0};
		return module->ops->submit(port, {now * US}, {from * US}, length * US, &frame);
	}
	void state(uint64_t now, uint32_t value) const { module->ops->set_state(port, {now * US}, value); }
	void cancel(uint64_t now, uint64_t request) const { module->ops->cancel(port, {now * US}, request); }
	void reset(uint64_t now) const { module->ops->reset(port, {now * US}); }
	void close(uint64_t now) const { module->ops->close(port, {now * US}); }
	uint64_t next_ns() const { return module->ops->next_event(port).ns; }
	bool nothing(uint64_t now) const
	{
		AthrillDeviceBusEvent event;
		return module->ops->take(port, {now * US}, &event) == 0;
	}
	Seen take(uint64_t now) const
	{
		Seen seen{};

		TEST_CHECK(module->ops->take(port, {now * US}, &seen.event) == 1);
		if (seen.event.frame.data != nullptr) {
			seen.data.assign(reinterpret_cast<const char *>(seen.event.frame.data), seen.event.frame.size);
		}
		return seen;
	}
};

void expect(const Seen &seen, AthrillDeviceBusEventKind kind, uint64_t time_us, uint64_t request)
{
	TEST_CHECK(seen.event.kind == kind);
	TEST_CHECK(seen.event.time.ns == time_us * US);
	TEST_CHECK(seen.event.request == request);
}

// Two machines on a serial line, which both receive.
struct Line {
	AthrillDeviceBus *bus;
	Port a;
	Port b;

	explicit Line(uint64_t cycle_us = 10, uint64_t delay_us = 0, uint64_t window_us = 10, const std::string &faults = "")
		: bus(create(serial(cycle_us, delay_us, faults), 2, window_us)), a(bus, 0), b(bus, 1)
	{
		TEST_CHECK(module->ready(bus) == 1);
		a.state(0, RECEIVES);
		b.state(0, RECEIVES);
	}
	Line(const Line &) = delete;
	Line &operator=(const Line &) = delete;
	~Line() { module->destroy(bus); }
	void work(uint64_t boundary_us) const { module->work(bus, {boundary_us * US}); }
};

// A sent event of the time before a reset is not given after it, though it was in the queue already.
void db_03()
{
	Line line;

	line.a.submit(1, 1, 15);
	line.work(10);
	TEST_CHECK(line.a.next_ns() == 16 * US);
	line.a.reset(12);
	TEST_CHECK(line.a.next_ns() == NEVER);
	TEST_CHECK(line.a.nothing(16));
	const uint64_t again = line.a.submit(13, 13, 5);
	TEST_CHECK(again == 1);
	line.work(20);
	expect(line.b.take(20), ATHRILL_DEVICE_BUS_RECEIVED, 16, 0);	// DB-15: what had started arrives
	expect(line.a.take(21), ATHRILL_DEVICE_BUS_SENT, 21, again);
	TEST_CHECK(line.a.nothing(100));

	// one that starts and is reset in the same cycle
	line.a.submit(21, 21, 3);
	line.a.reset(22);
	line.work(30);
	TEST_CHECK(line.a.nothing(100));
	expect(line.b.take(30), ATHRILL_DEVICE_BUS_RECEIVED, 21, again);
	expect(line.b.take(30), ATHRILL_DEVICE_BUS_RECEIVED, 24, 2);
}

// A request counts from the time from which it may be sent, not from when it was told.
void db_04()
{
	Line line;

	line.work(10);
	line.b.state(15, 0);
	line.a.submit(18, 12, 2, "early");
	line.a.submit(18, 16, 2, "late");
	line.work(20);
	TEST_CHECK(line.b.take(20).data == "early");
	TEST_CHECK(line.b.nothing(100));
}

// Start, end and arrival; one frame after the other; both directions at once.
void db_10()
{
	Line line(10, 7);

	line.a.submit(0, 1, 3, "one");
	line.a.submit(0, 2, 3, "two");
	line.b.submit(0, 1, 3, "back");
	line.work(10);
	expect(line.b.take(10), ATHRILL_DEVICE_BUS_SENT, 4, 0);
	const Seen one = line.b.take(11);
	expect(one, ATHRILL_DEVICE_BUS_RECEIVED, 11, 0);
	TEST_CHECK(one.data == "one" && one.event.sender == 0U);
	TEST_CHECK(one.event.start.ns == 1 * US && one.event.end.ns == 4 * US);
	TEST_CHECK(one.event.frame.as.serial.baud == 57600U && one.event.frame.as.serial.data_bits == 8U);
	const Seen two = line.b.take(14);
	expect(two, ATHRILL_DEVICE_BUS_RECEIVED, 14, 1);
	TEST_CHECK(two.data == "two" && two.event.start.ns == 4 * US);
	expect(line.a.take(11), ATHRILL_DEVICE_BUS_SENT, 4, 0);
	expect(line.a.take(11), ATHRILL_DEVICE_BUS_SENT, 7, 1);
	TEST_CHECK(line.a.take(11).data == "back");
}

// A cancel at t stops a frame that would start at t, but not one that started before.
void db_13()
{
	Line line;
	const uint64_t first = line.a.submit(0, 2, 3);
	const uint64_t second = line.a.submit(0, 5, 3);

	line.a.cancel(5, first);
	line.a.cancel(5, second);
	line.work(10);
	expect(line.a.take(10), ATHRILL_DEVICE_BUS_SENT, 5, first);
	expect(line.a.take(10), ATHRILL_DEVICE_BUS_CANCELLED, 5, second);
	expect(line.b.take(10), ATHRILL_DEVICE_BUS_RECEIVED, 5, first);
	TEST_CHECK(line.a.nothing(100) && line.b.nothing(100));
}

// The state at the start of a frame decides.
void db_14()
{
	Line line;

	line.a.submit(0, 1, 5, "seen");
	line.b.state(2, 0);
	line.a.submit(3, 6, 1, "not seen");
	line.b.state(7, RECEIVES);
	line.a.submit(7, 7, 1, "seen again");
	line.work(10);
	TEST_CHECK(line.b.take(10).data == "seen");
	TEST_CHECK(line.b.take(10).data == "seen again");
	TEST_CHECK(line.b.nothing(100));
}

// The end of a machine: its waiting requests go, and the other one runs on.
void db_16()
{
	Line line;

	line.a.submit(0, 1, 3, "started");
	line.a.submit(0, 4, 3, "waiting");
	line.a.close(4);
	line.b.submit(3, 3, 1, "before");
	line.b.submit(5, 5, 1, "to nobody");
	line.work(10);
	TEST_CHECK(line.b.take(4).data == "started");
	expect(line.b.take(10), ATHRILL_DEVICE_BUS_SENT, 4, 0);
	expect(line.b.take(10), ATHRILL_DEVICE_BUS_SENT, 6, 1);
	TEST_CHECK(line.b.nothing(100));
	TEST_CHECK(line.a.take(10).event.kind == ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(line.a.take(10).data == "before");
	TEST_CHECK(line.a.nothing(100));
}

// What starts at the boundary or later waits for the next one, and can still be cancelled.
void db_21()
{
	Line line;
	const uint64_t request = line.a.submit(0, 10, 3);

	line.work(10);
	TEST_CHECK(line.a.next_ns() == NEVER && line.b.next_ns() == NEVER);
	line.a.cancel(10, request);
	line.work(20);
	expect(line.a.take(20), ATHRILL_DEVICE_BUS_CANCELLED, 10, request);
	TEST_CHECK(line.b.nothing(100));
}

// The example of the specification: seen at 16 us, neither before nor only at 20 us.
void db_22()
{
	Line line;

	line.a.submit(1, 1, 15);
	line.work(10);
	TEST_CHECK(line.b.next_ns() == 16 * US);
	TEST_CHECK(line.b.nothing(15));
	expect(line.b.take(16), ATHRILL_DEVICE_BUS_RECEIVED, 16, 0);
}

// Nanoseconds are not rounded, and a frame across a boundary keeps the line.
void db_25()
{
	Line line;
	AthrillDeviceBusFrame frame{};

	frame.data = reinterpret_cast<const uint8_t *>("x");
	frame.size = 1;
	module->ops->submit(line.a.port, {0}, {9999}, 17361, &frame);
	module->ops->submit(line.a.port, {0}, {10001}, 1, &frame);
	line.work(10);
	TEST_CHECK(line.b.next_ns() == 27360);
	TEST_CHECK(line.b.take(28).event.end.ns == 27360);
	line.work(20);
	TEST_CHECK(line.b.next_ns() == NEVER);
	line.work(30);
	TEST_CHECK(line.b.next_ns() == 27361);
}

// Seen at the end of the cycle when it has arrived before.
void db_28()
{
	Line line(10000, 0, 10000);

	line.a.submit(5000, 5000, 2000);
	TEST_CHECK(line.b.nothing(9999));
	line.work(10000);
	expect(line.b.take(10000), ATHRILL_DEVICE_BUS_RECEIVED, 7000, 0);
}

// Characters of one cycle: together at its end without a delay, at their distances with a delay as long as the cycle.
void db_29()
{
	Line together(1000, 0, 1000);
	Line apart(1000, 1000, 1000);

	for (const Line *line : {&together, &apart}) {
		for (int i = 0; i < 5; i++) {
			line->a.submit(0, 0, 174);
		}
		line->work(1000);
	}
	for (uint64_t i = 0; i < 5U; i++) {
		together.b.take(1000);
	}
	TEST_CHECK(together.b.nothing(1000));
	for (uint64_t i = 0; i < 5U; i++) {
		const uint64_t arrival = 1000U + 174U * (i + 1U);

		TEST_CHECK(apart.b.nothing(arrival - 1U));
		expect(apart.b.take(arrival), ATHRILL_DEVICE_BUS_RECEIVED, arrival, i);
	}
}

// Told too late: from the boundary, or from the reset.
void db_27()
{
	Line line;

	line.work(10);
	line.a.submit(11, 9, 2);
	line.work(20);
	TEST_CHECK(line.b.take(20).event.start.ns == 10 * US);
	line.a.reset(25);
	line.a.submit(26, 24, 2);
	line.work(30);
	TEST_CHECK(line.b.take(30).event.start.ns == 25 * US);
}

// A cycle of several windows: the bus works at its own boundaries only.
void cycle()
{
	Line line(20, 0, 10);

	line.a.submit(0, 1, 3);
	line.work(10);
	TEST_CHECK(line.b.next_ns() == NEVER);
	line.work(20);
	expect(line.b.take(20), ATHRILL_DEVICE_BUS_RECEIVED, 4, 0);
}

// Without a common time: given at once, with a limit; the sender learns of the end at its own time.
void db_30()
{
	Line line(10, 1000, 0);

	line.a.submit(500, 500, 3, "first");
	line.a.submit(500, 500, 3, "second");
	TEST_CHECK(line.b.next_ns() == 0);
	TEST_CHECK(line.b.take(1).data == "first");
	TEST_CHECK(line.b.take(1).data == "second");
	TEST_CHECK(line.a.nothing(502));
	expect(line.a.take(503), ATHRILL_DEVICE_BUS_SENT, 503, 0);
	expect(line.a.take(506), ATHRILL_DEVICE_BUS_SENT, 506, 1);
	for (int i = 0; i < 70000; i++) {
		line.a.submit(600, 600, 1);
	}
	size_t kept = 0;
	while (!line.b.nothing(1)) {
		kept++;
	}
	TEST_CHECK(kept == 65536U);
	kept = 0;
	while (!line.a.nothing(1000000)) {	// what the sender does not take has the same limit
		kept++;
	}
	TEST_CHECK(kept == 65536U);
}

// Without a common time two threads use the bus at once: everything arrives, in order.
void db_30_threads()
{
	Line line(10, 0, 0);
	constexpr uint64_t number = 20000;
	const auto machine = [](const Port &port) {
		uint64_t received = 0;

		for (uint64_t i = 0; i < number || received < number; i++) {
			AthrillDeviceBusEvent event;

			if (i < number) {
				port.submit(i, i, 1);
			}
			while (module->ops->take(port.port, {i * US}, &event) != 0) {
				if (event.kind == ATHRILL_DEVICE_BUS_RECEIVED) {
					TEST_CHECK(event.request == received);
					received++;
				}
			}
			if (i % 64U == 0U) {
				std::this_thread::yield();
			}
		}
	};
	std::thread other(machine, std::cref(line.b));
	machine(line.a);
	other.join();
}

// Every port has a line of its own, and all others that listen receive.
void db_46()
{
	AthrillDeviceBus *bus = create("{\"buses\": [{\"name\": \"line\", \"type\": \"radio\", \"cycle_us\": 1000}]}", 3, 1000);
	TEST_CHECK(bus != nullptr);
	const Port a(bus, 0, 1, ATHRILL_DEVICE_BUS_RADIO);
	const Port b(bus, 1, 1, ATHRILL_DEVICE_BUS_RADIO);
	const Port c(bus, 2, 1, ATHRILL_DEVICE_BUS_RADIO);

	TEST_CHECK(module->ready(bus) == 1);
	for (const Port *port : {&a, &b, &c}) {
		port->state(0, RECEIVES);
	}
	a.submit(0, 1, 300, "a1");
	a.submit(0, 1, 300, "a2");
	b.submit(0, 100, 300, "b");
	c.state(200, 0);
	module->work(bus, {1000 * US});
	const Seen first = b.take(1000), second = b.take(1000), own = b.take(1000);
	expect(first, ATHRILL_DEVICE_BUS_RECEIVED, 301, 0);
	expect(own, ATHRILL_DEVICE_BUS_RECEIVED, 601, 1);
	expect(second, ATHRILL_DEVICE_BUS_SENT, 400, 0);
	TEST_CHECK(first.data == "a1" && own.data == "a2" && own.event.start.ns == 301 * US && b.nothing(1000));
	TEST_CHECK(c.take(1000).data == "a1" && c.take(1000).data == "b" && c.nothing(1000));
	TEST_CHECK(a.take(1000).event.kind == ATHRILL_DEVICE_BUS_SENT && a.take(1000).data == "b");
	module->destroy(bus);
}

// A radio needs a common time and a short cycle.
void db_47()
{
	const auto radio = [](const std::string &rest, uint64_t window_us) {
		AthrillDeviceBus *bus = create("{\"buses\": [{\"name\": \"line\", \"type\": \"radio\"" + rest + "}]}", 2, window_us);

		if (bus != nullptr) {
			module->destroy(bus);
		}
		return bus != nullptr;
	};

	TEST_CHECK(radio("", 1000) && !radio("", 0));
	TEST_CHECK(radio(", \"cycle_us\": 5000", 1000) && !radio(", \"cycle_us\": 6000", 1000));
	TEST_CHECK(radio(", \"delay_us\": 4000", 1000) && !radio(", \"delay_us\": 4001", 1000));
	TEST_CHECK(!radio(", \"speed_mbps\": 1", 1000) && !radio(", \"bits_per_second\": 1", 1000));
}

// All threads wait here, and the last one lets the bus work, as the conductor does.
class Meeting {
public:
	Meeting(AthrillDeviceBus *device_bus, unsigned machines) : bus(device_bus), number(machines) {}
	void at(uint64_t boundary_us)
	{
		std::unique_lock<std::mutex> lock(mutex);
		const uint64_t mine = round;

		if (++waiting == number) {
			module->work(bus, {boundary_us * US});
			waiting = 0;
			round++;
			all.notify_all();
			return;
		}
		all.wait(lock, [&] { return round != mine; });
	}

private:
	AthrillDeviceBus *bus;
	const unsigned number;
	std::mutex mutex;
	std::condition_variable all;
	unsigned waiting = 0;
	uint64_t round = 0;
};

// Both machines answer what they see; returns everything they saw, with the time at which they saw it.
std::string talk(uint64_t cycle_us, uint64_t delay_us, unsigned shake)
{
	Line line(cycle_us, delay_us, cycle_us);
	Meeting meeting(line.bus, 2);
	std::string records[2];
	const auto machine = [&](const Port &port, unsigned number) {
		uint64_t from = 0;

		for (uint64_t now = 0; now < 20000; now++) {
			AthrillDeviceBusEvent event;

			if (now != 0U && now % cycle_us == 0U) {
				for (unsigned i = 0; i < (shake * (number + 1U) + now) % 5U; i++) {
					std::this_thread::yield();
				}
				meeting.at(now);
			}
			if (now % (311U + 100U * number) == 0U) {
				port.submit(now, now, 174, std::to_string(now));
			}
			while (module->ops->take(port.port, {now * US}, &event) != 0) {
				records[number] += std::to_string(now) + " " + std::to_string(event.kind) + " " +
					std::to_string(event.time.ns) + " " + std::to_string(event.request) + "\n";
				if (event.kind == ATHRILL_DEVICE_BUS_RECEIVED && event.request % 3U == 0U) {
					from = port.submit(now, now + 5U, 174, "answer");
				}
			}
		}
		records[number] += std::to_string(from) + "\n";
	};
	std::thread other(machine, std::cref(line.b), 1U);
	machine(line.a, 0U);
	other.join();
	return records[0] + "--\n" + records[1];
}

// Every run is the same, also with no delay. A cycle up to the length of a frame (174 us) does not matter.
void db_24()
{
	const std::string reference = talk(10, 0, 0);

	TEST_CHECK(reference.size() > 2000U);
	for (unsigned shake = 1; shake <= 10U; shake++) {
		TEST_CHECK(talk(10, 0, shake) == reference);
	}
	TEST_CHECK(talk(50, 0, 3) == reference);
	TEST_CHECK(talk(174, 0, 3) == reference);
	const std::string slow = talk(1000, 0, 0);
	TEST_CHECK(slow != reference);
	for (unsigned shake = 1; shake <= 10U; shake++) {
		TEST_CHECK(talk(1000, 0, shake) == slow);
	}
}

struct Ethernet {
	AthrillDeviceBus *bus = create(
		"{\"buses\":[{\"name\":\"line\",\"type\":\"ethernet\",\"cycle_us\":5,\"delay_us\":0}]}", 3, 5);
	Port a{bus, 0, 0x1000, ATHRILL_DEVICE_BUS_ETHERNET};
	Port b{bus, 1, 0x1000, ATHRILL_DEVICE_BUS_ETHERNET};
	Port c{bus, 2, 0x1000, ATHRILL_DEVICE_BUS_ETHERNET};

	Ethernet()
	{
		TEST_CHECK(module->ready(bus) == 1);
		TEST_CHECK(module->ops->bits_per_second(a.port) == 1000000000U);
		a.state(0, RECEIVES);
		b.state(0, RECEIVES);
		c.state(0, RECEIVES);
	}
	~Ethernet() { module->destroy(bus); }
	void work(uint64_t us) const { module->work(bus, {us * US}); }
};

const std::string x = "BBCDEF";
const std::string y = "BBCDEG";
const std::string z = "BBCDEH";
const std::string broadcast(6, '\xff');
const std::string multicast = "abcdef";

std::string frame(const std::string &to, const std::string &from)
{
	return to + from + std::string("\x08\x00", 2);
}

// DB-10, DB-13, DB-21, DB-24, DB-26: the second frame from b moves x at 5 us, not when it is booked.
void ethernet_order(bool reverse, bool threaded)
{
	Ethernet lan;
	const auto a = [&] { lan.a.submit(0, 1, 2, frame(broadcast, x)); };
	const auto b = [&] {
		lan.b.submit(0, 1, 4, frame(x, y));
		lan.b.submit(0, 1, 1, frame(x, x));	// now on b itself
	};
	const auto c = [&] {
		lan.c.submit(0, 2, 1, frame(x, z));
		lan.c.submit(0, 5, 1, frame(x, z));
		lan.c.submit(0, 6, 1, frame(multicast, multicast));
		lan.c.submit(0, 7, 1, frame(multicast, z));
	};

	if (threaded) {
		std::thread first(a);
		std::thread second(b);
		c();
		first.join();
		second.join();
	}
	else if (reverse) {
		c();
		b();
		a();
	}
	else {
		a();
		b();
		c();
	}
	lan.work(5);
	expect(lan.a.take(3), ATHRILL_DEVICE_BUS_SENT, 3, 0);
	TEST_CHECK(lan.a.take(3).data == frame(x, z));
	TEST_CHECK(lan.a.take(5).data == frame(x, y));
	TEST_CHECK(lan.b.take(3).data == frame(broadcast, x));
	expect(lan.b.take(5), ATHRILL_DEVICE_BUS_SENT, 5, 0);
	TEST_CHECK(lan.c.take(3).data == frame(broadcast, x));
	expect(lan.c.take(3), ATHRILL_DEVICE_BUS_SENT, 3, 0);
	TEST_CHECK(lan.a.nothing(10) && lan.b.nothing(10) && lan.c.nothing(10));
	lan.work(10);
	expect(lan.b.take(6), ATHRILL_DEVICE_BUS_SENT, 6, 1);
	TEST_CHECK(lan.b.take(6).data == frame(x, z));
	for (const Port *port : {&lan.a, &lan.b}) {
		TEST_CHECK(port->take(7).data == frame(multicast, multicast));
		TEST_CHECK(port->take(8).data == frame(multicast, z));
		TEST_CHECK(port->nothing(10));
	}
	for (uint64_t i = 1; i < 4; i++) {
		expect(lan.c.take(10), ATHRILL_DEVICE_BUS_SENT, 5 + i, i);
	}
	TEST_CHECK(lan.c.nothing(10));
}

void db_24_ethernet()
{
	ethernet_order(false, false);
	ethernet_order(true, false);
	ethernet_order(false, true);
}

// DB-03, DB-14, DB-15, DB-16, DB-17: a deaf port keeps its addresses. Reset and close forget them.
void db_17_ethernet()
{
	Ethernet lan;

	lan.a.submit(0, 0, 1, frame(z, x));		// unknown
	lan.a.submit(0, 1, 1, frame(z, y));
	lan.a.state(2, 0);
	lan.b.submit(0, 2, 1, frame(x, z));		// only a, which is deaf
	lan.a.reset(3);
	lan.a.state(3, RECEIVES);
	lan.b.submit(0, 3, 1, frame(y, z));		// unknown again
	lan.a.submit(3, 4, 1, frame(z, x));
	lan.work(5);
	TEST_CHECK(lan.b.take(1).data == frame(z, x));
	TEST_CHECK(lan.b.take(2).data == frame(z, y));
	TEST_CHECK(lan.c.take(1).data == frame(z, x));
	TEST_CHECK(lan.c.take(2).data == frame(z, y));
	expect(lan.b.take(3), ATHRILL_DEVICE_BUS_SENT, 3, 0);
	expect(lan.b.take(4), ATHRILL_DEVICE_BUS_SENT, 4, 1);
	TEST_CHECK(lan.a.take(4).data == frame(y, z));
	TEST_CHECK(lan.c.take(4).data == frame(y, z));
	expect(lan.a.take(5), ATHRILL_DEVICE_BUS_SENT, 5, 2);
	TEST_CHECK(lan.b.take(5).data == frame(z, x));
	TEST_CHECK(lan.a.nothing(5) && lan.b.nothing(5) && lan.c.nothing(5));

	lan.b.submit(5, 5, 2, x + y + "1");		// 13 bytes, cannot teach y
	lan.c.submit(5, 7, 1, frame(y, z));
	lan.a.close(8);
	lan.b.submit(5, 8, 1, frame(x, z));		// a has left, x is unknown
	lan.work(10);
	expect(lan.b.take(7), ATHRILL_DEVICE_BUS_SENT, 7, 2);
	TEST_CHECK(lan.a.take(8).data == frame(y, z));
	TEST_CHECK(lan.b.take(8).data == frame(y, z));
	expect(lan.c.take(8), ATHRILL_DEVICE_BUS_SENT, 8, 0);
	expect(lan.b.take(9), ATHRILL_DEVICE_BUS_SENT, 9, 3);
	TEST_CHECK(lan.c.take(9).data == frame(x, z));
	TEST_CHECK(lan.a.nothing(10) && lan.b.nothing(10) && lan.c.nothing(10));
}

// What does not fit is refused, and a device built anew gets its port again.
void ports()
{
	AthrillDeviceBus *bus = create("{\"buses\": [{\"name\": \"line\", \"type\": \"serial\"}, "
		"{\"name\": \"other\", \"type\": \"serial\"}]}", 3);
	const auto open = [&](uint32_t machine, const char *name, uint64_t address, AthrillDeviceBusKind kind) {
		return module->ops->open(bus, machine, name, address, kind);
	};
	AthrillDeviceBusPort *b = open(1, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL);
	AthrillDeviceBusPort *a = open(0, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL);

	TEST_CHECK(a != nullptr && b != nullptr && a != b);
	TEST_CHECK(open(1, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL) == b);
	TEST_CHECK(module->ready(bus) == 1);
	TEST_CHECK(open(0, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL) == a);
	TEST_CHECK(open(0, "other", 0x20, ATHRILL_DEVICE_BUS_SERIAL) == nullptr);	// the machines run
	module->destroy(bus);

	const struct {
		uint32_t machine;
		const char *name;
		uint64_t address;
		AthrillDeviceBusKind kind;
	} wrong[] = {
		{2, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL},		// a third port
		{0, "other", 0x10, ATHRILL_DEVICE_BUS_SERIAL},		// on another bus already
		{0, "none", 0x30, ATHRILL_DEVICE_BUS_SERIAL},
		{0, "other", 0x30, ATHRILL_DEVICE_BUS_CAN},
		{3, "other", 0x30, ATHRILL_DEVICE_BUS_SERIAL},		// no such machine
	};
	for (const auto &one : wrong) {
		bus = create("{\"buses\": [{\"name\": \"line\", \"type\": \"serial\"}, "
			"{\"name\": \"other\", \"type\": \"serial\"}]}", 3);
		TEST_CHECK(open(0, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL) != nullptr);
		TEST_CHECK(open(1, "line", 0x10, ATHRILL_DEVICE_BUS_SERIAL) != nullptr);
		TEST_CHECK(open(one.machine, one.name, one.address, one.kind) == nullptr);
		TEST_CHECK(module->ready(bus) == 0);
		module->destroy(bus);
	}
}

struct CanLine {
	AthrillDeviceBus *bus;
	Port a;
	Port b;
	Port c;

	explicit CanLine(unsigned cycle = 40, bool shared = true)
		: bus(create("{\"buses\":[{\"name\":\"line\",\"type\":\"can\",\"bits_per_second\":250000,"
			"\"delay_us\":0,\"cycle_us\":" + std::to_string(cycle) + "}]}", 3, shared ? cycle : 0)),
		  a(bus, 0, 1, ATHRILL_DEVICE_BUS_CAN), b(bus, 1, 1, ATHRILL_DEVICE_BUS_CAN),
		  c(bus, 2, 1, ATHRILL_DEVICE_BUS_CAN)
	{
		TEST_CHECK(module->ready(bus) == 1);
		TEST_CHECK(module->ops->bits_per_second(a.port) == 250000);
		a.state(0, RECEIVES | ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE);
		b.state(0, RECEIVES | ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE);
		c.state(0, RECEIVES);
	}
	~CanLine() { module->destroy(bus); }
	void work(uint64_t us) const { module->work(bus, {us * US}); }
};

uint64_t book(const Port &port, uint64_t from, uint32_t id, bool ext = false, bool remote = false, bool once = false)
{
	AthrillDeviceBusFrame frame{};
	uint8_t byte = 42;

	frame.as.can = {id, ext, remote, 0, 0, once, remote ? 3U : 0U};
	if (!remote) {
		frame.data = &byte;
		frame.size = 1;
	}
	return module->ops->submit(port.port, {from * US}, {from * US}, 100 * US, &frame);
}

void db_41()
{
	CanLine line;
	book(line.a, 1, 700);
	book(line.b, 2, 400);
	line.work(40);
	expect(line.a.take(40), ATHRILL_DEVICE_BUS_STARTED, 1, 0);
	line.work(80);
	TEST_CHECK(line.b.nothing(80));
	book(line.c, 85, 1);
	line.work(120);
	expect(line.a.take(120), ATHRILL_DEVICE_BUS_SENT, 101, 0);
	expect(line.c.take(120), ATHRILL_DEVICE_BUS_RECEIVED, 101, 0);
	expect(line.c.take(120), ATHRILL_DEVICE_BUS_STARTED, 101, 0);
	expect(line.b.take(120), ATHRILL_DEVICE_BUS_RECEIVED, 101, 0);
	expect(line.b.take(120), ATHRILL_DEVICE_BUS_ARBITRATION_LOST, 101, 0);
	line.work(240);
	expect(line.b.take(240), ATHRILL_DEVICE_BUS_STARTED, 201, 0);
	expect(line.b.take(240), ATHRILL_DEVICE_BUS_RECEIVED, 201, 0);
}

void db_42()
{
	CanLine line(1000);
	book(line.a, 1, 2, false, true);
	book(line.b, 1, 2U << 18, true);
	book(line.c, 1, 2);
	book(line.c, 1, (1U << 18) | 0x3ffffU, true);
	book(line.b, 1, 2U << 18, true, true);
	line.work(1000);
	const uint32_t expected[] = {0x7ffffU, 2, 2, 0x80000U, 0x80000U};
	for (unsigned i = 0; i < 5; ++i) {
		const Port &receiver = i < 2 ? line.a : line.c;
		Seen seen = receiver.take(1000);
		while (seen.event.kind != ATHRILL_DEVICE_BUS_RECEIVED) {
			seen = receiver.take(1000);
		}
		TEST_CHECK(seen.event.frame.as.can.id == expected[i]);
		TEST_CHECK(seen.event.frame.as.can.remote == (i == 2 || i == 4));
		TEST_CHECK(seen.event.frame.as.can.extended == (i == 0 || i >= 3));
		TEST_CHECK(seen.data == (i == 2 || i == 4 ? "" : "*"));
	}
}

void db_43()
{
	CanLine line(1000);
	book(line.a, 0, 10);
	book(line.b, 0, 20, false, false, true);
	book(line.c, 0, 30);
	line.work(1000);
	expect(line.b.take(1000), ATHRILL_DEVICE_BUS_ARBITRATION_LOST, 0, 0);
	expect(line.c.take(1000), ATHRILL_DEVICE_BUS_ARBITRATION_LOST, 0, 0);
	expect(line.c.take(1000), ATHRILL_DEVICE_BUS_RECEIVED, 100, 0);
	expect(line.c.take(1000), ATHRILL_DEVICE_BUS_STARTED, 100, 0);
	expect(line.c.take(1000), ATHRILL_DEVICE_BUS_SENT, 200, 0);
	expect(line.b.take(1000), ATHRILL_DEVICE_BUS_RECEIVED, 100, 0);
	expect(line.b.take(1000), ATHRILL_DEVICE_BUS_RECEIVED, 200, 0);
	TEST_CHECK(line.b.nothing(1000));
}

void db_44()
{
	CanLine line(1000);
	line.b.state(0, RECEIVES);
	book(line.a, 10, 1);
	line.b.state(11, ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE);
	book(line.a, 30, 2);
	line.b.close(111);
	book(line.a, 40, 3);
	line.work(1000);
	expect(line.a.take(1000), ATHRILL_DEVICE_BUS_STARTED, 10, 0);
	expect(line.a.take(1000), ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED, 110, 0);
	expect(line.a.take(1000), ATHRILL_DEVICE_BUS_STARTED, 110, 1);
	expect(line.a.take(1000), ATHRILL_DEVICE_BUS_SENT, 210, 1);
	expect(line.a.take(1000), ATHRILL_DEVICE_BUS_STARTED, 210, 2);
	expect(line.a.take(1000), ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED, 310, 2);
	expect(line.b.take(1000), ATHRILL_DEVICE_BUS_RECEIVED, 110, 0);
	TEST_CHECK(line.b.nothing(1000));
}

void db_45()
{
	CanLine line;
	book(line.b, 0, 10);
	book(line.a, 0, 10);
	line.work(40);
	expect(line.a.take(40), ATHRILL_DEVICE_BUS_STARTED, 0, 0);
	expect(line.b.take(40), ATHRILL_DEVICE_BUS_ARBITRATION_LOST, 0, 0);
	line.work(120);
	expect(line.b.take(120), ATHRILL_DEVICE_BUS_RECEIVED, 100, 0);
	expect(line.b.take(120), ATHRILL_DEVICE_BUS_STARTED, 100, 0);
}

void can_life()
{
	CanLine line;
	book(line.a, 0, 1);
	book(line.b, 1, 2);
	book(line.c, 1, 3);
	line.work(40);
	line.a.reset(45);
	line.b.cancel(100, 0);
	line.c.close(99);
	book(line.a, 100, 4);
	line.work(120);
	expect(line.b.take(120), ATHRILL_DEVICE_BUS_RECEIVED, 100, 0);
	expect(line.b.take(120), ATHRILL_DEVICE_BUS_CANCELLED, 100, 0);
	expect(line.a.take(120), ATHRILL_DEVICE_BUS_STARTED, 100, 1);
	line.a.cancel(125, 1);
	line.work(240);
	expect(line.a.take(240), ATHRILL_DEVICE_BUS_SENT, 200, 1);
	expect(line.b.take(240), ATHRILL_DEVICE_BUS_RECEIVED, 200, 1);
	TEST_CHECK(line.a.nothing(240));
}

void can_immediate()
{
	CanLine line(40, false);
	book(line.b, 1, 1);
	book(line.a, 1, 2);
	expect(line.c.take(0), ATHRILL_DEVICE_BUS_RECEIVED, 0, 0);
	expect(line.c.take(0), ATHRILL_DEVICE_BUS_RECEIVED, 0, 0);
	expect(line.a.take(0), ATHRILL_DEVICE_BUS_RECEIVED, 0, 0);
	expect(line.a.take(101), ATHRILL_DEVICE_BUS_STARTED, 101, 0);
	expect(line.a.take(201), ATHRILL_DEVICE_BUS_SENT, 201, 0);
}

std::string can_run(unsigned cycle, unsigned shake)
{
	CanLine line(cycle);
	Meeting meeting(line.bus, 3);
	std::string records[3];
	auto machine = [&](const Port &port, unsigned n) {
		std::mt19937 random(15U + n);
		uint64_t next = random() % 80U;

		for (uint64_t now = 0; now <= 30000; now += cycle) {
			if (now != 0) {
				for (unsigned i = 0; i < (shake + n + now) % 7; i++) {
					std::this_thread::yield();
				}
				meeting.at(now);
			}
			while (next < now + cycle && next < 12000) {
				book(port, next, random() % 2048U, false, false, random() % 4U == 0);
				next += 80U + random() % 450U;
			}
			AthrillDeviceBusEvent e;
			while (module->ops->take(port.port, {now * US}, &e)) {
				records[n] += std::to_string(e.sender) + " " + std::to_string(e.request) + " " +
					std::to_string(e.kind) + " " + std::to_string(e.time.ns) + " " +
					std::to_string(e.frame.as.can.id) + "\n";
			}
		}
	};
	std::thread a(machine, std::cref(line.a), 0);
	std::thread b(machine, std::cref(line.b), 1);
	machine(line.c, 2);
	a.join();
	b.join();
	return records[0] + records[1] + records[2];
}

void can_random()
{
	const auto reference = can_run(40, 0);
	TEST_CHECK(reference.size() > 4000U);
	for (unsigned i = 1; i <= 10; i++) {
		TEST_CHECK(can_run(40, i) == reference);
		TEST_CHECK(can_run(1000, i) == reference);
	}
}

std::string fault_file(const std::string &entries)
{
	const std::string name = scratch + ".faults";
	write_file(name, "{\"faults\":[" + entries + "]}");
	return name;
}

std::vector<uint64_t> counts(AthrillDeviceBus *bus)
{
	std::vector<uint64_t> values;
	AthrillStateIo io{};
	io.mode = ATHRILL_STATE_SAVE;
	io.context = &values;
	io.value = [](void *context, const char *name, AthrillStateType type, void *field, uint64_t) -> uint64_t {
		if (std::strncmp(name, "count.", 6) == 0) {
			static_cast<std::vector<uint64_t> *>(context)->push_back(*static_cast<uint64_t *>(field));
		}
		return type == ATHRILL_STATE_TYPE_U64 ? *static_cast<uint64_t *>(field) : 0U;
	};
	AthrillStateParts parts{};
	parts.abi = ATHRILL_STATE_ABI;
	parts.mode = io.mode;
	parts.context = &io;
	parts.begin = [](void *context, const char *, const char *, const char *, uint32_t) -> const AthrillStateIo * {
		return static_cast<AthrillStateIo *>(context);
	};
	parts.end = [](void *) {};
	save_bus(bus, &parts);
	return values;
}

std::string cut_run(unsigned cycle, const std::string &file, bool reverse)
{
	Line line(cycle, 13, 10, file);
	std::mt19937 random(48);
	std::string record;
	for (unsigned t = 0; t < 10000; t += 10) {
		if (t != 0 && t % cycle == 0) {
			line.work(t);
		}
		const unsigned lengths[] = {1U + random() % 21U, 1U + random() % 21U};
		for (unsigned i = 0; i < 2; i++) {
			const unsigned n = reverse ? 1U - i : i;
			(n == 0 ? line.a : line.b).submit(t, t, lengths[n], std::string(1, static_cast<char>(t / 10)));
		}
	}
	for (unsigned t = 10000; t <= 22000; t += cycle) {
		line.work(t);
	}
	for (const Port *port : {&line.a, &line.b}) {
		while (port->next_ns() != NEVER) {
			const Seen seen = port->take(22000);
			const auto &e = seen.event;
			record += std::to_string(e.kind) + " " + std::to_string(e.sender) + " " + std::to_string(e.request) +
				" " + std::to_string(e.start.ns) + " " + std::to_string(e.end.ns) + " " +
				std::to_string(e.time.ns) + " " + seen.data + "\n";
		}
	}
	const auto saved = counts(line.bus);
	TEST_CHECK(saved.size() == 24U && saved[11] > 0U && saved[23] > 0U);
	for (auto value : saved) {
		record += std::to_string(value) + " ";
	}
	return record;
}

void db_48()
{
	const auto file = fault_file(R"({"at_us":10,"action":"cut"},{"at_us":20,"action":"join","from_port":0})");
	for (bool reverse : {false, true}) {
		Line line(10, 1, 10, file);
		for (unsigned t : {0U, 10U, 20U}) {
			(reverse ? line.b : line.a).submit(t, t, 5);
			(reverse ? line.a : line.b).submit(t, t, 5);
			line.work(t + 10);
		}
		for (const Port *port : {&line.a, &line.b}) {
			expect(port->take(30), ATHRILL_DEVICE_BUS_SENT, 5, 0);
			expect(port->take(30), ATHRILL_DEVICE_BUS_RECEIVED, 6, 0);
			expect(port->take(30), ATHRILL_DEVICE_BUS_SENT, 15, 1);
		}
		expect(line.a.take(30), ATHRILL_DEVICE_BUS_SENT, 25, 2);
		expect(line.b.take(30), ATHRILL_DEVICE_BUS_SENT, 25, 2);
		expect(line.b.take(30), ATHRILL_DEVICE_BUS_RECEIVED, 26, 2);
		TEST_CHECK(line.a.nothing(30) && line.b.nothing(30));
	}
	std::mt19937 random(48);
	std::string entries;
	for (unsigned t = 0; t < 12000; t += 1U + random() % 100U) {
		if (!entries.empty()) {
			entries += ",";
		}
		entries += "{\"at_us\":" + std::to_string(t) + ",\"action\":\"" + (random() % 2 ? "cut" : "join") +
			"\",\"from_port\":" + std::to_string(random() % 2) + "}";
	}
	fault_file(entries);
	const auto reference = cut_run(10, file, false);
	TEST_CHECK(cut_run(10, file, true) == reference);
	TEST_CHECK(cut_run(1000, file, true) == reference);
	std::remove(file.c_str());
}

void db_49()
{
	const auto file = fault_file(R"({"at_us":10,"action":"cut"},{"at_us":20,"action":"join"})");
	Line line(10, 3, 10, file);
	std::remove(file.c_str());
	line.a.submit(9, 9, 10, "a");
	line.a.submit(9, 9, 10, "b");
	line.a.submit(9, 9, 10, "c");
	for (unsigned t : {10U, 20U, 30U}) {
		line.work(t);
	}
	expect(line.a.take(40), ATHRILL_DEVICE_BUS_SENT, 19, 0);
	expect(line.a.take(40), ATHRILL_DEVICE_BUS_SENT, 29, 1);
	expect(line.a.take(40), ATHRILL_DEVICE_BUS_SENT, 39, 2);
	const auto first = line.b.take(40);
	expect(first, ATHRILL_DEVICE_BUS_RECEIVED, 22, 0);
	TEST_CHECK(first.data == "a");
	expect(line.b.take(42), ATHRILL_DEVICE_BUS_RECEIVED, 42, 2);
	TEST_CHECK(line.b.nothing(42));
}

void db_50()
{
	const auto file = fault_file(R"({"at_us":0,"action":"cut"},{"at_us":10,"action":"join"})");
	Line line(10, 0, 10, file);
	std::remove(file.c_str());
	line.b.state(0, 0);
	line.a.submit(0, 0, 5);
	line.b.close(5);
	line.a.submit(5, 5, 10);
	line.a.submit(5, 5, 1);
	line.work(10);
	line.work(20);
	expect(line.a.take(20), ATHRILL_DEVICE_BUS_SENT, 5, 0);
	expect(line.a.take(20), ATHRILL_DEVICE_BUS_SENT, 15, 1);
	expect(line.a.take(20), ATHRILL_DEVICE_BUS_SENT, 16, 2);
	TEST_CHECK(line.a.nothing(20) && line.b.nothing(20));
	const auto saved = counts(line.bus);
	TEST_CHECK(saved.size() == 24U && saved[2] == 1U && saved[3] == 0U && saved[11] == 2U);
}

void db_51()
{
	const auto file = fault_file(R"({"at_us":0,"action":"join"},{"at_us":0,"action":"cut"},
		{"at_us":0,"action":"cut"},{"at_us":5,"action":"join"},{"at_us":5,"action":"join"})");
	TEST_CHECK(create(serial(10, 0, file), 2, 0) == nullptr);
	Line line(10, 0, 10, file);
	std::remove(file.c_str());
	line.a.submit(0, 0, 5);
	line.a.submit(0, 0, 5);
	line.work(10);
	expect(line.b.take(10), ATHRILL_DEVICE_BUS_RECEIVED, 10, 1);
	TEST_CHECK(line.b.nothing(10));
}

void config()
{
	const char *const wrong[] = {
		"", "[]", "{\"buses\": 1}", "{\"buses\": [1]}", "{\"buses\": [", "{\"busses\": []}",
		"{\"buses\": [], \"more\": 1}",
		"{\"buses\": [{\"name\": \"a\"}]}",
		"{\"buses\": [{\"type\": \"serial\"}]}",
		"{\"buses\": [{\"name\": \"\", \"type\": \"serial\"}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"spi\"}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"can\", \"bits_per_second\": 0}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"cycle\": 10}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"cycle_us\": 0}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"cycle_us\": 15}]}",	// the window is 10 us
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"delay_us\": -1}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"delay_us\": 1.5}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"delay_us\": 99999999999999999999}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"delay_us\": 1, \"delay_us\": 2}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"ethernet\", \"bits_per_second\": 10}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"speed_mbps\": 10}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"faults\": \"\"}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"faults\": []}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"faults\": \"no-such-file.json\"}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\", \"faults\": \"x\", \"faults\": \"y\"}]}",
		"{\"buses\": [{\"name\": \"a\", \"type\": \"serial\"}, {\"name\": \"a\", \"type\": \"serial\"}]}",
	};

	for (const char *json : wrong) {
		if (create(json) != nullptr) {
			std::fprintf(stderr, "accepted: %s\n", json);
			TEST_CHECK(false);
		}
	}
	TEST_CHECK(module->create("no-such-file.json", 2, 10 * US) == nullptr);
	const std::string file = fault_file("");
	for (const std::string type : {"can", "ethernet", "radio"}) {
		TEST_CHECK(create("{\"buses\":[{\"name\":\"a\",\"type\":\"" + type + "\",\"faults\":\"" + file + "\"}]}") == nullptr);
	}
	const char *const bad_faults[] = {
		R"({})", R"({"faults":{}})", R"({"faults":[],"faults":[]})", R"({"faults":[],"other":1})",
		R"({"faults":[1]})", R"({"faults":[{"action":"cut"}]})", R"({"faults":[{"at_us":0}]})",
		R"({"faults":[{"at_us":0,"action":"stop"}]})", R"({"faults":[{"at_us":-1,"action":"cut"}]})",
		R"({"faults":[{"at_us":1000000001,"action":"cut"}]})", R"({"faults":[{"at_us":1.5,"action":"cut"}]})",
		R"({"faults":[{"at_us":0,"action":"cut","from_port":2}]})", R"({"faults":[{"at_us":0,"action":"cut","from_port":-1}]})",
		R"({"faults":[{"at_us":0,"action":"cut","port":0}]})", R"({"faults":[{"at_us":0,"at_us":1,"action":"cut"}]})",
		R"({"faults":[{"at_us":0,"action":"cut","action":"join"}]})",
		R"({"faults":[{"at_us":0,"action":"cut","from_port":0,"from_port":1}]})",
		R"({"faults":[{"at_us":10,"action":"cut"},{"at_us":9,"action":"join"}]})"
	};
	for (const auto json : bad_faults) {
		write_file(file, json);
		TEST_CHECK(create(serial(10, 0, file)) == nullptr);
	}
	fault_file("");
	const auto directory = std::filesystem::path("device-bus-config");
	const std::string before = scratch;
	std::filesystem::create_directory(directory);
	scratch = (directory / "buses.json").string();
	{
		Line line(10, 0, 10, std::filesystem::absolute(file).generic_string());
	}
	std::remove(file.c_str());
	write_file((directory / file).string(), R"({"faults":[{"at_us":1000000000,"action":"cut"}]})");
	{
		Line line(10, 0, 10, file);
	}
	std::filesystem::remove(directory / file);
	std::filesystem::remove(directory);
	scratch = before;
	AthrillDeviceBus *empty = create("{\"buses\": []}");
	TEST_CHECK(empty != nullptr);
	module->destroy(empty);
}
}

int main(int argc, char **argv)
{
	const std::map<std::string, void (*)()> cases = {
		{"DB-03", db_03}, {"DB-04", db_04}, {"DB-10", db_10}, {"DB-13", db_13}, {"DB-14", db_14}, {"DB-16", db_16},
		{"DB-21", db_21}, {"DB-22", db_22}, {"DB-24", db_24}, {"DB-25", db_25}, {"DB-27", db_27},
		{"DB-28", db_28}, {"DB-29", db_29}, {"DB-30", db_30}, {"DB-30-threads", db_30_threads},
		{"DB-24-ethernet", db_24_ethernet}, {"DB-17-ethernet", db_17_ethernet},
		{"DB-41", db_41}, {"DB-42", db_42}, {"DB-43", db_43}, {"DB-44", db_44}, {"DB-45", db_45},
		{"DB-46", db_46}, {"DB-47", db_47},
		{"DB-48", db_48}, {"DB-49", db_49}, {"DB-50", db_50}, {"DB-51", db_51},
		{"can-life", can_life}, {"can-immediate", can_immediate}, {"can-random", can_random},
		{"cycle", cycle}, {"ports", ports}, {"config", config},
	};

	TEST_CHECK(argc == 3);
	void *library = dlopen(argv[1], RTLD_NOW);
	if (library == nullptr) {
		std::fprintf(stderr, "%s\n", dlerror());
	}
	TEST_CHECK(library != nullptr);
	const auto get = reinterpret_cast<AthrillDeviceBusModuleFunction>(
		dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL));
	TEST_CHECK(get != nullptr);
	module = get();
	save_bus = reinterpret_cast<AthrillDeviceBusState>(dlsym(library, ATHRILL_DEVICE_BUS_STATE_SYMBOL));
	TEST_CHECK(save_bus != nullptr);
	TEST_CHECK(module->magic == ATHRILL_DEVICE_BUS_MODULE_MAGIC && module->abi == ATHRILL_DEVICE_BUS_MODULE_ABI);
	TEST_CHECK(cases.count(argv[2]) == 1U);
	scratch = std::string("device-bus-") + argv[2] + ".json";
	cases.at(argv[2])();
	return 0;
}
