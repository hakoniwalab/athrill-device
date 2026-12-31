/*
 * The UART models on athrill-device-bus: a USART of an STM32 at 216 MHz and a PL011 of an Armv8-A at 100 MHz, each in a
 * device runtime of its own, on the bus module as athrill3 loads it. Expected clocks are worked out from the registers
 * and docs/device-bus.md, not from running the models. The same machines also test virtio_net on Ethernet.
 * SPDX-License-Identifier: MIT
 */
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <dlfcn.h>

extern "C" {
#include "athrill_device_if.h"
}
#include "test_check.h"

namespace {
constexpr uint64_t US = 1000;
constexpr uint64_t STM32_HZ = 216000000;
constexpr uint64_t ARM_HZ = 100000000;
constexpr uint64_t USART2 = 0x40004400;
constexpr uint64_t PL011 = 0x09010000;
constexpr uint64_t NETWORK = 0x0A003E00;

// STM32: 54 MHz / 59 = 915254 baud, 10 bits are 2360 clocks. PL011: 24 MHz / 16 / (1 + 40 / 64) = 923076 baud, 10 bits
// are 1083 clocks. A real pair set to 921600 baud differs in the same way.
constexpr uint64_t STM32_FRAME = 2360;
constexpr uint64_t PL011_FRAME = 1083;

const AthrillDeviceBusModule *module;
std::string scratch;

// A Devicetree blob, written as in the Devicetree Specification, chapter 5.
class Tree {
public:
	void begin(const std::string &name)
	{
		word(1);
		text(structure, name);
	}
	void end() { word(2); }
	void cells(const std::string &name, const std::vector<uint32_t> &values)
	{
		property(name, values.size() * 4U);
		for (const uint32_t value : values) {
			word(value);
		}
	}
	void words(const std::string &name, const std::string &value)
	{
		property(name, value.size() + 1U);
		text(structure, value);
	}
	std::string blob()
	{
		std::string result;
		std::string rest(16, '\0');

		word(9);
		const uint32_t total = static_cast<uint32_t>(56U + structure.size() + names.size());
		for (const uint32_t value : {0xD00DFEEDU, total, 56U, static_cast<uint32_t>(56U + structure.size()), 40U, 17U, 16U,
			0U, static_cast<uint32_t>(names.size()), static_cast<uint32_t>(structure.size())}) {
			add(result, value);
		}
		return result + rest + structure + names;
	}

private:
	static void add(std::string &to, uint32_t value)
	{
		for (int shift = 24; shift >= 0; shift -= 8) {
			to.push_back(static_cast<char>(value >> shift));
		}
	}
	static void text(std::string &to, const std::string &value)
	{
		to += value;
		to.append(4U - (value.size() % 4U), '\0');
	}
	void word(uint32_t value) { add(structure, value); }
	void property(const std::string &name, size_t size)
	{
		word(3);
		word(static_cast<uint32_t>(size));
		word(static_cast<uint32_t>(names.size()));
		names += name + '\0';
	}

	std::string structure;
	std::string names;
};

struct Board {
	bool stm32;
	std::string bus = "telem1";
	std::string clock = "provider";		// of the PL011: provider, node or none
	bool other_device = false;		// athrill,bus on a device that has no port
	std::map<std::string, std::string> host;	// the configuration of the host
	bool h7 = false;
	bool ethernet = false;
	bool radio = false;			// instead a Bluetooth chip, at a UART above 4 GiB
};

std::string tree_of(const Board &board)
{
	Tree tree;

	tree.begin("");
	tree.words("compatible", "test");
	tree.cells("#address-cells", {board.radio ? 2U : 1U});
	tree.cells("#size-cells", {1});
	tree.cells("interrupt-parent", {1});
	tree.begin("interrupts");
	tree.words("compatible", "test,interrupts");
	tree.cells("#interrupt-cells", {1});
	tree.cells("phandle", {1});
	tree.end();
	if (board.ethernet) {
		tree.begin("ethernet");
		tree.words("compatible", "virtio,mmio");
		tree.cells("reg", {NETWORK, 0x200});
		tree.cells("interrupts", {5});
		if (!board.bus.empty()) {
			tree.words("athrill,bus", board.bus);
		}
		tree.end();
		tree.end();
		return tree.blob();
	}
	if (board.radio) {
		tree.begin("gpio");
		tree.words("compatible", "brcm,brcmstb-gpio");
		tree.cells("reg", {0x10, 0x7D508500, 0x40});
		tree.cells("gpio-controller", {});
		tree.cells("#gpio-cells", {2});
		tree.cells("brcm,gpio-bank-widths", {32});
		tree.cells("phandle", {3});
		tree.end();
		tree.begin("serial");
		tree.words("compatible", "brcm,bcm7271-uart");
		tree.cells("reg", {0x10, 0x7D50C000, 0x20});
		tree.cells("interrupts", {5});
		tree.cells("clock-frequency", {96000000});
		tree.begin("bluetooth");
		tree.words("compatible", "brcm,bcm43438-bt");
		tree.cells("shutdown-gpios", {3, 29, 0});
		tree.words("athrill,bus", board.bus);
		tree.end();
		tree.end();
		tree.end();
		return tree.blob();
	}
	tree.begin("clock");
	tree.words("compatible", "fixed-clock");
	tree.cells("#clock-cells", {0});
	tree.cells("clock-frequency", {24000000});
	tree.cells("phandle", {2});
	tree.end();
	tree.begin("serial");
	tree.words("compatible", board.stm32 ? "st,stm32-usart" : "arm,pl011");
	tree.cells("reg", {static_cast<uint32_t>(board.stm32 ? USART2 : PL011), board.stm32 ? 0x400U : 0x1000U});
	tree.cells("interrupts", {5});
	if (board.h7) {
		tree.cells("athrill,stm32h7-uart", {});
	}
	if (!board.stm32 && board.clock == "provider") {
		tree.cells("clocks", {2, 2});
	}
	if (!board.stm32 && board.clock == "node") {
		tree.cells("clock-frequency", {24000000});
	}
	if (!board.bus.empty()) {
		tree.words("athrill,bus", board.bus);
	}
	tree.end();
	if (board.other_device) {
		tree.begin("watchdog");
		tree.words("compatible", "st,stm32-watchdog");
		tree.cells("reg", {0x40003000, 0x400});
		tree.words("athrill,bus", "telem1");
		tree.end();
	}
	tree.end();
	return tree.blob();
}

// One machine: its device runtime, its clock and a program that polls.
class Machine {
public:
	struct Seen {
		uint64_t clock;
		char data;
	};

	Machine(const Board &its_board, AthrillDeviceBus *bus, uint32_t its_number)
		: board(its_board), hz(its_board.stm32 ? STM32_HZ : ARM_HZ), number(its_number)
	{
		options.host_value_count = 0;
		if (bus != nullptr) {
			options.bus = {module->ops, bus, number};
		}
	}
	~Machine() { athrill_device_destroy(runtime); }

	bool build()
	{
		const std::string path = scratch + ".dtb";
		std::FILE *file = std::fopen(path.c_str(), "wb");
		const std::string blob = tree_of(board);
		static const char *const targets[] = {"test,interrupts", "test"};

		TEST_CHECK(file != nullptr && std::fwrite(blob.data(), 1, blob.size(), file) == blob.size());
		std::fclose(file);
		options.dtb_path = path.c_str();
		options.target_compatibles = targets;
		options.target_compatible_count = 2;
		const bool built = athrill_device_rebuild(runtime, &options, &ops, this, &runtime) == 0;
		std::remove(path.c_str());
		return built;
	}
	void write(uint32_t offset, uint32_t value)
	{
		TEST_CHECK(window->write(instance, base() + offset, 4, value) == 0);
	}
	uint32_t read(uint32_t offset)
	{
		uint64 value = 0;

		TEST_CHECK(window->read(instance, base() + offset, 4, &value) == 0);
		return static_cast<uint32_t>(value);
	}
	// 921600 baud, 8 data bits, no parity, one stop bit
	void configure()
	{
		if (board.stm32) {
			write(0x0C, 59);
			write(0x00, 0x8D);		// TXEIE, TE, RE, UE
			return;
		}
		write(0x24, 1);
		write(0x28, 40);
		write(0x2C, 0x70);			// 8 bits, FIFO
		write(0x30, 0x301);
	}
	void receiver(bool on) { board.stm32 ? write(0x00, on ? 0x8D : 0x89) : write(0x30, on ? 0x301 : 0x101); }
	// Up to a time at which all wait for each other.
	void run_to(uint64_t boundary_ns)
	{
		while (!ended && time() < boundary_ns) {
			AthrillDeviceTickResult result{};

			TEST_CHECK(athrill_device_tick(runtime, now, &result) == 0);
			again = false;
			program();
			uint64_t next = now + (again ? 1U : std::min<uint64_t>(result.next_event_interval, hz));
			next = std::min(next, first_clock_at(boundary_ns));
			for (const auto &one : plan) {
				next = one.first > now ? std::min(next, one.first) : next;
			}
			now = next;
		}
	}
	uint64_t time() const { return static_cast<uint64_t>(static_cast<unsigned __int128>(now) * 1000000000U / hz); }
	uint64_t first_clock_at(uint64_t ns) const
	{
		return static_cast<uint64_t>((static_cast<unsigned __int128>(ns) * hz + 999999999U) / 1000000000U);
	}

	Board board;
	uint64_t hz;
	uint32_t number;
	uint64_t now = 0;
	bool ended = false;
	std::map<uint64_t, std::function<void()>> plan;	// by clock
	std::string to_send;
	bool reads = true;
	std::vector<Seen> seen;
	std::string console;
	std::vector<uint8_t> memory;
	std::vector<uint64_t> irq_clocks;
	uint64_t interrupts = 0;
	AthrillDeviceRuntime *runtime = nullptr;
	AthrillDeviceBuildOptions options{};

	std::string text() const
	{
		std::string result;

		for (const auto &one : seen) {
			result.push_back(one.data);
		}
		return result;
	}

private:
	static const AthrillDeviceTargetOps ops;

	uint64_t base() const
	{
		if (board.ethernet) {
			return NETWORK;
		}
		return board.stm32 ? USART2 : PL011;
	}
	void program()
	{
		const auto action = plan.find(now);

		if (action != plan.end()) {
			action->second();
		}
		if (board.ethernet) {
			return;
		}
		if (reads && (board.stm32 ? (read(0x1C) & 0x20U) != 0U : (read(0x18) & 0x10U) == 0U)) {
			seen.push_back({now, static_cast<char>(read(board.stm32 ? 0x24 : 0x00))});
		}
		if (!to_send.empty() && (!board.stm32 || (read(0x1C) & 0x80U) != 0U)) {
			write(board.stm32 ? 0x28 : 0x00, static_cast<uint8_t>(to_send[0]));
			to_send.erase(0, 1);
			again = true;
		}
	}

	const AthrillDeviceMmioOps *window = nullptr;
	void *instance = nullptr;
	bool again = false;
};

Machine &of(void *target)
{
	return *static_cast<Machine *>(target);
}

const AthrillDeviceTargetOps Machine::ops = [] {
	AthrillDeviceTargetOps table{};

	table.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	table.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	table.struct_size = sizeof(table);
	table.mmio_register = [](void *target, uint64 address, uint64, const AthrillDeviceMmioOps *mmio, void *instance,
		AthrillDeviceMmioToken *token) -> sint32 {
		if (address == of(target).base()) {
			of(target).window = mmio;
			of(target).instance = instance;
		}
		token->value = address;
		return 0;
	};
	table.mmio_unregister = [](void *, AthrillDeviceMmioToken) {};
	table.irq_resolve = [](void *, const AthrillDeviceSpecifier *, AthrillDeviceIrqLine *line) -> sint32 {
		line->value = 5;
		return 0;
	};
	table.irq_set = [](void *target, AthrillDeviceIrqLine, std_bool level) -> sint32 {
		of(target).interrupts++;
		if (of(target).board.ethernet && level) {
			of(target).irq_clocks.push_back(of(target).now);
		}
		return 0;
	};
	table.memory_read = [](void *target, uint64 address, void *data, uint32 size) -> sint32 {
		auto &memory = of(target).memory;

		TEST_CHECK(address + size <= memory.size());
		std::memcpy(data, &memory[address], size);
		return 0;
	};
	table.memory_write = [](void *target, uint64 address, const void *data, uint32 size) -> sint32 {
		auto &memory = of(target).memory;

		TEST_CHECK(address + size <= memory.size());
		std::memcpy(&memory[address], data, size);
		return 0;
	};
	table.irq_is_active = [](void *, AthrillDeviceIrqLine) -> std_bool { return FALSE; };
	table.time_now = [](void *target) -> uint64 { return of(target).now; };
	table.time_frequency_hz = [](void *target) -> uint64 { return of(target).hz; };
	table.host_value = [](void *target, const char *key, const char **value) -> sint32 {
		const auto found = of(target).board.host.find(key);

		if (found == of(target).board.host.end()) {
			return -1;
		}
		*value = found->second.c_str();
		return 0;
	};
	table.console_write = [](void *target, uint32, uint8 data) -> sint32 {
		of(target).console.push_back(static_cast<char>(data));
		return 0;
	};
	table.end_batch = [](void *target) { of(target).again = true; };
	return table;
}();

AthrillDeviceBus *create_bus(uint64_t cycle_us, uint64_t delay_us, const char *type = "serial")
{
	const std::string path = scratch + ".json";
	std::FILE *file = std::fopen(path.c_str(), "wb");

	TEST_CHECK(file != nullptr);
	std::fprintf(file,
		"{\"buses\": [{\"name\": \"telem1\", \"type\": \"%s\", \"cycle_us\": %llu, \"delay_us\": %llu}]}", type,
		static_cast<unsigned long long>(cycle_us), static_cast<unsigned long long>(delay_us));
	std::fclose(file);
	AthrillDeviceBus *bus = module->create(path.c_str(), 2, cycle_us * US);
	TEST_CHECK(bus != nullptr);
	std::remove(path.c_str());
	return bus;
}

enum class Order { stm32_first, arm_first, threads };

struct Pair {
	uint64_t cycle_us;
	AthrillDeviceBus *bus;
	Machine stm32;
	Machine arm;
	uint64_t boundary = 0;

	explicit Pair(uint64_t cycle = 1000, uint64_t delay = 1000, const Board &board = {true})
		: cycle_us(cycle), bus(create_bus(cycle, delay)), stm32(board, bus, 0), arm({false}, bus, 1)
	{
		TEST_CHECK(stm32.build() && arm.build() && module->ready(bus) == 1);
		stm32.configure();
		arm.configure();
	}
	~Pair() { module->destroy(bus); }
	// The order in which the host runs the machines must not matter, nor whether they run at the same time.
	void run(uint64_t until_us, Order order = Order::stm32_first)
	{
		while (boundary < until_us * US) {
			boundary += cycle_us * US;
			if (order == Order::threads) {
				std::thread other([this] { arm.run_to(boundary); });

				stm32.run_to(boundary);
				other.join();
			} else {
				(order == Order::arm_first ? arm : stm32).run_to(boundary);
				(order == Order::arm_first ? stm32 : arm).run_to(boundary);
			}
			module->work(bus, {boundary});
		}
	}
};

// One character each way: start, its time on the line, the delay, and the first clock that is not before (DB-11, DB-22)
void test_one()
{
	Pair pair;

	pair.stm32.plan[0] = [&] { pair.stm32.to_send = "A"; };
	pair.arm.plan[100] = [&] { pair.arm.to_send = "b"; };
	pair.run(3000);
	// 2360 clocks of 216 MHz end at 10925 ns. With 1 ms: 1010925 ns, clock 101092.5 of 100 MHz.
	TEST_CHECK(pair.arm.text() == "A" && pair.arm.seen[0].clock == 101093U);
	// Clock 100 of 100 MHz is 1000 ns. With 10830 ns and 1 ms: 1011830 ns, clock 218555.28 of 216 MHz.
	TEST_CHECK(pair.stm32.text() == "b" && pair.stm32.seen[0].clock == 218556U);
}

// Both ends send without a pause. Every character arrives at its own clock.
void stream(uint64_t cycle_us, uint64_t delay_us, Order order)
{
	Pair pair(cycle_us, delay_us);
	std::string down;
	std::string up;

	for (unsigned i = 0; i < 2000U; i++) {
		down.push_back(static_cast<char>('0' + i % 70U));
		up.push_back(static_cast<char>('0' + i % 61U));
	}
	pair.stm32.to_send = down;
	pair.arm.to_send = up;
	pair.run(30000, order);
	TEST_CHECK(pair.arm.text() == down);
	TEST_CHECK(pair.stm32.text() == up);
	for (uint64_t i = 0; i < down.size(); i++) {
		// the frames follow each other in the shift register
		const uint64_t arrival = (i + 1U) * STM32_FRAME * 1000U / 216U + delay_us * US;
		TEST_CHECK(pair.arm.seen[i].clock == pair.arm.first_clock_at(arrival));
	}
	for (uint64_t i = 0; i < up.size(); i++) {
		// the program writes them much faster than the line: they follow each other on the bus
		const uint64_t arrival = (i + 1U) * PL011_FRAME * 10U + delay_us * US;
		TEST_CHECK(pair.stm32.seen[i].clock == pair.stm32.first_clock_at(arrival));
	}
}

void test_stream()
{
	stream(1000, 1000, Order::stm32_first);
	stream(1000, 1000, Order::arm_first);
	stream(1000, 1000, Order::threads);
	stream(500, 2000, Order::stm32_first);
	stream(10, 0, Order::stm32_first);			// the cycle is shorter than a character: exact without a delay (DB-29)
}

// A receiver with another speed or format reads nothing, as on a real line, and says so.
void test_settings()
{
	Pair pair;

	pair.arm.plan[0] = [&] { pair.arm.write(0x24, 13); };		// about 115200 baud
	pair.stm32.plan[0] = [&] { pair.stm32.to_send = "lost"; };
	pair.arm.plan[200000] = [&] { pair.arm.write(0x24, 1); };
	pair.stm32.plan[432000] = [&] { pair.stm32.to_send = "read"; };
	pair.run(6000);
	TEST_CHECK(pair.arm.text() == "read");
	pair.arm.write(0x2C, 0x76);		// 8 data bits, even parity
	pair.stm32.to_send = "no";
	pair.run(9000);
	TEST_CHECK(pair.arm.text() == "read");
	pair.stm32.write(0x00, 0x148D & ~0x80U);	// a word of 9 bits with the parity bit, even
	pair.stm32.to_send = "yes";
	pair.arm.to_send = "too";
	pair.run(12000);
	TEST_CHECK(pair.arm.text() == "readyes" && pair.stm32.text() == "too");
}

// What starts while the receiver is off is lost, and so is what ends then. What was received waits for the program.
void test_receiver()
{
	for (const bool to_arm : {true, false}) {
		Pair pair;
		Machine &from = to_arm ? pair.stm32 : pair.arm;
		Machine &to = to_arm ? pair.arm : pair.stm32;

		to.receiver(false);
		from.to_send = "lost";
		pair.run(3000);
		TEST_CHECK(to.seen.empty());
		to.receiver(true);
		to.reads = false;
		from.to_send = to_arm ? "kept" : "k";		// the FIFO of the PL011 holds 32, RDR of the F7 one
		pair.run(6000);
		TEST_CHECK(to.seen.empty());
		to.reads = true;
		pair.run(8000);
		TEST_CHECK(to.text() == (to_arm ? "kept" : "k"));
	}
	Pair pair;

	pair.arm.to_send = "x";
	pair.stm32.plan[218000] = [&] { pair.stm32.receiver(false); };		// it arrives at clock 218340
	pair.stm32.plan[219000] = [&] { pair.stm32.receiver(true); };
	pair.run(3000);
	TEST_CHECK(pair.stm32.seen.empty());
}

constexpr uint32_t ORE = 0x08;
constexpr uint32_t RXNE = 0x20;

// The program of an STM32 that reads too late loses characters, as on the chip (RM0410 34.5.3).
void test_overrun()
{
	// Characters written at clock 0 arrive at 1010830 ns and 1021660 ns: clocks 218340 and 220679 of 216 MHz.
	for (const bool late : {false, true}) {
		Pair pair;
		Machine &stm32 = pair.stm32;
		char first = 0;

		stm32.reads = false;
		pair.arm.to_send = "ab";
		stm32.plan[late ? 220679 : 220678] = [&] { first = static_cast<char>(stm32.read(0x24)); };
		pair.run(3000);
		TEST_CHECK(first == 'a');
		TEST_CHECK((stm32.read(0x1C) & (ORE | RXNE)) == (late ? ORE : RXNE));
		TEST_CHECK(late || stm32.read(0x24) == 'b');
	}
	{
		Pair pair;
		Machine &stm32 = pair.stm32;

		stm32.reads = false;
		pair.arm.to_send = "abcd";
		pair.run(3000);
		TEST_CHECK((stm32.read(0x1C) & (ORE | RXNE)) == (ORE | RXNE));
		TEST_CHECK(stm32.read(0x24) == 'a');				// the first is kept, the rest is lost
		TEST_CHECK((stm32.read(0x1C) & (ORE | RXNE)) == ORE);
		pair.arm.to_send = "e";					// with ORE still set, reception goes on
		pair.run(6000);
		TEST_CHECK((stm32.read(0x1C) & (ORE | RXNE)) == (ORE | RXNE) && stm32.read(0x24) == 'e');
		stm32.write(0x20, ORE);
		TEST_CHECK((stm32.read(0x1C) & ORE) == 0U);
		stm32.write(0x08, 1U << 12);				// OVRDIS: the last one replaces
		pair.arm.to_send = "fgh";
		pair.run(9000);
		TEST_CHECK((stm32.read(0x1C) & (ORE | RXNE)) == RXNE && stm32.read(0x24) == 'h');
	}
}

// ORE interrupts with RXNEIE or EIE, until ORECF.
void test_overrun_interrupt()
{
	for (const char *enabled : {"none", "EIE", "RXNEIE"}) {
		const bool by_error = std::strcmp(enabled, "EIE") == 0;
		const bool by_receive = std::strcmp(enabled, "RXNEIE") == 0;
		Pair pair;
		Machine &stm32 = pair.stm32;

		stm32.reads = false;
		stm32.write(0x00, by_receive ? 0x2D : 0x0D);
		stm32.write(0x08, by_error ? 1 : 0);
		pair.arm.to_send = "ab";
		pair.run(3000);
		TEST_CHECK(stm32.read(0x24) == 'a');			// RXNE is off, ORE is on
		stm32.interrupts = 0;
		pair.arm.to_send = "c";
		pair.run(4000);						// it arrives in the next window
		TEST_CHECK((stm32.interrupts != 0U) == (by_error || by_receive));
		stm32.write(0x20, ORE);
		stm32.interrupts = 0;
		pair.run(5000);
		TEST_CHECK((stm32.interrupts != 0U) == by_receive);	// for "c" in RDR
		TEST_CHECK(stm32.read(0x24) == 'c');
	}
}

// The H7 has a FIFO of 16 when the program enables it.
void test_fifo()
{
	const std::string sent = "0123456789abcdefgh";

	for (const bool fifo : {false, true}) {
		Board board{true};

		board.h7 = true;
		Pair pair(1000, 1000, board);
		Machine &stm32 = pair.stm32;

		stm32.write(0x00, fifo ? 0x2000008D : 0x8D);
		stm32.reads = false;
		pair.arm.to_send = sent;
		pair.run(3000);
		TEST_CHECK((stm32.read(0x1C) & ORE) != 0U);
		stm32.reads = true;
		pair.run(4000);
		TEST_CHECK(stm32.text() == sent.substr(0, fifo ? 16 : 1));
		stm32.reads = false;
		pair.arm.to_send = "xyz";
		pair.run(7000);
		stm32.write(0x18, 0x08);				// RXFRQ empties it
		stm32.reads = true;
		pair.run(8000);
		TEST_CHECK(stm32.text() == sent.substr(0, fifo ? 16 : 1));
	}
}

// The console UART on a bus: what is sent is on the console too, but nothing of the host's input or speed-up is used.
void test_console()
{
	const std::string path = scratch + ".input";
	std::FILE *file = std::fopen(path.c_str(), "wb");

	TEST_CHECK(file != nullptr);
	std::fputs("typed", file);
	std::fclose(file);
	Board board{true};
	board.host = {{"DEVICE_CONFIG_STM32_CONSOLE_UART", "2"}, {"DEVICE_CONFIG_STM32_UART_RX_FILE", path},
		{"DEVICE_CONFIG_STM32_UART_TX_INSTANT", "1"}, {"DEVICE_CONFIG_STM32_UART_RX_DELAY_MS", "2"}};
	{
		Machine alone(board, nullptr, 0);

		TEST_CHECK(alone.build());
		alone.configure();
		alone.run_to(5000 * US);
		TEST_CHECK(alone.text() == "typed");			// as before
	}
	Pair pair(1000, 1000, board);

	(void)athrill_device_console_input(pair.stm32.runtime, 0, 'k');
	pair.stm32.to_send = "AB";
	pair.arm.to_send = "line";
	pair.run(5000);
	std::remove(path.c_str());
	TEST_CHECK(pair.stm32.text() == "line" && pair.stm32.seen[0].clock == 218340U);	// no delay of the input file
	TEST_CHECK(pair.arm.text() == "AB" && pair.stm32.console == "AB");
	TEST_CHECK(pair.arm.seen[1].clock == pair.arm.first_clock_at(2U * STM32_FRAME * 1000U / 216U + 1000U * US));
}

// After a reset, and after its devices are built anew, a machine has the same port, and works when it is set up again.
void test_reset()
{
	for (const bool rebuilt : {false, true}) {
		for (const bool stm32 : {true, false}) {
			Pair pair;
			Machine &again = stm32 ? pair.stm32 : pair.arm;
			Machine &other = stm32 ? pair.arm : pair.stm32;

			again.to_send = "before";
			pair.run(3000);
			TEST_CHECK(other.text() == "before");
			TEST_CHECK(rebuilt ? again.build() : athrill_device_reset(again.runtime) == 0);
			other.to_send = "lost";
			pair.run(6000);
			TEST_CHECK(again.seen.empty());
			again.configure();
			other.to_send = "back";
			again.to_send = "after";
			pair.run(9000);
			TEST_CHECK(again.text() == "back" && other.text() == "beforeafter");
		}
	}
}

// The other machine goes on when one has ended.
void test_end()
{
	Pair pair;

	pair.arm.to_send = "last";
	pair.run(1000);
	athrill_device_finish(pair.arm.runtime);
	pair.arm.ended = true;
	pair.stm32.to_send = "nobody";
	pair.run(5000);
	TEST_CHECK(pair.stm32.text() == "last" && pair.stm32.to_send.empty());
}

// Without a common time (--max-delay-usec 0) characters arrive as soon as the other machine looks.
void test_without_time()
{
	const std::string path = scratch + ".json";
	std::FILE *file = std::fopen(path.c_str(), "wb");

	TEST_CHECK(file != nullptr);
	std::fputs("{\"buses\": [{\"name\": \"telem1\", \"type\": \"serial\"}]}", file);
	std::fclose(file);
	AthrillDeviceBus *bus = module->create(path.c_str(), 2, 0);
	std::remove(path.c_str());
	{
		Machine stm32({true}, bus, 0);
		Machine arm({false}, bus, 1);

		TEST_CHECK(stm32.build() && arm.build() && module->ready(bus) == 1);
		stm32.configure();
		arm.configure();
		stm32.to_send = "early";
		stm32.run_to(5000 * US);
		arm.to_send = "answer";
		arm.run_to(1000 * US);
		stm32.run_to(6000 * US);
		TEST_CHECK(arm.text() == "early" && stm32.text() == "answer");
		// They do not come at one clock, but as fast as the line: nothing is overrun.
		TEST_CHECK(stm32.seen[1].clock - stm32.seen[0].clock == 2340U);	// 10830 ns
	}
	module->destroy(bus);
}

// The same Devicetree runs without a bus.
void test_alone()
{
	Machine arm({false}, nullptr, 0);
	Machine stm32({true}, nullptr, 0);

	TEST_CHECK(arm.build() && stm32.build());
	arm.configure();
	stm32.configure();
	arm.to_send = "console";
	stm32.to_send = "nowhere";
	arm.run_to(1000 * US);
	stm32.run_to(1000 * US);
	TEST_CHECK(arm.console == "console" && stm32.to_send.empty());
}

// A driver with two split queues of four buffers each.
struct Network : Machine {
	Network(AthrillDeviceBus *bus, uint32_t number, uint64_t frequency, bool named = true)
		: Machine({false}, bus, number)
	{
		board.ethernet = true;
		board.bus = named ? "lan" : "";
		hz = frequency;
		memory.resize(0x5000);
	}

	void put(uint32_t at, uint32_t value)
	{
		for (unsigned i = 0; i < 4; i++) {
			memory[at + i] = static_cast<uint8_t>(value >> (8U * i));
		}
	}
	uint32_t get(uint32_t at) const
	{
		uint32_t value = 0;

		for (unsigned i = 0; i < 4; i++) {
			value |= static_cast<uint32_t>(memory[at + i]) << (8U * i);
		}
		return value;
	}
	void start()
	{
		write(0x70, 0);
		std::fill(memory.begin(), memory.end(), 0);
		write(0x70, 1);
		write(0x70, 3);
		write(0x24, 1);
		write(0x20, 1);			// version 1
		write(0x70, 11);
		for (uint32_t q = 0; q < 2; q++) {
			write(0x30, q);
			write(0x38, 4);
			write(0x80, 0x100 + 0x300 * q);
			write(0x90, 0x200 + 0x300 * q);
			write(0xA0, 0x300 + 0x300 * q);
			write(0x44, 1);
		}
		write(0x70, 15);		// driver ready
	}
	void offer(uint32_t q, uint32_t index, uint32_t size)
	{
		const uint32_t desc = 0x100 + 0x300 * q + 16 * index;
		const uint32_t available = 0x200 + 0x300 * q;
		const uint32_t buffer = 0x1000 + 0x800 * (4 * q + index);

		put(desc, buffer);
		put(desc + 8, size);
		put(desc + 12, q == 0 ? 2 : 0);		// writable for receive
		put(available + 4 + 2 * index, index);
		put(available + 2, index + 1);
	}
	void send(uint32_t index, const std::string &frame)
	{
		offer(1, index, 12 + static_cast<uint32_t>(frame.size()));
		std::memcpy(&memory[0x300C + 0x800 * index], frame.data(), frame.size());
	}
	void notify()
	{
		write(0x50, 1);
		TEST_CHECK(memory[0x602] == memory[0x502]);	// all back at once
		write(0x64, 1);
		irq_clocks.clear();
	}
	void check(uint32_t index, const std::string &frame)
	{
		const uint32_t buffer = 0x1000 + 0x800 * index;

		TEST_CHECK(memory[0x302] > index && get(0x304 + 8 * index) == index);
		TEST_CHECK(get(0x308 + 8 * index) == 12 + frame.size());
		TEST_CHECK(get(buffer) == 0 && get(buffer + 4) == 0 && get(buffer + 8) == 0x10000);
		TEST_CHECK(std::memcmp(&memory[buffer + 12], frame.data(), frame.size()) == 0);
		write(0x64, 1);
	}
	uint64_t tick()
	{
		AthrillDeviceTickResult result{};

		TEST_CHECK(athrill_device_tick(runtime, now, &result) == 0);
		return result.next_event_interval;
	}
};

AthrillDeviceBus *lan()
{
	const std::string path = scratch + ".json";
	std::FILE *file = std::fopen(path.c_str(), "wb");

	TEST_CHECK(file != nullptr);
	std::fputs("{\"buses\":[{\"name\":\"lan\",\"type\":\"ethernet\",\"cycle_us\":1,\"delay_us\":1,"
		"\"speed_mbps\":100}]}", file);
	std::fclose(file);
	AthrillDeviceBus *bus = module->create(path.c_str(), 2, US);
	std::remove(path.c_str());
	TEST_CHECK(bus != nullptr);
	return bus;
}

// DB-10, DB-11, DB-22, DB-24, DB-29: two drivers, one notify for two frames, and one frame the other way.
void exchange(Order order)
{
	AthrillDeviceBus *bus = lan();
	Network a(bus, 0, 100000000);
	Network b(bus, 1, 24000000);
	const std::string first = "BBBBBBDDDDDD12";
	const std::string second = first + std::string(86, 'x');
	const std::string reply = "DDDDDDBBBBBB12" + std::string(47, 'y');

	a.board.host["DEVICE_CONFIG_ETHERNET_TCP_PORT"] = "invalid";	// ignored even before parsing
	TEST_CHECK(a.build() && b.build() && module->ready(bus) == 1);
	for (Network *net : {&a, &b}) {
		TEST_CHECK(net->read(0x104) >> 16U == 1U && net->tick() == ATHRILL_DEVICE_NO_EVENT);
		net->start();
		net->offer(0, 0, 1530);
	}
	b.offer(0, 1, 1530);
	a.send(0, first);
	a.send(1, second);
	b.send(0, reply);
	a.plan[10] = [&] { a.notify(); };
	b.plan[3] = [&] { b.notify(); };
	// A at 100 ns. (8 + 60 + 4 + 12) * 8 = 672 bits, then (8 + 100 + 4 + 12) * 8 = 992 bits.
	// At 100 Mbit/s these take 6720 and 9920 ns. With 1000 ns delay: 7820 and 17740 ns.
	// At 24 MHz these are clocks 187.68 and 425.76, seen at 188 and 426.
	b.plan[188] = [&] { b.check(0, first); };
	b.plan[426] = [&] { b.check(1, second); };
	// B at clock 3. (8 + 61 + 4 + 12) * 8 = 680 bits, 6800 ns, 163.2 clocks rounded up to 164.
	// Clock 167 starts at 6958 ns. With 1000 ns delay: 7958 ns, clock 795.8 of 100 MHz, seen at 796.
	a.plan[796] = [&] { a.check(0, reply); };
	for (uint64_t boundary = US; boundary <= 18 * US; boundary += US) {
		if (order == Order::threads) {
			std::thread other([&] { b.run_to(boundary); });

			a.run_to(boundary);
			other.join();
		}
		else {
			(order == Order::arm_first ? b : a).run_to(boundary);
			(order == Order::arm_first ? a : b).run_to(boundary);
		}
		module->work(bus, {boundary});
	}
	TEST_CHECK(a.irq_clocks == std::vector<uint64_t>{796});
	TEST_CHECK(b.irq_clocks == std::vector<uint64_t>({188, 426}));
	TEST_CHECK(a.tick() == ATHRILL_DEVICE_NO_EVENT && b.tick() == ATHRILL_DEVICE_NO_EVENT);
	module->destroy(bus);
}

void test_ethernet()
{
	exchange(Order::stm32_first);
	exchange(Order::arm_first);
	exchange(Order::threads);
}

// DB-14, DB-17: the port listens when the driver is ready. Only a buffer at arrival can take the frame.
void test_ethernet_loss()
{
	AthrillDeviceBus *bus = lan();
	Network net(bus, 0, ARM_HZ);
	auto *port = module->ops->open(bus, 1, "lan", 0x1000, ATHRILL_DEVICE_BUS_ETHERNET);
	const std::string data = "BBBBBBDDDDDD12";
	const auto send = [&](uint64_t us, const std::string &bytes) {
		AthrillDeviceBusFrame frame{};
		const AthrillSimTime start{us * US};

		frame.data = reinterpret_cast<const uint8_t *>(bytes.data());
		frame.size = static_cast<uint32_t>(bytes.size());
		module->ops->submit(port, start, start, US, &frame);
		module->work(bus, {start.ns + US});
		net.now = (us + 1) * 100;
	};

	TEST_CHECK(port != nullptr && net.build() && module->ready(bus) == 1);
	send(0, data);					// before DRIVER_OK
	TEST_CHECK(net.tick() == ATHRILL_DEVICE_NO_EVENT);
	net.start();
	send(1, data);
	TEST_CHECK(net.tick() == 100);
	net.now = 300;
	TEST_CHECK(net.tick() == ATHRILL_DEVICE_NO_EVENT);	// no buffer
	net.offer(0, 0, 1530);
	send(3, data + std::string(1505, 'x'));
	TEST_CHECK(net.tick() == 100);
	net.now = 500;
	TEST_CHECK(net.tick() == ATHRILL_DEVICE_NO_EVENT && net.memory[0x302] == 0);
	send(5, data);
	net.write(0x70, 0);				// reset between start and arrival
	TEST_CHECK(net.tick() == 100);
	net.now = 700;
	TEST_CHECK(net.tick() == ATHRILL_DEVICE_NO_EVENT);
	send(7, data);
	TEST_CHECK(net.tick() == ATHRILL_DEVICE_NO_EVENT);
	net.start();
	net.offer(0, 0, 1530);
	send(8, data);
	net.now = 1000;
	TEST_CHECK(net.tick() == ATHRILL_DEVICE_NO_EVENT);
	net.check(0, data);
	// The sender passes all 1519 bytes on. The receiver decides what fits.
	const std::string large = "DDDDDDBBBBBB12" + std::string(1505, 'x');
	AthrillDeviceBusEvent event{};

	module->ops->set_state(port, {10 * US}, ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	net.send(0, large);
	net.notify();
	module->work(bus, {11 * US});
	while (module->ops->take(port, {200 * US}, &event) != 0 && event.kind == ATHRILL_DEVICE_BUS_SENT) {
	}
	TEST_CHECK(event.kind == ATHRILL_DEVICE_BUS_RECEIVED && event.frame.size == large.size());
	TEST_CHECK(std::memcmp(event.frame.data, large.data(), large.size()) == 0);
	net.now = 1100;
	net.offer(1, 1, 11);				// a wrong buffer sets NEEDS_RESET
	net.write(0x50, 1);
	TEST_CHECK((net.read(0x70) & 64U) != 0U);
	send(11, data);
	// Only SENT at clock 13344: (1519 + 24) * 8 = 12344 bits, 12344 clocks after clock 1000.
	TEST_CHECK(net.tick() == 13344 - 1200);
	TEST_CHECK(athrill_device_reset(net.runtime) == 0 && (net.read(0x104) >> 16U) == 1U);
	module->destroy(bus);
}

// The same node runs alone, and a node without athrill,bus stays alone even with a bus configured.
void test_ethernet_alone()
{
	AthrillDeviceBus *bus = lan();
	Network alone(nullptr, 0, ARM_HZ);
	Network unnamed(bus, 0, ARM_HZ, false);

	for (Network *net : {&alone, &unnamed}) {
		TEST_CHECK(net->build() && (net->read(0x104) >> 16U) == 0U);
		net->start();
		net->send(0, "BBBBBBCCCCCC12");
		net->notify();
		TEST_CHECK(net->tick() == ATHRILL_DEVICE_NO_EVENT);
	}
	module->destroy(bus);
}

// The child of a UART has a port wherever the UART is.
void test_child_above_4g()
{
	Board board{false};
	board.radio = true;
	AthrillDeviceBus *bus = create_bus(1000, 1000, "radio");
	{
		Machine one(board, bus, 0);
		Machine other(board, bus, 1);
		TEST_CHECK(one.build() && other.build() && module->ready(bus) == 1);
	}
	module->destroy(bus);
}

void test_refused()
{
	const auto refused = [](const Board &board) {
		AthrillDeviceBus *bus = create_bus(1000, 1000);
		bool built;
		{
			Machine machine(board, bus, 0);
			built = machine.build();
		}
		module->destroy(bus);
		return !built;
	};
	Board board{false};

	TEST_CHECK(!refused(board));
	board.clock = "node";
	TEST_CHECK(!refused(board));
	board.clock = "none";
	TEST_CHECK(refused(board));		// its speed is unknown
	board = Board{false};
	board.bus = "other";
	TEST_CHECK(refused(board));		// not in the JSON file
	board = Board{true};
	TEST_CHECK(!refused(board));
	board.other_device = true;
	TEST_CHECK(refused(board));		// the model of that device has no port
	board = Board{true};
	board.host["DEVICE_CONFIG_STM32_UART2_TCP_PORT"] = "0";
	TEST_CHECK(!refused(board));
	board.host["DEVICE_CONFIG_STM32_UART2_TCP_PORT"] = "25999";
	TEST_CHECK(refused(board));		// one line, two other ends
}
}

int main(int argc, char *argv[])
{
	const std::map<std::string, void (*)()> cases{
		{"one", test_one}, {"stream", test_stream}, {"settings", test_settings}, {"receiver", test_receiver},
		{"overrun", test_overrun}, {"overrun-interrupt", test_overrun_interrupt}, {"fifo", test_fifo},
		{"console", test_console},
		{"reset", test_reset}, {"end", test_end}, {"without-time", test_without_time}, {"alone", test_alone},
		{"refused", test_refused}, {"child-above-4g", test_child_above_4g},
		{"ethernet", test_ethernet}, {"ethernet-loss", test_ethernet_loss},
		{"ethernet-alone", test_ethernet_alone},
	};

	TEST_CHECK(argc == 3 && cases.count(argv[2]) == 1U);
	void *library = dlopen(argv[1], RTLD_NOW);
	TEST_CHECK(library != nullptr);
	const auto function = reinterpret_cast<AthrillDeviceBusModuleFunction>(
		dlsym(library, ATHRILL_DEVICE_BUS_MODULE_SYMBOL));
	TEST_CHECK(function != nullptr);
	module = function();
	scratch = std::string("test_device_bus_uart-") + argv[2];
	cases.at(argv[2])();
	return 0;
}
