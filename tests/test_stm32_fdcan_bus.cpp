/*
 * FDCANs of STM32H7s at 480 MHz on athrill-device-bus, with each other and with the bxCAN of an STM32F7. The test drives
 * the registers and the message RAM as a driver does.
 * SPDX-License-Identifier: MIT
 */
#include "can_line.hpp"

extern "C" {
extern const AthrillDeviceModelOps athrill_device_stm32_bxcan_model;
extern const AthrillDeviceModelOps athrill_device_stm32_fdcan_model;
extern const AthrillDeviceModelOps athrill_device_mcp2515_model;
}

namespace {
constexpr uint64_t H7 = 480000000, F7 = 216000000;
constexpr uint32_t FDCAN1 = 0x4000A000, FDCAN2 = 0x4000A400;
constexpr uint32_t DBTP = 0x0C, CCCR = 0x18, NBTP = 0x1C, ECR = 0x40, RXF0C = 0xA0, RXF0S = 0xA4, RXF0A = 0xA8,
	RXESC = 0xBC, TXBC = 0xC0, TXFQS = 0xC4, TXESC = 0xC8, TXBAR = 0xD0, TXBTO = 0xD8;
constexpr uint32_t EXTENDED = 1U << 30, FD = 1U << 21, RATE_SWITCH = 1U << 20;
constexpr uint32_t ELEMENT = 72;			// bytes, for 64 of data
constexpr uint32_t FIFO_FRAMES = 6, FIFO_BYTES = FIFO_FRAMES * ELEMENT;

uint32_t rd(Device &can, uint32_t offset)
{
	uint64 value;

	TEST_CHECK(can.model->mmio->read(can.instance, can.base + offset, 4, &value) == 0);
	return static_cast<uint32_t>(value);
}
void wr(Device &can, uint32_t offset, uint32_t value)
{
	TEST_CHECK(can.model->mmio->write(can.instance, can.base + offset, 4, value) == 0);
}

// Each controller has its own part of the RAM: its receive FIFO, then its transmit FIFO.
uint32_t part_of(const Device &can) { return can.base == FDCAN2 ? 0x1400U : 0U; }

// 500 kbit/s from 16 MHz, 2 Mbit/s in the data phase. The FIFOs take 6 frames each.
void start(Device &can)
{
	wr(can, CCCR, 1);
	wr(can, CCCR, 3);
	wr(can, NBTP, (1U << 16) | (10U << 8) | 3U);
	wr(can, DBTP, (3U << 8) | (2U << 4));
	wr(can, RXF0C, (FIFO_FRAMES << 16) | part_of(can));
	wr(can, RXESC, 7);
	wr(can, TXBC, (FIFO_FRAMES << 24) | (part_of(can) + FIFO_BYTES));
	wr(can, TXESC, 7);
	wr(can, CCCR, 0x303);
	wr(can, CCCR, 0x300);
}
uint32_t standard(uint32_t id) { return id << 18; }

uint32_t code_of(size_t length)
{
	static const uint8_t lengths[] = {12, 16, 20, 24, 32, 48, 64};

	return length <= 8U ? static_cast<uint32_t>(length)
		: static_cast<uint32_t>(9 + std::find(std::begin(lengths), std::end(lengths), length) - std::begin(lengths));
}
size_t length_of(uint32_t code)
{
	static const uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

	return lengths[code];
}

bool put(Device &can, uint32_t head, const std::string &data, uint32_t format = 0)
{
	const uint32_t status = rd(can, TXFQS), buffer = (status >> 16) & 31U;
	const uint32_t words[2] = {head, format | (code_of(data.size()) << 16)};
	uint8_t *element = &can.machine->ram[part_of(can) + FIFO_BYTES + buffer * ELEMENT];

	if ((status & 0x3FU) == 0U) {
		return false;
	}
	std::memcpy(element, words, 8);
	std::memcpy(element + 8, data.data(), data.size());
	wr(can, TXBAR, 1U << buffer);
	can.sent++;
	return true;
}
// Reads the FIFO and sends what is due. Long frames have the format FD.
void driver(Device &can)
{
	while ((rd(can, RXF0S) & 0x7FU) != 0U) {
		const uint32_t get = (rd(can, RXF0S) >> 8) & 0x3FU;
		const uint8_t *element = &can.machine->ram[part_of(can) + get * ELEMENT];
		uint32_t words[2];

		std::memcpy(words, element, 8);
		can.seen.push_back({can.machine->now, words[0],
			std::string(reinterpret_cast<const char *>(element) + 8, length_of((words[1] >> 16) & 15U))});
		wr(can, RXF0A, get);
	}
	while (can.sent < can.to_send.size() && can.to_send[can.sent].clock <= can.machine->now) {
		const Frame &next = can.to_send[can.sent];

		if (!put(can, next.identifier, next.data, next.data.size() > 8U ? (FD | RATE_SWITCH) : 0U)) {
			break;
		}
	}
}
void prepare(Device &can)
{
	can.machine->program = driver;
	can.machine->plan[0] = [&can] {
		for (auto &device : can.machine->devices) {
			start(*device);
		}
	};
}

// In both directions, in all formats
void two()
{
	const std::string long_data = "0123456789abcdef0123456789ABCDEF0123456789abcdef0123456789ABCDEF";
	uint64_t arrival[3];
	uint32_t i = 0;

	for (const uint32_t format : {0U, FD, FD | RATE_SWITCH}) {
		Line line(50, 2);
		Device &a = line.machine(H7).add(athrill_device_stm32_fdcan_model, FDCAN1);
		Device &b = line.machine(H7).add(athrill_device_stm32_fdcan_model, FDCAN1);

		prepare(a);
		prepare(b);
		a.machine->plan[100000] = [&] { TEST_CHECK(put(a, standard(0x100), long_data.substr(0, format ? 64 : 8), format)); };
		b.machine->plan[2000000] = [&] { TEST_CHECK(put(b, EXTENDED | 0x1ABCDEF5U, "back", format)); };
		line.run(8000);
		TEST_CHECK(b.seen.size() == 1U && a.seen.size() == 1U && a.seen[0].data == "back");
		TEST_CHECK(b.seen[0].data == long_data.substr(0, format ? 64 : 8) && b.seen[0].identifier == standard(0x100));
		TEST_CHECK(a.seen[0].identifier == (EXTENDED | 0x1ABCDEF5U));
		TEST_CHECK(rd(a, TXBTO) == 1U && rd(b, TXBTO) == 1U && rd(a, ECR) == 0U && rd(b, ECR) == 0U);
		arrival[i++] = b.seen[0].clock - 100000U;
	}
	// 64 bytes: at 500 kbit/s over 1 ms, and with the data at 2 Mbit/s much less
	TEST_CHECK(arrival[1] > 480000U && arrival[2] < arrival[1] / 2U && arrival[2] > 480U * 256U);
}

// FDCAN1 and FDCAN2 of one machine, in two parts of one RAM
void same_machine()
{
	Line line(50, 1);
	Machine &machine = line.machine(H7);
	Device &can1 = machine.add(athrill_device_stm32_fdcan_model, FDCAN1);
	Device &can2 = machine.add(athrill_device_stm32_fdcan_model, FDCAN2);

	prepare(can1);
	for (uint32_t i = 0; i < 10U; i++) {
		can1.to_send.push_back({100000, standard(1), "a" + std::to_string(i)});
		can2.to_send.push_back({100000, standard(2), "b" + std::to_string(i)});
	}
	line.run(20000);
	TEST_CHECK(text(can2) == "a0 a1 a2 a3 a4 a5 a6 a7 a8 a9 " && text(can1) == "b0 b1 b2 b3 b4 b5 b6 b7 b8 b9 ");
}

// The bxCAN, from its registers
void start_bxcan(Device &can)
{
	wr(can, 0x00, 1);
	wr(can, 0x1C, (2U << 20) | (13U << 16) | 5U);		// 500 kbit/s from 54 MHz
	wr(can, 0x20C, 1);
	wr(can, 0x21C, 1);
	wr(can, 0x200, 0);
	wr(can, 0x00, 0);
}
void bxcan()
{
	Line line(50, 2);
	Device &h7 = line.machine(H7).add(athrill_device_stm32_fdcan_model, FDCAN1);
	Device &f7 = line.machine(F7).add(athrill_device_stm32_bxcan_model, 0x40006400);

	prepare(h7);
	h7.to_send = {{480000, EXTENDED | 0x1ABCDEF5U, "h7"}};
	h7.machine->plan[480000] = [] {};
	f7.machine->plan[0] = [&] { start_bxcan(f7); };
	f7.machine->plan[216000U * 3U] = [&] {
		TEST_CHECK((rd(f7, 0x0C) & 3U) == 1U && rd(f7, 0x1B0) == ((0x1ABCDEF5U << 3) | 4U));
		TEST_CHECK((rd(f7, 0x1B4) & 0xFU) == 2U && rd(f7, 0x1B8) == ('h' | ('7' << 8)));
		wr(f7, 0x184, 2);
		wr(f7, 0x188, 'f' | ('7' << 8));
		wr(f7, 0x180, (0x7FFU << 21) | 1U);
	};
	line.run(5000);
	TEST_CHECK(text(h7) == "f7 " && h7.seen[0].identifier == standard(0x7FF));
	TEST_CHECK(rd(h7, TXBTO) == 1U && rd(h7, ECR) == 0U && (rd(f7, 0x08) & 2U) != 0U && rd(f7, 0x18) == 0U);
}

// The controller at a Linux machine, from its registers
void mcp2515()
{
	Line line(50, 2);
	Device &h7 = line.machine(H7).add(athrill_device_stm32_fdcan_model, FDCAN1);
	Device &chip = line.machine(1000000000).add(athrill_device_mcp2515_model, 1);

	prepare(h7);
	h7.to_send = {{100000, standard(0x7FF), "12345678"}};
	chip.machine->plan[0] = [&] {
		spi(chip, {2, 0x28, 1, 0xB5, 0});		// 500 kbit/s
		spi(chip, {2, 0x60, 0x60});			// takes all
		spi(chip, {2, 0x0F, 0});
	};
	chip.machine->plan[1000000] = [&] {
		spi(chip, {2, 0x31, 0x24, 0x60, 0, 0, 3, 'm', 'c', 'p'});	// 0x123
		spi(chip, {0x81});
	};
	line.run(5000);
	TEST_CHECK(h7.seen.size() == 1U && h7.seen[0].identifier == standard(0x123) && h7.seen[0].data == "mcp");
	TEST_CHECK((spi(chip, {3, 0x2C, 0}) & 1U) != 0U && spi(chip, {3, 0x65, 0}) == 8U && rd(h7, ECR) == 0U);
}

// Three senders at once. Ten runs give one record, whichever machine the host runs first.
std::vector<std::vector<Frame>> traffic(bool backwards, uint64_t cycle)
{
	Line line(cycle, 3, cycle);
	uint32_t random = 12345;
	std::vector<Device *> cans;

	line.backwards = backwards;
	for (uint32_t i = 0; i < 3U; i++) {
		Device &can = line.machine(H7).add(athrill_device_stm32_fdcan_model, FDCAN1);
		uint64_t clock = 100000;

		prepare(can);
		for (uint32_t n = 0; n < 100U; n++) {
			random = random * 1103515245U + 12345U;
			const uint32_t id = ((random >> 16) & 0x7FCU) | i;	// no two machines have the same one
			std::string data = std::string(1, static_cast<char>('a' + i)) + std::to_string(n);

			data.resize(length_of(3U + ((random >> 26) % 13U)), '.');
			clock += (random >> 8) % 700000U;
			can.to_send.push_back({clock, (random & 0x40000000U) != 0U ? EXTENDED | (id << 18) : standard(id), data});
			can.machine->plan[clock] = [] {};
		}
		cans.push_back(&can);
	}
	line.run(200000);

	std::vector<std::vector<Frame>> record;
	for (const Device *can : cans) {
		TEST_CHECK(can->sent == 100U && can->seen.size() == 200U && rd(*const_cast<Device *>(can), ECR) == 0U);
		record.push_back(can->seen);
	}
	return record;
}
void repeat()
{
	for (const uint64_t cycle : {50U, 1000U}) {
		const auto first = traffic(false, cycle);

		for (int i = 1; i < 10; i++) {
			TEST_CHECK(traffic((i & 1) != 0, cycle) == first);
		}
	}
}
}

int main(int argc, char **argv)
{
	const std::map<std::string, void (*)()> cases = {
		{"two", two}, {"same-machine", same_machine}, {"bxcan", bxcan}, {"mcp2515", mcp2515}, {"repeat", repeat}};

	return run_case(argc, argv, "test_stm32_fdcan_bus", cases);
}
