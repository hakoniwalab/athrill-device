/*
 * CAN controllers on athrill-device-bus: bxCANs of STM32s at 216 MHz and an MCP2515 at a Linux machine of 1 GHz, on the
 * bus module as athrill3 loads it. The test drives the registers of the models as a driver does.
 * SPDX-License-Identifier: MIT
 */
#include "can_line.hpp"

extern "C" {
extern const AthrillDeviceModelOps athrill_device_stm32_bxcan_model;
extern const AthrillDeviceModelOps athrill_device_mcp2515_model;
}

namespace {
constexpr uint32_t CAN1 = 0x40006400, CAN2 = 0x40006800;
constexpr uint32_t MCR = 0x00, MSR = 0x04, TSR = 0x08, RF0R = 0x0C, ESR = 0x18, BTR = 0x1C, TI0R = 0x180, RI0R = 0x1B0;
constexpr uint32_t FMR = 0x200, FM1R = 0x204, FS1R = 0x20C, FA1R = 0x21C, FR0 = 0x240;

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

// 18 quanta of 54 MHz: 3 MHz / (brp + 1)
void start(Device &can, uint32_t kbps)
{
	wr(can, MCR, 1);
	wr(can, BTR, (2U << 20) | (13U << 16) | (3000U / kbps - 1U));
	if (can.master == 0U) {
		wr(can, FMR, 1);			// one bank for each controller, which takes all
		wr(can, FS1R, 3);
		wr(can, FA1R, 3);
		wr(can, FMR, 1U << 8);
	}
	wr(can, MCR, 0);
}
bool put(Device &can, uint32_t identifier, const std::string &data)
{
	const uint32_t tsr = rd(can, TSR), box = TI0R + 16U * ((tsr >> 24) & 3U);
	uint32_t words[2] = {0, 0};

	if ((tsr & 0x1C000000U) == 0U) {
		return false;
	}
	std::memcpy(words, data.data(), data.size());
	wr(can, box + 4, static_cast<uint32_t>(data.size()));
	wr(can, box + 8, words[0]);
	wr(can, box + 12, words[1]);
	wr(can, box, identifier | 1U);
	can.sent++;
	return true;
}
// Reads FIFO 0 and sends what is due.
void driver(Device &can)
{
	while ((rd(can, RF0R) & 3U) != 0U) {
		const uint32_t words[2] = {rd(can, RI0R + 8), rd(can, RI0R + 12)};
		char data[8];

		std::memcpy(data, words, 8);
		can.seen.push_back({can.machine->now, rd(can, RI0R), std::string(data, rd(can, RI0R + 4) & 0xFU)});
		wr(can, RF0R, 0x20);
	}
	while (can.sent < can.to_send.size() && can.to_send[can.sent].clock <= can.machine->now) {
		const Frame &next = can.to_send[can.sent];

		if (!put(can, next.identifier, next.data)) {
			break;
		}
	}
}
uint32_t standard(uint32_t id) { return id << 21; }
uint32_t extended(uint32_t id) { return (id << 3) | 4U; }

// Two bxCANs, in both directions
void two()
{
	for (const uint32_t kbps : {1000U, 125U}) {
		Line line(50, 2);
		Device &a = line.machine().add(athrill_device_stm32_bxcan_model, CAN1);
		Device &b = line.machine().add(athrill_device_stm32_bxcan_model, CAN1);
		const uint64_t bit = 216000U / kbps, begin = 100U * bit;

		for (Device *can : {&a, &b}) {
			can->machine->program = driver;
			can->machine->plan[0] = [can, kbps] { start(*can, kbps); };
		}
		a.machine->plan[begin] = [&] {
			TEST_CHECK(put(a, standard(0x100), "one") && put(a, extended(0x95U << 18 | 0x3456U), "two"));
			TEST_CHECK(put(a, standard(0x90), ""));
		};
		b.machine->plan[begin] = [&] { TEST_CHECK(put(b, standard(0xFF), "three")); };
		line.run(20000);
		// by the arbitration field: 0x90, the extended one with 0x95 first, b's 0xFF, 0x100
		TEST_CHECK(b.seen.size() == 3U && a.seen.size() == 1U && a.seen[0].data == "three");
		TEST_CHECK(b.seen[0].identifier == standard(0x90) && b.seen[1].data == "two" && b.seen[2].data == "one");
		TEST_CHECK(b.seen[1].identifier == extended(0x95U << 18 | 0x3456U));
		// 0x90 without data: 47 bits and up to 9 stuff bits, from the clock of the request on
		TEST_CHECK(b.seen[0].clock >= begin + 47U * bit && b.seen[0].clock <= begin + 56U * bit + 50U * 216U);
		TEST_CHECK((rd(a, TSR) & 0x1C000000U) == 0x1C000000U && (rd(a, TSR) & 0x020202U) == 0x020202U);
		TEST_CHECK(rd(a, ESR) == 0U && rd(b, ESR) == 0U);
	}
}

// CAN1 and CAN2 of one machine on one bus: CAN2 reads the filters of CAN1 through the machine's memory.
void same_machine()
{
	Line line(50, 1);
	Machine &machine = line.machine();
	Device &can1 = machine.add(athrill_device_stm32_bxcan_model, CAN1);
	Device &can2 = machine.add(athrill_device_stm32_bxcan_model, CAN2, CAN1);

	machine.program = driver;
	machine.plan[0] = [&] {
		start(can1, 1000);
		start(can2, 1000);
	};
	can1.to_send = {{50000, standard(1), "to 2"}};
	can2.to_send = {{50000, standard(2), "to 1"}};
	line.run(2000);
	TEST_CHECK(text(can1) == "to 1 " && text(can2) == "to 2 ");
}

// A controller that is alone on the bus becomes error passive, and its frame goes when another one comes.
void late()
{
	Line line(50, 2);
	Device &a = line.machine().add(athrill_device_stm32_bxcan_model, CAN1);
	Device &b = line.machine().add(athrill_device_stm32_bxcan_model, CAN1);

	for (Device *can : {&a, &b}) {
		can->machine->program = driver;
	}
	a.machine->plan[0] = [&] { start(a, 1000); };
	a.to_send = {{10000, standard(5), "wait"}};
	a.machine->plan[10000] = [] {};
	a.machine->plan[216U * 9900U] = [&] {
		TEST_CHECK(rd(a, ESR) == ((128U << 16) | 0x33U) && a.sent == 1U && b.seen.empty());
	};
	b.machine->plan[216U * 10000U] = [&] { start(b, 1000); };
	line.run(12000);
	TEST_CHECK(text(b) == "wait " && rd(a, ESR) == ((127U << 16) | 1U));
}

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
void linux_driver(Device &chip)
{
	const uint8_t status = spi(chip, {0xA0, 0});

	for (const uint8_t buffer : {0, 1}) {
		if ((status & (1U << buffer)) != 0U) {
			const uint8_t at = static_cast<uint8_t>(0x61U + 16U * buffer);
			uint8_t head[5];
			Frame frame{chip.machine->now, 0, ""};

			for (uint8_t i = 0; i < 5; i++) {
				head[i] = spi(chip, {3, static_cast<uint8_t>(at + i), 0});
			}
			for (uint8_t i = 0; i < (head[4] & 15U); i++) {
				frame.data.push_back(static_cast<char>(spi(chip, {3, static_cast<uint8_t>(at + 5U + i), 0})));
			}
			const uint32_t high = (static_cast<uint32_t>(head[0]) << 3) | (head[1] >> 5);
			frame.identifier = (head[1] & 8U) != 0U
				? extended((high << 18) | ((head[1] & 3U) << 16) | (static_cast<uint32_t>(head[2]) << 8) | head[3])
				: standard(high);
			chip.seen.push_back(frame);
			spi(chip, {5, 0x2C, static_cast<uint8_t>(1U << buffer), 0});
		}
	}
}

void mcp2515()
{
	Line line(50, 2);
	Device &stm32 = line.machine().add(athrill_device_stm32_bxcan_model, CAN1);
	Device &chip = line.machine(1000000000).add(athrill_device_mcp2515_model, 1);

	stm32.machine->program = driver;
	chip.machine->program = linux_driver;
	stm32.machine->plan[0] = [&] { start(stm32, 500); };
	chip.machine->plan[0] = [&] {
		spi(chip, {2, 0x28, 1, 0xB5, 0});		// 16 quanta of 125 ns
		spi(chip, {2, 0x60, 0x60});			// takes all
		spi(chip, {2, 0x70, 0x60});
		spi(chip, {2, 0x0F, 0});
	};
	stm32.to_send = {{40000, extended(0x1ABCDEF5), "stm32"}, {40000, standard(0x7FF), "12345678"}};
	chip.machine->plan[200000] = [&] {
		spi(chip, {2, 0x31, 0x24, 0x60, 0, 0, 3, 'm', 'c', 'p'});	// 0x123
		spi(chip, {0x81});
	};
	line.run(5000);
	TEST_CHECK(stm32.seen.size() == 1U && stm32.seen[0].identifier == standard(0x123) && stm32.seen[0].data == "mcp");
	TEST_CHECK(chip.seen.size() == 2U && chip.seen[0].identifier == extended(0x1ABCDEF5) && chip.seen[0].data == "stm32");
	TEST_CHECK(chip.seen[1].identifier == standard(0x7FF) && chip.seen[1].data == "12345678");
	TEST_CHECK((spi(chip, {3, 0x30, 0}) & 0x78U) == 0U && rd(stm32, ESR) == 0U);
}

// Three senders at once. Ten runs give one record, whichever machine the host runs first.
std::vector<std::vector<Frame>> traffic(bool backwards, uint64_t cycle)
{
	Line line(cycle, 3, cycle);	// without a delay all frames of a cycle would come at once
	uint32_t random = 12345;
	std::vector<Device *> cans;

	line.backwards = backwards;
	for (uint32_t i = 0; i < 3U; i++) {
		Device &can = line.machine().add(athrill_device_stm32_bxcan_model, CAN1);
		uint64_t clock = 30000;

		can.machine->program = driver;
		can.machine->plan[0] = [&can] { start(can, 1000); };
		for (uint32_t n = 0; n < 200U; n++) {
			random = random * 1103515245U + 12345U;
			const uint32_t id = ((random >> 16) & 0x7FCU) | i;	// no two machines have the same one

			clock += (random >> 8) % 90000U;
			can.to_send.push_back({clock, (random & 0x40000000U) != 0U ? extended(id << 18) : standard(id),
				std::string(1, static_cast<char>('a' + i)) + std::to_string(n)});
			can.machine->plan[clock] = [] {};
		}
		cans.push_back(&can);
	}
	line.run(200000);

	std::vector<std::vector<Frame>> record;
	for (const Device *can : cans) {
		TEST_CHECK(can->sent == 200U && can->seen.size() == 400U && rd(*const_cast<Device *>(can), ESR) == 0U);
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
		{"two", two}, {"same-machine", same_machine}, {"late", late}, {"mcp2515", mcp2515}, {"repeat", repeat}};

	return run_case(argc, argv, "test_stm32_bxcan_bus", cases);
}
