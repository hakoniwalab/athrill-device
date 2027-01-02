/*
 * FlexCAN of an i.MX RT1064 at 576 MHz on athrill-device-bus, with each other and with the bxCAN of an STM32F7. The test
 * drives the registers as a driver does.
 * SPDX-License-Identifier: MIT
 */
#include "can_line.hpp"

extern "C" {
extern const AthrillDeviceModelOps athrill_device_stm32_bxcan_model;
extern const AthrillDeviceModelOps athrill_device_nxp_flexcan_model;
}

namespace {
constexpr uint64_t RT = 576000000, F7 = 216000000;
constexpr uint32_t BASE = 0x401D8000;
constexpr uint32_t MCR = 0x00, CTRL1 = 0x04, TIMER = 0x08, ECR = 0x1C, IFLAG1 = 0x30, CTRL2 = 0x34;
constexpr uint32_t EXTENDED = 1U << 31;			// of Frame::identifier
constexpr uint32_t RECEIVERS = 10, SENDERS = 6;		// mailboxes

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
uint32_t mb(uint32_t n, uint32_t word) { return 0x80U + 16U * n + 4U * word; }

// 1 Mbit/s from 80 MHz. Everything that comes is taken.
void start(Device &can)
{
	wr(can, MCR, 1U << 25);
	wr(can, MCR, 0x50031000U | (RECEIVERS + SENDERS - 1U));
	wr(can, CTRL1, 0x04290006U);
	wr(can, CTRL2, 3U << 16);
	for (uint32_t n = 0; n < RECEIVERS; n++) {
		wr(can, mb(n, 0), 4U << 24);
	}
	wr(can, MCR, rd(can, MCR) & ~(1U << 28));
}
// A frame always takes the same mailbox of its sender, as the order of equal identifiers is theirs.
bool put(Device &can, uint32_t identifier, const std::string &data)
{
	const bool extended = (identifier & EXTENDED) != 0U;
	const uint32_t n = RECEIVERS + can.sent % SENDERS;
	uint32_t words[2] = {0, 0};

	if (((rd(can, mb(n, 0)) >> 24) & 15U) == 12U) {
		return false;
	}
	for (size_t i = 0; i < data.size(); i++) {
		words[i / 4U] |= static_cast<uint32_t>(static_cast<uint8_t>(data[i])) << (24U - 8U * (i % 4U));
	}
	wr(can, mb(n, 1), extended ? identifier & ~EXTENDED : identifier << 18);
	wr(can, mb(n, 2), words[0]);
	wr(can, mb(n, 3), words[1]);
	wr(can, mb(n, 0), (12U << 24) | (extended ? 3U << 21 : 0U) | (static_cast<uint32_t>(data.size()) << 16));
	can.sent++;
	return true;
}
void driver(Device &can)
{
	const uint32_t flags = rd(can, IFLAG1) & ((1U << RECEIVERS) - 1U);

	for (uint32_t n = 0; n < RECEIVERS; n++) {
		if ((flags & (1U << n)) == 0U) {
			continue;
		}
		const uint32_t cs = rd(can, mb(n, 0)), id = rd(can, mb(n, 1));
		std::string data;

		for (uint32_t i = 0; i < ((cs >> 16) & 15U); i++) {
			data += static_cast<char>(rd(can, mb(n, 2U + i / 4U)) >> (24U - 8U * (i % 4U)));
		}
		TEST_CHECK(((cs >> 24) & 15U) == 2U);		// no frame was lost
		can.seen.push_back({can.machine->now, (cs & (1U << 21)) != 0U ? id | EXTENDED : id >> 18, data});
		wr(can, IFLAG1, 1U << n);
	}
	(void)rd(can, TIMER);
	while (can.sent < can.to_send.size() && can.to_send[can.sent].clock <= can.machine->now) {
		if (!put(can, can.to_send[can.sent].identifier, can.to_send[can.sent].data)) {
			break;
		}
	}
}
void prepare(Device &can)
{
	can.machine->program = driver;
	can.machine->plan[0] = [&can] { start(can); };
}

void two()
{
	Line line(50, 2);
	Device &a = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);
	Device &b = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);

	prepare(a);
	prepare(b);
	a.to_send = {{100000, 0x100, "01234567"}, {100000, 0x101, ""}};
	b.to_send = {{1000000, EXTENDED | 0x1ABCDEF5U, "back"}};
	a.machine->plan[100000] = b.machine->plan[1000000] = [] {};
	line.run(5000);
	TEST_CHECK(b.seen.size() == 2U && a.seen.size() == 1U && a.seen[0].data == "back");
	TEST_CHECK(b.seen[0].data == "01234567" && b.seen[0].identifier == 0x100U && b.seen[1].identifier == 0x101U);
	TEST_CHECK(a.seen[0].identifier == (EXTENDED | 0x1ABCDEF5U) && rd(a, ECR) == 0U && rd(b, ECR) == 0U);
	TEST_CHECK(b.seen[0].clock > 100000U + 108U * 576U);		// 108 bits and what is stuffed
}

// 64 bytes with a faster data phase, as the released PX4 sets the part up: mailboxes of 72 bytes, 7 in each half
void fd()
{
	Line line(50, 2);
	Device &a = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);
	Device &b = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);
	const auto set_up = [](Device &can) {
		wr(can, MCR, 1U << 25);
		wr(can, MCR, 0x5003180DU);
		wr(can, 0x50, 0x80000000U | (4U << 21) | (6U << 10) | (4U << 5) | 2U);	// 5 * 16 of 80 MHz
		wr(can, 0xC04, (1U << 20) | (3U << 10) | (2U << 5) | 2U);		// 2 * 10: 4 Mbit/s
		wr(can, 0xC00, 0x801B0000U);
		wr(can, CTRL2, 3U << 16);
		wr(can, 0x80 + 72U, 4U << 24);
		wr(can, MCR, rd(can, MCR) & ~(1U << 28));
	};
	constexpr uint32_t LAST = 0x280 + 6U * 72U;				// mailbox 13

	a.machine->plan[0] = [&] { set_up(a); };
	b.machine->plan[0] = [&] { set_up(b); };
	a.machine->plan[100000] = [&a] {
		for (uint32_t n = 0; n < 16U; n++) {
			wr(a, LAST + 8U + 4U * n, 0x11111111U * n);
		}
		wr(a, LAST + 4U, 0x155U << 18);
		wr(a, LAST, (1U << 31) | (1U << 30) | (12U << 24) | (15U << 16));
	};
	line.run(1000);
	TEST_CHECK(rd(a, IFLAG1) == 1U << 13 && rd(b, IFLAG1) == 2U && rd(a, ECR) == 0U);
	TEST_CHECK((rd(b, 0x80 + 72U) & 0xFFFF0000U) == 0xC20F0000U && rd(b, 0x80 + 76U) == 0x155U << 18);
	for (uint32_t n = 0; n < 16U; n++) {
		TEST_CHECK(rd(b, 0x80 + 80U + 4U * n) == 0x11111111U * n);
	}
}

// Nobody is there until the other one starts. Then the frame arrives once.
void late()
{
	Line line(50, 2);
	Device &a = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);
	Device &b = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);

	prepare(a);
	prepare(b);
	b.machine->plan.clear();
	b.machine->program = [](Device &can) {
		if ((rd(can, MCR) & (1U << 27)) == 0U) {
			driver(can);
		}
	};
	b.machine->plan[RT / 100U] = [&b] { start(b); };
	a.to_send = {{100000, 5, "wait"}};
	a.machine->plan[100000] = [] {};
	line.run(9000);
	TEST_CHECK(rd(a, ECR) == 128U && a.sent == 1U && b.seen.empty());
	line.run(20000);
	TEST_CHECK(text(b) == "wait " && rd(a, ECR) == 127U && (rd(a, IFLAG1) >> RECEIVERS) == 1U);
}

void bxcan()
{
	Line line(50, 2);
	Device &rt = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);
	Device &f7 = line.machine(F7).add(athrill_device_stm32_bxcan_model, 0x40006400);

	prepare(rt);
	rt.to_send = {{576000, EXTENDED | 0x1ABCDEF5U, "rt"}};
	rt.machine->plan[576000] = [] {};
	f7.machine->plan[0] = [&f7] {
		wr(f7, 0x00, 1);
		wr(f7, 0x1C, (2U << 20) | (13U << 16) | 2U);		// 1 Mbit/s from 54 MHz
		wr(f7, 0x20C, 1);
		wr(f7, 0x21C, 1);
		wr(f7, 0x200, 0);
		wr(f7, 0x00, 0);
	};
	f7.machine->plan[216000U * 3U] = [&f7] {
		TEST_CHECK((rd(f7, 0x0C) & 3U) == 1U && rd(f7, 0x1B0) == ((0x1ABCDEF5U << 3) | 4U));
		TEST_CHECK((rd(f7, 0x1B4) & 0xFU) == 2U && rd(f7, 0x1B8) == ('r' | ('t' << 8)));
		wr(f7, 0x184, 2);
		wr(f7, 0x188, 'f' | ('7' << 8));
		wr(f7, 0x180, (0x7FFU << 21) | 1U);
	};
	line.run(5000);
	TEST_CHECK(text(rt) == "f7 " && rt.seen[0].identifier == 0x7FFU && rd(rt, ECR) == 0U);
	TEST_CHECK((rd(f7, 0x08) & 2U) != 0U && rd(f7, 0x18) == 0U);
}

// Three senders at once. Ten runs give one record, whichever machine the host runs first.
std::vector<std::vector<Frame>> traffic(bool backwards, uint64_t cycle)
{
	Line line(cycle, 3, cycle);
	uint32_t random = 12345;
	std::vector<Device *> cans;

	line.backwards = backwards;
	for (uint32_t i = 0; i < 3U; i++) {
		Device &can = line.machine(RT).add(athrill_device_nxp_flexcan_model, BASE, 0, 0x1000);
		uint64_t clock = 100000;

		prepare(can);
		for (uint32_t n = 0; n < 100U; n++) {
			random = random * 1103515245U + 12345U;
			const uint32_t id = ((random >> 16) & 0x7FCU) | i;	// no two machines have the same one
			std::string data = std::string(1, static_cast<char>('a' + i)) + std::to_string(n);

			data.resize(3U + ((random >> 26) % 6U), '.');
			clock += (random >> 8) % 500000U;
			can.to_send.push_back({clock, (random & 0x40000000U) != 0U ? EXTENDED | (id << 18) : id, data});
			can.machine->plan[clock] = [] {};
		}
		cans.push_back(&can);
	}
	line.run(150000);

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
	const std::map<std::string, void (*)()> cases = {{"two", two}, {"fd", fd}, {"late", late}, {"bxcan", bxcan}, {"repeat", repeat}};

	return run_case(argc, argv, "test_nxp_flexcan_bus", cases);
}
