/* SPDX-License-Identifier: MIT */
#include "am1808_board.h"
#include "pru_core.h"

enum { PRUSS = 0x01c30000, INTC = PRUSS + 0x4000, CONTROL = PRUSS + 0x7000,
	DEBUG = CONTROL + 0x400, CODE = PRUSS + 0x8000, OTHER = PRUSS + 0x2000 };

static uint32 alu(unsigned op, unsigned dst, unsigned src, unsigned operand)
{
	return (op << 25) | (operand << 16) | (src << 8) | dst;
}

static uint32 immediate(unsigned op, unsigned dst, unsigned src, unsigned value)
{
	return 0x01000000 | alu(op, dst, src, value);
}

static uint32 burst(unsigned top, unsigned start, unsigned base, unsigned offset, unsigned length)
{
	return top | ((length & 0x70) << 21) | ((length & 14) << 12) |
		((length & 1) << 7) | (offset << 16) | (base << 8) | start;
}

static void execute(PruCore *core, uint32 word)
{
	core->pc = 0;
	core->decoded[0] = pru_decode(word);
	TEST_CHECK(core->decoded[0].op != INVALID);
	pru_execute(core);
}

static void fields(void)
{
	PruCore core = {0};
	pru_reset(&core);
	uint32 expected[] = {0x11, 0x22, 0x33, 0x44, 0x2211, 0x3322, 0x4433, 0x44332211};
	uint32 masks[] = {255, 0xff00, 0xff0000, 0xff000000, 0xffff, 0xffff00, 0xffff0000, UINT32_MAX};
	core.registers[1] = 0x44332211;
	for (unsigned i = 0; i < 8; i++) {
		unsigned selector = i << 5;
		execute(&core, immediate(ADD, 0xe2, selector | 1, 0));
		TEST_CHECK(core.registers[2] == expected[i]);
		execute(&core, alu(OR, 0xe2, 0xe0, selector | 1));
		TEST_CHECK(core.registers[2] == expected[i]);
		core.registers[2] = 0x76543210;
		execute(&core, immediate(NOT, selector | 2, 0xe0, 0));
		TEST_CHECK(core.registers[2] == (0x76543210 | masks[i]));
	}
}

static void arithmetic(void)
{
	PruCore core = {0};
	pru_reset(&core);
	core.registers[1] = UINT32_MAX;
	execute(&core, immediate(ADD, 0xe2, 0xe1, 1));
	TEST_CHECK(!core.registers[2] && core.carry);
	execute(&core, immediate(ADC, 0xe2, 0xe0, 0));
	TEST_CHECK(core.registers[2] == 1 && !core.carry);
	execute(&core, immediate(ADD, 0x21, 0x21, 1));
	TEST_CHECK(core.registers[1] == 0xffff00ff && core.carry);
	execute(&core, immediate(ADC, 0xa2, 0xc1, 0));
	TEST_CHECK(core.registers[2] == 1 && core.carry);
	execute(&core, immediate(SUB, 0xe2, 0xe0, 1));
	TEST_CHECK(core.registers[2] == UINT32_MAX && core.carry);
	execute(&core, alu(SUC, 0xe2, 0xe0, 0xe2));
	TEST_CHECK(core.registers[2] == 0 && core.carry);
	execute(&core, immediate(RSB, 0xe2, 0xe1, 0));
	TEST_CHECK(core.registers[2] == 0x0000ff01 && core.carry);
	execute(&core, immediate(RSC, 0xe2, 0xe0, 1));
	TEST_CHECK(core.registers[2] == 0 && !core.carry);
}

static void logic(void)
{
	PruCore core = {0};
	pru_reset(&core);
	core.registers[1] = 0x80000003;
	const struct {
		unsigned op, operand;
		uint32 result;
	} cases[] = {
		{LSL, 33, 6}, {LSR, 63, 1}, {AND, 5, 1}, {OR, 4, 0x80000007},
		{XOR, 3, 0x80000000}, {NOT, 0, 0x7ffffffc}, {MIN, 4, 4},
		{MAX, 4, 0x80000003}, {CLR, 31, 3}, {SET, 2, 0x80000007}
	};
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		execute(&core, immediate(cases[i].op, 0xe2, 0xe1, cases[i].operand));
		TEST_CHECK(core.registers[2] == cases[i].result);
	}
	execute(&core, 0x2701e1e2);
	TEST_CHECK(core.registers[2] == 31);
	execute(&core, 0x2700e1e2);
	TEST_CHECK(core.registers[2] == 30);
	execute(&core, 0x2701e0e2);
	TEST_CHECK(core.registers[2] == 32);
	core.registers[3] = 0x33441122;
	core.registers[4] = 0x55667788;
	core.registers[5] = 0x0202030c;
	execute(&core, 0x2803e5e5 | (0xc0 << 16));
	TEST_CHECK(core.registers[5] == 0x0202020e);
	core.registers[5] = 0x0401040c;
	execute(&core, 0x29ffe5e5);
	TEST_CHECK(core.registers[5] == 0x040100ff);
	core.registers[5] = 0x0404020c;
	execute(&core, 0x28e4e5e5);
	TEST_CHECK(core.registers[5] == 0x04040110);
}

static void flow(void)
{
	PruCore core = {0};
	pru_reset(&core);
	core.registers[1] = 5;
	for (unsigned conditions = 1; conditions <= 7; conditions++) {
		for (unsigned b = 4; b <= 6; b++) {
			execute(&core, 0x4100e108 | (conditions << 27) | (b << 16));
			TEST_CHECK(core.pc == ((conditions & (1U << (b - 4))) ? 8 : 1));
		}
	}
	execute(&core, 0x5f05e1ff);
	TEST_CHECK(core.pc == 0xffff);
	execute(&core, 0xd100e107);
	TEST_CHECK(core.pc == 7);
	execute(&core, 0xc901e107);
	TEST_CHECK(core.pc == 7);
	execute(&core, 0x230100c2);
	TEST_CHECK(core.pc == 256 && core.registers[2] == 0x10000);
	execute(&core, 0x20e10000);
	TEST_CHECK(core.pc == 5);
	execute(&core, 0x24abcda3);
	TEST_CHECK(core.registers[3] == 0xabcd00);
	TEST_CHECK(pru_decode(0x30000000).op == INVALID);
	TEST_CHECK(pru_decode(0xa0000000).op == INVALID);
}

static void control(AthrillDeviceRuntime *runtime)
{
	write_reg(CONTROL, 0x30000);
	write_reg(CONTROL + 0x20, 0x000d000a);
	write_reg(CONTROL + 0x28, 0x56781234);
	write_reg(CONTROL + 0x2c, 0x87654321);
	TEST_CHECK(read_reg(DEBUG + 0x80 + 4 * 24) == 0xa00);
	TEST_CHECK(read_reg(DEBUG + 0x80 + 4 * 25) == 0x01d00d00);
	TEST_CHECK(read_reg(DEBUG + 0x80 + 4 * 28) == 0x11123400);
	TEST_CHECK(read_reg(DEBUG + 0x80 + 4 * 29) == 0x40567800);
	TEST_CHECK(read_reg(DEBUG + 0x80 + 4 * 30) == 0x80432100);
	TEST_CHECK(read_reg(DEBUG + 0x80 + 4 * 31) == 0xc0876500);
	write_reg(CODE + 12, 0x241234e1);
	write_reg(CODE + 16, 0x3e800000);
	write_reg(CODE + 20, 0x2a000000);
	write_reg(CONTROL + 8, 0x40000000);
	write_reg(CONTROL, 0x30b);
	TEST_CHECK(read_reg(CODE + 12) == 0 && read_reg(DEBUG + 4) == 0);
	board_tick(runtime, 2);
	TEST_CHECK(read_reg(DEBUG + 4) == 0x1234 && read_reg(CONTROL + 4) == 3);
	write_reg(CONTROL, 11);
	board_tick(runtime, 12);
	TEST_CHECK(read_reg(CONTROL) & PRU_SLEEP);
	TEST_CHECK(read_reg(CONTROL + 12) == 2);
	write_reg(INTC + 0x10, 1);
	write_reg(INTC + 0x34, 0);
	write_reg(INTC + 0x28, 32);
	write_reg(INTC + 0x20, 32);
	board_tick(runtime, 20);
	TEST_CHECK(read_reg(CONTROL + 4) == 5 && read_reg(CONTROL + 12) == 3);
	TEST_CHECK(!(read_reg(CONTROL) & PRU_ENABLE));
	write_reg(CONTROL + 12, 0);
	TEST_CHECK(read_reg(CONTROL + 12) == 0);
	write_reg(CONTROL, 0);
	write_reg(CODE, 0xa0000000);
	write_reg(CONTROL, 3);
	board_tick(runtime, 24);
	TEST_CHECK(!(read_reg(CONTROL) & PRU_ENABLE));
}

static void interrupts_test(void)
{
	write_reg(INTC + 0x400, 0x03020203);
	write_reg(INTC + 0x800, 0x02020000);
	write_reg(INTC + 0x200, 15);
	TEST_CHECK(!active[3] && read_reg(INTC + 0x280) == 0);
	write_reg(INTC + 0x300, 15);
	write_reg(INTC + 0x10, 1);
	write_reg(INTC + 0x34, 2);
	TEST_CHECK(active[3] && read_reg(INTC + 0x908) == 1);
	TEST_CHECK(read_reg(INTC + 0x80) == 1);
	write_reg(INTC + 0x24, 1);
	TEST_CHECK(read_reg(INTC + 0x908) == 2);
	write_reg(INTC + 0x380, 4);
	TEST_CHECK(read_reg(INTC + 0x908) == 0);
	write_reg(INTC + 0x280, 9);
	TEST_CHECK(!active[3] && read_reg(INTC + 0x908) == 0x80000000);
	write_reg(INTC + 0x42c, 0x01000000);
	write_reg(INTC + 0x800, 0x02020100);
	write_reg(INTC + 0x34, 1);
	write_reg(INTC + 0x28, 47);
	write_reg(DEBUG + 124, 0x2f);
	TEST_CHECK(read_reg(DEBUG + 124) == 0x80000000);
	TEST_CHECK(read_reg(DEBUG + 0x800 + 124) == 0x80000000);
	write_reg(INTC + 0x38, 1);
	TEST_CHECK(!read_reg(DEBUG + 124));
	write_reg(INTC + 4, 4);
	write_reg(INTC + 0x200, 9);
	TEST_CHECK(read_reg(INTC + 0x908) == 0);
	TEST_CHECK(read_reg(INTC + 0x1108) == 3 && !active[3]);
	write_reg(INTC + 0x20, 1);
	TEST_CHECK(active[3] && read_reg(INTC + 0x908) == 1);
	write_reg(INTC + 0x24, 1);
	TEST_CHECK(!active[3] && read_reg(INTC + 0x1108) == 3);
	write_reg(INTC + 0x24, 0);
	TEST_CHECK(active[3] && read_reg(INTC + 0x908) == 3);
	write_reg(INTC + 0x24, 3);
	TEST_CHECK(!active[3]);
}

static void transfers(AthrillDeviceRuntime *runtime)
{
	for (unsigned i = 0; i < 124; i++) {
		memory[64 + i] = (uint8)(i + 1);
	}
	for (unsigned i = 0; i < 124; i += 4) {
		uint32 data;
		memcpy(&data, &memory[64 + i], 4);
		write_reg(PRUSS + 64 + i, data);
	}
	write_reg(DEBUG + 4, PRUSS + 64);
	write_reg(DEBUG, 0x04030201);
	write_reg(CODE, burst(0xf1000000, 0x45, 1, 1, 6));
	write_reg(CODE + 4, burst(0x81000000, 0x45, 3, 3, 6));
	write_reg(CODE + 8, burst(0x91000000, 0x28, 3, 3, 6));
	write_reg(CODE + 12, burst(0xe1000000, 0x28, 1, 127, 6));
	write_reg(CODE + 16, 0x2a000000);
	write_reg(CONTROL, 11);
	board_tick(runtime, 2);
	TEST_CHECK(read_reg(CONTROL + 12) == 1);
	board_tick(runtime, 4);
	TEST_CHECK(read_reg(CONTROL + 16) == 1);
	board_tick(runtime, 50);
	TEST_CHECK(read_reg(PRUSS) == 0x02000000 && read_reg(PRUSS + 4) == 0x06050403);
	TEST_CHECK(read_reg(PRUSS + 8) == 0x0807);
	TEST_CHECK(read_reg(PRUSS + 188) == 0x02000000);
	TEST_CHECK(read_reg(PRUSS + 192) == 0x06050403);
	TEST_CHECK(read_reg(PRUSS + 196) == 0x0807);
	TEST_CHECK(read_reg(CONTROL + 12) == 17 && read_reg(CONTROL + 16) == 12);
	write_reg(CONTROL, 0);
	write_reg(DEBUG + 4, PRUSS + 64);
	write_reg(DEBUG, 0x04030201);
	for (unsigned i = 0; i < 4; i++) {
		write_reg(CODE + i * 4, burst(0xf1000000, 2, 1, i, 124 + i));
	}
	write_reg(CODE + 16, 0x2a000000);
	write_reg(CONTROL, 3);
	board_tick(runtime, 100);
	TEST_CHECK(read_reg(DEBUG + 8) == 0x07060504);
	write_reg(CONTROL, 0);
	write_reg(DEBUG + 4, PRUSS + 64);
	write_reg(CODE, burst(0xf1000000, 0, 1, 0, 123));
	write_reg(CODE + 4, burst(0x81000000, 0, 4, 0, 123));
	write_reg(CODE + 8, 0x2a000000);
	write_reg(CONTROL, 3);
	board_tick(runtime, 250);
	for (unsigned i = 0; i < 124; i += 4) {
		uint32 data;
		memcpy(&data, &memory[64 + i], sizeof(data));
		TEST_CHECK(read_reg(OTHER + i) == data);
	}
	write_reg(CODE + 0x4000, burst(0x91000000, 0xe1, 3, 0, 3));
	write_reg(CODE + 0x4004, burst(0x81000000, 0xe1, 4, 8, 3));
	write_reg(CODE + 0x4008, 0x2a000000);
	write_reg(CONTROL + 0x800, 3);
	board_tick(runtime, 300);
	TEST_CHECK(read_reg(PRUSS + 8) == 0x04030201);
	write_reg(CONTROL, 0);
	write_reg(DEBUG + 4, PRUSS + 64);
	write_reg(DEBUG + 8, 0);
	write_reg(CODE, burst(0xf0000000, 3, 1, 0xe2, 3));
	write_reg(CODE + 4, burst(0x80000000, 3, 3, 0xe2, 3));
	write_reg(CODE + 8, immediate(ADD, 0xe2, 0xe2, 4));
	write_reg(CODE + 12, 0x6710e2fd);
	write_reg(CODE + 16, 0x2a000000);
	write_reg(CONTROL, 3);
	board_tick(runtime, 500);
	TEST_CHECK(read_reg(PRUSS) == 0x04030201);
	TEST_CHECK(read_reg(PRUSS + 12) == 0x100f0e0d);
	TEST_CHECK(read_reg(DEBUG + 8) == 16);
}

static void batch(unsigned interval)
{
	AthrillDeviceRuntime *runtime = build_board();
	write_reg(CODE, 0xc91ee000 | (31 << 8));
	write_reg(CODE + 4, 0x241234fe);
	write_reg(CODE + 8, 0x2a000000);
	write_reg(CONTROL, 11);
	write_reg(INTC + 0x10, 1);
	write_reg(INTC + 0x34, 0);
	write_reg(INTC + 0x28, 1);
	while (clock_now < 10000) {
		uint64 time = clock_now + interval;
		board_tick(runtime, time > 10000 ? 10000 : time);
	}
	TEST_CHECK(read_reg(CONTROL + 12) == 5000);
	write_reg(INTC + 0x20, 1);
	board_tick(runtime, 10006);
	TEST_CHECK(read_reg(DEBUG + 120) == 0x1234);
	TEST_CHECK(read_reg(CONTROL + 12) == 5003);
	athrill_device_destroy(runtime);
}

static void host_interrupt(void)
{
	AthrillDeviceRuntime *runtime = build_board();
	write_reg(INTC + 0x420, 2);
	write_reg(INTC + 0x800, 0x00020000);
	write_reg(INTC + 0x10, 1);
	write_reg(INTC + 0x28, 32);
	write_reg(INTC + 0x34, 2);
	for (unsigned i = 0; i < 40; i++) {
		write_reg(CODE + 4 * i, immediate(ADD, 0xe1, 0xe1, 1));
	}
	write_reg(CODE + 160, 0x2400201f);
	write_reg(CODE + 164, 0x2a000000);
	write_reg(CONTROL, 11);
	board_tick(runtime, 0);
	board_tick(runtime, 64);
	TEST_CHECK(!active[3]);
	/* The instruction at 82 is visible to an intervening bus access. */
	clock_now = 81;
	TEST_CHECK(read_reg(CONTROL + 12) == 40 && !active[3]);
	clock_now = 82;
	TEST_CHECK(read_reg(INTC + 0x204) == 1 && active[3]);
	TEST_CHECK(interrupts[3] == 1);
	board_tick(runtime, 128);
	TEST_CHECK(interrupts[3] == 1);
	athrill_device_destroy(runtime);
}

static void simultaneous(void)
{
	AthrillDeviceRuntime *runtime = build_board();
	write_reg(DEBUG + 4, 0x12345678);
	write_reg(CODE, burst(0x81000000, 1, 3, 0, 3));
	write_reg(CODE + 4, 0x2a000000);
	write_reg(CODE + 0x4000, burst(0x91000000, 2, 4, 0, 3));
	write_reg(CODE + 0x4004, 0x2a000000);
	write_reg(CONTROL, 11);
	write_reg(CONTROL + 0x800, 11);
	board_tick(runtime, 2);
	TEST_CHECK(read_reg(PRUSS) == 0x12345678);
	board_tick(runtime, 6);
	TEST_CHECK(read_reg(DEBUG + 0x808) == 0x12345678);
	TEST_CHECK(read_reg(CONTROL + 12) == 3);
	TEST_CHECK(read_reg(CONTROL + 0x80c) == 3);
	athrill_device_destroy(runtime);
}

static void read_during_run(void)
{
	AthrillDeviceRuntime *runtime = build_board();
	write_reg(CODE, immediate(ADD, 0xe1, 0xe1, 1));
	write_reg(CODE + 4, burst(0x81000000, 1, 3, 0, 3));
	write_reg(CODE + 8, 0x21000000);
	write_reg(CONTROL, 11);
	board_tick(runtime, 0);
	clock_now = 19;
	TEST_CHECK(read_reg(PRUSS) == 2);
	TEST_CHECK(read_reg(CONTROL + 12) == 9);
	clock_now = 22;
	TEST_CHECK(read_reg(PRUSS) == 3);
	board_tick(runtime, 64);
	TEST_CHECK(read_reg(PRUSS) == 8);
	athrill_device_destroy(runtime);
}

int main(void)
{
	fields();
	arithmetic();
	logic();
	flow();
	AthrillDeviceRuntime *runtime = build_board();
	control(runtime);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	clock_now = 0;
	interrupts_test();
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	transfers(runtime);
	athrill_device_destroy(runtime);
	batch(1);
	batch(127);
	batch(8192);
	host_interrupt();
	simultaneous();
	read_during_run();
	return 0;
}
