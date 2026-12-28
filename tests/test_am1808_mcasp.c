/* SPDX-License-Identifier: MIT */
#include "am1808_board.h"
#include "am1808_serial.h"

enum {
	MCASP = 0x01d00000, INTC = 0x01c34000,
	GBLCTL = 0x44, PDIN = 0x1c, SRCTL = 0x180, RX = 0x60, TX = 0xa0
};

static AthrillDeviceRuntime *runtime;
static void *peer;
static sint32 (*send_byte)(void *, uint8);
static uint8 received[8];
static unsigned bytes;

static sint32 receive(void *context, uint8 value)
{
	(void)context;
	TEST_CHECK(bytes < sizeof(received));
	received[bytes++] = value;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "athrill,axr") || index > 1) {
		return -1;
	}
	/* Serializers 1 to 4 are the board's input ports. */
	*value = index ? 5 : 7;
	return 0;
}

static void attach(void)
{
	static const AthrillDeviceUartPeripheralOps ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(ops), receive
	};
	static const AthrillDeviceNodeOps node_ops = { .get_u32 = property };
	AthrillDeviceNode node = { .ops = &node_ops };
	TEST_CHECK(mcasp_attach(window(MCASP)->instance, &node, &ops, NULL, &send_byte, &peer) == 0);
	TEST_CHECK(mcasp_attach(window(MCASP)->instance, &node, &ops, NULL, &send_byte, &peer) != 0);
}

static void reset(void)
{
	clock_now = 0;
	bytes = 0;
	TEST_CHECK(athrill_device_reset(runtime) == 0);
}

static void write_at(unsigned offset, uint32 value)
{
	write_reg(MCASP + offset, value);
}

static uint32 read_at(unsigned offset)
{
	return read_reg(MCASP + offset);
}

static void advance(uint64 time)
{
	board_tick(runtime, time);
}

static void configure(unsigned direction, unsigned format, unsigned divider, unsigned slots)
{
	write_at(direction + 4, UINT32_MAX);
	write_at(direction + 8, format);
	write_at(direction + 12, (slots << 7) | 2);
	unsigned divisor = divider > 4096 ? 4 : 1;
	write_at(direction + 16, (direction == TX ? 0xe0 : 0xa0) | (divisor - 1));
	write_at(direction + 20, 0x8000 | (divider / divisor - 1));
	write_at(direction + 24, 1);
}

static void pin_test(void)
{
	reset();
	write_at(0x10, 0x80);
	write_at(0x18, 0x80);
	write_at(0x14, 0x80);
	TEST_CHECK(read_at(PDIN) & 0x80);
	write_at(0x20, 0x80);
	TEST_CHECK(!(read_at(PDIN) & 0x80));
	write_at(PDIN, 0x80);
	TEST_CHECK(read_at(PDIN) & 0x80);
	write_at(0x14, 0);
	write_at(0x20, 0x80);
	TEST_CHECK(read_at(PDIN) & 0x80);
	write_at(0x100, 0x12345678);
	TEST_CHECK(read_at(0x100) == 0x12345678);
}

static void clocks(void)
{
	reset();
	write_at(0x14, 0x80);
	write_at(SRCTL + 28, 13);
	configure(TX, 0x38, 4, 0);
	write_at(TX + 16, 0xe1);
	write_at(TX, 0x300);
	TEST_CHECK(!(read_at(SRCTL + 28) & 16));
	write_at(TX, 0x700);
	TEST_CHECK(read_at(SRCTL + 28) & 16);
	TEST_CHECK(read_at(0xc0) & 32);
	write_at(0x21c, 0xa5);
	TEST_CHECK(!(read_at(SRCTL + 28) & 16));
	write_at(TX, 0xf00);
	advance(1000);
	TEST_CHECK(!(read_at(SRCTL + 28) & 16));
	write_at(TX, 0x1f00);
	TEST_CHECK(read_at(RX) == 0x1f00);
	advance(1099);
	TEST_CHECK(!(read_at(SRCTL + 28) & 16));
	for (unsigned bit = 0; bit < 8; bit++) {
		advance(1100 + 100 * bit);
		TEST_CHECK(((read_at(PDIN) >> 7) & 1) == ((0xa5 >> bit) & 1));
		TEST_CHECK(read_at(SRCTL + 28) & 16);
	}
	TEST_CHECK(read_at(0xc0) & 2);
	write_at(0xc0, 0xffff);
	TEST_CHECK(!(read_at(0xc0) & 0xf7));
	write_at(TX, 0);
	TEST_CHECK(!(read_at(SRCTL + 28) & 16));
}

static void dma_and_slots(void)
{
	reset();
	write_at(0x14, 0x180);
	write_at(SRCTL + 28, 13);
	write_at(SRCTL + 32, 13);
	configure(TX, 0x30, 2, 2);
	write_at(TX, 0x700);
	write_at(0x21c, 0);
	TEST_CHECK(read_at(SRCTL + 28) & 16);
	write_at(0x2000, 0xaa);
	write_at(0x2000, 0x55);
	TEST_CHECK(!(read_at(0xc0) & 32));
	write_at(TX, 0x1f00);
	advance(25);
	TEST_CHECK((read_at(PDIN) & 0x180) == 0x100);
	advance(50);
	TEST_CHECK((read_at(PDIN) & 0x180) == 0x80);
	advance(200);
	TEST_CHECK(read_at(0xc4) == 1);
	advance(400);
	TEST_CHECK(read_at(0xc4) == 0);
	advance(425);
	TEST_CHECK(read_at(0xc0) & 1);
	reset();
	write_at(SRCTL + 20, 14);
	write_at(SRCTL + 24, 14);
	configure(RX, 0x8030, 2, 0);
	write_at(TX + 16, 0x40);
	write_at(RX, 31);
	advance(188);
	TEST_CHECK(read_at(SRCTL + 20) & 32);
	TEST_CHECK(read_at(0x294) == 0);
	TEST_CHECK(read_at(0x2000) == 0xff);
	TEST_CHECK(!(read_at(SRCTL + 20) & 32));
	TEST_CHECK(read_at(SRCTL + 24) & 32);
	TEST_CHECK(read_at(0x2000) == 0xff);
	TEST_CHECK(!(read_at(0x80) & 32));
}

/* Clearing the data flag services a burst without a buffer access. */
static void acknowledge(void)
{
	reset();
	write_at(SRCTL + 20, 14);
	write_at(SRCTL + 24, 14);
	configure(RX, 0x8038, 26, 0);
	write_at(TX + 16, 0x40);
	write_at(RX, 31);
	advance(2438);
	TEST_CHECK(read_at(0x80) & 32);
	advance(20000);
	TEST_CHECK(!(read_at(0x80) & 1));
	write_at(0x80, 0xffff);
	TEST_CHECK(!(read_at(0x80) & 32));
	TEST_CHECK(read_at(0x294) == 255);
	TEST_CHECK(!(read_at(0x80) & 32));
	TEST_CHECK(read_at(SRCTL + 24) & 32);
	advance(23500);
	TEST_CHECK(read_at(0x80) & 32);
	TEST_CHECK(read_at(0x80) & 1);
	reset();
	write_at(0x14, 0x80);
	write_at(SRCTL + 28, 13);
	configure(TX, 0x38, 4, 0);
	write_at(TX, 0x700);
	write_at(TX, 0x1f00);
	advance(1000);
	TEST_CHECK(!(read_at(0xc0) & 64));
	write_at(0xc0, 0xffff);
	advance(1200);
	TEST_CHECK(read_at(0xc0) & 64);
	TEST_CHECK(read_at(0xc0) & 32);
}

static void irq_test(void)
{
	reset();
	write_reg(INTC + 0x41c, 0x02000000);
	write_reg(INTC + 0x800, 0x00020000);
	write_reg(INTC + 0x10, 1);
	write_reg(INTC + 0x28, 31);
	write_reg(INTC + 0x34, 2);
	write_at(SRCTL + 20, 14);
	configure(RX, 0x8038, 26, 0);
	write_at(TX + 16, 0x40);
	write_at(RX + 28, 2);
	write_at(RX, 31);
	advance(2437);
	TEST_CHECK(!active[3]);
	/* The error is at 2438. The Arm hears of it within a microsecond. */
	advance(2738);
	TEST_CHECK(active[3] && active[54]);
	TEST_CHECK(read_reg(INTC + 0x908) == 31);
	TEST_CHECK(read_at(0x80) & 2);
	/* The event comes back until its source is cleared. */
	write_reg(INTC + 0x24, 31);
	TEST_CHECK(active[3]);
	write_at(0x80, 2);
	TEST_CHECK(active[3] && !active[54]);
	write_reg(INTC + 0x24, 31);
	TEST_CHECK(!active[3]);
	TEST_CHECK(read_at(0x294) == 255);
}

static void change_inside_slot(void)
{
	reset();
	TEST_CHECK(mcasp_baud(peer, 6000000) == 0);
	write_at(SRCTL + 20, 14);
	configure(RX, 0x38, 4, 0);
	write_at(TX + 16, 0x40);
	write_at(RX, 31);
	advance(25);
	Mcasp *mcasp = window(MCASP)->instance;
	TEST_CHECK(mcasp_deadline(mcasp) == 375);
	clock_now = 160;
	TEST_CHECK(read_at(0x80) & 64);
	TEST_CHECK(!(read_at(0x80) & 32));
	TEST_CHECK(read_at(PDIN) & 32);
	TEST_CHECK(send_byte(peer, 0x05) == 0);
	TEST_CHECK(mcasp_deadline(mcasp) == 175);
	TEST_CHECK(!(read_at(PDIN) & 32));
	clock_now = 220;
	TEST_CHECK(read_at(PDIN) & 32);
	advance(374);
	TEST_CHECK(!(read_at(0x80) & 32));
	advance(375);
	/* Three idle bits, the start bit, then the low four data bits. */
	TEST_CHECK(read_at(0x294) == 0x57);
}

static void uart(uint32 baud)
{
	reset();
	TEST_CHECK(mcasp_baud(peer, baud) == 0);
	unsigned divider = (24000000 + baud / 2) / baud;
	uint64 period = (uint64)divider * 25;
	write_at(0x14, 0x80);
	write_at(SRCTL + 28, 13);
	configure(TX, 0x58, divider, 0);
	write_at(TX, 0x700);
	write_at(0x21c, 0xe00 | (0x96 << 1));
	write_at(TX, 0x1f00);
	advance(5 * period);
	TEST_CHECK(bytes == 0);
	advance(6 * period);
	TEST_CHECK(bytes == 1 && received[0] == 0x96);
	write_at(0x21c, 0xc00 | (0x55 << 1));
	advance(12 * period);
	TEST_CHECK(bytes == 1);
	reset();
	write_at(SRCTL + 20, 14);
	configure(RX, 0x38, divider, 0);
	write_at(TX + 16, 0x40);
	write_at(RX, 31);
	TEST_CHECK(send_byte(peer, 0x69) == 0);
	advance((15 * period + 3) / 4);
	TEST_CHECK(read_at(0x294) == ((0x69 << 1) & 255));
	advance((31 * period + 3) / 4);
	TEST_CHECK(read_at(0x294) == 0xfe);
}

int main(void)
{
	runtime = build_board();
	attach();
	pin_test();
	clocks();
	dma_and_slots();
	acknowledge();
	irq_test();
	change_inside_slot();
	uart(2400);
	uart(9600);
	uart(115200);
	uart(460800);
	athrill_device_destroy(runtime);
	return 0;
}
