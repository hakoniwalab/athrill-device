/* AM1808 MMC/SD and EDMA on the EV3 board. SPDX-License-Identifier: MIT */
#include "am1808_board.h"

enum {
	MMC = 0x01c40000, EDMA = 0x01c00000,
	CTL = MMC, CLK = MMC + 4, ST0 = MMC + 8, ST1 = MMC + 12, IM = MMC + 16,
	TOR = MMC + 20, TOD = MMC + 24, BLEN = MMC + 28, NBLK = MMC + 32, NBLC = MMC + 36,
	DRR = MMC + 40, DXR = MMC + 44, CMD = MMC + 48, ARG = MMC + 52,
	RSP01 = MMC + 56, RSP67 = MMC + 68, DRSP = MMC + 72, CIDX = MMC + 80,
	SDIOCTL = MMC + 100, SDIOST = MMC + 104, SDIOIEN = MMC + 108, SDIOIST = MMC + 112,
	FIFO = MMC + 116,
	DONE = 1, BUSY_DONE = 2, ANSWER = 4, TX = 0x200, RX = 0x400, LAST = 0x1000,
	CLKSTP = 2, FIFODIR = 2,
	SHORT = 0x280, LONG = 0x480, DATA = 0xa000, WRITE = 0x800, DMA = 0x10000,
	CARD_CLOCK = 12, BLOCK = 512, RCA = 0x12340000
};

static AthrillDeviceRuntime *runtime;

static void advance(unsigned clocks)
{
	board_tick(runtime, clock_now + clocks * CARD_CLOCK);
}

static void command(uint32 word, uint32 argument)
{
	write_reg(ARG, argument);
	write_reg(CMD, word);
	unsigned response = (word & 0x600) == 0x400 ? 136 : (word & 0x600) ? 48 : 0;
	unsigned clocks = 48 + response + (word & 0x4000 ? 80 : 0);
	advance(clocks - 1);
	TEST_CHECK(!(read_reg(ST0) & ANSWER));
	advance(1);
	TEST_CHECK((read_reg(ST0) & 7) == (ANSWER | (word & 0x100 ? BUSY_DONE : 0)));
	TEST_CHECK(!(read_reg(ST0) & 7));
	TEST_CHECK(read_reg(CMD) == (word & 0xffff) && read_reg(ARG) == argument);
}

static void identify(void)
{
	write_reg(CLK, 0x102);
	write_reg(TOR, 255);
	command(0x4000, 0);
	command(SHORT | 8, 0x1aa);
	TEST_CHECK(read_reg(RSP67) == 0x1aa && read_reg(CIDX) == 8);
	command(SHORT | 55, 0);
	TEST_CHECK(read_reg(RSP67) & 0x20);
	command(0x680 | 41, 0x40ff8000);
	TEST_CHECK(read_reg(RSP67) == 0xc0ff8000 && read_reg(CIDX) == 63);
	command(LONG | 2, 0);
	TEST_CHECK(read_reg(CIDX) == 63 && read_reg(RSP67) == 0x00415441);
	TEST_CHECK(read_reg(RSP67 - 4) == 0x5448524c && read_reg(RSP01 + 4) == 0x10000000);
	TEST_CHECK(read_reg(RSP01) == 0x0101ab01);
	command(SHORT | 3, 0);
	TEST_CHECK((read_reg(RSP67) & 0xffff0000) == RCA);
	command(LONG | 9, RCA);
	TEST_CHECK(read_reg(RSP67) == 0x400e0032 && read_reg(RSP67 - 4) == 0x59590000);
	TEST_CHECK(read_reg(RSP01 + 4) == 0x00007f80 && read_reg(RSP01) == 0x0a400001);
	command(SHORT | 0x100 | 7, RCA);
	command(SHORT | 55, RCA);
	command(SHORT | 6, 2);
	write_reg(CTL, 4);
	command(SHORT | 16, BLOCK);
}

static void timeout(void)
{
	TEST_CHECK(read_reg(CLK) == 255 && read_reg(ST0) == TX && read_reg(ST1) == 0x26);
	TEST_CHECK(read_reg(BLEN) == BLOCK && read_reg(NBLC) == 0xffff);
	write_reg(CTL, 3);
	write_reg(CLK, 0x301);
	write_reg(TOR, 7);
	write_reg(IM, 0x14);
	write_reg(CMD, SHORT | 8);
	advance(100);
	TEST_CHECK(!interrupts[16] && read_reg(ST0) == TX);
	write_reg(CTL, 0);
	write_reg(CMD, SHORT | 8);
	board_tick(runtime, clock_now + 16 * 20);
	write_reg(CLK, 0x201);
	advance(200);
	TEST_CHECK(read_reg(ST1) & 2);
	write_reg(CLK, 0x301);
	board_tick(runtime, clock_now + 16 * 35 - 1);
	TEST_CHECK(read_reg(ST0) == TX && !interrupts[16]);
	board_tick(runtime, clock_now + 1);
	TEST_CHECK(read_reg(ST0) == (TX | 16) && read_reg(ST0) == TX);
	TEST_CHECK(interrupts[16] == 1 && !active[16]);
	write_reg(TOR, 0);
	write_reg(CMD, SHORT | 8);
	advance(300);
	TEST_CHECK(read_reg(ST0) == TX && interrupts[16] == 1);
	write_reg(CLK, 0x102);
	command(0, 0);
	TEST_CHECK(interrupts[16] == 2 && !active[16]);
}

static void data_timeout(void)
{
	write_reg(TOR, 0x1ff);
	write_reg(TOD, 3);
	write_reg(IM, 8);
	command(SHORT | DATA | 13, RCA);
	advance(65538);
	TEST_CHECK(!read_reg(ST0) && !interrupts[16]);
	advance(1);
	TEST_CHECK(read_reg(ST0) == 8 && !read_reg(ST0) && interrupts[16] == 1);
	write_reg(IM, 0);
	write_reg(TOR, 255);
}

static void fifo_control(void)
{
	write_reg(FIFO, 3);
	write_reg(FIFO, 2);
	write_reg(DXR, 0x12345678);
	write_reg(FIFO, 0x1a);
	for (unsigned i = 0; i < 57; i++) {
		write_reg(DXR, i);
	}
	write_reg(FIFO, 2);
	TEST_CHECK(read_reg(ST1) == 0x40);
	write_reg(FIFO, 0x1a);
	TEST_CHECK(!read_reg(ST1));
	write_reg(CTL, 5);
	TEST_CHECK(read_reg(ST1) == 0x24 && read_reg(ST0) == TX);
	write_reg(CTL, 4);
	write_reg(FIFO, 0);
	write_reg(BLEN, 8);
	write_reg(NBLK, 1);
	command(SHORT | 55, RCA);
	command(SHORT | DATA | 51, 0);
	advance(17);
	TEST_CHECK(read_reg(ST0) == (RX | LAST) && read_reg(ST0) == RX);
	TEST_CHECK(read_reg(DRR) == 0x3502 && !read_reg(ST0));
	TEST_CHECK(!read_reg(DRR));
	advance(17);
	TEST_CHECK(read_reg(ST0) == DONE);
}

static void dma_setup(std_bool writing, unsigned bytes, unsigned level)
{
	unsigned channel = writing ? 17 : 16;
	unsigned param = EDMA + 0x4000 + channel * 32;
	write_reg(param, (1 << 20) | (channel << 12) | 4);
	write_reg(param + 4, writing ? 0 : DRR);
	write_reg(param + 8, (level / 4 << 16) | 4);
	write_reg(param + 12, writing ? DXR : 0);
	write_reg(param + 16, writing ? 4 : 4 << 16);
	write_reg(param + 20, 0xffff);
	write_reg(param + 24, writing ? level : level << 16);
	write_reg(param + 28, bytes / level);
	write_reg(EDMA + 0x340, 3 << 16);
	write_reg(EDMA + 0x1030, 1U << channel);
	write_reg(EDMA + 0x1060, 1U << channel);
}

static void transfer(std_bool writing, std_bool dma, unsigned blocks, unsigned level)
{
	unsigned length = blocks * BLOCK;
	unsigned channel = writing ? 17 : 16;
	unsigned index = (writing ? 24 : 17) + (blocks > 1);
	write_reg(FIFO, 1);
	write_reg(FIFO, (writing ? 2 : 0) | (level == 64 ? 4 : 0));
	write_reg(BLEN, BLOCK);
	write_reg(NBLK, blocks);
	write_reg(IM, ANSWER | LAST | DONE | (writing ? TX : RX));
	unsigned pulses = interrupts[16];
	unsigned completed = interrupts[11];
	if (dma) {
		dma_setup(writing, length, level);
	} else if (writing) {
		for (unsigned i = 0; i < level; i += 4) {
			write_reg(DXR, read_reg(i));
		}
	}
	command(SHORT | DATA | index | (writing ? WRITE : 0) | (dma ? DMA : 0), 4);
	TEST_CHECK(read_reg(NBLC) == blocks);
	TEST_CHECK(interrupts[16] == pulses + 1 + (dma && writing));
	uint64 start = clock_now;
	for (unsigned offset = 0; offset < length; offset += level) {
		unsigned clocks = level * 2 + (offset % BLOCK == 0);
		advance(clocks - 1);
		TEST_CHECK(!(read_reg(ST0) & (LAST | DONE)));
		advance(1);
		std_bool last = offset + level == length;
		uint32 status = read_reg(ST0);
		TEST_CHECK((status & LAST) == (last ? LAST : 0) && !(status & DONE));
		if (dma) {
			unsigned frames = (length - offset) / level - 1;
			if (writing && frames) {
				frames--;
			}
			TEST_CHECK(read_reg(EDMA + 0x4000 + channel * 32 + 28) == frames);
			TEST_CHECK(interrupts[11] == completed + !frames);
		} else if (!writing) {
			TEST_CHECK(status & RX);
			TEST_CHECK(read_reg(ST0) == RX);
			TEST_CHECK((read_reg(ST1) & 0x48) == (level == 64 ? 0x48 : 0));
			for (unsigned i = 0; i < level; i += 4) {
				write_reg(offset + i, read_reg(DRR));
			}
			TEST_CHECK(!read_reg(ST0));
		} else if (!last) {
			TEST_CHECK(status & TX);
			for (unsigned i = 0; i < level; i += 4) {
				write_reg(DXR, read_reg(offset + level + i));
			}
		}
		if ((offset + level) % BLOCK == 0) {
			advance(16);
			TEST_CHECK(!(read_reg(ST0) & DONE));
			advance(1);
			if (writing) {
				TEST_CHECK(read_reg(ST1) & 1);
				advance(1);
				TEST_CHECK(read_reg(DRSP) == 5 && !(read_reg(ST1) & 1));
			}
			TEST_CHECK(read_reg(NBLC) == blocks - (offset + level) / BLOCK);
			TEST_CHECK((read_reg(ST0) & DONE) == (last ? DONE : 0));
			TEST_CHECK(clock_now - start == (uint64)(offset + level) / BLOCK *
				(1024 + 18 + writing) * CARD_CLOCK);
		}
	}
	TEST_CHECK(!active[16] && !active[11] && !interrupts[12]);
	TEST_CHECK(interrupts[16] == pulses + 3 + length / level - (writing && !dma));
	TEST_CHECK(!read_reg(EDMA + 0x300));
	if (dma) {
		TEST_CHECK(read_reg(EDMA + 0x1068) == (1U << channel));
		write_reg(EDMA + 0x1070, 1U << channel);
	}
	write_reg(IM, 0);
	if (blocks > 1) {
		command(SHORT | 0x100 | 12, 0);
	}
}

static void check_image(const uint8 *expected, unsigned bytes)
{
	uint8 data[2 * BLOCK];
	FILE *file = fopen(image, "rb");
	TEST_CHECK(file && !fseek(file, 4 * BLOCK, SEEK_SET));
	TEST_CHECK(fread(data, 1, bytes, file) == bytes);
	TEST_CHECK(!memcmp(data, expected, bytes));
	fclose(file);
}

static void round_trip(std_bool dma, unsigned blocks, unsigned level)
{
	uint8 expected[2 * BLOCK];
	for (unsigned i = 0; i < blocks * BLOCK; i++) {
		expected[i] = i * 17 + (i >> 8) + blocks + dma;
	}
	memcpy(memory, expected, blocks * BLOCK);
	transfer(TRUE, dma, blocks, level);
	check_image(expected, blocks * BLOCK);
	memset(memory, 0, blocks * BLOCK);
	transfer(FALSE, dma, blocks, level);
	TEST_CHECK(!memcmp(memory, expected, blocks * BLOCK));
}

static void reverse_fifo(std_bool writing)
{
	unsigned direction = writing ? FIFODIR : 0;
	unsigned completed = interrupts[11];
	write_reg(FIFO, 1);
	write_reg(FIFO, direction);
	write_reg(BLEN, BLOCK);
	write_reg(NBLK, 1);
	if (writing) {
		for (unsigned i = 0; i < BLOCK; i++) {
			memory[i] = i * 13 + (i >> 8);
		}
		for (unsigned i = 0; i < 64; i += 4) {
			write_reg(DXR, read_reg(i));
		}
	}
	command(SHORT | DATA | (writing ? WRITE | 24 : 17), 4);
	advance(1);
	TEST_CHECK(!(read_reg(ST1) & CLKSTP));

	/* Empty or fill the FIFO before the first burst reaches the card. */
	write_reg(FIFO, direction ^ FIFODIR);
	for (unsigned i = 0; i < 64; i += 4) {
		if (writing) {
			TEST_CHECK(read_reg(DRR) == read_reg(i));
		} else {
			write_reg(DXR, 0x12345600 + i);
		}
	}
	advance(64);
	TEST_CHECK(read_reg(ST1) & CLKSTP);
	TEST_CHECK(!(read_reg(ST0) & (RX | LAST | DONE)));
	TEST_CHECK(read_reg(NBLC) == 1);

	write_reg(FIFO, direction);
	for (unsigned i = 0; i < 64; i += 4) {
		if (writing) {
			write_reg(DXR, read_reg(i));
		} else {
			TEST_CHECK(read_reg(DRR) == 0x12345600 + i);
		}
		TEST_CHECK(!!(read_reg(ST1) & CLKSTP) == (i < 28));
	}
	for (unsigned offset = 0; offset < BLOCK; offset += 32) {
		advance(64 + (offset == 0));
		if (writing) {
			for (unsigned i = offset + 64; i < BLOCK && i < offset + 96; i += 4) {
				write_reg(DXR, read_reg(i));
			}
		} else {
			TEST_CHECK(read_reg(ST0) & RX);
			for (unsigned i = offset; i < offset + 32; i += 4) {
				write_reg(i, read_reg(DRR));
			}
		}
	}
	advance(17 + writing);
	TEST_CHECK(read_reg(ST0) & DONE);
	TEST_CHECK(!read_reg(NBLC) && interrupts[11] == completed && !read_reg(EDMA + 0x1068));
	check_image(memory, BLOCK);
}

static void short_burst(void)
{
	/* Link an eight-byte final burst after a full 32-byte AB frame. */
	unsigned param = EDMA + 0x4200;
	unsigned tail = EDMA + 0x4800;
	dma_setup(FALSE, 32, 32);
	write_reg(param, 4);
	write_reg(param + 20, 0x4800);
	write_reg(tail, 4 | (16 << 12) | (1 << 20));
	write_reg(tail + 4, DRR);
	write_reg(tail + 8, (2 << 16) | 4);
	write_reg(tail + 12, 32);
	write_reg(tail + 16, 4 << 16);
	write_reg(tail + 20, 0xffff);
	write_reg(tail + 28, 1);
	write_reg(FIFO, 1);
	write_reg(FIFO, 0);
	write_reg(NBLK, 1);
	write_reg(BLEN, 40);
	write_reg(IM, RX | LAST | DONE);
	memset(memory, 0, 40);
	unsigned pulses = interrupts[16];
	write_reg(ARG, 4);
	write_reg(CMD, SHORT | DATA | 17);
	write_reg(CMD, read_reg(CMD) | DMA);
	advance(96);
	TEST_CHECK(read_reg(ST0) == ANSWER && !read_reg(EDMA + 0x1068));
	advance(65);
	TEST_CHECK(read_reg(param + 8) == ((2 << 16) | 4));
	TEST_CHECK(interrupts[16] == pulses + 1 && !read_reg(EDMA + 0x1068));
	advance(15);
	TEST_CHECK(!read_reg(EDMA + 0x1068));
	advance(1);
	TEST_CHECK(read_reg(EDMA + 0x1068) == (1 << 16));
	TEST_CHECK(interrupts[16] == pulses + 3);
	TEST_CHECK(read_reg(ST0) == LAST);
	advance(17);
	TEST_CHECK(read_reg(ST0) == DONE && interrupts[16] == pulses + 4);
	check_image(memory, 40);
	write_reg(EDMA + 0x1070, 1 << 16);
	write_reg(IM, 0);
}

static void bus_widths(void)
{
	write_reg(FIFO, 1);
	write_reg(FIFO, 8);
	write_reg(BLEN, 8);
	write_reg(NBLK, 1);
	write_reg(CTL, 0x200);
	command(SHORT | DATA | 17, 4);
	advance(64);
	TEST_CHECK(!read_reg(ST0));
	advance(1);
	TEST_CHECK(read_reg(DRR) == ((uint32)memory[0] << 16 | (uint32)memory[1] << 8 | memory[2]));
	advance(17);
	TEST_CHECK(read_reg(ST0) == (LAST | DONE));
	write_reg(FIFO, 1);
	write_reg(FIFO, 16);
	write_reg(CTL, 0x100);
	command(SHORT | DATA | 17, 4);
	advance(9);
	TEST_CHECK(read_reg(DRR) == ((uint32)memory[1] << 8 | memory[0]));
	advance(17);
	TEST_CHECK(read_reg(ST0) == (LAST | DONE));
	write_reg(CTL, 4);
}

static void read_wait(void)
{
	write_reg(SDIOCTL, 3);
	write_reg(SDIOIEN, 3);
	write_reg(FIFO, 5);
	write_reg(FIFO, 4);
	write_reg(NBLK, 2);
	write_reg(BLEN, 64);
	command(SHORT | DATA | 18, 4);
	advance(146);
	TEST_CHECK(read_reg(SDIOST) == 1 && !read_reg(SDIOIST));
	advance(2);
	TEST_CHECK(read_reg(SDIOST) == 5 && read_reg(SDIOIST) == 2);
	TEST_CHECK(interrupts[17] == 1 && !active[17]);
	write_reg(SDIOIST, 1);
	TEST_CHECK(read_reg(SDIOIST) == 2);
	write_reg(SDIOIST, 2);
	TEST_CHECK(!read_reg(SDIOIST));
	for (unsigned i = 0; i < 16; i++) {
		read_reg(DRR);
	}
	advance(200);
	TEST_CHECK(read_reg(NBLC) == 1);
	write_reg(SDIOCTL, 0);
	advance(146);
	TEST_CHECK(!read_reg(NBLC) && (read_reg(ST0) & DONE));
	command(SHORT | 0x100 | 12, 0);
}

static void stream(void)
{
	write_reg(FIFO, 1);
	write_reg(FIFO, 0);
	write_reg(NBLK, 1);
	write_reg(BLEN, 32);
	command(SHORT | DATA | 0x1000 | 18, 4);
	advance(164);
	TEST_CHECK(read_reg(NBLC) == 0xffff && (read_reg(ST1) & 0x4a) == 0x4a);
	TEST_CHECK(read_reg(ST0) == RX);
	command(SHORT | 0x100 | 12, 0);
	TEST_CHECK(!(read_reg(ST1) & 2));
}

int main(void)
{
	runtime = build_board();
	board_tick(runtime, 0);
	timeout();
	athrill_device_destroy(runtime);

	char path[] = TEST_TMP_DIR "/athrill-mmc-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0);
	close(fd);
	FILE *file = fopen(path, "wb");
	TEST_CHECK(file && !fseek(file, 512 * 1024 - 1, SEEK_SET));
	TEST_CHECK(fputc(0, file) == 0 && !fclose(file));
	image = path;
	runtime = build_board();
	board_tick(runtime, 0);
	identify();
	data_timeout();
	fifo_control();
	round_trip(FALSE, 1, 32);
	round_trip(FALSE, 2, 64);
	round_trip(TRUE, 1, 64);
	round_trip(TRUE, 2, 32);
	reverse_fifo(FALSE);
	reverse_fifo(TRUE);
	short_burst();
	bus_widths();
	read_wait();
	stream();
	athrill_device_destroy(runtime);
	TEST_CHECK(remove(path) == 0);
	return 0;
}
