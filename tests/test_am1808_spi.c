/* AM1808 SPI, ST7586S and end-to-end EDMA requests through the board DTB.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>
#ifndef _WIN32
#include <unistd.h>
#endif

enum { SPI = 0x01f0e000, EDMA = 0x01c00000, GPIO = 0x01e26000, MMC = 0x01c40000 };
enum { TX = 0x200, RX = 0x100, OVERRUN = 0x40, DMA = 0x10000, HOLD = 0x10000000 };
enum { A0 = 1 << 11, CS = 1 << 12, RESET = 1 << 16 };

static uint64 clock_now;
static unsigned interrupts[101];
static std_bool active[101];
static uint8 console_bytes[8];
static unsigned console_count;
static char path[128];
static const char *output;
static uint8 memory[256];

static uint64 now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return 300000000;
}

static sint32 host(void *target, const char *key, const char **value)
{
	(void)target;
	if (output && !strcmp(key, "DEVICE_CONFIG_LCD_FILE")) {
		*value = output;
		return 0;
	}
	return -1;
}

static sint32 irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value < 101);
	active[line.value] = high;
	if (high) {
		interrupts[line.value]++;
	}
	return 0;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	line->value = spec->cells[0];
	return 0;
}

static void end_batch(void *target)
{
	(void)target;
}

static sint32 console(void *target, uint32 channel, uint8 data)
{
	(void)target;
	TEST_CHECK(channel == 0 && console_count < sizeof(console_bytes));
	console_bytes[console_count++] = data;
	return 0;
}

typedef struct {
	uint64 address, size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

static Window windows[48];
static unsigned count;

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(count < 48);
	windows[count++] = (Window){ address, size, ops, instance };
	token->value = count;
	return 0;
}

static Window *window(uint64 address)
{
	for (unsigned i = 0; i < count; i++) {
		if (address >= windows[i].address && address < windows[i].address + windows[i].size) {
			return &windows[i];
		}
	}
	TEST_CHECK(0);
	return NULL;
}

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if (address < sizeof(memory)) {
		TEST_CHECK(address + size <= sizeof(memory));
		memcpy(data, memory + address, size);
		return 0;
	}
	Window *w = window(address);
	uint64 value;
	TEST_CHECK(w->ops->read(w->instance, address, size, &value) == 0);
	memcpy(data, &value, size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if (address < sizeof(memory)) {
		TEST_CHECK(address + size <= sizeof(memory));
		memcpy(memory + address, data, size);
		return 0;
	}
	Window *w = window(address);
	uint64 value = 0;
	memcpy(&value, data, size);
	return w->ops->write(w->instance, address, size, value);
}

static const AthrillDeviceTargetOps target = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency,
	.irq_set = irq, .irq_resolve = resolve, .host_value = host, .end_batch = end_batch,
	.mmio_register = register_window, .memory_read = memory_read, .memory_write = memory_write,
	.console_write = console
};

static void write_reg(unsigned address, uint32 data)
{
	TEST_CHECK(memory_write(NULL, address, &data, 4) == 0);
}

static uint32 read_reg(unsigned address)
{
	uint32 data;
	TEST_CHECK(memory_read(NULL, address, &data, 4) == 0);
	return data;
}

static const AthrillDeviceModelOps *spi = &athrill_device_am1808_spi_model;
static const AthrillDeviceModelOps *lcd = &athrill_device_st7586s_model;
static void *master, *panel;
static unsigned selects, deselects, exchanges, tx_requests, rx_requests;
static uint8 sent[32];
static std_bool pins[2];
static AthrillDeviceGpioEdge reset_edge;
static void *reset_context;

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(!index);
	if (!strcmp(name, "width")) {
		*value = 5;
	} else if (!strcmp(name, "height")) {
		*value = 2;
	} else if (!strcmp(name, "column-offset")) {
		*value = 0x101;
	} else if (!strcmp(name, "clock-frequency")) {
		*value = 24000000;
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(!index);
	*address = SPI;
	*size = 0x1000;
	return 0;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	TEST_CHECK(!index);
	line->value = 56;
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	if (!strcmp(name, "cs-gpios")) {
		return -1;
	}
	TEST_CHECK(!index);
	line->value = !strcmp(name, "reset-gpios");
	return 0;
}

static sint32 read_gpio(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	(void)context;
	*high = pins[line.value];
	return 0;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	(void)context;
	TEST_CHECK(line.value == 1);
	reset_edge = edge;
	reset_context = instance;
	return 0;
}

static void select_chip(void *instance, std_bool high)
{
	(void)instance;
	if (high) {
		selects++;
	} else {
		deselects++;
	}
}

static uint8 exchange(void *instance, uint8 value)
{
	(void)instance;
	TEST_CHECK(exchanges < sizeof(sent));
	sent[exchanges++] = value;
	return value ^ 0xff;
}

static sint32 child(void *context, uint32 cs, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	(void)context;
	static const AthrillDeviceSpiPeripheralOps chip = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), select_chip, exchange
	};
	if (cs != 1) {
		return -1;
	}
	*ops = &chip;
	*instance = NULL;
	return 0;
}

static sint32 request(void *context, const char *name, std_bool high)
{
	(void)context;
	if (high && !strcmp(name, "tx")) {
		tx_requests++;
	} else if (high && !strcmp(name, "rx")) {
		rx_requests++;
	}
	return 0;
}

static void setup(const AthrillDeviceModelOps *model, void **instance)
{
	static const AthrillDeviceNodeOps node_ops = { .get_u32 = property, .get_reg = get_reg };
	static const AthrillDeviceNode node = { .ops = &node_ops };
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = get_irq, .get_spi_peripheral = child, .get_gpio = gpio,
		.gpio_read = read_gpio, .watch_gpio = watch, .dma_request = request
	};
	AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	AthrillDeviceConnectArgs connect = { .resources = &resources };
	TEST_CHECK(model->create(&create, instance) == 0);
	TEST_CHECK(model->connect(*instance, &connect) == 0);
	TEST_CHECK(model->reset(*instance) == 0);
}

static uint64 tick(const AthrillDeviceModelOps *model, void *instance, uint64 time)
{
	AthrillDeviceTickResult result;
	clock_now = time;
	TEST_CHECK(model->tick(instance, time, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static void spi_registers(void)
{
	setup(spi, &master);
	windows[count++] = (Window){ SPI, 0x1000, spi->mmio, master };
	TEST_CHECK(read_reg(SPI + 0x40) == 0x80000000 && read_reg(SPI + 0x4c) == 0xff);
	write_reg(SPI + 4, 0x1000003);
	TEST_CHECK(!read_reg(SPI + 4));
	write_reg(SPI, 1);
	write_reg(SPI + 0x14, 0xe02);
	write_reg(SPI + 0x18, 0x100);
	write_reg(SPI + 0x24, 0x100);
	TEST_CHECK(read_reg(SPI + 0x1c) == 0x102 && read_reg(SPI + 0x20) == 0x100);
	write_reg(SPI + 0x28, 0x100);
	TEST_CHECK(read_reg(SPI + 0x1c) == 2);
	write_reg(SPI + 0x54, 0x308);
	write_reg(SPI + 0x58, 0x210);
	write_reg(SPI + 0x5c, 0x205);
	write_reg(SPI + 4, 0x1000003);
	write_reg(SPI + 8, DMA | TX | RX | OVERRUN);
	TEST_CHECK(tx_requests == 1);
	write_reg(SPI + 0x3c, HOLD | 0x1fd0012);
	TEST_CHECK(selects == 1 && tx_requests == 2 && !active[56]);
	write_reg(SPI + 0xc, TX | RX | OVERRUN);
	TEST_CHECK(active[56] && read_reg(SPI + 0x64) == 0x28);
	write_reg(SPI + 0x3c, 0x2fd3456);
	TEST_CHECK(!active[56] && (read_reg(SPI + 0x40) & (1U << 29)));
	TEST_CHECK(tick(spi, master, 399) == 1 && !exchanges);
	TEST_CHECK(tick(spi, master, 400) == 600 && exchanges == 1 && sent[0] == 0x12);
	TEST_CHECK(rx_requests == 1 && tx_requests == 3 && !deselects);
	TEST_CHECK(read_reg(SPI + 0x44) == 0xed && read_reg(SPI + 0x10) == (RX | TX));
	TEST_CHECK(read_reg(SPI + 0x64) == 0x24 && read_reg(SPI + 0x10) == TX);
	TEST_CHECK(tick(spi, master, 1000) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(deselects == 1 && exchanges == 3 && sent[1] == 0x34 && sent[2] == 0x56);
	TEST_CHECK(read_reg(SPI + 0x40) == 0xcba9);
	write_reg(SPI + 8, RX | OVERRUN);
	write_reg(SPI + 0x48, 0x01010000);
	write_reg(SPI + 0x3c, 0x3fd0001);
	TEST_CHECK(tick(spi, master, 1000) == 225);
	TEST_CHECK(tick(spi, master, 1225) == 25 && deselects == 1);
	TEST_CHECK(tick(spi, master, 1250) == ATHRILL_DEVICE_NO_EVENT && deselects == 2);
	write_reg(SPI + 0x48, 0);
	write_reg(SPI + 0x50, 0x208);
	write_reg(SPI + 4, 0x1010003);
	write_reg(SPI + 0x10, RX);
	for (unsigned i = 1; i <= 3; i++) {
		write_reg(SPI + 0x3c, i);
		TEST_CHECK(tick(spi, master, 1250 + i * 300) == ATHRILL_DEVICE_NO_EVENT);
	}
	TEST_CHECK(read_reg(SPI + 0x10) == (TX | RX | OVERRUN));
	TEST_CHECK(read_reg(SPI + 0x40) == 0x40000001 && read_reg(SPI + 0x40) == 0x40000003);
	TEST_CHECK(read_reg(SPI + 0x64) == 0x26 && !active[56]);
	write_reg(SPI + 0x50, 0x205);
	write_reg(SPI + 0x38, 1);
	write_reg(SPI + 0x38, 2);
	TEST_CHECK(tick(spi, master, 2338) == 187);
	TEST_CHECK(tick(spi, master, 2525) == ATHRILL_DEVICE_NO_EVENT);
	write_reg(SPI, 0);
	TEST_CHECK(!read_reg(SPI + 0x50) && !read_reg(SPI + 0x10));
	write_reg(SPI, 1);
	write_reg(SPI + 0x14, 0xe00);
	write_reg(SPI + 0x50, 0x208);
	write_reg(SPI + 4, 0x1000003);
	write_reg(SPI + 0x3c, 0xfd0001);
	TEST_CHECK(tick(spi, master, 2825) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(selects == 2 && deselects == 2 && read_reg(SPI + 0x40) == 0xff);
	spi->destroy(master);
	count = 0;
}

static void send(uint8 code, const uint8 *data, unsigned length)
{
	pins[0] = FALSE;
	lcd->spi->exchange_byte(panel, code);
	pins[0] = TRUE;
	for (unsigned i = 0; i < length; i++) {
		lcd->spi->exchange_byte(panel, data[i]);
	}
}

static void picture(const char *filename, const uint8 expected[10])
{
	FILE *file = fopen(filename, "rb");
	TEST_CHECK(file);
	char header[12];
	TEST_CHECK(fread(header, 1, 11, file) == 11 && !memcmp(header, "P5\n5 2\n255\n", 11));
	uint8 pixels[10];
	TEST_CHECK(fread(pixels, 1, 10, file) == 10 && !memcmp(pixels, expected, 10));
	TEST_CHECK(fgetc(file) == EOF);
	fclose(file);
}

static void panel_commands(void)
{
	clock_now = 0;
	setup(lcd, &panel);
	pins[1] = TRUE;
	lcd->spi->set_chip_select(panel, TRUE);
	send(0x11, NULL, 0);
	send(0x29, NULL, 0);
	send(0x2a, (uint8[]){1,1,1,2}, 4);
	send(0x2b, (uint8[]){0,0,0,1}, 4);
	send(0x2c, (uint8[]){0x0b,0x90,0xc0}, 3);
	TEST_CHECK(!fopen(path, "rb"));
	lcd->spi->exchange_byte(panel, 0x18);
	uint8 original[] = {255,170,0,85,85,0,255,255,255,0};
	picture(path, original);
	send(0x21, NULL, 0);
	TEST_CHECK(tick(lcd, panel, 5999999) == 1);
	picture(path, original);
	TEST_CHECK(tick(lcd, panel, 6000000) == ATHRILL_DEVICE_NO_EVENT);
	picture(path, (uint8[]){0,85,255,170,170,255,0,0,0,255});
	send(0x10, NULL, 0);
	tick(lcd, panel, 12000000);
	uint8 white[10];
	memset(white, 255, sizeof(white));
	picture(path, white);
	send(0x20, NULL, 0);
	send(0x11, NULL, 0);
	send(0x36, (uint8[]){0xc0}, 1);
	tick(lcd, panel, 18000000);
	picture(path, (uint8[]){0,255,255,255,0,85,85,0,170,255});
	send(0x37, (uint8[]){1}, 1);
	send(0x39, NULL, 0);
	tick(lcd, panel, 24000000);
	picture(path, (uint8[]){0,0,0,0,255,0,255,255,255,0});
	send(0x38, NULL, 0);
	send(0x36, (uint8[]){0}, 1);
	send(0x37, (uint8[]){0}, 1);
	send(0x2a, (uint8[]){1,1,1,1}, 4);
	send(0x2b, (uint8[]){0,1,0,1}, 4);
	send(0x2c, (uint8[]){0xff,0x00}, 2);
	tick(lcd, panel, 30000000);
	picture(path, (uint8[]){255,170,0,85,85,255,255,255,255,0});
	send(0x28, NULL, 0);
	tick(lcd, panel, 36000000);
	picture(path, white);
	send(0x29, NULL, 0);
	send(0x01, NULL, 0);
	tick(lcd, panel, 42000000);
	picture(path, white);
	send(0x11, NULL, 0);
	send(0x29, NULL, 0);
	send(0x2c, (uint8[]){0xff,0xff,0xff,0xff}, 4);
	tick(lcd, panel, 48000000);
	picture(path, (uint8[]){0,0,0,0,0,0,0,0,0,0});
	pins[1] = FALSE;
	reset_edge(reset_context, FALSE);
	send(0x11, NULL, 0);
	send(0x29, NULL, 0);
	lcd->destroy(panel);
	picture(path, white);
	TEST_CHECK(remove(path) == 0);
}

static void frame_sequence(void)
{
	char prefix[128], first[160], second[160], third[160];
	snprintf(prefix, sizeof(prefix), "%s-sequence", path);
	snprintf(first, sizeof(first), "%s-000000.pgm", prefix);
	snprintf(second, sizeof(second), "%s-000001.pgm", prefix);
	snprintf(third, sizeof(third), "%s-000002.pgm", prefix);
	output = prefix;
	clock_now = 0;
	setup(lcd, &panel);
	pins[1] = TRUE;
	lcd->spi->set_chip_select(panel, TRUE);
	send(0x11, NULL, 0);
	send(0x29, NULL, 0);
	send(0x2c, (uint8[]){0,0,0,0}, 4);
	uint8 white[10];
	memset(white, 255, sizeof(white));
	picture(first, white);
	send(0x2c, (uint8[]){0,0,0,0}, 4);
	tick(lcd, panel, 6000000);
	TEST_CHECK(!fopen(second, "rb"));
	send(0x2c, (uint8[]){0xff,0xff,0xff,0xff}, 4);
	picture(second, (uint8[]){0,0,0,0,0,0,0,0,0,0});
	lcd->destroy(panel);
	TEST_CHECK(!fopen(third, "rb"));
	TEST_CHECK(remove(first) == 0 && remove(second) == 0);
	output = path;
}

static void board_tick(AthrillDeviceRuntime *runtime, uint64 time)
{
	AthrillDeviceTickResult result;
	clock_now = time;
	TEST_CHECK(athrill_device_tick(runtime, time, &result) == 0);
}

static void command(AthrillDeviceRuntime *runtime, uint8 byte)
{
	write_reg(SPI + 0x3c, byte);
	board_tick(runtime, clock_now + 64);
	TEST_CHECK(read_reg(SPI + 0x40) == 0xff);
}

static void setup_dma(unsigned channel, unsigned source, unsigned destination, unsigned length)
{
	unsigned param = EDMA + 0x4000 + channel * 32;
	write_reg(param, (1 << 20) | (channel << 12));
	write_reg(param + 4, source);
	write_reg(param + 8, (length << 16) | 1);
	write_reg(param + 12, destination);
	write_reg(param + 16, source == SPI + 0x40 ? 0x10000 : 1);
	write_reg(param + 20, 0xffff);
	write_reg(param + 28, 1);
}

static void peripheral_transfers(void)
{
	const unsigned uart = 0x01d0c000;
	memcpy(memory, "ABC", 3);
	setup_dma(13, 0, uart, 3);
	write_reg(EDMA + 0x41b4, 0x4800);
	write_reg(EDMA + 0x1030, 1 << 13);
	write_reg(uart + 0x0c, 3);
	write_reg(uart + 8, 9);
	write_reg(uart + 0x30, 0x4000);
	TEST_CHECK(console_count == 3 && !memcmp(console_bytes, "ABC", 3));
	TEST_CHECK(read_reg(EDMA + 0x1068) & (1 << 13));
	write_reg(EDMA + 0x1070, 1 << 13);
	/* The MMC FIFO window is register storage on this board. */
	write_reg(MMC + 0x28, 0x456789ab);
	write_reg(EDMA + 0x4004, MMC + 0x28);
	write_reg(EDMA + 0x4008, 0x10004);
	write_reg(EDMA + 0x400c, 128);
	write_reg(EDMA + 0x4014, 0xffff);
	write_reg(EDMA + 0x401c, 1);
	write_reg(EDMA + 0x1010, 1);
	TEST_CHECK(read_reg(128) == 0x456789ab);
}

static void board(void)
{
	AthrillDeviceRuntime *runtime;
	const char *const compatibles[] = { "lego,ev3", "ti,am1808", "arm,arm926ej-s", "ti,cp-intc" };
	AthrillDeviceHostValue skip = { ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1" };
	AthrillDeviceBuildOptions options = {
		.dtb_path = EV3_DTB, .target_compatibles = compatibles, .target_compatible_count = 4,
		.host_values = &skip, .host_value_count = 1
	};
	clock_now = 0;
	memset(interrupts, 0, sizeof(interrupts));
	TEST_CHECK(athrill_device_build(&options, &target, NULL, &runtime) == 0);
	TEST_CHECK(read_reg(EDMA + 4) == 0x213344 && read_reg(0x01e30004) == 0x203344);
	TEST_CHECK(read_reg(0x01c08004) == 0x212 && read_reg(0x01c08400) == 0x40003b00);
	TEST_CHECK(read_reg(0x01e38004) == 0x213 && !read_reg(0x01e38100));
	TEST_CHECK(read_reg(MMC + 8) == 0x200 && read_reg(MMC + 12) == 0x26);
	write_reg(MMC + 4, 0x100);
	write_reg(MMC + 0x30, 0x208);
	TEST_CHECK(read_reg(MMC + 8) == 0x210 && read_reg(MMC + 12) == 0x24);
	write_reg(GPIO + 0x10 + 2 * 0x28, ~RESET);
	write_reg(GPIO + 0x18 + 2 * 0x28, RESET);
	write_reg(GPIO + 0x18 + 0x28, CS);
	write_reg(GPIO + 0x10 + 0x28, ~(A0 | CS));
	write_reg(GPIO + 0x1c + 0x28, CS);
	write_reg(SPI, 1);
	write_reg(SPI + 0x14, 0xe00);
	write_reg(SPI + 0x50, 0x308);
	write_reg(SPI + 4, 0x1000003);
	write_reg(GPIO + 0x18 + 0x28, CS);
	command(runtime, 0x10);
	write_reg(GPIO + 0x1c + 0x28, CS);
	command(runtime, 0x11);
	command(runtime, 0x29);
	write_reg(GPIO + 0x18 + 0x28, CS);
	command(runtime, 0x28);
	write_reg(GPIO + 0x1c + 0x28, CS);
	command(runtime, 0x2c);
	write_reg(GPIO + 0x18 + 0x28, A0);
	memory[0] = 0xd1;
	memory[1] = 0x0b;
	memory[2] = 0x90;
	memory[3] = 0xc0;
	setup_dma(18, SPI + 0x40, 100, 4);
	setup_dma(19, 0, SPI + 0x3c, 4);
	/* Loading the final word into the shifter requests another word.
	 * Terminate TX with a dummy set to absorb that last request. */
	write_reg(EDMA + 0x4274, 0x4800);
	write_reg(EDMA + 0x4800, 8);
	write_reg(EDMA + 0x4808, 1);
	write_reg(EDMA + 0x4814, 0xffff);
	write_reg(EDMA + 0x340, 3 << 18);
	write_reg(EDMA + 0x2060, 3 << 18);
	write_reg(EDMA + 0x2030, 3 << 18);
	write_reg(SPI + 8, DMA);
	unsigned start = clock_now;
	TEST_CHECK(read_reg(EDMA + 0x4268) == 0x20001);
	for (unsigned i = 1; i <= 4; i++) {
		board_tick(runtime, start + 64 * i - 1);
		TEST_CHECK(memory[99 + i] == 0);
		board_tick(runtime, start + 64 * i);
		TEST_CHECK(memory[99 + i] == 0xff);
		TEST_CHECK(read_reg(EDMA + 0x1068) == (i < 2 ? 0 : i < 4 ? 1 << 19 : 3 << 18));
	}
	TEST_CHECK(interrupts[11] == 1 && !interrupts[12] && !interrupts[56]);
	TEST_CHECK(read_reg(EDMA + 0x4260) == 8 && !read_reg(EDMA + 0x300));
	write_reg(GPIO + 0x18 + 0x28, CS);
	peripheral_transfers();
	TEST_CHECK(!read_reg(EDMA + 0x300));
	athrill_device_finish(runtime);
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file);
	char header[16];
	TEST_CHECK(fread(header, 1, 15, file) == 15 && !memcmp(header, "P5\n178 128\n255\n", 15));
	uint8 pixels[12];
	TEST_CHECK(fread(pixels, 1, 12, file) == 12);
	TEST_CHECK(!memcmp(pixels, (uint8[]){0,85,170,255,170,0,85,85,255,0,255,255}, 12));
	fclose(file);
	athrill_device_destroy(runtime);
	TEST_CHECK(remove(path) == 0);
}

int main(void)
{
	spi_registers();
	snprintf(path, sizeof(path), "%s/athrill-lcd-XXXXXX", TEST_TMP_DIR);
	int descriptor = mkstemp(path);
	TEST_CHECK(descriptor >= 0);
	close(descriptor);
	TEST_CHECK(remove(path) == 0);
	strcat(path, ".pgm");
	output = path;
	panel_commands();
	frame_sequence();
	board();
	output = NULL;
	setup(lcd, &panel);
	lcd->destroy(panel);
	TEST_CHECK(!fopen(path, "rb"));
	return 0;
}
