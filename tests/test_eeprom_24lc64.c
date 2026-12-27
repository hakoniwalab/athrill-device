/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"

#include <string.h>
#include <unistd.h>

enum { EEPROM_PAGE_SIZE = 32, IMAGE_SIZE = 8192 };

static const AthrillDeviceModelOps *model = &athrill_device_eeprom_24lc64_model;
static uint64 now;
static uint64 frequency = 1000000U;
static AthrillDeviceHostValue values[2];

static uint64 time_now(void *target)
{
	(void)target;
	return now;
}

static uint64 time_frequency_hz(void *target)
{
	(void)target;
	return frequency;
}

static sint32 host_value(void *target, const char *key, const char **value)
{
	(void)target;
	for (unsigned i = 0; i < 2; i++) {
		if (values[i].key != NULL && strcmp(key, values[i].key) == 0) {
			*value = values[i].value;
			return 0;
		}
	}
	return -1;
}

static const AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps),
	.time_now = time_now,
	.time_frequency_hz = time_frequency_hz,
	.host_value = host_value
};

typedef struct {
	uint32 address;
	const char *name;
	uint8 reg[4];
} Properties;

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	Properties *props = context;
	if (strcmp(name, "reg") != 0 || index != 0U) {
		return -1;
	}
	*value = props->address;
	return 0;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	Properties *props = context;
	if (strcmp(name, "athrill,eeprom") != 0 || index != 0U || props->name == NULL) {
		return -1;
	}
	*value = props->name;
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	Properties *props = context;
	if (strcmp(name, "reg") == 0) {
		*data = props->reg;
		*size = sizeof(props->reg);
		return 0;
	}
	const char *value;
	if (get_string(context, name, 0U, &value) != 0) {
		return -1;
	}
	*data = value;
	*size = (uint32)strlen(value) + 1U;
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	get_property, get_u32, NULL, get_string, NULL
};

static AthrillDeviceNode node(Properties *props)
{
	props->reg[3] = (uint8)props->address;
	AthrillDeviceNode result = {
		0U, props->address == 0x57U ? "/i2c/eeprom@57" : "/i2c/eeprom@50",
		"microchip,24lc64", &node_ops, props
	};
	return result;
}

static sint32 create(Properties *props, void **chip)
{
	AthrillDeviceNode dev = node(props);
	AthrillDeviceCreateArgs args = { .target_ops = &target_ops, .node = &dev };
	TEST_CHECK(model->validate(&dev, NULL, 0U) == 0);
	return model->create(&args, chip);
}

static void *open_chip(Properties *props)
{
	void *chip = NULL;
	TEST_CHECK(create(props, &chip) == 0);
	TEST_CHECK(chip != NULL);
	return chip;
}

static void *memory_chip(void)
{
	static Properties props = { .address = 0x50U };
	return open_chip(&props);
}

static void set_address(void *chip, uint16 address)
{
	TEST_CHECK(model->i2c->start(chip, FALSE));
	model->i2c->write_byte(chip, (uint8)(address >> 8));
	model->i2c->write_byte(chip, (uint8)address);
}

static void write_data(void *chip, uint16 address, const uint8 *data, uint32 size)
{
	set_address(chip, address);
	for (uint32 i = 0; i < size; i++) {
		model->i2c->write_byte(chip, data[i]);
	}
	model->i2c->stop(chip);
}

static void write_one(void *chip, uint16 address, uint8 data)
{
	write_data(chip, address, &data, 1U);
	now += 5000U;
}

static uint8 current_read(void *chip)
{
	TEST_CHECK(model->i2c->start(chip, TRUE));
	uint8 data = model->i2c->read_byte(chip);
	model->i2c->stop(chip);
	return data;
}

static void check_read(void *chip, uint16 address, const uint8 *expected, uint32 size)
{
	set_address(chip, address);
	TEST_CHECK(model->i2c->start(chip, TRUE));
	for (uint32 i = 0; i < size; i++) {
		TEST_CHECK(model->i2c->read_byte(chip) == expected[i]);
	}
	model->i2c->stop(chip);
}

static void check_image(void *chip, const uint8 *expected)
{
	check_read(chip, 0U, expected, IMAGE_SIZE);
}

/* [ADV-CHIP-24LC64-002.T1] */
static void byte_write(void)
{
	Properties props = { 0 };
	for (props.address = 0x4FU; props.address <= 0x58U; props.address++) {
		AthrillDeviceNode dev = node(&props);
		std_bool valid = model->validate(&dev, NULL, 0U) == 0;
		TEST_CHECK(valid == (props.address >= 0x50U && props.address <= 0x57U));
	}
	void *chip = memory_chip();
	write_one(chip, 0x1234U, 0xA5U);
	check_read(chip, 0x1234U, (uint8[]){ 0xA5 }, 1U);
	uint8 expected[IMAGE_SIZE];
	memset(expected, 0xFF, sizeof(expected));
	expected[0x1234] = 0xA5;
	check_image(chip, expected);
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-002.T2] */
static void upper_bits(void)
{
	Properties props = { .address = 0x57U, .name = "unmapped" };
	void *chip = open_chip(&props);
	uint8 data[] = { 0xF2, 0x34, 0x5A };
	AthrillDeviceI2cMessage write = { data, sizeof(data), FALSE, TRUE };
	TEST_CHECK(model->i2c->transfer(chip, &write, 1U) == 0);
	now += 5000U;
	const uint8 expected[] = { 0xFF, 0x5A, 0xFF };
	check_read(chip, 0x1233U, expected, sizeof(expected));
	uint8 address[] = { 0xF2, 0x33 };
	uint8 result[3] = { 0 };
	AthrillDeviceI2cMessage read[] = {
		{ address, sizeof(address), FALSE, FALSE },
		{ result, sizeof(result), TRUE, TRUE }
	};
	TEST_CHECK(model->i2c->transfer(chip, read, 2U) == 0);
	TEST_CHECK(memcmp(result, expected, sizeof(result)) == 0);
	model->destroy(chip);
}

static void seed_pages(void *chip, uint8 *expected)
{
	memset(expected, 0x11, EEPROM_PAGE_SIZE);
	memset(expected + EEPROM_PAGE_SIZE, 0x22, EEPROM_PAGE_SIZE);
	memset(expected + 2 * EEPROM_PAGE_SIZE, 0x33, EEPROM_PAGE_SIZE);
	for (unsigned i = 0; i < 3; i++) {
		write_data(chip, 0x100U + i * EEPROM_PAGE_SIZE, expected + i * EEPROM_PAGE_SIZE, EEPROM_PAGE_SIZE);
		now += 5000U;
	}
}

/* [ADV-CHIP-24LC64-003.T1] */
static void page_wrap(void)
{
	void *chip = memory_chip();
	uint8 expected[3 * EEPROM_PAGE_SIZE];
	seed_pages(chip, expected);
	const uint8 data[] = { 0xA0, 0xA1, 0xA2, 0xA3 };
	write_data(chip, 0x13EU, data, sizeof(data));
	now += 5000U;
	expected[0x20] = 0xA2;
	expected[0x21] = 0xA3;
	expected[0x3E] = 0xA0;
	expected[0x3F] = 0xA1;
	check_read(chip, 0x100U, expected, sizeof(expected));
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-003.T2] */
static void page_overwrite(void)
{
	void *chip = memory_chip();
	uint8 expected[3 * EEPROM_PAGE_SIZE];
	seed_pages(chip, expected);
	uint8 data[] = {
		0x01, 0x3E, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
		0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
		0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
		0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F,
		0x20, 0x21, 0x22, 0x23
	};
	AthrillDeviceI2cMessage write = { data, sizeof(data), FALSE, TRUE };
	TEST_CHECK(model->i2c->transfer(chip, &write, 1U) == 0);
	now += 5000U;
	expected[0x20] = 0x22;
	expected[0x21] = 0x23;
	for (unsigned i = 0; i < 30; i++) {
		expected[0x22 + i] = (uint8)(0x04U + i);
	}
	check_read(chip, 0x100U, expected, sizeof(expected));
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-004.T1] */
static void read_wrap(void)
{
	void *chip = memory_chip();
	write_one(chip, 0x1FFFU, 0x7EU);
	write_one(chip, 0U, 0x81U);
	check_read(chip, 0x1FFEU, (uint8[]){ 0xFF, 0x7E, 0x81, 0xFF }, 4U);
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-004.T2] */
static void current_address(void)
{
	void *chip = memory_chip();
	write_data(chip, 0x120U, (uint8[]){ 0x11, 0x22 }, 2U);
	now += 5000U;
	write_one(chip, 0x13FU, 0x33U);
	TEST_CHECK(current_read(chip) == 0x11U);
	TEST_CHECK(current_read(chip) == 0x22U);
	check_read(chip, 0x11FU, (uint8[]){ 0xFF, 0x11, 0x22, 0xFF }, 4U);
	check_read(chip, 0x13EU, (uint8[]){ 0xFF, 0x33, 0xFF }, 3U);
	model->destroy(chip);
}

static void check_busy(void *chip)
{
	TEST_CHECK(!model->i2c->start(chip, FALSE));
	model->i2c->stop(chip);
	TEST_CHECK(!model->i2c->start(chip, TRUE));
	model->i2c->stop(chip);
	uint8 data = 0x55;
	AthrillDeviceI2cMessage read = { &data, 1U, TRUE, TRUE };
	TEST_CHECK(model->i2c->transfer(chip, &read, 1U) == -1);
	TEST_CHECK(data == 0x55U);
}

/* [ADV-CHIP-24LC64-005.T1] */
static void busy(void)
{
	frequency = 480000000U;
	void *chip = memory_chip();
	write_data(chip, 0x102U, (uint8[]){ 0x77 }, 1U);
	now = 2400000U;
	set_address(chip, 0x101U);
	model->i2c->write_byte(chip, 0x42U);
	now = 3000000U;
	model->i2c->stop(chip);
	check_busy(chip);
	now = 5399999U;
	check_busy(chip);
	now = 5400000U;
	TEST_CHECK(current_read(chip) == 0x77U);
	check_read(chip, 0x100U, (uint8[]){ 0xFF, 0x42, 0x77, 0xFF }, 4U);
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-005.T2] */
static void address_only(void)
{
	void *chip = memory_chip();
	write_data(chip, 0x102U, (uint8[]){ 0x12, 0x34 }, 2U);
	now += 5000U;
	set_address(chip, 0x102U);
	model->i2c->stop(chip);
	TEST_CHECK(model->i2c->start(chip, FALSE));
	model->i2c->write_byte(chip, 0x1FU);
	model->i2c->stop(chip);
	TEST_CHECK(current_read(chip) == 0x12U);
	TEST_CHECK(model->i2c->start(chip, FALSE));
	model->i2c->write_byte(chip, 0x1FU);
	TEST_CHECK(current_read(chip) == 0x34U);
	check_read(chip, 0x101U, (uint8[]){ 0xFF, 0x12, 0x34, 0xFF }, 4U);
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-005.T3] */
static void repeated_start(void)
{
	void *chip = memory_chip();
	const uint8 expected[] = { 0xFF, 0x11, 0x22, 0xFF };
	write_data(chip, 0x101U, expected + 1, 2U);
	now += 5000U;
	set_address(chip, 0x101U);
	model->i2c->write_byte(chip, 0x99U);
	TEST_CHECK(current_read(chip) == 0x22U);
	check_read(chip, 0x100U, expected, sizeof(expected));

	uint8 data[] = { 0x01, 0x01, 0x88 };
	uint8 address[] = { 0x01, 0x00 };
	uint8 result[4] = { 0 };
	AthrillDeviceI2cMessage messages[] = {
		{ data, sizeof(data), FALSE, FALSE },
		{ address, sizeof(address), FALSE, FALSE },
		{ result, sizeof(result), TRUE, TRUE }
	};
	TEST_CHECK(model->i2c->transfer(chip, messages, 3U) == 0);
	TEST_CHECK(memcmp(result, expected, sizeof(expected)) == 0);
	messages[0].stop = TRUE;
	TEST_CHECK(model->i2c->transfer(chip, messages, 3U) == -1);
	TEST_CHECK(memcmp(result, expected, sizeof(expected)) == 0);
	now += 5000U;
	check_read(chip, 0x100U, (uint8[]){ 0xFF, 0x88, 0x22, 0xFF }, 4U);
	model->destroy(chip);
}

static char paths[][sizeof(TEST_TMP_DIR "/24lc64-XXXXXX")] = {
	TEST_TMP_DIR "/24lc64-XXXXXX", TEST_TMP_DIR "/24lc64-XXXXXX"
};

static void cleanup(void)
{
	for (unsigned i = 0; i < 2; i++) {
		if (values[i].value == paths[i]) {
			(void)remove(paths[i]);
		}
	}
}

static void make_file(unsigned index, const char *key)
{
	int fd = mkstemp(paths[index]);
	TEST_CHECK(fd >= 0);
	values[index].key = key;
	values[index].value = paths[index];
	TEST_CHECK(close(fd) == 0);
}

static void check_file(const char *path, const uint8 *expected, size_t size)
{
	uint8 image[IMAGE_SIZE + 1];
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file != NULL);
	TEST_CHECK(fread(image, 1U, sizeof(image), file) == size);
	TEST_CHECK(fgetc(file) == EOF && !ferror(file));
	TEST_CHECK(fclose(file) == 0);
	TEST_CHECK(memcmp(image, expected, size) == 0);
}

/* [ADV-CHIP-24LC64-006.T1] */
static void persistence(void)
{
	Properties props = { .address = 0x50U, .name = "settings" };
	make_file(0, "DEVICE_CONFIG_EEPROM_settings");
	TEST_CHECK(remove(paths[0]) == 0);
	void *chip = open_chip(&props);
	uint8 expected[IMAGE_SIZE];
	memset(expected, 0xFF, sizeof(expected));
	check_file(paths[0], expected, sizeof(expected));
	check_image(chip, expected);
	write_one(chip, 0U, 0xA5U);
	expected[0] = 0xA5;
	check_file(paths[0], expected, sizeof(expected));
	write_data(chip, 0x101U, (uint8[]){ 0x42 }, 1U);
	expected[0x101] = 0x42;
	check_file(paths[0], expected, sizeof(expected));
	TEST_CHECK(model->reset(chip) == 0);
	TEST_CHECK(current_read(chip) == 0xA5U);
	check_image(chip, expected);
	set_address(chip, 0x101U);
	model->i2c->write_byte(chip, 0x99U);
	TEST_CHECK(model->reset(chip) == 0);
	model->i2c->stop(chip);
	check_image(chip, expected);
	model->destroy(chip);
	check_file(paths[0], expected, sizeof(expected));
	chip = open_chip(&props);
	check_image(chip, expected);
	model->destroy(chip);
}

/* [ADV-CHIP-24LC64-006.T2] */
static void two_files(void)
{
	Properties first = { .address = 0x50U, .name = "A_1" };
	Properties second = { .address = 0x57U, .name = "abcdefghijklmno2" };
	make_file(0, "DEVICE_CONFIG_EEPROM_A_1");
	make_file(1, "DEVICE_CONFIG_EEPROM_abcdefghijklmno2");
	void *a = open_chip(&first);
	void *b = open_chip(&second);
	uint8 expected[IMAGE_SIZE];
	memset(expected, 0xFF, sizeof(expected));
	check_file(paths[0], expected, sizeof(expected));
	check_file(paths[1], expected, sizeof(expected));
	write_one(a, 0x1234U, 0x17U);
	write_one(b, 0x1234U, 0x83U);
	model->destroy(a);
	model->destroy(b);
	a = open_chip(&first);
	b = open_chip(&second);
	expected[0x1234] = 0x17;
	check_image(a, expected);
	check_file(paths[0], expected, sizeof(expected));
	expected[0x1234] = 0x83;
	check_image(b, expected);
	check_file(paths[1], expected, sizeof(expected));
	model->destroy(a);
	model->destroy(b);
}

static void check_refused(Properties *props)
{
	void *chip = NULL;
	TEST_CHECK(create(props, &chip) == -1);
}

static void fill_file(const uint8 *image, size_t size)
{
	FILE *file = fopen(paths[0], "wb");
	TEST_CHECK(file != NULL);
	TEST_CHECK(fwrite(image, 1U, size, file) == size);
	TEST_CHECK(fclose(file) == 0);
}

/* [ADV-CHIP-24LC64-006.T3] */
static void invalid_file(void)
{
	Properties props = { .address = 0x50U, .name = "settings" };
	make_file(0, "DEVICE_CONFIG_EEPROM_settings");
	uint8 image[IMAGE_SIZE + 1];
	memset(image, 0x6C, sizeof(image));
	for (size_t size = IMAGE_SIZE - 1; size <= IMAGE_SIZE + 1; size += 2) {
		fill_file(image, size);
		check_refused(&props);
		check_file(paths[0], image, size);
	}
	static char child[sizeof(paths[0]) + sizeof("/child")];
	snprintf(child, sizeof(child), "%s/child", paths[0]);
	values[1].key = "DEVICE_CONFIG_EEPROM_child";
	values[1].value = child;
	props.name = "child";
	check_refused(&props);
	check_file(paths[0], image, sizeof(image));
	fill_file(image, IMAGE_SIZE);
	const char *names[] = { "", "bad-name", "abcdefghijklmnopq" };
	static char key[64];
	values[0].key = key;
	for (unsigned i = 0; i < 3; i++) {
		props.name = names[i];
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EEPROM_%s", props.name);
		check_refused(&props);
		check_file(paths[0], image, IMAGE_SIZE);
	}
}

enum {
	I2C3 = 0x40005C00, CR1 = 0x00, CR2 = 0x04, ISR = 0x18,
	ICR = 0x1C, RXDR = 0x24, TXDR = 0x28,
	TXIS = 1U << 1, RXNE = 1U << 2, NACKF = 1U << 4,
	STOPF = 1U << 5, TC = 1U << 6, BUSY = 1U << 15,
	START = 1U << 13, READ = 1U << 10, AUTOEND = 1U << 25
};

static const AthrillDeviceModelOps *controller = &athrill_device_stm32_i2c_model;

static sint32 controller_reg(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "reg") != 0 || index > 1U) {
		return -1;
	}
	*value = index == 0U ? I2C3 : 0x400U;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)index;
	line->value = strcmp(name, "event") == 0 ? 72U : 73U;
	return 0;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool on)
{
	(void)target;
	(void)line;
	(void)on;
	return 0;
}

static std_bool irq_is_active(void *target, AthrillDeviceIrqLine line)
{
	(void)target;
	(void)line;
	return FALSE;
}

static void end_batch(void *target)
{
	(void)target;
}

static sint32 get_i2c_peripheral(void *context, uint16 address,
	const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	if (address != 0x50U) {
		return -1;
	}
	*ops = model->i2c;
	*instance = context;
	return 0;
}

static void *open_controller(void *chip)
{
	static const AthrillDeviceNodeOps ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
		NULL, controller_reg, NULL, NULL, NULL
	};
	static const AthrillDeviceNode dev = {
		0U, "/soc/i2c@40005c00", "st,stm32-i2c-v2", &ops, NULL
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceResourceOps),
		.get_interrupt = get_interrupt,
		.get_i2c_peripheral = get_i2c_peripheral
	};
	static AthrillDeviceTargetOps target;
	target = target_ops;
	target.irq_set = irq_set;
	target.irq_is_active = irq_is_active;
	target.end_batch = end_batch;
	AthrillDeviceCreateArgs args = { .target_ops = &target, .node = &dev };
	AthrillDeviceConnectArgs connect = { .resources = &resources, .context = chip };
	void *bus = NULL;
	TEST_CHECK(controller->validate(&dev, NULL, 0U) == 0);
	TEST_CHECK(controller->create(&args, &bus) == 0);
	TEST_CHECK(controller->connect(bus, &connect) == 0);
	TEST_CHECK(controller->reset(bus) == 0);
	return bus;
}

static uint32 rd(void *bus, uint32 offset)
{
	uint64 value = 0U;
	TEST_CHECK(controller->mmio->read(bus, I2C3 + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(void *bus, uint32 offset, uint32 value)
{
	uint32 size = offset == TXDR ? 1U : 4U;
	TEST_CHECK(controller->mmio->write(bus, I2C3 + offset, size, value) == 0);
}

static void send(void *bus, uint8 byte)
{
	TEST_CHECK((rd(bus, ISR) & (TXIS | BUSY | NACKF)) == (TXIS | BUSY));
	wr(bus, TXDR, byte);
}

/* [ADV-CHIP-24LC64-007.T1] */
static void stm32(void)
{
	void *chip = memory_chip();
	void *bus = open_controller(chip);
	const uint32 start = (0x50U << 1) | START;
	const uint32 poll = start | (2U << 16);
	wr(bus, CR1, 0xD7U);
	wr(bus, CR2, start | (3U << 16) | AUTOEND);
	send(bus, 0x12);
	send(bus, 0x34);
	send(bus, 0xA5);
	TEST_CHECK((rd(bus, ISR) & (STOPF | BUSY | NACKF)) == STOPF);
	wr(bus, ICR, STOPF);

	now = 4999U;
	wr(bus, CR2, poll);
	TEST_CHECK((rd(bus, ISR) & (NACKF | STOPF | BUSY | TXIS)) == (NACKF | STOPF));
	wr(bus, ICR, NACKF | STOPF);
	TEST_CHECK((rd(bus, ISR) & (NACKF | STOPF)) == 0U);
	now = 5000U;
	wr(bus, CR2, poll);
	send(bus, 0x12);
	send(bus, 0x33);
	TEST_CHECK((rd(bus, ISR) & (TC | TXIS)) == TC);
	wr(bus, CR2, start | READ | (3U << 16) | AUTOEND);
	const uint8 expected[] = { 0xFF, 0xA5, 0xFF };
	for (unsigned i = 0; i < sizeof(expected); i++) {
		TEST_CHECK((rd(bus, ISR) & (RXNE | NACKF)) == RXNE);
		TEST_CHECK(rd(bus, RXDR) == expected[i]);
	}
	TEST_CHECK((rd(bus, ISR) & (STOPF | BUSY | RXNE)) == STOPF);
	controller->destroy(bus);
	model->destroy(chip);
}

int main(int argc, char **argv)
{
	static const struct {
		const char *name;
		void (*run)(void);
	} cases[] = {
		{ "byte-write", byte_write },
		{ "upper-bits", upper_bits },
		{ "page-wrap", page_wrap },
		{ "page-overwrite", page_overwrite },
		{ "read-wrap", read_wrap },
		{ "current-address", current_address },
		{ "busy", busy },
		{ "address-only", address_only },
		{ "repeated-start", repeated_start },
		{ "persistence", persistence },
		{ "two-files", two_files },
		{ "invalid-file", invalid_file },
		{ "stm32", stm32 },
	};
	TEST_CHECK(argc == 2);
	TEST_CHECK(atexit(cleanup) == 0);
	TEST_CHECK(model->i2c != NULL);
	TEST_CHECK(model->i2c->start && model->i2c->write_byte && model->i2c->read_byte);
	TEST_CHECK(model->i2c->stop && model->i2c->transfer);
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		if (strcmp(argv[1], cases[i].name) == 0) {
			cases[i].run();
			return 0;
		}
	}
	fprintf(stderr, "Unknown 24LC64 case: %s\n", argv[1]);
	return 1;
}
