/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"

#include <math.h>
#include <stdint.h>
#include <string.h>
#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

enum {
	BASE = 0x40012000, ADC2 = 0x100, ADC3 = 0x200, CSR = 0x300,
	ISR = 0x00, CR = 0x08, CFGR = 0x0C, CFGR2 = 0x10, PCSEL = 0x1C,
	H7_SQR1 = 0x30, H7_DR = 0x40, ADRDY = 1, ADSTART = 4,
	SR = 0x00, CR1 = 0x04, CR2 = 0x08, F7_SQR1 = 0x2C, SQR3 = 0x34,
	F7_DR = 0x4C, SWSTART = 0x40000000
};

static const AthrillDeviceModelOps *model = &athrill_device_stm32_adc_model;
static const char h7[] = "athrill,stm32h7-adc";
static const char f7[] = "athrill,stm32f7-adc";

enum { REG, PINS, VOLTAGE, CURRENT, BUS, LOAD, REFERENCE, SOURCE };

static struct {
	const char *name;
	uint8 data[48];
	uint32 size;
	std_bool present;
} properties[] = {
	{ .name = "reg" },
	{ .name = "athrill,adc-channel-microvolts" },
	{ .name = "athrill,adc-battery-voltage-channel" },
	{ .name = "athrill,adc-battery-current-channel" },
	{ .name = "athrill,bus-microvolt" },
	{ .name = "athrill,current-microamp" },
	{ .name = "athrill,adc-reference-microvolt" },
	{ .name = "value-source" }
};

static void append(unsigned index, uint32 value)
{
	uint32 pos = properties[index].size;
	TEST_CHECK(pos + 4 <= sizeof(properties[index].data));
	for (unsigned i = 0; i < 4; i++) {
		properties[index].data[pos + i] = (uint8)(value >> (24 - 8 * i));
	}
	properties[index].size += 4;
	properties[index].present = TRUE;
}

static void cell(unsigned index, uint32 value)
{
	properties[index].size = 0;
	append(index, value);
}

static void pair(unsigned index, uint32 channel, uint32 value)
{
	cell(index, channel);
	append(index, value);
}

static void pin(uint32 channel, uint32 uv)
{
	append(PINS, channel);
	append(PINS, uv);
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	for (unsigned i = 0; i < sizeof(properties) / sizeof(properties[0]); i++) {
		if (properties[i].present && strcmp(name, properties[i].name) == 0) {
			*data = properties[i].data;
			*size = properties[i].size;
			return 0;
		}
	}
	return -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const void *data;
	uint32 size;
	if (get_property(context, name, &data, &size) != 0 || index >= size / 4) {
		return -1;
	}
	const uint8 *p = (const uint8 *)data + 4 * index;
	*value = (uint32)p[0] << 24 | (uint32)p[1] << 16 | (uint32)p[2] << 8 | p[3];
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	uint32 base, length;
	if (get_u32(context, "reg", 2 * index, &base) != 0 ||
	    get_u32(context, "reg", 2 * index + 1, &length) != 0) {
		return -1;
	}
	*address = base;
	*size = length;
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceNodeOps),
	.get_property = get_property,
	.get_u32 = get_u32,
	.get_reg = get_reg
};

static AthrillDeviceNode node = { 0U, "/soc/adc@40012000", NULL, &node_ops, NULL };
static AthrillDeviceMotorStatus motors[16];
static uint32 motor_count, calls;
static std_bool missing_source;

static sint32 motor_status(void *instance, uint32 index, AthrillDeviceMotorStatus *status)
{
	TEST_CHECK(instance == motors);
	static uint32 next;
	TEST_CHECK(index == next);
	calls++;
	if (index >= motor_count) {
		next = 0;
		return -1;
	}
	*status = motors[index];
	next = index == 15 ? 0 : index + 1;
	return 0;
}

static const AthrillDeviceMotorStatusOps motor_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMotorStatusOps),
	motor_status
};

static sint32 get_motor_status(void *context, const char *name,
	const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	(void)context;
	if (strcmp(name, "value-source") != 0 || !properties[SOURCE].present ||
	    missing_source || !motor_count) {
		return -1;
	}
	*ops = &motor_ops;
	*instance = motors;
	return 0;
}

static sint32 get_value_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceValueProviderOps)
	};
	(void)context;
	if (strcmp(name, "value-source") != 0 || !properties[SOURCE].present || missing_source) {
		return -1;
	}
	source->ops = &ops;
	source->instance = motors;
	return 0;
}

static unsigned interrupts;

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(name == NULL);
	if (index >= 2) {
		return -1;
	}
	interrupts++;
	line->value = 18 + index;
	return 0;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)target;
	(void)line;
	TEST_CHECK(!asserted);
	return 0;
}

static void end_batch(void *target)
{
	(void)target;
	TEST_CHECK(0);
}

static const AthrillDeviceTargetOps target = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps),
	.irq_set = irq_set,
	.end_batch = end_batch
};

static const AthrillDeviceResourceOps resources = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceResourceOps),
	.get_interrupt = get_interrupt,
	.get_motor_status = get_motor_status,
	.get_value_source = get_value_source
};

static const AthrillDeviceConnectArgs connect_args = { .resources = &resources };

static sint32 create(const char *compatible, void **adc)
{
	AthrillDeviceCreateArgs args = { .node = &node, .target_ops = &target };
	node.matched_compatible = compatible;
	return model->create(&args, adc);
}

static void *open_adc(const char *compatible)
{
	void *adc = NULL;
	TEST_CHECK(create(compatible, &adc) == 0);
	TEST_CHECK(adc != NULL);
	interrupts = 0;
	TEST_CHECK(model->connect(adc, &connect_args) == 0);
	TEST_CHECK(interrupts == 2);
	TEST_CHECK(model->reset(adc) == 0);
	return adc;
}

static uint32 read_bytes(void *adc, uint32 offset, uint32 size)
{
	uint64 value = 0;
	TEST_CHECK(model->mmio->read(adc, BASE + offset, size, &value) == 0);
	TEST_CHECK(value <= UINT32_MAX);
	return (uint32)value;
}

static void write_bytes(void *adc, uint32 offset, uint32 size, uint32 value)
{
	TEST_CHECK(model->mmio->write(adc, BASE + offset, size, value) == 0);
}

static uint32 rd(void *adc, uint32 offset)
{
	return read_bytes(adc, offset, 4);
}

static void wr(void *adc, uint32 offset, uint32 value)
{
	write_bytes(adc, offset, 4, value);
}

static FILE *capture;
static int saved_stderr;

static void capture_messages(void)
{
	capture = tmpfile();
	TEST_CHECK(capture != NULL);
	TEST_CHECK(fflush(stderr) == 0);
	saved_stderr = dup(fileno(stderr));
	TEST_CHECK(saved_stderr >= 0);
	TEST_CHECK(dup2(fileno(capture), fileno(stderr)) >= 0);
}

static void messages(char *text, size_t size, unsigned lines)
{
	TEST_CHECK(fflush(stderr) == 0);
	TEST_CHECK(dup2(saved_stderr, fileno(stderr)) >= 0);
	TEST_CHECK(close(saved_stderr) == 0);
	rewind(capture);
	size_t n = fread(text, 1, size - 1, capture);
	TEST_CHECK(!ferror(capture) && feof(capture));
	TEST_CHECK(fclose(capture) == 0);
	text[n] = '\0';
	unsigned count = 0;
	for (size_t i = 0; i < n; i++) {
		if (text[i] == '\n') {
			count++;
		}
	}
	TEST_CHECK(count == lines);
	TEST_CHECK(n == 0 || text[n - 1] == '\n');
}

static void refused(const char *compatible, unsigned index)
{
	void *adc = NULL;
	char text[512];
	capture_messages();
	sint32 result = create(compatible, &adc);
	messages(text, sizeof(text), 1);
	TEST_CHECK(result == -1);
	if (index != REG) {
		TEST_CHECK(strstr(text, node.path) != NULL);
		TEST_CHECK(strstr(text, properties[index].name) != NULL);
	}
}

static void bad_access(void *adc, uint32 offset, uint32 size)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(adc, BASE + offset, size, &value) == -1);
	TEST_CHECK(model->mmio->write(adc, BASE + offset, size, 0) == -1);
}

static void check_access(void *adc, uint32 offset)
{
	wr(adc, offset, 0x12345678);
	TEST_CHECK(read_bytes(adc, offset + 3, 1) == 0x12);
	TEST_CHECK(read_bytes(adc, offset + 1, 2) == 0x3456);
	write_bytes(adc, offset + 1, 2, 0xABCD);
	write_bytes(adc, offset + 3, 1, 0xEF);
	bad_access(adc, offset, 0);
	bad_access(adc, offset, 3);
	bad_access(adc, offset, 8);
	bad_access(adc, offset + 3, 2);
	bad_access(adc, offset + 1, 4);
	bad_access(adc, offset + 2, 4);
	bad_access(adc, offset + 3, 4);
	bad_access(adc, 0x400, 1);
	bad_access(adc, 0x3FF, 2);
	TEST_CHECK(rd(adc, offset) == 0xEFABCD78);
	write_bytes(adc, 0x3FF, 1, 0xA5);
	TEST_CHECK(rd(adc, 0x3FC) == 0xA5000000);
}

static void check_reset(void *adc, const uint32 *defaults, uint32 count)
{
	for (uint32 offset = 0; offset < 0x400; offset += 4) {
		uint32 expected = offset < count * ADC2 ? defaults[offset % ADC2 / 4] : 0;
		TEST_CHECK(rd(adc, offset) == expected);
	}
}

/* [ADV-ADC-001.T1] RM0433 25.6-25.8 */
static void h7_registers(void)
{
	void *created = NULL;
	TEST_CHECK(create(h7, &created) == 0);
	TEST_CHECK(rd(created, CR) == 0x20000000);
	model->destroy(created);
	static const uint32 defaults[ADC2 / 4] = {
		[CR / 4] = 0x20000000, [CFGR / 4] = 0x80000000,
		[0x24 / 4] = 0x03FFFFFF, [0xB4 / 4] = 0x03FFFFFF, [0xBC / 4] = 0x03FFFFFF
	};
	void *adc = open_adc(h7);
	check_reset(adc, defaults, 2);
	check_access(adc, 0x14);
	TEST_CHECK(rd(adc, ADC2 + 0x14) == 0);
	wr(adc, 0x308, 0x12345678);
	TEST_CHECK(rd(adc, 0x308) == 0x12345678);
	wr(adc, ADC2 + 0xB4, 0);
	wr(adc, ADC2 + 0xB8, 0x12);
	wr(adc, 0xB0, 0x34);
	TEST_CHECK(rd(adc, ADC2 + 0xB4) == 0);
	TEST_CHECK(rd(adc, ADC2 + 0xB8) == 0x12);
	TEST_CHECK(rd(adc, 0xB0) == 0x34);
	wr(adc, CR, 0x10000005);
	TEST_CHECK(model->reset(adc) == 0);
	check_reset(adc, defaults, 2);
	model->destroy(adc);

	pair(REG, BASE, 0x200);
	refused(h7, REG);
	pair(REG, BASE, 0x400);
	append(REG, BASE + 0x400);
	append(REG, 0x400);
	refused(h7, REG);
}

/* [ADV-ADC-001.T2] RM0410 15.13 */
static void f7_registers(void)
{
	static const uint32 defaults[ADC2 / 4] = { [0x24 / 4] = 0xFFF };
	void *adc = open_adc(f7);
	check_reset(adc, defaults, 3);
	check_access(adc, ADC3 + 0x0C);
	TEST_CHECK(rd(adc, 0x0C) == 0);
	wr(adc, 0x304, 0x12345678);
	TEST_CHECK(rd(adc, 0x304) == 0x12345678);
	wr(adc, ADC2 + 0x24, 0);
	wr(adc, 0x28, 0x12);
	TEST_CHECK(rd(adc, ADC2 + 0x24) == 0);
	TEST_CHECK(rd(adc, 0x28) == 0x12);
	wr(adc, CR2, SWSTART | 1);
	TEST_CHECK(model->reset(adc) == 0);
	check_reset(adc, defaults, 3);
	model->destroy(adc);

	pair(REG, BASE, 0x800);
	refused(f7, REG);
	pair(REG, BASE, 0x400);
	append(REG, BASE + 0x400);
	append(REG, 0x100);
	refused(f7, REG);
}

/* [ADV-ADC-001.T3] */
static void h7_control(void)
{
	void *adc = open_adc(h7);
	wr(adc, CR, 0x30000001);
	TEST_CHECK(rd(adc, CR) == 0x20000000);
	wr(adc, CR, 1);
	TEST_CHECK(rd(adc, CR) == 0);
	wr(adc, CR, 0x10000006);
	TEST_CHECK(rd(adc, CR) == 0x10000000);
	TEST_CHECK(rd(adc, ISR) == 0);
	/* ADCAL clears, ADCALDIF, ADVREGEN, bits 27:22, ADCALLIN and BOOST stay. */
	wr(adc, CR, 0xDFC10300);
	TEST_CHECK(rd(adc, CR) == 0x5FC10300);
	write_bytes(adc, CR, 1, 1);
	TEST_CHECK(rd(adc, ISR) == ADRDY);
	write_bytes(adc, CR, 1, 0x38);
	TEST_CHECK(rd(adc, CR) == 0x5FC10301);
	TEST_CHECK(rd(adc, ISR) == ADRDY);
	write_bytes(adc, CR, 1, 6);
	TEST_CHECK(rd(adc, CR) == 0x5FC10300);
	TEST_CHECK(rd(adc, ISR) == ADRDY);
	wr(adc, ISR, ADRDY);
	/* ADDIS does nothing while ADEN is 0, so ADEN in the same write acts. */
	wr(adc, CR, 0x10000003);
	TEST_CHECK(rd(adc, CR) == 0x10000001);
	TEST_CHECK(rd(adc, ISR) == ADRDY);
	wr(adc, CR, 0x10000002);
	TEST_CHECK(rd(adc, CR) == 0x10000000);
	wr(adc, CR, 0x10000005);
	TEST_CHECK(rd(adc, CR) == 0x10000001);
	TEST_CHECK(rd(adc, ISR) == 0x0F);
	model->destroy(adc);
}

/* [ADV-ADC-001.T4] */
static void f7_control(void)
{
	void *adc = open_adc(f7);
	wr(adc, CR2, SWSTART);
	TEST_CHECK(rd(adc, CR2) == 0);
	TEST_CHECK(rd(adc, SR) == 0);
	wr(adc, CR2, 0x00400001);
	TEST_CHECK(rd(adc, CR2) == 1);
	TEST_CHECK(rd(adc, SR) == 0);
	write_bytes(adc, CR2 + 3, 1, 0x70);
	TEST_CHECK(rd(adc, CR2) == 0x30000001);
	TEST_CHECK(rd(adc, SR) == 0x12);
	wr(adc, SR, 0);
	wr(adc, CR2, 0);
	TEST_CHECK(rd(adc, CR2) == 0);
	wr(adc, CR2, SWSTART | 1);
	TEST_CHECK(rd(adc, CR2) == 1);
	TEST_CHECK(rd(adc, SR) == 0x12);
	model->destroy(adc);
}

static void h7_start(void *adc, uint32 base, uint32 channel)
{
	wr(adc, base + H7_SQR1, channel << 6);
	wr(adc, base + CR, rd(adc, base + CR) | ADSTART);
}

static void f7_start(void *adc, uint32 base, uint32 channel)
{
	wr(adc, base + SQR3, channel);
	wr(adc, base + CR2, rd(adc, base + CR2) | SWSTART);
}

static void two_pins(void)
{
	pin(1, 825000);
	pin(2, 1650000);
}

/* [ADV-ADC-002.T1] */
static void h7_flags(void)
{
	two_pins();
	void *adc = open_adc(h7);
	wr(adc, ISR, 0x7FF);
	TEST_CHECK(rd(adc, ISR) == 0);
	wr(adc, CR, 0x10000001);
	TEST_CHECK(rd(adc, ISR) == ADRDY);
	wr(adc, ISR, ADRDY);
	wr(adc, CR, 0x10000001);
	TEST_CHECK(rd(adc, ISR) == 0);
	wr(adc, PCSEL, 6);
	h7_start(adc, 0, 1);
	TEST_CHECK(rd(adc, ISR) == 0x0E);
	write_bytes(adc, ISR + 1, 1, 0xFF);
	wr(adc, H7_DR, 0x1234);
	TEST_CHECK(rd(adc, ISR) == 0x0E);
	h7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, ISR) == 0x1E);
	/* A quarter of 65536 survives the overrun. */
	TEST_CHECK(read_bytes(adc, H7_DR + 1, 1) == 0x40);
	TEST_CHECK(rd(adc, ISR) == 0x1A);
	write_bytes(adc, ISR, 1, 0x10);
	TEST_CHECK(rd(adc, ISR) == 0x0A);
	wr(adc, ISR, 0x0A);
	TEST_CHECK(rd(adc, ISR) == 0);

	/* A read ends the overrun: the next result is kept while OVR stays set. */
	h7_start(adc, 0, 1);
	h7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, H7_DR) == 16384);
	h7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, ISR) == 0x1E);
	TEST_CHECK(rd(adc, H7_DR) == 32768);
	/* EOC is cleared by writing it too, so the second start overruns nothing. */
	h7_start(adc, 0, 2);
	wr(adc, ISR, 0x14);
	TEST_CHECK(rd(adc, ISR) == 0x0A);
	h7_start(adc, 0, 1);
	TEST_CHECK(rd(adc, ISR) == 0x0E);
	wr(adc, H7_DR, 0x1234);
	TEST_CHECK(rd(adc, H7_DR) == 16384);
	wr(adc, ISR, 0x0A);

	wr(adc, CFGR, 0x1000);
	h7_start(adc, 0, 1);
	h7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, ISR) == 0x1E);
	TEST_CHECK(read_bytes(adc, H7_DR, 2) == 32768);
	TEST_CHECK(rd(adc, ISR) == 0x1A);
	h7_start(adc, 0, 1);
	TEST_CHECK(rd(adc, H7_DR) == 16384);
	TEST_CHECK(rd(adc, ISR) == 0x1A);
	model->destroy(adc);
}

static void f7_overrun(void *adc, uint32 mode)
{
	wr(adc, SR, 0);
	wr(adc, CR2, mode | 1);
	f7_start(adc, 0, 1);
	f7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, SR) == 0x32);
	TEST_CHECK(rd(adc, F7_DR) == 1024);
	TEST_CHECK(rd(adc, SR) == 0x30);
	/* Starts are ignored until OVR is cleared or both modes are off. */
	wr(adc, SR, 0x20);
	f7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, SR) == 0x20);
	TEST_CHECK(rd(adc, F7_DR) == 1024);
	wr(adc, CR2, 1);
	f7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, SR) == 0x32);
	TEST_CHECK(rd(adc, F7_DR) == 2048);
	wr(adc, CR2, mode | 1);
	wr(adc, SR, 0x1F);
	TEST_CHECK(rd(adc, SR) == 0x10);
	f7_start(adc, 0, 1);
	TEST_CHECK(rd(adc, F7_DR) == 1024);
	f7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, F7_DR) == 2048);
}

/* [ADV-ADC-002.T2] */
static void f7_flags(void)
{
	two_pins();
	void *adc = open_adc(f7);
	wr(adc, SR, 0x3F);
	TEST_CHECK(rd(adc, SR) == 0);
	wr(adc, CR2, 1);
	f7_start(adc, 0, 1);
	TEST_CHECK(rd(adc, SR) == 0x12);
	write_bytes(adc, SR + 1, 1, 0);
	wr(adc, F7_DR, 0x234);
	TEST_CHECK(rd(adc, SR) == 0x12);
	TEST_CHECK(read_bytes(adc, F7_DR + 1, 1) == 4);
	TEST_CHECK(rd(adc, SR) == 0x10);
	f7_start(adc, 0, 1);
	TEST_CHECK(read_bytes(adc, F7_DR, 2) == 1024);
	TEST_CHECK(rd(adc, SR) == 0x10);
	f7_start(adc, 0, 1);
	f7_start(adc, 0, 2);
	TEST_CHECK(rd(adc, SR) == 0x12);
	write_bytes(adc, SR, 1, 0xEF);
	TEST_CHECK(rd(adc, SR) == 2);
	/* Half of 4096 replaces the unread quarter-scale result. */
	TEST_CHECK(rd(adc, F7_DR) == 2048);
	TEST_CHECK(rd(adc, SR) == 0);
	f7_overrun(adc, 0x400);
	f7_overrun(adc, 0x100);
	model->destroy(adc);
}

/* [ADV-ADC-002.T3] */
static void common_status(void)
{
	void *adc = open_adc(h7);
	wr(adc, CR, 0x10000005);
	wr(adc, ADC2 + CR, 0x10000001);
	wr(adc, CSR, 0);
	TEST_CHECK(rd(adc, CSR) == 0x0001000F);
	h7_start(adc, ADC2, 0);
	wr(adc, ISR, 0x0B);
	TEST_CHECK(rd(adc, CSR) == 0x000F0004);
	TEST_CHECK(rd(adc, ADC2 + H7_DR) == 0);
	TEST_CHECK(rd(adc, CSR) == 0x000B0004);
	wr(adc, 0x30C, 1);
	wr(adc, 0x310, 1);
	TEST_CHECK(rd(adc, 0x30C) == 0);
	TEST_CHECK(rd(adc, 0x310) == 0);
	model->destroy(adc);

	adc = open_adc(f7);
	wr(adc, CR2, SWSTART | 1);
	wr(adc, ADC2 + CR2, SWSTART | 1);
	wr(adc, ADC3 + CR2, SWSTART | 1);
	wr(adc, ADC2 + SR, 0x10);
	wr(adc, ADC3 + SR, 2);
	wr(adc, CSR, 0);
	TEST_CHECK(rd(adc, CSR) == 0x021012);
	TEST_CHECK(rd(adc, F7_DR) == 0);
	TEST_CHECK(rd(adc, CSR) == 0x021010);
	/* EOCS: ADC3 still has EOC, so its overrun flag comes, bit 5 of its byte. */
	wr(adc, ADC3 + CR2, SWSTART | 0x401);
	TEST_CHECK(rd(adc, CSR) == 0x321010);
	wr(adc, 0x308, 1);
	TEST_CHECK(rd(adc, 0x308) == 0);
	model->destroy(adc);
}

static void check_modes(void *adc, const char *compatible)
{
	char text[1024];
	capture_messages();
	if (compatible == h7) {
		wr(adc, PCSEL, 6);
		wr(adc, H7_SQR1, 0x2041); /* SQ1 = 1, SQ2 = 2, L = 1 */
		wr(adc, CFGR, 0x2401);
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, CR) == 0x10000005);
		TEST_CHECK(rd(adc, ISR) == ADRDY);
		write_bytes(adc, CR + 1, 1, 3);
		TEST_CHECK(rd(adc, CR) == 0x10000305);
		TEST_CHECK(rd(adc, ISR) == ADRDY);
		write_bytes(adc, CR, 1, 0x10);
		TEST_CHECK(rd(adc, CR) == 0x10000301);
	} else {
		wr(adc, F7_SQR1, 0x100000);
		wr(adc, SQR3, 0x41);
		wr(adc, CR2, 0x102);
		wr(adc, CR2, SWSTART | 0x102);
		TEST_CHECK(rd(adc, SR) == 0);
	}
	messages(text, sizeof(text), 0);

	capture_messages();
	if (compatible == h7) {
		wr(adc, CFGR, 0x2001);
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, CR) == 0x10000005);
		TEST_CHECK(rd(adc, H7_DR) == 16384);
		write_bytes(adc, CR + 1, 1, 0);
		TEST_CHECK(rd(adc, ISR) == 0x0B);
		/* Already started: ADSTART again converts nothing. */
		wr(adc, CR, 0x10000004);
		TEST_CHECK(rd(adc, ISR) == 0x0B);
		wr(adc, CR, 0x10000010);
		TEST_CHECK(rd(adc, CR) == 0x10000001);
	} else {
		wr(adc, CR2, SWSTART | 0x103);
		TEST_CHECK(rd(adc, CR2) == 0x103);
		TEST_CHECK(rd(adc, F7_DR) == 1024);
	}
	messages(text, sizeof(text), 3);
	/* One message per reason, each naming its mode. */
	char *first = strtok(text, "\n");
	char *second = strtok(NULL, "\n");
	char *third = strtok(NULL, "\n");
	TEST_CHECK(first && second && third);
	TEST_CHECK(strcmp(first, second) != 0);
	TEST_CHECK(strcmp(first, third) != 0);
	TEST_CHECK(strcmp(second, third) != 0);
	TEST_CHECK(strstr(first, "sequence") && strstr(second, "continuous") && strstr(third, "DMA"));

	capture_messages();
	if (compatible == h7) {
		wr(adc, CFGR, 0x2002);
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, H7_DR) == 16384);
		wr(adc, CR, 0x10000006);
		TEST_CHECK(rd(adc, CR) == 0x10000000);
	} else {
		wr(adc, CR2, SWSTART | 0x103);
		TEST_CHECK(rd(adc, F7_DR) == 1024);
	}
	messages(text, sizeof(text), 0);
}

static void separate_modes(void *adc, const char *compatible)
{
	char text[512];
	capture_messages();
	if (compatible == h7) {
		wr(adc, PCSEL, 2);
		wr(adc, H7_SQR1, 0x2042); /* L = 2 */
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, H7_DR) == 16384);
	} else {
		wr(adc, F7_SQR1, 0x200000);
		wr(adc, SQR3, 0x41);
		wr(adc, CR2, SWSTART | 1);
		TEST_CHECK(rd(adc, F7_DR) == 1024);
	}
	messages(text, sizeof(text), 1);
	TEST_CHECK(strstr(text, "sequence"));

	capture_messages();
	if (compatible == h7) {
		wr(adc, CFGR, 2);
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, H7_DR) == 16384);
	} else {
		wr(adc, CR2, SWSTART | 0x101);
		TEST_CHECK(rd(adc, F7_DR) == 1024);
	}
	messages(text, sizeof(text), 1);
	TEST_CHECK(strstr(text, "DMA"));

	capture_messages();
	if (compatible == h7) {
		wr(adc, CFGR, 0x2003);
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, H7_DR) == 16384);
	} else {
		wr(adc, CR2, SWSTART | 0x103);
		TEST_CHECK(rd(adc, F7_DR) == 1024);
	}
	messages(text, sizeof(text), 1);
	TEST_CHECK(strstr(text, "continuous"));
}

/* Each trigger edge arms the start. Continuous mode alone keeps it set. */
static void h7_triggers(void)
{
	char text[512];
	for (uint32 edge = 1; edge <= 3; edge++) {
		void *adc = open_adc(h7);
		wr(adc, CFGR, edge << 10);
		wr(adc, CR, 0x10000005);
		TEST_CHECK(rd(adc, CR) == 0x10000005);
		TEST_CHECK(rd(adc, ISR) == ADRDY);
		write_bytes(adc, CR, 1, 0);
		TEST_CHECK(rd(adc, CR) == 0x10000005);
		model->destroy(adc);
	}
	void *adc = open_adc(h7);
	capture_messages();
	wr(adc, CFGR, 0x2000);
	wr(adc, CR, 0x10000005);
	TEST_CHECK(rd(adc, CR) == 0x10000005);
	TEST_CHECK(rd(adc, ISR) == 0x0F);
	messages(text, sizeof(text), 1);
	TEST_CHECK(strstr(text, "continuous"));
	model->destroy(adc);
}

/* [ADV-ADC-002.T4] */
static void modes(void)
{
	two_pins();
	const char *families[] = { h7, f7 };
	for (unsigned i = 0; i < 2; i++) {
		void *first = open_adc(families[i]);
		void *second = open_adc(families[i]);
		check_modes(first, families[i]);
		separate_modes(second, families[i]);
		model->destroy(first);
		model->destroy(second);
	}
	h7_triggers();
}

static uint32 h7_sample(void *adc, uint32 base, uint32 channel)
{
	h7_start(adc, base, channel);
	TEST_CHECK(rd(adc, base + ISR) & 4);
	return rd(adc, base + H7_DR);
}

static uint32 f7_sample(void *adc, uint32 base, uint32 channel)
{
	f7_start(adc, base, channel);
	TEST_CHECK(rd(adc, base + SR) & 2);
	return rd(adc, base + F7_DR);
}

/* [ADV-ADC-003.T1] */
static void h7_resolution(void)
{
	/* Three quarters of 65536, 16384, 4096, 1024 and 256, in RES order. */
	static const uint32 codes[] = { 49152, 12288, 3072, 768, 192, 12288, 3072, 192 };
	pin(19, 2475000);
	void *adc = open_adc(h7);
	wr(adc, CR, 0x10000001);
	TEST_CHECK(h7_sample(adc, 0, 19) == 0);
	wr(adc, PCSEL, 0x80000);
	for (uint32 res = 0; res < 8; res++) {
		wr(adc, CFGR, res << 2);
		TEST_CHECK(h7_sample(adc, 0, 19) == codes[res]);
	}
	wr(adc, CFGR, 0);
	wr(adc, CFGR2, 0x30000000);
	TEST_CHECK(h7_sample(adc, 0, 19) == 393216); /* 49152 x 8 */
	wr(adc, CFGR2, 0xF0000000);
	TEST_CHECK(h7_sample(adc, 0, 19) == 0x60000000); /* 0xC000 x 32768 */
	wr(adc, CFGR2, 0);
	wr(adc, PCSEL, 0x7FFFF); /* Every channel but 19 */
	TEST_CHECK(h7_sample(adc, 0, 19) == 0);
	wr(adc, PCSEL, 0);
	TEST_CHECK(h7_sample(adc, 0, 19) == 0);
	model->destroy(adc);
}

/* [ADV-ADC-003.T2] */
static void f7_resolution(void)
{
	/* Three quarters of 4096, 1024, 256 and 64, then x 16, 64, 256 and 4. */
	static const uint32 right[] = { 3072, 768, 192, 48 };
	static const uint32 left[] = { 49152, 49152, 49152, 192 };
	pin(18, 2475000);
	void *adc = open_adc(f7);
	for (uint32 res = 0; res < 4; res++) {
		wr(adc, CR1, res << 24);
		wr(adc, CR2, 1);
		TEST_CHECK(f7_sample(adc, 0, 18) == right[res]);
		wr(adc, CR2, 0x801);
		TEST_CHECK(f7_sample(adc, 0, 18) == left[res]);
	}
	model->destroy(adc);
}

/* [ADV-ADC-003.T3] */
static void limits(void)
{
	pin(0, 0);
	pin(1, 1649999);
	pin(2, 1650000);
	pin(3, 1650001);
	pin(4, 3300000);
	void *adc = open_adc(h7);
	wr(adc, CR, 0x10000001);
	wr(adc, PCSEL, 0x3F);
	/* Half of 3.3 V is the edge at 32768. One uV is under one count. */
	TEST_CHECK(h7_sample(adc, 0, 0) == 0);
	TEST_CHECK(h7_sample(adc, 0, 1) == 32767);
	TEST_CHECK(h7_sample(adc, 0, 2) == 32768);
	TEST_CHECK(h7_sample(adc, 0, 3) == 32768);
	TEST_CHECK(h7_sample(adc, 0, 4) == 65535);
	TEST_CHECK(h7_sample(adc, 0, 5) == 0);
	wr(adc, ADC2 + CR, 0x10000001);
	wr(adc, ADC2 + PCSEL, 4);
	TEST_CHECK(h7_sample(adc, ADC2, 2) == 0);
	model->destroy(adc);

	cell(REFERENCE, 2000000);
	pair(PINS, 0, 1000000);
	pin(1, 2000000);
	pin(2, 2000001);
	pin(3, UINT32_MAX);
	adc = open_adc(f7);
	wr(adc, CR2, 1);
	TEST_CHECK(f7_sample(adc, 0, 0) == 2048); /* Half of 4096 */
	TEST_CHECK(f7_sample(adc, 0, 1) == 4095);
	TEST_CHECK(f7_sample(adc, 0, 2) == 4095);
	TEST_CHECK(f7_sample(adc, 0, 3) == 4095);
	TEST_CHECK(f7_sample(adc, 0, 4) == 0);
	wr(adc, ADC2 + CR2, 1);
	wr(adc, ADC3 + CR2, 1);
	TEST_CHECK(f7_sample(adc, ADC2, 0) == 0);
	TEST_CHECK(f7_sample(adc, ADC3, 0) == 0);
	model->destroy(adc);
}

static void battery(void)
{
	cell(REFERENCE, 4000000);
	cell(BUS, 16000000);
	cell(LOAD, 500000);
	pair(VOLTAGE, 1, 125000);
	pair(CURRENT, 2, 500000);
}

/* 4 V is 4096 codes. The scales are 0.125 V per volt and 0.5 V per ampere. */
static void f7_motors(void)
{
	battery();
	cell(SOURCE, 1);
	motor_count = 1;
	motors[0] = (AthrillDeviceMotorStatus){ .voltage_v = 12.0F, .current_a = 1.5F, .has_current = TRUE };
	void *adc = open_adc(f7);
	wr(adc, CR2, 1);
	TEST_CHECK(f7_sample(adc, 0, 1) == 1536); /* 1.5 V */
	TEST_CHECK(f7_sample(adc, 0, 2) == 1024); /* 0.5 + 1.5 A give 1 V */
	motors[0].voltage_v = 8.0F;
	motors[0].current_a = 2.5F;
	TEST_CHECK(f7_sample(adc, 0, 1) == 1024);
	TEST_CHECK(f7_sample(adc, 0, 2) == 1536);
	model->destroy(adc);
}

/* One motor's bad value leaves the other readings in use. */
static void mixed_motors(void)
{
	battery();
	cell(SOURCE, 1);
	motor_count = 2;
	motors[0] = (AthrillDeviceMotorStatus){ .voltage_v = NAN, .current_a = 1.5F, .has_current = TRUE };
	motors[1] = (AthrillDeviceMotorStatus){ .voltage_v = 12.0F, .current_a = NAN, .has_current = TRUE };
	void *adc = open_adc(h7);
	wr(adc, CR, 0x10000001);
	wr(adc, PCSEL, 6);
	TEST_CHECK(h7_sample(adc, 0, 1) == 24576);
	TEST_CHECK(h7_sample(adc, 0, 2) == 16384);
	model->destroy(adc);
}

/* [ADV-ADC-004.T1] */
static void motor_inputs(void)
{
	battery();
	cell(SOURCE, 1);
	pin(3, 1000000);
	motor_count = 3;
	motors[0].voltage_v = -1.0F;
	motors[0].current_a = 0.25F;
	motors[0].has_current = TRUE;
	motors[1].voltage_v = 12.0F;
	motors[1].current_a = 100.0F;
	motors[2].voltage_v = 20.0F;
	motors[2].current_a = 1.25F;
	motors[2].has_current = TRUE;
	void *adc = open_adc(h7);
	wr(adc, CR, 0x10000001);
	wr(adc, PCSEL, 0x1E);
	TEST_CHECK(h7_sample(adc, 0, 3) == 16384);
	TEST_CHECK(h7_sample(adc, 0, 4) == 0);
	wr(adc, ADC2 + CR, 0x10000001);
	wr(adc, ADC2 + PCSEL, 2);
	TEST_CHECK(h7_sample(adc, ADC2, 1) == 0);
	TEST_CHECK(calls == 0);

	/* The first positive voltage, 12 V, gives 1.5 V at the pin. */
	h7_start(adc, 0, 1);
	TEST_CHECK(calls == 4);
	motors[1].voltage_v = 8.0F;
	TEST_CHECK(rd(adc, H7_DR) == 24576);
	TEST_CHECK(calls == 4);
	TEST_CHECK(h7_sample(adc, 0, 1) == 16384); /* 8 V gives 1 V */
	TEST_CHECK(calls == 8);
	/* 0.5 + 0.25 + 1.25 A gives 1 V. The unmarked 100 A is ignored. */
	TEST_CHECK(h7_sample(adc, 0, 2) == 16384);
	TEST_CHECK(calls == 12);
	motors[0].current_a = -2.0F;
	TEST_CHECK(h7_sample(adc, 0, 2) == 0);
	TEST_CHECK(calls == 16);
	motors[0].voltage_v = INFINITY;
	motors[1].voltage_v = NAN;
	motors[2].voltage_v = 0.0F;
	motors[0].current_a = NAN;
	motors[2].current_a = -INFINITY;
	TEST_CHECK(h7_sample(adc, 0, 1) == 32768); /* Fixed 16 V gives 2 V */
	TEST_CHECK(h7_sample(adc, 0, 2) == 4096); /* Fixed 0.5 A gives 0.25 V */
	TEST_CHECK(calls == 24);
	motor_count = 16;
	for (unsigned i = 0; i < 16; i++) {
		motors[i].has_current = TRUE;
		motors[i].current_a = 0.125F;
	}
	TEST_CHECK(h7_sample(adc, 0, 2) == 20480); /* 2.5 A gives 1.25 V */
	TEST_CHECK(calls == 40);
	motors[0].current_a = 1.0e30F;
	TEST_CHECK(h7_sample(adc, 0, 2) == 65535);
	TEST_CHECK(calls == 56);
	model->destroy(adc);

	/* 0.6 uA rounds to 1 uA, giving 1000 uV at the pin. */
	cell(LOAD, 0);
	pair(CURRENT, 2, 1000000000);
	motor_count = 1;
	motors[0].current_a = 0.0000006F;
	adc = open_adc(h7);
	wr(adc, CR, 0x10000001);
	wr(adc, PCSEL, 4);
	TEST_CHECK(h7_sample(adc, 0, 2) == 16); /* 65536 / 4000 */
	TEST_CHECK(calls == 58);
	/* 18446.744140625 A times the scale just passes 2^64 and still saturates. */
	motors[0].current_a = 18446.744140625F;
	TEST_CHECK(h7_sample(adc, 0, 2) == 65535);
	model->destroy(adc);
	f7_motors();
	mixed_motors();
}

static void check_fixed(void)
{
	void *adc = open_adc(f7);
	wr(adc, CR2, 1);
	TEST_CHECK(f7_sample(adc, 0, 1) == 2048); /* 2 V of 4 V */
	TEST_CHECK(f7_sample(adc, 0, 2) == 256); /* 0.25 V of 4 V */
	TEST_CHECK(f7_sample(adc, 0, 2) == 256);
	TEST_CHECK(calls == 0);
	model->destroy(adc);
}

/* [ADV-ADC-004.T2] */
static void fixed_fallback(void)
{
	char text[512];
	battery();
	capture_messages();
	check_fixed();
	messages(text, sizeof(text), 0);
	cell(SOURCE, 1);
	capture_messages();
	check_fixed();
	messages(text, sizeof(text), 1);
	TEST_CHECK(strstr(text, node.path) != NULL);
	TEST_CHECK(strstr(text, "value-source has no motor status, using fixed values") != NULL);

	missing_source = TRUE;
	void *adc = NULL;
	TEST_CHECK(create(f7, &adc) == 0);
	TEST_CHECK(model->connect(adc, &connect_args) == -1);
	model->destroy(adc);
}

static void wrong_sizes(void)
{
	for (unsigned i = PINS; i <= SOURCE; i++) {
		/* A complete entry and a trailing byte, then one extra cell. */
		uint32 size = properties[i].size;
		properties[i].size = 0;
		refused(h7, i);
		properties[i].size = size;
		properties[i].size++;
		refused(h7, i);
		properties[i].size = size;
		append(i, 0);
		refused(h7, i);
		properties[i].size = size;
		if (size == 8) {
			properties[i].size = 4;
			refused(h7, i);
			properties[i].size = size;
		}
	}
}

static void bad_channels(void)
{
	for (unsigned i = PINS; i <= CURRENT; i++) {
		pair(i, 19, 1);
		refused(f7, i);
		pair(i, 20, 1);
		refused(h7, i);
		pair(i, UINT32_MAX, 1);
		refused(h7, i);
		pair(i, i, 1);
	}
	pin(1, 0);
	refused(h7, PINS);
	pair(PINS, 1, 0);
	pair(VOLTAGE, 1, 1);
	refused(h7, VOLTAGE);
	pair(VOLTAGE, 2, 1);
	pair(CURRENT, 1, 1);
	refused(h7, CURRENT);
	pair(CURRENT, 2, 1);
	refused(h7, CURRENT);
	/* A battery has one channel for each quantity. */
	for (unsigned i = VOLTAGE; i <= CURRENT; i++) {
		pair(i, 4, 1);
		append(i, 5);
		append(i, 1);
		refused(h7, i);
		pair(i, i, 1);
	}
	pair(CURRENT, 3, 1);
}

static void bad_ranges(void)
{
	properties[BUS].present = FALSE;
	refused(h7, BUS);
	cell(BUS, 85000001);
	refused(h7, BUS);
	cell(BUS, 0);
	cell(REFERENCE, 999999);
	refused(h7, REFERENCE);
	cell(REFERENCE, 5000001);
	refused(h7, REFERENCE);
	cell(REFERENCE, 1000000);
	pair(VOLTAGE, 2, 0);
	refused(h7, VOLTAGE);
	pair(VOLTAGE, 2, 1000001);
	refused(h7, VOLTAGE);
	pair(VOLTAGE, 2, 1);
	pair(CURRENT, 3, 0);
	refused(h7, CURRENT);
	pair(CURRENT, 3, 1000000001);
	refused(h7, CURRENT);
}

/* [ADV-ADC-004.T3] */
static void properties_test(void)
{
	battery();
	pin(3, 0);
	cell(SOURCE, 1);
	wrong_sizes();
	properties[SOURCE].present = FALSE;
	bad_channels();
	bad_ranges();

	pair(PINS, 0, 0);
	pair(VOLTAGE, 19, 1);
	pair(CURRENT, 18, 1);
	cell(LOAD, (uint32)INT32_MIN);
	void *adc = open_adc(h7);
	wr(adc, CR, 0x10000001);
	wr(adc, PCSEL, 0xC0001);
	TEST_CHECK(h7_sample(adc, 0, 0) == 0);
	TEST_CHECK(h7_sample(adc, 0, 19) == 0);
	TEST_CHECK(h7_sample(adc, 0, 18) == 0);
	model->destroy(adc);

	cell(REFERENCE, 5000000);
	cell(BUS, 85000000);
	cell(LOAD, INT32_MAX);
	pair(PINS, 18, UINT32_MAX);
	pair(VOLTAGE, 0, 1000000);
	pair(CURRENT, 1, 1000000000);
	adc = open_adc(f7);
	wr(adc, CR2, 1);
	TEST_CHECK(f7_sample(adc, 0, 18) == 4095);
	TEST_CHECK(f7_sample(adc, 0, 0) == 4095);
	TEST_CHECK(f7_sample(adc, 0, 1) == 4095);
	model->destroy(adc);

	/* 16.499999 V at 100000 uV/V gives 1649999.9 uV, just below half scale. */
	properties[REFERENCE].present = FALSE;
	properties[LOAD].present = FALSE;
	cell(BUS, 16499999);
	pair(VOLTAGE, 0, 100000);
	adc = open_adc(f7);
	wr(adc, CR2, 1);
	TEST_CHECK(f7_sample(adc, 0, 0) == 2047);
	TEST_CHECK(f7_sample(adc, 0, 1) == 0);
	model->destroy(adc);

	/* A current channel alone needs no bus voltage. */
	properties[BUS].present = FALSE;
	properties[VOLTAGE].present = FALSE;
	properties[PINS].present = FALSE;
	cell(REFERENCE, 4000000);
	cell(LOAD, 500000);
	pair(CURRENT, 2, 500000);
	adc = open_adc(f7);
	wr(adc, CR2, 1);
	TEST_CHECK(f7_sample(adc, 0, 2) == 256);
	model->destroy(adc);

	/* Six pins, 0.25 V apart, are 256 codes apart. */
	properties[CURRENT].present = FALSE;
	properties[PINS].size = 0;
	for (uint32 i = 0; i < 6; i++) {
		append(PINS, i);
		append(PINS, (i + 1) * 250000);
	}
	adc = open_adc(f7);
	wr(adc, CR2, 1);
	for (uint32 i = 0; i < 6; i++) {
		TEST_CHECK(f7_sample(adc, 0, i) == (i + 1) * 256);
	}
	model->destroy(adc);

	/* A node that offers cells only: two reference cells are refused. */
	AthrillDeviceNodeOps cells_only = node_ops;
	cells_only.get_property = NULL;
	node.ops = &cells_only;
	model->destroy(open_adc(f7));
	append(REFERENCE, 1);
	refused(f7, REFERENCE);
	node.ops = &node_ops;
}

static void px4_inputs(uint32 supply, uint32 voltage, uint32 current)
{
	/* 5 V divided by two. The battery scales are rounded to whole uV. */
	pin(supply, 2500000);
	pair(VOLTAGE, voltage, 55249);
	pair(CURRENT, current, 27497);
	cell(BUS, 16000000);
	cell(LOAD, 12000000);
}

static void px4_h7_init(void *adc)
{
	/* Asynchronous 24 MHz, revision V, internal channels enabled. */
	wr(adc, CR, 0x10000200);
	wr(adc, 0x308, 0x01C00000);
	wr(adc, CR, rd(adc, CR) | 0x10000);
	wr(adc, CR, rd(adc, CR) | 0x80000000);
	TEST_CHECK(!(rd(adc, CR) & 0x80000000));
	wr(adc, CR, rd(adc, CR) & ~0x10000U);
	wr(adc, CR, rd(adc, CR) | 0x80000000);
	TEST_CHECK(!(rd(adc, CR) & 0x80000000));
	wr(adc, CR, rd(adc, CR) | 1);
	TEST_CHECK(rd(adc, ISR) & ADRDY);
	wr(adc, 0x14, 0x2DB6DB6D);
	wr(adc, 0x18, 0x2DB6DB6D);
	wr(adc, CFGR, 0);
	wr(adc, CFGR2, 0);
	wr(adc, H7_SQR1, 0);
	wr(adc, 0x34, 0);
	wr(adc, 0x38, 0);
	wr(adc, 0x3C, 0);
	wr(adc, CR, rd(adc, CR) | ADSTART);
	TEST_CHECK(rd(adc, ISR) & 4);
	TEST_CHECK(rd(adc, H7_DR) == 0);
}

static uint32 px4_h7_sample(void *adc, uint32 channel)
{
	if (rd(adc, ISR) & 4) {
		wr(adc, ISR, rd(adc, ISR) & ~4U);
	}
	wr(adc, PCSEL, rd(adc, PCSEL) | (1U << channel));
	return h7_sample(adc, 0, channel);
}

/* [ADV-ADC-005.T1] PX4 v1.17.0 stm32h7/adc/adc.cpp */
static void px4_h7(void)
{
	px4_inputs(18, 8, 4);
	void *adc = open_adc(h7);
	px4_h7_init(adc);
	uint32 supply = px4_h7_sample(adc, 18);
	uint32 voltage = px4_h7_sample(adc, 8);
	uint32 current = px4_h7_sample(adc, 4);
	/* 2.5 V, 883984 uV and 329964 uV over 3.3 V, 65536 counts. */
	TEST_CHECK(supply == 49648);
	TEST_CHECK(voltage == 17555);
	TEST_CHECK(current == 6552);
	TEST_CHECK(fabs(supply * 3.3 / 65536 * 2 - 5.0) < 0.0001);
	TEST_CHECK(fabs(voltage * 3.3 / 65536 * 18.1 - 16.0) < 0.001);
	TEST_CHECK(fabs(current * 3.3 / 65536 * 36.3675 - 12.0) < 0.002);
	TEST_CHECK(px4_h7_sample(adc, 18) == 49648);
	TEST_CHECK(rd(adc, ISR) == 0x0B);
	model->destroy(adc);
}

static void px4_f7_init(void *adc)
{
	wr(adc, 0x0C, 0x036DB6DB);
	wr(adc, 0x10, 0x1B6DB6DB);
	wr(adc, CR1, 0);
	wr(adc, CR2, 0);
	wr(adc, 0x304, 0x00810000); /* TSVREFE and PCLK2 divided by four */
	wr(adc, F7_SQR1, 0);
	wr(adc, 0x30, 0);
	wr(adc, SQR3, 0);
	wr(adc, CR2, rd(adc, CR2) & ~1U);
	wr(adc, CR2, rd(adc, CR2) | 1);
	wr(adc, CR2, rd(adc, CR2) | 1);
	wr(adc, CR2, rd(adc, CR2) | SWSTART);
	TEST_CHECK(rd(adc, SR) & 2);
	TEST_CHECK(rd(adc, F7_DR) == 1097);
}

static uint32 px4_f7_sample(void *adc, uint32 channel)
{
	if (rd(adc, SR) & 2) {
		wr(adc, SR, rd(adc, SR) & ~2U);
	}
	return f7_sample(adc, 0, channel);
}

/* [ADV-ADC-005.T2] PX4 v1.17.0 stm32_common/adc/adc.cpp */
static void px4_f7(void)
{
	px4_inputs(10, 0, 1);
	pin(11, 1650000);
	void *adc = open_adc(f7);
	px4_f7_init(adc);
	uint32 supply = px4_f7_sample(adc, 10);
	uint32 sensor = px4_f7_sample(adc, 11);
	uint32 voltage = px4_f7_sample(adc, 0);
	uint32 current = px4_f7_sample(adc, 1);
	/* 2.5 V, 1.65 V, 883984 uV and 329964 uV over 3.3 V, 4096 counts. */
	TEST_CHECK(supply == 3103);
	TEST_CHECK(sensor == 2048);
	TEST_CHECK(voltage == 1097);
	TEST_CHECK(current == 409);
	TEST_CHECK(fabs(supply * 3.3 / 4096 * 2 - 5.0) < 0.001);
	TEST_CHECK(fabs(sensor * 3.3 / 4096 * 2 - 3.3) < 0.001);
	TEST_CHECK(fabs(voltage * 3.3 / 4096 * 18.1 - 16.0) < 0.004);
	TEST_CHECK(fabs(current * 3.3 / 4096 * 36.3675 - 12.0) < 0.017);
	TEST_CHECK(rd(adc, SR) == 0x10);
	model->destroy(adc);
}

int main(int argc, char **argv)
{
	static const struct {
		const char *name;
		void (*run)(void);
	} cases[] = {
		{ "h7-registers", h7_registers },
		{ "f7-registers", f7_registers },
		{ "h7-control", h7_control },
		{ "f7-control", f7_control },
		{ "h7-flags", h7_flags },
		{ "f7-flags", f7_flags },
		{ "common-status", common_status },
		{ "modes", modes },
		{ "h7-resolution", h7_resolution },
		{ "f7-resolution", f7_resolution },
		{ "limits", limits },
		{ "motors", motor_inputs },
		{ "fixed-fallback", fixed_fallback },
		{ "properties", properties_test },
		{ "px4-h7", px4_h7 },
		{ "px4-f7", px4_f7 },
	};
	TEST_CHECK(argc == 2);
	TEST_CHECK(strcmp(model->model_name, "stm32-adc") == 0);
	TEST_CHECK(model->tick == NULL);
	TEST_CHECK(model->mmio && model->mmio->read && model->mmio->write);
	pair(REG, BASE, 0x400);
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		if (strcmp(argv[1], cases[i].name) == 0) {
			cases[i].run();
			return 0;
		}
	}
	fprintf(stderr, "Unknown STM32 ADC case: %s\n", argv[1]);
	return 1;
}
