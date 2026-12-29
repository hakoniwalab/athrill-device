/* SPDX-License-Identifier: MIT */
/* The steps run as the model behaves today: the differences are in issue #324. */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum {
	BASE = 0x40012000, ADC2 = 0x100, ADC3 = 0x200, CSR = 0x300, WINDOW = 0x400,
	STATUS = 0, CONTROL = 8, CFGR = 0x0c, CFGR2 = 0x10, PCSEL = 0x1c,
	H7_SQR1 = 0x30, H7_DR = 0x40, ENABLE = 0x10000001, START = ENABLE | 4,
	CR1 = 4, F7_SQR1 = 0x2c, SQR3 = 0x34, F7_DR = 0x4c,
	SWSTART = 0x40000001, EOCS = 0x400, DMA = 0x100
};
static const AthrillDeviceModelOps *model = &athrill_device_stm32_adc_model;

typedef struct {
	void *device;
	AthrillDeviceNode node;
	std_bool h7, restoring, checking;
	float32 voltage, current;
	uint32 calls[2];
	unsigned count;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)host(context);
	if (index != 0) {
		return -1;
	}
	*address = BASE;
	*size = WINDOW;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	static const struct {
		const char *name;
		uint32 count, cells[2];
	} properties[] = {
		{"value-source", 1, {1}},
		{"athrill,bus-microvolt", 1, {12000000}},
		{"athrill,adc-reference-microvolt", 1, {4000000}},
		{"athrill,adc-channel-microvolts", 2, {0, 1000000}},
		{"athrill,adc-battery-voltage-channel", 2, {1, 100000}},
		{"athrill,adc-battery-current-channel", 2, {2, 500000}}
	};
	(void)host(context);
	for (size_t i = 0; i < sizeof(properties) / sizeof(properties[0]); i++) {
		if (!strcmp(name, properties[i].name) && index < properties[i].count) {
			*value = properties[i].cells[index];
			return 0;
		}
	}
	return -1;
}

static sint32 motor_status(void *context, uint32 index, AthrillDeviceMotorStatus *status)
{
	Host *h = host(context);
	TEST_CHECK(h->count < 2);
	h->calls[h->count++] = index;
	if (index != 0) {
		return -1;
	}
	status->voltage_v = h->voltage;
	status->current_a = h->current;
	status->has_current = TRUE;
	return 0;
}

static sint32 get_motor(void *context, const char *name,
	const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	static const AthrillDeviceMotorStatusOps motor = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(motor), motor_status
	};
	TEST_CHECK(!strcmp(name, "value-source"));
	*ops = &motor;
	*instance = host(context);
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)host(context);
	TEST_CHECK(name == NULL);
	if (index != 0) {
		return -1;
	}
	line->value = 18;
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	(void)line;
	(void)high;
	TEST_CHECK(FALSE);
	return -1;
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	(void)context;
	(void)name;
	(void)high;
	TEST_CHECK(FALSE);
	return -1;
}

static void wake(void *context)
{
	(void)context;
	TEST_CHECK(FALSE);
}

static void start(Host *h, std_bool h7, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .irq_set = irq
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_motor_status = get_motor,
		.get_interrupt = interrupt, .dma_request = dma, .request_tick = wake
	};
	h->node = (AthrillDeviceNode){.path = "/adc", .ops = &node_ops, .context = h,
		.matched_compatible = h7 ? "athrill,stm32h7-adc" : "athrill,stm32f7-adc"};
	AthrillDeviceCreateArgs create = {&target, h, &h->node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->h7 = h7;
	h->restoring = restore;
	h->voltage = 10;
	h->current = 2;
	TEST_CHECK(model->create(&create, &h->device) == 0);
	TEST_CHECK(model->connect(h->device, &connect) == 0);
	TEST_CHECK(model->reset(h->device) == 0);
	TEST_CHECK(h->count == 0);
}

static uint32 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(h->device, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static void write_at(Host *h, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(h->device, BASE + offset, 4, value) == 0);
}

static void save(Host *h, StateBuffer *image)
{
	AthrillStateIo io = state_io(image, ATHRILL_STATE_SAVE);
	model->state->fields(h->device, &io);
	TEST_CHECK(image->size == WINDOW + 3);
}

static void restore(Host *a, Host *b)
{
	start(b, a->h7, TRUE);
	b->voltage = a->voltage;
	b->current = a->current;
	a->checking = b->checking = TRUE;
	state_check(model->state, a->device, b->device);
	a->checking = b->checking = b->restoring = FALSE;
}

static void compare(Host *a, Host *b, std_bool final)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(!memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])));
	for (uint32 offset = 0; offset < WINDOW; offset += 4) {
		/* DR clears EOC. Compare its saved word until the final read. */
		if (!final && offset < (a->h7 ? ADC3 : CSR) && offset % ADC2 == (a->h7 ? H7_DR : F7_DR)) {
			continue;
		}
		TEST_CHECK(read_at(a, offset) == read_at(b, offset));
	}
	StateBuffer first = {0}, second = {0};
	save(a, &first);
	save(b, &second);
	TEST_CHECK(!memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

typedef struct {
	enum { WRITE, SAMPLE, READ, MOTOR, RESET, WARNINGS } op;
	uint32 offset, value;
} Step;

#define W(r, v) {WRITE, r, v}
#define S(r, v) {SAMPLE, r, v}
#define R(r, v) {READ, r, v}
#define M(v, a) {MOTOR, v, a}
#define WARN(bits) {WARNINGS, 0, bits}

static void step(Host *h, Step s)
{
	h->count = 0;
	switch (s.op) {
	case WRITE:
	case SAMPLE:
		write_at(h, s.offset, s.value);
		break;
	case READ:
		TEST_CHECK(read_at(h, s.offset) == s.value);
		break;
	case MOTOR:
		h->voltage = (float32)s.offset;
		h->current = (float32)s.value;
		break;
	case RESET:
		TEST_CHECK(model->reset(h->device) == 0);
		break;
	case WARNINGS: {
		StateBuffer image = {0};
		save(h, &image);
		for (unsigned i = 0; i < 3; i++) {
			TEST_CHECK(image.data[WINDOW + i] == ((s.value >> i) & 1U));
		}
		free(image.data);
		break;
	}
	}
	TEST_CHECK(h->count == (s.op == SAMPLE ? 2U : 0U));
	if (h->count) {
		TEST_CHECK(h->calls[0] == 0 && h->calls[1] == 1);
	}
}

static void run(std_bool h7, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, h7, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			compare(&a, &b, FALSE);
		}
		compare(&a, &b, TRUE);
		model->destroy(a.device);
		model->destroy(b.device);
	}
}

static const Step f7[] = {
	W(0x3c, 0x1234), R(0x3c, 0x1234),
	W(SQR3, 1), S(CONTROL, SWSTART), R(STATUS, 0x12),
	M(20, 4), W(CR1, 2U << 24), W(CONTROL, 0x801), R(F7_DR, 1024),
	S(CONTROL, SWSTART | 0x800), R(F7_DR, 0x8000),
	W(CR1, 0), W(SQR3, 2), S(CONTROL, SWSTART), M(30, 6), R(F7_DR, 2048),
	S(CONTROL, SWSTART), R(F7_DR, 3072),
	W(SQR3, 1), S(CONTROL, SWSTART | EOCS), M(10, 2), S(CONTROL, SWSTART | EOCS),
	R(STATUS, 0x32), R(F7_DR, 3072), W(STATUS, 0x20), R(STATUS, 0x20),
	W(CONTROL, SWSTART | EOCS), R(STATUS, 0x20), S(CONTROL, SWSTART), R(F7_DR, 1024),
	W(STATUS, 0), S(CONTROL, SWSTART | DMA), WARN(4), M(20, 4),
	S(CONTROL, SWSTART | DMA), R(STATUS, 0x32), R(F7_DR, 1024),
	W(CONTROL, SWSTART | DMA), R(STATUS, 0x30), W(STATUS, 0),
	W(F7_SQR1, 1U << 20), S(CONTROL, SWSTART), WARN(5), S(CONTROL, SWSTART | 2), WARN(7),
	W(ADC2 + SQR3, 1), W(ADC2 + CONTROL, SWSTART), W(ADC3 + CONTROL, SWSTART),
	R(CSR, 0x121212), R(ADC2 + F7_DR, 0), R(CSR, 0x121012),
	R(F7_DR, 2048), R(CSR, 0x121010), {RESET}, WARN(7),
	W(F7_SQR1, 1U << 20), W(CONTROL, SWSTART | DMA | 2), WARN(7)
};

static const Step h7[] = {
	W(0x80, 0x1234), R(0x80, 0x1234),
	W(CONTROL, 0x80000000U), R(CONTROL, 0), W(CONTROL, ENABLE), R(STATUS, 1),
	W(STATUS, 1), W(CONTROL, ENABLE), R(STATUS, 0),
	W(PCSEL, 7), W(H7_SQR1, 1 << 6), S(CONTROL, START), R(STATUS, 14),
	M(20, 4), W(CFGR, 2 << 2), W(CFGR2, 8U << 28), R(H7_DR, 16384),
	S(CONTROL, START), R(H7_DR, 0x80000), W(CFGR, 0), W(CFGR2, 0),
	W(H7_SQR1, 2 << 6), S(CONTROL, START), M(30, 6), R(H7_DR, 32768),
	S(CONTROL, START), R(H7_DR, 49152),
	W(H7_SQR1, 1 << 6), S(CONTROL, START), M(10, 2), S(CONTROL, START),
	R(STATUS, 30), R(H7_DR, 49152), R(STATUS, 26), S(CONTROL, START),
	R(H7_DR, 16384), W(STATUS, 16), W(CFGR, 0x1000), S(CONTROL, START),
	M(20, 4), S(CONTROL, START), R(STATUS, 30), R(H7_DR, 32768),
	W(STATUS, 30), W(CFGR, 0x2000), S(CONTROL, START), WARN(2), R(CONTROL, START),
	M(30, 6), W(CONTROL, START), R(H7_DR, 32768), W(CONTROL, ENABLE | 16),
	W(CFGR, 0x400), W(CONTROL, START), R(CONTROL, START), W(CFGR, 0),
	W(CONTROL, START), R(STATUS, 10), W(CONTROL, ENABLE | 16), R(CONTROL, ENABLE),
	W(H7_SQR1, (1 << 6) | 1), S(CONTROL, START), WARN(3),
	W(CFGR, 1), S(CONTROL, START), WARN(7),
	W(ADC2 + PCSEL, 2), W(ADC2 + H7_SQR1, 1 << 6), W(ADC2 + CONTROL, START),
	R(CSR, 0xf001e), R(H7_DR, 49152), R(CSR, 0xf001a), R(ADC2 + H7_DR, 0),
	R(CSR, 0xb001a), {RESET}, WARN(7), W(H7_SQR1, 1), W(CFGR, 0x2001),
	W(CONTROL, START), WARN(7), R(CONTROL, START)
};

static void all_words(std_bool h7)
{
	Host a = {0}, b = {0};
	start(&a, h7, FALSE);
	for (uint32 offset = 0; offset < WINDOW; offset += 4) {
		write_at(&a, offset, 0x12345678 + offset);
	}
	for (uint32 base = 0; base < (h7 ? ADC3 : CSR); base += ADC2) {
		if (h7) {
			write_at(&a, base + CFGR, 0x1000);
			write_at(&a, base + PCSEL, 1);
			write_at(&a, base + H7_SQR1, 0x1000);
		} else {
			write_at(&a, base + SQR3, 0x1000);
		}
		write_at(&a, base + CONTROL, h7 ? START : SWSTART);
	}
	restore(&a, &b);
	compare(&a, &b, TRUE);
	model->destroy(a.device);
	model->destroy(b.device);
}

static void limits(std_bool h7)
{
	Host h = {0};
	start(&h, h7, TRUE);
	StateBuffer before = {0}, image = {0}, after = {0};
	h.checking = TRUE;
	save(&h, &before);
	save(&h, &image);
	memset(image.data, 0xff, WINDOW);
	for (size_t i = WINDOW; i < image.size; i++) {
		image.data[i] = 2;
		image.expect_refusal = 1;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.device, &io);
		TEST_CHECK(image.refused && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(!memcmp(before.data, after.data, before.size));
		image.data[i] = 1;
	}
	image.expect_refusal = 0;
	AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
	model->state->fields(h.device, &io);
	TEST_CHECK(!image.refused);
	io = state_io(&image, ATHRILL_STATE_LOAD);
	model->state->fields(h.device, &io);
	h.checking = FALSE;
	write_at(&h, CONTROL, h7 ? ENABLE | 16 : SWSTART);
	if (h7) {
		write_at(&h, CFGR, 0x1c);
		write_at(&h, CONTROL, START);
	}
	for (uint32 offset = 0; offset < WINDOW; offset += 4) {
		read_at(&h, offset);
	}
	TEST_CHECK(h.count == 0);
	free(before.data);
	free(image.data);
	free(after.data);
	model->destroy(h.device);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	run(FALSE, f7, sizeof(f7) / sizeof(f7[0]));
	run(TRUE, h7, sizeof(h7) / sizeof(h7[0]));
	all_words(FALSE);
	all_words(TRUE);
	limits(FALSE);
	limits(TRUE);
	return 0;
}
