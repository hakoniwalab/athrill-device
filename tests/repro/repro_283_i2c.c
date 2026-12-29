/* Issue 283: the I2C controller. SPDX-License-Identifier: MIT */
#define main i2c_test_main
#include "../test_stm32_i2c.c"
#undef main
#include "repro.h"

static uint32 requests;
static sint32 dma_request(void *c, const char *name, std_bool asserted)
{
	(void)c; (void)name; (void)asserted;
	requests++;
	return 0;
}

/* A chip that has start() and none of the others */
static std_bool only_start(void *i, std_bool read) { (void)i; (void)read; return TRUE; }
static const AthrillDeviceI2cPeripheralOps start_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceI2cPeripheralOps),
	NULL, only_start, NULL, NULL, NULL
};
static sint32 get_peripheral(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	if (address == 0x33U) {
		*ops = &start_ops;
		*instance = &message_chip;
		return 0;
	}
	return get_i2c_peripheral(context, address, ops, instance);
}

static sint32 set_up(void)
{
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceNodeOps node_ops;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode node = { 0U, "/soc/i2c@40005c00", "st,stm32-i2c-v2", &node_ops, NULL };
	const AthrillDeviceCreateArgs args = { .target_ops = &target_ops, .node = &node };
	const AthrillDeviceConnectArgs connect = { .resources = &resources };

	target_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target_ops.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.irq_set = irq_set;
	target_ops.irq_is_active = irq_is_active;
	target_ops.end_batch = end_batch;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.get_i2c_peripheral = get_peripheral;
	resources.dma_request = dma_request;
	TEST_CHECK(m->create(&args, &dev) == 0);
	return m->connect(dev, &connect);
}

static int start_only(void)
{
	if (set_up() != 0) {
		return repro_result(0, "the chip is refused at connect");
	}
	setup();
	cr2(0x33U, FALSE, 1U);
	if ((rd(ISR) & NACKF) != 0U) {
		return repro_result(0, "nothing is connected at the address");
	}
	wr(TXDR, 1U, 0x12U);
	printf("REPRO accepted: the chip has acknowledged and taken a byte; now STOP\n");
	wr(CR2, 4U, rd(CR2) | (1U << 14));
	return repro_result(0, "STOP is over");
}

/* TXDMAEN and a write of one byte: TXIS asks for the byte, and so should the DMA request. */
static int dma(void)
{
	TEST_CHECK(set_up() == 0);
	setup();
	wr(CR1, 4U, 1U | (1U << 14));
	TEST_CHECK((rd(CR1) & (1U << 14)) != 0U);
	cr2(0x0EU, FALSE, 1U);
	tick();
	return repro_result(requests == 0U, "TXDMAEN 1, ISR 0x%x (TXIS 0x2): %u DMA requests, %u interrupts", rd(ISR), requests, raised[IRQ_EV]);
}

static const ReproCase cases[] = { { "start-only", start_only }, { "dma-request", dma } };
REPRO_MAIN(cases)
