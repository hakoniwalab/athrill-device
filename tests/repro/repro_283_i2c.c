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
/* A chip that takes whole messages, and counts their bytes */
static uint32 message_bytes;
static sint32 count_transfer(void *i, AthrillDeviceI2cMessage *messages, uint32 n)
{
	uint32 k;

	(void)i;
	for (k = 0U; k < n; k++) {
		message_bytes += messages[k].size;
	}
	return 0;
}
static const AthrillDeviceI2cPeripheralOps count_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceI2cPeripheralOps),
	count_transfer, NULL, NULL, NULL, NULL
};
static sint32 get_peripheral(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	if (address == 0x33U) {
		*ops = &start_ops;
		*instance = &message_chip;
		return 0;
	}
	if (address == 0x34U) {
		*ops = &count_ops;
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

#define RELOAD	(1U << 24)
#define START	(1U << 13)

/* NBYTES is written again after TCR; RXDR has not been read yet. */
static int nbytes_after_tcr(void)
{
	uint32 value;

	TEST_CHECK(set_up() == 0);
	setup();
	byte_chip.regs[1] = 0x22U;
	wr(CR2, 4U, (0x0EU << 1) | (1U << 10) | (1U << 16) | RELOAD | START);
	TEST_CHECK((rd(ISR) & (RXNE | (1U << 7))) == (RXNE | (1U << 7)));
	wr(CR2, 4U, (0x0EU << 1) | (1U << 10) | (1U << 16));
	value = rd(RXDR);
	return repro_result(value != 0x10U, "the chip sends 10 22; NBYTES written after TCR with RXNE 1: RXDR reads 0x%02x first", value);
}

/* 300 bytes in one write */
static int long_message(void)
{
	uint32 i, sent = 0U;

	TEST_CHECK(set_up() == 0);
	setup();
	wr(CR2, 4U, (0x34U << 1) | (150U << 16) | RELOAD | START);
	for (i = 0U; i < 300U; i++) {
		if (i == 150U) {
			wr(CR2, 4U, (0x34U << 1) | (150U << 16));
		}
		if ((rd(ISR) & TXIS) != 0U) {
			wr(TXDR, 1U, i);
			sent++;
		}
	}
	wr(CR2, 4U, rd(CR2) | (1U << 14));
	return repro_result(message_bytes != sent, "%u bytes sent and acknowledged (NACKF %u): the chip gets %u", sent, (rd(ISR) & NACKF) ? 1U : 0U,
		message_bytes);
}

static const ReproCase cases[] = {
	{ "start-only", start_only }, { "dma-request", dma }, { "nbytes-after-tcr", nbytes_after_tcr }, { "long-message", long_message },
};
REPRO_MAIN(cases)
