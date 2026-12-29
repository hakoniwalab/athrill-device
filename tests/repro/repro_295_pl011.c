/* Issue 295: a chip at the PL011. SPDX-License-Identifier: MIT */
#define main flow_test_main
#define peripheral flow_peripheral
#include "../test_uart_flow.c"
#undef main
#undef peripheral
#include "repro.h"

static std_bool with_rts;

/* As an endpoint that does not look at RTS, like the EV3's UART sensor */
static sint32 peripheral(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static UartFlowOps endpoint = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(UartFlowOps), receive}, bind, NULL
	};

	(void)context;
	TEST_CHECK(index == 0U);
	endpoint.rts_changed = with_rts ? wake : NULL;
	*ops = &endpoint.uart;
	*child = &received;
	return 0;
}

static void set_up(void)
{
	static AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = reg, .get_property = property,
		.get_u32 = get_u32};
	static AthrillDeviceNode node = {.ops = &node_ops};
	static AthrillDeviceTargetOps ops = {.time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.console_write = console, .end_batch = wake};
	static AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_interrupt = interrupt,
		.get_uart_peripheral = peripheral, .uart_listen = listen, .request_tick = wake};
	AthrillDeviceCreateArgs create = {.node = &node, .target_ops = &ops};
	AthrillDeviceConnectArgs connect = {.resources = &resources};

	TEST_CHECK(model->create(&create, &dev) == 0 && model->connect(dev, &connect) == 0 && model->reset(dev) == 0);
	wr(0x24, 1U);
}

static int rts_null(void)
{
	set_up();
	printf("REPRO rts-null: now CR has UARTEN, RXE and RTS\n");
	wr(0x30, 0xb01U);
	return repro_result(0, "CR is written, rts %u", flow->rts);
}

/* FIFO off: INT_TX is for the empty place. One character is on the line and one waits. */
static int tx_interrupt(void)
{
	uint32 empty;
	uint32 waits;

	with_rts = TRUE;
	set_up();
	wr(0x2c, 0x60U);
	wr(0x30, 0x301U);
	wr(0, 0U);
	tick(160U);	/* ten bits of 16 clocks */
	empty = rd(0x3cU) & 0x20U;		/* the first one has gone */
	TEST_CHECK(empty != 0U && received == 1U);
	wr(0, 1U);
	waits = rd(0x3cU) & 0x20U;
	return repro_result(waits != 0U && (rd(0x18U) & 0x20U) != 0U,
		"RIS TX 0x%x and FR 0x%x (0x20: full, 0x8: busy) while the second character waits", waits, rd(0x18U));
}

static const ReproCase cases[] = { { "rts-null", rts_null }, { "tx-interrupt", tx_interrupt } };
REPRO_MAIN(cases)
