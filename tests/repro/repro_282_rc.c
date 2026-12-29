/* Issue 282: the CRSF receiver. SPDX-License-Identifier: MIT */
#define main crsf_test_main
#include "../test_crsf_receiver.c"
#undef main
#include "repro.h"

static uint32 room = 1024U;
static sint32 send_to_queue(void *context, uint8 data)
{
	if (room == 0U) {
		return -1;
	}
	room--;
	return uart_send(context, data);
}

/* The UART takes 1024 characters while its port is closed: what is in it are whole frames. */
static int full_queue(void)
{
	AthrillDeviceTargetOps target_ops;
	AthrillDeviceNodeOps node_ops;
	AthrillDeviceResourceOps resources;
	AthrillDeviceNode node;
	AthrillDeviceCreateArgs args;
	AthrillDeviceConnectArgs connect;
	AthrillDeviceTickResult result = {0};
	void *r = NULL;
	uint32 ms;

	defaults();
	write_file("repro-282-rc.csv", "time_ms,roll\n0,1500\n");
	prop_file = "repro-282-rc.csv";
	set_names("roll", 5U);
	memset(&target_ops, 0, sizeof(target_ops));
	target_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.host_value = host_value;
	memset(&node_ops, 0, sizeof(node_ops));
	node_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_property = get_property;
	node_ops.get_u32 = get_u32;
	memset(&resources, 0, sizeof(resources));
	resources.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	resources.struct_size = sizeof(resources);
	resources.uart_send = send_to_queue;
	memset(&node, 0, sizeof(node));
	node.path = "/soc/serial/rc";
	node.ops = &node_ops;
	memset(&args, 0, sizeof(args));
	args.target_ops = &target_ops;
	args.node = &node;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	if ((model->create(&args, &r) != 0) || (model->connect(r, &connect) != 0) || (model->reset(r) != 0)) {
		return 2;
	}
	for (ms = 0U; ms < 1000U; ms++) {
		(void)model->tick(r, US(ms * 1000U), &result);
	}
	(void)remove("repro-282-rc.csv");
	return repro_result((out_len % 26U) != 0U, "frames of 26 bytes into a queue of 1024: %u whole frames and %u bytes of the next",
		out_len / 26U, out_len % 26U);
}

static const ReproCase cases[] = { { "full-queue", full_queue } };
REPRO_MAIN(cases)
