/* Issue 298: virtio-net. SPDX-License-Identifier: MIT */
#define main net_test_main
#include "../test_virtio_net.c"
#undef main
#include "repro.h"

static sint32 counted_read(void *t, uint64 address, void *data, uint32 size)
{
	repro_count++;
	return memory_read(t, address, data, size);
}

/* As net_test_main() does it, with a client at the cable */
static void set_up(void)
{
	NetSocket listener;
	NetAddr address = { NET_LOOPBACK, 0U };

	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.irq_set = irq_set;
	target_ops.end_batch = end_batch;
	target_ops.memory_read = counted_read;
	target_ops.memory_write = memory_write;
	target_ops.host_value = host_value;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	node.path = "/ethernet";
	node.ops = &node_ops;
	TEST_CHECK(net_init() == NET_OK && net_tcp_listen(&address, 1, &listener) == NET_OK);
	net_close(&listener);
	(void)snprintf(port_text, sizeof(port_text), "%u", (unsigned)address.port);
	port = port_text;
	TEST_CHECK(create() == 0 && connect_model() == 0 && m->reset(dev) == 0);
	client_connect();
	start();
	repro_count = 0U;
}

static int num_0_transmit(void)
{
	set_up();
	descriptor(1U, 0U, BUFFERS, 72U, 0U, 0U);
	offer(1U, 0U);
	wr(0x030U, 1U);
	wr(0x038U, 0U);
	printf("REPRO num-0-transmit: QUEUE_NUM is 0, QUEUE_READY %u, now the notify\n", rd(0x044U));
	wr(0x050U, 1U);
	return repro_result(0, "back, STATUS 0x%x", rd(0x070U));
}

static int num_0_receive(void)
{
	uint32 i;

	set_up();
	descriptor(0U, 0U, BUFFERS, 1526U, WRITE, 0U);
	offer(0U, 0U);
	wr(0x030U, 0U);
	wr(0x038U, 0U);
	printf("REPRO num-0-receive: QUEUE_NUM is 0, QUEUE_READY %u, now a frame comes\n", rd(0x044U));
	client_send(60U, 1U);
	for (i = 0U; i < 200U; i++) {
		net_sleep_us(1000U);
		poll();
	}
	return repro_result(0, "back, STATUS 0x%x", rd(0x070U));
}

/* With the right number a ring of descriptors ends after NUM of them. */
static int num_huge_ring(void)
{
	set_up();
	descriptor(1U, 0U, BUFFERS, 0U, NEXT, 0U);
	offer(1U, 0U);
	wr(0x030U, 1U);
	wr(0x038U, 0xFFFFFFFFU);
	repro_limit(3U);
	wr(0x050U, 1U);
	return repro_result(0, "back after %llu reads, STATUS 0x%x", repro_count, rd(0x070U));
}

/* The client is connected and does not read. */
static int tcp_stops(void)
{
	uint32 i;

	set_up();
	descriptor(1U, 0U, BUFFERS, 12U + 1514U, 0U, 0U);
	repro_count = 0U;
	for (i = 0U; i < 20000U; i++) {		/* 30 MB */
		repro_limit(5U);
		offer(1U, 0U);
		wr(0x050U, 1U);
		repro_count = i + 1U;		/* frames that are out */
	}
	return repro_result(0, "%u frames without a wait", i);
}

static int frame_too_long(void)
{
	uint8 head[4];

	set_up();
	descriptor(1U, 0U, BUFFERS, 12U + 1600U, 0U, 0U);
	offer(1U, 0U);
	wr(0x050U, 1U);
	if (net_wait_readable(client, 1000U) != 1) {
		return repro_result(0, "nothing was sent for 1600 bytes, STATUS 0x%x", rd(0x070U));
	}
	client_receive(head, 4U);
	return repro_result(1, "a frame of 1600 bytes is sent as one of %u, STATUS 0x%x", (head[2] * 256U) + head[3], rd(0x070U));
}

static const ReproCase cases[] = {
	{ "num-0-transmit", num_0_transmit }, { "num-0-receive", num_0_receive }, { "num-huge-ring", num_huge_ring },
	{ "tcp-stops", tcp_stops }, { "frame-too-long", frame_too_long }
};
REPRO_MAIN(cases)
