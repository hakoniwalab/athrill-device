/*
 * The watchdog of the BCM2835 family (src/models/bcm2835_pm.c): when it asks for
 * a reset, and with which reason. The times follow from 65536 counts a second.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x3F100000ULL
#define RSTC 0x1CU
#define RSTS 0x20U
#define WDOG 0x24U
#define PASSWORD 0x5A000000U
#define RUN (PASSWORD | 0x122U)
#define STOP (PASSWORD | 0x102U)
#define A_COUNT 100U			/* clocks, with 6.5536 MHz */

static const AthrillDeviceModelOps *m = &athrill_device_bcm2835_pm_model;
static void *dev;
static uint64 now;
static uint32 resets, reason, batches;
static uint64 window = 0x114U;

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c; (void)index;
	*address = BASE;
	*size = window;
	return 0;
}
static uint64 time_now(void *t) { (void)t; return now; }
static uint64 frequency(void *t) { (void)t; return 65536U * A_COUNT; }
static void end_batch(void *t) { (void)t; batches++; }
static void request_system_reset(void *t, uint32 why)
{
	(void)t;
	resets++;
	reason = why;
}

static uint32 rd(uint32 offset)
{
	uint64 value = 0xDEADU;
	TEST_CHECK(m->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(m->mmio->write(dev, BASE + offset, 4U, value) == 0);
}
static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;
	memset(&result, 0, sizeof(result));
	now = clock;
	TEST_CHECK(m->tick(dev, clock, &result) == 0 && result.can_skip);
	return result.next_event_interval;
}

static void test_registers(void)
{
	uint64 value;

	TEST_CHECK(rd(RSTC) == 0x102U && rd(RSTS) == 0U && tick(0U) == ATHRILL_DEVICE_NO_EVENT);
	wr(RSTS, 0x55U);				/* without the password */
	TEST_CHECK(rd(RSTS) == 0U);
	wr(0x10CU, PASSWORD | 0x1041U);			/* a power domain */
	TEST_CHECK(rd(0x10CU) == 0x1041U && batches == 0U);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x114U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE + RSTC, 2U, 0U) != 0);
}

/* As Linux does it: the time, then the start; the time again as long as the system lives */
static void test_watchdog(void)
{
	wr(WDOG, PASSWORD | 0xFFFFFU);
	TEST_CHECK(tick(0U) == ATHRILL_DEVICE_NO_EVENT && rd(WDOG) == 0xFFFFFU);
	wr(WDOG, PASSWORD | 10U);
	wr(RSTC, RUN);
	TEST_CHECK(batches == 3U && tick(0U) == (10U * A_COUNT));
	(void)tick(4U * A_COUNT);
	TEST_CHECK(rd(WDOG) == 6U);
	wr(RSTC, RUN);					/* does not begin again */
	TEST_CHECK(tick(9U * A_COUNT) == A_COUNT);
	wr(WDOG, PASSWORD | 10U);
	TEST_CHECK(tick(18U * A_COUNT) == A_COUNT && resets == 0U);
	wr(RSTC, STOP);
	TEST_CHECK(tick(30U * A_COUNT) == ATHRILL_DEVICE_NO_EVENT && resets == 0U);
	wr(RSTC, RUN);
	TEST_CHECK(tick(40U * A_COUNT) == ATHRILL_DEVICE_NO_EVENT && resets == 1U && reason == 0U);
	(void)tick(60U * A_COUNT);
	TEST_CHECK(resets == 1U);
}

static void test_partitions(void)
{
	TEST_CHECK(m->reset(dev) == 0);
	wr(RSTS, PASSWORD | 0x555U);			/* 63: stay off */
	wr(WDOG, PASSWORD | 10U);
	wr(RSTC, RUN);
	(void)tick(now + (10U * A_COUNT));
	TEST_CHECK(resets == 2U && reason == 1U);
	wr(RSTS, PASSWORD | 0x554U);			/* 62 */
	wr(RSTC, STOP);
	wr(RSTC, RUN);
	(void)tick(now + (10U * A_COUNT));
	TEST_CHECK(resets == 3U && reason == 0U);
}

int main(void)
{
	static const AthrillDeviceNodeOps node_ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
		NULL, NULL, NULL, NULL, get_reg
	};
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode node;
	AthrillDeviceCreateArgs create = { &target, NULL, &node };
	AthrillDeviceConnectArgs connect = { NULL, NULL };

	target.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target.abi_minor = 23U;
	target.time_now = time_now;
	target.time_frequency_hz = frequency;
	target.end_batch = end_batch;
	target.request_system_reset = request_system_reset;
	node.path = "/power";
	node.ops = &node_ops;
	window = 0x100U;
	TEST_CHECK(m->create(&create, &dev) != 0);
	window = 0x114U;
	TEST_CHECK(m->create(&create, &dev) == 0 && m->connect(dev, &connect) == 0 && m->reset(dev) == 0);
	test_registers();
	test_watchdog();
	test_partitions();
	target.abi_minor = 22U;				/* a target that cannot reset */
	wr(RSTC, STOP);
	wr(RSTC, RUN);
	(void)tick(now + (10U * A_COUNT));
	TEST_CHECK(resets == 3U);
	m->destroy(dev);
	printf("test_bcm2835_pm: PASS\n");
	return 0;
}
