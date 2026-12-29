/* Issue 281: the STM32 DMAMUX. SPDX-License-Identifier: MIT */
#define main dmamux_test_main
#include "../test_stm32_dmamux.c"
#undef main
#include "repro.h"

static const AthrillDeviceModelOps *model = &athrill_device_stm32_dmamux_model;
static const AthrillDeviceDmaProviderOps *mux;
static void *dev;
static std_bool dma_there = TRUE;
static uint32 told;
static std_bool level;

static sint32 stream_request(void *instance, const AthrillDeviceDmaRequestLine *line, std_bool asserted)
{
	(void)instance;
	if (line->cells[0] == 0U) {
		told++;
		level = asserted;
	}
	return 0;
}
static const AthrillDeviceDmaProviderOps dma_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceDmaProviderOps), stream_request
};
static sint32 get_dma_master(void *c, uint32 index, const AthrillDeviceDmaProviderOps **ops, void **instance,
	AthrillDeviceNodeId *master, uint32 *count)
{
	(void)c;
	if (!dma_there || (index > 1U)) {
		return -1;
	}
	*ops = &dma_ops;
	*instance = NULL;
	*master = index + 1U;
	*count = 8U;
	return 0;
}
static sint32 dma_provide(void *c, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)c; (void)instance;
	mux = ops;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name; (void)index;
	line->value = 102U;
	return 0;
}

static void set_up(void)
{
	static AthrillDeviceNode node = { 0U, "/soc/dmamux@40020800", "st,stm32-dmamux", &node_ops, NULL };
	static AthrillDeviceResourceOps resources;
	const AthrillDeviceCreateArgs args = { NULL, NULL, &node };
	const AthrillDeviceConnectArgs connect = { .resources = &resources };

	resources.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	resources.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.dma_provide = dma_provide;
	resources.get_dma_master = get_dma_master;
	TEST_CHECK(model->create(&args, &dev) == 0 && model->connect(dev, &connect) == 0 && model->reset(dev) == 0);
	told = 0U;
}
static void request(uint32 requester, uint32 id, std_bool asserted)
{
	AthrillDeviceDmaRequestLine l;

	memset(&l, 0, sizeof(l));
	l.requester = requester;
	l.cell_count = 3U;
	l.cells[1] = id;
	TEST_CHECK(mux->request(dev, &l, asserted) == 0);
}

static int csr_written(void)
{
	set_up();
	wr(model, dev, 0x80U, 4U, 0xFFFFU);
	return repro_result(rd(model, dev, 0x80U, 4U) != 0U, "CSR (read-only) after a write of 0xffff: 0x%llx",
		(unsigned long long)rd(model, dev, 0x80U, 4U));
}

/* The request is high before the DMA is there; then something else is written. */
static int before_the_dma(void)
{
	set_up();
	dma_there = FALSE;
	wr(model, dev, 0x00U, 4U, 41U);
	request(1U, 41U, TRUE);
	dma_there = TRUE;
	wr(model, dev, 0x04U, 4U, 42U);
	request(2U, 42U, TRUE);
	return repro_result(!level, "request 41 high before the DMA is there: stream 0 is told %u times, level %u", told, level ? 1U : 0U);
}

static int two_requesters(void)
{
	set_up();
	wr(model, dev, 0x00U, 4U, 41U);
	request(1U, 41U, TRUE);
	request(2U, 41U, TRUE);
	request(1U, 41U, FALSE);
	return repro_result(!level, "requesters 1 and 2 with number 41 high, 1 low again: level %u", level ? 1U : 0U);
}

static const ReproCase cases[] = {
	{ "csr-written", csr_written }, { "before-the-dma", before_the_dma }, { "two-requesters", two_requesters },
};
REPRO_MAIN(cases)
