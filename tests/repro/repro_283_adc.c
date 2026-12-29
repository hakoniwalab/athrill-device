/* Issue 283: the ADC. SPDX-License-Identifier: MIT */
#include "models.h"

static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool on);
#define irq_set(...) irq_set_base(__VA_ARGS__)
#define main adc_test_main
#include "../test_stm32_adc.c"
#undef main
#undef irq_set
#include "repro.h"

static uint32 raised, requests;
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool on)
{
	(void)irq_set_base;
	(void)t; (void)line;
	raised += on ? 1U : 0U;
	return 0;
}
static sint32 dma_request(void *c, const char *name, std_bool asserted)
{
	(void)c; (void)name;
	requests += asserted ? 1U : 0U;
	return 0;
}

/* The F7's ADC1, channel 0 */
static void *open_f7(void)
{
	static AthrillDeviceResourceOps with_dma;
	static AthrillDeviceConnectArgs args;
	void *adc = NULL;

	cell(REG, BASE);
	append(REG, 0x400U);
	pin(0U, 1650000U);
	with_dma = resources;
	with_dma.dma_request = dma_request;
	args.resources = &with_dma;
	TEST_CHECK(create(f7, &adc) == 0 && model->connect(adc, &args) == 0 && model->reset(adc) == 0);
	return adc;
}
static void tick_once(void *adc)
{
	if (model->tick != NULL) {
		AthrillDeviceTickResult result = {0};

		TEST_CHECK(model->tick(adc, 1000000U, &result) == 0);
	}
}

static int eoc_interrupt(void)
{
	void *adc = open_f7();

	wr(adc, CR1, 1U << 5);			/* EOCIE */
	wr(adc, CR2, 1U);
	wr(adc, CR2, 1U | SWSTART);
	tick_once(adc);
	return repro_result(((rd(adc, SR) & 2U) != 0U) && (raised == 0U), "EOCIE 1, SR 0x%x (EOC 0x2): %u interrupts", rd(adc, SR), raised);
}

static int dma(void)
{
	void *adc = open_f7();

	wr(adc, CR2, 1U | (1U << 8));		/* DMA */
	wr(adc, CR2, 1U | (1U << 8) | SWSTART);
	tick_once(adc);
	return repro_result(requests == 0U, "DMA 1, SR 0x%x (EOC 0x2): %u DMA requests", rd(adc, SR), requests);
}

static int continuous(void)
{
	void *adc = open_f7();
	uint32 first;

	wr(adc, CR2, 1U | (1U << 1));		/* CONT */
	wr(adc, CR2, 1U | (1U << 1) | SWSTART);
	first = rd(adc, SR) & 2U;
	(void)rd(adc, F7_DR);			/* clears EOC */
	tick_once(adc);
	return repro_result((first != 0U) && ((rd(adc, SR) & 2U) == 0U), "CONT 1: EOC after the start, after DR is read SR 0x%x (EOC 0x2)", rd(adc, SR));
}

static const ReproCase cases[] = { { "eoc-interrupt", eoc_interrupt }, { "dma", dma }, { "continuous", continuous } };
REPRO_MAIN(cases)
