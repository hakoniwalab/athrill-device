#ifndef IMX_GPIO_EVENTS_H
#define IMX_GPIO_EVENTS_H

enum { IMX_GPIO_PINS = 32, IMX_GPIO_SPLIT = 16, IMX_GPIO_IRQS = 2 };

typedef struct {
	AthrillGpioBank bank;
	uint64 base;
	AthrillDeviceCreateArgs create;
	ImxGpioRegs regs;
} ImxGpio;

static void imx_gpio_configure(ImxGpio *u)
{
	/* E04 */
	athrill_gpio_configure(&u->bank, u->regs.icr1, u->regs.icr2, u->regs.edge_sel, 0, 1, 2, 3);
}

static uint32 imx_gpio_event_read(void *instance, uint32 offset)
{
	ImxGpio *u = instance;
	const ImxGpioValues values = {
		.dr = athrill_gpio_levels(&u->bank), /* D01 */
		.gdir = u->bank.outputs, /* D02 */
		.psr = athrill_gpio_levels(&u->bank), /* D03 */
		.imr = u->bank.enabled, /* I01 */
		.isr = u->bank.pending, /* I02 */
	};
	uint32 word = 0U;
	imx_gpio_regs_read(&u->regs, &values, offset, &word);
	return word;
}

static sint32 imx_gpio_event_write(void *instance, uint32 offset, uint32 word, uint32 mask)
{
	ImxGpio *u = instance;
	(void)mask;
	AthrillGpioSample before = athrill_gpio_sample(&u->bank);
	uint32 clear = 0U;

	switch (imx_gpio_regs_write(&u->regs, offset, word)) {
	case IMX_GPIO_DR: /* D01 */
		u->bank.latch = word;
		break;
	case IMX_GPIO_GDIR: /* D02 */
		u->bank.outputs = word;
		break;
	case IMX_GPIO_ICR1: /* E01 */
		imx_gpio_configure(u);
		break;
	case IMX_GPIO_ICR2: /* E02 */
		imx_gpio_configure(u);
		break;
	case IMX_GPIO_IMR: /* I01 */
		u->bank.enabled = word;
		break;
	case IMX_GPIO_ISR: /* I02 */
		clear = word;
		break;
	case IMX_GPIO_EDGE_SEL: /* E03 */
		imx_gpio_configure(u);
		break;
	case IMX_GPIO_DR_SET: /* D04 */
		u->bank.latch |= word;
		break;
	case IMX_GPIO_DR_CLEAR: /* D05 */
		u->bank.latch &= ~word;
		break;
	case IMX_GPIO_DR_TOGGLE: /* D06 */
		u->bank.latch ^= word;
		break;
	default:
		return 0;
	}
	/* E05 */
	return athrill_gpio_update(&u->bank, before, clear);
}

static sint32 imx_gpio_event_reset(ImxGpio *u)
{
	/* Z01 */
	imx_gpio_regs_reset(&u->regs);
	imx_gpio_configure(u);
	return athrill_gpio_reset(&u->bank);
}

static void imx_gpio_event_loaded(ImxGpio *u)
{
	/* B01 */
	imx_gpio_configure(u);
	athrill_gpio_loaded(&u->bank);
}

static void imx_gpio_event_tick(ImxGpio *u, AthrillDeviceTickResult *result)
{
	/* I03 */
	athrill_gpio_tick(&u->bank, result);
}

#endif
