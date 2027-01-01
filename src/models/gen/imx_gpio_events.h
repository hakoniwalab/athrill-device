enum { IMX_GPIO_PINS = 32, IMX_GPIO_SPLIT = 16 };

static void imx_gpio_configure(ImxGpio *u)
{
	/* E04 */
	uint32 both = u->regs.edge_sel;
	uint32 a = athrill_gpio_unpack(u->regs.icr1) | (athrill_gpio_unpack(u->regs.icr2) << 16);
	uint32 b = athrill_gpio_unpack(u->regs.icr1 >> 1) | (athrill_gpio_unpack(u->regs.icr2 >> 1) << 16);

	u->bank.triggers = (AthrillGpioTriggers){
		.low = ~a & ~b & ~both,
		.high = a & ~b & ~both,
		.rising = (~a & b) | both,
		.falling = (a & b) | both,
	};
}

static uint32 imx_gpio_event_read(ImxGpio *u, uint32 offset)
{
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

static sint32 imx_gpio_event_write(ImxGpio *u, uint32 offset, uint32 word)
{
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
