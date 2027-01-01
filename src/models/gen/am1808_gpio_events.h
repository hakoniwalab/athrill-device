#ifndef AM1808_GPIO_EVENTS_H
#define AM1808_GPIO_EVENTS_H

enum { AM1808_GPIO_PINS = 144, AM1808_GPIO_SPLIT = 16, AM1808_GPIO_IRQS = 9 };

typedef struct {
	AthrillGpioConnection device;
	AthrillGpioGroup group;
	AthrillGpioWord pairs[5];
	uint32 bank_enable;
	AthrillDeviceIrqLine irq[AM1808_GPIO_IRQS];
	AthrillDeviceGpioLine lines[AM1808_GPIO_PINS];
	AthrillGpioDrivePin pins[AM1808_GPIO_PINS];
} Gpio;

static uint32 am1808_gpio_event_read(void *instance, uint32 offset)
{
	Gpio *u = instance;
	switch (offset) {
	case AM1808_GPIO_REVID: /* R01 */
		return 0x44830105U;
	case AM1808_GPIO_BINTEN: /* W01 */
		return u->bank_enable;
	}
	uint32 index = 0U;
	offset = athrill_gpio_select(offset, AM1808_GPIO_START, AM1808_GPIO_STRIDE, AM1808_GPIO_COUNT, &index);
	AthrillGpioWord *pair = &u->pairs[index];

	switch (offset) {
	case (AM1808_GPIO_DIR - AM1808_GPIO_START) / 4: /* W02 */
		return pair->direction;
	case (AM1808_GPIO_OUT_DATA - AM1808_GPIO_START) / 4: /* W03 */
		return pair->output;
	case (AM1808_GPIO_SET_DATA - AM1808_GPIO_START) / 4: /* W04 */
		return pair->output;
	case (AM1808_GPIO_CLR_DATA - AM1808_GPIO_START) / 4: /* W05 */
		return pair->output;
	case (AM1808_GPIO_IN_DATA - AM1808_GPIO_START) / 4: /* R02 */
		return athrill_gpio_word_levels(pair);
	case (AM1808_GPIO_SET_RIS_TRIG - AM1808_GPIO_START) / 4: /* W06 */
		return pair->rising;
	case (AM1808_GPIO_CLR_RIS_TRIG - AM1808_GPIO_START) / 4: /* W06 */
		return pair->rising;
	case (AM1808_GPIO_SET_FAL_TRIG - AM1808_GPIO_START) / 4: /* W07 */
		return pair->falling;
	case (AM1808_GPIO_CLR_FAL_TRIG - AM1808_GPIO_START) / 4: /* W07 */
		return pair->falling;
	case (AM1808_GPIO_INTSTAT - AM1808_GPIO_START) / 4: /* W08 */
		return pair->status;
	default:
		return 0;
	}
}

static sint32 am1808_gpio_event_write(void *instance, uint32 offset, uint32 word, uint32 mask)
{
	Gpio *u = instance;
	switch (offset) {
	case AM1808_GPIO_BINTEN: /* W01 */
		return athrill_gpio_enable(&u->group, word, mask, 0x1FFU);
	}
	uint32 index = 0U;
	offset = athrill_gpio_select(offset, AM1808_GPIO_START, AM1808_GPIO_STRIDE, AM1808_GPIO_COUNT, &index);
	AthrillGpioWord *pair = &u->pairs[index];
	mask &= athrill_gpio_valid(AM1808_GPIO_PINS, index);
	word &= mask;
	AthrillGpioSample before = athrill_gpio_word_sample(pair);

	switch (offset) {
	case (AM1808_GPIO_DIR - AM1808_GPIO_START) / 4: /* W02 */
		pair->direction = athrill_gpio_merge(pair->direction, word, mask);
		break;
	case (AM1808_GPIO_OUT_DATA - AM1808_GPIO_START) / 4: /* W03 */
		pair->output = athrill_gpio_merge(pair->output, word, mask);
		break;
	case (AM1808_GPIO_SET_DATA - AM1808_GPIO_START) / 4: /* W04 */
		pair->output |= word;
		break;
	case (AM1808_GPIO_CLR_DATA - AM1808_GPIO_START) / 4: /* W05 */
		pair->output &= ~word;
		break;
	case (AM1808_GPIO_SET_RIS_TRIG - AM1808_GPIO_START) / 4: /* W06 */
		pair->rising |= word;
		break;
	case (AM1808_GPIO_CLR_RIS_TRIG - AM1808_GPIO_START) / 4: /* W06 */
		pair->rising &= ~word;
		break;
	case (AM1808_GPIO_SET_FAL_TRIG - AM1808_GPIO_START) / 4: /* W07 */
		pair->falling |= word;
		break;
	case (AM1808_GPIO_CLR_FAL_TRIG - AM1808_GPIO_START) / 4: /* W07 */
		pair->falling &= ~word;
		break;
	case (AM1808_GPIO_INTSTAT - AM1808_GPIO_START) / 4: /* W08 */
		pair->status &= ~word;
		break;
	default:
		return 0;
	}
	/* K03 */
	return athrill_gpio_group_update(&u->group, index, before);
}

static sint32 am1808_gpio_event_reset(Gpio *u)
{
	/* Z01 */
	return athrill_gpio_group_reset(&u->group);
}

static void am1808_gpio_event_tick(Gpio *u, AthrillDeviceTickResult *result)
{
	/* K04 */
	(void)u;
	athrill_gpio_idle(result);
}

#endif
