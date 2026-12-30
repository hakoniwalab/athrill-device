/*
 * The GPIO controller of the Raspberry Pi: brcm,bcm2711-gpio (Raspberry Pi 4,
 * 58 pins) and brcm,bcm2835-gpio (the ones before, 54 pins). Registers from
 * Broadcom's "BCM2711 ARM Peripherals", chapter 5, and "BCM2835 ARM
 * Peripherals", chapter 6.
 *
 * There are: the function of each pin (GPFSEL), its output (GPSET, GPCLR) and
 * its level (GPLEV). The level of an output is what was set, that of an input
 * what a model or the host drives onto the line, low before that. A pin with
 * an alternate function reads as an input, unless the node says which signal
 * its peripheral gives there; the pin is then an output with that level:
 *   athrill,alternate-gpios = <&pwm 0 0>...   lines of other models
 *   athrill,alternate-pins = <pin function>... the pin and the function (as in
 *                                              GPFSEL) of each of them
 *
 * An event is an edge of an input or a level that firmware enables (GPREN to
 * GPAFEN); it stays in GPEDS until a 1 is written there. The node's interrupts
 * are, as far as they are given, those of the pins 0 to 27, 28 to 45, from 46
 * on, and of all. Without any there are no events, and a message tells when
 * firmware enables one.
 *
 * There are not: edges of outputs, and an effect of the pull-up and pull-down
 * resistors, whose registers keep what is written.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GPFSEL0 0x00U
#define GPSET0 0x1CU
#define GPCLR0 0x28U
#define GPLEV0 0x34U
#define GPEDS0 0x40U
#define GPREN0 0x4CU
#define GPAFEN1 0x8CU
#define GPPUD 0x94U			/* BCM2835 */
#define GPPUDCLK1 0x9CU
#define GPIO_PUP_PDN_CNTRL_REG0 0xE4U	/* BCM2711 */

#define FSEL_REGISTERS 6U
#define PINS_PER_FSEL 10U
#define FSEL_OUTPUT 1U
#define PULL_REGISTERS 4U
#define SIGNALS_MAX 16U
#define BANKS 2U
#define PINS_PER_BANK 32U
#define PINS_MAX 58U
#define PINS_BCM2835 54U
#define EVENT_REGISTERS (((GPAFEN1 - GPREN0) / 4U) + 1U)
/* The events, as places in `events`: each has a register for each bank and one in between that is not there. */
#define RISING 0U
#define FALLING 3U
#define HIGH 6U
#define LOW 9U
#define RISING_ASYNC 12U
#define FALLING_ASYNC 15U
#define INTERRUPTS 4U
#define REGISTERS_BCM2711 0xF4U
#define REGISTERS_BCM2835 0xA0U

/* The pins of each interrupt, by banks */
static const uint32 interrupt_pins[INTERRUPTS][BANKS] = {
	{ 0x0FFFFFFFU, 0U }, { 0xF0000000U, 0x00003FFFU }, { 0U, 0xFFFFC000U }, { 0xFFFFFFFFU, 0xFFFFFFFFU }
};

/* Pull-up for the pins 0 to 8, pull-down for 9 to 27, and so on */
static const uint32 pull_reset[PULL_REGISTERS] = { 0xAAA95555U, 0xA0AAAAAAU, 0x50AAA95AU, 0x00055555U };

struct Bcm2835Gpio;

typedef struct {
	struct Bcm2835Gpio *gpio;
	uint32 pin;
} Pin;

/* What a peripheral gives to a pin with an alternate function */
typedef struct {
	struct Bcm2835Gpio *gpio;
	uint32 pin;
	uint32 function;
	std_bool level;
} Signal;

typedef struct Bcm2835Gpio {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *resource_context;
	uint64 base;
	std_bool is_bcm2711;
	uint32 pin_count;
	Pin pins[PINS_MAX];
	AthrillDeviceGpioLine lines[PINS_MAX];
	uint32 fsel[FSEL_REGISTERS];
	uint32 set[BANKS];		/* by GPSET and GPCLR, whatever the function */
	uint32 driven[BANKS];		/* from outside */
	uint32 events[EVENT_REGISTERS];	/* that are enabled */
	uint32 detected[BANKS];
	uint32 irq_count;
	AthrillDeviceIrqLine irqs[INTERRUPTS];
	std_bool irq_levels[INTERRUPTS];
	uint32 pud[3];			/* GPPUD, GPPUDCLK0, GPPUDCLK1 */
	uint32 pull[PULL_REGISTERS];
	std_bool told_events;
	uint32 signal_count;
	Signal signals[SIGNALS_MAX];
} Bcm2835Gpio;

static uint32 pin_function(const Bcm2835Gpio *g, uint32 pin)
{
	return (g->fsel[pin / PINS_PER_FSEL] >> (3U * (pin % PINS_PER_FSEL))) & 7U;
}

/* The signals that are on their pins of a bank now, as pins and as levels */
static uint32 signal_pins(const Bcm2835Gpio *g, uint32 bank, uint32 *levels)
{
	uint32 pins = 0U;
	uint32 i;

	*levels = 0U;
	for (i = 0U; i < g->signal_count; i++) {
		const Signal *signal = &g->signals[i];
		uint32 bit = 1U << (signal->pin % PINS_PER_BANK);

		if (((signal->pin / PINS_PER_BANK) == bank) && (pin_function(g, signal->pin) == signal->function)) {
			pins |= bit;
			if (signal->level) {
				*levels |= bit;
			}
		}
	}
	return pins;
}

/* The pins of a bank whose function is output */
static uint32 output_pins(const Bcm2835Gpio *g, uint32 bank)
{
	uint32 outputs = 0U;
	uint32 pin;

	for (pin = bank * PINS_PER_BANK; (pin < g->pin_count) && (pin < ((bank + 1U) * PINS_PER_BANK)); pin++) {
		if (pin_function(g, pin) == FSEL_OUTPUT) {
			outputs |= 1U << (pin % PINS_PER_BANK);
		}
	}
	return outputs;
}

/* Tells the board the levels of a bank's outputs. */
static sint32 publish(Bcm2835Gpio *g, uint32 bank)
{
	AthrillDeviceGpioLine lines[PINS_PER_BANK];
	uint32 signal_levels;
	uint32 signals = signal_pins(g, bank, &signal_levels);
	uint32 outputs = output_pins(g, bank) | signals;
	uint32 output_levels = (g->set[bank] & ~signals) | signal_levels;
	uint32 levels = 0U;
	uint32 count = 0U;
	uint32 bit;

	for (bit = 0U; bit < PINS_PER_BANK; bit++) {
		if (((outputs >> bit) & 1U) == 0U) {
			continue;
		}
		lines[count] = g->lines[(bank * PINS_PER_BANK) + bit];
		levels |= ((output_levels >> bit) & 1U) << count;
		count++;
	}
	if (count == 0U) {
		return 0;
	}
	return g->resources->publish_gpio_outputs(g->resource_context, lines, count, levels);
}

static uint32 read_levels(const Bcm2835Gpio *g, uint32 bank)
{
	uint32 signal_levels;
	uint32 outputs = output_pins(g, bank);
	uint32 signals = signal_pins(g, bank, &signal_levels);

	return (g->set[bank] & outputs) | signal_levels | (g->driven[bank] & ~(outputs | signals));
}

static uint32 existing_pins(const Bcm2835Gpio *g, uint32 bank)
{
	return (bank == 0U) ? 0xFFFFFFFFU : ((1U << (g->pin_count - PINS_PER_BANK)) - 1U);
}

/* The levels that are events are detected for as long as they last. */
static void update_irqs(Bcm2835Gpio *g)
{
	uint32 bank;
	uint32 i;

	for (bank = 0U; bank < BANKS; bank++) {
		uint32 enabled = g->events[HIGH + bank] | g->events[LOW + bank];

		if (enabled != 0U) {
			uint32 levels = read_levels(g, bank);

			g->detected[bank] |= (g->events[HIGH + bank] & levels) |
				(g->events[LOW + bank] & ~levels & existing_pins(g, bank));
		}
	}
	for (i = 0U; i < g->irq_count; i++) {
		std_bool level = (((g->detected[0] & interrupt_pins[i][0]) != 0U) ||
			((g->detected[1] & interrupt_pins[i][1]) != 0U)) ? TRUE : FALSE;

		if (level != g->irq_levels[i]) {
			g->irq_levels[i] = level;
			(void)g->target_ops->irq_set(g->target, g->irqs[i], level);
		}
	}
}

/* Tells the levels of a bank's outputs, which can be events too. */
static sint32 update_outputs(Bcm2835Gpio *g, uint32 bank)
{
	sint32 result = publish(g, bank);

	if (g->irq_count != 0U) {
		update_irqs(g);
	}
	return result;
}

static uint32 register_read(const Bcm2835Gpio *g, uint32 offset)
{

	if (offset < (GPFSEL0 + (4U * FSEL_REGISTERS))) {
		return g->fsel[offset / 4U];
	}
	if ((offset == GPLEV0) || (offset == (GPLEV0 + 4U))) {
		return read_levels(g, (offset - GPLEV0) / 4U);
	}
	if ((offset == GPEDS0) || (offset == (GPEDS0 + 4U))) {
		return g->detected[(offset - GPEDS0) / 4U];
	}
	if ((offset >= GPREN0) && (offset <= GPAFEN1)) {
		return g->events[(offset - GPREN0) / 4U];
	}
	if (!g->is_bcm2711 && (offset >= GPPUD) && (offset <= GPPUDCLK1)) {
		return g->pud[(offset - GPPUD) / 4U];
	}
	if (offset >= GPIO_PUP_PDN_CNTRL_REG0) {
		return g->pull[(offset - GPIO_PUP_PDN_CNTRL_REG0) / 4U];
	}
	return 0U;		/* GPSET and GPCLR are for writing */
}

static void write_event_enable(Bcm2835Gpio *g, uint32 index, uint32 value)
{
	g->events[index] = value;
	if (g->irq_count != 0U) {
		update_irqs(g);
	} else if ((value != 0U) && !g->told_events) {
		g->told_events = TRUE;
		fprintf(stderr, "WARNING: %s: firmware enables GPIO events, for which the node has no interrupts\n", g->node->path);
	}
}

static sint32 register_write(Bcm2835Gpio *g, uint32 offset, uint32 value)
{
	uint32 bank;

	if (offset < (GPFSEL0 + (4U * FSEL_REGISTERS))) {
		g->fsel[offset / 4U] = value & 0x3FFFFFFFU;
		bank = ((offset / 4U) * PINS_PER_FSEL) / PINS_PER_BANK;
		/* GPFSEL3 has pins of both banks. */
		if (((offset / 4U) == 3U) && (publish(g, 0U) != 0)) {
			return -1;
		}
		return update_outputs(g, ((offset / 4U) == 3U) ? 1U : bank);
	}
	if ((offset == GPSET0) || (offset == (GPSET0 + 4U))) {
		bank = (offset - GPSET0) / 4U;
		g->set[bank] |= value;
		return update_outputs(g, bank);
	}
	if ((offset == GPCLR0) || (offset == (GPCLR0 + 4U))) {
		bank = (offset - GPCLR0) / 4U;
		g->set[bank] &= ~value;
		return update_outputs(g, bank);
	}
	if ((offset == GPEDS0) || (offset == (GPEDS0 + 4U))) {
		g->detected[(offset - GPEDS0) / 4U] &= ~value;
		update_irqs(g);
	} else if ((offset >= GPREN0) && (offset <= GPAFEN1)) {
		write_event_enable(g, (offset - GPREN0) / 4U, value);
	} else if (!g->is_bcm2711 && (offset >= GPPUD) && (offset <= GPPUDCLK1)) {
		g->pud[(offset - GPPUD) / 4U] = value;
	} else if (offset >= GPIO_PUP_PDN_CNTRL_REG0) {
		g->pull[(offset - GPIO_PUP_PDN_CNTRL_REG0) / 4U] = value;
	}
	return 0;
}

/* The offset of an aligned word of this controller; FALSE: it is not one. */
static std_bool word_offset(const Bcm2835Gpio *g, uint64 address, uint32 size, uint32 *offset)
{
	uint32 end = g->is_bcm2711 ? REGISTERS_BCM2711 : REGISTERS_BCM2835;

	if ((address < g->base) || (address >= (g->base + end)) || (size != 4U) || ((address & 3U) != 0U)) {
		return FALSE;
	}
	*offset = (uint32)(address - g->base);
	return TRUE;
}

static sint32 gpio_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Bcm2835Gpio *g = instance;
	uint32 offset;

	if (!word_offset(g, address, size, &offset)) {
		return -1;
	}
	*value = register_read(g, offset);
	return 0;
}

static sint32 gpio_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Gpio *g = instance;
	uint32 offset;

	if (!word_offset(g, address, size, &offset)) {
		return -1;
	}
	return register_write(g, offset, (uint32)value);
}

static const AthrillDeviceMmioOps gpio_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), gpio_mmio_read, gpio_mmio_write
};

/* The level on a line changed. */
static void line_driven(void *context, std_bool level)
{
	const Pin *pin = context;
	uint32 bank = pin->pin / PINS_PER_BANK;
	uint32 bit = 1U << (pin->pin % PINS_PER_BANK);
	Bcm2835Gpio *g = pin->gpio;
	uint32 before;
	uint32 after;

	if (level == (((g->driven[bank] & bit) != 0U) ? TRUE : FALSE)) {
		return;
	}
	before = read_levels(g, bank);
	g->driven[bank] ^= bit;
	if (g->irq_count == 0U) {
		return;
	}
	after = read_levels(g, bank);		/* of an output it is the same as before */
	g->detected[bank] |= (after & ~before & (g->events[RISING + bank] | g->events[RISING_ASYNC + bank])) |
		(before & ~after & (g->events[FALLING + bank] | g->events[FALLING_ASYNC + bank]));
	update_irqs(g);
}

/* A peripheral changed its signal: the pin follows if it has that function. */
static void signal_changed(void *context, std_bool level)
{
	Signal *signal = context;
	Bcm2835Gpio *g = signal->gpio;

	signal->level = level;
	if (pin_function(g, signal->pin) == signal->function) {
		(void)g->resources->publish_gpio_outputs(g->resource_context, &g->lines[signal->pin], 1U, level ? 1U : 0U);
		if (g->irq_count != 0U) {
			update_irqs(g);
		}
	}
}

/* The node's signals of other models; none without the properties */
static sint32 connect_signals(Bcm2835Gpio *g)
{
	const AthrillDeviceNodeOps *ops = g->node->ops;
	uint32 pin;
	uint32 i;

	for (i = 0U; (ops->get_u32 != NULL) &&
	     (ops->get_u32(g->node->context, "athrill,alternate-pins", 2U * i, &pin) == 0); i++) {
		AthrillDeviceGpioLine line;
		Signal *signal = &g->signals[i % SIGNALS_MAX];

		if ((i >= SIGNALS_MAX) || (pin >= g->pin_count) ||
		    (ops->get_u32(g->node->context, "athrill,alternate-pins", (2U * i) + 1U, &signal->function) != 0) ||
		    (g->resources->get_gpio(g->resource_context, "athrill,alternate-gpios", i, &line) != 0) ||
		    (g->resources->watch_gpio(g->resource_context, line, signal_changed, signal) != 0)) {
			fprintf(stderr, "%s: athrill,alternate-pins and athrill,alternate-gpios do not fit together\n", g->node->path);
			return -1;
		}
		signal->gpio = g;
		signal->pin = pin;
		g->signal_count = i + 1U;
	}
	return 0;
}

static sint32 gpio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	Bcm2835Gpio *g;
	uint64 size;
	uint32 pin;

	if ((node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	g = calloc(1U, sizeof(*g));
	if (g == NULL) {
		return -1;
	}
	g->node = node;
	g->target_ops = args->target_ops;
	g->target = args->target;
	g->is_bcm2711 = (strcmp(node->matched_compatible, "brcm,bcm2711-gpio") == 0);
	g->pin_count = g->is_bcm2711 ? PINS_MAX : PINS_BCM2835;
	if ((node->ops->get_reg(node->context, 0U, &g->base, &size) != 0) ||
	    (size < (g->is_bcm2711 ? REGISTERS_BCM2711 : REGISTERS_BCM2835))) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(g);
		return -1;
	}
	for (pin = 0U; pin < PINS_MAX; pin++) {
		g->pins[pin].gpio = g;
		g->pins[pin].pin = pin;
	}
	*instance = g;
	return 0;
}

static sint32 gpio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Gpio *g = instance;
	const AthrillDeviceResourceOps *resources = args->resources;
	uint32 pin;

	g->resources = resources;
	g->resource_context = args->context;
	for (pin = 0U; pin < g->pin_count; pin++) {
		AthrillDeviceSpecifier spec;

		memset(&spec, 0, sizeof(spec));
		spec.provider = g->node->id;
		spec.provider_path = g->node->path;
		spec.provider_compatible = g->node->matched_compatible;
		spec.cell_count = 2U;
		spec.cells[0] = pin;
		if ((resources->gpio_resolve(args->context, &spec, &g->lines[pin]) != 0) ||
		    (resources->gpio_subscribe(args->context, g->lines[pin], line_driven, &g->pins[pin]) != 0)) {
			return -1;
		}
	}
	while ((g->irq_count < INTERRUPTS) && (g->target_ops != NULL) && (g->target_ops->irq_set != NULL) &&
	       (resources->get_interrupt != NULL) &&
	       (resources->get_interrupt(args->context, NULL, g->irq_count, &g->irqs[g->irq_count]) == 0)) {
		g->irq_count++;
	}
	return connect_signals(g);
}

/*
 * The levels that others drive stay: they may have come before. The runtime forgets at a reset what it told of the
 * signals, and tells only those that are high.
 */
static sint32 gpio_reset(void *instance)
{
	Bcm2835Gpio *g = instance;
	uint32 i;

	memset(g->fsel, 0, sizeof(g->fsel));
	memset(g->set, 0, sizeof(g->set));
	memset(g->events, 0, sizeof(g->events));
	memset(g->detected, 0, sizeof(g->detected));
	memset(g->pud, 0, sizeof(g->pud));
	memcpy(g->pull, pull_reset, sizeof(g->pull));
	for (i = 0U; i < g->signal_count; i++) {
		g->signals[i].level = FALSE;
	}
	update_irqs(g);
	return 0;
}

static sint32 gpio_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void gpio_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Gpio *g = instance;
	uint32 i;

	for (i = 0U; i < FSEL_REGISTERS; i++) {
		ATHRILL_STATE_U32(io, g, fsel[i], UINT32_MAX);
	}
	for (i = 0U; i < BANKS; i++) {
		ATHRILL_STATE_U32(io, g, set[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, driven[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, g, detected[i], UINT32_MAX);
	}
	for (i = 0U; i < EVENT_REGISTERS; i++) {
		ATHRILL_STATE_U32(io, g, events[i], UINT32_MAX);
	}
	for (i = 0U; i < g->irq_count; i++) {
		ATHRILL_STATE_BOOL(io, g, irq_levels[i]);
	}
	for (i = 0U; i < (sizeof(g->pud) / sizeof(g->pud[0])); i++) {
		ATHRILL_STATE_U32(io, g, pud[i], UINT32_MAX);
	}
	for (i = 0U; i < PULL_REGISTERS; i++) {
		ATHRILL_STATE_U32(io, g, pull[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, g, told_events);
	for (i = 0U; i < g->signal_count; i++) {
		ATHRILL_STATE_BOOL(io, g, signals[i].level);
	}
}

static const AthrillDeviceStateOps gpio_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-gpio", 1, NULL, gpio_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-gpio", "1", NULL,
	gpio_create, free, &gpio_mmio, NULL, NULL, NULL,
	gpio_connect, gpio_reset, gpio_tick, NULL, NULL, &gpio_state
};
