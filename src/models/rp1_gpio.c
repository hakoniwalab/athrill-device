/*
 * RP1 Peripherals, chapters 2.4, 3.1 and 3.3. Bank sizes and RIO offsets
 * also follow OpenBSD sys/arch/arm64/dev/rpigpio.c (ISC).
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdlib.h>
#include <string.h>

#define BANKS 3U
#define PINS 54U
#define BANK_SIZE 0x4000U
#define WINDOW_SIZE (BANKS * BANK_SIZE)
#define IO_BANK 0U
#define SYS_RIO 1U
#define PADS 2U
#define INTR 0x100U
#define INTE 0x104U
#define PCIE 2U
#define IRQRESET (1U << 28)
#define CTRL_MASK 0xCFF3FFFFU
#define FUNC_RIO 5U
#define SIGNALS_MAX 16U
#define OD 0x80U
#define IE 0x40U
#define PUE 8U
#define PDE 4U
#define PULLS (PUE | PDE)
#define FLOATING 0U
#define LOW 1U
#define HIGH 2U

static const uint32 first[] = { 0U, 28U, 34U, PINS };

struct Rp1Gpio;

typedef struct {
	struct Rp1Gpio *gpio;
	uint32 bank;
	uint32 bit;
	uint32 number;
	uint32 ctrl;
	uint8 pad;
	uint8 edges;
	uint8 outside;
	std_bool level;
} Pin;

typedef struct {
	struct Rp1Gpio *gpio;
	uint32 pin;
	uint32 function;
	std_bool level;
} Signal;

typedef struct Rp1Gpio {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base[3];
	AthrillDeviceGpioLine lines[PINS];
	AthrillDeviceIrqLine irqs[BANKS];
	Pin pins[PINS];
	uint32 signal_count;
	Signal signals[SIGNALS_MAX];
	uint32 out[BANKS];
	uint32 oe[BANKS];
	uint32 voltage[BANKS];
	uint32 inte[3U * BANKS];
	uint32 intf[3U * BANKS];
} Rp1Gpio;

static uint32 width(uint32 bank)
{
	return first[bank + 1U] - first[bank];
}

static uint32 override(uint32 ctrl, uint32 shift, uint32 value)
{
	switch ((ctrl >> shift) & 3U) {
	case 0U:
		return value;
	case 1U:
		return value ^ 1U;
	case 2U:
		return 0U;
	default:
		return 1U;
	}
}

/* The two pairs of peripheral and pad signals occupy the same bits in STATUS. */
static uint32 outputs(const Pin *p, uint32 out, uint32 oe, const Signal *signals)
{
	std_bool rio = (p->ctrl & 31U) == FUNC_RIO;
	uint32 data = rio && (out & p->bit);
	uint32 enable = rio && (oe & p->bit);

	if (!rio) {
		for (uint32 i = 0U; i < p->gpio->signal_count; i++) {
			if (signals[i].pin == p->number && signals[i].function == (p->ctrl & 31U)) {
				data = signals[i].level;
				enable = 1U;
				break;
			}
		}
	}
	return (data << 8) | (override(p->ctrl, 12U, data) << 9) |
		(enable << 12) | (override(p->ctrl, 14U, enable) << 13);
}

static std_bool pin_level(const Pin *p, uint32 out, uint32 oe, const Signal *alternate)
{
	uint32 signals = outputs(p, out, oe, alternate);

	if ((signals & (1U << 13)) && !(p->pad & OD)) {
		return (signals >> 9) & 1U;
	}
	if (p->outside != FLOATING) {
		return p->outside == HIGH;
	}
	if ((p->pad & PULLS) == PULLS) {
		return p->level;
	}
	return (p->pad & PULLS) == PUE;
}

static uint32 filtered(const Pin *p)
{
	return (p->pad & IE) && p->level;
}

static uint32 status(const Rp1Gpio *g, const Pin *p)
{
	uint32 input = filtered(p);
	/* With no filter delay, the filtered edges and debounced levels repeat the plain events. */
	uint32 events = p->edges | (4U << input);
	uint32 result = (events << 20) | (events << 24);
	uint32 combined = (result & p->ctrl) != 0U;

	return result | (combined << 28) | (override(p->ctrl, 30U, combined) << 29) |
		(override(p->ctrl, 16U, input) << 19) | (input << 18) | (input << 17) |
		outputs(p, g->out[p->bank], g->oe[p->bank], g->signals);
}

static uint32 intr(const Rp1Gpio *g, uint32 bank)
{
	uint32 bits = 0U;

	for (uint32 i = first[bank]; i < first[bank + 1U]; i++) {
		const Pin *p = &g->pins[i];

		if (status(g, p) & (1U << 29)) {
			bits |= p->bit;
		}
	}
	return bits;
}

static uint32 ints(const Rp1Gpio *g, uint32 bank, uint32 dest)
{
	uint32 index = 3U * bank + dest;

	return (intr(g, bank) & g->inte[index]) | g->intf[index];
}

static void update_irq(Rp1Gpio *g, uint32 bank, std_bool before)
{
	std_bool level = ints(g, bank, PCIE) != 0U;

	if (level != before) {
		(void)g->target_ops->irq_set(g->target, g->irqs[bank], level);
	}
}

static uint32 inputs(const Rp1Gpio *g, uint32 bank)
{
	uint32 bits = 0U;

	for (uint32 i = first[bank]; i < first[bank + 1U]; i++) {
		const Pin *p = &g->pins[i];

		if (override(p->ctrl, 16U, filtered(p))) {
			bits |= p->bit;
		}
	}
	return bits;
}

static uint32 read_io(const Rp1Gpio *g, uint32 bank, uint32 offset)
{
	if (offset < 8U * width(bank)) {
		const Pin *p = &g->pins[first[bank] + offset / 8U];

		return (offset & 4U) ? p->ctrl : status(g, p);
	}
	if (offset == INTR) {
		return intr(g, bank);
	}
	if (offset >= INTE && offset < INTE + 36U) {
		uint32 word = (offset - INTE) / 4U;
		uint32 index = 3U * bank + word / 3U;

		switch (word % 3U) {
		case 0U:
			return g->inte[index];
		case 1U:
			return g->intf[index];
		default:
			return ints(g, bank, word / 3U);
		}
	}
	return 0U;
}

static uint32 read_word(const Rp1Gpio *g, uint32 window, uint32 bank, uint32 offset)
{
	if (window == IO_BANK) {
		return read_io(g, bank, offset);
	}
	if (window == SYS_RIO) {
		switch (offset) {
		case 0U:
			return g->out[bank];
		case 4U:
			return g->oe[bank];
		case 8U:
		case 12U:
			return inputs(g, bank);
		default:
			return 0U;
		}
	}
	if (offset == 0U) {
		return g->voltage[bank];
	}
	if (offset <= 4U * width(bank)) {
		return g->pins[first[bank] + offset / 4U - 1U].pad;
	}
	return 0U;
}

static uint32 modify(uint32 old, uint32 alias, uint32 value)
{
	switch (alias) {
	case 0x1000U:
		return old ^ value;
	case 0x2000U:
		return old | value;
	case 0x3000U:
		return old & ~value;
	default:
		return value;
	}
}

/* Latch changes of the filtered input, including those caused by IE itself. */
static void sample(Pin *p, uint32 before)
{
	Rp1Gpio *g = p->gpio;

	p->level = pin_level(p, g->out[p->bank], g->oe[p->bank], g->signals);
	if (filtered(p) != before) {
		p->edges |= 1U << filtered(p);
	}
}

static sint32 publish(Rp1Gpio *g, uint32 pin)
{
	return g->resources->publish_gpio_outputs(g->context, &g->lines[pin], 1U, g->pins[pin].level);
}

static sint32 write_pin(Rp1Gpio *g, uint32 pin, uint32 window, uint32 alias, uint32 value)
{
	Pin *p = &g->pins[pin];
	uint32 input = filtered(p);
	std_bool level = p->level;

	if (window == IO_BANK) {
		if (alias != 0x3000U && (value & IRQRESET)) {
			p->edges = 0U;
		}
		p->ctrl = modify(p->ctrl, alias, value) & CTRL_MASK;
	} else {
		p->pad = (uint8)modify(p->pad, alias, value);
	}
	sample(p, input);
	return level == p->level ? 0 : publish(g, pin);
}

static sint32 write_rio(Rp1Gpio *g, uint32 bank, uint32 offset, uint32 alias, uint32 value)
{
	uint32 *word = offset == 0U ? &g->out[bank] : &g->oe[bank];
	uint32 changed = *word ^ modify(*word, alias, value);
	uint32 levels = 0U;
	uint32 count = 0U;
	AthrillDeviceGpioLine lines[28];

	*word ^= changed;
	/* Finish the whole word before a listener can read the other pins. */
	for (uint32 i = first[bank]; i < first[bank + 1U]; i++) {
		Pin *p = &g->pins[i];
		std_bool before = p->level;

		if (changed & p->bit) {
			sample(p, filtered(p));
			if (p->level != before) {
				lines[count] = g->lines[i];
				levels |= (uint32)p->level << count;
				count++;
			}
		}
	}
	return count == 0U ? 0 : g->resources->publish_gpio_outputs(g->context, lines, count, levels);
}

static sint32 write_word(Rp1Gpio *g, uint32 window, uint32 bank, uint32 offset, uint32 alias, uint32 value)
{
	uint32 mask = (1U << width(bank)) - 1U;

	if (window == PADS) {
		if (offset == 0U) {
			g->voltage[bank] = modify(g->voltage[bank], alias, value) & 1U;
		} else if (offset <= 4U * width(bank)) {
			return write_pin(g, first[bank] + offset / 4U - 1U, window, alias, value);
		}
	} else if (window == SYS_RIO) {
		if (offset <= 4U) {
			return write_rio(g, bank, offset, alias, value & mask);
		}
	} else if (offset < 8U * width(bank) && (offset & 4U)) {
		return write_pin(g, first[bank] + offset / 8U, window, alias, value);
	} else if (offset >= INTE && offset < INTE + 36U) {
		uint32 word = (offset - INTE) / 4U;
		uint32 index = 3U * bank + word / 3U;
		uint32 *reg = word % 3U == 0U ? &g->inte[index] : &g->intf[index];

		if (word % 3U != 2U) {
			*reg = modify(*reg, alias, value) & mask;
		}
	}
	return 0;
}

static sint32 decode(const Rp1Gpio *g, uint64 address, uint32 size, uint32 *window, uint32 *offset)
{
	if (size != 4U || (address & 3U)) {
		return -1;
	}
	for (uint32 i = 0U; i < 3U; i++) {
		if (address - g->base[i] < WINDOW_SIZE) {
			*window = i;
			*offset = (uint32)(address - g->base[i]);
			return 0;
		}
	}
	return -1;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Rp1Gpio *g = instance;
	uint32 window, offset;

	if (decode(g, address, size, &window, &offset) != 0) {
		return -1;
	}
	*value = read_word(g, window, offset / BANK_SIZE, offset & 0xFFFU);
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Rp1Gpio *g = instance;
	uint32 window, offset, bank;
	std_bool before;
	sint32 result;

	if (decode(g, address, size, &window, &offset) != 0) {
		return -1;
	}
	bank = offset / BANK_SIZE;
	before = ints(g, bank, PCIE) != 0U;
	result = write_word(g, window, bank, offset & 0xFFFU, offset & 0x3000U, (uint32)value);
	update_irq(g, bank, before);
	return result;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static void line_driven(void *context, std_bool level)
{
	Pin *p = context;
	Rp1Gpio *g = p->gpio;
	uint8 outside = level ? HIGH : LOW;
	std_bool before;

	if (p->outside == outside && p->level == level) {
		return;
	}
	before = ints(g, p->bank, PCIE) != 0U;
	p->outside = outside;
	sample(p, filtered(p));
	/* The runtime put the outside level on the line, even under a driving pad. */
	(void)publish(g, (uint32)(p - g->pins));
	update_irq(g, p->bank, before);
}

static void signal_changed(void *context, std_bool level)
{
	Signal *signal = context;
	Rp1Gpio *g = signal->gpio;
	Pin *p = &g->pins[signal->pin];
	std_bool before;
	std_bool previous = p->level;

	signal->level = level;
	if ((p->ctrl & 31U) != signal->function) {
		return;
	}
	before = ints(g, p->bank, PCIE) != 0U;
	sample(p, filtered(p));
	if (p->level != previous) {
		(void)publish(g, signal->pin);
	}
	update_irq(g, p->bank, before);
}

static sint32 connect_signals(Rp1Gpio *g)
{
	const AthrillDeviceNode *node = g->node;
	const AthrillDeviceResourceOps *ops = g->resources;
	AthrillDeviceGpioLine line;
	uint32 pin;

	for (uint32 i = 0U; node->ops->get_u32(node->context, "athrill,alternate-pins", 2U * i, &pin) == 0; i++) {
		Signal *signal;

		if (i >= SIGNALS_MAX || pin >= PINS || !ops->get_gpio || !ops->watch_gpio) {
			return -1;
		}
		signal = &g->signals[i];
		signal->gpio = g;
		signal->pin = pin;
		if (node->ops->get_u32(node->context, "athrill,alternate-pins", 2U * i + 1U, &signal->function) != 0 ||
		    signal->function > 8U || signal->function == FUNC_RIO ||
		    ops->get_gpio(g->context, "athrill,alternate-gpios", i, &line) != 0) {
			return -1;
		}
		for (uint32 j = 0U; j < i; j++) {
			if (g->signals[j].pin == pin && g->signals[j].function == signal->function) {
				return -1;
			}
		}
		g->signal_count = i + 1U;
		if (ops->watch_gpio(g->context, line, signal_changed, signal) != 0) {
			return -1;
		}
	}
	if (ops->get_gpio && ops->get_gpio(g->context, "athrill,alternate-gpios", g->signal_count, &line) == 0) {
		return -1;
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	Rp1Gpio *g;
	uint32 cells;

	if (ops->struct_size < sizeof(*ops) || !ops->get_reg || !ops->get_u32 ||
	    ops->get_u32(node->context, "#gpio-cells", 0U, &cells) != 0 || cells != 2U) {
		return -1;
	}
	g = calloc(1U, sizeof(*g));
	if (!g) {
		return -1;
	}
	g->node = node;
	g->target_ops = args->target_ops;
	g->target = args->target;
	for (uint32 i = 0U; i < 3U; i++) {
		uint64 size;

		if (ops->get_reg(node->context, i, &g->base[i], &size) != 0 ||
		    size != WINDOW_SIZE || (g->base[i] & 3U)) {
			free(g);
			return -1;
		}
	}
	*instance = g;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Rp1Gpio *g = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceSpecifier spec = {
		.provider = g->node->id, .provider_path = g->node->path,
		.provider_compatible = g->node->matched_compatible, .cell_count = 2U
	};

	if (!g->target_ops || !g->target_ops->irq_set || !ops->get_interrupt ||
	    !ops->gpio_resolve || !ops->gpio_subscribe || !ops->publish_gpio_outputs) {
		return -1;
	}
	g->resources = ops;
	g->context = args->context;
	for (uint32 bank = 0U; bank < BANKS; bank++) {
		if (ops->get_interrupt(g->context, NULL, bank, &g->irqs[bank]) != 0) {
			return -1;
		}
		for (uint32 i = first[bank]; i < first[bank + 1U]; i++) {
			Pin *p = &g->pins[i];

			p->gpio = g;
			p->bank = bank;
			p->number = i;
			p->bit = 1U << (i - first[bank]);
			spec.cells[0] = i;
			if (ops->gpio_resolve(g->context, &spec, &g->lines[i]) != 0 ||
			    ops->gpio_subscribe(g->context, g->lines[i], line_driven, p) != 0) {
				return -1;
			}
		}
	}
	return connect_signals(g);
}

static sint32 reset(void *instance)
{
	Rp1Gpio *g = instance;

	for (uint32 i = 0U; i < g->signal_count; i++) {
		g->signals[i].level = FALSE;
	}

	for (uint32 bank = 0U; bank < BANKS; bank++) {
		std_bool before = ints(g, bank, PCIE) != 0U;
		uint32 levels = 0U;

		g->out[bank] = 0U;
		g->oe[bank] = 0U;
		g->voltage[bank] = 0U;
		for (uint32 j = 3U * bank; j < 3U * bank + 3U; j++) {
			g->inte[j] = 0U;
			g->intf[j] = 0U;
		}
		for (uint32 i = first[bank]; i < first[bank + 1U]; i++) {
			Pin *p = &g->pins[i];

			p->ctrl = 0x9FU;
			p->pad = 0x92U | (i < 9U ? PUE : PDE);
			p->edges = 0U;
			p->level = pin_level(p, 0U, 0U, g->signals);
			if (p->level) {
				levels |= p->bit;
			}
		}
		update_irq(g, bank, before);
		/* Reset also clears the runtime's record of what each watcher saw. */
		if (g->resources->publish_gpio_outputs(g->context, &g->lines[first[bank]], width(bank), levels) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Rp1Gpio *g = instance;
	Signal signals[SIGNALS_MAX];

	/* Check the incoming pin levels against the incoming signals, even on CHECK. */
	for (uint32 i = 0U; i < g->signal_count; i++) {
		signals[i] = g->signals[i];
		signals[i].level = ATHRILL_STATE_BOOL(io, g, signals[i].level);
	}

	for (uint32 bank = 0U; bank < BANKS; bank++) {
		uint32 mask = (1U << width(bank)) - 1U;
		uint32 out = ATHRILL_STATE_U32(io, g, out[bank], mask);
		uint32 oe = ATHRILL_STATE_U32(io, g, oe[bank], mask);

		ATHRILL_STATE_U32(io, g, voltage[bank], 1U);
		for (uint32 j = 3U * bank; j < 3U * bank + 3U; j++) {
			ATHRILL_STATE_U32(io, g, inte[j], mask);
			ATHRILL_STATE_U32(io, g, intf[j], mask);
		}
		for (uint32 i = first[bank]; i < first[bank + 1U]; i++) {
			Pin p = g->pins[i];

			p.ctrl = ATHRILL_STATE_U32(io, g, pins[i].ctrl, CTRL_MASK);
			p.pad = ATHRILL_STATE_U8(io, g, pins[i].pad, UINT8_MAX);
			ATHRILL_STATE_U8(io, g, pins[i].edges, 3U);
			p.outside = ATHRILL_STATE_U8(io, g, pins[i].outside, HIGH);
			p.level = ATHRILL_STATE_BOOL(io, g, pins[i].level);
			if (p.ctrl & ~CTRL_MASK) {
				io->refuse(io->context, "invalid GPIO control bits");
			}
			if (p.level != pin_level(&p, out, oe, signals)) {
				io->refuse(io->context, "GPIO level disagrees with its drivers");
			}
		}
	}
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "raspberrypi,rp1-gpio", 2, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_rp1_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "rp1-gpio", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
