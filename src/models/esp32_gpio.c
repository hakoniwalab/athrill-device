/* GPIO matrix and IO MUX. See docs/design/state/esp32-gpio.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum {
	PINS = 49, SIGNALS = 256, CONNECTIONS = 32,
	OUT = 0x04, ENABLE = 0x20, STRAP = 0x38, IN = 0x3c, STATUS = 0x44,
	CPU_INT = 0x5c, NMI_INT = 0x60, PIN = 0x74, STATUS_NEXT = 0x14c,
	IN_SEL = 0x154, OUT_SEL = 0x554
};

enum {
	BT, SDIO, CLOCK_GATE, DATE, SD_CG, SD_MISC, SD_VERSION, PIN_CTRL, MUX_DATE,
	SD_FIRST, KEPT = SD_FIRST + 8
};

#define PIN_MASK 0x3ff9fU
#define WPD 0x80U
#define WPU 0x100U
#define IE 0x200U

typedef struct {
	uint32 pins[2], mask[2];
	uint32 banks, pin_count, signal_count, simple, channels;
	uint32 pin_ctrl, pin_ctrl_mask, date, mux_date, sd_version;
	uint8 straps[6];
	uint64 f0, ie_up, ie_down, ie_only, up_only, drive3;
} Chip;

static const Chip c3 = {
	.pins = {0x003fffffU}, .mask = {0x03ffffffU},
	.banks = 1, .pin_count = 22, .signal_count = 128, .simple = 128, .channels = 4,
	.pin_ctrl = 0x7ff, .pin_ctrl_mask = 0xfff,
	.date = 0x2006130, .mux_date = 0x2006050, .sd_version = 0x2006230,
	.straps = {2, PINS, 8, 9, PINS, PINS},
	.f0 = 0xc0f0f, .ie_up = 0x13f240, .ie_only = 0x5bc, .up_only = 0x200000, .drive3 = 0xc0000
};

static const Chip s3 = {
	.pins = {0xfc3fffffU, 0x1ffffU}, .mask = {UINT32_MAX, 0x003fffffU},
	.banks = 2, .pin_count = 49, .signal_count = 256, .simple = 256, .channels = 8,
	.pin_ctrl = 0x2000, .pin_ctrl_mask = 0xffff,
	.date = 0x1907040, .mux_date = 0x1907160, .sd_version = 0x1802260,
	.straps = {PINS, PINS, 46, 0, 45, 3},
	.f0 = 0x607e003fffffULL, .ie_up = 0x1081fc000001ULL, .ie_down = 0x600000000000ULL,
	.ie_only = 0x1877e00067e0eULL, .up_only = 0x80000000000ULL, .drive3 = 0x180000
};

struct Esp32Gpio;

typedef struct {
	struct Esp32Gpio *gpio;
	uint32 number;
} Input;

typedef struct Esp32Gpio {
	const Chip *chip;
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base[2];
	AthrillDeviceGpioLine lines[PINS];
	AthrillDeviceIrqLine irqs[2];
	uint32 irq_count, connections;
	uint32 routes[2][2];
	Input pins[PINS], signals[CONNECTIONS];

	uint32 out[2], enable[2], status[2], level[2];
	uint32 pin[PINS], kept[KEPT], strap;
	uint8 in_sel[SIGNALS], outside[PINS];
	uint16 out_sel[PINS], mux[PINS];
	std_bool signal[CONNECTIONS], irq[2], open;
} Esp32Gpio;

static uint32 bit(uint32 p)
{
	return 1U << (p % 32U);
}

static std_bool present(const Chip *chip, uint32 p)
{
	return (chip->pins[p / 32U] & bit(p)) != 0;
}

static uint32 selection(const Esp32Gpio *g, uint32 p)
{
	return g->out_sel[p] & (2U * g->chip->simple - 1U);
}

static std_bool level(const Esp32Gpio *g, uint32 p)
{
	uint32 function = (g->mux[p] >> 12) & 7U;
	uint32 simple = g->chip->simple;
	uint32 sel = selection(g, p);
	uint32 flags = g->out_sel[p] / (2U * simple);
	std_bool enabled = (g->enable[p / 32U] & bit(p)) != 0;
	std_bool data = (g->out[p / 32U] & bit(p)) != 0;
	std_bool fallback = g->outside[p] ? g->outside[p] == 2U : (g->mux[p] & WPU) != 0;

	if (function == 1U || (function == 0U && (g->chip->f0 & (1ULL << p)))) {
		if (sel != simple) {
			uint32 j = 0;

			while (j < g->connections && g->signals[j].number != sel) {
				j++;
			}
			if (j == g->connections) {
				return fallback;
			}
			data = g->signal[j];
			enabled = !(flags & 2U) || enabled;
		}
		data ^= flags & 1U;
		enabled ^= flags >> 2;
		if (enabled && (!(g->pin[p] & 4U) || !data)) {
			return data;
		}
	}
	return fallback;
}

static std_bool input(const Esp32Gpio *g, uint32 p)
{
	return (g->mux[p] & IE) && (g->level[p / 32U] & bit(p));
}

static uint32 type(const Esp32Gpio *g, uint32 p)
{
	return (g->pin[p] >> 7) & 7U;
}

static std_bool want(const Esp32Gpio *g, uint32 p)
{
	return (type(g, p) == 4U && !input(g, p)) || (type(g, p) == 5U && input(g, p));
}

static uint32 straps(const Esp32Gpio *g)
{
	uint32 result = 0;

	for (uint32 i = 0; i < 6; i++) {
		uint32 p = g->chip->straps[i];

		if (p != PINS && (g->level[p / 32U] & bit(p))) {
			result |= 1U << i;
		}
	}
	return result;
}

/* Keep the two interrupt enables in bank form so a bit write need only sample its own pins. */
static void route(Esp32Gpio *g, uint32 p)
{
	uint32 bank = p / 32U;

	for (uint32 i = 0; i < 2; i++) {
		if (present(g->chip, p) && (g->pin[p] & (1U << (13U + i)))) {
			g->routes[i][bank] |= bit(p);
		} else {
			g->routes[i][bank] &= ~bit(p);
		}
	}
}

static uint32 pending(const Esp32Gpio *g, uint32 bank, uint32 line)
{
	return g->status[bank] & g->routes[line][bank];
}

static std_bool asserted(const Esp32Gpio *g, uint32 line)
{
	return pending(g, 0, line) || (g->chip->banks == 2U && pending(g, 1, line));
}

static std_bool tell_irq(Esp32Gpio *g)
{
	std_bool changed = FALSE;

	for (uint32 i = 0; i < g->irq_count; i++) {
		std_bool high = asserted(g, i);

		if (high != g->irq[i]) {
			g->irq[i] = high;
			(void)g->target_ops->irq_set(g->target, g->irqs[i], high);
			changed = TRUE;
		}
	}
	return changed;
}

static sint32 publish(Esp32Gpio *g, uint32 bank, uint32 bits)
{
	AthrillDeviceGpioLine lines[32];
	uint32 count = 0;
	uint32 levels = 0;

	while (bits) {
		uint32 i = __builtin_ctz(bits);

		lines[count] = g->lines[bank * 32U + i];
		levels |= ((g->level[bank] >> i) & 1U) << count;
		count++;
		bits &= bits - 1U;
	}
	return count ? g->resources->publish_gpio_outputs(g->context, lines, count, levels) : 0;
}

/* Only a changed pin can acquire a new level request or have its latch cleared. */
static uint32 settle(Esp32Gpio *g, uint32 bank, uint32 bits, uint32 ie_changed)
{
	uint32 before = g->level[bank];

	bits &= g->chip->pins[bank];
	while (bits) {
		uint32 p = 32U * bank + __builtin_ctz(bits);
		std_bool old = (before & bit(p)) && (((g->mux[p] & IE) != 0) ^ ((ie_changed & bit(p)) != 0));

		if (level(g, p)) {
			g->level[bank] |= bit(p);
		} else {
			g->level[bank] &= ~bit(p);
		}
		if (want(g, p) || (old != input(g, p) &&
		    (type(g, p) == 3U || type(g, p) == (old ? 2U : 1U)))) {
			g->status[bank] |= bit(p);
		}
		bits &= bits - 1U;
	}
	return before ^ g->level[bank];
}

static uint32 inputs(const Esp32Gpio *g, uint32 bank)
{
	uint32 result = 0;
	uint32 bits = g->level[bank];

	while (bits) {
		uint32 p = 32U * bank + __builtin_ctz(bits);

		if (input(g, p)) {
			result |= bit(p);
		}
		bits &= bits - 1U;
	}
	return result;
}

/* A listener can drive another pin here. Recheck the lines after it returns. */
static sint32 finish(Esp32Gpio *g, const uint32 changed[2], std_bool write)
{
	sint32 result = 0;

	if (g->open) {
		g->strap = straps(g);
	}
	for (uint32 b = 0; b < g->chip->banks; b++) {
		if (publish(g, b, changed[b]) != 0) {
			result = -1;
		}
	}
	if (tell_irq(g) && write) {
		g->target_ops->end_batch(g->target);
	}
	return result;
}

static void driven(void *context, std_bool high)
{
	Input *pin = context;
	Esp32Gpio *g = pin->gpio;
	uint32 p = pin->number;
	uint32 bank = p / 32U;
	uint32 changed[2] = {0};

	g->outside[p] = high ? 2U : 1U;
	settle(g, bank, bit(p), 0);
	/* The runtime put the outside drive on the line even under an output. */
	changed[bank] = bit(p);
	(void)finish(g, changed, FALSE);
}

static void signal_changed(void *context, std_bool high)
{
	Input *signal = context;
	Esp32Gpio *g = signal->gpio;
	uint32 changed[2] = {0};

	g->signal[signal - g->signals] = high;
	for (uint32 p = 0; p < g->chip->pin_count; p++) {
		if (present(g->chip, p) && selection(g, p) == signal->number) {
			changed[p / 32U] |= bit(p);
		}
	}
	for (uint32 b = 0; b < g->chip->banks; b++) {
		changed[b] = settle(g, b, changed[b], 0);
	}
	(void)finish(g, changed, FALSE);
}

static uint32 kept_index(const Chip *chip, std_bool mux, uint32 offset)
{
	if (mux) {
		if (offset == 0) {
			return PIN_CTRL;
		}
		return offset == 0xfc ? MUX_DATE : KEPT;
	}
	switch (offset) {
	case 0x00:
		return BT;
	case 0x1c:
		return SDIO;
	case 0x62c:
		return CLOCK_GATE;
	case 0x6fc:
		return DATE;
	case 0xf20:
		return SD_CG;
	case 0xf24:
		return SD_MISC;
	case 0xf28:
		return SD_VERSION;
	default:
		if (offset >= 0xf00 && offset < 0xf00 + 4U * chip->channels) {
			return SD_FIRST + (offset - 0xf00) / 4U;
		}
		return KEPT;
	}
}

static uint32 kept_mask(const Chip *chip, uint32 index)
{
	static const uint32 masks[] = {
		UINT32_MAX, 0xff, 1, 0xfffffff, 0x80000000, 0xc0000000, 0xfffffff, 0, 0xfffffff
	};

	if (index == PIN_CTRL) {
		return chip->pin_ctrl_mask;
	}
	return index < SD_FIRST ? masks[index] : 0xffff;
}

static uint32 *bank_word(Esp32Gpio *g, uint32 offset, uint32 *bank, uint32 *alias)
{
	uint32 *word;
	uint32 relative;

	if (offset >= OUT && offset < 0x1c) {
		word = g->out;
		relative = offset - OUT;
	} else if (offset >= ENABLE && offset < STRAP) {
		word = g->enable;
		relative = offset - ENABLE;
	} else if (offset >= STATUS && offset < CPU_INT) {
		word = g->status;
		relative = offset - STATUS;
	} else {
		return NULL;
	}
	*bank = relative / 12U;
	*alias = relative % 12U;
	return *bank < g->chip->banks ? &word[*bank] : NULL;
}

static uint32 read_word(Esp32Gpio *g, std_bool mux, uint32 offset)
{
	const Chip *chip = g->chip;
	uint32 index = kept_index(chip, mux, offset);
	uint32 bank, alias;

	if (index != KEPT) {
		return g->kept[index];
	}
	if (mux) {
		uint32 p = offset / 4U - 1U;

		return p < chip->pin_count && present(chip, p) ? g->mux[p] : 0;
	}
	uint32 *word = bank_word(g, offset, &bank, &alias);

	if (word) {
		return alias ? 0 : *word;
	}
	if (offset == STRAP) {
		return g->strap;
	}
	for (bank = 0; bank < chip->banks; bank++) {
		if (offset == IN + 4U * bank) {
			return inputs(g, bank);
		}
		if (offset == CPU_INT + 12U * bank || offset == NMI_INT + 12U * bank) {
			return pending(g, bank, offset == NMI_INT + 12U * bank);
		}
		if (offset == STATUS_NEXT + 4U * bank) {
			uint32 result = 0;

			for (uint32 p = 32U * bank; p < 32U * (bank + 1U); p++) {
				if (present(chip, p) && want(g, p)) {
					result |= bit(p);
				}
			}
			return result;
		}
	}
	if (offset >= PIN && offset < PIN + 4U * chip->pin_count) {
		return g->pin[(offset - PIN) / 4U];
	}
	if (offset >= IN_SEL && offset < IN_SEL + 4U * chip->signal_count) {
		return g->in_sel[(offset - IN_SEL) / 4U];
	}
	if (offset >= OUT_SEL && offset < OUT_SEL + 4U * chip->pin_count) {
		return g->out_sel[(offset - OUT_SEL) / 4U];
	}
	return 0;
}

static sint32 write_bank(Esp32Gpio *g, uint32 *word, uint32 bank, uint32 alias, uint32 value)
{
	uint32 old = *word;
	uint32 changed[2] = {0};

	value &= g->chip->mask[bank];
	if (alias == 4U) {
		*word |= value;
	} else if (alias == 8U) {
		*word &= ~value;
	} else {
		*word = value;
	}
	if (*word == old) {
		return 0;
	}
	changed[bank] = settle(g, bank, old ^ *word, 0);
	return finish(g, changed, TRUE);
}

static sint32 write_word(Esp32Gpio *g, std_bool mux, uint32 offset, uint32 value)
{
	const Chip *chip = g->chip;
	uint32 index = kept_index(chip, mux, offset);
	uint32 bank, alias, p;
	uint32 ie_changed = 0;
	uint32 changed[2] = {0};

	if (index != KEPT) {
		g->kept[index] = value & kept_mask(chip, index);
		return 0;
	}
	if (mux) {
		p = offset / 4U - 1U;
		if (p >= chip->pin_count || !present(chip, p)) {
			return 0;
		}
		if ((g->mux[p] ^ value) & IE) {
			ie_changed = bit(p);
		}
		g->mux[p] = (uint16)value;
	} else {
		uint32 *word = bank_word(g, offset, &bank, &alias);

		if (word) {
			return write_bank(g, word, bank, alias, value);
		}
		if (offset >= PIN && offset < PIN + 4U * chip->pin_count) {
			p = (offset - PIN) / 4U;
			g->pin[p] = value & PIN_MASK;
			route(g, p);
		} else if (offset >= OUT_SEL && offset < OUT_SEL + 4U * chip->pin_count) {
			p = (offset - OUT_SEL) / 4U;
			g->out_sel[p] = value & (16U * chip->simple - 1U);
		} else {
			if (offset >= IN_SEL && offset < IN_SEL + 4U * chip->signal_count) {
				g->in_sel[(offset - IN_SEL) / 4U] = value & (chip->signal_count - 1U);
			}
			return 0;
		}
	}
	bank = p / 32U;
	changed[bank] = settle(g, bank, bit(p), ie_changed);
	return finish(g, changed, TRUE);
}

static sint32 decode(Esp32Gpio *g, uint64 address, uint32 size, std_bool *mux, uint32 *offset)
{
	if (size != 4U || (address & 3U)) {
		return -1;
	}
	if (address - g->base[0] < 0x1000U) {
		*mux = FALSE;
	} else if (address - g->base[1] < 0x100U) {
		*mux = TRUE;
	} else {
		return -1;
	}
	*offset = (uint32)(address - g->base[*mux]);
	g->open = FALSE;
	return 0;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32Gpio *g = instance;
	std_bool mux;
	uint32 offset;

	if (decode(g, address, size, &mux, &offset) != 0) {
		return -1;
	}
	*value = read_word(g, mux, offset);
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32Gpio *g = instance;
	std_bool mux;
	uint32 offset;

	if (decode(g, address, size, &mux, &offset) != 0) {
		return -1;
	}
	return write_word(g, mux, offset, (uint32)value);
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *chip)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const void *data;
	uint32 length, cells;
	uint64 base[2], size, extra;

	if (!args->target_ops || !args->target_ops->irq_set || !args->target_ops->end_batch ||
	    !ops->get_property || !ops->get_u32 || !ops->get_reg ||
	    ops->get_property(node->context, "#gpio-cells", &data, &length) != 0 || length != 4U ||
	    ops->get_u32(node->context, "#gpio-cells", 0, &cells) != 0 || cells != 2U ||
	    ops->get_reg(node->context, 0, &base[0], &size) != 0 || size != 0x1000U ||
	    ops->get_reg(node->context, 1, &base[1], &size) != 0 || size != 0x100U ||
	    ops->get_reg(node->context, 2, &extra, &size) == 0 || ((base[0] | base[1]) & 3U)) {
		return -1;
	}
	Esp32Gpio *g = calloc(1, sizeof(*g));

	if (!g) {
		return -1;
	}
	g->chip = chip;
	g->node = node;
	g->target_ops = args->target_ops;
	g->target = args->target;
	g->base[0] = base[0];
	g->base[1] = base[1];
	*instance = g;
	return 0;
}

static sint32 create_c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &c3);
}

static sint32 create_s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &s3);
}

static sint32 connect_signals(Esp32Gpio *g)
{
	const AthrillDeviceNode *node = g->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const char *numbers = "athrill,output-signals";
	const char *gpios = "athrill,output-gpios";
	const void *data;
	uint32 length, gpio_length;
	std_bool has_numbers = ops->get_property(node->context, numbers, &data, &length) == 0;
	std_bool has_gpios = ops->get_property(node->context, gpios, &data, &gpio_length) == 0;
	AthrillDeviceGpioLine line;

	if (!has_numbers && !has_gpios) {
		return 0;
	}
	if (!has_numbers || !has_gpios || !length || length % 4U || length / 4U > CONNECTIONS ||
	    !gpio_length || !g->resources->get_gpio || !g->resources->watch_gpio) {
		return -1;
	}
	g->connections = length / 4U;
	for (uint32 j = 0; j < g->connections; j++) {
		Input *signal = &g->signals[j];

		signal->gpio = g;
		if (ops->get_u32(node->context, numbers, j, &signal->number) != 0 ||
		    signal->number >= g->chip->signal_count ||
		    g->resources->get_gpio(g->context, gpios, j, &line) != 0) {
			return -1;
		}
		for (uint32 i = 0; i < j; i++) {
			if (g->signals[i].number == signal->number) {
				return -1;
			}
		}
		if (g->resources->watch_gpio(g->context, line, signal_changed, signal) != 0) {
			return -1;
		}
	}
	return g->resources->get_gpio(g->context, gpios, g->connections, &line) == 0 ? -1 : 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Esp32Gpio *g = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceSpecifier spec = {
		.provider = g->node->id, .provider_path = g->node->path,
		.provider_compatible = g->node->matched_compatible, .cell_count = 2
	};
	AthrillDeviceIrqLine extra;

	if (!ops->get_interrupt || !ops->gpio_resolve || !ops->gpio_subscribe || !ops->publish_gpio_outputs) {
		return -1;
	}
	g->resources = ops;
	g->context = args->context;
	if (ops->get_interrupt(g->context, NULL, 0, &g->irqs[0]) != 0) {
		return -1;
	}
	g->irq_count = 1;
	if (g->chip->banks == 2U && ops->get_interrupt(g->context, NULL, 1, &g->irqs[1]) == 0) {
		g->irq_count++;
	}
	if (ops->get_interrupt(g->context, NULL, g->irq_count, &extra) == 0) {
		return -1;
	}
	for (uint32 p = 0; p < g->chip->pin_count; p++) {
		if (!present(g->chip, p)) {
			continue;
		}
		spec.cells[0] = p;
		g->pins[p] = (Input){g, p};
		if (ops->gpio_resolve(g->context, &spec, &g->lines[p]) != 0 ||
		    ops->gpio_subscribe(g->context, g->lines[p], driven, &g->pins[p]) != 0) {
			return -1;
		}
	}
	return connect_signals(g);
}

static uint16 reset_mux(const Chip *chip, uint32 p)
{
	uint64 mask = 1ULL << p;
	uint16 value = (chip->drive3 & mask) ? 0xc00 : 0x800;

	if ((chip->ie_up | chip->ie_down | chip->ie_only) & mask) {
		value |= IE;
	}
	if ((chip->ie_up | chip->up_only) & mask) {
		value |= WPU;
	}
	if (chip->ie_down & mask) {
		value |= WPD;
	}
	return value;
}

static sint32 reset(void *instance)
{
	Esp32Gpio *g = instance;
	const Chip *chip = g->chip;

	memset(g->out, 0, sizeof(g->out));
	memset(g->enable, 0, sizeof(g->enable));
	memset(g->status, 0, sizeof(g->status));
	memset(g->pin, 0, sizeof(g->pin));
	memset(g->routes, 0, sizeof(g->routes));
	memset(g->in_sel, 0, sizeof(g->in_sel));
	memset(g->kept, 0, sizeof(g->kept));
	g->kept[CLOCK_GATE] = 1;
	g->kept[DATE] = chip->date;
	g->kept[SD_VERSION] = chip->sd_version;
	g->kept[PIN_CTRL] = chip->pin_ctrl;
	g->kept[MUX_DATE] = chip->mux_date;
	for (uint32 i = 0; i < chip->channels; i++) {
		g->kept[SD_FIRST + i] = 0xff00;
	}
	g->open = TRUE;
	for (uint32 p = 0; p < chip->pin_count; p++) {
		g->out_sel[p] = chip->simple;
		if (present(chip, p)) {
			g->mux[p] = reset_mux(chip, p);
		}
	}
	for (uint32 b = 0; b < chip->banks; b++) {
		settle(g, b, chip->pins[b], 0);
	}
	return finish(g, chip->pins, FALSE);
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

static void validate(const Esp32Gpio *g, const AthrillStateIo *io)
{
	const Chip *chip = g->chip;

	for (uint32 b = 0; b < chip->banks; b++) {
		if (g->level[b] & ~chip->pins[b]) {
			io->refuse(io->context, "level outside GPIO pins");
		}
	}
	for (uint32 p = 0; p < chip->pin_count; p++) {
		if (g->pin[p] & ~PIN_MASK) {
			io->refuse(io->context, "reserved GPIO pin bits");
		}
		if (!present(chip, p)) {
			continue;
		}
		if (level(g, p) != ((g->level[p / 32U] & bit(p)) != 0)) {
			io->refuse(io->context, "GPIO level disagrees with its drivers");
		}
		if (want(g, p) && !(g->status[p / 32U] & bit(p))) {
			io->refuse(io->context, "missing GPIO level interrupt");
		}
	}
	if (g->open && g->strap != straps(g)) {
		io->refuse(io->context, "GPIO straps disagree with pins");
	}
	for (uint32 i = 0; i < g->irq_count; i++) {
		if (g->irq[i] != asserted(g, i)) {
			io->refuse(io->context, "GPIO interrupt disagrees with status");
		}
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32Gpio *g = instance;
	const Chip *chip = g->chip;
	Esp32Gpio saved = *g;

	for (uint32 b = 0; b < chip->banks; b++) {
		saved.out[b] = ATHRILL_STATE_U32(io, g, out[b], chip->mask[b]);
		saved.enable[b] = ATHRILL_STATE_U32(io, g, enable[b], chip->mask[b]);
		saved.status[b] = ATHRILL_STATE_U32(io, g, status[b], chip->mask[b]);
		saved.level[b] = ATHRILL_STATE_U32(io, g, level[b], chip->pins[b]);
	}
	for (uint32 p = 0; p < chip->pin_count; p++) {
		saved.pin[p] = ATHRILL_STATE_U32(io, g, pin[p], PIN_MASK);
		route(&saved, p);
		saved.out_sel[p] = ATHRILL_STATE_U16(io, g, out_sel[p], 16U * chip->simple - 1U);
		if (present(chip, p)) {
			saved.mux[p] = ATHRILL_STATE_U16(io, g, mux[p], UINT16_MAX);
			saved.outside[p] = ATHRILL_STATE_U8(io, g, outside[p], 2U);
		}
	}
	for (uint32 s = 0; s < chip->signal_count; s++) {
		saved.in_sel[s] = ATHRILL_STATE_U8(io, g, in_sel[s], chip->signal_count - 1U);
	}
	for (uint32 i = 0; i < SD_FIRST + chip->channels; i++) {
		uint32 mask = kept_mask(chip, i);

		saved.kept[i] = ATHRILL_STATE_U32(io, g, kept[i], mask);
		if (saved.kept[i] & ~mask) {
			io->refuse(io->context, "reserved GPIO register bits");
		}
	}
	for (uint32 j = 0; j < g->connections; j++) {
		saved.signal[j] = ATHRILL_STATE_BOOL(io, g, signal[j]);
	}
	uint32 strap_mask = 0;

	for (uint32 i = 0; i < 6; i++) {
		if (chip->straps[i] != PINS) {
			strap_mask |= 1U << i;
		}
	}
	saved.strap = ATHRILL_STATE_U32(io, g, strap, strap_mask);
	if (saved.strap & ~strap_mask) {
		io->refuse(io->context, "reserved GPIO strap bits");
	}
	for (uint32 i = 0; i < g->irq_count; i++) {
		saved.irq[i] = ATHRILL_STATE_BOOL(io, g, irq[i]);
	}
	saved.open = ATHRILL_STATE_BOOL(io, g, open);
	validate(&saved, io);
	if (io->mode == ATHRILL_STATE_LOAD) {
		memcpy(g->routes, saved.routes, sizeof(g->routes));
	}
}

static const AthrillDeviceStateOps state_c3 = {
	ATHRILL_STATE_ABI, sizeof(state_c3), "espressif,esp32c3-gpio", 1, NULL, fields, NULL, NULL
};

static const AthrillDeviceStateOps state_s3 = {
	ATHRILL_STATE_ABI, sizeof(state_s3), "espressif,esp32s3-gpio", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-gpio", "1", NULL,
	create_c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_c3
};

const AthrillDeviceModelOps athrill_device_esp32s3_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-gpio", "1", NULL,
	create_s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state_s3
};
