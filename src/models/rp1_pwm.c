/* RP1 Peripherals, chapters 2.4 and 3.4. The four outputs are GPIO lines 0 to 3.
 * SPDX-License-Identifier: MIT
 */
#include "mark_space.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHANNELS 4U
#define GLOBAL_CTRL 0x00U
#define FIFO_CTRL 0x04U
#define COMMON_RANGE 0x08U
#define COMMON_DUTY 0x0CU
#define DUTY_FIFO 0x10U
#define CHANNEL_BASE 0x14U
#define STRIDE 0x10U
#define INTE 0x58U
#define INTF 0x5CU
#define REGISTERS 0x64U

#define SET_UPDATE (1U << 31)
#define ENABLES 0xFU
#define FIFO_MASK 0x801FF820U
#define CTRL_MASK 0xFFFFF1FFU
#define IRQ_MASK 0x1FFU
#define MODE 7U
#define INVERT 8U
#define BIND 0x10U
#define USEFIFO 0x20U
#define SDM 0x40U
#define UNSUPPORTED (BIND | USEFIFO | SDM)
#define WARN_BIND (1U << 8)
#define WARN_USEFIFO (1U << 9)
#define WARN_SDM (1U << 10)
#define WARN_PHASE (1U << 11)
#define WARN_FIFO (1U << 12)
#define WARN_INTE (1U << 13)
#define WARN_INTF (1U << 14)
#define WARN_MASK 0x7FFCU

typedef struct {
	uint32 ctrl;
	uint32 active;
	uint32 phase;
	MarkSpace wave;
	AthrillDeviceGpioLine line;
} Channel;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
	uint64 size;
	uint32 hz;
	uint32 enables;
	uint32 active_enables;
	uint32 fifo_ctrl;
	uint32 common_range;
	uint32 common_duty;
	uint32 inte;
	uint32 intf;
	uint32 warnings;
	std_bool restored;
	Channel channels[CHANNELS];
} Rp1Pwm;

static std_bool running(uint32 enables, uint32 i, uint32 ctrl)
{
	return (enables & (1U << i)) && (ctrl & (MODE | UNSUPPORTED)) == 1U;
}

static void output(Rp1Pwm *p, uint32 i)
{
	const Channel *c = &p->channels[i];
	uint32 level = running(p->active_enables, i, c->active) && c->wave.high;

	level ^= (c->active & INVERT) != 0U;
	(void)p->resources->publish_gpio_outputs(p->context, &c->line, 1U, level);
}

static void warn(Rp1Pwm *p, uint32 bit, const char *name)
{
	if (!(p->warnings & bit)) {
		p->warnings |= bit;
		fprintf(stderr, "WARNING: %s: %s is not modelled\n", p->node->path, name);
	}
}

static void warn_channel(Rp1Pwm *p, const Channel *c)
{
	uint32 mode = c->active & MODE;

	if (mode > 1U) {
		static const char *const names[] = { NULL, NULL, "MODE 2", "MODE 3", "MODE 4", "MODE 5", "MODE 6", "MODE 7" };

		warn(p, 1U << mode, names[mode]);
	}
	if (c->active & BIND) {
		warn(p, WARN_BIND, "BIND");
	}
	if (c->active & USEFIFO) {
		warn(p, WARN_USEFIFO, "USEFIFO");
	}
	if (c->active & SDM) {
		warn(p, WARN_SDM, "SDM");
	}
	if (c->phase) {
		warn(p, WARN_PHASE, "PHASE");
	}
}

static void update(Rp1Pwm *p, uint64 now)
{
	uint32 before = p->active_enables;

	p->active_enables = p->enables;
	for (uint32 i = 0U; i < CHANNELS; i++) {
		Channel *c = &p->channels[i];
		std_bool was_running = running(before, i, c->active);

		c->active = c->ctrl;
		if (p->active_enables & (1U << i)) {
			warn_channel(p, c);
		}
		if (!was_running && running(p->active_enables, i, c->active)) {
			mark_space_start(&c->wave, now);
		}
		output(p, i);
	}
}

static uint64 advance(Rp1Pwm *p, uint64 now)
{
	AthrillClockRate rate = { p->target_ops->time_frequency_hz(p->target) };
	uint64 next = ATHRILL_DEVICE_NO_EVENT;

	for (uint32 i = 0U; i < CHANNELS; i++) {
		Channel *c = &p->channels[i];

		if (!running(p->active_enables, i, c->active)) {
			continue;
		}
		if (p->restored) {
			mark_space_check_start(&c->wave, rate, p->hz, now);
		}
		while (mark_space_advance(&c->wave, rate, p->hz, now)) {
			output(p, i);
		}
		if (!mark_space_constant(&c->wave)) {
			uint64 interval = mark_space_edge(&c->wave, rate, p->hz) - now;

			if (interval < next) {
				next = interval;
			}
		}
	}
	p->restored = FALSE;
	return next;
}

static void write_channel(Rp1Pwm *p, uint32 offset, uint32 value, uint64 now)
{
	uint32 i = (offset - CHANNEL_BASE) / STRIDE;
	Channel *c = &p->channels[i];

	switch ((offset - CHANNEL_BASE) % STRIDE) {
	case 0U:
		c->ctrl = value & CTRL_MASK;
		return;
	case 4U:
		c->wave.rng = value;
		break;
	case 8U:
		c->phase = value;
		if (value && (p->active_enables & (1U << i))) {
			warn(p, WARN_PHASE, "PHASE");
		}
		return;
	default:
		c->wave.dat = value;
		break;
	}
	if (running(p->active_enables, i, c->active) && mark_space_constant(&c->wave)) {
		mark_space_start(&c->wave, now);
		output(p, i);
	}
}

static void write_register(Rp1Pwm *p, uint32 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case GLOBAL_CTRL:
		p->enables = value & ENABLES;
		if (value & SET_UPDATE) {
			update(p, now);
		}
		break;
	case FIFO_CTRL:
		p->fifo_ctrl = value & FIFO_MASK;
		break;
	case COMMON_RANGE:
		p->common_range = value;
		break;
	case COMMON_DUTY:
		p->common_duty = value;
		break;
	case DUTY_FIFO:
		warn(p, WARN_FIFO, "DUTY_FIFO");
		break;
	case INTE:
		p->inte = value & IRQ_MASK;
		if (p->inte) {
			warn(p, WARN_INTE, "INTE");
		}
		break;
	case INTF:
		p->intf = value & IRQ_MASK;
		if (p->intf) {
			warn(p, WARN_INTF, "INTF");
		}
		break;
	default:
		if (offset >= CHANNEL_BASE && offset < CHANNEL_BASE + CHANNELS * STRIDE) {
			write_channel(p, offset, value, now);
		}
		break;
	}
}

static uint32 read_register(const Rp1Pwm *p, uint32 offset)
{
	if (offset >= CHANNEL_BASE && offset < CHANNEL_BASE + CHANNELS * STRIDE) {
		const Channel *c = &p->channels[(offset - CHANNEL_BASE) / STRIDE];

		switch ((offset - CHANNEL_BASE) % STRIDE) {
		case 0U:
			return c->ctrl;
		case 4U:
			return c->wave.rng;
		case 8U:
			return c->phase;
		default:
			return c->wave.dat;
		}
	}
	switch (offset) {
	case GLOBAL_CTRL:
		return p->enables;
	case FIFO_CTRL:
		return p->fifo_ctrl;
	case COMMON_RANGE:
		return p->common_range;
	case COMMON_DUTY:
		return p->common_duty;
	case INTE:
		return p->inte;
	case INTF:
		return p->intf;
	default:
		return 0U;
	}
}

static std_bool valid(const Rp1Pwm *p, uint64 address, uint32 size)
{
	return size == 4U && !(address & 3U) && address - p->base <= p->size - 4U;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Rp1Pwm *p = instance;

	if (!valid(p, address, size)) {
		return -1;
	}
	*value = address - p->base < REGISTERS ? read_register(p, (uint32)(address - p->base)) : 0U;
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Rp1Pwm *p = instance;
	uint64 now;

	if (!valid(p, address, size)) {
		return -1;
	}
	if (address - p->base >= REGISTERS) {
		return 0;
	}
	now = p->target_ops->time_now(p->target);
	advance(p, now);
	write_register(p, (uint32)(address - p->base), (uint32)value, now);
	if (p->resources->struct_size >= offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(void *) &&
	    p->resources->request_tick) {
		p->resources->request_tick(p->context);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	Rp1Pwm *p;
	uint64 base, size, extra_base, extra_size;
	uint32 hz, cells;

	if (!args->target_ops || !args->target_ops->time_now || !args->target_ops->time_frequency_hz ||
	    ops->struct_size < sizeof(*ops) || !ops->get_reg || !ops->get_u32 ||
	    ops->get_reg(node->context, 0U, &base, &size) != 0 || size < REGISTERS ||
	    ops->get_reg(node->context, 1U, &extra_base, &extra_size) == 0 ||
	    ops->get_u32(node->context, "clock-frequency", 0U, &hz) != 0 || !hz ||
	    ops->get_u32(node->context, "#gpio-cells", 0U, &cells) != 0 || cells != 2U) {
		return -1;
	}
	p = calloc(1U, sizeof(*p));
	if (!p) {
		return -1;
	}
	p->node = node;
	p->target_ops = args->target_ops;
	p->target = args->target;
	p->base = base;
	p->size = size;
	p->hz = hz;
	*instance = p;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Rp1Pwm *p = instance;
	AthrillDeviceSpecifier spec = {
		.provider = p->node->id, .provider_path = p->node->path,
		.provider_compatible = p->node->matched_compatible, .cell_count = 2U
	};

	p->resources = args->resources;
	p->context = args->context;
	if (!p->resources->gpio_resolve || !p->resources->publish_gpio_outputs) {
		return -1;
	}
	for (uint32 i = 0U; i < CHANNELS; i++) {
		spec.cells[0] = i;
		if (p->resources->gpio_resolve(p->context, &spec, &p->channels[i].line) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Rp1Pwm *p = instance;

	p->enables = 0U;
	p->active_enables = 0U;
	p->fifo_ctrl = 0x20000U;
	p->common_range = 0U;
	p->common_duty = 0U;
	p->inte = 0U;
	p->intf = 0U;
	p->restored = FALSE;
	for (uint32 i = 0U; i < CHANNELS; i++) {
		Channel *c = &p->channels[i];

		c->ctrl = 0x100U;
		c->active = 0x100U;
		c->phase = 0U;
		memset(&c->wave, 0, sizeof(c->wave));
		output(p, i);
	}
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	result->next_event_interval = advance(instance, now);
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static void channel_fields(Channel *c, const AthrillStateIo *io, uint32 hz)
{
	uint32 ctrl = ATHRILL_STATE_U32(io, c, ctrl, CTRL_MASK);
	uint32 active = ATHRILL_STATE_U32(io, c, active, CTRL_MASK);
	uint32 period, mark;
	std_bool high;

	ATHRILL_STATE_U32(io, c, phase, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, wave.rng, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, wave.dat, UINT32_MAX);
	period = ATHRILL_STATE_U32(io, c, wave.period, UINT32_MAX);
	mark = ATHRILL_STATE_U32(io, c, wave.mark, UINT32_MAX);
	high = ATHRILL_STATE_BOOL(io, c, wave.high);
	ATHRILL_STATE_U64(io, c, wave.start);
	if (ATHRILL_STATE_U64(io, c, wave.start_fraction) >= hz || ((ctrl | active) & ~CTRL_MASK) ||
	    (high && (!period || !mark)) || (!high && period && mark >= period)) {
		io->refuse(io->context, "invalid PWM channel");
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Rp1Pwm *p = instance;
	uint32 fifo;

	ATHRILL_STATE_U32(io, p, enables, ENABLES);
	ATHRILL_STATE_U32(io, p, active_enables, ENABLES);
	fifo = ATHRILL_STATE_U32(io, p, fifo_ctrl, FIFO_MASK);
	ATHRILL_STATE_U32(io, p, common_range, UINT32_MAX);
	ATHRILL_STATE_U32(io, p, common_duty, UINT32_MAX);
	ATHRILL_STATE_U32(io, p, inte, IRQ_MASK);
	ATHRILL_STATE_U32(io, p, intf, IRQ_MASK);
	if ((fifo & ~FIFO_MASK) || (ATHRILL_STATE_U32(io, p, warnings, WARN_MASK) & ~WARN_MASK)) {
		io->refuse(io->context, "invalid PWM bits");
	}
	for (uint32 i = 0U; i < CHANNELS; i++) {
		channel_fields(&p->channels[i], io, p->hz);
	}
}

static void loaded(void *instance)
{
	Rp1Pwm *p = instance;

	p->restored = TRUE;
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "raspberrypi,rp1-pwm", 1, NULL, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_rp1_pwm_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "rp1-pwm", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
