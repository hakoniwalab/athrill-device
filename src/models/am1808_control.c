/* AM1808 start-up registers, SPRUH82C 7.3, 8.2, 8.6 and 10.2, 10.5.
 * SPDX-License-Identifier: MIT
 */
#include "am1808_pwm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum { PSC, PLL, SYSCFG } ControlKind;

typedef struct {
	Am1808Device device;
	ControlKind kind;
	unsigned unit;
	uint32 enabled;
	uint32 registers[0xa80 / 4];
	std_bool first_key, unlocked, warned, kick_disabled;
	Am1808Pwm *pwm[5];
	unsigned pwm_count;
} Control;

int am1808_syscfg_attach(void *syscfg, Am1808Pwm *p)
{
	Control *c = syscfg;
	if (c->pwm_count >= sizeof(c->pwm) / sizeof(c->pwm[0])) {
		return -1;
	}
	c->pwm[c->pwm_count++] = p;
	return 0;
}

static void update_pwm(Control *c)
{
	for (unsigned i = 0; i < c->pwm_count; i++) {
		am1808_pwm_syscfg(c->pwm[i], c->registers);
	}
}

static void module_transition(Control *c, unsigned module)
{
	uint32 control = c->registers[0xa00 / 4 + module];
	uint32 state = control & 7U;
	uint32 status = 0xa00U | state;
	if (state >= 2) {
		status |= 0x400;
	}
	if (state == 1 || state == 3) {
		status |= 0x1000;
	}
	if (c->unit == 0 && module == 14) {
		status |= control & 0x100;
	}
	c->registers[0x800 / 4 + module] = status;
}

static void reset_psc(Control *c)
{
	uint32 *r = c->registers;
	r[0] = 0x44825a00;
	r[0x200 / 4] = r[0x204 / 4] = 0x301;
	r[0x300 / 4] = r[0x304 / 4] = 0x1ff101;
	for (unsigned i = 0; i < (c->unit ? 32U : 16U); i++) {
		r[0xa00 / 4 + i] = (c->enabled & (1U << i)) ? 3 : 0;
		if (!c->unit && i == 14) {
			r[0xa00 / 4 + i] |= 0x100;
		}
		module_transition(c, i);
	}
}

static void write_psc(Control *c, uint32 offset, uint32 value)
{
	if (offset == 0x120) {
		for (unsigned i = 0; i < (c->unit ? 32U : 16U); i++) {
			unsigned domain = c->unit && i == 31;
			if (value & (1U << domain)) {
				module_transition(c, i);
			}
		}
	} else if (offset == 0x300 || offset == 0x304) {
		c->registers[offset / 4] = value;
	} else if (offset >= 0xa00 && offset < (c->unit ? 0xa80U : 0xa40U)) {
		uint32 mask = offset == 0xa38 && !c->unit ? 0x80000707U : 0x80000007U;
		c->registers[offset / 4] = value & mask;
	}
}

static const uint32 dividers[] = { 0x118, 0x11c, 0x120, 0x160, 0x164, 0x168, 0x16c };

static void pll_status(Control *c)
{
	uint32 *r = c->registers;
	r[0x13c / 4] = 4;
	r[0x144 / 4] = 0;
	r[0x14c / 4] = r[0x148 / 4] & (c->unit ? 2U : 3U);
	r[0x150 / 4] = 0;
	for (unsigned i = 0; i < (c->unit ? 3U : 7U); i++) {
		if (r[dividers[i] / 4] & 0x8000) {
			r[0x150 / 4] |= 1U << i;
		}
	}
}

static void reset_pll(Control *c)
{
	uint32 *r = c->registers;
	r[0] = c->unit ? 0x44814400 : 0x44813c00;
	r[0x100 / 4] = 0x72;
	r[0x104 / 4] = 0x14;
	r[0x110 / 4] = 0x13;
	r[0x114 / 4] = c->unit ? 0 : 0x8000;
	r[0x118 / 4] = c->unit ? 0 : 0x8000;
	r[0x11c / 4] = c->unit ? 1 : 0x8001;
	r[0x120 / 4] = c->unit ? 2 : 0x8002;
	r[0x124 / 4] = 0x8000;
	r[0x128 / 4] = 0x8001;
	r[0x140 / 4] = c->unit ? 7 : 127;
	r[0x148 / 4] = c->unit ? 0 : 3;
	if (!c->unit) {
		r[0x160 / 4] = 0x8003;
		r[0x164 / 4] = 0x8002;
		r[0x168 / 4] = 0x8000;
		r[0x16c / 4] = 0x8005;
	}
	pll_status(c);
}

static void write_pll(Control *c, uint32 offset, uint32 value)
{
	uint32 *r = c->registers;
	if (offset == 0x138) {
		if (value & 1U) {
			pll_status(c);
		}
		return;
	}
	if (offset == 0x100 || offset == 0x104 || offset == 0x110 ||
	    (offset == 0x114 && !c->unit) || (offset >= 0x118 && offset <= 0x128) ||
	    offset == 0x140 || offset == 0x148 || (!c->unit && offset >= 0x160 && offset <= 0x16c) ||
	    (!c->unit && offset == 0xe8)) {
		if (!c->unit && !c->warned && r[offset / 4] != value &&
		    (offset == 0x110 || offset == 0x114 || offset == 0x128 || offset == 0x168)) {
			fprintf(stderr, "AM1808 PLL0: clock programming leaves the target frequency fixed\n");
			c->warned = TRUE;
		}
		for (unsigned i = 0; i < (c->unit ? 3U : 7U); i++) {
			if (offset == dividers[i] && ((r[offset / 4] ^ value) & 31U)) {
				r[0x144 / 4] |= 1U << i;
			}
		}
		r[offset / 4] = value;
		if (offset == 0x148) {
			r[0x14c / 4] = value & (c->unit ? 2U : 3U);
		}
	}
}

static void reset_syscfg(Control *c)
{
	uint32 *r = c->registers;
	if (c->unit) {
		r[0] = 0x77;
		r[2] = 0xffff;
		r[3] = r[5] = UINT32_MAX;
		r[4] = 0xc3ffffff;
		r[6] = 1;
		return;
	}
	c->first_key = c->unlocked = FALSE;
	r[0] = 0x4e840102;
	r[0x18 / 4] = 0x1b7d102f;
	r[0x24 / 4] = 4;
	r[0x184 / 4] = 0xef00;
	r[0x188 / 4] = 0xff00;
	r[0x18c / 4] = 0xff00;
	update_pwm(c);
}

/* SPRUH82C 10.2.2. Revision 2 and later disable the kicker. */
static void write_syscfg(Control *c, uint32 offset, uint32 value)
{
	if (c->unit) {
		if (offset == 0) {
			value &= ~0x8000U;
			if ((value & 0x2040U) == 0x2000U) {
				value |= 0x8000;
			}
		}
		if (offset <= 0x18) {
			c->registers[offset / 4] = value;
		}
		return;
	}
	if (c->kick_disabled && (offset == 0x38 || offset == 0x3c)) {
		return;
	}
	if (offset == 0x38) {
		c->registers[offset / 4] = value;
		c->first_key = value == 0x83e70b13;
		c->unlocked = c->unlocked && c->first_key;
	} else if (offset == 0x3c) {
		c->registers[offset / 4] = value;
		c->unlocked = (c->first_key || c->unlocked) && value == 0x95a4f1e0;
		c->first_key = FALSE;
	} else if ((c->unlocked || c->kick_disabled) && offset >= 0xe0 && offset <= 0x18c) {
		if (offset == 0x184) {
			value &= ~0x30000U;
			if (!(value & 0x8400U)) {
				value |= 0x20000;
			}
		}
		c->registers[offset / 4] = value;
	}
}

static sint32 control_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Control *c = calloc(1, sizeof(*c));
	if (!c) {
		return -1;
	}
	const AthrillDeviceNode *node = args->node;
	const char *name = node->matched_compatible;
	c->unit = name[strlen(name) - 1] == '1';
	if (strstr(name, "psc")) {
		c->kind = PSC;
		c->enabled = c->unit ? 0xff000000U : 0x1cc0U;
		uint32 module;
		for (unsigned i = 0; node->ops->get_u32 &&
		     node->ops->get_u32(node->context, "athrill,enabled-modules", i, &module) == 0; i++) {
			if (module >= (c->unit ? 32U : 16U)) {
				free(c);
				return -1;
			}
			c->enabled |= 1U << module;
		}
	} else if (strstr(name, "pll")) {
		c->kind = PLL;
	} else {
		c->kind = SYSCFG;
		const void *data;
		uint32 length;
		c->kick_disabled = !c->unit && node->ops->get_property &&
			node->ops->get_property(node->context, "athrill,kick-disabled", &data, &length) == 0;
	}
	uint32 size = c->kind == PSC ? 0xa80 : c->kind == PLL ? 0x1f8 : c->unit ? 0x1c : 0x190;
	if (am1808_init(&c->device, args, size) != 0) {
		free(c);
		return -1;
	}
	*instance = c;
	return 0;
}

static sint32 control_reset(void *instance)
{
	Control *c = instance;
	memset(c->registers, 0, sizeof(c->registers));
	switch (c->kind) {
	case PSC:
		reset_psc(c);
		break;
	case PLL:
		reset_pll(c);
		break;
	case SYSCFG:
		reset_syscfg(c);
		break;
	}
	return 0;
}

static sint32 control_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Control *c = instance;
	if (!value || !am1808_access(&c->device, address, size, 0x1000)) {
		return -1;
	}
	uint64 offset = address - c->device.base;
	*value = offset < sizeof(c->registers) ? am1808_extract(c->registers[offset / 4], address, size) : 0;
	return 0;
}

static sint32 control_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Control *c = instance;
	if (!am1808_access(&c->device, address, size, 0x1000)) {
		return -1;
	}
	uint32 offset = (uint32)(address - c->device.base) & ~3U;
	if (offset < sizeof(c->registers)) {
		uint32 word = am1808_merge(c->registers[offset / 4], address, size, (uint32)value);
		switch (c->kind) {
		case PSC:
			write_psc(c, offset, word);
			break;
		case PLL:
			write_pll(c, offset, word);
			break;
		case SYSCFG: {
			uint32 previous = c->registers[offset / 4];
			write_syscfg(c, offset, word);
			if (previous != c->registers[offset / 4] &&
			    ((offset >= 0x120 && offset < 0x170) || offset == 0x180)) {
				update_pwm(c);
			}
			break;
		}
		}
	}
	return 0;
}

static sint32 control_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Control *c = instance;
	if (c->kind == PSC) {
		AthrillDeviceIrqLine line;
		/* The PSC completes transitions synchronously and leaves this line idle. */
		if (args->resources->get_interrupt(args->context, NULL, 0, &line) == 0) {
			c->device.target_ops->irq_set(c->device.target, line, FALSE);
		}
	}
	return 0;
}

static sint32 control_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void control_fields(void *instance, const AthrillStateIo *io)
{
	Control *c = instance;

	for (unsigned i = 0; i < sizeof(c->registers) / sizeof(c->registers[0]); i++) {
		ATHRILL_STATE_U32(io, c, registers[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, c, first_key);
	ATHRILL_STATE_BOOL(io, c, unlocked);
	ATHRILL_STATE_BOOL(io, c, warned);
}

static const AthrillDeviceStateOps control_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da850-psc0", 1, NULL, control_fields, NULL, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), control_read, control_write
};

const AthrillDeviceModelOps athrill_device_am1808_control_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-control", "1", NULL,
	control_create, free, &mmio, NULL, NULL, NULL, control_connect, control_reset, control_tick, NULL, NULL,
	&control_state
};
