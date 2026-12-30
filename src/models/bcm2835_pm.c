/*
 * The BCM2835 family's power manager (brcm,bcm2835-pm), as far as it ends a
 * computer: the watchdog, by which Linux restarts a Raspberry Pi and switches
 * it off. The registers are those that Raspberry Pi's drivers use.
 *
 *   RSTC 0x1C   bits 4 and 5: 2 when the watchdog resets the chip
 *   RSTS 0x20   bits 0, 2, 4, 6, 8 and 10: the partition to start from; with all
 *               of them, 63, the firmware does not start the computer again
 *   WDOG 0x24   bits 0 to 19: what is left, in counts of 1/65536 s
 *
 * A write counts only with the password, 0x5A in the highest byte, which reads 0.
 * The other registers, for the power of the chip's parts, keep what is written.
 *
 * When the time is over the target is asked for a reset, with the reason 0, or 1
 * for a computer that stays off.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REGISTERS 0x114U
#define RSTC 0x1CU
#define RSTS 0x20U
#define WDOG 0x24U
#define PASSWORD_MASK 0xFF000000U
#define PASSWORD 0x5A000000U
#define RSTC_RESET 0x00000102U
#define WRCFG_MASK 0x30U
#define WRCFG_FULL_RESET 0x20U
#define PARTITION_MASK 0x555U
#define TIME_MASK 0xFFFFFU
#define COUNTS_A_SECOND 65536U

#define REASON_RESTART 0U
#define REASON_OFF 1U

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint64 base;
	AthrillClockRate rate;
	uint32 registers[REGISTERS / 4U];
	std_bool runs;
	uint64 deadline;		/* a clock */
} Bcm2835Pm;

static uint64 clocks_of(const Bcm2835Pm *p, uint32 counts)
{
	return athrill_clocks_of_counts(p->rate, counts, COUNTS_A_SECOND);
}

/* What is left of the time; the register has it while the watchdog does not run. */
static uint32 counts_left(const Bcm2835Pm *p)
{
	uint32 counts = p->registers[WDOG / 4U] & TIME_MASK;
	uint64 now = p->target_ops->time_now(p->target);
	uint64 rest = 0U;

	if (!p->runs) {
		return counts;
	}
	if (now >= p->deadline) {
		return 0U;
	}
	/* Rounded up, so that it reads 0 only at the end */
	counts = (uint32)athrill_counts_of_clocks_rest(p->rate, p->deadline - now, COUNTS_A_SECOND, &rest);
	return counts + ((rest != 0U) ? 1U : 0U);
}

static void start(Bcm2835Pm *p)
{
	p->runs = TRUE;
	p->deadline = p->target_ops->time_now(p->target) + clocks_of(p, p->registers[WDOG / 4U] & TIME_MASK);
}

static std_bool is_register(const Bcm2835Pm *p, uint64 address, uint32 size)
{
	return ((size == 4U) && (address >= p->base) && ((address - p->base) < REGISTERS) && ((address % 4U) == 0U)) ? TRUE : FALSE;
}

static sint32 pm_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Bcm2835Pm *p = instance;
	uint32 offset;

	if (!is_register(p, address, size)) {
		return -1;
	}
	offset = (uint32)(address - p->base);
	*result = (offset == WDOG) ? counts_left(p) : p->registers[offset / 4U];
	return 0;
}

static sint32 pm_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Pm *p = instance;
	uint32 offset;

	if (!is_register(p, address, size)) {
		return -1;
	}
	if (((uint32)value & PASSWORD_MASK) != PASSWORD) {
		return 0;
	}
	offset = (uint32)(address - p->base);
	p->registers[offset / 4U] = (uint32)value & ~PASSWORD_MASK;
	if ((p->registers[RSTC / 4U] & WRCFG_MASK) != WRCFG_FULL_RESET) {
		p->runs = FALSE;
	} else if ((offset == WDOG) || ((offset == RSTC) && !p->runs)) {
		start(p);
	}
	if ((offset == WDOG) || (offset == RSTC)) {
		p->target_ops->end_batch(p->target);		/* so that tick() sees the new time */
	}
	return 0;
}

static const AthrillDeviceMmioOps pm_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), pm_read, pm_write
};

static void time_is_over(Bcm2835Pm *p)
{
	const AthrillDeviceTargetOps *ops = p->target_ops;
	std_bool off = ((p->registers[RSTS / 4U] & PARTITION_MASK) == PARTITION_MASK) ? TRUE : FALSE;

	p->runs = FALSE;
	if ((ops->abi_minor < 23U) || (ops->request_system_reset == NULL)) {
		fprintf(stderr, "WARNING: %s: the watchdog's time is over, and this Athrill cannot reset the machine\n", p->node->path);
		return;
	}
	ops->request_system_reset(p->target, off ? REASON_OFF : REASON_RESTART);
}

static sint32 pm_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Bcm2835Pm *p = instance;

	if (p->runs && (clock >= p->deadline)) {
		time_is_over(p);
	}
	result->can_skip = TRUE;
	result->next_event_interval = p->runs ? (p->deadline - clock) : ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static sint32 pm_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	const AthrillDeviceNode *node = args->node;
	uint64 size = 0U;
	Bcm2835Pm *p;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->time_frequency_hz == NULL) || (ops->end_batch == NULL)) {
		return -1;
	}
	p = calloc(1U, sizeof(*p));
	if (p == NULL) {
		return -1;
	}
	p->node = node;
	p->target_ops = ops;
	p->target = args->target;
	p->rate.hz = ops->time_frequency_hz(args->target);
	if ((p->rate.hz == 0U) || (node->ops->get_reg(node->context, 0U, &p->base, &size) != 0) || (size < REGISTERS)) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(p);
		return -1;
	}
	*instance = p;
	return 0;
}

static void pm_destroy(void *instance)
{
	free(instance);
}

static sint32 pm_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	(void)instance;
	(void)args;
	return 0;
}

static sint32 pm_reset(void *instance)
{
	Bcm2835Pm *p = instance;

	memset(p->registers, 0, sizeof(p->registers));
	p->registers[RSTC / 4U] = RSTC_RESET;
	p->runs = FALSE;
	return 0;
}

static void pm_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Pm *p = instance;
	uint32 i;

	for (i = 0U; i < (REGISTERS / 4U); i++) {
		ATHRILL_STATE_U32(io, p, registers[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, p, runs);
	ATHRILL_STATE_U64(io, p, deadline);
}

static const AthrillDeviceStateOps pm_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-pm", 1, NULL, pm_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_pm_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-pm", "1", NULL,
	pm_create, pm_destroy, &pm_mmio, NULL, NULL, NULL,
	pm_connect, pm_reset, pm_tick, NULL, NULL, &pm_state
};
