/*
 * STM32F7/H7 EXTI and SYSCFG models.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "tick_request.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define F7_EXTI_BASE       0x40013c00U
#define F7_SYSCFG_BASE     0x40013800U
#define F7_EXTICR_BASE     0x40013808U
#define F7_GPIO_BASE       0x40020000U
#define H7_EXTI_BASE       0x58000000U
#define H7_SYSCFG_BASE     0x58000400U
#define H7_EXTICR_BASE     0x58000408U
#define H7_GPIO_BASE       0x58020000U
#define GPIO_STRIDE        0x400U
#define GPIO_PORTS         11U
#define GPIO_PINS          16U
#define EXTI_REGS          0xacU
#define EXTICR_SIZE        0x10U
#define SYSCFG_REGS        0x400U
#define LINES_MASK         0x01ffffffU
#define EXTI_IRQS          7U

typedef struct Stm32Exti Stm32Exti;
typedef struct Stm32ExtiFabric Stm32ExtiFabric;
typedef struct {
	Stm32Exti *exti;
	uint32 port;
	uint32 pin;
} Stm32ExtiInput;

struct Stm32ExtiFabric {
	Stm32ExtiFabric **owner;
	uint32 exticr_base;
	uint32 syscfg[SYSCFG_REGS / 4U];
	uint32 references;
	Stm32ExtiFabric *next;
};

typedef struct {
	Stm32ExtiFabric *fabric;
	uint32 base;
} Stm32Syscfg;

struct Stm32Exti {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	Stm32ExtiFabric *fabric;
	uint32 regs[EXTI_REGS / 4U];
	AthrillDeviceIrqLine irqs[EXTI_IRQS];
	Stm32ExtiInput inputs[GPIO_PORTS][GPIO_PINS];
	uint32 exti_base;
	uint32 exticr_base;
	uint32 gpio_base;
	uint32 imr;
	uint32 emr;
	uint32 rtsr;
	uint32 ftsr;
	uint32 swier;
	uint32 pr;
	uint32 mask_bits;		/* of IMR and EMR */
	uint32 imr_reset;
	uint32 asserted;		/* the interrupts whose line is high, a bit each */
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *context;
};

static Stm32ExtiFabric *fabric_acquire(const AthrillDeviceNode *node, uint32 exticr_base)
{
	Stm32ExtiFabric *fabric;
	Stm32ExtiFabric **fabrics = athrill_device_exti_fabrics(node);
	if (fabrics == NULL) {
		return NULL;
	}
	for (fabric = *fabrics; fabric != NULL; fabric = fabric->next) {
		if (fabric->exticr_base == exticr_base) {
			fabric->references++;
			return fabric;
		}
	}
	fabric = calloc(1U, sizeof(*fabric));
	if (fabric != NULL) {
		fabric->owner = fabrics;
		fabric->exticr_base = exticr_base;
		fabric->references = 1U;
		fabric->next = *fabrics;
		*fabrics = fabric;
	}
	return fabric;
}

static void fabric_release(Stm32ExtiFabric *fabric)
{
	Stm32ExtiFabric **at;
	if (fabric == NULL || --fabric->references != 0U) {
		return;
	}
	for (at = fabric->owner; *at != NULL; at = &(*at)->next) {
		if (*at == fabric) {
			*at = fabric->next;
			free(fabric);
			return;
		}
	}
}

static sint32 exti_validate(const AthrillDeviceNode *node, char *error,
	uint32 error_size)
{
	uint32 base;
	if (node->ops->get_u32(node->context, "reg", 0U, &base) != 0 ||
	    (base != F7_EXTI_BASE && base != H7_EXTI_BASE)) {
		if (error != NULL && error_size != 0U) {
			(void)snprintf(error, error_size, "unsupported EXTI register base");
		}
		return -1;
	}
	return 0;
}

static sint32 exti_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Stm32Exti *exti = calloc(1U, sizeof(*exti));
	uint32 base, port, pin;
	if (exti == NULL || args->node->ops->get_u32(args->node->context,
		"reg", 0U, &base) != 0) {
		free(exti);
		return -1;
	}
	exti->target_ops = args->target_ops;
	exti->target = args->target;
	exti->node = args->node;
	exti->exti_base = base;
	if (base == F7_EXTI_BASE) {
		exti->exticr_base = F7_EXTICR_BASE;
		exti->gpio_base = F7_GPIO_BASE;
		exti->imr = 0x00U;
		exti->emr = 0x04U;
		exti->rtsr = 0x08U;
		exti->ftsr = 0x0cU;
		exti->swier = 0x10U;
		exti->pr = 0x14U;
		exti->mask_bits = LINES_MASK;
	} else {
		exti->exticr_base = H7_EXTICR_BASE;
		exti->gpio_base = H7_GPIO_BASE;
		exti->rtsr = 0x00U;
		exti->ftsr = 0x04U;
		exti->swier = 0x08U;
		exti->imr = 0x80U;
		exti->emr = 0x84U;
		exti->pr = 0x88U;
		exti->mask_bits = UINT32_MAX;
		exti->imr_reset = 0xffc00000U;	/* the direct inputs */
	}
	exti->fabric = fabric_acquire(args->node, exti->exticr_base);
	if (exti->fabric == NULL) {
		free(exti);
		return -1;
	}
	for (port = 0U; port < GPIO_PORTS; port++) {
		for (pin = 0U; pin < GPIO_PINS; pin++) {
			exti->inputs[port][pin].exti = exti;
			exti->inputs[port][pin].port = port;
			exti->inputs[port][pin].pin = pin;
		}
	}
	*instance = exti;
	return 0;
}

/* An interrupt is high while an open line of its group is pending. */
static uint32 raised(const Stm32Exti *exti)
{
	static const uint32 groups[EXTI_IRQS] = {0x1U, 0x2U, 0x4U, 0x8U, 0x10U, 0x3e0U, 0xfc00U};
	uint32 live = exti->regs[exti->pr / 4U] & exti->regs[exti->imr / 4U];
	uint32 high = 0U;
	uint32 i;
	for (i = 0U; i < EXTI_IRQS; i++) {
		if ((live & groups[i]) != 0U) {
			high |= 1U << i;
		}
	}
	return high;
}

/* A target may take only the rise, so one that stays high after its handler rises again. */
static void update_irqs(Stm32Exti *exti)
{
	uint32 high = raised(exti);
	uint32 i;
	for (i = 0U; i < EXTI_IRQS; i++) {
		uint32 bit = 1U << i;
		if ((high & bit) != 0U) {
			if ((exti->asserted & bit) == 0U ||
			    !exti->target_ops->irq_is_active(exti->target, exti->irqs[i])) {
				(void)exti->target_ops->irq_set(exti->target, exti->irqs[i], TRUE);
			}
			exti->asserted |= bit;
		} else if ((exti->asserted & bit) != 0U) {
			(void)exti->target_ops->irq_set(exti->target, exti->irqs[i], FALSE);
			exti->asserted &= ~bit;
		}
	}
	if (exti->asserted != 0U) {
		athrill_model_request_tick(exti->resources, exti->context);
	}
}

static void pend(Stm32Exti *exti, uint32 lines)
{
	exti->regs[exti->pr / 4U] |= lines;
	update_irqs(exti);
}

/* The APB bridge of the F7 repeats a byte or a halfword over the word (RM0410 2.1.2). */
static uint32 apb_word(std_bool f7, uint32 size, uint64 input, uint32 shift, uint32 *mask)
{
	uint32 value = (uint32)input;
	if (size == 4U || f7) {
		*mask = 0xffffffffU;
		return size == 1U ? (value & 0xffU) * 0x01010101U :
			size == 2U ? (value & 0xffffU) * 0x00010001U : value;
	}
	*mask = ((1U << (8U * size)) - 1U) << shift;
	return (value << shift) & *mask;
}

static sint32 exti_read(void *instance, uint64 address, uint32 size,
	uint64 *result)
{
	Stm32Exti *exti = instance;
	uint32 offset, shift, value;
	if ((size != 1U && size != 2U && size != 4U) || result == NULL ||
	    address > 0xffffffffULL) {
		return -1;
	}
	if (address >= exti->exticr_base &&
	    address < (uint64)exti->exticr_base + EXTICR_SIZE) {
		offset = (uint32)address - exti->exticr_base;
		shift = 8U * (offset & 3U);
		*result = exti->fabric->syscfg[(8U + (offset & ~3U)) / 4U] >> shift;
		return 0;
	}
	if (address < exti->exti_base ||
	    address >= (uint64)exti->exti_base + EXTI_REGS) {
		return -1;
	}
	offset = (uint32)address - exti->exti_base;
	shift = 8U * (offset & 3U);
	value = exti->regs[(offset & ~3U) / 4U];
	*result = value >> shift;
	return 0;
}

static sint32 exti_write(void *instance, uint64 address, uint32 size,
	uint64 input)
{
	Stm32Exti *exti = instance;
	uint32 offset, shift, mask, value;
	std_bool f7 = exti->exti_base == F7_EXTI_BASE;
	if ((size != 1U && size != 2U && size != 4U) ||
	    address > 0xffffffffULL) {
		return -1;
	}
	if (address >= exti->exticr_base &&
	    address < (uint64)exti->exticr_base + EXTICR_SIZE) {
		offset = (uint32)address - exti->exticr_base;
		shift = 8U * (offset & 3U);
		value = apb_word(f7, size, input, shift, &mask);
		offset &= ~3U;
		offset += 8U;
		exti->fabric->syscfg[offset / 4U] =
			((exti->fabric->syscfg[offset / 4U] & ~mask) | value) & 0xffffU;
		return 0;
	}
	if (address < exti->exti_base ||
	    address >= (uint64)exti->exti_base + EXTI_REGS) {
		return -1;
	}
	offset = (uint32)address - exti->exti_base;
	shift = 8U * (offset & 3U);
	value = apb_word(f7, size, input, shift, &mask);
	offset &= ~3U;
	if (offset == exti->pr) {
		exti->regs[offset / 4U] &= ~value;
		exti->regs[exti->swier / 4U] &= ~value;
		update_irqs(exti);
	} else if (offset == exti->swier) {
		value &= LINES_MASK & ~exti->regs[offset / 4U];
		if (f7) {	/* that of the H7 clears itself */
			exti->regs[offset / 4U] |= value;
		}
		pend(exti, value);
	} else if (offset == exti->imr || offset == exti->emr) {
		exti->regs[offset / 4U] =
			((exti->regs[offset / 4U] & ~mask) | value) & exti->mask_bits;
		update_irqs(exti);
	} else {
		uint32 old = exti->regs[offset / 4U];
		exti->regs[offset / 4U] =
			((exti->regs[offset / 4U] & ~mask) | value) & LINES_MASK;
		if (!f7 && (offset == exti->rtsr || offset == exti->ftsr)) {
			/* another choice of the edge clears the line (RM0433 20.6.21) */
			exti->regs[exti->pr / 4U] &= ~(old ^ exti->regs[offset / 4U]);
			update_irqs(exti);
		}
	}
	return 0;
}

static const AthrillDeviceMmioOps exti_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), exti_read, exti_write
};

/* [ADV-GPIO-001] route the selected GPIO edge onto its EXTI interrupt line */
static void gpio_edge(void *context, std_bool level)
{
	Stm32ExtiInput *input = context;
	Stm32Exti *exti = input->exti;
	uint32 bit = 1U << input->pin;
	uint32 selected = (exti->fabric->syscfg[2U + input->pin / 4U] >>
		(4U * (input->pin % 4U))) & 0xfU;
	uint32 edges = exti->regs[(level ? exti->rtsr : exti->ftsr) / 4U];
	if (selected == input->port && (edges & bit) != 0U) {
		pend(exti, bit);
	}
}

static sint32 exti_connect(void *instance,
	const AthrillDeviceConnectArgs *args)
{
	static const char *const names[EXTI_IRQS] = {
		"line0", "line1", "line2", "line3", "line4", "line5-9", "line10-15"
	};
	Stm32Exti *exti = instance;
	uint32 port, pin;
	if (exti->target_ops->irq_set == NULL || exti->target_ops->irq_is_active == NULL) {
		return -1;
	}
	exti->resources = args->resources;
	exti->context = args->context;
	for (pin = 0U; pin < EXTI_IRQS; pin++) {
		if (args->resources->get_interrupt(args->context, names[pin], 0U,
			&exti->irqs[pin]) != 0) {
			return -1;
		}
	}
	for (port = 0U; port < GPIO_PORTS; port++) {
		char provider_path[32];
		(void)snprintf(provider_path, sizeof(provider_path), "/gpio@%x",
			exti->gpio_base + port * GPIO_STRIDE);
		for (pin = 0U; pin < GPIO_PINS; pin++) {
			AthrillDeviceSpecifier spec;
			AthrillDeviceGpioLine line;
			memset(&spec, 0, sizeof(spec));
			spec.provider_path = provider_path;
			spec.provider_compatible = "st,stm32-gpio";
			spec.cell_count = 2U;
			spec.cells[0] = pin;
			if (args->resources->gpio_resolve(args->context, &spec, &line) != 0 ||
			    args->resources->gpio_subscribe(args->context, line, gpio_edge,
				&exti->inputs[port][pin]) != 0) {
				return -1;
			}
			/* The F7 needs an input pin (RM0410 6.3.8), the H7 any but an analog one (RM0433 11.3.8). */
			if (exti->exti_base == H7_EXTI_BASE && athrill_device_gpio_follow_output(exti->node,
				line, gpio_edge, &exti->inputs[port][pin]) != 0) {
				return -1;
			}
		}
	}
	return 0;
}

static sint32 exti_reset(void *instance)
{
	Stm32Exti *exti = instance;
	memset(exti->regs, 0, sizeof(exti->regs));
	exti->regs[exti->imr / 4U] = exti->imr_reset;
	update_irqs(exti);
	return 0;
}

static sint32 exti_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Stm32Exti *exti = instance;
	(void)now;
	if (exti->asserted != 0U) {
		update_irqs(exti);
	} else {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	}
	return 0;
}

static sint32 syscfg_tick(void *instance, uint64 now,
	AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;	/* ABI 1.19: this tick never does anything */
	return 0;
}

static void exti_destroy(void *instance)
{
	Stm32Exti *exti = instance;
	fabric_release(exti->fabric);
	free(exti);
}

static sint32 syscfg_validate(const AthrillDeviceNode *node, char *error,
	uint32 error_size)
{
	uint32 base;
	if (node->ops->get_u32(node->context, "reg", 0U, &base) != 0 ||
	    (base != F7_SYSCFG_BASE && base != H7_SYSCFG_BASE)) {
		if (error != NULL && error_size != 0U) {
			(void)snprintf(error, error_size, "unsupported SYSCFG register base");
		}
		return -1;
	}
	return 0;
}

static sint32 syscfg_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Stm32Syscfg *syscfg = calloc(1U, sizeof(*syscfg));
	if (syscfg == NULL || args->node->ops->get_u32(args->node->context,
		"reg", 0U, &syscfg->base) != 0) {
		free(syscfg);
		return -1;
	}
	syscfg->fabric = fabric_acquire(args->node, syscfg->base + 8U);
	if (syscfg->fabric == NULL) {
		free(syscfg);
		return -1;
	}
	*instance = syscfg;
	return 0;
}

static sint32 syscfg_read(void *instance, uint64 address, uint32 size,
	uint64 *result)
{
	Stm32Syscfg *syscfg = instance;
	uint32 offset, shift;
	if (address < syscfg->base || address >= (uint64)syscfg->base + SYSCFG_REGS ||
	    (size != 1U && size != 2U && size != 4U) || result == NULL) {
		return -1;
	}
	offset = (uint32)address - syscfg->base;
	shift = 8U * (offset & 3U);
	*result = syscfg->fabric->syscfg[(offset & ~3U) / 4U] >> shift;
	return 0;
}

static sint32 syscfg_write(void *instance, uint64 address, uint32 size,
	uint64 input)
{
	Stm32Syscfg *syscfg = instance;
	uint32 offset, shift, mask, value;
	if (address < syscfg->base || address >= (uint64)syscfg->base + SYSCFG_REGS ||
	    (size != 1U && size != 2U && size != 4U)) {
		return -1;
	}
	offset = (uint32)address - syscfg->base;
	shift = 8U * (offset & 3U);
	value = apb_word(syscfg->base == F7_SYSCFG_BASE, size, input, shift, &mask);
	offset &= ~3U;
	if (offset >= 8U && offset < 8U + EXTICR_SIZE) {
		value &= 0xffffU;
		mask &= 0xffffU;
	}
	syscfg->fabric->syscfg[offset / 4U] =
		(syscfg->fabric->syscfg[offset / 4U] & ~mask) | value;
	return 0;
}

static const AthrillDeviceMmioOps syscfg_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), syscfg_read, syscfg_write
};

static sint32 syscfg_reset(void *instance)
{
	Stm32Syscfg *syscfg = instance;
	memset(syscfg->fabric->syscfg, 0, sizeof(syscfg->fabric->syscfg));
	return 0;
}

static void syscfg_destroy(void *instance)
{
	Stm32Syscfg *syscfg = instance;
	fabric_release(syscfg->fabric);
	free(syscfg);
}

/* EXTI and SYSCFG share EXTICR, and a board may have only one of them: each saves the words it maps. */
static void syscfg_words(Stm32ExtiFabric *fabric, const AthrillStateIo *io, uint32 first, uint32 end)
{
	for (uint32 i = first; i < end; i++) {
		std_bool route = i >= 2U && i < 2U + EXTICR_SIZE / 4U;
		ATHRILL_STATE_U32(io, fabric, syscfg[i], route ? 0xffffU : UINT32_MAX);
	}
}

static void exti_fields(void *instance, const AthrillStateIo *io)
{
	Stm32Exti *exti = instance;
	for (uint32 i = 0U; i < EXTI_REGS / 4U; i++) {
		ATHRILL_STATE_U32(io, exti, regs[i],
			i == exti->imr / 4U || i == exti->emr / 4U ? exti->mask_bits : LINES_MASK);
	}
	syscfg_words(exti->fabric, io, 2U, 2U + EXTICR_SIZE / 4U);
}

static void exti_loaded(void *instance)
{
	Stm32Exti *exti = instance;
	exti->asserted = raised(exti);
}

static void syscfg_fields(void *instance, const AthrillStateIo *io)
{
	syscfg_words(((Stm32Syscfg *)instance)->fabric, io, 0U, SYSCFG_REGS / 4U);
}

static const AthrillDeviceStateOps exti_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "st,stm32-exti", 1, NULL, exti_fields, exti_loaded, NULL
};

static const AthrillDeviceStateOps syscfg_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "st,stm32-syscfg", 1, NULL, syscfg_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_stm32_exti_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "stm32-exti", "1", exti_validate,
	exti_create, exti_destroy, &exti_mmio, NULL, NULL, NULL, exti_connect,
	exti_reset, exti_tick, NULL, NULL, &exti_state
};

const AthrillDeviceModelOps athrill_device_stm32_syscfg_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "stm32-syscfg", "1", syscfg_validate,
	syscfg_create, syscfg_destroy, &syscfg_mmio, NULL, NULL, NULL, NULL,
	syscfg_reset, syscfg_tick, NULL, NULL, &syscfg_state
};
