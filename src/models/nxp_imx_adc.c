/* SPDX-License-Identifier: MIT */
/* NXP ADC of the i.MX RT, started by software: one conversion for each write of HC0.
 * Specification: docs/design/state/nxp-imx-adc.md, whose numbers stand in the comments here. */
#include "models.h"
#include "athrill_part.h"

#include <stdlib.h>

enum { TRIGGERS = 8, CHANNELS = 16, REFERENCE_CHANNEL = 25, NO_CHANNEL = 31, MINIMUM_REGION = 0x5c };
enum { HC0 = 0x00, HS = 0x20, R0 = 0x24, CFG = 0x44, GC = 0x48, GS = 0x4c, CV = 0x50, OFS = 0x54, CAL = 0x58 };
enum { HC_KEEP = 0x9f, HC_AIEN = 0x80, HC_ADCH = 0x1f };
enum { CFG_KEEP = 0x1ffff, CFG_REFUSED = 0x3802, CFG_MODE = 0xc };	/* REFSEL ADTRG, ADICLK 2 and 3; MODE 3 */
enum { GC_KEEP = 0x7f, GC_REFUSED = 0x52, GC_AVGE = 0x20, GC_CAL = 0x80 };	/* DMAEN ACFE ADCO */
enum { GS_ADACT = 1, GS_CALF = 2, CV_KEEP = 0x0fff0fff, OFS_BITS = 0x1fff, CAL_KEEP = 0xf };
enum { IDLE, CONVERTING, CALIBRATING };
enum { CALIBRATION = 10000 };

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine line;
	uint64 base;
	uint32 clock_hz, reference, microvolts[CHANNELS];
	uint32 hc[TRIGGERS], cfg, gc, cv, cal, data, busy;
	std_bool calf, coco;
	uint64 due;
	std_bool irq_told;
} NxpImxAdc;

/* C01 */
static std_bool channel_ok(uint32 hc)
{
	uint32 channel = hc & HC_ADCH;
	return channel < CHANNELS || channel == REFERENCE_CHANNEL || channel == NO_CHANNEL;
}

static std_bool cfg_ok(uint32 cfg) { return !(cfg & CFG_REFUSED) && (cfg & CFG_MODE) != CFG_MODE; }
static std_bool gc_ok(uint32 gc) { return !(gc & GC_REFUSED); }

/* T03 */
static uint64 later(const NxpImxAdc *a, uint64 now, uint32 clocks)
{
	uint64 ipg = (uint64)clocks << ((a->cfg & 1U) + (a->cfg >> 5 & 3U));
	return now + (ipg * a->ops->time_frequency_hz(a->target) + a->clock_hz - 1U) / a->clock_hz;
}

/* T01 */
static uint32 conversion(const NxpImxAdc *a)
{
	uint32 samples = a->gc & GC_AVGE ? 4U << (a->cfg >> 14 & 3U) : 1U;
	uint32 bits = 17U + 4U * (a->cfg >> 2 & 3U);
	uint32 step = a->cfg >> 8 & 3U;
	uint32 sample = a->cfg & 0x10U ? 13U + 4U * step : 3U + 2U * step;
	return 3U + samples * (bits + sample);
}

/* V01 */
static uint32 converted(const NxpImxAdc *a)
{
	uint32 most = 256U << 2U * (a->cfg >> 2 & 3U), channel = a->hc[0] & HC_ADCH;
	uint64 value = most;
	if (channel < CHANNELS) {
		value = (uint64)a->microvolts[channel] * most / a->reference;
	}
	return value < most ? (uint32)value : most - 1U;
}

static void begin(NxpImxAdc *a, uint32 what, uint64 now, uint32 clocks)
{
	a->busy = what;
	a->due = later(a, now, clocks);
	a->resources->request_tick(a->context);
}

/* E01 */
static void give_up(NxpImxAdc *a)
{
	if (a->busy == CALIBRATING) {
		a->calf = TRUE;
	}
	a->busy = IDLE;
}

/* H01 */
static void settle(NxpImxAdc *a, uint64 now)
{
	if (a->busy != IDLE && a->due <= now) {
		a->data = a->busy == CONVERTING ? converted(a) : 0U;
		a->coco = TRUE;
		a->busy = IDLE;
	}
}

static std_bool wants_irq(const NxpImxAdc *a) { return a->coco && (a->hc[0] & HC_AIEN) != 0U; }

/* I02 */
static void report(NxpImxAdc *a)
{
	std_bool irq = wants_irq(a);
	if (a->resources && irq != a->irq_told) {
		a->irq_told = irq;
		if (irq) {
			a->resources->request_tick(a->context);
		}
		(void)a->ops->irq_set(a->target, a->line, irq);
	}
}

/* A01 */
static std_bool access_at(const NxpImxAdc *a, uint64 address, uint32 size, uint32 *offset)
{
	if (size != 4U || address < a->base || address - a->base >= MINIMUM_REGION) {
		return FALSE;
	}
	*offset = (uint32)(address - a->base);
	return *offset % 4U == 0U;
}

static sint32 adc_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	NxpImxAdc *a = instance;
	uint32 offset, value = 0;
	if (!result || !access_at(a, address, size, &offset)) {
		return -1;
	}
	settle(a, a->ops->time_now(a->target));
	report(a);
	switch (offset) {
	case HS: value = a->coco; break;
	case R0:				/* R01 */
		value = a->data;
		a->coco = FALSE;
		report(a);
		break;
	case CFG: value = a->cfg; break;
	case GC: value = a->gc | (a->busy == CALIBRATING ? GC_CAL : 0U); break;
	case GS: value = (a->busy != IDLE ? GS_ADACT : 0U) | (a->calf ? GS_CALF : 0U); break;
	case CV: value = a->cv; break;
	case CAL: value = a->cal; break;
	default:
		if (offset < HS) {
			value = a->hc[offset / 4U];
		}
		break;				/* R1 to R7 and OFS read as 0 */
	}
	*result = value;
	return 0;
}

static sint32 change(NxpImxAdc *a, uint32 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case HC0:				/* W01 */
		if (!channel_ok(value)) {
			return -1;
		}
		give_up(a);
		a->hc[0] = value & HC_KEEP;
		a->coco = FALSE;
		if ((value & HC_ADCH) != NO_CHANNEL) {
			begin(a, CONVERTING, now, conversion(a));
		}
		break;
	case CFG:				/* W03 */
		if (!cfg_ok(value)) {
			return -1;
		}
		give_up(a);
		a->cfg = value & CFG_KEEP;
		break;
	case GC:				/* W04 */
		if (!gc_ok(value)) {
			return -1;
		}
		give_up(a);
		a->gc = value & GC_KEEP;
		if (value & GC_CAL) {
			a->coco = FALSE;
			begin(a, CALIBRATING, now, CALIBRATION);
		}
		break;
	case GS:				/* W05 */
		if (value & GS_CALF) {
			a->calf = FALSE;
		}
		break;
	case CV: a->cv = value & CV_KEEP; break;
	case CAL: a->cal = value & CAL_KEEP; break;
	case OFS: return value & OFS_BITS ? -1 : 0;	/* W06 */
	default:
		if (offset < HS) {
			a->hc[offset / 4U] = value & HC_KEEP;
		}
		break;				/* HS and R0 to R7: no effect */
	}
	return 0;
}

static sint32 adc_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	NxpImxAdc *a = instance;
	uint64 now = a->ops->time_now(a->target);
	uint32 offset;
	sint32 taken;
	if (!access_at(a, address, size, &offset)) {
		return -1;
	}
	settle(a, now);
	report(a);
	taken = change(a, offset, (uint32)data, now);
	report(a);
	return taken;
}

/* I01 */
static sint32 adc_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	NxpImxAdc *a = instance;
	settle(a, cycle);
	report(a);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = a->busy != IDLE ? a->due - cycle : ATHRILL_DEVICE_NO_EVENT;
	if (a->irq_told) {
		if (!a->ops->irq_is_active(a->target, a->line)) {
			(void)a->ops->irq_set(a->target, a->line, TRUE);
		}
		result->next_event_interval = 1U;
	}
	return 0;
}

/* P05 */
static sint32 read_voltages(NxpImxAdc *a, const AthrillDeviceNode *node)
{
	static const char name[] = "athrill,adc-channel-microvolts";
	uint32 named = 0, channel, microvolts;
	for (uint32 at = 0; node->ops->get_u32(node->context, name, at, &channel) == 0; at += 2U) {
		if (channel >= CHANNELS || (named >> channel & 1U) || node->ops->get_u32(node->context, name, at + 1U, &microvolts)) {
			fprintf(stderr, "ADC %s: %s needs pairs of a channel, 0 to 15 and each once, and its microvolts\n",
				node->path ? node->path : "", name);
			return -1;
		}
		named |= 1U << channel;
		a->microvolts[channel] = microvolts;
	}
	return 0;
}

static sint32 adc_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	NxpImxAdc *a = calloc(1U, sizeof(*a));
	if (!a || !args->target_ops || athrill_part_region(args->node, "ADC", MINIMUM_REGION, &a->base)) {
		free(a);
		return -1;
	}
	a->ops = args->target_ops;
	a->target = args->target;
	a->clock_hz = athrill_part_number(args->node, "clock-frequency", 0U);
	a->reference = athrill_part_number(args->node, "athrill,adc-reference-microvolt", 3300000U);
	if (!a->clock_hz || a->reference < 1000000U || a->reference > 5000000U) {
		fprintf(stderr, "ADC %s: needs clock-frequency, and athrill,adc-reference-microvolt from 1000000 to 5000000\n",
			args->node->path ? args->node->path : "");
		free(a);
		return -1;
	}
	if (read_voltages(a, args->node)) {
		free(a);
		return -1;
	}
	*instance = a;
	return 0;
}

static sint32 adc_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	NxpImxAdc *a = instance;
	if (args->resources->get_interrupt(args->context, NULL, 0U, &a->line)) {
		return -1;
	}
	a->resources = args->resources;
	a->context = args->context;
	return 0;
}

/* Z01 */
static sint32 adc_reset(void *instance)
{
	NxpImxAdc *a = instance;
	for (uint32 n = 0; n < TRIGGERS; n++) {
		a->hc[n] = NO_CHANNEL;
	}
	a->cfg = 0x200U;
	a->gc = a->cv = a->cal = a->data = 0U;
	a->busy = IDLE;
	a->calf = a->coco = FALSE;
	report(a);
	return 0;
}

/* C02 */
static void adc_fields(void *instance, const AthrillStateIo *io)
{
	NxpImxAdc *a = instance;
	uint32 hc0 = NO_CHANNEL;
	for (uint32 n = 0; n < TRIGGERS; n++) {
		uint32 hc = ATHRILL_STATE_U32(io, a, hc[n], HC_KEEP);
		athrill_part_check_bits(io, hc, HC_KEEP, "Invalid register");
		if (n == 0U) {
			hc0 = hc;
		}
	}
	uint32 cfg = ATHRILL_STATE_U32(io, a, cfg, CFG_KEEP);
	uint32 gc = ATHRILL_STATE_U32(io, a, gc, GC_KEEP);
	athrill_part_check_bits(io, ATHRILL_STATE_U32(io, a, cv, CV_KEEP), CV_KEEP, "Invalid register");
	ATHRILL_STATE_U32(io, a, cal, CAL_KEEP);
	ATHRILL_STATE_BOOL(io, a, calf);
	std_bool coco = ATHRILL_STATE_BOOL(io, a, coco);
	ATHRILL_STATE_U32(io, a, data, 4095U);
	uint32 busy = ATHRILL_STATE_U32(io, a, busy, CALIBRATING);
	if (busy != IDLE) {
		ATHRILL_STATE_U64(io, a, due);
	}
	if (!channel_ok(hc0) || !cfg_ok(cfg) || !gc_ok(gc)) {
		io->refuse(io->context, "Settings that are not supported");
	}
	if ((coco && busy != IDLE) || (busy == CONVERTING && (hc0 & HC_ADCH) == NO_CHANNEL)) {
		io->refuse(io->context, "No conversion can be running");
	}
}

/* B01 */
static void adc_loaded(void *instance)
{
	NxpImxAdc *a = instance;
	a->irq_told = wants_irq(a);
}

static const AthrillDeviceMmioOps adc_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), adc_read, adc_write
};

static const AthrillDeviceStateOps adc_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-adc", 1, NULL, adc_fields, adc_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_imx_adc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-imx-adc", "1", NULL,
	adc_create, free, &adc_mmio, NULL, NULL, NULL,
	adc_connect, adc_reset, adc_tick, NULL, NULL, &adc_state
};
