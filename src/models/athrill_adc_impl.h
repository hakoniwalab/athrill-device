/* SPDX-License-Identifier: MIT */
/* A converter that software starts: one conversion at a time, which takes its time, and then a result, a mark and an
 * interrupt. Which register and bit means what, and how long it takes, is in the layout of the part.
 *
 * The channel and the number of bits are read at the end of the conversion. A part that keeps those of the start, although
 * software may write them meanwhile, does not fit yet: it needs them in the saved state. */
#ifndef ATHRILL_ADC_IMPL_H
#define ATHRILL_ADC_IMPL_H

#include "athrill_part.h"

#include <stddef.h>
#include <stdlib.h>

enum { ATHRILL_ADC_WORDS = 32, ATHRILL_ADC_CHANNELS = 32 };
enum { ATHRILL_ADC_IDLE, ATHRILL_ADC_CONVERTING, ATHRILL_ADC_CALIBRATING };

/* Bits of a register. Without bits the part does not have it. */
typedef struct {
	uint32 offset, field;
} AthrillAdcPlace;

/* A number that bits of a register choose, lowest bit first. Without bits it is the first. A 0 is not supported, and the
 * write is refused. With `least` the bits are the number, and it is at least this. */
typedef struct {
	uint32 offset, field, least, gives[16];
} AthrillAdcChoice;

typedef struct {
	uint32 minimum_region, window, result;
	uint32 inputs, full_scale, silent, none;	/* by channel: has a pin, gives the most, gives 0, converts nothing. Others are refused */
	uint32 first, calibration, data_most;		/* clocks before the samples, clocks, the highest result */
	uint32 read_clears, start_clears;		/* whether a read of the result, or a start, takes the mark away */
	AthrillAdcPlace start;				/* begins when it rises. Without bits each write begins */
	AthrillAdcPlace channel, done, enable, clear, running, failed, calibrate, averaging;
	AthrillAdcChoice divide, samples, bits, conversion, sample;
	uint32 reset[ATHRILL_ADC_WORDS], keep[ATHRILL_ADC_WORDS], refuse[ATHRILL_ADC_WORDS];
	uint32 stops[ATHRILL_ADC_WORDS];		/* a write gives up what runs */
} AthrillAdcLayout;

typedef struct {
	const AthrillAdcLayout *layout;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine line;
	uint64 base;
	uint32 clock_hz, reference, microvolts[ATHRILL_ADC_CHANNELS];
	uint32 regs[ATHRILL_ADC_WORDS], data, busy;
	std_bool failed, done;
	uint64 due;
	std_bool irq_told;
} AthrillAdc;

static inline uint32 athrill_adc_number(uint32 word, uint32 field)
{
	uint32 number = 0;

	for (uint32 n = 0; field != 0U; field &= field - 1U, n++) {
		if (word & field & (0U - field)) {
			number |= 1U << n;
		}
	}
	return number;
}

static inline uint32 athrill_adc_choose(const AthrillAdcChoice *choice, uint32 word)
{
	uint32 number = athrill_adc_number(word, choice->field);

	if (choice->least != 0U) {
		return number < choice->least ? choice->least : number;
	}
	return choice->gives[number];
}

static inline uint32 athrill_adc_chosen(const AthrillAdc *a, const AthrillAdcChoice *choice)
{
	return athrill_adc_choose(choice, a->regs[choice->offset / 4U]);
}

static inline uint32 athrill_adc_at(const AthrillAdc *a, AthrillAdcPlace place)
{
	return a->regs[place.offset / 4U] & place.field;
}

/* Whether the part can have this word in this register. */
static inline std_bool athrill_adc_word_ok(const AthrillAdcLayout *l, uint32 offset, uint32 word)
{
	const AthrillAdcChoice *const choices[] = { &l->divide, &l->samples, &l->bits, &l->conversion, &l->sample };

	if (word & l->refuse[offset / 4U]) {
		return FALSE;
	}
	for (uint32 n = 0; n < sizeof(choices) / sizeof(choices[0]); n++) {
		if (choices[n]->field != 0U && choices[n]->offset == offset && athrill_adc_choose(choices[n], word) == 0U) {
			return FALSE;
		}
	}
	return offset != l->channel.offset ||
		((l->inputs | l->full_scale | l->silent | l->none) >> athrill_adc_number(word, l->channel.field) & 1U) != 0U;
}

static inline uint64 athrill_adc_later(const AthrillAdc *a, uint64 now, uint32 clocks)
{
	uint64 counts = (uint64)clocks * athrill_adc_chosen(a, &a->layout->divide);

	return now + (counts * a->ops->time_frequency_hz(a->target) + a->clock_hz - 1U) / a->clock_hz;
}

static inline uint32 athrill_adc_length(const AthrillAdc *a)
{
	const AthrillAdcLayout *l = a->layout;
	uint32 samples = l->averaging.field == 0U || athrill_adc_at(a, l->averaging) ? athrill_adc_chosen(a, &l->samples) : 1U;

	return l->first + samples * (athrill_adc_chosen(a, &l->conversion) + athrill_adc_chosen(a, &l->sample));
}

static inline uint32 athrill_adc_value(const AthrillAdc *a)
{
	const AthrillAdcLayout *l = a->layout;
	uint32 most = 1U << athrill_adc_chosen(a, &l->bits);
	uint32 channel = athrill_adc_number(a->regs[l->channel.offset / 4U], l->channel.field);
	uint64 value = l->full_scale >> channel & 1U ? most : 0U;

	if (l->inputs >> channel & 1U) {
		value = (uint64)a->microvolts[channel] * most / a->reference;
	}
	return value < most ? (uint32)value : most - 1U;
}

static inline void athrill_adc_begin(AthrillAdc *a, uint32 what, uint64 now, uint32 clocks)
{
	a->busy = what;
	a->due = athrill_adc_later(a, now, clocks);
	a->resources->request_tick(a->context);
}

static inline void athrill_adc_give_up(AthrillAdc *a)
{
	if (a->busy == ATHRILL_ADC_CALIBRATING) {
		a->failed = TRUE;
	}
	a->busy = ATHRILL_ADC_IDLE;
}

static inline void athrill_adc_settle(AthrillAdc *a, uint64 now)
{
	if (a->busy != ATHRILL_ADC_IDLE && a->due <= now) {
		a->data = a->busy == ATHRILL_ADC_CONVERTING ? athrill_adc_value(a) : 0U;
		a->done = TRUE;
		a->busy = ATHRILL_ADC_IDLE;
	}
}

static inline std_bool athrill_adc_wants_irq(const AthrillAdc *a)
{
	return a->done && athrill_adc_at(a, a->layout->enable) != 0U;
}

static inline void athrill_adc_report(AthrillAdc *a)
{
	std_bool irq = athrill_adc_wants_irq(a);

	if (a->resources != NULL && irq != a->irq_told) {
		a->irq_told = irq;
		if (irq) {
			a->resources->request_tick(a->context);
		}
		(void)a->ops->irq_set(a->target, a->line, irq);
	}
}

static inline std_bool athrill_adc_access(const AthrillAdc *a, uint64 address, uint32 size, uint32 *offset)
{
	if (size != 4U || address < a->base || address - a->base >= a->layout->window) {
		return FALSE;
	}
	*offset = (uint32)(address - a->base);
	return *offset % 4U == 0U;
}

static inline sint32 athrill_adc_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	AthrillAdc *a = instance;
	const AthrillAdcLayout *l = a->layout;
	uint32 offset, value;

	if (result == NULL || !athrill_adc_access(a, address, size, &offset)) {
		return -1;
	}
	athrill_adc_settle(a, a->ops->time_now(a->target));
	athrill_adc_report(a);
	value = a->regs[offset / 4U];
	value |= offset == l->done.offset && a->done ? l->done.field : 0U;
	value |= offset == l->failed.offset && a->failed ? l->failed.field : 0U;
	value |= offset == l->running.offset && a->busy != ATHRILL_ADC_IDLE ? l->running.field : 0U;
	value |= offset == l->calibrate.offset && a->busy == ATHRILL_ADC_CALIBRATING ? l->calibrate.field : 0U;
	if (offset == l->result) {
		value = a->data;
		if (l->read_clears) {
			a->done = FALSE;
			athrill_adc_report(a);
		}
	}
	*result = value;
	return 0;
}

static inline void athrill_adc_start(AthrillAdc *a, uint64 now)
{
	const AthrillAdcLayout *l = a->layout;
	uint32 channel = athrill_adc_number(a->regs[l->channel.offset / 4U], l->channel.field);

	athrill_adc_give_up(a);
	if (l->start_clears) {
		a->done = FALSE;
	}
	if (!(l->none >> channel & 1U)) {
		athrill_adc_begin(a, ATHRILL_ADC_CONVERTING, now, athrill_adc_length(a));
	}
}

static inline sint32 athrill_adc_change(AthrillAdc *a, uint32 offset, uint32 word, uint64 now)
{
	const AthrillAdcLayout *l = a->layout;
	uint32 n = offset / 4U, before = a->regs[n];

	if (!athrill_adc_word_ok(l, offset, word)) {
		return -1;
	}
	if (l->stops[n]) {
		athrill_adc_give_up(a);
	}
	/* What a reset value has outside the retained bits is fixed. */
	a->regs[n] = (word & l->keep[n]) | (l->reset[n] & ~l->keep[n]);
	if (offset == l->clear.offset && (word & l->clear.field)) {
		a->done = FALSE;
	}
	if (offset == l->failed.offset && (word & l->failed.field)) {
		a->failed = FALSE;
	}
	if (offset == l->start.offset && (l->start.field == 0U || (word & ~before & l->start.field))) {
		athrill_adc_start(a, now);
	}
	if (offset == l->calibrate.offset && (word & l->calibrate.field)) {
		a->done = FALSE;
		athrill_adc_begin(a, ATHRILL_ADC_CALIBRATING, now, l->calibration);
	}
	return 0;
}

static inline sint32 athrill_adc_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	AthrillAdc *a = instance;
	uint64 now = a->ops->time_now(a->target);
	uint32 offset;
	sint32 taken;

	if (!athrill_adc_access(a, address, size, &offset)) {
		return -1;
	}
	athrill_adc_settle(a, now);
	athrill_adc_report(a);
	taken = athrill_adc_change(a, offset, (uint32)data, now);
	athrill_adc_report(a);
	return taken;
}

static inline sint32 athrill_adc_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	AthrillAdc *a = instance;

	athrill_adc_settle(a, cycle);
	athrill_adc_report(a);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = a->busy != ATHRILL_ADC_IDLE ? a->due - cycle : ATHRILL_DEVICE_NO_EVENT;
	if (a->irq_told) {
		if (!a->ops->irq_is_active(a->target, a->line)) {
			(void)a->ops->irq_set(a->target, a->line, TRUE);
		}
		result->next_event_interval = 1U;
	}
	return 0;
}

/* The voltages at the pins: pairs of a channel and its microvolts. */
static inline sint32 athrill_adc_inputs(AthrillAdc *a, const AthrillDeviceNode *node)
{
	static const char name[] = "athrill,adc-channel-microvolts";
	uint32 left = a->layout->inputs, channel, microvolts;

	for (uint32 at = 0; node->ops->get_u32(node->context, name, at, &channel) == 0; at += 2U) {
		if (channel >= ATHRILL_ADC_CHANNELS || !(left >> channel & 1U) ||
		    node->ops->get_u32(node->context, name, at + 1U, &microvolts) != 0) {
			fprintf(stderr, "ADC %s: %s needs pairs of a channel that has a pin, each once, and its microvolts\n",
				node->path != NULL ? node->path : "", name);
			return -1;
		}
		left &= ~(1U << channel);
		a->microvolts[channel] = microvolts;
	}
	return 0;
}

static inline sint32 athrill_adc_reset(void *instance)
{
	AthrillAdc *a = instance;

	for (uint32 n = 0; n < ATHRILL_ADC_WORDS; n++) {
		a->regs[n] = a->layout->reset[n];
	}
	a->data = 0U;
	a->busy = ATHRILL_ADC_IDLE;
	a->failed = a->done = FALSE;
	athrill_adc_report(a);
	return 0;
}

static inline sint32 athrill_adc_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillAdcLayout *layout)
{
	AthrillAdc *a = calloc(1U, size);

	if (a == NULL || args->target_ops == NULL || args->target_ops->irq_set == NULL || args->target_ops->time_now == NULL ||
	    args->target_ops->time_frequency_hz == NULL ||
	    athrill_part_region(args->node, "ADC", layout->minimum_region, &a->base) != 0) {
		free(a);
		return -1;
	}
	a->layout = layout;
	a->ops = args->target_ops;
	a->target = args->target;
	a->clock_hz = athrill_part_number(args->node, "clock-frequency", 0U);
	a->reference = athrill_part_number(args->node, "athrill,adc-reference-microvolt", 3300000U);
	if (a->clock_hz == 0U || a->reference < 1000000U || a->reference > 5000000U) {
		fprintf(stderr, "ADC %s: needs clock-frequency, and athrill,adc-reference-microvolt from 1000000 to 5000000\n",
			args->node->path != NULL ? args->node->path : "");
		free(a);
		return -1;
	}
	if (athrill_adc_inputs(a, args->node) != 0) {
		free(a);
		return -1;
	}
	*instance = a;
	return 0;
}

static inline sint32 athrill_adc_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	AthrillAdc *a = instance;

	if (args->resources->request_tick == NULL || args->resources->get_interrupt(args->context, NULL, 0U, &a->line) != 0) {
		return -1;
	}
	a->resources = args->resources;
	a->context = args->context;
	return 0;
}

static inline void athrill_adc_state_arrays(AthrillAdc *a, const AthrillStateIo *io)
{
	const AthrillAdcLayout *l = a->layout;
	uint32 channel = 0;

	for (uint32 n = 0; n < ATHRILL_ADC_WORDS; n++) {
		if (l->keep[n] == 0U) {
			continue;
		}
		uint32 word = ATHRILL_STATE_U32(io, a, regs[n], UINT32_MAX);
		athrill_part_check_bits(io, word ^ (l->reset[n] & ~l->keep[n]), l->keep[n], "Invalid register");
		if (!athrill_adc_word_ok(l, 4U * n, word)) {
			io->refuse(io->context, "Settings that are not supported");
		}
		if (4U * n == l->channel.offset) {
			channel = athrill_adc_number(word, l->channel.field);
		}
	}
	ATHRILL_STATE_BOOL(io, a, failed);
	std_bool done = ATHRILL_STATE_BOOL(io, a, done);
	ATHRILL_STATE_U32(io, a, data, l->data_most);
	uint32 busy = ATHRILL_STATE_U32(io, a, busy, l->calibrate.field != 0U ? ATHRILL_ADC_CALIBRATING : ATHRILL_ADC_CONVERTING);
	if (busy != ATHRILL_ADC_IDLE) {
		ATHRILL_STATE_U64(io, a, due);
	}
	if ((done && busy != ATHRILL_ADC_IDLE && l->start_clears) ||
	    (busy == ATHRILL_ADC_CONVERTING && l->start.field == 0U && (l->none >> channel & 1U))) {
		io->refuse(io->context, "No conversion can be running");
	}
}

static inline void athrill_adc_loaded(void *instance)
{
	AthrillAdc *a = instance;

	a->irq_told = athrill_adc_wants_irq(a);
}

#endif
