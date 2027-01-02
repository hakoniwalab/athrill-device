/* SPDX-License-Identifier: MIT */
/* Shaped by one part so far. */
#ifndef ATHRILL_DMA_DESCRIPTOR_IMPL_H
#define ATHRILL_DMA_DESCRIPTOR_IMPL_H

#include "athrill_part.h"
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

enum {
	DMA_SADDR, DMA_ATTR, DMA_NBYTES, DMA_SLAST, DMA_DADDR, DMA_CITER, DMA_DLASTSGA, DMA_CSR, DMA_WORDS
};

typedef struct {
	uint32 channels, groups, interrupts, sources, window, minimum_region, minimum_mux, stride, share;
	uint32 cr, es, erq, eei, irq_bits, err, hrs, ears, dchpri, tcd, chcfg;
	uint32 ceei, seei, cerq, serq, cdne, ssrt, cerr, cint;
	uint32 cr_reset, cr_keep, cr_refuse, es_keep, erq_keep, eei_keep, ears_keep, irq_bits_keep, err_keep;
	uint32 priority_xor, dchpri_keep, chcfg_keep, chcfg_refuse, word_mask[DMA_WORDS], attr_refuse, max_size_code;
	uint32 active, halt, hoe, grp0pri, grp1pri, grppri, chpri, source, enbl, command_channel, command_all, nop;
	uint32 dbe, sbe, sge, nce, doe, dae, soe, sae, errchn, cpe, gpe, vld;
	uint32 soff, doff, ssize, dsize, elink, count, linked_count, linkch;
	uint32 start, intmajor, inthalf, dreq, esg, majorelink, busy, done, majorlinkch, biter;
} AthrillDmaLayout;

typedef struct {
	const AthrillDmaLayout *layout;
	const AthrillDeviceTargetOps *ops;
	void *target;
	AthrillDeviceConnectArgs connection;
	AthrillDeviceIrqLine lines[17];
	uint64 base, mux;
	uint32 cr, es, erq, eei, irq_bits, err, ears;
	uint8 dchpri[32];
	uint32 tcd[32][DMA_WORDS], chcfg[32], requested[4];
	uint32 channel, left, from, to;
	uint32 starts, asserted, routes[128], routed[4], priorities[16];
} AthrillDmaDescriptor;

static inline uint32 athrill_dma_field(uint32 word, uint32 mask)
{
	return (word & mask) / (mask & (0U - mask));
}

static inline uint32 athrill_dma_place(uint32 value, uint32 mask)
{
	return (value * (mask & (0U - mask))) & mask;
}

static inline uint32 athrill_dma_first(uint32 bits)
{
#if defined(__GNUC__) || defined(__clang__)
	return (uint32)__builtin_ctz(bits);
#else
	uint32 n = 0;
	while (!(bits & 1U)) {
		bits >>= 1;
		n++;
	}
	return n;
#endif
}

static inline uint32 athrill_dma_group_size(const AthrillDmaLayout *l)
{
	return l->channels / l->groups;
}

static inline uint32 athrill_dma_group(const AthrillDmaDescriptor *d, uint32 n)
{
	const AthrillDmaLayout *l = d->layout;
	return athrill_dma_field(d->cr, n < athrill_dma_group_size(l) ? l->grp0pri : l->grp1pri);
}

static inline uint32 athrill_dma_lines(const AthrillDmaDescriptor *d)
{
	uint32 count = d->layout->interrupts - 1U;
	uint32 error = (d->err & d->eei) ? 1U << count : 0U;
	return error | (d->irq_bits >> count) | (d->irq_bits & ((1U << count) - 1U));
}

static inline void athrill_dma_irq(AthrillDmaDescriptor *d, std_bool tick)
{
	uint32 high = athrill_dma_lines(d);
	uint32 changes = tick ? high : high ^ d->asserted;
	while (changes) {
		uint32 n = athrill_dma_first(changes);
		uint32 bit = 1U << n;
		changes &= ~bit;
		if (tick && d->ops->irq_is_active(d->target, d->lines[n])) {
			continue;
		}
		high = athrill_dma_lines(d);
		d->asserted = (d->asserted & ~bit) | (high & bit);
		(void)d->ops->irq_set(d->target, d->lines[n], (high & bit) != 0U);
	}
}

static inline void athrill_dma_wake(AthrillDmaDescriptor *d)
{
	d->connection.resources->request_tick(d->connection.context);
	if (d->ops->abi_minor >= 10U && d->ops->struct_size >= offsetof(AthrillDeviceTargetOps, end_batch) +
	    sizeof(d->ops->end_batch) && d->ops->end_batch) {
		d->ops->end_batch(d->target);
	}
}

static inline sint32 athrill_dma_request(void *instance, const AthrillDeviceDmaRequestLine *line, std_bool high)
{
	AthrillDmaDescriptor *d = instance;
	if (!line || !line->cell_count || line->cell_count > 2U) {
		return -1;
	}
	uint32 source = line->cells[line->cell_count - 1U];
	if (source >= d->layout->sources) {
		return -1;
	}
	uint32 bit = 1U << (source % 32U);
	if (high) {
		d->requested[source / 32U] |= bit;
		athrill_dma_wake(d);
	} else {
		d->requested[source / 32U] &= ~bit;
	}
	return 0;
}

static inline uint32 athrill_dma_requests(const AthrillDmaDescriptor *d)
{
	uint32 ready = 0;
	for (uint32 i = 0; i < d->layout->sources / 32U; i++) {
		uint32 bits = d->requested[i] & d->routed[i];
		while (bits) {
			ready |= d->routes[i * 32U + athrill_dma_first(bits)];
			bits &= bits - 1U;
		}
	}
	return ready;
}

static inline uint32 athrill_dma_waiting(const AthrillDmaDescriptor *d)
{
	if (d->cr & d->layout->halt) {
		return 0;
	}
	uint32 enabled = d->erq & ~d->err;
	return d->starts | (enabled ? enabled & athrill_dma_requests(d) : 0U);
}

static inline void athrill_dma_csr(AthrillDmaDescriptor *d, uint32 n, uint32 value)
{
	uint32 bit = 1U << n;
	d->tcd[n][DMA_CSR] = value;
	d->starts = (d->starts & ~bit) | ((value & d->layout->start) ? bit : 0U);
}

static inline void athrill_dma_start(AthrillDmaDescriptor *d, uint32 n)
{
	athrill_dma_csr(d, n, d->tcd[n][DMA_CSR] | d->layout->start);
}

static inline void athrill_dma_route(AthrillDmaDescriptor *d, uint32 n, uint32 word)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 bit = 1U << n;
	uint32 old = athrill_dma_field(d->chcfg[n], l->source);
	d->routes[old] &= ~bit;
	if (!d->routes[old]) {
		d->routed[old / 32U] &= ~(1U << (old % 32U));
	}
	d->chcfg[n] = word;
	if (word & l->enbl) {
		uint32 source = athrill_dma_field(word, l->source);
		d->routes[source] |= bit;
		d->routed[source / 32U] |= 1U << (source % 32U);
	}
}

static inline void athrill_dma_priority(AthrillDmaDescriptor *d, uint32 n, uint32 value)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 bit = 1U << n;
	d->priorities[athrill_dma_field(d->dchpri[n], l->chpri)] &= ~bit;
	d->dchpri[n] = value & l->dchpri_keep;
	d->priorities[athrill_dma_field(value, l->chpri)] |= bit;
}

static inline void athrill_dma_rebuild(AthrillDmaDescriptor *d)
{
	d->starts = 0;
	memset(d->routes, 0, sizeof(d->routes));
	memset(d->routed, 0, sizeof(d->routed));
	memset(d->priorities, 0, sizeof(d->priorities));
	for (uint32 n = 0; n < d->layout->channels; n++) {
		athrill_dma_route(d, n, d->chcfg[n]);
		athrill_dma_priority(d, n, d->dchpri[n]);
		if (d->tcd[n][DMA_CSR] & d->layout->start) {
			d->starts |= 1U << n;
		}
	}
}

static inline void athrill_dma_loaded(void *instance)
{
	AthrillDmaDescriptor *d = instance;
	athrill_dma_rebuild(d);
	d->asserted = athrill_dma_lines(d);
}

static inline sint32 athrill_dma_reset(void *instance)
{
	AthrillDmaDescriptor *d = instance;
	const AthrillDmaLayout *l = d->layout;
	d->cr = l->cr_reset;
	d->es = 0;
	d->erq = 0;
	d->eei = 0;
	d->irq_bits = 0;
	d->err = 0;
	d->ears = 0;
	d->channel = l->channels;
	d->left = 0;
	d->from = 0;
	d->to = 0;
	memset(d->tcd, 0, sizeof(d->tcd));
	memset(d->chcfg, 0, sizeof(d->chcfg));
	for (uint32 n = 0; n < l->channels; n++) {
		d->dchpri[n] = athrill_dma_place(n % athrill_dma_group_size(l), l->chpri);
	}
	athrill_dma_rebuild(d);
	athrill_dma_irq(d, FALSE);
	return 0;
}

static inline sint32 athrill_dma_create(const AthrillDeviceCreateArgs *args, void **instance,
	size_t size, const AthrillDmaLayout *layout)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	const AthrillDeviceNode *node = args->node;
	if (!ops || !ops->irq_set || !ops->irq_is_active || !ops->memory_read || !ops->memory_write) {
		return -1;
	}
	AthrillDmaDescriptor *d = calloc(1U, size);
	if (!d) {
		return -1;
	}
	uint64 bytes;
	if (athrill_part_region(node, "DMA", layout->minimum_region, &d->base) ||
	    node->ops->get_reg(node->context, 1U, &d->mux, &bytes) || bytes < layout->minimum_mux || (d->mux & 3U)) {
		free(d);
		return -1;
	}
	d->layout = layout;
	d->ops = ops;
	d->target = args->target;
	*instance = d;
	return 0;
}

static inline sint32 athrill_dma_connect(AthrillDmaDescriptor *d, const AthrillDeviceConnectArgs *args)
{
	static const AthrillDeviceDmaProviderOps provider = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(provider), athrill_dma_request, NULL
	};
	const AthrillDeviceResourceOps *ops = args->resources;
	if (!ops || ops->struct_size < offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(ops->request_tick) ||
	    !ops->get_interrupt || !ops->request_tick || !ops->dma_provide) {
		return -1;
	}
	for (uint32 n = 0; n < d->layout->interrupts; n++) {
		if (ops->get_interrupt(args->context, NULL, n, &d->lines[n])) {
			return -1;
		}
	}
	d->connection = *args;
	return ops->dma_provide(args->context, &provider, d);
}

static inline std_bool athrill_dma_attr_ok(const AthrillDmaLayout *l, uint32 attr)
{
	return !(attr & l->attr_refuse) && athrill_dma_field(attr, l->ssize) <= l->max_size_code &&
		athrill_dma_field(attr, l->dsize) <= l->max_size_code;
}

static inline uint32 athrill_dma_unit(const AthrillDmaLayout *l, uint32 attr)
{
	uint32 src = athrill_dma_field(attr, l->ssize);
	uint32 dst = athrill_dma_field(attr, l->dsize);
	return 1U << (src > dst ? src : dst);
}

static inline void athrill_dma_state_arrays(AthrillDmaDescriptor *d, const AthrillStateIo *io,
	uint32 channel, uint32 left)
{
	const AthrillDmaLayout *l = d->layout;
	for (uint32 n = 0; n < l->channels; n++) {
		uint8 value = ATHRILL_STATE_U8(io, d, dchpri[n], UINT8_MAX);
		athrill_part_check_bits(io, value, l->dchpri_keep, "Invalid priority");
	}
	for (uint32 w = 0; w < DMA_WORDS; w++) {
		for (uint32 n = 0; n < l->channels; n++) {
			uint32 word = ATHRILL_STATE_U32(io, d, tcd[n][w], UINT32_MAX);
			athrill_part_check_bits(io, word, l->word_mask[w], "Invalid descriptor bits");
			if (w == DMA_CSR && ((word & l->busy) != 0U) != (n == channel)) {
				io->refuse(io->context, "Invalid active channel");
			}
			if (w == DMA_ATTR && (!athrill_dma_attr_ok(l, word) ||
			    (n == channel && !left))) {
				io->refuse(io->context, "Invalid transfer size");
			}
		}
	}
	for (uint32 n = 0; n < l->channels; n++) {
		uint32 value = ATHRILL_STATE_U32(io, d, chcfg[n], UINT32_MAX);
		athrill_part_check_bits(io, value, l->chcfg_keep, "Invalid routing");
	}
	for (uint32 n = 0; n < l->sources / 32U; n++) {
		ATHRILL_STATE_U32(io, d, requested[n], UINT32_MAX);
	}
}

static inline uint32 athrill_dma_select(const AthrillDmaDescriptor *d, uint32 waiting)
{
	if (!(waiting & (waiting - 1U))) {
		return athrill_dma_first(waiting);
	}
	const AthrillDmaLayout *l = d->layout;
	uint32 half = athrill_dma_group_size(l);
	uint32 low = waiting & ((1U << half) - 1U);
	uint32 high = waiting & ~low;
	uint32 first = athrill_dma_group(d, 0);
	uint32 second = athrill_dma_group(d, half);
	if (low && high && first != second) {
		waiting = first > second ? low : high;
	}
	for (uint32 p = half; p > 0; p--) {
		if (waiting & d->priorities[p - 1U]) {
			return athrill_dma_first(waiting & d->priorities[p - 1U]);
		}
	}
	return athrill_dma_first(waiting);
}

static inline uint32 athrill_dma_count(const AthrillDmaLayout *l, uint32 word)
{
	return athrill_dma_field(word, word & l->elink ? l->linked_count : l->count);
}

static inline uint32 athrill_dma_errors(const AthrillDmaDescriptor *d, uint32 n)
{
	const AthrillDmaLayout *l = d->layout;
	const uint32 *t = d->tcd[n];
	uint32 half = athrill_dma_group_size(l);
	uint32 group = ((1U << half) - 1U) << (n / half * half);
	uint32 peers = d->priorities[athrill_dma_field(d->dchpri[n], l->chpri)] & group;
	uint32 errors = athrill_dma_group(d, 0) == athrill_dma_group(d, half) ? l->gpe : 0U;
	if (peers & ~(1U << n)) {
		errors |= l->cpe;
	}
	uint32 src = 1U << athrill_dma_field(t[DMA_ATTR], l->ssize);
	uint32 dst = 1U << athrill_dma_field(t[DMA_ATTR], l->dsize);
	if (t[DMA_SADDR] % src) {
		errors |= l->sae;
	}
	if (t[DMA_DADDR] % dst) {
		errors |= l->dae;
	}
	if (athrill_dma_field(t[DMA_ATTR], l->soff) % src) {
		errors |= l->soe;
	}
	if (athrill_dma_field(t[DMA_CITER], l->doff) % dst) {
		errors |= l->doe;
	}
	uint32 different = (t[DMA_CSR] ^ t[DMA_CITER]) & l->biter & l->elink;
	if (!t[DMA_NBYTES] || t[DMA_NBYTES] % src || t[DMA_NBYTES] % dst ||
	    !athrill_dma_count(l, t[DMA_CITER]) || different) {
		errors |= l->nce;
	}
	return errors;
}

static inline void athrill_dma_error(AthrillDmaDescriptor *d, uint32 n, uint32 errors)
{
	const AthrillDmaLayout *l = d->layout;
	d->es = (errors | athrill_dma_place(n, l->errchn)) & l->es_keep;
	d->err |= 1U << n;
	d->tcd[n][DMA_CSR] &= ~l->busy;
	d->channel = l->channels;
	if (d->cr & l->hoe) {
		d->cr |= l->halt;
	}
	athrill_dma_irq(d, FALSE);
}

static inline void athrill_dma_begin(AthrillDmaDescriptor *d, uint32 n)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 *t = d->tcd[n];
	athrill_dma_csr(d, n, t[DMA_CSR] & ~l->start);
	uint32 errors = athrill_dma_errors(d, n);
	if (errors) {
		athrill_dma_error(d, n, errors);
		return;
	}
	t[DMA_CSR] = (t[DMA_CSR] & ~l->done) | l->busy;
	d->channel = n;
	d->left = t[DMA_NBYTES];
	d->from = t[DMA_SADDR];
	d->to = t[DMA_DADDR];
}

static inline uint32 athrill_dma_fetch(AthrillDmaDescriptor *d, uint32 n)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 address = d->tcd[n][DMA_DLASTSGA];
	uint32 words[DMA_WORDS];
	if (address % l->stride) {
		return l->sge;
	}
	for (uint32 w = 0; w < DMA_WORDS; w++) {
		uint8 bytes[4];
		if (d->ops->memory_read(d->target, address + w * 4U, bytes, 4U)) {
			return l->sbe;
		}
		words[w] = bytes[0] | (uint32)bytes[1] << 8 | (uint32)bytes[2] << 16 | (uint32)bytes[3] << 24;
	}
	if (!athrill_dma_attr_ok(l, words[DMA_ATTR])) {
		return l->sge;
	}
	for (uint32 w = 0; w < DMA_WORDS; w++) {
		d->tcd[n][w] = words[w] & l->word_mask[w];
	}
	athrill_dma_csr(d, n, d->tcd[n][DMA_CSR] & ~(l->busy | l->done));
	return 0;
}

/* Returns whether another descriptor was read from memory. */
static inline std_bool athrill_dma_major(AthrillDmaDescriptor *d, uint32 n)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 *t = d->tcd[n];
	uint32 csr = t[DMA_CSR];
	t[DMA_SADDR] += t[DMA_SLAST];
	t[DMA_CITER] = (t[DMA_CITER] & l->doff) | (csr & l->biter);
	t[DMA_CSR] |= l->done;
	if (csr & l->intmajor) {
		d->irq_bits |= 1U << n;
	}
	if (csr & l->dreq) {
		d->erq &= ~(1U << n);
	}
	if (csr & l->majorelink) {
		athrill_dma_start(d, athrill_dma_field(csr, l->majorlinkch));
	}
	if (csr & l->esg) {
		std_bool aligned = !(t[DMA_DLASTSGA] % l->stride);
		uint32 errors = athrill_dma_fetch(d, n);
		if (errors) {
			athrill_dma_error(d, n, errors);
		}
		return aligned;
	}
	t[DMA_DADDR] += t[DMA_DLASTSGA];
	return FALSE;
}

static inline std_bool athrill_dma_minor(AthrillDmaDescriptor *d)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 n = d->channel;
	uint32 *t = d->tcd[n];
	uint32 csr = t[DMA_CSR];
	uint32 current = t[DMA_CITER];
	uint32 count = athrill_dma_count(l, current);
	t[DMA_CSR] &= ~l->busy;
	d->channel = l->channels;
	t[DMA_SADDR] = d->from;
	t[DMA_DADDR] = d->to;
	std_bool fetched = FALSE;
	if (count <= 1U) {
		fetched = athrill_dma_major(d, n);
	} else {
		uint32 mask = current & l->elink ? l->linked_count : l->count;
		t[DMA_CITER] = (current & ~mask) | athrill_dma_place(count - 1U, mask);
		if ((csr & l->inthalf) && count - 1U == athrill_dma_count(l, csr) / 2U) {
			d->irq_bits |= 1U << n;
		}
		if (current & l->elink) {
			athrill_dma_start(d, athrill_dma_field(current, l->linkch));
		}
	}
	athrill_dma_irq(d, FALSE);
	return fetched;
}

static inline sint32 athrill_dma_move(AthrillDmaDescriptor *d, uint32 unit)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 *t = d->tcd[d->channel];
	uint8 bytes[4];
	uint32 src = 1U << athrill_dma_field(t[DMA_ATTR], l->ssize);
	uint32 dst = 1U << athrill_dma_field(t[DMA_ATTR], l->dsize);
	for (uint32 i = 0; i < unit; i += src) {
		if (d->ops->memory_read(d->target, d->from, bytes + i, src)) {
			athrill_dma_error(d, d->channel, l->sbe);
			return -1;
		}
		d->from += (int16_t)athrill_dma_field(t[DMA_ATTR], l->soff);
	}
	for (uint32 i = 0; i < unit; i += dst) {
		if (d->ops->memory_write(d->target, d->to, bytes + i, dst)) {
			athrill_dma_error(d, d->channel, l->dbe);
			return -1;
		}
		d->to += (int16_t)athrill_dma_field(t[DMA_CITER], l->doff);
	}
	d->left = d->left > unit ? d->left - unit : 0U;
	return 0;
}

static inline std_bool athrill_dma_service(AthrillDmaDescriptor *d)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 remaining = l->share;
	while (remaining) {
		if (d->channel == l->channels) {
			uint32 waiting = athrill_dma_waiting(d);
			if (!waiting) {
				return remaining != l->share;
			}
			remaining--;
			athrill_dma_begin(d, athrill_dma_select(d, waiting));
			continue;
		}
		const uint32 *t = d->tcd[d->channel];
		uint32 unit = athrill_dma_unit(l, t[DMA_ATTR]);
		remaining--;
		if (!athrill_dma_move(d, unit) && !d->left) {
			if (athrill_dma_minor(d) && remaining) {
				remaining--;
			}
		}
	}
	return TRUE;
}

static inline sint32 athrill_dma_tick(AthrillDmaDescriptor *d, uint64 cycle, AthrillDeviceTickResult *result)
{
	(void)cycle;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (d->asserted) {
		athrill_dma_irq(d, TRUE);
	}
	if (athrill_dma_service(d) || d->asserted) {
		result->next_event_interval = 1U;
	}
	return 0;
}

static inline std_bool athrill_dma_access(const AthrillDmaDescriptor *d, uint64 address, uint32 size,
	uint32 *offset, std_bool *mux)
{
	if ((size != 1U && size != 2U && size != 4U) || address % size) {
		return FALSE;
	}
	*mux = address - d->mux < d->layout->window;
	if (*mux) {
		*offset = (uint32)(address - d->mux);
		return size == 4U;
	}
	*offset = (uint32)(address - d->base);
	return address - d->base < d->layout->window;
}

static inline uint32 athrill_dma_reg(const AthrillDmaDescriptor *d, uint32 offset)
{
	const AthrillDmaLayout *l = d->layout;
	if (offset == l->cr) {
		return d->cr | (d->channel < l->channels ? l->active : 0U);
	}
	if (offset == l->es) {
		return d->es | (d->err ? l->vld : 0U);
	}
	if (offset == l->erq) {
		return d->erq;
	}
	if (offset == l->eei) {
		return d->eei;
	}
	if (offset == l->irq_bits) {
		return d->irq_bits;
	}
	if (offset == l->err) {
		return d->err;
	}
	if (offset == l->hrs) {
		return athrill_dma_requests(d);
	}
	if (offset == l->ears) {
		return d->ears;
	}
	if (offset - l->dchpri < l->channels) {
		uint32 word = 0;
		for (uint32 i = 0; i < 4U; i++) {
			uint32 n = (offset - l->dchpri + i) ^ l->priority_xor;
			uint32 priority = athrill_dma_place(athrill_dma_group(d, n), l->grppri);
			word |= (d->dchpri[n] | priority) << (8U * i);
		}
		return word;
	}
	uint32 pos = offset - l->tcd;
	if (pos / l->stride < l->channels) {
		return d->tcd[pos / l->stride][pos % l->stride / 4U];
	}
	return 0;
}

static inline sint32 athrill_dma_read(AthrillDmaDescriptor *d, uint64 address, uint32 size, uint64 *result)
{
	uint32 offset;
	std_bool mux;
	if (!result || !athrill_dma_access(d, address, size, &offset, &mux)) {
		return -1;
	}
	if (mux) {
		uint32 n = (offset - d->layout->chcfg) / 4U;
		*result = n < d->layout->channels ? d->chcfg[n] : 0U;
	} else {
		uint32 word = athrill_dma_reg(d, offset & ~3U);
		*result = (word >> (8U * (offset & 3U))) & ((1ULL << (size * 8U)) - 1U);
	}
	return 0;
}

/* E03 : the halt of an error ends with the last error. */
static inline void athrill_dma_clear_errors(AthrillDmaDescriptor *d, uint32 bits)
{
	uint32 before = d->err;
	d->err &= ~bits;
	if (before && !d->err && (d->cr & d->layout->hoe)) {
		d->cr &= ~d->layout->halt;
	}
}

static inline void athrill_dma_command(AthrillDmaDescriptor *d, uint32 offset, uint32 byte)
{
	const AthrillDmaLayout *l = d->layout;
	if (byte & l->nop) {
		return;
	}
	uint32 bits = byte & l->command_all ? l->erq_keep : 1U << athrill_dma_field(byte, l->command_channel);
	if (offset == l->ceei) {
		d->eei &= ~bits;
	} else if (offset == l->seei) {
		d->eei |= bits;
	} else if (offset == l->cerq) {
		d->erq &= ~bits;
	} else if (offset == l->serq) {
		d->erq |= bits;
	} else if (offset == l->cerr) {
		athrill_dma_clear_errors(d, bits);
	} else if (offset == l->cint) {
		d->irq_bits &= ~bits;
	} else if (offset == l->cdne || offset == l->ssrt) {
		while (bits) {
			uint32 n = athrill_dma_first(bits);
			bits &= bits - 1U;
			if (offset == l->cdne) {
				d->tcd[n][DMA_CSR] &= ~l->done;
			} else {
				athrill_dma_start(d, n);
			}
		}
	}
}

static inline sint32 athrill_dma_descriptor_word(AthrillDmaDescriptor *d, uint32 pos, uint32 lanes, uint32 value)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 n = pos / l->stride;
	uint32 w = pos % l->stride / 4U;
	uint32 old = d->tcd[n][w];
	uint32 word = (old & ~lanes) | value;
	if (w == DMA_ATTR && !athrill_dma_attr_ok(l, word)) {
		return -1;
	}
	word &= l->word_mask[w];
	if (w == DMA_CSR) {
		word = (word & ~(l->busy | l->done)) | (old & l->busy) | (word & old & l->done);
		if ((old & l->done) && (lanes & ~l->biter)) {
			word &= ~(l->esg | l->majorelink);
		}
		athrill_dma_csr(d, n, word);
	} else {
		d->tcd[n][w] = word;
	}
	return 0;
}

static inline sint32 athrill_dma_control(AthrillDmaDescriptor *d, uint32 offset, uint32 size, uint32 data)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 shift = (offset & 3U) * 8U;
	uint32 lanes = (uint32)((1ULL << (size * 8U)) - 1U) << shift;
	uint32 value = (data << shift) & lanes;
	uint32 reg = offset & ~3U;
	if (reg == l->cr) {
		if (value & l->cr_refuse) {
			return -1;
		}
		d->cr = ((d->cr & ~lanes) | value) & l->cr_keep;
	} else if (reg == l->erq) {
		d->erq = ((d->erq & ~lanes) | value) & l->erq_keep;
	} else if (reg == l->eei) {
		d->eei = ((d->eei & ~lanes) | value) & l->eei_keep;
	} else if (reg == l->ears) {
		d->ears = ((d->ears & ~lanes) | value) & l->ears_keep;
	} else if (reg == l->irq_bits) {
		d->irq_bits &= ~(value & l->irq_bits_keep);
	} else if (reg == l->err) {
		athrill_dma_clear_errors(d, value & l->err_keep);
	} else if (offset - l->dchpri < l->channels) {
		for (uint32 i = 0; i < size; i++) {
			uint32 n = (offset - l->dchpri + i) ^ l->priority_xor;
			athrill_dma_priority(d, n, (uint8)(data >> (8U * i)));
		}
	} else if ((reg - l->tcd) / l->stride < l->channels) {
		return athrill_dma_descriptor_word(d, reg - l->tcd, lanes, value);
	} else if (offset >= l->ceei && offset <= l->cint) {
		for (uint32 i = 0; i < size; i++) {
			athrill_dma_command(d, offset + i, (uint8)(data >> (8U * i)));
		}
	}
	return 0;
}

static inline sint32 athrill_dma_write(AthrillDmaDescriptor *d, uint64 address, uint32 size, uint64 data)
{
	const AthrillDmaLayout *l = d->layout;
	uint32 offset;
	std_bool mux;
	if (!athrill_dma_access(d, address, size, &offset, &mux)) {
		return -1;
	}
	if (mux) {
		uint32 n = (offset - l->chcfg) / 4U;
		if (n < l->channels) {
			if (data & l->chcfg_refuse) {
				return -1;
			}
			athrill_dma_route(d, n, data & l->chcfg_keep);
		}
	} else if (athrill_dma_control(d, offset, size, (uint32)data)) {
		return -1;
	}
	athrill_dma_irq(d, FALSE);
	athrill_dma_wake(d);
	return 0;
}

#endif
