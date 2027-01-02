/* SPDX-License-Identifier: MIT */
/* An SPI master with a FIFO of words in each direction, where commands wait in line with the data. */
/* Shaped by one part so far. */
#ifndef ATHRILL_SPI_FIFO_IMPL_H
#define ATHRILL_SPI_FIFO_IMPL_H

#include "athrill_part.h"
#include "spi_bus.h"

#include <stdlib.h>
#include <string.h>

enum { ATHRILL_SPI_DEPTH = 16, ATHRILL_SPI_REGS = 32 };

typedef struct {
	uint32 window, minimum_region, depth;
	uint32 verid, param, cr, sr, ier, der, cfgr0, cfgr1, dmr0, dmr1, ccr, fcr, fsr, tcr, tdr, rsr, rdr;
	uint32 men, rst, rtf, rrf, tdf, rdf, wcf, fcf, tcf, mbf, tdde, rdde, master;
	uint32 txwater, rxwater, txcount, rxcount, framesz, sof, rxempty;
	uint32 reset[ATHRILL_SPI_REGS], keep[ATHRILL_SPI_REGS], refuse[ATHRILL_SPI_REGS];
} AthrillSpiLayout;

typedef struct {
	uint32 words[ATHRILL_SPI_DEPTH];
	uint8 commands[ATHRILL_SPI_DEPTH];	/* 1: the word is for the command register */
	uint32 head, count;
} AthrillSpiWords;

typedef struct {
	const AthrillSpiLayout *layout;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine line;
	SpiBus bus;
	uint64 base;
	uint32 regs[ATHRILL_SPI_REGS];
	AthrillSpiWords tx, rx;
	std_bool tx_told, rx_told, irq_told;	/* the levels the others know */
} AthrillSpiFifo;

static inline uint32 athrill_spi_field(uint32 word, uint32 mask)
{
	return (word & mask) / (mask & (0U - mask));
}

static inline uint32 athrill_spi_place(uint32 value, uint32 mask)
{
	return (value * (mask & (0U - mask))) & mask;
}

static inline uint32 *athrill_spi_reg(AthrillSpiFifo *s, uint32 offset)
{
	return &s->regs[offset / 4U];
}

static inline uint32 athrill_spi_value(const AthrillSpiFifo *s, uint32 offset)
{
	return s->regs[offset / 4U];
}

/* The caller has looked that there is room, or a word. */
static inline void athrill_spi_push(AthrillSpiWords *f, uint32 word, std_bool command)
{
	uint32 at = (f->head + f->count) % ATHRILL_SPI_DEPTH;
	f->words[at] = word;
	f->commands[at] = command ? 1U : 0U;
	f->count++;
}

static inline uint32 athrill_spi_pop(AthrillSpiWords *f)
{
	uint32 word = f->words[f->head];
	f->head = (f->head + 1U) % ATHRILL_SPI_DEPTH;
	f->count--;
	return word;
}

static inline std_bool athrill_spi_runs(const AthrillSpiFifo *s)
{
	uint32 cr = athrill_spi_value(s, s->layout->cr);
	return (cr & s->layout->men) && !(cr & s->layout->rst);
}

static inline uint32 athrill_spi_status(const AthrillSpiFifo *s)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 fcr = athrill_spi_value(s, l->fcr);
	uint32 status = athrill_spi_value(s, l->sr);
	if (s->tx.count <= athrill_spi_field(fcr, l->txwater)) {
		status |= l->tdf;
	}
	if (s->rx.count > athrill_spi_field(fcr, l->rxwater)) {
		status |= l->rdf;
	}
	if (s->tx.count && athrill_spi_runs(s)) {
		status |= l->mbf;
	}
	return status;
}

/* Who is told can come back here, so each level is looked up again after each one that was told. */
static inline void athrill_spi_tell(AthrillSpiFifo *s)
{
	const AthrillSpiLayout *l = s->layout;
	if (!s->resources) {
		return;
	}
	for (;;) {
		uint32 status = athrill_spi_status(s);
		uint32 der = athrill_spi_value(s, l->der);
		std_bool rx = (der & l->rdde) && (status & l->rdf);
		std_bool tx = (der & l->tdde) && (status & l->tdf);
		std_bool irq = (status & athrill_spi_value(s, l->ier)) != 0U;
		if (rx != s->rx_told) {
			s->rx_told = rx;
			(void)s->resources->dma_request(s->context, "rx", rx);
		} else if (tx != s->tx_told) {
			s->tx_told = tx;
			(void)s->resources->dma_request(s->context, "tx", tx);
		} else if (irq != s->irq_told) {
			s->irq_told = irq;
			if (irq) {
				s->resources->request_tick(s->context);
			}
			(void)s->bus.target_ops->irq_set(s->bus.target, s->line, irq);
		} else {
			return;
		}
	}
}

static inline uint32 athrill_spi_word(AthrillSpiFifo *s, uint32 word)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 bits = athrill_spi_field(athrill_spi_value(s, l->tcr), l->framesz) + 1U;
	uint64 now = s->bus.target_ops->time_now(s->bus.target);
	uint32 received = 0;
	while (bits) {
		bits -= 8U;
		received = (received << 8) | spi_bus_exchange_at(&s->bus, (uint8)(word >> bits), now);
	}
	return received;
}

/* What waits goes out, as long as there is room for what comes back. */
static inline void athrill_spi_run(AthrillSpiFifo *s)
{
	const AthrillSpiLayout *l = s->layout;
	std_bool moved = FALSE;
	if (!athrill_spi_runs(s)) {
		return;
	}
	while (s->tx.count) {
		if (s->tx.commands[s->tx.head]) {
			*athrill_spi_reg(s, l->tcr) = athrill_spi_pop(&s->tx);
			continue;
		}
		if (s->rx.count >= l->depth) {
			return;
		}
		athrill_spi_push(&s->rx, athrill_spi_word(s, athrill_spi_pop(&s->tx)), FALSE);
		*athrill_spi_reg(s, l->sr) |= l->wcf | l->fcf;
		moved = TRUE;
	}
	if (moved) {
		*athrill_spi_reg(s, l->sr) |= l->tcf;
	}
}

static inline std_bool athrill_spi_frame_ok(const AthrillSpiLayout *l, uint32 tcr)
{
	uint32 bits = athrill_spi_field(tcr, l->framesz) + 1U;
	return bits <= 32U && bits % 8U == 0U;
}

static inline void athrill_spi_clear(AthrillSpiFifo *s)
{
	uint32 cr = athrill_spi_value(s, s->layout->cr);
	memcpy(s->regs, s->layout->reset, sizeof(s->regs));
	*athrill_spi_reg(s, s->layout->cr) = cr;
	memset(&s->tx, 0, sizeof(s->tx));
	memset(&s->rx, 0, sizeof(s->rx));
}

static inline sint32 athrill_spi_control(AthrillSpiFifo *s, uint32 value)
{
	const AthrillSpiLayout *l = s->layout;
	if ((value & l->men) && !(value & l->rst) && !(athrill_spi_value(s, l->cfgr1) & l->master)) {
		return -1;
	}
	*athrill_spi_reg(s, l->cr) = value & l->keep[l->cr / 4U];
	if (value & l->rst) {
		athrill_spi_clear(s);
	}
	if (value & l->rtf) {
		memset(&s->tx, 0, sizeof(s->tx));
	}
	if (value & l->rrf) {
		memset(&s->rx, 0, sizeof(s->rx));
	}
	return 0;
}

static inline sint32 athrill_spi_store(AthrillSpiFifo *s, uint32 offset, uint32 value)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 word = offset / 4U;
	if (offset == l->cr) {
		return athrill_spi_control(s, value);
	}
	if (athrill_spi_value(s, l->cr) & l->rst) {
		return 0;
	}
	if (value & l->refuse[word]) {
		return -1;
	}
	value &= l->keep[word];
	if (offset == l->sr) {
		s->regs[word] &= ~value;
	} else if (offset == l->tcr) {
		if (!athrill_spi_frame_ok(l, value)) {
			return -1;
		}
		if (!s->tx.count) {
			s->regs[word] = value;
		} else if (s->tx.count < l->depth) {
			athrill_spi_push(&s->tx, value, TRUE);
		}
	} else if (offset == l->cfgr1 && !(value & l->master) && athrill_spi_runs(s)) {
		return -1;
	} else if (l->keep[word]) {
		s->regs[word] = value;
	}
	return 0;
}

static inline std_bool athrill_spi_access(const AthrillSpiFifo *s, uint64 address, uint32 size, uint32 *offset)
{
	const AthrillSpiLayout *l = s->layout;
	if (address < s->base || address - s->base >= l->window || address % 4U) {
		return FALSE;
	}
	*offset = (uint32)(address - s->base);
	return size == 4U || ((size == 1U || size == 2U) && (*offset == l->tdr || *offset == l->rdr));
}

static inline sint32 athrill_spi_read(AthrillSpiFifo *s, uint64 address, uint32 size, uint64 *result)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 offset;
	if (!result || !athrill_spi_access(s, address, size, &offset)) {
		return -1;
	}
	if (offset == l->sr) {
		*result = athrill_spi_status(s);
	} else if (offset == l->rdr) {
		uint32 word = 0;
		if (s->rx.count) {
			word = athrill_spi_pop(&s->rx);
			athrill_spi_run(s);
			athrill_spi_tell(s);
		}
		*result = word & ((1ULL << (size * 8U)) - 1U);
	} else if (offset == l->fsr) {
		*result = athrill_spi_place(s->tx.count, l->txcount) | athrill_spi_place(s->rx.count, l->rxcount);
	} else if (offset == l->rsr) {
		*result = s->rx.count ? l->sof : l->rxempty;
	} else {
		*result = offset / 4U < ATHRILL_SPI_REGS ? s->regs[offset / 4U] : 0U;
	}
	return 0;
}

static inline sint32 athrill_spi_write(AthrillSpiFifo *s, uint64 address, uint32 size, uint64 data)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 offset;
	if (!athrill_spi_access(s, address, size, &offset)) {
		return -1;
	}
	if (offset == l->tdr) {
		if (s->tx.count < l->depth && !(athrill_spi_value(s, l->cr) & l->rst)) {
			athrill_spi_push(&s->tx, (uint32)(data & ((1ULL << (size * 8U)) - 1U)), FALSE);
		}
	} else if (offset / 4U < ATHRILL_SPI_REGS && athrill_spi_store(s, offset, (uint32)data)) {
		return -1;
	}
	athrill_spi_run(s);
	athrill_spi_tell(s);
	return 0;
}

/* Only while the line is high: again for a handler that came back without taking the cause away. */
static inline sint32 athrill_spi_tick(AthrillSpiFifo *s, uint64 cycle, AthrillDeviceTickResult *result)
{
	(void)cycle;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (s->irq_told) {
		if (!s->bus.target_ops->irq_is_active(s->bus.target, s->line)) {
			(void)s->bus.target_ops->irq_set(s->bus.target, s->line, TRUE);
		}
		result->next_event_interval = 1U;
	}
	return 0;
}

static inline sint32 athrill_spi_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillSpiLayout *layout)
{
	AthrillSpiFifo *s = calloc(1U, size);
	if (!s || !args->target_ops || layout->depth > ATHRILL_SPI_DEPTH ||
	    athrill_part_region(args->node, "SPI", layout->minimum_region, &s->base)) {
		free(s);
		return -1;
	}
	s->layout = layout;
	s->bus.target_ops = args->target_ops;
	s->bus.target = args->target;
	*instance = s;
	return 0;
}

static inline void athrill_spi_destroy(AthrillSpiFifo *s)
{
	spi_bus_destroy(&s->bus);
	free(s);
}

static inline sint32 athrill_spi_connect(AthrillSpiFifo *s, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceTargetOps *ops = s->bus.target_ops;
	if (!ops->time_now || !ops->irq_set || !ops->irq_is_active || !args->resources->dma_request ||
	    !args->resources->request_tick ||
	    args->resources->get_interrupt(args->context, NULL, 0U, &s->line) || spi_bus_connect(&s->bus, args)) {
		return -1;
	}
	s->resources = args->resources;
	s->context = args->context;
	return 0;
}

static inline sint32 athrill_spi_reset(AthrillSpiFifo *s)
{
	*athrill_spi_reg(s, s->layout->cr) = 0;
	athrill_spi_clear(s);
	spi_bus_reset(&s->bus);
	athrill_spi_tell(s);
	return 0;
}

static inline void athrill_spi_state_tx(AthrillSpiFifo *s, const AthrillStateIo *io)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 head = io->mode == ATHRILL_STATE_LOAD ? 0U : s->tx.head;
	uint32 count = ATHRILL_STATE_U32(io, s, tx.count, l->depth);
	for (uint32 i = 0; i < count; i++) {
		uint32 at = (head + i) % ATHRILL_SPI_DEPTH;
		uint32 word = ATHRILL_STATE_U32(io, s, tx.words[at], UINT32_MAX);
		if (ATHRILL_STATE_U8(io, s, tx.commands[at], 1U) &&
		    ((word & ~l->keep[l->tcr / 4U]) || !athrill_spi_frame_ok(l, word))) {
			io->refuse(io->context, "Invalid command");
		}
	}
}

static inline void athrill_spi_state_rx(AthrillSpiFifo *s, const AthrillStateIo *io)
{
	uint32 head = io->mode == ATHRILL_STATE_LOAD ? 0U : s->rx.head;
	uint32 count = ATHRILL_STATE_U32(io, s, rx.count, s->layout->depth);
	for (uint32 i = 0; i < count; i++) {
		uint32 at = (head + i) % ATHRILL_SPI_DEPTH;
		ATHRILL_STATE_U32(io, s, rx.words[at], UINT32_MAX);
	}
}

static inline void athrill_spi_state_arrays(AthrillSpiFifo *s, const AthrillStateIo *io)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 kept[ATHRILL_SPI_REGS] = {0};
	for (uint32 n = 0; n < ATHRILL_SPI_REGS; n++) {
		if (l->keep[n]) {
			kept[n] = ATHRILL_STATE_U32(io, s, regs[n], UINT32_MAX);
			athrill_part_check_bits(io, kept[n], l->keep[n], "Invalid register");
		}
	}
	if (!athrill_spi_frame_ok(l, kept[l->tcr / 4U])) {
		io->refuse(io->context, "Invalid frame size");
	}
	if ((kept[l->cr / 4U] & l->men) && !(kept[l->cr / 4U] & l->rst) && !(kept[l->cfgr1 / 4U] & l->master)) {
		io->refuse(io->context, "Not a master");
	}
	athrill_spi_state_tx(s, io);
	athrill_spi_state_rx(s, io);
	spi_bus_state(&s->bus, io);
}

/* The others keep what they were told, so it is worked out again and not told. */
static inline void athrill_spi_loaded(AthrillSpiFifo *s)
{
	const AthrillSpiLayout *l = s->layout;
	uint32 status = athrill_spi_status(s);
	s->tx.head = 0;
	s->rx.head = 0;
	s->rx_told = (athrill_spi_value(s, l->der) & l->rdde) && (status & l->rdf);
	s->tx_told = (athrill_spi_value(s, l->der) & l->tdde) && (status & l->tdf);
	s->irq_told = (status & athrill_spi_value(s, l->ier)) != 0U;
	spi_bus_loaded(&s->bus);
}

#endif
