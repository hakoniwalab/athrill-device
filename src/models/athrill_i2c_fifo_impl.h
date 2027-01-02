/* SPDX-License-Identifier: MIT */
/* An I2C master that takes its commands and its data from one FIFO and gives what it reads in another. */
/* Shaped by one part so far. */
#ifndef ATHRILL_I2C_FIFO_IMPL_H
#define ATHRILL_I2C_FIFO_IMPL_H

#include "athrill_part.h"

#include <stdlib.h>
#include <string.h>

enum { ATHRILL_I2C_DEPTH = 4, ATHRILL_I2C_REGS = 32 };

/* What is on the wires. */
enum { ATHRILL_I2C_NOTHING, ATHRILL_I2C_ADDRESS, ATHRILL_I2C_SEND, ATHRILL_I2C_RECEIVE, ATHRILL_I2C_STOP, ATHRILL_I2C_STEPS };

/* The commands, above the 8 bits of data. */
enum { ATHRILL_I2C_CMD_SEND, ATHRILL_I2C_CMD_RECEIVE, ATHRILL_I2C_CMD_STOP, ATHRILL_I2C_CMD_DISCARD,
       ATHRILL_I2C_CMD_START, ATHRILL_I2C_CMD_START_NACK, ATHRILL_I2C_CMDS };

typedef struct {
	uint32 window, minimum_region, depth;
	uint32 verid, param, cr, sr, ier, der, cfgr0, cfgr1, cfgr2, cfgr3, dmr, ccr0, ccr1, fcr, fsr, tdr, rdr;
	uint32 men, rst, rtf, rrf, tdf, rdf, epf, sdf, ndf, fef, mbf, bbf, tdde, rdde;
	uint32 prescale, autostop, ignack, filtscl, clklo, clkhi, txwater, rxwater, txcount, rxcount, rxempty;
	uint32 reset[ATHRILL_I2C_REGS], keep[ATHRILL_I2C_REGS], refuse[ATHRILL_I2C_REGS];
} AthrillI2cLayout;

typedef struct {
	uint16 words[ATHRILL_I2C_DEPTH];
	uint32 head, count;
} AthrillI2cWords;

typedef struct {
	const AthrillI2cLayout *layout;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine line;
	uint64 base;
	uint32 clock_hz;
	uint32 regs[ATHRILL_I2C_REGS];
	AthrillI2cWords tx, rx;
	uint32 step;		/* what is on the wires, until due */
	uint32 word;		/* the command of an address or a byte to send */
	uint64 due;
	uint32 left;		/* bytes of a receive command that have not come yet */
	std_bool discard;
	std_bool started;	/* between a START and its STOP */
	std_bool reading;
	std_bool answered;	/* a chip gave an ACK to this address */
	uint32 address;
	const AthrillDeviceI2cPeripheralOps *chip;	/* NULL: nobody answered */
	void *chip_instance;
	std_bool dma_told, irq_told;	/* the levels the others know */
	std_bool asked;			/* for the DMA, in this tick */
	const uint64 *moment;		/* the time of what is being caught up with; NULL: now */
} AthrillI2cFifo;

static inline uint32 athrill_i2c_field(uint32 word, uint32 mask)
{
	return (word & mask) / (mask & (0U - mask));
}

static inline uint32 athrill_i2c_place(uint32 value, uint32 mask)
{
	return (value * (mask & (0U - mask))) & mask;
}

static inline uint32 *athrill_i2c_reg(AthrillI2cFifo *b, uint32 offset)
{
	return &b->regs[offset / 4U];
}

static inline uint32 athrill_i2c_value(const AthrillI2cFifo *b, uint32 offset)
{
	return b->regs[offset / 4U];
}

/* The caller has looked that there is room, or a word. */
static inline void athrill_i2c_push(AthrillI2cWords *f, uint32 word)
{
	f->words[(f->head + f->count) % ATHRILL_I2C_DEPTH] = (uint16)word;
	f->count++;
}

static inline uint32 athrill_i2c_pop(AthrillI2cWords *f)
{
	uint32 word = f->words[f->head];
	f->head = (f->head + 1U) % ATHRILL_I2C_DEPTH;
	f->count--;
	return word;
}

/* Who is told while something is caught up with answers at that time, and not at the time of the clock. */
static inline uint64 athrill_i2c_now(const AthrillI2cFifo *b)
{
	return b->moment ? *b->moment : b->ops->time_now(b->target);
}

static inline std_bool athrill_i2c_runs(const AthrillI2cFifo *b)
{
	uint32 cr = athrill_i2c_value(b, b->layout->cr);
	return (cr & b->layout->men) && !(cr & b->layout->rst);
}

static inline uint32 athrill_i2c_status(const AthrillI2cFifo *b)
{
	const AthrillI2cLayout *l = b->layout;
	uint32 fcr = athrill_i2c_value(b, l->fcr);
	uint32 status = athrill_i2c_value(b, l->sr);
	if (b->tx.count <= athrill_i2c_field(fcr, l->txwater)) {
		status |= l->tdf;
	}
	if (b->rx.count > athrill_i2c_field(fcr, l->rxwater)) {
		status |= l->rdf;
	}
	if (b->started || b->step != ATHRILL_I2C_NOTHING) {
		status |= l->mbf | l->bbf;
	}
	return status;
}

static inline std_bool athrill_i2c_wants_dma(const AthrillI2cFifo *b)
{
	uint32 status = athrill_i2c_status(b);
	uint32 der = athrill_i2c_value(b, b->layout->der);
	return ((der & b->layout->tdde) && (status & b->layout->tdf)) ||
		((der & b->layout->rdde) && (status & b->layout->rdf));
}

static inline std_bool athrill_i2c_wants_irq(const AthrillI2cFifo *b)
{
	return (athrill_i2c_status(b) & athrill_i2c_value(b, b->layout->ier)) != 0U;
}

/* Who is told can come back here, so each level is looked up again after each one that was told. */
static inline void athrill_i2c_report(AthrillI2cFifo *b)
{
	if (!b->resources) {
		return;
	}
	for (;;) {
		std_bool dma = athrill_i2c_wants_dma(b);
		std_bool irq = athrill_i2c_wants_irq(b);
		if (dma != b->dma_told) {
			b->dma_told = dma;
			b->asked = b->asked || dma;
			(void)b->resources->dma_request(b->context, "rx-tx", dma);
		} else if (irq != b->irq_told) {
			b->irq_told = irq;
			if (irq) {
				b->resources->request_tick(b->context);
			}
			(void)b->ops->irq_set(b->target, b->line, irq);
		} else {
			return;
		}
	}
}

/* How long this many periods of SCL take, in clocks of the target. */
static inline uint64 athrill_i2c_time(const AthrillI2cFifo *b, uint32 periods)
{
	const AthrillI2cLayout *l = b->layout;
	uint32 ccr = athrill_i2c_value(b, l->ccr0);
	uint32 shift = athrill_i2c_field(athrill_i2c_value(b, l->cfgr1), l->prescale);
	uint32 filter = athrill_i2c_field(athrill_i2c_value(b, l->cfgr2), l->filtscl);
	uint64 period = athrill_i2c_field(ccr, l->clklo) + athrill_i2c_field(ccr, l->clkhi) + 2U + ((2U + filter) >> shift);
	uint64 clocks = (periods * period) << shift;
	return (clocks * b->ops->time_frequency_hz(b->target) + b->clock_hz - 1U) / b->clock_hz;
}

static inline void athrill_i2c_begin(AthrillI2cFifo *b, uint32 step, uint32 periods, uint64 now)
{
	b->step = step;
	b->due = now + athrill_i2c_time(b, periods);
	if (b->resources) {
		b->resources->request_tick(b->context);
	}
}

/* The next command of the FIFO. */
static inline void athrill_i2c_command(AthrillI2cFifo *b, uint64 now)
{
	const AthrillI2cLayout *l = b->layout;
	uint32 word = athrill_i2c_pop(&b->tx);
	uint32 command = word >> 8;
	if (command == ATHRILL_I2C_CMD_START || command == ATHRILL_I2C_CMD_START_NACK) {
		if (b->started) {
			*athrill_i2c_reg(b, l->sr) |= l->epf;
		}
		b->word = word;
		athrill_i2c_begin(b, ATHRILL_I2C_ADDRESS, 10U, now);
	} else if (!b->started) {
		if (command != ATHRILL_I2C_CMD_STOP) {
			*athrill_i2c_reg(b, l->sr) |= l->fef;
		}
	} else if (command == ATHRILL_I2C_CMD_SEND) {
		b->word = word;
		athrill_i2c_begin(b, ATHRILL_I2C_SEND, 9U, now);
	} else if (command == ATHRILL_I2C_CMD_STOP) {
		athrill_i2c_begin(b, ATHRILL_I2C_STOP, 1U, now);
	} else {
		b->left = (word & 0xffU) + 1U;
		b->discard = command == ATHRILL_I2C_CMD_DISCARD;
	}
}

static inline std_bool athrill_i2c_stuck(const AthrillI2cFifo *b)
{
	const AthrillI2cLayout *l = b->layout;
	uint32 flags = athrill_i2c_value(b, l->cfgr1) & l->ignack ? l->fef : l->fef | l->ndf;
	return (athrill_i2c_value(b, l->sr) & flags) != 0U;
}

/* Puts the next thing on the wires, if they are free and there is one. */
static inline void athrill_i2c_next(AthrillI2cFifo *b, uint64 now)
{
	const AthrillI2cLayout *l = b->layout;
	while (b->step == ATHRILL_I2C_NOTHING && athrill_i2c_runs(b)) {
		if (athrill_i2c_stuck(b)) {
			b->left = 0;
			if (b->started) {
				athrill_i2c_begin(b, ATHRILL_I2C_STOP, 1U, now);
			}
			return;
		}
		if (b->left) {
			if (b->discard || b->rx.count < l->depth) {
				athrill_i2c_begin(b, ATHRILL_I2C_RECEIVE, 9U, now);
			}
			return;
		}
		if (b->tx.count) {
			athrill_i2c_command(b, now);
		} else if (b->started && (athrill_i2c_value(b, l->cfgr1) & l->autostop)) {
			athrill_i2c_begin(b, ATHRILL_I2C_STOP, 1U, now);
		} else {
			return;
		}
	}
}

static inline void athrill_i2c_leave(AthrillI2cFifo *b)
{
	if (b->chip) {
		b->chip->stop(b->chip_instance);
	}
	b->chip = NULL;
}

/* The chip at the address, if it takes single bytes. */
static inline const AthrillDeviceI2cPeripheralOps *athrill_i2c_find(const AthrillI2cFifo *b, void **instance)
{
	const AthrillDeviceI2cPeripheralOps *chip = NULL;
	if (b->resources->get_i2c_peripheral(b->context, (uint16)b->address, &chip, instance) || !chip->start ||
	    !chip->write_byte || !chip->read_byte || !chip->stop) {
		return NULL;
	}
	return chip;
}

static inline void athrill_i2c_called(AthrillI2cFifo *b)
{
	uint32 address = (b->word & 0xffU) >> 1;
	std_bool nack_wanted = b->word >> 8 == ATHRILL_I2C_CMD_START_NACK;
	const AthrillDeviceI2cPeripheralOps *chip;
	void *instance = NULL;
	if (b->answered && b->address != address) {
		athrill_i2c_leave(b);
	}
	b->address = address;
	b->reading = (b->word & 1U) != 0U;
	b->started = TRUE;
	chip = athrill_i2c_find(b, &instance);
	b->answered = chip && chip->start(instance, b->reading);
	b->chip = b->answered ? chip : NULL;
	b->chip_instance = instance;
	if (b->answered == nack_wanted) {
		*athrill_i2c_reg(b, b->layout->sr) |= b->layout->ndf;
	}
}

/* What was on the wires is over. */
static inline void athrill_i2c_done(AthrillI2cFifo *b)
{
	const AthrillI2cLayout *l = b->layout;
	uint32 step = b->step;
	b->step = ATHRILL_I2C_NOTHING;
	if (step == ATHRILL_I2C_ADDRESS) {
		athrill_i2c_called(b);
	} else if (step == ATHRILL_I2C_SEND) {
		if (b->chip && !b->reading) {
			b->chip->write_byte(b->chip_instance, (uint8)b->word);
		} else {
			*athrill_i2c_reg(b, l->sr) |= l->ndf;
		}
	} else if (step == ATHRILL_I2C_RECEIVE) {
		uint32 data = b->chip && b->reading ? b->chip->read_byte(b->chip_instance) : 0xffU;
		b->left--;
		if (!b->discard) {
			athrill_i2c_push(&b->rx, data);
		}
	} else {
		athrill_i2c_leave(b);
		b->started = FALSE;
		*athrill_i2c_reg(b, l->sr) |= l->epf | l->sdf;
	}
}

/* Everything that is over by now, each thing at its own time, however late this is asked. */
static inline void athrill_i2c_settle(AthrillI2cFifo *b, uint64 now)
{
	while (!b->moment && b->step != ATHRILL_I2C_NOTHING && now >= b->due) {
		uint64 due = b->due;
		b->moment = &due;
		athrill_i2c_done(b);
		athrill_i2c_report(b);
		athrill_i2c_next(b, due);
		athrill_i2c_report(b);
		b->moment = NULL;
	}
}

static inline void athrill_i2c_clear(AthrillI2cFifo *b)
{
	uint32 cr = athrill_i2c_value(b, b->layout->cr);
	athrill_i2c_leave(b);
	memcpy(b->regs, b->layout->reset, sizeof(b->regs));
	*athrill_i2c_reg(b, b->layout->cr) = cr;
	memset(&b->tx, 0, sizeof(b->tx));
	memset(&b->rx, 0, sizeof(b->rx));
	b->step = ATHRILL_I2C_NOTHING;
	b->left = 0;
	b->started = FALSE;
}

static inline void athrill_i2c_control(AthrillI2cFifo *b, uint32 value)
{
	const AthrillI2cLayout *l = b->layout;
	*athrill_i2c_reg(b, l->cr) = value & l->keep[l->cr / 4U];
	if (value & l->rst) {
		athrill_i2c_clear(b);
	}
	if (value & l->rtf) {
		memset(&b->tx, 0, sizeof(b->tx));
	}
	if (value & l->rrf) {
		memset(&b->rx, 0, sizeof(b->rx));
	}
}

static inline sint32 athrill_i2c_store(AthrillI2cFifo *b, uint32 offset, uint32 value)
{
	const AthrillI2cLayout *l = b->layout;
	uint32 word = offset / 4U;
	if (offset == l->cr) {
		athrill_i2c_control(b, value);
		return 0;
	}
	if (athrill_i2c_value(b, l->cr) & l->rst) {
		return 0;
	}
	if (offset == l->tdr) {
		value &= 0x7ffU;	/* data, and 3 bits of command */
		if (value >> 8 >= ATHRILL_I2C_CMDS) {
			return -1;
		}
		if (b->tx.count < l->depth) {
			athrill_i2c_push(&b->tx, value);
		}
		return 0;
	}
	if (value & l->refuse[word]) {
		return -1;
	}
	value &= l->keep[word];
	if (offset == l->sr) {
		b->regs[word] &= ~value;
	} else if (l->keep[word]) {
		b->regs[word] = value;
	}
	return 0;
}

static inline std_bool athrill_i2c_access(const AthrillI2cFifo *b, uint64 address, uint32 size, uint32 *offset)
{
	const AthrillI2cLayout *l = b->layout;
	if (address < b->base || address - b->base >= l->window || address % 4U) {
		return FALSE;
	}
	*offset = (uint32)(address - b->base);
	return size == 4U || ((size == 1U || size == 2U) && (*offset == l->tdr || *offset == l->rdr || *offset == l->der));
}

static inline sint32 athrill_i2c_read(AthrillI2cFifo *b, uint64 address, uint32 size, uint64 *result)
{
	const AthrillI2cLayout *l = b->layout;
	uint64 now = athrill_i2c_now(b);
	uint32 offset, word;
	if (!result || !athrill_i2c_access(b, address, size, &offset)) {
		return -1;
	}
	athrill_i2c_settle(b, now);
	word = offset / 4U < ATHRILL_I2C_REGS ? b->regs[offset / 4U] : 0U;
	if (offset == l->sr) {
		word = athrill_i2c_status(b);
	} else if (offset == l->fsr) {
		word = athrill_i2c_place(b->tx.count, l->txcount) | athrill_i2c_place(b->rx.count, l->rxcount);
	} else if (offset == l->rdr) {
		word = l->rxempty;
		if (b->rx.count) {
			word = athrill_i2c_pop(&b->rx);
			athrill_i2c_next(b, now);
			athrill_i2c_report(b);
		}
	}
	*result = word & ((1ULL << (size * 8U)) - 1U);
	return 0;
}

static inline sint32 athrill_i2c_write(AthrillI2cFifo *b, uint64 address, uint32 size, uint64 data)
{
	uint64 now = athrill_i2c_now(b);
	uint32 offset;
	if (!athrill_i2c_access(b, address, size, &offset)) {
		return -1;
	}
	athrill_i2c_settle(b, now);
	if (offset / 4U < ATHRILL_I2C_REGS &&
	    athrill_i2c_store(b, offset, (uint32)(data & ((1ULL << (size * 8U)) - 1U)))) {
		return -1;
	}
	athrill_i2c_next(b, now);
	athrill_i2c_report(b);
	return 0;
}

/* While the line is high, again each time: a handler can come back without taking the cause away. */
static inline sint32 athrill_i2c_tick(AthrillI2cFifo *b, uint64 cycle, AthrillDeviceTickResult *result)
{
	b->asked = FALSE;
	athrill_i2c_settle(b, cycle);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = b->step != ATHRILL_I2C_NOTHING ? b->due - cycle : ATHRILL_DEVICE_NO_EVENT;
	if (b->irq_told) {
		if (!b->ops->irq_is_active(b->target, b->line)) {
			(void)b->ops->irq_set(b->target, b->line, TRUE);
		}
		result->next_event_interval = 1U;
	}
	/* A DMA that had its turn already has to have another one before a CPU that sleeps skips to the next event. */
	if (b->asked) {
		result->next_event_interval = 1U;
	}
	return 0;
}

static inline sint32 athrill_i2c_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillI2cLayout *layout)
{
	AthrillI2cFifo *b = calloc(1U, size);
	if (!b || !args->target_ops || layout->depth > ATHRILL_I2C_DEPTH ||
	    athrill_part_region(args->node, "I2C", layout->minimum_region, &b->base)) {
		free(b);
		return -1;
	}
	b->clock_hz = athrill_part_number(args->node, "clock-frequency", 0U);
	if (!b->clock_hz) {
		fprintf(stderr, "I2C %s: needs clock-frequency\n", args->node->path ? args->node->path : "");
		free(b);
		return -1;
	}
	b->layout = layout;
	b->ops = args->target_ops;
	b->target = args->target;
	*instance = b;
	return 0;
}

static inline sint32 athrill_i2c_connect(AthrillI2cFifo *b, const AthrillDeviceConnectArgs *args)
{
	if (!b->ops->time_now || !b->ops->time_frequency_hz || !b->ops->irq_set || !b->ops->irq_is_active ||
	    !args->resources->dma_request || !args->resources->request_tick || !args->resources->get_i2c_peripheral ||
	    args->resources->get_interrupt(args->context, NULL, 0U, &b->line)) {
		return -1;
	}
	b->resources = args->resources;
	b->context = args->context;
	return 0;
}

static inline sint32 athrill_i2c_reset(AthrillI2cFifo *b)
{
	*athrill_i2c_reg(b, b->layout->cr) = 0;
	athrill_i2c_clear(b);
	athrill_i2c_report(b);
	return 0;
}

/* TRUE: what was read has no room for more. */
static inline std_bool athrill_i2c_state_words(AthrillI2cFifo *b, const AthrillStateIo *io)
{
	uint32 head = io->mode == ATHRILL_STATE_LOAD ? 0U : b->tx.head;
	uint32 count = ATHRILL_STATE_U32(io, b, tx.count, b->layout->depth);
	for (uint32 i = 0; i < count; i++) {
		uint32 at = (head + i) % ATHRILL_I2C_DEPTH;
		ATHRILL_STATE_U16(io, b, tx.words[at], (ATHRILL_I2C_CMDS << 8) - 1U);
	}
	head = io->mode == ATHRILL_STATE_LOAD ? 0U : b->rx.head;
	count = ATHRILL_STATE_U32(io, b, rx.count, b->layout->depth);
	for (uint32 i = 0; i < count; i++) {
		uint32 at = (head + i) % ATHRILL_I2C_DEPTH;
		ATHRILL_STATE_U16(io, b, rx.words[at], UINT8_MAX);
	}
	return count == b->layout->depth;
}

static inline void athrill_i2c_state_bus(AthrillI2cFifo *b, const AthrillStateIo *io, std_bool full)
{
	uint32 step = ATHRILL_STATE_U32(io, b, step, ATHRILL_I2C_STEPS - 1U);
	std_bool started, discard = FALSE;
	uint32 left;
	if (step != ATHRILL_I2C_NOTHING) {
		ATHRILL_STATE_U64(io, b, due);
	}
	if (step == ATHRILL_I2C_ADDRESS || step == ATHRILL_I2C_SEND) {
		uint32 word = ATHRILL_STATE_U32(io, b, word, (ATHRILL_I2C_CMDS << 8) - 1U);
		if ((word >> 8 >= ATHRILL_I2C_CMD_START) != (step == ATHRILL_I2C_ADDRESS) ||
		    (step == ATHRILL_I2C_SEND && word >> 8 != ATHRILL_I2C_CMD_SEND)) {
			io->refuse(io->context, "Another command is on the wires");
		}
	}
	left = ATHRILL_STATE_U32(io, b, left, 256U);
	if (left) {
		discard = ATHRILL_STATE_BOOL(io, b, discard);
	}
	started = ATHRILL_STATE_BOOL(io, b, started);
	if (started) {
		ATHRILL_STATE_BOOL(io, b, reading);
		if (ATHRILL_STATE_BOOL(io, b, answered)) {
			ATHRILL_STATE_U32(io, b, address, 0x7fU);
		}
	}
	if (!started && (left || (step != ATHRILL_I2C_NOTHING && step != ATHRILL_I2C_ADDRESS))) {
		io->refuse(io->context, "Nothing was started");
	}
	if (step == ATHRILL_I2C_RECEIVE ? !left || (!discard && full) : left && step != ATHRILL_I2C_NOTHING) {
		io->refuse(io->context, "No byte can come");
	}
}

static inline void athrill_i2c_state_arrays(AthrillI2cFifo *b, const AthrillStateIo *io)
{
	const AthrillI2cLayout *l = b->layout;
	std_bool full;
	for (uint32 n = 0; n < ATHRILL_I2C_REGS; n++) {
		if (l->keep[n]) {
			uint32 kept = ATHRILL_STATE_U32(io, b, regs[n], UINT32_MAX);
			athrill_part_check_bits(io, kept, l->keep[n], "Invalid register");
		}
	}
	full = athrill_i2c_state_words(b, io);
	athrill_i2c_state_bus(b, io, full);
}

/* The others keep what they were told, so it is worked out again and not told. */
static inline void athrill_i2c_loaded(AthrillI2cFifo *b)
{
	b->tx.head = 0;
	b->rx.head = 0;
	b->answered = b->answered && b->started;
	b->chip = b->answered ? athrill_i2c_find(b, &b->chip_instance) : NULL;
	b->dma_told = athrill_i2c_wants_dma(b);
	b->irq_told = athrill_i2c_wants_irq(b);
}

#endif
