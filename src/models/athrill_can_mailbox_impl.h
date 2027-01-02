/* SPDX-License-Identifier: MIT */
/* A CAN controller with mailboxes that can send or receive, as the FlexCAN of NXP. Each has a word with a CODE for its role,
 * an identifier and data. Registers, their bits, and the number of mailboxes come with the part. */
/* Shaped by one part so far. */
#ifndef ATHRILL_CAN_MAILBOX_IMPL_H
#define ATHRILL_CAN_MAILBOX_IMPL_H

#include "athrill_can_line_impl.h"

#include <stdlib.h>

enum { ATHRILL_CAN_REGS = 770, ATHRILL_CAN_MOST = 64, ATHRILL_CAN_RAM = 256, ATHRILL_CAN_BLOCK = 128 };
#define ATHRILL_CAN_NO_MAILBOX ATHRILL_CAN_MOST

/* The words of a mailbox, and the bits of the first. They are the same in every part of this kind. */
enum { ATHRILL_CAN_CS, ATHRILL_CAN_ID, ATHRILL_CAN_DATA, ATHRILL_CAN_WORDS = ATHRILL_CAN_DATA + 16 };
#define ATHRILL_CAN_EDL (1U << 31)
#define ATHRILL_CAN_BRS (1U << 30)
#define ATHRILL_CAN_ESI (1U << 29)
#define ATHRILL_CAN_SRR (1U << 22)
#define ATHRILL_CAN_IDE (1U << 21)
#define ATHRILL_CAN_RTR (1U << 20)
#define ATHRILL_CAN_KIND (ATHRILL_CAN_EDL | ATHRILL_CAN_BRS | ATHRILL_CAN_ESI | ATHRILL_CAN_IDE | ATHRILL_CAN_RTR | 0xf0000U)
#define ATHRILL_CAN_EXTENDED 0x1fffffffU
#define ATHRILL_CAN_STANDARD 0x1ffc0000U
enum { ATHRILL_CAN_RX_FULL = 0x2, ATHRILL_CAN_RX_EMPTY = 0x4, ATHRILL_CAN_RX_OVERRUN = 0x6, ATHRILL_CAN_TX_INACTIVE = 0x8,
	ATHRILL_CAN_TX_ABORT = 0x9, ATHRILL_CAN_TX_DATA = 0xc };

/* Offsets, then bits. A part without CAN FD, or without the long bit timing, has 0 in those bits. */
typedef struct {
	uint32 window, minimum_region, mailboxes, ram, rximr;
	uint32 mcr, ctrl1, timer, rxmgmask, rx14mask, rx15mask, ecr, esr1, imask2, imask1, iflag2, iflag1, ctrl2, rxfgmask, cbt,
		fdctrl, fdcbt;
	uint32 mdis, frz, halt, notrdy, softrst, frzack, wrnen, lpmack, srxdis, irmq, lprioen, aen, fden, maxmb;
	uint32 presdiv, pseg1, pseg2, errmsk, lpb, twrnmsk, lbuf, lom, propseg;
	uint32 rrs, eacen;
	uint32 btf, epresdiv, epropseg, epseg1, epseg2;
	uint32 errint, fltpas, tx, rxwrn, txwrn, idle, ackerr, twrnint, synch;
	uint32 fdrate, mbdsr0, mbdsr1, fpresdiv, fpropseg, fpseg1, fpseg2;
	uint32 reset[ATHRILL_CAN_REGS], keep[ATHRILL_CAN_REGS], refuse[ATHRILL_CAN_REGS];
	uint32 stopped[ATHRILL_CAN_REGS];	/* of what is kept, the bits that only change while the part is stopped */
} AthrillCanLayout;

typedef struct {
	AthrillCanLine line;			/* first: the bus gives it back */
	const AthrillCanLayout *layout;
	AthrillDeviceIrqLine irq;
	uint64 base;

	uint32 regs[ATHRILL_CAN_REGS];
	uint32 rximr[ATHRILL_CAN_MOST];
	uint32 ram[ATHRILL_CAN_RAM];
	uint32 timer;				/* at timer_from, or where it stands */
	uint64 timer_from;
	uint32 locked;				/* a mailbox, or ATHRILL_CAN_NO_MAILBOX */
	uint64 serviced;			/* a bit for each mailbox */
	std_bool holds;				/* a frame waits for the locked mailbox */
	uint32 held[ATHRILL_CAN_WORDS];
	uint32 from;				/* the mailbox, and the frame as it was when it was given away */
	uint32 frame[ATHRILL_CAN_WORDS];
	std_bool owner, aborting;
	uint32 stamp;
	std_bool irq_told;			/* worked out */
} AthrillCanMailboxes;

static inline uint32 athrill_can_field(uint32 word, uint32 mask)
{
	return mask ? (word & mask) / (mask & (0U - mask)) : 0U;
}

static inline uint32 athrill_can_value(const AthrillCanMailboxes *c, uint32 offset)
{
	return c->regs[offset / 4U];
}

/* ---- the mailboxes ---- */

/* They lie in blocks of 512 bytes. With CAN FD a field for each block tells the data of its mailboxes. */
typedef struct {
	uint32 size[2], count[2];
} AthrillCanMap;

static inline AthrillCanMap athrill_can_map(const AthrillCanLayout *l, const uint32 *regs)
{
	AthrillCanMap map;
	for (uint32 b = 0; b < 2U; b++) {
		uint32 code = athrill_can_field(regs[l->fdctrl / 4U], b ? l->mbdsr1 : l->mbdsr0);
		uint32 words = l->mailboxes * 4U, room = words > b * ATHRILL_CAN_BLOCK ? words - b * ATHRILL_CAN_BLOCK : 0U;
		map.size[b] = ATHRILL_CAN_DATA + (2U << (regs[l->mcr / 4U] & l->fden ? code : 0U));
		map.count[b] = (room < ATHRILL_CAN_BLOCK ? room : ATHRILL_CAN_BLOCK) / map.size[b];
	}
	return map;
}

/* Its words, and how many bytes of data it has room for. */
static inline uint32 *athrill_can_mailbox(AthrillCanMailboxes *c, uint32 n, uint32 *room)
{
	AthrillCanMap map = athrill_can_map(c->layout, c->regs);
	uint32 b = n >= map.count[0];
	*room = 4U * (map.size[b] - ATHRILL_CAN_DATA);
	return &c->ram[b * ATHRILL_CAN_BLOCK + (n - (b ? map.count[0] : 0U)) * map.size[b]];
}

/* The mailbox whose first word this is, or ATHRILL_CAN_NO_MAILBOX. */
static inline uint32 athrill_can_first_word_of(const AthrillCanMailboxes *c, uint32 word)
{
	AthrillCanMap map = athrill_can_map(c->layout, c->regs);
	uint32 b = word / ATHRILL_CAN_BLOCK, at = word % ATHRILL_CAN_BLOCK, n = at / map.size[b];
	return at % map.size[b] || n >= map.count[b] ? ATHRILL_CAN_NO_MAILBOX : n + (b ? map.count[0] : 0U);
}

static inline uint32 athrill_can_used(const AthrillCanMailboxes *c)
{
	AthrillCanMap map = athrill_can_map(c->layout, c->regs);
	uint32 asked = athrill_can_field(athrill_can_value(c, c->layout->mcr), c->layout->maxmb) + 1U;
	return asked < map.count[0] + map.count[1] ? asked : map.count[0] + map.count[1];
}

static inline uint32 athrill_can_code(const uint32 *words) { return words[ATHRILL_CAN_CS] >> 24 & 0xfU; }

static inline void athrill_can_set_code(uint32 *words, uint32 code)
{
	words[ATHRILL_CAN_CS] = (words[ATHRILL_CAN_CS] & ~0x0f000000U) | code << 24;
}

static inline void athrill_can_flag(AthrillCanMailboxes *c, uint32 n)
{
	c->regs[(n / 32U ? c->layout->iflag2 : c->layout->iflag1) / 4U] |= 1U << (n % 32U);
}

static inline uint32 athrill_can_bytes(const uint32 *words)
{
	return words[ATHRILL_CAN_CS] & ATHRILL_CAN_RTR ? 0U :
		athrill_can_length((uint8)(words[ATHRILL_CAN_CS] >> 16 & 0xfU), (words[ATHRILL_CAN_CS] & ATHRILL_CAN_EDL) != 0U);
}

/* The data of one frame, as much as there is and as fits. The first byte is the highest of its word. */
static inline void athrill_can_copy(uint32 *to, const uint32 *from, uint32 bytes, uint32 room)
{
	for (uint32 at = 0; at < bytes && at < room; at++) {
		uint32 mask = 0xffU << (24U - 8U * (at % 4U)), word = ATHRILL_CAN_DATA + at / 4U;
		to[word] = (to[word] & ~mask) | (from[word] & mask);
	}
}

/* ---- time ---- */

static inline AthrillCanSettings athrill_can_settings(const AthrillCanLayout *l, const uint32 *regs)
{
	uint32 mcr = regs[l->mcr / 4U], ctrl1 = regs[l->ctrl1 / 4U], cbt = regs[l->cbt / 4U], fdcbt = regs[l->fdcbt / 4U];
	AthrillCanSettings s;
	if (cbt & l->btf) {
		s.bit = (athrill_can_field(cbt, l->epresdiv) + 1U) * (4U + athrill_can_field(cbt, l->epropseg) +
			athrill_can_field(cbt, l->epseg1) + athrill_can_field(cbt, l->epseg2));
	} else {
		s.bit = (athrill_can_field(ctrl1, l->presdiv) + 1U) * (4U + athrill_can_field(ctrl1, l->propseg) +
			athrill_can_field(ctrl1, l->pseg1) + athrill_can_field(ctrl1, l->pseg2));
	}
	s.data_bit = (athrill_can_field(fdcbt, l->fpresdiv) + 1U) * (3U + athrill_can_field(fdcbt, l->fpropseg) +
		athrill_can_field(fdcbt, l->fpseg1) + athrill_can_field(fdcbt, l->fpseg2));
	s.stop = (mcr & l->mdis) || ((mcr & l->frz) && (mcr & l->halt));
	s.loopback = (ctrl1 & l->lpb) != 0U;
	s.listen = (ctrl1 & l->lom) != 0U;
	s.fd = (mcr & l->fden) != 0U;
	return s;
}

static inline uint32 athrill_can_timer(const AthrillCanMailboxes *c, uint64 at)
{
	const AthrillCanLine *line = &c->line;
	if (!line->running || at < c->timer_from) {
		return c->timer;
	}
	return (uint32)(c->timer + athrill_clock_to_units(line->rate, at - c->timer_from, line->clock_hz) /
		athrill_can_settings(c->layout, c->regs).bit) & 0xffffU;
}

/* ---- receiving ---- */

static inline void athrill_can_put_in(AthrillCanMailboxes *c, uint32 n, const uint32 *words)
{
	uint32 room, *mailbox = athrill_can_mailbox(c, n, &room);
	std_bool is_free = athrill_can_code(mailbox) == ATHRILL_CAN_RX_EMPTY || (c->serviced >> n & 1U);
	mailbox[ATHRILL_CAN_CS] = words[ATHRILL_CAN_CS];
	athrill_can_set_code(mailbox, is_free ? ATHRILL_CAN_RX_FULL : ATHRILL_CAN_RX_OVERRUN);
	mailbox[ATHRILL_CAN_ID] = words[ATHRILL_CAN_ID];
	athrill_can_copy(mailbox, words, athrill_can_bytes(words), room);
	c->serviced &= ~((uint64)1U << n);
	athrill_can_flag(c, n);
}

/* What was read can be used again, and a frame that waited goes in. */
static inline void athrill_can_unlock(AthrillCanMailboxes *c)
{
	uint32 n = c->locked, room;
	if (n == ATHRILL_CAN_NO_MAILBOX) {
		return;
	}
	c->locked = ATHRILL_CAN_NO_MAILBOX;
	if (athrill_can_code(athrill_can_mailbox(c, n, &room)) != ATHRILL_CAN_RX_EMPTY) {
		c->serviced |= (uint64)1U << n;
	}
	if (c->holds) {
		c->holds = FALSE;
		athrill_can_put_in(c, n, c->held);
	}
}

/* A program that reads the first word of a mailbox keeps the next frame out of it, until it reads another or the timer. */
static inline void athrill_can_lock(AthrillCanMailboxes *c, uint32 n)
{
	uint32 room, code = athrill_can_code(athrill_can_mailbox(c, n, &room));
	if (c->locked == n) {
		return;
	}
	athrill_can_unlock(c);
	if (code == ATHRILL_CAN_RX_FULL || code == ATHRILL_CAN_RX_OVERRUN ||
	    (code == ATHRILL_CAN_RX_EMPTY && !(athrill_can_value(c, c->layout->mcr) & c->layout->irmq))) {
		c->locked = n;
	}
}

static inline void athrill_can_forget_reads(AthrillCanMailboxes *c)
{
	c->locked = ATHRILL_CAN_NO_MAILBOX;
	c->serviced = 0U;
	c->holds = FALSE;
}

static inline std_bool athrill_can_matches(const AthrillCanMailboxes *c, uint32 n, const uint32 *mailbox, const uint32 *words)
{
	const AthrillCanLayout *l = c->layout;
	uint32 mask = athrill_can_value(c, n == 14U ? l->rx14mask : n == 15U ? l->rx15mask : l->rxmgmask);
	uint32 other = mailbox[ATHRILL_CAN_CS] ^ words[ATHRILL_CAN_CS];
	if (athrill_can_value(c, l->mcr) & l->irmq) {
		mask = c->rximr[n];
	}
	if (!(athrill_can_value(c, l->ctrl2) & l->eacen)) {
		mask = (mask & ATHRILL_CAN_EXTENDED) | 1U << 30;
	}
	if (((other & ATHRILL_CAN_IDE) && (mask & 1U << 30)) || ((other & ATHRILL_CAN_RTR) && (mask & 1U << 31))) {
		return FALSE;
	}
	mask &= words[ATHRILL_CAN_CS] & ATHRILL_CAN_IDE ? ATHRILL_CAN_EXTENDED : ATHRILL_CAN_STANDARD;
	return !((mailbox[ATHRILL_CAN_ID] ^ words[ATHRILL_CAN_ID]) & mask);
}

/* The lowest mailbox that fits. With a mask for each it is the lowest free one, or the last. */
static inline void athrill_can_accept(AthrillCanMailboxes *c, const uint32 *words)
{
	const AthrillCanLayout *l = c->layout;
	uint32 winner = ATHRILL_CAN_NO_MAILBOX, used = athrill_can_used(c);
	if ((words[ATHRILL_CAN_CS] & ATHRILL_CAN_RTR) && !(athrill_can_value(c, l->ctrl2) & l->rrs)) {
		return;
	}
	for (uint32 n = 0; n < used; n++) {
		uint32 room, *mailbox = athrill_can_mailbox(c, n, &room), code = athrill_can_code(mailbox);
		if ((code != ATHRILL_CAN_RX_EMPTY && code != ATHRILL_CAN_RX_FULL && code != ATHRILL_CAN_RX_OVERRUN) ||
		    !athrill_can_matches(c, n, mailbox, words)) {
			continue;
		}
		winner = n;
		if (!(athrill_can_value(c, l->mcr) & l->irmq) || code == ATHRILL_CAN_RX_EMPTY || (c->serviced >> n & 1U)) {
			break;
		}
	}
	if (winner == ATHRILL_CAN_NO_MAILBOX) {
		return;
	}
	if (winner == c->locked) {
		c->holds = TRUE;
		memcpy(c->held, words, sizeof(c->held));
	} else {
		athrill_can_put_in(c, winner, words);
	}
}

/* ---- the line ---- */

static inline AthrillCanSettings athrill_can_line_settings(const AthrillCanLine *line)
{
	const AthrillCanMailboxes *c = (const AthrillCanMailboxes *)line;
	return athrill_can_settings(c->layout, c->regs);
}

static inline AthrillDeviceBusFrame athrill_can_frame_of(const uint32 *words, uint8 *bytes)
{
	AthrillDeviceBusFrame frame = {0};
	uint32 cs = words[ATHRILL_CAN_CS];
	frame.as.can.extended = (cs & ATHRILL_CAN_IDE) != 0U;
	frame.as.can.id = cs & ATHRILL_CAN_IDE ? words[ATHRILL_CAN_ID] & ATHRILL_CAN_EXTENDED : words[ATHRILL_CAN_ID] >> 18 & 0x7ffU;
	frame.as.can.fd = (cs & ATHRILL_CAN_EDL) != 0U;
	frame.as.can.bit_rate_switch = (cs & ATHRILL_CAN_BRS) != 0U;
	frame.as.can.remote = (cs & ATHRILL_CAN_RTR) != 0U;
	frame.as.can.length = cs & ATHRILL_CAN_RTR ? athrill_can_length((uint8)(cs >> 16 & 0xfU), FALSE) : 0U;
	frame.size = athrill_can_bytes(words);
	frame.data = bytes;
	for (uint32 n = 0; n < frame.size; n++) {
		bytes[n] = (uint8)(words[ATHRILL_CAN_DATA + n / 4U] >> (24U - 8U * (n % 4U)));
	}
	return frame;
}

/* The bits of the first word that count for a frame on the line. */
static inline uint32 athrill_can_kind(uint32 cs, std_bool fd, std_bool fast)
{
	if (!fd || !(cs & ATHRILL_CAN_EDL)) {
		return cs & ~(ATHRILL_CAN_EDL | ATHRILL_CAN_BRS | ATHRILL_CAN_ESI);
	}
	return cs & ~(ATHRILL_CAN_RTR | (fast ? 0U : ATHRILL_CAN_BRS));
}

static inline void athrill_can_take_out(const AthrillCanMailboxes *c, uint32 n, uint32 *words)
{
	const AthrillCanLayout *l = c->layout;
	uint32 room;
	const uint32 *mailbox = athrill_can_mailbox((AthrillCanMailboxes *)c, n, &room);
	memset(words, 0, ATHRILL_CAN_WORDS * sizeof(*words));
	words[ATHRILL_CAN_CS] = athrill_can_kind(mailbox[ATHRILL_CAN_CS], (athrill_can_value(c, l->mcr) & l->fden) != 0U,
		(athrill_can_value(c, l->fdctrl) & l->fdrate) != 0U);
	words[ATHRILL_CAN_ID] = mailbox[ATHRILL_CAN_ID];
	athrill_can_copy(words, mailbox, athrill_can_bytes(words), room);
}

/* The order on the line, then the number. LBUF: the number alone. LPRIOEN: three bits above the identifier come first. */
static inline uint32 athrill_can_line_next(const AthrillCanLine *line)
{
	AthrillCanMailboxes *c = (AthrillCanMailboxes *)line;
	const AthrillCanLayout *l = c->layout;
	uint32 best = ATHRILL_CAN_NO_FRAME, used = athrill_can_used(c);
	uint64 best_rank = 0;
	for (uint32 n = 0; n < used; n++) {
		uint32 room, words[ATHRILL_CAN_WORDS];
		AthrillDeviceBusFrame frame;
		uint8 bytes[64];
		uint64 rank;
		if (athrill_can_code(athrill_can_mailbox(c, n, &room)) != ATHRILL_CAN_TX_DATA) {
			continue;
		}
		if (athrill_can_value(c, l->ctrl1) & l->lbuf) {
			return n;
		}
		athrill_can_take_out(c, n, words);
		frame = athrill_can_frame_of(words, bytes);
		rank = athrill_can_priority(&frame.as.can);
		if (athrill_can_value(c, l->mcr) & l->lprioen) {
			rank |= (uint64)(words[ATHRILL_CAN_ID] >> 29) << 32;
		}
		if (best == ATHRILL_CAN_NO_FRAME || rank < best_rank) {
			best = n;
			best_rank = rank;
		}
	}
	return best;
}

static inline std_bool athrill_can_line_wanted(const AthrillCanLine *line, uint32 next)
{
	const AthrillCanMailboxes *c = (const AthrillCanMailboxes *)line;
	return next == c->from && c->owner && !c->aborting;
}

static inline std_bool athrill_can_line_told(const AthrillCanLine *line)
{
	const AthrillCanMailboxes *c = (const AthrillCanMailboxes *)line;
	uint32 said = c->layout->errint | c->layout->ackerr;
	return (athrill_can_value(c, c->layout->esr1) & said) == said;
}

static inline AthrillDeviceBusFrame athrill_can_line_take(AthrillCanLine *line, uint32 n, uint8 *bytes)
{
	AthrillCanMailboxes *c = (AthrillCanMailboxes *)line;
	c->from = n;
	c->owner = TRUE;
	c->aborting = FALSE;
	athrill_can_take_out(c, n, c->frame);
	return athrill_can_frame_of(c->frame, bytes);
}

static inline void athrill_can_line_began(AthrillCanLine *line, uint64 at)
{
	AthrillCanMailboxes *c = (AthrillCanMailboxes *)line;
	c->stamp = athrill_can_timer(c, at);
}

static inline void athrill_can_sent(AthrillCanMailboxes *c)
{
	const AthrillCanLayout *l = c->layout;
	uint32 room, *mailbox = athrill_can_mailbox(c, c->from, &room), words[ATHRILL_CAN_WORDS];
	if (c->owner) {
		mailbox[ATHRILL_CAN_CS] = (mailbox[ATHRILL_CAN_CS] & ~0xffffU) | c->stamp;
		athrill_can_set_code(mailbox, c->frame[ATHRILL_CAN_CS] & ATHRILL_CAN_RTR ? ATHRILL_CAN_RX_EMPTY : ATHRILL_CAN_TX_INACTIVE);
		athrill_can_flag(c, c->from);
	}
	if (!(athrill_can_value(c, l->mcr) & l->srxdis)) {
		std_bool extended = (c->frame[ATHRILL_CAN_CS] & ATHRILL_CAN_IDE) != 0U;
		memcpy(words, c->frame, sizeof(words));
		words[ATHRILL_CAN_CS] = (words[ATHRILL_CAN_CS] & ATHRILL_CAN_KIND) | (extended ? ATHRILL_CAN_SRR : 0U) | c->stamp;
		words[ATHRILL_CAN_ID] &= extended ? ATHRILL_CAN_EXTENDED : ATHRILL_CAN_STANDARD;
		athrill_can_accept(c, words);
	}
}

static inline void athrill_can_line_end(AthrillCanLine *line, AthrillCanOutcome outcome, uint32 tec_before)
{
	AthrillCanMailboxes *c = (AthrillCanMailboxes *)line;
	const AthrillCanLayout *l = c->layout;
	uint32 room;
	if (outcome == ATHRILL_CAN_SENT) {
		athrill_can_sent(c);
		return;
	}
	if (outcome == ATHRILL_CAN_NOT_ACKNOWLEDGED) {
		std_bool warns = tec_before < ATHRILL_CAN_WARNING && line->tec >= ATHRILL_CAN_WARNING &&
			(athrill_can_value(c, l->mcr) & l->wrnen);
		c->regs[l->esr1 / 4U] |= l->ackerr | l->errint | (warns ? l->twrnint : 0U);
	}
	if (c->owner && c->aborting) {
		athrill_can_set_code(athrill_can_mailbox(c, c->from, &room), ATHRILL_CAN_TX_ABORT);
		athrill_can_flag(c, c->from);
	}
}

static inline void athrill_can_line_received(AthrillCanLine *line, const AthrillDeviceBusFrame *frame, uint64 began)
{
	AthrillCanMailboxes *c = (AthrillCanMailboxes *)line;
	const AthrillDeviceBusCan *can = &frame->as.can;
	uint32 words[ATHRILL_CAN_WORDS] = {0U};
	words[ATHRILL_CAN_CS] = (uint32)athrill_can_dlc(can->remote ? can->length : frame->size) << 16 |
		(can->fd ? ATHRILL_CAN_EDL : 0U) | (can->bit_rate_switch ? ATHRILL_CAN_BRS : 0U) | (can->remote ? ATHRILL_CAN_RTR : 0U) |
		(can->extended ? ATHRILL_CAN_IDE | ATHRILL_CAN_SRR : 0U) | athrill_can_timer(c, began);
	words[ATHRILL_CAN_ID] = can->extended ? can->id : can->id << 18;
	for (uint32 n = 0; n < frame->size; n++) {
		words[ATHRILL_CAN_DATA + n / 4U] |= (uint32)frame->data[n] << (24U - 8U * (n % 4U));
	}
	athrill_can_accept(c, words);
}

static inline void athrill_can_line_runs(AthrillCanLine *line, std_bool runs, uint64 at)
{
	AthrillCanMailboxes *c = (AthrillCanMailboxes *)line;
	if (runs) {
		c->timer_from = at;
	} else {
		c->timer = athrill_can_timer(c, at);
	}
}

static inline std_bool athrill_can_wants_irq(const AthrillCanMailboxes *c)
{
	const AthrillCanLayout *l = c->layout;
	uint32 ctrl1 = athrill_can_value(c, l->ctrl1), esr1 = athrill_can_value(c, l->esr1);
	return (athrill_can_value(c, l->iflag1) & athrill_can_value(c, l->imask1)) ||
		(athrill_can_value(c, l->iflag2) & athrill_can_value(c, l->imask2)) ||
		((esr1 & l->errint) && (ctrl1 & l->errmsk)) || ((esr1 & l->twrnint) && (ctrl1 & l->twrnmsk));
}

static inline void athrill_can_settle(AthrillCanMailboxes *c, uint64 now)
{
	std_bool irq;
	athrill_can_line_settle(&c->line, now);
	irq = athrill_can_wants_irq(c);
	if (c->line.resources && irq != c->irq_told) {
		c->irq_told = irq;
		(void)c->line.target_ops->irq_set(c->line.target, c->irq, irq);
	}
}

static inline void athrill_can_settle_and_wake(AthrillCanMailboxes *c, uint64 now)
{
	athrill_can_settle(c, now);
	if (c->line.resources) {
		c->line.resources->request_tick(c->line.context);
	}
}

static inline void athrill_can_line_changed(AthrillCanLine *line)
{
	athrill_can_settle_and_wake((AthrillCanMailboxes *)line, line->target_ops->time_now(line->target));
}

static const AthrillCanPartOps athrill_can_mailbox_ops = {
	athrill_can_line_settings, athrill_can_line_next, athrill_can_line_wanted, athrill_can_line_told, athrill_can_line_take,
	athrill_can_line_began, athrill_can_line_end, athrill_can_line_received, athrill_can_line_runs, athrill_can_line_changed
};

/* ---- registers ---- */

static inline void athrill_can_write_first(AthrillCanMailboxes *c, uint32 n, uint32 value)
{
	const AthrillCanLayout *l = c->layout;
	uint32 room, *mailbox = athrill_can_mailbox(c, n, &room);
	std_bool abort = (value >> 24 & 0xfU) == ATHRILL_CAN_TX_ABORT && (athrill_can_value(c, l->mcr) & l->aen);
	if (c->line.sending != ATHRILL_CAN_SENDS_NOTHING && c->from == n && c->owner) {
		if (abort) {
			c->aborting = TRUE;
			return;
		}
		c->owner = FALSE;
	} else if (abort && athrill_can_code(mailbox) == ATHRILL_CAN_TX_DATA) {
		athrill_can_flag(c, n);
	}
	mailbox[ATHRILL_CAN_CS] = value;
	c->serviced &= ~((uint64)1U << n);
	if (c->locked == n) {
		c->locked = ATHRILL_CAN_NO_MAILBOX;
		c->holds = FALSE;
	}
}

/* Masks, mailboxes and the other settings stay. */
static inline void athrill_can_soft_reset(AthrillCanMailboxes *c, std_bool bus_knows, uint64 now)
{
	const AthrillCanLayout *l = c->layout;
	athrill_can_line_clear(&c->line, bus_knows);
	c->regs[l->mcr / 4U] = l->reset[l->mcr / 4U] | (athrill_can_value(c, l->mcr) & l->mdis);
	c->regs[l->imask1 / 4U] = c->regs[l->imask2 / 4U] = c->regs[l->iflag1 / 4U] = c->regs[l->iflag2 / 4U] = 0U;
	c->regs[l->esr1 / 4U] = 0U;
	athrill_can_forget_reads(c);
	athrill_can_line_follow(&c->line, now);
	c->timer = 0U;
}

static inline uint32 athrill_can_status(const AthrillCanMailboxes *c)
{
	const AthrillCanLayout *l = c->layout;
	const AthrillCanLine *line = &c->line;
	std_bool sends = line->sending == ATHRILL_CAN_SENDS_ALONE || (line->sending == ATHRILL_CAN_SENDS_TO_BUS && line->started);
	return athrill_can_value(c, l->esr1) |
		(line->tec >= ATHRILL_CAN_PASSIVE || line->rec >= ATHRILL_CAN_PASSIVE ? l->fltpas & (0U - l->fltpas) : 0U) |
		(line->rec >= ATHRILL_CAN_WARNING ? l->rxwrn : 0U) | (line->tec >= ATHRILL_CAN_WARNING ? l->txwrn : 0U) |
		(line->synced ? l->synch : 0U) | (sends ? l->tx : line->synced ? l->idle : 0U);
}

static inline uint32 athrill_can_read_register(AthrillCanMailboxes *c, uint32 offset, uint64 now)
{
	const AthrillCanLayout *l = c->layout;
	uint32 value = offset / 4U < ATHRILL_CAN_REGS ? athrill_can_value(c, offset) : 0U;
	if (offset == l->mcr) {
		value |= c->line.running ? 0U : l->notrdy | (value & l->mdis ? l->lpmack : l->frzack);
	} else if (offset == l->timer) {
		value = athrill_can_timer(c, now);
		athrill_can_unlock(c);
	} else if (offset == l->ecr) {
		value = c->line.rec << 8 | c->line.tec;
	} else if (offset == l->esr1) {
		value = athrill_can_status(c);
		c->regs[l->esr1 / 4U] &= ~l->ackerr;
	}
	return value;
}

static inline sint32 athrill_can_write_register(AthrillCanMailboxes *c, uint32 offset, uint32 value, uint64 now)
{
	const AthrillCanLayout *l = c->layout;
	uint32 n = offset / 4U, before = c->regs[n], keep = l->keep[n] & ~(c->line.running ? l->stopped[n] : 0U), moved;
	if (offset == l->mcr && (value & l->softrst)) {
		athrill_can_soft_reset(c, TRUE, now);
	} else if (value & l->refuse[n]) {
		return -1;
	} else if (offset == l->timer) {
		c->timer = value & 0xffffU;
		c->timer_from = now;
	} else if (offset == l->ecr) {
		if (!c->line.running) {
			c->line.tec = value & 0xffU;
			c->line.rec = value >> 8 & 0xffU;
		}
	} else if (offset == l->esr1) {
		c->regs[n] &= ~(value & (l->errint | l->twrnint));
	} else if (offset == l->iflag1 || offset == l->iflag2) {
		c->regs[n] &= ~value;
	} else {
		c->regs[n] = (before & ~keep) | (value & keep);
		moved = before ^ c->regs[n];
		if ((offset == l->mcr && (moved & l->fden)) || (offset == l->fdctrl && (moved & (l->mbdsr0 | l->mbdsr1)))) {
			athrill_can_forget_reads(c);		/* the mailboxes lie elsewhere now */
		}
	}
	return 0;
}

/* A register that the table does not name has no answer. */
static inline std_bool athrill_can_access(const AthrillCanMailboxes *c, uint64 address, uint32 size, uint32 *offset)
{
	const AthrillCanLayout *l = c->layout;
	uint64 from = address - c->base;
	if (address < c->base || from >= l->minimum_region || (size != 1U && size != 2U && size != 4U) || from % size) {
		return FALSE;
	}
	*offset = (uint32)from & ~3U;
	return *offset - l->ram < l->mailboxes * 16U || *offset - l->rximr < l->mailboxes * 4U || l->keep[*offset / 4U] ||
		*offset == l->timer || *offset == l->ecr;
}

static inline sint32 athrill_can_read(AthrillCanMailboxes *c, uint64 address, uint32 size, uint64 *result)
{
	const AthrillCanLayout *l = c->layout;
	uint64 now = c->line.target_ops->time_now(c->line.target);
	uint32 offset, value;
	if (!result || !athrill_can_access(c, address, size, &offset)) {
		return -1;
	}
	athrill_can_line_advance(&c->line, now);
	if (offset - l->ram < l->mailboxes * 16U) {
		uint32 word = (offset - l->ram) / 4U, n = athrill_can_first_word_of(c, word);
		value = c->ram[word];
		if (n != ATHRILL_CAN_NO_MAILBOX) {
			athrill_can_lock(c, n);
		}
	} else if (offset - l->rximr < l->mailboxes * 4U) {
		value = c->rximr[(offset - l->rximr) / 4U];
	} else {
		value = athrill_can_read_register(c, offset, now);
	}
	*result = value >> (8U * (address & 3U)) & (UINT32_MAX >> (32U - 8U * size));
	athrill_can_settle_and_wake(c, now);
	return 0;
}

static inline sint32 athrill_can_write(AthrillCanMailboxes *c, uint64 address, uint32 size, uint64 data)
{
	const AthrillCanLayout *l = c->layout;
	uint64 now = c->line.target_ops->time_now(c->line.target);
	uint32 offset, value = (uint32)data;
	sint32 result = 0;
	if (!athrill_can_access(c, address, size, &offset)) {
		return -1;
	}
	if (offset - l->ram < l->mailboxes * 16U) {
		uint32 word = (offset - l->ram) / 4U, n = athrill_can_first_word_of(c, word);
		uint32 shift = 8U * (uint32)(address & 3U), mask = UINT32_MAX >> (32U - 8U * size) << shift;
		athrill_can_line_advance(&c->line, now);
		value = (c->ram[word] & ~mask) | (value << shift & mask);
		if (n != ATHRILL_CAN_NO_MAILBOX) {
			athrill_can_write_first(c, n, value);
		} else {
			c->ram[word] = value;
		}
	} else if (size != 4U) {
		return -1;
	} else {
		athrill_can_line_advance(&c->line, now);
		if (offset - l->rximr >= l->mailboxes * 4U) {
			result = athrill_can_write_register(c, offset, value, now);
		} else if (!c->line.running) {
			c->rximr[(offset - l->rximr) / 4U] = value;
		}
	}
	athrill_can_settle_and_wake(c, now);
	return result;
}

/* ---- the part ---- */

static inline sint32 athrill_can_tick(AthrillCanMailboxes *c, uint64 cycle, AthrillDeviceTickResult *result)
{
	const AthrillCanLine *line = &c->line;
	athrill_can_line_advance(&c->line, cycle);
	athrill_can_settle(c, cycle);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = athrill_can_line_next_event(line, cycle);
	if (c->irq_told) {
		if (!line->target_ops->irq_is_active(line->target, c->irq)) {
			(void)line->target_ops->irq_set(line->target, c->irq, TRUE);
		}
		result->next_event_interval = 1U;
	}
	return 0;
}

static inline sint32 athrill_can_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillCanLayout *layout)
{
	AthrillCanMailboxes *c = calloc(1U, size);
	if (!c || !args->target_ops || layout->mailboxes > ATHRILL_CAN_MOST ||
	    athrill_part_region(args->node, "CAN", layout->minimum_region, &c->base) ||
	    athrill_can_line_create(&c->line, &athrill_can_mailbox_ops, args)) {
		free(c);
		return -1;
	}
	c->layout = layout;
	*instance = c;
	return 0;
}

static inline sint32 athrill_can_connect(AthrillCanMailboxes *c, const AthrillDeviceConnectArgs *args)
{
	if (args->resources->get_interrupt(args->context, NULL, 0U, &c->irq)) {
		return -1;
	}
	return athrill_can_line_connect(&c->line, args);
}

static inline sint32 athrill_can_reset(AthrillCanMailboxes *c)
{
	uint64 now = c->line.target_ops->time_now(c->line.target);
	memcpy(c->regs, c->layout->reset, sizeof(c->regs));
	memset(c->rximr, 0, sizeof(c->rximr));
	memset(c->ram, 0, sizeof(c->ram));
	athrill_can_soft_reset(c, FALSE, now);
	c->line.bus_told = 0U;
	athrill_can_settle_and_wake(c, now);
	return 0;
}

static inline void athrill_can_state_frame(AthrillCanMailboxes *c, const AthrillStateIo *io, std_bool fd)
{
	for (uint32 at = 0; at < ATHRILL_CAN_WORDS; at++) {
		uint32 word = ATHRILL_STATE_U32(io, c, frame[at], UINT32_MAX);
		if (at == ATHRILL_CAN_CS && word != athrill_can_kind(word, fd, TRUE)) {
			io->refuse(io->context, "No frame is like this");
		}
	}
	ATHRILL_STATE_BOOL(io, c, owner);
	ATHRILL_STATE_BOOL(io, c, aborting);
	ATHRILL_STATE_U32(io, c, stamp, 0xffffU);
}

static inline void athrill_can_state_arrays(AthrillCanMailboxes *c, const AthrillStateIo *io)
{
	const AthrillCanLayout *l = c->layout;
	uint32 regs[ATHRILL_CAN_REGS] = {0U}, locked, from = 0U;
	AthrillCanSettings settings;
	AthrillCanMap map;
	for (uint32 n = 0; n < ATHRILL_CAN_REGS; n++) {
		if (l->keep[n]) {
			regs[n] = ATHRILL_STATE_U32(io, c, regs[n], UINT32_MAX);
			athrill_part_check_bits(io, regs[n], l->keep[n], "Invalid register");
		}
	}
	settings = athrill_can_settings(l, regs);
	map = athrill_can_map(l, regs);
	for (uint32 at = 0; at < l->mailboxes; at++) {
		ATHRILL_STATE_U32(io, c, rximr[at], UINT32_MAX);
	}
	for (uint32 at = 0; at < l->mailboxes * 4U; at++) {
		ATHRILL_STATE_U32(io, c, ram[at], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, c, timer, 0xffffU);
	ATHRILL_STATE_U64(io, c, timer_from);
	locked = ATHRILL_STATE_U32(io, c, locked, ATHRILL_CAN_NO_MAILBOX);
	ATHRILL_STATE_U64(io, c, serviced);
	if (ATHRILL_STATE_BOOL(io, c, holds)) {
		for (uint32 at = 0; at < ATHRILL_CAN_WORDS; at++) {
			ATHRILL_STATE_U32(io, c, held[at], UINT32_MAX);
		}
		if (locked == ATHRILL_CAN_NO_MAILBOX) {
			io->refuse(io->context, "A frame waits for no mailbox");
		}
	}
	if (athrill_can_line_state(&c->line, io, &settings) != ATHRILL_CAN_SENDS_NOTHING) {
		from = ATHRILL_STATE_U32(io, c, from, ATHRILL_CAN_MOST - 1U);
		athrill_can_state_frame(c, io, settings.fd);
	}
	if (from >= map.count[0] + map.count[1] || (locked != ATHRILL_CAN_NO_MAILBOX && locked >= map.count[0] + map.count[1])) {
		io->refuse(io->context, "There is no such mailbox");
	}
}

static inline void athrill_can_loaded(AthrillCanMailboxes *c)
{
	athrill_can_line_loaded(&c->line);
	c->irq_told = athrill_can_wants_irq(c);
}

#endif
