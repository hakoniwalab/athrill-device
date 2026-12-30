/* docs/design/state/dw-axi-dmac.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "../dw_axi_dmac_world.h"

#include <stdlib.h>

enum { READ, WRITE, ASK, POKE, PAUSE_ON_IRQ, TICK, RESTART };
enum { CHANNELS = 8, MEMORY = 1024, PORT = 1024, BUDGET = 256 };
#define ACCESS(offset, size) ((uint64)(size) << 32 | (uint32)(offset))

/* The peripheral accepts one move per request. An interrupt can stop a list
 * at the boundary, before the controller reads the next item. */
typedef struct {
	uint8 ram[MEMORY];
	uint32 accesses;
	std_bool pause;
} Env;

typedef struct {
	Device d;
	Env env;
} World;

static sint32 access_memory(Env *env, uint64 address, void *data, uint32 size, std_bool write)
{
	part_output(write ? 'w' : 'r', address);
	part_output('z', size);
	if (++env->accesses > BUDGET) {
		return -1;
	}
	if (write && address == PORT) {
		return 0;
	}
	if (address > MEMORY - size) {
		return -1;
	}
	if (write) {
		memcpy(env->ram + address, data, size);
	} else {
		memcpy(data, env->ram + address, size);
	}
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	return access_memory(&((World *)context)->env, address, data, size, FALSE);
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	World *w = context;
	uint8 copy[16];

	part_touch();
	memcpy(copy, data, size);
	sint32 rc = access_memory(&w->env, address, copy, size, TRUE);
	if (rc == 0 && address == PORT && request(&w->d, 63U, FALSE) != 0) {
		part_fail("cannot drop the request");
	}
	return rc;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	World *w = context;

	part_touch();
	if (line.value != 17U) {
		part_fail("wrong interrupt");
	}
	part_output('i', level);
	if (level && w->env.pause) {
		w->env.pause = FALSE;
		if (model->mmio->write(w->d.dma, BASE + CHEN, 4U, SUSPEND(0)) != 0) {
			part_fail("cannot suspend");
		}
	}
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .memory_read = memory_read, .memory_write = memory_write, .irq_set = irq_set
	};
	World *w = calloc(1U, sizeof(*w));

	(void)config;
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->d = (Device){ .channels = CHANNELS, .cells = 1U, .interrupts = 1U, .size = CH(CHANNELS) };
	if (create(&w->d, &target, w) != 0) {
		part_fail("cannot create the controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model->destroy(w->d.dma);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->d.dma;
}

static void carry(void *from, void *to)
{
	((World *)to)->env = ((World *)from)->env;
}

static std_bool enough(void *world)
{
	return ((World *)world)->env.accesses > BUDGET;
}

static uint32 warnings(World *w)
{
	PartX *saved = part_save(w);
	if (saved == NULL) {
		return 0U;
	}
	uint32 bits = (uint32)part_value(saved, "warnings");

	part_free(saved);
	return bits;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 address = BASE + (uint32)e->a;
	uint32 size = e->a >> 32;
	uint64 value;
	AthrillDeviceTickResult result = {0};
	uint32 before = e->op == WRITE || e->op == ASK ? warnings(w) : 0U;

	w->env.accesses = 0U;
	switch (e->op) {
	case READ:
		return model->mmio->read(w->d.dma, address, size, &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		if (model->mmio->write(w->d.dma, address, size, e->b) != 0) {
			return UINT64_MAX;
		}
		break;
	case ASK:
		if (request(&w->d, e->a, e->b) != 0) {
			return UINT64_MAX;
		}
		break;
	case POKE:
		memcpy(w->env.ram + e->a, &e->b, sizeof(e->b));
		return 0U;
	case PAUSE_ON_IRQ:
		w->env.pause = TRUE;
		return 0U;
	case TICK:
		if (model->tick(w->d.dma, clock, &result) != 0 || !result.can_skip ||
		    result.contract != ATHRILL_DEVICE_TICK_NONE) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	default:
		return model->reset(w->d.dma);
	}
	uint32 changed = warnings(w) & ~before;
	if (changed != 0U) {
		part_output('n', changed);
	}
	return 0U;
}

#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(Q03) X(W01) X(W02) X(W03) X(W04) X(W05) \
	X(I01) X(R01) X(R02) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(E01) X(E02) X(E03)
PART_LINES(LINES);

typedef struct {
	uint64 reg[20];
	uint32 done;
	std_bool loaded;
} Block;

typedef struct {
	Block channel[CHANNELS];
	uint32 cfg, chen, status_enable, signal_enable, warnings;
	uint64 requests;
	std_bool irq;
	Env env;
} F;

static void start(void *context, unsigned config)
{
	(void)config;
	memset(context, 0, sizeof(F));
}

static uint32 pending(const F *f)
{
	uint32 bits = 0U;

	for (uint32 i = 0U; i < CHANNELS; i++) {
		const uint64 *r = f->channel[i].reg;

		if (r[FLAGS / 8] & r[SIGNAL / 8]) {
			bits |= 1U << i;
		}
	}
	return bits;
}

static void interrupt(F *f)
{
	std_bool high = (f->cfg & 2U) && pending(f);

	L(I01);
	if (f->irq != high) {
		f->irq = high;
		part_output('i', high);
		if (high && f->env.pause) {
			f->env.pause = FALSE;
			f->chen |= 0x10000U;
		}
	}
}

static void reset(F *f)
{
	L(Z01);
	memset(f->channel, 0, sizeof(f->channel));
	f->cfg = 0U;
	f->chen = 0U;
	f->status_enable = 0U;
	f->signal_enable = 0U;
	interrupt(f);
}

static void finish(F *f, uint32 n, uint32 flags, std_bool more)
{
	Block *b = &f->channel[n];

	b->done = 0U;
	b->loaded = FALSE;
	if (!more) {
		f->chen &= ~(1U << n);
	}
	b->reg[FLAGS / 8] |= flags & b->reg[ENABLE / 8];
	interrupt(f);
}

static uint32 unsupported(uint64 cfg, uint64 ctl)
{
	uint32 mode = (cfg >> 32) & 7U;
	uint32 bits = 0U;

	if ((cfg & 3U) == 1U || (cfg & 12U) == 4U) {
		bits |= 1U;
	}
	if ((cfg & 3U) == 2U || (cfg & 12U) == 8U) {
		bits |= 2U;
	}
	if (mode >= 3U) {
		bits |= 4U;
	}
	if ((mode == 1U && (cfg & (UINT64_C(1) << 36))) || (mode == 2U && (cfg & (UINT64_C(1) << 35)))) {
		bits |= 8U;
	}
	if (bits == 0U && (((ctl >> 8) & 7U) > 4U || ((ctl >> 11) & 7U) > 4U)) {
		bits |= 16U;
	}
	return bits;
}

static std_bool load(F *f, uint32 n, std_bool list)
{
	Block *b = &f->channel[n];
	uint64 *r = b->reg;
	uint64 item[8];

	if (list && !unsupported(r[CONFIG / 8], 0U)) {
		L(D02);
		if (access_memory(&f->env, r[LLP / 8], item, 64U, FALSE) != 0 || !(item[4] & VALID)) {
			L(E01);
			finish(f, n, 512U, FALSE);
			return FALSE;
		}
		r[0] = item[0];
		r[1] = item[1];
		r[2] = item[2] % 0x400000U;
		r[3] = item[4];
		r[5] = item[3] / 64U * 64U;
	}
	uint32 bad = unsupported(r[CONFIG / 8], r[CTL / 8]);
	if (bad) {
		L(E02);
		f->warnings |= bad;
		finish(f, n, 32U, FALSE);
		return FALSE;
	}
	L(D03);
	b->loaded = TRUE;
	r[STATUS / 8] = 0U;
	return TRUE;
}

static std_bool step(F *f, uint32 n)
{
	Block *b = &f->channel[n];
	uint64 *r = b->reg;
	uint64 cfg = r[CONFIG / 8];
	std_bool list = (cfg & 3U) == 3U || (cfg & 12U) == 12U;
	uint32 flow = (cfg >> 32) & 7U;
	uint32 line = (cfg >> (flow == 1U ? 11U : 4U)) % 64U;
	uint8 data[16];

	if (!b->loaded && !load(f, n, list)) {
		return FALSE;
	}
	if (flow && !(f->requests & (UINT64_C(1) << line))) {
		L(D04);
		return FALSE;
	}
	L(D05);
	uint64 ctl = r[CTL / 8];
	uint32 source = 1U << ((ctl >> 8) & 7U);
	uint32 length = (r[TS / 8] + 1U) * source;
	uint32 size = flow == 1U ? 1U << ((ctl >> 11) & 7U) : source;

	if (b->done + size > length) {
		size = length - b->done;
	}
	uint32 error = 0U;
	if (access_memory(&f->env, r[0], data, size, FALSE) != 0) {
		error = 32U;
	} else if (access_memory(&f->env, r[1], data, size, TRUE) != 0) {
		error = 64U;
	}
	if (error != 0U) {
		L(E03);
		finish(f, n, error, FALSE);
		return FALSE;
	}
	if (r[1] == PORT) {
		f->requests &= ~(UINT64_C(1) << 63);
	}
	L(D06);
	r[0] += (ctl & 16U) ? 0U : size;
	r[1] += (ctl & 64U) ? 0U : size;
	b->done += size;
	r[STATUS / 8] = b->done / source % 0x400000U;
	if (b->done == length) {
		L(D07);
		std_bool more = list && !(ctl & LAST);
		finish(f, n, ((ctl & IOC) ? 1U : 0U) | (more ? 0U : 2U), more);
	}
	return TRUE;
}

static void work(F *f)
{
	std_bool progress;

	L(D01);
	do {
		progress = FALSE;
		for (uint32 n = 0U; n < CHANNELS; n++) {
			while ((f->cfg & 1U) && (f->chen & (1U << n)) && !(f->chen & (0x10000U << n))) {
				if (!step(f, n)) {
					break;
				}
				progress = TRUE;
			}
		}
	} while (progress);
}

static uint64 read_register(const F *f, uint32 offset)
{
	if (offset >= CH(0)) {
		L(Q01);
		uint32 index = (offset % 256U) / 8U;

		return index < 20U ? f->channel[offset / 256U - 1U].reg[index] : 0U;
	}
	L(Q02);
	switch (offset) {
	case 8U:
		return 0x3130322AU;
	case CFG:
		return f->cfg;
	case CHEN:
		return f->chen;
	case INTS:
		return pending(f);
	case 0x40U:
		return f->status_enable;
	case 0x48U:
		return f->signal_enable;
	default:
		L(Q03);
		return 0U;
	}
}

static void command(F *f, uint64 value)
{
	L(W02);
	for (uint32 i = 0U; i < CHANNELS; i++) {
		uint64 cmd = value >> i;
		uint32 bit = 1U << i;

		if ((cmd & 0x100U) && (cmd & 1U) && !(f->chen & bit)) {
			f->chen |= bit;
			f->channel[i].reg[STATUS / 8] = 0U;
		}
		if (cmd & 0x1000000U) {
			f->chen &= ~(bit << 16);
			f->chen |= (cmd & 0x10000U) << i;
		}
		if ((cmd & 0x101U) == 0x100U || (cmd & ABORT(0)) == ABORT(0)) {
			f->chen &= ~bit;
			f->channel[i].done = 0U;
			f->channel[i].loaded = FALSE;
		}
	}
	work(f);
}

static void write_register(F *f, uint32 offset, uint64 value)
{
	if (offset < CH(0)) {
		L(W01);
		switch (offset) {
		case CFG:
			f->cfg = value & 3U;
			interrupt(f);
			work(f);
			break;
		case CHEN:
			command(f, value);
			break;
		case 0x40U:
			f->status_enable = value & 0x10FU;
			break;
		case 0x48U:
			f->signal_enable = value & 0x10FU;
			break;
		case RESET:
			if (value & 1U) {
				reset(f);
			}
			break;
		}
		return;
	}
	uint32 n = offset / 256U - 1U;
	uint32 reg = offset % 256U;
	uint64 *r = f->channel[n].reg;

	if (reg <= LLP) {
		if (f->chen & (1U << n)) {
			L(W03);
			return;
		}
		L(W04);
		if (reg == TS) {
			value &= 0x3FFFFFU;
		} else if (reg == LLP) {
			value &= ~UINT64_C(63);
		}
		r[reg / 8U] = value;
	} else if (reg == ENABLE || reg == SIGNAL || reg == CLEAR) {
		L(W05);
		if (reg == CLEAR) {
			r[FLAGS / 8] &= ~value;
		} else {
			r[reg / 8U] = (uint32)value;
		}
		interrupt(f);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 offset = e->a;
	uint32 size = e->a >> 32;
	uint32 shift = (offset & 4U) * 8U;
	uint32 before = f->warnings;

	(void)clock;
	(void)known;
	f->env.accesses = 0U;
	switch (e->op) {
	case READ:
	case WRITE:
		if ((size != 4U && size != 8U) || offset % size || offset >= CH(CHANNELS)) {
			L(A01);
			return UINT64_MAX;
		}
		L(A02);
		offset &= ~7U;
		uint64 old = read_register(f, offset);
		if (e->op == READ) {
			return size == 8U ? old : (uint32)(old >> shift);
		}
		uint64 mask = size == 8U ? UINT64_MAX : (uint64)UINT32_MAX << shift;
		write_register(f, offset, (old & ~mask) | ((e->b << shift) & mask));
		break;
	case ASK:
		if (e->a >= 64U) {
			return UINT64_MAX;
		}
		if (e->b) {
			L(R01);
			f->requests |= UINT64_C(1) << e->a;
			work(f);
		} else {
			L(R02);
			f->requests &= ~(UINT64_C(1) << e->a);
		}
		break;
	case POKE:
		memcpy(f->env.ram + e->a, &e->b, sizeof(e->b));
		break;
	case PAUSE_ON_IRQ:
		f->env.pause = TRUE;
		break;
	case TICK:
		return PART_NO_CLOCK;
	default:
		reset(f);
	}
	if (f->warnings != before) {
		part_output('n', f->warnings & ~before);
	}
	return 0U;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 i = 0U; i < CHANNELS; i++) {
		const Block *b = &f->channel[i];
		const uint64 *r = b->reg;

		part_x(to, "sar", r[0]);
		part_x(to, "dar", r[1]);
		part_x(to, "ctl", r[3]);
		part_x(to, "cfg", r[4]);
		part_x(to, "llp", r[5]);
		part_x(to, "block_ts", r[2]);
		part_x(to, "status", r[6]);
		part_x(to, "status_enable", r[16]);
		part_x(to, "intstatus", r[17]);
		part_x(to, "signal_enable", r[18]);
		part_x(to, "bytes_done", b->done);
		part_x(to, "enabled", (f->chen >> i) & 1U);
		part_x(to, "suspended", (f->chen >> (16U + i)) & 1U);
		part_x(to, "loaded", b->loaded);
	}
	part_x(to, "common_cfg", f->cfg);
	part_x(to, "common_status_enable", f->status_enable);
	part_x(to, "common_signal_enable", f->signal_enable);
	part_x(to, "requested", f->requests);
	part_x(to, "irq_level", f->irq);
	part_x(to, "warnings", f->warnings);
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 done = part_value(saved, "bytes_done[0]");
	uint64 ctl = part_value(saved, "ctl[0]");
	uint64 cfg = part_value(saved, "cfg[0]");
	uint64 width = 1U << ((ctl >> 8) & 7U);
	uint64 move = ((cfg >> 32) & 7U) == 1U ? 1U << ((ctl >> 11) & 7U) : width;
	std_bool loaded = part_value(saved, "loaded[0]");

	(void)clock;
	PART_CHECK(part_value(saved, "irq_level") == ((f->cfg & 2U) && pending(f)), "C01");
	PART_CHECK((part_value(saved, "llp[0]") & 63U) == 0U, "C02");
	PART_CHECK((part_value(saved, "intstatus[0]") & ~0x263U) == 0U, "C03");
	PART_CHECK(!loaded || (part_value(saved, "enabled[0]") && !unsupported(cfg, ctl)), "C04");
	PART_CHECK(loaded || done == 0U, "C05");
	PART_CHECK(!loaded || (done < (part_value(saved, "block_ts[0]") + 1U) * width && done % move == 0U &&
		part_value(saved, "status[0]") == done / width), "C06");
	PART_CHECK(((part_value(saved, "common_status_enable") | part_value(saved, "common_signal_enable")) &
		~0x10FU) == 0U, "C07");
	PART_CHECK(!loaded || ((cfg & 3U) != 3U && (cfg & 12U) != 12U) || (ctl & VALID), "C08");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint64 configs[] = {0U, TO(63), FROM(4), TO(63) | 3U, 12U, 1U, 8U, FROM(3) | (UINT64_C(1) << 35)};
	static const uint64 controls[] = {0U, 0x40U, 0x10U, 0x240U, 0x1A00U, 0x500U, IOC | 0x940U};
	static const uint32 registers[] = {SAR, DAR, CTL, CONFIG, TS, LLP, ENABLE, SIGNAL, CLEAR, FLAGS, STATUS};
	static const uint32 lines[] = {4U, 63U, 63U, 64U};
	uint32 n = part_random(random, CHANNELS);
	uint32 what = part_random(random, 100U);
	uint32 reg = PART_PICK(random, registers);
	uint64 value = part_random(random, 16U);

	(void)context;
	if (what < 15U) {
		uint32 line = PART_PICK(random, lines);
		return (PartEvent){ASK, line, part_random(random, 2U)};
	}
	if (what < 38U) {
		static const uint64 commands[] = {GO(0), GO(0), 0x100U, SUSPEND(0), 0x1000000U, ABORT(0)};
		return (PartEvent){WRITE, ACCESS(CHEN, 8U), PART_PICK(random, commands) << n};
	}
	if (what < 48U) {
		return (PartEvent){WRITE, ACCESS(CFG, 4U), value};
	}
	if (what < 51U) {
		return (PartEvent){RESTART, 0U, 0U};
	}
	if (what < 63U) {
		return (PartEvent){READ, ACCESS(CH(n) + reg, 8U), 0U};
	}
	if (reg == CONFIG) {
		value = PART_PICK(random, configs);
	} else if (reg == CTL) {
		value = PART_PICK(random, controls);
	} else if (reg == DAR || reg == SAR) {
		value = part_random(random, MEMORY + 1U);
	} else if (reg == LLP) {
		value = 64U;
	} else if (reg >= ENABLE) {
		value = part_random(random, 1024U);
	}
	return (PartEvent){WRITE, ACCESS(CH(n) + reg, 8U), value};
}

#define W(reg, value, out) {0U, {WRITE, ACCESS(reg, 8U), value}, 0, out}
#define H(reg, value, out) {0U, {WRITE, ACCESS(reg, 4U), value}, 0, out}
#define R(reg, value) {0U, {READ, ACCESS(reg, 8U), 0U}, value, ""}
#define P(at, value) {0U, {POKE, at, value}, 0, ""}
#define ASK63(out) {0U, {ASK, 63U, 1U}, 0, out}
#define ITEM(at, src, dst, next, ctl) \
	P(at, src), P(at + 8U, dst), P(at + 16U, 0U), P(at + 24U, next), P(at + 32U, ctl)
#define SETUP(n, src, dst, count, ctl, cfg) \
	W(CH(n) + SAR, src, ""), W(CH(n) + DAR, dst, ""), W(CH(n) + TS, count - 1U, ""), \
	W(CH(n) + CTL, ctl, ""), W(CH(n) + CONFIG, cfg, ""), W(CH(n) + ENABLE, 0x263U, "")

static const PartStep f01[] = {
	R(0U, 0U), R(8U, 0x3130322AU), R(0x50U, 0U), R(CHEN, 0U), R(CH(0) + SAR, 0U),
	{0U, {READ, ACCESS(4U, 8U), 0U}, -1, ""}, {0U, {WRITE, ACCESS(0U, 2U), 1U}, -1, ""},
	{0U, {READ, ACCESS(CH(8), 4U), 0U}, -1, ""}, {0U, {ASK, 64U, 1U}, -1, ""},
	{0U, {TICK, 0U, 0U}, -1, ""}, W(0x40U, 0xFFFFU, ""), W(0x48U, 0xFFU, ""),
	R(0x40U, 0x10FU), R(0x48U, 15U), H(CH(0) + SAR + 4U, 1U, ""), H(CH(0) + SAR, 9U, ""),
	R(CH(0) + SAR, UINT64_C(0x100000009)), W(CHEN, 1U, ""), R(CHEN, 0U), W(RESET, 1U, ""),
	R(0x40U, 0U), R(CH(0) + SAR, 0U)
};

static const PartStep f02[] = {
	SETUP(0, 256U, PORT, 2U, 0x240U, TO(63)), W(CH(0) + LLP, 64U, ""),
	W(CHEN, GO(0), ""), W(CFG, 1U, ""), ASK63("r256 z1 w1024 z1"),
	R(CH(0) + STATUS, 0U), W(CHEN, GO(0), ""), W(CHEN, SUSPEND(0), ""),
	W(CH(0) + SAR, 9U, ""), W(CH(0) + DAR, 8U, ""), W(CH(0) + TS, 7U, ""),
	W(CH(0) + CTL, 6U, ""), W(CH(0) + CONFIG, 0U, ""), W(CH(0) + LLP, 0U, ""),
	ASK63(""), R(CHEN, 0x10001U), R(CH(0) + SAR, 257U), R(CH(0) + DAR, PORT),
	R(CH(0) + TS, 1U), R(CH(0) + CTL, 0x240U), R(CH(0) + CONFIG, TO(63)), R(CH(0) + LLP, 64U),
	W(CHEN, 0x1000000U, "r257 z1 w1024 z1"), W(CFG, 0U, ""), ASK63(""),
	W(CFG, 1U, "r258 z1 w1024 z1"), ASK63("r259 z1 w1024 z1"), R(CH(0) + STATUS, 1U),
	W(CHEN, 0x100U, ""), ASK63(""), R(CHEN, 0U), R(CH(0) + FLAGS, 0U),
	W(CHEN, GO(0), "r260 z1 w1024 z1"), R(CH(0) + STATUS, 0U),
	H(CHEN + 4U, 0x101U, ""), ASK63(""), R(CHEN, 0U), R(CH(0) + FLAGS, 0U)
};

static const PartStep f03[] = {
	ITEM(64U, 256U, 512U, 128U, VALID | IOC), ITEM(128U, 257U, 513U, 192U, VALID),
	ITEM(192U, 258U, 514U, 0U, VALID | LAST), SETUP(0, 0U, 0U, 1U, 0U, 3U),
	W(CH(0) + LLP, 67U, ""), W(CH(0) + SIGNAL, 3U, ""), W(CFG, 3U, ""),
	{0U, {PAUSE_ON_IRQ, 0U, 0U}, 0, ""}, W(CHEN, GO(0), "r64 z64 r256 z1 w512 z1 i1"),
	R(CHEN, 0x10001U), R(CH(0) + LLP, 128U), R(CH(0) + STATUS, 1U), R(INTS, 1U),
	W(CH(0) + CLEAR, 1U, "i0"), W(CHEN, 0x1000000U, "r128 z64 r257 z1 w513 z1 r192 z64 r258 z1 w514 z1 i1"),
	R(CH(0) + FLAGS, 2U), R(CHEN, 0U), W(CH(0) + CLEAR, 2U, "i0")
};

static const PartStep f04[] = {
	ITEM(64U, 256U, PORT, 128U, VALID | 0x40U), P(80U, 3U),
	SETUP(0, 0U, 0U, 1U, 0U, TO(63) | 12U), W(CH(0) + LLP, 64U, ""), W(CFG, 1U, ""),
	W(CHEN, GO(0), "r64 z64"), P(64U, 999U), ASK63("r256 z1 w1024 z1"), R(CH(0) + STATUS, 1U),
	ASK63("r257 z1 w1024 z1"), ASK63("r258 z1 w1024 z1"), ASK63("r259 z1 w1024 z1 r128 z64"),
	R(CH(0) + FLAGS, 512U), R(CHEN, 0U)
};

static const PartStep f05[] = {
	W(CFG, 1U, ""), SETUP(0, 1024U, 0U, 1U, 0U, 0U), W(CHEN, GO(0), "r1024 z1"),
	R(CH(0) + FLAGS, 32U), W(CH(0) + CLEAR, 32U, ""), SETUP(0, 256U, 2048U, 1U, 0U, 0U),
	W(CHEN, GO(0), "r256 z1 w2048 z1"), R(CH(0) + FLAGS, 64U), W(CH(0) + CLEAR, 64U, ""),
	W(CH(0) + CONFIG, 1U, ""), W(CHEN, GO(0), "n1"), W(CHEN, GO(0), ""),
	W(CH(0) + CONFIG, 8U, ""), W(CHEN, GO(0), "n2"), W(CH(0) + CONFIG, UINT64_C(3) << 32, ""),
	W(CHEN, GO(0), "n4"), W(CH(0) + CONFIG, TO(63) | (UINT64_C(1) << 36), ""), W(CHEN, GO(0), "n8"),
	W(CH(0) + CONFIG, 0U, ""), W(CH(0) + CTL, 0x500U, ""), W(CHEN, GO(0), "n16"),
	R(CH(0) + FLAGS, 32U), R(CHEN, 0U), W(RESET, 1U, ""), W(CFG, 1U, ""),
	W(CH(0) + CONFIG, 1U, ""), W(CHEN, GO(0), ""), R(CH(0) + FLAGS, 0U)
};

static const PartStep f06[] = {
	SETUP(0, 256U, 512U, 3U, 0x1100U, TO(63)), W(CHEN, GO(0), ""), ASK63(""),
	{0U, {RESTART, 0U, 0U}, 0, ""}, SETUP(0, 256U, 512U, 3U, 0x1100U, TO(63)),
	W(CHEN, GO(0), ""), W(CFG, 1U, "r256 z4 w512 z4 r260 z2 w516 z2"),
	R(CH(0) + STATUS, 3U), R(CH(0) + FLAGS, 2U), {0U, {ASK, 63U, 0U}, 0, ""}
};

static const PartStep f07[] = {
	W(CFG, 3U, ""), SETUP(0, 256U, 512U, 1U, IOC, 0U), SETUP(1, 257U, 513U, 1U, 0U, 0U),
	W(CH(0) + SIGNAL, 1U, ""), W(CH(1) + SIGNAL, 2U, ""),
	W(CHEN, GO(0) | GO(1), "r256 z1 w512 z1 i1 r257 z1 w513 z1"),
	R(INTS, 3U), W(CH(0) + CLEAR, 1U, ""), R(INTS, 2U), W(CH(1) + SIGNAL, 0U, "i0"),
	R(CH(1) + FLAGS, 2U), W(CH(1) + SIGNAL, 2U, "i1"), W(CFG, 1U, "i0"), R(INTS, 2U)
};

/* Each channel has an unfinished block, a latched event and a suspension. */
#define CHANNEL(n) \
	SETUP(n, 256U + n, PORT, 3U, 0x140U, TO(63)), W(CH(n) + LLP, 64U, ""), \
	W(CH(n) + SIGNAL, 2U, ""), W(CHEN, GO(n), ""), ASK63(NULL), ASK63(NULL), W(CHEN, SUSPEND(n), ""), \
	W(CH(n) + CONFIG, 0U, ""), R(CH(n) + STATUS, 1U), R(CH(n) + LLP, 64U), W(CHEN, 0x1000000U << n, ""), \
	ASK63(NULL), ASK63(NULL), ASK63(NULL), ASK63(NULL), R(CH(n) + FLAGS, 2U), W(CHEN, GO(n) | SUSPEND(n), "")
static const PartStep f08[] = {
	W(CFG, 3U, ""), CHANNEL(0), CHANNEL(1), CHANNEL(2), CHANNEL(3), CHANNEL(4), CHANNEL(5), CHANNEL(6), CHANNEL(7),
	R(INTS, 255U), R(CHEN, 0xFF00FFU)
};

#define MOMENT(name, condition) \
	static std_bool name(const void *context, const PartEvent *last, uint64 clock) \
	{ const F *f = context; (void)last; (void)clock; return (condition); }
MOMENT(middle, f->channel[0].loaded && f->channel[0].done != 0U)
MOMENT(between, (f->chen & 1U) && !f->channel[0].loaded && f->channel[0].reg[STATUS / 8] != 0U)
MOMENT(paused, (f->chen & 0x10001U) == 0x10001U && f->channel[0].loaded)
MOMENT(high, f->irq)
MOMENT(warned, f->warnings != 0U)
MOMENT(asked, f->requests != 0U && !(f->cfg & 1U))

static std_bool always(const void *context)
{
	return context != NULL;
}

static std_bool running(const void *context)
{
	return ((const F *)context)->channel[0].loaded;
}

static std_bool unloaded(const void *context)
{
	return !running(context);
}

static std_bool low(const void *context)
{
	return !((const F *)context)->irq;
}

static std_bool listed(const void *context)
{
	const Block *b = &((const F *)context)->channel[0];

	return b->loaded && (b->reg[CTL / 8] & VALID);
}

/* These checks reject impossible states even where the bad value by itself
 * cannot cause an unsafe access in the test world. */
static const PartNeedless needless[] = {
	{"limit block_ts", "the target bounds the accesses and a loaded block is checked separately"},
	{"limit status", "readback only"},
	{"limit intstatus", "only reports interrupts"},
	{"limit bytes_done", "checked against the current block length"},
	{"limit common_cfg", "only the enable bits are tested"},
	{"limit common_status_enable", "readback only"},
	{"limit common_signal_enable", "readback only"},
	{"limit warnings", "only suppresses messages"},
	{"refuse invalid DMA interrupt level", "a wrong level can cause a spurious edge"},
	{"refuse invalid common DMA enables", "reserved bits affect readback"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0U, 1U};
	static const char *const each[] = {
		"sar", "dar", "ctl", "cfg", "llp", "block_ts", "status", "status_enable", "intstatus",
		"signal_enable", "bytes_done", "enabled", "suspended", "loaded", NULL
	};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03),
		PART_SCRIPT("F04", 0U, f04), PART_SCRIPT("F05", 0U, f05), PART_SCRIPT("F06", 0U, f06),
		PART_SCRIPT("F07", 0U, f07), PART_SCRIPT("F08", 0U, f08)
	};
	static const PartMoment moments[] = {
		{"S01", middle}, {"S02", between}, {"S03", paused}, {"S04", high}, {"S05", warned}, {"S06", asked}
	};
	static const PartBad bad[] = {
		{"C01", "irq_level", 1U, low}, {"C02", "llp[0]", 1U, always}, {"C03", "intstatus[0]", 4U, always},
		{"C04", "enabled[0]", 0U, running},
		/* A restored block bypasses the width check at the start of a block. */
		{"C04", "ctl[0]", 0x2D40U, running},
		{"C05", "bytes_done[0]", 1U, unloaded},
		{"C06", "bytes_done[0]", 0x3FFFFFFU, running}, {"C07", "common_status_enable", 16U, always},
		{"C08", "ctl[0]", 0U, listed}
	};
	const PartCheck check = {
		.name = "dw-axi-dmac", .state = model->state, .configs = 1U, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .enough = enough, .carry = carry, .formula_size = sizeof(F),
		.start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0U, 0U},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .runs = 10U, .steps = 250U
	};
	return part_check_main(&check, argc, argv);
}
