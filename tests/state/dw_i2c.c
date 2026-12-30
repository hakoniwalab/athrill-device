/* docs/design/state/dw-i2c.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, ANSWER };	/* ANSWER: the chip that can refuse does it, or not */
enum {
	CON = 0, TAR = 4, SAR = 8, DATA = 0x10, SH = 0x14, SL = 0x18, FH = 0x1c, FL = 0x20,
	STAT = 0x2c, MASK = 0x30, RAW = 0x34, RT = 0x38, TT = 0x3c, CLEAR = 0x40, ABRT = 0x54,
	ENABLE = 0x6c, STATUS = 0x70, TX = 0x74, RX = 0x78, HOLD = 0x7c, SOURCE = 0x80,
	NACK = 0x84, DMA = 0x88, DT = 0x8c, DR = 0x90, SETUP = 0x94, ACK = 0x98, ES = 0x9c,
	SPIKE = 0xa0, END = 0x100
};
enum { RD = 0x100, STOP = 0x200, AGAIN = 0x400, FIRST = 0x800, EN = 1, ABORT = 2, BLOCK = 4 };
enum { UNDER = 1, OVER = 2, LOST = 8, FAILED = 0x40, ACTIVE = 0x100, STOPPED = 0x200, STARTED = 0x400 };
#define BASE 0x1000U
#define IRQ 53U

/* P: chips at 0x20 and 0x21, and one at 0x22 that takes only whole messages */
enum { SMALL = 0x20, OTHER = 0x21, WHOLE = 0x22, NOBODY = 0x50 };

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_dw_i2c_model;

typedef struct {
	uint32 address;
	uint8 next;
	std_bool refuses;
} Chip;

typedef struct {
	void *i2c;
	Chip chips[2];
	uint64 size;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	if (line.value != IRQ) {
		part_fail("another interrupt");
	}
	part_output('i', high);
	return 0;
}

static std_bool chip_start(void *context, std_bool read)
{
	const Chip *c = context;
	part_output('s', c->address * 2U + (read ? 1U : 0U));
	return !c->refuses;
}

static void chip_write(void *context, uint8 data)
{
	(void)context;
	part_output('w', data);
}

static uint8 chip_read(void *context)
{
	Chip *c = context;
	part_output('r', c->address);
	return c->next++;
}

static void chip_stop(void *context)
{
	part_output('p', ((const Chip *)context)->address);
}

static sint32 chip_transfer(void *context, AthrillDeviceI2cMessage *messages, uint32 count)
{
	(void)context;
	(void)messages;
	(void)count;
	part_fail("a whole message");
	return -1;
}

/* A look into a table, also after a restore */
static sint32 get_chip(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceI2cPeripheralOps kinds[] = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(kinds[0]),
		 NULL, chip_start, chip_write, chip_read, chip_stop},
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(kinds[0]),
		 chip_transfer, NULL, NULL, NULL, NULL}
	};
	World *w = context;
	if (address < SMALL || address > WHOLE) {
		return -1;
	}
	*ops = &kinds[address == WHOLE];
	*instance = &w->chips[address == OTHER];
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = IRQ;
	return name == NULL && index == 0U ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->size;
	return index == 0U ? 0 : -1;
}

static World *create_world(uint64 size)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->size = size;
	w->chips[0] = (Chip){SMALL, 0x20, FALSE};
	w->chips[1] = (Chip){OTHER, 0x80, FALSE};
	w->node = (AthrillDeviceNode){ .path = "/i2c", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target),
		.irq_set = irq_set
	};
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .get_interrupt = get_interrupt, .get_i2c_peripheral = get_chip
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(END);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)config;
	(void)restoring;
	if (model->create(&create, &w->i2c) != 0 || model->connect(w->i2c, &connect) != 0 || model->reset(w->i2c) != 0) {
		part_fail("cannot create the I2C controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->i2c);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->i2c; }
static void carry(void *from, void *to)
{
	memcpy(((World *)to)->chips, ((World *)from)->chips, sizeof(((World *)to)->chips));
}

#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* Observe each warning through its latch, as the message goes to stderr. */
static uint32 warnings(World *w)
{
	PartX *x = part_save(w);
	if (x == NULL) {
		return 0U;
	}
	uint32 bits = (uint32)part_value(x, "warnings");
	part_free(x);
	return bits;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = { .can_skip = FALSE };
	switch (e->op) {
	case TICK:
		if (model->tick(w->i2c, clock, &result) != 0 || !result.can_skip) {
			part_fail("the tick fails");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->i2c, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE: {
		uint64 offset = offset_of(e);
		std_bool watch = offset == DATA || offset == ENABLE || offset == DMA;
		uint32 before = watch ? warnings(w) : 0U;
		sint32 result = model->mmio->write(w->i2c, BASE + offset, size_of(e), e->b);
		uint32 changed = watch ? warnings(w) & ~before : 0U;
		if (changed) {
			part_output('n', changed);
		}
		return (uint64)(int64_t)result;
	}
	case ANSWER:
		w->chips[1].refuses = e->a != 0U;
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->i2c);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(B10) X(B11) X(I01) X(D01)
PART_LINES(LINES);

enum { IDLE, WRITING, READING };

typedef struct {
	uint32 reg[END / 4];
	uint32 flags;
	uint32 tx[32], rx[32];
	uint32 nt, nr;
	uint32 direction;
	std_bool flushed, irq;
	uint32 warnings;
	Chip chips[2];
} F;

static uint32 raw(const F *f)
{
	uint32 bits = f->flags;
	if (f->nr > f->reg[RT / 4]) {
		bits |= 4U;
	}
	if ((f->reg[ENABLE / 4] & EN) && f->nt <= f->reg[TT / 4]) {
		bits |= 16U;
	}
	return bits;
}

static void interrupt(F *f)
{
	std_bool high = (raw(f) & f->reg[MASK / 4]) != 0U;
	L(I01);
	if (high != f->irq) {
		f->irq = high;
		part_output('i', high);
	}
}

static void end(F *f)
{
	L(B01);
	if (f->direction != IDLE) {
		part_output('p', f->reg[TAR / 4] & 127U);
	}
	f->direction = IDLE;
	f->flags |= STOPPED;
}

static void fail(F *f, uint32 cause)
{
	L(B02);
	end(f);
	f->reg[SOURCE / 4] = f->nt * 0x800000U + cause;
	f->nt = 0U;
	f->nr = 0U;
	f->flushed = TRUE;
	f->flags |= FAILED;
}

static std_bool address(F *f, uint32 direction)
{
	uint32 tar = f->reg[TAR / 4];
	uint32 a = tar % 128U;
	if (f->direction != IDLE && !(f->reg[CON / 4] & 32U)) {
		L(B05);
		end(f);
	}
	L(B06);
	f->flags |= ACTIVE | STARTED;
	if (tar & 0x800U) {
		f->warnings |= 4U;
		fail(f, 16U);
		return FALSE;
	}
	if (f->reg[CON / 4] & 16U) {
		f->warnings |= 8U;
		fail(f, 2U);
		return FALSE;
	}
	if (a == SMALL || a == OTHER) {
		Chip *chip = &f->chips[a == OTHER];
		part_output('s', a * 2U + (direction == READING));
		if (!chip->refuses) {
			f->direction = direction;
			return TRUE;
		}
	}
	L(B07);
	fail(f, 1U);
	return FALSE;
}

static uint32 take(uint32 *q, uint32 *count)
{
	uint32 value = q[0];
	(*count)--;
	memmove(q, q + 1, *count * sizeof(*q));
	return value;
}

static void go(F *f)
{
	uint32 con = f->reg[CON / 4];
	while (f->nt && !(f->reg[ENABLE / 4] & BLOCK)) {
		uint32 cmd = f->tx[0];
		uint32 direction = cmd & RD ? READING : WRITING;
		std_bool new_address = f->direction != direction || (cmd & AGAIN);
		if (direction == READING && f->nr == 32U && (con & 512U)) {
			L(B03);
			break;
		}
		(void)take(f->tx, &f->nt);
		if (!(con & 1U)) {
			L(B04);
			fail(f, 0x800U);
			break;
		}
		if (new_address && !address(f, direction)) {
			break;
		}
		if (direction == WRITING) {
			L(B08);
			part_output('w', cmd % 256U);
		} else {
			uint32 a = f->reg[TAR / 4] % 128U;
			uint32 byte = f->chips[a == OTHER].next++;
			part_output('r', a);
			if (f->nr < 32U) {
				L(B09);
				f->rx[f->nr++] = byte + (new_address ? FIRST : 0U);
			} else {
					L(B10);
				f->flags |= OVER;
			}
		}
		if (cmd & STOP) {
			L(B11);
			end(f);
		}
	}
}

static void reset(F *f)
{
	L(Z01);
	if (f->direction != IDLE) {
		end(f);
	}
	memset(f->reg, 0, sizeof(f->reg));
	f->reg[CON / 4] = 0x65U;
	f->reg[TAR / 4] = 0x55U;
	f->reg[SAR / 4] = 0x55U;
	f->reg[SH / 4] = 40U;
	f->reg[SL / 4] = 47U;
	f->reg[FH / 4] = 6U;
	f->reg[FL / 4] = 13U;
	f->reg[MASK / 4] = 0x8ffU;
	f->reg[HOLD / 4] = 1U;
	f->reg[SETUP / 4] = 100U;
	f->reg[ACK / 4] = 1U;
	f->reg[SPIKE / 4] = 7U;
	f->reg[0xf4U / 4] = 0x1f1feaU;
	f->reg[0xf8U / 4] = 0x3230322aU;
	f->reg[0xfcU / 4] = 0x44570140U;
	f->flags = 0U;
	f->nt = 0U;
	f->nr = 0U;
	f->flushed = FALSE;
	interrupt(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	(void)config;
	f->chips[0] = (Chip){SMALL, 0x20U, FALSE};
	f->chips[1] = (Chip){OTHER, 0x80U, FALSE};
	reset(f);
}

static uint32 read_register(F *f, uint32 d)
{
	if (d == DATA) {
		if (!f->nr) {
			L(Q01);
			f->flags |= UNDER;
			return 0U;
		}
		L(Q02);
		uint32 value = take(f->rx, &f->nr);
		go(f);
		return value;
	}
	if (d == RAW || d == STAT) {
		L(Q03);
		return d == RAW ? raw(f) : raw(f) & f->reg[MASK / 4];
	}
	if (d >= CLEAR && d <= 0x68U) {
		L(Q04);
		static const uint32 clears[] = {0x1febU, 1U, 2U, 8U, 32U, 64U, 128U, 256U, 512U, 1024U, 2048U};
		uint32 bits = clears[(d - CLEAR) / 4U];
		if (f->direction != IDLE) {
			bits &= ~ACTIVE;
		}
		if (bits & FAILED) {
			f->flushed = FALSE;
			f->reg[SOURCE / 4] = 0U;
		}
		f->flags &= ~bits;
		return 0U;
	}
	if (d == STATUS) {
		L(Q05);
		return (f->direction ? 33U : 0U) + (f->nt < 32U ? 2U : 0U) + (!f->nt ? 4U : 0U)
			+ (f->nr ? 8U : 0U) + (f->nr == 32U ? 16U : 0U);
	}
	if (d == TX || d == RX || d == ES) {
		L(Q06);
		if (d == ES) {
			return f->reg[ENABLE / 4] & 1U;
		}
		return d == TX ? f->nt : f->nr;
	}
	L(Q07);
	return f->reg[d / 4U];
}

static void enable(F *f, uint32 w)
{
	std_bool was = f->reg[ENABLE / 4] & EN;
	f->reg[ENABLE / 4] = w & 5U;
	if (!(w & EN)) {
		L(W01);
		if (f->direction != IDLE) {
			end(f);
		}
		f->nr = 0U;
		f->nt = 0U;
		f->flags &= FAILED | STARTED | STOPPED;
		f->flushed = FALSE;
		f->reg[SOURCE / 4] %= 0x800000U;
	} else if (was && (w & ABORT) && (f->direction || f->nt)) {
		L(W02);
		fail(f, 0x10000U);
	} else {
		L(W03);
		if (!(f->reg[CON / 4] & 64U)) {
			f->warnings |= 1U;
		}
		go(f);
	}
}

static void write_register(F *f, uint32 d, uint32 w)
{
	static const uint32 masks[END / 4] = {
		[CON / 4] = 1023U, [TAR / 4] = 4095U, [SAR / 4] = 1023U,
		[SH / 4] = 65535U, [SL / 4] = 65535U, [FH / 4] = 65535U, [FL / 4] = 65535U,
		[HOLD / 4] = 0xffffffU, [NACK / 4] = 1U, [SETUP / 4] = 255U, [SPIKE / 4] = 255U
	};
	static const uint32 least[END / 4] = {
		[SH / 4] = 6U, [FH / 4] = 6U, [SL / 4] = 8U, [FL / 4] = 8U, [SPIKE / 4] = 1U
	};
	uint32 i = d / 4U;
	if (d == ENABLE) {
		enable(f, w);
	} else if (d == DATA) {
		if (!(f->reg[ENABLE / 4] & EN) || f->flushed) {
			L(W04);
		} else if (f->nt == 32U) {
			L(W05);
			f->flags |= LOST;
		} else {
			L(W06);
			f->tx[f->nt++] = w % 2048U;
			go(f);
		}
	} else if (d == RT || d == TT) {
		L(W07);
		w %= 256U;
		f->reg[i] = w < 32U ? w : 32U;
	} else if (d == MASK || d == DMA || d == DT || d == DR || d == ACK) {
		L(W08);
		if (d == DMA && (w & 3U)) {
			f->warnings |= 2U;
		}
		uint32 range = d == MASK ? 8192U : d == DMA ? 4U : d == ACK ? 2U : 32U;
		f->reg[i] = w % range;
	} else if (masks[i] && !(f->reg[ENABLE / 4] & EN)) {
		L(W09);
		w &= masks[i];
		if (d == CON && !(w & 6U)) {
			w += 4U;
		}
		f->reg[i] = w < least[i] ? least[i] : w;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	uint64 value = 0U;
	uint32 before = f->warnings;
	(void)known;
	(void)clock;
	if (e->op == TICK) {
		L(D01);
		return UINT64_MAX;
	}
	if (e->op == RESET) {
		reset(f);
		return 0U;
	}
	if (e->op == ANSWER) {
		f->chips[1].refuses = e->a != 0U;
		return 0U;
	}
	if (size_of(e) != 4U || offset >= END || offset % 4U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		value = read_register(f, (uint32)offset);
	} else {
		write_register(f, (uint32)offset, (uint32)e->b);
	}
	interrupt(f);
	if (f->warnings != before) {
		part_output('n', f->warnings & ~before);
	}
	return value;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "irq_level", f->irq);
	part_x(to, "con", f->reg[CON / 4]);
	part_x(to, "tar", f->reg[TAR / 4]);
	part_x(to, "sar", f->reg[SAR / 4]);
	part_x(to, "ss_hcnt", f->reg[SH / 4]);
	part_x(to, "ss_lcnt", f->reg[SL / 4]);
	part_x(to, "fs_hcnt", f->reg[FH / 4]);
	part_x(to, "fs_lcnt", f->reg[FL / 4]);
	part_x(to, "mask", f->reg[MASK / 4]);
	part_x(to, "flags", f->flags);
	part_x(to, "rx_tl", f->reg[RT / 4]);
	part_x(to, "tx_tl", f->reg[TT / 4]);
	part_x(to, "enable", f->reg[ENABLE / 4]);
	part_x(to, "sda_hold", f->reg[HOLD / 4]);
	part_x(to, "abort_source", f->reg[SOURCE / 4]);
	part_x(to, "slv_data_nack_only", f->reg[NACK / 4]);
	part_x(to, "dma_cr", f->reg[DMA / 4]);
	part_x(to, "dma_tdlr", f->reg[DT / 4]);
	part_x(to, "dma_rdlr", f->reg[DR / 4]);
	part_x(to, "sda_setup", f->reg[SETUP / 4]);
	part_x(to, "ack_general_call", f->reg[ACK / 4]);
	part_x(to, "fs_spklen", f->reg[SPIKE / 4]);
	part_x(to, "tx_count", f->nt);
	for (uint32 i = 0U; i < f->nt; i++) {
		part_x(to, "tx", f->tx[i]);
	}
	part_x(to, "rx_count", f->nr);
	for (uint32 i = 0U; i < f->nr; i++) {
		part_x(to, "rx", f->rx[i]);
	}
	part_x(to, "bus", f->direction);
	part_x(to, "chip_at", f->direction ? (f->reg[TAR / 4] % 128U) + 1U : 0U);
	part_x(to, "flushed", f->flushed);
	part_x(to, "warnings", f->warnings);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 bus = part_value(saved, "bus");
	uint64 chip = part_value(saved, "chip_at");
	uint64 con = part_value(saved, "con");
	uint64 tar = part_value(saved, "tar");
	uint64 enable = part_value(saved, "enable");
	uint64 flags = part_value(saved, "flags");
	uint64 nt = part_value(saved, "tx_count");
	uint64 nr = part_value(saved, "rx_count");
	uint64 source = part_value(saved, "abort_source");
	uint64 flushed = part_value(saved, "flushed");
	(void)clock;

	PART_CHECK((con & 6U) && part_value(saved, "ss_hcnt") >= 6U && part_value(saved, "fs_hcnt") >= 6U &&
		part_value(saved, "ss_lcnt") >= 8U && part_value(saved, "fs_lcnt") >= 8U &&
		part_value(saved, "fs_spklen") > 0U, "C01");
	PART_CHECK(bus ? (chip == (tar % 128U) + 1U && (chip == SMALL + 1U || chip == OTHER + 1U)) : !chip, "C02");
	PART_CHECK(!bus || ((enable & EN) && (con & 17U) == 1U && !(tar & 0x800U) && (flags & ACTIVE)), "C03");
	PART_CHECK((enable & EN) || (!nt && !nr && !(flags & (ACTIVE | OVER | LOST))), "C04");
	PART_CHECK(!nt || (enable & BLOCK) || ((con & 512U) && nr == 32U && (part_value(saved, "tx[0]") & RD)), "C05");
	PART_CHECK(!flushed || ((enable & EN) && (flags & FAILED) && !bus && !nt && !nr), "C06");
	PART_CHECK(((flags & FAILED) != 0U) == (source != 0U) && (flushed || source < 0x800000U), "C07");
	PART_CHECK(part_value(saved, "irq_level") == ((raw(f) & f->reg[MASK / 4]) != 0U), "C08");
	PART_CHECK(!nr || !(part_value(saved, "rx[0]") & ~0x8ffU), "C09");
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 offsets[] = {CON, TAR, SAR, SH, SL, FH, FL, DATA, RAW, STAT, STATUS, TX, RX, HOLD, ENABLE,
		MASK, RT, TT, CLEAR, 0x44U, 0x48U, 0x4cU, ABRT, 0x5cU, 0x60U, 0x64U, SOURCE, NACK, DMA, DT, DR,
		SETUP, ACK, ES, SPIKE, 0xa8U, 0xfcU, END, 2U, (uint32)-4};
	static const uint32 addresses[] = {SMALL, SMALL, OTHER, OTHER, WHOLE, NOBODY, 0x820U, 0x420U};
	static const uint32 controls[] = {0x65U, 0x265U, 0x45U, 0x75U, 0x64U, 0x25U, 0x365U};
	static const uint32 enables[] = {EN, EN, EN, EN | BLOCK, EN | BLOCK, EN | ABORT, 0U, 0U};
	uint32 what = part_random(random, 64U);
	(void)context;
	if (what < 12U) {
		return (PartEvent){READ, AT_SIZE(PART_PICK(random, offsets), 4U), 0U};
	}
	if (what < 18U) {
		return (PartEvent){READ, AT_SIZE(DATA, 4U), 0U};
	}
	if (what < 22U) {
		return (PartEvent){WRITE, AT_SIZE(CON, 4U), PART_PICK(random, controls)};
	}
	if (what < 27U) {
		return (PartEvent){WRITE, AT_SIZE(TAR, 4U), PART_PICK(random, addresses)};
	}
	if (what < 36U) {
		return (PartEvent){WRITE, AT_SIZE(ENABLE, 4U), PART_PICK(random, enables)};
	}
	if (what < 54U) {
		return (PartEvent){WRITE, AT_SIZE(DATA, 4U), part_random(random, 0x800U)};
	}
	if (what < 57U) {
		return (PartEvent){READ, AT_SIZE(ABRT, 4U), 0U};
	}
	if (what < 60U) {
		uint32 offset = PART_PICK(random, offsets);
		return (PartEvent){WRITE, AT_SIZE(offset, 4U), part_random(random, 0x10000U)};
	}
	if (what < 62U) {
		return (PartEvent){ANSWER, part_random(random, 2U), 0U};
	}
	return (PartEvent){what == 62U ? RESET : TICK, 0U, 0U};
}

#define W(offset, value, outputs) {1U, {WRITE, AT_SIZE(offset, 4U), value}, 0, outputs}
#define R(offset, result, outputs) {1U, {READ, AT_SIZE(offset, 4U), 0U}, result, outputs}
#define BAD(op, offset, size) {0U, {op, AT_SIZE(offset, size), 5U}, -1, ""}
#define REFUSES(yes) {0U, {ANSWER, yes, 0U}, 0, ""}

static const PartStep f01[] = {
	R(CON, 0x65, ""), R(STATUS, 6, ""), R(ES, 0, ""), R(0xf4, 0x1f1fea, ""), R(0xfc, 0x44570140, ""),
	{0U, {TICK, 0U, 0U}, -1, ""}, BAD(READ, 2, 4), BAD(READ, -4, 4), BAD(WRITE, END, 4), BAD(WRITE, CON, 1),
	W(CON, 0x101, ""), W(TAR, OTHER, ""), W(SAR, 2, ""), W(SH, 3, ""), W(SL, 9, ""), W(FH, 18, ""),
	W(FL, 3, ""), W(HOLD, 0x12345, ""), W(NACK, 1, ""), R(NACK, 1, ""),
	W(DMA, 3, "n2"), W(DT, 2, ""), W(DR, 3, ""),
	W(SETUP, 19, ""), W(ACK, 0, ""), W(SPIKE, 0, ""), W(RT, 9, ""), W(TT, 33, ""), W(MASK, 0x700, ""),
	W(ENABLE, 1, "n1"), W(CON, 0, ""), R(CON, 0x105, ""), R(SH, 6, ""), R(FL, 8, ""), R(SPIKE, 1, ""),
	R(TT, 32, ""), R(DATA, 0, ""), R(RAW, 17, ""), R(0x44, 0, ""), R(STAT, 0, "")
};
static const PartStep f02[] = {
	W(TAR, SMALL, ""), W(ENABLE, EN, "i1"), W(DATA, 1, "s64 w1"), R(STATUS, 0x27, ""),
	W(DATA, 2, "w2"), W(DATA, 3 | AGAIN, "s64 w3"), R(CLEAR, 0, ""), R(RAW, 0x110, ""),
	W(DATA, RD, "s65 r32"), W(DATA, RD, "r32"), R(RX, 2, ""), R(DATA, 0x820, ""), R(DATA, 0x21, ""),
	W(DATA, RD | AGAIN | STOP, "s65 r32 p32"), R(DATA, 0x822, ""), R(STATUS, 6, ""),
	W(MASK, 0x600, ""), R(0x60, 0, ""), R(0x64, 0, "i0"), R(0x5c, 0, ""), R(RAW, 16, "")
};
static const PartStep f03[] = {
	W(CON, 0x45, ""), W(TAR, OTHER, ""), W(MASK, 0x40, ""), W(ENABLE, EN, ""),
	W(DATA, 2, "s66 w2"), W(DATA, AGAIN | 3, "p33 s66 w3"), W(DATA, RD, "p33 s67 r33"),
	REFUSES(1), W(DATA, 1, "p33 s66 i1"), R(SOURCE, 1, ""), W(DATA, 2, ""), R(ABRT, 0, "i0"),
	REFUSES(0), W(DATA, RD, "s67 r33"), W(ENABLE, 0, "p33"), R(RX, 0, ""), R(RAW, 0x600, "")
};
static const PartStep f04[] = {
	W(TAR, OTHER, ""), W(MASK, 0x40, ""), W(ENABLE, EN, ""), W(DATA, 1, "s66 w1"),
	REFUSES(1), W(ENABLE, EN | BLOCK, ""), W(DATA, RD, ""), W(DATA, 2, ""), W(DATA, 4, ""),
	W(ENABLE, EN, "s67 p33 i1"), R(SOURCE, 0x1000001, ""), R(CLEAR, 0, "i0"), R(SOURCE, 0, ""),
	REFUSES(0), W(DATA, 9, "s66 w9"), W(ENABLE, EN | ABORT, "p33 i1"), R(ENABLE, 1, ""),
	R(SOURCE, 0x10000, ""), W(ENABLE, 0, ""), W(ENABLE, EN, ""), W(DATA, 8, "s66 w8"),
	{0U, {RESET, 0U, 0U}, 0, "p33 i0"}
};
static const PartStep f05[] = {
	W(CON, 0x25, ""), W(DMA, 1, "n2"), W(TAR, WHOLE, ""), W(ENABLE, EN, "i1 n1"), W(DATA, RD, ""), R(SOURCE, 1, ""),
	W(ENABLE, 0, ""), W(TAR, 0x820, ""), W(ENABLE, EN, ""), W(DATA, 0, "n4"), R(SOURCE, 16, ""), W(ENABLE, 0, ""),
	W(CON, 0x75, ""), W(TAR, SMALL, ""), W(ENABLE, EN, ""), W(DATA, 0, "n8"), R(SOURCE, 2, ""),
	W(ENABLE, 0, ""), W(CON, 0x64, ""), W(ENABLE, EN, ""), W(DATA, RD, ""), R(SOURCE, 0x800, ""),
	W(DMA, 3, ""), W(ENABLE, 0, ""), W(CON, 0x25, ""), W(TAR, 0x820, ""), W(ENABLE, EN, ""), W(DATA, 0, "")
};

static PartStep f06[80], f07[40], f08[45], f09[35];

static void fill_scripts(void)
{
	const PartStep read = R(DATA, PART_ANY, NULL);
	const PartStep receive = W(DATA, RD, NULL);
	const PartStep send = W(DATA, 9, "");
	f06[0] = (PartStep)W(CON, 0x265, "");
	f06[1] = (PartStep)W(TAR, SMALL, "");
	f06[2] = (PartStep)W(ENABLE, EN, "i1");
	f07[0] = (PartStep)W(TAR, SMALL, "");
	f07[1] = (PartStep)W(ENABLE, EN, "i1");
	f09[0] = (PartStep)W(TAR, SMALL, "");
	f09[1] = (PartStep)W(ENABLE, EN | BLOCK, "i1");
	f08[0] = (PartStep)W(TAR, SMALL, "");
	f08[1] = (PartStep)W(ENABLE, EN | BLOCK, "i1");
	for (uint32 i = 0U; i < 32U; i++) {
		f06[3U + i] = receive;
		f07[2U + i] = receive;
		f08[2U + i] = send;
		f09[2U + i] = (PartStep)W(DATA, 1U + i, NULL);
	}
	f09[34] = (PartStep)W(ENABLE, EN, NULL);
	f08[2] = (PartStep)W(DATA, 9, "i0");
	f06[35] = (PartStep)W(DATA, RD | AGAIN, "");
	f06[36] = (PartStep)W(DATA, RD | STOP, "");
	f06[37] = (PartStep)R(TX, 2, "");
	f06[38] = (PartStep)R(DATA, 0x820, "s65 r32");
	f06[39] = (PartStep)R(DATA, 0x21, "r32 p32");
	for (uint32 i = 40U; i < 72U; i++) {
		f06[i] = read;
	}
	f06[72] = (PartStep)R(STATUS, 6, "");
	f06[73] = (PartStep)R(RX, 0, "");
	f06[74] = (PartStep)R(TX, 0, "");
	f06[75] = (PartStep)R(RAW, 0x710, "");
	f06[76] = (PartStep)R(CLEAR, 0, "");
	f06[77] = (PartStep)R(RAW, 16, "");
	f06[78] = (PartStep)W(ENABLE, 0, "i0");
	f06[79] = (PartStep)R(RAW, 0, "");
	f07[34] = (PartStep)W(DATA, RD | STOP, "r32 p32");
	f07[35] = (PartStep)R(RAW, 0x716, "");
	f07[36] = (PartStep)R(0x48, 0, "");
	f07[37] = (PartStep)R(RAW, 0x714, "");
	f07[38] = (PartStep)W(ENABLE, 0, "i0");
	f07[39] = (PartStep)R(RX, 0, "");
	f08[34] = (PartStep)W(DATA, 2, "i1");
	f08[35] = (PartStep)R(STATUS, 0, "");
	f08[36] = (PartStep)R(RAW, 8, "");
	f08[37] = (PartStep)W(ENABLE, EN | ABORT, "");
	f08[38] = (PartStep)R(SOURCE, 0x10010000, "");
	f08[39] = (PartStep)R(TX, 0, "");
	f08[40] = (PartStep)R(ABRT, 0, "");
	f08[41] = (PartStep)W(ENABLE, EN, "");
	f08[42] = (PartStep)W(DATA, RD | STOP, "s65 r32 p32");
	f08[43] = (PartStep)W(ENABLE, EN | BLOCK, "");
	f08[44] = (PartStep)W(DATA, 9, "");
}

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->direction == WRITING)
AT(s02, f->direction == READING)
AT(s03, f->flushed)
AT(s04, f->nt && !(f->reg[ENABLE / 4] & BLOCK))
AT(s05, f->nr && f->direction == IDLE)
AT(s06, f->nt == 32U)
AT(s07, f->irq)
AT(s08, f->warnings == 15U)

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool open_bus(const void *context)
{
	return ((const F *)context)->direction != IDLE;
}

static std_bool blocked(const void *context)
{
	const F *f = context;
	return f->nt && (f->reg[ENABLE / 4] & BLOCK) && f->nr == 0U;
}

static std_bool flushed(const void *context)
{
	return ((const F *)context)->flushed;
}

static std_bool active(const void *context)
{
	return ((const F *)context)->irq;
}

static std_bool received(const void *context)
{
	return ((const F *)context)->nr != 0U;
}

static const PartBad bad[] = {
	{"C01", "con", 1U, always}, {"C02", "chip_at", 0U, open_bus}, {"C03", "flags", 0U, open_bus},
	{"C04", "enable", 0U, blocked}, {"C05", "enable", 1U, blocked}, {"C06", "enable", 0U, flushed},
	{"C07", "abort_source", 0U, flushed}, {"C08", "irq_level", 0U, active},
	{"C09", "rx[0]", 0x100U, received}
};

static const PartNeedless needless[] = {
	{"limit con", "only individual bits are used"}, {"limit tar", "the lookup uses seven bits"},
	{"limit sar", "readback only"}, {"limit ss_hcnt", "readback only"}, {"limit ss_lcnt", "readback only"},
	{"limit fs_hcnt", "readback only"}, {"limit fs_lcnt", "readback only"}, {"limit mask", "only masks bits"},
	{"limit flags", "only reports interrupts"}, {"limit rx_tl", "only compared with a count"},
	{"limit tx_tl", "only compared with a count"}, {"limit enable", "only individual bits are used"},
	{"limit sda_hold", "readback only"}, {"limit slv_data_nack_only", "readback only"},
	{"limit dma_cr", "readback only"}, {"limit dma_tdlr", "readback only"}, {"limit dma_rdlr", "readback only"},
	{"limit sda_setup", "readback only"}, {"limit ack_general_call", "readback only"},
	{"limit fs_spklen", "readback only"}, {"limit tx", "only the command bits are used"},
	{"limit rx", "only returned to the reader"}, {"limit bus", "only compared with directions"},
	{"limit chip_at", "the address must also match TAR"}, {"limit warnings", "only suppresses messages"},
	{"refuse invalid I#C register", "reserved bits and minima affect readback"},
	{"refuse disabled I#C with pending work", "a disabled controller can safely discard the queues"},
	{"refuse I#C command would have run", "the next access can drain the queue safely"},
	{"refuse invalid I#C interrupt level", "a wrong level can cause a spurious edge"},
	{"refuse invalid I#C receive byte", "reserved bits affect readback"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0U, 1U};
	static const char *const each[] = {"tx", "rx", NULL};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03),
		PART_SCRIPT("F04", 0U, f04), PART_SCRIPT("F05", 0U, f05), PART_SCRIPT("F06", 0U, f06),
		PART_SCRIPT("F07", 0U, f07), PART_SCRIPT("F08", 0U, f08), PART_SCRIPT("F09", 0U, f09)
	};
	static const PartMoment moments[] = {
		{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04},
		{"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
	};
	const PartCheck check = {
		.name = "dw-i2c", .state = model->state, .configs = 1U, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0U, 0U}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless,
		.needless_count = PART_COUNT(needless)
	};
	fill_scripts();
	return part_check_main(&check, argc, argv);
}
