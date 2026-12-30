/* docs/design/state/dw-ssi.md
 * SPDX-License-Identifier: MIT
 */
#include "stm32_spi_world.h"

enum { BASE = 0x1000, END = 0x400, ROOM = 32 };
enum { CTRL = 0, EN = 8, SER = 16, BAUD = 20, TT = 24, RT = 28, TX = 32, RX = 36,
	SR = 40, IMR = 44, ISR = 48, RAW = 52, TO = 56, RO = 60, RU = 64, ICR = 72, DMACR = 76,
	DR = 96, LAST = 236, SPI = 244 };

static const AthrillDeviceModelOps *const model = &athrill_device_dw_ssi_model;

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	return spi_open_node(model, "snps,dw-apb-ssi", BASE, (SpiDma){ .out = DR, .in = DR }, config != 0U);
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

static uint64 observed(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint32 before = e->op == WRITE ? warnings(w) : 0U;
	uint64 result = call(world, e, clock);
	uint32 changed = e->op == WRITE ? warnings(w) & ~before : 0U;
	if (changed) {
		part_output('n', changed);
	}
	return result;
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) X(W01) X(W02) X(W03) \
	X(W04) X(W05) X(W06) X(W07) X(E01) X(E02) X(E03) X(E04) X(E05) X(I01) X(R01) X(R02)
PART_LINES(LINES);

static const struct {
	const char *name;
	uint32 offset, mask;
} kept[] = {
	{"ctrlr0", CTRL, 0x017FFFFFU}, {"ctrlr1", 4U, 65535U}, {"ssienr", EN, 1U}, {"mwcr", 12U, 7U},
	{"ser", SER, 65535U}, {"baudr", BAUD, 65535U}, {"txftlr", TT, 31U}, {"rxftlr", RT, 31U},
	{"imr", IMR, 63U}, {"dmacr", DMACR, 3U}, {"dmatdlr", 80U, 255U}, {"dmardlr", 84U, 255U},
	{"rx_sample_dly", 240U, 255U}, {"spi_ctrlr0", SPI, 0xFF07FB3FU}, {"txd_drive_edge", 248U, 255U}
};

typedef struct {
	uint32 reg[64], tx[ROOM], rx[ROOM];
	uint32 nt, nr, flags, warnings;
	std_bool irq;
	std_bool dmas, ask_tx, ask_rx;
	SpiDma dma;
	BusF bus;
	uint64 clock;
} F;

static uint32 raw(const F *f)
{
	uint32 tx = f->reg[EN / 4] && f->nt <= f->reg[TT / 4];
	uint32 rx = f->nr > f->reg[RT / 4];
	return f->flags + tx + 16U * rx;
}

static uint64 spi_access(void *context, const PartEvent *e);

static void update_lines(F *f)
{
	std_bool level = (raw(f) & f->reg[IMR / 4]) != 0U;
	L(I01);
	if (level != f->irq) {
		f->irq = level;
		part_output('i', level);
	}
	if (!f->dmas) {
		return;
	}
	if (f->ask_rx != ((f->reg[DMACR / 4] & 1U) && f->nr)) {
		L(R01);
		f->ask_rx = !f->ask_rx;
		spi_dma_told(&f->dma, FALSE, f->ask_rx, spi_access, f);
	}
	uint32 enables = f->reg[DMACR / 4];
	std_bool space = f->nt < ROOM && f->nt <= f->reg[80U / 4];
	if (enables == 3U && f->reg[0] / 256U % 4U == 0U) {
		space = space && f->nt + f->nr < ROOM;
	}
	if (f->ask_tx != ((enables & 2U) && f->reg[EN / 4] && space)) {
		L(R02);
		f->ask_tx = !f->ask_tx;
		spi_dma_told(&f->dma, TRUE, f->ask_tx, spi_access, f);
	}
}

static void reset(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->reg[SPI / 4] = 0x03000000U;
	f->nt = 0U;
	f->nr = 0U;
	f->flags = 0U;
	spi_bus_want(&f->bus, 0U, FALSE);
	spi_bus_want(&f->bus, 1U, FALSE);
	update_lines(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->dmas = config != 0U;
	f->dma = (SpiDma){ .out = DR, .in = DR };
	spi_bus_start(&f->bus);
	reset(f);
}

static uint32 take(uint32 *queue, uint32 *count)
{
	uint32 value = queue[0];
	(*count)--;
	memmove(queue, queue + 1, *count * sizeof(*queue));
	return value;
}

static uint32 unsupported(uint32 control, uint32 bits, uint32 mode)
{
	uint32 notes = bits % 8U ? 1U : 0U;
	if (mode >= 2U) {
		notes |= 1U << (mode - 1U);
	}
	if (control & 0x30U) {
		notes |= 8U;
	}
	if (control & 0x600000U) {
		notes |= 16U;
	}
	if (control & 0x800U) {
		notes |= 32U;
	}
	return notes;
}

static void go(F *f)
{
	uint32 control = f->reg[0];
	uint32 mode = control / 256U % 4U;
	uint32 wide = control / 65536U % 32U;
	uint32 bits = 1U + (wide ? wide : control % 16U);

	while (f->nt && f->reg[EN / 4] && f->reg[SER / 4] && f->reg[BAUD / 4]) {
		uint32 frame = take(f->tx, &f->nt);
		uint32 notes = unsupported(control, bits, mode);
		L(E01);
		if (notes) {
			L(E02);
			f->warnings |= notes;
			continue;
		}
		uint32 answer = spi_frame(&f->bus, frame, bits / 8U, bits, FALSE, f->clock);
		if (mode == 1U) {
			L(E03);
		} else if (f->nr == ROOM) {
			L(E04);
			f->flags |= 8U;
		} else {
			L(E05);
			f->rx[f->nr++] = answer;
		}
	}
}

static uint32 read_register(F *f, uint32 d)
{
	if (d >= DR && d <= LAST) {
		if (f->nr) {
			L(Q01);
			return take(f->rx, &f->nr);
		}
		L(Q02);
		f->flags |= 4U;
		return 0U;
	}
	if (d == TX || d == RX || d == SR) {
		L(Q03);
		if (d == SR) {
			return 2U * (f->nt < ROOM) + 4U * !f->nt + 8U * !!f->nr + 16U * (f->nr == ROOM);
		}
		return d == TX ? f->nt : f->nr;
	}
	if (d == ISR || d == RAW) {
		L(Q04);
		return d == RAW ? raw(f) : raw(f) & f->reg[IMR / 4];
	}
	if (d >= TO && d <= ICR) {
		static const uint32 clears[] = {2U, 8U, 4U, 0U, 14U};
		L(Q05);
		f->flags &= ~clears[(d - TO) / 4U];
		return 0U;
	}
	if (d == 88U || d == 92U) {
		L(Q06);
		return d == 88U ? 0x51535049U : 0x3430322AU;
	}
	L(Q07);
	return d < 256U ? f->reg[d / 4U] : 0U;
}

static void write_register(F *f, uint32 d, uint32 w)
{
	if (d >= DR && d <= LAST) {
		if (!f->reg[EN / 4]) {
			L(W01);
		} else if (f->nt == ROOM) {
			L(W02);
			f->flags |= 2U;
		} else {
			L(W03);
			f->tx[f->nt++] = w;
			go(f);
		}
		return;
	}
	for (uint32 i = 0U; i < PART_COUNT(kept); i++) {
		if (kept[i].offset != d) {
			continue;
		}
		if ((d == TT || d == RT) && w >= ROOM) {
			L(W04);
			return;
		}
		L(W05);
		f->reg[d / 4U] = w & kept[i].mask;
		if (d == EN && !(w & 1U)) {
			L(W06);
			f->nt = 0U;
			f->nr = 0U;
		}
		if (d == DMACR && (w & 3U) && !f->dmas) {
			L(W07);
			f->warnings |= 64U;
		}
		go(f);
		return;
	}
}

static uint64 spi_access(void *context, const PartEvent *e)
{
	F *f = context;
	uint64 d = offset_of(e);
	uint32 size = size_of(e);
	uint32 value = 0U;

	if (d >= END || (size != 1U && size != 2U && size != 4U) || d % size ||
	    (size != 4U && (d < DR || d > LAST))) {
		L(A01);
		return UINT64_MAX;
	}
	uint32 mask = UINT32_MAX >> (32U - 8U * size);
	if (e->op == READ) {
		value = read_register(f, (uint32)d) & mask;
	} else {
		write_register(f, (uint32)d, (uint32)e->b & mask);
	}
	update_lines(f);
	return value;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 before = f->warnings;
	(void)known;
	f->clock = clock;
	if (e->op == TICK) {
		return 0U;
	}
	if (e->op == RESET) {
		reset(f);
		return 0U;
	}
	if (e->op == PIN) {
		spi_bus_f_edge(&f->bus, (unsigned)e->a, e->b != 0U);
		return 0U;
	}
	if (e->op == DMA) {
		spi_dma_set(&f->dma, e);
		return 0U;
	}
	uint64 value = spi_access(f, e);
	if (f->warnings != before) {
		part_output('n', f->warnings & ~before);
	}
	return value;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "irq_level", f->irq);
	for (uint32 i = 0U; i < PART_COUNT(kept); i++) {
		part_x(to, kept[i].name, f->reg[kept[i].offset / 4U]);
		if (kept[i].offset == IMR) {
			part_x(to, "flags", f->flags);
		}
	}
	part_x(to, "tx_count", f->nt);
	for (uint32 i = 0U; i < f->nt; i++) {
		part_x(to, "tx", f->tx[i]);
	}
	part_x(to, "rx_count", f->nr);
	for (uint32 i = 0U; i < f->nr; i++) {
		part_x(to, "rx", f->rx[i]);
	}
	part_x(to, "warnings", f->warnings);
	part_x(to, "tx_request", f->ask_tx);
	part_x(to, "rx_request", f->ask_rx);
	spi_bus_f_x(&f->bus, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 nt = part_value(saved, "tx_count");
	uint64 nr = part_value(saved, "rx_count");
	(void)clock;
	PART_CHECK(!(part_value(saved, "ctrlr0") & ~0x017FFFFFULL) &&
		!(part_value(saved, "spi_ctrlr0") & ~0xFF07FB3FULL) && !(part_value(saved, "flags") & ~14ULL), "C01");
	PART_CHECK(f->dmas || !part_value(saved, "dmacr") || (part_value(saved, "warnings") & 64U), "C02");
	PART_CHECK(part_value(saved, "ssienr") || (!nt && !nr), "C03");
	PART_CHECK(!nt || !part_value(saved, "ser") || !part_value(saved, "baudr"), "C04");
	PART_CHECK(part_value(saved, "irq_level") == ((raw(f) & f->reg[IMR / 4]) != 0U), "C05");
	PART_CHECK(part_value(saved, "tx_request") == f->ask_tx && part_value(saved, "rx_request") == f->ask_rx, "C06");
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 controls[] = {7U, 15U, 0x170000U, 0x1F0000U, 0x107U, 0x207U, 0x307U, 0x800U, 0U};
	static const uint32 offsets[] = {TT, RT, SR, IMR, ISR, RAW, TO, RO, RU, ICR, DMACR, 80U, 84U, SPI, 0xFCU, END, 2U};
	static const uint32 sizes[] = {1U, 2U, 4U, 4U};
	static const uint32 gates[] = {EN, SER, BAUD};
	const F *f = context;
	uint32 kind = part_random(r, 64U);
	if (kind < 2U) {
		return (PartEvent){kind ? TICK : RESET, 0U, 0U};
	}
	if (kind < 6U) {
		uint32 pin = part_random(r, 2U);
		return (PartEvent){PIN, pin, part_random(r, 2U)};
	}
	if (kind < 14U) {
		uint32 gate = PART_PICK(r, gates);
		return (PartEvent){WRITE, AT_SIZE(gate, 4U), part_random(r, 3U)};
	}
	if (kind < 21U) {
		return (PartEvent){WRITE, AT_SIZE(CTRL, 4U), PART_PICK(r, controls)};
	}
	if (kind < 36U) {
		uint32 d = PART_PICK(r, offsets);
		return (PartEvent){kind < 28U ? READ : WRITE, AT_SIZE(d, 4U), part_random(r, 64U)};
	}
	uint32 size = PART_PICK(r, sizes);
	return (PartEvent){kind < 56U || !f->nr ? WRITE : READ, AT_SIZE(DR, size), part_random(r, UINT32_MAX)};
}

#define W(d, w, out) {1U, {WRITE, AT_SIZE(d, 4U), w}, 0U, out}
#define R(d, v, out) {1U, {READ, AT_SIZE(d, 4U), 0U}, v, out}
#define PIN_TO(n, level, out) {1U, {PIN, n, level}, 0U, out}

static const PartStep f01[] = {
	R(SR, 6U, ""), R(88U, 0x51535049U, ""), R(92U, 0x3430322AU, ""), R(SPI, 0x03000000U, ""),
	{0U, {READ, AT_SIZE(2U, 4U), 0U}, -1, ""}, {0U, {WRITE, AT_SIZE(END, 4U), 1U}, -1, ""},
	{0U, {READ, AT_SIZE(CTRL, 1U), 0U}, -1, ""}, W(0x100U, 1U, ""), R(0x100U, 0U, ""),
	W(CTRL, UINT32_MAX, ""), W(4U, 2U, ""), W(12U, 4U, ""), W(SER, 1U, ""), W(BAUD, 3U, ""),
	W(TT, 5U, ""), W(RT, 2U, ""), W(TT, 32U, ""), W(RT, 33U, ""), W(IMR, 63U, ""),
	W(DMACR, 3U, "n64"), W(80U, 1U, ""), W(84U, 2U, ""), W(240U, 4U, ""), W(SPI, 7U, ""),
	W(248U, 8U, ""), W(EN, 1U, "i1"), R(CTRL, 0x017FFFFFU, ""), R(4U, 2U, ""), R(12U, 4U, ""),
	R(BAUD, 3U, ""), R(TT, 5U, ""), R(RT, 2U, ""), R(IMR, 63U, ""), R(DMACR, 3U, ""),
	R(80U, 1U, ""), R(84U, 2U, ""), R(240U, 4U, ""), R(SPI, 7U, ""), R(248U, 8U, ""),
	{1U, {RESET, 0U, 0U}, 0U, "i0"}, W(DMACR, 1U, "")
};

static const PartStep f02[] = {
	PIN_TO(0U, 0U, "s0"), W(CTRL, 7U, ""), W(DR, 9U, ""), W(EN, 1U, ""), W(BAUD, 2U, ""),
	W(DR, 1U, ""), W(LAST, 2U, ""), R(TX, 2U, ""), W(SER, 1U, "b1 b2"),
	R(DR, 0xA4U, ""), W(BAUD, 0U, ""), W(DR, 3U, ""), R(RX, 1U, ""),
	W(BAUD, 4U, "b3"), R(LAST, 0xA7U, ""), R(DR, 0xA6U, ""),
	PIN_TO(0U, 1U, "d0"), PIN_TO(1U, 0U, "s1"), W(CTRL, 15U, ""), W(DR, 0x1234U, "b274 b308"),
	R(DR, 0x486EU, ""), W(CTRL, 0x170007U, ""), W(DR, 0x12345678U, "b308 b342 b376"),
	R(DR, 0x6E0C22U, ""), W(CTRL, 0x1F0000U, ""), W(DR, 0x12345678U, "b274 b308 b342 b376"),
	R(DR, 0x486E0C22U, ""), W(CTRL, 0x107U, ""), W(DR, 7U, "b263"), R(RX, 0U, ""),
	PIN_TO(1U, 1U, "d1"), W(CTRL, 15U, ""), W(DR, 0U, ""), R(DR, 0xFFFFU, "")
};

static const PartStep f03[] = {
	W(IMR, 1U, ""), W(EN, 1U, "i1"), W(DR, 1U, "i0"), W(TT, 1U, "i1"), W(TT, 0U, "i0"),
	W(CTRL, 7U, ""), W(SER, 1U, ""), W(BAUD, 1U, "i1"), W(IMR, 16U, ""), R(ISR, 16U, ""),
	W(RT, 1U, "i0"), W(DR, 2U, "i1"), R(ICR, 0U, ""), R(DR, 255U, "i0"), W(SER, 0U, ""),
	W(DR, 3U, ""), W(EN, 0U, ""), R(RAW, 0U, ""), W(IMR, 4U, ""), R(DR, 0U, "i1"),
	R(68U, 0U, ""), R(RU, 0U, "i0")
};

static const PartStep f04[] = {
	PIN_TO(0U, 0U, "s0"), W(EN, 1U, ""), W(SER, 1U, ""), W(CTRL, 0x600B30U, ""),
	W(DR, 1U, ""), W(BAUD, 1U, "n61"), W(DR, 1U, ""), W(CTRL, 0x207U, ""), W(DR, 1U, "n2"),
	W(DR, 1U, ""), W(DMACR, 2U, "n64"), W(DMACR, 3U, ""), R(RX, 0U, ""), R(TX, 0U, ""),
	W(CTRL, 7U, ""), W(DR, 1U, "b1"), R(DR, 0xA4U, "")
};

static PartStep f05[82];

static const PartStep f06[] = {
	W(CTRL, 7U, ""), W(BAUD, 2U, ""), W(EN, 1U, ""), W(84U, 255U, ""), W(DMACR, 3U, "t1"),
	{1U, {WRITE, AT_SIZE(DR, 1U), 0x1234U}, 0U, "t0"}, W(80U, 1U, "t1"),
	W(SER, 1U, "r1"), {1U, {READ, AT_SIZE(LAST, 2U), 0U}, 255U, "r0"},
	W(DMACR, 0U, "t0"), PIN_TO(0U, 0U, "s0"),
	{0U, {DMA, DMA_MODE(MOVE, 1U), 3U}, 0U, ""}, W(DMACR, 3U, NULL), R(RX, 0U, ""),
	{1U, {RESET, 0U, 0U}, 0U, "d0 t0"}
};

static void fill_script(void)
{
	uint32 n = 0U;
	f05[n++] = (PartStep)PIN_TO(0U, 0U, "s0");
	f05[n++] = (PartStep)W(CTRL, 7U, "");
	f05[n++] = (PartStep)W(BAUD, 1U, "");
	f05[n++] = (PartStep)W(EN, 1U, "");
	f05[n++] = (PartStep)W(IMR, 14U, "");
	for (uint32 i = 0U; i < ROOM; i++) {
		f05[n++] = (PartStep)W(DR, i + 1U, "");
	}
	f05[n++] = (PartStep)W(DR, 99U, "i1");
	f05[n++] = (PartStep)R(SR, 0U, "");
	f05[n++] = (PartStep)R(DR, 0U, "");
	f05[n++] = (PartStep)W(SER, 1U, NULL);
	f05[n++] = (PartStep)W(DR, 33U, "b33");
	f05[n++] = (PartStep)R(RAW, 31U, "");
	f05[n++] = (PartStep)R(SR, 30U, "");
	f05[n++] = (PartStep)R(TO, 0U, "");
	f05[n++] = (PartStep)R(RO, 0U, "");
	f05[n++] = (PartStep)R(RU, 0U, "i0");
	for (uint32 i = 0U; i < ROOM; i++) {
		f05[n++] = (PartStep)R(DR, (i + 1U) ^ 0xA5U, "");
	}
	f05[n++] = (PartStep)R(SR, 6U, "");
	f05[n++] = (PartStep)R(DR, 0U, "i1");
	f05[n++] = (PartStep)R(ICR, 0U, "i0");
}

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->nt && !f->reg[SER / 4] && f->reg[BAUD / 4])
AT(s02, f->nr)
AT(s03, f->bus.chip[0].selected && f->bus.chip[0].items && f->nr)
AT(s04, f->flags & 2U)
AT(s05, f->flags & 4U)
AT(s06, f->flags & 8U)
AT(s07, f->irq)
AT(s08, f->warnings == 127U)
AT(s09, f->ask_tx && f->ask_rx)

static std_bool any(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool dma(const void *context)
{
	const F *f = context;
	return !f->dmas && f->reg[DMACR / 4] != 0U;
}

static std_bool received(const void *context)
{
	return ((const F *)context)->nr != 0U;
}

static std_bool waiting(const void *context)
{
	const F *f = context;
	return f->nt && !f->reg[SER / 4] && f->reg[BAUD / 4];
}

static std_bool high(const void *context)
{
	return ((const F *)context)->irq;
}

static const PartBad bad[] = {
	{"C01", "ctrlr0", 0x800000U, any}, {"C01", "spi_ctrlr0", 0x40U, any}, {"C01", "flags", 1U, any},
	{"C02", "warnings", 0U, dma}, {"C03", "ssienr", 0U, received}, {"C04", "ser", 1U, waiting},
	{"C05", "irq_level", 0U, high}, {"C06", "tx_request", 1U, any}
};

static const PartNeedless needless[] = {
	SPI_BUS_NEEDLESS,
	{"limit ctrlr0", "only individual fields are used"}, {"limit ctrlr1", "readback only"},
	{"limit ssienr", "only tested for zero"}, {"limit mwcr", "readback only"},
	{"limit ser", "only tested for zero"}, {"limit baudr", "only tested for zero"},
	{"limit txftlr", "only compared with a count"}, {"limit rxftlr", "only compared with a count"},
	{"limit imr", "only masks bits"}, {"limit flags", "only reports interrupts"},
	{"limit dmacr", "only the two enables are used"}, {"limit dmatdlr", "only compared with a count"},
	{"limit dmardlr", "readback only"}, {"limit rx_sample_dly", "readback only"},
	{"limit spi_ctrlr0", "readback only"}, {"limit txd_drive_edge", "readback only"},
	{"limit warnings", "only suppresses messages"},
	{"refuse invalid SPI register", "reserved bits affect readback"},
	{"refuse missing SPI DMA warning", "only suppresses messages"},
	{"refuse disabled SPI with pending frames", "the FIFOs are bounded"},
	{"refuse SPI frame would have run", "the next transfer can drain the queue safely"},
	{"refuse invalid SPI interrupt level", "a wrong level can cause a spurious edge"},
	{"refuse invalid SPI DMA request", "a wrong level can cause a spurious request"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0U, 1U, 9U};
	static const char *const each[] = {"tx", "rx", "chips.selected", "selected", "open", NULL};
	static const char *const checks[] = {"chip_count", SPI_BUS_AT_REST, "frame_items", "completed",
		"completion_time", NULL};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03),
		PART_SCRIPT("F04", 0U, f04), PART_SCRIPT("F05", 0U, f05), PART_SCRIPT("F06", 1U, f06)
	};
	static const PartMoment moments[] = {
		{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04},
		{"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}
	};
	const PartCheck check = {
		.name = "dw-ssi", .state = model->state, .configs = 2U, .open = open_world, .close = close_world,
		.instance = instance, .model = observed, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0U, 0U}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .checks = checks, .needless = needless,
		.needless_count = PART_COUNT(needless)
	};
	fill_script();
	return part_check_main(&check, argc, argv);
}
