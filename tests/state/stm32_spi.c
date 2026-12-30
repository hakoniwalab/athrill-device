/* docs/design/state/stm32-spi.md
 * SPDX-License-Identifier: MIT
 */
#include "stm32_spi_world.h"

enum { N2 = 1, N3 = 2, N4 = 4, N5 = 8, N6 = 16, N7 = 32, N8 = 64, N17 = 128, N18 = 256 };
enum { BASE = 0x40013000, ROOM = 4 };
enum { CR1 = 0, CR2 = 4, SR = 8, DR = 0x0c, CRCPR = 0x10, RXCRCR = 0x14, TXCRCR = 0x18, I2SCFGR = 0x1c, I2SPR = 0x20, WORDS = 9 };
enum { SPE = 0x40, MSTR = 4, LSBFIRST = 0x80 };
enum { RXDMAEN = 1, TXDMAEN = 2, ERRIE = 0x20, RXNEIE = 0x40, TXEIE = 0x80, FRXTH = 0x1000 };
enum { RXNE = 1, TXE = 2, OVR = 0x40 };

/* F */

#define LINES(X) X(Z01) X(Z02) X(M01) X(M02) X(M03) X(M04) X(V01) X(V02) X(V03) X(V04) X(V05) X(R01) X(R02) X(R03) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(I01) X(I02) X(I03)
PART_LINES(LINES);

typedef struct {
	uint32 word[WORDS];	/* those of SR and DR stay 0 */
	uint8 q[ROOM];
	unsigned length;
	std_bool sent_t, sent_r;
	BusF bus;
	/* Not in the code: bytes that wait for SPE (N3), OVR and whether DR was read since (N7), the interrupt line (N8) */
	uint8 ahead[ROOM];
	unsigned waiting;
	std_bool lost, seen, high;
	unsigned known;
	/* P */
	SpiDma dma;
	uint64 clock;
} F;

static unsigned bits_of(const F *f)
{
	unsigned d = f->word[CR2 / 4] >> 8 & 15U;
	return d < 3U ? 8U : d + 1U;
}
static unsigned bytes_of(const F *f) { return bits_of(f) <= 8U ? 1U : 2U; }

static uint32 status(const F *f)
{
	unsigned need = bytes_of(f) == 1U && (f->word[CR2 / 4] & FRXTH) ? 1U : 2U;
	uint32 value = (f->length >= need ? RXNE : 0U) | (f->waiting <= 2U ? TXE : 0U) | (f->lost ? OVR : 0U);
	return value | (f->length < 3U ? f->length : 3U) << 9 | (f->waiting < 3U ? f->waiting : 3U) << 11;
}

static std_bool wants(const F *f, std_bool transmit)
{
	return transmit ? (f->word[CR2 / 4] & TXDMAEN) && (status(f) & TXE) : (f->word[CR2 / 4] & RXDMAEN) && (status(f) & RXNE);
}

static uint64 access(void *context, const PartEvent *e);

/* After each access, and after a reset only the first */
static void tell(F *f, std_bool dma)
{
	uint32 enables = f->word[CR2 / 4], now = status(f);
	std_bool high = ((enables & TXEIE) && (now & TXE)) || ((enables & RXNEIE) && (now & RXNE)) || ((enables & ERRIE) && (now & OVR));
	if (high != f->high && !(f->known & N8)) {
		L(I01);
		f->high = high;
		part_output('i', high);
	}
	if (!dma) {
		return;
	}
	std_bool early = wants(f, TRUE), receive = wants(f, FALSE);
	if (receive != f->sent_r) {
		L(I02);
		f->sent_r = receive;
		spi_dma_told(&f->dma, FALSE, receive, access, f);
	}
	std_bool transmit = f->known & N17 ? early : wants(f, TRUE);
	if (transmit != f->sent_t) {
		L(I03);
		f->sent_t = transmit;
		spi_dma_told(&f->dma, TRUE, transmit, access, f);
	}
}

static void frame(F *f, uint32 x)
{
	unsigned g = bytes_of(f), n = f->known & N5 ? 8U * g : bits_of(f);
	L(W03);
	uint32 y = spi_frame(&f->bus, x, g, n, (f->word[CR1 / 4] & LSBFIRST) && !(f->known & N4), f->clock);
	if (!(f->known & N7) && (f->lost || f->length + g > ROOM)) {
		L(W04);
		f->lost = TRUE;
		return;
	}
	L(W05);
	for (unsigned i = 0; i < g && f->length < ROOM; i++) {
		f->q[f->length++] = (uint8)(y >> (8U * i));
	}
}

static void write_data(F *f, uint32 size, uint32 x)
{
	unsigned g = bytes_of(f), k = g == 2U || size >= 2U ? 2U : 1U;
	L(W01);
	if (f->word[CR1 / 4] & SPE) {
		L(W02);
		for (unsigned i = 0; i < k; i += g) {
			frame(f, x >> (8U * i));
		}
		return;
	}
	for (unsigned i = 0; i < k && f->waiting < ROOM && !(f->known & N3); i++) {
		f->ahead[f->waiting++] = (uint8)(x >> (8U * i));
	}
}

static uint32 take(F *f)
{
	uint32 value = f->q[0];
	if (f->length == 0U) {
		return 0;
	}
	f->length--;
	memmove(f->q, f->q + 1, f->length);
	return value;
}

static uint32 read_data(F *f, uint32 size)
{
	L(R02);
	f->seen = f->lost;
	uint32 value = take(f);
	return size >= 2U || bytes_of(f) == 2U ? value | take(f) << 8 : value;
}

static void write_control(F *f, uint32 old)
{
	uint32 now = f->word[CR1 / 4];
	L(V04);
	if (!(now & SPE)) {
		f->length = f->known & N2 ? 0U : f->length;
	} else if (!(old & SPE)) {
		unsigned g = bytes_of(f), count = f->waiting;
		L(V05);
		f->waiting = 0;
		for (unsigned i = 0; i + g <= count; i += g) {
			L(W06);
			frame(f, f->ahead[i] | (g == 2U ? (uint32)f->ahead[i + 1U] << 8 : 0U));
		}
	}
}

static uint64 access(void *context, const PartEvent *e)
{
	F *f = context;
	uint64 d = offset_of(e);
	uint32 size = size_of(e);
	L(M01);
	if (d >= 0x400U || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	uint32 o = (uint32)d & ~3U, s = 8U * ((uint32)d & 3U);
	uint64 value = 0;
	L(M02);
	if (e->op == READ) {
		L(M03);
		part_output('e', 0);
		if (o == SR) {
			L(R01);
			value = status(f);
			if (f->seen) {
				f->lost = f->seen = FALSE;
			}
		} else if (o == DR) {
			value = read_data(f, size);
		} else {
			L(R03);
			value = o < 4U * WORDS ? f->word[o / 4U] >> s : 0U;
		}
	} else if (o == DR) {
		write_data(f, size, (uint32)e->b);
	} else if (o == SR || o >= 4U * WORDS || (!(f->known & N18) && (o == RXCRCR || o == TXCRCR))) {
		L(V01);
	} else {
		uint32 mask = low_bits(8U * size) << s, old = f->word[o / 4U], now = (old & ~mask) | ((uint32)e->b << s & mask);
		L(V02);
		if (o == CR2 && (now >> 8 & 15U) < 3U && !(f->known & N6)) {
			L(V03);
			now = (now & ~0xf00U) | 0x700U;
		}
		f->word[o / 4U] = now;
		if (o == CR1) {
			write_control(f, old);
		}
	}
	L(M04);
	tell(f, TRUE);
	return value;
}

static void reset_part(F *f)
{
	L(Z01);
	memset(f->word, 0, sizeof(f->word));
	f->word[CR2 / 4] = 0x700;
	f->word[CRCPR / 4] = 7;
	f->word[I2SPR / 4] = 2;
	f->length = f->waiting = 0;
	f->sent_t = f->sent_r = f->lost = f->seen = FALSE;
	L(Z02);
	spi_bus_want(&f->bus, 0, FALSE);
	spi_bus_want(&f->bus, 1, FALSE);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	(void)config;
	reset_part(f);
	spi_bus_start(&f->bus);
	f->dma = (SpiDma){ .out = DR, .in = DR, .enables = CR2 };
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->known = known;
	f->clock = clock;
	switch (e->op) {
	case TICK:
	case HANDLER:
		return 0;
	case RESET:
		reset_part(f);
		tell(f, FALSE);
		return 0;
	case PIN:
		spi_bus_f_edge(&f->bus, (unsigned)e->a, e->b != 0U);
		return 0;
	case DMA:
		spi_dma_set(&f->dma, e);
		return 0;
	default:
		return access(f, e);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < WORDS; i++) {
		if (4U * i != SR && 4U * i != DR) {
			part_x(to, "regs", f->word[i]);
		}
	}
	part_x(to, "rx_count", f->length);
	for (unsigned i = 0; i < f->length; i++) {
		part_x(to, "rx", f->q[i]);
	}
	part_x(to, "tx_request", f->sent_t);
	spi_bus_f_x(&f->bus, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	PART_CHECK((part_value(saved, "regs[0]") & SPE) || part_value(saved, "rx_count") == 0U, "C01");
	PART_CHECK(f->sent_r == wants(f, FALSE), "C02");
}

enum { ON = SPE | MSTR };

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 sizes[] = {1, 1, 1, 2, 2, 4}, odd_sizes[] = {0, 3, 8, 1, 2}, odd[] = {0x3ff, 0x400, (uint32)-1};
	static const uint32 formats[] = {0x700, 0x700, 0x1700, 0x1700, 0xf00, 0x300, 0xb00, 0x100, 0x1100};
	const F *f = context;
	uint32 kind = part_random(r, 100);
	if (kind < 2U) {
		return (PartEvent){part_random(r, 3) == 0U ? RESET : TICK, 0, 0};
	}
	if (kind < 8U) {
		uint32 pin = part_random(r, 2);
		return (PartEvent){PIN, pin, part_random(r, 2)};
	}
	if (kind < 12U) {
		uint32 mode = part_random(r, 3);
		uint32 size = 1U + part_random(r, 2);
		return (PartEvent){DMA, DMA_MODE(mode, size), part_random(r, 6)};
	}
	if (kind < 18U) {
		uint32 offset = part_random(r, 4) ? part_random(r, 0x28) : PART_PICK(r, odd);
		unsigned op = part_random(r, 5);
		uint32 size = PART_PICK(r, odd_sizes);
		return (PartEvent){op == 0U ? READ_NULL : op < 3U ? READ : WRITE, AT_SIZE(offset, size), part_random(r, UINT32_MAX)};
	}
	if (kind < 24U) {
		unsigned op = part_random(r, 2) ? READ : WRITE;
		uint32 offset = CRCPR + 4U * part_random(r, 5);
		return (PartEvent){op, AT_SIZE(offset, 4), part_random(r, UINT32_MAX)};
	}
	if (kind < 29U || !(f->word[CR1 / 4] & SPE)) {
		return (PartEvent){WRITE, AT_SIZE(CR1, 4), part_random(r, 6) == 0U ? MSTR : ON | (part_random(r, 4) == 0U ? LSBFIRST : 0U)};
	}
	if (kind < 40U) {
		uint32 value = PART_PICK(r, formats);
		value |= part_random(r, 4);
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), value | (part_random(r, 3) ? 0U : part_random(r, 8) << 5)};
	}
	if (kind < 50U) {
		return (PartEvent){READ, AT_SIZE(SR, 4), 0};
	}
	uint32 size = PART_PICK(r, sizes);
	return (PartEvent){kind < 75U ? WRITE : READ, AT_SIZE(DR, size), part_random(r, UINT32_MAX)};
}

/* The table of the specification */

#define W(offset, value, told) {1, {WRITE, AT_SIZE(offset, 4), (uint32)(value)}, 0, told}
#define WS(offset, size, value, told) {1, {WRITE, AT_SIZE(offset, size), value}, 0, told}
#define R(offset, value) {1, {READ, AT_SIZE(offset, 4), 0}, (uint32)(value), "e0"}
#define RS(offset, size, value, told) {1, {READ, AT_SIZE(offset, size), 0}, value, "e0" told}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define PIN_TO(chip, level, told) {1, {PIN, chip, level}, 0, told}
#define SET_DMA(mode, size, words) {0, {DMA, DMA_MODE(mode, size), words}, 0, ""}
#define DO_RESET(told) {1, {RESET, 0, 0}, 0, told}
#define SELECT PIN_TO(0, 0, "s0")
#define UP SELECT, W(CR1, ON, "")

static const PartStep f01[] = {
	UP, WS(DR, 1, 0x12, "b18"), W(I2SCFGR, 5, ""), DO_RESET("d0"), R(CR1, 0), R(CR2, 0x700), R(SR, 2), R(CRCPR, 7), R(RXCRCR, 0), R(TXCRCR, 0),
	R(I2SCFGR, 0), R(I2SPR, 2), R(0x24, 0), R(DR, 0), {5, {TICK, 0, 0}, 0, ""}
};
static const PartStep f02[] = {
	W(CRCPR, 0x12345678, ""), WS(CRCPR + 1, 1, 0xab, ""), R(CRCPR, 0x1234ab78), RS(CRCPR + 2, 2, 0x1234, ""), WS(CRCPR + 3, 4, 0x44332211, ""),
	R(CRCPR, 0x1134ab78), BAD(WRITE, CRCPR, 3), BAD(READ, CRCPR, 0), BAD(READ, 0x400, 4), BAD(WRITE, -4, 4), BAD(READ_NULL, SR, 4),
	RS(0x3ff, 4, 0, ""), W(SR, 0, ""), W(0x24, 9, ""), R(SR, 2), R(CRCPR, 0x1134ab78)
};
static const PartStep f03[] = {
	W(CR1, ON, ""), WS(DR, 1, 0x12, ""), SELECT, WS(DR, 2, 0x3412, "b18 b52"), PIN_TO(0, 1, "d0"), RS(DR, 1, 0xff, ""), RS(DR, 2, 0x91b7, ""),
	RS(DR, 1, 0, ""), PIN_TO(1, 0, "s1"), WS(DR, 4, 0x44332211, "b273 b290"), RS(DR, 4, 0x784b, "")
};
static const PartStep f04[] = {
	UP, WS(DR, 1, 0x12, "b18"), R(SR, 0x202), W(CR2, 0x701, ""), W(CR2, 0x1701, "r1"), R(SR, 0x203), WS(DR, 1, 0x34, "b52"), R(SR, 0x403),
	RS(DR, 1, 0xb7, ""), RS(DR, 1, 0x91, " r0"), R(SR, 2), W(CR2, 0xf01, ""), WS(DR, 1, 1, "b0 b1 r1"), RS(DR, 1, 0xa5a4, " r0")
};
static const PartStep f05[] = {
	UP, W(CR2, 0xf00, ""), WS(DR, 2, 0x1234, "b18 b52"), RS(DR, 2, 0xb791, ""), W(CR1, ON | LSBFIRST, ""), WS(DR, 2, 0x1234, "b44 b72"),
	RS(DR, 2, 0xb791, ""), W(CR2, 0x700, ""), WS(DR, 1, 0x12, "b72"), RS(DR, 1, 0xb7, "")
};
static const PartStep f06[] = {
	UP, W(CR2, 0x300, ""), WS(DR, 1, 0xfa, "b10"), RS(DR, 1, 0x0f, ""), W(CR2, 0xb00, ""), WS(DR, 2, 0xf234, "b2 b52"), RS(DR, 2, 0x791, ""),
	W(CR1, ON | LSBFIRST, ""), WS(DR, 2, 0x001, "b8 b0"), RS(DR, 2, 0xa5b, "")
};
static const PartStep f07[] = {W(CR2, 0x100, ""), R(CR2, 0x700), W(CR2, 0x1200, ""), R(CR2, 0x1700), W(CR2, 0x300, ""), R(CR2, 0x300)};
static const PartStep f08[] = {
	UP, WS(DR, 1, 0x12, "b18"), W(CR1, MSTR, ""), W(CR1, MSTR, ""), R(SR, 0x202), W(CR1, ON, ""), RS(DR, 1, 0xb7, "")
};
static const PartStep f09[] = {
	SELECT, SET_DMA(MOVE, 1, 5), W(CR2, 0x702, "t1 t0"), R(SR, 0x1800), W(CR1, ON, "b52 b51 b50 t1 b49 b48"), R(SR, 0x643),
	RS(DR, 4, 0x9691, ""), RS(DR, 4, 0x9497, "")
};
static const PartStep f10[] = {
	SELECT, W(CR2, 0xf00, ""), WS(DR, 2, 0x1234, ""), R(SR, 0x1002), WS(DR, 1, 0x56, ""), R(SR, 0x1800), WS(DR, 1, 0x99, ""),
	W(CR1, ON, "b18 b52 b0 b86"), R(SR, 0x603), RS(DR, 2, 0xb791, ""), RS(DR, 2, 0xa5f3, "")
};
static const PartStep f11[] = {
	UP, W(CR2, 0x17e0, "i1"), WS(DR, 2, 0x201, "b1 b2"), WS(DR, 2, 0x403, "b3 b4"), WS(DR, 1, 5, "b5"), R(SR, 0x643), R(SR, 0x643),
	RS(DR, 1, 0xa4, ""), WS(DR, 1, 6, "b6"), R(SR, 0x643), R(SR, 0x603), WS(DR, 1, 7, "b7"), RS(DR, 2, 0xa6a7, ""), RS(DR, 2, 0xa2a1, "")
};
static const PartStep f12[] = {
	UP, W(CR2, 0xf00, ""), WS(DR, 2, 1, "b0 b1"), W(CR2, 0x700, ""), WS(DR, 1, 2, "b2"), W(CR2, 0xf00, ""), WS(DR, 2, 3, "b0 b3"),
	R(SR, 0x643), RS(DR, 2, 0xa5a4, ""), RS(DR, 2, 0xa7, "")
};
static const PartStep f13[] = {
	UP, W(CR2, 0x720, ""), WS(DR, 4, 0x201, "b1 b2"), WS(DR, 4, 0x403, "b3 b4"), WS(DR, 1, 5, "b5 i1"), RS(DR, 2, 0xa7a4, ""),
	RS(SR, 4, 0x443, " i0"), W(CR2, 0x740, "i1"), RS(DR, 1, 0xa6, " i0"), W(CR2, 0x780, "i1"), W(CR2, 0x700, "i0"), W(CR2, 0x780, "i1"),
	DO_RESET("d0 i0")
};
static const PartStep f14[] = {
	UP, SET_DMA(SWITCH_OFF, 1, 0), WS(DR, 1, 0x12, "b18"), W(CR2, 0x1703, "r1 e0 r0 t1 v183 t0"), R(CR2, 0x1700), R(SR, 2)
};
static const PartStep f15[] = {
	UP, SET_DMA(MOVE, 1, 3), W(CR2, 0x1703, "t1 b50 r1 e0 r0 v151 b49 r1 e0 r0 v148 b48 r1 e0 r0 v149"), R(SR, 2), W(CR2, 0x1700, "t0"),
	SET_DMA(MOVE, 2, 1), W(CR2, 0x702, "t1 b48 b48"), W(CR2, 0x701, "r1 e0 r0 t0 v38293")
};
static const PartStep f16[] = {
	W(RXCRCR, 1, ""), W(TXCRCR, 1, ""), W(I2SCFGR, 1, ""), W(I2SPR, 1, ""), R(RXCRCR, 0), R(TXCRCR, 0), R(I2SCFGR, 1), R(I2SPR, 1)
};
static const PartStep f17[] = {
	UP, W(CR2, 0xf00, ""), WS(DR + 1, 1, 0x12, "b0 b18"), RS(DR + 1, 1, 0xa5b7, ""), W(CR2, 0x700, ""), WS(DR + 3, 1, 0x12, "b18"),
	RS(DR + 2, 1, 0xb7, "")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08),
	PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10), PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", 0, f12),
	PART_SCRIPT("F13", 0, f13), PART_SCRIPT("F14", 0, f14), PART_SCRIPT("F15", 0, f15), PART_SCRIPT("F16", 0, f16),
	PART_SCRIPT("F17", 0, f17)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->length == ROOM)
AT(s02, f->length % 2U == 1U && bytes_of(f) == 2U)
AT(s03, f->length != 0U && !f->bus.chip[0].selected && !f->bus.chip[1].selected)
AT(s04, f->sent_t && f->sent_r)
AT(s05, f->sent_t != wants(f, TRUE))
AT(s06, f->bus.chip[0].selected && f->bus.chip[0].items != 0U && f->length == 0U)
AT(s07, !(f->word[CR1 / 4] & SPE) && f->sent_t)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}};

static const PartKnown known[] = {
	{"N2", "#316"}, {"N3", "#316"}, {"N4", "#283"}, {"N5", "#316"}, {"N6", "#316"}, {"N7", "#283"}, {"N8", "#283"}, {"N17", "#316"},
	{"N18", "#316"}
};
static const PartNeedless needless[] = {SPI_BUS_NEEDLESS};

static void *open_world(unsigned config, std_bool restoring)
{
	(void)config;
	(void)restoring;
	return spi_open(&athrill_device_stm32_spi_model, "st,stm32-spi-fifo", BASE, (SpiDma){ .out = DR, .in = DR, .enables = CR2 });
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100};
	static const char *const each[] = {"regs", NULL};
	/* What only the bus's own test reads */
	static const char *const checks[] = {"chip_count", SPI_BUS_AT_REST, "frame_items", "completed", "completion_time", NULL};
	const PartCheck check = {
		.name = "stm32-spi", .state = athrill_device_stm32_spi_model.state, .configs = 1, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .needless = needless, .needless_count = PART_COUNT(needless),
		.checks = checks, .each = each
	};
	return part_check_main(&check, argc, argv);
}
