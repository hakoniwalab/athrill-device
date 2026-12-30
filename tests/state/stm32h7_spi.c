/* docs/design/state/stm32h7-spi.md
 * SPDX-License-Identifier: MIT
 */
#include "stm32_spi_world.h"

enum {
	N1 = 1, N5 = 2, N6 = 4, N7 = 8, N8 = 16, N9 = 32, N10 = 64, N11 = 128, N12 = 256, N13 = 512, N14 = 1024, N15 = 2048, N17 = 4096,
	N18 = 8192
};
enum { SPI1, SPI4, CONFIG_COUNT };
static const struct { uint32 base; unsigned room; std_bool long_frames; } parameters[CONFIG_COUNT] = {
	{0x40013000, 16, TRUE}, {0x40013400, 8, FALSE}
};
enum {
	CR1 = 0, CR2 = 4, CFG1 = 8, CFG2 = 0x0c, IER = 0x10, SR = 0x14, IFCR = 0x18, TXDR = 0x20, RXDR = 0x30, CRCPOLY = 0x40, TXCRC = 0x44,
	RXCRC = 0x48, UDRDR = 0x4c, I2SCFGR = 0x50, WORDS = 21, ROOM = 16
};
enum { SPE = 1, CSTART = 0x200, CSUSP = 0x400, IOLOCK = 0x10000 };
enum { RXDMAEN = 0x4000, TXDMAEN = 0x8000, MASTER = 0x400000, LSBFRST = 0x800000 };
enum { RXP = 1, TXP = 2, DXP = 4, EOT = 8, TXTF = 0x10, OVR = 0x40, SUSP = 0x800, TXC = 0x1000, RXWNE = 0x8000 };

/* F */

#define LINES(X) X(Z01) X(Z02) X(M01) X(M02) X(M03) X(M04) X(M05) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) \
	X(R01) X(R02) X(R03) X(W01) X(W02) X(W03) X(W04) X(W05) X(E01) X(E02) X(I01) X(I02) X(I03)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	uint32 word[WORDS];	/* those of SR, IFCR and the ports stay 0 */
	uint8 q[ROOM];
	unsigned length;
	uint32 left;
	uint32 flags;		/* EOT, TXTF, SUSP. Not in the code: OVR (N7) */
	std_bool sent_t, sent_r, high;
	BusF bus;
	unsigned known;
	/* P */
	SpiDma dma;
	uint64 clock;
	std_bool handler;
} F;

static unsigned room_of(const F *f) { return parameters[f->config].room; }
static unsigned bits_of(const F *f) { return (f->word[CFG1 / 4] & 31U) + 1U; }
static unsigned bytes_of(const F *f) { return (bits_of(f) + 7U) / 8U; }

static uint32 status(const F *f)
{
	unsigned w = bytes_of(f), packet = (f->word[CFG1 / 4] >> 5 & 15U) + 1U;
	std_bool receive = f->known & N10 ? f->length != 0U : f->length / w >= packet;
	std_bool transmit = f->known & N10 ? TRUE : room_of(f) / w >= packet;
	std_bool finished = (f->word[CR2 / 4] & 0xffffU) == 0U || (f->flags & EOT);
	uint32 value = f->flags | f->left << 16 | (receive ? RXP : 0U) | (transmit ? TXP : 0U) | (finished ? TXC : 0U);
	if (!(f->known & N11)) {
		value |= (receive && transmit ? DXP : 0U) | (f->length >= 4U ? RXWNE : w <= 2U ? f->length / w << 13 : 0U);
	}
	return value;
}

static std_bool level(const F *f)
{
	uint32 enables = f->word[IER / 4], now = status(f);
	return ((enables & EOT) && (now & (EOT | SUSP | TXC))) || (!(f->known & N8) && (enables & now & 0x7ffU));
}

static std_bool wants(const F *f, std_bool transmit)
{
	uint32 format = f->word[CFG1 / 4], now = status(f);
	return transmit ? (format & TXDMAEN) && (f->word[CR1 / 4] & CSTART) && (now & TXP) : (format & RXDMAEN) && (now & RXP);
}

static uint64 access(void *context, const PartEvent *e);

/* After each access, and after a reset only the interrupt */
static void tell(F *f, std_bool write, std_bool dma)
{
	std_bool now = level(f), before = f->high;
	if (f->known & N9) {
		f->high = write ? now : before;
		if (write && now) {
			std_bool rose = !before;
			if (!rose) {
				part_output('a', f->handler);
			}
			if (rose || !f->handler) {
				part_output('i', 1);
			}
		}
	} else if (now != before) {
		L(I01);
		f->high = now;
		part_output('i', now);
	}
	if (!dma) {
		return;
	}
	std_bool early = (f->word[CFG1 / 4] & TXDMAEN) != 0U, receive = wants(f, FALSE);
	uint32 format = f->word[CFG1 / 4];
	if (receive != f->sent_r) {
		L(I02);
		f->sent_r = receive;
		spi_dma_told(&f->dma, FALSE, receive, access, f);
	}
	std_bool transmit = wants(f, TRUE);
	if (f->known & N17) {
		uint32 later = f->word[CFG1 / 4];
		f->word[CFG1 / 4] = format;
		transmit = early && wants(f, TRUE);
		f->word[CFG1 / 4] = later;
	}
	if (transmit != f->sent_t) {
		L(I03);
		f->sent_t = transmit;
		spi_dma_told(&f->dma, TRUE, transmit, access, f);
	}
}

static void put(F *f, uint32 y, unsigned g)
{
	if (!(f->known & N7) && ((f->flags & OVR) || f->length + g > room_of(f))) {
		L(W04);
		f->flags |= OVR;
		return;
	}
	L(W05);
	for (unsigned i = 0; i < g && f->length < room_of(f); i++) {
		f->q[f->length++] = (uint8)(y >> (8U * i));
	}
}

static void write_data(F *f, uint32 size, uint32 x)
{
	unsigned w = bytes_of(f), g = size % w == 0U ? w : 1U, k = size;
	L(W01);
	if (!(f->word[CR1 / 4] & SPE) && !(f->known & N1)) {
		return;
	}
	if (w == 3U && size == 4U && !(f->known & N5)) {
		g = k = 3;
	}
	L(W02);
	for (unsigned i = 0; i < k; i += g) {
		unsigned n = g == w && !(f->known & N5) ? bits_of(f) : 8U * g;
		L(W03);
		put(f, spi_frame(&f->bus, x >> (8U * i), g, n, (f->word[CFG2 / 4] & LSBFRST) != 0U, f->clock), g);
	}
	if (!(f->word[CR1 / 4] & CSTART) || f->left == 0U) {
		return;
	}
	L(E01);
	unsigned frames = size > w ? size / w : 1U;
	f->left = f->left > frames ? f->left - frames : 0U;
	if (f->left == 0U) {
		L(E02);
		f->flags |= EOT | TXTF;
		f->word[CR1 / 4] &= ~(uint32)CSTART;
		if (!(f->known & N14)) {
			f->word[IER / 4] &= ~(uint32)(TXP | DXP);
		}
	}
}

static uint32 read_data(F *f, uint32 size)
{
	uint32 value = 0, k = bytes_of(f) == 3U && size == 4U && !(f->known & N5) ? 3U : size;
	L(R02);
	for (unsigned i = 0; i < k; i++) {
		if (f->length == 0U) {
			value |= f->known & N12 ? 0xffU << (8U * i) : 0U;
			continue;
		}
		value |= (uint32)f->q[0] << (8U * i);
		f->length--;
		memmove(f->q, f->q + 1, f->length);
	}
	return value;
}

static void write_control(F *f, uint32 old)
{
	uint32 *c1 = &f->word[CR1 / 4];
	if (!(f->known & N13)) {
		L(V06);
		*c1 = old & SPE ? (*c1 & ~(uint32)IOLOCK) | (old & IOLOCK) : *c1;
		*c1 &= (old & SPE) && !(*c1 & SPE) ? ~(uint32)IOLOCK : UINT32_MAX;
	}
	if (!(*c1 & SPE)) {
		L(V07);
		f->length = 0;
		f->left = 0;
		f->flags &= ~(uint32)OVR;
		*c1 &= ~(uint32)(CSTART | CSUSP);
		return;
	}
	if (!(f->known & N14)) {
		L(V08);
		*c1 |= old & CSTART;
	}
	if ((*c1 & CSTART) && !(old & CSTART)) {
		L(V09);
		f->left = f->word[CR2 / 4] & 0xffffU;
		f->flags &= f->known & N15 ? ~(uint32)(EOT | TXTF) : UINT32_MAX;
	}
	if (*c1 & CSUSP) {
		L(V10);
		f->flags |= SUSP;
		f->left = 0;
		*c1 &= ~(uint32)(CSTART | CSUSP);
	}
}

/* What a write leaves of a word */
static uint32 allowed(const F *f, uint32 o, uint32 old, uint32 v)
{
	std_bool on = (f->word[CR1 / 4] & SPE) != 0U;
	if (o == CFG1) {
		if (on && !(f->known & N13)) {
			L(V03);
			v = (old & ~(uint32)(RXDMAEN | TXDMAEN)) | (v & (RXDMAEN | TXDMAEN));
		}
		if (!(f->known & N6)) {
			L(V04);
			v &= parameters[f->config].long_frames ? UINT32_MAX : ~16U;
			v = (v & 31U) < 3U ? v | 3U : v;
		}
	} else if (o == CFG2 || o == CRCPOLY || o == UDRDR) {
		if (!(f->known & N13) && (on || (o == CFG2 && (f->word[CR1 / 4] & IOLOCK)))) {
			L(V03);
			v = old;
		}
	} else if (o == IER && !(f->known & N14)) {
		L(V05);
		v |= old & (TXP | DXP);
	}
	return v;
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
		} else if (o == RXDR) {
			value = read_data(f, size);
		} else {
			L(R03);
			value = o < 4U * WORDS ? f->word[o / 4U] >> s : 0U;
		}
	} else if (o == TXDR) {
		L(M04);
		write_data(f, size, (uint32)e->b);
	} else if (o == IFCR) {
		L(V01);
		f->flags &= ~((uint32)e->b & (EOT | TXTF | OVR | SUSP));
	} else if (o != SR && o != RXDR && o < 4U * WORDS && ((f->known & N18) || (o != TXCRC && o != RXCRC))) {
		uint32 mask = low_bits(8U * size) << s, old = f->word[o / 4U];
		L(V02);
		f->word[o / 4U] = allowed(f, o, old, (old & ~mask) | ((uint32)e->b << s & mask));
		if (o == CR1) {
			write_control(f, old);
		}
	}
	L(M05);
	tell(f, e->op == WRITE, TRUE);
	return value;
}

static void reset_part(F *f)
{
	L(Z01);
	memset(f->word, 0, sizeof(f->word));
	f->word[CFG1 / 4] = 0x70007;
	f->word[CRCPOLY / 4] = 0x107;
	f->length = 0;
	f->left = f->flags = 0;
	f->sent_t = f->sent_r = FALSE;
	L(Z02);
	spi_bus_want(&f->bus, 0, FALSE);
	spi_bus_want(&f->bus, 1, FALSE);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset_part(f);
	spi_bus_start(&f->bus);
	f->dma = (SpiDma){ .out = TXDR, .in = RXDR, .enables = CFG1 + 1 };
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->known = known;
	f->clock = clock;
	switch (e->op) {
	case TICK:
		return 0;
	case HANDLER:
		f->handler = e->a != 0U;
		return 0;
	case RESET:
		reset_part(f);
		if (known & N9) {
			f->high = FALSE;
		} else {
			tell(f, FALSE, FALSE);
		}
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
		if (4U * i != SR && 4U * i != IFCR && 4U * i != TXDR && 4U * i != RXDR) {
			part_x(to, "regs", f->word[i]);
		}
	}
	part_x(to, "count", f->length);
	for (unsigned i = 0; i < f->length; i++) {
		part_x(to, "rx", f->q[i]);
	}
	part_x(to, "remaining", f->left);
	part_x(to, "eot", (f->flags & EOT) != 0U);
	part_x(to, "txtf", (f->flags & TXTF) != 0U);
	part_x(to, "susp", (f->flags & SUSP) != 0U);
	part_x(to, "tx_request", f->sent_t);
	spi_bus_f_x(&f->bus, to);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint32 c1 = (uint32)part_value(saved, "regs[0]"), left = (uint32)part_value(saved, "remaining");
	(void)clock;
	PART_CHECK(!(c1 & CSUSP) && ((c1 & SPE) || (!(c1 & CSTART) && left == 0U)), "C01");
	PART_CHECK(left <= 0xffffU && (left == 0U || (!part_value(saved, "eot") && !part_value(saved, "txtf"))), "C02");
	PART_CHECK(f->sent_r == wants(f, FALSE), "C03");
	PART_CHECK(f->high == level(f), "C04");
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 sizes[] = {1, 1, 1, 2, 2, 4}, odd_sizes[] = {0, 3, 8, 1, 2}, odd[] = {0x3ff, 0x400, (uint32)-1};
	static const uint32 formats[] = {7, 7, 7, 0x27, 0x67, 15, 0x2f, 3, 11, 23, 31, 1};
	static const uint32 plain[] = {0x1c, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x3c, CRCPOLY, TXCRC, RXCRC, UDRDR, I2SCFGR};
	const F *f = context;
	uint32 kind = part_random(r, 100);
	if (kind < 2U) {
		return (PartEvent){part_random(r, 3) == 0U ? RESET : TICK, 0, 0};
	}
	if (kind < 6U) {
		uint32 pin = part_random(r, 2);
		return (PartEvent){PIN, pin, part_random(r, 2)};
	}
	if (kind < 9U) {
		return (PartEvent){HANDLER, part_random(r, 2), 0};
	}
	if (kind < 13U) {
		uint32 mode = part_random(r, 3);
		uint32 size = 1U << part_random(r, 3);
		return (PartEvent){DMA, DMA_MODE(mode, size), part_random(r, 10)};
	}
	if (kind < 18U) {
		uint32 offset = part_random(r, 4) ? part_random(r, 0x58) : PART_PICK(r, odd);
		unsigned op = part_random(r, 5);
		uint32 size = PART_PICK(r, odd_sizes);
		return (PartEvent){op == 0U ? READ_NULL : op < 3U ? READ : WRITE, AT_SIZE(offset, size), part_random(r, UINT32_MAX)};
	}
	if (kind < 24U) {
		unsigned op = part_random(r, 2) ? READ : WRITE;
		uint32 offset = PART_PICK(r, plain);
		return (PartEvent){op, AT_SIZE(offset, 4), part_random(r, UINT32_MAX)};
	}
	if (kind < 29U) {
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), part_random(r, 7)};
	}
	if (kind < 36U) {
		uint32 format = PART_PICK(r, formats);
		return (PartEvent){WRITE, AT_SIZE(CFG1, 4), 0x70000U | format | part_random(r, 4) << 14};
	}
	if (kind < 39U) {
		return (PartEvent){WRITE, AT_SIZE(CFG2, 4), MASTER | (part_random(r, 3) ? 0U : LSBFRST)};
	}
	if (kind < 45U) {
		return (PartEvent){WRITE, AT_SIZE(IER, 4), part_random(r, 2) ? EOT : part_random(r, 0x800)};
	}
	if (kind < 50U) {
		return (PartEvent){WRITE, AT_SIZE(IFCR, 4), part_random(r, 2) ? part_random(r, 0x1000) : EOT | TXTF};
	}
	if (kind < 62U || !(f->word[CR1 / 4] & CSTART)) {
		static const uint32 controls[] = {SPE | CSTART, SPE | CSTART, SPE | CSTART, SPE, SPE, 0, SPE | CSUSP, SPE | CSTART | CSUSP,
			SPE | CSTART | IOLOCK, IOLOCK, CSTART};
		if (kind < 70U) {
			return (PartEvent){WRITE, AT_SIZE(CR1, 4), PART_PICK(r, controls)};
		}
	}
	if (kind < 74U) {
		return (PartEvent){READ, AT_SIZE(SR, 4), 0};
	}
	uint32 size = PART_PICK(r, sizes);
	return (PartEvent){kind < 88U ? WRITE : READ, AT_SIZE(kind < 88U ? TXDR : RXDR, size), part_random(r, UINT32_MAX)};
}

/* The table of the specification */

#define W(offset, value, told) {1, {WRITE, AT_SIZE(offset, 4), (uint32)(value)}, 0, told}
#define WS(offset, size, value, told) {1, {WRITE, AT_SIZE(offset, size), value}, 0, told}
#define R(offset, value) {1, {READ, AT_SIZE(offset, 4), 0}, (uint32)(value), "e0"}
#define RS(offset, size, value, told) {1, {READ, AT_SIZE(offset, size), 0}, value, "e0" told}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define PIN_TO(chip, level, told) {1, {PIN, chip, level}, 0, told}
#define SET_DMA(mode, size, words) {0, {DMA, DMA_MODE(mode, size), words}, 0, ""}
#define SET_HANDLER(on) {0, {HANDLER, on, 0}, 0, ""}
#define DO_RESET(told) {1, {RESET, 0, 0}, 0, told}
#define SELECT PIN_TO(0, 0, "s0"), W(CFG2, MASTER, "")
#define SEND(size, value, told) WS(TXDR, size, value, told)
#define GO W(CR1, SPE | CSTART, "")
#define UP SELECT, GO
#define FORMAT(bits, packet) W(CFG1, 0x70000 | ((packet) - 1) << 5 | ((bits) - 1), "")
#define LEFT(n) ((uint32)(n) << 16)
#define HAS(n) ((n) << 13)

static const PartStep f01[] = {
	UP, SEND(1, 0x12, "b18"), W(I2SCFGR, 5, ""), DO_RESET("d0"), R(CR1, 0), R(CR2, 0), R(CFG1, 0x70007), R(CFG2, 0), R(IER, 0),
	R(SR, TXC | TXP), R(IFCR, 0), R(0x1c, 0), R(TXDR, 0), R(RXDR, 0), R(CRCPOLY, 0x107), R(I2SCFGR, 0), R(0x54, 0),
	{5, {TICK, 0, 0}, 0, ""}
};
static const PartStep f02[] = {
	W(CR2, 0x12345678, ""), WS(CR2 + 1, 1, 0xab, ""), R(CR2, 0x1234ab78), RS(CR2 + 2, 2, 0x1234, ""), WS(CR2 + 3, 4, 0x44332211, ""),
	R(CR2, 0x1134ab78), BAD(WRITE, CR2, 3), BAD(READ, CR2, 0), BAD(READ, 0x400, 4), BAD(WRITE, -4, 4), BAD(READ_NULL, SR, 4),
	RS(0x3ff, 4, 0, ""), W(SR, 0, ""), W(RXDR, 9, ""), W(0x54, 9, ""), R(SR, TXP), R(RXDR, 0)
};
static const PartStep f03[] = {
	W(CR1, SPE, ""), SEND(1, 0x12, ""), PIN_TO(0, 0, "s0"), SEND(2, 0x3412, "b18 b52"), PIN_TO(0, 1, "d0"),
	R(SR, TXC | RXP | TXP | DXP | HAS(3)), RS(RXDR, 1, 0xff, ""), RS(RXDR, 2, 0x91b7, ""), RS(RXDR, 1, 0, "")
};
static const PartStep f04[] = {
	SELECT, FORMAT(16, 1), W(CR2, 2, ""), GO, R(SR, LEFT(2) | TXP), SEND(4, 0x1234abcd, "b171 b205 b18 b52"),
	R(SR, EOT | TXTF | TXC | RXP | TXP | DXP | RXWNE), R(CR1, SPE), R(RXDR, 0xb7910e68), R(SR, EOT | TXTF | TXC | TXP)
};
static const PartStep f05[] = {
	SELECT, FORMAT(32, 1), GO, SEND(4, 0x12345678, "b18 b52 b86 b120"), R(RXDR, 0xb791f3dd), W(CR1, 0, ""), W(CFG2, MASTER | LSBFRST, ""), GO,
	SEND(4, 0x12345678, "b30 b106 b44 b72"), R(RXDR, 0xb791f3dd), W(CR1, 0, ""), FORMAT(16, 1), GO, SEND(2, 0x1234, "b44 b72"),
	RS(RXDR, 2, 0xb791, "")
};
static const PartStep f06[] = {
	SELECT, FORMAT(4, 1), GO, SEND(1, 0xfa, "b10"), RS(RXDR, 1, 0x0f, ""), W(CR1, 0, ""), FORMAT(12, 1), GO, SEND(2, 0xf234, "b2 b52"),
	RS(RXDR, 2, 0x791, ""), W(CR1, 0, ""), FORMAT(24, 1), W(CR2, 2, ""), GO, SEND(4, 0x44332211, "b51 b34 b17"), R(SR, LEFT(1) | TXP | RXP | DXP),
	R(RXDR, 0x9687b4)
};
static const PartStep f07[] = {FORMAT(1, 1), R(CFG1, 0x70003), FORMAT(32, 1), R(CFG1, 0x7000f), FORMAT(18, 1), R(CFG1, 0x70003)};
static const PartStep f07_long[] = {FORMAT(2, 1), R(CFG1, 0x70003), FORMAT(32, 1), R(CFG1, 0x7001f)};
static const PartStep f08[] = {
	SELECT, W(CR2, 3, ""), GO, SEND(1, 0x11, "b17"), W(CR1, SPE, ""), R(CR1, SPE | CSTART), SEND(1, 0x22, "b34"),
	R(SR, LEFT(1) | TXP | RXP | DXP | HAS(2)), SEND(1, 0x33, "b51"), R(SR, EOT | TXTF | TXC | TXP | RXP | DXP | HAS(3)), W(CR1, SPE | CSTART, ""),
	R(SR, LEFT(3) | EOT | TXTF | TXC | TXP | RXP | DXP | HAS(3)), W(IFCR, EOT, ""), R(SR, LEFT(3) | TXTF | TXP | RXP | DXP | HAS(3)),
	W(IFCR, TXTF, ""), SEND(4, 0, "b0 b0 b0 b0"), R(SR, EOT | TXTF | TXC | TXP | RXP | DXP | RXWNE)
};
static const PartStep f09[] = {
	SELECT, W(CR2, 5, ""), GO, SEND(1, 0x12, "b18"), W(CR1, SPE | CSUSP, ""), R(CR1, SPE), R(SR, SUSP | RXP | TXP | DXP | HAS(1)), W(IFCR, SUSP, ""),
	R(SR, RXP | TXP | DXP | HAS(1)), W(CR1, SPE | CSTART | CSUSP, ""), R(SR, SUSP | RXP | TXP | DXP | HAS(1)), W(CR1, 0, ""), R(SR, SUSP | TXP),
	R(RXDR, 0), W(CR1, CSTART, ""), R(CR1, 0)
};
static const PartStep f10[] = {
	SELECT, W(CR2, 2, ""), W(CR1, SPE, ""), SEND(2, 0x2211, "b17 b34"), W(CR1, SPE | CSTART, ""), R(SR, LEFT(2) | TXP | RXP | DXP | HAS(2)),
	SEND(1, 0x33, "b51"), SEND(2, 0x5544, "b68 b85"), SEND(1, 0x66, "b102"), R(SR, EOT | TXTF | TXC | TXP | RXP | DXP | RXWNE)
};
static const PartStep f11[] = {
	SELECT, W(IER, OVR, ""), GO, SEND(4, 0x04030201, "b1 b2 b3 b4"), SEND(4, 0x08070605, "b5 b6 b7 b8"), SEND(1, 9, "b9 i1"), R(RXDR, 0xa1a6a7a4),
	SEND(1, 0x0a, "b10"), R(RXDR, 0xada2a3a0), W(IFCR, OVR, "i0"), SEND(1, 0x0b, "b11"), RS(RXDR, 1, 0xae, ""), SEND(4, 0, "b0 b0 b0 b0"),
	SEND(4, 0, "b0 b0 b0 b0"), SEND(1, 0, "b0 i1"), W(CR1, 0, "i0"), R(SR, TXC | TXP)
};
static const PartStep f12[] = {
	SELECT, W(IER, DXP, ""), W(CFG1, 0x74027, ""), GO, SEND(1, 0x11, "b17"), R(SR, TXC | TXP | HAS(1)), SEND(1, 0x22, "b34 i1 r1"),
	R(SR, TXC | TXP | RXP | DXP | HAS(2)), RS(RXDR, 1, 0xb4, " i0 r0"), RS(RXDR, 4, 0x87, "")
};
static const PartStep f13[] = {
	FORMAT(16, 5), R(SR, TXC), W(IER, TXP, ""), W(CFG1, 0x7006f, "i1"), R(SR, TXC | TXP), W(IER, 0, ""), R(IER, TXP)
};
static const PartStep f14[] = {
	SELECT, W(CR2, 3, ""), GO, W(IER, TXTF | TXP | DXP, "i1"), W(IER, 0, ""), R(IER, TXP | DXP), SEND(2, 0x2211, "b17 b34"), SEND(1, 0x33, "b51 i0"),
	R(IER, 0), W(IER, TXTF, "i1"), W(IFCR, TXTF, "i0")
};
static const PartStep f15[] = {
	SELECT, SET_HANDLER(1), W(IER, EOT, "i1"), W(IER, EOT, ""), SET_HANDLER(0), W(IER, EOT, ""), W(CR2, 2, "i0"), GO, SEND(1, 0x11, "b17"),
	SEND(1, 0x22, "b34 i1"), W(IFCR, EOT, "i0"), W(CR1, SPE | CSUSP, "i1"), W(IFCR, SUSP, "i0"), W(CR2, 0, "i1"), DO_RESET("d0 i0")
};
static const PartStep f16[] = {
	SELECT, SET_DMA(MOVE, 1, 5), W(CR2, 3, ""), W(CFG1, 0x7c007, ""), W(CR1, SPE, ""), W(CR1, SPE | CSTART,
	"t1 b52 r1 e0 r0 v145 b51 r1 e0 r0 v150 b50 r1 e0 r0 t0 v151"), R(SR, EOT | TXTF | TXC | TXP), W(CR1, SPE | CSTART, "t1 b49 r1 e0 r0 v148 b48 r1 e0 r0 v149"),
	W(CR1, SPE | CSUSP, "t0"), W(CR1, SPE | CSTART, "t1"), W(CR1, 0, "t0")
};
static const PartStep f17[] = {
	UP, SET_DMA(SWITCH_OFF, 1, 0), SEND(1, 0x12, "b18"), W(CFG1, 0x7c007, "r1 e0 r0 t1 v183 t0"), R(CFG1, 0x70007), SET_DMA(PASSIVE, 1, 0)
};
static const PartStep f18[] = {
	W(CR1, IOLOCK, ""), W(CFG2, MASTER, ""), R(CFG2, 0), W(CR1, 0, ""), W(CFG2, MASTER, ""), W(CR1, SPE, ""), W(CFG2, 0, ""), R(CFG2, MASTER),
	W(CFG1, 0xffffffff, ""), R(CFG1, 0x7c007), W(CRCPOLY, 1, ""), R(CRCPOLY, 0x107), W(UDRDR, 1, ""), R(UDRDR, 0), W(CR1, SPE | IOLOCK, ""),
	R(CR1, SPE), W(CR1, 0, ""), W(CR1, IOLOCK, ""), W(CR1, SPE | IOLOCK, ""), W(CR1, IOLOCK, ""), R(CR1, 0)
};
static const PartStep f19[] = {
	W(TXCRC, 1, ""), W(RXCRC, 1, ""), W(UDRDR, 1, ""), W(I2SCFGR, 1, ""), W(0x1c, 1, ""), W(0x3c, 1, ""), R(TXCRC, 0), R(RXCRC, 0), R(UDRDR, 1),
	R(I2SCFGR, 1), R(0x1c, 1), R(0x3c, 1)
};
static const PartStep f20[] = {
	SELECT, W(CR2, 1, ""), GO, SEND(1, 0x12, "b18"), WS(IFCR + 1, 1, 8, ""), R(SR, TXTF | RXP | TXP | DXP | HAS(1)), RS(SR + 1, 1, TXTF | RXP | TXP | DXP | HAS(1), ""),
	RS(RXDR + 1, 1, 0xb7, ""), W(CR1, 0, ""), FORMAT(16, 1), W(CR1, SPE, ""), WS(TXDR + 1, 1, 0x12, "b18"), RS(RXDR, 1, 0xb7, "")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", SPI1, f01), PART_SCRIPT("F02", SPI1, f02), PART_SCRIPT("F03", SPI1, f03), PART_SCRIPT("F04", SPI1, f04),
	PART_SCRIPT("F05", SPI1, f05), PART_SCRIPT("F06", SPI1, f06), PART_SCRIPT("F07 SPI4", SPI4, f07), PART_SCRIPT("F07 SPI1", SPI1, f07_long),
	PART_SCRIPT("F08", SPI1, f08), PART_SCRIPT("F09", SPI1, f09), PART_SCRIPT("F10", SPI1, f10), PART_SCRIPT("F11", SPI4, f11),
	PART_SCRIPT("F12", SPI1, f12), PART_SCRIPT("F13", SPI4, f13), PART_SCRIPT("F14", SPI1, f14), PART_SCRIPT("F15", SPI1, f15),
	PART_SCRIPT("F16", SPI1, f16), PART_SCRIPT("F17", SPI1, f17), PART_SCRIPT("F18", SPI1, f18), PART_SCRIPT("F19", SPI1, f19),
	PART_SCRIPT("F20", SPI1, f20)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->length == room_of(f))
AT(s02, f->left != 0U && f->left != (f->word[CR2 / 4] & 0xffffU))
AT(s03, (f->flags & (EOT | TXTF)) == TXTF)
AT(s04, (f->flags & (EOT | TXTF)) == EOT)
AT(s05, (f->flags & SUSP) && f->length != 0U)
AT(s06, f->sent_t != wants(f, TRUE))
AT(s07, f->high && f->handler)
AT(s08, f->sent_t && f->sent_r)
AT(s09, (f->flags & EOT) && !(f->word[CR1 / 4] & SPE))
AT(s10, (f->word[CR1 / 4] & CSTART) && f->left == 0U)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10}
};

static const PartKnown known[] = {
	{"N1", "#316"}, {"N5", "#316"}, {"N6", "#316"}, {"N7", "#283"}, {"N8", "#283"}, {"N9", "#316"}, {"N10", "#283"}, {"N11", "#316"},
	{"N12", "#316"}, {"N13", "#316"}, {"N14", "#316"}, {"N15", "#316"}, {"N17", "#316"}, {"N18", "#316"}
};
static const PartNeedless needless[] = {SPI_BUS_NEEDLESS};

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	return spi_open(&athrill_device_stm32h7_spi_model, "st,stm32h7-spi", parameters[config].base,
		(SpiDma){ .out = TXDR, .in = RXDR, .enables = CFG1 + 1 });
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100};
	static const char *const each[] = {"regs", NULL};
	/* What only the bus's own test reads */
	static const char *const checks[] = {"chip_count", SPI_BUS_AT_REST, "frame_items", "completed", "completion_time", NULL};
	const PartCheck check = {
		.name = "stm32h7-spi", .state = athrill_device_stm32h7_spi_model.state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .needless = needless, .needless_count = PART_COUNT(needless),
		.checks = checks, .each = each
	};
	return part_check_main(&check, argc, argv);
}
