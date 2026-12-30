/* docs/design/state/stm32-tim.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, RESET, READ, READ_NULL, WRITE, HANDLER, DMA, SAMPLE, SAMPLE_NULL, WATCH };
enum {
	N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 0x10, N6 = 0x20, N7 = 0x40, N8 = 0x80, N11 = 0x100, N12 = 0x200, N13 = 0x400, N14 = 0x800,
	N15 = 0x1000, N16 = 0x2000, N17 = 0x4000, N18 = 0x8000
};
enum {
	CR1 = 0, CR2 = 4, SMCR = 8, DIER = 0x0c, SR = 0x10, EGR = 0x14, CCMR1 = 0x18, CCMR2 = 0x1c, CCER = 0x20, CNT = 0x24, PSC = 0x28,
	ARR = 0x2c, RCR = 0x30, CCR1 = 0x34, CCR2 = 0x38, CCR3 = 0x3c, CCR4 = 0x40, BDTR = 0x44, DCR = 0x48, DMAR = 0x4c, OR = 0x50,
	CCMR3 = 0x54, CCR5 = 0x58, CCR6 = 0x5c, AF1 = 0x60, AF2 = 0x64, TISEL = 0x68, WORDS = 27, CODE_WORDS = 24
};
enum { CEN = 1, UDIS = 2, URS = 4, OPM = 8, DIR = 0x10, CENTRE = 0x20, ARPE = 0x80, REMAP = 0x800 };
enum { UIF = 1, CCIF = 2, COMIF = 0x20, TIF = 0x40, BIF = 0x80, B2IF = 0x100, CCOF = 0x200, UDE = 0x100, MOE = 0x8000 };
enum { UG = 1, CCG = 2, COMG = 0x20, TG = 0x40, BG = 0x80, B2G = 0x100 };

/* The kinds: advanced, general, basic, the smaller ones with two pins and with one, and those of the H7 with BDTR */
enum { A, G, B, J, K, H2, H1 };
typedef struct {
	uint32 base;
	std_bool h7;
	unsigned kind, pins, bits, clocks, number;
} Timer;
enum { TIM1, TIM2, TIM3, TIM6, TIM9, TIM11, H7_TIM1, H7_TIM2, H7_TIM12, H7_TIM15, H7_TIM16, CONFIG_COUNT };
static const Timer timers[CONFIG_COUNT] = {
	{0x40010000, FALSE, A, 4, 16, 1, 1}, {0x40000000, FALSE, G, 4, 32, 2, 2}, {0x40000400, FALSE, G, 4, 16, 2, 3},
	{0x40001000, FALSE, B, 0, 16, 2, 6}, {0x40014000, FALSE, J, 2, 16, 1, 9}, {0x40014800, FALSE, K, 1, 16, 1, 11},
	{0x40010000, TRUE, A, 4, 16, 2, 1}, {0x40000000, TRUE, G, 4, 32, 2, 2}, {0x40001800, TRUE, J, 2, 16, 2, 12},
	{0x40014000, TRUE, H2, 2, 16, 2, 15}, {0x40014400, TRUE, H1, 1, 16, 2, 16}
};

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* The DMA answers within the call: while it is asked it writes, at most so many items in all, and at most so many for
 * one call. The items are taken from a small pattern. */
typedef uint64 (*Port)(void *context, const PartEvent *event);
typedef struct {
	uint32 port, size, items, burst, pattern;
	std_bool high, busy;
} Dma;

static void dma_told(Dma *d, std_bool high, Port port, void *context)
{
	part_output('u', high);
	d->high = high;
	if (d->busy) {
		return;
	}
	d->busy = TRUE;
	for (unsigned i = 0; d->high && d->items != 0U && i < d->burst; i++) {
		d->items--;
		(void)port(context, &(PartEvent){WRITE, AT_SIZE(d->port, d->size), d->pattern + i});
	}
	d->busy = FALSE;
}

/* a: port, size, items for one call. b: items in all, and the first value */
#define DMA_A(port, size, burst) ((uint64)(port) | (uint64)(size) << 32 | (uint64)(burst) << 40)
#define DMA_B(items, pattern) ((uint64)(items) | (uint64)(pattern) << 32)
static void dma_set(Dma *d, const PartEvent *e)
{
	d->port = (uint32)e->a;
	d->size = (uint32)(e->a >> 32) & 0xffU;
	d->burst = (uint32)(e->a >> 40);
	d->items = (uint32)e->b;
	d->pattern = (uint32)(e->b >> 32);
}

/* What a listener or a reader of the PWM gets */
static void pulse_told(const AthrillDevicePwmSample *s)
{
	if (s->enabled) {
		part_output('h', s->high_clocks);
		part_output('o', s->period_clocks);
	} else {
		part_output('n', s->high_clocks + s->period_clocks);
	}
}

/* A period begins. Of a pin that is off only its number is told: a row of such periods does not say how long they are. */
static void period_told(unsigned pin, uint64 at, const AthrillDevicePwmSample *s)
{
	if (s->enabled) {
		part_output('a' + (char)pin - 1, at);
		pulse_told(s);
	} else {
		part_output('n', pin);
	}
}

/* F */

#define LINES(X) X(Z01) X(M01) X(M02) X(M03) X(M04) X(R01) X(R02) X(R03) X(R04) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) \
	X(D01) X(D02) X(D03) X(D04) X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(C01) X(C02) X(U01) X(U02) X(U03) X(U04) \
	X(G01) X(G02) X(G03) X(G04) X(G05) X(G06) X(G07) X(B01) X(B02) X(B03) X(B04) X(B05) X(I01) X(I02) \
	X(T01) X(T02) X(T03) X(T04) X(T05) X(P01) X(P02) X(P03) X(P04)
PART_LINES(LINES);

typedef struct {
	const Timer *timer;
	uint32 word[WORDS];
	uint32 cnt, a, p, c[4], rep;
	std_bool down;
	uint64 last, rest;
	uint32 seen, index, left;
	/* In no value of the code: the request for the DMA is due, and is high */
	std_bool due, high;
	std_bool updated;	/* within one count */
	unsigned known;
	/* P */
	std_bool watch[4], handler[4];
	Dma dma;
	uint64 clock;
} F;

static uint32 top(const F *f) { return f->timer->bits == 32U ? UINT32_MAX : 0xffffU; }
static std_bool with_break(const F *f) { return f->timer->kind == H2 || f->timer->kind == H1; }

/* The bits of a word that this timer has */
static uint32 right_mask(const F *f, uint32 o)
{
	static const uint32 masks[][8] = {
		/* CR1 CR2 SMCR DIER CCER RCR BDTR DCR */
		{0xbff, 0xf57ffd, 0x1fff7, 0x7fff, 0x33bfff, 0xffff, 0x3ffffff, 0x1f1f},
		{0xbff, 0xf8, 0x1fff7, 0x5f5f, 0xbbbb, 0, 0, 0x1f1f},
		{0x88f, 0x70, 0, 0x101, 0, 0, 0, 0},
		{0xb8f, 0, 0x100f7, 0x47, 0xbb, 0, 0, 0},
		{0xb8f, 0, 0, 3, 0xb, 0, 0, 0},
		{0xb8f, 0x7fd, 0x100f7, 0x63e7, 0xbf, 0xff, 0xfffff, 0x1f1f},
		{0xb8f, 0x30d, 0, 0x3a3, 0xf, 0xff, 0xfffff, 0x1f1f}
	};
	const Timer *t = f->timer;
	const uint32 *m = masks[t->kind];
	unsigned pins = t->pins;
	std_bool ag = t->kind == A || t->kind == G;
	switch (o) {
	case CR1: return m[0];
	case CR2: return t->h7 && t->kind == J ? 0xf0U : m[1];
	case SMCR: return m[2] | (t->h7 && m[2] != 0U ? 0x300000U : 0U);
	case DIER: return m[3];
	case CCMR1: return pins == 0U ? 0U : pins == 1U ? 0x100ffU : 0x101ffffU;
	case CCMR2: return pins == 4U ? 0x101ffffU : 0U;
	case CCER: return m[4];
	case PSC: return 0xffff;
	case ARR: return top(f);
	case RCR: return m[5];
	case CCR1: case CCR2: case CCR3: case CCR4: return (o - CCR1) / 4U < pins ? top(f) : 0U;
	case BDTR: return m[6];
	case DCR: return m[7];
	case OR: return t->h7 ? 0U : t->number == 2U ? 0xc00U : t->number == 5U ? 0xc0U : t->number == 11U ? 3U : 0U;
	case CCMR3: return t->kind == A ? 0x101fcfcU : 0U;
	case CCR5: return t->kind == A ? 0xe000ffffU : 0U;
	case CCR6: return t->kind == A ? 0xffffU : 0U;
	case AF1: return t->kind == A ? (t->h7 ? 0x3cf07U : 0x301U) : !t->h7 ? 0U : with_break(f) ? 0xf07U : t->kind == G ? 0x3c000U : 0U;
	case AF2: return t->kind != A ? 0U : t->h7 ? 0xf07U : 0x301U;
	case TISEL: return !t->h7 || t->kind == B ? 0U : ag ? 0xf0f0f0fU : pins == 2U ? 0xf0fU : 0xfU;
	default: return 0;
	}
}

/* N12 to N15: what the code takes */
static uint32 code_mask(const F *f, uint32 o)
{
	std_bool advanced = f->timer->kind == A, basic = f->timer->kind == B;
	switch (o) {
	case CR1: return basic ? 0x88fU : 0xbffU;
	case CR2: return advanced ? 0x3f7fffdU : basic ? 0x70U : 0xf8U;
	case SMCR: return basic ? 0U : 0x1fff7U;
	case DIER: return basic ? 0x101U : advanced ? 0x7fffU : 0x5f5fU;
	case CCMR1: case CCMR2: return basic ? 0U : 0x101ffffU;
	case CCER: return basic ? 0U : advanced ? 0x3bfffU : 0xbbbbU;
	case RCR: return advanced ? 0xffffU : 0U;
	case BDTR: return advanced ? 0x3ffffffU : 0U;
	case DCR: return basic ? 0U : 0x1f1fU;
	case OR: return f->timer->number == 2U || f->timer->number == 5U || f->timer->number == 11U ? UINT32_MAX : 0U;
	case AF1: case AF2: case TISEL: return 0;
	default: return right_mask(f, o);
	}
}

static uint32 mask_of(const F *f, uint32 o)
{
	unsigned bug = o == OR || o >= AF1 ? N12 : with_break(f) ? N13 : f->timer->kind == J || f->timer->kind == K ? N14 : N15;
	return f->known & bug ? code_mask(f, o) : right_mask(f, o);
}

static uint32 word(const F *f, uint32 o) { return f->word[o / 4U]; }
static std_bool on(const F *f, uint32 bit) { return (word(f, CR1) & bit) != 0U; }
static unsigned cms(const F *f) { return f->timer->kind == B ? 0U : word(f, CR1) >> 5 & 3U; }
static uint64 step_of(const F *f) { return (uint64)f->timer->clocks * ((uint64)f->p + 1U); }
static uint32 mode_byte(const F *f, unsigned i) { return word(f, i < 2U ? CCMR1 : CCMR2) >> (8U * (i & 1U)); }
static std_bool output(const F *f, unsigned i) { return (mode_byte(f, i) & 3U) == 0U; }
static std_bool compare_on(const F *f, unsigned i) { return (word(f, CCER) >> (4U * i) & 1U) != 0U; }
static std_bool repeats(const F *f) { return f->timer->kind == A || (with_break(f) && !(f->known & N13)); }
static std_bool gated(const F *f) { return repeats(f) && !(word(f, BDTR) & MOE); }
static std_bool asks(const F *f) { return (word(f, DIER) & UDE) && !on(f, UDIS) && f->left == 0U; }

static std_bool waiting(const F *f)
{
	for (unsigned i = 0; i < f->timer->pins; i++) {
		if (f->c[i] != word(f, CCR1 + 4U * i)) {
			return TRUE;
		}
	}
	return f->a != word(f, ARR) || f->p != word(f, PSC);
}

static uint64 access(void *context, const PartEvent *e);
static void write_word(F *f, uint32 o, uint32 v, uint32 mask);

static uint32 level_of(const F *f)
{
	uint32 now = word(f, SR), enables = word(f, DIER);
	return (now & enables & 0xffU) | ((now & B2IF) && (enables & BIF) ? B2IF : 0U);
}

static void load(F *f)
{
	f->a = word(f, ARR);
	f->p = word(f, PSC);
	for (unsigned i = 0; i < f->timer->pins; i++) {
		f->c[i] = word(f, CCR1 + 4U * i);
	}
	f->rep = repeats(f) ? word(f, RCR) : 0U;
}

static void ask(F *f)
{
	if (asks(f)) {
		L(B01);
		f->left = (word(f, DCR) >> 8 & 31U) + 1U;
		f->due = TRUE;
	}
}

static void tell_dma(F *f, std_bool high)
{
	f->high = high;
	dma_told(&f->dma, high, access, f);
}

static void flush(F *f)
{
	if (f->due) {
		L(B02);
		f->due = FALSE;
		if (!f->high) {
			tell_dma(f, TRUE);
		}
	}
}

static std_bool sample(F *f, unsigned i, AthrillDevicePwmSample *s)
{
	memset(s, 0, sizeof(*s));
	if (i >= f->timer->pins) {
		return FALSE;
	}
	uint32 m = mode_byte(f, i), mode = (m >> 4 & 7U) | (m >> 13 & 8U);
	uint64 all, high;
	if ((i & 1U) != 0U) {
		mode = (m >> 4 & 7U) | (word(f, i < 2U ? CCMR1 : CCMR2) >> 21 & 8U);
	}
	if (!on(f, CEN) || !output(f, i) || (mode != 6U && mode != 7U) || !compare_on(f, i) || gated(f)) {
		L(P02);
		return TRUE;
	}
	L(P03);
	if (cms(f) != 0U) {
		all = 2U * (uint64)f->a;
		high = 2U * (uint64)(f->c[i] < f->a ? f->c[i] : f->a);
	} else {
		all = (uint64)f->a + 1U;
		high = (uint64)f->c[i] + (f->down && !(f->known & N18) ? 1U : 0U);
		high = high > all ? all : high;
	}
	high = mode == 7U ? all - high : high;
	high = word(f, CCER) >> (4U * i + 1U) & 1U ? all - high : high;
	*s = (AthrillDevicePwmSample){ .enabled = TRUE, .period_clocks = all * step_of(f), .high_clocks = high * step_of(f) };
	return TRUE;
}

static void tell_period(F *f, uint64 at)
{
	for (unsigned i = 0; i < f->timer->pins; i++) {
		AthrillDevicePwmSample s;
		if (f->watch[i]) {
			L(P04);
			(void)sample(f, i, &s);
			period_told(i + 1U, at, &s);
		}
	}
}

/* An update. The caller says what asks for it. */
static void update(F *f)
{
	L(U03);
	load(f);
	f->updated = TRUE;
}

static void boundary(F *f)
{
	L(U01);
	if (on(f, UDIS)) {
		return;
	}
	if (f->rep > 0U) {
		L(U02);
		f->rep--;
		return;
	}
	update(f);
	f->word[SR / 4] |= UIF;
	ask(f);
	if (on(f, OPM)) {
		L(U04);
		f->word[CR1 / 4] &= ~(uint32)CEN;
	}
}

static void matched(F *f)
{
	L(C01);
	for (unsigned i = 0; i < f->timer->pins; i++) {
		if (output(f, i) && f->c[i] == f->cnt && !(cms(f) == 1U && !f->down) && !(cms(f) == 2U && f->down)) {
			f->word[SR / 4] |= (uint32)CCIF << i;
		}
	}
}

/* A compare value that the counter never reaches */
static void beyond(F *f)
{
	for (unsigned i = 0; i < f->timer->pins && !(f->known & N5); i++) {
		if (output(f, i) && f->c[i] > f->a && cms(f) != 1U) {
			L(C02);
			f->word[SR / 4] |= (uint32)CCIF << i;
		}
	}
}

/* One count. TRUE: a turn or a wrap */
static std_bool count(F *f)
{
	L(D03);
	if (f->a == 0U) {
		L(K01);
		return FALSE;
	}
	if (cms(f) != 0U && f->down) {
		L(K02);
		if (f->cnt != 0U) {
			f->cnt--;
			matched(f);
			if (f->cnt != 0U) {
				return FALSE;
			}
		}
		f->down = FALSE;
		boundary(f);
		return TRUE;
	}
	if (cms(f) != 0U) {
		L(K03);
		if (f->cnt < f->a) {
			f->cnt++;
			matched(f);
			if (f->cnt != f->a) {
				return FALSE;
			}
		}
		beyond(f);
		f->cnt = f->a;
		f->down = TRUE;
		boundary(f);
		return TRUE;
	}
	if (f->down ? f->cnt != 0U : f->cnt != f->a && f->cnt != top(f)) {
		L(K04);
		f->cnt += f->down ? UINT32_MAX : 1U;
		matched(f);
		return FALSE;
	}
	L(K05);
	beyond(f);
	boundary(f);
	L(K06);
	f->cnt = f->down ? f->a : 0U;
	matched(f);
	return TRUE;
}

/* N1, N3 and N17: before each piece that the code takes at once */
static void code_piece(F *f, uint64 *x)
{
	uint64 n = *x / step_of(f), length = 2U * (uint64)f->a, periods;
	if ((f->known & N1) && f->down && cms(f) == 0U && f->cnt == 0U && f->a != 0U) {
		for (unsigned i = 0; i < f->timer->pins; i++) {
			f->word[SR / 4] |= output(f, i) ? (uint32)CCIF << i : 0U;
		}
	}
	for (unsigned i = 0; i < 4U; i++) {
		if (f->watch[i]) {
			return;
		}
	}
	if (cms(f) == 0U || f->a == 0U || n <= length || on(f, OPM) || asks(f) || waiting(f)) {
		return;
	}
	for (unsigned i = 0; i < f->timer->pins && (f->known & N3); i++) {
		f->word[SR / 4] |= output(f, i) && f->c[i] <= f->a ? (uint32)CCIF << i : 0U;
	}
	if (!(f->known & N17) || !f->down || f->cnt <= f->a) {
		return;
	}
	periods = (n - 1U) / length;
	*x -= periods * length * step_of(f);
	for (uint64 i = 0; i < 2U * periods && !on(f, UDIS); i++) {
		if (f->rep > 0U) {
			f->rep--;
		} else {
			f->rep = repeats(f) ? word(f, RCR) : 0U;
			f->word[SR / 4] |= UIF;
		}
	}
}

static void advance(F *f)
{
	std_bool first = TRUE;
	if (f->clock <= f->last) {
		return;
	}
	L(D01);
	uint64 x = f->clock - f->last + f->rest;
	f->last = f->clock;
	while (on(f, CEN) && x >= step_of(f)) {
		L(D02);
		if (first) {
			code_piece(f, &x);
		}
		x -= step_of(f);
		f->updated = FALSE;
		first = count(f);
		if (first) {
			if (f->updated) {
				tell_period(f, f->clock - x);
			}
			flush(f);
		}
	}
	L(D04);
	f->rest = on(f, CEN) ? x : 0U;
}

static void generate(F *f, uint32 v)
{
	std_bool acts = !on(f, UDIS), all = (f->known & N11) != 0U;
	unsigned kind = f->timer->kind;
	std_bool has_break = kind == A || (with_break(f) && !all);
	if (v & UG) {
		L(G01);
		if (acts || (f->known & N2)) {
			update(f);
			f->word[SR / 4] |= on(f, URS) ? 0U : UIF;
		}
		L(G02);
		f->cnt = f->down && cms(f) == 0U ? f->a : 0U;
		f->rest = 0;
		if (acts) {
			L(G03);
			if (!on(f, URS)) {
				ask(f);
			}
			if (on(f, OPM) && !(f->known & N8)) {
				f->word[CR1 / 4] &= ~(uint32)CEN;
			}
			tell_period(f, f->last);
		}
	}
	for (unsigned i = 0; i < f->timer->pins; i++) {
		if (!(v & (uint32)CCG << i)) {
			continue;
		}
		if (!output(f, i) && !(f->known & N6)) {
			L(G05);
			f->word[SR / 4] |= word(f, SR) & (uint32)CCIF << i ? (uint32)CCOF << i : 0U;
			f->word[(CCR1 + 4U * i) / 4U] = f->cnt;
		}
		L(G04);
		f->word[SR / 4] |= (uint32)CCIF << i;
	}
	if ((v & TG) && (all ? kind != B : kind == A || kind == G || kind == J || kind == H2)) {
		L(G06);
		f->word[SR / 4] |= TIF;
	}
	if (has_break) {
		L(G07);
		f->word[SR / 4] |= (v & COMG ? COMIF : 0U) | (v & BG ? BIF : 0U) | ((v & B2G) && kind == A && !all ? B2IF : 0U);
		if (!all && (v & (BG | (kind == A ? B2G : 0)))) {
			f->word[BDTR / 4] &= ~(uint32)MOE;
		}
	}
}

/* Where DMAR goes now, or nowhere */
static uint32 burst(F *f)
{
	uint32 dcr = word(f, DCR), o = 4U * ((dcr & 31U) + f->index);
	L(B03);
	f->index = f->index >= (dcr >> 8 & 31U) ? 0U : f->index + 1U;
	if (mask_of(f, DCR) == 0U || o == DMAR) {
		L(B04);
		return UINT32_MAX;
	}
	return f->known & N12 && o >= AF1 ? UINT32_MAX : o;
}

static void served(F *f)
{
	if (f->left == 0U) {
		return;
	}
	L(B05);
	f->left--;
	if (f->left == 0U && f->high) {
		tell_dma(f, FALSE);
	}
}

static uint32 read_word(F *f, uint32 o)
{
	uint32 value;
	if (o == DMAR) {
		o = burst(f);
		value = o == UINT32_MAX ? 0U : read_word(f, o);
		served(f);
		return value;
	}
	if (o == CR1) {
		L(R01);
		return (word(f, CR1) & ~(uint32)DIR) | (f->down ? DIR : 0U);
	}
	if (o == CNT) {
		L(R02);
		return on(f, REMAP) ? (f->cnt & INT32_MAX) | (word(f, SR) & UIF) << 31 : f->cnt;
	}
	value = o < 4U * (f->known & N12 ? (unsigned)CODE_WORDS : (unsigned)WORDS) ? word(f, o) : 0U;
	if (o >= CCR1 && o <= CCR4 && (o - CCR1) / 4U < f->timer->pins && !output(f, (o - CCR1) / 4U) && !(f->known & N6)) {
		L(R03);
		f->word[SR / 4] &= ~((uint32)CCIF << (o - CCR1) / 4U);
	}
	L(R04);
	return value;
}

static void write_word(F *f, uint32 o, uint32 v, uint32 mask)
{
	unsigned i = (o - CCR1) / 4U;
	if (o == SR) {
		L(V01);
		f->word[SR / 4] &= v | ~mask;
		return;
	}
	if (o == EGR) {
		generate(f, v & mask);
		return;
	}
	if (o == CNT) {
		L(V02);
		f->cnt = ((f->cnt & ~mask) | (v & mask)) & top(f);
		return;
	}
	if (o == DMAR) {
		o = burst(f);
		if (o != UINT32_MAX) {
			write_word(f, o, v, mask);
		}
		served(f);
		return;
	}
	if (o >= 4U * WORDS || (o >= CCR1 && o <= CCR4 && i < f->timer->pins && !output(f, i) && !(f->known & N6))) {
		return;
	}
	L(V03);
	if (o == DCR) {
		L(V04);
		f->index = 0;
	}
	if (o == CR1 && (mask & mask_of(f, CR1) & DIR) && !(v & 0x60U)) {
		L(V05);
		f->down = (v & DIR) != 0U;
	}
	mask &= mask_of(f, o);
	if ((o == CCMR1 || o == CCMR2) && !(f->known & N7)) {
		L(V06);
		for (unsigned k = 0; k < 2U; k++) {
			mask &= compare_on(f, k + (o == CCMR2 ? 2U : 0U)) ? ~(3U << (8U * k)) : UINT32_MAX;
		}
	}
	f->word[o / 4U] = (word(f, o) & ~mask) | (v & mask);
	if (o == DIER && !(word(f, DIER) & UDE)) {
		L(V07);
		f->left = 0;
		f->due = FALSE;
		if (f->high) {
			tell_dma(f, FALSE);
		}
	}
	if (o == ARR || (o == CR1 && !(f->known & N16))) {
		L(V08);
		f->a = on(f, ARPE) ? f->a : word(f, ARR);
	}
	for (unsigned k = 0; k < f->timer->pins; k++) {
		std_bool mode = o == (k < 2U ? CCMR1 : CCMR2) && !(f->known & N16) && output(f, k);
		if ((o == CCR1 + 4U * k || mode) && !(mode_byte(f, k) & 8U)) {
			L(V09);
			f->c[k] = word(f, CCR1 + 4U * k);
		}
	}
}

static uint64 access(void *context, const PartEvent *e)
{
	F *f = context;
	uint64 d = offset_of(e);
	uint32 size = size_of(e), s = 8U * ((uint32)d & 3U), o = (uint32)d & ~3U;
	L(M01);
	if (d >= 0x400U || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	L(M02);
	advance(f);
	if (e->op == READ) {
		L(M03);
		return read_word(f, o) >> s;
	}
	L(M04);
	write_word(f, o, (uint32)e->b << s, (size == 4U ? UINT32_MAX : (1U << (8U * size)) - 1U) << s);
	flush(f);
	return 0;
}

static uint64 tick(F *f)
{
	static const uint32 groups[] = {UIF, 0x1e, COMIF | TIF, BIF | B2IF};
	uint64 n = UINT64_MAX;
	if (!on(f, CEN) && f->seen == 0U && level_of(f) == 0U && !(word(f, SR) & word(f, DIER))) {
		L(T01);
		f->last = f->clock;
		return UINT64_MAX;
	}
	L(T02);
	advance(f);
	uint32 now = level_of(f), fresh = now & ~f->seen;
	f->seen = now;
	L(I01);
	for (unsigned i = 0; i < 4U; i++) {
		unsigned line = f->timer->kind == A ? i : 0U;
		if ((now & groups[i]) && ((fresh & groups[i]) || !f->handler[line])) {
			L(I02);
			part_output('i', line);
		}
	}
	std_bool watched = FALSE;
	for (unsigned i = 0; i < 4U; i++) {
		watched = watched || (f->watch[i] && !(f->known & N4));
	}
	L(T03);
	if (on(f, CEN) && f->a != 0U && (asks(f) || (word(f, DIER) & 0x1fU) || ((waiting(f) || watched) && !on(f, UDIS)))) {
		if (cms(f) != 0U) {
			n = f->down ? f->cnt : f->cnt < f->a ? f->a - f->cnt : 1U;
			n = n == 0U ? 1U : n;
		} else {
			n = f->down ? (uint64)f->cnt + 1U : (uint64)(f->cnt > f->a ? top(f) : f->a) - f->cnt + 1U;
		}
		for (unsigned i = 0; i < f->timer->pins; i++) {
			uint64 h = f->down ? (uint64)f->cnt - f->c[i] : (uint64)f->c[i] - f->cnt;
			L(T04);
			if ((word(f, DIER) & (uint32)CCIF << i) && h != 0U && h < n) {
				n = h;
			}
		}
		n = n * step_of(f) - f->rest;
	}
	L(T05);
	if (f->seen != 0U || on(f, OPM)) {
		part_output('y', 0);
	}
	return n;
}

static void reset_part(F *f)
{
	L(Z01);
	memset(f->word, 0, sizeof(f->word));
	f->word[ARR / 4] = top(f);
	f->word[AF1 / 4] = mask_of(f, AF1) & 1U;
	f->word[AF2 / 4] = mask_of(f, AF2) & 1U;
	f->cnt = f->seen = f->index = f->left = 0;
	f->down = f->due = f->high = FALSE;
	f->last = f->rest = 0;
	load(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->timer = &timers[config];
	reset_part(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	AthrillDevicePwmSample s;
	f->known = known;
	f->clock = clock;
	switch (e->op) {
	case TICK:
		return tick(f);
	case RESET:
		reset_part(f);
		return 0;
	case HANDLER:
		f->handler[e->a] = e->b != 0U;
		return 0;
	case DMA:
		dma_set(&f->dma, e);
		return 0;
	case SAMPLE:
	case SAMPLE_NULL:
		L(P01);
		if (e->op == SAMPLE_NULL || !sample(f, (unsigned)e->a - 1U, &s)) {
			return UINT64_MAX;
		}
		pulse_told(&s);
		return 0;
	case WATCH:
		L(P01);
		if (e->a == 0U || e->a > f->timer->pins) {
			return UINT64_MAX;
		}
		if (!(known & N4)) {
			advance(f);
		}
		f->watch[e->a - 1U] = e->b != 0U;
		return 0;
	default:
		return access(f, e);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (uint32 o = 0; o < 4U * CODE_WORDS; o += 4U) {
		if (o == SR || code_mask(f, o) != 0U) {
			part_x(to, "regs", word(f, o));
		}
	}
	part_x(to, "cnt", f->cnt);
	if (f->timer->kind != B) {
		part_x(to, "down", f->down);
	}
	part_x(to, "arr", f->a);
	part_x(to, "psc", f->p);
	for (unsigned i = 0; i < f->timer->pins; i++) {
		part_x(to, "ccr", f->c[i]);
	}
	if (f->timer->kind == A) {
		part_x(to, "rep", f->rep);
	}
	part_x(to, "last_clock", f->last);
	part_x(to, "remainder", f->rest);
	part_x(to, "asserted", f->seen);
	if (f->timer->kind != B) {
		part_x(to, "dma_index", f->index);
	}
	part_x(to, "burst_left", f->left);
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 left = part_value(saved, "burst_left");
	PART_CHECK(part_value(saved, "cnt") <= top(f) && part_value(saved, "arr") <= top(f) && part_value(saved, "psc") <= 0xffffU, "C01");
	PART_CHECK(part_value(saved, "last_clock") <= clock && part_value(saved, "remainder") < step_of(f), "C02");
	PART_CHECK(left <= 32U && (left == 0U || (word(f, DIER) & UDE)), "C03");
	PART_CHECK(f->timer->kind == B || part_value(saved, "dma_index") <= 31U, "C04");
	PART_CHECK(!f->due && f->high == (left != 0U), "C05");
}

/* The model with its world */

typedef struct {
	const Timer *timer;
	void *part;
	uint64 clock;
	std_bool handler[4], watch[4];
	Dma dma;
	AthrillDeviceNode node;
	/* A row of equal periods is told to one pin after the other. F tells them period by period. */
	struct { std_bool has; AthrillDevicePwmSample sample; } row[4];
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_tim_model;

static sint32 node_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	*value = index == 0U ? ((World *)context)->timer->base : 0x400U;
	return strcmp(name, "reg") == 0 && index < 2U ? 0 : -1;
}

static sint32 node_property(void *context, const char *name, const void **value, uint32 *size)
{
	part_touch();
	*value = NULL;
	*size = 0;
	return strcmp(name, "athrill,stm32h7-timer") == 0 && ((World *)context)->timer->h7 ? 0 : -1;
}

static uint64 time_now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(high ? 'i' : 'l', line.value);
	return 0;
}

static std_bool irq_active(void *context, AthrillDeviceIrqLine line)
{
	part_touch();
	return ((World *)context)->handler[line.value];
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	static const char *const names[] = {"up", "cc", "trgcom", "brk"};
	part_touch();
	if (((World *)context)->timer->kind != A) {
		line->value = 0;
		return strcmp(name, "global") == 0 && index == 0U ? 0 : -1;
	}
	for (uint32 i = 0; i < 4U; i++) {
		if (strcmp(name, names[i]) == 0) {
			line->value = i;
			return 0;
		}
	}
	return -1;
}

static void ask_tick(void *context)
{
	(void)context;
	part_wake();
}

static uint64 port(void *context, const PartEvent *e)
{
	World *w = context;
	uint64 slot = 0, address = w->timer->base + offset_of(e);
	if (e->op == WRITE) {
		return (uint64)(int64_t)model->mmio->write(w->part, address, size_of(e), e->b);
	}
	return model->mmio->read(w->part, address, size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
}

static sint32 dma_request(void *context, const char *name, std_bool high)
{
	World *w = context;
	(void)name;
	dma_told(&w->dma, high, port, w);
	return 0;
}

static void period(void *context, uint32 pin, uint64 time, uint64 periods, const AthrillDevicePwmSample *s)
{
	World *w = context;
	w->row[pin - 1U].has = TRUE;
	w->row[pin - 1U].sample = *s;
	for (unsigned i = 0; i < 4U; i++) {
		if (w->watch[i] && !w->row[i].has) {
			return;
		}
	}
	for (uint64 n = 0; n < periods; n++) {
		for (unsigned i = 0; i < 4U; i++) {
			if (w->watch[i]) {
				period_told(i + 1U, time + n * w->row[i].sample.period_clocks, &w->row[i].sample);
			}
		}
	}
	memset(w->row, 0, sizeof(w->row));
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .irq_set = irq_set, .irq_is_active = irq_active
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = node_u32, .get_property = node_property };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .dma_request = dma_request, .request_tick = ask_tick
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->timer = &timers[config];
	w->node = (AthrillDeviceNode){ .path = "/timer", .matched_compatible = "st,stm32-timers", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->validate(&w->node, NULL, 0) != 0 || model->create(&create, &w->part) != 0 || model->connect(w->part, &connect) != 0 ||
	    model->reset(w->part) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->part);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->part; }

static sint32 watch(World *w, uint32 pin, std_bool on)
{
	sint32 result = model->pwm->watch(w->part, pin, on ? period : NULL, w);
	if (result == 0) {
		w->watch[pin - 1U] = on;
	}
	return result;
}

static void carry(void *from, void *to)
{
	const World *a = from;
	World *b = to;
	b->clock = a->clock;
	b->dma = a->dma;
	memcpy(b->handler, a->handler, sizeof(a->handler));
	for (uint32 i = 0; i < a->timer->pins; i++) {
		(void)watch(b, i + 1U, a->watch[i]);
	}
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	AthrillDevicePwmSample s;
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->part, clock, &result) != 0 || !result.can_skip) {
			part_fail("a tick failed");
		}
		if (result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_output('y', 0);
		}
		return result.next_event_interval == ATHRILL_DEVICE_NO_EVENT ? UINT64_MAX : result.next_event_interval;
	case RESET:
		return (uint64)(int64_t)model->reset(w->part);
	case HANDLER:
		w->handler[e->a] = e->b != 0U;
		return 0;
	case DMA:
		dma_set(&w->dma, e);
		return 0;
	case SAMPLE:
	case SAMPLE_NULL:
		if (model->pwm->sample(w->part, (uint32)e->a, e->op == SAMPLE ? &s : NULL) != 0) {
			return UINT64_MAX;
		}
		pulse_told(&s);
		return 0;
	case WATCH:
		return (uint64)(int64_t)watch(w, (uint32)e->a, e->b != 0U);
	default:
		return port(w, e);
	}
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 sizes[] = {1, 2, 2, 4}, odd_sizes[] = {0, 3, 8, 1, 2}, odd[] = {0x3ff, 0x400, (uint32)-1};
	static const uint32 limits[] = {0, 1, 2, 3, 4, 4, 7, 20, 100, 65535}, controls[] = {CEN, CEN, CEN, CEN | ARPE, CEN | ARPE, CEN | DIR,
		CEN | CENTRE, CEN | 2 * CENTRE, CEN | 3 * CENTRE | ARPE, CEN | OPM, CEN | UDIS, CEN | URS, CEN | REMAP, 0, OPM, CEN | DIR | ARPE};
	static const uint32 modes[] = {0x6868, 0x6060, 0x7068, 0x6868, 0x6878, 0x0101, 0x6801, 0x4050, 0};
	const F *f = context;
	uint32 kind = part_random(r, 100), pin = part_random(r, f->timer->pins == 0U ? 1U : f->timer->pins);
	if (kind < 15U) {
		return (PartEvent){part_random(r, 40) == 0U ? RESET : TICK, 0, 0};
	}
	if (kind < 18U) {
		uint32 handler = part_random(r, 4);
		return (PartEvent){HANDLER, handler, part_random(r, 2)};
	}
	if (kind < 22U) {
		uint32 port = part_random(r, 5) ? DMAR : CCR1;
		uint32 size = 1U << (1U + part_random(r, 2));
		uint32 burst = 1U + part_random(r, 6);
		uint32 items = part_random(r, 20);
		return (PartEvent){DMA, DMA_A(port, size, burst), DMA_B(items, part_random(r, 8))};
	}
	if (kind < 24U) {
		uint32 watch = part_random(r, 6);
		return (PartEvent){WATCH, watch, part_random(r, 2)};
	}
	if (kind < 28U) {
		unsigned op = part_random(r, 10) ? SAMPLE : SAMPLE_NULL;
		return (PartEvent){op, part_random(r, 6), 0};
	}
	if (kind < 31U) {
		uint32 offset = part_random(r, 4) ? part_random(r, 0x70) : PART_PICK(r, odd);
		unsigned op = part_random(r, 5) ? READ : READ_NULL;
		return (PartEvent){op, AT_SIZE(offset, PART_PICK(r, odd_sizes)), 0};
	}
	if (kind < 36U) {
		uint32 offset = part_random(r, 0x70);
		uint32 size = PART_PICK(r, sizes);
		return (PartEvent){WRITE, AT_SIZE(offset, size), part_random(r, UINT32_MAX)};
	}
	if (kind < 55U) {
		return (PartEvent){READ, AT_SIZE(part_random(r, 3) == 0U ? 4U * part_random(r, 26) : part_random(r, 2) ? CNT : SR, 4), 0};
	}
	if (kind < 63U || !(on(f, CEN))) {
		return (PartEvent){WRITE, AT_SIZE(CR1, 4), PART_PICK(r, controls)};
	}
	switch (kind % 13U) {
	case 0:
		return (PartEvent){WRITE, AT_SIZE(ARR, 4), PART_PICK(r, limits)};
	case 1:
		return (PartEvent){WRITE, AT_SIZE(PSC, 4), part_random(r, 4)};
	case 2:
	case 3:
		return (PartEvent){WRITE, AT_SIZE(CCR1 + 4U * pin, 4), PART_PICK(r, limits)};
	case 4:
		return (PartEvent){WRITE, AT_SIZE(CNT, 4), PART_PICK(r, limits)};
	case 5:
	case 6:
		return (PartEvent){WRITE, AT_SIZE(EGR, 4), part_random(r, 3) ? UG : part_random(r, 512)};
	case 7:
	case 8:
		return (PartEvent){WRITE, AT_SIZE(SR, 4), part_random(r, 2) ? 0U : ~(1U << part_random(r, 8))};
	case 9:
		return (PartEvent){WRITE, AT_SIZE(DIER, 4), part_random(r, 2) ? part_random(r, 512) : part_random(r, 2) ? UDE : UIF};
	case 10: {
		uint32 offset = part_random(r, 2) ? CCMR1 : CCMR2;
		return (PartEvent){WRITE, AT_SIZE(offset, 4), PART_PICK(r, modes)};
	}
	case 11: {
		uint32 offset = part_random(r, 2) ? CCER : BDTR;
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(r, 2) ? 0xffffU : part_random(r, 0x10000)};
	}
	default: {
		if (part_random(r, 2)) {
			return (PartEvent){WRITE, AT_SIZE(RCR, 4), part_random(r, 4)};
		}
		uint32 burst = part_random(r, 5) << 8;
		return (PartEvent){WRITE, AT_SIZE(DCR, 4), burst | (part_random(r, 2) ? CCR1 / 4U : part_random(r, 32))};
	}
	}
}

/* The table of the specification */

#define W(wait, offset, value, told) {wait, {WRITE, AT_SIZE(offset, 4), (uint32)(value)}, 0, told}
#define WS(wait, offset, size, value, told) {wait, {WRITE, AT_SIZE(offset, size), value}, 0, told}
#define R(wait, offset, value) {wait, {READ, AT_SIZE(offset, 4), 0}, (uint32)(value), ""}
#define RT(wait, offset, value, told) {wait, {READ, AT_SIZE(offset, 4), 0}, (uint32)(value), told}
#define RS(offset, size, value) {0, {READ, AT_SIZE(offset, size), 0}, value, ""}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define T(wait, next, told) {wait, {TICK, 0, 0}, next, told}
#define NEVER (-1)
#define DO_RESET {0, {RESET, 0, 0}, 0, ""}
#define SET_HANDLER(line, on) {0, {HANDLER, line, on}, 0, ""}
#define SET_DMA(port, size, burst, items, first) {0, {DMA, DMA_A(port, size, burst), DMA_B(items, first)}, 0, ""}
#define PULSE(pin, told) {0, {SAMPLE, pin, 0}, 0, told}
#define DO_WATCH(pin, on) {0, {WATCH, pin, on}, 0, ""}
#define BASE W(0, ARR, 4, ""), W(0, CCR1, 2, ""), W(0, EGR, UG, ""), W(0, SR, 0, "")
#define PWM W(0, CCMR1, 0x60, ""), W(0, CCER, 1, ""), W(0, BDTR, MOE, "")
#define CLEAR W(0, SR, 0, "")

static const PartStep f01[] = {
	W(0, PSC, 5, ""), W(0, ARR, 9, ""), W(0, CCR1, 3, ""), W(0, CR1, CEN | DIR, ""), W(7, DIER, 1, ""), DO_RESET, R(0, CR1, 0), R(0, CR2, 0),
	R(0, SMCR, 0), R(0, DIER, 0), R(0, SR, 0), R(0, EGR, 0), R(0, CCMR1, 0), R(0, CCMR2, 0), R(0, CCER, 0), R(0, CNT, 0), R(0, PSC, 0),
	R(0, ARR, 65535), R(0, RCR, 0), R(0, CCR1, 0), R(0, CCR4, 0), R(0, BDTR, 0), R(0, DCR, 0), R(0, DMAR, 0), R(0, OR, 0), R(0, CCMR3, 0),
	R(0, CCR5, 0), R(0, CCR6, 0), R(0, AF1, 1), R(0, AF2, 1), R(0, TISEL, 0), R(0, 0x6c, 0), T(1, NEVER, ""), W(0, CR1, CEN, ""), R(3, CNT, 3)
};
static const PartStep f02[] = {
	W(0, CCR2, 0x12345678, ""), WS(0, CCR2 + 1, 1, 0xab, ""), R(0, CCR2, 0x1234ab78), RS(CCR2 + 2, 2, 0x1234), WS(0, CCR2 + 3, 4, 0x44332211, ""),
	RS(CCR2 + 1, 1, 0x1134ab), BAD(WRITE, CCR2, 3), BAD(READ, CCR2, 0), BAD(READ, 0x400, 4), BAD(WRITE, -4, 4), BAD(READ_NULL, SR, 4),
	RS(0x3ff, 4, 0), W(0, 0x6c, 9, ""), W(0, CNT, 0x80001234, ""), WS(0, CNT, 2, 0x5678, ""), RS(CNT, 2, 0x80005678), W(0, CR1, REMAP, ""),
	R(0, CNT, 0x5678), W(0, EGR, UG, ""), R(0, CNT, 0x80000000), W(0, CNT, 0x80000001, ""), CLEAR, R(0, CNT, 1), W(0, CR1, 0, ""),
	R(0, CNT, 0x80000001)
};
static const PartStep f03[] = {
	W(0, ARR, 4, ""), W(0, CCR1, 2, ""), W(0, PSC, 2, ""), W(0, EGR, UG, ""), CLEAR, W(0, DIER, 2, ""), W(0, CR1, CEN, ""), R(5, CNT, 0),
	R(1, CNT, 1), T(0, 6, ""), R(5, CNT, 1), R(1, CNT, 2), T(0, 18, "i0 y0"), R(17, CNT, 4), R(1, CNT, 0), R(0, SR, 0x1f),
	W(0, DIER, 0, ""), T(0, NEVER, "")
};
static const PartStep f04[] = {
	W(0, PSC, 3, ""), W(0, ARR, 4, ""), W(0, EGR, UG, ""), CLEAR, W(0, CR1, CEN, ""), W(6, CR1, 0, ""), R(0, CNT, 1), T(14, NEVER, ""),
	W(0, CR1, CEN, ""), R(1, CNT, 1), R(1, CNT, 2), W(2, CR1, 0, ""), R(3, CNT, 2), W(0, CR1, CEN, ""), R(3, CNT, 2), R(1, CNT, 3)
};
static const PartStep f05[] = {
	BASE, PWM, W(0, CCMR1, 0x68, ""), W(0, CR1, CEN | ARPE, ""), DO_WATCH(1, 1), W(1, ARR, 7, ""), W(0, PSC, 1, ""), W(0, CCR1, 3, ""),
	R(0, ARR, 7), R(0, PSC, 1), R(0, CCR1, 3), PULSE(1, "h2 o5"), T(0, 4, ""), T(4, 16, "a5 h6 o16"), PULSE(1, "h6 o16"), CLEAR, R(5, SR, 0),
	R(1, SR, 0x02), T(10, 16, "a21 h6 o16")
};
static const PartStep f06[] = {
	BASE, W(0, CR1, CEN | ARPE, ""), W(0, CCMR1, 0x68, ""), W(0, ARR, 9, ""), W(0, CCR1, 7, ""), R(3, CNT, 3), W(0, CCMR1, 0x60, ""),
	W(0, CR1, CEN, ""), CLEAR, R(4, SR, 0x02), R(2, CNT, 9), R(1, CNT, 0), W(0, CR1, CEN | ARPE, ""), W(0, ARR, 4, ""), W(0, CR1, CEN | DIR, ""),
	R(1, CNT, 4)
};
static const PartStep f07[] = {
	BASE, W(0, CR1, CEN, ""), W(1, CNT, 3, ""), W(0, CCR1, 5, ""), W(0, ARR, 6, ""), R(1, SR, 0), CLEAR, R(1, SR, 0x02), R(2, CNT, 0),
	W(0, ARR, 0, ""), R(100, CNT, 0), T(0, NEVER, ""), W(0, CCR1, 0, ""), W(0, PSC, 3, ""), W(0, EGR, UG, ""), CLEAR, R(1003, CNT, 0),
	W(0, ARR, 4, ""), R(1, CNT, 1)
};
static const PartStep f08[] = {
	W(0, ARR, 2, ""), W(0, CCR1, 6, ""), W(0, CNT, 4, ""), W(0, CR1, CEN, ""), R(4, CNT, 6), R(0, SR, 0x02), CLEAR, R(131058, CNT, 65535), R(2, CNT, 0),
	R(0, SR, 0x1f)
};
static const PartStep f09[] = {
	BASE, PWM, W(0, PSC, 3, ""), W(0, EGR, UG, ""), CLEAR, W(0, CR1, CEN, ""), DO_WATCH(1, 1), W(6, PSC, 1, ""), W(0, CR1, CEN | URS, ""),
	W(0, DIER, UDE, ""), W(0, EGR, UG, "a6 h4 o10"), R(0, CNT, 0), R(0, SR, 0), W(0, CR1, CEN, ""), W(0, EGR, UG, "a6 h4 o10 u1"), R(0, SR, UIF),
	W(0, CR1, CEN | UDIS, ""), CLEAR, W(3, PSC, 7, ""), R(0, CNT, 1), W(0, EGR, UG, ""), R(0, SR, 0), R(1, CNT, 0), R(1, CNT, 1)
};
static const PartStep f10[] = {
	BASE, W(0, CR1, CEN | OPM | UDIS, ""), W(0, PSC, 2, ""), W(1, EGR, UG, ""), T(5, NEVER, "y0"), R(0, CNT, 0), R(0, CR1, CEN | OPM | UDIS), R(0, SR, 0x1e),
	W(0, CR1, CEN | OPM, ""), T(5, NEVER, "y0"), R(0, CR1, OPM), R(0, SR, 0x1f), CLEAR, T(1, NEVER, ""), W(0, CR1, CEN | OPM, ""),
	R(3, CNT, 1), W(0, EGR, UG, ""), R(0, CR1, OPM), R(9, CNT, 0)
};
static const PartStep f11[] = {
	BASE, W(0, CCR1, 6, ""), W(0, CCR2, 0, ""), W(0, CCR3, 4, ""), W(0, CR1, CEN, ""), R(4, SR, 8), R(1, SR, 0x1f), CLEAR, W(0, CCR1, 2, ""),
	W(0, CCR4, 9, ""), W(0, SR, ~2, ""), R(2, SR, 2), W(0, SR, ~1, ""), R(0, SR, 2), WS(0, SR, 1, 0xfd, ""), R(0, SR, 0), W(0, CCR1, 2, ""),
	W(0, CNT, 2, ""), R(0, SR, 0)
};
static const PartStep f12[] = {
	BASE, W(0, CCR2, 4, ""), W(0, CCR3, 9, ""), W(0, CCR4, 1, ""), W(0, CR1, CEN | DIR, ""), W(0, EGR, UG, ""), CLEAR, R(0, CNT, 4), R(4, CNT, 0),
	R(0, SR, 0x12), CLEAR, R(1, CNT, 4), R(0, SR, 0x0d), R(0, CR1, CEN | DIR), CLEAR, W(0, CNT, 0, ""), T(0, NEVER, ""), W(0, DIER, 2, ""),
	T(0, 1, ""), R(1, SR, 0x0d), T(0, 2, "")
};
static const PartStep f13[] = {
	BASE, W(0, CCR1, 4, ""), W(0, CR1, CEN | CENTRE, ""), R(4, CNT, 4), R(0, CR1, CEN | CENTRE | DIR), R(0, SR, 1), R(4, CNT, 0), R(0, SR, 0x1d),
	R(0, CR1, CEN | CENTRE), R(1, CNT, 1), W(0, CR1, CEN | CENTRE | DIR, ""), R(0, CR1, CEN | CENTRE), W(0, EGR, UG, ""), CLEAR, R(33, SR, 0x1d)
};
static const PartStep f14[] = {
	W(0, CCR1, 0, ""), W(0, CCR2, 4, ""), W(0, CCR3, 9, ""), W(0, CCR4, 2, ""), W(0, ARR, 4, ""), W(0, CR1, CEN | 2 * CENTRE, ""), R(33, SR, 0x1d),
	W(0, EGR, UG, ""), CLEAR, W(0, CR1, CEN | 3 * CENTRE, ""), R(2, SR, 0x10), CLEAR, R(1, SR, 0), R(1, SR, 0x0d), CLEAR, R(4, SR, 0x13),
	W(0, CCR1, 7, ""), W(0, CNT, 7, ""), T(0, NEVER, ""), W(0, DIER, 1, ""), T(0, 1, "i0 y0"), R(1, CNT, 4), T(0, 4, "i0 y0")
};
static const PartStep f15[] = {
	BASE, W(0, CR1, CEN | CENTRE, ""), W(4, CNT, 9, ""), R(100, CNT, 3), R(0, CR1, CEN | CENTRE)
};
static const PartStep f16[] = {
	BASE, W(0, RCR, 2, ""), W(0, EGR, UG, ""), CLEAR, W(0, CR1, CEN, ""), W(5, RCR, 0, ""), R(5, SR, 0x1e), R(4, SR, 0x1e), R(1, SR, 0x1f), CLEAR,
	R(5, SR, 0x1f), W(0, CR1, CEN | 3 * CENTRE, ""), W(0, RCR, 2, ""), W(0, EGR, UG, ""), CLEAR, R(11, SR, 0x1e), R(1, SR, 0x1f)
};
static const PartStep f17[] = {
	BASE, W(0, RCR, 2, ""), W(0, CCMR1, 0x60, ""), W(0, CCER, 1, ""), W(0, EGR, UG, ""), CLEAR, W(0, CR1, CEN, ""), PULSE(1, "n0"), W(0, BDTR, MOE, ""),
	PULSE(1, "h4 o10"), R(29, SR, 6), R(1, SR, 7), W(0, DIER, 0x80, ""), W(0, EGR, BG | COMG | TG | B2G, ""), R(0, SR, 0xe7), PULSE(1, "n0"),
	T(0, NEVER, "i0 y0")
};
static const PartStep f18[] = {
	BASE, W(0, CCR2, 3, ""), W(0, CCMR1, 1, ""), W(0, CCER, 1, ""), W(0, CCMR1, 2, ""), R(0, CCMR1, 1), W(0, CR1, CEN, ""), W(1, CCR1, 9, ""),
	W(1, EGR, CCG, ""), R(0, CCR1, 2), R(0, SR, 0), W(0, EGR, CCG, ""), W(0, EGR, CCG, ""), R(0, SR, 0x202), CLEAR, W(0, CCER, 0, ""),
	W(0, CCMR1, 2, ""), R(0, CCMR1, 2), W(2, EGR, 2 * CCG, ""), R(0, SR, 4)
};
static const PartStep f19[] = {
	W(0, BDTR, MOE, ""), W(0, DIER, 0xe0, ""), W(0, EGR, TG, ""), R(0, SR, TIF), W(0, EGR, COMG, ""), T(0, NEVER, "i2 y0"), W(0, EGR, BG, ""),
	R(0, SR, 0xe0), R(0, BDTR, 0), T(0, NEVER, "i2 i3 y0"), CLEAR, W(0, BDTR, MOE, ""), W(0, EGR, B2G, ""), R(0, SR, B2IF), R(0, BDTR, 0),
	T(0, NEVER, "i3 y0"), W(0, SR, ~B2IF, ""), T(0, NEVER, ""), T(0, NEVER, "")
};
static const PartStep f20[] = {
	W(0, EGR, BG | COMG | TG | B2G, ""), R(0, SR, 0), W(0, EGR, UG | CCG | 2 * CCG, ""), R(0, SR, 3), W(0, DIER, 3, ""), T(0, NEVER, "i0 i0 y0")
};
static const PartStep f21[] = {
	W(0, EGR, UG | CCG, ""), W(0, DIER, 3, ""), T(0, NEVER, "i0 i1 y0"), SET_HANDLER(0, 1), SET_HANDLER(1, 1), T(0, NEVER, "y0"), W(0, DIER, 7, ""),
	W(0, EGR, 2 * CCG, ""), T(0, NEVER, "i1 y0"), SET_HANDLER(1, 0), W(0, SR, ~1, ""), T(0, NEVER, "i1 y0"), CLEAR, T(0, NEVER, ""),
	W(0, EGR, UG, ""), T(0, NEVER, "i0 y0")
};
static const PartStep f22[] = {
	BASE, PWM, W(0, CR1, CEN, ""), W(0, CCR1, 0, ""), PULSE(1, "h0 o5"), W(0, CCR1, 4, ""), PULSE(1, "h4 o5"), W(0, CCR1, 6, ""), PULSE(1, "h5 o5"),
	W(0, CCMR1, 0x70, ""), PULSE(1, "h0 o5"), W(0, CCR1, 1, ""), PULSE(1, "h4 o5"), W(0, CCER, 3, ""), PULSE(1, "h1 o5"), W(0, BDTR, 0, ""),
	PULSE(1, "n0"), W(0, BDTR, MOE, ""), W(0, CCER, 2, ""), PULSE(1, "n0"), W(0, CCER, 0x1010, ""), W(0, CCMR1, 0x6040, ""), PULSE(1, "n0"),
	PULSE(2, "h0 o5"), W(0, CCMR2, 0x1006000, ""), W(0, CCR4, 3, ""), W(0, CCER, 0x1000, ""), PULSE(4, "n0"), W(0, CCMR2, 0x6000, ""),
	PULSE(4, "h3 o5"), {0, {SAMPLE, 5, 0}, -1, ""}, {0, {SAMPLE, 0, 0}, -1, ""}, {0, {SAMPLE_NULL, 1, 0}, -1, ""}, W(0, CR1, 0, ""), PULSE(4, "n0")
};
static const PartStep f23[] = {
	BASE, PWM, W(0, CR1, CEN | 3 * CENTRE, ""), PULSE(1, "h4 o8"), W(0, CCR1, 9, ""), PULSE(1, "h8 o8"), W(0, CR1, CEN | DIR, ""), W(0, CCR1, 0, ""),
	PULSE(1, "h1 o5"), W(0, CCR1, 2, ""), PULSE(1, "h3 o5"), W(0, CCR1, 4, ""), PULSE(1, "h5 o5"), W(0, CCMR1, 0x70, ""), PULSE(1, "h0 o5")
};
static const PartStep f24[] = {
	BASE, PWM, {0, {WATCH, 0, 1}, -1, ""}, {0, {WATCH, 5, 1}, -1, ""}, DO_WATCH(1, 1), DO_WATCH(2, 1), W(0, EGR, UG, "n1 n2"), W(0, CR1, CEN | UDIS, ""),
	W(0, EGR, UG, ""), R(7, CNT, 2), W(0, CR1, CEN, ""), DO_WATCH(2, 0), T(0, 3, ""), T(13, 5, "a10 h2 o5 a15 h2 o5 a20 h2 o5"),
	{6, {WATCH, 1, 0}, 0, "a25 h2 o5"}, T(4, NEVER, ""), T(1, NEVER, "")
};
static const PartStep f25[] = {
	BASE, PWM, W(0, CCMR1, 0x6868, ""), W(0, CCMR2, 0x6868, ""), W(0, CCER, 0x1111, ""), W(0, DCR, 0x30d, ""), W(0, CR1, CEN, ""), DO_WATCH(1, 1),
	DO_WATCH(4, 1), SET_DMA(DMAR, 4, 9, 9, 1), W(0, DIER, UDE, ""), T(0, 5, ""), T(5, 5, "a5 h2 o5 d5 h0 o5 u1 u0"), R(0, CCR1, 1), R(0, CCR4, 4),
	T(5, 5, "a10 h1 o5 d10 h4 o5 u1 u0"), RT(0, DMAR, 1, ""), RT(0, DMAR, 2, ""), RT(0, DMAR, 3, ""), RT(0, DMAR, 4, ""), RT(0, DMAR, 1, "")
};
static const PartStep f26[] = {
	BASE, W(0, DCR, 0x30d, ""), W(0, CR1, CEN, ""), SET_DMA(DMAR, 2, 2, 9, 7), W(0, DIER, UDE, ""), RT(5, CCR2, 8, "u1"), R(5, CCR3, 0), W(0, DCR, 0x30d, ""),
	RT(0, DMAR, 7, ""), W(0, DMAR, 5, "u0"), R(0, CCR2, 5), W(0, DMAR, 6, ""), R(0, CCR3, 6), RT(4, CCR4, 0, ""), RT(1, CCR4, 7, "u1"),
	W(0, DIER, 0, "u0"), R(5, CCR4, 7), W(0, DIER, UDE, ""), W(0, EGR, UG, "u1"), W(0, CR1, 0, "")
};
static const PartStep f27[] = {
	W(0, DCR, 0x213, ""), W(0, DMAR, 9, ""), W(0, DMAR, 0xc00, ""), R(0, OR, 0xc00), W(0, DMAR, 9, ""), R(0, CCR1, 0), W(0, DCR, 0x1f, ""), W(0, DMAR, 9, ""),
	R(0, DMAR, 0), W(0, DCR, 0x10d, ""), W(0, CCMR1, 1, ""), W(0, EGR, CCG | 2 * CCG, ""), R(0, DMAR, 0), R(0, SR, 4), R(0, DMAR, 0), R(0, SR, 4),
	W(0, CCMR1, 0, ""), W(0, DCR, 0x112, ""), W(0, DMAR, 0x10d, ""), W(0, DMAR, 7, ""), R(0, CCR1, 7), R(0, CCR2, 0)
};
static const PartStep f28[] = {
	W(0, DIER, UDE | 1, ""), SET_DMA(DMAR, 4, 3, 3, 1), W(0, EGR, UG, "u1 u0"), W(0, DIER, UDE, ""), R(0, DMAR, 0), W(0, DMAR, 9, ""), R(0, CR1, 0),
	W(0, CR2, 0xffff, ""), R(0, CR2, 0x70), W(0, CCMR1, 0xff, ""), R(0, CCMR1, 0), W(0, CR1, 0xff0, ""), R(0, CR1, 0x880)
};
#define MASKS(name, cr1, cr2, smcr, dier, ccmr1, ccmr2, ccer, rcr, ccr1, ccr2, ccr4, bdtr, dcr, or_, ccmr3, ccr5, ccr6, af1, af2, tisel) \
static const PartStep name[] = { \
	W(0, CR2, ~0, ""), R(0, CR2, cr2), W(0, SMCR, ~0, ""), R(0, SMCR, smcr), W(0, DIER, ~0, ""), R(0, DIER, dier), W(0, CCR1, ~0, ""), \
	R(0, CCR1, ccr1), W(0, CCR2, ~0, ""), R(0, CCR2, ccr2), W(0, CCR4, ~0, ""), R(0, CCR4, ccr4), W(0, CCMR1, ~0, ""), R(0, CCMR1, ccmr1), \
	W(0, CCMR2, ~0, ""), R(0, CCMR2, ccmr2), W(0, CCER, ~0, ""), R(0, CCER, ccer), W(0, PSC, ~0, ""), R(0, PSC, 65535), \
	W(0, RCR, ~0, ""), R(0, RCR, rcr), W(0, BDTR, ~0, ""), R(0, BDTR, bdtr), W(0, DCR, ~0, ""), R(0, DCR, dcr), W(0, OR, ~0, ""), \
	R(0, OR, or_), W(0, CCMR3, ~0, ""), R(0, CCMR3, ccmr3), W(0, CCR5, ~0, ""), R(0, CCR5, ccr5), W(0, CCR6, ~0, ""), R(0, CCR6, ccr6), \
	W(0, AF1, ~0, ""), R(0, AF1, af1), W(0, AF2, ~0, ""), R(0, AF2, af2), W(0, TISEL, ~0, ""), R(0, TISEL, tisel), W(0, CR1, ~0, ""), \
	R(0, CR1, cr1) \
}
MASKS(m_tim1, 0xbff & ~DIR, 0xf57ffd, 0x1fff7, 0x7fff, 0x101ffff, 0x101ffff, 0x33bfff, 0xffff, 0xffff, 0xffff, 0xffff, 0x3ffffff, 0x1f1f, 0,
	0x101fcfc, 0xe000ffff, 0xffff, 0x301, 0x301, 0);
MASKS(m_tim2, 0xbff & ~DIR, 0xf8, 0x1fff7, 0x5f5f, 0x101ffff, 0x101ffff, 0xbbbb, 0, ~0, ~0, ~0, 0, 0x1f1f, 0xc00, 0, 0, 0, 0, 0, 0);
MASKS(m_tim9, 0xb8f, 0, 0x100f7, 0x47, 0x101ffff, 0, 0xbb, 0, 0xffff, 0xffff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
MASKS(m_tim11, 0xb8f, 0, 0, 3, 0x100ff, 0, 0xb, 0, 0xffff, 0, 0, 0, 0, 3, 0, 0, 0, 0, 0, 0);
MASKS(m_h7_tim1, 0xbff & ~DIR, 0xf57ffd, 0x31fff7, 0x7fff, 0x101ffff, 0x101ffff, 0x33bfff, 0xffff, 0xffff, 0xffff, 0xffff, 0x3ffffff, 0x1f1f, 0,
	0x101fcfc, 0xe000ffff, 0xffff, 0x3cf07, 0xf07, 0xf0f0f0f);
MASKS(m_h7_tim2, 0xbff & ~DIR, 0xf8, 0x31fff7, 0x5f5f, 0x101ffff, 0x101ffff, 0xbbbb, 0, ~0, ~0, ~0, 0, 0x1f1f, 0, 0, 0, 0, 0x3c000, 0,
	0xf0f0f0f);
MASKS(m_h7_tim12, 0xb8f, 0xf0, 0x3100f7, 0x47, 0x101ffff, 0, 0xbb, 0, 0xffff, 0xffff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xf0f);
MASKS(m_h7_tim15, 0xb8f, 0x7fd, 0x3100f7, 0x63e7, 0x101ffff, 0, 0xbf, 0xff, 0xffff, 0xffff, 0, 0xfffff, 0x1f1f, 0, 0, 0, 0, 0xf07, 0, 0xf0f);
MASKS(m_h7_tim16, 0xb8f, 0x30d, 0, 0x3a3, 0x100ff, 0, 0xf, 0xff, 0xffff, 0, 0, 0xfffff, 0x1f1f, 0, 0, 0, 0, 0xf07, 0, 0xf);
static const PartStep f30[] = {	/* 1000, 1500 and 2000 us at 216 MHz, 50 Hz */
	W(0, PSC, 215, ""), W(0, ARR, 19999, ""), W(0, CCR1, 1000, ""), W(0, CCR2, 1500, ""), W(0, CCR3, 2000, ""), W(0, CCMR1, 0x6868, ""),
	W(0, CCMR2, 0x68, ""), W(0, CCER, 0x111, ""), W(0, BDTR, MOE, ""), DO_WATCH(3, 1), W(0, EGR, UG, "n3"), W(0, CR1, CEN, ""),
	PULSE(1, "h216000 o4320000"), PULSE(2, "h324000 o4320000"), PULSE(3, "h432000 o4320000"), T(0, 4320000, ""),
	T(4320000, 4320000, "c4320000 h432000 o4320000")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", TIM1, f01), PART_SCRIPT("F02", TIM2, f02), PART_SCRIPT("F03", TIM2, f03), PART_SCRIPT("F04", TIM1, f04),
	PART_SCRIPT("F05", TIM1, f05), PART_SCRIPT("F06", TIM1, f06), PART_SCRIPT("F07", TIM1, f07), PART_SLOW_SCRIPT("F08", TIM3, f08),
	PART_SCRIPT("F09", TIM1, f09), PART_SCRIPT("F10", TIM1, f10), PART_SCRIPT("F11", TIM1, f11), PART_SCRIPT("F12", TIM1, f12),
	PART_SCRIPT("F13", TIM1, f13), PART_SCRIPT("F14", TIM1, f14), PART_SCRIPT("F15", TIM1, f15), PART_SCRIPT("F16", TIM1, f16),
	PART_SCRIPT("F17", H7_TIM15, f17), PART_SCRIPT("F18", TIM1, f18), PART_SCRIPT("F19", TIM1, f19), PART_SCRIPT("F20", TIM11, f20),
	PART_SCRIPT("F21", TIM1, f21), PART_SCRIPT("F22", TIM1, f22), PART_SCRIPT("F23", TIM1, f23), PART_SCRIPT("F24", TIM1, f24),
	PART_SCRIPT("F25", TIM1, f25), PART_SCRIPT("F26", TIM1, f26), PART_SCRIPT("F27", TIM2, f27), PART_SCRIPT("F28", TIM6, f28),
	PART_SCRIPT("F29 TIM1", TIM1, m_tim1), PART_SCRIPT("F29 TIM2", TIM2, m_tim2), PART_SCRIPT("F29 TIM9", TIM9, m_tim9),
	PART_SCRIPT("F29 TIM11", TIM11, m_tim11), PART_SCRIPT("F29 H7 TIM1", H7_TIM1, m_h7_tim1), PART_SCRIPT("F29 H7 TIM2", H7_TIM2, m_h7_tim2),
	PART_SCRIPT("F29 H7 TIM12", H7_TIM12, m_h7_tim12), PART_SCRIPT("F29 H7 TIM15", H7_TIM15, m_h7_tim15),
	PART_SCRIPT("F29 H7 TIM16", H7_TIM16, m_h7_tim16), PART_SLOW_SCRIPT("F30", TIM1, f30)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, on(f, CEN) && f->rest != 0U && f->cnt != 0U)
AT(s02, on(f, CEN) && f->last < t)
AT(s03, !on(f, CEN) && f->rest != 0U)
AT(s04, waiting(f) && on(f, CEN))
AT(s05, on(f, CEN) && cms(f) != 0U && f->down)
AT(s06, on(f, CEN) && f->cnt > f->a)
AT(s07, f->rep != 0U && f->rep != word(f, RCR))
AT(s08, f->left != 0U && f->index != 0U)
AT(s09, f->left != 0U && f->index == 0U && f->left <= (word(f, DCR) >> 8 & 31U))
AT(s10, f->seen != 0U && f->handler[0])
AT(s11, f->seen != level_of(f))
AT(s12, on(f, CEN) && f->cnt == f->a && f->a != 0U && cms(f) == 0U && !f->down)
AT(s13, on(f, CEN) && f->a == 0U && f->rest != 0U)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}, {"S13", s13}
};

static const PartKnown known[] = {
	{"N1", "#282"}, {"N2", "#282"}, {"N3", "#282"}, {"N4", "#282"}, {"N5", "#319"}, {"N6", "#319"}, {"N7", "#319"}, {"N8", "#319"},
	{"N11", "#319"}, {"N12", "#319"}, {"N13", "#319"}, {"N14", "#319"}, {"N15", "#319"}, {"N16", "#326"}, {"N17", "#326"}, {"N18", "#326"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 1, 2, 3, 4, 5, 9, 30, 70, 150};
	static const char *const each[] = {"regs", NULL};
	const PartCheck check = {
		.name = "stm32-tim", .state = athrill_device_stm32_tim_model.state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .each = each
	};
	return part_check_main(&check, argc, argv);
}
