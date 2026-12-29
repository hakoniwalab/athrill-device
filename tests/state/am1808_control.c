/* docs/design/state/am1808-control.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "am1808_pwm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { PSC0, PSC1, PLL0, PLL1, SYS0, SYS1, PROTECTED, OLD_SYS1, CONFIG_COUNT };
enum { TICK, READ, WRITE, BYTE, PUT_BYTE, HALF, PUT_HALF, THREE, NULL_READ, RESET, WARM, LOCK, KEY, RISE, APWM, WAVE, SCAN };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128, N9 = 256, N10 = 512,
	N11 = 1024, N12 = 2048, N13 = 4096, N14 = 8192, N15 = 16384 };
enum { WORDS = 0xa80 / 4, MD = 0xa00, MS = 0x800, GO = 0x120, CMD = 0x138, CHIP1 = 0x180, MUX = 0x120 };
#define FIRST 0x83e70b13U
#define SECOND 0x95a4f1e0U

/* P */
typedef struct {
	const char *name;
	uint32 base;
	unsigned unit;
	std_bool plain;
} P;

static P parameters(unsigned config)
{
	static const P nodes[] = {
		{"ti,da850-psc0", 0x01c10000, 0, TRUE}, {"ti,da850-psc1", 0x01e27000, 1, TRUE},
		{"ti,da850-pll0", 0x01c11000, 0, TRUE}, {"ti,da850-pll1", 0x01e1a000, 1, TRUE},
		{"ti,da850-syscfg0", 0x01c14000, 0, TRUE}, {"ti,da850-syscfg1", 0x01e2c000, 1, TRUE},
		{"ti,da850-syscfg0", 0x01c14000, 0, FALSE}, {"ti,da850-syscfg1", 0x01e2c000, 1, FALSE}
	};
	return nodes[config];
}

static const unsigned boot[][3] = {{4, 7, 14}, {6, 12, 31}};
static const unsigned pins[][3] = {{3, 0, 2}, {3, 1, 2}, {5, 0, 2}, {5, 1, 2}, {2, 7, 2}, {1, 7, 4}, {1, 0, 4}};

static unsigned size(unsigned op)
{
	return op == BYTE || op == PUT_BYTE ? 1U : op == HALF || op == PUT_HALF ? 2U : op == THREE ? 3U : 4U;
}

/* The model and what is around it */

typedef struct {
	std_bool gate;
	unsigned selected;
	uint64 settled;
} Drive;

typedef struct {
	_Alignas(Am1808Pwm) unsigned number;
	unsigned calls, commits;
	Drive drive;
	std_bool step;
	uint64 clock;
} Pwm;

typedef struct {
	P p;
	void *control;
	AthrillDeviceNode node;
	unsigned calls, irqs;
	Pwm pwm[5];
	std_bool apwm;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_control_model;

static World *world_of(void *context)
{
	part_touch();
	World *w = context;
	w->calls++;
	return w;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *length)
{
	World *w = world_of(context);
	if (index != 0U) {
		return -1;
	}
	*address = w->p.base;
	*length = 0x1000;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (strcmp(name, "athrill,enabled-modules") != 0 || index >= 3U) {
		return -1;
	}
	*value = boot[w->p.unit][index];
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *length)
{
	World *w = world_of(context);
	if (!w->p.plain || strcmp(name, "athrill,kick-disabled") != 0) {
		return -1;
	}
	*data = NULL;
	*length = 0;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = world_of(context);
	if (name || index != 0U) {
		return -1;
	}
	line->value = w->p.unit ? 55 : 18;
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	World *w = world_of(context);
	if (line.value != (w->p.unit ? 55U : 18U) || level) {
		part_fail("PSC IRQ");
	}
	w->irqs++;
	part_output('i', level);
	return 0;
}

/* The five opaque links. A call, a settlement under the old bits and a commit under the new ones. */
static unsigned bits(const Drive *d)
{
	return 4U * d->gate + d->selected;
}

void am1808_pwm_syscfg(Am1808Pwm *link, const uint32 *registers)
{
	Pwm *p = (Pwm *)link;
	p->calls++;
	unsigned i = p->number, first = i < 2U ? 2U * i : i + 2U;
	Drive next = { .gate = i >= 2U || (registers[CHIP1 / 4] & 0x1000U) != 0U };
	part_output('p', i);
	for (unsigned j = 0; j < (i < 2U ? 2U : 1U); j++) {
		const unsigned *m = pins[first + j];
		uint32 word = registers[MUX / 4 + m[0]];
		if (((word >> (4 * m[1])) & 15U) == m[2]) {
			next.selected |= 1U << j;
		}
	}
	if (bits(&next) == bits(&p->drive)) {
		return;
	}
	if (p->step) {
		part_output('s', 8U * i + bits(&p->drive));
		next.settled = p->clock;
	}
	p->drive = next;
	if (p->step) {
		p->commits++;
		part_output('c', 8U * i + bits(&p->drive));
		part_wake();
	}
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32, .get_property = get_property
	};
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.irq_set = irq_set
	};
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_interrupt = get_interrupt };
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->node = (AthrillDeviceNode){ .matched_compatible = w->p.name, .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->control) || model->connect(w->control, &connect)) {
		part_fail("the model does not start");
	}
	std_bool sys = config == SYS0 || config == PROTECTED;
	if (sys) {
		for (unsigned i = 0; i < 5U; i++) {
			w->pwm[i].number = i;
			if (am1808_syscfg_attach(w->control, (Am1808Pwm *)&w->pwm[i])) {
				part_fail("PWM attachment");
			}
		}
	}
	if (model->reset(w->control)) {
		part_fail("reset");
	}
	/* Connect and reset run before the load. A fresh PWM has no step. */
	if (w->calls != (config <= PSC1 ? 7U : sys ? 2U : 1U) || w->irqs != (config <= PSC1)) {
		part_fail("calls on opening %u", config);
	}
	for (unsigned i = 0; i < 5U; i++) {
		if (w->pwm[i].calls != (unsigned)sys || w->pwm[i].commits || (sys && bits(&w->pwm[i].drive) != (i >= 2U ? 4U : 0U))) {
			part_fail("initial PWM");
		}
		w->pwm[i].step = !restoring;
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->control);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->control; }

static void carry(void *from, void *to)
{
	World *old = from, *w = to;
	memcpy(w->pwm, old->pwm, sizeof(w->pwm));
	w->apwm = old->apwm;
}

/* L17 writes to stderr. Observe the change of its latch on the two sides of the write. */
static std_bool warned(World *w)
{
	PartX *x = part_save(w);
	std_bool value = part_value(x, "warned") != 0;
	part_free(x);
	return value;
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0, address = w->p.base + e->a;
	AthrillDeviceTickResult result = {0};
	for (unsigned i = 0; i < 5U; i++) {
		w->pwm[i].clock = clock;
	}
	switch (e->op) {
	case SCAN:
		/* A burst of reads, starting at a random word. */
		for (unsigned i = 0; i < WORDS; i++) {
			uint64 a = w->p.base + 4U * ((e->a + i) % WORDS);
			if (model->mmio->read(w->control, a, 4, &value)) {
				return (uint64)-1;
			}
			part_output('r', value);
		}
		return 0;
	case TICK:
		return model->tick(w->control, clock, &result) ? (uint64)-1 : result.contract;
	case READ: case BYTE: case HALF: case THREE: case NULL_READ:
		return model->mmio->read(w->control, address, size(e->op), e->op == NULL_READ ? NULL : &value) ? (uint64)-1 : value;
	case WRITE: case PUT_BYTE: case PUT_HALF: {
		unsigned r = (unsigned)e->a & ~3U;
		std_bool watch = w->p.base == 0x01c11000 && (r == 0x110 || r == 0x114 || r == 0x128 || r == 0x168);
		std_bool before = watch && warned(w);
		sint32 result = model->mmio->write(w->control, address, size(e->op), e->b);
		if (watch && !before && warned(w)) {
			part_output('w', 1);
		}
		return (uint64)(int64_t)result;
	}
	case RESET: case WARM:
		return (uint64)(int64_t)model->reset(w->control);
	case RISE:
		return 1;	/* GPIO 0 rises with its trigger and bank enabled. There is no PSC input. */
	case APWM:
		w->apwm = TRUE;
		return 0;
	case WAVE:
		return w->apwm && w->pwm[3].drive.selected;
	default:
		return 0;	/* a write to the other window */
	}
}

/* F, line by line */

#define LINES(X) X(A01) X(A02) X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(P07) X(P08) X(P09) X(P10) X(P11) X(P12) X(P13) \
	X(L01) X(L02) X(L03) X(L04) X(L05) X(L06) X(L07) X(L08) X(L09) X(L10) X(L11) X(L12) X(L13) X(L14) X(L15) X(L16) X(L17) \
	X(Y01) X(Y02) X(Y03) X(Y04) X(Y05) X(Y06) X(Y07) X(Y08) X(Y09) X(Y10) X(Y11) X(Y12) X(Y13) X(Y14) X(Y15) X(Y16) \
	X(Y17) X(Y18) X(Y19) X(Y20) X(Y21) X(Y22) X(Y23) X(Y24) X(Y25) X(Y26) \
	X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(K07) X(K08) X(K09)
PART_LINES(LINES);

typedef struct {
	uint32 words[WORDS];
	unsigned state[32], change, on, cause;
	std_bool local, key, first_key, unlocked, warned;
	/* P and the neighbours */
	P p;
	unsigned config, known, step;
	std_bool lock, gpio, apwm;
	Drive drive[5];
} F;

#define R(f, r) ((f)->words[(r) / 4])
#define PSC(f) ((f)->config <= PSC1)
#define PLL(f) ((f)->config == PLL0 || (f)->config == PLL1)
#define ARM(f, n) (!(f)->p.unit && (n) == 14U)
#define SLOTS(f) ((f)->p.unit ? 32U : 16U)
#define DIVS(f) ((f)->p.unit ? 3U : 7U)

static unsigned initial(const F *f, unsigned n)
{
	static const uint32 defaults[] = {0x1cc0, 0xff000000};
	unsigned i = f->p.unit;
	return (defaults[i] & (1U << n)) || n == boot[i][0] || n == boot[i][1] || n == boot[i][2] ? 3U : 0U;
}

static std_bool fixed(const F *f, unsigned n)
{
	return f->p.unit ? n >= 24U && n <= 30U : n == 7U || (n >= 10U && n <= 12U);
}

static uint32 status(unsigned s, std_bool local)
{
	return 0xa00U | (local ? 0x100U : 0U) | (s >= 2U ? 0x400U : 0U) | (s == 1U || s == 3U ? 0x1000U : 0U) | s;
}

static void reset_psc(F *f)
{
	L(P01);
	for (unsigned n = 0; n < SLOTS(f); n++) {
		f->state[n] = initial(f, n);
		R(f, MD + 4 * n) = f->state[n] | (ARM(f, n) ? 0x100U : 0U);
	}
	f->local = !f->p.unit;
	f->gpio = (f->known & N3) != 0;
	L(P02); R(f, 0x300) = R(f, 0x304) = 0x1ff101;
}

static void transition(F *f, unsigned domain)
{
	for (unsigned n = 0; n < SLOTS(f); n++) {
		if ((f->p.unit && n == 31U) != domain || (fixed(f, n) && !(f->known & N1))) {
			continue;
		}
		unsigned s = R(f, MD + 4 * n) & 7U;
		if (ARM(f, n)) {
			f->local = (R(f, MD + 4 * n) & 0x100U) != 0U;
		}
		if (f->state[n] != s && !(f->known & N3)) {
			part_output('m', 8U * n + s);
			if (f->p.unit && n == 3U) {
				f->gpio = s == 3U;
			}
		}
		f->state[n] = s;
	}
}

static void write_psc(F *f, unsigned r, uint32 v)
{
	if (f->known & (N1 | N2 | N3)) {
		L(K01);
	}
	if (r >= MD && r < MD + 4 * SLOTS(f)) {
		L(P03);
		unsigned n = (r - MD) / 4;
		uint32 old = R(f, r);
		R(f, r) = v & (ARM(f, n) ? 0x80000707U : 0x80000007U);
		if (ARM(f, n) && ((old ^ v) & 0x100U) && !(f->known & N3)) {
			part_output('a', !(v & 0x100U));
		}
	} else if (r == 0x300 || r == 0x304) {
		L(P04);
		uint32 mask = r == 0x300 ? 0xff0201U : 0xfff201U;
		R(f, r) = f->known & N2 ? v : (v & mask) | (0x1ff101U & ~mask);
	} else if (r == GO && (v & 3U)) {
		if (v & 1U) {
			L(P05); transition(f, 0);
		}
		if (v & 2U) {
			L(P06); transition(f, 1);
		}
	} else {
		L(P07);
	}
}

static uint32 read_psc(const F *f, unsigned r)
{
	if (r == 0 || r == 0x128) {
		L(P08); return r ? 0 : 0x44825a00;
	}
	if ((r >= MD && r < MD + 4 * SLOTS(f)) || r == 0x300 || r == 0x304) {
		L(P09); return R(f, r);
	}
	if (r >= MS && r < MS + 4 * SLOTS(f)) {
		unsigned n = (r - MS) / 4;
		L(P10); unsigned s = fixed(f, n) && !(f->known & N1) ? 3U : f->state[n];
		L(P11); return status(s, ARM(f, n) && f->local);
	}
	if (r == 0x200 || r == 0x204 || r == 0x400 || r == 0x404) {
		L(P12); return r < 0x400 ? 0x301 : 0;
	}
	if (r == 0x40 || r == 0x60) {
		L(P13);
	}
	return 0;
}

/* The masks and power-on words */
typedef struct {
	unsigned r;
	uint32 mask, start;
} Word;

static const Word pll[] = {
	{0x100, 0x32b, 0xb2}, {0x104, 0x1f, 0x14}, {0x110, 0x1f, 0x13}, {0x114, 0x801f, 0x8000},
	{0x118, 0x801f, 0x8000}, {0x11c, 0x801f, 0x8001}, {0x120, 0x801f, 0x8002}, {0x124, 0x801f, 0x8000},
	{0x128, 0x801f, 0x8001}, {0x138, 1, 0}, {0x140, 0x7f, 0x7f}, {0x148, 3, 3},
	{0x160, 0x801f, 0x8003}, {0x164, 0x801f, 0x8002}, {0x168, 0x801f, 0x8000}, {0x16c, 0x801f, 0x8005}
};
static const unsigned dividers[] = {0x118, 0x11c, 0x120, 0x160, 0x164, 0x168, 0x16c};

static Word pll_word(const F *f, unsigned r)
{
	for (size_t i = 0; i < PART_COUNT(pll); i++) {
		if (pll[i].r != r) {
			continue;
		}
		Word w = pll[i];
		if (f->p.unit) {
			if (r == 0x114 || r >= 0x160) {
				break;
			}
			if (r == 0x100) {
				w.mask = 0x2b;
			} else if (r >= 0x118 && r <= 0x120) {
				w.start &= 31U;
			} else if (r == 0x140) {
				w.mask = w.start = 7;
			} else if (r == 0x148) {
				w.mask = 2;
				w.start = 0;
			}
		}
		return w;
	}
	return (Word){0};
}

static uint32 put(Word w, uint32 v)
{
	return (v & w.mask) | (w.start & ~w.mask);
}

static void enables(F *f)
{
	f->on = 0;
	for (unsigned n = 0; n < DIVS(f); n++) {
		f->on |= ((R(f, dividers[n]) >> 15) & 1U) << n;
	}
}

static void reset_pll(F *f, std_bool warm)
{
	if (warm) {
		L(L02);
		if (!(f->known & N13)) {
			f->cause = 2;
			R(f, 0x100) &= ~3U;
			for (unsigned n = 0; n < DIVS(f); n++) {
				R(f, dividers[n]) = pll_word(f, dividers[n]).start;
			}
			f->change = 0;
			enables(f);
			return;
		}
	}
	L(L01);
	for (size_t i = 0; i < PART_COUNT(pll); i++) {
		unsigned r = pll[i].r;
		R(f, r) = pll_word(f, r).start;
	}
	f->key = FALSE;
	f->cause = 1;
	f->change = 0;
	enables(f);
	if (f->known & (N4 | N6 | N13)) {
		L(K02);
		if (f->known & N4) {
			R(f, 0x100) = 0x72;
		}
		if (f->known & N6) {
			f->cause = 0;
		}
	}
}

static void write_pll(F *f, unsigned r, uint32 v)
{
	if (f->lock) {
		L(L04);
		if (!(f->known & N7)) {
			return;
		}
		L(K02);
	}
	if (!f->p.unit && r == 0xe8) {
		if (f->known & N6) {
			L(K02); R(f, r) = v;
		} else if (!f->key) {
			L(L05); f->key = (v & 0xffffU) == 0x5a69U;
		} else {
			L(L06); f->key = FALSE;
			if (!(v & 0x10000U)) {
				L(L03);
				reset_pll(f, FALSE);
				f->cause = 4;
				f->lock = FALSE;
				part_output('d', 1);
			}
		}
		return;
	}
	Word w = pll_word(f, r);
	if (!w.mask) {
		L(L10);
		return;
	}
	for (unsigned n = 0; n < DIVS(f); n++) {
		if (r == dividers[n] && ((R(f, r) ^ v) & 31U)) {
			L(L07); f->change |= 1U << n;
		}
	}
	L(L08);
	if (!f->p.unit && !f->warned && R(f, r) != v && (r == 0x110 || r == 0x114 || r == 0x128 || r == 0x168)) {
		L(L17); f->warned = TRUE;
		part_output('w', 1);
	}
	if (f->known) {
		L(K03);
	}
	/* O9. The code stores raw words. */
	R(f, r) = f->known ? v : put(w, v);
	if (r == CMD) {
		if (f->known & N5) {
			R(f, r) = 0;
		}
		if (v & 1U) {
			L(L09); enables(f); f->change = 0;
		}
	}
}

static uint32 read_pll(const F *f, unsigned r)
{
	if (r == 0 || (!f->p.unit && r == 0xe4)) {
		L(L11); return r ? f->cause : f->p.unit ? 0x44814400 : 0x44813c00;
	}
	if (!f->p.unit && r == 0xe8) {
		L(L12); return f->known & N6 ? R(f, r) : f->key ? 0x1000c : 0x10003;
	}
	if (pll_word(f, r).mask) {
		L(L13); return R(f, r);
	}
	if (r == 0x13c || r == 0x144) {
		L(L14); return r == 0x13c ? 4 : f->change;
	}
	if (r == 0x14c) {
		L(L15); return R(f, 0x148) & (f->p.unit ? 2U : 3U);
	}
	if (r == 0x150) {
		L(L16); return f->on;
	}
	return 0;
}

static const Word sys0[] = {
	{0x40, 1, 1}, {0x110, 0x770077, 0x44442222}, {0x114, 0x77077777, 0x44440000},
	{0x118, 0x77707707, 0x54604404}, {0x170, 0x39ff73ff, UINT32_MAX}, {0x17c, 0x1f, 0},
	{0x180, 0xfffff00f, 0}, {0x184, 0xffff, 0xef00}, {0x188, 0x17e, 0xff00}
};
static const Word sys1[] = {
	{0, 0x761ff, 0x77}, {4, 0xf30, 0}, {8, 0x8000ffff, 0xffff}, {0xc, UINT32_MAX, UINT32_MAX},
	{0x10, UINT32_MAX, 0xc3ffffff}, {0x14, UINT32_MAX, UINT32_MAX}, {0x18, 1, UINT32_MAX}
};

static Word sys_word(const F *f, unsigned r)
{
	if (f->p.unit) {
		return r <= 0x18 ? sys1[r / 4] : (Word){0};
	}
	if (r >= MUX && r < 0x170) {
		return (Word){r, UINT32_MAX, 0};
	}
	for (size_t i = 0; i < PART_COUNT(sys0); i++) {
		if (sys0[i].r == r) {
			return sys0[i];
		}
	}
	return (Word){0};
}

static uint32 ready(uint32 v) { return (v & 0x2040U) == 0x2000U ? 0x8000 : 0; }
static uint32 usb(uint32 v) { return v & 0x8400U ? 0 : 0x20000; }

static unsigned source(uint32 v, unsigned c) { return (v >> (17 + 5 * c)) & 31U; }

static std_bool selected(const uint32 *words, unsigned pin)
{
	const unsigned *m = pins[pin];
	return ((words[MUX / 4 + m[0]] >> (4 * m[1])) & 15U) == m[2];
}

static void pwm(F *f, unsigned r, uint32 old, uint64 T, std_bool reset)
{
	uint32 chip = R(f, CHIP1);
	std_bool tb = (chip & 0x1000U) != 0;
	if (reset || (r == CHIP1 && ((old ^ chip) & 0x1000U))) {
		L(Y18);
		if (!f->known && f->step) {
			part_output('t', tb);
		}
	}
	for (unsigned c = 0; c < 3U; c++) {
		if (reset || (r == CHIP1 && source(old, c) != source(chip, c))) {
			L(Y19);
			if (!(f->known & N14) && f->step) {
				part_output('e', 32U * c + source(chip, c));
			}
		}
	}
	unsigned choices = 0;
	for (unsigned j = 0; j < PART_COUNT(pins); j++) {
		std_bool pin = selected(f->words, j);
		choices |= (unsigned)pin << j;
		if (reset || (r == MUX + 4 * pins[j][0] && pin != (((old >> (4 * pins[j][1])) & 15U) == pins[j][2]))) {
			L(Y20);
			if (!f->known && f->step) {
				part_output('b', 2U * j + pin);
			}
		}
	}
	if (f->known) {
		L(K08);
	}
	for (unsigned i = 0; i < 5U; i++) {
		Drive *d = &f->drive[i];
		Drive next = { .gate = i >= 2U || tb, .selected = i < 2U ? (choices >> (2 * i)) & 3U : (choices >> (i + 2)) & 1U };
		if (f->known) {
			L(K09);
			if (f->step) {
				part_output('p', i);
			}
		}
		if (bits(d) != bits(&next)) {
			if (f->known && f->step) {
				part_output('s', 8U * i + bits(d));
			}
			next.settled = T;
			*d = next;
			if (f->known && f->step) {
				part_output('c', 8U * i + bits(d));
			}
		}
	}
}

static void reset_sys(F *f, uint64 T)
{
	L(Y01);
	if (f->p.unit) {
		for (unsigned i = 0; i < PART_COUNT(sys1); i++) {
			R(f, sys1[i].r) = sys1[i].start;
		}
		if (f->known & N11) {
			L(K04); R(f, 0x18) = 1;
		}
		return;
	}
	for (unsigned i = 0; i < PART_COUNT(sys0); i++) {
		R(f, sys0[i].r) = sys0[i].start;
	}
	if (!f->p.plain) {
		L(Y02); f->first_key = f->unlocked = FALSE;
	}
	if (f->known & (N9 | N10)) {
		L(K04);
		if (f->known & N9) {
			R(f, 0x40) = R(f, 0x110) = R(f, 0x114) = R(f, 0x118) = R(f, 0x170) = 0;
		}
		if (f->known & N10) {
			R(f, 0x18c) = 0xff00;
		}
	}
	L(Y03); pwm(f, 0, 0, T, TRUE);
}

static void kick(F *f, unsigned r, uint32 v)
{
	if (f->p.plain) {
		L(Y04);
		return;
	}
	R(f, r) = v;
	L(K05);
	if (r == 0x38) {
		L(Y05); f->first_key = v == FIRST;
		f->unlocked &= f->first_key;
	} else {
		L(Y06);
		if (f->first_key && v == SECOND) {
			L(Y07);
		}
		f->unlocked = (f->first_key || f->unlocked) && v == SECOND;
		f->first_key = FALSE;
	}
}

static void write_sys(F *f, unsigned r, uint32 v, uint64 T)
{
	if (!f->p.unit && (r == 0x38 || r == 0x3c)) {
		kick(f, r, v);
		return;
	}
	if (!f->p.plain && !f->unlocked) {
		L(Y08);
		if (!f->p.unit || !(f->known & N12)) {
			return;
		}
	}
	Word w = sys_word(f, r);
	uint32 old = R(f, r);
	if (w.mask) {
		L(Y09);
		if (f->p.unit) {
			if (f->known) {
				L(K07);
			}
			R(f, r) = f->known ? v : put(w, v);
			/* K07 echoes SLEEPCOMPLETE. Y23 and table 10-52 keep it low. */
			if (r == 8 && !(f->known & N15)) {
				R(f, r) &= ~0x40000000U;
			}
			if (r == 0) {
				if (!(v & 0x2000U)) {
					L(Y10);
				}
				L(Y11); R(f, r) = (R(f, r) & ~0x8000U) | ready(v);
			}
			return;
		}
		if (r == 0x40) {
			if (!(f->known & N9)) {
				R(f, r) = put(w, v);
				part_output('a', !(v & 1U));
			}
			return;
		}
		R(f, r) = f->known ? v : put(w, v);
		if (r == 0x184) {
			R(f, r) = (R(f, r) & ~0x30000U) | usb(v);
		}
		if ((r == CHIP1 || (r >= MUX && r < 0x170)) && old != R(f, r)) {
			L(Y16); pwm(f, r, old, T, FALSE);
		}
	} else if (!f->p.unit && (r == 0xe0 || r == 0xe8)) {
		L(Y12);
		if (f->known & N8) {
			R(f, r) = v;
		} else {
			R(f, r == 0xe0 ? 0xe0 : 0xe4) |= v & 3U;
			if (r == 0xe8) {
				R(f, r) = v;
			}
		}
	} else if (!f->p.unit && (r == 0xe4 || r == 0xec)) {
		L(Y13);
		if (f->known & N8) {
			R(f, r) = v;
		} else {
			R(f, 0xe4) &= ~v;
			if (r == 0xec) {
				R(f, r) = v;
			}
		}
	} else if (!f->p.unit && (r == 0x174 || r == 0x178)) {
		L(Y14); R(f, r) = v;
	} else if (!f->p.unit && r == 0x18c) {
		L(Y15);
		if (f->known & N10) {
			R(f, r) = v;
		} else if (v & 1U) {
			part_output('m', 1);
		}
	} else {
		L(Y17);
		if (!f->p.unit && f->known && r >= 0xe0 && r <= 0x18c) {
			R(f, r) = v;	/* O6, O9 */
		}
	}
	if (f->known) {
		L(K06);
	}
}

static uint32 read_sys(const F *f, unsigned r)
{
	if (!f->p.unit && (r == 0 || r == 0x18 || r == 0x20 || r == 0x24)) {
		L(Y21);
		return r == 0 ? 0x4e840102 : r == 0x18 ? 0x1b7d102f : r == 0x20 ? 0 : f->p.plain || f->known ? 4 : 1;
	}
	if (!f->p.unit && (r == 0x38 || r == 0x3c)) {
		L(Y22); return f->p.plain ? 0 : R(f, r);
	}
	if (f->p.unit && r == 0) {
		L(Y24); return R(f, r);
	}
	if (sys_word(f, r).mask) {
		L(Y23); return R(f, r);
	}
	if (!f->p.unit && r >= 0xe0 && r <= 0xec) {
		L(Y25);
	} else if (!f->p.unit && (r == 0x174 || r == 0x178 || r == 0x18c)) {
		L(Y26);
	}
	return R(f, r);
}

static void reset(F *f, std_bool warm, uint64 T)
{
	if (!warm || !PLL(f) || (f->known & N13)) {
		memset(f->words, 0, sizeof(f->words));
	}
	if (PSC(f)) {
		reset_psc(f);
	} else if (PLL(f)) {
		reset_pll(f, warm);
	} else {
		reset_sys(f, T);
	}
}

static void start(void *context, unsigned config)
{
	*(F *)context = (F){ .p = parameters(config), .config = config };
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	if (f->step == 0U) {
		reset(f, FALSE, T);
	}
	f->step++;
	switch (e->op) {
	case SCAN:
		L(A02);
		for (unsigned i = 0; i < WORDS; i++) {
			unsigned r = 4U * (unsigned)((e->a + i) % WORDS);
			part_output('r', PSC(f) ? read_psc(f, r) : PLL(f) ? read_pll(f, r) : read_sys(f, r));
		}
		return 0;
	case TICK:
		L(A02); return ATHRILL_DEVICE_TICK_NONE;
	case RESET: case WARM:
		reset(f, e->op == WARM, T);
		return 0;
	case LOCK:
		f->lock = (e->b & (f->p.unit ? 0x20U : 0x10U)) != 0;
		return 0;
	case KEY:
		kick(f, (unsigned)e->a, (uint32)e->b);
		R(f, e->a) = 0;
		return 0;
	case RISE:
		return f->gpio;
	case APWM:
		f->apwm = TRUE;
		return 0;
	case WAVE:
		return f->apwm && f->drive[3].selected;
	default:
		break;
	}
	unsigned width = size(e->op), lane = (unsigned)e->a & 3U;
	if (e->a >= 0x1000U || width == 3 || lane + width > 4U || e->op == NULL_READ) {
		L(A01); return (uint64)-1;
	}
	L(A02);
	unsigned r = (unsigned)e->a - lane;
	uint32 mask = UINT32_MAX >> (32U - width * 8U);
	std_bool writing = e->op == WRITE || e->op == PUT_BYTE || e->op == PUT_HALF;
	if (r >= sizeof(f->words)) {
		return 0;
	}
	uint32 old = 0;
	if (!writing || width != 4U) {
		old = PSC(f) ? read_psc(f, r) : PLL(f) ? read_pll(f, r) : read_sys(f, r);
	}
	if (!writing) {
		return (old >> (8U * lane)) & mask;
	}
	uint32 v = (old & ~(mask << (8U * lane))) | (((uint32)e->b & mask) << (8U * lane));
	if (PSC(f)) {
		write_psc(f, r, v);
	} else if (PLL(f)) {
		write_pll(f, r, v);
	} else {
		write_sys(f, r, v, T);
	}
	return 0;
}

/* The state function saves the worked-out words too. */
static void x(const void *context, PartX *to)
{
	const F *f = context;
	uint32 words[WORDS];
	memcpy(words, f->words, sizeof(words));
	if (PSC(f)) {
		words[0] = 0x44825a00;
		words[0x200 / 4] = words[0x204 / 4] = 0x301;
		for (unsigned n = 0; n < SLOTS(f); n++) {
			words[MS / 4 + n] = status(f->state[n], ARM(f, n) && f->local);
		}
	} else if (PLL(f)) {
		words[0] = f->p.unit ? 0x44814400 : 0x44813c00;
		words[0x13c / 4] = 4;
		words[0x144 / 4] = f->change;
		words[0x14c / 4] = R(f, 0x148) & (f->p.unit ? 2U : 3U);
		words[0x150 / 4] = f->on;
	} else if (!f->p.unit) {
		words[0] = 0x4e840102;
		words[0x18 / 4] = 0x1b7d102f;
		words[0x24 / 4] = 4;
	}
	for (unsigned i = 0; i < WORDS; i++) {
		part_x(to, "registers", words[i]);
	}
	part_x(to, "first_key", f->config == PROTECTED && f->first_key);
	part_x(to, "unlocked", f->config == PROTECTED && f->unlocked);
	part_x(to, "warned", f->warned);
}

#define UNCHECKED " accepted by the state function"

static uint32 word(const PartX *saved, unsigned r)
{
	char name[24];
	snprintf(name, sizeof(name), "registers[%u]", r / 4);
	return (uint32)part_value(saved, name);
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
	const F *f = context;
	(void)T;
	std_bool first = part_value(saved, "first_key") != 0, open = part_value(saved, "unlocked") != 0;
	std_bool warned = part_value(saved, "warned") != 0;
	if (PSC(f)) {
		for (unsigned n = 0; n < SLOTS(f); n++) {
			uint32 md = word(saved, MD + 4 * n), s = word(saved, MS + 4 * n);
			PART_CHECK(!(md & ~(ARM(f, n) ? 0x80000707U : 0x80000007U)), "range" UNCHECKED);
			PART_CHECK(s == status(s & 7U, ARM(f, n) && (s & 0x100U)), "C01" UNCHECKED);
		}
	} else if (PLL(f)) {
		uint32 mask = f->p.unit ? 7U : 127U;
		PART_CHECK(word(saved, 0x13c) == 4, "C02" UNCHECKED);
		PART_CHECK(word(saved, 0x14c) == (word(saved, 0x148) & (f->p.unit ? 2U : 3U)), "C02" UNCHECKED);
		PART_CHECK(!(word(saved, 0x150) & ~mask) && word(saved, 0x150) == f->on, "C02" UNCHECKED);
		PART_CHECK(!(word(saved, 0x144) & ~mask) && word(saved, 0x144) == f->change, "C03" UNCHECKED);
	}
	PART_CHECK(warned == f->warned, "C03" UNCHECKED);
	if (f->config == PROTECTED) {
		std_bool a = word(saved, 0x38) == FIRST, b = word(saved, 0x3c) == SECOND;
		PART_CHECK(a || (!first && !open), "C04" UNCHECKED);
		PART_CHECK(b || !open, "C04" UNCHECKED);
		/* K05 can leave both flags clear with either value of b. */
		PART_CHECK(!a || b || first == f->first_key, "C04" UNCHECKED);
		PART_CHECK(!a || !b || open == f->unlocked, "C04" UNCHECKED);
		PART_CHECK(!open || (a && b), "C05" UNCHECKED);
	} else {
		PART_CHECK(!first && !open, "C04" UNCHECKED);
		if (f->config == SYS0) {
			PART_CHECK(!word(saved, 0x38) && !word(saved, 0x3c), "C04" UNCHECKED);
		}
	}
	if (f->config == SYS0 || f->config == PROTECTED) {
		uint32 v = word(saved, 0x184);
		PART_CHECK((v & 0x30000U) == usb(v), "C06" UNCHECKED);
		uint32 chip = word(saved, CHIP1);
		for (unsigned j = 0; j < PART_COUNT(pins); j++) {
			const unsigned *m = pins[j];
			uint32 mux = word(saved, MUX + 4 * m[0]);
			PART_CHECK((((mux >> (4 * m[1])) & 15U) == m[2]) == selected(f->words, j), "PWM" UNCHECKED);
		}
		PART_CHECK(!((chip ^ R(f, CHIP1)) & 0x1000U), "PWM" UNCHECKED);
	} else if (f->config == SYS1 || f->config == OLD_SYS1) {
		uint32 v = word(saved, 0);
		PART_CHECK((v & 0x8000U) == ready(v), "C06" UNCHECKED);
		PART_CHECK(!((word(saved, 8) ^ R(f, 8)) & 0x40000000U), "Y23" UNCHECKED);
	}
}

/* F01 to F28. The other window in F06, F10, F14, F15 and F21 is exercised with its own instance too. */
#define W(r, v) {0, {WRITE, r, v}, 0, NULL}
#define O(r, v, out) {0, {WRITE, r, v}, 0, out}
#define GET(r, v) {0, {READ, r, 0}, v, NULL}
#define E(op, a, b, v) {0, {op, a, b}, v, NULL}
#define Z E(RESET, 0, 0, 0)
#define KEYS W(0x38, FIRST), W(0x3c, SECOND)
#define PINS W(0x12c, 0x20), W(0x134, 0x22), W(0x124, 0x40000004), W(0x128, 0x20000000)
#define CAL W(0, 0x37), W(0, 0x2037), W(0, 0x37), GET(0, 0x37), W(0, 0x2037), GET(0, 0xa037)

static const PartStep f01[] = {GET(0, 0x44825a00), GET(0x128, 0), GET(0xa0c, 0), GET(0x80c, 0xa00),
	GET(0x818, 0x1e03), GET(0x830, 0x1e03), GET(0x860, 0x1e03), GET(0x300, 0x1ff101), GET(0x40, 0), GET(0x60, 0)};
static const PartStep f02[] = {W(0xa0c, 3), W(0xa44, 2), W(GO, 0), GET(0x80c, 0xa00), GET(0x844, 0xa00),
	W(GO, 2), GET(0x80c, 0xa00), GET(0x844, 0xa00), W(GO, 1), GET(0x80c, 0x1e03), GET(0x844, 0xe02), GET(0x128, 0)};
static const PartStep f03[] = {W(0x300, 1), W(0xa10, 1), W(0xa1c, 2), W(GO, 1), GET(0x300, 0xf101), GET(0x810, 0x1a01),
	GET(0x81c, 0x1e03), GET(0x200, 0x301), GET(0x400, 0), W(0xa10, 3), GET(0x810, 0x1a01)};
static const PartStep f04[] = {GET(0, 0x44813c00), GET(0x100, 0xb2), GET(0x11c, 0x8001), GET(0x13c, 4),
	GET(0x14c, 3), W(0x13c, 0), GET(0x13c, 4)};
static const PartStep f04_1[] = {GET(0, 0x44814400), GET(0x100, 0xb2), GET(0x11c, 1), GET(0x13c, 4),
	GET(0x14c, 0), W(0x13c, 0), GET(0x13c, 4)};
static const PartStep f05[] = {W(0x11c, 0x8003), GET(0x11c, 0x8003), GET(0x144, 2), GET(0x150, 0), W(CMD, 1),
	GET(0x144, 0), GET(0x150, 2), GET(CMD, 1), W(CMD, 0), GET(CMD, 0)};
static const PartStep f06[] = {E(LOCK, 0x17c, 0x10, 0), W(0x110, 9), GET(0x110, 0x13), E(LOCK, 0x17c, 0, 0),
	W(0x110, 9), GET(0x110, 9)};
static const PartStep f06_1[] = {E(LOCK, 0x17c, 0x10, 0), W(0x110, 9), GET(0x110, 9), E(LOCK, 0x17c, 0, 0), GET(0x110, 9)};
static const PartStep f06_sys[] = {W(0x38, 0), W(0x17c, 0x10), GET(0x17c, 0x10), W(0x17c, 0), GET(0x17c, 0)};
static const PartStep f07[] = {W(0xe8, 0x5a69), GET(0xe8, 0x1000c), W(0xe8, 0x10000), GET(0xe8, 0x10003),
	E(WARM, 0, 0, 0), GET(0xe4, 2), GET(0x100, 0xb0)};
static const PartStep f08[] = {W(0xe8, 0x5a69), O(0xe8, 0, "d1"), GET(0xe4, 4)};
static const PartStep f09[] = {GET(0x20, 0), GET(0x24, 1), W(0x3c, SECOND), GET(0x3c, SECOND), W(0x12c, 0x22),
	GET(0x12c, 0), KEYS, GET(0x38, FIRST), GET(0x3c, SECOND), W(0x12c, 0x22), GET(0x12c, 0x22), W(0x3c, 0),
	GET(0x3c, 0), W(0x12c, 0), GET(0x12c, 0x22)};
static const PartStep f10_psc[] = {W(0xa44, 3), W(GO, 1), GET(0x844, 0x1e03)};
static const PartStep f10[] = {O(0x12c, 0x20, "b3"), O(0x134, 0x22, "b5 b7"), O(0x124, 0x40000004, "b11 b13"),
	O(0x128, 0x20000000, "b9"), O(CHIP1, 0x401000, "t1 e33"), O(CHIP1, 0, "t0 e32")};
static const PartStep f11[] = {CAL};
static const PartStep f12[] = {W(0xe0, 3), W(0xe8, 3), W(0xec, 1), GET(0xe4, 2), W(0xe4, 2), GET(0xe4, 0),
	W(0x174, 5), W(0x178, 1), O(0x18c, 0xff01, "m1"), GET(0xe0, 3), GET(0xe4, 0), GET(0xe8, 3), GET(0xec, 1),
	GET(0x174, 5), GET(0x178, 1), GET(0x18c, 0)};
static const PartStep f13[] = {W(0, UINT32_MAX), GET(0, 0x4e840102), GET(0x24, 4), GET(0x18, 0x1b7d102f)};
static const PartStep f13_1[] = {W(4, 0xf30), GET(4, 0xf30), W(4, UINT32_MAX), GET(4, 0xf30)};
static const PartStep f14[] = {E(LOCK, 0x188, 0xff20, 0), W(0x110, 7), GET(0x110, 0x13), E(LOCK, 0x188, 0xff00, 0),
	W(0x110, 7), GET(0x110, 7)};
static const PartStep f14_sys[] = {W(0x188, 0xff20), GET(0x188, 0xff20), W(0x188, 0xff00), GET(0x188, 0xff00)};
static const PartStep f15[] = {W(0xa0c, 3), W(GO, 1), GET(0x80c, 0x1e03)};
static const PartStep f15_0[] = {GET(0x80c, 0xa00)};
static const PartStep f16[] = {W(0xa7c, 2), W(GO, 1), GET(0x87c, 0x1e03), W(GO, 2), GET(0x87c, 0xe02)};
static const PartStep f17[] = {O(0xa38, 3, "a1"), GET(0x838, 0x1f03), W(GO, 1), GET(0x838, 0x1e03)};
static const PartStep f18[] = {E(BYTE, 1, 0, 0x5a), E(PUT_BYTE, 0xa11, 0xff, 0), GET(0xa10, 3), GET(0xffc, 0),
	E(HALF, 3, 0, -1), E(THREE, 0, 0, -1), E(READ, 0x1000, 0, -1), E(NULL_READ, 0, 0, -1), E(PUT_HALF, 3, 1, -1)};
static const PartStep f18_sys[] = {W(0xfc, 5), GET(0xfc, 0)};
static const PartStep f19[] = {W(0x118, 0), GET(0x150, 0x7f), GET(0x144, 0), W(0x11c, 0x8002), W(0x11c, 0x8000),
	GET(0x144, 2), W(CMD, 1), GET(0x144, 0), GET(0x150, 0x7e), O(0x110, 9, "w1"), O(0x110, 9, ""), Z, O(0x110, 9, "")};
static const PartStep f20[] = {GET(0x40, 1), GET(0x110, 0x44442222), GET(0x114, 0x44440000), GET(0x118, 0x54604404),
	GET(0x170, UINT32_MAX), GET(0x184, 0xef00), GET(0x188, 0xff00), GET(0x18c, 0), W(0x184, 0), GET(0x184, 0x20000),
	W(0x38, 0x20), GET(0x38, 0), O(0x40, 1, "a0"), GET(0x40, 1)};
static const PartStep f20_1[] = {GET(0x18, UINT32_MAX)};
static const PartStep f21[] = {W(0x38, FIRST), W(0x3c, 0), W(0x3c, SECOND), W(0x12c, 2), GET(0x12c, 0),
	KEYS, W(0x12c, 2), GET(0x12c, 2)};
static const PartStep f21_1[] = {W(4, 0x10), GET(4, 0), E(KEY, 0x38, FIRST, 0), E(KEY, 0x3c, SECOND, 0),
	W(4, 0x10), GET(4, 0x10)};
static const PartStep f22[] = {CAL, W(0, 0x20b7), GET(0, 0xa0b7), W(0, 0x20f7), GET(0, 0x20f7)};
static const PartStep f23[] = {W(0xe0, 1), W(0xe0, 2), W(0xe8, 1), W(0xe8, 2), GET(0xe0, 3), GET(0xe4, 3),
	W(0xec, 1), GET(0xe4, 2), W(0xe4, 2), GET(0xe4, 0)};
static const PartStep f24[] = {GET(0xe4, 1), GET(0xe8, 0x10003), W(0x110, 9), E(WARM, 0, 0, 0), GET(0xe4, 2),
	GET(0x110, 9), GET(0x100, 0xb0)};
static const PartStep f25[] = {PINS, W(CHIP1, 0x401000), W(CHIP1, 0), O(CHIP1, 0x400000, "e33"),
	O(CHIP1, 0x400000, ""), O(0x134, 0, "b4 b6"), E(WAVE, 1, 0, 0), E(APWM, 1, 0, 0), E(WAVE, 1, 0, 1)};
static const PartStep f26[] = {W(0xa0c, 3), W(GO, 1), W(0xa0c, 2), W(GO, 1), E(RISE, 0, 0, 0)};
static const PartStep f27[] = {W(0x18, 0), GET(0x18, 0xfffffffe)};
static const PartStep f28[] = {W(0xe8, 1), GET(0xe8, 0x10003), W(0xe8, 0x5a69), GET(0xe8, 0x1000c),
	W(0xe8, 0x15a69), GET(0xe8, 0x10003)};
static const PartStep sleep_status[] = {W(8, 0x4000ffff), GET(8, 0xffff)};

static const PartScript scripts[] = {
	PART_SLOW_SCRIPT("F01", PSC1, f01), PART_SCRIPT("F02", PSC1, f02), PART_SCRIPT("F03", PSC0, f03),
	PART_SLOW_SCRIPT("F04, PLL0", PLL0, f04), PART_SLOW_SCRIPT("F04, PLL1", PLL1, f04_1), PART_SCRIPT("F05", PLL1, f05),
	PART_SLOW_SCRIPT("F06, PLL0", PLL0, f06), PART_SLOW_SCRIPT("F06, PLL1", PLL1, f06_1), PART_SCRIPT("F06, SYS0", SYS0, f06_sys),
	PART_SCRIPT("F07", PLL0, f07), PART_SLOW_SCRIPT("F08", PLL0, f08), PART_SCRIPT("F09", PROTECTED, f09),
	PART_SLOW_SCRIPT("F10, PSC1", PSC1, f10_psc), PART_SLOW_SCRIPT("F10", SYS0, f10), PART_SLOW_SCRIPT("F11", SYS1, f11),
	PART_SLOW_SCRIPT("F12", SYS0, f12), PART_SLOW_SCRIPT("F13", SYS0, f13), PART_SLOW_SCRIPT("F13, SYS1", SYS1, f13_1),
	PART_SLOW_SCRIPT("F14", PLL1, f14), PART_SLOW_SCRIPT("F14, SYS0", SYS0, f14_sys), PART_SLOW_SCRIPT("F15, PSC0", PSC0, f15_0),
	PART_SLOW_SCRIPT("F15, PSC1", PSC1, f15), PART_SLOW_SCRIPT("F16", PSC1, f16), PART_SCRIPT("F17", PSC0, f17),
	PART_SLOW_SCRIPT("F18", PSC0, f18), PART_SLOW_SCRIPT("F18, SYS0", SYS0, f18_sys), PART_SCRIPT("F19", PLL0, f19),
	PART_SLOW_SCRIPT("F20", SYS0, f20), PART_SLOW_SCRIPT("F20, SYS1", SYS1, f20_1), PART_SLOW_SCRIPT("F21", PROTECTED, f21),
	PART_SLOW_SCRIPT("F21, SYS1", OLD_SYS1, f21_1), PART_SLOW_SCRIPT("F22", SYS1, f22), PART_SLOW_SCRIPT("F23", SYS0, f23),
	PART_SLOW_SCRIPT("F24", PLL0, f24), PART_SLOW_SCRIPT("F25", SYS0, f25), PART_SLOW_SCRIPT("F26", PSC1, f26),
	PART_SLOW_SCRIPT("F27", SYS1, f27), PART_SLOW_SCRIPT("F28", PLL0, f28), PART_SLOW_SCRIPT("N15", SYS1, sleep_status)
};

/* S01 to S12 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->config == PSC1 && R(f, 0xa0c) == 3 && R(f, 0xa44) == 2 && !f->state[3] && !f->state[17])
AT(s02, f->config == PSC0 && R(f, 0x300) == 1 && f->state[4] == 1 && f->state[7] == 2)
AT(s03_before, f->config == PLL1 && R(f, 0x11c) == 0x8003 && f->change == 2 && !f->on)
AT(s03_after, f->config == PLL1 && R(f, 0x11c) == 0x8003 && !f->change && f->on == 2)
AT(s04, f->config == SYS0 && (R(f, 0x17c) & 0x10))
AT(s05, f->config == PLL0 && R(f, 0xe8) == 0x5a69)
AT(s06_first, f->config == PROTECTED && f->first_key && !f->unlocked)
AT(s06_open, f->config == PROTECTED && f->unlocked)
AT(s07, f->config == SYS0 && f->drive[0].gate && f->drive[1].gate && f->drive[0].selected == 2 &&
	f->drive[1].selected == 3 && f->drive[2].selected && f->drive[3].selected && f->drive[4].selected)
AT(s08_clear, f->config == SYS1 && R(f, 0) == 0x37 && last->op == WRITE)
AT(s08_set, f->config == SYS1 && R(f, 0) == 0xa037 && last->op == WRITE)
AT(s09, f->config == SYS0 && R(f, 0xe0) == 3 && R(f, 0xe4) == 2 && R(f, 0xe8) == 3 && R(f, 0xec) == 1 &&
	R(f, 0x174) == 5 && R(f, 0x178) == 1 && R(f, 0x18c) == 0xff01)
AT(s10, f->config == PSC0 && R(f, 0xa38) == 3 && f->local)
AT(s11_before, f->config == PLL0 && R(f, 0x118) == 0 && R(f, 0x11c) == 0x8000 && f->on == 0x7f && f->change == 2)
AT(s11_warned, f->config == PLL0 && f->warned && R(f, 0x110) == 9 && f->on == 0x7e)
AT(s12_wrong, f->config == PROTECTED && R(f, 0x38) == FIRST && !R(f, 0x3c) && !f->unlocked && !f->first_key)
AT(s12_alone, f->config == PROTECTED && R(f, 0x38) == FIRST && R(f, 0x3c) == SECOND && !f->unlocked && !f->first_key)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03, before", s03_before}, {"S03, after", s03_after}, {"S04", s04}, {"S05", s05},
	{"S06, first", s06_first}, {"S06, open", s06_open}, {"S07", s07}, {"S08, clear", s08_clear}, {"S08, set", s08_set},
	{"S09", s09}, {"S10", s10}, {"S11, before", s11_before}, {"S11, warning", s11_warned},
	{"S12, wrong", s12_wrong}, {"S12, alone", s12_alone}
};

#define BUG(n) {#n, "hakoniwalab/athrill-device#305"}
static const PartKnown known[] = {
	BUG(N1), BUG(N2), BUG(N3), BUG(N4), BUG(N5), BUG(N6), BUG(N7), BUG(N8), BUG(N9), BUG(N10), BUG(N11), BUG(N12),
	BUG(N13), BUG(N14), BUG(N15)
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(psc, PSC(f))
WHEN(psc0, f->config == PSC0)
WHEN(pll0, f->config == PLL0)
WHEN(pll1, f->config == PLL1)
WHEN(warning, f->warned)
WHEN(plain, f->config == SYS0)
WHEN(locked, f->config == PROTECTED && !R(f, 0x38))
WHEN(first_key, f->config == PROTECTED && f->first_key && !R(f, 0x3c))
WHEN(open, f->config == PROTECTED && f->unlocked)
WHEN(sys1_node, f->config == SYS1)
WHEN(free_pin, f->config == SYS0 && !selected(f->words, 0))
WHEN(stopped, f->config == SYS0 && !(R(f, CHIP1) & 0x1000U))

static const PartBad bad[] = {
	{"range" UNCHECKED, "registers[640]", UINT32_MAX, psc},
	{"C01" UNCHECKED, "registers[512]", UINT32_MAX, psc},
	{"C01" UNCHECKED, "registers[526]", 0x1f02, psc0},
	{"C02" UNCHECKED, "registers[79]", 0, pll0},
	{"C02" UNCHECKED, "registers[83]", 4, pll1},
	{"C02" UNCHECKED, "registers[84]", UINT32_MAX, pll0},
	{"C03" UNCHECKED, "registers[81]", 8, pll1},
	{"C03" UNCHECKED, "warned", 0, warning},
	{"C04" UNCHECKED, "registers[14]", FIRST, plain},
	{"C04" UNCHECKED, "first_key", 1, locked},
	{"C04" UNCHECKED, "first_key", 0, first_key},
	{"C04" UNCHECKED, "unlocked", 1, first_key},
	{"C05" UNCHECKED, "registers[15]", 0, open},
	{"C05" UNCHECKED, "registers[14]", 0, open},
	{"C06" UNCHECKED, "registers[97]", UINT32_MAX, plain},
	{"C06" UNCHECKED, "registers[0]", UINT32_MAX, sys1_node},
	{"Y23" UNCHECKED, "registers[2]", 0x4000ffff, sys1_node},
	{"PWM" UNCHECKED, "registers[75]", 2, free_pin},
	{"PWM" UNCHECKED, "registers[96]", 0x1000, stopped}
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned psc_regs[] = {0, 0x40, 0x60, GO, GO, GO, 0x128, 0x200, 0x204, 0x300, 0x304, 0x400, 0x404, 0xa38};
	static const unsigned pll_regs[] = {0, 0xe4, 0xe8, 0xe8, 0x100, 0x110, 0x118, 0x11c, 0x120, 0x128, CMD, CMD, 0x13c,
		0x140, 0x144, 0x148, 0x14c, 0x150, 0x168};
	static const unsigned sys_regs[] = {0, 0x18, 0x20, 0x24, 0x38, 0x3c, 0x40, 0xe0, 0xe4, 0xe8, 0xec, 0x124, 0x128, 0x12c,
		0x134, 0x174, 0x178, 0x17c, CHIP1, 0x184, 0x188, 0x18c};
	static const uint32 values[] = {0, 1, 2, 3, UINT32_MAX, 0x8000, 0x8001, 0x8003, 0x5a69, 0x10000, 0x401000, 0x400000,
		0x20, 0x22, 0x40000004, 0x20000000, 0x37, 0x2037, 0x20f7};
	static const unsigned ops[] = {READ, READ, WRITE, WRITE, WRITE, BYTE, HALF, PUT_BYTE, PUT_HALF, THREE, NULL_READ};
	const F *f = context;
	static const PartEvent setup[][13] = {
		[PSC0] = {{WRITE, 0xa38, 3}, {WRITE, 0x300, 1}, {WRITE, 0xa10, 1}, {WRITE, 0xa1c, 2}, {WRITE, GO, 1}, {WRITE, GO, 0}},
		[PSC1] = {{WRITE, 0xa0c, 3}, {WRITE, 0xa44, 2}, {WRITE, GO, 3}, {READ, 0x80c, 0}, {READ, 0x844, 0}},
		[PLL0] = {{WRITE, 0xe8, 0x5a69}, {WRITE, 0x118, 0}, {WRITE, 0x11c, 0x8000}, {WRITE, CMD, 1}, {WRITE, 0x110, 9},
			{WARM, 0, 0}, {WRITE, 0x13c, 0}},
		[PLL1] = {{WRITE, 0x11c, 0x8003}, {WRITE, CMD, 1}, {READ, 0x150, 0}, {LOCK, 0x188, 0xff20}, {WRITE, 0x110, 7}},
		[SYS0] = {{WRITE, 0x17c, 0x10}, {WRITE, 0x12c, 0x20}, {WRITE, 0x134, 0x22}, {WRITE, 0x124, 0x40000004},
			{WRITE, 0x128, 0x20000000}, {WRITE, CHIP1, 0x401000}, {WRITE, 0xe0, 3}, {WRITE, 0xe8, 3},
			{WRITE, 0xec, 1}, {WRITE, 0xe4, 2}, {WRITE, 0x174, 5}, {WRITE, 0x178, 1}, {WRITE, 0x18c, 0xff01}},
		[PROTECTED] = {{WRITE, 0x38, FIRST}, {WRITE, 0x3c, 0}, {WRITE, 0x3c, SECOND}, {WRITE, 0x38, FIRST},
			{WRITE, 0x3c, SECOND}, {WRITE, 0x12c, 2}},
		[SYS1] = {{WRITE, 0, 0x37}, {WRITE, 0, 0x2037}, {READ, 0, 0}, {WRITE, 8, 0x4000ffff}},
		[OLD_SYS1] = {{WRITE, 4, 0x10}, {READ, 4, 0}}
	};
	if (f->step == 0U) {
		return (PartEvent){SCAN, part_random(random, WORDS), 0};
	}
	if (f->step == 1U) {
		return (PartEvent){f->config == SYS0 ? WRITE : HALF, f->config == SYS0 ? 0x38 : 3, 0};
	}
	unsigned step = f->step - 2U;
	if (step < PART_COUNT(setup[0]) && setup[f->config][step].op) {
		return setup[f->config][step];
	}
	unsigned kind = part_random(random, 100);
	if (kind < 4U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind < 8U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 12U && PLL(f)) {
		return (PartEvent){WARM, 0, 0};
	}
	if (kind < 25U && f->config == PROTECTED) {
		return (PartEvent){WRITE, 0x38, FIRST};
	}
	if (kind < 39U && f->config == PROTECTED) {
		return (PartEvent){WRITE, 0x3c, SECOND};
	}
	unsigned r = PSC(f) ? PART_PICK(random, psc_regs) : PLL(f) ? PART_PICK(random, pll_regs) :
		f->p.unit ? 4 * part_random(random, 9) : PART_PICK(random, sys_regs);
	if (PSC(f) && kind < 55U) {
		r = (kind < 30U ? MS : MD) + 4 * part_random(random, SLOTS(f));
	}
	if (kind > 94U) {
		r = part_random(random, 0x1004);
	}
	unsigned op = PART_PICK(random, ops);
	uint32 v = part_random(random, 3) ? PART_PICK(random, values) : part_random(random, UINT32_MAX);
	if (r == 0x38 || r == 0x3c) {
		v = r == 0x38 ? FIRST : SECOND;
	}
	if (size(op) < 4U) {
		r += part_random(random, 4);
	}
	return (PartEvent){op, r, v};
}

/* A whole board, and the individual words of the long arrays. */
static uint32 read_word(World *w, unsigned r)
{
	uint64 v = 0;
	if (model->mmio->read(w->control, w->p.base + r, 4, &v)) {
		part_fail("read %x", r);
	}
	return (uint32)v;
}

static void set_word(World *w, unsigned r, uint32 v)
{
	if (model->mmio->write(w->control, w->p.base + r, 4, v)) {
		part_fail("write %x", r);
	}
}

static void expect(World *w, unsigned r, uint32 v)
{
	uint32 actual = read_word(w, r);
	if (actual != v) {
		part_fail("%s %x gives %x, expected %x", w->p.name, r, actual, v);
	}
}

static World *reload(World *w, unsigned config)
{
	PartX *saved = part_save(w);
	World *copy = open_world(config, TRUE);
	carry(w, copy);
	part_load(copy, saved);
	part_free(saved);
	close_world(w);
	return copy;
}

/* Change one word from reset. Read the two states on either side of the write. */
static void changed(World *w, unsigned config, unsigned r, uint32 v)
{
	PartX *before = part_save(w);
	set_word(w, r, v);
	World *copy = open_world(config, TRUE);
	PartX *saved = part_save(w);
	carry(w, copy);
	part_load(copy, saved);
	uint32 after = read_word(copy, r);
	if (after == word(before, r) || after != read_word(w, r) || after != word(saved, r)) {
		part_fail("state of %s %x", w->p.name, r);
	}
	part_free(before);
	part_free(saved);
	close_world(copy);
}

static void modules(unsigned config)
{
	static const uint32 enabled[] = {0x5cd0, 0xff001040};
	World *w = open_world(config, FALSE);
	unsigned count = config == PSC0 ? 16U : 32U;
	for (unsigned n = 0; n < count; n++) {
		unsigned r = MD + 4 * n;
		changed(w, config, r, enabled[config] & (1U << n) ? 1U : 3U);
	}
	changed(w, config, 0x300, 1);
	changed(w, config, 0x304, 1);
	set_word(w, GO, 1);
	World *copy = reload(w, config);
	for (unsigned n = 0; n < count; n++) {
		unsigned r = MS + 4 * n;
		if (n == 31U) {
			expect(copy, r, 0x1e03);
			set_word(copy, GO, 2);
			copy = reload(copy, config);
		}
		expect(copy, r, enabled[config] & (1U << n) ? 0x1a01 : 0x1e03);
	}
	close_world(copy);
}

static void clocks(unsigned config)
{
	World *w = open_world(config, FALSE);
	unsigned count = config == PLL0 ? 7U : 3U;
	for (size_t i = 0; i < PART_COUNT(pll); i++) {
		unsigned r = pll[i].r;
		if (r != CMD && !(config == PLL1 && (r == 0x114 || r >= 0x160))) {
			changed(w, config, r, read_word(w, r) ^ 1U);
		}
	}
	set_word(w, CMD, 1);
	for (unsigned n = 0; n < count; n++) {
		unsigned r = dividers[n];
		uint32 old = read_word(w, r);
		set_word(w, r, old ^ 1U);
		set_word(w, r, old);
		w = reload(w, config);
		expect(w, 0x144, 1U << n);
		set_word(w, CMD, 1);
		expect(w, 0x144, 0);
	}
	for (unsigned n = 0; n < count; n++) {
		for (unsigned j = 0; j < count; j++) {
			set_word(w, dividers[j], j == n ? 0x8000 : 0);
		}
		set_word(w, CMD, 1);
		w = reload(w, config);
		expect(w, 0x150, 1U << n);
	}
	if (config == PLL0) {
		if (model->reset(w->control)) {
			part_fail("PLL reset");
		}
		PartX *x = part_save(w);
		if (!part_value(x, "warned")) {
			part_fail("lost the fixed clock warning");
		}
		part_free(x);
	}
	close_world(w);
}

static void together(std_bool protected)
{
	unsigned configs[] = {PSC0, PSC1, PLL0, PLL1, protected ? PROTECTED : SYS0, protected ? OLD_SYS1 : SYS1};
	World *board[6];
	for (unsigned i = 0; i < PART_COUNT(board); i++) {
		board[i] = open_world(configs[i], FALSE);
	}
	World *sys = board[SYS0];
	if (protected) {
		set_word(board[SYS1], 4, 0x10);
		expect(board[SYS1], 4, 0x10);
		set_word(sys, 0x38, FIRST);
		set_word(sys, 0x3c, SECOND);
	}
	set_word(board[PSC1], 0xa44, 3);
	set_word(board[PSC1], GO, 1);
	set_word(board[PSC1], 0xa0c, 3);
	set_word(board[PSC0], 0xa38, 3);
	set_word(sys, 0x17c, 0x10);
	set_word(sys, 0x188, 0xff20);
	set_word(board[PLL0], 0x110, 9);
	set_word(board[PLL1], 0x110, 7);
	set_word(sys, 0x12c, 0x20);
	set_word(sys, 0x134, 0x22);
	set_word(sys, 0x124, 0x40000004);
	set_word(sys, 0x128, 0x20000000);
	set_word(sys, CHIP1, 0x401000);
	set_word(board[SYS1], 0, 0x2037);
	PartX *saved[6];
	for (unsigned i = 0; i < PART_COUNT(board); i++) {
		saved[i] = part_save(board[i]);
	}
	for (unsigned i = 0; i < PART_COUNT(board); i++) {
		World *copy = open_world(configs[i], TRUE);
		carry(board[i], copy);
		part_load(copy, saved[i]);
		part_free(saved[i]);
		close_world(board[i]);
		board[i] = copy;
	}
	sys = board[SYS0];
	static const unsigned choices[] = {6, 7, 5, 5, 5};
	for (unsigned i = 0; i < 5U; i++) {
		if (bits(&sys->pwm[i].drive) != choices[i] || sys->pwm[i].calls != 6 || sys->pwm[i].commits != (i < 2U ? 2U : 1U)) {
			part_fail("S07 PWM %u", i);
		}
	}
	expect(board[PSC0], 0x838, 0x1f03);
	expect(board[PSC0], 0x80c, 0xa00);
	expect(board[PSC1], 0x844, 0x1e03);
	expect(board[PSC1], 0x80c, 0xa00);
	set_word(board[PSC1], GO, 1);
	expect(board[PSC1], 0x80c, 0x1e03);
	expect(board[PLL0], 0x110, 9);
	expect(board[PLL1], 0x110, 7);
	expect(sys, 0x17c, 0x10);
	expect(sys, 0x188, 0xff20);
	expect(board[SYS1], 0, 0xa037);
	set_word(sys, CHIP1, 0);
	set_word(sys, CHIP1, 0x400000);
	set_word(sys, CHIP1, 0x400000);
	set_word(sys, 0x134, 0);
	if (sys->pwm[0].drive.gate || sys->pwm[1].drive.gate || sys->pwm[1].drive.selected ||
		sys->pwm[3].calls != 9 || sys->pwm[3].commits != 1 || !sys->pwm[3].drive.selected) {
		part_fail("F25 PWM");
	}
	for (unsigned i = 0; i < PART_COUNT(board); i++) {
		close_world(board[i]);
	}
}

static void more(void)
{
	together(FALSE);
	together(TRUE);
	modules(PSC0);
	modules(PSC1);
	clocks(PLL0);
	clocks(PLL1);
	for (unsigned config = SYS0; config <= SYS1; config++) {
		World *w = open_world(config, FALSE);
		unsigned first = config == SYS0 ? 0xe0 : 0;
		unsigned last = config == SYS0 ? 0x18c : 0x18;
		for (unsigned r = first; r <= last; r += 4) {
			changed(w, config, r, read_word(w, r) ^ 1U);
		}
		close_world(w);
	}
	/* The accesses after a restore, including the rest of the 1000h window. */
	for (unsigned config = 0; config < CONFIG_COUNT; config++) {
		World *w = open_world(config, FALSE);
		if (config == PROTECTED) {
			set_word(w, 0x38, FIRST);
			set_word(w, 0x3c, SECOND);
		}
		w = reload(w, config);
		for (unsigned r = 0; r < 0x1000; r += 4) {
			(void)read_word(w, r);
		}
		if (config <= PSC1) {
			set_word(w, GO, 3);
		} else if (config <= PLL1) {
			for (unsigned n = 0; n < (config == PLL0 ? 7U : 3U); n++) {
				set_word(w, dividers[n], UINT32_MAX);
			}
			set_word(w, CMD, 1);
		} else if (config == SYS0 || config == PROTECTED) {
			set_word(w, 0x12c, 2);
			set_word(w, CHIP1, 0x1000);
		}
		close_world(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 2, 4};
	static const char *const each[] = {"registers", NULL};
	/* The long sweeps in more() compare the rest. Keep the named examples for the full omission runs. */
	static const char *checks[WORDS + 1];
	static char names[WORDS][24];
	unsigned count = 0;
	for (unsigned i = 0; i < WORDS; i++) {
		unsigned r = 4 * i;
		if (r == 0 || r == 0x38 || r == 0x3c || r == 0xe8 || r == 0x11c || r == 0x144 || r == 0x150 ||
			r == 0x17c || r == 0x300 || r == 0x810 || r == 0x838 || r == 0xa0c) {
			continue;
		}
		snprintf(names[i], sizeof(names[i]), "registers[%u]", i);
		checks[count++] = names[i];
	}
	PartCheck check = {
		.name = "am1808-control", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .checks = checks, .more = more, .runs = 8, .steps = 16, .broken = 200
	};
	return part_check_main(&check, argc, argv);
}
