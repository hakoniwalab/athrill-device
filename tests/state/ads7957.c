/* ads7957.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "spi_bus.h"

#include <stdlib.h>
#include <string.h>

enum { SELECT, BYTE, RELEASE, RESET, VOLTAGE, PINS, PICK, LIMIT };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16 };
enum { M = 1, A1, A2 };
enum { NONE, MASK, ALARM, RESTART = ALARM + 4 };
enum { QFN, TSSOP, EV3 };
enum { REF = 2048000, CHANNELS = 16 };

typedef struct {
	uint32 voltage[CHANNELS];
	unsigned pins;
	std_bool gaps;
} P;

static P parameters(unsigned config)
{
	P p = { .pins = config == TSSOP ? 15U : 1U, .gaps = config == EV3 };
	for (unsigned i = 0; i < CHANNELS; i++) {
		p.voltage[i] = (i + 1U) * 128000U;
	}
	return p;
}

static std_bool missing(const P *p, unsigned c)
{
	return p->gaps && (c == 2U || c == 15U);
}

/* The model and its bus */

typedef struct {
	P p;
	void *adc;
	SpiBus bus;
	AthrillDeviceNode node;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_ads7957_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	(void)context;
	if (index != 0U || strcmp(name, "athrill,vref-microvolt") != 0) {
		return -1;
	}
	*value = REF;
	return 0;
}

static sint32 analog_input(void *context, uint32 channel, uint32 *voltage)
{
	World *w = world_of(context);
	if (channel >= CHANNELS || w->p.voltage[channel] == UINT32_MAX) {
		return -1;
	}
	*voltage = w->p.voltage[channel];
	return 0;
}

static sint32 get_channel(void *context, uint32 index, uint32 *channel, const AthrillDeviceAnalogInputOps **ops,
	void **child)
{
	static const AthrillDeviceAnalogInputOps input = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(input), analog_input
	};
	World *w = world_of(context);
	if (index >= CHANNELS) {
		return 1;
	}
	std_bool gap = missing(&w->p, index);
	*channel = gap ? 0U : index;
	*ops = gap ? NULL : &input;
	*child = gap ? NULL : w;
	return 0;
}

static sint32 get_spi(void *context, uint32 index, const AthrillDeviceSpiPeripheralOps **ops, void **child)
{
	World *w = world_of(context);
	if (index != 3U) {
		return -1;
	}
	*ops = model->spi;
	*child = w->adc;
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	part_touch();
	(void)context;
	(void)name;
	(void)index;
	(void)line;
	return -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_analog_channel = get_channel, .get_spi_peripheral = get_spi, .get_gpio = get_gpio
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->node = (AthrillDeviceNode){ .path = "/adc", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {NULL, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->adc) != 0 || model->connect(w->adc, &connect) != 0 || model->reset(w->adc) != 0 ||
			spi_bus_connect_master(&w->bus, &connect) != 0) {
		part_fail("the model does not start");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	spi_bus_destroy(&w->bus);
	model->destroy(w->adc);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->adc; }

static void no_edge(void *chip, std_bool selected)
{
	(void)chip;
	(void)selected;
}

static void carry(void *from, void *to)
{
	World *old = from, *w = to;
	w->p = old->p;
	if (old->bus.chips[0].selected) {
		/* The bus is already selected. Restoring it must not sample again. */
		AthrillDeviceSpiPeripheralOps silent = *model->spi;
		silent.set_chip_select = no_edge;
		w->bus.chips[0].ops = &silent;
		spi_bus_select(&w->bus, 0, 0);
		w->bus.chips[0].ops = model->spi;
	}
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	switch (e->op) {
	case SELECT:
	case RELEASE:
		spi_bus_select(&w->bus, e->op == SELECT ? 0U : 8U, clock);
		break;
	case BYTE:
		return spi_bus_exchange_at(&w->bus, (uint8)e->a, clock);
	case RESET:
		model->reset(w->adc);
		break;
	case VOLTAGE:
		w->p.voltage[e->a] = (uint32)e->b;
		break;
	default:
		break;
	}
	return 0;
}

/* F, line by line */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(C01) X(C02) X(C03) X(C04) X(C05) X(C06) X(C07) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(B10) X(B11) X(B12) X(B13) X(B14) \
	X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(D09) X(D10) X(D11) X(D12) X(D13) \
	X(D14) X(D15) X(D16) X(D17) X(D18) X(D19) X(K01) X(K02) X(K03) X(K04) X(K05) X(K06)
PART_LINES(LINES);

typedef struct {
	uint16 set, io, roles, low[CHANNELS], high[CHANNELS], reply;
	uint8 mode, top, mux, pick, span, ctl, program, drive, alarm;
	/* The alarm sequence in F still has moments when the chip ignores it. */
	uint8 group;
	std_bool down;
	int head;
	/* The bus, pins and the sample at CS fall */
	P p;
	unsigned known, pins, channel, code, range;
	uint8 low_byte;
	std_bool selected, extra, valid, first;
} F;

static void Z(F *f)
{
	L(Z01); f->mode = M; f->mux = f->pick = f->span = f->ctl = 0;
	L(Z02); f->set = 0xffff; f->top = 15; f->program = NONE;
	L(Z03); f->io = f->roles = f->drive = f->alarm = f->group = 0;
	for (unsigned c = 0; c < CHANNELS; c++) {
		f->low[c] = 0;
		f->high[c] = 1023;
	}
	L(Z04); f->down = FALSE; f->head = -1;
	if (!f->selected) {
		f->reply = 0;
	}
	f->first = TRUE;
	f->valid = FALSE;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .p = parameters(config) };
	Z(f);
}

static unsigned step(const F *f, unsigned c, unsigned mode)
{
	if (mode == A2) {
		return c >= f->top ? 0U : c + 1U;
	}
	if (mode == A1) {
		for (unsigned i = 1; i <= CHANNELS; i++) {
			unsigned next = (c + i) % CHANNELS;
			if (f->set & (1U << next)) {
				return next;
			}
		}
	}
	return c;
}

static unsigned first_channel(const F *f, unsigned mode)
{
	return mode == A2 ? 0U : mode == A1 && f->set ? step(f, 15, A1) : f->mux;
}

static unsigned alarms(const F *f)
{
	return f->roles & 16U ? 1U : (f->roles >> 5) & 3U;
}

static unsigned outputs(const F *f)
{
	unsigned special = alarms(f) | ((f->io >> 5) & 12U);
	return f->io & ~special & f->p.pins;
}

static std_bool pd(const F *f)
{
	return (f->io & 0x100U) && !(f->pins & 8U);
}

static void levels(uint8 *old, unsigned next)
{
	unsigned changed = *old ^ next;
	*old = (uint8)next;
	for (unsigned i = 0; i < 4; i++) {
		if (changed & (1U << i)) {
			part_output('g', 2U * i + ((next >> i) & 1U));
		}
	}
}

static void C(F *f)
{
	if (f->known & N5) {
		L(K01);
	}
	if (f->program == RESTART) {
		L(C01); Z(f);
	}
	std_bool waking = f->down && !(f->ctl & 0x20U) && !pd(f) && !(f->known & N3);
	if (waking) {
		L(C02); f->down = FALSE;
	}
	L(C03);
	f->head = -1;
	f->extra = FALSE;
	f->valid = !f->first && !waking && !f->down;
	f->first = FALSE;
	if (f->down) {
		f->reply = 0;
		return;
	}
	L(C04);
	f->channel = f->mux;
	uint32 v = f->p.voltage[f->mux];
	if (missing(&f->p, f->mux) || v == UINT32_MAX) {
		v = 0;
	}
	uint64 k = 1024ULL * v / (REF * (1U + f->span));
	f->code = k > 1023U ? 1023U : (unsigned)k;
	L(C05);
	unsigned out = outputs(f);
	if (!(f->known & N5)) {
		levels(&f->drive, f->ctl & out);
	}
	L(C06);
	unsigned tag = f->mux;
	if (f->known & N5) {
		L(K02);
	}
	if (f->ctl & 16U) {
		unsigned input = f->pins & f->p.pins & ~(out | alarms(f));
		unsigned absent = f->ctl & f->io & ~f->p.pins & 15U;
		tag = f->known & N5 ? f->ctl & f->io & 15U : f->drive | f->alarm | input | absent;
	}
	f->reply = (uint16)((tag << 12) | (f->code << 2));
	if (f->ctl & 32U) {
		L(C07);
	}
}

static void D(F *f, uint16 d)
{
	unsigned op = d >> 12;
	L(D01); f->pick = step(f, f->mux, f->mode);
	if (f->program == MASK) {
		L(D02); f->set = d; f->program = NONE;
		if (f->known & N1) {
			L(K04); f->pick = first_channel(f, f->mode);
		} else if (f->mode == A1) {
			L(D03); f->pick = step(f, f->mux, A1);
		} else {
			L(D04);
		}
		return;
	}
	if (f->group) {
		L(D05);
		unsigned c = 4U * (f->group - ALARM) + (d >> 14);
		L(D06);
		(d & 0x2000U ? f->high : f->low)[c] = d & 0x3ffU;
		L(D07);
		if (d & 0x1000U) {
			f->group = NONE;
		}
		if (!(f->known & N2)) {
			return;
		}
	}
	if (op == 0U) {
		L(D08);
	} else if (op == 8U) {
		L(D09); f->program = MASK;
	} else if (op == 9U) {
		L(D10); f->top = (d >> 6) & 15U;
		if (f->known & N1) {
			L(K04); f->pick = first_channel(f, f->mode);
		} else if (f->mode == A2) {
			f->pick = 0;
		}
	} else if (op == 4U) {
		f->program = NONE;
		if (d & 0x200U) {
			L(D11); f->program = RESTART;
		} else {
			L(D12); f->roles = f->io = d & 0x1ffU;
			f->drive &= outputs(f);
			f->alarm &= alarms(f);
		}
		if (f->known & N5) {
			L(K05); f->io = d & 15U;
		}
	} else if (op >= 12U) {
		L(D13);
		if (!f->group) {
			f->group = (uint8)(ALARM + op - 12U);
		}
		if (f->known & N2) {
			L(K06);
		}
	} else if (op <= A2) {
		L(D14);
		if (d & 0x800U) {
			L(D15);
			unsigned keep = f->p.pins & ~outputs(f);
			if (f->known & N4) {
				L(K06); keep = 0;
			}
			f->ctl = (uint8)((f->ctl & keep) | (d & 0x7fU & ~keep));
		}
		if (op == M) {
			L(D16); f->pick = (d >> 7) & 15U;
		} else if (op != f->mode || (d & 0xc00U) == 0xc00U) {
			L(D17); f->pick = first_channel(f, op);
		}
		L(D18); f->mode = (uint8)op;
	} else {
		L(D19);
	}
}

static unsigned B(F *f, uint8 b)
{
	if (!f->selected) {
		L(B01); return 0xff;
	}
	if (f->known & N5) {
		L(K03);
	}
	if (f->head < 0) {
		if (f->extra) {
			L(B12);
		}
		L(B02); f->head = b;
		L(B03); f->range = ((f->io & 0x80U) ? f->pins & 4U : f->ctl & 64U) != 0U;
		L(B04); return f->reply >> 8;
	}
	L(B05);
	uint16 d = (uint16)(f->head << 8 | b);
	f->head = -1;
	L(B06);
	if (f->known & N5) {
		f->alarm = 0;
	} else {
		levels(&f->alarm, 0);
	}
	if (f->valid) {
		L(B07);
		std_bool high = f->code > f->high[f->channel], low = f->code < f->low[f->channel];
		unsigned bits = (f->roles & 16U) ? high || low : high | (unsigned)low << 1;
		if (f->known & N5) {
			f->alarm = bits & alarms(f);
		} else {
			levels(&f->alarm, bits & alarms(f));
		}
	}
	L(B08);
	L(B09); unsigned result = f->reply & 255U;
	L(B10); f->down = (f->ctl & 32U) || pd(f);
	L(B11); f->mux = f->pick; f->span = (uint8)f->range;
	D(f, d);
	f->extra = TRUE;
	return result;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	f->known = known;
	switch (e->op) {
	case SELECT:
		if (!f->selected) {
			f->selected = TRUE;
			C(f);
		}
		break;
	case BYTE:
		f->low_byte = (uint8)e->b;
		return B(f, (uint8)e->a);
	case RELEASE:
		if (f->selected) {
			L(B14); f->selected = FALSE; f->head = -1; f->reply = 0;
		}
		break;
	case RESET:
		Z(f);
		break;
	case VOLTAGE:
		f->p.voltage[e->a] = (uint32)e->b;
		break;
	case PINS:
		f->pins = (unsigned)e->a;
		if (pd(f)) {
			L(B13); f->down = TRUE;
		}
		break;
	/* Only the specification has limits. Read them in the first pass of a script. */
	case PICK:
		return known ? 0 : f->pick;
	case LIMIT:
		return known ? 0 : (e->b ? f->high : f->low)[e->a];
	}
	return 0;
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	(void)clock;
	PART_CHECK(V("mode") >= M && V("mode") <= A2 && V("last") < CHANNELS, "range");
	PART_CHECK(!V("second_byte") || f->selected, "C01");
	PART_CHECK(!(V("command") & 0xffU) && !(V("reply") & 3U), "C02");
	PART_CHECK(V("mode") != A1 || !V("enabled") || (V("enabled") & (1U << V("channel"))), "C03");
	PART_CHECK(V("mode") != A2 || V("channel") <= V("last"), "C03");
	PART_CHECK(V("sampled") < CHANNELS && (V("sampled_range") == 0U || V("sampled_range") == 64U), "C04");
	PART_CHECK(!V("program_mask") || !V("reset_pending"), "C05");
	PART_CHECK(V("asleep") <= 1U, "C06");
	PART_CHECK(V("control") <= 0x7fU && V("direction") <= 15U, "C07");
	PART_CHECK(!f->drive && !(f->alarm & ~alarms(f)), "C08");
#undef V
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	if (f->head >= 0) {
		part_x(to, "command", (unsigned)f->head << 8);
	} else {
		part_x_any(to, "command");
	}
	if (f->selected) {
		part_x(to, "reply", f->reply);
	} else {
		part_x_any(to, "reply");
	}
	part_x(to, "enabled", f->set);
	part_x(to, "mode", f->mode);
	part_x(to, "last", f->top);
	part_x(to, "control", f->ctl);
	part_x(to, "direction", f->io);
	part_x(to, "channel", f->pick);
	part_x(to, "sampled", f->mux);
	part_x(to, "sampled_range", f->span << 6);
	part_x(to, "program_mask", f->program == MASK);
	part_x(to, "reset_pending", f->program == RESTART);
	part_x(to, "asleep", f->down);
	part_x(to, "second_byte", f->head >= 0);
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint16 words[] = {0, 0, 0, 0xfff, 0x1a00, 0x1b80, 0x1c80, 0x1840, 0x1800, 0x1811, 0x1820,
		0x2000, 0x2800, 0x2c00, 0x3000, 0x3800, 0x3c00, 0x8000, 0x9080, 0x9040, 0x400e, 0x400f, 0x401e,
		0x4200, 0x5000, 0xc000, 0xe000, 0x2080, 0x1040};
	static const uint16 masks[] = {0, 0x64, 0x84, 0xffff, 0x8000, 4};
	static const uint32 volts[] = {0, 126000, 258000, 642000, 1026000, REF, REF * 2U, UINT32_MAX};
	const F *f = context;
	unsigned kind = part_random(random, 100);
	if (kind < 4U) {
		unsigned channel = part_random(random, CHANNELS);
		return (PartEvent){VOLTAGE, channel, PART_PICK(random, volts)};
	}
	if (kind < 7U && f->p.pins == 15U) {
		return (PartEvent){PINS, part_random(random, 16), 0};
	}
	if (kind == 7U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (!f->selected) {
		if (f->mux == 4U && f->pick == 7U && f->p.voltage[4] != 642000U) {
			return (PartEvent){VOLTAGE, 4, 642000};
		}
		if (f->p.pins == 15U && f->io == 1 && f->ctl == 0x11 && !(f->pins & 4U)) {
			return (PartEvent){PINS, 4, 0};
		}
		return (PartEvent){kind < 12U ? BYTE : SELECT, 0, 0};
	}
	if (kind < 14U || (f->extra && f->head < 0 && kind < 90U)) {
		return (PartEvent){RELEASE, 0, 0};
	}
	if (f->head >= 0) {
		return (PartEvent){BYTE, f->low_byte, 0};
	}
	uint16 d = f->program == MASK ? PART_PICK(random, masks) : PART_PICK(random, words);
	if ((d >> 12) == 4U && f->p.pins == 15U) {
		d = (uint16)(0x4000U | part_random(random, 512));
	}
	if (part_random(random, 4) == 0U) {
		d = (uint16)part_random(random, 65536);
	}
	if (f->group == ALARM + 2 && f->high[10] != 0x123) {
		d = 0xa123;
	} else if (f->group == ALARM && f->high[0] == 1023) {
		d = 0x2080;
	} else if (f->group == ALARM && !f->low[0]) {
		d = 0x1040;
	} else if (f->mux == 4 && f->pick == 7 && f->code == 321) {
		d = 0x1c80;
	} else if (f->pick == 4 && f->mode == M && f->program == NONE) {
		d = 0x1b80;
	} else if (f->p.pins == 15U && f->io == 1 && f->ctl != 0x11 && f->program == NONE) {
		d = 0x1811;
	}
	return (PartEvent){BYTE, d >> 8, d & 255U};
}

/* F01 to F20. The first result after reset or waking is invalid. */

#define S {0, {SELECT, 0, 0}, 0, ""}
#define E {0, {RELEASE, 0, 0}, 0, ""}
#define Z_ {0, {RESET, 0, 0}, 0, ""}
#define B_(b, v, out) {0, {BYTE, b, 0}, v, out}
#define H(d, v) B_((d) >> 8, (v) >> 8, "")
#define T(d, v, out) B_((d) & 255, (v) & 255, out)
#define W(d, v) S, H(d, v), T(d, v, ""), E
#define INVALID(d) S, B_((d) >> 8, PART_ANY, ""), B_((d) & 255, PART_ANY, ""), E
#define V(c, v) {0, {VOLTAGE, c, v}, 0, ""}
#define PIN(v) {0, {PINS, v, 0}, 0, ""}
#define CH(c) {0, {PICK, 0, 0}, c, ""}
#define LO(c, v) {0, {LIMIT, c, 0}, v, ""}
#define HI(c, v) {0, {LIMIT, c, 1}, v, ""}
#define SCAN INVALID(0x8000), W(0x64, 0x0100), W(0x2800, 0x0100), W(0, 0x0100)
#define ALARMS INVALID(0x401e), W(0xc000, 0x0100), W(0x2080, 0x0100), W(0x1040, 0x0100), HI(0, 128), LO(0, 64)
#define TEST(k, out) V(0, (k) * 2000U), S, H(0, (k) << 2), T(0, (k) << 2, out), E

static const PartStep f01[] = {Z_, INVALID(0x1a00), W(0x1b80, 0x0100), W(0x1c80, 0x4500), W(0, 0x7800), W(0, 0x9a00)};
static const PartStep f02[] = {INVALID(0), V(0, 1026000), S, B_(0, 8, ""), V(0, 0), B_(0, 4, ""), E, W(0, 0)};
static const PartStep f03[] = {INVALID(0x1840), W(0x1080, 0x0100), W(0xfff, 0x0080), W(0, 0x1100)};
static const PartStep f04[] = {SCAN, W(0, 0x2300), W(0, 0x5600), W(0, 0x6700), W(0, 0x2300)};
static const PartStep f05[] = {SCAN, W(0x8000, 0x2300), W(0x84, 0x5600), W(0x2c00, 0x6700), W(0, 0x7800), W(0, 0x2300)};
static const PartStep f06[] = {INVALID(0x9080), W(0x3800, 0x0100), W(0, 0x0100), W(0, 0x0100), W(0, 0x1200),
	W(0x9040, 0x2300), W(0, 0x0100), W(0, 0x0100), W(0, 0x1200), W(0, 0x0100)};
static const PartStep f07[] = {INVALID(0x4001), W(0x1811, 0x0100), PIN(4), {0, {SELECT, 0, 0}, 0, "g1"},
	PIN(0), H(0, 0x5100), T(0, 0x5100, ""), E};
static const PartStep f08[] = {ALARMS, TEST(129, "g1"), TEST(128, "g0"), TEST(64, ""), TEST(63, "g1"), TEST(64, "g0")};
static const PartStep f09[] = {INVALID(0xe000), W(0xa123, 0x0100), W(0xd045, 0x0100), HI(10, 0x123), LO(11, 0x45),
	W(0x1000, 0x0100)};
static const PartStep f10[] = {ALARMS, TEST(129, "g1"), TEST(128, "g0"), TEST(64, ""), TEST(63, "g1"), V(0, 128000),
	S, H(0x8000, 0x0100), T(0x8000, 0x0100, "g0"), E, W(0x64, 0x0100), W(0x2800, 0x0100), W(0, 0x0100),
	W(0, 0x2300), W(0, 0x5600), W(0, 0x6700), W(0, 0x2300), W(0x4200, 0x5600), INVALID(0), W(0, 0x0100),
	HI(0, 1023), LO(0, 0)};
static const PartStep f11[] = {INVALID(0x1820), W(0, 0x0100), W(0x1800, 0), INVALID(0), W(0, 0x0100)};
static const PartStep f11_pd[] = {PIN(8), INVALID(0x4100), PIN(0), W(0, 0), PIN(8), INVALID(0), W(0, 0x0100)};
static const PartStep f12[] = {B_(0, 0xff, ""), INVALID(0), S, H(0x1a00, 0x0100), T(0x1a00, 0x0100, ""),
	H(0x1b80, 0x0100), T(0x1b80, 0x0100, ""), E, S, B_(0x1c, 0x45, ""), E, W(0, 0x4500), W(0, 0x7800)};
#define SCALE(full, step) V(0, 0), W(0, 0), V(0, (full) / 2), W(0, 0x0800), V(0, (full) / 2 - (step)), W(0, 0x07fc), \
	V(0, (full) - (step)), W(0, 0x0ffc), V(0, full), W(0, 0x0ffc)
static const PartStep f13[] = {INVALID(0), SCALE(REF, 2000), W(0x1840, 0xffc), W(0, 0xffc), SCALE(2 * REF, 4000)};
static const PartStep f14[] = {INVALID(0x4080), PIN(12), W(0, 0x0100), PIN(8), W(0, 0x0080), W(0, 0x0100)};
static const PartStep f15[] = {SCAN, W(0, 0x2300), W(0x1000, 0x5600), W(0x2000, 0x6700), W(0, 0x0100), W(0, 0x2300)};
static const PartStep f16[] = {INVALID(0x90c0), W(0x3000, 0x0100), W(0, 0x0100), CH(1), W(0x8000, 0x0100), CH(2),
	W(4, 0x1200), CH(3), W(0x5000, 0x2300), CH(0)};
static const PartStep f16_a1[] = {INVALID(0x8000), W(0x64, 0x0100), W(0x2000, 0x0100), CH(2), W(0x9080, 0x0100), CH(5)};
static const PartStep f17[] = {INVALID(0x400f), W(0x181f, 0x0100), {0, {SELECT, 0, 0}, 0, "g1"}, H(0, 0xf100),
	T(0, 0xf100, ""), E};
static const PartStep f17_input[] = {INVALID(0x400e), W(0x1811, 0x0100), W(0x400f, 0x0100), W(0, 0x0100)};
static const PartStep f18[] = {INVALID(0x1100), W(0x1780, 0x0100), W(0x1180, 0x2000), V(3, UINT32_MAX), W(0, 0xf000),
	W(0, 0x3000)};
static const PartStep f18_empty[] = {INVALID(0x1200), W(0x8000, 0x0100), W(0, 0x4500), W(0x2000, 0x4500), CH(4),
	W(0, 0x4500), CH(4)};
static const PartStep f19[] = {INVALID(0xc000), W(0x2080, 0x0100), W(0x1180, 0x0100), HI(0, 128), LO(0, 384),
	W(0, 0x0100), W(0, 0x0100)};
static const PartStep f20[] = {INVALID(0x1a00), W(0, 0x0100), S, B_(0x1c, 0x45, ""), Z_, B_(0, 0x45, ""),
	B_(0, 0, ""), E, INVALID(0), W(0, 0x0100)};

static const PartStep pipeline[] = {INVALID(0x1b80), W(0x1a00, 0x0100), W(0x1b80, 0x7800), V(4, 642000),
	W(0x1c80, 0x4504), W(0, 0x7800), W(0, 0x9a00)};
static const PartStep span[] = {INVALID(0x1840), W(0, 0x0100), W(0x1800, 0x0080), W(0, 0x0080), W(0, 0x0100)};

/* Auto-2 through all channels, and on from 15 to 0 */
#define NEXT4 INVALID(0), INVALID(0), INVALID(0), INVALID(0)
static const PartStep all_channels[] = {INVALID(0x93c0), INVALID(0x3800), NEXT4, NEXT4, NEXT4, NEXT4, NEXT4, W(0, 0x3400)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", QFN, f01), PART_SCRIPT("F02", QFN, f02), PART_SCRIPT("F03", QFN, f03), PART_SCRIPT("F04", QFN, f04),
	PART_SCRIPT("F05", QFN, f05), PART_SCRIPT("F06", QFN, f06), PART_SCRIPT("F07", TSSOP, f07), PART_SCRIPT("F08", QFN, f08),
	PART_SCRIPT("F09", QFN, f09), PART_SCRIPT("F10", QFN, f10), PART_SCRIPT("F11", QFN, f11), PART_SCRIPT("F11, PD", TSSOP, f11_pd),
	PART_SCRIPT("F12", QFN, f12), PART_SCRIPT("F13", QFN, f13), PART_SCRIPT("F14", TSSOP, f14), PART_SCRIPT("F15", QFN, f15),
	PART_SCRIPT("F16", QFN, f16), PART_SCRIPT("F16, A1", QFN, f16_a1), PART_SCRIPT("F17", QFN, f17),
	PART_SCRIPT("F17, input", QFN, f17_input), PART_SCRIPT("F18", EV3, f18), PART_SCRIPT("F18, empty", QFN, f18_empty),
	PART_SCRIPT("F19", QFN, f19), PART_SCRIPT("F20", QFN, f20), PART_SCRIPT("S01, S03", QFN, pipeline), PART_SCRIPT("S07", QFN, span),
	PART_SCRIPT("Auto-2, 16 channels", QFN, all_channels)
};

/* S01 to S12 */

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, !f->selected && f->mux == 7 && f->pick == 4 && !f->span)
AT(s02, last->op == SELECT && f->p.pins == 15U && f->io == 1 && f->ctl == 0x11 && (f->pins & 4U))
AT(s03, f->mux == 4 && f->pick == 7 && f->code == 321 && f->head == 0x1c)
AT(s04, !f->selected && f->program == MASK)
AT(s05, !f->selected && f->group == ALARM + 2 && f->high[10] == 0x123)
AT(s06_before, !f->selected && f->mode == A2 && f->top == 2 && f->pick == 2)
AT(s06_after, !f->selected && f->mode == A2 && f->top == 1 && f->pick == 0 && f->mux == 1)
AT(s07_narrow, !f->selected && f->mux == 0 && !f->span && f->ctl == 64)
AT(s07_wide, !f->selected && f->mux == 0 && f->span && !f->ctl)
AT(s08, f->alarm != 0)
AT(s09, !f->selected && f->program == RESTART)
AT(s10_before, f->head == 0 && !f->down && f->ctl == 32)
AT(s10_after, !f->selected && f->down && f->ctl == 32)
AT(s11, f->selected && f->extra && f->head < 0 && f->pick == 4 && f->reply == 0x0100)
AT(s12, !f->selected && f->p.pins == 15U && f->io == 1 && f->ctl == 0x11)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06, before", s06_before},
	{"S06, after", s06_after}, {"S07, narrow", s07_narrow}, {"S07, wide", s07_wide}, {"S08", s08}, {"S09", s09},
	{"S10, before", s10_before}, {"S10, after", s10_after}, {"S11", s11}, {"S12", s12}
};

#define ISSUE "hakoniwalab/athrill-device#277"
static const PartKnown known[] = {
	{"N1", ISSUE}, {"N2", ISSUE}, {"N3", ISSUE}, {"N4", ISSUE}, {"N5", ISSUE}
};

/* What the conditions have to see */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(outside, !f->selected)
WHEN(head, f->head >= 0)
WHEN(list, f->mode == A1 && f->set && !(f->set & 1U))
WHEN(limit, f->mode == A2 && f->top < 15)
WHEN(mask, f->program == MASK)
WHEN(reset_due, f->program == RESTART)
WHEN(end, f->mode == A2 && f->top == 15 && f->pick == 15)
WHEN(always, f != NULL)

static const PartBad bad[] = {
	{"C01", "second_byte", 1, outside},
	{"C02", "reply", 1, head},
	{"C02", "command", 0x101, head},
	{"C03", "channel", 0, list},
	{"C03", "channel", 15, limit},
	{"C04", "sampled_range", 1, always},
	{"C05", "reset_pending", 1, mask},
	{"C05", "program_mask", 1, reset_due},
	{"C06", "asleep", 2, always},
	{"C07", "control", 128, always},
	{"C07", "direction", 16, always},
	{"range", "mode", 0, always},
	{"range", "last", 16, end}
};

#define NO_HARM "no harm: such bits are not used, and another mode does not scan. It could go"
static const PartNeedless needless[] = {
	{"limit mode", NO_HARM}, {"limit control", NO_HARM}, {"limit direction", NO_HARM}, {"limit sampled_range", NO_HARM}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 8, 16};
	static const PartCheck check = {
		.name = "ads7957", .configs = 3, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .runs = 48, .steps = 220
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
