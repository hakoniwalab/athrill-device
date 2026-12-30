/* docs/design/state/stm32-adc.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "battery_source.h"
#include "models.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* What the model says while it runs is an output too. */
static void note(FILE *to, const char *format, const char *path, ...);
#define fprintf note
#include "../../src/models/stm32_adc.c"
#undef fprintf

enum { TICK, RESET, READ, READ_NULL, WRITE, MOTORS };
enum { F7_PINS, H7_PINS, F7_BATTERY, H7_BATTERY, H7_FIXED, CONFIG_COUNT };
enum { N1 = 1, BASE = 0x40012000, SLOTS = 256, NO_PIN = 99, MOTOR_COUNT = 16 };

typedef struct {
	std_bool h7, source;
	uint32 reference;	/* 0: not given */
	uint32 pins[5][2];
	uint32 pin_count;
	uint32 voltage[2], current[2];	/* channel and scale. A scale of 0: not given */
	uint32 bus, load;
} P;

#define PINS {{0, 825000}, {1, 1650000}, {2, 3300000}, {3, 1649999}
#define BATTERY 4000000, {{0, 1000000}}, 1, {2, 125000}, {3, 500000}, 16000000, 500000
static const P parameters[CONFIG_COUNT] = {
	{FALSE, FALSE, 0, PINS, {18, 2475000}}, 5, {NO_PIN, 0}, {NO_PIN, 0}, 0, 0},
	{TRUE, FALSE, 0, PINS, {19, 2475000}}, 5, {NO_PIN, 0}, {NO_PIN, 0}, 0, 0},
	{FALSE, TRUE, BATTERY},
	{TRUE, TRUE, BATTERY},
	{TRUE, FALSE, BATTERY}
};

/* What the motors say: how many there are, then volts, amperes and whether these are known */
typedef struct {
	unsigned count;
	struct { float32 volts, amperes; std_bool known; } motor[3];
} Motors;
static const Motors motor_sets[] = {
	{1, {{12, 0.25F, TRUE}}},
	{3, {{-1, 0.25F, TRUE}, {12, 9, FALSE}, {20, 1.25F, TRUE}}},
	{16, {{NAN, NAN, TRUE}, {8, 7, FALSE}, {0, -1, TRUE}}},
	{1, {{NAN, 0.0000006F, TRUE}}},
	{1, {{1e30F, 1e30F, TRUE}}},
	{1, {{8, -1e30F, TRUE}}},
	{0, {{0, 0, FALSE}}}
};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_adc_model;

typedef struct {
	P p;
	void *adc;
	const Motors *motors;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static void note(FILE *to, const char *format, const char *path, ...)
{
	(void)to;
	(void)path;
	part_output('m', strstr(format, "sequence") != NULL ? 0U : strstr(format, "continuous") != NULL ? 1U :
		strstr(format, "DMA") != NULL ? 2U : 9U);
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	part_touch();
	*address = BASE;
	*size = 0x400;
	return index == 0U ? 0 : -1;
}

static sint32 cells(const uint32 *from, uint32 count, uint32 index, uint32 *value)
{
	if (index >= count) {
		return -1;
	}
	*value = from[index];
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const P *p = &((World *)context)->p;
	const uint32 one = 1;
	part_touch();
	if (strcmp(name, "value-source") == 0) {
		return cells(&one, p->source, index, value);
	}
	if (strcmp(name, "athrill,adc-reference-microvolt") == 0) {
		return cells(&p->reference, p->reference != 0U, index, value);
	}
	if (strcmp(name, "athrill,bus-microvolt") == 0) {
		return cells(&p->bus, p->bus != 0U, index, value);
	}
	if (strcmp(name, "athrill,current-microamp") == 0) {
		return cells(&p->load, p->load != 0U, index, value);
	}
	if (strcmp(name, "athrill,adc-channel-microvolts") == 0) {
		return cells(p->pins[0], 2U * p->pin_count, index, value);
	}
	if (strcmp(name, "athrill,adc-battery-voltage-channel") == 0) {
		return cells(p->voltage, p->voltage[1] != 0U ? 2U : 0U, index, value);
	}
	if (strcmp(name, "athrill,adc-battery-current-channel") == 0) {
		return cells(p->current, p->current[1] != 0U ? 2U : 0U, index, value);
	}
	return -1;
}

static sint32 motor_status(void *context, uint32 index, AthrillDeviceMotorStatus *status)
{
	const Motors *m = ((World *)context)->motors;
	part_output('q', index);
	if (index >= m->count) {
		return -1;
	}
	if (index < PART_COUNT(m->motor)) {
		status->voltage_v = m->motor[index].volts;
		status->current_a = m->motor[index].amperes;
		status->has_current = m->motor[index].known;
	}
	return 0;
}

static sint32 get_motor_status(void *context, const char *name, const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	static const AthrillDeviceMotorStatusOps motor = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(motor), motor_status
	};
	(void)name;
	part_touch();
	*ops = &motor;
	*instance = context;
	return 0;
}

static World *create_world(const P *p, const char *compatible)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = *p;
	w->motors = &motor_sets[0];
	w->node = (AthrillDeviceNode){ .path = "/adc", .matched_compatible = compatible, .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){ .struct_size = sizeof(w->target) };
	w->resources = (AthrillDeviceResourceOps){ .struct_size = sizeof(w->resources), .get_motor_status = get_motor_status };
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	const P *p = &parameters[config];
	World *w = create_world(p, p->h7 ? "athrill,stm32h7-adc" : "athrill,stm32f7-adc");
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs args = {&w->resources, w};
	if (model->create(&create, &w->adc) != 0 || model->connect(w->adc, &args) != 0 || model->reset(w->adc) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->adc);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->adc; }

static void carry(void *from, void *to) { ((World *)to)->motors = ((World *)from)->motors; }

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 slot = 0;
	(void)clock;
	switch (e->op) {
	case TICK:
		if (model->tick != NULL) {
			part_fail("the part has a tick");
		}
		return 0;
	case RESET:
		return (uint64)(int64_t)model->reset(w->adc);
	case MOTORS:
		w->motors = &motor_sets[e->a];
		return 0;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->adc, BASE + offset_of(e), size_of(e), e->b);
	default:
		return model->mmio->read(w->adc, BASE + offset_of(e), size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(A07) X(A08) X(A09) \
	X(W01) X(W02) X(W03) X(W04) X(H01) X(H02) X(H03) X(H04) X(H05) X(H06) X(H07) X(H08) X(H09) X(M01) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(D01) X(D02) X(D03) X(D04) X(D05)
PART_LINES(LINES);

typedef struct {
	P p;
	uint32 word[SLOTS];	/* cr, flags and dr are at their places */
	std_bool warn[3];
	const Motors *motors;	/* P */
} F;

#define BITS(value, high, low) (((value) >> (low)) & (uint32)(((uint64)1 << ((high) - (low) + 1)) - 1U))

static uint32 count_of(const F *f) { return f->p.h7 ? 2U : 3U; }
static uint32 dr_at(const F *f) { return f->p.h7 ? 0x40U : 0x4cU; }

static void reset_words(F *f)
{
	L(Z01);
	memset(f->word, 0, sizeof(f->word));
	for (uint32 i = 0; i < count_of(f); i++) {
		uint32 *w = &f->word[64U * i];
		if (f->p.h7) {
			L(Z03);
			w[0x08 / 4] = 0x20000000;
			w[0x0c / 4] = 0x80000000;
			w[0x24 / 4] = w[0xb4 / 4] = w[0xbc / 4] = 0x03ffffff;
		} else {
			L(Z02);
			w[0x24 / 4] = 0xfff;
		}
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters[config];
	f->motors = &motor_sets[0];
	reset_words(f);
}

static int64_t micro(float32 x)
{
	const int64_t most = 542551296285;
	double u = (double)x * 1000000.0;
	return u > (double)most ? most : u < -(double)most ? -most : (int64_t)(u < 0 ? ceil(u - 0.5) : floor(u + 0.5));
}

static uint32 scaled(const F *f, int64_t x, uint32 scale)
{
	uint64 ref = f->p.reference;
	if (x <= 0) {
		return 0;
	}
	if ((uint64)x >= (ref * 1000000U + scale - 1U) / scale) {
		return (uint32)ref;
	}
	return (uint32)((uint64)x * scale / 1000000U);
}

static uint32 pin_voltage(const F *f, uint32 i, uint32 c, std_bool open)
{
	L(B01);
	const P *p = &f->p;
	if (i != 0U || !open) {
		return 0;
	}
	L(B02);
	for (uint32 k = 0; k < p->pin_count; k++) {
		if (p->pins[k][0] == c) {
			return p->pins[k][1];
		}
	}
	if (c != p->voltage[0] && c != p->current[0]) {
		return 0;
	}
	L(B03);
	int64_t volts = p->bus, load = p->load;
	std_bool first = TRUE;
	for (unsigned j = 0; p->source && j < MOTOR_COUNT; j++) {
		L(B04);
		part_output('q', j);
		if (j >= f->motors->count) {
			break;
		}
		if (j >= PART_COUNT(f->motors->motor)) {
			continue;
		}
		float32 v = f->motors->motor[j].volts, a = f->motors->motor[j].amperes;
		if (first && isfinite(v) && v > 0) {
			L(B05);
			volts = micro(v);
			first = FALSE;
		}
		if (f->motors->motor[j].known && isfinite(a)) {
			L(B06);
			load += micro(a);
		}
	}
	if (c == p->voltage[0]) {
		L(B07);
		return scaled(f, volts, p->voltage[1]);
	}
	L(B08);
	return scaled(f, load, p->current[1]);
}

static void messages(F *f, std_bool sequence, std_bool continuous, std_bool dma)
{
	const std_bool modes[] = {sequence, continuous, dma};
	L(M01);
	for (unsigned j = 0; j < 3U; j++) {
		if (modes[j] && !f->warn[j]) {
			part_output('m', j);
			f->warn[j] = TRUE;
		}
	}
}

static uint32 result_of(const F *f, uint32 u, uint32 n, uint32 shift)
{
	uint32 ref = f->p.reference != 0U ? f->p.reference : 3300000U;
	uint64 limit = (uint64)1 << n, code = u * limit / ref;
	return (uint32)(code < limit ? code : limit - 1U) << shift;
}

static void write_f7(F *f, uint32 i, uint32 v, uint32 bits)
{
	static const uint32 left[] = {4, 6, 8, 2};
	uint32 *w = &f->word[64U * i], *flags = &w[0];
	L(W01);
	w[2] = v & ~0x40400000U;
	L(W02);
	if (!(v & 1U) || !BITS(bits, 30, 30)) {
		return;
	}
	L(W03);
	std_bool watch = BITS(v, 10, 10) || BITS(v, 8, 8);
	messages(f, BITS(w[0x2c / 4], 23, 20) != 0U, BITS(v, 1, 1) != 0U, BITS(v, 8, 8) != 0U);
	if (watch && BITS(*flags, 5, 5)) {
		return;
	}
	L(W04);
	uint32 res = BITS(w[1], 25, 24);
	uint32 u = pin_voltage(f, i, BITS(w[0x34 / 4], 4, 0), TRUE);
	L(D01);
	std_bool lost = BITS(*flags, 1, 1) && watch;
	if (lost) {
		L(D02);
		*flags |= 1U << 5;
	} else {
		L(D03);
		w[0x4c / 4] = result_of(f, u, 12U - 2U * res, BITS(v, 11, 11) ? left[res] : 0U);
	}
	L(D04);
	*flags |= 1U << 1 | 1U << 4;
}

static void write_h7(F *f, uint32 i, uint32 v, uint32 bits)
{
	static const uint32 widths[] = {16, 14, 12, 10, 8, 14, 12, 8};
	uint32 *w = &f->word[64U * i], *flags = &w[0], *cr = &w[2], old = *cr;
	enum { ON = 1, OFF = 2, GO = 4, STOP = 16 };
	L(H01);
	*cr = (v & 0x7fc10300U) | (old & 5U);
	if (BITS(*cr, 29, 29)) {
		L(H02);
		*cr &= ~(1U << 28);
	}
	L(H03);
	if ((bits & OFF) && (old & ON)) {
		L(H04);
		*cr &= ~5U;
		return;
	}
	if ((bits & ON) && !(old & ON) && BITS(*cr, 28, 28)) {
		L(H05);
		*cr |= ON;
		*flags |= 1;
	}
	if (bits & STOP) {
		L(H06);
		*cr &= ~(uint32)GO;
		return;
	}
	L(H07);
	if (!(*cr & ON) || !(bits & GO) || (old & GO)) {
		return;
	}
	uint32 cfgr = w[3], c = BITS(w[0x30 / 4], 10, 6);
	if (BITS(cfgr, 11, 10)) {
		L(H08);
		*cr |= GO;
		return;
	}
	L(H09);
	messages(f, BITS(w[0x30 / 4], 3, 0) != 0U, BITS(cfgr, 13, 13) != 0U, BITS(cfgr, 1, 0) != 0U);
	uint32 u = pin_voltage(f, i, c, (w[0x1c / 4] >> c) & 1U);
	L(D01);
	std_bool lost = BITS(*flags, 2, 2) != 0U;
	if (lost) {
		L(D02);
		*flags |= 1U << 4;
	}
	if (!lost || BITS(cfgr, 12, 12)) {
		L(D03);
		w[0x40 / 4] = result_of(f, u, widths[BITS(cfgr, 4, 2)], BITS(w[4], 31, 28));
	}
	L(D04);
	*flags |= 1U << 2;
	L(D05);
	*flags |= 1U << 1 | 1U << 3;
	*cr |= BITS(cfgr, 13, 13) ? GO : 0U;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	switch (e->op) {
	case TICK:
		return 0;
	case RESET:
		reset_words(f);
		return 0;
	case MOTORS:
		f->motors = &motor_sets[e->a];
		return 0;
	default:
		break;
	}
	uint64 d = offset_of(e);
	uint32 size = size_of(e);
	L(A01);
	if (d >= 0x400U || (size != 1U && size != 2U && size != 4U) || (d & 3U) + size > 4U || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	uint32 i = (uint32)d >> 8, local = (uint32)d & 0xfcU, p = 8U * ((uint32)d & 3U);
	uint32 mask = (uint32)(((uint64)1 << (8U * size)) - 1U), m = mask << p, bits = ((uint32)e->b << p) & m;
	uint32 *word = &f->word[d / 4U], *flags = &f->word[64U * i];
	std_bool own = i < count_of(f);
	uint32 jdr = f->p.h7 ? 0x80U : 0x3cU;
	std_bool injected = own && local >= jdr && local < jdr + 16U && !(known & N1);
	std_bool common = i == 3U && (f->p.h7 ? local == 0x0cU || local == 0x10U : local == 0x08U);
	std_bool csr = i == 3U && local == 0U, dr = own && local == dr_at(f);
	if (e->op == READ) {
		uint32 value = *word;
		if (csr || common || injected) {
			L(A02);
			value = csr ? f->p.h7 ? f->word[0] | f->word[64] << 16 : f->word[0] | f->word[64] << 8 | f->word[128] << 16 : 0U;
		} else if (dr) {
			L(A03);
			*flags &= f->p.h7 ? ~4U : ~2U;
		} else {
			L(A04);
		}
		return (value >> p) & mask;
	}
	if (csr || common || dr || injected) {
		L(A05);
	} else if (own && local == 0U) {
		if (f->p.h7) {
			L(A07);
			*flags &= ~bits;
		} else {
			L(A06);
			*flags &= ~m | bits;
		}
	} else if (own && local == 8U) {
		L(A08);
		(f->p.h7 ? write_h7 : write_f7)(f, i, (*word & ~m) | bits, bits);
	} else {
		L(A09);
		*word = (*word & ~m) | bits;
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < SLOTS; i++) {
		part_x(to, "reg", f->word[i]);
	}
	part_x(to, "warned_sequence", f->warn[0]);
	part_x(to, "warned_continuous", f->warn[1]);
	part_x(to, "warned_dma", f->warn[2]);
}

static uint32 saved_at(const PartX *saved, uint32 offset)
{
	char name[16];
	(void)snprintf(name, sizeof(name), "reg[%u]", (unsigned)offset / 4U);
	return (uint32)part_value(saved, name);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	for (uint32 i = 0; i < count_of(f); i++) {
		uint32 flags = saved_at(saved, 0x100U * i), cr = saved_at(saved, 0x100U * i + 8U);
		PART_CHECK((flags & (f->p.h7 ? ~0x1fU : ~0x32U)) == 0U, "C01");
		PART_CHECK((cr & (f->p.h7 ? ~0x7fc10305U : 0x40400000U)) == 0U, "C01");
		if (f->p.h7) {
			PART_CHECK(!BITS(cr, 29, 29) || !BITS(cr, 28, 28), "C02");
			PART_CHECK(!BITS(cr, 2, 2) || BITS(cr, 0, 0), "C02");
		}
		if (i != 0U) {
			PART_CHECK(saved_at(saved, 0x100U * i + dr_at(f)) == 0U, "C03");
		}
	}
	PART_CHECK(saved_at(saved, 0x300) == 0U && saved_at(saved, f->p.h7 ? 0x30c : 0x308) == 0U, "C03");
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

enum { ISR = 0, CR = 8, CFGR = 0x0c, CFGR2 = 0x10, PCSEL = 0x1c, SQR1 = 0x30, DR = 0x40, ON = 0x10000001, GO = 0x10000005 };
enum { SR = 0, CR1 = 4, CR2 = 8, F7SQR1 = 0x2c, SQR3 = 0x34, F7DR = 0x4c, SW = 0x40000001, EOCS = 0x400, DMA = 0x100 };

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 odd_sizes[] = {1, 2, 1, 2, 0, 3, 8};
	static const uint32 odd[] = {0x3ff, 0x400, (uint32)-1};
	static const uint32 channels[] = {0, 1, 2, 3, 18, 19, 31};
	static const uint32 cr2[] = {SW, SW, SW | EOCS, SW | DMA, SW | EOCS, SW | 0x802, 1, 0, EOCS | 1};
	static const uint32 cr[] = {GO, GO, GO, GO, 0x10000011, 0x10000000, 0x10000003, 0x20000000, ON, 0x90000005};
	const F *f = context;
	uint32 kind = part_random(r, 100), i = part_random(r, 5) ? 0U : 0x100U * part_random(r, 3);
	if (kind == 0U) {
		return (PartEvent){part_random(r, 3) ? TICK : RESET, 0, 0};
	}
	if (kind < 6U) {
		return (PartEvent){MOTORS, part_random(r, PART_COUNT(motor_sets)), 0};
	}
	if (kind < 12U) {
		uint32 offset = part_random(r, 4) ? part_random(r, 0x400) : PART_PICK(r, odd);
		unsigned op = part_random(r, 3);
		uint32 size = PART_PICK(r, odd_sizes);
		return (PartEvent){op == 0U ? READ_NULL : op == 1U ? READ : WRITE, AT_SIZE(offset, size), part_random(r, UINT32_MAX)};
	}
	if (kind < 20U) {
		unsigned op = part_random(r, 2) ? READ : WRITE;
		uint32 offset = 4U * part_random(r, SLOTS);
		return (PartEvent){op, AT_SIZE(offset, 4), part_random(r, UINT32_MAX)};
	}
	if (kind < 30U) {
		return (PartEvent){READ, AT_SIZE(i + dr_at(f), 4), 0};
	}
	if (kind < 36U) {
		return (PartEvent){READ, AT_SIZE(part_random(r, 2) ? 0x300U : i, 4), 0};
	}
	if (kind < 42U) {
		return (PartEvent){WRITE, AT_SIZE(i, 4), part_random(r, 64)};
	}
	uint32 channel = PART_PICK(r, channels);
	if (!f->p.h7) {
		if (kind < 60U) {
			return (PartEvent){WRITE, AT_SIZE(i + SQR3, 4), channel};
		}
		if (kind < 68U) {
			return (PartEvent){WRITE, AT_SIZE(i + CR1, 4), part_random(r, 4) << 24};
		}
		if (kind < 71U) {
			return (PartEvent){WRITE, AT_SIZE(i + F7SQR1, 4), part_random(r, 2) << 20};
		}
		return (PartEvent){WRITE, AT_SIZE(i + CR2, 4), PART_PICK(r, cr2)};
	}
	if (kind < 55U) {
		return (PartEvent){WRITE, AT_SIZE(i + SQR1, 4), channel << 6 | (part_random(r, 8) == 0U)};
	}
	if (kind < 62U) {
		return (PartEvent){WRITE, AT_SIZE(i + PCSEL, 4), part_random(r, 4) ? UINT32_MAX : part_random(r, 16)};
	}
	if (kind < 70U) {
		return (PartEvent){WRITE, AT_SIZE(i + CFGR, 4), part_random(r, 2) ? part_random(r, 8) << 2 : part_random(r, 0x4000)};
	}
	if (kind < 73U) {
		return (PartEvent){WRITE, AT_SIZE(i + CFGR2, 4), part_random(r, 16) << 28};
	}
	return (PartEvent){WRITE, AT_SIZE(i + CR, 4), PART_PICK(r, cr)};
}

/* The table of the specification */

#define W(offset, value) {1, {WRITE, AT_SIZE(offset, 4), value}, 0, ""}
#define WT(offset, value, told) {1, {WRITE, AT_SIZE(offset, 4), value}, 0, told}
#define WS(offset, size, value) {1, {WRITE, AT_SIZE(offset, size), value}, 0, ""}
#define R(offset, value) {1, {READ, AT_SIZE(offset, 4), 0}, value, ""}
#define RS(offset, size, value) {1, {READ, AT_SIZE(offset, size), 0}, value, ""}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define DO_RESET {1, {RESET, 0, 0}, 0, ""}
#define SET_MOTORS(set) {0, {MOTORS, set, 0}, 0, ""}
#define SQ1(channel) W(SQR1, (channel) << 6)
#define H7_READY W(CR, ON), W(PCSEL, ~0U)

static const PartStep f01_f7[] = {
	W(0x0c, 5), W(0x24, 6), W(0x304, 7), W(CR2, SW), W(0x108, 1), DO_RESET, R(SR, 0), R(CR1, 0), R(CR2, 0), R(0x0c, 0), R(0x24, 0xfff),
	R(0x124, 0xfff), R(0x224, 0xfff), R(0x324, 0), R(0x304, 0), R(F7DR, 0), R(0x108, 0), {5, {TICK, 0, 0}, 0, ""}
};
static const PartStep f01_h7[] = {
	W(0x14, 5), W(0x24, 6), W(0x308, 7), DO_RESET, R(ISR, 0), R(CR, 0x20000000), R(CFGR, 0x80000000), R(0x14, 0), R(0x24, 0x03ffffff),
	R(0xb4, 0x03ffffff), R(0xbc, 0x03ffffff), R(0x108, 0x20000000), R(0x208, 0), R(0x308, 0)
};
static const PartStep f02[] = {
	W(0x20c, 0x12345678), WS(0x20d, 2, 0xabcd), WS(0x20f, 1, 0xef), R(0x20c, 0xefabcd78), RS(0x20d, 2, 0xabcd), RS(0x20f, 1, 0xef),
	BAD(WRITE, 0x20c, 0), BAD(READ, 0x20c, 3), BAD(WRITE, 0x20c, 8), BAD(WRITE, 0x20f, 2), BAD(READ, 0x3ff, 4), BAD(WRITE, -1, 1),
	BAD(READ, 0x400, 1), BAD(READ_NULL, 0x20c, 4), R(0x20c, 0xefabcd78)
};
static const PartStep f03[] = {
	W(CR2, 0x40000000), R(SR, 0), W(CR2, 0x00400001), R(SR, 0), R(CR2, 1), DO_RESET, W(CR2, SW | 0x30000000), R(SR, 0x12),
	R(CR2, 0x30000001), R(F7DR, 1024), R(SR, 0x10), DO_RESET, WT(CR2, ~0U, "m1 m2"), R(CR2, 0xbfbfffff)
};
static const PartStep f04[] = {
	W(CR, 0x30000001), R(CR, 0x20000000), W(CR, 1), R(CR, 0), W(CR, 0x10000006), R(CR, 0x10000000), W(CR, 0xdfc10300), R(CR, 0x5fc10300),
	R(ISR, 0), WS(CR, 1, 1), R(CR, 0x5fc10301), R(ISR, 1)
};
static const PartStep f05[] = {
	W(PCSEL, 1), W(CR, GO), R(ISR, 0x0f), R(CR, ON), W(ISR, 1), R(ISR, 0x0e), WS(CR, 1, 0), W(CR, ON), R(ISR, 0x0e), R(CR, ON), R(DR, 16384)
};
static const PartStep f06[] = {
	W(CR, ON), W(SQR1, 1), W(CFGR, 0x400), W(CR, GO), R(CR, GO), WS(CR, 1, 0), R(CR, GO), W(CFGR, 0), W(CR, GO), R(ISR, 1),
	W(CR, 0x10000011), R(CR, ON), W(CFGR, 0xc00), W(CR, GO), W(CR, 0x10000006), R(CR, 0x10000000), R(ISR, 1)
};
static const PartStep f07_f7[] = {
	W(F7SQR1, 1 << 20), W(SQR3, 0x20), WT(CR2, SW | 2, "m0 m1"), {100, {TICK, 0, 0}, 0, ""}, R(SR, 0x12), R(F7DR, 1024), R(SR, 0x10)
};
static const PartStep f07_h7[] = {
	H7_READY, W(SQR1, 1 << 12 | 1), W(CFGR, 0x2000), WT(CR, GO, "m0 m1"), {100, {TICK, 0, 0}, 0, ""}, R(ISR, 0x0f), R(DR, 16384),
	R(CR, GO), W(CR, GO), R(ISR, 0x0b), W(CR, 0x10000011), R(CR, ON), R(DR, 16384)
};
#define F08(mode, second) H7_READY, W(CFGR, mode), W(CR, GO), SQ1(1), W(CR, GO), R(ISR, 0x1f), W(DR, 5), RS(DR + 3, 1, 0), R(ISR, 0x1b), \
	R(DR, second), W(CR, GO), R(ISR, 0x1f), R(DR, 32768), R(ISR, 0x1b)
static const PartStep f08[] = {F08(0, 16384)};
static const PartStep f08_new[] = {F08(0x1000, 32768)};
#define F09(option, told, first, flags) WT(CR2, SW | (option), told), W(SQR3, 1), W(CR2, SW | (option)), R(SR, flags), \
	W(SR, 0x20), R(SR, (flags) & 0x20), W(CR2, SW | (option))
static const PartStep f09[] = {F09(0, "", 0, 0x12), R(SR, 0x12), R(F7DR, 2048)};
static const PartStep f09_eocs[] = {
	F09(EOCS, "", 0, 0x32), R(SR, 0x20), RS(F7DR, 2, 1024), W(CR2, SW), R(SR, 0x32), R(F7DR, 2048)
};
static const PartStep f09_dma[] = {F09(DMA, "m2", 0, 0x32), R(SR, 0x20), R(F7DR, 1024)};
static const PartStep f10_f7[] = {
	W(CR2, SW | EOCS), W(SR, 0xfd), W(SQR3, 1), W(CR2, SW | EOCS), R(SR, 0x12), WS(SR + 1, 1, 0), R(SR, 0x12), RS(F7DR + 1, 1, 8),
	R(SR, 0x10), RS(F7DR, 1, 0), RS(F7DR, 2, 2048), W(CR2, 1), WS(SR, 1, 0), R(SR, 0), R(F7DR, 2048)
};
static const PartStep f10_h7[] = {
	H7_READY, W(CR, GO), W(ISR, 4), SQ1(1), W(CR, GO), R(ISR, 0x0f), RS(DR + 1, 1, 128), R(ISR, 0x0b), RS(DR, 1, 0), R(DR, 32768),
	WS(ISR + 1, 1, 0xff), R(ISR, 0x0b), WS(ISR, 1, 0xff), R(ISR, 0)
};
static const PartStep f11_f7[] = {
	W(CR2, SW), W(0x108, SW), W(0x208, SW | EOCS), W(0x208, SW | EOCS), W(0x200, 0x20), R(0x300, 0x201212), R(0x14c, 0),
	R(0x300, 0x201012), W(0x300, 0), W(0x308, 5), R(0x308, 0), R(F7DR, 1024), R(0x300, 0x201010)
};
static const PartStep f11_h7[] = {
	H7_READY, W(0x108, ON), W(CR, GO), R(0x300, 0x1000f), W(0x30c, 5), W(0x310, 5), R(0x30c, 0), R(0x310, 0), W(0x300, ~0U), R(DR, 16384),
	R(0x300, 0x1000b), W(0x108, GO), R(0x300, 0xf000b), R(0x140, 0)
};
#define SWEEP(resolution, value) W(CFGR, (resolution) << 2), W(CR, GO), R(DR, value)
static const PartStep f12[] = {
	W(CR, ON), SQ1(19), W(CR, GO), R(DR, 0), W(PCSEL, 1 << 19), SWEEP(0, 49152), SWEEP(1, 12288), SWEEP(2, 3072), SWEEP(3, 768),
	SWEEP(4, 192), SWEEP(5, 12288), SWEEP(6, 3072), SWEEP(7, 192), W(CFGR2, 3U << 28), SWEEP(0, 393216), W(CFGR2, 15U << 28),
	SWEEP(0, 0x60000000)
};
#define SWEEP7(resolution, right, left) W(CR1, (resolution) << 24), W(CR2, SW), R(F7DR, right), W(CR2, SW | 0x800), R(F7DR, left)
static const PartStep f12_f7[] = {W(SQR3, 18), SWEEP7(0, 3072, 49152), SWEEP7(1, 768, 49152), SWEEP7(2, 192, 49152), SWEEP7(3, 48, 192)};
#define H7_VALUE(channel, value) SQ1(channel), W(CR, GO), R(DR, value)
static const PartStep f13[] = {
	H7_READY, H7_VALUE(3, 32767), H7_VALUE(1, 32768), H7_VALUE(2, 65535), H7_VALUE(5, 0), H7_VALUE(31, 0), W(0x108, ON), W(0x11c, ~0U),
	W(0x130, 1 << 6), W(0x108, GO), R(0x140, 0)
};
static const PartStep f14_fixed[] = {H7_READY, H7_VALUE(2, 32768), H7_VALUE(3, 4096), H7_VALUE(0, 16384)};
#define ASKS(channel, told, value) SQ1(channel), WT(CR, GO, told), R(DR, value)
#define ALL16 "q0 q1 q2 q3 q4 q5 q6 q7 q8 q9 q10 q11 q12 q13 q14 q15"
static const PartStep f14[] = {
	H7_READY, SET_MOTORS(1), ASKS(2, "q0 q1 q2 q3", 24576), ASKS(3, "q0 q1 q2 q3", 16384), SET_MOTORS(2), ASKS(2, ALL16, 16384),
	ASKS(3, ALL16, 0), W(PCSEL, 0), ASKS(2, "", 0), W(PCSEL, ~0U), SET_MOTORS(3), ASKS(2, "q0 q1", 32768), ASKS(3, "q0 q1", 4096),
	SET_MOTORS(4), ASKS(2, "q0 q1", 65535), ASKS(3, "q0 q1", 65535), SET_MOTORS(5), ASKS(3, "q0 q1", 0), SET_MOTORS(6),
	ASKS(2, "q0", 32768), ASKS(0, "", 16384)
};
static const PartStep f15[] = {
	W(SQR3, 2), WT(CR2, SW, "q0 q1"), SET_MOTORS(5), R(F7DR, 1536), WT(CR2, SW, "q0 q1"), R(F7DR, 1024), W(CR2, 1 | EOCS), SET_MOTORS(0),
	WT(CR2, SW | EOCS, "q0 q1"), W(SQR3, 3), WT(CR2, SW | EOCS, "q0 q1"), W(F7SQR1, 1 << 20), WT(CR2, SW | EOCS | DMA | 2, "m0 m1 m2"),
	R(SR, 0x32), R(F7DR, 1536)
};
static const PartStep f16_f7[] = {W(0x3c, 0x1234), R(0x3c, 0), W(0x48, 0x1234), R(0x48, 0), W(0x23c, 5), R(0x23c, 0), W(0x33c, 5), R(0x33c, 5)};
static const PartStep f16_h7[] = {W(0x80, 0x1234), R(0x80, 0), W(0x8c, 0x1234), R(0x8c, 0), W(0x18c, 5), R(0x18c, 0), W(0x280, 5), R(0x280, 5)};
static const PartStep f17[] = {
	W(PCSEL, 1), W(CR, 0x10000003), R(CR, ON), W(CR, 0x10000014), R(CR, ON), R(ISR, 1), W(CR, 0x10000004), R(ISR, 0x0f), W(CR, 0x20000001),
	R(CR, 0x20000001), W(CR, 0x20000006), R(CR, 0x20000000), R(DR, 16384), W(CR, ~0U), R(CR, 0x6fc10300)
};
static const PartStep f18[] = {
	W(F7SQR1, 1 << 20), W(CR2, 0x40000102), WT(CR2, SW | DMA | 2, "m0 m1 m2"), W(CR2, SW | DMA | 2), DO_RESET, W(F7SQR1, 1 << 20),
	W(CR2, SW | DMA | 2)
};
static const PartStep f18_h7[] = {
	H7_READY, W(SQR1, 1), WT(CR, GO, "m0"), W(SQR1, 0), W(CFGR, 1), WT(CR, GO, "m2"), W(CFGR, 0x2000), WT(CR, GO, "m1"), W(CR, 0x10000011),
	W(SQR1, 1), W(CFGR, 0x2003), W(CR, GO)
};
#define W1(i) {1, {WRITE, AT_SIZE(4 * (i), 4), 0x1000U + (i)}, 0, NULL}
#define R1(i) {1, {READ, AT_SIZE(4 * (i), 4), 0}, PART_ANY, ""}
#define FOUR(X, i) X(i), X((i) + 1), X((i) + 2), X((i) + 3)
#define SIXTEEN(X, i) FOUR(X, i), FOUR(X, (i) + 4), FOUR(X, (i) + 8), FOUR(X, (i) + 12)
#define ALL(X, i) SIXTEEN(X, i), SIXTEEN(X, (i) + 16), SIXTEEN(X, (i) + 32), SIXTEEN(X, (i) + 48)
static const PartStep f19[] = {ALL(W1, 0), ALL(W1, 64), ALL(W1, 128), ALL(W1, 192), ALL(R1, 0), ALL(R1, 64), ALL(R1, 128), ALL(R1, 192)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01 F7", F7_PINS, f01_f7), PART_SCRIPT("F01 H7", H7_PINS, f01_h7), PART_SCRIPT("F02 F7", F7_PINS, f02),
	PART_SCRIPT("F02 H7", H7_PINS, f02), PART_SCRIPT("F03", F7_PINS, f03), PART_SCRIPT("F04", H7_PINS, f04),
	PART_SCRIPT("F05", H7_PINS, f05), PART_SCRIPT("F06", H7_PINS, f06), PART_SCRIPT("F07 F7", F7_PINS, f07_f7),
	PART_SCRIPT("F07 H7", H7_PINS, f07_h7), PART_SCRIPT("F08", H7_PINS, f08), PART_SCRIPT("F08 OVRMOD", H7_PINS, f08_new),
	PART_SCRIPT("F09", F7_PINS, f09), PART_SCRIPT("F09 EOCS", F7_PINS, f09_eocs), PART_SCRIPT("F09 DMA", F7_PINS, f09_dma),
	PART_SCRIPT("F10 F7", F7_PINS, f10_f7), PART_SCRIPT("F10 H7", H7_PINS, f10_h7), PART_SCRIPT("F11 F7", F7_PINS, f11_f7),
	PART_SCRIPT("F11 H7", H7_PINS, f11_h7), PART_SCRIPT("F12 F7", F7_PINS, f12_f7), PART_SCRIPT("F12 H7", H7_PINS, f12),
	PART_SCRIPT("F13", H7_PINS, f13), PART_SCRIPT("F14 fixed", H7_FIXED, f14_fixed), PART_SCRIPT("F14 motors", H7_BATTERY, f14),
	PART_SCRIPT("F15", F7_BATTERY, f15), PART_SCRIPT("F16 F7", F7_PINS, f16_f7), PART_SCRIPT("F16 H7", H7_PINS, f16_h7),
	PART_SCRIPT("F17", H7_PINS, f17), PART_SCRIPT("F18 F7", F7_PINS, f18), PART_SCRIPT("F18 H7", H7_PINS, f18_h7),
	PART_SLOW_SCRIPT("F19 F7", F7_PINS, f19), PART_SLOW_SCRIPT("F19 H7", H7_PINS, f19)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; const uint32 *w = f->word; (void)last; (void)t; (void)w; return (condition); }
AT(s01, f->p.h7 && (w[0] & 0x14U) == 0x10U)
AT(s02, f->p.h7 && (w[2] & 4U) && (w[3] & 0xc00U))
AT(s03, f->p.h7 && (w[2] & 4U) && !(w[3] & 0xc00U))
AT(s04, last->op == READ && (uint32)last->a == dr_at(f) && w[dr_at(f) / 4U] != 0U)
AT(s05, f->p.h7 && (w[2] & 1U) && !(w[0] & 1U))
AT(s06, last->op == RESET && (f->warn[0] || f->warn[1] || f->warn[2]))
AT(s07, !f->p.h7 && (w[0] & 0x20U) && (w[2] & EOCS))
AT(s08, w[64] != 0U && w[0] != w[64])
AT(s09, last->op == MOTORS && (w[0] & (f->p.h7 ? 4U : 2U)) && f->p.source)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}
};

static const PartKnown known[] = {{"N1", "#324"}};

/* What a creation refuses */
static void more(void)
{
	P wrong[7];
	for (unsigned i = 0; i < PART_COUNT(wrong); i++) {
		wrong[i] = parameters[F7_BATTERY];
	}
	wrong[1].reference = 999999;
	wrong[2].reference = 5000001;
	wrong[3].pins[0][0] = 19;	/* the F7 has 0 to 18 */
	wrong[4].voltage[0] = 0;	/* given twice */
	wrong[5].voltage[1] = 1000001;
	wrong[6].bus = 0;		/* needed for the voltage */
	for (unsigned i = 0; i < PART_COUNT(wrong); i++) {
		World *w = create_world(&wrong[i], i == 0U ? "athrill,stm32-adc" : "athrill,stm32f7-adc");
		AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
		if (model->create(&create, &w->adc) == 0) {
			part_fail("wrong parameters %u are taken", i);
		}
		free(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100};
	static const char *const each[] = {"reg", NULL};
	static const char *const checks[] = {"reg[192]", NULL};	/* CSR, worked out on both chips */
	const PartCheck check = {
		.name = "stm32-adc", .state = &adc_state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .more = more, .each = each, .checks = checks, .runs = 8, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
