/* docs/design/state/ublox-m8.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, BYTE, FIX, RESET };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32 };
enum { NAV = 1, ACK = 5, CFG = 6, MON = 0x0a };
enum { MOST = 512 };

/* P */
static const struct { uint64 hz; uint32 baud, ms; std_bool source, hook; } parameters[] = {
	{1000, 230400, 1000, TRUE, TRUE}, {216000000, 57600, 200, TRUE, TRUE}, {1000, 230400, 1000, FALSE, FALSE}
};
enum { PLAIN, BOARD, ALONE, CONFIG_COUNT };

/* What the source gives. A negative time: that of the clock */
static const struct { int64_t usec; sint32 result; AthrillDeviceGpsSample sample; } air[] = {
	{-1, 0, {356812360, 1397671250, 40000, 100, 150, 130, 120, -50, 10, 33700, 3, 12}},
	{-1, -1, {5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 3, 5}},
	{-1, 0, {5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 1, 5}},
	{3723004000, 0, {356812360, 1397671250, 40000, 100, 150, 130, 120, -50, 10, 33700, 3, 12}},
	{-1, 0, {-1, -2, -3000, 0, 70000, 9999, -9999, 30, -7, 35999, 2, 4}}
};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_ublox_m8_model;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	unsigned config, air;
	uint64 clock;
} World;

static uint64 usec_of(uint64 clock, uint64 hz) { return clock / hz * 1000000U + clock % hz * 1000000U / hz; }

static uint64 frequency(void *context) { return parameters[((World *)context)->config].hz; }

static sint32 gps_sample(void *context, AthrillDeviceGpsSample *sample)
{
	const World *w = context;
	part_touch();
	part_output('g', 0);
	*sample = air[w->air].sample;
	sample->time_usec = air[w->air].usec < 0 ? usec_of(w->clock, parameters[w->config].hz) : (uint64)air[w->air].usec;
	return air[w->air].result;
}

static sint32 uart_send(void *context, uint8 data)
{
	(void)context;
	part_output('b', data);
	return -1;	/* The model goes on all the same */
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
	part_output('t', 0);
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	*data = &source;
	*size = sizeof(source);
	return parameters[((World *)context)->config].source && strcmp(name, "value-source") == 0 ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	unsigned config = ((World *)context)->config;
	*value = strcmp(name, "fix-rate") == 0 ? parameters[config].ms : parameters[config].baud;
	return index == 0U && (strcmp(name, "fix-rate") == 0 || strcmp(name, "initial-baudrate") == 0) ? 0 : -1;
}

static sint32 get_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {.struct_size = sizeof(ops), .gps_sample = gps_sample};
	(void)name;
	*source = (AthrillDeviceValueSource){&ops, context};
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_property = get_property, .get_u32 = get_u32};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = get_source, .uart_send = uart_send, .request_tick = request_tick
	};
	static const AthrillDeviceResourceOps no_hook = {
		.struct_size = sizeof(resources), .get_value_source = get_source, .uart_send = uart_send
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){.path = "/gnss", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {parameters[config].hook ? &resources : &no_hook, w};
	if (model->create(&create, &w->chip) != 0 || model->connect(w->chip, &connect) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot create the receiver");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }
static void carry(void *from, void *to) { ((World *)to)->air = ((World *)from)->air; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {.contract = ATHRILL_DEVICE_TICK_NONE};
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->chip, clock, &result) != 0) {
			part_fail("the tick fails");
		}
		part_output('d', result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
		part_output('i', result.next_event_interval);
		return 0;
	case BYTE:
		return (uint64)(int64_t)model->uart->receive_byte(w->chip, (uint8)e->a);
	case FIX:
		w->air = (unsigned)e->a;
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->chip);
	}
}

/* F */

#define LINES(X) X(Z01) X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(H01) X(H02) X(H03) X(H04) X(H05) X(H06) X(H07) \
	X(H08) X(H09) X(D01) X(D02) X(D03) X(D04) X(D05) X(M01) X(M02) X(M03) X(M04) X(W01) X(W02)
PART_LINES(LINES);

typedef struct {
	unsigned config, air;
	uint8 in[MOST];
	uint32 length, p, d, ms, baud;
	uint64 n, due, now;
} F;

static void reset(F *f)
{
	L(Z01);
	f->length = f->p = f->d = 0;
	f->n = f->due = 0;
	f->ms = parameters[f->config].ms;
	f->baud = parameters[f->config].baud;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f);
}

static uint32 low_first(const uint8 *b, unsigned width)
{
	uint32 value = 0;
	while (width-- > 0U) {
		value = value << 8 | b[width];
	}
	return value;
}

static void put(uint8 *b, unsigned at, unsigned width, uint32 value)
{
	for (; width-- > 0U; value >>= 8) {
		b[at++] = (uint8)value;
	}
}

static uint32 sums(const uint8 *b, size_t count, uint32 before)
{
	uint32 one = before & 0xffU, two = before >> 8;
	while (count-- > 0U) {
		one = (one + *b++) & 0xffU;
		two = (two + one) & 0xffU;
	}
	return two << 8 | one;
}

static void say(uint8 class, uint8 id, const uint8 *body, uint32 count)
{
	uint8 head[6] = {0xb5, 0x62, class, id, (uint8)count, (uint8)(count >> 8)};
	uint32 sum = sums(body, count, sums(&head[2], 4, 0));
	L(W01);
	for (unsigned i = 0; i < 6U; i++) {
		part_output('b', head[i]);
	}
	for (uint32 i = 0; i < count; i++) {
		part_output('b', body[i]);
	}
	L(W02);
	part_output('b', sum & 0xffU);
	part_output('b', sum >> 8);
}

static void answer(uint8 yes, uint8 id) { say(ACK, yes, (const uint8[2]){CFG, id}, 2); }

static uint32 *rate_of(F *f, const uint8 *b)
{
	static uint32 none;
	none = 0;
	return b[0] != NAV ? &none : b[1] == 7U ? &f->p : b[1] == 4U ? &f->d : &none;
}

static void configure(F *f, uint8 id, const uint8 *b, uint32 count, unsigned known)
{
	uint8 body[20] = {0};
	std_bool loose = (known & N4) != 0U;	/* any length, any id */
	if (id == 0U && count == 0U) {
		L(H03);
		body[0] = 1;
		put(body, 4, 4, 0x8d0);
		put(body, 8, 4, f->baud);
		body[12] = body[14] = 1;
		say(CFG, id, body, 20);
	} else if (id == 0U && (count == 20U || loose)) {
		L(H04);
		answer(1, id);
		if (!(known & N1)) {
			f->baud = low_first(&b[8], 4);
		}
	} else if (id == 1U && count == 2U) {
		L(H05);
		memcpy(body, b, 2);
		body[3] = (uint8)*rate_of(f, b);
		say(CFG, id, body, 8);
	} else if (id == 1U && (count == 3U || count == 8U || (loose && count > 3U))) {
		L(H06);
		*rate_of(f, b) = b[count >= 8U ? 3 : 2];
		answer(1, id);
	} else if (id == 8U && (count == 6U || (loose && count >= 2U))) {
		L(H07);
		f->ms = low_first(b, 2);
		f->ms = f->ms != 0U ? f->ms : 1000U;
		answer(1, id);
	} else if (id > 1U && id != 8U) {
		L(H08);
		answer(id == 0x16U || id == 0x24U || (loose && id != 0x8aU), id);
	} else {
		L(H09);
		if (loose) {
			answer(1, id);
		}
	}
}

static void take(F *f, uint8 byte, unsigned known)
{
	L(B01);
	if (f->length == 0U && byte != 0xb5U) {
		return;
	}
	if (f->length == 1U && byte != 0x62U) {
		L(B02);
		f->length = byte == 0xb5U && !(known & N6);
		return;
	}
	L(B03);
	f->in[f->length++] = byte;
	uint32 count = f->length < 6U ? 0 : low_first(&f->in[4], 2);
	if (count > MOST - 8U) {
		L(B04);
		f->length = 0;
	}
	if (f->length < count + 8U) {
		return;
	}
	L(B05);
	if (sums(&f->in[2], count + 4U, 0) == low_first(&f->in[count + 6U], 2)) {
		if (f->in[2] == MON) {
			L(H01);
			if (f->in[3] == 4U && count == 0U) {
				uint8 body[70] = "ROM CORE 3.01 (107888)";
				memcpy(&body[30], "00080000", 8);
				memcpy(&body[40], "PROTVER=18.00", 13);
				say(MON, 4, body, sizeof(body));
			}
		} else if (f->in[2] == CFG) {
			configure(f, f->in[3], &f->in[6], count, known);
		} else {
			L(H02);
		}
		if (parameters[f->config].hook) {
			part_output('t', 0);
		}
	}
	L(B06);
	f->length = 0;
}

/* The start is Wednesday, 4 November 2026 */
static void date_of(uint32 day, uint8 *b, unsigned known)
{
	static const uint8 lengths[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	uint32 year = 2026, month = 11, first = 4U + day;
	while (!(known & N5)) {
		uint32 length = lengths[month - 1U] + (month == 2U && year % 4U == 0U && (year % 100U != 0U || year % 400U == 0U));
		if (first <= length) {
			break;
		}
		first -= length;
		month = month % 12U + 1U;
		year += month == 1U;
	}
	put(b, 4, 2, year);
	b[6] = (uint8)month;
	b[7] = (uint8)first;
}

static void measure(F *f, uint64 t, unsigned known)
{
	uint8 b[92] = {0}, d[18] = {0};
	const AthrillDeviceGpsSample *s = &air[f->air].sample;
	std_bool fix = FALSE;
	uint64 u = usec_of(t, parameters[f->config].hz) / 1000U;
	L(M01);
	if (parameters[f->config].source) {
		part_output('g', 0);
		fix = air[f->air].result == 0 && s->fix_type >= 2U;
		if (fix && air[f->air].usec >= 0 && !(known & N3)) {
			u = (uint64)air[f->air].usec / 1000U;
		}
	}
	uint32 day = (uint32)(u / 86400000U), v = (uint32)(u % 86400000U);
	uint32 tow = (uint32)(((3U + (uint64)day) % 7U * 86400000U + v + 18000U) % 604800000U);
	if (f->p != 0U && f->n % f->p == 0U) {
		L(M02);
		put(b, 0, 4, tow);
		date_of(day, b, known);
		b[8] = (uint8)(v / 3600000U);
		b[9] = (uint8)(v / 60000U % 60U);
		b[10] = (uint8)(v / 1000U % 60U);
		b[11] = 7;
		put(b, 12, 4, 50);
		put(b, 16, 4, v % 1000U * 1000000U);
		put(b, 40, 4, fix ? s->horizontal_accuracy_cm * 10U : 999999U);
		put(b, 44, 4, fix ? s->vertical_accuracy_cm * 10U : 999999U);
		put(b, 76, 2, fix ? 120U : 9999U);
		if (fix) {
			b[20] = (uint8)s->fix_type;
			b[21] = 1;
			b[23] = (uint8)s->satellites;
			put(b, 24, 4, (uint32)s->longitude_deg_e7);
			put(b, 28, 4, (uint32)s->latitude_deg_e7);
			put(b, 32, 4, (uint32)s->altitude_mm);
			put(b, 36, 4, (uint32)s->altitude_mm);
			put(b, 48, 4, 10U * (uint32)s->velocity_north_cm_s);
			put(b, 52, 4, 10U * (uint32)s->velocity_east_cm_s);
			put(b, 56, 4, 10U * (uint32)s->velocity_down_cm_s);
			put(b, 60, 4, 10U * s->speed_cm_s);
			put(b, 64, 4, 1000U * s->course_cdeg);
			put(b, 68, 4, 300);
			put(b, 72, 4, 500000);
		}
		say(NAV, 7, b, sizeof(b));
	}
	if (f->d != 0U && f->n % f->d == 0U) {
		static const uint8 dilution[7] = {150, 120, 100, 100, 90, 70, 70};
		L(M03);
		put(d, 0, 4, tow);
		for (unsigned i = 0; i < 7U; i++) {
			d[4U + 2U * i] = dilution[i];
		}
		say(NAV, 4, d, sizeof(d));
	}
	L(M04);
	f->n++;
}

static uint64 tick(F *f, unsigned known)
{
	L(D01);
	if (f->p == 0U && f->d == 0U) {
		L(D02);
		f->due = 0;
		return UINT64_MAX;
	}
	uint64 step = f->ms * parameters[f->config].hz / 1000U;
	if (f->due == 0U) {
		L(D03);
		f->due = f->now + step;
	}
	if (f->now >= f->due) {
		L(D04);
		if (known & N2) {
			measure(f, f->now, known);
			f->due += (f->now - f->due) / step * step + step;
		}
		for (; f->now >= f->due; f->due += step) {
			measure(f, f->due, known);
		}
	}
	L(D05);
	return f->due - f->now;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = clock;
	if (known & N1) {	/* The code knows neither of the two properties */
		f->baud = 230400;
		if (f->ms == parameters[f->config].ms && f->ms != 1000U && f->length == 0U && f->n == 0U && f->due == 0U) {
			f->ms = 1000;
		}
	}
	switch (e->op) {
	case TICK: {
		uint64 interval = tick(f, known);
		part_output('d', 1);
		part_output('i', interval);
		return 0;
	}
	case BYTE:
		take(f, (uint8)e->a, known);
		return 0;
	case FIX:
		f->air = (unsigned)e->a;
		return 0;
	default:
		reset(f);
		if (known & N1) {
			f->ms = 1000;
		}
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "frame_len", f->length);
	for (uint32 i = 0; i < f->length; i++) {
		part_x(to, "frame", f->in[i]);
	}
	part_x(to, "pvt_rate", f->p);
	part_x(to, "dop_rate", f->d);
	part_x(to, "measurement_period_ms", f->ms);
	part_x(to, "measurements", f->n);
	part_x(to, "next_clock", f->due);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	uint64 length = part_value(saved, "frame_len");
	(void)context;
	(void)clock;
	PART_CHECK((length < 1U || part_value(saved, "frame[0]") == 0xb5U) &&
		(length < 2U || part_value(saved, "frame[1]") == 0x62U), "C01");
	PART_CHECK(length < 6U || length < part_value(saved, "frame[4]") + 256U * part_value(saved, "frame[5]") + 8U, "C02");
	PART_CHECK(part_value(saved, "measurement_period_ms") - 1U < 65535U && part_value(saved, "pvt_rate") < 256U &&
		part_value(saved, "dop_rate") < 256U, "C03");
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 late = f->due + 2U * (f->ms * parameters[f->config].hz / 1000U);	/* as late as the tick comes here */
	return f->due == 0U ? PART_NO_CLOCK : f->due > f->now ? f->due : late > f->now ? late : f->now;
}

/* The next byte of a message that the part could know */
static uint32 next_byte(PartRandom *r, const F *f)
{
	static const uint32 classes[] = {CFG, CFG, CFG, CFG, CFG, MON, NAV}, ids[] = {0, 1, 1, 1, 8, 8, 4, 0x24, 0x8a, 0x33};
	static const uint32 counts[] = {0, 2, 3, 3, 6, 8, 20, 1, 4}, bytes[] = {0, 1, 1, 2, 3, 20, 100, 255};
	uint32 count = f->length < 6U ? 0 : low_first(&f->in[4], 2);
	switch (f->length) {
	case 0: return 0xb5;
	case 1: return part_random(r, 10) ? 0x62 : 0xb5;
	case 2: return PART_PICK(r, classes);
	case 3: return f->in[2] == MON ? 4 : PART_PICK(r, ids);
	case 4: return PART_PICK(r, counts);
	case 5: return part_random(r, 40) == 0U ? 2 : 0;
	case 6: return part_random(r, 5) ? (uint32)NAV : PART_PICK(r, bytes);
	default: break;
	}
	if (f->length == 7U && count > 1U) {
		return f->in[3] == 8U ? 0 : part_random(r, 5) ? (part_random(r, 2) ? 7U : 4U) : PART_PICK(r, bytes);
	}
	if (f->length >= count + 6U) {
		return sums(&f->in[2], count + 4U, 0) >> (f->length == count + 6U ? 0 : 8) & 0xffU;
	}
	return PART_PICK(r, bytes);
}

static PartEvent event(PartRandom *r, const void *context)
{
	switch (part_random(r, 60)) {
	case 0: {
		unsigned op = part_random(r, 5) ? BYTE : RESET;
		return (PartEvent){op, part_random(r, 256), 0};
	}
	case 1: case 2:
		return (PartEvent){FIX, part_random(r, PART_COUNT(air)), 0};
	case 3: case 4: case 5: case 6: case 7: case 8:
		return (PartEvent){TICK, 0, 0};
	default:
		return (PartEvent){BYTE, next_byte(r, context), 0};
	}
}

/* The table of the specification. The time is what passes before the step. Messages and answers with their sums come from
 * a small program apart from F: 181 and 98 begin each of them. */

#define B(value) {0, {BYTE, value, 0}, 0, ""}

static const PartStep f01[] = {
	B(0), B(0xb5), B(0),
	B(181), B(98), B(10), B(4), B(0), B(0), B(14), {0, {BYTE, 52, 0}, 0,
	"b181 b98 b10 b4 b70 b0 b82 b79 b77 b32 b67 b79 b82 b69 b32 b51 b46 b48 b49 b32 b40 b49 b48 b55 "
	"b56 b56 b56 b41 b0 b0 b0 b0 b0 b0 b0 b0 b48 b48 b48 b56 b48 b48 b48 b48 b0 b0 b80 b82 b79 b84 "
	"b86 b69 b82 b61 b49 b56 b46 b48 b48 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b12 b51 " "t0"}
};
static const PartStep f02[] = {
	B(0xb5),
	B(181), B(98), B(10), B(4), B(0), B(0), B(14), {0, {BYTE, 52, 0}, 0,
	"b181 b98 b10 b4 b70 b0 b82 b79 b77 b32 b67 b79 b82 b69 b32 b51 b46 b48 b49 b32 b40 b49 b48 b55 "
	"b56 b56 b56 b41 b0 b0 b0 b0 b0 b0 b0 b0 b48 b48 b48 b56 b48 b48 b48 b48 b0 b0 b80 b82 b79 b84 "
	"b86 b69 b82 b61 b49 b56 b46 b48 b48 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b12 b51 " "t0"},
	B(181), B(98), B(10), B(4), B(0), B(0), B(14), {0, {BYTE, 53, 0}, 0, ""},
	B(181), B(98), B(1), B(7), B(0), B(0), B(8), {0, {BYTE, 25, 0}, 0, "t0"}
};
#define ZEROS B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0)
#define ZEROS_56 ZEROS, ZEROS, ZEROS, ZEROS, ZEROS, ZEROS, ZEROS
static const PartStep f03[] = {
	B(0xb5), B(0x62), B(1), B(0), B(0xf9), B(1), B(0),
	B(181), B(98), B(1), B(0), B(248), B(1), ZEROS_56, ZEROS_56, ZEROS_56, ZEROS_56, ZEROS_56, ZEROS_56, ZEROS_56, ZEROS_56,
	ZEROS_56, B(250), {0, {BYTE, 37, 0}, 0, "t0"}
};
static const PartStep f04[] = {
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(2), B(20), {0, {BYTE, 82, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	B(181), B(98), B(6), B(1), B(2), B(0), B(1), B(7), B(17), {0, {BYTE, 58, 0}, 0,
	"b181 b98 b6 b1 b8 b0 b1 b7 b0 b2 b0 b0 b0 b0 b25 b230 t0"},
	B(181), B(98), B(6), B(1), B(8), B(0), B(1), B(4), B(0), B(3), B(0), B(0), B(0), B(0), B(23), {0, {BYTE, 214,
	0}, 0, "b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	B(181), B(98), B(6), B(1), B(2), B(0), B(1), B(4), B(14), {0, {BYTE, 55, 0}, 0,
	"b181 b98 b6 b1 b8 b0 b1 b4 b0 b3 b0 b0 b0 b0 b23 b214 t0"},
	B(181), B(98), B(6), B(1), B(2), B(0), B(1), B(7), B(17), {0, {BYTE, 58, 0}, 0,
	"b181 b98 b6 b1 b8 b0 b1 b7 b0 b2 b0 b0 b0 b0 b25 b230 t0"},
	B(181), B(98), B(6), B(1), B(2), B(0), B(1), B(9), B(19), {0, {BYTE, 60, 0}, 0,
	"b181 b98 b6 b1 b8 b0 b1 b9 b0 b0 b0 b0 b0 b0 b25 b234 t0"}
};
static const PartStep f05[] = {
	B(181), B(98), B(6), B(0), B(0), B(0), B(6), {0, {BYTE, 24, 0}, 0,
	"b181 b98 b6 b0 b20 b0 b1 b0 b0 b0 b208 b8 b0 b0 b0 b132 b3 b0 b1 b0 b1 b0 b0 b0 b0 b0 b124 b172 " "t0"},
	B(181), B(98), B(6), B(0), B(20), B(0), B(1), B(0), B(0), B(0), B(208), B(8), B(0), B(0), B(0), B(225), B(0),
	B(0), B(1), B(0), B(1), B(0), B(0), B(0), B(0), B(0), B(214), {0, {BYTE, 141, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b0 b14 b55 t0"},
	B(181), B(98), B(6), B(0), B(0), B(0), B(6), {0, {BYTE, 24, 0}, 0,
	"b181 b98 b6 b0 b20 b0 b1 b0 b0 b0 b208 b8 b0 b0 b0 b225 b0 b0 b1 b0 b1 b0 b0 b0 b0 b0 b214 b141 " "t0"}
};
static const PartStep f06[] = {
	B(181), B(98), B(6), B(138), B(8), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(152), {0, {BYTE, 134,
	0}, 0, "b181 b98 b5 b0 b2 b0 b6 b138 b151 b188 t0"},
	B(181), B(98), B(6), B(255), B(0), B(0), B(5), {0, {BYTE, 21, 0}, 0, "b181 b98 b5 b0 b2 b0 b6 b255 b12 b49 t0"},
	B(181), B(98), B(6), B(36), B(36), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0),
	B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0), B(0),
	B(0), B(0), B(0), B(0), B(0), B(0), B(78), {0, {BYTE, 196, 0}, 0, "b181 b98 b5 b1 b2 b0 b6 b36 b50 b91 t0"},
	B(181), B(98), B(6), B(8), B(1), B(0), B(1), B(16), {0, {BYTE, 66, 0}, 0, "t0"},
	B(181), B(98), B(6), B(1), B(4), B(0), B(1), B(7), B(1), B(1), B(21), {0, {BYTE, 107, 0}, 0, "t0"},
	B(181), B(98), B(6), B(1), B(2), B(0), B(1), B(7), B(17), {0, {BYTE, 58, 0}, 0,
	"b181 b98 b6 b1 b8 b0 b1 b7 b0 b0 b0 b0 b0 b0 b23 b220 t0"}
};
static const PartStep f07[] = {
	{0, {TICK, 0, 0}, 0, "d1 i18446744073709551615"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(1), B(19), {0, {BYTE, 81, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	B(181), B(98), B(6), B(8), B(6), B(0), B(100), B(0), B(1), B(0), B(1), B(0), B(122), {0, {BYTE, 18, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	{10, {TICK, 0, 0}, 0, "d1 i100"},
	B(181), B(98), B(6), B(8), B(6), B(0), B(20), B(0), B(1), B(0), B(1), B(0), B(42), {0, {BYTE, 50, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	{40, {TICK, 0, 0}, 0, "d1 i60"},
	{0, {FIX, 1, 0}, 0, ""},
	{60, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b7 b92 b0 b190 b90 b115 b15 b234 b7 b11 b4 b0 b0 b0 b7 b50 b0 b0 b0 b128 b119 "
	"b142 b6 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b63 b66 b15 b0 b63 b66 b15 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b15 b39 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b24 b178 d1 i20"}
};
static const PartStep f08[] = {
	B(181), B(98), B(6), B(8), B(6), B(0), B(100), B(0), B(1), B(0), B(1), B(0), B(122), {0, {BYTE, 18, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(1), B(19), {0, {BYTE, 81, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(4), B(2), B(17), {0, {BYTE, 76, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {FIX, 1, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i100"},
	{100, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b7 b92 b0 b180 b90 b115 b15 b234 b7 b11 b4 b0 b0 b0 b7 b50 b0 b0 b0 b0 b225 b245 "
	"b5 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b63 b66 b15 b0 b63 b66 b15 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b15 b39 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b94 b165 b181 b98 b1 b4 b18 b0 b180 b90 b115 b15 b150 b0 "
	"b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 b99 b33 d1 i100"},
	{0, {FIX, 0, 0}, 0, ""},
	{100, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b7 b92 b0 b24 b91 b115 b15 b234 b7 b11 b4 b0 b0 b0 b7 b50 b0 b0 b0 b0 b194 b235 "
	"b11 b3 b1 b0 b12 b82 b197 b78 b83 b72 b134 b68 b21 b64 b156 b0 b0 b64 b156 b0 b0 b232 b3 b0 b0 "
	"b220 b5 b0 b0 b176 b4 b0 b0 b12 b254 b255 b255 b100 b0 b0 b0 b20 b5 b0 b0 b160 b56 b2 b2 b44 b1 "
	"b0 b0 b32 b161 b7 b0 b120 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b63 b120 d1 i100"},
	{0, {FIX, 2, 0}, 0, ""},
	{100, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b7 b92 b0 b124 b91 b115 b15 b234 b7 b11 b4 b0 b0 b0 b7 b50 b0 b0 b0 b0 b163 b225 "
	"b17 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b63 b66 b15 b0 b63 b66 b15 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b15 b39 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b225 b90 b181 b98 b1 b4 b18 b0 b124 b91 b115 b15 b150 b0 "
	"b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 b44 b66 d1 i100"}
};
static const PartStep f09[] = {
	B(181), B(98), B(6), B(8), B(6), B(0), B(100), B(0), B(1), B(0), B(1), B(0), B(122), {0, {BYTE, 18, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(4), B(2), B(17), {0, {BYTE, 76, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {FIX, 1, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i100"},
	{350, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b4 b18 b0 b180 b90 b115 b15 b150 b0 b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 "
	"b99 b33 g0 g0 b181 b98 b1 b4 b18 b0 b124 b91 b115 b15 b150 b0 b120 b0 b100 b0 b100 b0 b90 b0 b70 "
	"b0 b70 b0 b44 b66 d1 i50"},
	{50, {TICK, 0, 0}, 0, "g0 d1 i100"}
};
static const PartStep f10[] = {
	B(181), B(98), B(6), B(8), B(6), B(0), B(100), B(0), B(1), B(0), B(1), B(0), B(122), {0, {BYTE, 18, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(4), B(1), B(16), {0, {BYTE, 75, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {FIX, 1, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i100"},
	{100, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b4 b18 b0 b180 b90 b115 b15 b150 b0 b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 "
	"b99 b33 d1 i100"},
	{100, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b4 b18 b0 b24 b91 b115 b15 b150 b0 b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 "
	"b200 b58 d1 i100"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(4), B(0), B(15), {0, {BYTE, 74, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {TICK, 0, 0}, 0, "d1 i18446744073709551615"},
	B(181), B(98), B(6), B(8), B(6), B(0), B(0), B(0), B(1), B(0), B(1), B(0), B(22), {0, {BYTE, 186, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(4), B(3), B(18), {0, {BYTE, 77, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{100, {TICK, 0, 0}, 0, "d1 i1000"},
	{1000, {TICK, 0, 0}, 0, "g0 d1 i1000"},
	{1000, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b4 b18 b0 b76 b99 b115 b15 b150 b0 b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 "
	"b4 b106 d1 i1000"}
};
static const PartStep f11[] = {
	B(181), B(98), B(6), B(0), B(0), B(0), B(6), {0, {BYTE, 24, 0}, 0,
	"b181 b98 b6 b0 b20 b0 b1 b0 b0 b0 b208 b8 b0 b0 b0 b225 b0 b0 b1 b0 b1 b0 b0 b0 b0 b0 b214 b141 " "t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(1), B(19), {0, {BYTE, 81, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {TICK, 0, 0}, 0, "d1 i43200000"}
};
/* 27 days after the start */
static const PartStep f12[] = {
	{2332800000, {TICK, 0, 0}, 0, "d1 i18446744073709551615"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(1), B(19), {0, {BYTE, 81, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {FIX, 1, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i1000"},
	{1000, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b7 b92 b0 b56 b2 b77 b10 b234 b7 b12 b1 b0 b0 b1 b7 b50 b0 b0 b0 b0 b0 b0 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b63 b66 b15 b0 b63 b66 b15 b0 b0 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b15 b39 b0 b0 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b131 b51 d1 i1000"}
};
/* The source says 01:02:03.004 */
static const PartStep f13[] = {
	B(181), B(98), B(6), B(8), B(6), B(0), B(100), B(0), B(1), B(0), B(1), B(0), B(122), {0, {BYTE, 18, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b8 b22 b63 t0"},
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(1), B(19), {0, {BYTE, 81, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {FIX, 3, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i100"},
	{100, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b7 b92 b0 b76 b41 b172 b15 b234 b7 b11 b4 b1 b2 b3 b7 b50 b0 b0 b0 b0 b9 b61 b0 "
	"b3 b1 b0 b12 b82 b197 b78 b83 b72 b134 b68 b21 b64 b156 b0 b0 b64 b156 b0 b0 b232 b3 b0 b0 b220 "
	"b5 b0 b0 b176 b4 b0 b0 b12 b254 b255 b255 b100 b0 b0 b0 b20 b5 b0 b0 b160 b56 b2 b2 b44 b1 b0 b0 "
	"b32 b161 b7 b0 b120 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b14 b186 d1 i100"}
};
static const PartStep f14[] = {
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(4), B(1), B(16), {0, {BYTE, 75, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56 t0"},
	{0, {FIX, 0, 0}, 0, ""},
	{0, {TICK, 0, 0}, 0, "d1 i1000"},
	{1000, {TICK, 0, 0}, 0,
	"g0 b181 b98 b1 b4 b18 b0 b56 b94 b115 b15 b150 b0 b120 b0 b100 b0 b100 b0 b90 b0 b70 b0 b70 b0 "
	"b235 b173 d1 i1000"},
	{0, {RESET, 0, 0}, 0, ""},
	B(181), B(98), B(6), B(1), B(2), B(0), B(1), B(4), B(14), {0, {BYTE, 55, 0}, 0,
	"b181 b98 b6 b1 b8 b0 b1 b4 b0 b0 b0 b0 b0 b0 b20 b199 t0"},
	{0, {TICK, 0, 0}, 0, "d1 i18446744073709551615"}
};
static const PartStep f15[] = {
	B(181), B(98), B(6), B(1), B(3), B(0), B(1), B(7), B(1), B(19), {0, {BYTE, 81, 0}, 0,
	"b181 b98 b5 b1 b2 b0 b6 b1 b15 b56"},
	{0, {TICK, 0, 0}, 0, "d1 i1000"},
	{1000, {TICK, 0, 0}, 0,
	"b181 b98 b1 b7 b92 b0 b56 b94 b115 b15 b234 b7 b11 b4 b0 b0 b1 b7 b50 b0 b0 b0 b0 b0 b0 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b63 b66 b15 b0 b63 b66 b15 b0 b0 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b15 b39 b0 b0 b0 b0 "
	"b0 b0 b0 b0 b0 b0 b0 b0 b0 b0 b12 b169 d1 i1000"}
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01),
	PART_SCRIPT("F02", PLAIN, f02),
	PART_SLOW_SCRIPT("F03", PLAIN, f03),
	PART_SCRIPT("F04", PLAIN, f04),
	PART_SCRIPT("F05", PLAIN, f05),
	PART_SCRIPT("F06", PLAIN, f06),
	PART_SCRIPT("F07", PLAIN, f07),
	PART_SCRIPT("F08", PLAIN, f08),
	PART_SCRIPT("F09", PLAIN, f09),
	PART_SCRIPT("F10", PLAIN, f10),
	PART_SCRIPT("F11", BOARD, f11),
	PART_SCRIPT("F12", PLAIN, f12),
	PART_SCRIPT("F13", PLAIN, f13),
	PART_SCRIPT("F14", PLAIN, f14),
	PART_SCRIPT("F15", ALONE, f15)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->length == 10 && f->in[2] == CFG && f->in[3] == 1 && f->in[4] == 3)
AT(s02, last->op == TICK && f->due != 0 && f->due - t != f->ms * parameters[f->config].hz / 1000U)
AT(s03, last->op == TICK && f->p == 1 && f->d == 2 && f->n == 1)
AT(s04, last->op == TICK && f->p == 0 && f->d == 0 && f->n == 2)
AT(s05, last->op == BYTE && f->length == 1)

static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}};
static const PartKnown known[] = {
	{"N1", "#329"}, {"N2", "#329"}, {"N3", "#329"}, {"N4", "#329"}, {"N5", "#282"}, {"N6", "#282"}
};

static std_bool begun(const void *context) { return ((const F *)context)->length >= 6U; }
static std_bool behind_eight(const void *context)
{
	const F *f = context;
	return f->length >= 6U && f->in[5] == 0U;
}
static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "frame", 0, begun}, {"C02", "frame_len", 511, behind_eight}, {"C03", "measurement_period_ms", 0, always},
	{"C03", "measurement_period_ms", UINT32_MAX, always}, {"C03", "pvt_rate", 256, always}, {"C03", "dop_rate", UINT32_MAX, always}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 0, 0, 1, 40, 1000, 300000};
	const PartCheck check = {
		.name = "ublox-m8", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.runs = 4 * CONFIG_COUNT
	};
	return part_check_main(&check, argc, argv);
}
