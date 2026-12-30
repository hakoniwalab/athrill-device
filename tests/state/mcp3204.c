/* docs/design/state/mcp3204.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, SELECT, BYTE, VOLTAGE, RESET };
enum { CHANNELS = 4 };
static const uint32 references[] = {3300000, 4096};
#define CONFIG_COUNT PART_COUNT(references)
#define FAILS UINT32_MAX

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_mcp3204_model;

typedef struct {
	void *part;
	uint32 reference, voltage[CHANNELS];
	AthrillDeviceNode node;
} World;

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = ((World *)context)->reference;
	return index == 0U && strcmp(name, "athrill,vref-microvolt") == 0 ? 0 : -1;
}

static sint32 analog_input(void *context, uint32 channel, uint32 *microvolts)
{
	const World *w = context;
	part_touch();
	part_output('v', channel);
	if (channel >= CHANNELS || w->voltage[channel] == FAILS) {
		*microvolts = 12345;	/* of no meaning */
		return -1;
	}
	*microvolts = w->voltage[channel];
	return 0;
}

static sint32 get_analog_input(void *context, const char *name, const AthrillDeviceAnalogInputOps **ops, void **from)
{
	static const AthrillDeviceAnalogInputOps inputs = {ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(inputs), analog_input};
	*ops = &inputs;
	*from = context;
	return strcmp(name, "value-source") == 0 ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_analog_input = get_analog_input };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->reference = references[config];
	w->node = (AthrillDeviceNode){ .path = "/adc", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {NULL, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->part) != 0 || model->connect(w->part, &connect) != 0 || model->reset(w->part) != 0) {
		part_fail("cannot create the converter");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->part);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->part; }

static uint64 tick(World *w, uint64 clock)
{
	AthrillDeviceTickResult result = {0};
	if (model->tick(w->part, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
		part_fail("a wrong tick");
	}
	return result.next_event_interval;
}

static void carry(void *from, void *to) { memcpy(((World *)to)->voltage, ((World *)from)->voltage, sizeof(uint32[CHANNELS])); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	switch (e->op) {
	case TICK: return tick(w, clock);
	case SELECT: model->spi->set_chip_select(w->part, e->a != 0U); return 0;
	case BYTE: return model->spi->exchange_byte(w->part, (uint8)e->a);
	case VOLTAGE: w->voltage[e->a] = (uint32)e->b; return 0;
	default: return (uint64)(int64_t)model->reset(w->part);
	}
}

/* F */

#define LINES(X) X(Z01) X(B01) X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(U01)
PART_LINES(LINES);

typedef struct {
	uint32 reference, voltage[CHANNELS];
	uint32 n, command, result;
} F;

static uint64 input(const F *f, uint32 channel)
{
	part_output('v', channel);
	return f->voltage[channel] == FAILS ? 0U : f->voltage[channel];
}

static uint32 bit(F *f, uint32 in)
{
	if (f->n == 0U) {
		L(S01);
		f->n = in;
		f->command = 0;
		return 0;
	}
	if (f->n == 31U) {
		L(S02);
		return 0;
	}
	f->n++;
	if (f->n <= 5U) {
		L(S03);
		f->command = 2U * f->command + in;
	} else if (f->n == 6U) {
		L(S04);
		uint32 c = f->command & 3U;
		uint64 a = input(f, c);
		if (!(f->command & 8U)) {
			uint64 minus = input(f, c ^ 1U);
			a = a > minus ? a - minus : 0U;
		}
		a = a * 4096U / f->reference;
		f->result = a > 4095U ? 4095U : (uint32)a;
	} else if (f->n >= 8U && f->n <= 19U) {
		L(S05);
		return f->result >> (19U - f->n) & 1U;
	} else if (f->n >= 20U && f->n <= 30U) {
		L(S06);
		return f->result >> (f->n - 19U) & 1U;
	}
	return 0;
}

static void start(void *context, unsigned config) { ((F *)context)->reference = references[config]; }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 answer = 0;
	(void)clock;
	(void)known;
	switch (e->op) {
	case TICK: L(U01); return ATHRILL_DEVICE_NO_EVENT;
	case BYTE:
		L(B01);
		for (int i = 7; i >= 0; i--) {
			answer = answer << 1 | bit(f, (uint32)e->a >> i & 1U);
		}
		return answer;
	case VOLTAGE: f->voltage[e->a] = (uint32)e->b; return 0;
	default: L(Z01); f->n = 0; return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "clock", f->n);
	if (f->n >= 1U && f->n <= 5U) {
		part_x(to, "command", f->command);
	} else if (f->n >= 6U && f->n <= 30U) {
		part_x(to, "result", f->result);
	}
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	PART_CHECK(part_value(saved, "clock") <= 31U, "C01");
	if (f->n >= 1U && f->n <= 5U) {
		PART_CHECK(part_value(saved, "command") >> (f->n - 1U) == 0U, "C02");
	} else if (f->n >= 6U && f->n <= 30U) {
		PART_CHECK(part_value(saved, "result") <= 4095U, "C03");
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 voltages[] = {0, 1000, 4095, 4096, 1650000, 2222222, 3300000, 5000000, FAILS - 1U, FAILS};
	uint32 what = part_random(random, 40);
	(void)context;
	if (what < 8U) {
		uint32 channel = part_random(random, CHANNELS);
		return (PartEvent){VOLTAGE, channel, PART_PICK(random, voltages)};
	}
	if (what < 13U) {
		return (PartEvent){SELECT, part_random(random, 2), 0};
	}
	if (what < 15U) {
		return (PartEvent){what == 13U ? RESET : TICK, 0, 0};
	}
	return (PartEvent){BYTE, part_random(random, 4) ? part_random(random, 256) : 0U, 0};
}

/* F01 to F05 of the document */
#define ON {0, {SELECT, 1, 0}, 0, ""}
#define OFF {0, {SELECT, 0, 0}, 0, ""}
#define V(channel, microvolts) {0, {VOLTAGE, channel, microvolts}, 0, ""}
#define B(out, in, outputs) {0, {BYTE, out, 0}, in, outputs}
static const PartStep f01[] = {	/* 1650 mV of 3300 are 2048, input 2 */
	V(2, 1650000), ON, B(0x06, 0, ""), B(0x80, 0x08, "v2"), B(0, 0, ""), OFF, V(2, 1000000), ON, B(0x06, 0, ""), B(0x80, 0x04, "v2"), B(0, 0xd9, ""), OFF
};
static const PartStep f02[] = {	/* 0 less 1, 1 less 0 */
	V(0, 3000), V(1, 1000), ON, B(0x04, 0, ""), B(0x00, 0x07, "v0 v1"), B(0, 0xd0, ""), OFF, ON, B(0x04, 0, ""), B(0x40, 0, "v1 v0"), B(0, 0, ""), OFF
};
static const PartStep f03[] = {	/* 2049, then its bits 1 to 11 */
	V(1, 2049), ON, B(0, 0, ""), B(1, 0, ""), B(0x90, 0x02, "v1"), B(0, 0, ""), B(0, 0x40, ""), B(0, 0x08, ""), B(0xff, 0, ""), B(0xff, 0, "")
};
static const PartStep f04[] = {
	V(3, 4096), ON, B(0x06, 0, ""), B(0xc0, 0x0f, "v3"), B(0, 0xff, ""), OFF, V(3, 5000000), ON, B(0x06, 0, ""), B(0xc0, 0x0f, "v3"), B(0, 0xff, ""), OFF,
	V(3, FAILS), ON, B(0x06, 0, ""), B(0xc0, 0, "v3"), B(0, 0, "")
};
static const PartStep f05[] = {
	V(0, 4095), ON, B(0x06, 0, ""), OFF, ON, B(0, 0, ""), B(0x06, 0, ""), {0, {RESET, 0, 0}, 0, ""}, B(0, 0, ""), B(0x06, 0, ""), B(0, 0x0f, "v0"), {0, {TICK, 0, 0}, -1, ""}, B(0, 0xff, "")
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 1, f02), PART_SCRIPT("F03", 1, f03), PART_SCRIPT("F04", 1, f04), PART_SCRIPT("F05", 1, f05)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->n >= 2U && f->n <= 5U && f->command)
AT(s02, f->n >= 6U && f->n < 19U && f->result && last->op == VOLTAGE)
AT(s03, f->n > 20U && f->n < 30U && f->result)
AT(s04, f->n == 31U)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}};

static std_bool always(const void *context) { (void)context; return TRUE; }
static std_bool begun(const void *context) { return ((const F *)context)->n >= 1U && ((const F *)context)->n <= 5U; }
static std_bool answers(const void *context) { return ((const F *)context)->n >= 6U && ((const F *)context)->n <= 30U; }
static const PartBad bad[] = {{"C01", "clock", 32, always}, {"C02", "command", 16, begun}, {"C03", "result", 4096, answers}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	const PartCheck check = {
		.name = "mcp3204", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits,
		.wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments),
		.carry = carry, .bad = bad, .bad_count = PART_COUNT(bad)
	};
	return part_check_main(&check, argc, argv);
}
