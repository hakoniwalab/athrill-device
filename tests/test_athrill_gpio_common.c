/* SPDX-License-Identifier: MIT */
#include "athrill_gpio_common_impl.h"
#include "test_check.h"

#include <string.h>

static AthrillGpioBank bank;
static uint32 calls, levels, pins, ticks, irqs, high, busy;
static uint32 irq_count = 2U, least_irqs = 1U;
static sint32 failure;
static uint32 resolved;

static sint32 publish(void *ctx, const AthrillDeviceGpioLine *lines, uint32 count, uint32 values)
{
	TEST_CHECK(ctx == &bank && count && count <= 32);
	calls++;
	levels = pins = 0;
	for (uint32 i = 0; i < count; i++) {
		uint32 bit = 1U << (lines[i].value - 40U);
		TEST_CHECK(bit > pins);
		pins |= bit;
		if (values & (1U << i)) {
			levels |= bit;
		}
	}
	return failure;
}

static sint32 resolve(void *ctx, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	TEST_CHECK(ctx == &bank && spec->provider == 7 && spec->cell_count == 2 && spec->cells[1] == 0);
	line->value = spec->cells[0] + 40U;
	resolved |= 1U << spec->cells[0];
	return failure;
}

static sint32 subscribe(void *ctx, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge cb, void *pin)
{
	TEST_CHECK(ctx == &bank && cb == athrill_gpio_input && pin == &bank.pins[line.value - 40U]);
	return 0;
}

static sint32 read_pin(void *ctx, AthrillDeviceGpioLine line, std_bool *value)
{
	TEST_CHECK(ctx == &bank);
	*value = line.value == 41U;
	return 0;
}

static sint32 interrupt(void *ctx, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	TEST_CHECK(ctx == &bank && !name);
	line->value = index + 3U;
	return index < irq_count ? 0 : -1;
}

static void request(void *ctx)
{
	TEST_CHECK(ctx == &bank);
	ticks++;
}

static sint32 irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	TEST_CHECK(target == &bank && line.value >= 3 && line.value < 3 + irq_count);
	uint32 bit = 1U << (line.value - 3U);
	irqs++;
	high = (high & ~bit) | (level ? bit : 0U);
	return 0;
}

static std_bool active(void *target, AthrillDeviceIrqLine line)
{
	TEST_CHECK(target == &bank);
	return (busy & (1U << (line.value - 3U))) != 0U;
}

static sint32 connect(uint32 count, uint32 missing)
{
	static const AthrillDeviceNode node = { .id = 7 };
	static AthrillDeviceTargetOps target;
	static AthrillDeviceResourceOps ops;
	target = (AthrillDeviceTargetOps){ .irq_set = irq, .irq_is_active = active };
	ops = (AthrillDeviceResourceOps){
		.gpio_resolve = resolve, .gpio_subscribe = subscribe, .gpio_read = read_pin,
		.publish_gpio_outputs = publish, .get_interrupt = interrupt, .request_tick = request
	};
	const AthrillDeviceCreateArgs create = { &target, &bank, &node };
	const AthrillDeviceConnectArgs args = { &ops, &bank };
	switch (missing) {
	case 1: ops.gpio_resolve = NULL; break;
	case 2: ops.gpio_subscribe = NULL; break;
	case 3: ops.gpio_read = NULL; break;
	case 4: ops.publish_gpio_outputs = NULL; break;
	case 5: ops.get_interrupt = NULL; break;
	case 6: target.irq_set = NULL; break;
	case 7: target.irq_is_active = NULL; break;
	}
	bank = (AthrillGpioBank){0};
	resolved = 0;
	return athrill_gpio_connect(&bank, &create, &args, count, 16U, least_irqs, athrill_gpio_input);
}

static void drive(uint32 index, std_bool value)
{
	athrill_gpio_input(&bank.pins[index], value);
}

static void outputs(void)
{
	TEST_CHECK(connect(32, 0) == 0);
	TEST_CHECK(athrill_gpio_levels(&bank) == 2U);
	AthrillGpioSample before = athrill_gpio_sample(&bank);
	bank.latch = 0x80000001U;
	TEST_CHECK(!athrill_gpio_update(&bank, before, 0) && !calls);
	bank.outputs = 0x80000003U;
	TEST_CHECK(!athrill_gpio_update(&bank, before, 0));
	TEST_CHECK(calls == 1 && pins == bank.outputs && levels == bank.latch);
	drive(0, FALSE);
	TEST_CHECK(calls == 2 && pins == 1U && levels == 1U);
	athrill_gpio_sample_input(&bank.pins[0], TRUE);
	TEST_CHECK(calls == 2 && (bank.inputs & 1U));
	athrill_gpio_sample_input(&bank.pins[0], FALSE);
	drive(1, FALSE);
	TEST_CHECK(calls == 3 && pins == 2U && !levels);
	drive(1, TRUE);
	TEST_CHECK(bank.inputs == 2U && athrill_gpio_levels(&bank) == bank.latch);
	before = athrill_gpio_sample(&bank);
	bank.latch ^= 1U;
	TEST_CHECK(!athrill_gpio_update(&bank, before, 0) && pins == 1U && !levels);
	TEST_CHECK(!athrill_gpio_reset(&bank) && pins == 0x80000003U && levels == 2U);
	TEST_CHECK(!bank.outputs && !bank.latch && !ticks && !irqs);
}

static void events(void)
{
	const uint32 top = 0x80000000U;
	AthrillDeviceTickResult result = {0};
	bank.triggers = (AthrillGpioTriggers){ .low = 4U, .high = 2U, .rising = 1U | top, .falling = top };
	drive(0, TRUE);
	TEST_CHECK(bank.pending == 7U && !irqs && !ticks);
	drive(0, FALSE);
	bank.enabled = 1U | top;
	TEST_CHECK(!athrill_gpio_update(&bank, athrill_gpio_sample(&bank), 6U));
	TEST_CHECK(bank.pending == 7U && high == 1U && ticks == 1 && irqs == 1);
	drive(31, TRUE);
	TEST_CHECK(high == 3U && ticks == 2 && irqs == 2);
	drive(31, TRUE);
	TEST_CHECK(irqs == 2 && ticks == 2);
	busy = 1U;
	athrill_gpio_tick(&bank, &result);
	TEST_CHECK(irqs == 3 && ticks == 2 && result.can_skip && result.next_event_interval == 1);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	busy = 3U;
	athrill_gpio_tick(&bank, &result);
	TEST_CHECK(irqs == 3);
	TEST_CHECK(!athrill_gpio_update(&bank, athrill_gpio_sample(&bank), UINT32_MAX));
	TEST_CHECK(bank.pending == 6U && !high && irqs == 5);
	drive(31, FALSE);
	TEST_CHECK(bank.pending == (6U | top) && high == 2U);
	drive(1, FALSE);
	drive(2, TRUE);
	TEST_CHECK(!athrill_gpio_update(&bank, athrill_gpio_sample(&bank), 6U));
	TEST_CHECK(bank.pending == top && high == 2U);
	TEST_CHECK(!athrill_gpio_reset(&bank) && !high && !bank.pending && !bank.enabled);
	athrill_gpio_tick(&bank, &result);
	TEST_CHECK(result.next_event_interval == ATHRILL_DEVICE_NO_EVENT && ticks == 3);
}

static uint64_t field(void *ctx, const char *name, AthrillStateType type, void *value, uint64_t most)
{
	static const char *names[] = {"inputs", "outputs", "latch", "pending", "enabled"};
	uint32 *index = ctx;
	TEST_CHECK(*index < 5 && !strcmp(name, names[*index]) && type == ATHRILL_STATE_TYPE_U32);
	TEST_CHECK(most == 0x1ffffU && value && *(uint32 *)value == (1U << *index));
	(*index)++;
	return 0;
}

static void words(void)
{
	AthrillGpioWord pairs[2] = {0};
	AthrillDeviceIrqLine lines[3] = {{3}, {4}, {5}};
	AthrillDeviceGpioLine pins[33] = {0};
	AthrillGpioDrivePin links[33] = {0};
	uint32 enabled = 4U;
	AthrillGpioConnection device = { .target_ops = bank.target_ops, .target = &bank,
		.resources = bank.resources, .context = &bank };
	AthrillGpioGroup group = { .device = &device, .pairs = pairs, .bank_enable = &enabled,
		.irq = lines, .lines = pins, .pins = links, .count = 33, .split = 16 };
	AthrillDeviceCreateArgs create = { .target_ops = bank.target_ops, .target = &bank };
	athrill_gpio_group_init(&group, &create);
	TEST_CHECK(pairs[0].direction == UINT32_MAX && pairs[1].direction == 1U);
	TEST_CHECK(group.irqs == 3 && group.per_word == 2);
	irq_count = 3;
	irqs = high = calls = 0;
	pins[32].value = 40;
	athrill_gpio_group_pin(&group, 32);
	pairs[1].rising = 1;
	athrill_gpio_group_input(&links[32], TRUE);
	TEST_CHECK(pairs[1].input == 1 && pairs[1].status == 1 && high == 4 && irqs == 1);
	TEST_CHECK(!athrill_gpio_enable(&group, 0, UINT32_MAX, 7) && !enabled && !high && irqs == 4);
	TEST_CHECK(!athrill_gpio_enable(&group, 12, UINT32_MAX, 7) && enabled == 4 && high == 4 && irqs == 7);
	irqs = 1;
	pairs[1].direction = 0;
	athrill_gpio_group_input(&links[32], FALSE);
	TEST_CHECK(!pairs[1].input && !calls && irqs == 1);
	athrill_gpio_group_republish(&links[32], TRUE);
	TEST_CHECK(calls == 1 && !levels);
	TEST_CHECK(!athrill_gpio_group_reset(&group));
	TEST_CHECK(!enabled && !high && irqs == 4 && calls == 2 && levels == 1);
	TEST_CHECK(pairs[1].input == 1 && !pairs[1].status && pairs[1].direction == 1);
}

/* A listener can move a pin of the word being published, as a motor does
 * when its detect pin is released. Each line carries the value its register
 * has after the listener of that pin. */
typedef struct {
	AthrillGpioDrivePin *moves;
	uint32 reports;
	std_bool high;
} Mover;

static void mover(void *ctx, std_bool output, std_bool value)
{
	Mover *m = ctx;
	TEST_CHECK(!output && !value);
	if (++m->reports == 2) {
		athrill_gpio_group_input(m->moves, m->high);
	}
}

static void listeners(void)
{
	AthrillGpioWord pairs[1] = {0};
	AthrillDeviceIrqLine lines[2] = {{3}, {4}};
	AthrillDeviceGpioLine pins_of[32] = {0};
	AthrillGpioDrivePin links[32] = {0};
	uint32 enabled = 1U;
	AthrillGpioConnection device = { .target_ops = bank.target_ops, .target = &bank,
		.resources = bank.resources, .context = &bank };
	AthrillGpioGroup group = { .device = &device, .pairs = pairs, .bank_enable = &enabled,
		.irq = lines, .lines = pins_of, .pins = links, .count = 32, .split = 16 };
	AthrillDeviceCreateArgs create = { .target_ops = bank.target_ops, .target = &bank };
	athrill_gpio_group_init(&group, &create);
	irq_count = 2;
	for (uint32 i = 0; i < 32; i++) {
		pins_of[i].value = 40U + i;
		athrill_gpio_group_pin(&group, i);
	}
	/* Pin 0 raises pin 1, which is still to come. Pin 3 lowers pin 2, which has passed. */
	Mover up = { .moves = &links[1], .high = TRUE }, down = { .moves = &links[2], .high = FALSE };
	TEST_CHECK(!athrill_gpio_watch(&group, 0, mover, &up));
	TEST_CHECK(!athrill_gpio_watch(&group, 3, mover, &down));
	athrill_gpio_group_input(&links[2], TRUE);
	pairs[0].direction = ~0xfU;
	AthrillGpioSample before = athrill_gpio_word_sample(&pairs[0]);
	pairs[0].direction = UINT32_MAX;
	calls = 0;
	TEST_CHECK(!athrill_gpio_group_update(&group, 0, before));
	TEST_CHECK(up.reports == 2 && down.reports == 2);
	TEST_CHECK(calls == 1 && pins == 0xfU && levels == 6U);
	TEST_CHECK(athrill_gpio_word_levels(&pairs[0]) == 2U);
}

static void modes(void)
{
	athrill_gpio_configure(&bank, 0xe4U, 0xe4U, 0x10001U, 3, 2, 1, 0);
	TEST_CHECK(bank.triggers.low == 0x80008U);
	TEST_CHECK(bank.triggers.high == 0x40004U);
	TEST_CHECK(bank.triggers.rising == 0x30003U);
	TEST_CHECK(bank.triggers.falling == 0xfff1fff1U);
}

int main(void)
{
	for (uint32 i = 0; i < 16; i++) {
		TEST_CHECK(athrill_gpio_unpack(1U << (2 * i)) == (1U << i));
		TEST_CHECK(athrill_gpio_unpack(2U << (2 * i)) == 0U);
	}
	TEST_CHECK(athrill_gpio_unpack(UINT32_MAX) == 0xffffU);
	TEST_CHECK(athrill_gpio_valid(31, 0) == 0x7fffffffU && athrill_gpio_valid(64, 1) == UINT32_MAX);
	outputs();
	events();
	irq_count = 1;
	least_irqs = 2;
	TEST_CHECK(connect(17, 0) == -1);
	least_irqs = 1;
	TEST_CHECK(!connect(17, 0));
	TEST_CHECK(resolved == 0x1ffffU);
	bank.triggers.rising = UINT32_MAX;
	bank.enabled = 0x10001U;
	drive(16, TRUE);
	drive(0, TRUE);
	TEST_CHECK(high == 1 && bank.asserted == 1 && bank.pending == 0x10001U);
	bank.asserted = 0;
	athrill_gpio_loaded(&bank);
	TEST_CHECK(bank.asserted == 1 && ticks == 4);
	bank.inputs = 1;
	bank.outputs = 2;
	bank.latch = 4;
	bank.pending = 8;
	bank.enabled = 16;
	uint32 index = 0;
	const AthrillStateIo io = { .value = field, .context = &index };
	athrill_gpio_state(&bank, &io);
	TEST_CHECK(index == 5);
	irq_count = 0;
	TEST_CHECK(connect(32, 0) == -1);
	irq_count = 2;
	for (uint32 missing = 1; missing <= 7; missing++) {
		TEST_CHECK(connect(32, missing) == -1 && !resolved);
	}
	failure = -1;
	TEST_CHECK(connect(32, 0) == -1);
	failure = 0;
	TEST_CHECK(!connect(32, 0));
	modes();
	words();
	listeners();
	bank.outputs = 1U;
	failure = -1;
	TEST_CHECK(athrill_gpio_reset(&bank) == -1);
	return 0;
}
