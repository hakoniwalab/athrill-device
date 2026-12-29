/* SPDX-License-Identifier: MIT */
#include "model_state.h"
/* The PLL warning and both stages of the KICK sequence are private. */
#include "am1808_control.c"

/* Record each provider call, including one that leaves its outputs alone. */
void am1808_pwm_syscfg(Am1808Pwm *p, const uint32 *registers)
{
	record(target(p->device.target), 'P', registers[0x120 / 4], registers[0x180 / 4]);
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	TEST_CHECK(!name && index == 0);
	line->value = 1;
	return 0;
}

static void open_model(Target *t, const char *name, std_bool restore)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	static const AthrillDeviceTargetOps ops = {
		.struct_size = sizeof(ops), .irq_set = irq_set, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = { .get_interrupt = interrupt };
	static Am1808Pwm pwm[2];
	start(t, &athrill_device_am1808_control_model, name, &node, &ops, &resources, restore);
	if (!strcmp(name, "ti,da850-syscfg0")) {
		pwm[restore].device.target = t;
		TEST_CHECK(am1808_syscfg_attach(t->device, &pwm[restore]) == 0);
	}
}

static void compare(const Target *a, const Target *b)
{
	const Control *x = a->device, *y = b->device;
	TEST_CHECK(x->first_key == y->first_key && x->unlocked == y->unlocked && x->warned == y->warned);
	TEST_CHECK(memcmp(x->registers, y->registers, sizeof(x->registers)) == 0);
}

static void step(Target *t, const Step *s)
{
	if (s->op == WRITE) {
		write_reg(t, s->offset, 4, (uint32)s->value);
	} else {
		TEST_CHECK(s->op == READ && read_reg(t, s->offset, 4) == s->value);
	}
}

int main(void)
{
	/* A module command can be pending while the old status is visible. */
	static const Step psc0[] = {
		{WRITE, 0xa24, 3, 0}, {READ, 0x824, 0xa00, 0}, {WRITE, 0x120, 1, 0},
		{READ, 0x824, 0x1e03, 0}, {WRITE, 0xa24, 2, 0}, {WRITE, 0x120, 1, 0}, {READ, 0x824, 0xe02, 0}
	};
	static const Step psc1[] = {
		{WRITE, 0xa7c, 0, 0}, {WRITE, 0x120, 1, 0}, {READ, 0x87c, 0x1e03, 0},
		{WRITE, 0x120, 2, 0}, {READ, 0x87c, 0xa00, 0}
	};
	static const Step pll0[] = {
		{WRITE, 0x110, 24, 0}, {WRITE, 0x168, 0x8001, 0}, {READ, 0x144, 32, 0},
		{WRITE, 0x138, 1, 0}, {READ, 0x144, 0, 0}, {READ, 0x150, 127, 0}, {READ, 0x110, 24, 0}
	};
	static const Step pll1[] = {
		{WRITE, 0x118, 0x8001, 0}, {READ, 0x144, 1, 0}, {WRITE, 0x138, 1, 0}, {READ, 0x150, 1, 0}
	};
	static const Step syscfg0[] = {
		{WRITE, 0x38, 0x83e70b13, 0}, {WRITE, 0x120, 1, 0}, {READ, 0x120, 0, 0},
		{WRITE, 0x3c, 0x95a4f1e0, 0}, {WRITE, 0x120, 3, 0}, {WRITE, 0x180, 0x1000, 0},
		{READ, 0x120, 3, 0}, {WRITE, 0x38, 0, 0}, {WRITE, 0x180, 0, 0}, {READ, 0x180, 0x1000, 0},
		{WRITE, 0x38, 0x83e70b13, 0}, {WRITE, 0x3c, 0x95a4f1e0, 0},
		{WRITE, 0x180, 0, 0}, {READ, 0x180, 0, 0}
	};
	static const Step syscfg1[] = {
		{WRITE, 0, 0x2000, 0}, {WRITE, 0xc, 17, 0}, {READ, 0, 0xa000, 0}, {READ, 0xc, 17, 0}
	};
	run("ti,da850-psc0", psc0, COUNT(psc0));
	run("ti,da850-psc1", psc1, COUNT(psc1));
	run("ti,da850-pll0", pll0, COUNT(pll0));
	run("ti,da850-pll1", pll1, COUNT(pll1));
	run("ti,da850-syscfg0", syscfg0, COUNT(syscfg0));
	run("ti,da850-syscfg1", syscfg1, COUNT(syscfg1));
	return 0;
}
