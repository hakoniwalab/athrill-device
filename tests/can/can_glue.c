/* SPDX-License-Identifier: MIT */
/* What joins a part to the shared C: its addresses and fields, its line and its bus. */
#include "can_world.h"

static void settings_test(CanWorld *w)
{
	const AthrillCanLayout *l = ((const AthrillCanMailboxes *)w->instance)->layout;
	static AthrillCanLayout whole;
	for (uint32 i = 0; i < COUNT(settings); i++) {
		memcpy((uint8 *)&whole + settings[i].offset, &settings[i].value, sizeof(uint32));
	}
	for (uint32 i = 0; i < COUNT(registers); i++) {
		uint32 n = registers[i].offset / 4U;
		whole.reset[n] = registers[i].reset;
		whole.keep[n] = registers[i].keep;
		whole.refuse[n] = registers[i].refuse;
		whole.stopped[n] = registers[i].stopped;
	}
	for (size_t at = 0; at < sizeof(whole); at += sizeof(uint32)) {	/* nothing but uint32 */
		uint32 ours, theirs;
		memcpy(&ours, (const uint8 *)&whole + at, sizeof(ours));
		memcpy(&theirs, (const uint8 *)l + at, sizeof(theirs));
		TEST_CHECK(ours == theirs);
	}
}

/* A register that the table has, and what is no register. */
static std_bool named(uint32 offset, std_bool *is_register)
{
	for (uint32 i = 0; i < COUNT(registers); i++) {
		if (registers[i].offset == offset && (registers[i].keep || registers[i].dynamic)) {
			*is_register = TRUE;
			return TRUE;
		}
	}
	*is_register = FALSE;
	return offset - TEST_RAM < 16U * TEST_MAILBOXES || offset - TEST_RXIMR < 4U * TEST_MAILBOXES;
}

static void window(CanWorld *w)
{
	uint64 value = 73;
	for (uint32 offset = 0; offset < TEST_MINIMUM_REGION; offset += 4U) {
		std_bool is_register, is_there = named(offset, &is_register);
		for (uint32 size = 0; size <= 8U; size++) {
			for (uint32 lane = 0; lane < 4U; lane++) {
				std_bool ok = is_there && (size == 1U || size == 2U || size == 4U) && lane % size == 0U;
				TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset + lane, size, &value) == (ok ? 0 : -1));
				TEST_CHECK(ok || model->mmio->write(w->instance, regions[0] + offset + lane, size, 0) == -1);
			}
		}
		if (is_register) {
			TEST_CHECK(model->mmio->write(w->instance, regions[0] + offset, 2, 0) == -1);
		}
	}
	TEST_CHECK(model->mmio->read(w->instance, regions[0] - 4U, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, regions[0] + TEST_MINIMUM_REGION, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, regions[0], 4, NULL) == -1);
	TEST_CHECK(!model->reset(w->instance));
}

/* Each bit alone, while the part is stopped and while it runs. */
static void bits(CanWorld *w, uint32 reg, std_bool runs)
{
	const CanRegister *r = &registers[reg];
	uint32 before, keep = r->keep & ~(runs ? r->stopped : 0U);
	TEST_CHECK(!model->reset(w->instance));
	TEST_CHECK((get(w, reg) & ~r->dynamic) == r->reset);
	if (runs) {
		run(w);
	}
	if (reg == REG_MCR || reg == REG_ESR1 || reg == REG_IFLAG1 || reg == REG_IFLAG2 || !r->keep) {
		return;
	}
	before = get(w, reg);
	for (uint32 b = 0; b < 32U; b++) {
		uint32 bit = 1U << b;
		if (bit & r->refuse) {
			TEST_CHECK(put(w, reg, bit) == -1 && get(w, reg) == before);
			continue;
		}
		TEST_CHECK(!put(w, reg, bit | 1ULL << 32));
		before = (before & ~keep) | (bit & keep);
		TEST_CHECK(get(w, reg) == before);
	}
}

/* MCR starts and stops the part itself, so each of its bits is tried from a reset. */
static void control(CanWorld *w)
{
	const CanRegister *r = &registers[REG_MCR];
	for (uint32 b = 0; b < 32U; b++) {
		for (uint32 runs = 0; runs < 2U; runs++) {
			uint32 bit = 1U << b, before, keep = r->keep & ~(runs ? r->stopped : 0U);
			TEST_CHECK(!model->reset(w->instance));
			if (runs) {
				run(w);
			}
			before = get(w, REG_MCR) & r->keep;
			if (bit & r->refuse) {
				TEST_CHECK(put(w, REG_MCR, bit) == -1 && (get(w, REG_MCR) & r->keep) == before);
			} else if (bit != TEST_SOFTRST) {
				TEST_CHECK(!put(w, REG_MCR, bit) && (get(w, REG_MCR) & r->keep) == ((before & ~keep) | (bit & keep)));
			}
		}
	}
}

/* The line of the interrupt, and a frame to the bus from the last mailbox of the chip. */
static void wiring(CanWorld *w)
{
	uint32 n = TEST_MAILBOXES - 1U, flag = n / 32U ? REG_IFLAG2 : REG_IFLAG1, mask = n / 32U ? REG_IMASK2 : REG_IMASK1;
	TEST_CHECK(!model->reset(w->instance));
	w->submits = w->calls = w->ticks = 0;
	TEST_CHECK(!put(w, REG_MCR, registers[REG_MCR].reset | TEST_MAXMB) && !put(w, mask, 1U << (n % 32U)));
	run(w);
	TEST_CHECK(w->state == (ATHRILL_DEVICE_BUS_CAN_RECEIVE | ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE) && !w->submits && w->ticks);
	TEST_CHECK(!put_at(w, mailbox(n), SENDS) && w->submits == 1U && !w->calls);
	w->listener->send_event(w->instance, w->now, REQUEST, ATHRILL_DEVICE_BUS_STARTED);
	w->now += 1000U;
	w->listener->send_event(w->instance, w->now, REQUEST, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(w->irq && w->calls == 1U && get(w, flag) == 1U << (n % 32U));
	TEST_CHECK(tick(w) == 1U && w->calls == 2U);
	w->handling = TRUE;
	TEST_CHECK(tick(w) == 1U && w->calls == 2U);
	w->handling = FALSE;
	TEST_CHECK(!put(w, flag, 1U << (n % 32U)) && !w->irq && tick(w) == ATHRILL_DEVICE_NO_EVENT);
}

int main(void)
{
	CanWorld w;
	start_world(&w, 1);
	settings_test(&w);
	window(&w);
	for (uint32 reg = 0; reg < COUNT(registers); reg++) {
		if (registers[reg].keep || registers[reg].dynamic) {	/* one that the part has */
			bits(&w, reg, FALSE);
			bits(&w, reg, TRUE);
		}
	}
	control(&w);
	wiring(&w);
	model->destroy(w.instance);
	return 0;
}
