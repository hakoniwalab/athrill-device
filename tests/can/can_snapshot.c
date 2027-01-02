/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and each of them matters or is refused. */
#include "can_world.h"

typedef StateField CanField;

#include SNAPSHOT

static std_bool on_bus;

static uint32 kept(const StateImage *image, uint32 reg)
{
	uint32 before = 0;
	for (uint32 i = 0; i < COUNT(registers); i++) {
		before += registers[i].keep && registers[i].offset < registers[reg].offset ? 1U : 0U;
	}
	return (uint32)image->words[state_image_find(image, "regs[n]", before)];
}

static uint32 one(const StateImage *image, const char *name)
{
	return (uint32)image->words[state_image_find(image, name, 0)];
}

/* How many mailboxes there are, in the blocks of 512 bytes. */
static uint32 mailboxes(const StateImage *image)
{
	uint32 count = 0;
	for (uint32 from = 0, block = 0; from < 16U * TEST_MAILBOXES; from += 512U, block++) {
		uint32 mask = block ? TEST_MBDSR1 : TEST_MBDSR0, size = 16U;
		if (kept(image, REG_MCR) & TEST_FDEN) {
			size = 8U + (8U << athrill_can_field(kept(image, REG_FDCTRL), mask));
		}
		count += (16U * TEST_MAILBOXES - from < 512U ? 16U * TEST_MAILBOXES - from : 512U) / size;
	}
	return count;
}

static std_bool allowed(const StateImage *image)
{
	uint32 mcr = kept(image, REG_MCR), sending = one(image, "sending"), locked = one(image, "locked");
	std_bool stops = (mcr & TEST_MDIS) || ((mcr & TEST_FRZ) && (mcr & TEST_HALT));
	if (stops ? one(image, "synced") != (sending != 0U) : sending && !one(image, "synced")) {
		return FALSE;
	}
	if (sending == ATHRILL_CAN_SENDS_TO_BUS && (!on_bus || (kept(image, REG_CTRL1) & TEST_LPB))) {
		return FALSE;
	}
	if (sending && one(image, "from") >= mailboxes(image)) {
		return FALSE;
	}
	if (sending && (one(image, "frame[at]") & 0x80000000U) && !(mcr & TEST_FDEN)) {
		return FALSE;
	}
	return locked == ATHRILL_CAN_NO_MAILBOX ? !one(image, "holds") : locked < mailboxes(image);
}

static void look(CanWorld *w)
{
	uint32 told = w->calls + w->ticks + w->submits + w->cancels + w->states;
	state_image_fields(model, w->instance, fields, COUNT(fields), allowed);
	TEST_CHECK(told == w->calls + w->ticks + w->submits + w->cancels + w->states);
}

/* All that an image can have at one time: a frame on its way, a locked mailbox, and one that waits for it. */
static void busy(CanWorld *w)
{
	AthrillDeviceBusFrame frame = {0};
	TEST_CHECK(!put(w, REG_IMASK1, 1));
	TEST_CHECK(!put_at(w, mailbox(1), SENDS | 2U << 16) && !put_at(w, mailbox(0), RECEIVES));
	run(w);
	frame.data = (const uint8 *)"ab";
	frame.size = 2;
	w->now += 100000U;
	if (w->bus) {
		TEST_CHECK(w->submits == 1U);
		for (uint32 n = 0; n < 2U; n++) {
			w->listener->received(w->instance, w->now, &frame);
			(void)get_at(w, mailbox(0));
		}
		w->listener->received(w->instance, w->now, &frame);
		w->listener->send_event(w->instance, w->now, REQUEST, ATHRILL_DEVICE_BUS_STARTED);
		TEST_CHECK(w->irq);
	}
}

int main(void)
{
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	for (uint32 bus = 0; bus < 2U; bus++) {
		CanWorld w;
		on_bus = bus;
		start_world(&w, (sint32)bus);
		look(&w);
		busy(&w);
		look(&w);
		model->destroy(w.instance);
	}
	return 0;
}
