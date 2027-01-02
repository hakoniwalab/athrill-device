/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and a transfer that was cut in two goes on as if it was not. */
#include "i2c_world.h"

typedef StateField I2cField;

#include SNAPSHOT

static std_bool pass(I2cWorld *w, StateImage *image, AthrillStateMode mode)
{
	uint32 told = w->calls + w->ticks + w->starts + w->stops;
	std_bool dma = w->dma, ok = state_image_pass(model, w->instance, image, mode);
	TEST_CHECK(told == w->calls + w->ticks + w->starts + w->stops && dma == w->dma);
	return ok;
}

static std_bool allowed(const StateImage *image)
{
	for (uint32 at = 0; at < image->cursor; at++) {
		uint32 command = (uint32)image->words[at] >> 8;
		if (!strcmp(image->names[at], "tx.words[at]") && command > 5U) {
			return FALSE;
		}
		if (!strcmp(image->names[at], "word")) {
			uint32 step = (uint32)image->words[state_image_find(image, "step", 0)];
			if (step == ATHRILL_I2C_ADDRESS ? command != 4U && command != 5U : command != 0U) {
				return FALSE;
			}
		}
	}
	return TRUE;
}

static void look(I2cWorld *w)
{
	std_bool dma = w->dma, high = w->irq;
	state_image_fields(model, w->instance, fields, COUNT(fields), allowed);
	TEST_CHECK(dma == w->dma && high == w->irq);
}

static void begin(I2cWorld *w)
{
	start_master(w, TEST_AUTOSTOP);
	TEST_CHECK(!put(w, REG_IER, TEST_SDF | TEST_RDF) && !put(w, REG_DER, TEST_RDDE));
	TEST_CHECK(!put(w, REG_TDR, START | CHIP << 1) && !put(w, REG_TDR, 0x5a));
	TEST_CHECK(!put(w, REG_TDR, START | CHIP << 1 | 1U) && !put(w, REG_TDR, RECEIVE | 2U));
}

/* The chip is a part of its own, so its side of the transfer goes along. */
static void move(I2cWorld *from, I2cWorld *to)
{
	StateImage image = {0};
	TEST_CHECK(pass(from, &image, ATHRILL_STATE_SAVE) && pass(to, &image, ATHRILL_STATE_LOAD));
	I2cWorld here = *to;
	*to = *from;
	to->instance = here.instance;
	to->node = here.node;
}

int main(void)
{
	enum { LENGTH = 57 };	/* 10 + 9 + 10 + 3 * 9 + 1 periods */
	I2cWorld w, other;
	start_world(&w);
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	look(&w);
	for (uint32 n = 0; n < TEST_DEPTH; n++) {
		TEST_CHECK(!put(&w, REG_TDR, n));
	}
	look(&w);
	model->destroy(w.instance);
	for (uint32 at = 0; at < LENGTH; at++) {
		start_world(&w);
		start_world(&other);
		/* Buffers that begin at another place. */
		TEST_CHECK(!put(&other, REG_CR, TEST_MEN) && !put(&other, REG_TDR, STOP) && !model->reset(other.instance));
		begin(&w);
		for (w.now = 0; w.now < at * PERIOD; w.now++) {
			(void)tick(&w);
		}
		(void)tick(&w);
		if (at % 5U == 0U || at == LENGTH - 1U) {
			look(&w);
		}
		I2cWorld *worlds[2] = {&w, &other};
		move(&w, &other);
		for (uint32 i = 0; i < 2U; i++) {
			I2cWorld *one = worlds[i];
			one->now = LENGTH * PERIOD - 1U;
			TEST_CHECK(get(one, REG_SR) == (TEST_TDF | TEST_RDF | TEST_EPF | TEST_MBF | TEST_BBF) && one->irq && one->dma);
			one->now++;
			TEST_CHECK(get(one, REG_SR) == (TEST_TDF | TEST_RDF | TEST_EPF | TEST_SDF) && one->starts == 0x101U && one->stops == 1U);
			TEST_CHECK(one->sent == 1U && one->seen[0] == 0x5aU && one->read == 3U && get(one, REG_FSR) == field(TEST_RXCOUNT, 3));
			TEST_CHECK(get(one, REG_RDR) == 0xa0U && get(one, REG_RDR) == 0xa1U && get(one, REG_RDR) == 0xa2U && !one->dma);
			TEST_CHECK(one->irq && !put(one, REG_SR, TEST_SDF) && !one->irq && tick(one) == ATHRILL_DEVICE_NO_EVENT);
			model->destroy(one->instance);
		}
	}
	return 0;
}
