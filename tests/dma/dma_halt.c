/* SPDX-License-Identifier: MIT */
/* HALT after an error (E02, E03). The order of the writes is the one of NuttX's error handler. */
#include "dma_registers.h"

enum { BAD = 11, GOOD = 5, BAD_SOURCE = 4, GOOD_SOURCE = 9 };

static const uint32 error_line = 1U << (TEST_INTERRUPTS - 1U);

static std_bool halted(DmaWorld *w)
{
	return (get_reg(w, REG_CR, 0) & TEST_HALT) != 0U;
}

static uint32 moved(DmaWorld *w)
{
	uint32 before = w->writes;
	(void)tick(w);
	return w->writes - before;
}

/* Channel BAD has CITER 0 and its request, channel GOOD a request that goes on for ever. */
static void start(DmaWorld *w, uint32 cr)
{
	TEST_CHECK(!model->reset(w->instance));
	w->raised = 0;
	w->lowered = 0;
	set_reg(w, REG_CR, 0, cr);
	configure(w, BAD, 1, TEST_INTMAJOR | TEST_DREQ);
	set_reg(w, REG_CITER, BAD, 0);
	configure(w, GOOD, 1, 0);
	set_reg(w, REG_CHCFG, BAD, TEST_ENBL | BAD_SOURCE);
	set_reg(w, REG_CHCFG, GOOD, TEST_ENBL | GOOD_SOURCE);
	send_request(w, BAD_SOURCE, TRUE);
	send_request(w, GOOD_SOURCE, TRUE);
	set_reg(w, REG_SEEI, 0, BAD);
	set_reg(w, REG_SERQ, 0, BAD);
}

static void fails(DmaWorld *w)
{
	TEST_CHECK(moved(w) == 0U);
	TEST_CHECK(get_reg(w, REG_ERR, 0) == 1U << BAD);
	TEST_CHECK((get_reg(w, REG_ES, 0) & ~TEST_ERRCHN) == (TEST_VLD | TEST_NCE));
}

static void pair(DmaWorld *w)
{
	/* The error is there again before CEEI: the handler is called twice, then all is well. */
	start(w, TEST_GRP1PRI | TEST_HOE);
	fails(w);
	TEST_CHECK(halted(w) && (w->high & error_line));
	set_reg(w, REG_SERQ, 0, GOOD);
	TEST_CHECK(moved(w) == 0U);
	set_reg(w, REG_CERR, 0, BAD);
	TEST_CHECK(!halted(w) && !(w->high & error_line));
	w->raised = 0;
	fails(w);
	TEST_CHECK(halted(w) && (w->raised & error_line));
	set_reg(w, REG_CEEI, 0, BAD);
	set_reg(w, REG_CERQ, 0, BAD);
	set_reg(w, REG_CSR, BAD, 0);
	TEST_CHECK(moved(w) == 0U && halted(w));
	set_reg(w, REG_CERR, 0, BAD);
	TEST_CHECK(!halted(w) && !get_reg(w, REG_ERR, 0));
	TEST_CHECK(moved(w) > 0U && !get_reg(w, REG_ERR, 0));
}

static void unheard(DmaWorld *w)
{
	/* The error is there again between CEEI and CERQ: nobody is told until the next SEEI. */
	start(w, TEST_GRP1PRI | TEST_HOE);
	fails(w);
	set_reg(w, REG_SERQ, 0, GOOD);
	set_reg(w, REG_CERR, 0, BAD);
	set_reg(w, REG_CEEI, 0, BAD);
	w->raised = 0;
	fails(w);
	set_reg(w, REG_CERQ, 0, BAD);
	set_reg(w, REG_CSR, BAD, 0);
	for (uint32 i = 0; i < 1000U; i++) {
		TEST_CHECK(moved(w) == 0U && halted(w));
	}
	/* The driver sends again, with a good descriptor. */
	configure(w, BAD, 1, TEST_INTMAJOR | TEST_DREQ);
	TEST_CHECK(!(w->raised & error_line));
	set_reg(w, REG_SEEI, 0, BAD);
	TEST_CHECK((w->raised & error_line) && halted(w));
	set_reg(w, REG_CERR, 0, BAD);
	TEST_CHECK(!halted(w) && moved(w) > 0U);
}

static void last_error(DmaWorld *w)
{
	/* HALT goes with the last bit of ERR, by CERR, by all of them at once, or by a write to ERR. */
	for (uint32 way = 0; way < 3U; way++) {
		start(w, TEST_GRP1PRI);
		configure(w, 20, 1, 0);
		set_reg(w, REG_CITER, 20, 0);
		set_reg(w, REG_SSRT, 0, 20);
		TEST_CHECK(moved(w) == 0U && !halted(w));
		TEST_CHECK(get_reg(w, REG_ERR, 0) == (1U << BAD | 1U << 20));
		set_reg(w, REG_CR, 0, TEST_GRP1PRI | TEST_HOE | TEST_HALT);
		set_reg(w, REG_CERQ, 0, BAD);
		if (way == 0U) {
			set_reg(w, REG_CERR, 0, BAD);
			TEST_CHECK(halted(w) && get_reg(w, REG_ERR, 0) == 1U << 20);
			set_reg(w, REG_CERR, 0, BAD);
			TEST_CHECK(halted(w));
			set_reg(w, REG_CERR, 0, 20U | TEST_NOP);
			TEST_CHECK(halted(w));
			set_reg(w, REG_CERR, 0, 20);
		} else if (way == 1U) {
			set_reg(w, REG_CERR, 0, TEST_COMMAND_ALL);
		} else {
			set_reg(w, REG_ERR, 0, 1U << 20);
			TEST_CHECK(halted(w) && get_reg(w, REG_ERR, 0) == 1U << BAD);
			set_reg(w, REG_ERR, 0, 1U << BAD);
		}
		TEST_CHECK(!halted(w) && !get_reg(w, REG_ERR, 0));
	}
}

static void by_the_program(DmaWorld *w)
{
	/* U17 : without an error HALT is the program's own. */
	start(w, TEST_GRP1PRI | TEST_HOE | TEST_HALT);
	set_reg(w, REG_SERQ, 0, GOOD);
	set_reg(w, REG_CERQ, 0, BAD);
	set_reg(w, REG_CERR, 0, BAD);
	set_reg(w, REG_CERR, 0, TEST_COMMAND_ALL);
	set_reg(w, REG_ERR, 0, UINT32_MAX);
	TEST_CHECK(moved(w) == 0U && halted(w));
	set_reg(w, REG_CR, 0, TEST_GRP1PRI | TEST_HOE);
	TEST_CHECK(moved(w) > 0U);
	/* With HOE 0 an error neither sets nor clears it. */
	start(w, TEST_GRP1PRI);
	fails(w);
	TEST_CHECK(!halted(w));
	set_reg(w, REG_CR, 0, TEST_GRP1PRI | TEST_HALT);
	set_reg(w, REG_CERQ, 0, BAD);
	set_reg(w, REG_CERR, 0, BAD);
	TEST_CHECK(halted(w) && !get_reg(w, REG_ERR, 0));
}

int main(void)
{
	DmaWorld w;
	start_world(&w);
	pair(&w);
	unheard(&w);
	last_error(&w);
	by_the_program(&w);
	model->destroy(w.instance);
	return 0;
}
