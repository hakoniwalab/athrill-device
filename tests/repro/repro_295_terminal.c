/* Issue 295: the terminal of the PL011. SPDX-License-Identifier: MIT */
#define main pl011_test_main
#include "../test_pl011_uart.c"
#undef main
#include "repro.h"

/* A character that is taken from the terminal while a line of a file is just over */
static int taken_at_reset(void)
{
	char path[] = "/tmp/repro-295-XXXXXX";
	int fd = mkstemp(path);
	uint64 clock = 0U;
	uint32 i;
	char got[8] = {0};
	uint32 count = 0U;

	TEST_CHECK(fd >= 0 && write(fd, "A\n", 2U) == 2 && close(fd) == 0);
	rx_path = path;
	rx_prompt = "$";
	dev = make();
	wr(LCR_H, 0x70U);
	wr(CR, 0x301U);
	wr(DR, '$');		/* the prompt: the line of the file comes */
	send_keys("k", 1000000U);
	/* until the model has taken the k and still waits with it */
	for (i = 0U; (i < 5000U) && (*terminal != '\0'); i++) {
		(void)tick(clock);
		clock++;
	}
	TEST_CHECK(*terminal == '\0');
	while ((rd(FR) & 0x10U) == 0U) {
		got[count++] = (char)rd(DR);
	}
	TEST_CHECK(strchr(got, 'k') == NULL);	/* not received yet */
	rx_path = NULL;
	rx_prompt = NULL;
	TEST_CHECK(m->reset(dev) == 0);
	wr(LCR_H, 0x70U);
	wr(CR, 0x301U);
	count = 0U;
	memset(got, 0, sizeof(got));
	for (i = 0U; i < 5000U; i++) {
		(void)tick(clock);
		clock++;
	}
	while ((rd(FR) & 0x10U) == 0U) {
		got[count++] = (char)rd(DR);
	}
	(void)unlink(path);
	return repro_result(strchr(got, 'k') == NULL, "the k was taken from the terminal; after the reset the UART receives \"%s\"", got);
}

static const ReproCase cases[] = { { "taken-at-reset", taken_at_reset } };
REPRO_MAIN(cases)
