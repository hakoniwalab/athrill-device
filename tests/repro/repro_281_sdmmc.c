/* Issue 281: the SDMMC of the F7 and the H7. SPDX-License-Identifier: MIT */
#include "models.h"
#include "athrill_protocol_sd.h"

/* The card also takes a write (CMD24), and may refuse the end of a transfer. */
static sint32 card_command(void *context, uint32 index, uint32 argument, AthrillSdResponse *response);
static sint32 card_transfer_done(void *context);
#define card_command(...) card_command_base(__VA_ARGS__)
#define card_transfer_done(...) card_transfer_done_base(__VA_ARGS__)
#define main sdmmc_test_main
#include "../test_sdmmc_errors.c"
#undef main
#undef card_command
#undef card_transfer_done
#include "repro.h"

#define FIFOCNT	0x48U
#define FIFO	0x80U
#define RXDAVL	(1U << 21)

static std_bool refuse;
static Fixture f;

static sint32 card_command(void *context, uint32 index, uint32 argument, AthrillSdResponse *response)
{
	sint32 result = card_command_base(context, index, argument, response);

	if (index == 24U) {
		response->data = ATHRILL_SD_DATA_WRITE;
	}
	return result;
}
static sint32 card_transfer_done(void *context)
{
	return refuse ? -1 : card_transfer_done_base(context);
}

static uint32 status_at(uint64 clock)
{
	f.now = clock;
	tick(&f);
	return read_reg(&f, STA);
}
/* The clock of the end of a read of 512 bytes that starts at 0 */
static uint64 end_of_read(void)
{
	uint64 clock;

	reset_fixture(&f);
	start_read(&f, 512U);
	for (clock = 100U; clock < 1000000U; clock += 100U) {
		if ((status_at(clock) & DATAEND) != 0U) {
			break;
		}
	}
	reset_fixture(&f);
	return clock;
}

static void f7_write(uint32 length, uint32 bytes)
{
	uint32 i;

	write_reg(&f, DTIMER, 0xFFFFFFFFU);
	write_reg(&f, DLEN, length);
	write_reg(&f, DCTRL, (9U << 4) | F7_DTEN);
	issue_command(&f, 24U, TRUE, FALSE);
	for (i = 0U; i < (bytes / 4U); i++) {
		write_reg(&f, FIFO, 0x11223344U);
	}
}

/* All bytes are in; DTEN is cleared before they are sent. */
static int dten_in_write(void)
{
	uint32 status, data;

	create_fixture(&f, FALSE);
	f7_write(512U, 512U);
	write_reg(&f, DCTRL, 0U);
	status = read_reg(&f, STA);
	data = read_reg(&f, FIFO);
	return repro_result((status & RXDAVL) != 0U, "DTEN cleared in a write: STA 0x%x (RXDAVL 0x200000), FIFO reads 0x%x (0x11223344 was to be sent)",
		status, data);
}

static int cmd13(std_bool h7)
{
	uint32 status;

	create_fixture(&f, h7);
	start_read(&f, 512U);
	issue_command(&f, 13U, FALSE, FALSE);
	status = status_at(1000000U);
	return repro_result((status & DATAEND) == 0U, "CMD13 in a read: STA 0x%x (DATAEND 0x100, DTIMEOUT 0x8), the card's read called %u times",
		status, f.read_count);
}
static int f7_cmd13(void) { return cmd13(FALSE); }
static int h7_cmd13(void) { return cmd13(TRUE); }

/* The second read starts at half the time of the first. */
static int second_command(void)
{
	uint64 end;
	uint32 status;

	create_fixture(&f, FALSE);
	end = end_of_read();
	start_read(&f, 512U);
	(void)status_at(end / 2U);
	issue_command(&f, 18U, TRUE, FALSE);
	status = status_at(end);
	return repro_result((status & DATAEND) != 0U, "a read takes %llu clocks; a second starts at %llu: at %llu STA 0x%x (DATAEND 0x100)",
		(unsigned long long)end, (unsigned long long)(end / 2U), (unsigned long long)end, status);
}

static int less_dlen(void)
{
	uint32 status;

	create_fixture(&f, FALSE);
	f7_write(512U, 256U);
	write_reg(&f, DLEN, 256U);
	status = status_at(1000000U);
	return repro_result((status & DATAEND) == 0U, "256 of 512 bytes are in, then DLEN 256: STA 0x%x (DATAEND 0x100)", status);
}

static int done_refused(std_bool h7)
{
	uint32 status;

	create_fixture(&f, h7);
	refuse = TRUE;
	start_read(&f, 512U);
	status = status_at(1000000U);
	return repro_result((status & DATAEND) != 0U, "the card refuses the end of the transfer: STA 0x%x (DATAEND 0x100)", status);
}
static int f7_refused(void) { return done_refused(FALSE); }
static int h7_refused(void) { return done_refused(TRUE); }

static int byte_of_fifo(void)
{
	uint64 value = 0U;
	uint32 before;

	create_fixture(&f, FALSE);
	start_read(&f, 512U);
	(void)status_at(1000000U);
	before = read_reg(&f, FIFOCNT);
	(void)model->mmio->read(f.device, f.base + FIFO, 1U, &value);
	(void)model->mmio->read(f.device, f.base + FIFO, 1U, &value);
	return repro_result((before - read_reg(&f, FIFOCNT)) > 1U, "two reads of 1 byte: FIFOCNT from %u to %u words", before, read_reg(&f, FIFOCNT));
}

static int idma_failed(void)
{
	uint32 status;

	create_fixture(&f, TRUE);
	start_read(&f, 512U);
	reset_fixture(&f);
	write_reg(&f, DLEN, 512U);
	write_reg(&f, IDMABASE0, 0x90000000U);
	write_reg(&f, IDMACTRL, H7_IDMAEN);
	issue_command(&f, 18U, TRUE, FALSE);
	write_reg(&f, DCTRL, (9U << 4) | H7_DTDIR);
	status = status_at(1000000U);
	return repro_result((status & DATAEND) != 0U, "IDMABASE0 where no memory is: STA 0x%x (DATAEND 0x100, IDMATE 0x8000000)", status);
}

static int base_changed(void)
{
	create_fixture(&f, TRUE);
	start_read(&f, 512U);
	write_reg(&f, IDMABASE0, f.ram_base + 1024U);
	(void)status_at(1000000U);
	return repro_result(f.memory[0] != 0x5AU, "IDMABASE0 changed in the read: the old buffer has %02x, the new one %02x (5a is the card's)",
		f.memory[0], f.memory[1024]);
}

static int idmaen_again(void)
{
	uint64 end;
	uint32 status;

	create_fixture(&f, TRUE);
	end = end_of_read();
	start_read(&f, 512U);
	(void)status_at(end / 2U);
	write_reg(&f, IDMACTRL, 0U);
	write_reg(&f, IDMACTRL, H7_IDMAEN);
	status = status_at(end);
	return repro_result((status & DATAEND) == 0U, "a read takes %llu clocks; IDMAEN 0 and 1 at %llu: at %llu STA 0x%x (DATAEND 0x100, DPSMACT 0x1000)",
		(unsigned long long)end, (unsigned long long)(end / 2U), (unsigned long long)end, status);
}

static const ReproCase cases[] = {
	{ "f7-dten-in-write", dten_in_write }, { "f7-cmd13-in-data", f7_cmd13 }, { "h7-cmd13-in-data", h7_cmd13 },
	{ "f7-second-command", second_command }, { "f7-less-dlen", less_dlen }, { "f7-done-refused", f7_refused },
	{ "h7-done-refused", h7_refused }, { "f7-byte-of-fifo", byte_of_fifo }, { "h7-idma-failed", idma_failed },
	{ "h7-base-changed", base_changed }, { "h7-idmaen-again", idmaen_again },
};
REPRO_MAIN(cases)
