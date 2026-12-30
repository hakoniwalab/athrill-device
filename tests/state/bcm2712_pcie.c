/* SPDX-License-Identifier: MIT */
#include "pcie_link.h"
#include "state_check.h"

static void restore(Link *from, Link *to)
{
	open_link(to, TRUE);
	state_check(port->state, from->root, to->root);
	state_check(rp1->state, from->child, to->child);
	TEST_CHECK(to->writes == 0U);
}

static void finish_probe(Link *link)
{
	TEST_CHECK(rd(link, 0x8014U) == 0xFFC00000U);
	assign(link);
	TEST_CHECK(read_at(link, CHIP, 4U) == 0x20001927U);
}

static void finish_pending(Link *link)
{
	TEST_CHECK(read_at(link, RAM, 4U) == 0x11223344U);
	TEST_CHECK(read_at(link, TABLE + 0x2000U, 4U) == 1U);
	write_at(link, TABLE + 12U, 4U, 0U);
	write_at(link, TABLE + 12U, 4U, 0U);
	TEST_CHECK(link->writes == 1U && link->address == MSI_TARGET && link->data == 0x12345678U);
	TEST_CHECK(read_at(link, TABLE + 0x2000U, 4U) == 0U);
}

static void finish_reset(Link *link)
{
	TEST_CHECK(rd(link, 0x4068U) == 0x80U && rd(link, 0x8000U) == 0xDEADDEADU);
	wr(link, 0x4064U, 4U);
	TEST_CHECK(rd(link, 0x8014U) == 0U);
	assign(link);
	TEST_CHECK(read_at(link, RAM, 4U) == 0U && read_at(link, TABLE + 12U, 4U) == 1U);
	TEST_CHECK(read_at(link, TABLE + 0x2000U, 4U) == 0U);
}

static void probe(Link *first)
{
	Link second;

	wr(first, 0x8014U, UINT32_MAX);
	restore(first, &second);
	finish_probe(first);
	finish_probe(&second);
	close_link(&second);
}

static void pending(Link *first)
{
	Link second;

	assign(first);
	write_at(first, RAM, 4U, 0x11223344U);
	message(first, 0U);
	write_at(first, CFG, 4U, ENABLE);
	line(first, 0U, TRUE);
	restore(first, &second);
	finish_pending(first);
	finish_pending(&second);
	close_link(&second);
}

static void finish_waiting(Link *link, std_bool high)
{
	uint32 before = link->writes;

	TEST_CHECK(read_at(link, CFG, 4U) == (ENABLE | IACK_EN));
	TEST_CHECK(link->bus->irq_is_active(link->target, (AthrillDeviceIrqLine){0U}) == high);
	write_at(link, SET, 4U, IACK);
	TEST_CHECK(link->writes == before + (high ? 1U : 0U));
	if (!high) {
		line(link, 0U, TRUE);
		TEST_CHECK(link->writes == before + 1U);
	}
}

static void finish_edge(Link *link)
{
	uint32 before = link->writes;

	TEST_CHECK(read_at(link, CFG, 4U) == ENABLE);
	line(link, 0U, TRUE);
	TEST_CHECK(link->writes == before);
	line(link, 0U, FALSE);
	line(link, 0U, TRUE);
	TEST_CHECK(link->writes == before + 1U);
}

static void refuse(void *context, const char *reason)
{
	StateBuffer *buffer = context;

	TEST_CHECK(reason != NULL);
	buffer->refused = 1;
}

static void invalid_wait(Link *link)
{
	static const uint8 invalid[] = {ENABLE, IACK_EN};
	StateBuffer buffer = {0};
	AthrillStateIo io = state_io(&buffer, ATHRILL_STATE_SAVE);

	rp1->state->fields(link->child, &io);
	/* The last vector ends with four bytes of configuration and one waiting byte. */
	buffer.data[buffer.size - 1U] = 1U;
	for (uint32 i = 0U; i < sizeof(invalid); i++) {
		buffer.data[buffer.size - 5U] = invalid[i];
		io = state_io(&buffer, ATHRILL_STATE_CHECK);
		io.refuse = refuse;
		rp1->state->fields(link->child, &io);
		TEST_CHECK(buffer.refused);
	}
	free(buffer.data);
}

static void interrupt_state(Link *first, uint32 cfg, std_bool high)
{
	Link second;

	wr(first, 0x4064U, 0U);
	wr(first, 0x4064U, 4U);
	assign(first);
	message(first, 0U);
	write_at(first, TABLE + 12U, 4U, 0U);
	line(first, 0U, FALSE);
	write_at(first, CFG, 4U, cfg);
	line(first, 0U, TRUE);
	line(first, 0U, high);
	restore(first, &second);
	if (cfg & IACK_EN) {
		finish_waiting(first, high);
		finish_waiting(&second, high);
	} else {
		finish_edge(first);
		finish_edge(&second);
	}
	close_link(&second);
}

int main(int argc, char **argv)
{
	Link first, second;

	TEST_CHECK(argc == 2);
	open_link(&first, TRUE);
	windows(&first);
	wr(&first, 0x4064U, 4U);
	if (strcmp(argv[1], "rp1") == 0) {
		pending(&first);
		interrupt_state(&first, ENABLE | IACK_EN, TRUE);
		interrupt_state(&first, ENABLE | IACK_EN, FALSE);
		interrupt_state(&first, ENABLE, TRUE);
		invalid_wait(&first);
	} else {
		probe(&first);
	}
	wr(&first, 0x4064U, 0U);
	restore(&first, &second);
	finish_reset(&first);
	finish_reset(&second);
	close_link(&second);
	close_link(&first);
	return 0;
}
