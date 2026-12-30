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
	message(first);
	rp1_msix_send(first->child, 0U);
	restore(first, &second);
	finish_pending(first);
	finish_pending(&second);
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
