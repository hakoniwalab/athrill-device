/* F of spi-bus.md, for its own test and for those of the controllers.
 * The including file defines L(id), and prints with spi_bus_told() what a chip gets.
 * SPDX-License-Identifier: MIT
 */
#ifndef SPI_BUS_FORMULA_H
#define SPI_BUS_FORMULA_H

#include "part_check.h"

enum { BUS_CHIPS = 16 };

typedef struct {
	unsigned count;
	struct {
		unsigned number;	/* its chip select */
		std_bool gpio, active_high;
		std_bool selected;
		uint64 items, done_at;
	} chip[BUS_CHIPS];
} BusF;

/* A chip is selected (s), deselected (d), or gets a byte (b, with its number above the byte). */
static void spi_bus_told(char kind, unsigned number, uint8 byte)
{
	part_output(kind, kind == 'b' ? number << 8 | byte : number);
}

/* The chips of the tests answer the same to the same byte. */
static uint8 spi_bus_reply(unsigned number, uint8 byte)
{
	return byte ^ (uint8)(0xa5 - 0x4b * number);
}

static void spi_bus_want(BusF *bus, unsigned i, std_bool want)
{
	if (want && !bus->chip[i].selected) {
		L(G03);
		bus->chip[i].selected = TRUE;
		bus->chip[i].items = bus->chip[i].done_at = 0;
		spi_bus_told('s', bus->chip[i].number, 0);
	} else if (!want && bus->chip[i].selected) {
		L(G04);
		spi_bus_told('d', bus->chip[i].number, 0);
		bus->chip[i].selected = FALSE;
	}
}

static void spi_bus_f_select(BusF *bus, uint32 levels)
{
	L(G01);
	for (unsigned i = 0; i < bus->count; i++) {
		if (!bus->chip[i].gpio) {
			spi_bus_want(bus, i, !(levels >> bus->chip[i].number & 1));
		}
	}
}

static void spi_bus_f_edge(BusF *bus, unsigned i, std_bool pin)
{
	L(G02);
	spi_bus_want(bus, i, pin == bus->chip[i].active_high);
}

static uint8 spi_bus_f_exchange(BusF *bus, uint8 byte, uint64 t)
{
	for (unsigned i = 0; i < bus->count; i++) {
		if (bus->chip[i].selected) {
			L(G05);
			spi_bus_told('b', bus->chip[i].number, byte);
			bus->chip[i].items++;
			bus->chip[i].done_at = t;
			return spi_bus_reply(bus->chip[i].number, byte);
		}
	}
	L(G06);
	return 0xff;
}

static void spi_bus_f_x(const BusF *bus, PartX *to)
{
	part_x(to, "chip_count", bus->count);
	for (unsigned i = 0; i < bus->count; i++) {
		part_x(to, "chips.selected", bus->chip[i].selected);
		part_x(to, "selected", bus->chip[i].selected);
		part_x(to, "frame_items", bus->chip[i].items);
		part_x(to, "open", bus->chip[i].selected);
		part_x(to, "config.count_kind", 0);
		part_x(to, "config.count", 0);
		part_x(to, "config.circular", 0);
		part_x(to, "remaining", 0);
		part_x(to, "completed", bus->chip[i].items);
		part_x(to, "cycles", 0);
		part_x(to, "completion_time", bus->chip[i].done_at);
		part_x(to, "half_reported", 0);
		for (unsigned d = 0; d < 2; d++) {
			part_x(to, "fifo.fill", 0);
			part_x(to, "fifo.overflow", 0);
			part_x(to, "fifo.underflow", 0);
		}
	}
}

/* The channel's values that a bus never changes. channel.md needs them for other owners. */
#define SPI_BUS_AT_REST "config.count_kind", "config.count", "config.circular", "remaining", "cycles", "half_reported", \
	"fifo.fill", "fifo.overflow", "fifo.underflow"

#define SPI_BUS_NEEDLESS \
	{"limit chip_count", "a count other than that of the board is refused too"}, \
	{"limit config.count_kind", "it is only compared"}, \
	{"refuse SPI chip count differs from the connected bus", "nothing is loaded after it, so the frames would be lost silently"}

#endif
