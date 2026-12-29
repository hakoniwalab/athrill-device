/*
 * See spi_bus.h.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "spi_bus.h"

#include <string.h>

static uint64 bus_now(const SpiBus *bus)
{
	return bus->target_ops->time_now(bus->target);
}

static void channel_select(void *context, uint64 time)
{
	SpiBusChip *chip = context;
	(void)time;
	chip->ops->set_chip_select(chip->instance, TRUE);
}

static sint32 channel_exchange(void *context, uint8 transmitted, uint8 *received, uint64 time)
{
	SpiBusChip *chip = context;
	(void)time;
	*received = chip->ops->exchange_byte(chip->instance, transmitted);
	return 0;
}

static void channel_deselect(void *context, uint64 time)
{
	SpiBusChip *chip = context;
	(void)time;
	chip->ops->set_chip_select(chip->instance, FALSE);
}

static const AthrillSpiChildOps channel_child_ops = {
	channel_select, channel_exchange, channel_deselect
};

/* A chip-select line changed: low selects (as the target's pins_changed). */
static void select_chip(SpiBusChip *chip, std_bool level, uint64 now)
{
	std_bool selected = level ? FALSE : TRUE;
	uint32 index = (uint32)(chip - chip->bus->chips);
	if (selected == chip->selected) {
		return;
	}
	if (selected) {
		if (athrill_spi_select(chip->protocol, index, now) == 1) {
			chip->selected = TRUE;
		}
	} else {
		(void)athrill_spi_deselect(chip->protocol, now);
		chip->selected = FALSE;
	}
}

static void chip_select_edge(void *instance, std_bool level)
{
	SpiBusChip *chip = instance;
	select_chip(chip, level, bus_now(chip->bus));
}

static sint32 attach(SpiBus *bus, uint32 chip_select,
	const AthrillDeviceSpiPeripheralOps *ops, void *instance)
{
	AthrillChannelConfig config = {0};
	SpiBusChip *chip;
	if (bus->chip_count >= SPI_BUS_CHIPS || ops == NULL ||
	    ops->set_chip_select == NULL || ops->exchange_byte == NULL) {
		return -1;
	}
	chip = &bus->chips[bus->chip_count];
	memset(chip, 0, sizeof(*chip));
	chip->bus = bus;
	chip->chip_select = chip_select;
	chip->ops = ops;
	chip->instance = instance;
	config.peripheral_width = 1U;
	config.memory_width = 1U;
	config.capacity = 1U;
	config.threshold = 1U;
	config.burst = 1U;
	config.selection.kind = ATHRILL_CHANNEL_SELECT_CHIP;
	config.selection.value = bus->chip_count;
	config.count_kind = ATHRILL_CHANNEL_COUNT_SELECTION;
	config.directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE;
	if (athrill_channel_create(&config, &chip->channel) != 0 ||
	    athrill_spi_protocol_create(chip->channel, &channel_child_ops, chip,
		&chip->protocol) != 0) {
		athrill_spi_protocol_destroy(chip->protocol);
		athrill_channel_destroy(chip->channel);
		return -1;
	}
	bus->chip_count++;
	return 0;
}

static sint32 connect_chips(SpiBus *bus, const AthrillDeviceConnectArgs *args,
	std_bool allow_hardware)
{
	uint32 chip_select;
	uint32 limit = allow_hardware ? 8U : SPI_BUS_CHIPS;
	for (chip_select = 0U; chip_select < limit; chip_select++) {
		const AthrillDeviceSpiPeripheralOps *ops;
		void *instance;
		if (args->resources->get_spi_peripheral(args->context, chip_select,
			&ops, &instance) != 0) {
			continue;
		}
		if (attach(bus, chip_select, ops, instance) != 0) {
			return -1;
		}
		SpiBusChip *chip = &bus->chips[bus->chip_count - 1U];
		if (args->resources->get_gpio(args->context, "cs-gpios", chip_select, &chip->line) != 0) {
			if (allow_hardware) {
				continue;
			}
			return -1;
		}
		chip->gpio_select = TRUE;
		if (args->resources->watch_gpio(args->context, chip->line, chip_select_edge, chip) != 0) {
			return -1;
		}
	}
	return 0;
}

sint32 spi_bus_connect(SpiBus *bus, const AthrillDeviceConnectArgs *args)
{
	return connect_chips(bus, args, FALSE);
}

sint32 spi_bus_connect_master(SpiBus *bus, const AthrillDeviceConnectArgs *args)
{
	return connect_chips(bus, args, TRUE);
}

void spi_bus_select(SpiBus *bus, uint32 levels, uint64 now)
{
	for (uint32 i = 0; i < bus->chip_count; i++) {
		SpiBusChip *chip = &bus->chips[i];
		if (!chip->gpio_select) {
			select_chip(chip, (levels & (1U << chip->chip_select)) != 0, now);
		}
	}
}

void spi_bus_destroy(SpiBus *bus)
{
	uint32 i;
	for (i = 0U; i < bus->chip_count; i++) {
		athrill_spi_protocol_destroy(bus->chips[i].protocol);
		athrill_channel_destroy(bus->chips[i].channel);
	}
	bus->chip_count = 0U;
}

void spi_bus_state(SpiBus *bus, const AthrillStateIo *io)
{
	uint32 attached = bus->chip_count;
	uint32 count = ATHRILL_STATE_U32(io, bus, chip_count, SPI_BUS_CHIPS);
	if (count != attached) {
		if (io->mode == ATHRILL_STATE_LOAD) {
			bus->chip_count = attached;
		}
		io->refuse(io->context, "SPI chip count differs from the connected bus");
		return;
	}
	for (uint32 i = 0; i < count; i++) {
		ATHRILL_STATE_BOOL(io, bus, chips[i].selected);
		athrill_spi_protocol_state(bus->chips[i].protocol, io);
	}
}

void spi_bus_loaded(SpiBus *bus)
{
	for (uint32 i = 0; i < bus->chip_count; i++) {
		athrill_spi_protocol_loaded(bus->chips[i].protocol);
	}
}

void spi_bus_reset(SpiBus *bus)
{
	uint32 i;
	for (i = 0U; i < bus->chip_count; i++) {
		if (bus->chips[i].selected) {
			(void)athrill_spi_deselect(bus->chips[i].protocol, bus_now(bus));
			bus->chips[i].selected = FALSE;
		}
	}
}

uint8 spi_bus_exchange(SpiBus *bus, uint8 mosi)
{
	return spi_bus_exchange_at(bus, mosi, bus_now(bus));
}

uint8 spi_bus_exchange_at(SpiBus *bus, uint8 mosi, uint64 now)
{
	uint32 i;
	uint8 miso;
	for (i = 0U; i < bus->chip_count; i++) {
		if (bus->chips[i].selected) {
			if (athrill_spi_exchange(bus->chips[i].protocol, mosi, &miso,
				now) == 0) {
				return miso;
			}
			return 0xFFU;
		}
	}
	return 0xFFU;
}
