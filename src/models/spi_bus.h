/*
 * Each SPI controller has its own table of Devicetree children found with
 * get_spi_peripheral. Active-low chip selects use cs-gpios or, on controllers
 * that support them, hardware lines. Ported from athrill-target-stm32's
 * stm32_spi.c chip table.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_SPI_BUS_H
#define ATHRILL_DEVICE_SPI_BUS_H

#include "athrill_device_if.h"
#include "athrill_protocol_spi.h"

#define SPI_BUS_CHIPS	16U

typedef struct SpiBus SpiBus;

typedef struct {
	SpiBus *bus;
	uint32 chip_select;
	const AthrillDeviceSpiPeripheralOps *ops;
	void *instance;
	AthrillChannel *channel;
	AthrillSpiProtocol *protocol;
	std_bool selected;
	std_bool gpio_select;
	AthrillDeviceGpioLine line;
} SpiBusChip;

struct SpiBus {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	SpiBusChip chips[SPI_BUS_CHIPS];
	uint32 chip_count;
};

/* The children and their chip-select lines, at the controller's connect. */
sint32 spi_bus_connect(SpiBus *bus, const AthrillDeviceConnectArgs *args);
sint32 spi_bus_connect_master(SpiBus *bus, const AthrillDeviceConnectArgs *args);
void spi_bus_select(SpiBus *bus, uint32 levels, uint64 now);
uint8 spi_bus_exchange_at(SpiBus *bus, uint8 mosi, uint64 now);
void spi_bus_destroy(SpiBus *bus);
void spi_bus_state(SpiBus *bus, const AthrillStateIo *io);
void spi_bus_loaded(SpiBus *bus);
/* No chip selected (reset). */
void spi_bus_reset(SpiBus *bus);
/* One byte with the selected chip; 0xFF when none is selected. */
uint8 spi_bus_exchange(SpiBus *bus, uint8 mosi);

#endif
