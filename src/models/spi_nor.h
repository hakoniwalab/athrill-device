/* SPI NOR commands on a whole transaction.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef SPI_NOR_H
#define SPI_NOR_H

#include <stdint.h>

typedef struct {
	uint8_t *mem;
	uint32_t size;
	uint8_t id[3];
	uint8_t sr[3];
} SpiNor;

/* The caller supplies the storage. Report each contiguous run of changed
 * bytes as it is updated, including separate runs on a page wrap. */
typedef void (*SpiNorChange)(void *context, uint32_t offset, uint32_t length);

void spi_nor_command(SpiNor *chip, uint8_t opcode, uint32_t address,
	const uint8_t *out, uint32_t sent, uint8_t *in, uint32_t received,
	SpiNorChange changed, void *context);

#endif
