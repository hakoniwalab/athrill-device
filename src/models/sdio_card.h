/* SPDX-License-Identifier: MIT */
#ifndef SDIO_CARD_H
#define SDIO_CARD_H

#include "athrill_protocol_sd.h"
#include "brcm_backplane.h"
#include "sdpcm.h"
#include "brcm_data.h"

typedef struct {
	uint32 fn;
	uint32 address;
	uint32 size;
	std_bool write;
	std_bool increment;
	std_bool moved;
} SdioTransfer;

typedef void (*SdioIrq)(void *context, std_bool level);

typedef struct {
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 hz;
	EthernetLink *link;
	uint64 next_check;
	SdioIrq irq;
	void *irq_context;
	SdioTransfer transfer;
	BrcmBackplane chip;
	Sdpcm port;
	BrcmFmac fmac;
	uint8 address[6];
	uint8 cccr[0x20];
	uint8 card_control;
	uint16 block_size[3];
	std_bool selected;
} SdioCard;

extern const AthrillSdCardOps sdio_card_ops;
void sdio_card_reset(SdioCard *card);

void sdio_card_irq(SdioCard *card, SdioIrq irq, void *context);
void sdio_card_pending(SdioCard *card, uint8 pending);

#endif
