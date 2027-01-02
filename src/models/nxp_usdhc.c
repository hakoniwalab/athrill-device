/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The NXP USDHC (nxp,imx-usdhc), the SD host of the i.MX RT1064.
 * Commands and transfers are complete when the register write returns.
 * Data by the port, by simple DMA or by ADMA2. The card is a child node.
 */
#include "models.h"
#include "gen/usdhc_regs.h"

#include "gen/usdhc_events.h"
#include "gen/usdhc_state.h"

static sint32 usdhc_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	return athrill_sdhci_read(instance, address, size, result);
}

static sint32 usdhc_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	return athrill_sdhci_write(instance, address, size, data);
}

static sint32 usdhc_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_sdhci_tick(instance, cycle, result);
}

static sint32 usdhc_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_sdhci_connect(instance, args);
}

static sint32 usdhc_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_sdhci_create(args, instance, sizeof(AthrillSdhci), &usdhc_layout);
}

static void usdhc_destroy(void *instance)
{
	athrill_sdhci_destroy(instance);
}

static sint32 usdhc_reset(void *instance)
{
	return athrill_sdhci_reset(instance);
}

static void usdhc_fields(void *instance, const AthrillStateIo *io)
{
	usdhc_state_fields(instance, io);
}

static void usdhc_loaded(void *instance)
{
	athrill_sdhci_loaded(instance);
}

static const AthrillDeviceMmioOps usdhc_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), usdhc_read, usdhc_write
};

static const AthrillDeviceStateOps usdhc_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-usdhc", 1, NULL,
	usdhc_fields, usdhc_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_usdhc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-usdhc", "1", NULL,
	usdhc_create, usdhc_destroy, &usdhc_mmio, NULL, NULL, NULL,
	usdhc_connect, usdhc_reset, usdhc_tick, NULL, NULL, &usdhc_state
};
