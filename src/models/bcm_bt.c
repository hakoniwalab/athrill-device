/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "uart_flow.h"
#include "h4.h"
#include "bcm_bt_patch.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	UartFlow *flow;
	uint64 ready;
	uint64 next_byte;
	uint32 baud, next_baud;
	std_bool powered;
	std_bool wrong_baud;
	Hci hci;
	H4 h4;
	BcmPatch patch;
} Chip;

static void bind(void *instance, UartFlow *flow)
{
	Chip *chip = instance;

	chip->flow = flow;
}

static void rts_changed(void *instance)
{
	Chip *chip = instance;

	chip->resources->request_tick(chip->context);
}

static uint8 change_baud(Chip *chip, const uint8 *data, uint8 length)
{
	if (length != 6U) {
		return HCI_INVALID;
	}
	uint32 baud = data[2] | (data[3] << 8U) | (data[4] << 16U) | ((uint32)data[5] << 24U);

	if (baud < 9600U || baud > 3000000U) {
		return HCI_INVALID;
	}
	chip->next_baud = baud;
	return HCI_OK;
}

static void command(void *instance, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	Chip *chip = instance;

	if (opcode == 0xfc18U) {
		reply->status = change_baud(chip, data, length);
		return;
	}
	if (opcode == 0xfc2eU || opcode == 0xfc4cU || opcode == 0xfc4eU) {
		reply->status = bcm_patch_command(&chip->patch, opcode, data, length);
		if (opcode == 0xfc4eU && reply->status == HCI_OK) {
			chip->next_baud = 115200U;
		}
		return;
	}
	hci_command(&chip->hci, opcode, data, length, reply);
}

static sint32 receive(void *instance, uint8 data)
{
	Chip *chip = instance;

	if (!chip->powered || chip->ready) {
		return -1;
	}
	uint32 baud = chip->flow->baud;
	uint32 difference = baud > chip->baud ? baud - chip->baud : chip->baud - baud;

	if (difference > chip->baud / 50U) {
		if (!chip->wrong_baud) {
			fprintf(stderr, "INFO: Bluetooth UART baud mismatch, host %u, chip %u\n", baud, chip->baud);
		}
		chip->wrong_baud = TRUE;
		chip->h4.used = 0U;
		return -1;
	}
	chip->wrong_baud = FALSE;
	h4_receive(&chip->h4, data, command, chip);
	if (chip->h4.count) {
		chip->flow->set_cts(chip->flow->controller, FALSE);
		chip->resources->request_tick(chip->context);
	}
	return 0;
}

static void power(void *instance, std_bool level)
{
	Chip *chip = instance;
	AthrillClockRate rate = {chip->ops->time_frequency_hz(chip->target)};

	chip->powered = level;
	chip->wrong_baud = FALSE;
	chip->baud = 115200U;
	chip->next_baud = 0U;
	chip->next_byte = 0U;
	memset(&chip->h4, 0, sizeof(chip->h4));
	memset(&chip->patch, 0, sizeof(chip->patch));
	hci_reset(&chip->hci);
	chip->flow->set_cts(chip->flow->controller, FALSE);
	chip->ready = level ? chip->ops->time_now(chip->target) + athrill_clock_at_usec_up(rate, 1000U) : 0U;
	chip->resources->request_tick(chip->context);
}

static void send_byte(Chip *chip)
{
	H4 *h4 = &chip->h4;

	(void)chip->resources->uart_send(chip->context, h4->output[h4->head++]);
	h4->count--;
	chip->next_byte = 0U;
	if (!h4->count) {
		if (chip->next_baud) {
			chip->baud = chip->next_baud;
			chip->next_baud = 0U;
		}
		chip->flow->set_cts(chip->flow->controller, TRUE);
	}
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Chip *chip = instance;

	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	if (chip->ready && now >= chip->ready) {
		chip->ready = 0U;
		chip->flow->set_cts(chip->flow->controller, TRUE);
	}
	result->next_event_interval = chip->ready ? chip->ready - now : ATHRILL_DEVICE_NO_EVENT;
	if (chip->next_byte && now >= chip->next_byte) {
		send_byte(chip);
	}
	if (chip->h4.count && chip->flow->rts && !chip->next_byte) {
		AthrillClockRate rate = {chip->ops->time_frequency_hz(chip->target)};

		chip->next_byte = now + athrill_clocks_of_counts_up(rate, 10U, chip->baud);
	}
	if (chip->next_byte) {
		result->next_event_interval = chip->next_byte - now;
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Chip *chip = calloc(1U, sizeof(*chip));
	const void *address;
	uint32 size;

	if (!chip) {
		return -1;
	}
	chip->ops = args->target_ops;
	chip->target = args->target;
	if (args->node->ops->get_property(args->node->context, "local-bd-address", &address, &size) == 0 &&
	    size == 6U) {
		for (uint32 i = 0; i < 6U; i++) {
			chip->hci.address[i] = ((const uint8 *)address)[5U - i];
		}
	}
	if (!memcmp(chip->hci.address, (uint8[6]){0}, 6U)) {
		memcpy(chip->hci.address, (uint8[6]){1, 0, 0, 0, 0, 2}, 6U);
	}
	*instance = chip;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Chip *chip = instance;
	AthrillDeviceGpioLine line;

	chip->resources = args->resources;
	chip->context = args->context;
	if (!chip->flow || chip->resources->get_gpio(chip->context, "shutdown-gpios", 0U, &line) != 0) {
		return -1;
	}
	return chip->resources->watch_gpio(chip->context, line, power, chip);
}

static sint32 reset(void *instance)
{
	power(instance, FALSE);
	return 0;
}

static const UartFlowOps uart = {
	{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(UartFlowOps), receive},
	bind, rts_changed
};

const AthrillDeviceModelOps athrill_device_bcm_bt_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm-bt", "1", NULL,
	create, free, NULL, NULL, NULL, &uart.uart, connect, reset, tick
};
