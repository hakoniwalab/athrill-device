/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "uart_flow.h"
#include "bt_radio.h"
#include "bcm_bt_patch.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <stdlib.h>

typedef struct {
	BtRadio radio;
	UartFlow *flow;
	uint64 ready;
	uint64 next_byte;
	uint32 baud, next_baud;
	std_bool powered;
	std_bool wrong_baud;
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

	chip->radio.resources->request_tick(chip->radio.context);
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
	hci_command(&chip->radio.hci, opcode, data, length, reply);
}

static void data_packet(void *instance, const uint8 *packet, uint32 size)
{
	Chip *chip = instance;

	bt_radio_data(&chip->radio, packet, size);
}

static const H4Host host = {command, data_packet};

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
		chip->radio.h4.used = 0U;
		return -1;
	}
	chip->wrong_baud = FALSE;
	const uint32 waiting = chip->radio.h4.count;

	h4_receive(&chip->radio.h4, data, &host, chip);
	if (chip->radio.h4.count > waiting) {
		chip->flow->set_cts(chip->flow->controller, FALSE);
		chip->radio.resources->request_tick(chip->radio.context);
	}
	return 0;
}

static void power(void *instance, std_bool level)
{
	Chip *chip = instance;
	AthrillClockRate rate = {chip->radio.ops->time_frequency_hz(chip->radio.target)};

	chip->powered = level;
	chip->wrong_baud = FALSE;
	chip->baud = 115200U;
	chip->next_baud = 0U;
	chip->next_byte = 0U;
	bcm_patch_reset(&chip->patch);
	bt_radio_reset(&chip->radio, level);
	chip->flow->set_cts(chip->flow->controller, FALSE);
	chip->ready = level ? chip->radio.ops->time_now(chip->radio.target) + athrill_clock_at_usec_up(rate, 1000U) : 0U;
	chip->radio.resources->request_tick(chip->radio.context);
}

/* What the radio hears. The bus gives it at its end, or later. */
static void radio_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Chip *chip = instance;

	(void)now;
	if (chip->powered && !chip->ready) {
		bt_radio_received(&chip->radio, frame);
	}
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), radio_received, NULL
};

static void send_byte(Chip *chip)
{
	H4 *h4 = &chip->radio.h4;

	h4->count--;
	/* The controller may answer within this call and so add to the output. */
	(void)chip->radio.resources->uart_send(chip->radio.context, h4->output[h4->head++]);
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
	if (chip->radio.h4.count && chip->flow->rts && !chip->next_byte) {
		AthrillClockRate rate = {chip->radio.ops->time_frequency_hz(chip->radio.target)};

		chip->next_byte = now + athrill_clocks_of_counts_up(rate, 10U, chip->baud);
	}
	if (chip->next_byte) {
		result->next_event_interval = chip->next_byte - now;
	}
	if (chip->powered) {
		const uint64 next = bt_radio_tick(&chip->radio, now);

		if (next < result->next_event_interval) {
			result->next_event_interval = next;
		}
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Chip *chip = calloc(1U, sizeof(*chip));
	uint32 number;

	if (!chip) {
		return -1;
	}
	const AthrillDeviceNode *node = args->node;
	if (!node->ops->get_u32 || node->ops->get_u32(node->context, "athrill,chip", 0U, &number) != 0) {
		number = 43430U;
	}
	if (!hci_select_chip(&chip->radio.hci, number)) {
		fprintf(stderr, "ERROR: Bluetooth: unsupported athrill,chip %u\n", number);
		free(chip);
		return -1;
	}
	chip->patch.rom_fixes = number == 43455U;
	bt_radio_init(&chip->radio, args);
	*instance = chip;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Chip *chip = instance;
	AthrillDeviceGpioLine line;

	if (!chip->flow || args->resources->get_gpio(args->context, "shutdown-gpios", 0U, &line) != 0 ||
	    bt_radio_connect(&chip->radio, args, &bus_listener, chip) != 0) {
		return -1;
	}
	return chip->radio.resources->watch_gpio(chip->radio.context, line, power, chip);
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

static void fields(void *instance, const AthrillStateIo *io)
{
	Chip *chip = instance;

	ATHRILL_STATE_BOOL(io, chip, powered);
	ATHRILL_STATE_U64(io, chip, ready);
	uint64 next = ATHRILL_STATE_U64(io, chip, next_byte);
	ATHRILL_STATE_U64(io, chip, radio.air_end);
	if (!ATHRILL_STATE_U32(io, chip, baud, UINT32_MAX)) {
		io->refuse(io->context, "a Bluetooth chip without a speed");
	}
	ATHRILL_STATE_U32(io, chip, next_baud, UINT32_MAX);
	if (!h4_state(&chip->radio.h4, io) && next) {
		io->refuse(io->context, "a byte is on its way to the host, but there is none");
	}
	bcm_patch_state(&chip->patch, io);
	hci_state(&chip->radio.hci, io);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm43438-bt", 2, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm_bt_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm-bt", "1", NULL,
	create, free, NULL, NULL, NULL, &uart.uart, connect, reset, tick, NULL, NULL, &state
};
