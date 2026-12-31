/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "uart_flow.h"
#include "h4.h"
#include "bcm_bt_patch.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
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
	uint64 air_end;			/* of the last frame of this radio */
	uint32 baud, next_baud;
	std_bool powered;
	std_bool on_bus;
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

static void data_packet(void *instance, const uint8 *packet, uint32 size)
{
	Chip *chip = instance;

	/* The host may send one just before it hears of the end of the connection. */
	if (!le_connection_send(&chip->hci.le.connection, packet, size) && chip->hci.le.connection.open) {
		fprintf(stderr, "INFO: Bluetooth: a data packet that is not possible now\n");
	}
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
		chip->h4.used = 0U;
		return -1;
	}
	chip->wrong_baud = FALSE;
	const uint32 waiting = chip->h4.count;

	h4_receive(&chip->h4, data, &host, chip);
	if (chip->h4.count > waiting) {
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
	bcm_patch_reset(&chip->patch);
	hci_reset(&chip->hci);
	chip->air_end = 0U;
	if (chip->on_bus) {
		chip->resources->bus_set_state(chip->context, level ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
	chip->flow->set_cts(chip->flow->controller, FALSE);
	chip->ready = level ? chip->ops->time_now(chip->target) + athrill_clock_at_usec_up(rate, 1000U) : 0U;
	chip->resources->request_tick(chip->context);
}

static uint64 radio_now(void *context)
{
	const Chip *chip = context;

	return chip->ops->time_now(chip->target);
}

static uint64 radio_send(void *context, const uint8 *data, uint32 size, uint32 usec)
{
	Chip *chip = context;
	const AthrillDeviceBusFrame frame = {.data = data, .size = size};
	const uint64 now = radio_now(chip), start = chip->air_end > now ? chip->air_end : now;
	const uint64 length = le_clocks(&chip->hci.le.port, usec);

	if (chip->on_bus) {
		(void)chip->resources->bus_submit(chip->context, start, length, &frame);
	}
	chip->air_end = start + length;
	return chip->air_end;
}

static std_bool to_host(void *context, uint8 type, const uint8 *packet, uint32 size, std_bool may_be_lost)
{
	Chip *chip = context;

	if (type == 4U && !hci_event_enabled(&chip->hci, packet[0])) {
		return TRUE;
	}
	if (!h4_to_host(&chip->h4, type, packet, size, may_be_lost)) {
		return FALSE;
	}
	chip->resources->request_tick(chip->context);
	return TRUE;
}

static void radio_wake(void *context)
{
	Chip *chip = context;

	chip->resources->request_tick(chip->context);
}

static const LePortOps radio = {radio_now, radio_send, to_host, radio_wake};

/* What the radio hears. The bus gives it at its end, or later. */
static void radio_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Chip *chip = instance;

	(void)now;
	if (chip->powered && !chip->ready) {
		le_link_receive(&chip->hci.le, chip->resources->bus_frame_start(chip->context), frame->data, frame->size);
	}
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), radio_received, NULL
};

static void send_byte(Chip *chip)
{
	H4 *h4 = &chip->h4;

	h4->count--;
	/* The controller may answer within this call and so add to the output. */
	(void)chip->resources->uart_send(chip->context, h4->output[h4->head++]);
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
	if (chip->powered) {
		const uint64 next = le_link_tick(&chip->hci.le, now);

		if (next != ATHRILL_DEVICE_NO_EVENT && next - now < result->next_event_interval) {
			result->next_event_interval = next - now;
		}
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Chip *chip = calloc(1U, sizeof(*chip));
	const void *address;
	uint32 size;
	uint32 number;

	if (!chip) {
		return -1;
	}
	const AthrillDeviceNode *node = args->node;
	if (!node->ops->get_u32 || node->ops->get_u32(node->context, "athrill,chip", 0U, &number) != 0) {
		number = 43430U;
	}
	if (!hci_select_chip(&chip->hci, number)) {
		fprintf(stderr, "ERROR: Bluetooth: unsupported athrill,chip %u\n", number);
		free(chip);
		return -1;
	}
	chip->patch.rom_fixes = number == 43455U;
	chip->ops = args->target_ops;
	chip->target = args->target;
	if (node->ops->get_property(node->context, "local-bd-address", &address, &size) == 0 &&
	    size == 6U) {
		for (uint32 i = 0; i < 6U; i++) {
			chip->hci.address[i] = ((const uint8 *)address)[5U - i];
		}
	}
	if (!memcmp(chip->hci.address, (uint8[6]){0}, 6U)) {
		memcpy(chip->hci.address, (uint8[6]){1, 0, 0, 0, 0, 2}, 6U);
	}
	chip->hci.le.port.ops = &radio;
	chip->hci.le.port.context = chip;
	chip->hci.le.port.rate.hz = chip->ops->time_frequency_hz(chip->target);
	*instance = chip;
	return 0;
}

/* The air between machines: a bus of the kind radio */
static sint32 connect_bus(Chip *chip)
{
	const AthrillDeviceResourceOps *resources = chip->resources;
	sint32 connected;

	if (resources->struct_size < offsetof(AthrillDeviceResourceOps, bus_frame_start) + sizeof(resources->bus_frame_start) ||
	    resources->bus_connect == NULL) {
		return 0;
	}
	connected = resources->bus_connect(chip->context, ATHRILL_DEVICE_BUS_RADIO, &bus_listener, chip);
	chip->on_bus = connected == 1;
	return connected < 0 ? -1 : 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Chip *chip = instance;
	AthrillDeviceGpioLine line;

	chip->resources = args->resources;
	chip->context = args->context;
	if (!chip->flow || chip->resources->get_gpio(chip->context, "shutdown-gpios", 0U, &line) != 0 ||
	    connect_bus(chip) != 0) {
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

static void fields(void *instance, const AthrillStateIo *io)
{
	Chip *chip = instance;

	ATHRILL_STATE_BOOL(io, chip, powered);
	ATHRILL_STATE_U64(io, chip, ready);
	uint64 next = ATHRILL_STATE_U64(io, chip, next_byte);
	ATHRILL_STATE_U64(io, chip, air_end);
	if (!ATHRILL_STATE_U32(io, chip, baud, UINT32_MAX)) {
		io->refuse(io->context, "a Bluetooth chip without a speed");
	}
	ATHRILL_STATE_U32(io, chip, next_baud, UINT32_MAX);
	if (!h4_state(&chip->h4, io) && next) {
		io->refuse(io->context, "a byte is on its way to the host, but there is none");
	}
	bcm_patch_state(&chip->patch, io);
	hci_state(&chip->hci, io);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm43438-bt", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm_bt_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm-bt", "1", NULL,
	create, free, NULL, NULL, NULL, &uart.uart, connect, reset, tick, NULL, NULL, &state
};
