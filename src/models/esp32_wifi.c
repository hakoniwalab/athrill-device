/* The Wi-Fi MAC of the ESP32-C3 and the ESP32-S3, as far as it is known: docs/design/state/esp32-wifi.md. No manual describes these
 * registers. What is here was found by recording the accesses of a program that runs in Athrill.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "wifi_ap.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { MAC_SIZE = 0x3000, ANALOG_SIZE = 0x1000 };
enum {
	RX_CONTROL = 0x84, RX_LIST = 0x88, RX_LAST = 0x90, MASK = 0xc34, CAUSE = 0xc3c, CAUSE_CLEAR = 0xc40,
	TX_FAILED_CLEAR = 0xca4, TX_FAILED = 0xca8, TX_DONE_CLEAR = 0xcac, TX_DONE = 0xcb0, TX_START = 0xd08,
	READY = 0xd14, TX_RESULT = 0x1320
};
enum { ANALOG_PLL = 0x40, ANALOG_DONE = 0x4c, ANALOG_IDLE = 0x50, SYNTHESIZER = 0xc4 };
enum { RX_ON = 1U << 31, RX_RELOAD = 1, CAUSE_TX = 1 << 7, CAUSE_RX = 1 << 24 };
enum { SIZE_MASK = 0xfff, LINK_MASK = 0xfffff };
/* Before a received frame, as ESP-IDF's wifi_pkt_rx_ctrl_t for these chips (Apache-2.0) */
enum { INFO = 48, SIGNAL = -50, NOISE = -95, CHECK_SEQUENCE = 4 };
enum { TELL_NO_ROOM = 1 };
enum { AIR_US = 200, PIECES = 16 };
#define OWNER (1U << 31)
#define END (1U << 30)
#define MEMORY 0x3fc00000U

typedef struct {
	const char *compatible;
	uint32 mac_size;	/* the ESP32-S3 has its random numbers in the last 0x1000 bytes */
	uint32 pll;		/* what ANALOG_PLL always says */
} Chip;

static const Chip chips[] = {
	{"espressif,esp32c3-wifi", MAC_SIZE, 0}, {"espressif,esp32s3-wifi", 0x2000, 1U << 24}
};

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	const char *path;
	uint64 mac, mac_size, analog, analog_size;
	AthrillClockRate rate;
	AthrillDeviceIrqLine irq;
	WifiAp ap;

	uint32 cause;
	uint32 done;
	uint32 current;		/* the descriptor for the next frame */
	uint32 last;		/* that of the last one */
	uint64 sent;		/* the clock at which a frame is sent, 0: none is under way */
	std_bool high;
	uint32 told;
	uint8 registers[MAC_SIZE];	/* what was written, the lowest byte first */
	uint8 synthesizer[ANALOG_SIZE];
} Esp32Wifi;

static uint32 get32(const uint8 *data)
{
	return data[0] | ((uint32)data[1] << 8) | ((uint32)data[2] << 16) | ((uint32)data[3] << 24);
}

static void put32(uint8 *data, uint32 value)
{
	for (uint32 i = 0; i < 4; i++) {
		data[i] = (uint8)(value >> (8 * i));
	}
}

static void note(Esp32Wifi *w, uint32 what, const char *text)
{
	if (!(w->told & what)) {
		w->told |= what;
		fprintf(stderr, "%s: %s\n", w->path, text);
	}
}

static void interrupt(Esp32Wifi *w)
{
	std_bool high = (w->cause & get32(w->registers + MASK)) != 0;

	if (w->high != high) {
		w->high = high;
		(void)w->ops->irq_set(w->target, w->irq, high);
	}
}

/* 0: between channels */
static uint32 channel(const Esp32Wifi *w)
{
	uint32 mhz = w->synthesizer[SYNTHESIZER];	/* twice the distance from 2400 MHz */

	return mhz >= 24 && mhz <= 144 && mhz % 10 == 4 ? (mhz - 14) / 10 : 0;
}

static std_bool descriptor(Esp32Wifi *w, uint32 address, uint32 words[3])
{
	return address && w->ops->memory_read(w->target, address, words, 12) == 0;
}

static void receive(Esp32Wifi *w, const WifiFrame *frame, uint64 now)
{
	uint8 data[INFO + WIFI_AP_FRAME_MAX + CHECK_SEQUENCE] = {0};
	uint32 size = frame->size + CHECK_SEQUENCE;
	uint32 words[3];

	if (!(get32(w->registers + RX_CONTROL) & RX_ON) || channel(w) != w->ap.ap.channel) {
		return;
	}
	if (!descriptor(w, w->current, words) || !(words[0] & OWNER) || (words[0] & SIZE_MASK) < INFO + size) {
		note(w, TELL_NO_ROOM, "a frame came and there was no buffer for it, it is lost");
		return;
	}
	data[0] = (uint8)SIGNAL;
	data[3] = 0x10;
	data[11] = (uint8)channel(w);
	put32(data + 12, (uint32)athrill_clock_to_usec(w->rate, now));
	data[20] = (uint8)NOISE;
	put32(data + 44, size);
	memcpy(data + INFO, frame->data, frame->size);
	size = (INFO + size + 3) & ~3U;
	if (size > (words[0] & SIZE_MASK)) {
		size = words[0] & SIZE_MASK;
	}
	if (w->ops->memory_write(w->target, words[1], data, size) != 0) {
		return;
	}
	words[0] = (words[0] & SIZE_MASK) | ((INFO + frame->size + CHECK_SEQUENCE) << 12) | END;
	if (w->ops->memory_write(w->target, w->current, words, 4) != 0) {
		return;
	}
	w->last = w->current;
	w->current = words[2];
	w->cause |= CAUSE_RX;
}

static void transmit(Esp32Wifi *w, uint64 now)
{
	uint8 frame[WIFI_AP_FRAME_MAX + 2 + CHECK_SEQUENCE];	/* a data frame may have 2 bytes for its priority */
	uint32 address = MEMORY | (get32(w->registers + TX_START) & LINK_MASK);
	uint32 size = 0;
	uint32 words[3] = {0};

	w->cause |= CAUSE_TX;
	w->done |= 1;
	for (uint32 i = 0; i < PIECES && !(words[0] & END); i++) {
		if (!descriptor(w, address, words)) {
			return;
		}
		uint32 length = (words[0] >> 12) & SIZE_MASK;

		if (length > sizeof(frame) - size || w->ops->memory_read(w->target, words[1], frame + size, length) != 0) {
			return;
		}
		size += length;
		address = words[2];
	}
	if ((words[0] & END) && size > CHECK_SEQUENCE) {
		wifi_ap_hear(&w->ap, channel(w), frame, size - CHECK_SEQUENCE, now);
	}
}

static uint64 due(const Esp32Wifi *w)
{
	uint64 next = wifi_ap_due(&w->ap);

	return w->sent && w->sent < next ? w->sent : next;
}

static uint32 read_register(const Esp32Wifi *w, uint32 offset)
{
	switch (offset) {
	case RX_LAST:
		return w->last;
	case CAUSE:
		return w->cause;
	case TX_DONE:
		return w->done;
	case CAUSE_CLEAR:
	case TX_DONE_CLEAR:
	case TX_FAILED_CLEAR:
	case TX_FAILED:
	case TX_RESULT:
		return 0;
	case READY:
		return get32(w->registers + READY) | 1;
	default:
		return get32(w->registers + offset);
	}
}

static void write_register(Esp32Wifi *w, uint32 offset, uint32 value, uint64 now)
{
	put32(w->registers + offset, value);
	switch (offset) {
	case RX_CONTROL:
		put32(w->registers + offset, value & ~(uint32)RX_RELOAD);
		if ((value & RX_RELOAD) && !w->current) {
			uint32 words[3];

			w->current = descriptor(w, w->last, words) ? words[2] : 0;
		}
		break;
	case RX_LIST:
		w->current = value;
		w->last = 0;
		break;
	case CAUSE_CLEAR:
		w->cause &= ~value;
		break;
	case TX_DONE_CLEAR:
		w->done &= ~value;
		break;
	case TX_START:
		if ((value & (OWNER | END)) == (OWNER | END)) {
			w->sent = now + athrill_clocks_of_counts_up(w->rate, AIR_US, 1000000);
		}
		break;
	}
	interrupt(w);
}

static uint8 *place(Esp32Wifi *w, uint64 address, uint32 size, uint32 *offset, std_bool *mac)
{
	if (size != 4 || (address & 3)) {
		return NULL;
	}
	*mac = address >= w->mac && address - w->mac < w->chip->mac_size;
	if (*mac) {
		*offset = (uint32)(address - w->mac);
		return w->registers + *offset;
	}
	if (address < w->analog || address - w->analog >= ANALOG_SIZE) {
		return NULL;
	}
	*offset = (uint32)(address - w->analog);
	return w->synthesizer + *offset;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32Wifi *w = instance;
	uint32 offset;
	std_bool mac;
	const uint8 *at = place(w, address, size, &offset, &mac);

	if (!at) {
		return -1;
	}
	if (mac) {
		*value = read_register(w, offset);
	} else if (offset == ANALOG_IDLE) {
		*value = UINT32_MAX;
	} else {
		*value = get32(at) | (offset == ANALOG_DONE ? 1U << 24 : offset == ANALOG_PLL ? w->chip->pll : 0);
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32Wifi *w = instance;
	uint32 offset;
	std_bool mac;
	uint8 *at = place(w, address, size, &offset, &mac);

	if (!at) {
		return -1;
	}
	if (!mac) {
		put32(at, (uint32)value);
		return 0;
	}
	uint64 before = due(w);

	write_register(w, offset, (uint32)value, w->ops->time_now(w->target));
	w->ops->end_batch(w->target);
	if (due(w) != before) {
		w->resources->request_tick(w->context);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Esp32Wifi *w = instance;
	uint64 next;

	while ((next = due(w)) <= now && next != ATHRILL_DEVICE_NO_EVENT) {
		if (w->sent && next == w->sent) {
			w->sent = 0;
			transmit(w, now);
		} else {
			const WifiFrame *frame = wifi_ap_tick(&w->ap, now);

			if (frame) {
				receive(w, frame, now);
			}
		}
	}
	interrupt(w);
	result->next_event_interval = next == ATHRILL_DEVICE_NO_EVENT ? next : next - now;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static sint32 reset(void *instance)
{
	Esp32Wifi *w = instance;

	w->cause = 0;
	w->done = 0;
	w->current = 0;
	w->last = 0;
	w->sent = 0;
	memset(w->registers, 0, sizeof(w->registers));
	memset(w->synthesizer, 0, sizeof(w->synthesizer));
	wifi_ap_reset(&w->ap, w->ops->time_now(w->target));
	interrupt(w);
	return 0;
}

static void destroy(void *instance)
{
	Esp32Wifi *w = instance;

	wifi_ap_destroy(&w->ap);
	free(w);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNodeOps *node = args->node->ops;
	const AthrillDeviceTargetOps *ops = args->target_ops;

	if (!ops || !ops->time_now || !ops->time_frequency_hz || !ops->memory_read || !ops->memory_write ||
	    !ops->end_batch || !ops->irq_set || !ops->time_frequency_hz(args->target)) {
		return -1;
	}
	Esp32Wifi *w = calloc(1, sizeof(*w));

	if (!w) {
		return -1;
	}
	w->chip = &chips[!strcmp(args->node->matched_compatible, chips[1].compatible)];
	w->ops = ops;
	w->target = args->target;
	w->path = args->node->path;
	w->rate.hz = ops->time_frequency_hz(args->target);
	if (node->get_reg(args->node->context, 0, &w->mac, &w->mac_size) != 0 || w->mac_size != w->chip->mac_size ||
	    node->get_reg(args->node->context, 1, &w->analog, &w->analog_size) != 0 || w->analog_size != ANALOG_SIZE ||
	    ((w->mac | w->analog) & 3)) {
		fprintf(stderr, "%s: reg has the MAC, 0x%x bytes, and the analog registers, 0x1000 bytes, at multiples of 4\n", w->path,
			(unsigned)w->chip->mac_size);
		destroy(w);
		return -1;
	}
	if (wifi_ap_create(&w->ap, args) != 0) {
		destroy(w);
		return -1;
	}
	*instance = w;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Esp32Wifi *w = instance;
	const AthrillDeviceResourceOps *ops = args->resources;

	if (ops->struct_size < offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(ops->request_tick) ||
	    !ops->request_tick || !ops->get_interrupt || ops->get_interrupt(args->context, NULL, 0, &w->irq) != 0) {
		return -1;
	}
	w->resources = ops;
	w->context = args->context;
	return 0;
}

static void ask(void *instance, const AthrillStateIo *io)
{
	wifi_ap_ask(&((Esp32Wifi *)instance)->ap, io);
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32Wifi *w = instance;

	ATHRILL_STATE_U32(io, w, cause, CAUSE_TX | CAUSE_RX);
	ATHRILL_STATE_U32(io, w, done, 1);
	ATHRILL_STATE_U32(io, w, current, UINT32_MAX);
	ATHRILL_STATE_U32(io, w, last, UINT32_MAX);
	ATHRILL_STATE_U64(io, w, sent);
	ATHRILL_STATE_BOOL(io, w, high);
	ATHRILL_STATE_U32(io, w, told, TELL_NO_ROOM);
	ATHRILL_STATE_BYTES(io, w, registers);
	ATHRILL_STATE_BYTES(io, w, synthesizer);
	wifi_ap_state(&w->ap, io);
}

static void loaded(void *instance)
{
	wifi_ap_loaded(&((Esp32Wifi *)instance)->ap);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "espressif,esp32c3-wifi", 1, ask, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_esp32_wifi_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32-wifi", "1", NULL,
	create, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
