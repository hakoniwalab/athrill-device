/* An access point in the simulation, with 802.11 frames: docs/design/state/esp32-wifi.md.
 * It knows nothing of the station's hardware. The model of a radio gives it what the station sends, and asks for what
 * arrives at the station.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef WIFI_AP_H
#define WIFI_AP_H

#include "athrill_clock_rate.h"
#include "athrill_device_if.h"
#include "echo_host.h"
#include "ethernet_link.h"
#include "virtual_ap.h"

/* Without the check sequence: 24 bytes of 802.11, 8 of LLC and SNAP, and what an Ethernet frame has behind its type */
enum { WIFI_AP_FRAME_MAX = 32 + ETHERNET_FRAME_MAX - ETHERNET_FRAME_MIN, WIFI_AP_QUEUE = 16 };

typedef struct {
	uint32 size;
	uint8 data[WIFI_AP_FRAME_MAX];
} WifiFrame;

typedef struct {
	const char *path;
	std_bool present;
	VirtualAp ap;
	AthrillClockRate rate;
	EthernetLink *link;		/* behind it: a cable of the host, */
	std_bool has_host;		/* or this one, or nothing */
	uint64 now;			/* only within a call */

	uint8 station[6];
	std_bool known;			/* authenticated */
	std_bool joined;
	uint64 asked;			/* the clock at which it asked for the name and has not joined since, or 0 */
	uint32 sequence;		/* of the next frame */
	uint64 beacon;			/* the clocks of the next beacon, */
	uint64 look;			/* the next look at the cable, */
	uint64 arrival;			/* and at which the first frame arrives */
	uint32 count;
	WifiFrame frames[WIFI_AP_QUEUE];
	WifiFrame arrived;		/* the one that wifi_ap_tick returned */
	EchoHost host;
	uint32 noted;			/* notes that were made */
} WifiAp;

/* 0, or -1 with a message */
sint32 wifi_ap_create(WifiAp *ap, const AthrillDeviceCreateArgs *args);
void wifi_ap_destroy(WifiAp *ap);
void wifi_ap_reset(WifiAp *ap, uint64 now);
/* The station sent this on a channel. It is whole: at least 24 bytes, but for control frames */
void wifi_ap_hear(WifiAp *ap, uint32 channel, const uint8 *frame, uint32 size, uint64 now);
/* The clock at which it has something to do, or ATHRILL_DEVICE_NO_EVENT */
uint64 wifi_ap_due(const WifiAp *ap);
/* Does the next thing that is due at now. The frame that arrives at the station then, or NULL */
const WifiFrame *wifi_ap_tick(WifiAp *ap, uint64 now);
void wifi_ap_ask(const WifiAp *ap, const AthrillStateIo *io);
void wifi_ap_state(WifiAp *ap, const AthrillStateIo *io);
void wifi_ap_loaded(WifiAp *ap);

#endif
