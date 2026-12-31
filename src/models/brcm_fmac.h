/* SPDX-License-Identifier: MIT */
#ifndef BRCM_FMAC_H
#define BRCM_FMAC_H

#include "bcdc.h"
#include "brcm_backplane.h"
#include "brcm_events.h"

typedef struct {
	uint16 sync;
	uint32 result_ms;
	uint32 end_ms;
	uint64 start;
	std_bool running;
	std_bool started;
	std_bool aborted;
} BrcmScan;

typedef struct {
	const BrcmChip *model;
	VirtualAp ap;
	BrcmScan scan;
	BrcmEvent pending[4];
	uint32 pending_count;
	std_bool joined;
	std_bool authorized;
	uint32 tx_packets;
	uint32 rx_packets;
	uint32 rx_multicast;
	uint64 tx_bytes;
	uint64 rx_bytes;
	uint32 auth;
	uint32 wsec;
	uint32 wpa_auth;
	uint32 preferred_band;
	std_bool security_ie;
	uint8 mac[6];
	uint8 events[27];
	uint8 country[12];
	uint32 alignment;
	uint32 mpc;
	uint32 roam_off;
	uint32 beacon_timeout;
	uint32 power_mode;
	uint32 roam_trigger;
	uint32 roam_delta;
	uint32 frameburst;
	uint32 allmulti;
	uint32 promiscuous;
	uint32 sleep_timeout;
	uint8 multicast[4 + 6 * 32];
	uint32 multicast_size;
	uint32 scan_times[3];
	uint8 join_preferences[12];
	uint32 preferences_size;
	uint32 unknown[32];
	uint32 unknown_count;
	uint32 clm_size;
	uint16 clm_id;
	std_bool clm_active;
	std_bool clm_loaded;
	std_bool clm_failed;
	std_bool up;
} BrcmFmac;

void brcm_fmac_reset(BrcmFmac *fmac, const uint8 *address);
uint64 brcm_fmac_tick(BrcmFmac *fmac, Sdpcm *port, uint64 now, uint64 hz);
void brcm_fmac_state(BrcmFmac *fmac, const AthrillStateIo *io);
/* The access point ends the connection. TRUE when there was one. */
std_bool brcm_fmac_cut(BrcmFmac *fmac);
sint32 brcm_fmac_request(void *context, const BcdcRequest *request, uint8 *answer, uint32 *size);

#endif
