/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "sdio_card.h"
#include "net.h"
#include "test_check.h"

#include <pthread.h>
#include <stdatomic.h>
#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_sdio_card_model;
static const char *port;
static uint64 now;

static uint64 frequency(void *context)
{
	(void)context;
	return 1000000;
}

static sint32 config(void *context, const char *key, const char **value)
{
	(void)context;
	TEST_CHECK(!strcmp(key, "DEVICE_CONFIG_WIFI_TCP_PORT"));
	*value = port;
	return 0;
}

static sint32 property(void *context, const char *key, const void **data, uint32 *size)
{
	(void)context;
	(void)key;
	(void)data;
	(void)size;
	return -1;
}

static SdioCard *open_card(void)
{
	AthrillDeviceTargetOps target = {.host_value = config, .time_frequency_hz = frequency};
	AthrillDeviceNodeOps ops = {.get_property = property};
	AthrillDeviceNode node = {.ops = &ops, .path = "/card"};
	AthrillDeviceCreateArgs args = {.target_ops = &target, .node = &node};
	void *instance = NULL;
	if (model->create(&args, &instance)) {
		return NULL;
	}
	TEST_CHECK(!model->reset(instance));
	SdioCard *card = instance;
	card->selected = TRUE;
	card->chip.boot.ready = TRUE;
	card->cccr[2] = 6;
	card->cccr[3] = 6;
	card->block_size[2] = 512;
	return card;
}

static SdioCard *listen_on(NetAddr *address)
{
	NetSocket probe;
	TEST_CHECK(!net_tcp_listen(address, 1, &probe));
	net_close(&probe);
	char text[8];
	snprintf(text, sizeof(text), "%u", address->port);
	port = text;
	SdioCard *card = open_card();
	TEST_CHECK(card && card->link);
	return card;
}

static NetSocket connect_peer(SdioCard *card, NetAddr address)
{
	NetSocket peer;
	TEST_CHECK(!net_tcp_connect(&address, NET_TCP_NODELAY, &peer));
	for (uint32 i = 0; i < 2000 && !ethernet_link_is_up(card->link); i++) {
		net_sleep_us(1000);
	}
	TEST_CHECK(ethernet_link_is_up(card->link));
	return peer;
}

static void close_peer(SdioCard *card, NetSocket peer)
{
	net_close(&peer);
	for (uint32 i = 0; i < 2000 && ethernet_link_is_up(card->link); i++) {
		net_sleep_us(1000);
	}
	TEST_CHECK(!ethernet_link_is_up(card->link));
}

static void send_frame(NetSocket peer, uint8 tag)
{
	uint8 frame[64] = {0, 0, 0, 60, 255, 255, 255, 255, 255, 255};
	frame[63] = tag;
	uint32 sent = 0;
	while (sent < sizeof(frame)) {
		long n = net_send(peer, frame + sent, sizeof(frame) - sent);
		TEST_CHECK(n > 0);
		sent += (uint32)n;
	}
}

static void tick(SdioCard *card)
{
	AthrillDeviceTickResult result = {0};
	now += 100;
	TEST_CHECK(!model->tick(card, now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
}

static void read_frame(SdioCard *card, uint8 tag)
{
	for (uint32 i = 0; i < 2000 && !card->port.count; i++) {
		tick(card);
		net_sleep_us(1000);
	}
	uint8 data[80];
	sdpcm_read(&card->port, data, sizeof(data));
	TEST_CHECK(data[5] == SDPCM_DATA && data[75] == tag);
}

static void fill_frame(uint8 *frame, uint32 tag)
{
	for (uint32 i = 0; i < ETHERNET_FRAME_MAX; i++) {
		frame[i] = (uint8)(tag + i);
	}
	frame[1] = (uint8)(tag >> 8);
}

static void transmit(SdioCard *card, uint32 tag)
{
	uint8 data[1536] = {0};
	data[0] = 0xfe;
	data[1] = 5;
	data[2] = 1;
	data[3] = 0xfa;
	data[4] = card->port.tx_sequence;
	data[5] = SDPCM_DATA;
	data[7] = SDPCM_HEADER;
	data[12] = 0x20;
	fill_frame(data + 16, tag);
	AthrillSdResponse response;
	TEST_CHECK(!sdio_card_ops.command(card, 53, 0xa9000003, &response) && !response.words[0]);
	TEST_CHECK(!sdio_card_ops.write(card, data, sizeof(data)));
	TEST_CHECK(!sdio_card_ops.transfer_done(card));
	if (card->port.count) {
		sdpcm_read(&card->port, data, sizeof(data));
		TEST_CHECK(data[0] == SDPCM_HEADER && data[5] == SDPCM_DATA);
	}
}

enum { WAIT_MS = 10000 };

static void check_frame(NetSocket peer, uint32 tag)
{
	uint8 data[4 + ETHERNET_FRAME_MAX];
	uint8 expected[ETHERNET_FRAME_MAX];
	fill_frame(expected, tag);
	uint32 have = 0;
	while (have < sizeof(data)) {
		TEST_CHECK(net_wait_readable(peer, WAIT_MS) == 1);
		long count = net_recv(peer, data + have, sizeof(data) - have);
		TEST_CHECK(count > 0);
		have += (uint32)count;
	}
	TEST_CHECK(!memcmp(data, (uint8[]){0, 0, 5, 238}, 4));
	TEST_CHECK(!memcmp(data + 4, expected, sizeof(expected)));
}

/* The burst is larger than what the two sockets hold when nobody reads. */
enum { BURST = 8192, STILL_CHECKS = 200 };

static atomic_uint frames_sent;

static void *write_frames(void *context)
{
	SdioCard *card = context;
	for (uint32 i = 0; i < BURST; i++) {
		transmit(card, i);
		atomic_store(&frames_sent, i + 1);
	}
	return NULL;
}

/* Returns when many checks in a row see no new frame. Fails when the burst ends
 * without a stop, or when the sender neither stops nor ends in WAIT_MS checks. */
static void wait_until_sender_stops(void)
{
	uint32 last = 0;
	uint32 still = 0;
	for (uint32 i = 0; i < WAIT_MS && still < STILL_CHECKS; i++) {
		net_sleep_us(1000);
		uint32 sent = atomic_load(&frames_sent);
		TEST_CHECK(sent < BURST);
		still = (sent && sent == last) ? still + 1 : 0;
		last = sent;
	}
	TEST_CHECK(still == STILL_CHECKS);
}

static void paused_reader(SdioCard *card, NetSocket peer)
{
	pthread_t writer;
	TEST_CHECK(!pthread_create(&writer, NULL, write_frames, card));
	wait_until_sender_stops();
	for (uint32 i = 0; i < BURST; i++) {
		check_frame(peer, i);
	}
	TEST_CHECK(!pthread_join(writer, NULL));
	close_peer(card, peer);
}

int main(void)
{
	TEST_CHECK(!net_init());
	const char *invalid[] = {"", "0", "65536", "-1", "123abc"};
	for (uint32 i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		port = invalid[i];
		TEST_CHECK(!open_card());
	}
	NetAddr a = {NET_LOOPBACK, 0};
	NetAddr b = {NET_LOOPBACK, 0};
	SdioCard *first = listen_on(&a);
	SdioCard *second = listen_on(&b);
	NetSocket one = connect_peer(first, a);
	NetSocket two = connect_peer(second, b);
	send_frame(one, 42);
	net_sleep_us(50000);
	tick(first);
	TEST_CHECK(!first->port.count);
	first->fmac.joined = TRUE;
	second->fmac.joined = TRUE;
	for (uint32 i = 0; i < 10; i++) {
		send_frame(one, (uint8)i);
	}
	send_frame(two, 77);
	net_sleep_us(50000);
	tick(first);
	TEST_CHECK(first->port.count == SDPCM_QUEUE - 1);
	read_frame(second, 77);
	for (uint32 i = 0; i < 10; i++) {
		read_frame(first, (uint8)i);
	}
	transmit(first, 7);
	check_frame(one, 7);
	close_peer(first, one);
	TEST_CHECK(first->fmac.joined);
	one = connect_peer(first, a);
	send_frame(one, 99);
	read_frame(first, 99);
	close_peer(second, two);
	paused_reader(first, one);
	model->destroy(first);
	model->destroy(second);
	net_fini();
	return 0;
}
