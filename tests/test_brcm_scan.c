/* SPDX-License-Identifier: MIT */
#include "sdio_card.h"
#include "models.h"
#include "test_check.h"

#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_sdio_card_model;
static SdioCard *card;
static uint8 params[512];
static uint8 frame[512];
static uint64 now;
static std_bool wake;
static std_bool irq;

static uint64 frequency(void *ctx)
{
	(void)ctx;
	return 1000000;
}

static sint32 property(void *ctx, const char *name, const void **data, uint32 *size)
{
	if (strcmp(name, "athrill,ssid") || !ctx) {
		return -1;
	}
	*data = params;
	*size = *(uint32 *)ctx;
	return 0;
}

static void *create(uint32 *length)
{
	AthrillDeviceTargetOps target = {.time_frequency_hz = frequency};
	AthrillDeviceNodeOps ops = {.get_property = property};
	AthrillDeviceNode node = {.ops = &ops, .context = length};
	AthrillDeviceCreateArgs args = {.target_ops = &target, .node = &node};
	void *instance = NULL;
	if (model->create(&args, &instance)) {
		return NULL;
	}
	TEST_CHECK(!model->reset(instance));
	return instance;
}

static void properties(void)
{
	memset(params, 'a', 34);
	uint32 size = 34;
	params[33] = 0;
	TEST_CHECK(!create(&size));
	size = 33;
	TEST_CHECK(!create(&size));
	params[32] = 0;
	SdioCard *custom = create(&size);
	TEST_CHECK(custom && custom->fmac.ap.length == 32);
	TEST_CHECK(!memcmp(custom->fmac.ap.ssid, params, 32));
	TEST_CHECK(custom->fmac.ap.element_size == 59);
	model->destroy(custom);
	params[3] = 0;
	TEST_CHECK(!create(&size));
	params[0] = 0;
	size = 1;
	TEST_CHECK(!create(&size));
	size = 0;
	TEST_CHECK(!create(&size));
}

static void set_irq(void *ctx, std_bool level)
{
	(void)ctx;
	irq = level;
}

static void request_tick(void *ctx)
{
	(void)ctx;
	wake = TRUE;
}

static uint64 tick(uint64 elapsed)
{
	AthrillDeviceTickResult result = {0};
	now += elapsed;
	wake = FALSE;
	TEST_CHECK(!model->tick(card, now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void transfer(std_bool write, uint32 size)
{
	AthrillSdResponse response;
	uint32 arg = 0x21000000 | size | (write ? 0x80000000 : 0);
	TEST_CHECK(!sdio_card_ops.command(card, 53, arg, &response) && !response.words[0]);
	if (write) {
		TEST_CHECK(!sdio_card_ops.write(card, frame, size));
	} else {
		TEST_CHECK(!sdio_card_ops.read(card, frame, size));
	}
	TEST_CHECK(!sdio_card_ops.transfer_done(card));
}

static uint8 command(uint32 code, uint32 length)
{
	uint32 size = 28 + length;
	memset(frame, 0, size);
	frame[0] = (uint8)size;
	frame[1] = (uint8)(size >> 8);
	frame[2] = (uint8)~frame[0];
	frame[3] = (uint8)~frame[1];
	frame[4] = card->port.tx_sequence;
	frame[7] = 12;
	frame[12] = (uint8)code;
	frame[13] = (uint8)(code >> 8);
	frame[16] = (uint8)length;
	frame[17] = (uint8)(length >> 8);
	frame[20] = 2;
	memcpy(frame + 28, params, length);
	transfer(TRUE, size);
	transfer(FALSE, 64);
	TEST_CHECK(frame[5] == SDPCM_CONTROL && frame[12] == (uint8)code);
	return frame[24];
}

static uint8 scan(uint16 sync, uint32 length)
{
	memcpy(params, "escan", 6);
	params[6] = 1;
	params[10] = 1;
	params[12] = (uint8)sync;
	params[13] = (uint8)(sync >> 8);
	return command(263, length + 6);
}

static void prepare(void)
{
	memset(params, 0, sizeof(params));
	memset(params + 50, 255, 6);
	params[56] = 2;
	memset(params + 58, 255, 16);
}

static void event(uint16 sync, uint8 status)
{
	TEST_CHECK(card->port.count && irq);
	transfer(FALSE, 64);
	TEST_CHECK(frame[5] == SDPCM_EVENT && frame[12] == 0x20);
	TEST_CHECK(frame[28] == 0x88 && frame[29] == 0x6c);
	TEST_CHECK(frame[30] == 0x80 && frame[31] == 1 && frame[39] == 1);
	TEST_CHECK(frame[47] == 69 && frame[51] == status);
	transfer(FALSE, 256);
	TEST_CHECK((frame[32] | frame[33] << 8) == sync);
	TEST_CHECK(frame[34] == (status == SCAN_PARTIAL));
	if (status == SCAN_PARTIAL) {
		const uint8 *bss = frame + 36;
		TEST_CHECK(bss[0] == 109 && bss[16] == 1 && bss[18] == 7);
		TEST_CHECK(!memcmp(bss + 19, "athrill", 7));
		TEST_CHECK(bss[72] == 6 && bss[73] == 16 && bss[78] == 206 && bss[79] == 255);
		TEST_CHECK(bss[116] == 128 && bss[120] == 34);
		TEST_CHECK(!memcmp(bss + 128, "\0\7athrill", 9));
	}
}

static void complete(uint16 sync, uint32 first, uint32 end)
{
	TEST_CHECK(tick(0) == first);
	TEST_CHECK(tick(first - 1) == 1 && !card->port.count);
	TEST_CHECK(tick(1) == (first == end ? ATHRILL_DEVICE_NO_EVENT : end - first));
	if (first != end) {
		event(sync, SCAN_PARTIAL);
		TEST_CHECK(tick(end - first) == ATHRILL_DEVICE_NO_EVENT);
	}
	event(sync, SCAN_SUCCESS);
	TEST_CHECK(!card->port.count && tick(1000000) == ATHRILL_DEVICE_NO_EVENT);
}

int main(void)
{
	properties();
	card = create(NULL);
	TEST_CHECK(card && card->fmac.ap.length == 7);
	AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .request_tick = request_tick};
	card->resources = &resources;
	card->selected = TRUE;
	card->chip.boot.ready = TRUE;
	card->chip.mask = 0x40;
	card->cccr[2] = 6;
	card->cccr[3] = 6;
	card->cccr[4] = 3;
	sdio_card_irq(card, set_irq, NULL);
	card->fmac.up = TRUE;
	card->fmac.events[8] = 0x20;
	TEST_CHECK(tick(0) == ATHRILL_DEVICE_NO_EVENT);
	prepare();
	for (uint32 i = 0; i < 72; i++) {
		TEST_CHECK(scan(1, i));
	}
	TEST_CHECK(scan(1, 73));
	params[74] = 255;
	TEST_CHECK(scan(1, 72));
	prepare();
	params[14] = 33;
	TEST_CHECK(scan(1, 72));
	prepare();
	for (uint16 id = 65520; id != 4; id++) {
		TEST_CHECK(!scan(id, 72) && wake);
		complete(id, 240000, 440000);
	}
	params[74] = 3;
	params[78] = 1;
	params[79] = 16;
	params[80] = 6;
	params[81] = 16;
	params[82] = 11;
	params[83] = 16;
	params[76] = 1;
	params[86] = 7;
	memcpy(params + 90, "athrill", 7);
	params[57] = 1;
	memset(params + 66, 0, 4);
	params[66] = 13;
	TEST_CHECK(scan(5, 115) && scan(5, 117));
	TEST_CHECK(!scan(5, 116));
	complete(5, 26000, 39000);
	params[90] = 'b';
	TEST_CHECK(!scan(6, 116));
	complete(6, 39000, 39000);
	params[90] = 'a';
	params[80] = 3;
	TEST_CHECK(!scan(7, 116));
	complete(7, 39000, 39000);
	prepare();
	params[74] = 14;
	for (uint32 i = 0; i < 14; i++) {
		params[78 + 2 * i] = i + 1;
		params[79 + 2 * i] = 0x10;
	}
	TEST_CHECK(!scan(7, 100));
	complete(7, 240000, 560000);
	prepare();
	card->fmac.events[8] = 0;
	TEST_CHECK(!scan(8, 72));
	TEST_CHECK(tick(0) == 240000 && tick(440000) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!card->port.count && !card->fmac.scan.running);
	card->fmac.events[8] = 0x20;
	TEST_CHECK(!scan(9, 72) && scan(10, 72) == 240);
	params[10] = 3;
	TEST_CHECK(command(263, 14) && card->fmac.scan.running);
	params[12] = 9;
	TEST_CHECK(!command(263, 14) && tick(0) == ATHRILL_DEVICE_NO_EVENT);
	event(9, SCAN_ABORT);
	TEST_CHECK(!card->port.count && command(263, 14));
	prepare();
	TEST_CHECK(!scan(10, 72) && tick(0) == 240000);
	memset(params, 0, 68);
	params[60] = 1;
	params[64] = 255;
	params[65] = 255;
	TEST_CHECK(!command(50, 68) && tick(0) == ATHRILL_DEVICE_NO_EVENT);
	event(10, SCAN_ABORT);
	prepare();
	TEST_CHECK(!scan(11, 72) && tick(0) == 240000);
	TEST_CHECK(!command(3, 4) && tick(0) == ATHRILL_DEVICE_NO_EVENT);
	event(11, SCAN_ABORT);
	TEST_CHECK(scan(12, 72));
	card->fmac.up = TRUE;
	TEST_CHECK(!scan(13, 72) && tick(0) == 240000);
	for (uint32 i = 0; i < SDPCM_QUEUE - 1; i++) {
		TEST_CHECK(!sdpcm_send(&card->port, SDPCM_EVENT, params, 4));
	}
	TEST_CHECK(tick(440000) == ATHRILL_DEVICE_NO_EVENT && card->fmac.scan.running);
	TEST_CHECK(card->port.count == SDPCM_QUEUE - 1);
	transfer(FALSE, 64);
	TEST_CHECK(wake && tick(0) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(card->port.count == SDPCM_QUEUE - 1 && card->fmac.scan.running);
	for (uint32 i = 1; i < SDPCM_QUEUE - 1; i++) {
		transfer(FALSE, 64);
	}
	event(13, SCAN_PARTIAL);
	TEST_CHECK(wake && tick(0) == ATHRILL_DEVICE_NO_EVENT);
	event(13, SCAN_SUCCESS);
	TEST_CHECK(!card->port.count && !card->fmac.scan.running);
	model->destroy(card);
	return 0;
}
