/* The Wi-Fi of the ESP32-C3 and the ESP32-S3: what the Devicetree may say, and one way into the network with the values of a record.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>

#define MAC 0x60033000U
#define ANALOG 0x6000e000U
#define RAM 0x3fc80000U
#define US 160U

typedef struct {
	const char *ssid;
	uint32 ssid_size;
	uint32 channel;
	uint32 channel_size;
	std_bool host;
	uint64 mac_size;
	uint64 analog_size;
	const char *port;
	uint32 mac_offset;
	uint32 analog_offset;
	const char *chip;
} Node;

static const AthrillDeviceModelOps *model = &athrill_device_esp32_wifi_model;
static uint8 ram[0x4000];
static uint64 now;
static std_bool irq;

static uint64 time_now(void *target) { (void)target; return now; }
static uint64 frequency(void *target) { (void)target; return 1000000U * US; }
static void end_batch(void *target) { (void)target; }

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value == 9 && high != irq);
	irq = high;
	return 0;
}

static sint32 read_ram(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if (address < RAM || address - RAM > sizeof(ram) - size) {
		return -1;
	}
	memcpy(data, ram + (address - RAM), size);
	return 0;
}

static sint32 write_ram(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	TEST_CHECK(address >= RAM && address - RAM <= sizeof(ram) - size);
	memcpy(ram + (address - RAM), data, size);
	return 0;
}

static sint32 host_value(void *target, const char *key, const char **value)
{
	const Node *node = target;

	TEST_CHECK(!strcmp(key, "DEVICE_CONFIG_WIFI_TCP_PORT"));
	*value = node->port;
	return node->port ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	const Node *node = context;

	*address = index ? ANALOG + node->analog_offset : MAC + node->mac_offset;
	*size = index ? node->analog_size : node->mac_size;
	return index < 2 && *size ? 0 : -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	const Node *node = context;

	*data = node->ssid;
	*size = 0;
	if (!strcmp(name, "athrill,ssid")) {
		*size = node->ssid_size;
		return node->ssid ? 0 : -1;
	}
	if (!strcmp(name, "athrill,channel")) {
		*size = node->channel_size;
		return *size ? 0 : -1;
	}
	return !strcmp(name, "athrill,echo-host") && node->host ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const Node *node = context;

	TEST_CHECK(!strcmp(name, "athrill,channel") && !index);
	*value = node->channel;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	(void)index;
	line->value = 9;
	return 0;
}

static uint32 requests;

static void request_tick(void *context)
{
	(void)context;
	requests++;
}

static void *create(Node *config)
{
	static const AthrillDeviceTargetOps ops = {
		.time_now = time_now, .time_frequency_hz = frequency, .memory_read = read_ram, .memory_write = write_ram,
		.end_batch = end_batch, .irq_set = set_irq, .host_value = host_value
	};
	static const AthrillDeviceNodeOps node_ops = {
		.get_reg = get_reg, .get_property = get_property, .get_u32 = get_u32
	};
	AthrillDeviceNode node = {.ops = &node_ops, .context = config, .path = "/wifi",
		.matched_compatible = config->chip ? config->chip : "espressif,esp32c3-wifi"};
	AthrillDeviceCreateArgs args = {.target_ops = &ops, .target = config, .node = &node};
	void *instance = NULL;

	return model->create(&args, &instance) ? NULL : instance;
}

static void construction(void)
{
	static const Node good = {"net", 4, 1, 4, TRUE, 0x3000, 0x1000, NULL, 0, 0, NULL};
	static char name[34];
	Node s3 = good;

	s3.chip = "espressif,esp32s3-wifi";
	TEST_CHECK(!create(&s3));
	s3.mac_size = 0x2000;
	void *of_s3 = create(&s3);
	TEST_CHECK(of_s3);
	model->destroy(of_s3);

	for (uint32 i = 0; i < 22; i++) {
		Node node = good;

		switch (i) {
		case 0: break;
		case 1: node.ssid = NULL; node.channel_size = 0; node.host = FALSE; break;
		case 2: node.channel = 13; break;
		case 3: memset(name, 'n', 32); node.ssid = name; node.ssid_size = 33; break;
		case 4: node.mac_size = 0x2000; break;
		case 5: node.analog_size = 0; break;
		case 6: node.ssid_size = 1; node.ssid = ""; break;
		case 7: node.ssid_size = 3; break;
		case 8: node.ssid = "n\0t"; break;
		case 9: node.ssid = name; node.ssid_size = 34; break;
		case 10: node.channel = 0; break;
		case 11: node.channel = 14; break;
		case 12: node.channel_size = 8; break;
		case 13: node.ssid = NULL; node.host = FALSE; break;
		case 14: node.ssid = NULL; node.channel_size = 0; break;
		case 15: node.port = "0"; break;
		case 16: node.port = "65536"; break;
		case 17: node.port = "7x"; break;
		case 18: node.port = "-7"; break;
		case 19: node.mac_offset = 1; break;
		case 20: node.analog_offset = 2; break;
		default: node.port = "7"; node.ssid = NULL; node.channel_size = 0; node.host = FALSE; break;
		}
		void *instance = create(&node);

		TEST_CHECK((instance != NULL) == (i < 4));
		if (instance) {
			model->destroy(instance);
		}
	}
}

static void *wifi;

static void put(uint32 offset, uint32 value) { TEST_CHECK(!model->mmio->write(wifi, MAC + offset, 4, value)); }

static uint32 get(uint32 offset)
{
	uint64 value;

	TEST_CHECK(!model->mmio->read(wifi, MAC + offset, 4, &value));
	return (uint32)value;
}

static void word(uint32 at, uint32 value) { memcpy(ram + at, &value, 4); }

static void run(uint32 us)
{
	AthrillDeviceTickResult result;
	uint64 end = now + (uint64)us * US;

	do {
		TEST_CHECK(!model->tick(wifi, now, &result) && result.next_event_interval);
		now = result.next_event_interval < end - now ? now + result.next_event_interval : end;
	} while (now < end);
	TEST_CHECK(!model->tick(wifi, now, &result));
}

/* Sends the frame, and returns the next one that comes: its header of 48 bytes is checked */
static const uint8 *talk(const uint8 *frame, uint32 size, uint32 expected)
{
	static uint32 slot;
	uint32 list = 0x100 + 12 * slot;
	uint32 buffer = 0x400 + 0x700 * slot;
	uint32 head;

	slot = (slot + 1) % 4;
	word(list, 0x80000000U | 1604);
	word(list + 4, RAM + buffer);
	word(list + 8, 0);
	put(0x88, RAM + list);
	word(0, 0xc0000000U | (size + 4) << 12 | (size + 4));
	word(4, RAM + 0x3000);
	word(8, 0);
	memcpy(ram + 0x3000, frame, size);
	requests = 0;
	put(0xd08, 0xc0000000U | (RAM & 0xfffff));
	TEST_CHECK(requests == 1);
	run(199);
	TEST_CHECK(!irq);
	run(1);
	TEST_CHECK(irq && get(0xc3c) == 0x80 && get(0xcb0) == 1);
	put(0xc40, 0x80);
	put(0xcac, 1);
	TEST_CHECK(!irq && !get(0xcb0));
	run(200);
	TEST_CHECK(irq && get(0xc3c) == 0x01000000 && get(0x90) == RAM + list);
	put(0xc40, 0x01000000);
	memcpy(&head, ram + list, 4);
	TEST_CHECK(head == (0x40000000U | (48 + expected + 4) << 12 | 1604));
	TEST_CHECK(ram[buffer] == 0xce && ram[buffer + 3] == 0x10 && ram[buffer + 11] == 6 && ram[buffer + 20] == 0xa1);
	TEST_CHECK(ram[buffer + 44] + 256U * ram[buffer + 45] == expected + 4);
	return ram + buffer + 48;
}

static void join(void)
{
	static const uint8 station[6] = {2, 0, 0, 0, 0, 0x10};
	static const uint8 point[6] = {2, 0, 0, 0, 0, 6};
	static const AthrillDeviceResourceOps ops = {
		.struct_size = sizeof(ops), .get_interrupt = get_interrupt, .request_tick = request_tick
	};
	Node node = {"myssid", 7, 0, 0, TRUE, 0x3000, 0x1000, NULL, 0, 0, NULL};
	AthrillDeviceConnectArgs args = {.resources = &ops};
	uint8 frame[128] = {0};
	const uint8 *answer;

	wifi = create(&node);
	TEST_CHECK(wifi && !model->connect(wifi, &args) && !model->reset(wifi));
	put(0xc34, 0x19a879e0);
	put(0x84, 0x80000000U);
	TEST_CHECK(!model->mmio->write(wifi, ANALOG + 0xc4, 4, 0x4a));	/* channel 6, 2437 MHz */
	memcpy(frame + 4, point, 6);
	memcpy(frame + 10, station, 6);
	memcpy(frame + 16, point, 6);
	frame[0] = 0xb0;
	frame[26] = 1;
	answer = talk(frame, 30, 30);
	TEST_CHECK(answer[0] == 0xb0 && !memcmp(answer + 4, station, 6) && answer[26] == 2 && !answer[28]);
	frame[0] = 0;
	frame[24] = 1;
	frame[26] = 10;
	frame[28] = 0;
	frame[29] = 6;
	memcpy(frame + 30, "myssid", 6);
	answer = talk(frame, 36, 24 + 6 + 10 + 6);
	TEST_CHECK(answer[0] == 0x10 && !answer[26] && answer[28] == 1 && answer[29] == 0xc0);
	/* Who has 192.168.77.1? */
	static const uint8 question[] = {
		0xaa, 0xaa, 3, 0, 0, 0, 8, 6, 0, 1, 8, 0, 6, 4, 0, 1, 2, 0, 0, 0, 0, 0x10, 192, 168, 77, 2,
		0, 0, 0, 0, 0, 0, 192, 168, 77, 1
	};
	frame[0] = 8;
	frame[1] = 1;
	memset(frame + 16, 255, 6);
	memcpy(frame + 24, question, sizeof(question));
	answer = talk(frame, 24 + sizeof(question), 24 + 8 + 46);
	TEST_CHECK(answer[0] == 8 && answer[1] == 2 && !memcmp(answer + 24, question, 15) && answer[39] == 2);
	TEST_CHECK(answer[40] == 2 && answer[45] == 0xbb && answer[46] == 192 && answer[49] == 1);
	model->destroy(wifi);
}

int main(void)
{
	construction();
	join();
	return 0;
}
