/* EV3 display and GPIO keys through the board DTB. SPDX-License-Identifier: MIT */
#include "am1808_board.h"
#include "screen_vnc.h"
#include "state_check.h"

#ifndef _WIN32
#include <sys/socket.h>
#endif

enum { GPIO = 0x01e26000, SPI = 0x01f0e000, WIDTH = 178, HEIGHT = 128 };
static const char *scale, *events;
static std_bool is_restoring;

static std_bool restoring(void *instance)
{
	(void)instance;
	return is_restoring;
}

static sint32 settings(void *instance, const char *key, const char **value)
{
	if (scale && !strcmp(key, "DEVICE_CONFIG_SCREEN_SCALE")) {
		*value = scale;
		return 0;
	}
	if (events && !strcmp(key, "DEVICE_CONFIG_BUTTON_EVENTS")) {
		*value = events;
		return 0;
	}
	return host(instance, key, value);
}

static AthrillDeviceRuntime *open_board(std_bool valid)
{
	static AthrillDeviceTargetOps configured;
	configured = target;
	configured.host_value = settings;
	configured.restoring = restoring;
	AthrillDeviceRuntime *runtime = NULL;
	TEST_CHECK((try_board(&configured, &runtime) == 0) == valid);
	return runtime;
}

static void invalid_settings(void)
{
	const char *bad_scale[] = { "", "0", "9", "-1", "1.5", "2x", " 4" };
	for (unsigned i = 0; i < sizeof(bad_scale) / sizeof(*bad_scale); i++) {
		scale = bad_scale[i];
		open_board(FALSE);
	}
	scale = "8";
	athrill_device_destroy(open_board(TRUE));
	scale = NULL;
	const char *bad_events[] = {
		"", "1", "1:left", "1:left:down,", "1:left:downx", "1:left:DOWN",
		"1:unknown:up", "1::up", "1:left:down,0:left:up", "1:left:down,,2:left:up",
		"-1:left:up", "1.5:left:down", " 1:left:up", "18446744073709551616:left:down"
	};
	for (unsigned i = 0; i < sizeof(bad_events) / sizeof(*bad_events); i++) {
		events = bad_events[i];
		open_board(FALSE);
	}
	events = NULL;
	AthrillDeviceBuildOptions options = { .dtb_path = TEST_DTB_DIR "/two-screens.dtb" };
	AthrillDeviceRuntime *runtime = NULL;
	TEST_CHECK(athrill_device_build(&options, &target, NULL, &runtime) != 0);
}

static uint32 bank(unsigned pin)
{
	return GPIO + 0x10 + (pin / 32) * 0x28;
}

static std_bool high(unsigned pin)
{
	return (read_reg(bank(pin) + 0x10) & (1U << (pin % 32))) != 0;
}

static void scripted_buttons(void)
{
	events = "0:back:down,1:left:down,1:right:down,2:back:up,3:left:up,3:right:up";
	AthrillDeviceRuntime *runtime = open_board(TRUE);
	for (unsigned run = 0; run < 2; run++) {
		TEST_CHECK(!high(106) && !high(102) && !high(124));
		board_tick(runtime, 0);
		TEST_CHECK(high(106) && !high(102) && !high(124));
		board_tick(runtime, 299999);
		TEST_CHECK(!high(102) && !high(124));
		board_tick(runtime, 300000);
		TEST_CHECK(high(106) && high(102) && high(124));
		board_tick(runtime, 600000);
		TEST_CHECK(!high(106) && high(102) && high(124));
		board_tick(runtime, 900000);
		TEST_CHECK(!high(106) && !high(102) && !high(124));
		TEST_CHECK(athrill_device_reset(runtime) == 0);
		board_tick(runtime, 300000);
		TEST_CHECK(high(106) && high(102) && high(124));
		TEST_CHECK(athrill_device_reset(runtime) == 0);
	}
	athrill_device_destroy(runtime);
	events = NULL;
}

static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type, uint32 version)
{
	(void)kind;
	(void)name;
	(void)type;
	(void)version;
	return context;
}

static void end(void *context) { (void)context; }

static void board_state(AthrillDeviceRuntime *board, StateBuffer *buffer, AthrillStateMode mode)
{
	AthrillStateIo io = state_io(buffer, mode);
	AthrillStateParts parts = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(parts), .mode = mode, .context = &io, .begin = begin, .end = end
	};
	athrill_device_state(board, &parts);
	TEST_CHECK(mode == ATHRILL_STATE_LOADED || buffer->position == buffer->size);
}

/* A later row counts after a restore, also when the list was used up. */
static void later_buttons(const char *before, const char *after)
{
	enum { MS = 300000 };
	StateBuffer saved = {0};
	events = before;
	AthrillDeviceRuntime *board = open_board(TRUE);
	for (unsigned t = 0; t <= 3; t++) {
		board_tick(board, t * MS);
	}
	clock_now = 5 * MS;
	board_state(board, &saved, ATHRILL_STATE_SAVE);
	athrill_device_destroy(board);
	events = after;
	is_restoring = TRUE;
	board = open_board(TRUE);
	TEST_CHECK(athrill_device_reset(board) == 0);
	clock_now = 5 * MS;
	board_state(board, &saved, ATHRILL_STATE_CHECK);
	board_state(board, &saved, ATHRILL_STATE_LOAD);
	board_state(board, &saved, ATHRILL_STATE_LOADED);
	is_restoring = FALSE;
	for (unsigned t = 5; t <= 10; t++) {
		board_tick(board, t * MS);
		TEST_CHECK(high(102) == (t < 7));
		TEST_CHECK(high(106) == (t == 8));
	}
	athrill_device_destroy(board);
	free(saved.data);
	events = NULL;
}

#ifndef _WIN32
static NetSocket client;
static AthrillDeviceRuntime *runtime;

static void send_bytes(const uint8 *data, size_t size)
{
	while (size) {
		long sent = net_send(client, data, size);
		TEST_CHECK(sent > 0);
		data += sent;
		size -= sent;
	}
}

static void receive(uint8 *data, size_t size)
{
	unsigned waits = 0;
	while (size) {
		board_tick(runtime, ++clock_now);
		int ready = net_wait_readable(client, 2);
		if (ready == -NET_ETIMEDOUT) {
			TEST_CHECK(++waits < 1000);
			continue;
		}
		TEST_CHECK(ready == 1);
		long received = net_recv(client, data, size);
		TEST_CHECK(received > 0);
		data += received;
		size -= received;
	}
}

static void connect_viewer(unsigned factor)
{
	int pair[2];
	TEST_CHECK(socketpair(AF_UNIX, SOCK_STREAM, 0, pair) == 0);
	client.h = (uintptr_t)pair[0];
	TEST_CHECK(athrill_device_test_open_panel(runtime, (NetSocket){ (uintptr_t)pair[1] }) == 0);
	uint8 data[31];
	receive(data, 12);
	TEST_CHECK(!memcmp(data, "RFB 003.008\n", 12));
	send_bytes(data, 12);
	receive(data, 2);
	TEST_CHECK(data[0] == 1 && data[1] == 1);
	send_bytes(data, 1);
	receive(data, 4);
	TEST_CHECK(!memcmp(data, "\0\0\0\0", 4));
	send_bytes((uint8[]){1}, 1);
	receive(data, sizeof(data));
	TEST_CHECK((data[0] * 256 + data[1]) == WIDTH * factor);
	TEST_CHECK((data[2] * 256 + data[3]) == HEIGHT * factor);
}

static void picture(unsigned factor, std_bool drawn)
{
	unsigned width = WIDTH * factor;
	unsigned height = HEIGHT * factor;
	uint8 request[] = { 3, 0, 0, 0, 0, 0, width >> 8, width, height >> 8, height };
	send_bytes(request, sizeof(request));
	uint8 header[16];
	receive(header, sizeof(header));
	TEST_CHECK(!memcmp(header, "\0\0\0\1\0\0\0\0", 8));
	TEST_CHECK(!memcmp(header + 8, request + 6, 4));
	TEST_CHECK(!memcmp(header + 12, "\0\0\0\0", 4));
	uint8 row[WIDTH * 4 * 4];
	for (unsigned y = 0; y < height; y++) {
		receive(row, width * 4);
		for (unsigned x = 0; x < width; x++) {
			uint8 grey = 255;
			if (drawn && y < factor && x < 3 * factor) {
				grey = 170 - 85 * (x / factor);
			}
			TEST_CHECK(!memcmp(row + x * 4, (uint8[]){grey, grey, grey, 0}, 4));
		}
	}
}

static void transfer(uint8 value)
{
	write_reg(SPI + 0x3c, value);
	board_tick(runtime, clock_now + 64);
	TEST_CHECK(read_reg(SPI + 0x40) == 0xff);
}

static void draw(void)
{
	const uint32 command = 1U << 11;
	const uint32 select = 1U << 12;
	write_reg(bank(80), ~(1U << 16));
	write_reg(bank(80) + 8, 1U << 16);
	write_reg(bank(44) + 8, select);
	write_reg(bank(44), ~(select | command));
	write_reg(SPI, 1);
	write_reg(SPI + 0x14, 0xe00);
	write_reg(SPI + 0x50, 0x308);
	write_reg(SPI + 4, 0x1000003);
	write_reg(bank(44) + 12, select);
	transfer(0x11);
	transfer(0x29);
	for (uint8 code = 0x2a; code <= 0x2b; code++) {
		transfer(code);
		write_reg(bank(43) + 8, command);
		for (unsigned i = 0; i < 4; i++) {
			transfer(0);
		}
		write_reg(bank(43) + 12, command);
	}
	transfer(0x2c);
	write_reg(bank(43) + 8, command);
	transfer(0x73);
}

static void wait_level(unsigned pin, std_bool level)
{
	for (unsigned i = 0; i < 1000 && high(pin) != level; i++) {
		net_sleep_us(1000);
		board_tick(runtime, ++clock_now);
	}
	TEST_CHECK(high(pin) == level);
}

static void press(uint8 symbol, std_bool down)
{
	send_bytes((uint8[]){4, down, 0, 0, 0, 0, 0xff, symbol}, 8);
}

static void viewer_buttons(void)
{
	const struct { uint8 symbol; unsigned pin; } keys[] = {
		{0x51, 102}, {0x53, 124}, {0x52, 127}, {0x54, 126}, {0x0d, 29}, {0x1b, 106}
	};
	for (unsigned i = 0; i < 6; i++) {
		unsigned pin = keys[i].pin;
		uint32 mask = 1U << (pin % 32);
		TEST_CHECK(!high(pin));
		write_reg(bank(pin) + 0x14, mask);
		write_reg(bank(pin) + 0x1c, mask);
		for (unsigned edge = 0; edge < 2; edge++) {
			std_bool down = edge == 0;
			press(keys[i].symbol, down);
			wait_level(pin, down);
			TEST_CHECK(read_reg(bank(pin) + 0x24) == mask);
			write_reg(bank(pin) + 0x24, mask);
		}
	}
	for (unsigned i = 0; i < 6; i++) {
		press(keys[i].symbol, TRUE);
	}
	for (unsigned i = 0; i < 6; i++) {
		wait_level(keys[i].pin, TRUE);
	}
	net_close(&client);
	for (unsigned i = 0; i < 6; i++) {
		wait_level(keys[i].pin, FALSE);
	}
}

static void viewer(unsigned factor)
{
	scale = factor == 1 ? "1" : NULL;
	runtime = open_board(TRUE);
	connect_viewer(factor);
	picture(factor, FALSE);
	draw();
	picture(factor, TRUE);
	write_reg(bank(43) + 12, 1U << 11);
	transfer(0x28);
	picture(factor, FALSE);
	viewer_buttons();
	athrill_device_destroy(runtime);
}
#endif

int main(void)
{
	invalid_settings();
	scripted_buttons();
	later_buttons("1:left:down", "1:left:down,7:left:up,8:back:down,9:back:up");
	later_buttons("1:left:down,9:left:up", "1:left:down,7:left:up,8:back:down,9:back:up");
#ifndef _WIN32
	viewer(1);
	viewer(4);
#endif
	return 0;
}
