/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "hci.h"
#include "uart_flow.h"
#include "test_check.h"
#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_bcm_bt_model;
static void *chip;
static AthrillDeviceGpioEdge shutdown;
static uint64 clock_now;
static uint8 output[64];
static uint32 count;
static std_bool cts;
static const uint8 read_address[] = {1, 9, 16, 0};
static uint32 feed_at;				/* the byte of the output during which read_address ends, or 0 */

static uint64 now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 rate(void *target)
{
	(void)target;
	return 11520000U;
}

static void wake(void *context)
{
	(void)context;
}

static void set_cts(void *context, std_bool ready)
{
	(void)context;
	cts = ready;
}

static sint32 get_gpio(void *context, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(!strcmp(property, "shutdown-gpios") && index == 0U);
	line->value = 42;
	return 0;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	(void)context;
	TEST_CHECK(line.value == 42 && instance == chip);
	shutdown = edge;
	return 0;
}

static sint32 send_byte(void *context, uint8 data)
{
	(void)context;
	TEST_CHECK(count < sizeof(output));
	output[count++] = data;
	if (count == feed_at) {
		return model->uart->receive_byte(chip, read_address[3]);
	}
	return 0;
}

static sint32 property(void *context, const char *key, const void **data, uint32 *size)
{
	static const uint8 address[] = {2, 3, 4, 5, 6, 7};

	(void)context;
	TEST_CHECK(!strcmp(key, "local-bd-address"));
	*data = address;
	*size = sizeof(address);
	return 0;
}

static uint64 tick(uint64 delta)
{
	AthrillDeviceTickResult result = {0};

	clock_now += delta;
	TEST_CHECK(model->tick(chip, clock_now, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void feed(const uint8 *data, uint32 size)
{
	for (uint32 i = 0; i < size; i++) {
		TEST_CHECK(model->uart->receive_byte(chip, data[i]) == 0);
	}
}

static void power_on(void)
{
	shutdown(chip, TRUE);
	TEST_CHECK(!cts && tick(0) == 11520U);
	TEST_CHECK(tick(11520U) == ATHRILL_DEVICE_NO_EVENT && cts);
}

int main(void)
{
	AthrillDeviceNodeOps node_ops = {.get_property = property};
	AthrillDeviceNode node = {.ops = &node_ops};
	AthrillDeviceTargetOps ops = {.time_now = now, .time_frequency_hz = rate};
	AthrillDeviceResourceOps resources = {.get_gpio = get_gpio, .watch_gpio = watch,
		.request_tick = wake, .uart_send = send_byte};
	AthrillDeviceCreateArgs args = {.node = &node, .target_ops = &ops};
	AthrillDeviceConnectArgs connect = {.resources = &resources};
	UartFlow flow = {.set_cts = set_cts, .rts = TRUE, .baud = 115200U};
	const uint8 speed[] = {1, 0x18, 0xfc, 6, 0, 0, 0xc0, 0xc6, 0x2d, 0};

	TEST_CHECK(model->create(&args, &chip) == 0);
	((const UartFlowOps *)model->uart)->bind(chip, &flow);
	TEST_CHECK(model->connect(chip, &connect) == 0);
	TEST_CHECK(model->reset(chip) == 0);
	power_on();
	feed(speed, 5);
	shutdown(chip, FALSE);
	TEST_CHECK(!cts && tick(1000U) == ATHRILL_DEVICE_NO_EVENT && !count);
	power_on();
	feed(speed, sizeof(speed));
	TEST_CHECK(!cts && tick(0) == 1000U);
	for (uint32 i = 0; i < 7U; i++) {
		tick(1000U);
		TEST_CHECK(count == i + 1U);
	}
	TEST_CHECK(cts && output[6] == HCI_OK);
	TEST_CHECK(model->uart->receive_byte(chip, 1) < 0);
	flow.baud = 3000000U;
	feed(read_address, sizeof(read_address));
	TEST_CHECK(tick(0) == 39U);
	tick(39U);
	shutdown(chip, FALSE);
	TEST_CHECK(tick(1000U) == ATHRILL_DEVICE_NO_EVENT && count == 8U);
	power_on();
	flow.baud = 115200U;
	feed(read_address, sizeof(read_address));
	tick(0);
	for (uint32 i = 0; i < 13U; i++) {
		tick(1000U);
	}
	TEST_CHECK(count == 21U && cts && !memcmp(output + 15, (uint8[]){7, 6, 5, 4, 3, 2}, 6));
	/* a command ends while a byte of the answer before goes out: both answers are complete */
	feed(read_address, sizeof(read_address));
	feed(read_address, 3U);
	feed_at = 26U;
	tick(0);
	for (uint32 i = 0; i < 26U; i++) {
		tick(1000U);
	}
	TEST_CHECK(count == 47U && !memcmp(output + 21, output + 8, 13) && !memcmp(output + 34, output + 8, 13));
	model->destroy(chip);
	return 0;
}
