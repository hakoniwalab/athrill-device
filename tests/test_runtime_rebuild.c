/* SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "stm32_uart_tcp.h"
#include "stm32_uart_udp.h"
#include "test_check.h"

#include <string.h>

/* Substitute the host links at link time so the graph can be tested without
 * sockets. A queued byte and the open/close counts represent link state. */
struct UartTcp { uint8 pending; };
struct UartUdp { uint8 pending; };
static UartTcp *tcp;
static UartUdp *udp;
static uint32 opens, closes, reuses;

UartTcp *stm32_uart_tcp_open(UartTcp *existing, uint32 number, uint32 port)
{
	TEST_CHECK(number == 1U && port == 25000U);
	if (existing != NULL) {
		TEST_CHECK(existing == tcp);
		reuses++;
		return existing;
	}
	TEST_CHECK(tcp == NULL);
	tcp = calloc(1U, sizeof(*tcp));
	TEST_CHECK(tcp != NULL);
	opens++;
	return tcp;
}

UartUdp *stm32_uart_udp_open(UartUdp *existing, uint32 number, const Stm32UartLink *link)
{
	TEST_CHECK(number == 2U && link->udp_listen_port == 25010U);
	if (existing != NULL) {
		TEST_CHECK(existing == udp);
		reuses++;
		return existing;
	}
	TEST_CHECK(udp == NULL);
	udp = calloc(1U, sizeof(*udp));
	TEST_CHECK(udp != NULL);
	opens++;
	return udp;
}

void stm32_uart_tcp_close(UartTcp *link)
{
	if (link != NULL) {
		TEST_CHECK(link == tcp);
		free(link);
		tcp = NULL;
		closes++;
	}
}

void stm32_uart_udp_close(UartUdp *link)
{
	if (link != NULL) {
		TEST_CHECK(link == udp);
		free(link);
		udp = NULL;
		closes++;
	}
}

void stm32_uart_tcp_transmit(UartTcp *link, uint8 data)
{
	(void)link;
	(void)data;
}

void stm32_uart_udp_transmit(UartUdp *link, uint8 data)
{
	(void)link;
	(void)data;
}

static void poll(uint8 *pending, sint32 (*send)(void *, uint8), void *context)
{
	if (*pending != 0U && send(context, *pending) == 0) {
		*pending = 0U;
	}
}

void stm32_uart_tcp_poll(UartTcp *link, sint32 (*send)(void *, uint8), void *context)
{
	TEST_CHECK(link == tcp);
	poll(&link->pending, send, context);
}

void stm32_uart_udp_poll(UartUdp *link, sint32 (*send)(void *, uint8), void *context,
	uint64 now, uint64 quiet_clocks)
{
	(void)now;
	(void)quiet_clocks;
	TEST_CHECK(link == udp);
	poll(&link->pending, send, context);
}

typedef struct {
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

typedef struct {
	Window uart[2];
	uint32 registered;
	uint64 now;
	std_bool bad_udp;
} Target;

static const uint64 uart_base[] = {0x40011000U, 0x40004400U};

static sint32 mmio_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	Target *target = context;
	(void)size;
	token->value = 0U;
	for (uint32 i = 0U; i < 2U; i++) {
		if (address == uart_base[i]) {
			TEST_CHECK(target->uart[i].ops == NULL);
			target->uart[i] = (Window){ops, instance};
			token->value = i + 1U;
		}
	}
	target->registered++;
	return 0;
}

static void mmio_unregister(void *context, AthrillDeviceMmioToken token)
{
	Target *target = context;
	TEST_CHECK(target->registered != 0U);
	if (token.value != 0U) {
		TEST_CHECK(target->uart[token.value - 1U].ops != NULL);
		target->uart[token.value - 1U].ops = NULL;
	}
	target->registered--;
}

static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}
static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)context;
	(void)line;
	(void)asserted;
	return 0;
}
static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	(void)line;
	return FALSE;
}
static uint64 time_now(void *context) { return ((Target *)context)->now; }
static uint64 time_frequency(void *context)
{
	(void)context;
	return 1000000U;
}
static void end_batch(void *context) { (void)context; }
static sint32 console_write(void *context, uint32 channel, uint8 data)
{
	(void)context;
	(void)channel;
	(void)data;
	return 0;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	Target *target = context;
	if (strcmp(key, "DEVICE_CONFIG_STM32_UART1_TCP_PORT") == 0) {
		*value = "25000";
	} else if (strcmp(key, "DEVICE_CONFIG_STM32_UART2_UDP_LISTEN_PORT") == 0) {
		*value = target->bad_udp ? "invalid" : "25010";
	} else if (strcmp(key, "DEVICE_CONFIG_STM32_UART2_UDP_PEER_1") == 0) {
		*value = "127.0.0.1@9";
	} else if (strcmp(key, "DEVICE_CPU_FREQ") == 0) {
		*value = "1";
	} else {
		return -1;
	}
	return 0;
}

static const AthrillDeviceTargetOps ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps), .mmio_register = mmio_register,
	.mmio_unregister = mmio_unregister, .irq_resolve = irq_resolve, .irq_set = irq_set,
	.irq_is_active = irq_is_active, .time_now = time_now, .time_frequency_hz = time_frequency,
	.end_batch = end_batch, .console_write = console_write, .host_value = host_value,
};

static void expect_byte(Target *target, AthrillDeviceRuntime *runtime, uint32 i, uint8 expected)
{
	Window *window = &target->uart[i];
	uint64 base = uart_base[i];
	uint64 value;
	TEST_CHECK(window->ops->write(window->instance, base + 0x0cU, 4U, 2U) == 0);
	TEST_CHECK(window->ops->write(window->instance, base, 4U, 5U) == 0);
	for (uint32 step = 0U; step < 10U; step++) {
		AthrillDeviceTickResult result;
		target->now += 1000U;
		TEST_CHECK(athrill_device_tick(runtime, target->now, &result) == 0);
		TEST_CHECK(window->ops->read(window->instance, base + 0x1cU, 4U, &value) == 0);
		if ((value & 0x20U) != 0U) {
			TEST_CHECK(window->ops->read(window->instance, base + 0x24U, 4U, &value) == 0);
			TEST_CHECK(value == expected);
			return;
		}
	}
	TEST_CHECK(FALSE);
}

int main(void)
{
	AthrillDeviceBuildOptions options = {.dtb_path = TEST_DTB_DIR "/runtime-isolation.dtb"};
	AthrillDeviceRuntime *runtime = NULL;
	Target target = {0};
	TEST_CHECK(athrill_device_rebuild(NULL, &options, &ops, &target, &runtime) == 0);
	TEST_CHECK(opens == 2U && closes == 0U);
	tcp->pending = 0x41U;
	expect_byte(&target, runtime, 0U, 0x41U);
	udp->pending = 0x42U;
	expect_byte(&target, runtime, 1U, 0x42U);
	tcp->pending = 0x43U;
	udp->pending = 0x44U;
	target.now = 0U;
	TEST_CHECK(athrill_device_rebuild(runtime, &options, &ops, &target, &runtime) == 0);
	TEST_CHECK(opens == 2U && closes == 0U && reuses == 2U);
	expect_byte(&target, runtime, 0U, 0x43U);
	expect_byte(&target, runtime, 1U, 0x44U);

	/* A failed replacement must release the old links and all registrations. */
	target.bad_udp = TRUE;
	TEST_CHECK(athrill_device_rebuild(runtime, &options, &ops, &target, &runtime) != 0);
	TEST_CHECK(runtime == NULL && target.registered == 0U && opens == closes);
	target.bad_udp = FALSE;
	TEST_CHECK(athrill_device_build(&options, &ops, &target, &runtime) == 0);
	TEST_CHECK(athrill_device_rebuild(runtime, NULL, &ops, &target, &runtime) != 0);
	TEST_CHECK(runtime == NULL && target.registered == 0U && opens == closes);
	TEST_CHECK(athrill_device_build(&options, &ops, &target, &runtime) == 0);
	TEST_CHECK(athrill_device_rebuild(runtime, &options, &ops, &target, NULL) != 0);
	TEST_CHECK(target.registered == 0U && opens == closes);
	TEST_CHECK(athrill_device_build(&options, &ops, &target, &runtime) == 0);
	athrill_device_destroy(runtime);
	TEST_CHECK(target.registered == 0U && opens == closes);
	puts("Runtime rebuild: links preserved and released on failure");
	return 0;
}
