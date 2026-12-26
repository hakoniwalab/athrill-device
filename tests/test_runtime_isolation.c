/* SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "net.h"
#include "test_check.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <process.h>
#define getpid _getpid
#else
#include <unistd.h>
#endif

#define ROUNDS 200U
#define UART1 0x40011000U
#define UART2 0x40004400U
#define EXTI 0x40013c00U
#define SYSCFG 0x40013800U
#define SPI_F7 0x40013000U
#define SPI_H7 0x40003800U

typedef struct {
	uint64 address;
	uint64 size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

typedef struct {
	Window windows[8];
	uint32 window_count;
	uint32 irq[64];
	uint64 now;
	uint32 index;
	char index_text[2];
	char tcp_port[16];
	char udp_port[16];
	uint16_t tcp_base;
	uint16_t udp_base;
	std_bool network;
	atomic_uint *phase;
} Target;

static sint32 mmio_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	Target *t = context;
	TEST_CHECK(t->window_count < 8U);
	t->windows[t->window_count] = (Window){address, size, ops, instance};
	token->value = ++t->window_count;
	return 0;
}

static void mmio_unregister(void *context, AthrillDeviceMmioToken token)
{
	Target *t = context;
	TEST_CHECK(token.value != 0U && token.value <= t->window_count);
	t->windows[token.value - 1U].ops = NULL;
	while (t->window_count != 0U && t->windows[t->window_count - 1U].ops == NULL) {
		t->window_count--;
	}
}

static Window *window(Target *t, uint64 address)
{
	for (uint32 i = 0; i < t->window_count; i++) {
		Window *w = &t->windows[i];
		if (w->ops != NULL && address >= w->address && address < w->address + w->size) {
			return w;
		}
	}
	TEST_CHECK(FALSE);
	return NULL;
}

static uint64 read_reg(Target *t, uint64 address)
{
	Window *w = window(t, address);
	uint64 value;
	TEST_CHECK(w->ops->read(w->instance, address, 4U, &value) == 0);
	return value;
}

static void write_reg(Target *t, uint64 address, uint64 value)
{
	Window *w = window(t, address);
	TEST_CHECK(w->ops->write(w->instance, address, 4U, value) == 0);
}

static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(spec->cell_count == 1U);
	line->value = spec->cells[0];
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	Target *t = context;
	TEST_CHECK(line.value < 64U);
	if (asserted) {
		t->irq[line.value]++;
	}
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	(void)line;
	return FALSE;
}

static uint64 time_now(void *context) { return ((Target *)context)->now; }
static uint64 time_frequency(void *context) { (void)context; return 1000000U; }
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
	Target *t = context;
	if (strcmp(key, ATHRILL_DEVICE_MACHINE_INDEX_HOST_VALUE) == 0) {
		*value = t->index_text;
	} else if (strcmp(key, "DEVICE_CONFIG_STM32_UART1_TCP_PORT") == 0) {
		*value = t->tcp_port;
	} else if (strcmp(key, "DEVICE_CONFIG_STM32_UART2_UDP_LISTEN_PORT") == 0) {
		*value = t->udp_port;
	} else if (strcmp(key, "DEVICE_CONFIG_STM32_UART2_UDP_PEER_1") == 0) {
		*value = "127.0.0.1@9";
	} else if (strcmp(key, "DEVICE_CONFIG_STM32_CONSOLE_UART") == 0 || strcmp(key, "DEVICE_CPU_FREQ") == 0) {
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

static void rendezvous(Target *t)
{
	unsigned arrived = atomic_fetch_add(t->phase, 1U) + 1U;
	unsigned both = (arrived + 1U) & ~1U;
	while (atomic_load(t->phase) < both) {
		net_sleep_us(100);
	}
}

static void tick(Target *t, AthrillDeviceRuntime *runtime)
{
	AthrillDeviceTickResult result;
	t->now += 1000U;
	TEST_CHECK(athrill_device_tick(runtime, t->now, &result) == 0);
}

static void expect_byte(Target *t, AthrillDeviceRuntime *runtime, uint64 base, uint8 data)
{
	for (uint32 i = 0U; i < 1000U; i++) {
		tick(t, runtime);
		if ((read_reg(t, base + 0x1cU) & 0x20U) != 0U) {
			TEST_CHECK(read_reg(t, base + 0x24U) == data);
			return;
		}
		net_sleep_us(1000);
	}
	TEST_CHECK(FALSE);
}

static void check_graph(Target *t, AthrillDeviceRuntime *runtime, uint8 byte)
{
	uint32 route = t->index + 1U;
	write_reg(t, SYSCFG + 8U, route);
	write_reg(t, EXTI, 1U);
	write_reg(t, EXTI + 8U, 1U);
	write_reg(t, SPI_F7 + 0x10U, byte);
	write_reg(t, SPI_H7 + 0x08U, 7U + t->index);
	write_reg(t, UART1 + 0x0cU, 2U + t->index);
	write_reg(t, UART2 + 0x0cU, 4U + t->index);
	write_reg(t, UART1, 0x25U); /* UE, RE, RXNEIE */
	write_reg(t, UART2, 0x25U);
	rendezvous(t);
	TEST_CHECK(read_reg(t, SYSCFG + 8U) == route);
	TEST_CHECK(read_reg(t, SPI_F7 + 0x10U) == byte);
	TEST_CHECK((read_reg(t, SPI_H7 + 0x08U) & 0x1fU) == 7U + t->index);
	TEST_CHECK(read_reg(t, UART1 + 0x0cU) == 2U + t->index);
	TEST_CHECK(read_reg(t, UART2 + 0x0cU) == 4U + t->index);
	/* Only this runtime's selected GPIO port can pend EXTI0. */
	TEST_CHECK(athrill_device_gpio_drive(runtime, "/gpio@40020000", 0U, TRUE) == 0);
	TEST_CHECK(t->irq[6] == 0U);
	const char *port = t->index == 0U ? "/gpio@40020400" : "/gpio@40020800";
	TEST_CHECK(athrill_device_gpio_drive(runtime, port, 0U, TRUE) == 0);
	TEST_CHECK(t->irq[6] == 1U);
	TEST_CHECK(read_reg(t, EXTI + 0x14U) == 1U);
	TEST_CHECK(athrill_device_console_input(runtime, 0U, byte) == 0);
	expect_byte(t, runtime, UART1, byte);
	TEST_CHECK(t->irq[37] != 0U && t->irq[38] == 0U);
}

static void check_ports(Target *t, std_bool bound)
{
	NetSocket socket;
	NetAddr tcp = {NET_LOOPBACK, (uint16_t)(t->tcp_base + t->index)};
	NetAddr udp = {NET_LOOPBACK, (uint16_t)(t->udp_base + t->index)};
	int result = net_tcp_listen(&tcp, 1, &socket);
	TEST_CHECK(result == (bound ? -NET_EADDRINUSE : NET_OK));
	if (!bound) {
		net_close(&socket);
	}
	result = net_udp_open(&udp, &socket);
	TEST_CHECK(result == (bound ? -NET_EADDRINUSE : NET_OK));
	if (!bound) {
		net_close(&socket);
	}
}

static void *worker(void *arg)
{
	Target *t = arg;
	AthrillDeviceBuildOptions options = {.dtb_path = TEST_DTB_DIR "/runtime-isolation.dtb"};
	for (uint32 round = 0U; round < ROUNDS; round++) {
		AthrillDeviceRuntime *runtime = NULL;
		t->window_count = 0U;
		t->now = 0U;
		memset(t->irq, 0, sizeof(t->irq));
		rendezvous(t);
		TEST_CHECK(athrill_device_build(&options, &ops, t, &runtime) == 0);
		TEST_CHECK(athrill_device_reset(runtime) == 0);
		check_graph(t, runtime, (uint8)(0x41U + t->index));
		NetSocket client = net_socket_invalid();
		NetSocket peer = net_socket_invalid();
		if (t->network) {
			check_ports(t, TRUE);
		}
		if (t->network && round == ROUNDS - 1U) {
			NetAddr tcp = {NET_LOOPBACK, (uint16_t)(t->tcp_base + t->index)};
			NetAddr udp = {NET_LOOPBACK, (uint16_t)(t->udp_base + t->index)};
			uint8 data = (uint8)(0x61U + t->index);
			TEST_CHECK(net_tcp_connect(&tcp, NET_TCP_NODELAY, &client) == NET_OK);
			TEST_CHECK(net_udp_open(NULL, &peer) == NET_OK);
			TEST_CHECK(net_send(client, &data, 1U) == 1);
			TEST_CHECK(net_sendto(peer, &data, 1U, &udp) == 1);
			expect_byte(t, runtime, UART1, data);
			expect_byte(t, runtime, UART2, data);
			/* A rebuild preserves the TCP connection and UDP binding. */
			t->now = 0U;
			TEST_CHECK(athrill_device_rebuild(runtime, &options, &ops, t, &runtime) == 0);
			TEST_CHECK(athrill_device_reset(runtime) == 0);
			write_reg(t, UART1 + 0x0cU, 2U);
			write_reg(t, UART2 + 0x0cU, 2U);
			write_reg(t, UART1, 5U);
			write_reg(t, UART2, 5U);
			TEST_CHECK(net_send(client, &data, 1U) == 1);
			TEST_CHECK(net_sendto(peer, &data, 1U, &udp) == 1);
			expect_byte(t, runtime, UART1, data);
			expect_byte(t, runtime, UART2, data);
			/* Leave more data than the receive rings can hold, with no further ticks. */
			uint8 buffer[1024];
			memset(buffer, data, sizeof(buffer));
			for (uint32 i = 0U; i < 72U; i++) {
				uint32 sent = 0U;
				while (sent < sizeof(buffer)) {
					long n = net_send(client, buffer + sent, sizeof(buffer) - sent);
					TEST_CHECK(n > 0);
					sent += (uint32)n;
				}
				TEST_CHECK(net_sendto(peer, buffer, sizeof(buffer), &udp) == (long)sizeof(buffer));
			}
		} else {
			TEST_CHECK(athrill_device_rebuild(runtime, &options, &ops, t, &runtime) == 0);
		}
		rendezvous(t);
		TEST_CHECK(athrill_device_reset(runtime) == 0);
		TEST_CHECK(read_reg(t, SYSCFG + 8U) == 0U);
		TEST_CHECK(read_reg(t, EXTI + 0x14U) == 0U);
		TEST_CHECK(read_reg(t, UART1 + 0x0cU) == 0U);
		rendezvous(t);
		athrill_device_destroy(runtime);
		net_close(&client);
		net_close(&peer);
		if (t->network && round != ROUNDS - 1U) {
			check_ports(t, FALSE);
		}
		TEST_CHECK(t->window_count == 0U);
	}
	return NULL;
}

/*
 * Choose adjacent free ports so both runtime indexes use the same base. Every round gives the ports back
 * and takes them again, so they must be ports that no system hands out by itself: Linux begins at 32768,
 * macOS and Windows at 49152. Tests that run at the same time begin at different ports, by process number.
 */
static std_bool choose_ports(std_bool tcp, uint16_t *base)
{
	const uint32 first_port = 26000U;
	const uint32 pairs = 3000U;
	uint32 begin = (uint32)getpid() % pairs;
	for (uint32 attempt = 0U; attempt < pairs; attempt++) {
		NetSocket first, second;
		NetAddr addr = {NET_LOOPBACK, (uint16_t)(first_port + (((begin + attempt) % pairs) * 2U))};
		int result = tcp ? net_tcp_listen(&addr, 1, &first) : net_udp_open(&addr, &first);
		if (result != NET_OK) {
			continue;
		}
		*base = addr.port;
		addr.port++;
		result = tcp ? net_tcp_listen(&addr, 1, &second) : net_udp_open(&addr, &second);
		if (result == NET_OK) {
			net_close(&second);
		}
		net_close(&first);
		if (result == NET_OK) {
			return TRUE;
		}
	}
	return FALSE;
}

int main(void)
{
	pthread_t threads[2];
	atomic_uint phase;
	atomic_init(&phase, 0U);
	uint16_t tcp_base = 25000U;
	uint16_t udp_base = 25010U;
	std_bool network = net_init() == NET_OK && choose_ports(TRUE, &tcp_base) && choose_ports(FALSE, &udp_base);
	if (!network) {
		puts("Socket creation unavailable: testing MMIO, IRQ, console and failed link opens");
	}
	Target targets[2] = {0};
	for (uint32 i = 0U; i < 2U; i++) {
		Target *t = &targets[i];
		t->index = i;
		t->phase = &phase;
		t->network = network;
		t->tcp_base = tcp_base;
		t->udp_base = udp_base;
		(void)snprintf(t->index_text, sizeof(t->index_text), "%u", i);
		(void)snprintf(t->tcp_port, sizeof(t->tcp_port), "%u", t->tcp_base);
		(void)snprintf(t->udp_port, sizeof(t->udp_port), "%u", t->udp_base);
		TEST_CHECK(pthread_create(&threads[i], NULL, worker, t) == 0);
	}
	for (uint32 i = 0U; i < 2U; i++) {
		TEST_CHECK(pthread_join(threads[i], NULL) == 0);
	}
	puts("Two runtimes: 200 rounds passed");
	net_fini();
	return 0;
}
