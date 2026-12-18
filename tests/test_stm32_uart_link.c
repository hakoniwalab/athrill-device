/* SPDX-License-Identifier: MIT */
#include "stm32_uart_link.h"
#include "test_check.h"

#include <string.h>

static const struct {
	const char *text;
	Stm32UartLinkKind kind;
	uint16_t port;
} tcp_cases[] = {
	{NULL, STM32_UART_LINK_NONE, 0U},
	{"0", STM32_UART_LINK_NONE, 0U},
	{"5760", STM32_UART_LINK_TCP, 5760U},
	{"1", STM32_UART_LINK_TCP, 1U},
	{"65535", STM32_UART_LINK_TCP, 65535U},
	{"00080", STM32_UART_LINK_TCP, 80U},
};

static const struct {
	Stm32UartLinkValues values;
	size_t count;
	uint16_t listen_port;
	Stm32UartLinkDestination destinations[STM32_UART_LINK_MAX_DESTINATIONS];
} udp_cases[] = {
	{
		{.udp_peers = {"127.0.0.1@19410"}},
		1U, 0U, {{{127U, 0U, 0U, 1U}, 19410U}}
	},
	{
		{.udp_peers = {"127.0.0.1@19410", "127.0.0.1@14550"}, .udp_listen_port = "14560"},
		2U, 14560U, {{{127U, 0U, 0U, 1U}, 19410U}, {{127U, 0U, 0U, 1U}, 14550U}}
	},
	{
		{.udp_peers = {"0.1.2.255@1"}, .udp_listen_port = "65535"},
		1U, 65535U, {{{0U, 1U, 2U, 255U}, 1U}}
	},
	{
		{
			.udp_peers = {
				"1.2.3.4@1", "1.2.3.5@2", "1.2.3.6@3", "1.2.3.7@4",
				"1.2.3.8@5", "1.2.3.9@6", "1.2.3.10@7", "1.2.3.11@65535"
			},
			.udp_listen_port = "1"
		},
		8U, 1U,
		{
			{{1U, 2U, 3U, 4U}, 1U}, {{1U, 2U, 3U, 5U}, 2U},
			{{1U, 2U, 3U, 6U}, 3U}, {{1U, 2U, 3U, 7U}, 4U},
			{{1U, 2U, 3U, 8U}, 5U}, {{1U, 2U, 3U, 9U}, 6U},
			{{1U, 2U, 3U, 10U}, 7U}, {{1U, 2U, 3U, 11U}, 65535U}
		}
	},
};

static void test_tcp_and_none(void)
{
	Stm32UartLink link;
	size_t i;

	for (i = 0U; i < sizeof(tcp_cases) / sizeof(tcp_cases[0]); i++) {
		Stm32UartLinkValues values = {.tcp_port = tcp_cases[i].text};

		TEST_CHECK(stm32_uart_link_parse(&values, 2U, &link, NULL, 0U) == 0);
		TEST_CHECK(link.kind == tcp_cases[i].kind);
		TEST_CHECK(link.tcp_port == tcp_cases[i].port);
		TEST_CHECK(link.udp_destination_count == 0U);
		TEST_CHECK(link.udp_listen_port == 0U);
	}
}

static void test_udp(void)
{
	Stm32UartLink link;
	size_t i, j;

	TEST_CHECK(STM32_UART_LINK_MAX_DESTINATIONS == 8U);
	for (i = 0U; i < sizeof(udp_cases) / sizeof(udp_cases[0]); i++) {
		TEST_CHECK(stm32_uart_link_parse(&udp_cases[i].values, 2U, &link, NULL, 0U) == 0);
		TEST_CHECK(link.kind == STM32_UART_LINK_UDP);
		TEST_CHECK(link.tcp_port == 0U);
		TEST_CHECK(link.udp_destination_count == udp_cases[i].count);
		TEST_CHECK(link.udp_listen_port == udp_cases[i].listen_port);
		for (j = 0U; j < link.udp_destination_count; j++) {
			TEST_CHECK(memcmp(link.udp_destinations[j].address,
				udp_cases[i].destinations[j].address, sizeof(link.udp_destinations[j].address)) == 0);
			TEST_CHECK(link.udp_destinations[j].port == udp_cases[i].destinations[j].port);
		}
	}
}

static void check_parse_error(const Stm32UartLinkValues *values, const char *expected)
{
	Stm32UartLink link;
	char error[128];

	TEST_CHECK(stm32_uart_link_parse(values, 2U, &link, error, sizeof(error)) == -1);
	TEST_CHECK(strcmp(error, expected) == 0);
}

static void test_invalid_values(void)
{
	static const char *const invalid_ports[] = {
		"", "65536", "99999999999999999999", "+1", "-1", "0x50", "1.0",
		"\t1", "1\t", "5760x",
	};
	static const char *const invalid_peers[] = {
		"", "localhost@14550", "127.1@14550", "2130706433@14550", "127.0.0.1.2@14550",
		"127..0.1@14550", "256.0.0.1@14550", "-1.0.0.1@14550", "127.0.00.1@14550",
		"127.0.0.1", "127.0.0.1@",
		"127.0.0.1@0", "127.0.0.1@65536", "127.0.0.1@0x50", "127.0.0.1@+1",
		"127.0.0.1@14550x", "127.0.0.1@14550\t", "127.0.0.1@14550@14551",
	};
	static const char tcp_error[] = "DEVICE_CONFIG_STM32_UART2_TCP_PORT: expected a decimal port from 0 to 65535";
	static const char listen_error[] = "DEVICE_CONFIG_STM32_UART2_UDP_LISTEN_PORT: expected a decimal port from 1 to 65535";
	static const char peer_error[] = "DEVICE_CONFIG_STM32_UART2_UDP_PEER_2: expected dotted IPv4@port with a decimal port from 1 to 65535";
	size_t i;

	for (i = 0U; i < sizeof(invalid_ports) / sizeof(invalid_ports[0]); i++) {
		Stm32UartLinkValues tcp = {.tcp_port = invalid_ports[i]};
		Stm32UartLinkValues udp = {.udp_peers = {"127.0.0.1@19410"}, .udp_listen_port = invalid_ports[i]};

		check_parse_error(&tcp, tcp_error);
		check_parse_error(&udp, listen_error);
	}
	check_parse_error(&(Stm32UartLinkValues){.udp_peers = {"127.0.0.1@19410"}, .udp_listen_port = "0"},
		listen_error);

	for (i = 0U; i < sizeof(invalid_peers) / sizeof(invalid_peers[0]); i++) {
		Stm32UartLinkValues udp = {.udp_peers = {"127.0.0.1@19410", invalid_peers[i]}};

		check_parse_error(&udp, peer_error);
	}
}

static void test_key_rules(void)
{
	static const char conflict[] =
		"set either DEVICE_CONFIG_STM32_UART2_TCP_PORT or DEVICE_CONFIG_STM32_UART2_UDP_PEER_<k>, not both";

	check_parse_error(&(Stm32UartLinkValues){.udp_peers = {NULL, "127.0.0.1@14550"}},
		"DEVICE_CONFIG_STM32_UART2_UDP_PEER_2: missing DEVICE_CONFIG_STM32_UART2_UDP_PEER_1");
	check_parse_error(&(Stm32UartLinkValues){.udp_peers = {"127.0.0.1@19410", NULL, "127.0.0.1@14550"}},
		"DEVICE_CONFIG_STM32_UART2_UDP_PEER_3: missing DEVICE_CONFIG_STM32_UART2_UDP_PEER_2");
	check_parse_error(&(Stm32UartLinkValues){.udp_listen_port = "14560"},
		"DEVICE_CONFIG_STM32_UART2_UDP_LISTEN_PORT: requires DEVICE_CONFIG_STM32_UART2_UDP_PEER_1");

	check_parse_error(&(Stm32UartLinkValues){.tcp_port = "5760", .udp_peers = {"127.0.0.1@19410"}}, conflict);
	check_parse_error(&(Stm32UartLinkValues){.tcp_port = "0", .udp_peers = {"127.0.0.1@19410"}}, conflict);
	check_parse_error(&(Stm32UartLinkValues){.tcp_port = "5760", .udp_listen_port = "14560"}, conflict);
}

static void test_examples_have_no_core_delimiters(const char *configuration_doc)
{
	static const char delimiters[] = " ,:";
	static const char prefix[] = "DEVICE_CONFIG_STM32_UART";
	FILE *doc;
	char line[512];
	size_t i, j, documented = 0U;

	for (i = 0U; i < sizeof(tcp_cases) / sizeof(tcp_cases[0]); i++) {
		if (tcp_cases[i].text != NULL) {
			TEST_CHECK(strpbrk(tcp_cases[i].text, delimiters) == NULL);
		}
	}
	for (i = 0U; i < sizeof(udp_cases) / sizeof(udp_cases[0]); i++) {
		const Stm32UartLinkValues *values = &udp_cases[i].values;

		for (j = 0U; j < udp_cases[i].count; j++) {
			TEST_CHECK(strpbrk(values->udp_peers[j], delimiters) == NULL);
		}
		if (values->udp_listen_port != NULL) {
			TEST_CHECK(strpbrk(values->udp_listen_port, delimiters) == NULL);
		}
	}

	doc = fopen(configuration_doc, "r");
	TEST_CHECK(doc != NULL);
	while (fgets(line, sizeof(line), doc) != NULL) {
		if (strncmp(line, prefix, sizeof(prefix) - 1U) == 0) {
			const char *separator = strchr(line, ' ');

			TEST_CHECK(separator != NULL);
			TEST_CHECK(strpbrk(separator + 1, delimiters) == NULL);
			documented++;
		}
	}
	TEST_CHECK(!ferror(doc));
	fclose(doc);
	TEST_CHECK(documented >= 4U);
}

static void test_machine_index(void)
{
	Stm32UartLink tcp = {.kind = STM32_UART_LINK_TCP, .tcp_port = 5760U};
	TEST_CHECK(stm32_uart_link_apply_index(&tcp, 0U) == 0 && tcp.tcp_port == 5760U);
	TEST_CHECK(stm32_uart_link_apply_index(&tcp, 1U) == 0 && tcp.tcp_port == 5761U);
	tcp.tcp_port = UINT16_MAX;
	TEST_CHECK(stm32_uart_link_apply_index(&tcp, 1U) != 0 && tcp.tcp_port == UINT16_MAX);
	Stm32UartLink udp = {.kind = STM32_UART_LINK_UDP, .udp_listen_port = 14560U,
		.udp_destination_count = 1U, .udp_destinations = {{{127U, 0U, 0U, 1U}, 14550U}}};
	TEST_CHECK(stm32_uart_link_apply_index(&udp, 0U) == 0 && udp.udp_listen_port == 14560U);
	TEST_CHECK(stm32_uart_link_apply_index(&udp, 1U) == 0 && udp.udp_listen_port == 14561U);
	TEST_CHECK(udp.udp_destinations[0].port == 14550U);
	udp.udp_listen_port = 0U;
	TEST_CHECK(stm32_uart_link_apply_index(&udp, 1U) == 0 && udp.udp_listen_port == 0U);
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 2);
	test_tcp_and_none();
	test_udp();
	test_invalid_values();
	test_machine_index();
	test_key_rules();
	test_examples_have_no_core_delimiters(argv[1]);
	return 0;
}
