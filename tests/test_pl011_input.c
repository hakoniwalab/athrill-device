/* SPDX-License-Identifier: MIT */
/* The PL011's input file: a prompt in %XX, and a snapshot when the file has changed. */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum { DR = 0, FR = 0x18, LCR_H = 0x2c, CR = 0x30, RX_EMPTY = 0x10 };

static const AthrillDeviceModelOps *const model = &athrill_device_pl011_uart_model;
static const char *file, *prompt, *refusal;
static uint64 clock_now;

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	*base = 0U;
	*size = 0x1000U;
	return index == 0U ? 0 : -1;
}

static uint64 time_now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return 1152000U;	/* a character takes 100 clocks */
}

static void end_batch(void *target)
{
	(void)target;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)target;
	(void)line;
	(void)asserted;
	return 0;
}

static sint32 console_write(void *target, uint32 channel, uint8 data)
{
	(void)target;
	(void)channel;
	(void)data;
	return 0;
}

static sint32 host_value(void *target, const char *key, const char **value)
{
	(void)target;
	*value = strcmp(key, "DEVICE_CONFIG_PL011_RX_FILE") == 0 ? file :
		strcmp(key, "DEVICE_CONFIG_PL011_RX_PROMPT") == 0 ? prompt : NULL;
	return *value != NULL ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	(void)index;
	line->value = 1U;
	return 0;
}

static void *start(void)
{
	static const AthrillDeviceNodeOps node_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(node_ops), .get_reg = get_reg
	};
	static const AthrillDeviceNode node = { .path = "uart", .ops = &node_ops };
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set,
		.console_write = console_write, .end_batch = end_batch, .host_value = host_value
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt
	};
	const AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	const AthrillDeviceConnectArgs connect = { .resources = &resources };
	void *uart = NULL;

	clock_now = 0U;
	TEST_CHECK(model->create(&create, &uart) == 0 && model->connect(uart, &connect) == 0 && model->reset(uart) == 0);
	return uart;
}

static void write_word(void *uart, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(uart, offset, 4U, value) == 0);
}

/* What has come after the time of one more character; -1: nothing */
static int next(void *uart)
{
	AthrillDeviceTickResult result = {0};
	uint64 flags, data;

	clock_now += 100U;
	TEST_CHECK(model->tick(uart, clock_now, &result) == 0);
	TEST_CHECK(model->mmio->read(uart, FR, 4U, &flags) == 0);
	if ((flags & RX_EMPTY) != 0U) {
		return -1;
	}
	TEST_CHECK(model->mmio->read(uart, DR, 4U, &data) == 0);
	return (int)data;
}

static void make_file(const char *text)
{
	FILE *output = fopen(file, "wb");

	TEST_CHECK(output != NULL);
	fputs(text, output);
	fclose(output);
}

/* Every digit counts, in both places: each code differs from another prompt in one digit only. */
static void codes(void)
{
	static const uint8 bytes[] = { 0x01, 0x09, 0x0a, 0x0f, 0x10, 0x90, 0xa0, 0xf0, 0xbc, 0x5e };

	make_file("k");
	prompt = "%01%09%0A%0F%10%90%A0%F0%BC%5E";
	void *uart = start();
	write_word(uart, CR, 0x301U);
	for (unsigned wrong = 0U; wrong <= sizeof(bytes); wrong++) {
		for (unsigned i = 0U; i < sizeof(bytes); i++) {
			write_word(uart, DR, i == wrong ? bytes[i] ^ 1U : bytes[i]);
			TEST_CHECK(next(uart) == (wrong == sizeof(bytes) && i + 1U == sizeof(bytes) ? 'k' : -1));
		}
	}
	model->destroy(uart);
	prompt = NULL;
}

static void refuse(void *context, const char *reason)
{
	(void)context;
	refusal = reason;
}

static const char *restore(void *uart, StateBuffer *saved, AthrillStateMode mode)
{
	saved->position = 0U;
	AthrillStateIo io = state_io(saved, mode);
	io.refuse = refuse;
	refusal = NULL;
	model->state->fields(uart, &io);
	return refusal;
}

static void snapshots(void)
{
	StateBuffer saved = {0};

	make_file("abcdef");
	void *uart = start();
	write_word(uart, CR, 0x301U);
	TEST_CHECK(next(uart) == 'a' && next(uart) == 'b');
	uint64 then = clock_now;
	TEST_CHECK(restore(uart, &saved, ATHRILL_STATE_SAVE) == NULL);

	/* A check changes nothing: the UART goes on with its own next character. */
	TEST_CHECK(next(uart) == 'c');
	TEST_CHECK(restore(uart, &saved, ATHRILL_STATE_CHECK) == NULL);
	TEST_CHECK(next(uart) == 'd');
	model->destroy(uart);

	/* The rest of the file can differ. */
	make_file("abXY");
	uart = start();
	TEST_CHECK(restore(uart, &saved, ATHRILL_STATE_CHECK) == NULL && restore(uart, &saved, ATHRILL_STATE_LOAD) == NULL);
	clock_now = then;
	TEST_CHECK(next(uart) == 'X' && next(uart) == 'Y' && next(uart) == -1);
	model->destroy(uart);

	static const char *const wrong[] = { "aXcdef", "a" };
	for (unsigned i = 0U; i < 2U; i++) {
		make_file(wrong[i]);
		uart = start();
		const char *reason = restore(uart, &saved, ATHRILL_STATE_CHECK);
		TEST_CHECK(reason != NULL && strstr(reason, "DEVICE_CONFIG_PL011_RX_FILE: what was read") == reason);
		model->destroy(uart);
	}
	const char *path = file;
	file = NULL;
	uart = start();
	const char *reason = restore(uart, &saved, ATHRILL_STATE_CHECK);
	TEST_CHECK(reason != NULL && strstr(reason, "DEVICE_CONFIG_PL011_RX_FILE") == reason);
	model->destroy(uart);
	file = path;
	free(saved.data);
}

/* Nothing of the file was read. Without it there is no character to go on with. */
static void missing_file(void)
{
	StateBuffer saved = {0};
	const char *path = file;

	make_file("abc");
	void *uart = start();
	TEST_CHECK(restore(uart, &saved, ATHRILL_STATE_SAVE) == NULL);
	model->destroy(uart);
	file = NULL;
	uart = start();
	const char *reason = restore(uart, &saved, ATHRILL_STATE_CHECK);
	TEST_CHECK(reason != NULL && strcmp(reason, "DEVICE_CONFIG_PL011_RX_FILE is missing") == 0);
	model->destroy(uart);
	file = path;
	free(saved.data);
}

int main(void)
{
	char path[] = TEST_TMP_DIR "/pl011-input-XXXXXX";
	int descriptor = mkstemp(path);

	FILE *created = descriptor >= 0 ? fdopen(descriptor, "wb") : NULL;

	TEST_CHECK(created != NULL);
	fclose(created);
	file = path;
	codes();
	snapshots();
	missing_file();
	TEST_CHECK(remove(path) == 0);
	return 0;
}
