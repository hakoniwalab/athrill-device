/* SPDX-License-Identifier: MIT */
#ifndef UART_LINE_H
#define UART_LINE_H

#include "athrill_clock_rate.h"
#include "input_file.h"
#include "serial_line.h"
#include "uart_flow.h"
#include "uart_model.h"

#include <stdio.h>
#include <string.h>

#define UART_LINE_PROMPT_MAX ((uint32)sizeof(((UartTyping *)0)->sent))

typedef std_bool (*UartConsoleRead)(void *target, uint32 channel, uint64 since, uint8 *data);

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	UartConsoleRead console_read;
	const AthrillDeviceUartPeripheralOps *child_ops;
	void *child;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	UartFlow flow;
	std_bool cts;
	std_bool on_bus;
	std_bool private_uart;
	FILE *file;
	char prompt[UART_LINE_PROMPT_MAX];
	uint32 prompt_length;
	UartTerminal terminal;
	UartTyping typing;
	UartBus bus;
} UartLine;

typedef struct {
	const char *file_key;
	const char *prompt_key;
	const char *bad_prompt;
	const char *open_failed;
	const char *changed;
	const char *missing;
} UartInputText;

#define UART_LINE_INPUT(name) { \
	"DEVICE_CONFIG_" name "_RX_FILE", \
	"DEVICE_CONFIG_" name "_RX_PROMPT", \
	name ": DEVICE_CONFIG_" name "_RX_PROMPT needs 1 to %u characters, with %%XX for others\n", \
	name ": cannot open DEVICE_CONFIG_" name "_RX_FILE %s\n", \
	"DEVICE_CONFIG_" name "_RX_FILE: what was read of it has to be the same, the rest can differ", \
	"DEVICE_CONFIG_" name "_RX_FILE is missing" \
}

static inline uint64 uart_line_now(const UartLine *line)
{
	return line->target_ops->time_now(line->target);
}

static inline AthrillClockRate uart_line_cpu_rate(const UartLine *line)
{
	return (AthrillClockRate){ line->target_ops->time_frequency_hz(line->target) };
}

static inline void uart_line_request_tick(const UartLine *line)
{
	line->resources->request_tick(line->context);
}

/* The 16550 also works with resources that offer no tick request. */
static inline void uart_line_request_tick_if_available(const UartLine *line)
{
	if (line->resources->request_tick) {
		uart_line_request_tick(line);
	}
}

/* Reset drives the line even if it was already low. */
static inline void uart_line_drive_interrupt(const UartLine *line)
{
	(void)line->target_ops->irq_set(line->target, line->irq, line->irq_level);
}

static inline void uart_line_set_interrupt(UartLine *line, std_bool level)
{
	if (level != line->irq_level) {
		line->irq_level = level;
		uart_line_drive_interrupt(line);
	}
}

static inline void uart_line_write_console(const UartLine *line, uint8 data)
{
	(void)line->target_ops->console_write(line->target, 0U, data);
}

static inline void uart_line_end_batch(const UartLine *line)
{
	line->target_ops->end_batch(line->target);
}

/* Keys with a time stamp, from targets that have them */
static inline UartConsoleRead uart_line_console_read(const AthrillDeviceTargetOps *ops)
{
	if (ops->abi_minor < 25U || ops->struct_size < offsetof(AthrillDeviceTargetOps, console_read) +
	    sizeof(ops->console_read)) {
		return NULL;
	}
	return ops->console_read;
}

/* FALSE: there is no console. Whether that is an error is for the model to say. */
static inline std_bool uart_line_listen(UartLine *line, const AthrillDeviceConnectArgs *args, uint32 channel,
	sint32 (*receive)(void *, uint8), void *instance)
{
	const AthrillDeviceResourceOps *ops = args->resources;

	if (ops->console_listen == NULL || ops->console_listen(args->context, channel, receive, instance) != 0) {
		return FALSE;
	}
	line->console_read = uart_line_console_read(line->target_ops);
	return TRUE;
}

static inline void uart_line_start_receiver(UartTerminal *terminal, uint64 clock)
{
	terminal->receiver_started = TRUE;
	terminal->since = clock;
}

typedef struct {
	std_bool taken;
	uint8 data;
} UartInputResult;

/* Only with room for it: until then the byte stays with the host. */
static inline UartInputResult uart_line_take_key(UartLine *line, uint32 channel, uint64 clock)
{
	const uint64 after = line->typing.next_character;
	UartTerminal *terminal = &line->terminal;

	if (!terminal->terminal_pending &&
	    !line->console_read(line->target, channel, terminal->since, &terminal->terminal_byte)) {
		return (UartInputResult){ FALSE, 0U };
	}
	/* After a file line, only a waiting byte needs a deadline. */
	if (clock < after) {
		terminal->terminal_pending = TRUE;
		terminal->next_terminal = after;
		return (UartInputResult){ FALSE, 0U };
	}
	terminal->terminal_pending = FALSE;
	return (UartInputResult){ TRUE, terminal->terminal_byte };
}

static inline const char *uart_line_host_text(const UartLine *line, const char *key)
{
	const char *text = NULL;

	if ((line->target_ops->host_value == NULL) || (line->target_ops->host_value(line->target, key, &text) != 0)) {
		return NULL;
	}
	return text;
}

static inline sint32 uart_line_hex_digit(char c)
{
	if ((c >= '0') && (c <= '9')) {
		return c - '0';
	}
	if ((c >= 'A') && (c <= 'F')) {
		return (c - 'A') + 10;
	}
	return -1;
}

/* The prompt with its %XX decoded; -1 when it is empty, too long or has a wrong code. */
static inline sint32 uart_line_set_prompt(UartLine *line, const char *text)
{
	uint32 length = 0U;

	while (*text != '\0') {
		char c = *text;

		if (length == UART_LINE_PROMPT_MAX) {
			return -1;
		}
		if (c == '%') {
			sint32 high = uart_line_hex_digit(text[1]);
			sint32 low = (high < 0) ? -1 : uart_line_hex_digit(text[2]);

			if (low < 0) {
				return -1;
			}
			c = (char)((high * 16) + low);
			text += 2;
		}
		line->prompt[length] = c;
		length++;
		text++;
	}
	line->prompt_length = length;
	return (length == 0U) ? -1 : 0;
}

static inline void uart_line_close_input(UartLine *line)
{
	if (line->file != NULL) {
		(void)fclose(line->file);
		line->file = NULL;
	}
}

/* The input file from its start; -1 when it cannot be used */
static inline sint32 uart_line_open_input(UartLine *line, const UartInputText *text)
{
	const char *path = uart_line_host_text(line, text->file_key);
	const char *prompt = uart_line_host_text(line, text->prompt_key);

	uart_line_close_input(line);
	line->prompt_length = 0U;
	if (path == NULL || line->on_bus || line->private_uart) {
		return 0;
	}
	if (prompt != NULL && uart_line_set_prompt(line, prompt) != 0) {
		fprintf(stderr, text->bad_prompt, UART_LINE_PROMPT_MAX);
		return -1;
	}
	line->file = fopen(path, "rb");
	if (line->file == NULL) {
		fprintf(stderr, text->open_failed, path);
		return -1;
	}
	return 0;
}

/* The file's next line may start when the prompt is the last that was transmitted. */
static inline std_bool uart_line_transmitted(UartLine *line, uint8 data)
{
	UartTyping *typing = &line->typing;
	uint32 length = line->prompt_length;

	if (line->file == NULL || length == 0U) {
		return FALSE;
	}
	memmove(&typing->sent[0], &typing->sent[1], length - 1U);
	typing->sent[length - 1U] = (char)data;
	if (typing->typing || memcmp(typing->sent, line->prompt, length) != 0) {
		return FALSE;
	}
	typing->typing = TRUE;
	return TRUE;
}

/* Only with room for it. At the end of the file there is no character. */
static inline UartInputResult uart_line_take_character(UartLine *line)
{
	int c = fgetc(line->file);

	if (c == EOF) {
		uart_line_close_input(line);
		line->typing.typing = FALSE;
		return (UartInputResult){ FALSE, 0U };
	}
	return (UartInputResult){ TRUE, (uint8)c };
}

/* The last character of a line still takes its time on the wire. */
static inline void uart_line_typed(UartLine *line, uint8 data, uint64 next)
{
	line->typing.next_character = next;
	if (data == '\n' && line->prompt_length != 0U) {
		line->typing.typing = FALSE;
	}
}

static inline uint64 uart_line_earliest(const UartLine *line, std_bool may_receive, uint64 clock, uint64 interval)
{
	if (may_receive && line->typing.typing) {
		return uart_model_earliest(clock, interval, line->typing.next_character);
	}
	/* An empty terminal needs no new deadline. The next arrival asks for a tick. */
	if (may_receive && clock < line->terminal.next_terminal) {
		return uart_model_earliest(clock, interval, line->terminal.next_terminal);
	}
	return interval;
}

/* The bus of athrill,bus, when there is one; -1 when it cannot be used. */
static inline sint32 uart_line_connect_bus(const AthrillDeviceConnectArgs *args,
	const AthrillDeviceBusListenerOps *listener, void *instance)
{
	const AthrillDeviceResourceOps *ops = args->resources;

	if (ops->struct_size < offsetof(AthrillDeviceResourceOps, get_fixed_clock) + sizeof(ops->get_fixed_clock) ||
	    ops->bus_connect == NULL) {
		return 0;
	}
	return ops->bus_connect(args->context, ATHRILL_DEVICE_BUS_SERIAL, listener, instance);
}

/* The bus asks at the start of a frame whether the receiver is on. */
static inline void uart_line_tell_bus(UartLine *line, std_bool receiving)
{
	if (line->on_bus && receiving != line->bus.bus_receiving) {
		line->bus.bus_receiving = receiving;
		line->resources->bus_set_state(line->context, receiving ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

static inline void uart_line_submit(const UartLine *line, AthrillDeviceBusSerial settings, uint8 data,
	uint64 start, uint64 clocks)
{
	AthrillDeviceBusFrame frame = {0};

	frame.as.serial = settings;
	frame.data = &data;
	frame.size = 1U;
	(void)line->resources->bus_submit(line->context, start, clocks, &frame);
}

static inline std_bool uart_line_find_child(const AthrillDeviceConnectArgs *args, uint32 index,
	const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	return args->resources->get_uart_peripheral != NULL &&
		args->resources->get_uart_peripheral(args->context, index, ops, child) == 0;
}

/* Characters both ways, and RTS and CTS when the chip has them */
static inline std_bool uart_line_bind(UartLine *line, const AthrillDeviceConnectArgs *args,
	const AthrillDeviceUartPeripheralOps *ops, sint32 (*receive)(void *, uint8), void *instance,
	void (*set_cts)(void *, std_bool))
{
	if (args->resources->uart_listen == NULL || args->resources->uart_listen(args->context, receive, instance) != 0) {
		return FALSE;
	}
	line->resources = args->resources;
	line->context = args->context;
	line->child_ops = ops;
	if (ops->struct_size >= sizeof(UartFlowOps)) {
		const UartFlowOps *flow_ops = (const UartFlowOps *)ops;

		line->flow.controller = instance;
		line->flow.set_cts = set_cts;
		if (flow_ops->bind != NULL) {
			flow_ops->bind(line->child, &line->flow);
		}
	}
	return TRUE;
}

static inline void uart_line_send(const UartLine *line, uint8 data)
{
	(void)line->child_ops->receive_byte(line->child, data);
}

/* Works without a chip too: then only the level is kept. */
static inline void uart_line_rts(UartLine *line, std_bool ready)
{
	if (line->flow.rts == ready) {
		return;
	}
	line->flow.rts = ready;
	if (line->child_ops != NULL && line->child_ops->struct_size >= sizeof(UartFlowOps)) {
		const UartFlowOps *ops = (const UartFlowOps *)line->child_ops;

		if (ops->rts_changed != NULL) {
			ops->rts_changed(line->child);
		}
	}
}

static inline std_bool uart_line_cts(UartLine *line, std_bool ready)
{
	if (line->cts == ready) {
		return FALSE;
	}
	line->cts = ready;
	return TRUE;
}

/* After a reset nothing has come and nothing is told; the file is read from its start. */
static inline sint32 uart_line_reset(UartLine *line, const UartInputText *text)
{
	line->terminal.receiver_started = FALSE;
	line->terminal.since = 0U;
	line->terminal.next_terminal = 0U;
	line->terminal.terminal_pending = FALSE;
	line->bus.bus_receiving = FALSE;	/* the runtime has reset the port */
	line->bus.bus_warned = FALSE;
	line->cts = FALSE;
	line->flow.rts = FALSE;
	line->flow.baud = 0U;
	memset(line->typing.sent, 0, sizeof(line->typing.sent));
	if (uart_line_open_input(line, text) != 0) {
		return -1;
	}
	line->typing.typing = (line->file != NULL && line->prompt_length == 0U) ? TRUE : FALSE;
	line->typing.next_character = 0U;
	return 0;
}

/* The input file. It is closed for good at its end. */
typedef struct {
	std_bool reading;
	uint64 position;
	uint64 beginning;	/* the hash of what is before it */
} UartInput;

/* The file, and what is being typed from it */
static inline void uart_line_input_state(UartLine *line, const AthrillStateIo *io, const UartInputText *text)
{
	UartInput input = { line->file != NULL, (line->file != NULL) ? (uint64)ftell(line->file) : 0U, 0U };
	std_bool reading = ATHRILL_STATE_BOOL(io, &input, reading);
	uint64 position = ATHRILL_STATE_U64(io, &input, position);
	uint64 mine = input_file_beginning(reading ? line->file : NULL, position);

	input.beginning = mine;
	if (ATHRILL_STATE_U64(io, &input, beginning) != mine) {
		io->refuse(io->context, text->changed);
	}
	if (reading && line->file == NULL) {
		io->refuse(io->context, text->missing);
	}
	if (io->mode == ATHRILL_STATE_LOAD && line->file != NULL) {
		if (reading) {
			(void)fseek(line->file, (long)position, SEEK_SET);
		} else {
			uart_line_close_input(line);
		}
	}
	if (uart_line_typing_state(&line->typing, io) && !reading) {
		io->refuse(io->context, "typing without an input file");
	}
}

typedef struct {
	uint64 next_input;
} Uart16550State;

/* The terminal times in the format that calls the next deadline next_input. */
static inline void uart_line_times_state(UartTerminal *terminal, const AthrillStateIo *io)
{
	Uart16550State saved;
	saved.next_input = terminal->next_terminal;

	ATHRILL_STATE_U64(io, terminal, since);
	ATHRILL_STATE_U64(io, &saved, next_input);
	if (io->mode == ATHRILL_STATE_LOAD) {
		terminal->next_terminal = saved.next_input;
	}
}

static inline void uart_line_flow_state(UartLine *line, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, line, flow.baud, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, line, flow.rts);
	ATHRILL_STATE_BOOL(io, line, cts);
}

#endif
