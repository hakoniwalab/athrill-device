/* A byte-spaced 16550A with a serial peer.
 * SPDX-License-Identifier: MIT
 */
#include "uart_16550.h"
#include "test_check.h"

enum { DATA, IER, IIR, LCR, MCR, LSR, MSR, SCR };

typedef struct {
	Uart16550 uart;
	uint64 clock;
	std_bool irq;
	sint32 (*receive)(void *instance, uint8 data);
	void *receiver;
	uint8 sent[16];
	unsigned count;
} Chip;

static uint64 time_now(void *target)
{
	Chip *chip = target;
	return chip->clock;
}

static uint64 frequency(void *target)
{
	(void)target;
	return 1843200;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	Chip *chip = target;
	TEST_CHECK(line.value == 1);
	chip->irq = level;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && index == 0);
	line->value = 1;
	return 0;
}

static sint32 fixed_clock(void *context, uint32 index, uint64 *hz)
{
	(void)context;
	*hz = 1843200;
	return index == 0 ? 0 : -1;
}

static sint32 send_byte(void *instance, uint8 data)
{
	Chip *chip = instance;
	TEST_CHECK(chip->count < sizeof(chip->sent));
	chip->sent[chip->count++] = data;
	return 0;
}

static sint32 get_peer(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops,
                       void **instance)
{
	static const AthrillDeviceUartPeripheralOps peer = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(peer), send_byte
	};
	if (index != 0) {
		return -1;
	}
	*ops = &peer;
	*instance = context;
	return 0;
}

static sint32 listen(void *context, sint32 (*receive)(void *, uint8), void *instance)
{
	Chip *chip = context;
	chip->receive = receive;
	chip->receiver = instance;
	return 0;
}

static void init(Chip *chip)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_interrupt = get_interrupt, .get_fixed_clock = fixed_clock, .get_uart_peripheral = get_peer, .uart_listen = listen
	};
	AthrillDeviceConnectArgs args = { &resources, chip };
	static const AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops)};
	const AthrillDeviceNode node = {.ops = &node_ops};
	const AthrillDeviceCreateArgs create = {&target, chip, &node};
	*chip = (Chip){0};
	TEST_CHECK(athrill_uart_line_create(&chip->uart.line, &uart_16550_fixed, &create) == 0);
	chip->uart.oversampling = 16;
	chip->uart.rx_enabled = TRUE;
	chip->uart.tx_enabled = TRUE;
	static const Uart16550FifoConfig queue = {16U, {1U, 4U, 8U, 14U}};
	static const AthrillUartPeers peers = {.chip = ATHRILL_UART_OPTIONAL};
	chip->uart.fifo = &queue;
	TEST_CHECK(uart_16550_connect(&chip->uart, &args, &peers) == 0);
	TEST_CHECK(uart_16550_reset(&chip->uart) == 0);
	TEST_CHECK(chip->receive && !chip->irq);
}

static uint8 read_reg(Chip *chip, unsigned reg)
{
	uart_16550_advance(&chip->uart, chip->clock);
	uint8 value = (uint8)uart_16550_read(&chip->uart, reg * 4U);
	uart_16550_interrupt(&chip->uart);
	return value;
}

static void write_reg(Chip *chip, unsigned reg, uint8 value)
{
	uart_16550_advance(&chip->uart, chip->clock);
	uart_16550_write(&chip->uart, reg * 4U, value);
	uart_16550_written(&chip->uart);
}

static uint64 tick(Chip *chip, uint64 clock)
{
	AthrillDeviceTickResult result;
	chip->clock = clock;
	uart_16550_tick(&chip->uart, clock, &result);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static void transmit(void)
{
	Chip chip;
	init(&chip);
	TEST_CHECK(read_reg(&chip, LSR) == 0x60);
	write_reg(&chip, IER, 1);
	write_reg(&chip, SCR, 0x5a);
	write_reg(&chip, LCR, 0x83);
	write_reg(&chip, DATA, 2);
	write_reg(&chip, IER, 1);
	TEST_CHECK(read_reg(&chip, DATA) == 2 && read_reg(&chip, IER) == 1);
	write_reg(&chip, IER, 0);
	write_reg(&chip, LCR, 3);
	TEST_CHECK(read_reg(&chip, IER) == 1 && read_reg(&chip, SCR) == 0x5a);
	write_reg(&chip, DATA, 'A');
	write_reg(&chip, DATA, 'B');
	TEST_CHECK(read_reg(&chip, LSR) == 0);
	/* 8N1 takes ten bits at 16 x 2 clocks per bit. */
	TEST_CHECK(tick(&chip, 319) == 1 && chip.count == 0);
	TEST_CHECK(tick(&chip, 320) == 320 && chip.count == 1 && chip.sent[0] == 'A');
	TEST_CHECK(read_reg(&chip, LSR) == 0x20);
	TEST_CHECK(tick(&chip, 640) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(chip.count == 2 && chip.sent[1] == 'B' && read_reg(&chip, LSR) == 0x60);
}

static void triggers(void)
{
	static const unsigned levels[] = { 1, 4, 8, 14 };
	Chip chip;
	init(&chip);
	write_reg(&chip, LCR, 3);
	write_reg(&chip, IER, 1);
	for (unsigned i = 0; i < 4; i++) {
		write_reg(&chip, IIR, 1 | (i << 6));
		for (unsigned j = 0; j < levels[i]; j++) {
			TEST_CHECK(chip.receive(chip.receiver, j) == 0);
			TEST_CHECK(chip.irq == (j + 1 == levels[i]));
		}
		TEST_CHECK(read_reg(&chip, IIR) == 0xc4);
		for (unsigned j = 0; j < levels[i]; j++) {
			TEST_CHECK(read_reg(&chip, DATA) == j && !chip.irq);
		}
	}
}

static void timeout(void)
{
	Chip chip;
	init(&chip);
	write_reg(&chip, LCR, 0x83);
	write_reg(&chip, DATA, 2);
	write_reg(&chip, LCR, 3);
	write_reg(&chip, IIR, 0x41);
	write_reg(&chip, IER, 3);
	TEST_CHECK(chip.receive(chip.receiver, 1) == 0);
	TEST_CHECK(chip.receive(chip.receiver, 2) == 0);
	/* Four 11-bit slots at 32 clocks per bit, including parity. */
	TEST_CHECK(tick(&chip, 1407) == 1 && chip.irq);
	TEST_CHECK(tick(&chip, 1408) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(read_reg(&chip, IIR) == 0xcc);
	TEST_CHECK(read_reg(&chip, DATA) == 1 && chip.irq);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc2);
	TEST_CHECK(!chip.irq);
	TEST_CHECK(tick(&chip, 2815) == 1 && !chip.irq);
	TEST_CHECK(tick(&chip, 2816) == ATHRILL_DEVICE_NO_EVENT && chip.irq);
	TEST_CHECK(read_reg(&chip, IIR) == 0xcc);
	TEST_CHECK(read_reg(&chip, DATA) == 2 && !chip.irq);
}

static void priority(void)
{
	Chip chip;
	init(&chip);
	write_reg(&chip, LCR, 0x83);
	write_reg(&chip, DATA, 2);
	write_reg(&chip, LCR, 3);
	write_reg(&chip, IIR, 0x41);
	write_reg(&chip, IER, 15);
	for (unsigned i = 0; i < 16; i++) {
		TEST_CHECK(chip.receive(chip.receiver, i) == 0);
	}
	TEST_CHECK(chip.receive(chip.receiver, 99) == -1);
	write_reg(&chip, DATA, 42);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc6);
	TEST_CHECK(read_reg(&chip, LSR) == 0x23);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc4);
	for (unsigned i = 0; i < 12; i++) {
		TEST_CHECK(read_reg(&chip, DATA) == i);
	}
	TEST_CHECK(tick(&chip, 320) == 1088);
	write_reg(&chip, MCR, 0x13);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc4);
	TEST_CHECK(read_reg(&chip, DATA) == 12);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc2);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc0);
	TEST_CHECK(read_reg(&chip, MSR) == 0x33 && !chip.irq);
	TEST_CHECK(read_reg(&chip, MSR) == 0x30);
}

static void loopback(void)
{
	Chip chip;
	init(&chip);
	write_reg(&chip, LCR, 0x80);
	write_reg(&chip, DATA, 1);
	write_reg(&chip, LCR, 0);
	write_reg(&chip, MCR, 0x10);
	write_reg(&chip, IER, 1);
	TEST_CHECK(chip.receive(chip.receiver, 1) == -1);
	write_reg(&chip, DATA, 0xff);
	/* 5N1 takes seven bits at 16 clocks per bit. */
	TEST_CHECK(tick(&chip, 111) == 1 && !chip.irq);
	TEST_CHECK(tick(&chip, 112) == ATHRILL_DEVICE_NO_EVENT && chip.irq);
	TEST_CHECK(read_reg(&chip, DATA) == 0x1f && !chip.irq && !chip.count);
}

static void fifo_switch(void)
{
	Chip chip;
	init(&chip);
	write_reg(&chip, LCR, 3);
	write_reg(&chip, IER, 1);
	TEST_CHECK(chip.receive(chip.receiver, 1) == 0);
	TEST_CHECK(chip.receive(chip.receiver, 2) == -1);
	TEST_CHECK(read_reg(&chip, LSR) == 0x63 && read_reg(&chip, DATA) == 1);
	TEST_CHECK(chip.receive(chip.receiver, 3) == 0 && chip.irq);
	write_reg(&chip, IIR, 1);
	TEST_CHECK(read_reg(&chip, IIR) == 0xc1 && !chip.irq);
	TEST_CHECK(chip.receive(chip.receiver, 4) == 0);
	TEST_CHECK(chip.receive(chip.receiver, 5) == 0);
	write_reg(&chip, IIR, 0);
	TEST_CHECK(read_reg(&chip, IIR) == 1 && !chip.irq);
	TEST_CHECK(read_reg(&chip, LSR) == 0x60);
}

int main(void)
{
	transmit();
	triggers();
	timeout();
	priority();
	loopback();
	fifo_switch();
	return 0;
}
