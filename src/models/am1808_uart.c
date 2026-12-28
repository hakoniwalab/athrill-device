/* AM1808 UART, SPRUH82C 31.2 and 31.3. The serial interface carries
 * complete bytes. Only a child or internal loopback needs a shift clock.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"
#include "uart_flow.h"

#include <stdlib.h>

enum { FIFO = 1, DMA = 8, LOOP = 16, AUTO_FLOW = 32, RX_ON = 0x2000, TX_ON = 0x4000 };
enum { MODEM = 0, EMPTY = 2, DATA = 4, ERROR = 6, TIMEOUT = 12, IDLE = 1 };

typedef struct {
	uint8 bytes[16];
	unsigned head, count;
} Fifo;

typedef struct {
	Am1808Device device;
	AthrillDeviceIrqLine irq;
	AthrillClockRate rate;
	uint64 hz, tx_due, rx_due, since, next_input;
	const AthrillDeviceUartPeripheralOps *child_ops;
	const UartFlowOps *flow_ops;
	void *child;
	UartFlow flow;
	Am1808DmaEvent tx_event, rx_event;
	std_bool console, dma, cts, irq_level;
	std_bool empty_interrupt, timeout, overrun;
	uint8 ier, fcr, lcr, mcr, msr, scratch, mdr, shift;
	uint16 power, divisor;
	Fifo rx, tx;
} Uart;

static uint64 now(const Uart *u)
{
	return u->device.target_ops->time_now(u->device.target);
}

static unsigned depth(const Uart *u)
{
	return (u->fcr & FIFO) ? 16 : 1;
}

static unsigned trigger(const Uart *u)
{
	static const unsigned levels[] = { 1, 4, 8, 14 };
	return levels[u->fcr >> 6];
}

static void push(Fifo *fifo, uint8 value)
{
	fifo->bytes[(fifo->head + fifo->count) % 16] = value;
	fifo->count++;
}

static uint8 pop(Fifo *fifo)
{
	uint8 value = fifo->bytes[fifo->head];
	fifo->head = (fifo->head + 1) % 16;
	fifo->count--;
	return value;
}

static unsigned bit_divisor(const Uart *u)
{
	return u->divisor * (u->mdr ? 13U : 16U);
}

static uint64 character_clocks(const Uart *u, unsigned bits)
{
	return athrill_clocks_of_counts_up(u->rate, bits * bit_divisor(u), u->hz);
}

static unsigned frame_bits(const Uart *u)
{
	return 7 + (u->lcr & 3U) + !!(u->lcr & 8U) + !!(u->lcr & 4U);
}

static unsigned interrupt(const Uart *u)
{
	if ((u->ier & 4) && u->overrun) {
		return ERROR;
	}
	if (u->ier & 1) {
		if (u->rx.count >= trigger(u)) {
			return DATA;
		}
		if (u->timeout) {
			return TIMEOUT;
		}
	}
	if ((u->ier & 2) && u->empty_interrupt) {
		return EMPTY;
	}
	if ((u->ier & 8) && (u->msr & 15)) {
		return MODEM;
	}
	return IDLE;
}

static void update_irq(Uart *u)
{
	std_bool active = interrupt(u) != IDLE;
	if (active != u->irq_level) {
		u->irq_level = active;
		u->device.target_ops->irq_set(u->device.target, u->irq, active);
	}
}

static void dma_event(Uart *u, std_bool transmit)
{
	if (u->dma && (u->fcr & (FIFO | DMA)) == (FIFO | DMA)) {
		am1808_dma_event(&u->device, transmit ? &u->tx_event : &u->rx_event, transmit ? "tx" : "rx");
	}
}

/* SPRUH82C 31.2.5.4. The smaller trigger levels hold RTS off until empty. */
static void update_rts(Uart *u)
{
	std_bool ready = (u->power & RX_ON) && !(u->mcr & LOOP);
	if (ready && (u->mcr & AUTO_FLOW) && !(u->mcr & 2)) {
		ready = FALSE;
	} else if (ready && (u->mcr & AUTO_FLOW)) {
		unsigned level = trigger(u);
		ready = u->rx.count < level && (u->flow.rts || level == 14 || !u->rx.count);
	}
	if (ready != u->flow.rts) {
		u->flow.rts = ready;
		if (u->flow_ops && u->flow_ops->rts_changed) {
			u->flow_ops->rts_changed(u->child);
		}
	}
}

static void update_modem(Uart *u)
{
	uint8 inputs = u->cts ? 0x10 : 0;
	if (u->mcr & LOOP) {
		inputs = ((u->mcr & 1) << 5) | ((u->mcr & 2) << 3) | ((u->mcr & 12) << 4);
	}
	uint8 changed = (inputs ^ u->msr) >> 4;
	if (u->mcr & AUTO_FLOW) {
		changed &= ~1U;
	}
	if (inputs & 0x40) {
		changed &= ~4U;
	}
	u->msr = inputs | (u->msr & 15) | changed;
}

static void restart_timeout(Uart *u, uint64 clock)
{
	u->timeout = FALSE;
	u->rx_due = 0;
	if (u->rx.count && (u->fcr & FIFO) && u->divisor) {
		/* The timeout includes a parity slot even with parity disabled. */
		u->rx_due = clock + character_clocks(u, 4 * (8 + (u->lcr & 3U)));
	}
	am1808_reschedule(&u->device);
}

static sint32 receive_byte(Uart *u, uint8 data, uint64 clock)
{
	if (!(u->power & RX_ON)) {
		return -1;
	}
	if (u->rx.count == depth(u)) {
		u->overrun = TRUE;
		update_irq(u);
		return -1;
	}
	push(&u->rx, data & (0xffU >> (3 - (u->lcr & 3U))));
	restart_timeout(u, clock);
	update_rts(u);
	update_irq(u);
	if (u->rx.count == trigger(u)) {
		dma_event(u, FALSE);
	}
	return 0;
}

static sint32 receive(void *instance, uint8 data)
{
	Uart *u = instance;
	return (u->mcr & LOOP) ? -1 : receive_byte(u, data, now(u));
}

static void start_tx(Uart *u, uint64 clock)
{
	if (u->tx_due || !u->tx.count || !(u->power & TX_ON) ||
	    ((u->mcr & AUTO_FLOW) && !(u->msr & 0x10))) {
		return;
	}
	std_bool timed = (u->child && !u->console) || (u->mcr & LOOP);
	if (timed && !u->divisor) {
		return;
	}
	u->shift = pop(&u->tx) & (0xffU >> (3 - (u->lcr & 3U)));
	if (timed) {
		u->tx_due = clock + character_clocks(u, frame_bits(u));
		am1808_reschedule(&u->device);
	} else if (u->console) {
		u->device.target_ops->console_write(u->device.target, 0, u->shift);
		/* The console transmits immediately. The sensor checks the line baud. */
		if (u->child_ops) {
			u->child_ops->receive_byte(u->child, u->shift);
		}
	}
	if (!u->tx.count) {
		u->empty_interrupt = TRUE;
		update_irq(u);
		dma_event(u, TRUE);
	}
}

static void set_cts(void *instance, std_bool ready)
{
	Uart *u = instance;
	u->cts = ready;
	update_modem(u);
	start_tx(u, now(u));
	update_irq(u);
}

static void advance(Uart *u, uint64 clock)
{
	while (u->tx_due && clock >= u->tx_due) {
		uint64 finished = u->tx_due;
		u->tx_due = 0;
		if (u->mcr & LOOP) {
			receive_byte(u, u->shift, finished);
		} else if (u->child_ops) {
			u->child_ops->receive_byte(u->child, u->shift);
		}
		start_tx(u, finished);
	}
	if (u->rx_due && clock >= u->rx_due) {
		u->rx_due = 0;
		u->timeout = TRUE;
		update_irq(u);
		dma_event(u, FALSE);
	}
}

static uint32 read_register(Uart *u, unsigned offset)
{
	if ((u->lcr & 0x80) && offset < 8) {
		offset += 0x20;
	}
	switch (offset) {
	case 0:
		if (!u->rx.count) {
			return 0;
		}
		uint8 data = pop(&u->rx);
		restart_timeout(u, now(u));
		update_rts(u);
		return data;
	case 4:
		return u->ier;
	case 8: {
		unsigned id = interrupt(u);
		if (id == EMPTY) {
			u->empty_interrupt = FALSE;
		}
		return id | ((u->fcr & FIFO) ? 0xc0 : 0);
	}
	case 0xc:
		return u->lcr;
	case 0x10:
		return u->mcr;
	case 0x14: {
		unsigned status = (u->rx.count != 0) | (u->overrun ? 2U : 0U);
		u->overrun = FALSE;
		if (!u->tx.count) {
			status |= u->tx_due ? 0x20 : 0x60;
		}
		return status;
	}
	case 0x18: {
		uint8 status = u->msr;
		u->msr &= 0xf0;
		return status;
	}
	case 0x1c:
		return u->scratch;
	case 0x20:
		return u->divisor & 255U;
	case 0x24:
		return u->divisor >> 8;
	case 0x28:
		return 0x11020002;
	case 0x30:
		return u->power;
	case 0x34:
		return u->mdr;
	default:
		return 0;
	}
}

static void clear_rx(Uart *u)
{
	u->rx.count = 0;
	u->overrun = u->timeout = FALSE;
	u->rx_due = 0;
}

static void write_fifo(Uart *u, uint8 value)
{
	std_bool changed = (value ^ u->fcr) & FIFO;
	u->fcr = (value & FIFO) ? value & 0xc9 : 0;
	if (changed || (value & 2)) {
		clear_rx(u);
	}
	if ((changed || (value & 4)) && u->tx.count) {
		u->tx.count = 0;
		u->empty_interrupt = TRUE;
	}
}

static void write_power(Uart *u, uint16 value)
{
	uint16 previous = u->power;
	u->power = value & 0x6001;
	if (!(value & RX_ON)) {
		clear_rx(u);
	} else if (!(previous & RX_ON)) {
		u->since = now(u);
		u->next_input = u->since;
	}
	if (!(value & TX_ON)) {
		u->tx.count = 0;
		u->tx_due = 0;
		u->empty_interrupt = FALSE;
	} else if (!(previous & TX_ON)) {
		u->empty_interrupt = TRUE;
		dma_event(u, TRUE);
	}
}

static void write_register(Uart *u, unsigned offset, uint32 value)
{
	if ((u->lcr & 0x80) && offset < 8) {
		offset += 0x20;
	}
	switch (offset) {
	case 0:
		if ((u->power & TX_ON) && u->tx.count < depth(u)) {
			u->empty_interrupt = FALSE;
			push(&u->tx, (uint8)value);
		}
		break;
	case 4:
		if ((value & 2) && !(u->ier & 2) && !u->tx.count) {
			u->empty_interrupt = TRUE;
		}
		u->ier = value & 15;
		break;
	case 8:
		write_fifo(u, value);
		break;
	case 0xc:
		u->lcr = value;
		break;
	case 0x10:
		u->mcr = value & 0x3e;
		update_modem(u);
		break;
	case 0x1c:
		u->scratch = value;
		break;
	case 0x20:
		u->divisor = (u->divisor & 0xff00) | (value & 255);
		break;
	case 0x24:
		u->divisor = (u->divisor & 255) | ((value & 255) << 8);
		break;
	case 0x30:
		write_power(u, value);
		break;
	case 0x34:
		u->mdr = value & 1;
		break;
	default:
		break;
	}
	if (offset == 0x20 || offset == 0x24 || offset == 0x34) {
		u->flow.baud = u->divisor ? (uint32)(u->hz / bit_divisor(u)) : 0;
		restart_timeout(u, now(u));
	}
	update_rts(u);
	start_tx(u, now(u));
	update_irq(u);
}

static sint32 uart_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Uart *u = instance;
	if (!value || !am1808_access(&u->device, address, size, 0x1000)) {
		return -1;
	}
	advance(u, now(u));
	uint32 offset = (uint32)(address - u->device.base);
	unsigned reg = offset & ~3U;
	if ((offset & 3U) && reg != 0x28 && reg != 0x30) {
		*value = 0;
		return 0;
	}
	*value = am1808_extract(read_register(u, reg), address, size);
	update_irq(u);
	return 0;
}

static sint32 uart_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Uart *u = instance;
	if (!am1808_access(&u->device, address, size, 0x1000)) {
		return -1;
	}
	advance(u, now(u));
	uint32 offset = (uint32)(address - u->device.base);
	if ((offset & ~3U) == 0x30) {
		write_register(u, 0x30, am1808_merge(u->power, address, size, (uint32)value));
	} else if (!(offset & 3U)) {
		write_register(u, offset, (uint32)value);
	}
	/* Power, loopback and FIFO changes can admit a queued console byte. */
	am1808_reschedule(&u->device);
	return 0;
}

static sint32 uart_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Uart *u = instance;
	advance(u, clock);
	const AthrillDeviceTargetOps *ops = u->device.target_ops;
	uint8 data;
	if (u->console && ops->abi_minor >= 25 && ops->struct_size >= offsetof(AthrillDeviceTargetOps, console_read)
	    + sizeof(ops->console_read) && ops->console_read && (u->power & RX_ON) && !(u->mcr & LOOP) &&
	    u->rx.count < depth(u) && clock >= u->next_input &&
	    ops->console_read(u->device.target, 0, u->since, &data)) {
		receive_byte(u, data, clock);
		u->next_input = clock + character_clocks(u, frame_bits(u));
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	uint64 due[] = { u->tx_due, u->rx_due, u->next_input };
	for (unsigned i = 0; i < 3; i++) {
		if (due[i] > clock && due[i] - clock < result->next_event_interval) {
			result->next_event_interval = due[i] - clock;
		}
	}
	return 0;
}

static sint32 uart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Uart *u = calloc(1, sizeof(*u));
	if (!u || am1808_init(&u->device, args, 0x38) != 0) {
		free(u);
		return -1;
	}
	const AthrillDeviceNode *node = args->node;
	const void *property;
	uint32 length;
	if (node->ops->get_property) {
		u->console = node->ops->get_property(node->context, "athrill,console", &property, &length) == 0;
		u->dma = node->ops->get_property(node->context, "dmas", &property, &length) == 0;
	}
	*instance = u;
	return 0;
}

static sint32 uart_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *u = instance;
	am1808_connect(&u->device, args);
	u->hz = uart_clock(u->device.node, args);
	if (!u->hz || (u->console && !u->device.target_ops->console_write) ||
	    args->resources->get_interrupt(args->context, NULL, 0, &u->irq) != 0) {
		return -1;
	}
	if (args->resources->get_uart_peripheral &&
	    args->resources->get_uart_peripheral(args->context, 0, &u->child_ops, &u->child) == 0) {
		const AthrillDeviceUartLineOps *line = athrill_device_uart_line_ops(u->child_ops);
		if ((u->console && (!line || !line->flow.bind)) || !args->resources->uart_listen ||
		    args->resources->uart_listen(args->context, receive, u) != 0) {
			return -1;
		}
		if (u->child_ops->struct_size >= sizeof(UartFlowOps)) {
			u->flow_ops = (const UartFlowOps *)u->child_ops;
			u->flow.controller = u;
			u->flow.set_cts = set_cts;
			if (u->flow_ops->bind) {
				u->flow_ops->bind(u->child, &u->flow);
			}
		}
	}
	if (u->console && (!args->resources->console_listen ||
	    args->resources->console_listen(args->context, 0, receive, u) != 0)) {
		return -1;
	}
	return 0;
}

static sint32 uart_reset(void *instance)
{
	Uart *u = instance;
	u->rate.hz = u->device.target_ops->time_frequency_hz(u->device.target);
	u->ier = u->fcr = u->lcr = u->mcr = u->msr = u->scratch = u->mdr = 0;
	u->power = 0;
	u->flow.baud = u->divisor ? (uint32)(u->hz / bit_divisor(u)) : 0;
	u->empty_interrupt = u->cts = FALSE;
	u->tx.count = 0;
	u->tx_due = u->next_input = 0;
	clear_rx(u);
	update_rts(u);
	u->irq_level = FALSE;
	u->device.target_ops->irq_set(u->device.target, u->irq, FALSE);
	return u->rate.hz ? 0 : -1;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), uart_read, uart_write
};

const AthrillDeviceModelOps athrill_device_am1808_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-uart", "1", NULL,
	uart_create, free, &mmio, NULL, NULL, NULL, uart_connect, uart_reset, uart_tick, NULL, NULL
};
