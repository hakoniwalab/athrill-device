/* docs/design/state/pl011-uart.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "serial_line.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The model's warnings are outputs, and its input file is in memory. */
#include "paper.h"

static int warning(void *stream, const char *format, ...)
{
	(void)stream;
	(void)format;
	part_output('w', 1);
	return 0;
}

static void bus_warning(std_bool *warned, const char *name, const AthrillDeviceBusSerial *mine, const AthrillDeviceBusSerial *theirs)
{
	(void)name;
	(void)mine;
	(void)theirs;
	if (!*warned) {
		*warned = TRUE;
		part_output('w', 2);
	}
}

#define FILE Paper
#define ferror(file) ((void)(file), 0)	/* a paper has no errors */
#define fprintf warning
#define serial_line_warn bus_warning
#include "../../src/models/pl011_uart.c"
#undef FILE
#undef ferror
#undef fprintf

enum { TICK, READ, WRITE, INPUT, CTS_IS, KEY, FRAME, RESET };
enum { DR = 0, RSR = 4, FR = 0x18, ILPR = 0x20, IBRD = 0x24, FBRD = 0x28, LCR = 0x2c, CR = 0x30, IFLS = 0x34, IMSC = 0x38, RIS = 0x3c, MIS = 0x40,
	ICR = 0x44, DMACR = 0x48, ID = 0xfe0, END = 0x1000 };
enum { CTSI = 2, RXI = 0x10, TXI = 0x20, RTI = 0x40, OEI = 0x400 };
enum { ON = 1, TX_ON = 0x100, RX_ON = 0x200, RTS_ON = 0x800, RTS_AUTO = 0x4000, CTS_AUTO = 0x8000 };
#define EMPTY 0x90U

/* P */
enum { CHIP, CHIP_16, TERMINAL, TYPED, PROMPT, BUS, CONFIG_COUNT };
typedef struct {
	std_bool child, file, prompt, bus, no_rts;
	uint32 depth, id, uart_hz;
	uint64 hz;
} P;
enum { NO_RTS = CONFIG_COUNT };		/* a chip without a function for RTS, for more() */
static const P parameters[CONFIG_COUNT + 1] = {
	[CHIP] = {.child = TRUE, .depth = 32, .id = 0x341011, .uart_hz = 48000000, .hz = 48000000},
	[CHIP_16] = {.child = TRUE, .depth = 16, .id = 0x241011, .uart_hz = 3000000, .hz = 1000000000},
	[TERMINAL] = {.depth = 16, .id = 0x241011, .hz = 1000000000},
	[TYPED] = {.file = TRUE, .depth = 32, .id = 0x341011, .hz = 1000000},
	[PROMPT] = {.file = TRUE, .prompt = TRUE, .depth = 32, .id = 0x341011, .hz = 1000000},
	[BUS] = {.bus = TRUE, .depth = 32, .id = 0x341011, .uart_hz = 48000000, .hz = 1000000000},
	[NO_RTS] = {.child = TRUE, .no_rts = TRUE, .depth = 32, .id = 0x341011, .uart_hz = 48000000, .hz = 48000000}
};
static const char text[] = "ab\nc\n\nd", sign[] = "$ ";
enum { TEXT = sizeof(text) - 1U, SIGN = sizeof(sign) - 1U };

/* What was typed into the terminal */
typedef struct {
	unsigned count;
	uint64 clock[32];
	uint8 byte[32];
} Typed;

static void type(Typed *q, uint8 byte, uint64 clock)
{
	if (q->count < PART_COUNT(q->byte)) {
		q->clock[q->count] = clock;
		q->byte[q->count++] = byte;
	}
}

static std_bool typed(Typed *q, uint64 since, uint8 *byte)
{
	while (q->count != 0U) {
		uint64 clock = q->clock[0];
		uint8 first = q->byte[0];
		q->count--;
		memmove(q->clock, q->clock + 1, sizeof(q->clock) - sizeof(q->clock[0]));
		memmove(q->byte, q->byte + 1, sizeof(q->byte) - 1U);
		if (clock >= since) {
			*byte = first;
			return TRUE;
		}
	}
	return FALSE;
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_pl011_uart_model;

typedef struct {
	const P *p;
	void *uart;
	uint64 clock;
	Typed typed;
	Paper paper;
	AthrillDeviceNode node;
	sint32 (*input)(void *, uint8);
	UartFlow *flow;
	const AthrillDeviceBusListenerOps *listener;
} World;

static uint64 time_now(void *context) { part_touch(); return ((World *)context)->clock; }
static uint64 frequency(void *context) { return ((World *)context)->p->hz; }

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(level ? 'i' : 'j', line.value);
	return 0;
}

static sint32 console_write(void *context, uint32 channel, uint8 byte)
{
	(void)context;
	part_output(channel == 0U ? 'c' : 'x', byte);
	return 0;
}

static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *byte)
{
	part_touch();
	return channel == 0U && typed(&((World *)context)->typed, since, byte);
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	World *w = context;
	if (w->p->file && strcmp(key, "DEVICE_CONFIG_PL011_RX_FILE") == 0) {
		*value = w->paper.path;
		return 0;
	}
	if (w->p->prompt && strcmp(key, "DEVICE_CONFIG_PL011_RX_PROMPT") == 0) {
		*value = "$%20";
		return 0;
	}
	return -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = 0x3f201000;
	*size = END;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const P *p = ((World *)context)->p;
	if (index == 0U && strcmp(name, "arm,primecell-periphid") == 0) {
		*value = p->id;
		return 0;
	}
	if (index == 0U && p->uart_hz != 0U && strcmp(name, "clock-frequency") == 0) {
		*value = p->uart_hz;
		return 0;
	}
	return -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)data;
	(void)size;
	return ((World *)context)->p->child && strcmp(name, "athrill,private-uart") == 0 ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 5;
	return index == 0U ? 0 : -1;
}

static sint32 chip_byte(void *context, uint8 byte)
{
	(void)context;
	part_output('p', byte);
	return 0;
}

static void chip_bind(void *context, UartFlow *flow) { ((World *)context)->flow = flow; }
static void chip_rts(void *context)
{
	part_output('r', ((World *)context)->flow->rts != 0);
	part_output('q', ((World *)context)->flow->baud);
}

static sint32 get_child(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const UartFlowOps chip = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), chip_byte}, chip_bind, chip_rts
	};
	static const UartFlowOps chip_without_rts = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip_without_rts), chip_byte}, chip_bind, NULL
	};
	*ops = ((World *)context)->p->no_rts ? &chip_without_rts.uart : &chip.uart;
	*child = context;
	return index == 0U && ((World *)context)->p->child ? 0 : -1;
}

static sint32 uart_listen(void *context, sint32 (*input)(void *, uint8), void *receiver)
{
	(void)receiver;
	((World *)context)->input = input;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*input)(void *, uint8), void *receiver)
{
	(void)channel;
	return uart_listen(context, input, receiver);
}

static void wake(void *context)
{
	(void)context;
	part_wake();
}

static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *receiver)
{
	(void)receiver;
	((World *)context)->listener = ops;
	return kind == ATHRILL_DEVICE_BUS_SERIAL && ((World *)context)->p->bus;
}

static uint64 line_number(uint32 bits, uint32 parity, uint32 stop) { return bits * 100U + parity * 10U + stop; }

static uint64 bus_frame(void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	const AthrillDeviceBusSerial *line = &frame->as.serial;
	(void)context;
	part_output('b', frame->size == 1U ? frame->data[0] : 999U);
	part_output('s', from);
	part_output('z', clocks);
	part_output('u', line->baud);
	part_output('l', line_number(line->data_bits, line->parity, line->stop_half_bits));
	return 1;
}

static void bus_state(void *context, uint32 state)
{
	(void)context;
	part_output('m', state);
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set, .console_write = console_write,
		.console_read = console_read, .host_value = host_value, .end_batch = end_batch
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32, .get_property = get_property
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_uart_peripheral = get_child, .uart_listen = uart_listen,
		.console_listen = console_listen, .request_tick = wake, .bus_connect = bus_connect, .bus_submit = bus_frame,
		.bus_set_state = bus_state
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = &parameters[config];
	w->paper = (Paper){ .path = "in", .size = TEXT };
	memcpy(w->paper.data, text, TEXT);
	w->node = (AthrillDeviceNode){ .path = "/uart", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->uart) != 0 || model->connect(w->uart, &connect) != 0 || model->reset(w->uart) != 0) {
		part_fail("the model does not start");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->uart);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->uart; }

static void carry(void *from, void *to)
{
	((World *)to)->typed = ((World *)from)->typed;
	((World *)to)->clock = ((World *)from)->clock;
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* b of a character from the bus: its speed, and the line's number above it */
#define SENT_AS(baud, bits, parity) ((uint64)(baud) | (uint64)((bits) * 100U + (parity) * 10U + 2U) << 32)

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0, address = 0x3f201000U + offset_of(e);
	AthrillDeviceTickResult result = {0, FALSE, ATHRILL_DEVICE_TICK_EVERY};
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->uart, clock, &result) != 0 || (w->p->child && result.contract != ATHRILL_DEVICE_TICK_DEADLINE)) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->uart, address, size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->uart, address, size_of(e), e->b);
	case INPUT:
		return (uint64)(int64_t)w->input(w->uart, (uint8)e->a);
	case CTS_IS:
		w->flow->set_cts(w->flow->controller, (std_bool)e->a);
		return 0;
	case KEY:
		type(&w->typed, (uint8)e->a, clock);
		return 0;
	case FRAME: {
		uint8 byte = (uint8)e->a;
		uint32 line = (uint32)(e->b >> 32);
		AthrillDeviceBusFrame frame = { .data = &byte, .size = 1 };
		frame.as.serial = (AthrillDeviceBusSerial){
			.baud = (uint32)e->b, .data_bits = (uint8)(line / 100U), .parity = (uint8)(line / 10U % 10U), .stop_half_bits = (uint8)(line % 10U)
		};
		w->listener->received(w->uart, clock, &frame);
		return 0;
	}
	default:
		return (uint64)(int64_t)model->reset(w->uart);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(A02) X(A03) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) \
	X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(T09) X(T10) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(S01) X(I01) X(C01) X(C02) \
	X(P01) X(P02) X(P03) X(P04) X(P05) X(K01) X(K02) X(B01) X(B02) X(B03) X(D01)
PART_LINES(LINES);

typedef struct {
	const P *p;
	uint32 ilpr, ibrd, fbrd, lcr, cr, ifls, imsc, ris, dmacr, rsr, head, nrx, tx_head, ntx, baud;
	uint16 rx[32];
	uint8 tx[32];
	std_bool irq, overrun, wait, started, pending, reading, typing, rts, cts, told_on, warned;
	uint8 byte;
	uint64 wait_end, since, next_key, next_char, tx_end, at, clock;
	char sent[PROMPT_MAX];
	Typed typed;
} F;

static uint64 until_of(const F *f, uint64 event) { return event > f->clock ? event - f->clock : 1U; }
static std_bool fifo(const F *f) { return (f->lcr & 0x10U) != 0U; }
static uint32 depth(const F *f) { return fifo(f) ? f->p->depth : 1U; }
static uint32 part_of(const F *f, uint32 select)
{
	static const uint32 eighths[] = {1, 2, 4, 6, 7, 7, 7, 7};
	return f->p->depth / 8U * eighths[select & 7U];
}
static uint32 rx_level(const F *f) { return fifo(f) ? part_of(f, f->ifls >> 3) : 1U; }
static std_bool hears(const F *f) { return (f->cr & (ON | RX_ON)) == (ON | RX_ON); }
static std_bool sends(const F *f) { return (f->cr & (ON | TX_ON)) == (ON | TX_ON); }
static uint32 word(const F *f) { return 5U + (f->lcr >> 5 & 3U); }
static uint32 parity_bits(const F *f) { return f->lcr >> 1 & 1U; }
static uint32 stop_bits(const F *f) { return 1U + (f->lcr >> 3 & 1U); }
static uint64 divisor(const F *f) { return 64ULL * f->ibrd + f->fbrd; }
static uint32 speed(const F *f) { return f->ibrd != 0U ? (uint32)(4ULL * f->p->uart_hz / divisor(f)) : 0U; }

/* C01, C02 */
static uint64 clocks_of(const F *f, uint32 bits)
{
	if (f->p->child && f->ibrd != 0U) {
		uint64 fine = 4ULL * f->p->uart_hz;
		L(C01);
		return (bits * divisor(f) * f->p->hz + fine - 1U) / fine;
	}
	L(C02);
	return bits * f->p->hz / 115200U;
}

static void interrupt(F *f)
{
	std_bool level = (f->ris & f->imsc) != 0U;
	L(I01);
	if (level != f->irq) {
		f->irq = level;
		part_output(level ? 'i' : 'j', 5);
	}
}

static void ready(F *f)
{
	std_bool now_ready;
	if (!f->p->child) {
		return;
	}
	L(S01);
	now_ready = hears(f) && (f->cr & RTS_AUTO ? f->nrx < rx_level(f) : (f->cr & RTS_ON) != 0U);
	if (now_ready != f->rts) {
		f->rts = now_ready;
		part_output('r', now_ready);
		part_output('q', f->baud);
	}
}

static void send_next(F *f)
{
	if (f->tx_end == 0U && f->ntx != 0U && sends(f) && f->ibrd != 0U && (!(f->cr & CTS_AUTO) || f->cts)) {
		L(T08);
		f->tx_end = f->clock + clocks_of(f, 1U + word(f) + parity_bits(f) + stop_bits(f));
	}
}

static void sent_one(F *f)
{
	uint8 byte = f->tx[f->tx_head];
	uint32 threshold = fifo(f) ? part_of(f, f->ifls) : 0U;
	L(T09);
	f->tx_head = (f->tx_head + 1U) % 32U;
	f->ntx--;
	f->tx_end = 0;
	if (f->ntx == threshold || f->ntx == 0U) {
		f->ris |= TXI;
	}
	part_output('p', byte);
	interrupt(f);
	send_next(f);
}

static uint64 hear(F *f, uint8 byte)
{
	if (!hears(f)) {
		L(R01);
		return UINT64_MAX;
	}
	if (f->nrx >= depth(f)) {
		L(R02);
		f->overrun = TRUE;
		f->ris |= OEI;
		f->rsr |= 8U;
		interrupt(f);
		return UINT64_MAX;
	}
	L(R03);
	f->rx[(f->head + f->nrx++) % 32U] = (uint16)(byte | (f->overrun ? 0x800U : 0U));
	f->overrun = FALSE;
	if (f->nrx == rx_level(f)) {
		L(R04);
		f->ris |= RXI;
	}
	L(R05);
	f->wait = TRUE;
	f->wait_end = f->clock + clocks_of(f, 32);
	ready(f);
	interrupt(f);
	return 0;
}

static uint32 take(F *f)
{
	uint32 value;
	if (f->nrx == 0U) {
		return 0;
	}
	L(R06);
	value = f->rx[f->head];
	f->head = (f->head + 1U) % 32U;
	f->nrx--;
	ready(f);
	f->rsr = value >> 8;
	if (f->nrx < rx_level(f)) {
		f->ris &= ~(uint32)RXI;
	}
	if (f->nrx == 0U) {
		L(R07);
		f->ris &= ~(uint32)RTI;
		f->wait = FALSE;
	}
	interrupt(f);
	return value;
}

static void clear_fifos(F *f)
{
	f->head = f->nrx = 0;
	f->ris &= ~(uint32)(RXI | RTI);
	f->wait = FALSE;
}

static void prompt(F *f, uint8 byte)
{
	if (!f->reading || !f->p->prompt) {
		return;
	}
	L(P01);
	memmove(f->sent, f->sent + 1, SIGN - 1U);
	f->sent[SIGN - 1U] = (char)byte;
	if (!f->typing && memcmp(f->sent, sign, SIGN) == 0) {
		L(P02);
		f->typing = TRUE;
		f->next_char = f->clock + clocks_of(f, 10);
	}
}

static void send(F *f, uint8 byte)
{
	if (!sends(f)) {
		L(T01);
		return;
	}
	if (f->p->child) {
		if (f->ntx >= depth(f)) {
			L(T06);
			return;
		}
		L(T05);
		f->tx[(f->tx_head + f->ntx++) % 32U] = byte;
		if (f->ntx > (fifo(f) ? part_of(f, f->ifls) : 0U)) {
			L(T07);
			f->ris &= ~(uint32)TXI;
		}
		send_next(f);
		interrupt(f);
		return;
	}
	if (!f->p->bus) {
		L(T02);
		part_output('c', byte);
	} else if (speed(f) != 0U) {
		uint32 bits = 1U + word(f) + parity_bits(f) + stop_bits(f);
		L(T03);
		part_output('b', byte & ((1U << word(f)) - 1U));
		part_output('s', f->clock);
		part_output('z', (uint64)bits * divisor(f) * f->p->hz / (4ULL * f->p->uart_hz));
		part_output('u', speed(f));
		part_output('l', line_number(word(f), !parity_bits(f) ? 0U : f->lcr & 4U ? 2U : 1U, 2U * stop_bits(f)));
	}
	L(T04);
	f->ris |= TXI;
	interrupt(f);
	prompt(f, byte);
}

static void reset(F *f)
{
	F fresh = { .p = f->p, .typed = f->typed, .clock = f->clock };
	L(Z01);
	fresh.cr = TX_ON | RX_ON;
	fresh.ifls = 0x12;
	fresh.wait_end = f->wait_end;	/* a wait that ended, and a key that was taken, are of no use any more */
	fresh.byte = f->byte;
	fresh.reading = f->p->file;
	fresh.typing = f->p->file && !f->p->prompt;
	*f = fresh;
	part_output('j', 5);
}

static uint32 read(F *f, uint32 offset)
{
	if (offset >= ID) {
		static const uint8 cell[] = {0x0d, 0xf0, 0x05, 0xb1};
		uint32 n = (offset - ID) / 4U;
		L(Q01);
		return n < 4U ? f->p->id >> (8U * n) & 0xffU : cell[n - 4U];
	}
	switch (offset) {
	case DR: L(Q02); return take(f);
	case FR:
		L(Q03);
		return (f->cts ? 1U : 0U) | (f->ntx != 0U ? 8U : 0x80U) | (f->ntx != 0U && f->ntx >= depth(f) ? 0x20U : 0U) |
			(f->nrx == 0U ? 0x10U : 0U) | (f->nrx == depth(f) ? 0x40U : 0U);
	case MIS: L(Q04); return f->ris & f->imsc;
	default: break;
	}
	L(Q05);
	return offset == RSR ? f->rsr : offset == ILPR ? f->ilpr : offset == IBRD ? f->ibrd : offset == FBRD ? f->fbrd : offset == LCR ? f->lcr :
		offset == CR ? f->cr : offset == IFLS ? f->ifls : offset == IMSC ? f->imsc : offset == RIS ? f->ris : offset == DMACR ? f->dmacr : 0U;
}

static void write(F *f, uint32 offset, uint32 value)
{
	switch (offset) {
	case DR: L(W01); send(f, (uint8)value); break;
	case RSR: L(W02); f->rsr = 0; break;
	case ILPR: f->ilpr = value & 0xffU; break;
	case IBRD: f->ibrd = value & 0xffffU; break;
	case FBRD: f->fbrd = value & 0x3fU; break;
	case LCR:
		if ((f->lcr ^ value) & 0x10U) {
			L(W03);
			clear_fifos(f);
			f->ntx = 0;
			f->tx_end = 0;
		}
		f->lcr = value & 0xffU;
		if (f->p->child) {
			L(W04);
			f->baud = speed(f);
			send_next(f);
		}
		break;
	case CR:
		f->cr = value & 0xff87U;
		if (!f->started && hears(f)) {
			L(W05);
			f->started = TRUE;
			f->since = f->clock;
		}
		if (f->p->bus && hears(f) != f->told_on) {
			L(B03);
			f->told_on = hears(f);
			part_output('m', f->told_on);
		}
		send_next(f);
		break;
	case IFLS: L(W06); f->ifls = value & 0x3fU; break;
	case IMSC:
		if (f->p->child && (value & TXI) && !(f->imsc & TXI) && f->ntx == 0U) {
			L(W07);
			f->ris |= TXI;
		}
		f->imsc = value & 0x7ffU;
		break;
	case ICR: L(W08); f->ris &= ~value; break;
	case DMACR: f->dmacr = value & 7U; break;
	default: break;
	}
	ready(f);
	interrupt(f);
}

static uint64 tick(F *f)
{
	uint64 next = UINT64_MAX;
	std_bool room;
	if (f->p->child && f->tx_end != 0U && f->clock >= f->tx_end) {
		sent_one(f);
	}
	if (f->typing && hears(f) && f->nrx != depth(f) && f->clock >= f->next_char) {
		if (f->at == TEXT) {
			L(P05);
			f->reading = f->typing = FALSE;
			f->at = 0;
		} else {
			char c = text[f->at++];
			L(P03);
			(void)hear(f, (uint8)c);
			f->next_char = f->clock + clocks_of(f, 10);
			if (c == '\n' && f->p->prompt) {
				L(P04);
				f->typing = FALSE;
			}
		}
	}
	if (!f->p->child && !f->p->bus && !f->typing && hears(f) && f->nrx < depth(f) && f->clock >= f->next_key &&
			(f->pending || typed(&f->typed, f->since, &f->byte))) {
		if (f->clock < f->next_char) {
			L(K02);
			f->pending = TRUE;
			f->next_key = f->next_char;
		} else {
			L(K01);
			f->pending = FALSE;
			(void)hear(f, f->byte);
			f->next_key = f->clock + clocks_of(f, 10);
		}
	}
	if (f->wait && f->clock >= f->wait_end) {
		L(R08);
		f->wait = FALSE;
		f->ris |= RTI;
		interrupt(f);
	}
	L(D01);
	room = hears(f) && f->nrx < depth(f);
	next = f->wait ? until_of(f, f->wait_end) : next;
	next = f->tx_end != 0U && until_of(f, f->tx_end) < next ? until_of(f, f->tx_end) : next;
	next = f->typing && room && until_of(f, f->next_char) < next ? until_of(f, f->next_char) : next;
	next = !f->typing && room && f->clock < f->next_key && f->next_key - f->clock < next ? f->next_key - f->clock : next;
	return next;
}

static void from_bus(F *f, uint8 byte, uint64 as)
{
	uint64 theirs = (uint32)as;
	uint32 line = (uint32)(as >> 32), mine = (uint32)(line_number(word(f), !parity_bits(f) ? 0U : f->lcr & 4U ? 2U : 1U, 0) / 10U);
	if (100ULL * speed(f) >= 97U * theirs && 100ULL * speed(f) <= 103U * theirs && line / 10U == mine) {
		L(B01);
		(void)hear(f, byte);
	} else if (!f->warned) {
		L(B02);
		f->warned = TRUE;
		part_output('w', 2);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e), value;
	uint32 size = size_of(e), shift = 8U * (uint32)(offset % 4U);
	f->clock = clock;
	switch (e->op) {
	case TICK: return tick(f);
	case INPUT: return hear(f, (uint8)e->a);
	case CTS_IS:
		if (f->cts != (std_bool)e->a) {
			L(T10);
			f->cts = (std_bool)e->a;
			f->ris |= CTSI;
			interrupt(f);
			send_next(f);
		}
		return 0;
	case KEY: type(&f->typed, (uint8)e->a, clock); return 0;
	case FRAME: from_bus(f, (uint8)e->a, e->b); return 0;
	case RESET: reset(f); return 0;
	default: break;
	}
	if ((size != 1U && size != 2U && size != 4U) || offset >= END || offset % 4U + size > 4U) {
		L(A01);
		return UINT64_MAX;
	}
	L(A02);
	if (e->op == READ) {
		value = (uint64)read(f, (uint32)offset & ~3U) >> shift & ((1ULL << 8U * size) - 1U);
		if (offset < 4U) {
			L(A03);
			part_output('e', 0);
		}
		return value;
	}
	write(f, (uint32)offset & ~3U, (uint32)((e->b & ((1ULL << 8U * size) - 1U)) << shift));
	part_output('e', 0);
	return 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = &parameters[config];
	reset(f);
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	uint64 hash = 14695981039346656037ULL;
	for (uint64 i = 0; i < f->at; i++) {
		hash = (hash ^ (uint8)text[i]) * 1099511628211ULL;
	}
	part_x(to, "irq_level", f->irq);
	part_x(to, "ilpr", f->ilpr);
	part_x(to, "ibrd", f->ibrd);
	part_x(to, "fbrd", f->fbrd);
	part_x(to, "lcr_h", f->lcr);
	part_x(to, "cr", f->cr);
	part_x(to, "ifls", f->ifls);
	part_x(to, "imsc", f->imsc);
	part_x(to, "ris", f->ris);
	part_x(to, "dmacr", f->dmacr);
	part_x(to, "rsr", f->rsr);
	part_x(to, "head", f->head);
	part_x(to, "count", f->nrx);
	for (uint32 i = 0; i < f->nrx; i++) {
		part_x(to, "fifo", f->rx[(f->head + i) % 32U]);
	}
	part_x(to, "overrun", f->overrun);
	part_x(to, "timeout_armed", f->wait);
	part_x(to, "timeout_clock", f->wait_end);
	part_x(to, "receiver_started", f->started);
	part_x(to, "since", f->since);
	part_x(to, "next_terminal", f->next_key);
	part_x(to, "terminal_pending", f->pending);
	part_x(to, "terminal_byte", f->byte);
	part_x(to, "reading", f->reading);
	part_x(to, "position", f->at);
	part_x(to, "beginning", hash);
	part_x(to, "typing", f->typing);
	part_x(to, "next_character", f->next_char);
	part_x_bytes(to, "sent", f->sent, sizeof(f->sent));
	part_x(to, "flow.baud", f->baud);
	part_x(to, "flow.rts", f->rts);
	part_x(to, "cts", f->cts);
	part_x(to, "tx_head", f->tx_head);
	part_x(to, "tx_count", f->ntx);
	for (uint32 i = 0; i < f->ntx; i++) {
		part_x(to, "tx", f->tx[(f->tx_head + i) % 32U]);
	}
	part_x(to, "tx_due", f->tx_end);
	part_x(to, "bus_receiving", f->told_on);
	part_x(to, "bus_warned", f->warned);
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = UINT64_MAX;
	next = f->wait ? f->wait_end : next;
	next = f->tx_end != 0U && f->tx_end < next ? f->tx_end : next;
	next = f->typing && f->next_char < next ? f->next_char : next;
	next = f->next_key > f->clock && f->next_key < next ? f->next_key : next;
	return next == UINT64_MAX ? PART_NO_CLOCK : next < f->clock ? f->clock : next;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
#define V(name) part_value(saved, name)
	std_bool on = (V("cr") & (ON | RX_ON)) == (ON | RX_ON);
	(void)clock;
	PART_CHECK((V("irq_level") != 0U) == ((V("ris") & V("imsc")) != 0U), "C01");
	PART_CHECK(V("count") <= depth(f) && V("tx_count") <= depth(f), "C02");
	PART_CHECK(V("tx_due") == 0U || V("tx_count") != 0U, "C03");
	PART_CHECK(f->p->child || V("tx_count") == 0U, "C04");
	PART_CHECK(V("typing") == 0U || V("reading") != 0U, "C05");
	PART_CHECK(V("timeout_armed") == 0U || V("count") != 0U, "C06");
	PART_CHECK((V("flow.rts") != 0U) == (f->p->child && on && (V("cr") & RTS_AUTO ? V("count") < rx_level(f) : (V("cr") & RTS_ON) != 0U)), "C07");
	PART_CHECK((V("bus_receiving") != 0U) == (f->p->bus && on), "C08");
	for (uint32 i = 0; i < V("count") && i < f->nrx; i++) {
		char name[24];
		snprintf(name, sizeof(name), "fifo[%u]", (unsigned)i);
		PART_CHECK((V(name) & ~0x8ffULL) == 0U, "C09");
	}
#undef V
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 written[] = {DR, DR, DR, DR, DR, DR, IMSC, ICR, ICR, CR, CR, LCR, IFLS, IBRD, FBRD, ILPR, DMACR, RSR, FR};
	static const uint32 reads[] = {DR, DR, DR, DR, DR, FR, FR, RSR, RIS, MIS, CR, LCR, IFLS, IMSC, IBRD, FBRD, ILPR, DMACR, ID, ID + 8, 0xff4, 0x50};
	static const uint32 lcrs[] = {0x70, 0x70, 0x70, 0x60, 0x5a, 0x7e}, bytes[] = {'$', ' ', 'a', 0xe1};
	static const uint32 crs[] = {0x301, 0x301, 0x301, 0xb01, 0xc301, 0x4301, 0xc301, 0x300, 0x201, 0x101};
	const F *f = context;
	uint32 what = part_random(random, 100);
	if (what < 40U) {
		uint32 at = PART_PICK(random, written), size = part_random(random, 20) ? 4U : part_random(random, 5);
		uint64 value = at == DR ? PART_PICK(random, bytes) : at == LCR ? PART_PICK(random, lcrs) : at == CR ? PART_PICK(random, crs) :
			at == IBRD ? part_random(random, 4) : at == ICR || at == IMSC ? part_random(random, 2) ? 0x7ffU : part_random(random, 0x800) :
			part_random(random, 256);
		if (at == DR && f->p->prompt && f->reading && !f->typing && part_random(random, 2)) {
			value = (uint64)(uint8)(f->sent[SIGN - 1U] == '$' ? ' ' : '$');
		}
		return (PartEvent){WRITE, AT_SIZE(at + (size == 4U ? 0U : part_random(random, 4)), size), value};
	}
	if (what < 65U) {
		uint32 size = part_random(random, 20) ? 4U : part_random(random, 5);
		uint32 offset = PART_PICK(random, reads);
		return (PartEvent){READ, AT_SIZE(offset + (size == 4U ? 0U : part_random(random, 4)), size), 0};
	}
	if (what < 85U) {
		if (f->p->bus) {
			uint64 as = part_random(random, 10) ? (uint64)speed(f) | (uint64)line_number(word(f), !parity_bits(f) ? 0U : f->lcr & 4U ? 2U : 1U, 2)
				<< 32 : SENT_AS(9600, 8, 0);
			return (PartEvent){FRAME, part_random(random, 256), as};
		}
		uint32 op = f->p->child || part_random(random, 3) ? INPUT : KEY;
		return (PartEvent){op, part_random(random, 256), 0};
	}
	if (what < 91U) {
		return f->p->child ? (PartEvent){CTS_IS, part_random(random, 3) != 0U, 0} : (PartEvent){KEY, part_random(random, 256), 0};
	}
	return (PartEvent){what == 91U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F17 in the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define GET(result, outputs) {0, {READ, AT_SIZE(DR, 4), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define PUT(wait, value, outputs) {wait, {INPUT, value, 0}, 0, outputs}
#define LOST(value, outputs) {0, {INPUT, value, 0}, -1, outputs}
#define CTS_TO(value, outputs) {0, {CTS_IS, value, 0}, 0, outputs}
#define TYPE(byte) {0, {KEY, byte, 0}, 0, ""}
#define T(wait, next, outputs) {wait, {TICK, 0, 0}, next, outputs}
#define DO_RESET {0, {RESET, 0, 0}, 0, "j5"}

static const PartStep f01[] = {
	R(CR, 0x300), R(IFLS, 0x12), R(FR, EMPTY), R(RIS, 0), R(LCR, 0), R(ID, 0x11), R(ID + 4, 0x10), R(ID + 8, 0x34), R(ID + 12, 0),
	R(0xff0, 0x0d), R(0xff4, 0xf0), R(0xff8, 0x05), R(0xffc, 0xb1), R(0x50, 0), W(ILPR, 0x1ff, "e0"), R(ILPR, 0xff), W(IBRD, 0x1ffff, "e0"),
	R(IBRD, 0xffff), W(FBRD, 0xff, "e0"), R(FBRD, 0x3f), W(LCR, 0x1ff, "e0"), R(LCR, 0xff), W(CR, 0xffffffff, "r1 q45 e0"), R(CR, 0xff87),
	W(IFLS, 0xff, "e0"), R(IFLS, 0x3f), W(IMSC, 0xffff, "i5 e0"), R(IMSC, 0x7ff), W(DMACR, 0xff, "e0"), R(DMACR, 7), W(RSR, 5, "e0"), R(RSR, 0),
	W(FR, 0xff, "e0"), W(0x50, 1, "e0"), DO_RESET, R(IMSC, 0), R(CR, 0x300)
};
static const PartStep f02[] = {
	BAD(READ, 0, 3), BAD(WRITE, 0x31, 4), BAD(READ, 0x33, 2), BAD(READ, END, 4), BAD(READ, -4, 4), BAD(WRITE, 0, 0),
	{0, {READ, AT_SIZE(CR + 1, 1), 0}, 3, ""}, {0, {WRITE, AT_SIZE(CR + 1, 1), 1}, 0, "e0"}, R(CR, 0x100), {0, {WRITE, AT_SIZE(CR, 2), 0x50301}, 0, "e0"},
	R(CR, 0x301), {0, {READ, AT_SIZE(DR + 1, 1), 0}, 0, "e0"}
};
static const PartStep f03[] = {
	W(DR, 'a', "e0"), R(RIS, 0), W(IMSC, TXI, "e0"), W(CR, 0x301, "e0"), W(DR, 'a', "c97 i5 e0"), R(FR, EMPTY), W(DR, 0x1e1, "c225 e0"), R(MIS, TXI),
	W(ICR, TXI, "j5 e0"), W(CR, 0x201, "e0"), W(DR, 'b', "e0"), R(RIS, 0)
};
/* 16 with a FIFO, half full: 8. 32 bits: 277777 clocks */
static const PartStep f04[] = {
	W(CR, 0x301, "e0"), W(LCR, 0x70, "e0"), W(IMSC, RXI | RTI, "e0"), PUT(0, 1, ""), R(FR, 0x80), PUT(1, 2, ""), PUT(1, 3, ""), PUT(1, 4, ""), PUT(1, 5, ""),
	PUT(1, 6, ""), PUT(1, 7, ""), PUT(1, 8, "i5"), R(MIS, RXI), GET(1, "j5 e0"), T(277776, 1, ""), T(1, UINT64_MAX, "i5"), R(MIS, RTI), GET(2, "e0"),
	GET(3, "e0"), GET(4, "e0"), GET(5, "e0"), GET(6, "e0"), GET(7, "e0"), GET(8, "j5 e0"), GET(0, "e0"), R(FR, EMPTY)
};
static const PartStep f05[] = {
	LOST(1, ""), W(CR, 0x301, "e0"), W(IMSC, OEI, "e0"), PUT(0, 1, ""), R(FR, 0xc0), LOST(2, "i5"), R(RSR, 8), GET(1, "e0"), R(RSR, 0), PUT(0, 3, ""),
	GET(0x803, "e0"), R(RSR, 8), W(RSR, 0, "e0"), R(RSR, 0), W(ICR, OEI, "j5 e0"), PUT(0, 4, ""), GET(4, "e0"), PUT(0, 5, ""), W(LCR, 0x70, "e0"),
	R(FR, EMPTY), R(RIS, 0)
};
/* A bit of 16 clocks. 0xc301: both lines by hand signals */
static const PartStep f06[] = {
	W(IBRD, 1, "e0"), W(LCR, 0x70, "e0"), W(IMSC, TXI, "i5 e0"), W(CR, 0xc301, "r1 q3000000 e0"), W(ICR, TXI, "j5 e0"), W(DR, 'A', "e0"),
	R(FR, 0x18), T(500, UINT64_MAX, ""), CTS_TO(1, ""), R(RIS, CTSI), T(159, 1, ""), W(DR, 'B', "e0"), T(1, 160, "p65"), T(160, UINT64_MAX, "p66 i5"),
	R(FR, 0x91), CTS_TO(0, "")
};
static PartStep f07[160];
static const PartStep f08[] = {
	W(IBRD, 1, "e0"), W(LCR, 0x60, "e0"), W(IMSC, TXI, "i5 e0"), W(CR, 0x101, "e0"), W(DR, 'a', "j5 e0"), R(FR, 0x38), W(DR, 'b', "e0"),
	T(160, UINT64_MAX, "p97 i5"), W(DR, 'c', "j5 e0"), W(LCR, 0x70, "e0"), T(160, UINT64_MAX, ""), R(FR, EMPTY)
};
static const PartStep f09[] = {
	W(LCR, 0x70, "e0"), W(IFLS, 0, "e0"), W(CR, 0x4301, "r1 q0 e0"), PUT(0, 1, ""), PUT(0, 2, ""), PUT(0, 3, ""), PUT(0, 4, "r0 q0"), GET(1, "r1 q0 e0"),
	W(CR, 0x301, "r0 q0 e0"), W(CR, 0xb01, "r1 q0 e0"), W(CR, 0x800, "r0 q0 e0")
};
static const PartStep f10[] = {
	W(IBRD, 1, "e0"), W(LCR, 0x70, "e0"), W(CR, 0x101, "e0"), W(DR, 'x', "e0"), T(53333, 1, ""), T(1, UINT64_MAX, "p120"), T(50000, UINT64_MAX, "")
};
static const PartStep f11[] = {
	TYPE('0'), {5, {WRITE, AT_SIZE(CR, 4), 0x301}, 0, "e0"}, TYPE('1'), T(0, 277777, ""), GET('1', "e0"), TYPE('2'), T(86804, 1, ""),
	T(1, 277777, ""), GET('2', "e0"), W(CR, 0x101, "e0"), TYPE('3'), T(86805, UINT64_MAX, ""), W(CR, 0x301, "e0"), T(0, 277777, ""), GET('3', "e0")
};
static const PartStep f12[] = {
	W(CR, 0x301, "e0"), W(LCR, 0x70, "e0"), T(0, 86, ""), TYPE('k'), T(86, 86, ""), T(86, 86, ""), T(86, 86, ""), T(86, 86, ""), T(86, 86, ""), T(86, 86, ""),
	T(86, 86, ""), T(0, 86, ""), GET('a', "e0"), GET('b', "e0"), GET('\n', "e0"), GET('c', "e0"), GET('\n', "e0"), GET('\n', "e0"), GET('d', "e0"),
	GET('k', "e0"), DO_RESET, W(CR, 0x301, "e0"), T(0, 277, ""), GET('a', "e0")
};
static const PartStep f13[] = {
	W(CR, 0x301, "e0"), W(LCR, 0x70, "e0"), T(0, UINT64_MAX, ""), W(DR, '$', "c36 e0"), W(DR, ' ', "c32 e0"), T(85, 1, ""), T(1, 86, ""), T(86, 86, ""),
	T(86, 277, ""), TYPE('k'), T(1, 85, ""), T(85, 86, ""), T(1000, UINT64_MAX, ""), GET('a', "e0"), GET('b', "e0"), GET('\n', "e0"), GET('k', "e0"),
	W(DR, 'x', "c120 e0"), T(1000, UINT64_MAX, ""), W(DR, '$', "c36 e0"), W(DR, ' ', "c32 e0"), T(86, 86, ""), GET('c', "e0")
};
static const PartStep f14[] = {
	W(CR, 0x301, "m1 e0"), W(DR, 'a', "e0"), R(RIS, TXI), W(IBRD, 26, "e0"), W(FBRD, 3, "e0"), W(LCR, 0x70, "e0"),
	W(DR, 'a', "b97 s0 z86822 u115176 l802 e0"), W(LCR, 0x5e, "e0"), W(DR, 0xff, "b127 s0 z95505 u115176 l724 e0"), W(LCR, 0x70, "e0"),
	{0, {FRAME, 'q', SENT_AS(115200, 8, 0)}, 0, ""}, GET('q', "e0"), {0, {FRAME, 'q', SENT_AS(118000, 8, 0)}, 0, ""}, GET('q', "e0"),
	{0, {FRAME, 'q', SENT_AS(119000, 8, 0)}, 0, "w2"}, {0, {FRAME, 'q', SENT_AS(115200, 7, 0)}, 0, ""}, {0, {FRAME, 'q', SENT_AS(115200, 8, 1)}, 0, ""},
	GET(0, "e0"), W(CR, 0x101, "m0 e0"), {0, {FRAME, 'q', SENT_AS(115200, 8, 0)}, 0, ""}, DO_RESET, W(CR, 0x301, "m1 e0")
};
/* Room and a queue of the other size: 32 characters each */
static PartStep f15[80];
static const PartStep f16[] = {
	W(CR, 0x301, "e0"), PUT(0, 1, ""), W(ICR, RXI, "e0"), R(RIS, 0), GET(1, "e0"), PUT(0, 2, ""), R(RIS, RXI)
};
/* All of the file, and two prompts more: it does not begin again */
static PartStep f17[80];

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->ntx > 1U && f->tx_end > t && f->tx_head != 0U)
AT(s02, f->ntx != 0U && f->tx_end == 0U && (f->cr & CTS_AUTO))
AT(s03, f->nrx > 1U && f->head != 0U && f->wait && f->wait_end > t)
AT(s04, f->overrun)
AT(s05, f->pending)
AT(s06, f->typing && f->at > 1U && f->next_char > t)
AT(s07, f->p->prompt && !f->typing && f->at > 1U && f->sent[SIGN - 1U] == '$')
AT(s08, f->p->file && !f->reading)
AT(s09, f->warned && f->told_on)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}
};

static std_bool quiet(const void *context) { return !((const F *)context)->irq; }
static std_bool full(const void *context) { return ((const F *)context)->nrx == ((const F *)context)->p->depth; }
static std_bool idle(const void *context) { return ((const F *)context)->ntx == 0U; }
static std_bool no_file(const void *context) { return !((const F *)context)->reading; }
static std_bool nothing(const void *context) { return ((const F *)context)->nrx == 0U; }
static std_bool waiting(const void *context) { return ((const F *)context)->nrx != 0U; }
static std_bool chip(const void *context) { return ((const F *)context)->p->child && !((const F *)context)->rts; }
static std_bool line(const void *context) { return ((const F *)context)->p->bus && !((const F *)context)->told_on; }
static const PartBad bad[] = {
	{"C01", "irq_level", 1, quiet}, {"C02", "count", 33, full}, {"C03", "tx_due", 5, idle}, {"C05", "typing", 1, no_file},
	{"C06", "timeout_armed", 1, nothing}, {"C07", "flow.rts", 1, chip}, {"C08", "bus_receiving", 1, line},
	{"C09", "fifo", 0x100, waiting}
};
#define REGISTER "a register with bits that no program can set: they are not looked at, or read as saved"
static const PartNeedless needless[] = {
	{"limit ilpr", REGISTER}, {"limit ibrd", REGISTER}, {"limit fbrd", REGISTER}, {"limit lcr_h", REGISTER}, {"limit cr", REGISTER},
	{"limit ifls", REGISTER}, {"limit imsc", REGISTER}, {"limit ris", REGISTER}, {"limit dmacr", REGISTER}, {"limit rsr", REGISTER},
	{"refuse invalid control register", REGISTER}, {"limit fifo", "the same for a character"},
	{"refuse invalid receive character", "an error that no line here makes: the program reads it once, as saved"},
	{"refuse DEVICE_CONFIG_PL#_RX_FILE: what was read of it has to be the same, the rest can differ",
		"another file does no harm, but the run would not be the same"},
	{"refuse DEVICE_CONFIG_PL#_RX_FILE is missing", "the file is taken as read to its end, but the run would not be the same"},
	{"refuse typing without an input file", "nothing is typed without a file, but no run saves this"},
	{"refuse invalid transmit queue", "a queue without a chip is never sent, a time without a character ends by itself, but no run saves this"}
};

static void more(void)
{
	World *w = open_world(NO_RTS, FALSE);
	uint64 value;
	if (model->mmio->write(w->uart, 0x3f201000U + CR, 4, ON | TX_ON | RX_ON | RTS_ON) != 0) {
		part_fail("RTS of a chip that does not ask for it");
	}
	if (model->mmio->write(w->uart, 0x3f201000U + CR, 8, 0) == 0 || model->mmio->read(w->uart, 0x3f201000U + CR, 8, &value) == 0) {
		part_fail("an access of 8 bytes is taken");
	}
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 10, 85, 86, 160, 3000, 86805, 300000};
	static const char *const each[] = {NULL};
	static const char *const checks[] = {"beginning", "head", "tx_head", NULL};	/* the file, and where the two rings begin, which nobody sees */
	uint32 n = 0, m = 0, k = 0;
	/* 16 characters: the interrupt goes when 9 wait, and comes with 8 */
	f07[n++] = (PartStep)W(IBRD, 1, "e0");
	f07[n++] = (PartStep)W(LCR, 0x70, "e0");
	f07[n++] = (PartStep)W(IMSC, TXI, "i5 e0");
	f07[n++] = (PartStep)W(CR, 0x101, "e0");
	for (uint32 i = 0; i < 17U; i++) {
		f07[n++] = (PartStep)W(DR, i, i == 8U ? "j5 e0" : "e0");
	}
	f07[n++] = (PartStep)R(FR, 0x38);
	for (uint32 i = 0; i < 16U; i++) {
		f07[n++] = (PartStep){53334, {TICK, 0, 0}, PART_ANY, NULL};
	}
	f07[n++] = (PartStep)R(FR, EMPTY);
	f15[m++] = (PartStep)W(LCR, 0x70, "e0");
	f15[m++] = (PartStep)W(CR, 0x301, "e0");
	for (uint32 i = 0; i < 32U; i++) {
		f15[m++] = (PartStep)PUT(0, i, "");
	}
	f15[m++] = (PartStep)LOST(99, "");
	f15[m++] = (PartStep)R(FR, 0xc0);
	for (uint32 i = 0; i < 32U; i++) {
		f15[m++] = (PartStep)GET(i, "e0");
	}
	f17[k++] = (PartStep)W(CR, 0x301, "e0");
	for (uint32 i = 0; i < 6U; i++) {
		f17[k++] = (PartStep)W(DR, '$', "c36 e0");
		f17[k++] = (PartStep)W(DR, ' ', "c32 e0");
		for (uint32 j = 0; j < 4U; j++) {
			f17[k++] = (PartStep){86, {TICK, 0, 0}, PART_ANY, NULL};
			f17[k++] = (PartStep){0, {READ, AT_SIZE(DR, 4), 0}, i > 3U ? 0U : PART_ANY, "e0"};
		}
	}
	const PartScript scripts[] = {
		PART_SCRIPT("F01", CHIP, f01), PART_SCRIPT("F02", TERMINAL, f02), PART_SCRIPT("F03", TERMINAL, f03), PART_SCRIPT("F04", TERMINAL, f04),
		PART_SCRIPT("F05", TERMINAL, f05), PART_SCRIPT("F06", CHIP, f06), {"F07", CHIP_16, f07, n, FALSE, FALSE}, PART_SCRIPT("F08", CHIP, f08),
		PART_SCRIPT("F09", CHIP, f09), PART_SCRIPT("F10", CHIP_16, f10), PART_SCRIPT("F11", TERMINAL, f11), PART_SCRIPT("F12", TYPED, f12),
		PART_SCRIPT("F13", PROMPT, f13), PART_SCRIPT("F14", BUS, f14), {"F15", CHIP, f15, m, FALSE, FALSE}, PART_SCRIPT("F16", TERMINAL, f16),
		{"F17", PROMPT, f17, k, FALSE, FALSE}
	};
	const PartCheck check = {
		.name = "pl011-uart", .state = &pl011_state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits,
		.wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .checks = checks, .each = each, .more = more, .runs = 36, .steps = 300
	};
	return part_check_main(&check, argc, argv);
}
