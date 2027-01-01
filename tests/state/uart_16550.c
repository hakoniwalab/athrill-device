/* docs/design/state/uart-16550.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "uart_flow.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, READ_BYTE, WRITE_BYTE, RX, CTS, TYPE, RESET };
enum { N1 = 1, N2 = 2, N3 = 4, N5 = 8 };
#ifdef BCM7271_UART
static const AthrillDeviceModelOps *const model = &athrill_device_bcm7271_uart_model;
static const std_bool bcm = TRUE;
#else
static const AthrillDeviceModelOps *const model = &athrill_device_am1808_uart_model;
static const std_bool bcm = FALSE;
#endif
enum { RBR = 0, IER = 4, IIR = 8, FCR = 8, LCR = 12, MCR = 16, LSR = 20, MSR = 24, SCR = 28, DLL = 0x20, DLH = 0x24,
	REVID1 = 0x28, POWER = 0x30, MDR = 0x34 };

/* P */
typedef struct {
	std_bool peer, console, dma;
	uint32 uart_hz;
	uint64 machine_hz;
} P;

static P parameters(unsigned config)
{
	if (bcm) {
		return (P){config != 1U, FALSE, FALSE, 96000000U, config == 2U ? 1000000U : 96000000U};
	}
	static const std_bool lines[5][3] = {{1, 0, 1}, {0, 1, 1}, {1, 1, 1}, {0, 0, 1}, {1, 0, 0}};
	static const uint32 clocks[3][2] = {{1843200, 1843200}, {150000000, 300000000}, {132000000, 456000000}};
	const std_bool *l = lines[config % 5U];
	return (P){l[0], l[1], l[2], clocks[config / 5U][0], clocks[config / 5U][1]};
}

/* What was typed into the terminal */
typedef struct {
	unsigned count;
	uint64 clock[64];
	uint8 byte[64];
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
		*byte = q->byte[0];
		q->count--;
		memmove(q->clock, q->clock + 1, sizeof(q->clock) - sizeof(q->clock[0]));
		memmove(q->byte, q->byte + 1, sizeof(q->byte) - 1U);
		if (clock >= since) {
			return TRUE;
		}
	}
	return FALSE;
}

/* The model and what is around it */

typedef struct {
	P p;
	void *uart;
	std_bool restoring;
	uint64 clock;
	Typed typed;
	AthrillDeviceNode node;
	sint32 (*input)(void *, uint8);
	void *receiver;
	UartFlow *flow;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 time_now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.machine_hz; }
static std_bool restoring(void *context) { return world_of(context)->restoring; }

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	(void)line;
	part_output('i', level != 0);
	return 0;
}

static sint32 console_write(void *context, uint32 channel, uint8 byte)
{
	(void)context;
	(void)channel;
	part_output('c', byte);
	return 0;
}

static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *byte)
{
	(void)channel;
	return typed(&world_of(context)->typed, since, byte);
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = 0x1000;
	*size = bcm ? 0x20U : 0x1000U;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)index;
	*value = world_of(context)->p.uart_hz;
	return strcmp(name, "clock-frequency") == 0 ? 0 : -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = world_of(context);
	*data = NULL;
	*size = 0;
	return (strcmp(name, "athrill,console") == 0 && w->p.console) || (strcmp(name, "dmas") == 0 && w->p.dma) ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 1;
	return index == 0U ? 0 : -1;
}

static sint32 peer_byte(void *context, uint8 byte)
{
	(void)context;
	part_output('p', byte);
	return 0;
}

static void peer_bind(void *context, UartFlow *flow) { world_of(context)->flow = flow; }
static void peer_rts(void *context) { part_output('r', world_of(context)->flow->rts != 0); }

static AthrillDeviceUartLine peer_line(void *context)
{
	(void)context;
	return (AthrillDeviceUartLine){0};
}

static sint32 get_peripheral(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const AthrillDeviceUartLineOps peer = {
		{{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(peer), peer_byte}, peer_bind, peer_rts}, peer_line
	};
	if (index != 0U || !world_of(context)->p.peer) {
		return -1;
	}
	*ops = &peer.flow.uart;
	*child = context;
	return 0;
}

static sint32 uart_listen(void *context, sint32 (*input)(void *, uint8), void *receiver)
{
	World *w = world_of(context);
	w->input = input;
	w->receiver = receiver;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*input)(void *, uint8), void *receiver)
{
	(void)channel;
	return uart_listen(context, input, receiver);
}

static sint32 dma_request(void *context, const char *name, std_bool level)
{
	(void)context;
	if (level) {
		part_output('d', name[0] == 't');
	}
	return 0;
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static void *open_world(unsigned config, std_bool restoring_now)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set, .console_write = console_write,
		.console_read = console_read, .restoring = restoring
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32, .get_property = get_property
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_interrupt = get_interrupt, .get_uart_peripheral = get_peripheral,
		.uart_listen = uart_listen, .console_listen = console_listen, .dma_request = dma_request,
		.request_tick = request_tick
	};
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->restoring = restoring_now;
	w->node = (AthrillDeviceNode){ .path = "/uart", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->uart) != 0 || model->connect(w->uart, &connect) != 0 || model->reset(w->uart) != 0) {
		part_fail("the model does not start");
	}
	w->restoring = FALSE;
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

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	w->clock = clock;
	switch (e->op) {
	case TICK:
		model->tick(w->uart, clock, &result);
		return result.next_event_interval;
	case READ:
	case READ_BYTE:
		model->mmio->read(w->uart, 0x1000U + e->a, e->op == READ ? 4 : 1, &value);
		return value;
	case WRITE:
	case WRITE_BYTE:
		model->mmio->write(w->uart, 0x1000U + e->a, e->op == WRITE ? 4 : 1, e->b);
		return 0;
	case RX:
		return (uint64)(int64_t)w->input(w->receiver, (uint8)e->a);
	case CTS:
		w->flow->set_cts(w->flow->controller, (std_bool)e->a);
		return 0;
	case TYPE:
		type(&w->typed, (uint8)e->a, clock);
		return 0;
	default:
		model->reset(w->uart);
		return 0;
	}
}

/* F, line by line */

#define LINES(X) X(A02) X(A03) X(A04) X(W01) X(W02) X(G01) X(G02) \
	X(B01) X(B02) X(B03) X(B05) X(B06) X(B07) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D08) \
	X(P01) X(P02) X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) \
	X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) X(M01) X(M02) X(Z01) X(Z02) \
	X(A01) X(A05) X(B04) X(D07) X(R07) X(V11) X(V12) X(V13) X(V14) X(V15) X(V16)
PART_LINES(LINES);

typedef struct {
	uint8 ier, fcr, lcr, mcr, scr, mdr, shift, delta;
	uint16 divisor, power;
	uint8 rx[32], tx[32];
	unsigned nrx, ntx;
	uint64 tx_due, rx_due, since, next_input;
	std_bool timeout, overrun, thre, cts, rts;
	/* not X */
	P p;
	uint64 clock;
	Typed typed;
	std_bool irq;		/* the level given last. It is worked out from X at the end of each event. */
	unsigned known;
} F;

#define FIFO(f) (((f)->fcr & 1U) != 0U)
#define LOOP(f) (((f)->mcr & 0x10U) != 0U)
#define AFE(f) (((f)->mcr & 0x20U) != 0U)
#define RTS(f) (((f)->mcr & 2U) != 0U)
#define RX_ON(f) (bcm || ((f)->power & 0x2000U) != 0U)
#define TX_ON(f) (bcm || ((f)->power & 0x4000U) != 0U)
#define WLS(f) ((f)->lcr & 3U)
#define DLAB(f) (((f)->lcr & 0x80U) != 0U)

static unsigned depth(const F *f) { return FIFO(f) ? (bcm ? 32U : 16U) : 1U; }
static uint8 mask(const F *f) { return (uint8)(0xffU >> (3U - WLS(f))); }
static std_bool timed(const F *f) { return LOOP(f) || (f->p.peer && !f->p.console); }
static std_bool dma_on(const F *f) { return f->p.dma && (f->fcr & 9U) == 9U; }

static unsigned level(const F *f)
{
	static const unsigned levels[][4] = {{1U, 4U, 8U, 14U}, {1U, 8U, 16U, 30U}};
	return levels[bcm][f->fcr >> 6];
}

static uint64 clocks(const F *f, unsigned half_bits)
{
	uint64 n = (uint64)half_bits * f->divisor * (f->mdr ? 13U : 16U) * f->p.machine_hz;
	return (n + 2ULL * f->p.uart_hz - 1U) / (2ULL * f->p.uart_hz);
}

static unsigned frame_half_bits(const F *f)
{
	unsigned stop = (f->lcr & 4U) == 0U ? 0U : WLS(f) == 0U && !(f->known & N5) ? 1U : 2U;
	return 2U * (7U + WLS(f) + ((f->lcr & 8U) != 0U)) + stop;
}

static uint8 modem(const F *f)
{
	if (LOOP(f)) {
		return (uint8)((f->mcr & 1U) << 5 | (f->mcr & 2U) << 3 | (f->mcr & 4U) << 4 | (f->mcr & 8U) << 4);
	}
	return f->cts ? 0x10 : 0;
}

static unsigned id(const F *f)
{
	return (f->ier & 4U) && f->overrun ? 6U : (f->ier & 1U) && f->nrx >= level(f) ? 4U :
		(f->ier & 1U) && f->timeout ? 12U : (f->ier & 2U) && f->thre ? 2U : (f->ier & 8U) && f->delta ? 0U : 1U;
}

static void irq(F *f)
{
	if ((id(f) != 1U) != f->irq) {
		f->irq = !f->irq;
		part_output('i', f->irq);
	}
}

static uint8 take(uint8 *queue, unsigned *count)
{
	uint8 first = queue[0];
	memmove(queue, queue + 1, --*count);
	return first;
}

static void W(F *f, uint64 t)
{
	L(W01); f->timeout = FALSE;
	L(W02); f->rx_due = FIFO(f) && f->nrx != 0U && f->divisor != 0U ? t + clocks(f, 8U * (8U + WLS(f))) : 0;
}

static void G(F *f)
{
	L(G01);
	std_bool ready = RX_ON(f) && !LOOP(f) &&
		(!AFE(f) || (RTS(f) && f->nrx < level(f) && (f->rts || f->fcr >> 6 == 3U || f->nrx == 0U)));
	if (ready != f->rts) {
		L(G02);
		f->rts = ready;
		if (f->p.peer) {
			part_output('r', ready);
		}
	}
}

static std_bool A(F *f, uint8 b, uint64 t)
{
	if (!RX_ON(f)) {
		L(A01);
		return FALSE;
	}
	if (f->nrx == depth(f)) {
		L(A02);
		f->overrun = TRUE;
		std_bool replace = !FIFO(f) && !(f->known & N1);
		if (replace) {
			f->rx[0] = b & mask(f);
		}
		irq(f);
		return replace;
	}
	L(A03); f->rx[f->nrx++] = b & mask(f);
	L(A04); W(f, t); G(f);
	irq(f);
	if (dma_on(f) && f->nrx == level(f)) {
		L(A05);
		part_output('d', 0);
	}
	return TRUE;
}

static void B(F *f, uint64 t)
{
	for (;;) {
		if (f->tx_due != 0U || f->ntx == 0U || !TX_ON(f) || (AFE(f) && !(modem(f) & 0x10U)) ||
				(timed(f) && f->divisor == 0U)) {
			L(B01);
			return;
		}
		L(B02);
		uint8 c = take(f->tx, &f->ntx) & mask(f);
		if (timed(f)) {
			L(B03);
			f->shift = c;
			f->tx_due = t + clocks(f, frame_half_bits(f));
		} else if (f->p.console) {
			L(B04);
			part_output('c', c);
			if (f->p.peer) {
				part_output('p', c);
			}
		} else {
			L(B05);
		}
		if (f->ntx == 0U) {
			L(B06);
			f->thre = TRUE;
			irq(f);
			if (dma_on(f)) {
				part_output('d', 1);
			}
		}
		if (timed(f) || (f->known & N2)) {
			return;
		}
		L(B07);
	}
}

static void D(F *f, uint64 T)
{
	while (f->tx_due != 0U && f->tx_due <= T) {
		L(D01);
		L(D02);
		uint64 t = f->tx_due;
		f->tx_due = 0;
		if (LOOP(f)) {
			L(D03);
			(void)A(f, f->shift, t);
		} else {
			L(D04);
			if (f->p.peer) {
				part_output('p', f->shift);
			}
		}
		L(D05); B(f, t);
	}
	if (f->rx_due != 0U && f->rx_due <= T) {
		L(D06);
		f->rx_due = 0;
		f->timeout = TRUE;
		irq(f);
		if (dma_on(f)) {
			part_output('d', 0);
		}
	}
}

static uint64 next_clock(const F *f, uint64 clock)
{
	uint64 next = PART_NO_CLOCK;
	const uint64 all[] = {f->tx_due, f->rx_due, f->p.console ? f->next_input : 0U};
	for (size_t i = 0; i < PART_COUNT(all); i++) {
		if (all[i] > clock && all[i] < next) {
			next = all[i];
		}
	}
	return next;
}

static uint64 due(const void *context)
{
	const F *f = context;
	if (f->tx_due != 0U && (f->rx_due == 0U || f->tx_due < f->rx_due)) {
		return f->tx_due;
	}
	return f->rx_due != 0U ? f->rx_due : PART_NO_CLOCK;
}

static uint64 tick(F *f, uint64 T)
{
	uint8 b;
	D(f, T);
	if (f->p.console && RX_ON(f) && !LOOP(f) && f->nrx < depth(f) && T >= f->next_input &&
			typed(&f->typed, f->since, &b)) {
		L(D07);
		(void)A(f, b, T);
		f->next_input = T + clocks(f, frame_half_bits(f));
	}
	L(D08);
	uint64 next = next_clock(f, T);
	return next == PART_NO_CLOCK ? next : next - T;
}

static void M(F *f, uint8 old)
{
	L(M01);
	unsigned now = modem(f), changed = (now ^ old) >> 4;
	if (AFE(f)) {
		changed &= ~1U;
	}
	if (now & 0x40U) {
		changed &= ~4U;
	}
	L(M02); f->delta |= (uint8)changed;
}

static uint32 read_register(F *f, unsigned r, uint64 T)
{
	uint32 v = 0;
	if (r == DLL || (r == RBR && DLAB(f))) {
		L(R02);
		v = f->divisor & 0xffU;
	} else if (r == DLH || (r == IER && DLAB(f))) {
		L(R02);
		v = f->divisor >> 8;
	} else if (r == RBR) {
		L(R01);
		if (f->nrx != 0U) {
			v = take(f->rx, &f->nrx);
			W(f, T);
			G(f);
		}
	} else if (r == IIR) {
		L(R03);
		v = id(f) | (FIFO(f) ? 0xc0U : 0U);
		if (id(f) == 2U) {
			f->thre = FALSE;
		}
	} else if (r == LSR) {
		L(R04);
		v = (f->nrx != 0U) | (f->overrun ? 2U : 0U) | (f->ntx != 0U ? 0U : f->tx_due != 0U ? 0x20U : 0x60U);
		f->overrun = FALSE;
	} else if (r == MSR) {
		L(R05);
		v = modem(f) | f->delta;
		f->delta = 0;
	} else if (r == IER || r == LCR || r == MCR || r == SCR || r == POWER || r == MDR) {
		L(R06);
		v = r == IER ? f->ier : r == LCR ? f->lcr : r == MCR ? f->mcr : r == SCR ? f->scr : r == POWER ? f->power : f->mdr;
	} else {
		L(R07);
		v = r == REVID1 ? 0x11020002U : 0U;
	}
	irq(f);
	return v;
}

static void empty_receiver(F *f)
{
	f->nrx = 0;
	f->overrun = f->timeout = FALSE;
	f->rx_due = 0;
}

static void write_register(F *f, unsigned r, uint32 v, uint32 bytes, uint64 T)
{
	uint8 b = (uint8)v;
	if (r == DLL || r == DLH || (r <= IER && DLAB(f))) {
		L(V02);
		f->divisor = r == DLL || r == RBR ? (uint16)((f->divisor & 0xff00U) | b) : (uint16)((f->divisor & 0xffU) | b << 8);
		W(f, T);
	} else if (r == RBR) {
		L(V01);
		if (TX_ON(f) && f->ntx < depth(f)) {
			f->tx[f->ntx++] = b;
			f->thre = FALSE;
		}
	} else if (r == IER) {
		if ((b & 2U) && !(f->ier & 2U) && f->ntx == 0U) {
			L(V03);
			f->thre = TRUE;
		}
		L(V04); f->ier = b & 15U;
	} else if (r == FCR) {
		std_bool old = FIFO(f);
		L(V05); f->fcr = (b & 1U) ? b & 0xc9U : 0U;
		std_bool changed = old != FIFO(f), obeys = FIFO(f) || (f->known & N3);
		if (changed || (obeys && (b & 2U))) {
			L(V06);
			empty_receiver(f);
		}
		if ((changed || (obeys && (b & 4U))) && f->ntx != 0U) {
			L(V07);
			f->ntx = 0;
			f->thre = TRUE;
		}
	} else if (r == LCR) {
		L(V08); f->lcr = b;
	} else if (r == MCR) {
		L(V09);
		uint8 old = modem(f);
		f->mcr = b & (bcm ? 0x3fU : 0x3eU);
		M(f, old);
	} else if (r == SCR) {
		L(V10); f->scr = b;
	} else if (r == POWER) {
		std_bool rx = RX_ON(f), tx = TX_ON(f);
		L(V11); f->power = (uint16)(((f->power & ~bytes) | (v & bytes)) & 0x6001U);
		if (!RX_ON(f)) {
			L(V12);
			empty_receiver(f);
		} else if (!rx) {
			L(V13);
			f->since = f->next_input = T;
		}
		if (!TX_ON(f)) {
			L(V14);
			f->ntx = 0;
			f->tx_due = 0;
			f->thre = FALSE;
		} else if (!tx) {
			L(V15);
			f->thre = TRUE;
			if (dma_on(f)) {
				part_output('d', 1);
			}
		}
	} else if (r == MDR) {
		L(V16);
		f->mdr = b & 1U;
		W(f, T);
	}
	G(f);
	B(f, T);
	irq(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	unsigned r = (unsigned)e->a & ~3U, shift = ((unsigned)e->a & 3U) * 8U;
	std_bool wide = r == REVID1 || r == POWER;
	f->clock = T;
	f->known = known;
	switch (e->op) {
	case TICK:
		return tick(f, T);
	case READ:
		D(f, T);
		return read_register(f, r, T);
	case READ_BYTE:
		D(f, T);
		return shift != 0U && !wide ? 0U : (read_register(f, r, T) >> shift) & 0xffU;
	case WRITE:
		D(f, T);
		write_register(f, r, (uint32)e->b, 0xffffffffU, T);
		return 0;
	case WRITE_BYTE:
		D(f, T);
		if (shift == 0U || wide) {
			write_register(f, r, (uint32)(e->b & 0xffU) << shift, 0xffU << shift, T);
		}
		return 0;
	case RX:
		L(P01);
		return LOOP(f) || !A(f, (uint8)e->a, T) ? (uint64)-1 : 0U;
	case CTS: {
		L(P02);
		uint8 old = modem(f);
		f->cts = (std_bool)e->a;
		M(f, old);
		B(f, T);
		irq(f);
		return 0;
	}
	case TYPE:
		type(&f->typed, (uint8)e->a, T);
		return 0;
	default: {
		F fresh = { .divisor = f->divisor, .rts = f->rts, .p = f->p, .typed = f->typed, .known = known };
		L(Z01);
		L(Z02); *f = fresh;
		G(f);
		part_output('i', 0);
		return 0;
	}
	}
}

static void start(void *context, unsigned config)
{
	*(F *)context = (F){ .p = parameters(config), .rts = bcm };
}

/* The registers of what was saved, as F has them */
static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define V(name) part_value(saved, name)
	F s = *(const F *)context;
	s.fcr = (uint8)V("fcr");
	s.mcr = (uint8)V("mcr");
	if (!bcm) {
		s.power = (uint32)V("power");
	}
	s.nrx = (unsigned)V("rx.count");
	s.ntx = (unsigned)V("tx.count");
	s.divisor = (uint16)V("divisor");
	s.timeout = V("timeout") != 0U;
	s.overrun = V("overrun") != 0U;
	s.thre = V("empty_interrupt") != 0U;
	s.ier = (uint8)V("ier");
	s.rts = V("rts") != 0U;
	uint64 tx_due = V("tx_due"), rx_due = V("rx_due");
	const F *f = &s;
	PART_CHECK(!(s.fcr & 0x36U) && !(s.mcr & ~(bcm ? 0x3fU : 0x3eU)), "range");
	PART_CHECK(f->nrx <= depth(f) && f->ntx <= depth(f), "C01");
	PART_CHECK(tx_due == 0U || TX_ON(f), "C02");
	PART_CHECK(rx_due == 0U || (FIFO(f) && f->nrx != 0U && f->divisor != 0U && !f->timeout), "C03");
	PART_CHECK(!f->timeout || (FIFO(f) && f->nrx != 0U), "C04");
	PART_CHECK(RX_ON(f) || (f->nrx == 0U && !f->overrun), "C05");
	PART_CHECK(TX_ON(f) || f->ntx == 0U, "C05");
	std_bool ready = RX_ON(f) && !LOOP(f) &&
		(!AFE(f) || (RTS(f) && f->nrx < level(f) && (f->rts || f->fcr >> 6 == 3U || f->nrx == 0U)));
	PART_CHECK(ready == f->rts, "C06");
	PART_CHECK((tx_due == 0U || tx_due >= T) && (rx_due == 0U || rx_due >= T), "C07");
	PART_CHECK(!RX_ON(f) || V("since") <= T, "C08");
	PART_CHECK(V("irq_level") == (id(f) != 1U), "worked out");
	PART_CHECK((V("msr") & 0xf0U) == modem((const F *)context), "worked out");
#undef V
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	if (!bcm) {
		part_x(to, "power", f->power);
		part_x(to, "mdr", f->mdr);
	}
	part_x(to, "tx_due", f->tx_due);
	part_x(to, "rx_due", f->rx_due);
	/* C08. Without a console nobody looks at the two. */
	if (bcm || (f->p.console && RX_ON(f))) {
		part_x(to, "since", f->since);
	} else {
		part_x_any(to, "since");
	}
	if (bcm || f->p.console) {
		part_x(to, "next_input", f->next_input);
	} else {
		part_x_any(to, "next_input");
	}
	part_x(to, "cts", f->cts);
	part_x(to, "irq_level", id(f) != 1U);
	part_x(to, "empty_interrupt", f->thre);
	part_x(to, "timeout", f->timeout);
	part_x(to, "overrun", f->overrun);
	part_x(to, "ier", f->ier);
	part_x(to, "fcr", f->fcr);
	part_x(to, "lcr", f->lcr);
	part_x(to, "mcr", f->mcr);
	part_x(to, "msr", modem(f) | f->delta);
	part_x(to, "scratch", f->scr);
	if (f->tx_due != 0U) {
		part_x(to, "shift", f->shift);
	} else {
		part_x_any(to, "shift");	/* C02 */
	}
	part_x(to, "divisor", f->divisor);
	part_x(to, "rts", f->rts);
	part_x(to, "rx.count", f->nrx);
	part_x(to, "tx.count", f->ntx);
	for (unsigned i = 0; i < f->nrx; i++) {
		part_x(to, "rx.bytes", f->rx[i]);
	}
	for (unsigned i = 0; i < f->ntx; i++) {
		part_x(to, "tx.bytes", f->tx[i]);
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned reads[] = {RBR, RBR, IER, IIR, IIR, LCR, MCR, LSR, LSR, MSR, SCR, DLL, DLH, REVID1, 0x2c, POWER, MDR};
	static const unsigned writes[] = {RBR, RBR, RBR, RBR, RBR, RBR, RBR, RBR, IER, IER, FCR, LCR, MCR, MCR, SCR, DLL, DLH,
		POWER, MDR};
	static const unsigned fifo[] = {0xc9, 0x49, 0x89, 0x09, 0x4f}, format[] = {3, 3, 0x83}, control[] = {0, 0x10, 0x20, 0x22, 0x22},
		power[] = {0x6001, 0x6001, 0x6001, 0x6001, 0x6001, 0x6001, 0x6001, 0x6001, 0, 0x2000, 0x4000};
	const F *f = context;
	uint32 kind = part_random(random, 1000), any = part_random(random, 256);
	if (kind < 300U) {
		return (PartEvent){TICK, 0, 0};
	} else if (kind < 500U) {
		unsigned count = bcm ? 11U : PART_COUNT(reads);
		return (PartEvent){READ, reads[part_random(random, count)], 0};
	} else if (kind < 600U) {
		return f->p.peer || f->p.console ? (PartEvent){RX, any, 0} : (PartEvent){TICK, 0, 0};
	} else if (kind < 650U) {
		return f->p.peer ? (PartEvent){CTS, any & 1U, 0} : (PartEvent){TICK, 0, 0};
	} else if (kind < 700U) {
		return f->p.console ? (PartEvent){TYPE, any, 0} : (PartEvent){TICK, 0, 0};
	} else if (kind < 702U) {
		return (PartEvent){RESET, 0, 0};
	} else if (kind < 712U) {
		return (PartEvent){READ_BYTE, part_random(random, bcm ? 0x20U : 0x38U), 0};
	} else if (kind < 722U) {
		/* Not the divisor's high half, or nothing ends in a run */
		unsigned a = part_random(random, bcm ? 0x20U : 0x38U);
		return a / 4U == DLH / 4U || (a < 8U && DLAB(f)) ? (PartEvent){TICK, 0, 0} : (PartEvent){WRITE_BYTE, a, any};
	}
	unsigned count = bcm ? 15U : PART_COUNT(writes);
	unsigned r = writes[part_random(random, count)];
	std_bool random_value = part_random(random, 4) == 0U;
	uint32 v = any;
	if (r == FCR && !random_value) {
		v = PART_PICK(random, fifo);
	} else if (r == LCR && !random_value) {
		v = PART_PICK(random, format);
	} else if (r == MCR && !random_value) {
		v = PART_PICK(random, control);
	} else if (r == DLL || (r == RBR && DLAB(f))) {
		v = 1U + any % 3U;
	} else if (r == DLH || (r == IER && DLAB(f))) {
		v = 0;
	} else if (r == POWER) {
		v = PART_PICK(random, power);
	}
	return (PartEvent){WRITE, r, v};
}

/* F01 to F17 of the specification. A bit has 32 clocks, a character 8N1 320 and the timeout 1408. */

#define W_(wait, r, v, out) {wait, {WRITE, r, v}, 0, out}
#define R_(wait, r, v) {wait, {READ, r, 0}, v, NULL}
#define T_(wait, out) {wait, {TICK, 0, 0}, PART_ANY, out}
#define X_(wait, b, v, out) {wait, {RX, b, 0}, v, out}
#define FORMAT W_(0, LCR, 0x83, ""), W_(0, RBR, 2, ""), W_(0, IER, 0, ""), W_(0, LCR, 3, "")
#ifdef BCM7271_UART
#define PEER FORMAT
#else
#define PEER W_(0, POWER, 0x6001, "r1"), W_(0, DLL, 2, ""), W_(0, LCR, 3, "")
#endif
#define NO_PEER W_(0, POWER, 0x6001, ""), W_(0, DLL, 2, ""), W_(0, LCR, 3, "")

static const PartStep f01[] = {PEER, W_(0, RBR, 'A', ""), W_(0, RBR, 'B', ""), R_(0, LSR, 0), T_(320, "p65"),
	R_(0, LSR, 0x20), T_(319, ""), T_(1, "p66"), R_(0, LSR, 0x60)};
static const PartStep f02[] = {PEER, W_(0, IER, 2, "i1"), R_(0, IIR, 2), R_(0, IIR, 1), W_(0, RBR, 'A', "i1"), R_(0, IIR, 2)};
static const PartStep f03[] = {PEER, W_(0, IER, 1, ""), W_(0, FCR, 0x09, ""), X_(0, 1, 0, "i1 d0"), {0, {READ, RBR, 0}, 1, "i0"},
	W_(0, FCR, 0x49, ""), X_(0, 1, 0, ""), X_(0, 2, 0, ""), X_(0, 3, 0, ""), X_(0, 4, 0, "i1 d0"), X_(0, 5, 0, ""),
	{0, {READ, RBR, 0}, 1, ""}, {0, {READ, RBR, 0}, 2, "i0"}};
static const PartStep f04[] = {PEER, W_(0, IER, 1, ""), W_(0, FCR, 0x49, ""), X_(0, 1, 0, ""), X_(0, 2, 0, ""), T_(1407, ""),
	T_(1, "i1 d0"), {0, {READ, RBR, 0}, 1, "i0"}, T_(1407, ""), T_(1, "i1 d0")};
static const PartStep f05[] = {PEER, W_(0, FCR, 1, ""), X_(0, 1, 0, ""), X_(0, 2, 0, ""), X_(0, 3, 0, ""), X_(0, 4, 0, ""),
	X_(0, 5, 0, ""), X_(0, 6, 0, ""), X_(0, 7, 0, ""), X_(0, 8, 0, ""), X_(0, 9, 0, ""), X_(0, 10, 0, ""), X_(0, 11, 0, ""),
	X_(0, 12, 0, ""), X_(0, 13, 0, ""), X_(0, 14, 0, ""), X_(0, 15, 0, ""), X_(0, 16, 0, ""), X_(0, 17, -1, ""),
	R_(0, LSR, 0x63), R_(0, LSR, 0x61), R_(0, RBR, 1), W_(0, FCR, 0, ""), X_(0, 21, 0, ""), X_(0, 22, 0, ""),
	R_(0, RBR, 22), R_(0, LSR, 0x62), X_(0, 23, 0, ""), W_(0, POWER, 0x4001, "r0"), R_(0, RBR, 0), X_(0, 1, -1, "")};
static const PartStep f06[] = {PEER, W_(0, IER, 15, "i1"), {0, {CTS, 1, 0}, 0, ""}, X_(0, 1, 0, ""), X_(0, 2, PART_ANY, ""),
	R_(0, IIR, 6), R_(0, LSR, 0x63), R_(0, IIR, 4), R_(0, RBR, 2), R_(0, IIR, 2), R_(0, IIR, 0),
	{0, {READ, MSR, 0}, 0x11, "i0"}, R_(0, IIR, 1)};
static const PartStep f07[] = {PEER, W_(0, MCR, 0x22, ""), W_(0, FCR, 0x41, ""), X_(0, 1, 0, ""), X_(0, 2, 0, ""), X_(0, 3, 0, ""),
	X_(0, 4, 0, "r0"), {0, {READ, RBR, 0}, 1, ""}, {0, {READ, RBR, 0}, 2, ""}, {0, {READ, RBR, 0}, 3, ""},
	{0, {READ, RBR, 0}, 4, "r1"}, W_(0, FCR, 0xc1, ""), X_(0, 1, 0, ""), X_(0, 2, 0, ""), X_(0, 3, 0, ""), X_(0, 4, 0, ""),
	X_(0, 5, 0, ""), X_(0, 6, 0, ""), X_(0, 7, 0, ""), X_(0, 8, 0, ""), X_(0, 9, 0, ""), X_(0, 10, 0, ""), X_(0, 11, 0, ""),
	X_(0, 12, 0, ""), X_(0, 13, 0, ""), X_(0, 14, 0, "r0"), {0, {READ, RBR, 0}, 1, "r1"}};
static const PartStep f08[] = {PEER, W_(0, MCR, 0x20, "r0"), W_(0, RBR, 'A', ""), T_(1000, ""), R_(0, LSR, 0),
	{0, {CTS, 1, 0}, 0, ""}, R_(0, LSR, 0x20), R_(0, MSR, 0x10), T_(320, "p65")};
static const PartStep f09[] = {PEER, W_(0, MCR, 0x10, "r0"), W_(0, LCR, 0, ""), W_(0, RBR, 0xff, ""), T_(223, ""),
	R_(0, LSR, 0x20), R_(1, LSR, 0x61), R_(0, RBR, 0x1f)};
static const PartStep f10[] = {PEER, W_(0, IER, 1, ""), W_(0, FCR, 0x41, ""), X_(0, 1, 0, ""), W_(100, DLL, 2, ""),
	{1308, {TICK, 0, 0}, 100, ""}, T_(100, "i1"), R_(0, RBR, 1), X_(0, 2, 0, ""), W_(200, MDR, 1, ""), T_(1143, ""), T_(1, "i1")};
static const PartStep f11[] = {PEER, W_(0, FCR, 1, ""), W_(0, IER, 2, "i1"), W_(0, RBR, 'A', ""), W_(0, RBR, 'B', "i0"),
	X_(0, 1, 0, ""), W_(0, FCR, 0, "i1"), R_(0, LSR, 0x20), T_(320, "p65"), T_(320, ""), X_(0, 2, 0, ""), W_(0, FCR, 6, ""),
	R_(0, RBR, 2)};
static const PartStep f12[] = {PEER, W_(0, FCR, 9, ""), W_(0, RBR, 'A', "d1"), W_(100, POWER, 0x2001, ""), T_(220, ""),
	T_(1000, ""), W_(0, POWER, 0x6001, "d1"), R_(0, LSR, 0x60)};
static const PartStep f13[] = {{0, {TYPE, 'x', 0}, 0, ""}, W_(10, POWER, 0x6001, ""), W_(0, DLL, 2, ""), W_(0, LCR, 3, ""),
	W_(0, FCR, 1, ""), {10, {TYPE, 'y', 0}, 0, ""}, {0, {TYPE, 'z', 0}, 0, ""}, T_(0, ""), R_(0, RBR, 'y'), T_(319, ""),
	R_(0, LSR, 0x60), T_(1, ""), R_(0, RBR, 'z')};
static const PartStep f14[] = {NO_PEER, W_(0, RBR, 'x', "c120"), W_(0, FCR, 1, ""), W_(0, MCR, 0x10, ""), W_(0, RBR, 'A', ""),
	W_(0, RBR, 'B', ""), W_(0, RBR, 'C', ""), W_(0, RBR, 'D', ""), W_(0, MCR, 0, ""), T_(320, "c66 c67 c68")};
static const PartStep f14_alone[] = {NO_PEER, W_(0, RBR, 'x', ""), R_(0, LSR, 0x60)};
static const PartStep f15[] = {PEER, W_(0, IER, 0xffffffff, "i1"), R_(0, IER, 15), W_(0, MCR, 0xffffffff, "r0"), R_(0, MCR, 0x3e),
	R_(0, MSR, 0xd8), R_(0, MSR, 0xd0), W_(0, SCR, 0xffffffff, ""), R_(0, SCR, 0xff), W_(0, POWER, 0xffffffff, ""),
	R_(0, POWER, 0x6001), {0, {READ_BYTE, POWER + 1, 0}, 0x60, NULL}, {0, {READ_BYTE, POWER + 2, 0}, 0, NULL},
	{0, {WRITE_BYTE, POWER, 0}, 0, NULL}, R_(0, POWER, 0x6000), {0, {READ_BYTE, REVID1 + 3, 0}, 0x11, NULL},
	R_(0, REVID1, 0x11020002), W_(0, MDR, 0xffffffff, ""), R_(0, MDR, 1), W_(0, LCR, 0xffffffff, ""), R_(0, LCR, 0xff),
	W_(0, IER, 0x12, ""), R_(0, DLH, 0x12), R_(0, RBR, 2), {0, {READ_BYTE, LCR + 1, 0}, 0, NULL}, R_(0, 0x2c, 0)};
static const PartStep f16[] = {PEER, W_(0, RBR, 'A', ""), W_(0, RBR, 'B', ""), {100, {RESET, 0, 0}, 0, "r0 i0"}, R_(0, LSR, 0x60),
	T_(1000, ""), R_(0, DLL, 2), R_(0, LCR, 0), R_(0, POWER, 0)};
static const PartStep f17[] = {PEER, W_(0, IER, 1, ""), W_(0, FCR, 0x41, ""), X_(0, 1, 0, ""), X_(1408, 2, 0, ""), T_(0, ""),
	T_(1407, ""), T_(1, "i1"), W_(0, MCR, 0x10, "r0"), X_(0, 3, -1, "")};
/* The order of an overdue character and an overdue timeout: the runtime comes late */
static const PartStep late[] = {PEER, W_(0, MCR, 0x10, "r0"), W_(0, IER, 1, ""), W_(0, FCR, 0x41, ""), W_(0, RBR, 1, ""),
	T_(320, ""), W_(1300, RBR, 2, ""), T_(400, ""), T_(1328, "i1")};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03), PART_SCRIPT("F04", 0, f04),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08),
	PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10), PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", 0, f12),
	PART_SCRIPT("F13", 1, f13), PART_SCRIPT("F14", 1, f14), PART_SCRIPT("F14, no line", 3, f14_alone),
	PART_SCRIPT("F15", 0, f15), PART_SCRIPT("F16", 0, f16), PART_SCRIPT("F17", 0, f17), PART_SCRIPT("D01", 0, late)
};

/* Fill both FIFOs after moving their heads. The shifter holds one more byte. */
#define PAIR(n) X_(0, n, 0, ""), W_(0, RBR, n, "")
#define EIGHT(n) PAIR(n), PAIR(n+1), PAIR(n+2), PAIR(n+3), PAIR(n+4), PAIR(n+5), PAIR(n+6), PAIR(n+7)
static const PartStep full[] = {
	FORMAT, W_(0, FCR, 0xc1, ""), W_(0, IER, 5, ""), W_(0, RBR, 'A', ""), X_(0, 1, 0, ""),
	R_(0, RBR, 1), T_(320, "p65"), W_(0, RBR, 'B', ""), EIGHT(1), EIGHT(9), EIGHT(17),
	PAIR(25), PAIR(26), PAIR(27), PAIR(28), PAIR(29), X_(0, 30, 0, "i1"), W_(0, RBR, 30, ""),
	PAIR(31), PAIR(32), X_(0, 33, -1, ""), W_(0, RBR, 33, ""), R_(0, IIR, 0xc6), R_(0, LSR, 3),
	T_(319, ""), T_(1, "p66"), T_(320, "p1"), R_(0, RBR, 1), R_(0, RBR, 2),
	{0, {READ, RBR, 0}, 3, "i0"}, T_(1408, NULL), R_(0, IIR, 0xcc)
};
static const PartStep flow[] = {
	FORMAT, W_(0, MCR, 0x22, ""), W_(0, FCR, 0x41, ""), PAIR(1), PAIR(2), PAIR(3), PAIR(4),
	PAIR(5), PAIR(6), PAIR(7), X_(0, 8, 0, "r0"), W_(0, RBR, 8, ""),
	R_(0, RBR, 1), R_(0, RBR, 2), R_(0, RBR, 3), R_(0, RBR, 4), R_(0, RBR, 5), R_(0, RBR, 6),
	R_(0, RBR, 7), {0, {READ, RBR, 0}, 8, "r1"}, {0, {CTS, 1, 0}, 0, ""}, T_(160, ""),
	{0, {CTS, 0, 0}, 0, ""}, T_(160, "p1"), T_(320, ""), {0, {CTS, 1, 0}, 0, ""}, T_(320, "p2")
};
static const PartStep registers[] = {
	FORMAT, W_(0, MCR, 0x1f, "r0"), R_(0, MSR, 0xfb), R_(0, MCR, 0x1f), W_(0, SCR, 0xff, ""),
	R_(0, SCR, 0xff), W_(0, MCR, 0, "r1"), X_(0, 1, 0, ""), X_(0, 2, 0, ""), R_(0, RBR, 2),
	W_(0, FCR, 1, ""), W_(0, RBR, 'A', ""), W_(0, RBR, 'B', ""), W_(0, FCR, 0, ""),
	X_(0, 1, 0, ""), W_(0, FCR, 6, ""), R_(0, RBR, 1), T_(320, "p65"),
	W_(0, LCR, 4, ""), W_(0, RBR, 1, ""), T_(239, ""), T_(1, "p1"), T_(16, ""),
	W_(0, FCR, 1, ""), X_(0, 1, 0, ""), W_(0, LCR, 0x83, ""), W_(0, RBR, 1, ""), W_(0, IER, 0, ""),
	R_(0, RBR, 1), R_(0, IER, 0),
	{0, {RESET, 0, 0}, 0, "i0"}
};
static const PartStep alone[] = {
	FORMAT, W_(0, MCR, 0x10, ""), W_(0, FCR, 1, ""), W_(0, RBR, 'A', ""), W_(0, RBR, 'B', ""),
	W_(0, RBR, 'C', ""), W_(0, MCR, 0, ""), T_(320, ""), R_(0, LSR, 0x60)
};
static const PartStep loop[] = {
	FORMAT, W_(0, FCR, 0x41, ""), W_(0, MCR, 0x10, "r0"), W_(0, RBR, 'A', ""), W_(0, RBR, 'B', ""),
	W_(0, RBR, 'C', ""), T_(320, ""), W_(160, LCR, 3, ""), T_(159, ""), T_(1, ""), T_(320, ""),
	T_(1407, ""), T_(1, "")
};
static const PartScript bcm_scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F08", 0, f08),
	PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F17", 0, f17),
	PART_SCRIPT("D01", 0, late), PART_SCRIPT("full", 0, full), PART_SCRIPT("flow", 0, flow),
	PART_SCRIPT("registers", 0, registers), PART_SCRIPT("alone", 1, alone), PART_SCRIPT("loop", 0, loop)
};

/* S01 to S11 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, LOOP(f) && f->tx_due && f->ntx == 1U && f->nrx == 1U && f->rx_due)
AT(s02_tx, f->tx_due == T + 1U)
AT(s02_rx, f->rx_due == T + 1U)
AT(s03, f->timeout && id(f) == 12U)
AT(s04_waits, (f->ier & 2U) && f->thre)
AT(s04_read, (f->ier & 2U) && !f->thre && f->ntx == 0U && TX_ON(f))
AT(s05_off, AFE(f) && RTS(f) && RX_ON(f) && !LOOP(f) && f->fcr >> 6 == 1U && f->nrx == 2U && !f->rts)
AT(s05_on, AFE(f) && RTS(f) && f->fcr >> 6 == 1U && f->nrx == 2U && f->rts)
AT(s06, last->op == WRITE && last->a == (bcm ? RBR : DLL) && f->rx_due && (!bcm || DLAB(f)))
AT(s07, f->p.console && RX_ON(f) && f->next_input > T && f->typed.count)
AT(s08, f->overrun && f->delta)
AT(s09, AFE(f) && !(modem(f) & 0x10U) && f->ntx == 3U)
AT(s10, dma_on(f) && f->nrx == level(f) && f->rx_due)
AT(s11, last->op == WRITE && (last->a == LCR || last->a == MCR) && f->tx_due > T)
AT(full_fifos, f->nrx == 32U && f->ntx == 32U && f->tx_due > T && f->rx_due > T)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02, transmitter", s02_tx}, {"S02, timeout", s02_rx}, {"S03", s03}, {"S04, waiting", s04_waits},
	{"S04, read", s04_read}, {"S05, off", s05_off}, {"S05, on", s05_on}, {"S06", s06}, {"S08", s08},
	{"S09", s09}, {"S11", s11}, {"S07", s07}, {"S10", s10}
};
static const PartMoment bcm_moments[] = {
	{"S01", s01}, {"S02, transmitter", s02_tx}, {"S02, timeout", s02_rx}, {"S03", s03}, {"S04, waiting", s04_waits},
	{"S04, read", s04_read}, {"S05, off", s05_off}, {"S05, on", s05_on}, {"S06", s06}, {"S08", s08},
	{"S09", s09}, {"S11", s11}, {"full FIFOs", full_fifos}
};

static const PartKnown known[] = {
	{"N1", "hakoniwalab/athrill-device#272"}, {"N2", "hakoniwalab/athrill-device#272"},
	{"N3", "hakoniwalab/athrill-device#272"}, {"N5", "hakoniwalab/athrill-device#272"}
};

/* What the conditions have to see */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(no_transmitter, !TX_ON(f))
WHEN(nothing_received, f->nrx == 0U)
WHEN(no_receiver, !RX_ON(f))
WHEN(sending_late, f->tx_due > 1U && RX_ON(f) && f->clock > 1U)
WHEN(flow_off, LOOP(f))
WHEN(no_interrupt, id(f) == 1U)
WHEN(no_loop, !LOOP(f))
WHEN(always, f != NULL)

static const PartBad bad[] = {
	{"C01", "rx.count", 17, always},
	{"C02", "tx_due", UINT64_MAX, no_transmitter},
	{"C03", "rx_due", UINT64_MAX, nothing_received},
	{"C04", "timeout", 1, nothing_received},
	{"C05", "overrun", 1, no_receiver},
	{"C06", "rts", 1, no_receiver},
	{"C07", "tx_due", 1, sending_late},
	{"range", "fcr", 2, always},
	{"range", "mcr", 1, always},
	{"worked out", "irq_level", 1, no_interrupt},
	{"worked out", "msr", 0x80, no_loop}
};
static const PartBad bcm_bad[] = {
	{"C01", "rx.count", 33, always},
	{"C03", "rx_due", UINT64_MAX, nothing_received},
	{"C04", "timeout", 1, nothing_received},
	{"C06", "rts", 1, flow_off},
	{"C07", "tx_due", 1, sending_late},
	{"range", "fcr", 2, always},
	{"range", "mcr", 0x40, always},
	{"worked out", "irq_level", 1, no_interrupt},
	{"worked out", "msr", 0x80, no_loop}
};

#define NO_HARM "no harm: only the known bits are used. It could go"
static const PartNeedless needless[] = {
	{"limit power", NO_HARM}, {"limit mdr", NO_HARM}, {"limit ier", NO_HARM}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 5, 16, 160, 320, 700};
	static const PartStep begin[] = {W_(0, POWER, 0x6001, NULL), W_(0, DLL, 1, NULL), W_(0, LCR, 3, NULL)};
	static const PartStep bcm_begin[] = {FORMAT};
	/* The shared state includes the two console clocks, both zero on BCM7271. */
	static const char *const bcm_checks[] = {"since", "next_input", NULL};
	PartCheck check = {
		.name = "uart-16550", .configs = 15, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless)
	};
	if (bcm) {
		check.configs = 3U;
		check.line_count = LINE_A01;
		check.begin = bcm_begin;
		check.begin_count = PART_COUNT(bcm_begin);
		check.scripts = bcm_scripts;
		check.script_count = PART_COUNT(bcm_scripts);
		check.moments = bcm_moments;
		check.moment_count = PART_COUNT(bcm_moments);
		check.bad = bcm_bad;
		check.bad_count = PART_COUNT(bcm_bad);
		check.checks = bcm_checks;
		check.needless = &needless[2];
		check.needless_count = 1U;
	}
	check.state = model->state;
	return part_check_main(&check, argc, argv);
}
