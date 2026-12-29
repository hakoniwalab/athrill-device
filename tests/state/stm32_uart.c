/* docs/design/state/stm32-uart.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The model's files are in memory, its warnings are outputs, and a host link is a queue of this test. */
typedef struct Paper {
	char path[4];		/* first: fopen gets it */
	std_bool written;	/* the output file */
	uint8 data[8];
	unsigned size;
	long at;
} Paper;

static Paper *paper_open(const char *path, const char *mode)
{
	Paper *p = (Paper *)(uintptr_t)path;
	p->at = 0;
	p->written = mode[0] == 'w';
	return p;
}

static int paper_get(Paper *p) { return p->at >= 0 && p->at < (long)p->size ? p->data[p->at++] : EOF; }

static int paper_put(int byte, Paper *p)
{
	(void)p;
	part_output('f', (uint8)byte);
	return byte;
}

static int paper_seek(Paper *p, long at, int from)
{
	(void)from;
	p->at = at < 0 ? p->at : at;
	return at < 0 ? -1 : 0;
}

static int warning(void *stream, const char *format, ...)
{
	(void)stream;
	part_output('w', strstr(format, "overrun") != NULL ? 2U : 1U);
	return 0;
}

static int silent(const char *format, ...)
{
	(void)format;
	return 0;
}

#define FILE Paper
#define fopen paper_open
#define fclose(p) ((void)(p))
#define fgetc paper_get
#define fputc paper_put
#define ftell(p) ((p)->at)
#define fseek paper_seek
#define rewind(p) ((p)->at = 0)
#define clearerr(p) ((void)(p))
#define fprintf warning
#define printf silent
#define stm32_uart_tcp_open link_tcp_open
#define stm32_uart_tcp_close link_tcp_close
#define stm32_uart_tcp_transmit link_tcp_transmit
#define stm32_uart_tcp_poll link_tcp_poll
#define stm32_uart_udp_open link_udp_open
#define stm32_uart_udp_close link_udp_close
#define stm32_uart_udp_transmit link_udp_transmit
#define stm32_uart_udp_poll link_udp_poll
#include "../../src/models/stm32_uart.c"
#undef FILE
#undef fprintf
#undef printf

enum { TICK, RESET, READ, READ_NULL, WRITE, HANDLER, DMA, SEND, DEBUG, KEY, APPEND, ARRIVE, LINK };
enum { CHIP, CHIP_H7, PEER, BUS_H7, BUS, TERMINAL, INSTANT, OLD, TCP, UDP, CONFIG_COUNT };
enum { NO_LINK, TCP_LINK, UDP_LINK };
enum { RATE = 40000000, QUEUE = 1024, DEPTH = 16, LINK_ROOM = 8 };

typedef struct {
	uint32 base, d;
	const char *number;
	std_bool h7, usart, child, peer, bus, con, term, file, output, instant, dma;
	uint32 delay_ms;
	int link;
} Parameters;
static const Parameters parameters[CONFIG_COUNT] = {
	[CHIP] = {.base = 0x40004800, .d = 4, .usart = TRUE, .child = TRUE, .dma = TRUE},
	[CHIP_H7] = {.base = 0x40004800, .d = 4, .h7 = TRUE, .usart = TRUE, .child = TRUE, .dma = TRUE},
	[PEER] = {.base = 0x40011400, .d = 2, .usart = TRUE, .child = TRUE, .peer = TRUE},
	[BUS_H7] = {.base = 0x40004800, .d = 4, .h7 = TRUE, .usart = TRUE, .bus = TRUE, .dma = TRUE},
	[BUS] = {.base = 0x40004800, .d = 4, .usart = TRUE, .bus = TRUE, .con = TRUE, .dma = TRUE, .delay_ms = 2, .instant = TRUE, .output = TRUE},
	[TERMINAL] = {.base = 0x40004800, .d = 4, .usart = TRUE, .con = TRUE, .term = TRUE, .file = TRUE, .dma = TRUE},
	[INSTANT] = {.base = 0x40004800, .d = 4, .usart = TRUE, .con = TRUE, .term = TRUE, .output = TRUE, .instant = TRUE, .dma = TRUE, .delay_ms = 2},
	[OLD] = {.base = 0x40004800, .d = 4, .usart = TRUE, .con = TRUE, .file = TRUE, .dma = TRUE},
	[TCP] = {.base = 0x40004C00, .d = 4, .child = TRUE, .dma = TRUE, .link = TCP_LINK},
	[UDP] = {.base = 0x40011000, .d = 2, .usart = TRUE, .dma = TRUE, .link = UDP_LINK}
};
enum { PEER_BAUD = 100000 };
/* Bytes that the chip refuses */
enum { REFUSED = 0xff };

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* b of an arrival: how long ago the frame began, its speed, data bits and parity */
#define FRAME(age, baud, bits, parity) ((uint64)(baud) | (uint64)(age) << 24 | (uint64)(bits) << 48 | (uint64)(parity) << 56)

/* The DMA answers within the call: it reads and writes so many items while the UART asks. With echo it also writes what it
 * has read, as a stream does that software started in between. */
typedef uint64 (*Port)(void *context, const PartEvent *event);
typedef struct {
	unsigned words, takes;
	std_bool echo;
	std_bool high[2], busy[2];
} Dma;

static void dma_told(Dma *d, std_bool transmit, std_bool high, Port port, void *context)
{
	part_output(transmit ? 't' : 'r', high);
	d->high[transmit] = high;
	if (d->busy[transmit]) {
		return;
	}
	d->busy[transmit] = TRUE;
	while (d->high[transmit] && (transmit ? d->words : d->takes) > 0U) {
		if (transmit) {
			d->words--;
			(void)port(context, &(PartEvent){WRITE, AT_SIZE(USART_TDR, 1), 0x60U + d->words});
			continue;
		}
		d->takes--;
		uint64 value = port(context, &(PartEvent){READ, AT_SIZE(USART_RDR, 1), 0});
		part_output('v', value);
		if (d->echo) {
			(void)port(context, &(PartEvent){WRITE, AT_SIZE(USART_TDR, 1), value});
		}
	}
	d->busy[transmit] = FALSE;
}

static void dma_set(Dma *d, const PartEvent *e)
{
	d->words = (unsigned)e->a;
	d->takes = (unsigned)e->b & 0xffU;
	d->echo = (e->b & 0x100U) != 0U;
}

/* What is outside and stays when the part is replaced: the same in F and in the world */
typedef struct {
	uint64 clock, stamp;
	std_bool handler, key;
	uint8 key_byte;
	uint8 link[LINK_ROOM];
	unsigned link_count;
	Dma dma;
} Outside;

static std_bool take_key(Outside *o, uint64 since, uint8 *byte)
{
	part_output('k', since);
	if (!o->key || o->stamp > o->clock) {
		return FALSE;
	}
	o->key = FALSE;
	*byte = o->key_byte;
	return o->stamp >= since;
}

static void set_key(Outside *o, const PartEvent *e)
{
	o->key = TRUE;
	o->key_byte = (uint8)e->a;
	o->stamp = o->clock > e->b ? o->clock - e->b : 0U;
}

static void append(uint8 *data, unsigned *size, unsigned most, uint8 byte)
{
	if (*size < most) {
		data[(*size)++] = byte;
	}
}

/* The world around the model */

struct UartTcp { int unused; };
struct UartUdp { int unused; };
typedef struct {
	const Parameters *p;
	Uart *uart;
	std_bool restoring;
	Outside o;
	Paper input, output;
	struct UartTcp tcp;
	struct UartUdp udp;
	sint32 (*send)(void *, uint8);
	sint32 (*debugger)(void *, uint8);
	const AthrillDeviceBusListenerOps *listener;
	AthrillDeviceNode node;
} World;

static World *link_world;	/* the links have no context: it is that of the call under way */

UartTcp *link_tcp_open(UartTcp *existing, uint32 number, uint32 port)
{
	(void)number;
	(void)port;
	return existing != NULL ? existing : &link_world->tcp;
}
UartUdp *link_udp_open(UartUdp *existing, uint32 number, const Stm32UartLink *link)
{
	(void)number;
	(void)link;
	return existing != NULL ? existing : &link_world->udp;
}
void link_tcp_close(UartTcp *t) { (void)t; }
void link_udp_close(UartUdp *t) { (void)t; }
void link_tcp_transmit(UartTcp *t, uint8 data) { (void)t; part_output('n', data); }
void link_udp_transmit(UartUdp *t, uint8 data) { (void)t; part_output('n', data); }

static void link_input(sint32 (*receive)(void *, uint8), void *context)
{
	Outside *o = &((World *)((Uart *)context)->target)->o;
	while (o->link_count > 0U && receive(context, o->link[0]) == 0) {
		memmove(o->link, o->link + 1, --o->link_count);
	}
}
void link_tcp_poll(UartTcp *t, sint32 (*receive)(void *, uint8), void *context)
{
	(void)t;
	link_input(receive, context);
	part_output('q', 0);
}
void link_udp_poll(UartUdp *t, sint32 (*receive)(void *, uint8), void *context, uint64 now, uint64 quiet)
{
	(void)t;
	(void)now;
	link_input(receive, context);
	part_output('q', quiet);
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	static const uint32 line[] = {PEER_BAUD, 8, 0, 1, 0};
	const Parameters *p = ((World *)context)->p;
	part_touch();
	if (strcmp(name, "reg") == 0 && index < 2U) {
		*value = index == 0U ? p->base : 0x400U;
		return 0;
	}
	if (p->peer && strcmp(name, "athrill,peer-line") == 0 && index < PART_COUNT(line)) {
		*value = line[index];
		return 0;
	}
	return -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	part_touch();
	*data = NULL;
	*size = 0;
	return ((World *)context)->p->h7 && strcmp(name, "athrill,stm32h7-uart") == 0 ? 0 : -1;
}

static uint64 time_now(void *context) { part_touch(); return ((World *)context)->o.clock; }
static uint64 frequency(void *context) { (void)context; return RATE; }
static std_bool restoring(void *context) { return ((World *)context)->restoring; }
static void end_batch(void *context) { (void)context; part_output('e', 0); }

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(line.value == 39U ? 'i' : 'x', high);
	return 0;
}

static std_bool irq_active(void *context, AthrillDeviceIrqLine line)
{
	std_bool active = ((World *)context)->o.handler;
	part_output(line.value == 39U ? 'a' : 'x', active);
	return active;
}

static sint32 console_write(void *context, uint32 channel, uint8 byte)
{
	(void)context;
	part_output(channel == 0U ? 'c' : 'x', byte);
	return 0;
}

static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *byte)
{
	return channel == 0U && take_key(&((World *)context)->o, since, byte);
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	World *w = context;
	const Parameters *p = w->p;
	const struct { const char *key, *value; } values[] = {
		{"DEVICE_CONFIG_STM32_CONSOLE_UART", p->con ? "3" : "0"}, {"DEVICE_CONFIG_STM32_UART_TX_DMA", p->dma ? "1" : NULL},
		{"DEVICE_CONFIG_STM32_UART_TX_INSTANT", p->instant ? "1" : NULL}, {"DEVICE_CONFIG_STM32_UART_RX_DELAY_MS", p->delay_ms ? "2" : NULL},
		{"DEVICE_CONFIG_STM32_UART_RX_FILE", p->file ? w->input.path : NULL},
		{"DEVICE_CONFIG_STM32_UART_TX_FILE", p->output ? w->output.path : NULL},
		{"DEVICE_CONFIG_STM32_UART4_TCP_PORT", p->link == TCP_LINK ? "5000" : NULL},
		{"DEVICE_CONFIG_STM32_UART1_UDP_PEER_1", p->link == UDP_LINK ? "127.0.0.1@5000" : NULL}
	};
	part_touch();
	for (unsigned i = 0; i < PART_COUNT(values); i++) {
		if (values[i].value != NULL && strcmp(key, values[i].key) == 0) {
			*value = values[i].value;
			return 0;
		}
	}
	return -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	(void)index;
	line->value = 39;
	return 0;
}

static sint32 chip_receive(void *context, uint8 byte)
{
	(void)context;
	part_output('o', byte);
	return byte == REFUSED ? -1 : 0;
}

static sint32 get_child(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const AthrillDeviceUartPeripheralOps chip = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), chip_receive
	};
	*ops = &chip;
	*child = context;
	return ((World *)context)->p->child && index == 0U ? 0 : -1;
}

static sint32 uart_listen(void *context, sint32 (*send)(void *, uint8), void *instance)
{
	(void)instance;
	((World *)context)->send = send;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)channel;
	(void)instance;
	((World *)context)->debugger = receive;
	return 0;
}

static uint64 port(void *context, const PartEvent *e)
{
	World *w = context;
	uint64 slot = 0, address = w->p->base + offset_of(e);
	const AthrillDeviceMmioOps *mmio = athrill_device_stm32_uart_model.mmio;
	if (e->op == WRITE) {
		return (uint64)(int64_t)mmio->write(w->uart, address, size_of(e), e->b);
	}
	return mmio->read(w->uart, address, size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
}

static sint32 dma_request(void *context, const char *name, std_bool high)
{
	dma_told(&((World *)context)->o.dma, name[0] == 't', high, port, context);
	return 0;
}

static void request_tick_of(void *context)
{
	if (!((World *)context)->restoring) {
		part_wake();
	}
}

static sint32 world_bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener, void *instance)
{
	(void)kind;
	(void)instance;
	((World *)context)->listener = listener;
	return ((World *)context)->p->bus;
}

static void told_bus_frame(uint64 start, uint64 length, uint32 data, const AthrillDeviceBusSerial *line)
{
	part_output('b', data);
	part_output('s', start);
	part_output('z', length);
	part_output('u', line->baud);
	part_output('p', line->data_bits * 100U + line->parity * 10U + line->stop_half_bits);
}

static uint64 world_bus_submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	(void)context;
	told_bus_frame(from, length, frame->data[0] | (frame->size > 1U ? (uint32)frame->data[1] << 8 : 0U), &frame->as.serial);
	return 1;
}

static void world_bus_state(void *context, uint32 state)
{
	(void)context;
	part_output('m', state);
}

static void *open_world(unsigned config, std_bool again)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32, .get_property = get_property };
#define TARGET .abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(AthrillDeviceTargetOps), \
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set, .irq_is_active = irq_active, .end_batch = end_batch, \
		.host_value = host_value, .console_write = console_write, .restoring = restoring
	static const AthrillDeviceTargetOps old_target = { TARGET }, target = { TARGET, .console_read = console_read };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_uart_peripheral = get_child,
		.uart_listen = uart_listen, .console_listen = console_listen, .dma_request = dma_request,
		.request_tick = request_tick_of, .bus_connect = world_bus_connect, .bus_submit = world_bus_submit,
		.bus_set_state = world_bus_state
	};
	const AthrillDeviceModelOps *model = &athrill_device_stm32_uart_model;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = &parameters[config];
	w->restoring = again;
	w->input = (Paper){ .path = "in", .data = "f", .size = 1 };
	w->output = (Paper){ .path = "out" };
	w->node = (AthrillDeviceNode){ .path = "/uart", .matched_compatible = "st,stm32-usart", .ops = &node, .context = w };
	link_world = w;
	AthrillDeviceCreateArgs create = {w->p->con && !w->p->term ? &old_target : &target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	void *uart;
	if (model->create(&create, &uart) != 0) {
		part_fail("cannot create the part");
	}
	w->uart = uart;
	if (model->connect(uart, &connect) != 0 || model->reset(uart) != 0) {
		part_fail("cannot connect the part");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	athrill_device_stm32_uart_model.destroy(w->uart);
	free(w);
}

static void *instance_of(void *world)
{
	link_world = world;	/* for loaded() */
	return ((World *)world)->uart;
}

static void carry(void *from, void *to)
{
	const World *a = from;
	World *b = to;
	b->o = a->o;
	memcpy(b->input.data, a->input.data, sizeof(b->input.data));
	b->input.size = a->input.size;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 done = 0;
	link_world = w;
	w->restoring = FALSE;
	w->o.clock = clock;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {.next_event_interval = ATHRILL_DEVICE_NO_EVENT};
		(void)athrill_device_stm32_uart_model.tick(w->uart, clock, &result);
		if (result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_output('y', 0);
		}
		return result.next_event_interval == ATHRILL_DEVICE_NO_EVENT ? UINT64_MAX : result.next_event_interval;
	}
	case RESET:
		return (uint64)(int64_t)athrill_device_stm32_uart_model.reset(w->uart);
	case HANDLER:
		w->o.handler = e->a != 0U;
		return 0;
	case DMA:
		dma_set(&w->o.dma, e);
		return 0;
	case SEND:
	case DEBUG:
		if (e->op == DEBUG && w->debugger == NULL) {
			return 0;
		}
		while (done < e->b && (e->op == SEND ? w->send : w->debugger)(w->uart, (uint8)(e->a + done)) == 0) {
			done++;
		}
		return done;
	case KEY:
		set_key(&w->o, e);
		return 0;
	case APPEND:
		append(w->input.data, &w->input.size, sizeof(w->input.data), (uint8)e->a);
		return 0;
	case LINK:
		append(w->o.link, &w->o.link_count, LINK_ROOM, (uint8)e->a);
		return 0;
	case ARRIVE: {
		uint8 data[2] = {(uint8)e->a, (uint8)(e->a >> 8)}, bits = (uint8)(e->b >> 48);
		AthrillDeviceBusFrame frame = {
			.data = data, .size = bits > 8U ? 2U : 1U, .as.serial = {(uint32)e->b & 0xffffffU, bits, (uint8)(e->b >> 56), 2, 0}
		};
		if (w->p->bus) {
			w->listener->received(w->uart, clock, &frame);
		}
		return 0;
	}
	default:
		return port(w, e);
	}
}

/* F */

enum {
	N1 = 1, N2 = 2, N3 = 4, N5 = 8, N6 = 16, N7 = 32, N8 = 64, N9 = 128, N10 = 256, N11 = 512, N12 = 1024, N13 = 2048, N14 = 4096, N15 = 8192,
	N16 = 16384, N17 = 32768, N19 = 65536
};
enum { UE = 1, RE = 4, TE = 8, IDLEIE = 16, RXNEIE = 32, TCIE = 64, TXEIE = 128, PS = 0x200, PCE = 0x400, M0 = 0x1000, OVER8 = 0x8000,
	M1 = 0x10000000, FIFOEN = 0x20000000, TXFEIE = 0x40000000 };
#define RXFFIE 0x80000000U
enum { EIE = 1, DMAR = 0x40, DMAT = 0x80, OVRDIS = 0x1000, TXFTIE = 0x800000, TCBGTIE = 0x1000000, RXFTIE = 0x10000000 };
enum { ORE = 8, IDLE = 16, RXNE = 32, TC = 64, TXE = 128, BUSY = 0x10000, TEACK = 0x200000, REACK = 0x400000, TXFE = 0x800000,
	RXFF = 0x1000000, TCBGT = 0x2000000, RXFT = 0x4000000, TXFT = 0x8000000 };
enum { PRESC = 0x2c };

#define LINES(X) X(Z01) X(Z02) X(M01) X(M02) X(M03) X(M04) X(M05) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(R01) X(R02) X(R03) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(B01) X(B02) X(B03) X(B04) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(A07) X(E01) X(E02) X(E03) \
	X(E04) X(C01) X(C02) X(C03) X(C04) X(C05) X(I01) X(I02) X(T01) X(T02) X(T03) X(T04) X(T05)
PART_LINES(LINES);

enum { AT_REST, LEAD, DATA };
typedef struct {
	const Parameters *p;
	uint32 word[6];		/* CR1, CR2, CR3, BRR, GTPR, RTOR */
	uint16 last, front;
	uint16 tx[DEPTH], rx[DEPTH];
	unsigned tx_count, rx_count;
	int out;
	uint64 end;
	std_bool tc, ore;
	uint8 q[QUEUE];
	unsigned q_count;
	uint64 next, gate, since, poll;
	uint32 seen;
	std_bool sent_t, sent_r, bad, lost, bus_on;
	uint64 position;
	/* not in the code */
	uint32 presc;
	uint16 out_data;
	std_bool in, idle, gap, guard, quiet;
	uint16 in_data;
	uint64 in_end, gap_end;
	uint8 tail[QUEUE];
	unsigned tail_count;
	/* P */
	Outside o;
	uint8 file[8];
	unsigned file_size;
	std_bool advancing;
	unsigned known;
} F;

static std_bool on(const F *f, uint32 bit) { return (f->word[0] & (UE | bit)) == (UE | bit); }
static std_bool fifo(const F *f) { return f->p->h7 && (f->word[0] & FIFOEN); }
static unsigned tx_room(const F *f) { return fifo(f) && !(f->known & N9) ? DEPTH : 1U; }
static unsigned rx_room(const F *f) { return fifo(f) && ((f->known & N3) || !(f->word[2] & OVRDIS)) ? DEPTH : 1U; }

/* Two bits of the line in kernel clocks, before the prescaler */
static uint64 two_bits(const F *f)
{
	uint32 b = f->word[3] & 0xffffU;
	return f->word[0] & OVER8 ? 2U * (uint64)(8U * (b >> 4) + (b & 7U)) : 2U * (uint64)b;
}
static unsigned prescale(const F *f)
{
	static const unsigned factors[] = {1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256};
	return factors[f->presc < 11U ? f->presc : 11U];
}
static unsigned word_width(const F *f) { return f->word[0] & M1 ? 7U : f->word[0] & M0 ? 9U : 8U; }
static unsigned parity_of(const F *f) { return !(f->word[0] & PCE) ? 0U : f->word[0] & PS ? 1U : 2U; }
static unsigned data_bits(const F *f) { return word_width(f) - (parity_of(f) != 0U); }
static unsigned half_stops(const F *f) { return (const unsigned[]){2, 1, 4, 3}[f->word[1] >> 12 & 3U]; }

static uint64 span(const F *f)
{
	uint64 bits = two_bits(f) != 0U ? two_bits(f) : 2U;
	return (2U + 2U * word_width(f) + half_stops(f)) * bits * prescale(f) * f->p->d / 4U;
}

/* What the line has of a word: its data bits, and as received with the parity after them */
static uint16 data_of(const F *f, uint16 v) { return f->known & N8 ? (uint8)v : v & ((1U << data_bits(f)) - 1U); }
static uint16 received(const F *f, uint16 v)
{
	unsigned ones = 0;
	v = data_of(f, v);
	for (unsigned i = 0; i < 9U; i++) {
		ones += v >> i & 1U;
	}
	return !(f->known & N8) && parity_of(f) != 0U && ((ones & 1U) ^ (parity_of(f) == 1U)) ? (uint16)(v | 1U << data_bits(f)) : v;
}

static AthrillDeviceBusSerial line_of(const F *f)
{
	uint64 clocks = two_bits(f) * prescale(f) * f->p->d;
	return (AthrillDeviceBusSerial){ .baud = clocks != 0U ? (uint32)(2ULL * RATE / clocks) : 0U, .data_bits = (uint8)data_bits(f),
		.parity = (uint8)parity_of(f), .stop_half_bits = (uint8)half_stops(f) };
}

static unsigned level_of(uint32 code) { return code < 6U ? (const unsigned[]){2, 4, 8, 12, 14, 16}[code] : UINT32_MAX; }

static uint32 status(const F *f)
{
	unsigned k = f->known;
	uint32 c1 = f->word[0], c3 = f->word[2];
	uint32 value = (f->ore ? ORE : 0U) | (f->rx_count ? RXNE : 0U) | (f->tc ? TC : 0U) | (f->tx_count < tx_room(f) ? TXE : 0U);
	if ((c1 & UE) || (k & N13)) {
		value |= (c1 & TE ? TEACK : 0U) | (c1 & RE ? REACK : 0U);
	}
	value |= f->idle ? IDLE : 0U;
	value |= !(k & N12) ? (f->in ? BUSY : 0U) | (f->guard ? TCBGT : 0U) : 0U;
	value |= !(k & N9) && fifo(f) && f->tx_count == 0U && !f->quiet ? TXFE : 0U;
	if (!(k & N10) && fifo(f)) {
		value |= f->rx_count == DEPTH ? RXFF : 0U;
		value |= f->rx_count >= level_of(c3 >> 25 & 7U) ? RXFT : 0U;
		value |= (c1 & UE) && DEPTH - f->tx_count >= level_of(c3 >> 29) ? TXFT : 0U;
	}
	return value;
}

static uint32 causes(const F *f)
{
	uint32 c1 = f->word[0], c3 = f->word[2], now = status(f);
	if (!(c1 & UE)) {
		return 0;
	}
	uint32 enabled = (c1 & (IDLEIE | RXNEIE | TCIE | TXEIE)) | ((c1 & RXNEIE) || (c3 & EIE) ? ORE : 0U) | (c3 & TCBGTIE ? TCBGT : 0U);
	if (!(f->known & N10)) {
		enabled |= (c1 & TXFEIE ? TXFE : 0U) | (c1 & RXFFIE ? RXFF : 0U) | (c3 & TXFTIE ? TXFT : 0U) | (c3 & RXFTIE ? RXFT : 0U);
	}
	return enabled & now;
}

static std_bool wants(const F *f, std_bool transmit)
{
	return transmit ? f->p->dma && on(f, f->known & N19 ? TE : 0U) && (f->word[2] & DMAT) && f->tx_count < tx_room(f) :
		(f->word[2] & DMAR) && f->rx_count != 0U;
}

static uint64 access(void *context, const PartEvent *e);

static void tell(F *f)
{
	std_bool receive = wants(f, FALSE);
	if (receive != f->sent_r) {
		L(I01);
		f->sent_r = receive;
		dma_told(&f->o.dma, FALSE, receive, access, f);
	}
	std_bool transmit = wants(f, TRUE);
	if (transmit != f->sent_t) {
		L(I01);
		f->sent_t = transmit;
		dma_told(&f->o.dma, TRUE, transmit, access, f);
	}
}

static void send_word(F *f, uint64 s)
{
	L(B01);
	uint16 v = data_of(f, f->tx[0]);
	memmove(f->tx, f->tx + 1, --f->tx_count * sizeof(f->tx[0]));
	f->quiet = FALSE;
	f->out = DATA;
	f->out_data = v;
	f->end = s + (f->p->instant && !f->p->bus ? 0U : span(f));
	L(B02);
	if (f->p->con) {
		part_output('c', (uint8)v);
		if (f->p->output) {
			part_output('f', (uint8)v);
		}
	}
	if (f->p->bus) {
		AthrillDeviceBusSerial line = line_of(f);
		told_bus_frame(s, span(f), v, &line);
	}
	if (f->p->link != NO_LINK) {
		part_output('n', (uint8)v);
	} else if (f->p->child && (f->known & N5)) {
		part_output('o', (uint8)v);
	}
}

static void sent(F *f, uint64 s)
{
	L(B03);
	std_bool data = f->out == DATA;
	f->out = AT_REST;
	if (data && f->p->child && f->p->link == NO_LINK && !(f->known & N5)) {
		L(B04);
		part_output('o', (uint8)f->out_data);
	}
	if (f->tx_count != 0U) {
		send_word(f, s);
	} else {
		f->tc |= data;
	}
}

static void frame_begins(F *f, uint64 s)
{
	L(A03);
	f->in = TRUE;
	f->gap = FALSE;
	f->in_data = received(f, f->tail[0]);
	f->in_end = s + span(f);
	memmove(f->tail, f->tail + 1, --f->tail_count);
}

static void receive_word(F *f, uint16 v, uint64 s)
{
	if (f->rx_count < rx_room(f)) {
		L(E01);
		f->rx[f->rx_count++] = v;
	} else if (f->word[2] & OVRDIS) {
		L(E01);
		f->rx[0] = v;
		f->rx_count = f->known & N3 ? f->rx_count : 1U;
	} else {
		L(E02);
		f->ore = TRUE;
		if (f->p->bus && !f->lost) {
			f->lost = TRUE;
			part_output('w', 2);
		}
	}
	L(E03);
	f->front = f->rx[0];
	if (!(f->known & N11)) {
		f->gap = TRUE;
		f->gap_end = s + span(f);
	}
}

/* Input of the host, one byte */
static std_bool host_byte(F *f, uint8 *byte, std_bool *key)
{
	if (f->q_count != 0U) {
		*byte = f->q[0];
		memmove(f->q, f->q + 1, --f->q_count);
		return TRUE;
	}
	if (f->p->file && f->poll == 0U) {
		L(C03);
		if (f->position < f->file_size) {
			*byte = f->file[f->position++];
			return TRUE;
		}
		f->poll = f->o.clock + 1000000U;
		if (!f->p->term) {
			f->next = f->poll;
		}
	}
	if (f->p->term && f->o.clock >= f->gate) {
		L(C04);
		*key = take_key(&f->o, f->since, byte);
		return *key;
	}
	return FALSE;
}

static void advance(F *f)
{
	uint64 t = f->o.clock;
	f->advancing = TRUE;
	L(M02);
	for (;;) {
		uint64 s = f->out != AT_REST ? f->end : UINT64_MAX;
		unsigned which = 0;
		if (f->in && f->in_end < s) {
			s = f->in_end;
			which = 1;
		}
		if (f->gap && f->gap_end < s) {
			s = f->gap_end;
			which = 2;
		}
		if (s > t) {
			break;
		}
		L(T01);
		if (which == 0U) {
			sent(f, s);
		} else if (which == 1U) {
			L(A04);
			f->in = FALSE;
			receive_word(f, f->in_data, s);
			if (f->tail_count != 0U) {
				frame_begins(f, s);
			}
		} else {
			L(E04);
			f->gap = FALSE;
			f->idle = TRUE;
		}
	}
	tell(f);
	if (f->poll != 0U && t >= f->poll) {
		L(T02);
		f->poll = 0;
	}
	uint8 byte = 0;
	std_bool key = FALSE;
	if ((f->p->bus || on(f, RE)) && f->rx_count == 0U && t >= f->next && (L(C02), host_byte(f, &byte, &key))) {
		uint64 frame = f->p->bus ? 0U : span(f);
		L(C05);
		if ((f->known & N17) && key) {
			f->next = t;
		}
		receive_word(f, received(f, byte), t);
		tell(f);
		if (!(f->known & N17) || (f->rx_count == 0U && f->next < t)) {
			f->next = t;
		}
		f->next += frame;
		f->gate = t + frame;
	}
	f->advancing = FALSE;
}

static void write_tdr_word(F *f, uint16 v)
{
	uint64 t = f->o.clock;
	if (!on(f, TE)) {
		L(W01);
		return;
	}
	v &= f->known & N8 ? 0xffU : 0x1ffU;
	std_bool replaced = f->tx_count >= tx_room(f);
	if (replaced) {
		L(W01);
		f->tx_count--;
	}
	L(W02);
	f->tx[f->tx_count++] = f->last = v;
	f->tc = f->guard = f->quiet = FALSE;
	L(W03);
	if (f->out == AT_REST) {
		send_word(f, t);
	} else if (f->end <= t) {
		sent(f, t);
	} else if (f->p->bus && !replaced) {
		part_output('e', 0);
	}
}

static void write_control(F *f, uint32 old)
{
	uint32 c1 = f->word[0];
	std_bool sent_before = (old & (UE | TE)) == (UE | TE), heard = (old & (UE | RE)) == (UE | RE);
	if (!(c1 & UE)) {
		L(V01);
		f->tx_count = f->rx_count = f->tail_count = 0;
		f->out = AT_REST;
		f->in = f->gap = f->ore = f->idle = f->quiet = FALSE;
		f->tc = TRUE;
		f->guard = !f->p->h7 && f->p->usart;
		f->q_count = f->p->bus ? 0U : f->q_count;
	} else if (sent_before && !on(f, TE) && f->out == AT_REST && !(f->known & N7)) {
		L(V02);
		f->tc = TRUE;
	}
	if (heard && !on(f, RE)) {
		L(V03);
		f->in = f->gap = FALSE;
		f->tail_count = 0;
	} else if (!heard && on(f, RE)) {
		L(V03);
		f->since = f->o.clock;
	}
	if (!sent_before && on(f, TE) && f->out == AT_REST && !(f->p->instant && !f->p->bus) && !(f->known & N6)) {
		L(V04);
		f->out = LEAD;
		f->end = f->o.clock + span(f);
	}
	if (f->p->bus && on(f, RE) != f->bus_on) {
		L(V05);
		f->bus_on = on(f, RE);
		part_output('m', f->bus_on);
	}
}

static uint64 access(void *context, const PartEvent *e)
{
	F *f = context;
	uint64 d = offset_of(e);
	uint32 size = size_of(e);
	if (d >= 0x400U || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		L(M01);
		return UINT64_MAX;
	}
	uint32 o = (uint32)d & ~3U, s = 8U * ((uint32)d & 3U);
	uint64 value = 0;
	if (e->op == READ) {
		part_output('e', 0);
	}
	if (!f->advancing) {
		advance(f);
	}
	if (e->op == READ) {
		L(M04);
		uint32 word = 0;
		if (o == USART_ISR) {
			L(R01);
			word = status(f);
		} else if (o == USART_RDR) {
			L(R02);
			word = f->front;
			if (f->rx_count != 0U) {
				memmove(f->rx, f->rx + 1, --f->rx_count * sizeof(f->rx[0]));
				f->front = f->rx_count != 0U ? f->rx[0] : f->front;
				if ((f->known & N17) && f->next < f->o.clock) {
					f->next = f->o.clock;
				}
			}
		} else {
			L(R03);
			word = o < USART_RQR ? f->word[o / 4U] : o == USART_TDR ? f->last : o == PRESC ? f->presc : 0U;
		}
		value = word >> s;
	} else {
		uint32 mask = (size == 4U ? UINT32_MAX : (1U << (8U * size)) - 1U) << s, bits = (uint32)e->b << s & mask;
		L(M03);
		if (o < USART_RQR) {
			uint32 old = f->word[o / 4U];
			L(V06);
			f->word[o / 4U] = (old & ~mask) | bits;
			if (o == USART_CR1) {
				write_control(f, old);
			}
		} else if (o == PRESC && f->p->h7 && !(f->word[0] & UE) && !(f->known & N14)) {
			L(V07);
			f->presc = ((f->presc & ~mask) | bits) & 15U;
		} else if (o == USART_TDR) {
			write_tdr_word(f, (uint16)bits);
		} else if (o == USART_ICR) {
			L(W04);
			f->tc = f->tc && !(bits & TC);
			f->idle = f->idle && !(bits & IDLE);
			f->ore = f->ore && !(bits & ORE);
			f->guard = f->guard && !(bits & 0x80U);
			f->quiet = f->quiet || ((bits & 0x20U) && fifo(f) && f->tx_count == 0U);
		} else if (o == USART_RQR) {
			L(W05);
			if (bits & 8U) {
				f->rx_count = 0;
				f->q_count = f->p->bus ? 0U : f->q_count;
			}
			if ((bits & 16U) && fifo(f) && !(f->known & N9)) {
				f->tx_count = 0;
				f->quiet = FALSE;
			}
		}
	}
	L(M05);
	tell(f);
	return value;
}

static std_bool matches(const F *f)
{
	int64_t hz = RATE / f->p->d, set = (int64_t)(two_bits(f) / 2U * prescale(f)), wanted = PEER_BAUD * set;
	if (!f->p->peer) {
		return TRUE;
	}
	if (set == 0 || data_bits(f) != 8U || parity_of(f) != 0U || half_stops(f) != 2U || (f->word[1] & 0x10000U)) {
		return FALSE;
	}
	if (f->known & N16) {
		int64_t mine = 2 * set * f->p->d, theirs = 2 * (int64_t)RATE / PEER_BAUD;
		return 100 * mine >= 97 * theirs && 100 * mine <= 103 * theirs;
	}
	return 100 * llabs(hz - wanted) <= 3 * wanted;
}

/* A byte from the chip or a link. FALSE: refused */
static std_bool offered(F *f, uint8 byte)
{
	if (!matches(f) || (!on(f, RE) && !(f->known & N1))) {
		L(A01);
		return TRUE;
	}
	if (!f->p->child && f->p->link == NO_LINK) {
		L(A01);
		return FALSE;
	}
	L(A02);
	if (f->known & N2) {
		if (f->q_count == QUEUE) {
			return FALSE;
		}
		f->q[f->q_count++] = byte;
		return TRUE;
	}
	if (f->tail_count == QUEUE) {
		return FALSE;
	}
	f->tail[f->tail_count++] = byte;
	if (!f->in) {
		frame_begins(f, f->o.clock);
	}
	return TRUE;
}

static void arrival(F *f, const PartEvent *e)
{
	uint32 baud = (uint32)e->b & 0xffffffU, bits = (uint32)(e->b >> 48 & 0xffU), parity = (uint32)(e->b >> 56);
	uint64 start = f->o.clock - (e->b >> 24 & 0xffffffU);
	AthrillDeviceBusSerial line = line_of(f);
	advance(f);
	L(A05);
	if (!on(f, RE) || (!(f->known & N15) && start < f->since)) {
		return;
	}
	if (100ULL * line.baud < 97ULL * baud || 100ULL * line.baud > 103ULL * baud || line.data_bits != bits || line.parity != parity) {
		L(A06);
		if (!f->bad) {
			f->bad = TRUE;
			part_output('w', 1);
		}
		return;
	}
	L(A07);
	uint16 word = received(f, (uint16)e->a);
	if ((f->known & N2) && f->q_count + f->rx_count < rx_room(f)) {
		f->q[f->q_count++] = (uint8)word;
		advance(f);
		return;
	}
	if (f->known & N2) {
		/* all of them count as received */
		unsigned held = f->rx_count;
		f->rx_count = rx_room(f);
		receive_word(f, word, f->o.clock);
		f->rx_count = held;
		return;
	}
	receive_word(f, word, f->o.clock);
	tell(f);
}

static void soon(const F *f, uint64 *interval, uint64 at)
{
	uint64 until = at > f->o.clock ? at - f->o.clock : 1U;
	*interval = until < *interval ? until : *interval;
}

static uint64 tick(F *f)
{
	uint32 c1 = f->word[0];
	uint64 interval = UINT64_MAX;
	if (f->p->link != NO_LINK) {
		L(T03);
		while (f->o.link_count > 0U && offered(f, f->o.link[0])) {
			memmove(f->o.link, f->o.link + 1, --f->o.link_count);
		}
		uint64 quiet = 16U * span(f), least = RATE / 1000U;
		part_output('q', f->p->link == TCP_LINK ? 0U : quiet < least ? least : quiet);
	}
	advance(f);
	if (c1 & UE) {
		uint32 now = causes(f), rose = now & ~f->seen;
		L(I02);
		f->seen = now;
		if (now != 0U) {
			if (rose == 0U) {
				part_output('a', f->o.handler);
			}
			if (rose != 0U || !f->o.handler) {
				part_output('i', 1);
			}
		}
		L(T05);
		std_bool waits = f->tx_count != 0U, busy = f->out != AT_REST;
		if (waits && ((c1 & TXEIE) || f->p->bus || (!(f->known & N10) && ((c1 & TXFEIE) || (f->word[2] & TXFTIE))))) {
			soon(f, &interval, f->end);
		}
		if (busy && (c1 & TCIE)) {
			soon(f, &interval, f->end + f->tx_count * (f->p->instant && !f->p->bus ? 0U : span(f)));
		}
		if (busy && ((f->p->dma && (f->word[2] & DMAT)) || (!(f->known & N5) && f->p->child && f->p->link == NO_LINK))) {
			soon(f, &interval, f->end);
		}
		if (f->in) {
			soon(f, &interval, f->in_end);
		}
		if (f->gap && (c1 & IDLEIE)) {
			soon(f, &interval, f->gap_end);
		}
		if (on(f, RE)) {
			uint64 later = f->gate > f->next ? f->gate : f->next;
			if (f->rx_count == 0U && (f->q_count != 0U || (f->p->file && f->poll == 0U))) {
				soon(f, &interval, f->next);
			} else if (f->rx_count == 0U && f->p->term && f->o.clock < later) {
				soon(f, &interval, later);
			}
			if (f->poll != 0U) {
				soon(f, &interval, f->poll);
			}
		}
	}
	L(T04);
	if (f->p->link != NO_LINK || f->seen != 0U || f->out != AT_REST) {
		part_output('y', 0);
	}
	return interval;
}

static void reset_part(F *f)
{
	F fresh = { .p = f->p, .o = f->o, .file_size = f->file_size, .known = f->known, .tc = TRUE };
	L(Z01);
	fresh.guard = !f->p->h7 && f->p->usart;
	fresh.next = f->p->con && !f->p->bus ? (uint64)f->p->delay_ms * (RATE / 1000U) : 0U;
	L(Z02);
	memcpy(fresh.file, f->file, sizeof(fresh.file));
	*f = fresh;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = &parameters[config];
	f->file[0] = 'f';
	f->file_size = 1;
	reset_part(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 done = 0;
	f->known = known;
	f->o.clock = clock;
	switch (e->op) {
	case TICK:
		return tick(f);
	case RESET:
		reset_part(f);
		return 0;
	case HANDLER:
		f->o.handler = e->a != 0U;
		return 0;
	case DMA:
		dma_set(&f->o.dma, e);
		return 0;
	case SEND:
		while (done < e->b && offered(f, (uint8)(e->a + done))) {
			done++;
		}
		return done;
	case DEBUG:
		while (f->p->con && !f->p->bus && done < e->b && f->q_count < QUEUE) {
			L(C01);
			f->q[f->q_count++] = (uint8)(e->a + done++);
		}
		return done;
	case KEY:
		set_key(&f->o, e);
		return 0;
	case APPEND:
		append(f->file, &f->file_size, sizeof(f->file), (uint8)e->a);
		return 0;
	case LINK:
		append(f->o.link, &f->o.link_count, LINK_ROOM, (uint8)e->a);
		return 0;
	case ARRIVE:
		if (f->p->bus) {
			arrival(f, e);
		}
		return 0;
	default:
		return access(f, e);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	uint64 hash = 14695981039346656037ULL;
	for (unsigned i = 0; i < 6U; i++) {
		part_x(to, "regs", f->word[i]);
	}
	part_x(to, "last", f->last);
	part_x(to, "tdr_full", f->tx_count != 0U);
	part_x(to, "sending", f->out != AT_REST);
	part_x(to, "shift_end", f->out != AT_REST ? f->end : 0U);
	part_x(to, "tc", f->tc);
	part_x(to, "overrun", f->ore);
	part_x(to, "front", f->front);
	part_x(to, "rxne", f->rx_count != 0U);
	part_x(to, "input_count", f->q_count);
	for (unsigned i = 0; i < f->q_count; i++) {
		part_x(to, "input", f->q[i]);
	}
	part_x(to, "rx_next", f->p->bus ? 0U : f->next);
	part_x(to, "rx_terminal_next", f->p->term ? f->gate : 0U);
	part_x(to, "rx_start", f->p->term && on(f, RE) ? f->since : 0U);
	part_x(to, "rx_file_poll", f->p->file ? f->poll : 0U);
	part_x(to, "position", f->position);
	for (unsigned i = 0; i < f->position; i++) {
		hash = (hash ^ f->file[i]) * 1099511628211ULL;
	}
	part_x(to, "beginning", hash);
	part_x(to, "asserted", f->seen);
	part_x(to, "bus_warned", f->bad);
	part_x(to, "overrun_warned", f->lost);
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 c1 = part_value(saved, "regs[0]"), count = part_value(saved, "input_count") + part_value(saved, "rxne");
	std_bool sending = part_value(saved, "sending") != 0U, waits = part_value(saved, "tdr_full") != 0U;
	PART_CHECK(!waits || sending, "C01");
	PART_CHECK(!sending || !part_value(saved, "tc"), "C01");
	PART_CHECK(!sending || part_value(saved, "shift_end") >= clock || f->end < clock, "C01");
	PART_CHECK((c1 & UE) || (!sending && !part_value(saved, "rxne") && !part_value(saved, "overrun")), "C02");
	PART_CHECK(!f->p->bus || count <= DEPTH, "C03");
	PART_CHECK(part_value(saved, "rx_start") <= clock, "C04");
	PART_CHECK(f->sent_t == wants(f, TRUE) && f->sent_r == wants(f, FALSE), "C05");
	PART_CHECK(f->bus_on == (f->p->bus && on(f, RE)), "C05");
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 odd_sizes[] = {0, 3, 8, 1, 2, 4}, odd[] = {0x3ff, 0x400, (uint32)-1, 0x30, 0x2c, 0x18, 0x25, 0x29};
	static const uint32 rates[] = {100, 100, 200, 50, 194, 206, 208, 7, 0, 0x10064};
	static const uint32 formats[] = {0, 0, 0, 0, PCE | M0, PCE | PS, M1, M0, OVER8};
	static const uint32 speeds[] = {100000, 100000, 100000, 100000, 200000, 97000, 50000};
	const F *f = context;
	uint32 kind = part_random(r, 100);
	if (kind < 20U || (kind < 50U && !(f->word[3] & 0xffffU))) {
		return kind & 1U ? (PartEvent){TICK, 0, 0} : (PartEvent){WRITE, AT_SIZE(USART_BRR, 4), PART_PICK(r, rates)};
	}
	if (kind < 34U || (kind < 50U && !on(f, 0))) {
		uint32 enables = part_random(r, 4) ? UE | RE | TE : part_random(r, 16);
		uint32 interrupts = part_random(r, 2) ? 0U : part_random(r, 16) << 4;
		return (PartEvent){WRITE, AT_SIZE(USART_CR1, 4), enables | interrupts | PART_PICK(r, formats) | part_random(r, 4) << 29};
	}
	if (kind < 40U) {
		static const uint32 controls[] = {0, DMAR, DMAT, DMAR | DMAT, DMAR | DMAT, OVRDIS, EIE, DMAR | EIE, 0x01000008};
		return (PartEvent){WRITE, AT_SIZE(USART_CR3, 4), PART_PICK(r, controls)};
	}
	if (kind < 42U) {
		static const uint32 stops[] = {0, 0, 0x2000, 0x1000, 0x3000, 0x10000, 0x8000};
		return (PartEvent){WRITE, AT_SIZE(USART_CR2, 4), PART_PICK(r, stops)};
	}
	if (kind < 43U) {
		return (PartEvent){part_random(r, 6) ? HANDLER : RESET, part_random(r, 2), 0};
	}
	if (kind < 47U) {
		return (PartEvent){DMA, part_random(r, 5), part_random(r, 5) | part_random(r, 2) << 8};
	}
	if (kind < 51U) {
		uint32 offset = part_random(r, 2) ? part_random(r, 0x30) : PART_PICK(r, odd);
		unsigned op = part_random(r, 5);
		return (PartEvent){op == 0U ? READ_NULL : op < 3U ? READ : WRITE, AT_SIZE(offset, PART_PICK(r, odd_sizes)), part_random(r, UINT32_MAX)};
	}
	if (kind < 54U) {
		return (PartEvent){WRITE, AT_SIZE(USART_ICR, 4), part_random(r, 256)};
	}
	if (kind < 55U) {
		return (PartEvent){WRITE, AT_SIZE(USART_RQR, 4), part_random(r, 32)};
	}
	if (kind < 66U) {
		return (PartEvent){WRITE, AT_SIZE(USART_TDR, part_random(r, 4) ? 1 : 4), part_random(r, 512)};
	}
	if (kind < 74U) {
		return (PartEvent){READ, AT_SIZE(USART_RDR, 1), 0};
	}
	if (kind < 78U) {
		return (PartEvent){READ, AT_SIZE(USART_ISR, 4), 0};
	}
	if (f->p->bus) {
		static const uint32 widths[] = {8, 8, 8, 8, 7, 9};
		uint32 age = part_random(r, 3) ? 0U : part_random(r, 4000), least = f->o.clock < age ? 0U : age;
		uint32 mine = line_of(f).data_bits, bits = part_random(r, 5) ? mine : PART_PICK(r, widths);
		uint32 baud = part_random(r, 5) ? line_of(f).baud : PART_PICK(r, speeds);
		return (PartEvent){ARRIVE, part_random(r, 512), FRAME(least, baud & 0xffffffU, bits, part_random(r, 5) ? parity_of(f) : part_random(r, 3))};
	}
	if (f->p->link != NO_LINK && kind < 92U) {
		return (PartEvent){LINK, part_random(r, 256), 0};
	}
	if (f->p->con) {
		return kind < 88U ? (PartEvent){DEBUG, part_random(r, 256), 1U + part_random(r, 3)} :
			kind < 97U ? (PartEvent){KEY, part_random(r, 256), part_random(r, 3) ? 0U : part_random(r, 5000)} :
			(PartEvent){APPEND, part_random(r, 256), 0};
	}
	return (PartEvent){SEND, part_random(r, 256), part_random(r, 30) ? 1U + part_random(r, 3) : 1030U};
}

/* The table of the specification */

#define ON 13U
#define AFTER(clocks, result, told) {clocks, {TICK, 0, 0}, result, told}
#define W(offset, value, told) {0, {WRITE, AT_SIZE(USART_##offset, 4), (uint32)(value)}, 0, told}
#define WS(offset, size, value, told) {0, {WRITE, AT_SIZE(offset, size), value}, 0, told}
#define R(offset, value) {0, {READ, AT_SIZE(USART_##offset, 4), 0}, (uint32)(value), "e0"}
#define RS(offset, size, value) {0, {READ, AT_SIZE(offset, size), 0}, value, "e0"}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define SET_HANDLER(active) {0, {HANDLER, active, 0}, 0, ""}
#define SET_DMA(words, takes, echo) {0, {DMA, words, (takes) | (echo) << 8}, 0, ""}
#define FROM_CHIP(byte, count, taken) {0, {SEND, byte, count}, taken, ""}
#define FROM_DEBUGGER(byte, count, taken) {0, {DEBUG, byte, count}, taken, ""}
#define TYPED(byte, age) {0, {KEY, byte, age}, 0, ""}
#define ADDED(byte) {0, {APPEND, byte, 0}, 0, ""}
#define FROM_LINK(byte) {0, {LINK, byte, 0}, 0, ""}
#define FROM_BUS(byte, told) {0, {ARRIVE, byte, FRAME(0, 100000, 8, 0)}, 0, told}
#define FROM_BUS_AS(byte, age, baud, bits, told) {0, {ARRIVE, byte, FRAME(age, baud, bits, 0)}, 0, told}
#define DO_RESET {0, {RESET, 0, 0}, 0, ""}
/* 100000 baud, 8N1: 4000 clocks for a character. The idle frame is over, and TCBGT clear. */
#define UP W(BRR, 100, ""), W(ICR, 0x80, ""), W(CR1, ON, ""), AFTER(4000, -1, "")
#define UP_BUS(more) W(BRR, 100, ""), W(ICR, 0x80, ""), W(CR1, ON | (more), "m1"), AFTER(4000, -1, "")
#define UP_FIFO W(BRR, 100, ""), W(CR1, ON | FIFOEN, ""), AFTER(4000, -1, "")
#define ACKS (TEACK | REACK)
#define FREE (ACKS | TC | TXE)
#define FREE_FIFO (FREE | TXFE | TXFT)
#define W4(a) W(TDR, a, ""), W(TDR, (a) + 1, ""), W(TDR, (a) + 2, ""), W(TDR, (a) + 3, "")
#define BUS4(a) FROM_BUS(a, ""), FROM_BUS((a) + 1, ""), FROM_BUS((a) + 2, ""), FROM_BUS((a) + 3, "")

static const PartStep f01[] = {
	R(ISR, TCBGT | TC | TXE), W(ICR, 0x87, ""), R(ISR, TC | TXE), R(BRR, 0), R(TDR, 0), R(RDR, 0), R(ICR, 0), R(RQR, 0), UP, W(TDR, 0x41, ""),
	DO_RESET, R(ISR, TCBGT | TC | TXE), R(CR1, 0), R(TDR, 0), AFTER(9000, -1, "")
};
static const PartStep f01_h7[] = {R(ISR, TC | TXE), RS(PRESC, 4, 0)};
static const PartStep f02[] = {
	W(CR1, FIFOEN, ""), R(ISR, TXFE | TC | TXE), WS(PRESC, 4, 1, ""), W(BRR, 50, ""), W(CR1, FIFOEN | ON, ""), R(ISR, FREE_FIFO), WS(PRESC, 4, 2, ""),
	RS(PRESC, 4, 1), AFTER(3999, 1, "y0"), AFTER(1, -1, ""), W(TDR, 0x41, ""), AFTER(3999, 1, "y0"), AFTER(1, -1, "o65"), W(CR1, FIFOEN | RE | TE, ""),
	R(ISR, TXFE | TC | TXE), R(CR1, FIFOEN | RE | TE), RS(PRESC, 4, 1)
};
static const PartStep f03[] = {
	W(BRR, 100, ""), W(CR1, ON, ""), W(TDR, 0x41, ""), R(ISR, ACKS), AFTER(3999, 1, "y0"), AFTER(1, 4000, "y0"), R(ISR, ACKS | TXE),
	AFTER(4000, -1, "o65"), R(ISR, FREE)
};
static const PartStep f04[] = {
	UP, W(TDR, 0x41, ""), AFTER(2000, 2000, "y0"), W(TDR, 0x42, ""), R(TDR, 0x42), R(ISR, ACKS), AFTER(1999, 1, "y0"), AFTER(1, 4000, "o65 y0"),
	R(ISR, ACKS | TXE), AFTER(4000, -1, "o66"), R(ISR, FREE), W(TDR, REFUSED, ""), W(BRR, 50, ""), W(TDR, 1, ""), AFTER(4000, 2000, "o255 y0"),
	AFTER(2000, -1, "o1")
};
static const PartStep f05[] = {
	W(BRR, 100, ""), W(CR2, 0x2000, ""), W(CR1, ON | PCE, ""), AFTER(4400, -1, ""), W(TDR, 0x81, ""), FROM_CHIP(1, 1, 1), AFTER(4400, -1, "o1"),
	R(RDR, 0x81), W(CR1, 0, ""), W(CR2, 0, ""), W(CR1, ON | M1 | PCE | PS, ""), AFTER(3600, -1, ""), FROM_CHIP(3, 1, 1), AFTER(3600, -1, ""),
	R(RDR, 0x43)
};
static const PartStep f05_bus[] = {
	W(BRR, 100, ""), W(CR1, ON | M0, "m1"), AFTER(4400, -1, ""), W(TDR, 0x1fe, "b510 s4400 z4400 u100000 p902"), R(TDR, 0x1fe),
	FROM_BUS_AS(0x1ff, 100, 100000, 9, ""), R(RDR, 0x1ff), W(TDR, 7, "e0"), AFTER(0, 4400, "y0"), AFTER(4400, -1, "b7 s8800 z4400 u100000 p902 y0")
};
static const PartStep f06[] = {
	W(BRR, 0xc1, ""), W(CR1, ON | FIFOEN | OVER8, ""), AFTER(3880, -1, ""), W4(1), AFTER(3880, 3880, "o1 y0"), AFTER(3880, 3880, "o2 y0"),
	AFTER(7760, -1, "o3 o4")
};
static const PartStep f07[] = {
	UP, W(TDR, 0x41, ""), FROM_CHIP(0x22, 1, 1), AFTER(1200, 2800, "y0"), FROM_CHIP(0x33, 1, 1), AFTER(2799, 1, "y0"), R(ISR, ACKS | BUSY | TXE),
	AFTER(1, 4000, "o65"), R(ISR, FREE | BUSY | RXNE), R(RDR, 0x22), AFTER(4000, -1, ""), R(ISR, FREE | RXNE), R(RDR, 0x33)
};
static const PartStep f08[] = {
	UP, FROM_CHIP(1, 2, 2), AFTER(4000, 4000, ""), AFTER(4000, -1, ""), R(ISR, FREE | RXNE | ORE), R(RDR, 1), R(RDR, 1), R(ISR, FREE | ORE),
	W(ICR, 8, ""), R(ISR, FREE)
};
static const PartStep f09[] = {
	UP, FROM_CHIP(1, 1, 1), AFTER(4400, -1, ""), R(RDR, 1), AFTER(3200, -1, ""), FROM_CHIP(2, 1, 1), AFTER(400, 3600, ""), R(ISR, FREE | BUSY),
	AFTER(3600, -1, ""), R(RDR, 2), W(CR1, ON | IDLEIE, ""), AFTER(3999, 1, ""), AFTER(1, -1, "i1 y0"), R(ISR, FREE | IDLE), W(ICR, IDLE, ""),
	AFTER(1, -1, ""), AFTER(8000, -1, ""), R(ISR, FREE)
};
static const PartStep f10[] = {
	UP, FROM_CHIP(1, 2, 2), AFTER(8000, -1, ""), R(RDR, 1), W(CR3, EIE, ""), AFTER(1, -1, "i1 y0"), W(CR3, 0, ""), W(CR1, ON | RXNEIE, ""),
	AFTER(1, -1, "a0 i1 y0"), SET_HANDLER(1), AFTER(1, -1, "a1 y0"), W(ICR, ORE, ""), AFTER(1, -1, "")
};
static const PartStep f11[] = {
	UP, FROM_CHIP(1, 3, 3), AFTER(4000, 4000, ""), AFTER(4000, 4000, ""), W(RQR, 8, ""), R(ISR, FREE | BUSY | ORE), R(RQR, 0), R(RDR, 1),
	AFTER(4000, -1, ""), R(RDR, 3)
};
static const PartStep f12[] = {
	UP_FIFO, W4(1), W4(5), W4(9), W4(13), W(TDR, 17, ""), R(ISR, ACKS), AFTER(2000, 2000, "y0"), W(RQR, 16, ""), R(ISR, ACKS | TXE | TXFE | TXFT),
	W(ICR, 0x20, ""), R(ISR, ACKS | TXE | TXFT), AFTER(2000, -1, "o1"), R(ISR, FREE | TXFT), W(TDR, 1, ""), R(ISR, ACKS | TXE | TXFE | TXFT)
};
static const PartStep f13[] = {
	UP_BUS(FIFOEN), BUS4(1), BUS4(5), BUS4(9), BUS4(13), R(ISR, FREE_FIFO | RXNE | RXFT | RXFF), FROM_BUS(17, "w2"), R(RDR, 1),
	R(ISR, FREE_FIFO | RXNE | RXFT | ORE), R(RDR, 2), W(RQR, 8, ""), R(ISR, FREE_FIFO | ORE), FROM_BUS(18, ""), R(RDR, 18)
};
static const PartStep f14[] = {
	W(CR3, 0x22000000, ""), UP_FIFO, W4(1), W4(5), W4(9), W(TDR, 13, ""), W(TDR, 14, ""), W(CR3, 0x22000000 | TXFTIE, ""), AFTER(0, 4000, "y0"),
	AFTER(4000, 4000, "o1 i1 y0"), W(TDR, 15, ""), AFTER(0, 4000, "y0"), W(RQR, 16, ""), W(CR3, 0x22000000 | RXFTIE, ""), FROM_CHIP(1, 16, 16),
	AFTER(12000, 4000, "o2"), AFTER(4000, 4000, "i1 y0"), R(RDR, 1), AFTER(0, 4000, ""), W(CR3, 0x22000000, ""), W(CR1, ON | FIFOEN | RXFFIE, ""),
	FROM_CHIP(17, 1, 1), AFTER(48000, 4000, ""), AFTER(4000, -1, "i1 y0"), R(RDR, 2), W(CR1, ON | FIFOEN | TXFEIE, ""), AFTER(1, -1, "i1 y0")
};
static const PartStep f15[] = {
	UP, SET_DMA(2, 5, 0), W(CR3, DMAR | DMAT, "t1 t0"), FROM_CHIP(7, 1, 1), AFTER(4000, 4000, "o97 r1 e0 r0 t1 v7 y0"), AFTER(4000, -1, "o96"),
	R(ISR, FREE | IDLE)
};
static const PartStep f16[] = {
	UP, W(TDR, 0x41, ""), FROM_CHIP(9, 1, 1), AFTER(2000, 2000, "y0"), W(CR1, RE | TE, ""), W(TDR, 5, ""), FROM_CHIP(8, 1, 1),
	R(ISR, TCBGT | TC | TXE), R(TDR, 0x41), W(CR1, ON, ""), AFTER(8000, -1, ""), R(ISR, FREE | TCBGT)
};
static const PartStep f17[] = {
	UP, W(TDR, 0x41, ""), AFTER(4000, -1, "o65"), W(ICR, TC, ""), R(ISR, ACKS | TXE), W(CR1, UE | RE, ""), R(ISR, REACK | TC | TXE),
	FROM_CHIP(3, 1, 1), AFTER(2000, 2000, ""), W(CR1, UE, ""), AFTER(4000, -1, ""), R(ISR, TC | TXE), W(CR1, ON, ""), AFTER(4000, -1, ""),
	W(TDR, 0x42, ""), W(CR1, UE | RE, ""), AFTER(4000, -1, "o66"), R(ISR, REACK | TC | TXE)
};
#define TRY(brr, cr2, cr1, byte, read) W(CR1, 0, ""), W(BRR, brr, ""), W(CR2, cr2, ""), W(CR1, ON | (cr1), ""), FROM_CHIP(byte, 1, 1), \
	AFTER(5000, -1, ""), R(RDR, read)
static const PartStep f18[] = {
	TRY(200, 0, 0, 1, 1), TRY(194, 0, 0, 2, 1), TRY(206, 0, 0, 3, 3), TRY(208, 0, 0, 4, 3), TRY(200, 0, M0 | PCE, 5, 3), TRY(200, 0x2000, 0, 6, 3),
	TRY(200, 0x10000, 0, 7, 3), TRY(0x10000, 0, 0, 8, 3), TRY(200, 0x8000, 0, 9, 9)
};
static const PartStep f19[] = {
	W(BRR, 100, ""), W(CR1, ON, "m1"), AFTER(10, -1, "y0"), W(CR1, UE, "m0"), AFTER(1, -1, "y0"), W(CR1, ON, "m1"), AFTER(3989, -1, ""),
	FROM_BUS_AS(1, 3990, 100000, 8, ""), R(RDR, 0), FROM_BUS_AS(2, 100, 50000, 8, "w1"), FROM_BUS_AS(3, 100, 100000, 7, ""), FROM_BUS(4, ""),
	R(RDR, 4), DO_RESET, W(BRR, 100, ""), W(CR1, ON, "m1"), FROM_BUS_AS(5, 0, 50000, 8, "w1"), W(CR1, UE, "m0"), FROM_BUS(6, ""), R(RDR, 0)
};
static const PartStep f20[] = {
	W(BRR, 100, ""), FROM_DEBUGGER(97, 1, 1), AFTER(1000, -1, ""), W(CR1, ON, ""), AFTER(0, -1, "y0"), R(RDR, 97), AFTER(4000, -1, ""),
	R(RDR, 102), TYPED(120, 4001), AFTER(4000, 1000000, "k1000"), TYPED(121, 0), AFTER(1, 999999, "k1000"), R(RDR, 121), ADDED(103),
	AFTER(10, 3990, ""), AFTER(1000000, -1, ""), R(RDR, 103), AFTER(4000, 1000000, "k1000")
};
static const PartStep f21[] = {
	W(BRR, 100, ""), W(CR1, ON, ""), TYPED(107, 0), AFTER(79999, 1, ""), AFTER(1, -1, "k0"), R(RDR, 107), W(TDR, 97, "c97 f97"),
	AFTER(0, 4000, ""), R(ISR, FREE), W(CR1, UE, ""), TYPED(111, 0), AFTER(10, -1, ""), W(CR1, ON, ""), AFTER(4000, -1, "k80010"),
	TYPED(110, 0), AFTER(1, -1, "k80010"), R(RDR, 110)
};
static const PartStep f22[] = {
	UP, W(TDR, 0x41, ""), AFTER(2000, 2000, "y0"), W(BRR, 50, ""), W(TDR, 0x42, ""), AFTER(2000, 2000, "o65 y0"), AFTER(2000, -1, "o66"),
	W(CR1, ON | OVER8, ""), W(BRR, 0, ""), W(TDR, 1, ""), AFTER(40, -1, "o1")
};
static const PartStep f23[] = {
	W(CR1, 0x1234000c, ""), RS(USART_CR1, 1, 0x1234000c), RS(USART_CR1 + 2, 1, 0x1234), WS(USART_CR2 + 1, 1, 0xab, ""), R(CR2, 0xab00), W(CR2, 0, ""),
	W(GTPR, 0x1234, ""), W(RTOR, 0x89abcdef, ""), R(GTPR, 0x1234), R(RTOR, 0x89abcdef), UP, FROM_CHIP(5, 1, 1), AFTER(4000, -1, ""),
	RS(USART_RDR + 1, 1, 0), R(ISR, FREE), R(RDR, 5), WS(USART_TDR + 1, 1, 1, ""), R(TDR, 0x100), W(ISR, 0, ""), W(RDR, 9, ""), R(RDR, 5),
	WS(PRESC, 4, 1, ""), RS(PRESC, 4, 0), RS(0x3fc, 4, 0), BAD(READ, USART_ISR, 3), BAD(WRITE, USART_CR1, 0), BAD(READ, 0x400, 4),
	BAD(WRITE, -4, 4), BAD(READ_NULL, USART_RDR, 4)
};
static const PartStep f24[] = {
	W(CR3, OVRDIS, ""), UP_BUS(FIFOEN), FROM_BUS(1, ""), FROM_BUS(2, ""), FROM_BUS(3, ""), R(RDR, 3), R(ISR, FREE_FIFO)
};
static const PartStep f25[] = {
	UP, FROM_CHIP(9, 1, 1), AFTER(4000, -1, ""), SET_DMA(2, 1, 1), W(CR3, DMAR | DMAT, "r1 e0 t1 t0 r0 v9"), R(TDR, 9),
	AFTER(4000, 4000, "o97 t1 y0"), AFTER(4000, -1, "o9")
};
static const PartStep f26[] = {
	W(BRR, 100, ""), W(CR1, ON, ""), AFTER(100000, -1, "k0"), FROM_DEBUGGER(1, 2, 2), AFTER(0, -1, ""), R(RDR, 1), AFTER(0, 4000, ""),
	R(ISR, FREE | TCBGT), AFTER(4000, -1, ""), R(RDR, 2)
};
static const PartStep f26_old[] = {
	W(BRR, 100, ""), W(CR1, ON, ""), AFTER(20000, -1, ""), R(RDR, 102), AFTER(4000, 1000000, ""), FROM_DEBUGGER(5, 1, 1), AFTER(10, 999990, ""),
	AFTER(999990, -1, ""), R(RDR, 5)
};
static const PartStep f27[] = {
	UP, W(CR1, ON | TXEIE, ""), SET_HANDLER(1), AFTER(0, -1, "i1 y0"), AFTER(1, -1, "a1 y0"), SET_HANDLER(0), AFTER(1, -1, "a0 i1 y0"),
	SET_HANDLER(1), W(CR1, ON | TCIE, ""), AFTER(1, -1, "i1 y0"), W(CR1, RE | TE, ""), AFTER(1, -1, "y0"), W(CR3, TCBGTIE, ""), W(CR1, ON, ""),
	AFTER(4000, -1, "i1 y0"), W(TDR, 1, ""), AFTER(1, 3999, "y0")
};
static const PartStep f28[] = {
	W(BRR, 100, ""), W(CR1, UE | TE, ""), AFTER(4000, -1, ""), W(TDR, 1, "c1"), W(TDR, 2, ""), AFTER(0, -1, "y0"), W(CR1, UE | TE | TCIE, ""),
	AFTER(0, 8000, "y0"), W(CR1, UE | TE | TXEIE, ""), AFTER(0, 4000, "y0"), W(CR1, UE | TE, ""), W(CR3, DMAT, ""), AFTER(0, 4000, "y0"),
	AFTER(12000, -1, "c2 t1")
};
static const PartStep f29[] = {
	UP, FROM_CHIP(0, 1030, 1025), AFTER(4000, 4000, ""), R(RDR, 0), AFTER(4000, 4000, ""), R(RDR, 1), W(CR1, UE, ""), FROM_CHIP(0, 1030, 1030)
};
static const PartStep f29_keys[] = {FROM_DEBUGGER(0, 1030, 1024)};
static const PartStep f30[] = {
	W(BRR, 100, ""), W(CR1, ON, ""), AFTER(4000, -1, "q0 y0"), W(TDR, 65, "n65"), FROM_LINK(7), AFTER(0, 4000, "q0 y0"), AFTER(4000, -1, "q0 y0"),
	R(RDR, 7)
};
static const PartStep f30_udp[] = {
	W(BRR, 100, ""), W(CR1, ON, ""), AFTER(2000, -1, "q40000 y0"), W(BRR, 200, ""), AFTER(0, -1, "q64000 y0")
};
static const PartStep f31[] = {
	UP, W(TDR, 65, ""), W(TDR, 66, ""), W(TDR, 67, ""), W(RQR, 16, ""), AFTER(4000, 4000, "o65 y0"), AFTER(4000, -1, "o67")
};
static const PartStep f32[] = {
	UP_BUS(0), W(TDR, 65, "c65 f65 b65 s4000 z4000 u100000 p802"), FROM_BUS(1, ""), FROM_BUS(2, "w2"), FROM_BUS(3, ""), FROM_DEBUGGER(1, 1, 0),
	W(CR3, DMAR, "r1"), {0, {READ, AT_SIZE(USART_RDR, 4), 0}, 1, "e0 r0"}
};
static const PartStep f33[] = {
	UP_BUS(FIFOEN), BUS4(1), SET_DMA(0, 9, 0), W(CR3, DMAR, "r1 e0 v1 e0 v2 e0 v3 e0 r0 v4")
};
static const PartStep f34[] = {W(CR1, UE, ""), W(CR3, DMAT, "t1"), W(CR3, 0, "t0")};
static const PartStep f34_off[] = {W(BRR, 100, ""), W(CR1, ON, ""), W(CR3, DMAT, ""), AFTER(4000, -1, "")};
static const PartStep f35[] = {W(CR1, ON, ""), FROM_CHIP(1, 1, 0), W(CR1, 0, ""), FROM_CHIP(1, 1, 1)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01 F7", CHIP, f01), PART_SCRIPT("F01 H7", CHIP_H7, f01_h7), PART_SCRIPT("F02", CHIP_H7, f02), PART_SCRIPT("F03", CHIP, f03),
	PART_SCRIPT("F04", CHIP, f04), PART_SCRIPT("F05", CHIP, f05), PART_SCRIPT("F05 bus", BUS_H7, f05_bus), PART_SCRIPT("F06", CHIP_H7, f06),
	PART_SCRIPT("F07", CHIP, f07), PART_SCRIPT("F08", CHIP, f08), PART_SCRIPT("F09", CHIP, f09), PART_SCRIPT("F10", CHIP, f10),
	PART_SCRIPT("F11", CHIP, f11), PART_SCRIPT("F12", CHIP_H7, f12), PART_SCRIPT("F13", BUS_H7, f13), PART_SCRIPT("F14", CHIP_H7, f14),
	PART_SCRIPT("F15", CHIP, f15), PART_SCRIPT("F16", CHIP, f16), PART_SCRIPT("F17", CHIP, f17), PART_SCRIPT("F18", PEER, f18),
	PART_SCRIPT("F19", BUS_H7, f19), PART_SCRIPT("F20", TERMINAL, f20), PART_SCRIPT("F21", INSTANT, f21), PART_SCRIPT("F22", CHIP, f22),
	PART_SCRIPT("F23", CHIP, f23), PART_SCRIPT("F24", BUS_H7, f24), PART_SCRIPT("F25", CHIP, f25), PART_SCRIPT("F26", INSTANT, f26),
	PART_SCRIPT("F26 old", OLD, f26_old), PART_SCRIPT("F27", CHIP, f27), PART_SCRIPT("F28", TERMINAL, f28), PART_SLOW_SCRIPT("F29", CHIP, f29),
	PART_SLOW_SCRIPT("F29 keys", INSTANT, f29_keys), PART_SCRIPT("F30 TCP", TCP, f30), PART_SCRIPT("F30 UDP", UDP, f30_udp),
	PART_SCRIPT("F31", CHIP, f31), PART_SCRIPT("F32", BUS, f32), PART_SCRIPT("F33", BUS_H7, f33), PART_SCRIPT("F34", CHIP, f34),
	PART_SCRIPT("F34 off", PEER, f34_off), PART_SCRIPT("F35", TERMINAL, f35)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->tx_count != 0U && f->end > t)
AT(s02, f->ore && f->rx_count != 0U)
AT(s03, f->p->bus && f->q_count > 2U)
AT(s04, f->p->term && on(f, RE) && f->gate > t && f->gate > f->next)
AT(s05, f->p->file && f->poll > t && f->position > 1U)
AT(s06, f->p->term && on(f, RE) && f->o.key && f->o.stamp < f->since)
AT(s07, f->seen != 0U && f->o.handler)
AT(s08, f->seen != causes(f))
AT(s09, f->out != AT_REST && f->end <= t)
AT(s10, f->bad && f->lost)
AT(s11, !(f->word[0] & UE) && f->last != 0U && f->front != 0U)
AT(s12, !f->tc && f->out == AT_REST)
AT(s13, f->q_count == QUEUE)
AT(s14, f->sent_r && f->sent_t)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}, {"S13", s13}, {"S14", s14}
};

static const PartKnown known[] = {
	{"N1", "#282"}, {"N2", "#318"}, {"N3", "#282"}, {"N5", "#318"}, {"N6", "#318"}, {"N7", "#318"}, {"N8", "#318"}, {"N9", "#318"},
	{"N10", "#318"}, {"N11", "#318"}, {"N12", "#318"}, {"N13", "#318"}, {"N14", "#318"}, {"N15", "#318"}, {"N16", "#318"}, {"N17", "#318"},
	{"N19", "#318"}
};

static const PartNeedless needless[] = {
	{"refuse DEVICE_CONFIG_STM#_UART_RX_FILE: what was read of it has to be the same, the rest can differ",
		"another file does no harm, but the run would not be the same"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 7, 400, 2000, 3999, 4000, 4001, 12000, 90000};
	static const char *const each[] = {"regs", NULL};
	static const char *const checks[] = {"beginning", NULL};
	const PartCheck check = {
		.name = "stm32-uart", .state = &uart_state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance_of,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits,
		.wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known), .needless = needless,
		.needless_count = PART_COUNT(needless), .checks = checks, .each = each
	};
	return part_check_main(&check, argc, argv);
}
