/* What is around the SPI controllers of the STM32 and the BCM2835: two chips behind GPIO lines, a DMA, and the CPU's interrupt.
 * SPDX-License-Identifier: MIT
 */
#ifndef STM32_SPI_WORLD_H
#define STM32_SPI_WORLD_H

#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

/* The lines of the bus are those of spi-bus.md. */
#undef L
#define L(id) ((void)0)
#include "spi_bus_formula.h"
#undef L
#define L(id) part_line(LINE_##id)

enum { TICK, RESET, READ, READ_NULL, WRITE, PIN, HANDLER, DMA };

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* The DMA answers within the call. It writes so many items while the controller asks, and reads each that is there. With
 * mode SWITCH_OFF a received item also makes it clear both enables, as a stream does that writes to the controller. */
enum { PASSIVE, MOVE, SWITCH_OFF };
typedef uint64 (*SpiPort)(void *context, const PartEvent *event);
typedef struct {
	uint32 out, in, enables;	/* where the data goes, comes from, and the byte with both enables */
	unsigned mode, size, words;
	std_bool high[2], busy[2];
} SpiDma;

static void spi_dma_told(SpiDma *d, std_bool transmit, std_bool high, SpiPort port, void *context)
{
	part_output(transmit ? 't' : 'r', high);
	d->high[transmit] = high;
	if (d->mode == PASSIVE || d->busy[transmit]) {
		return;
	}
	d->busy[transmit] = TRUE;
	while (d->high[transmit] && (!transmit || d->words > 0U)) {
		if (transmit) {
			d->words--;
			(void)port(context, &(PartEvent){WRITE, AT_SIZE(d->out, d->size), (0x30U + d->words) * 0x01010101U});
			continue;
		}
		part_output('v', port(context, &(PartEvent){READ, AT_SIZE(d->in, d->size), 0}));
		if (d->mode == SWITCH_OFF) {
			(void)port(context, &(PartEvent){WRITE, AT_SIZE(d->enables, 1), 0});
			break;
		}
	}
	d->busy[transmit] = FALSE;
}

static void spi_dma_set(SpiDma *d, const PartEvent *e)
{
	d->mode = (unsigned)e->a & 0xffU;
	d->size = (unsigned)e->a >> 8;
	d->words = (unsigned)e->b;
}
#define DMA_MODE(mode, size) ((mode) | (size) << 8)

typedef struct {
	const AthrillDeviceModelOps *model;
	void *spi;
	uint32 base;
	uint64 clock;
	std_bool handler;
	std_bool dmas;			/* the node has the property. Only the BCM2835 looks */
	SpiDma dma;
	AthrillDeviceNode node;
	AthrillDeviceGpioEdge edge[2];
	void *edge_context[2];
} World;

static sint32 spi_get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	if (strcmp(name, "dmas") == 0) {
		return ((World *)context)->dmas && index == 0U ? 0 : -1;
	}
	*value = index == 0U ? ((World *)context)->base : 0x400U;
	return strcmp(name, "reg") == 0 && index < 2U ? 0 : -1;
}

static sint32 spi_get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	part_touch();
	*address = ((World *)context)->base;
	*size = 0x400;
	return index == 0U ? 0 : -1;
}

static uint64 spi_now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static void spi_end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static sint32 spi_irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(line.value == 35U ? 'i' : 'x', high);
	return 0;
}

static std_bool spi_irq_active(void *context, AthrillDeviceIrqLine line)
{
	std_bool active = ((World *)context)->handler;
	part_output(line.value == 35U ? 'a' : 'x', active);
	return active;
}

static sint32 spi_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	part_touch();
	line->value = 35;
	return index == 0U ? 0 : -1;
}

static void spi_chip_select(void *instance, std_bool selected)
{
	spi_bus_told(selected ? 's' : 'd', *(const unsigned *)instance, 0);
}

static uint8 spi_chip_exchange(void *instance, uint8 byte)
{
	unsigned number = *(const unsigned *)instance;
	spi_bus_told('b', number, byte);
	return spi_bus_reply(number, byte);
}

static sint32 spi_chip(void *context, uint32 number, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const unsigned numbers[] = {0, 1};
	static const AthrillDeviceSpiPeripheralOps chip = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), spi_chip_select, spi_chip_exchange
	};
	(void)context;
	part_touch();
	if (number > 1U) {
		return -1;
	}
	*ops = &chip;
	*instance = (void *)(uintptr_t)&numbers[number];
	return 0;
}

static sint32 spi_gpio(void *context, const char *name, uint32 number, AthrillDeviceGpioLine *line)
{
	(void)context;
	(void)name;
	part_touch();
	line->value = number;
	return 0;
}

static sint32 spi_watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	World *w = context;
	part_touch();
	w->edge[line.value] = edge;
	w->edge_context[line.value] = instance;
	return 0;
}

static uint64 spi_port(void *context, const PartEvent *e)
{
	World *w = context;
	uint64 slot = 0, address = w->base + offset_of(e);
	if (e->op == WRITE) {
		return (uint64)(int64_t)w->model->mmio->write(w->spi, address, size_of(e), e->b);
	}
	return w->model->mmio->read(w->spi, address, size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
}

static sint32 spi_dma_request(void *context, const char *name, std_bool high)
{
	World *w = context;
	spi_dma_told(&w->dma, name[0] == 't', high, spi_port, w);
	return 0;
}

static World *spi_open_node(const AthrillDeviceModelOps *model, const char *compatible, uint32 base, SpiDma dma, std_bool dmas)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = spi_now, .end_batch = spi_end_batch, .irq_set = spi_irq_set, .irq_is_active = spi_irq_active
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = spi_get_u32, .get_reg = spi_get_reg };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = spi_interrupt, .get_spi_peripheral = spi_chip,
		.get_gpio = spi_gpio, .watch_gpio = spi_watch, .dma_request = spi_dma_request
	};
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->model = model;
	w->base = base;
	w->dma = dma;
	w->dmas = dmas;
	w->node = (AthrillDeviceNode){ .path = "/spi", .matched_compatible = compatible, .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->spi) != 0 || model->connect(w->spi, &connect) != 0 || model->reset(w->spi) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static inline World *spi_open(const AthrillDeviceModelOps *model, const char *compatible, uint32 base, SpiDma dma)
{
	return spi_open_node(model, compatible, base, dma, FALSE);
}

static void close_world(void *world)
{
	World *w = world;
	w->model->destroy(w->spi);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->spi; }

static void carry(void *from, void *to)
{
	const World *a = from;
	World *b = to;
	b->clock = a->clock;
	b->handler = a->handler;
	b->dma = a->dma;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (w->model->tick != NULL) {
			AthrillDeviceTickResult result = { .can_skip = FALSE };
			if (w->model->tick(w->spi, clock, &result) != 0 || !result.can_skip || result.next_event_interval != ATHRILL_DEVICE_NO_EVENT) {
				part_fail("the tick does something");
			}
		}
		return 0;
	case RESET:
		return (uint64)(int64_t)w->model->reset(w->spi);
	case PIN:
		w->edge[e->a](w->edge_context[e->a], e->b != 0U);
		return 0;
	case HANDLER:
		w->handler = e->a != 0U;
		return 0;
	case DMA:
		spi_dma_set(&w->dma, e);
		return 0;
	default:
		return spi_port(w, e);
	}
}

/* The two chips in F */
static void spi_bus_start(BusF *bus)
{
	bus->count = 2;
	for (unsigned i = 0; i < 2U; i++) {
		bus->chip[i].number = i;
		bus->chip[i].gpio = TRUE;
	}
}

static uint32 low_bits(unsigned n) { return n >= 32U ? UINT32_MAX : (1U << n) - 1U; }

static uint32 reversed(uint32 value, unsigned n)
{
	uint32 result = 0;
	for (unsigned i = 0; i < n; i++) {
		result |= (value >> i & 1U) << (n - 1U - i);
	}
	return result;
}

/* One frame of g bytes on the wire, high byte first. The first bit of the wire is the highest one of n, or the lowest. */
static uint32 spi_frame(BusF *bus, uint32 frame, unsigned g, unsigned n, std_bool lowest_first, uint64 clock)
{
	uint32 answer = 0;
	frame &= low_bits(n);
	frame = lowest_first ? reversed(frame, n) : frame;
	for (unsigned j = g; j-- > 0U;) {
		answer |= (uint32)spi_bus_f_exchange(bus, (uint8)(frame >> (8U * j)), clock) << (8U * j);
	}
	answer &= low_bits(n);
	return lowest_first ? reversed(answer, n) : answer;
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

#endif
