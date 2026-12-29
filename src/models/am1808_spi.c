/* AM1808 SPI master. SPRUH82C 29.2.13, 29.3.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"
#include "spi_bus.h"

#include <stdlib.h>
#include <string.h>

enum {
	GCR0 = 0, GCR1 = 4, INT = 8, LEVEL = 0xc, FLAGS = 0x10,
	FUNCTION = 0x14, DIRECTION = 0x18, INPUT = 0x1c, OUTPUT = 0x20,
	SET = 0x24, CLEAR = 0x28, DATA0 = 0x38, DATA1 = 0x3c,
	BUFFER = 0x40, EMULATION = 0x44, DELAY = 0x48, DEFAULT = 0x4c,
	FORMAT = 0x50, VECTOR = 0x64
};

enum {
	ENABLE = 1 << 24, LOOPBACK = 1 << 16, POWERDOWN = 1 << 8, DMA = 1 << 16,
	TX = 1 << 9, RX = 1 << 8, OVERRUN = 1 << 6, ERRORS = 0x1f,
	HOLD = 1 << 28, WORD_DELAY = 1 << 26, LSB_FIRST = 1 << 20, NO_DELAY = 1 << 18
};

typedef struct {
	Am1808Device device;
	SpiBus bus;
	AthrillDeviceIrqLine irq;
	AthrillClockRate rate;
	uint64 frequency, due, rest;
	uint32 registers[26];
	uint32 shift, format, queued;
	uint16 receive, backup;
	uint8 selects;
	std_bool busy, full, backup_full, irq_level, releasing;
	Am1808DmaEvent tx_event, rx_event;
} Spi;

static std_bool enabled(const Spi *s)
{
	return (s->registers[GCR1 / 4] & (ENABLE | POWERDOWN | 3)) == (ENABLE | 3);
}

static void interrupt(Spi *s)
{
	uint32 *r = s->registers;
	std_bool active = (r[FLAGS / 4] & r[INT / 4] & r[LEVEL / 4]) != 0;
	if (active != s->irq_level) {
		s->irq_level = active;
		s->device.target_ops->irq_set(s->device.target, s->irq, active);
	}
}

static void request(Spi *s, std_bool transmit)
{
	if (enabled(s) && (s->registers[INT / 4] & DMA)) {
		am1808_dma_event(&s->device, transmit ? &s->tx_event : &s->rx_event, transmit ? "tx" : "rx");
	}
}

static void select_pins(Spi *s, uint8 levels, uint64 now)
{
	s->selects = levels;
	/* In three-pin mode the external GPIO owns selection. */
	spi_bus_select(&s->bus, levels | ~s->registers[FUNCTION / 4], now);
}

static void idle_pins(Spi *s, uint64 now)
{
	select_pins(s, s->registers[DEFAULT / 4], now);
}

static void stop(Spi *s)
{
	s->busy = s->full = s->backup_full = s->releasing = FALSE;
	s->receive = s->backup = 0;
	s->shift = 0;
	s->registers[DATA1 / 4] &= 0xffff0000;
	s->registers[FLAGS / 4] = 0;
	idle_pins(s, s->device.target_ops->time_now(s->device.target));
	interrupt(s);
	am1808_reschedule(&s->device);
}

static void schedule(Spi *s, uint64 now, unsigned cycles)
{
	uint64 delay = athrill_clocks_of_counts_rest(s->rate, cycles, s->frequency, &s->rest);
	s->due = now + delay;
	am1808_reschedule(&s->device);
}

static void start(Spi *s, uint64 now)
{
	uint32 *r = s->registers;
	s->shift = s->queued;
	s->full = FALSE;
	s->busy = TRUE;
	s->format = r[FORMAT / 4 + ((s->shift >> 24) & 3)];
	unsigned bits = s->format & 31;
	unsigned divisor = ((s->format >> 8) & 255) + 1;
	unsigned cycles = bits * divisor;
	uint8 levels = s->shift >> 16;
	if (!(r[GCR1 / 4] & LOOPBACK)) {
		unsigned setup = r[DELAY / 4] >> 24;
		if (setup && ((levels ^ s->selects) & r[FUNCTION / 4] & 255) && !(s->format & NO_DELAY)) {
			cycles += setup + 2;
		}
		select_pins(s, levels, now);
	}
	schedule(s, now, cycles);
	r[FLAGS / 4] |= TX;
	interrupt(s);
	request(s, TRUE);
}

static void transmit(Spi *s, uint32 data)
{
	if (!enabled(s) || s->full) {
		return;
	}
	unsigned bits = s->registers[FORMAT / 4 + ((data >> 24) & 3)] & 31;
	if (bits < 2 || bits > 16) {
		s->registers[FLAGS / 4] |= 1;
		return;
	}
	s->registers[FLAGS / 4] &= ~TX;
	s->queued = data;
	s->full = TRUE;
	if (!s->busy && !s->releasing) {
		s->rest = s->frequency - 1;
		start(s, s->device.target_ops->time_now(s->device.target));
	}
}

static uint16 exchange(Spi *s, uint64 now)
{
	unsigned bits = s->format & 31;
	uint32 mask = (1U << bits) - 1;
	uint32 data = s->shift & mask;
	if (s->registers[GCR1 / 4] & LOOPBACK) {
		return data;
	}
	uint32 received = 0;
	for (unsigned i = 0; i < (bits + 7) / 8; i++) {
		unsigned shift = (bits > 8 && !(s->format & LSB_FIRST)) ? 8 - i * 8 : i * 8;
		received |= (uint32)spi_bus_exchange_at(&s->bus, data >> shift, now) << shift;
	}
	return received & mask;
}

static void receive(Spi *s, uint16 data)
{
	uint32 *flags = &s->registers[FLAGS / 4];
	if (*flags & RX) {
		if (s->backup_full) {
			*flags |= OVERRUN;
		}
		s->backup = data;
		s->backup_full = TRUE;
	} else {
		s->receive = data;
		*flags |= RX;
		request(s, FALSE);
	}
	interrupt(s);
}

static void consume(Spi *s)
{
	s->registers[FLAGS / 4] &= ~RX;
	if (s->backup_full) {
		s->backup_full = FALSE;
		receive(s, s->backup);
	}
	interrupt(s);
}

static void finish(Spi *s, uint64 now)
{
	uint16 data = exchange(s, now);
	unsigned delay = 0;
	if (!(s->shift & HOLD) && !(s->format & NO_DELAY) &&
	    (s->registers[FUNCTION / 4] & ~s->selects & 255)) {
		unsigned hold = (s->registers[DELAY / 4] >> 16) & 255;
		if (hold) {
			delay = hold + 1;
		}
	}
	if (s->shift & WORD_DELAY) {
		delay += (s->format >> 24) + 2;
	}
	if (delay) {
		s->releasing = TRUE;
		schedule(s, now, delay);
	}
	receive(s, data);
	s->busy = FALSE;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Spi *s = instance;
	while ((s->busy || s->releasing) && s->due <= now) {
		uint64 edge = s->due;
		if (s->busy) {
			finish(s, edge);
		} else {
			s->releasing = FALSE;
		}
		if (!s->releasing) {
			if (!(s->shift & HOLD)) {
				idle_pins(s, edge);
			}
			if (s->full) {
				start(s, edge);
			}
		}
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = s->busy || s->releasing ? s->due - now : ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static uint32 vector(Spi *s)
{
	uint32 *r = s->registers;
	uint32 pending = r[FLAGS / 4] & r[INT / 4] & r[LEVEL / 4];
	if (pending & ERRORS) {
		r[FLAGS / 4] &= ~ERRORS;
		return 0x22;
	}
	if (pending & RX) {
		consume(s);
		return 0x24;
	}
	if (pending & OVERRUN) {
		r[FLAGS / 4] &= ~OVERRUN;
		return 0x26;
	}
	return pending & TX ? 0x28 : 0;
}

static uint32 pins(Spi *s)
{
	uint32 *r = s->registers;
	uint32 levels = r[OUTPUT / 4] & r[DIRECTION / 4] & ~r[FUNCTION / 4];
	uint32 selects = r[FUNCTION / 4] & 255;
	return levels | (s->selects & selects);
}

static uint32 read_word(Spi *s, unsigned offset, std_bool data)
{
	uint32 *r = s->registers;
	switch (offset) {
	case INPUT:
	case SET:
	case CLEAR:
		return pins(s);
	case DATA0:
		return r[DATA1 / 4] & 0xffff;
	case BUFFER: {
		uint32 flags = r[FLAGS / 4];
		uint32 word = s->receive | (flags & RX ? 0 : 1U << 31) |
			(flags & OVERRUN ? 1U << 30 : 0) | (s->full ? 1U << 29 : 0);
		if (data && (flags & RX || s->backup_full)) {
			consume(s);
		}
		return word;
	}
	case EMULATION:
		return s->receive;
	case VECTOR:
		return vector(s);
	default:
		return offset <= VECTOR ? r[offset / 4] : 0;
	}
}

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Spi *s = instance;
	if (!value || !am1808_access(&s->device, address, size, 0x1000)) {
		return -1;
	}
	unsigned offset = (address - s->device.base) & ~3U;
	std_bool empty = offset == BUFFER && !(s->registers[FLAGS / 4] & RX) && !s->backup_full;
	*value = am1808_extract(read_word(s, offset, (address & 3) < 2), address, size);
	interrupt(s);
	const AthrillDeviceTargetOps *ops = s->device.target_ops;
	if (empty && ops->abi_minor >= 35 &&
	    ops->struct_size >= offsetof(AthrillDeviceTargetOps, stable_read) + sizeof(ops->stable_read) &&
	    ops->stable_read) {
		ops->stable_read(s->device.target);
	}
	return 0;
}

static void write_word(Spi *s, unsigned offset, uint64 address, uint32 size, uint32 value)
{
	uint32 *r = s->registers;
	uint32 bits = am1808_merge(0, address, size, value);
	uint32 word = am1808_merge(r[offset / 4], address, size, value);
	switch (offset) {
	case GCR1:
		r[GCR1 / 4] = word & 0x1010103;
		if (!enabled(s)) {
			stop(s);
		}
		break;
	case INT: {
		std_bool rising = !(r[INT / 4] & DMA) && (word & DMA);
		r[INT / 4] = word & 0x101035f;
		if (rising && !s->full) {
			request(s, TRUE);
		}
		break;
	}
	case LEVEL:
		r[LEVEL / 4] = word & 0x35f;
		break;
	case FLAGS:
		r[FLAGS / 4] &= ~(bits & (ERRORS | OVERRUN));
		if (bits & RX) {
			consume(s);
		}
		break;
	case FUNCTION:
		r[offset / 4] = word & 0xfff;
		select_pins(s, s->selects, s->device.target_ops->time_now(s->device.target));
		break;
	case DIRECTION:
	case OUTPUT:
		r[offset / 4] = word & 0xfff;
		break;
	case SET:
		r[OUTPUT / 4] |= bits & 0xfff;
		break;
	case CLEAR:
		r[OUTPUT / 4] &= ~bits;
		break;
	case DATA0:
	case DATA1:
		if (offset == DATA0) {
			word = am1808_merge(r[DATA1 / 4], address, size, value & 0xffff);
			word = (word & 0xffff) | (r[DATA1 / 4] & 0xffff0000);
		}
		r[DATA1 / 4] = word & 0x17ffffff;
		if ((address & 3) < 2 && enabled(s)) {
			transmit(s, r[DATA1 / 4]);
		}
		break;
	case DELAY:
		r[DELAY / 4] = word;
		break;
	case DEFAULT:
		r[DEFAULT / 4] = word & 255;
		if (!s->busy && !s->releasing && !(s->shift & HOLD)) {
			idle_pins(s, s->device.target_ops->time_now(s->device.target));
		}
		break;
	default:
		if (offset >= FORMAT && offset < FORMAT + 16) {
			r[offset / 4] = word & 0x3ff7ff1f;
		}
		break;
	}
}

static sint32 reset(void *instance)
{
	Spi *s = instance;
	memset(s->registers, 0, sizeof(s->registers));
	s->registers[DEFAULT / 4] = 255;
	stop(s);
	return 0;
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Spi *s = instance;
	if (!am1808_access(&s->device, address, size, 0x1000)) {
		return -1;
	}
	unsigned offset = (address - s->device.base) & ~3U;
	if (offset == GCR0) {
		if (am1808_merge(s->registers[0], address, size, value) & 1) {
			s->registers[0] = 1;
		} else {
			reset(s);
		}
	} else if (s->registers[0] && offset <= VECTOR) {
		write_word(s, offset, address, size, value);
		interrupt(s);
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Spi *s = calloc(1, sizeof(*s));
	if (!s || am1808_init(&s->device, args, VECTOR + 4) != 0) {
		free(s);
		return -1;
	}
	s->bus.target_ops = args->target_ops;
	s->bus.target = args->target;
	*instance = s;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Spi *s = instance;
	am1808_connect(&s->device, args);
	s->frequency = am1808_frequency(&s->device);
	s->rate.hz = s->device.target_ops->time_frequency_hz(s->device.target);
	if (!s->rate.hz || !s->frequency ||
	    args->resources->get_interrupt(args->context, NULL, 0, &s->irq) != 0) {
		return -1;
	}
	return spi_bus_connect_master(&s->bus, args);
}

static void destroy(void *instance)
{
	Spi *s = instance;
	spi_bus_destroy(&s->bus);
	free(s);
}

static void spi_fields(void *instance, const AthrillStateIo *io)
{
	Spi *s = instance;
	uint32 formats[4];

	ATHRILL_STATE_U64(io, s, due);
	ATHRILL_STATE_U64(io, s, rest);
	for (unsigned i = 0; i < sizeof(s->registers) / sizeof(s->registers[0]); i++) {
		uint32 word = ATHRILL_STATE_U32(io, s, registers[i], UINT32_MAX);
		if (i >= FORMAT / 4 && i < FORMAT / 4 + 4) {
			formats[i - FORMAT / 4] = word;
		}
	}
	ATHRILL_STATE_U32(io, s, shift, UINT32_MAX);
	uint32 format = ATHRILL_STATE_U32(io, s, format, UINT32_MAX);
	uint32 queued = ATHRILL_STATE_U32(io, s, queued, UINT32_MAX);
	ATHRILL_STATE_U16(io, s, receive, UINT16_MAX);
	ATHRILL_STATE_U16(io, s, backup, UINT16_MAX);
	ATHRILL_STATE_U8(io, s, selects, UINT8_MAX);
	std_bool busy = ATHRILL_STATE_BOOL(io, s, busy);
	std_bool full = ATHRILL_STATE_BOOL(io, s, full);
	ATHRILL_STATE_BOOL(io, s, backup_full);
	ATHRILL_STATE_BOOL(io, s, irq_level);
	ATHRILL_STATE_BOOL(io, s, releasing);
	/* A third byte in MSB order would shift by a negative amount.
	 * The queued word takes its format only when it starts. */
	uint32 next = formats[(queued >> 24) & 3];
	if ((busy && !(format & LSB_FIRST) && (format & 31) > 16) ||
	    (full && !(next & LSB_FIRST) && (next & 31) > 16)) {
		io->refuse(io->context, "SPI word too long for MSB first");
	}
	spi_bus_state(&s->bus, io);
}

static void spi_loaded(void *instance)
{
	Spi *s = instance;
	spi_bus_loaded(&s->bus);
}

static const AthrillDeviceStateOps spi_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da830-spi", 1, NULL, spi_fields, spi_loaded, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_register, write_register
};

const AthrillDeviceModelOps athrill_device_am1808_spi_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "am1808-spi",
	.model_version = "1",
	.create = create,
	.destroy = destroy,
	.mmio = &mmio,
	.connect = connect,
	.reset = reset,
	.tick = tick,
	.state = &spi_state
};
