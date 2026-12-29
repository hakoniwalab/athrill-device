/* AM1808 MMC/SD host. SPRUH82C 26.2, 26.4.
 * SPDX-License-Identifier: MIT
 */
#include "am1808_mmc.h"

#include <stdlib.h>
#include <string.h>

enum {
	CTL = 0, CLK = 4, ST0 = 8, ST1 = 0xc, IM = 0x10, TOR = 0x14, TOD = 0x18,
	BLEN = 0x1c, NBLK = 0x20, NBLC = 0x24, DRR = 0x28, DXR = 0x2c,
	CMD = 0x30, ARG = 0x34, RSP01 = 0x38, RSP67 = 0x44, DRSP = 0x48, CIDX = 0x50,
	SDIOCTL = 0x64, SDIOST = 0x68, SDIOIEN = 0x6c, SDIOIST = 0x70
};

enum {
	DATRST = 1, CMDRST = 2, WIDTH4 = 4, WIDTH8 = 0x100, PERMDR = 0x200, PERMDX = 0x400,
	CLKEN = 0x100, DIV4 = 0x200,
	DATDNE = 1, BSYDNE = 2, RSPDNE = 4, TOUTRD = 8, TOUTRS = 16,
	DXRDY = 0x200, DRRDY = 0x400, TRNDNE = 0x1000,
	BUSY = 1, CLKSTP = 2, DXEMP = 4, DRFUL = 8, FIFOEMP = 0x20, FIFOFUL = 0x40,
	BSYEXP = 0x100, RSPFMT = 0x600, LONG_RESPONSE = 0x400, DTRW = 0x800,
	STRMTP = 0x1000, WDATX = 0x2000, INITCK = 0x4000, DCLR = 0x8000, DMATRIG = 0x10000,
	FIFORST = 1, FIFODIR = 2, FIFOLEV = 4,
	RDWTRQ = 1, RDWTST = 4, RWS = 2
};

static uint64 now(const Mmc *m)
{
	return m->device.target_ops->time_now(m->device.target);
}

static unsigned level(const Mmc *m)
{
	return m->registers[FIFOCTL / 4] & FIFOLEV ? 64 : 32;
}

static unsigned access_width(const Mmc *m)
{
	return 4 - (m->registers[FIFOCTL / 4] >> 3);
}

static unsigned bus_width(const Mmc *m)
{
	uint32 ctl = m->registers[CTL / 4];
	if (ctl & WIDTH8) {
		return 8;
	}
	return ctl & WIDTH4 ? 4 : 1;
}

static void pulse(Mmc *m, AthrillDeviceIrqLine line)
{
	m->device.target_ops->irq_set(m->device.target, line, TRUE);
	m->device.target_ops->irq_set(m->device.target, line, FALSE);
}

static void raise_status(Mmc *m, uint32 flags)
{
	uint32 *r = m->registers;
	uint32 fresh = flags & ~r[ST0 / 4];
	r[ST0 / 4] |= flags;
	if (fresh & r[IM / 4]) {
		pulse(m, m->irq);
	}
}

static void schedule(Mmc *m, Deadline *event, Phase phase, uint64 start, uint32 clocks)
{
	uint32 clk = m->registers[CLK / 4];
	unsigned divisor = (clk & DIV4 ? 4 : 2) * ((clk & 255) + 1);
	if (!(clk & CLKEN)) {
		start = m->stopped;
	}
	if (event->phase == IDLE && event->due != start) {
		event->rest = m->frequency - 1;
	}
	event->phase = phase;
	event->due = start + athrill_clocks_of_counts_rest(m->rate, (uint64)clocks * divisor,
		m->frequency, &event->rest);
	am1808_reschedule(&m->device);
}

static void clear_fifo(Mmc *m)
{
	m->used = m->requested = 0;
	m->registers[ST0 / 4] &= ~(DRRDY | DXRDY);
}

static void stop_data(Mmc *m)
{
	m->remaining = m->chunk = 0;
	m->data.phase = IDLE;
	m->waiting = FALSE;
	m->dma = FALSE;
}

static void reset_data(Mmc *m)
{
	stop_data(m);
	clear_fifo(m);
	m->registers[ST0 / 4] |= DXRDY;
	m->registers[ST0 / 4] &= ~(DATDNE | TRNDNE | TOUTRD | BSYDNE | 0x60);
	m->registers[NBLC / 4] = 0xffff;
	m->registers[DRR / 4] = m->registers[DXR / 4] = m->registers[DRSP / 4] = 0;
}

static uint32 status(const Mmc *m)
{
	unsigned width = access_width(m);
	std_bool receiving = !(m->registers[FIFOCTL / 4] & FIFODIR);
	uint32 flags = m->used < width ? FIFOEMP : 0;
	if (FIFO_SIZE - m->used < width) {
		flags |= FIFOFUL;
	}
	if (receiving && m->used == FIFO_SIZE) {
		flags |= DRFUL;
	}
	if (receiving || !m->used) {
		flags |= DXEMP;
	}
	if (!(m->registers[CLK / 4] & CLKEN) ||
	    (m->remaining && m->data.phase == IDLE && !m->waiting)) {
		flags |= CLKSTP;
	}
	if (m->data.phase == PROGRAM) {
		flags |= BUSY;
	}
	return flags;
}

/* One request owns a burst until its last access, including synchronous
 * EDMA accesses made inside the rising edge. */
static void request(Mmc *m, unsigned bytes)
{
	if (m->requested || !bytes) {
		return;
	}
	m->requested = bytes;
	raise_status(m, m->writing ? DXRDY : DRRDY);
	if (m->dma) {
		am1808_dma_event(&m->device, m->writing ? &m->tx_event : &m->rx_event,
			m->writing ? "tx" : "rx");
	}
}

static unsigned smaller(unsigned a, unsigned b)
{
	return a < b ? a : b;
}

static std_bool fifo_ready(const Mmc *m, unsigned bytes)
{
	return (m->writing ? m->used : FIFO_SIZE - m->used) >= bytes;
}

static void next_chunk(Mmc *m, uint64 time)
{
	if (!m->remaining || m->waiting || m->data.phase != IDLE ||
	    (m->registers[FIFOCTL / 4] & FIFORST)) {
		return;
	}
	unsigned bytes = smaller(level(m), m->remaining);
	if (!fifo_ready(m, bytes)) {
		return;
	}
	m->chunk = bytes;
	unsigned clocks = bytes * 8 / bus_width(m);
	if (m->remaining == m->block_length) {
		clocks++;
	}
	schedule(m, &m->data, PAYLOAD, time, clocks);
}

static void request_write(Mmc *m)
{
	unsigned pending = m->remaining;
	if (m->streaming || m->registers[NBLC / 4] > 1) {
		pending += m->block_length;
	}
	if (pending > m->used && m->used < level(m)) {
		request(m, smaller(level(m), pending - m->used));
	}
}

static void start_data(Mmc *m, uint64 time)
{
	uint32 *r = m->registers;
	uint32 cmd = r[CMD / 4];
	m->writing = (cmd & DTRW) != 0;
	m->streaming = (cmd & STRMTP) != 0 || !r[NBLK / 4];
	r[NBLC / 4] = m->streaming ? 0xffff : r[NBLK / 4];
	m->block_length = r[BLEN / 4];
	m->remaining = m->block_length;
	m->requested = 0;
	if (m->writing && m->dma) {
		request_write(m);
	}
	next_chunk(m, time);
}

static void payload(Mmc *m, uint64 time)
{
	unsigned bytes = m->chunk;
	m->data.phase = IDLE;
	/* A program can turn FIFODIR and use the data port during a burst. The
	 * card's clock then waits, as before a burst: next_chunk starts it again. */
	if (!fifo_ready(m, bytes)) {
		return;
	}
	m->remaining -= bytes;
	if (m->writing) {
		m->card->write(m->card_context, m->fifo, bytes);
		m->used -= bytes;
		memmove(m->fifo, m->fifo + bytes, m->used);
		request_write(m);
	} else {
		m->card->read(m->card_context, m->fifo + m->used, bytes);
		m->used += bytes;
		request(m, m->used);
	}
	if (m->remaining) {
		next_chunk(m, time);
		return;
	}
	if (!m->streaming && m->registers[NBLC / 4] == 1) {
		raise_status(m, TRNDNE);
	}
	/* CRC16 on each active lane, followed by the end bit. */
	schedule(m, &m->data, TRAILER, time, 17);
}

static void finish_block(Mmc *m, uint64 time)
{
	uint32 *r = m->registers;
	m->card->transfer_done(m->card_context);
	m->data.phase = IDLE;
	if (!m->streaming && !--r[NBLC / 4]) {
		stop_data(m);
		raise_status(m, DATDNE);
		return;
	}
	m->remaining = m->block_length;
	if (m->writing) {
		request_write(m);
	} else if (r[SDIOCTL / 4] & RDWTRQ) {
		schedule(m, &m->data, READ_WAIT, time, 2);
		return;
	}
	next_chunk(m, time);
}

static void data_edge(Mmc *m, uint64 time)
{
	uint32 *r = m->registers;
	switch (m->data.phase) {
	case PAYLOAD:
		payload(m, time);
		break;
	case TRAILER:
		if (m->writing) {
			/* Accepted token and a single busy clock for the file-backed card. */
			r[DRSP / 4] = 5;
			schedule(m, &m->data, PROGRAM, time, 1);
		} else {
			finish_block(m, time);
		}
		break;
	case PROGRAM:
		raise_status(m, BSYDNE);
		finish_block(m, time);
		break;
	case READ_WAIT:
		m->data.phase = IDLE;
		m->waiting = (r[SDIOCTL / 4] & RDWTRQ) != 0;
		if (m->waiting && (r[SDIOIEN / 4] & RWS)) {
			r[SDIOIST / 4] |= RWS;
			pulse(m, m->sdio_irq);
		}
		next_chunk(m, time);
		break;
	case DATA_TIMEOUT:
		stop_data(m);
		raise_status(m, TOUTRD);
		break;
	default:
		break;
	}
}

static void receive_response(Mmc *m, uint64 time)
{
	uint32 *r = m->registers;
	uint32 cmd = r[CMD / 4];
	const AthrillSdResponse *response = &m->response;
	if (cmd & RSPFMT) {
		r[CIDX / 4] = response->has_index ? cmd & 63 : 63;
		unsigned words = response->kind == ATHRILL_SD_RESPONSE_LONG ? 4 : 1;
		for (unsigned i = 0; i < words; i++) {
			r[RSP67 / 4 - i] = response->words[i];
		}
		if (words == 1) {
			/* The shared card supplies the payload without the CRC byte. */
			r[RSP67 / 4 - 1] = (r[RSP67 / 4 - 1] & ~255U) | 1;
		}
	}
	raise_status(m, RSPDNE | (cmd & BSYEXP ? BSYDNE : 0));
	if (!(cmd & WDATX) || (r[CTL / 4] & DATRST)) {
		return;
	}
	AthrillSdDataDirection direction = cmd & DTRW ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
	if (response->data == direction && r[BLEN / 4]) {
		start_data(m, time);
	} else if (direction == ATHRILL_SD_DATA_READ) {
		uint32 timeout = ((r[TOR / 4] >> 8) << 16) | r[TOD / 4];
		if (timeout) {
			schedule(m, &m->data, DATA_TIMEOUT, time, timeout);
		}
	}
}

static void command_edge(Mmc *m, uint64 time)
{
	uint32 *r = m->registers;
	uint32 cmd = r[CMD / 4];
	Phase phase = m->command.phase;
	if (phase == SEND) {
		memset(&m->response, 0, sizeof(m->response));
		if (m->card) {
			m->card->command(m->card_context, cmd & 63, m->argument, &m->response);
		}
		if ((cmd & 63) == 0 || (cmd & 63) == 12) {
			stop_data(m);
		}
		if (cmd & RSPFMT) {
			if (m->response.kind != ATHRILL_SD_RESPONSE_NONE) {
				unsigned bits = (cmd & RSPFMT) == LONG_RESPONSE ? 136 : 48;
				schedule(m, &m->command, RESPONSE, time, bits);
				return;
			}
			unsigned timeout = r[TOR / 4] & 255;
			if (timeout) {
				schedule(m, &m->command, RESPONSE_TIMEOUT, time, timeout);
			} else {
				m->command.phase = IDLE;
			}
			return;
		}
	}
	m->command.phase = IDLE;
	if (phase == RESPONSE_TIMEOUT) {
		raise_status(m, TOUTRS);
	} else {
		receive_response(m, time);
	}
}

static void send_command(Mmc *m, uint32 word)
{
	uint32 *r = m->registers;
	if (r[CTL / 4] & CMDRST) {
		return;
	}
	/* A separate DMATRIG write starts DMA for the command already posted. */
	if ((word & DMATRIG) &&
	    (word == DMATRIG || ((word & 0xffbf) == r[CMD / 4] && m->command.phase != IDLE))) {
		m->dma = TRUE;
		if (m->remaining && m->writing) {
			request_write(m);
		} else if (m->requested && !m->writing) {
			am1808_dma_event(&m->device, &m->rx_event, "rx");
		}
		return;
	}
	r[CMD / 4] = word & 0xffbf;
	m->argument = r[ARG / 4];
	if (word & DCLR) {
		r[ST0 / 4] &= ~(DRRDY | DXRDY);
	}
	if (word & WDATX) {
		stop_data(m);
		m->dma = (word & DMATRIG) != 0;
	}
	schedule(m, &m->command, SEND, now(m), 48 + (word & INITCK ? 80 : 0));
}

static uint64 due(const Deadline *event)
{
	return event->phase == IDLE ? ATHRILL_DEVICE_NO_EVENT : event->due;
}

static sint32 tick(void *instance, uint64 time, AthrillDeviceTickResult *result)
{
	Mmc *m = instance;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (!(m->registers[CLK / 4] & CLKEN)) {
		return 0;
	}
	for (;;) {
		std_bool command = due(&m->command) <= due(&m->data);
		uint64 edge = due(command ? &m->command : &m->data);
		if (edge == ATHRILL_DEVICE_NO_EVENT) {
			break;
		}
		if (edge > time) {
			result->next_event_interval = edge - time;
			break;
		}
		if (command) {
			command_edge(m, edge);
		} else {
			data_edge(m, edge);
		}
	}
	return 0;
}

static void set_clock(Mmc *m, uint32 word)
{
	uint32 *clk = &m->registers[CLK / 4];
	uint64 time = now(m);
	if ((*clk ^ word) & CLKEN) {
		if (word & CLKEN) {
			m->command.due += time - m->stopped;
			m->data.due += time - m->stopped;
		} else {
			m->stopped = time;
		}
	}
	*clk = word & 0x3ff;
	am1808_reschedule(&m->device);
}

static unsigned byte_shift(unsigned index, unsigned length, std_bool reverse)
{
	return 8 * (reverse ? length - index - 1 : index);
}

static uint32 receive(Mmc *m, unsigned size)
{
	uint32 *r = m->registers;
	if (!m->used || (r[FIFOCTL / 4] & (FIFODIR | FIFORST))) {
		return r[DRR / 4];
	}
	unsigned width = smaller(size, access_width(m));
	unsigned bytes = smaller(width, m->used);
	uint32 value = 0;
	for (unsigned i = 0; i < bytes; i++) {
		value |= (uint32)m->fifo[i] << byte_shift(i, width, r[CTL / 4] & PERMDR);
	}
	m->used -= bytes;
	memmove(m->fifo, m->fifo + bytes, m->used);
	m->requested -= smaller(bytes, m->requested);
	r[ST0 / 4] &= ~DRRDY;
	r[DRR / 4] = value;
	if (!m->requested && (m->used >= level(m) || (m->used && !m->remaining))) {
		request(m, m->used);
	}
	next_chunk(m, now(m));
	return value;
}

static void transmit(Mmc *m, uint32 value, unsigned size)
{
	uint32 *r = m->registers;
	unsigned width = smaller(size, access_width(m));
	if ((r[FIFOCTL / 4] & (FIFODIR | FIFORST)) != FIFODIR || m->used + width > FIFO_SIZE) {
		return;
	}
	for (unsigned i = 0; i < width; i++) {
		m->fifo[m->used++] = value >> byte_shift(i, width, r[CTL / 4] & PERMDX);
	}
	m->requested -= smaller(width, m->requested);
	if (m->used >= level(m) || (m->remaining && !m->streaming &&
	    r[NBLC / 4] == 1 && m->used >= m->remaining)) {
		r[ST0 / 4] &= ~DXRDY;
	} else {
		r[ST0 / 4] |= DXRDY;
	}
	next_chunk(m, now(m));
}

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Mmc *m = instance;
	if (!value || !am1808_access(&m->device, address, size, 0x1000)) {
		return -1;
	}
	unsigned offset = (address - m->device.base) & ~3U;
	uint32 *r = m->registers;
	uint32 word = offset <= FIFOCTL ? r[offset / 4] : 0;
	switch (offset) {
	case ST0:
		r[ST0 / 4] &= DRRDY | DXRDY;
		break;
	case ST1:
		word = status(m);
		break;
	case DRR:
		word = receive(m, size);
		break;
	case SDIOST:
		word = 1 | (m->waiting ? RDWTST : 0);
		break;
	default:
		break;
	}
	*value = am1808_extract(word, address, size);
	return 0;
}

static void set_control(Mmc *m, uint32 word)
{
	uint32 *r = m->registers;
	r[CTL / 4] = word & 0x7c7;
	if (word & CMDRST) {
		m->command.phase = IDLE;
		r[CMD / 4] = r[ARG / 4] = r[CIDX / 4] = 0;
		memset(&r[RSP01 / 4], 0, 4 * sizeof(uint32));
		r[ST0 / 4] &= ~(RSPDNE | TOUTRS | 0x2080);
	}
	if (word & DATRST) {
		reset_data(m);
	}
	am1808_reschedule(&m->device);
}

static void write_word(Mmc *m, unsigned offset, uint64 address, uint32 size, uint32 value)
{
	uint32 *r = m->registers;
	uint32 word = am1808_merge(r[offset / 4], address, size, value);
	switch (offset) {
	case CTL:
		set_control(m, word);
		break;
	case CLK:
		set_clock(m, word);
		break;
	case IM:
		r[offset / 4] = word & 0x3eff;
		break;
	case TOR:
		r[offset / 4] = word & 0x3ffff;
		break;
	case TOD:
	case NBLK:
		r[offset / 4] = word & 0xffff;
		break;
	case BLEN:
		r[offset / 4] = word & 0xfff;
		break;
	case DXR:
		r[offset / 4] = word;
		transmit(m, value, size);
		break;
	case CMD:
		send_command(m, word);
		break;
	case DRR:
	case ARG:
	case RSP01:
	case RSP01 + 4:
	case RSP01 + 8:
	case RSP67:
		r[offset / 4] = word;
		break;
	case DRSP:
	case CIDX:
		r[offset / 4] = word & 255;
		break;
	case SDIOCTL:
		r[offset / 4] = word & 3;
		if (!(word & RDWTRQ) && m->waiting) {
			m->waiting = FALSE;
			next_chunk(m, now(m));
		}
		break;
	case SDIOIEN:
		r[offset / 4] = word & 3;
		break;
	case SDIOIST:
		r[offset / 4] &= ~am1808_merge(0, address, size, value);
		break;
	case FIFOCTL:
		r[offset / 4] = word & 31;
		if (word & FIFORST) {
			clear_fifo(m);
			if (m->data.phase == PAYLOAD) {
				m->data.phase = IDLE;
				am1808_reschedule(&m->device);
			}
		} else {
			if (m->remaining && m->writing && m->dma) {
				request_write(m);
			}
			next_chunk(m, now(m));
		}
		break;
	default:
		break;
	}
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Mmc *m = instance;
	if (!am1808_access(&m->device, address, size, 0x1000)) {
		return -1;
	}
	unsigned offset = (address - m->device.base) & ~3U;
	if (offset <= FIFOCTL) {
		write_word(m, offset, address, size, value);
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Mmc *m = instance;
	/* Children connect after the host. */
	const void *card = NULL;
	m->card = NULL;
	if (m->device.resources->get_sd_card &&
	    m->device.resources->get_sd_card(m->device.context, &card, &m->card_context) == 0) {
		m->card = card;
	}
	memset(m->registers, 0, sizeof(m->registers));
	m->registers[CLK / 4] = 0xff;
	m->registers[BLEN / 4] = 512;
	m->command = (Deadline){ .rest = m->frequency - 1 };
	m->data = (Deadline){ .rest = m->frequency - 1 };
	m->stopped = now(m);
	reset_data(m);
	am1808_reschedule(&m->device);
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Mmc *m = calloc(1, sizeof(*m));
	if (!m || am1808_init(&m->device, args, FIFOCTL + 4) != 0) {
		free(m);
		return -1;
	}
	*instance = m;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Mmc *m = instance;
	am1808_connect(&m->device, args);
	m->frequency = am1808_frequency(&m->device);
	m->rate.hz = m->device.target_ops->time_frequency_hz(m->device.target);
	if (!m->rate.hz || !m->frequency ||
	    args->resources->get_interrupt(args->context, NULL, 0, &m->irq) != 0 ||
	    args->resources->get_interrupt(args->context, NULL, 1, &m->sdio_irq) != 0) {
		return -1;
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_register, write_register
};

static void mmc_fields(void *instance, const AthrillStateIo *io)
{
	Mmc *m = instance;

	ATHRILL_STATE_U64(io, m, stopped);
	for (unsigned i = 0; i <= FIFOCTL / 4; i++) {
		/* A larger FIFOCTL would underflow the access width. */
		ATHRILL_STATE_U32(io, m, registers[i], i == FIFOCTL / 4 ? 31 : UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, m, command.phase, RESPONSE_TIMEOUT);
	ATHRILL_STATE_U64(io, m, command.due);
	ATHRILL_STATE_U64(io, m, command.rest);
	Phase phase = ATHRILL_STATE_U32(io, m, data.phase, READ_WAIT);
	ATHRILL_STATE_U64(io, m, data.due);
	ATHRILL_STATE_U64(io, m, data.rest);
	ATHRILL_STATE_U32(io, m, response.kind, ATHRILL_SD_RESPONSE_LONG);
	ATHRILL_STATE_BOOL(io, m, response.has_index);
	for (unsigned i = 0; i < 4; i++) {
		ATHRILL_STATE_U32(io, m, response.words[i], UINT32_MAX);
	}
	AthrillSdDataDirection direction = ATHRILL_STATE_U32(io, m, response.data, ATHRILL_SD_DATA_WRITE);
	ATHRILL_STATE_U32(io, m, argument, UINT32_MAX);
	unsigned used = ATHRILL_STATE_U32(io, m, used, FIFO_SIZE);
	for (unsigned i = 0; i < used; i++) {
		ATHRILL_STATE_U8(io, m, fifo[i], UINT8_MAX);
	}
	unsigned length = ATHRILL_STATE_U32(io, m, block_length, 0xfff);
	unsigned remaining = ATHRILL_STATE_U32(io, m, remaining, 0xfff);
	unsigned chunk = ATHRILL_STATE_U32(io, m, chunk, FIFO_SIZE);
	ATHRILL_STATE_U32(io, m, requested, FIFO_SIZE);
	ATHRILL_STATE_BOOL(io, m, writing);
	ATHRILL_STATE_BOOL(io, m, streaming);
	ATHRILL_STATE_BOOL(io, m, dma);
	ATHRILL_STATE_BOOL(io, m, waiting);

	if (phase != IDLE && phase < DATA_TIMEOUT) {
		io->refuse(io->context, "invalid MMC data phase");
	}
	if (!m->card && (phase >= PAYLOAD || remaining || direction != ATHRILL_SD_DATA_NONE)) {
		io->refuse(io->context, "MMC data without a card");
	}
	/* A burst without its bytes or room is valid: a program can turn the FIFO during it. */
	if (remaining > length || (phase == PAYLOAD && (!chunk || chunk > remaining))) {
		io->refuse(io->context, "invalid MMC payload");
	}
}

static const AthrillDeviceStateOps mmc_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da830-mmc", 1, NULL, mmc_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_mmc_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "am1808-mmc",
	.model_version = "1",
	.create = create,
	.destroy = free,
	.mmio = &mmio,
	.connect = connect,
	.reset = reset,
	.tick = tick,
	.state = &mmc_state
};
