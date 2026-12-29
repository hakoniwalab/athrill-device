/* SPDX-License-Identifier: MIT */
#include "am1808_pruss.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Everything inside keeps its own exact time. Only the Arm's interrupt can
 * come late, by at most this many clocks (1 us at 300 MHz). An access is never late. */
enum { LATENCY = 300 };

sint32 am1808_link_serial(Pruss *pruss, Mcasp *mcasp)
{
	if (pruss->mcasp) {
		return -1;
	}
	pruss->mcasp = mcasp;
	mcasp_link(mcasp, pruss);
	return 0;
}

uint64 pruss_time(const Pruss *pruss)
{
	return pruss->now;
}

void pruss_reschedule(Pruss *pruss)
{
	if (!pruss->syncing) {
		pruss->next_tick = pruss->now;
		am1808_reschedule(&pruss->device);
	}
}

/* 13.7.5 */
static unsigned mapping(const uint32 *map, unsigned index)
{
	return (map[index / 4] >> (8 * (index % 4))) & 255;
}

static unsigned host_for(const Interrupts *intc, unsigned channel)
{
	if (channel >= 10) {
		return 10;
	}
	unsigned host = mapping(intc->host, channel);
	if (host >= 10 || (intc->control == 4 && channel >= (intc->level[host] & 511)) ||
	    (intc->control == 8 && channel >= (intc->global_level & 511))) {
		return 10;
	}
	return host;
}

static uint32 priority(const Interrupts *intc, int wanted)
{
	uint64 pending = intc->pending & intc->enabled;
	unsigned best = 10;
	uint32 result = 0x80000000;
	while (pending) {
		unsigned event = __builtin_ctzll(pending);
		pending &= pending - 1;
		unsigned channel = mapping(intc->channel, event);
		if (channel >= best) {
			continue;
		}
		unsigned host = host_for(intc, channel);
		if (host >= 10 || (wanted >= 0 && host != (unsigned)wanted)) {
			continue;
		}
		best = channel;
		result = event;
	}
	return result;
}

static void route(Pruss *pruss)
{
	Interrupts *intc = &pruss->intc;
	uint32 outputs = 0;
	/* 13.7.5.1. The manual calls every event a pulse, and also lets type 0
	 * be a level. EV3 firmware needs the level: it fills an idle channel,
	 * leaves XSTAT set and expects to be woken for the next channel. */
	if (!((intc->type >> 31) & 1) && intc->mcasp && ((intc->polarity >> 31) & 1)) {
		intc->pending |= UINT64_C(1) << 31;
	}
	if (intc->global) {
		uint64 pending = intc->pending & intc->enabled;
		while (pending) {
			unsigned event = __builtin_ctzll(pending);
			pending &= pending - 1;
			unsigned channel = mapping(intc->channel, event);
			unsigned host = host_for(intc, channel);
			if (host < 10) {
				outputs |= 1U << host;
			}
		}
		outputs &= intc->hosts;
	}
	uint32 changed = outputs ^ intc->outputs;
	intc->outputs = outputs;
	if (changed & 3) {
		for (unsigned i = 0; i < 2; i++) {
			PruCore *core = &pruss->cores[i];
			pru_input(core, (core->registers[31] & 0x3fffffff) | (outputs << 30), pruss->now);
		}
	}
	while (changed & ~3U) {
		unsigned host = __builtin_ctz(changed & ~3U);
		changed &= ~(1U << host);
		pruss->device.target_ops->irq_set(pruss->device.target, pruss->lines[host - 2],
			(outputs >> host) & 1);
	}
}

static void shared_access(Pruss *pruss, PruCore *core)
{
	pruss->now = core->next;
	core->shared_access = TRUE;
	pru_advance(&pruss->cores[core->id ^ 1], pruss->now - 1);
}

static void event(void *context, unsigned index)
{
	Pruss *pruss = context;
	if (pruss->running) {
		shared_access(pruss, pruss->running);
	}
	pruss->intc.pending |= UINT64_C(1) << index;
	route(pruss);
}

void pruss_mcasp_irq(Pruss *pruss, std_bool active)
{
	Interrupts *intc = &pruss->intc;
	if (active != intc->mcasp) {
		intc->mcasp = active;
		if (active == ((intc->polarity >> 31) & 1)) {
			event(pruss, 31);
		}
	}
}

/* 13.7.5.7 */
static void nesting(Interrupts *intc)
{
	if (intc->control != 4 && intc->control != 8) {
		return;
	}
	if (!(intc->global_level & 0x80000000)) {
		intc->global_level = 10;
	}
	for (unsigned host = 0; host < 10; host++) {
		if (!(intc->level[host] & 0x80000000)) {
			intc->level[host] = 10;
		}
	}
	uint64 pending = intc->servicing & intc->pending;
	while (pending) {
		unsigned event = __builtin_ctzll(pending);
		pending &= pending - 1;
		unsigned channel = mapping(intc->channel, event);
		if (channel >= 10) {
			continue;
		}
		unsigned host = mapping(intc->host, channel);
		if (host < 10) {
			uint32 *level = intc->control == 8 ? &intc->global_level : &intc->level[host];
			if (channel < *level && !(*level & 0x80000000)) {
				*level = channel;
			}
		}
	}
}

/* 13.8.2 */
static uint32 intc_read(Pruss *pruss, unsigned offset)
{
	Interrupts *intc = &pruss->intc;
	unsigned shift = (offset & 4) * 8;
	switch (offset) {
	case 0:
		return 1;
	case 4:
		return intc->control;
	case 0x10:
		return intc->global;
	case 0x1c:
		return intc->global_level & 511;
	case 0x80:
		return priority(intc, -1);
	case 0x200:
	case 0x204:
		return intc->pending >> shift;
	case 0x280:
	case 0x284:
		return (intc->pending & intc->enabled) >> shift;
	case 0x300:
	case 0x304:
	case 0x380:
	case 0x384:
		return intc->enabled >> shift;
	case 0xd00:
	case 0xd04:
		return intc->polarity >> shift;
	case 0xd80:
	case 0xd84:
		return intc->type >> shift;
	case 0x1500:
		return intc->hosts;
	default:
		if (offset >= 0x400 && offset < 0x440) {
			return intc->channel[(offset - 0x400) / 4];
		}
		if (offset >= 0x800 && offset < 0x80c) {
			return intc->host[(offset - 0x800) / 4];
		}
		if (offset >= 0x900 && offset < 0x928) {
			unsigned host = (offset - 0x900) / 4;
			uint32 index = priority(intc, host);
			if (index < 64 && (intc->control == 4 || intc->control == 8)) {
				intc->servicing |= UINT64_C(1) << index;
				nesting(intc);
				route(pruss);
			}
			return index;
		}
		if (offset >= 0x1100 && offset < 0x1128) {
			return intc->level[(offset - 0x1100) / 4] & 511;
		}
		return 0;
	}
}

static void intc_write(Pruss *pruss, unsigned offset, uint32 value, uint32 mask)
{
	Interrupts *intc = &pruss->intc;
	unsigned shift = (offset & 4) * 8;
	uint64 bits = (uint64)(value & mask) << shift;
	unsigned index = value & 1023;
	uint64 bit = index < 64 ? UINT64_C(1) << index : 0;
	switch (offset) {
	case 4:
		if (intc->control != (value & 12)) {
			intc->servicing = 0;
		}
		intc->control = value & 12;
		nesting(intc);
		break;
	case 0x10:
		intc->global = value & 1;
		break;
	case 0x1c:
		intc->global_level = value & 0x800001ff;
		nesting(intc);
		break;
	case 0x20:
		intc->pending |= bit;
		break;
	case 0x24:
		intc->pending &= ~bit;
		break;
	case 0x28:
		intc->enabled |= bit;
		break;
	case 0x2c:
		intc->enabled &= ~bit;
		break;
	case 0x34:
		intc->hosts |= bit & 1023;
		break;
	case 0x38:
		intc->hosts &= ~bit;
		break;
	case 0x200:
	case 0x204:
		intc->pending |= bits;
		break;
	case 0x280:
	case 0x284:
		intc->pending &= ~bits;
		break;
	case 0x300:
	case 0x304:
		intc->enabled |= bits;
		break;
	case 0x380:
	case 0x384:
		intc->enabled &= ~bits;
		break;
	case 0xd00:
	case 0xd04:
		intc->polarity = (intc->polarity & ~((uint64)mask << shift)) | bits;
		break;
	case 0xd80:
	case 0xd84:
		intc->type = (intc->type & ~((uint64)mask << shift)) | bits;
		break;
	case 0x1500:
		intc->hosts = value & 1023;
		break;
	default:
		if (offset >= 0x400 && offset < 0x440) {
			intc->channel[(offset - 0x400) / 4] = value;
		} else if (offset >= 0x800 && offset < 0x80c) {
			intc->host[(offset - 0x800) / 4] = value;
		} else if (offset >= 0x1100 && offset < 0x1128) {
			intc->level[(offset - 0x1100) / 4] = value & 0x800001ff;
			nesting(intc);
		}
		break;
	}
	if (intc->servicing & ~intc->pending) {
		intc->servicing &= intc->pending;
		nesting(intc);
	}
	route(pruss);
}

/* 13.8.1 */
static uint32 read_word(Pruss *pruss, unsigned offset)
{
	if (offset < 0x4000) {
		uint32 word = 0;
		if ((offset & 0x1fff) < 512) {
			memcpy(&word, &pruss->ram[offset >> 13][offset & 0x1fff], 4);
		}
		return word;
	}
	if (offset < 0x7000) {
		return intc_read(pruss, offset - 0x4000);
	}
	if (offset < 0x8000) {
		return pru_read(&pruss->cores[(offset >> 11) & 1], offset & 0x7ff);
	}
	PruCore *core = &pruss->cores[(offset >> 14) & 1];
	if ((offset & 0x3fff) < 4096 && !(core->control & PRU_ENABLE)) {
		return core->code[(offset & 4095) / 4];
	}
	return 0;
}

static void write_word(Pruss *pruss, unsigned offset, uint32 word, uint32 mask)
{
	if (offset < 0x4000) {
		if ((offset & 0x1fff) < 512) {
			memcpy(&pruss->ram[offset >> 13][offset & 0x1fff], &word, 4);
		}
	} else if (offset < 0x7000) {
		intc_write(pruss, offset - 0x4000, word, mask);
	} else if (offset < 0x8000) {
		pru_write(&pruss->cores[(offset >> 11) & 1], offset & 0x7ff, word, pruss->now);
	} else {
		PruCore *core = &pruss->cores[(offset >> 14) & 1];
		if ((offset & 0x3fff) < 4096 && !(core->control & PRU_ENABLE)) {
			unsigned index = (offset & 4095) / 4;
			core->code[index] = word;
			core->decoded[index] = pru_decode(word);
		}
	}
}

static void transfer(void *context, unsigned id, uint32 address, uint8 *bytes,
	unsigned length, std_bool load)
{
	Pruss *pruss = context;
	Am1808Device *dev = &pruss->device;
	if (address >= 0x2000 && address - 0x2000 <= 512 - length) {
		uint8 *ram = &pruss->ram[id ^ 1][address - 0x2000];
		if (load) {
			memcpy(bytes, ram, length);
		} else {
			memcpy(ram, bytes, length);
		}
		return;
	}
	shared_access(pruss, &pruss->cores[id]);
	if (length == 4 && !(address & 3) && address >= 0x4000 && address < 0x7000) {
		uint32 value;
		if (load) {
			value = intc_read(pruss, address - 0x4000);
			memcpy(bytes, &value, 4);
		} else {
			memcpy(&value, bytes, 4);
			intc_write(pruss, address - 0x4000, value, UINT32_MAX);
		}
		return;
	}
	while (length) {
		unsigned size = 1;
		if (!(address & 3) && length >= 4) {
			size = 4;
		} else if (!(address & 1) && length >= 2) {
			size = 2;
		}
		if (address < 0x10000) {
			unsigned offset = address & ~3U;
			if (offset < 0x4000) {
				offset ^= id << 13;
			}
			uint32 word = offset < 0x8000 ? read_word(pruss, offset) : 0;
			if (load) {
				word = am1808_extract(word, address, size);
				memcpy(bytes, &word, size);
			} else if (offset < 0x8000) {
				uint32 value = 0;
				memcpy(&value, bytes, size);
				write_word(pruss, offset, am1808_merge(word, address, size, value),
					am1808_merge(0, address, size, UINT32_MAX));
			}
		} else if (!pruss->mcasp || !mcasp_transfer(pruss->mcasp, address, bytes, size, load)) {
			sint32 error = load ? dev->target_ops->memory_read(dev->target, address, bytes, size) :
				dev->target_ops->memory_write(dev->target, address, bytes, size);
			if (error) {
				if (load) {
					memset(bytes, 0, size);
				}
				if (!pruss->bus_error) {
					fprintf(stderr, "PRU%u bus error at 0x%08x\n", id, address);
					pruss->bus_error = TRUE;
				}
			}
		}
		bytes += size;
		address += size;
		length -= size;
	}
}

static uint64 deadline(const PruCore *core)
{
	if (!(core->control & PRU_ENABLE) || (core->control & PRU_SLEEP) || core->waiting) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	return core->next;
}

/* 13.5. Both cores see the same serial edge before fetching on that clock. */
void pruss_sync(Pruss *pruss, uint64 now)
{
	if (pruss->syncing || now < pruss->now) {
		return;
	}
	pruss->syncing = TRUE;
	PruCore *first = &pruss->cores[0];
	PruCore *second = &pruss->cores[1];
	while (TRUE) {
		uint64 next = deadline(first);
		uint64 other = deadline(second);
		uint64 serial = pruss->mcasp ? mcasp_deadline(pruss->mcasp) : ATHRILL_DEVICE_NO_EVENT;
		if (next > now && other > now && serial > now) {
			break;
		}
		if (serial <= next && serial <= other) {
			pruss->now = serial;
			pru_advance(first, serial - 1);
			pru_advance(second, serial - 1);
			mcasp_advance(pruss->mcasp, serial);
			continue;
		}
		/* A tie belongs to core zero. Stop before an edge or the other
		 * core, since either can change the inputs to the next fetch. */
		PruCore *core = next <= other ? first : second;
		uint64 limit = next <= other ? other : next;
		if (serial < limit) {
			limit = serial;
		}
		if (limit > now) {
			limit = now;
		} else if (limit > core->next) {
			limit--;
		}
		pruss->running = core;
		pru_run(core, limit);
		pruss->running = NULL;
	}
	pru_advance(first, now);
	pru_advance(second, now);
	pruss->now = now;
	pruss->syncing = FALSE;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Pruss *pruss = instance;
	/* A tick for an unrelated Arm device must not move a PRUSS interrupt
	 * earlier. Direct accesses still synchronize to the access clock. */
	if (now >= pruss->next_tick) {
		pruss_sync(pruss, now);
		uint64 next = pruss->mcasp ? mcasp_deadline(pruss->mcasp) : ATHRILL_DEVICE_NO_EVENT;
		for (unsigned i = 0; i < 2; i++) {
			if (deadline(&pruss->cores[i]) < next) {
				next = deadline(&pruss->cores[i]);
			}
		}
		if (next != ATHRILL_DEVICE_NO_EVENT) {
			next += LATENCY;
		}
		pruss->next_tick = next;
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = pruss->next_tick == ATHRILL_DEVICE_NO_EVENT ?
		ATHRILL_DEVICE_NO_EVENT : pruss->next_tick - now;
	return 0;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Pruss *pruss = instance;
	Am1808Device *dev = &pruss->device;
	if (!am1808_access(dev, address, size, 0x10000)) {
		return -1;
	}
	pruss_sync(pruss, dev->target_ops->time_now(dev->target));
	unsigned offset = address - dev->base;
	*value = am1808_extract(read_word(pruss, offset & ~3U), address, size);
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Pruss *pruss = instance;
	Am1808Device *dev = &pruss->device;
	if (!am1808_access(dev, address, size, 0x10000)) {
		return -1;
	}
	pruss_sync(pruss, dev->target_ops->time_now(dev->target));
	unsigned offset = (address - dev->base) & ~3U;
	uint32 old = size == 4 ? 0 : read_word(pruss, offset);
	write_word(pruss, offset, am1808_merge(old, address, size, value),
		am1808_merge(0, address, size, UINT32_MAX));
	if (!pruss->syncing && offset >= 0x4000 && offset < 0x8000) {
		pruss_reschedule(pruss);
		if (dev->target_ops->end_batch) {
			dev->target_ops->end_batch(dev->target);
		}
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Pruss *pruss = calloc(1, sizeof(*pruss));
	if (!pruss || am1808_init(&pruss->device, args, 0x10000) ||
	    !args->target_ops->time_now || !args->target_ops->memory_read ||
	    !args->target_ops->memory_write || !args->target_ops->irq_set) {
		free(pruss);
		return -1;
	}
	for (unsigned i = 0; i < 2; i++) {
		PruCore *core = &pruss->cores[i];
		core->context = pruss;
		core->ram = pruss->ram[i];
		core->id = i;
		core->event = event;
		core->transfer = transfer;
	}
	*instance = pruss;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Pruss *pruss = instance;
	am1808_connect(&pruss->device, args);
	for (unsigned i = 0; i < 8; i++) {
		if (args->resources->get_interrupt(args->context, NULL, i, &pruss->lines[i])) {
			return -1;
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Pruss *pruss = instance;
	pruss->now = 0;
	pruss->next_tick = 0;
	pruss->bus_error = FALSE;
	memset(pruss->ram, 0, sizeof(pruss->ram));
	memset(&pruss->intc, 0, sizeof(pruss->intc));
	pruss->intc.polarity = UINT64_MAX;
	pruss->intc.global_level = 10;
	for (unsigned i = 0; i < 10; i++) {
		pruss->intc.level[i] = 10;
		if (i >= 2) {
			pruss->device.target_ops->irq_set(pruss->device.target, pruss->lines[i - 2], FALSE);
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		PruCore *core = &pruss->cores[i];
		pru_reset(core);
		memset(core->code, 0, sizeof(core->code));
		memset(core->decoded, 0, sizeof(core->decoded));
	}
	return 0;
}

static void pruss_fields(void *instance, const AthrillStateIo *io)
{
	Pruss *pruss = instance;

	ATHRILL_STATE_U64(io, pruss, now);
	ATHRILL_STATE_U64(io, pruss, next_tick);
	ATHRILL_STATE_BOOL(io, pruss, bus_error);
	ATHRILL_STATE_BYTES(io, pruss, ram);
	ATHRILL_STATE_U64(io, pruss, intc.pending);
	ATHRILL_STATE_U64(io, pruss, intc.enabled);
	ATHRILL_STATE_U64(io, pruss, intc.polarity);
	ATHRILL_STATE_U64(io, pruss, intc.type);
	ATHRILL_STATE_U32(io, pruss, intc.hosts, 1023);
	ATHRILL_STATE_U32(io, pruss, intc.outputs, 1023);
	ATHRILL_STATE_U32(io, pruss, intc.control, 12);
	ATHRILL_STATE_U32(io, pruss, intc.global, 1);
	for (unsigned i = 0; i < 16; i++) {
		ATHRILL_STATE_U32(io, pruss, intc.channel[i], UINT32_MAX);
	}
	for (unsigned i = 0; i < 3; i++) {
		ATHRILL_STATE_U32(io, pruss, intc.host[i], UINT32_MAX);
	}
	for (unsigned i = 0; i < 10; i++) {
		ATHRILL_STATE_U32(io, pruss, intc.level[i], 0x800001ff);
	}
	ATHRILL_STATE_U32(io, pruss, intc.global_level, 0x800001ff);
	ATHRILL_STATE_U64(io, pruss, intc.servicing);
	ATHRILL_STATE_BOOL(io, pruss, intc.mcasp);

	for (unsigned i = 0; i < 2; i++) {
		for (unsigned j = 0; j < 32; j++) {
			ATHRILL_STATE_U32(io, pruss, cores[i].registers[j], UINT32_MAX);
			ATHRILL_STATE_U32(io, pruss, cores[i].constants[j], UINT32_MAX);
		}
		ATHRILL_STATE_U32(io, pruss, cores[i].control, UINT32_MAX);
		ATHRILL_STATE_U32(io, pruss, cores[i].wakeup, UINT32_MAX);
		ATHRILL_STATE_U32(io, pruss, cores[i].cycles, UINT32_MAX);
		ATHRILL_STATE_U32(io, pruss, cores[i].stalls, UINT32_MAX);
		/* A jump outside code stops the core on the next fetch. */
		ATHRILL_STATE_U16(io, pruss, cores[i].pc, UINT16_MAX);
		ATHRILL_STATE_U16(io, pruss, cores[i].status, UINT16_MAX);
		/* SCAN can test 127 overlapping pairs, plus one stall. */
		ATHRILL_STATE_U32(io, pruss, cores[i].pending_stalls, 128);
		ATHRILL_STATE_BOOL(io, pruss, cores[i].carry);
		ATHRILL_STATE_BOOL(io, pruss, cores[i].wake_on_status);
		ATHRILL_STATE_BOOL(io, pruss, cores[i].waiting);
		ATHRILL_STATE_U32(io, pruss, cores[i].wait_mask, UINT32_MAX);
		ATHRILL_STATE_U64(io, pruss, cores[i].next);
		for (unsigned j = 0; j < PRU_WORDS; j++) {
			ATHRILL_STATE_U32(io, pruss, cores[i].code[j], UINT32_MAX);
		}
	}
}

static void pruss_loaded(void *instance)
{
	Pruss *pruss = instance;

	for (unsigned i = 0; i < 2; i++) {
		PruCore *core = &pruss->cores[i];
		for (unsigned j = 0; j < PRU_WORDS; j++) {
			core->decoded[j] = pru_decode(core->code[j]);
		}
	}
}

static const AthrillDeviceStateOps pruss_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,am1808-pruss", 1, NULL, pruss_fields, pruss_loaded, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_mmio, write_mmio
};

const AthrillDeviceModelOps athrill_device_am1808_pruss_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-pruss", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &pruss_state
};
