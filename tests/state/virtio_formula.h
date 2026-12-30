/* The registers and queues that virtio devices share, for docs/design/state/virtio-block.md and virtio-net.md. They were
 * written from sections 2.7 and 4.2 of VIRTIO 1.2, not from the code. The guest's memory is here too: the formula and the
 * model have one each.
 * A test that has lines for them defines VIRTIO_LINE(id) before.
 * SPDX-License-Identifier: MIT
 */
#ifndef VIRTIO_FORMULA_H
#define VIRTIO_FORMULA_H

#include "part_check.h"

#include <stdlib.h>
#include <string.h>

#ifndef VIRTIO_LINE
#define VIRTIO_LINE(id) ((void)0)
#endif

enum { READ, WRITE, MORE_EVENTS };	/* a: offset | size << 16 */
enum { MEM = 0x4000, BASE = 0x0a000200, IRQ = 17 };
enum { OFFERED = 0x10, OFFERED_SEL = 0x14, WANTED = 0x20, WANTED_SEL = 0x24, SEL = 0x30, NUM_MAX = 0x34, NUM = 0x38, READY = 0x44, NOTIFY = 0x50,
	BITS = 0x60, ACK = 0x64, STATUS = 0x70, DESC = 0x80, DRIVER = 0x90, DEVICE = 0xa0, GENERATION = 0xfc, CONFIG = 0x100 };
enum { DRIVER_OK = 4, FEATURES_OK = 8, NEEDS_RESET = 64, USED = 1, CHANGED = 2 };
enum { MORE = 1, WRITABLE = 2, INDIRECT = 4 };
#define VERSION_1 (1ULL << 32)

/* The guest's memory */

static uint64 sum_of(const uint8 *data, uint32 size)
{
	uint64 sum = size;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 257U + data[i]) % 1000003U;
	}
	return sum;
}

static sint32 mem_read(const uint8 *mem, uint64 at, void *data, uint32 size)
{
	if (at > MEM || size > MEM - at) {
		return -1;
	}
	memcpy(data, mem + at, size);
	return 0;
}

static sint32 mem_write(uint8 *mem, uint64 at, const void *data, uint32 size)
{
	if (at > MEM || size > MEM - at) {
		return -1;
	}
	memcpy(mem + at, data, size);
	part_output('a', at);
	part_output('d', sum_of(data, size));
	return 0;
}

static uint64 little(const uint8 *p, unsigned n)
{
	uint64 value = 0;
	while (n-- > 0U) {
		value = value << 8 | p[n];
	}
	return value;
}

static void set_little(uint8 *p, unsigned n, uint64 value)
{
	for (; n-- > 0U; value >>= 8) {
		*p++ = (uint8)value;
	}
}

/* The queues of a driver: eight elements, each queue in 0x400 bytes */
enum { SLOTS = 8 };
static uint32 desc_at(unsigned queue) { return 0x400U * queue; }
static uint32 driver_at(unsigned queue) { return 0x400U * queue + 0x100U; }
static uint32 device_at(unsigned queue) { return 0x400U * queue + 0x200U; }

static void descriptor(uint8 *mem, unsigned queue, unsigned slot, uint64 address, uint32 size, uint32 flags, uint32 next)
{
	uint8 *d = mem + desc_at(queue) + 16U * slot;
	set_little(d, 8, address);
	set_little(d + 8, 4, size);
	set_little(d + 12, 2, flags);
	set_little(d + 14, 2, next);
}

static unsigned driver_index(const uint8 *mem, unsigned queue) { return (unsigned)little(mem + driver_at(queue) + 2, 2); }

static void offer(uint8 *mem, unsigned queue, unsigned head)
{
	unsigned index = driver_index(mem, queue);
	set_little(mem + driver_at(queue) + 4U + 2U * (index % SLOTS), 2, head);
	set_little(mem + driver_at(queue) + 2U, 2, index + 1U);
}

/* F */

typedef struct {
	uint32 num;
	std_bool ready;
	uint64 at[3];		/* descriptors, the driver's ring, the device's ring */
	uint16 next, used;
} Queue;

typedef struct {
	uint8 mem[MEM];
	uint64 offered, wanted;
	uint32 id, count;
	uint32 offered_sel, wanted_sel, sel, bits, status, generation;
	std_bool high;
	Queue q[2];
} Virtio;

typedef struct {
	void (*notify)(void *f, unsigned queue);
	uint8 (*config)(const void *f, uint32 at);
	void (*working)(void *f, std_bool on);
} Device;

static std_bool is_working(const Virtio *v) { return (v->status & (DRIVER_OK | NEEDS_RESET)) == DRIVER_OK; }

static void line(Virtio *v)
{
	VIRTIO_LINE(V14);
	if (v->high != (v->bits != 0U)) {
		v->high = !v->high;
		part_output('i', v->high);
	}
}

static void set_status(Virtio *v, const Device *device, uint32 status)
{
	std_bool before = is_working(v);
	v->status = status;
	if (device->working != NULL && is_working(v) != before) {
		device->working(v, !before);
	}
}

static void broken(Virtio *v, const Device *device)
{
	VIRTIO_LINE(V18);
	set_status(v, device, v->status | NEEDS_RESET);
	v->bits |= CHANGED;
	line(v);
}

static void clear(Virtio *v, const Device *device)
{
	VIRTIO_LINE(V12);
	memset(v->q, 0, sizeof(v->q));
	v->offered_sel = v->wanted_sel = v->sel = v->bits = 0;
	v->wanted = 0;
	set_status(v, device, 0);
	line(v);
}

static void virtio_reset(Virtio *v, const Device *device)
{
	VIRTIO_LINE(V01);
	clear(v, device);
	v->generation = 0;
	v->high = FALSE;
	part_output('i', 0);
}

static void half(uint64 *value, uint32 high, uint32 data)
{
	*value = high ? (*value & UINT32_MAX) | (uint64)data << 32 : (*value >> 32) << 32 | data;
}

static uint64 virtio_read(Virtio *v, const Device *device, uint32 at, uint32 size)
{
	const Queue *q = v->sel < v->count ? &v->q[v->sel] : NULL;
	VIRTIO_LINE(V02);
	if (at >= 0x200U || at % size || (at < CONFIG && size != 4U) || size > 4U) {
		return UINT64_MAX;
	}
	if (at >= CONFIG) {
		uint64 value = 0;
		VIRTIO_LINE(V06);
		for (uint32 i = size; i-- > 0U;) {
			value = value << 8 | device->config(v, at - CONFIG + i);
		}
		return value;
	}
	VIRTIO_LINE(V03);
	switch (at) {
	case 0: return 0x74726976;
	case 4: return 2;
	case 8: return v->id;
	case 12: return 0x52485441;
	case OFFERED: return v->offered_sel == 0U ? (uint32)v->offered : v->offered_sel == 1U ? v->offered >> 32 : 0U;
	case NUM_MAX: return q ? 256U : 0U;
	case READY: return q && q->ready;
	case BITS: return v->bits;
	case STATUS: return v->status;
	case GENERATION: return v->generation;
	default: return 0;
	}
}

static uint64 virtio_write(Virtio *v, const Device *device, uint32 at, uint32 size, uint32 value)
{
	static const uint32 lists[] = {DESC, DRIVER, DEVICE};
	Queue *q = v->sel < v->count ? &v->q[v->sel] : NULL;
	VIRTIO_LINE(V02);
	if (at >= 0x200U || at % size || (at < CONFIG && size != 4U) || size > 4U) {
		return UINT64_MAX;
	}
	if (at >= CONFIG) {
		return 0;
	}
	if (at == OFFERED_SEL || at == WANTED_SEL || at == SEL) {
		VIRTIO_LINE(V07);
		*(at == OFFERED_SEL ? &v->offered_sel : at == WANTED_SEL ? &v->wanted_sel : &v->sel) = value;
	} else if (at == WANTED && v->wanted_sel < 2U) {
		VIRTIO_LINE(V08);
		half(&v->wanted, v->wanted_sel, value);
	} else if (at == NOTIFY && value < v->count) {
		VIRTIO_LINE(V11);
		device->notify(v, value);
	} else if (at == ACK) {
		VIRTIO_LINE(V13);
		v->bits &= ~value;
		line(v);
	} else if (at == STATUS) {
		if (value == 0U) {
			clear(v, device);
		} else {
			VIRTIO_LINE(V16);
			if ((v->wanted | v->offered) != v->offered || !(v->wanted & VERSION_1)) {
				value &= ~(uint32)FEATURES_OK;
			}
			set_status(v, device, (value & 0xffU) | (v->status & NEEDS_RESET));
		}
	} else if (at == NUM && q) {
		VIRTIO_LINE(V09);
		q->num = value;
	} else if (at == READY && q) {
		VIRTIO_LINE(V10);
		q->next = q->used = 0;
		q->ready = FALSE;
		for (uint32 n = 1; n <= 256U; n *= 2U) {
			q->ready |= value == 1U && q->num == n;
		}
	} else if (q) {
		for (unsigned i = 0; i < 3U; i++) {
			if (at == lists[i] || at == lists[i] + 4U) {
				VIRTIO_LINE(V09);
				half(&q->at[i], at - lists[i], value);
			}
		}
	}
	part_output('b', 1);
	return 0;
}

/* 1 and the head of the next chain, 0: none, -1: out of the memory */
static int next_chain(const Virtio *v, const Queue *q, uint16 *head)
{
	uint8 two[2];
	VIRTIO_LINE(V17);
	if (mem_read(v->mem, q->at[1] + 2U, two, 2) != 0) {
		return -1;
	}
	if (little(two, 2) == q->next) {
		return 0;
	}
	if (mem_read(v->mem, q->at[1] + 4U + 2U * (uint64)(q->next % q->num), two, 2) != 0) {
		return -1;
	}
	*head = (uint16)little(two, 2);
	return 1;
}

typedef struct {
	uint64 address;
	uint32 size, flags;
} Piece;

/* The pieces of a chain, their number, or -1 */
static int chain(const Virtio *v, const Queue *q, uint32 slot, Piece pieces[256])
{
	VIRTIO_LINE(V19);
	for (uint32 i = 0; i < q->num; i++) {
		uint8 d[16];
		if (slot >= q->num || mem_read(v->mem, q->at[0] + 16U * (uint64)slot, d, 16) != 0) {
			return -1;
		}
		pieces[i] = (Piece){little(d, 8), (uint32)little(d + 8, 4), (uint32)little(d + 12, 2)};
		if (pieces[i].flags & INDIRECT) {
			return -1;
		}
		if (!(pieces[i].flags & MORE)) {
			return (int)i + 1;
		}
		slot = (uint32)little(d + 14, 2);
	}
	return -1;
}

static int give_back(Virtio *v, Queue *q, uint16 head, uint32 size)
{
	uint8 element[8], two[2];
	VIRTIO_LINE(V20);
	set_little(element, 4, head);
	set_little(element + 4, 4, size);
	if (mem_write(v->mem, q->at[2] + 4U + 8U * (uint64)(q->used % q->num), element, 8) != 0) {
		return -1;
	}
	q->next++;
	set_little(two, 2, ++q->used);
	if (mem_write(v->mem, q->at[2] + 2U, two, 2) != 0 || mem_read(v->mem, q->at[1], two, 2) != 0) {
		return -1;
	}
	if (!(two[0] & 1U)) {
		v->bits |= USED;
		line(v);
	}
	return 0;
}

static void virtio_x(const Virtio *v, PartX *to)
{
	part_x(to, "irq_level", v->high);
	part_x(to, "device_features_sel", v->offered_sel);
	part_x(to, "driver_features_sel", v->wanted_sel);
	part_x(to, "driver_features", v->wanted);
	part_x(to, "queue_sel", v->sel);
	part_x(to, "interrupts", v->bits);
	part_x(to, "status", v->status);
	part_x(to, "generation", v->generation);
	for (unsigned i = 0; i < v->count; i++) {
		part_x(to, "num", v->q[i].num);
		part_x(to, "ready", v->q[i].ready);
		part_x(to, "desc", v->q[i].at[0]);
		part_x(to, "driver", v->q[i].at[1]);
		part_x(to, "device", v->q[i].at[2]);
		part_x(to, "next", v->q[i].next);
		part_x(to, "used", v->q[i].used);
	}
}

/* One queue is set up with the driver's memory. feature: the lower half that it wants */
#define WR(at, value) {0, {WRITE, (at) | 4U << 16, value}, 0, "b1"}
#define RD(at, value) {0, {READ, (at) | 4U << 16, 0}, value, ""}
#define SET_UP(queue) WR(SEL, queue), WR(NUM, SLOTS), WR(DESC, 0x400U * (queue)), WR(DRIVER, 0x400U * (queue) + 0x100U), \
	WR(DEVICE, 0x400U * (queue) + 0x200U), WR(READY, 1)
#define AGREE(feature) WR(STATUS, 3), WR(WANTED, feature), WR(WANTED_SEL, 1), WR(WANTED, 1), WR(STATUS, 11)

/* A driver at work, with mistakes */
static PartEvent register_event(PartRandom *random, const Virtio *v)
{
	static const uint32 reads[] = {0, 4, 8, 12, OFFERED, NUM_MAX, READY, BITS, BITS, STATUS, GENERATION, CONFIG, CONFIG + 4, 0x18, 0x104};
	static const uint32 writes[] = {OFFERED_SEL, WANTED, WANTED_SEL, SEL, NUM, READY, STATUS, DESC, DRIVER + 4, DEVICE, 0x18, CONFIG};
	static const uint32 values[] = {0, 0, 1, 1, 2, 3, 8, 15, 256, 0x100, 0x200, 0x4000, UINT32_MAX};
	uint32 what = part_random(random, 40);
	if (what < 12U) {
		uint32 at = PART_PICK(random, reads), size = part_random(random, 8) ? 4U : 1U << part_random(random, 4);
		return (PartEvent){READ, at | size << 16, 0};
	}
	if (what < 26U) {
		return (PartEvent){WRITE, ACK | 4U << 16, v->bits};
	}
	/* Set up again what is not as it should be */
	if (v->status == 0U || (v->status & NEEDS_RESET)) {
		return (PartEvent){WRITE, STATUS | 4U << 16, v->status ? 0U : 3U};
	}
	if (!(v->wanted & VERSION_1)) {
		return (PartEvent){WRITE, (v->wanted_sel == 1U ? WANTED : WANTED_SEL) | 4U << 16, 1};
	}
	for (unsigned i = 0; i < v->count; i++) {
		const Queue *q = &v->q[i];
		uint32 at = v->sel != i ? SEL : q->at[0] != desc_at(i) ? DESC : q->at[1] != driver_at(i) ? DRIVER : q->at[2] != device_at(i) ? DEVICE :
			q->num != SLOTS ? NUM : READY;
		uint32 value = at == SEL ? i : at == DESC ? desc_at(i) : at == DRIVER ? driver_at(i) : at == DEVICE ? device_at(i) : at == NUM ? SLOTS : 1U;
		if (!q->ready && !(at == DESC && q->at[0] >> 32)) {
			return (PartEvent){WRITE, at | 4U << 16, value};
		}
	}
	if (!(v->status & DRIVER_OK)) {
		return (PartEvent){WRITE, STATUS | 4U << 16, 15};
	}
	if (what < 34U) {
		return (PartEvent){WRITE, NOTIFY | 4U << 16, part_random(random, v->count + (part_random(random, 9) == 0U))};
	}
	uint32 at = PART_PICK(random, writes), value = PART_PICK(random, values);
	if (at == NUM && v->sel < v->count && v->q[v->sel].ready) {	/* N1 */
		at = OFFERED_SEL;
	}
	return (PartEvent){WRITE, at | (part_random(random, 20) ? 4U : 2U) << 16, value};
}

#endif
