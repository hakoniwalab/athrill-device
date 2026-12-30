/* docs/design/state/virtio-block.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#define VIRTIO_LINE(id) L(id)
#define LINES(X) X(V01) X(V02) X(V03) X(V06) X(V07) X(V08) X(V09) X(V10) X(V11) X(V12) X(V13) X(V14) X(V16) X(V17) X(V18) X(V19) X(V20) \
	X(B01) X(B02) X(B03) X(B04) X(R01) X(R02) X(R03) X(X01) X(X02) X(X03) X(X04) X(X05) X(X06) X(X07) X(C01)
PART_LINES(LINES);
#include "virtio_formula.h"
#include "models.h"
#include "disk_changes.h"

enum { OFFER = MORE_EVENTS, MEMORY, RESET };
enum { SECTOR = 512, SECTORS = 24, HEAD = 0x1000, ANSWER = 0x1200, DATA = 0x1400 };
enum { IN = 0, OUT = 1, FLUSH = 4, ID = 8 };
#define RO (1ULL << 5)
#define CAN_FLUSH (1ULL << 9)

/* P: a disk to write, one to read only */
enum { DISK, READ_ONLY, CONFIG_COUNT };

typedef struct {
	uint8 data[SECTORS * SECTOR];
} Disk;

static void new_disk(Disk *disk)
{
	for (uint32 i = 0; i < sizeof(disk->data); i++) {
		disk->data[i] = (uint8)(i + i / SECTOR * 13U);
	}
}

/* The driver writes a request. Shapes of a chain: */
enum { PLAIN, SPLIT, TOGETHER, SHORT_HEAD, NO_ANSWER, MIXED, ODD, FAR, WRONG_FLAG, CIRCLE, NO_SLOT, ANSWER_FAR, MANY, INDIRECT_ONE, HEAD_FAR, WRAPS, SHAPES };
#define REQUEST(shape, type, sectors) ((uint64)(shape) | (uint64)(type) << 8 | (uint64)(sectors) << 16)

static void request(uint8 *mem, uint64 a, uint64 sector)
{
	unsigned shape = a & 0xffU, type = a >> 8 & 0xffU, index = driver_index(mem, 0);
	uint32 size = (uint32)(a >> 16) * SECTOR, way = type == OUT ? 0U : WRITABLE;
	unsigned slot = index % 2U * 4U, i = slot;		/* two chains at a time */
	uint32 head = HEAD + slot * 16U, answer = ANSWER + slot * 16U, data = DATA + (slot ? 0x1000U : 0U);
	if (type == ID) {
		size = 20;
	}
	memset(mem + head, 0, 16);
	set_little(mem + head, 4, type);
	set_little(mem + head + 8, 8, sector);
	switch (shape) {
	case SPLIT:	/* the header in two pieces, and an empty one */
		descriptor(mem, 0, i, head, 5, MORE, i + 1U);
		descriptor(mem, 0, i + 1U, head + 5U, 11U + (way ? 0U : size), MORE, i + 2U);
		if (!way) {
			memmove(mem + head + 32, mem + head, 0);
		}
		descriptor(mem, 0, i + 2U, data, way ? size : 0U, MORE | way, i + 3U);
		descriptor(mem, 0, i + 3U, answer, 1, WRITABLE, 0);
		break;
	case TOGETHER:	/* the data and the answer in one piece */
		descriptor(mem, 0, i, head, 16, MORE, i + 1U);
		descriptor(mem, 0, i + 1U, data, size + 1U, WRITABLE, 0);
		break;
	case SHORT_HEAD:
		descriptor(mem, 0, i, head, 15, MORE, i + 1U);
		descriptor(mem, 0, i + 1U, answer, 1, WRITABLE, 0);
		break;
	case NO_ANSWER:
		descriptor(mem, 0, i, head, 16, MORE, i + 1U);
		descriptor(mem, 0, i + 1U, data, 0, WRITABLE, 0);
		break;
	case MIXED:	/* to read behind to write */
		descriptor(mem, 0, i, head, 16, MORE, i + 1U);
		descriptor(mem, 0, i + 1U, data, size, MORE | WRITABLE, i + 2U);
		descriptor(mem, 0, i + 2U, data, 0, 0, 0);
		break;
	case CIRCLE:
		descriptor(mem, 0, i, head, 16, MORE, i);
		break;
	case NO_SLOT:
		descriptor(mem, 0, i, head, 16, MORE, SLOTS);
		break;
	default:
		descriptor(mem, 0, i, shape == HEAD_FAR ? MEM - 8U : head, 16, MORE | (shape == WRONG_FLAG ? 8U : 0U) | (shape == INDIRECT_ONE ? INDIRECT : 0U),
			i + 1U);
		descriptor(mem, 0, i + 1U, shape == FAR ? MEM - 8U : shape == WRAPS ? UINT64_MAX - 3U : data, shape == ODD ? size - 1U : size, MORE | way, i + 2U);
		descriptor(mem, 0, i + 2U, shape == ANSWER_FAR ? MEM : answer, 1, WRITABLE, 0);
	}
	offer(mem, 0, i);
	if (shape == MANY) {	/* the index runs away */
		set_little(mem + driver_at(0) + 2U, 2, index + SLOTS + 1U);
	}
}

/* MEMORY: the driver wants no interrupts, or does */
static void memory(uint8 *mem, uint64 a) { mem[driver_at(0)] = (uint8)a; }

/* The world around the model. Its disk is here in place of disk_changes.c, which docs/design/state/sd-card.md has. */

static const AthrillDeviceModelOps *const model = &athrill_device_virtio_block_model;

typedef struct {
	void *disk;
	unsigned config;
	uint8 mem[MEM];
	Disk image;
	AthrillDeviceNode node;
} World;

static DiskChanges *plugged;
static unsigned asked;
DiskChanges *disk_changes_open(const char *image, const char *directory, const char *setting, uint64_t *size)
{
	if (strcmp(image, "the image") != 0 || strcmp(directory, "here") != 0 || strcmp(setting, "DEVICE_CONFIG_DISK_root") != 0) {
		return NULL;
	}
	*size = SECTORS * SECTOR;
	return plugged;
}
void disk_changes_close(DiskChanges *disk) { (void)disk; }
void disk_changes_read(DiskChanges *disk, uint64_t offset, uint8_t *data, uint32_t length)
{
	part_touch();
	memcpy(data, ((Disk *)disk)->data + offset, length);
}
void disk_changes_write(DiskChanges *disk, uint64_t offset, const uint8_t *data, uint32_t length)
{
	part_touch();
	memcpy(((Disk *)disk)->data + offset, data, length);
	part_output('w', offset);
}
void disk_changes_state(DiskChanges *disk, const AthrillStateIo *io, const char *setting, const char *image)
{
	(void)io;
	if (disk == NULL || strcmp(setting, "DEVICE_CONFIG_DISK_root") != 0 || strcmp(image, "the image") != 0) {
		part_fail("another disk");
	}
	asked++;
}

static sint32 get_property(void *context, const char *key, const void **data, uint32 *size)
{
	const World *w = context;
	*data = "root";
	*size = 5;
	return strcmp(key, "athrill,disk") == 0 || (w->config == READ_ONLY && strcmp(key, "read-only") == 0) ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x200;
	return index == 0U ? 0 : -1;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	(void)context;
	*value = "the image";
	return strcmp(key, "DEVICE_CONFIG_DISK_root") == 0 ? 0 : -1;
}

static const char *changes_directory(void *context) { (void)context; return "here"; }
static void end_batch(void *context) { (void)context; part_output('b', 1); }
static sint32 irq_set(void *context, AthrillDeviceIrqLine irq, std_bool level)
{
	(void)context;
	part_output(irq.value == IRQ ? 'i' : 'x', level);
	return 0;
}
static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	return mem_read(((World *)context)->mem, address, data, size);
}
static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	return mem_write(((World *)context)->mem, address, data, size);
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *irq)
{
	(void)context;
	irq->value = IRQ;
	return name == NULL && index == 0U ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .host_value = host_value,
		.changes_directory = changes_directory, .end_batch = end_batch, .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_interrupt = get_interrupt };
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_property = get_property, .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/disk", .ops = &node, .context = w };
	new_disk(&w->image);
	plugged = (DiskChanges *)&w->image;
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->disk) != 0 || model->connect(w->disk, &connect) != 0 || model->reset(w->disk) != 0) {
		part_fail("cannot create the disk");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->disk);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->disk; }
static void carry(void *from, void *to)
{
	memcpy(((World *)to)->mem, ((World *)from)->mem, MEM);
	((World *)to)->image = ((World *)from)->image;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	uint64 value = 0;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	if (model->tick(w->disk, clock, &result) != 0 || result.next_event_interval != ATHRILL_DEVICE_NO_EVENT) {
		part_fail("a disk has no time");
	}
	begins(w->mem, e, RESET);
	switch (e->op) {
	case READ:
		return model->mmio->read(w->disk, BASE + at, size, &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->disk, BASE + at, size, e->b);
	case OFFER:
		request(w->mem, e->a, e->b);
		return 0;
	case MEMORY:
		memory(w->mem, e->a);
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->disk);
	}
}

/* F */

typedef struct {
	Virtio v;	/* first, for virtio_formula.h */
	Disk disk;
	unsigned config;
} F;

typedef struct {
	uint64 address;
	uint32 size, flags;
} Piece;

/* The pieces of a chain, their number, or -1 */
static int chain(const Virtio *v, const Queue *q, uint32 slot, Piece pieces[256])
{
	L(V19);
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

/* The bytes of pieces, one after the other */
typedef struct {
	Piece part[8];
	unsigned count;
	uint64 size;
} Bytes;

static void add(Bytes *b, Piece piece)
{
	if (piece.size) {
		b->part[b->count++] = piece;
		b->size += piece.size;
	}
}

/* Its first bytes, which are taken away. FALSE: not in the memory */
static std_bool take(const F *f, Bytes *b, uint8 *to, uint32 size)
{
	b->size -= size;
	while (size) {
		Piece *p = &b->part[0];
		uint32 n = p->size < size ? p->size : size;
		if (mem_read(f->v.mem, p->address, to, n) != 0) {
			return FALSE;
		}
		to += n;
		size -= n;
		p->address += n;
		p->size -= n;
		if (!p->size) {
			b->count--;
			memmove(p, p + 1, b->count * sizeof(*p));
		}
	}
	return TRUE;
}

/* The answer, or -1. put: bytes for the driver */
static int act(F *f, uint32 type, uint64 sector, const Bytes *data, uint32 *put)
{
	uint8 id[20] = "root";
	uint64 at = sector * SECTOR;
	switch (type) {
	case IN:
	case OUT:
		if ((type == OUT && f->config == READ_ONLY) || data->size == 0U || data->size % SECTOR || sector >= SECTORS ||
		    data->size / SECTOR > SECTORS - sector) {
			L(X02);
			return 1;
		}
		for (unsigned i = 0; i < data->count; i++) {
			const Piece *p = &data->part[i];
			if (type == OUT) {
				L(X03);
				if (mem_read(f->v.mem, p->address, f->disk.data + at, p->size) != 0) {
					return -1;
				}
				part_output('w', at);
			} else {
				L(X01);
				if (mem_write(f->v.mem, p->address, f->disk.data + at, p->size) != 0) {
					return -1;
				}
				*put += p->size;
			}
			at += p->size;
		}
		return 0;
	case FLUSH:
		L(X04);
		return 0;
	case ID:
		if (data->size < sizeof(id)) {
			L(X06);
			return 1;
		}
		L(X05);
		for (unsigned i = 0; *put < sizeof(id); i++) {
			uint32 n = data->part[i].size < sizeof(id) - *put ? data->part[i].size : (uint32)sizeof(id) - *put;
			if (mem_write(f->v.mem, data->part[i].address, id + *put, n) != 0) {
				return -1;
			}
			*put += n;
		}
		return 0;
	default:
		L(X07);
		return 2;
	}
}

static std_bool serve(F *f, uint16 head)
{
	Piece pieces[256];
	Bytes to_read = {0}, to_write = {0};
	uint8 header[16], status;
	uint32 put = 0;
	int n = chain(&f->v, &f->v.q[0], head, pieces);
	L(R01);
	for (int i = 0; i < n; i++) {
		if (pieces[i].address > UINT64_MAX - pieces[i].size || pieces[i].flags & ~3U || (i && (pieces[i - 1].flags & ~pieces[i].flags & WRITABLE))) {
			return FALSE;
		}
	}
	if (n < 1 || !(pieces[n - 1].flags & WRITABLE) || !pieces[n - 1].size) {
		return FALSE;
	}
	Piece answer = pieces[n - 1];
	answer.address += --pieces[n - 1].size;
	for (int i = 0; i < n; i++) {
		add(pieces[i].flags & WRITABLE ? &to_write : &to_read, pieces[i]);
	}
	L(R02);
	if (to_read.size < 16U || !take(f, &to_read, header, 16)) {
		return FALSE;
	}
	uint32 type = (uint32)little(header, 4);
	L(R03);
	if (((type == IN || type == ID) && to_read.size) || (type == OUT && to_write.size)) {
		return FALSE;
	}
	int result = act(f, type, little(header + 8, 8), type == OUT ? &to_read : &to_write, &put);
	status = (uint8)result;
	return result >= 0 && mem_write(f->v.mem, answer.address, &status, 1) == 0 && give_back(&f->v, &f->v.q[0], head, put + 1U) == 0;
}

static uint8 config(const void *context, uint32 at)
{
	(void)context;
	L(C01);
	return at == 0U ? SECTORS : 0U;
}

static void notify(void *context, unsigned queue);
static const Device device = {notify, config, NULL};

static void notify(void *context, unsigned queue)
{
	F *f = context;
	Queue *q = &f->v.q[queue];
	if (!is_working(&f->v) || !q->ready) {
		L(B01);
		return;
	}
	if (q->at[0] > UINT64_MAX - 16U * q->num || q->at[1] > UINT64_MAX - 4U - 2U * q->num || q->at[2] > UINT64_MAX - 4U - 8U * q->num) {
		L(B02);
		broken(&f->v, &device);
		return;
	}
	for (uint32 n = 0;; n++) {
		uint16 head;
		int found = next_chain(&f->v, q, &head);
		L(B03);
		if (found == 0) {
			return;
		}
		if (found < 0 || n >= q->num || !serve(f, head)) {
			L(B04);
			broken(&f->v, &device);
			return;
		}
	}
}

static void start(void *context, unsigned number)
{
	F *f = context;
	f->config = number;
	f->v.id = 2;
	f->v.count = 1;
	f->v.offered = VERSION_1 | CAN_FLUSH | (number == READ_ONLY ? RO : 0U);
	new_disk(&f->disk);
	virtio_reset(&f->v, &device);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	(void)clock;
	(void)known;
	begins(f->v.mem, e, RESET);
	switch (e->op) {
	case READ: return virtio_read(&f->v, &device, at, size);
	case WRITE: return virtio_write(&f->v, &device, at, size, (uint32)e->b);
	case OFFER: request(f->v.mem, e->a, e->b); return 0;
	case MEMORY: memory(f->v.mem, e->a); return 0;
	default: virtio_reset(&f->v, &device); return 0;
	}
}

static void x(const void *context, PartX *to) { virtio_x(&((const F *)context)->v, to); }

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "irq_level") == (part_value(saved, "interrupts") != 0U), "C01");
	PART_CHECK(!part_value(saved, "ready") || (part_value(saved, "num") >= 1U && part_value(saved, "num") <= 256U), "C02");
	PART_CHECK(part_value(saved, "next") == part_value(saved, "used"), "C03");
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint8 types[] = {IN, IN, IN, OUT, OUT, OUT, FLUSH, ID, 3, 13};
	const F *f = context;
	uint32 what = part_random(random, 100);
	if (what < 1U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (what < 4U) {
		return (PartEvent){MEMORY, part_random(random, 2), 0};
	}
	if (what < 40U && (uint16)(driver_index(f->v.mem, 0) - f->v.q[0].next) < 2U) {
		uint32 shape = part_random(random, 12) ? part_random(random, 3) : part_random(random, SHAPES);
		uint32 type = PART_PICK(random, types), sectors = part_random(random, 4);
		uint64 sector = part_random(random, 15) ? part_random(random, SECTORS + 2) : UINT64_MAX;
		return (PartEvent){OFFER, REQUEST(shape, type, sectors), sector};
	}
	if (what < 60U && is_working(&f->v)) {
		return (PartEvent){WRITE, NOTIFY | 4U << 16, 0};
	}
	return register_event(random, &f->v);
}

/* F01 to F09 of the document */
#define ASK(shape, type, sectors, sector) {0, {OFFER, REQUEST(shape, type, sectors), sector}, 0, ""}
#define GO(outputs) {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, outputs}
#define ACKED WR_(ACK, 3, "i0 b1")
#define WR_(at, value, outputs) {0, {WRITE, (at) | 4U << 16, value}, 0, outputs}
#define START SET_UP(0), AGREE(CAN_FLUSH), WR(STATUS, 15)
#define WRONG(shape, type) ASK(shape, type, 1, 0), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, RD(STATUS, 79), RD(BITS, 2), {0, {RESET, 0, 0}, 0, "i0 i0"}
static const PartStep f01[] = {
	RD(0, 0x74726976), RD(4, 2), RD(8, 2), RD(12, 0x52485441), RD(OFFERED, 0x200), WR(OFFERED_SEL, 1), RD(OFFERED, 1), WR(OFFERED_SEL, 2), RD(OFFERED, 0),
	RD(NUM_MAX, 256), WR(SEL, 1), RD(NUM_MAX, 0), RD(READY, 0), WR(NUM, 8), WR(READY, 1), RD(READY, 0), RD(0x18, 0), RD(CONFIG, SECTORS), RD(CONFIG + 4, 0),
	{0, {READ, CONFIG | 1U << 16, 0}, SECTORS, ""}, {0, {READ, 0 | 2U << 16, 0}, -1, ""}, {0, {READ, 2 | 4U << 16, 0}, -1, ""}, {0, {READ, 0x200 | 4U << 16, 0}, -1, ""},
	{0, {READ, CONFIG | 8U << 16, 0}, -1, ""}, {0, {WRITE, STATUS | 2U << 16, 1}, -1, ""}, {0, {WRITE, CONFIG | 4U << 16, 1}, 0, ""}, RD(GENERATION, 0)
};
static const PartStep f02[] = {	/* features: not asked for the new one, too many, right */
	WR(STATUS, 11), RD(STATUS, 3), AGREE(CAN_FLUSH | 1), RD(STATUS, 3), WR(WANTED_SEL, 0), AGREE(CAN_FLUSH), RD(STATUS, 11), WR(WANTED_SEL, 2), WR(WANTED, 5),
	WR(STATUS, 11), RD(STATUS, 11), WR(STATUS, 0), RD(STATUS, 0), WR(STATUS, 11), RD(STATUS, 3)
};
static const PartStep f03[] = {	/* read, and the interrupt */
	START, ASK(PLAIN, IN, 1, 1), GO("a5120 d958463 a4608 d257 a516 d161167 a514 d132355 i1 b1"), RD(BITS, 1), ACKED, RD(BITS, 0), GO("b1")
};
static const PartStep f04[] = {	/* write, read back in other shapes, over the end of the ring, without interrupts */
	START, {0, {MEMORY, 1, 0}, 0, ""}, ASK(PLAIN, OUT, 2, 3), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, RD(BITS, 0), ASK(TOGETHER, IN, 2, 3), ASK(SPLIT, OUT, 1, 9),
	{0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, ASK(SPLIT, IN, 1, 9), ASK(PLAIN, IN, 3, 9), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, ASK(PLAIN, FLUSH, 0, 0),
	ASK(PLAIN, ID, 0, 0), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, ASK(PLAIN, IN, 1, 0), ASK(PLAIN, IN, 1, 1), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, RD(STATUS, 15)
};
static const PartStep f05[] = {	/* answers with an error: outside, not a whole sector, nothing, unknown. An ID that does not fit */
	START, ASK(PLAIN, IN, 2, 23), GO("a4608 d258 a516 d29069 a514 d132355 i1 b1"), ACKED, ASK(ODD, IN, 1, 0), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, ASK(PLAIN, IN, 0, 0),
	ASK(PLAIN, 3, 0, 0), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, ASK(PLAIN, IN, 1, UINT64_MAX), ASK(ODD, ID, 0, 0), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, RD(STATUS, 15)
};
static const PartStep f06[] = {START, ASK(PLAIN, OUT, 1, 0), GO("a4608 d258 a516 d29069 a514 d132355 i1 b1")};	/* read only */
static const PartStep f07[] = {	/* wrong chains: it needs a reset */
	START, WRONG(SHORT_HEAD, IN), START, WRONG(NO_ANSWER, IN), START, WRONG(MIXED, IN), START, WRONG(FAR, IN), START, WRONG(FAR, OUT), START, WRONG(WRONG_FLAG, IN),
	START, WRONG(CIRCLE, IN), START, WRONG(NO_SLOT, IN), START, WRONG(ANSWER_FAR, IN), START, WRONG(INDIRECT_ONE, IN), START, WRONG(HEAD_FAR, IN),
	START, WRONG(WRAPS, IN), START, WRONG(FAR, ID), START, ASK(MANY, FLUSH, 0, 0), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, NULL}, RD(STATUS, 79), RD(BITS, 3)
};
static const PartStep f08[] = {	/* wrong queues */
	START, WR(DRIVER + 4, UINT32_MAX), WR(DRIVER, UINT32_MAX), {0, {WRITE, NOTIFY | 4U << 16, 0}, 0, "i1 b1"}, RD(STATUS, 79), WR(STATUS, 15), RD(STATUS, 79), GO("b1"),
	WR_(STATUS, 0, "i0 b1"), START, WR(DRIVER, MEM - 2), GO("i1 b1"), WR_(STATUS, 0, "i0 b1"), START, WR(DRIVER, MEM - 5), GO(NULL)
};
static const PartStep f09[] = {	/* not ready, sizes */
	AGREE(0), WR(STATUS, 15), ASK(PLAIN, FLUSH, 0, 0), GO("b1"), SET_UP(0), WR(READY, 0), WR(NUM, 3), WR(READY, 1), RD(READY, 0), WR(NUM, 512), WR(READY, 1),
	RD(READY, 0), WR(NUM, 8), WR(READY, 2), RD(READY, 0), WR(READY, 1), RD(READY, 1), WR(NOTIFY, 1), GO(NULL)
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", DISK, f01), PART_SCRIPT("F02", DISK, f02), PART_SCRIPT("F03", DISK, f03), PART_SCRIPT("F04", DISK, f04), PART_SCRIPT("F05", DISK, f05),
	PART_SCRIPT("F06", READ_ONLY, f06), PART_SCRIPT("F07", DISK, f07), PART_SCRIPT("F08", DISK, f08), PART_SCRIPT("F09", DISK, f09)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const Virtio *f = context; const Queue *q = &f->q[0]; (void)last; (void)t; (void)q; return (condition); }
AT(s01, f->wanted != 0U && !(f->status & FEATURES_OK))
AT(s02, q->num == SLOTS && !q->ready)
AT(s03, is_working(f) && q->ready && driver_index(f->mem, 0) != q->next)
AT(s04, f->bits == USED && q->next > SLOTS)
AT(s05, f->status & NEEDS_RESET)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}};

static std_bool quiet(const void *context) { return !((const Virtio *)context)->high; }
static std_bool ready(const void *context) { return ((const Virtio *)context)->q[0].ready; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {{"C01", "irq_level", 1, quiet}, {"C02", "num", 0, ready}, {"C03", "used", 0xfff0, any}};

/* The image is asked for in each state */
static void more(void)
{
	World *w = open_world(DISK, FALSE);
	asked = 0;
	part_free(part_save(w));
	if (asked == 0U) {
		part_fail("the image is not told");
	}
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const PartStep begin[] = {START};
	static const PartNeedless needless[] = {
		{"refuse a queue that is ready has a wrong size", "the disk looks at the size itself, the network card does not"}
	};
	static const char *const checks[] = {"generation", NULL};	/* the configuration of a disk does not change */
	const PartCheck check = {
		.name = "virtio-block", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {READ, 0 | 4U << 16, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .checks = checks, .needless = needless, .needless_count = PART_COUNT(needless),
		.more = more
	};
	return part_check_main(&check, argc, argv);
}
