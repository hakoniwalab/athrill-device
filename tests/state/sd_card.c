/* docs/design/state/sd-card.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "athrill_protocol_sd.h"
#include "sdcard_card.h"
#include "test_check.h"

#include <string.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#define rmdir _rmdir
#define mkdir(path, mode) _mkdir(path)
#endif

enum { N8 = 1 };
enum { COMMAND, READ, WRITE, DONE, RESET };
enum { IDLE, READY, IDENT, STBY, TRAN, DATA, RCV };
enum { IMAGE, LARGER, ABSENT };
enum { BLOCK = 512, UNIT = 512 * 1024, FIRST = 16, LAST = 2, RCA = 0x1234,
	PAGE = 4096, PAGES = 3 };

static unsigned size_of(unsigned config)
{
	return config == ABSENT ? 0 : config == LARGER ? 2 * UNIT : UNIT;
}

/* The middle of the image is a hole. The last byte is outside the card. */
typedef struct {
	uint8 first[FIRST * BLOCK], last[LAST * BLOCK];
	uint8 tail;
} Image;

static void fill(uint8 *data, unsigned n, uint8 seed)
{
	for (unsigned i = 0; i < n; i++) {
		data[i] = (uint8)(seed + i * 7U + i / 256U);
	}
}

static void base(Image *image)
{
	memset(image, 0, sizeof(*image));
	fill(image->first, BLOCK, 1);
	fill(image->first + 5 * BLOCK, BLOCK, 5);
	fill(image->last + BLOCK, BLOCK, 9);
	image->tail = 0x1a;
}

static uint64 checksum(const uint8 *data, unsigned n)
{
	uint64 hash = 14695981039346656037ULL;
	for (unsigned i = 0; i < n; i++) {
		hash = (hash ^ data[i]) * 1099511628211ULL;
	}
	return hash;
}

/* The whole blocks touched by a write, including the two ends of a partial one */
static unsigned changed(uint64 offset, unsigned n, unsigned size)
{
	if (offset >= size || n == 0U) {
		return 0;
	}
	unsigned end = (unsigned)offset + n;
	if (end > size) {
		end = size;
	}
	return (end + BLOCK - 1U) / BLOCK * BLOCK - (unsigned)offset / BLOCK * BLOCK;
}

static uint64 answer(const AthrillSdResponse *r)
{
	if (r->kind == ATHRILL_SD_RESPONSE_LONG) {
		for (unsigned i = 1; i < 4; i++) {
			part_output('w', r->words[i]);
		}
	}
	return r->words[0] | (uint64)r->kind << 32 | (uint64)r->has_index << 34 | (uint64)r->data << 35;
}

/* The model and what is around it */

typedef struct {
	void *card;
	const AthrillSdCardOps *ops;
	unsigned config, size;
	std_bool direct;		/* a run without snapshots writes into the image */
	char path[sizeof(TEST_TMP_DIR) + 48], directory[sizeof(TEST_TMP_DIR) + 48];
	FILE *file;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_sdcard_model;

static const char *setting(const World *w)
{
	return w->config == LARGER ? "DEVICE_CONFIG_STM32_SDCARD_IMAGE" : "DEVICE_CONFIG_SDCARD_IMAGE";
}

enum { CHANGES_PATH = sizeof(TEST_TMP_DIR) + 96 };

static void changes_path(const World *w, char *path)
{
	snprintf(path, CHANGES_PATH, "%s/%s", w->directory, setting(w));
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	World *w = context;
	part_touch();
	if (!w->size || strcmp(key, setting(w)) != 0) {
		return -1;
	}
	*value = w->path;
	return 0;
}

static const char *changes_directory(void *context)
{
	World *w = context;
	part_touch();
	return w->direct ? NULL : w->directory;
}

static sint32 provide(void *context, const void *ops, void *card)
{
	World *w = context;
	part_touch();
	w->ops = ops;
	w->card = card;
	return 0;
}

static void put_image(FILE *file, unsigned size, const Image *image)
{
	TEST_CHECK(fseek(file, 0, SEEK_SET) == 0);
	TEST_CHECK(fwrite(image->first, 1, sizeof(image->first), file) == sizeof(image->first));
	TEST_CHECK(fseek(file, size - sizeof(image->last), SEEK_SET) == 0);
	TEST_CHECK(fwrite(image->last, 1, sizeof(image->last), file) == sizeof(image->last));
	TEST_CHECK(fputc(image->tail, file) != EOF && fflush(file) == 0);
}

static void get_image(World *w, Image *image)
{
	TEST_CHECK(fseek(w->file, 0, SEEK_SET) == 0);
	TEST_CHECK(fread(image->first, 1, sizeof(image->first), w->file) == sizeof(image->first));
	TEST_CHECK(fseek(w->file, w->size - sizeof(image->last), SEEK_SET) == 0);
	TEST_CHECK(fread(image->last, 1, sizeof(image->last), w->file) == sizeof(image->last));
	TEST_CHECK(fread(&image->tail, 1, 1, w->file) == 1);
}

static World *open_card(unsigned config, std_bool direct)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.host_value = host_value, .changes_directory = changes_directory
	};
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .sd_card_provide = provide };
	static unsigned serial;
	World *w = calloc(1, sizeof(*w));
	TEST_CHECK(w != NULL);
	w->config = config;
	w->direct = direct;
	w->size = size_of(config);
	if (w->size) {
		for (unsigned tries = 0; w->file == NULL && tries < 1000; tries++) {
			snprintf(w->path, sizeof(w->path), TEST_TMP_DIR "/athrill-state-sd-%u", ++serial);
			w->file = fopen(w->path, "w+bx");
		}
		TEST_CHECK(w->file != NULL && setvbuf(w->file, NULL, _IONBF, 0) == 0);
		Image image;
		base(&image);
		put_image(w->file, w->size, &image);
		snprintf(w->directory, sizeof(w->directory), "%s.d", w->path);
		TEST_CHECK(direct || mkdir(w->directory, 0700) == 0);
	}
	AthrillDeviceCreateArgs create = {&target, w, NULL};
	AthrillDeviceConnectArgs connect = {&resources, w};
	void *card;
	TEST_CHECK(model->create(&create, &card) == 0 && model->connect(card, &connect) == 0);
	TEST_CHECK(w->card == card && w->ops != NULL && model->reset(card) == 0);
	return w;
}

/* F07. The image is byte for byte as before, and nothing was written into its hole. */
static void check_base(World *w)
{
	static uint8 now[2 * UNIT + 1], before[2 * UNIT + 1];
	const size_t length = w->size + 1U;
	Image image;
	base(&image);
	memset(before, 0, length);
	memcpy(before, image.first, sizeof(image.first));
	memcpy(before + w->size - sizeof(image.last), image.last, sizeof(image.last));
	before[w->size] = image.tail;
	TEST_CHECK(fseek(w->file, 0, SEEK_SET) == 0 && fread(now, 1, length, w->file) == length);
	TEST_CHECK(fgetc(w->file) == EOF && memcmp(now, before, length) == 0);
}

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	return open_card(config, FALSE);
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->card);
	if (w->size && !w->direct) {
		char changes[CHANGES_PATH];
		changes_path(w, changes);
		TEST_CHECK(remove(changes) == 0 && rmdir(w->directory) == 0);
		check_base(w);
	}
	if (w->file != NULL) {
		TEST_CHECK(fclose(w->file) == 0 && remove(w->path) == 0);
	}
	free(w);
}

static void *instance(void *world) { return ((World *)world)->card; }

/* D05. Make one read short, then put the file back */
static void short_read(World *w, uint8 *data, unsigned n)
{
	static uint8 all[2 * UNIT + 2 * PAGE];
	char changes[CHANGES_PATH];
	changes_path(w, changes);
	const char *path = w->direct ? w->path : changes;
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file != NULL);
	size_t length = fread(all, 1, sizeof(all), file);
	TEST_CHECK(length < sizeof(all) && fclose(file) == 0);
	file = fopen(path, "wb");
	TEST_CHECK(file != NULL && fclose(file) == 0);
	TEST_CHECK(w->ops->read(w->card, data, n) == 0);
	file = fopen(path, "r+b");
	TEST_CHECK(file != NULL && fwrite(all, 1, length, file) == length && fclose(file) == 0);
}

/* What the card has now, without its commands */
static void seen(World *w, uint64 offset, uint8 *data, unsigned n)
{
	DiskChanges *changes = ((SdCardModel *)w->card)->card.changes;
	if (changes != NULL) {
		disk_changes_read(changes, offset, data, n);
	} else {
		TEST_CHECK(fseek(w->file, (long)offset, SEEK_SET) == 0 && fread(data, 1, n, w->file) == n);
	}
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint8 data[3 * BLOCK];
	unsigned n = (unsigned)e->a;
	(void)clock;
	switch (e->op) {
	case COMMAND: {
		AthrillSdResponse r;
		TEST_CHECK(w->ops->command(w->card, n, (uint32)e->b, &r) == 0);
		return answer(&r);
	}
	case READ:
		if (e->b && w->size) {
			short_read(w, data, n);
		} else {
			TEST_CHECK(w->ops->read(w->card, data, n) == 0);
		}
		return checksum(data, n);
	case WRITE: {
		uint64 offset = ((SdCardModel *)w->card)->card.offset;
		fill(data, n, (uint8)e->b);
		TEST_CHECK(w->ops->write(w->card, data, n) == 0);
		unsigned bytes = changed(offset, n, w->size);
		if (bytes) {
			seen(w, offset / BLOCK * BLOCK, data, bytes);
		}
		if (w->size && offset + n > w->size) {
			TEST_CHECK(fseek(w->file, w->size, SEEK_SET) == 0 && fgetc(w->file) == 0x1a);
			TEST_CHECK(fgetc(w->file) == EOF && !ferror(w->file));
		}
		return checksum(data, bytes);
	}
	case DONE:
		TEST_CHECK(w->ops->transfer_done(w->card) == 0);
		return 0;
	default:
		TEST_CHECK(model->reset(w->card) == 0);
		return 0;
	}
}

/* F, line by line */

#define LINES(X) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) \
	X(C01) X(C02) X(C03) X(C04) X(C05) X(C06) X(C07) X(C08) X(C09) X(C10) X(C11) X(C12) X(C13) X(C14) \
	X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(Z01)
PART_LINES(LINES);

typedef struct {
	uint8 state;
	std_bool app, high_speed, multi;
	uint16 rca;
	uint64 offset;
	uint8 reg[64];
	unsigned pos, length;
	/* written, in block order */
	Image disk;
	std_bool written[FIRST + LAST];
	/* not X */
	unsigned size;
	uint64 start_offset;
	std_bool switching;
	unsigned blocks_written;
	/* What changes in the code by N8 */
	uint64 absent_offset;
	std_bool absent_done;
} F;

static AthrillSdResponse short_answer(uint32 value)
{
	return (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_SHORT, .has_index = TRUE, .words = {value} };
}

static AthrillSdResponse payload(F *f, uint32 r1, unsigned n)
{
	f->length = n;
	f->pos = 0;
	f->state = DATA;
	f->multi = FALSE;
	AthrillSdResponse r = short_answer(r1);
	r.data = ATHRILL_SD_DATA_READ;
	return r;
}

static void switch_status(F *f, uint32 a)
{
	static const uint8 functions[64] = { [1] = 100, [3] = 1, [5] = 1, [7] = 1, [9] = 1, [11] = 1, [13] = 3 };
	memcpy(f->reg, functions, sizeof(functions));
	unsigned speed = a & 15U;
	f->reg[16] = speed == 15U ? (uint8)f->high_speed : speed > 1U ? 15U : (uint8)speed;
	for (unsigned group = 1; group < 6; group++) {
		unsigned function = (a >> (4 * group)) & 15U;
		if (function != 0U && function != 15U) {
			f->reg[16 - group / 2] |= (uint8)(group % 2 ? 0xf0 : 0x0f);
		}
	}
}

static AthrillSdResponse command(F *f, unsigned index, uint32 a)
{
	const AthrillSdResponse none = {0};
	if (!f->size) {
		return none;
	}
	uint32 r1 = (f->state << 9) | 0x100U;
	if (index == 55U) {
		L(A01); f->app = TRUE;
		return short_answer(r1 | 0x20U);
	}
	if (f->app) {
		L(A02); f->app = FALSE;
		switch (index) {
		case 41:
			L(A03);
			if (f->state == IDLE) {
				f->state = READY;
			}
			return (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_SHORT, .words = {0xc0ff8000U} };
		case 6:
		case 23:
		case 42:
			L(A04);
			return short_answer(r1 | 0x20U);
		case 51:
		case 13:
			L(A05);
			memset(f->reg, 0, sizeof(f->reg));
			f->reg[0] = index == 51U ? 2 : 0x80;
			f->reg[1] = index == 51U ? 0x35 : 0;
			return payload(f, r1 | 0x20U, index == 51U ? 8 : 64);
		default:
			L(A06);
			break;
		}
	}
	switch (index) {
	case 0:
		L(C01); f->state = IDLE; f->app = f->high_speed = FALSE;
		return none;
	case 2:
		L(C02); f->state = IDENT;
		return (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_LONG,
			.words = {0x00415441, 0x5448524c, 0x10000000, 0x0101ab01} };
	case 3:
		L(C03); f->rca = RCA; f->state = STBY;
		return short_answer((uint32)f->rca << 16 | r1);
	case 6:
		if ((a & 0x80000000U) && (a & 15U) <= 1U) {
			L(C04); f->high_speed = (a & 1U) != 0U;
		}
		L(C05); switch_status(f, a);
		return payload(f, r1, 64);
	case 7:
		if (a >> 16 == f->rca) {
			L(C06); f->state = TRAN;
			return short_answer(r1);
		}
		L(C07); f->state = STBY;
		return none;
	case 8:
		L(C08);
		return short_answer(a & 0xfffU);
	case 9:
		L(C09);
		return (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_LONG,
			.words = {0x400e0032, 0x59590000, ((f->size / UNIT - 1U) << 16) | 0x7f80U, 0x0a400001} };
	case 12:
		L(C10); f->state = TRAN;
		return short_answer(r1);
	case 13:
	case 16:
		L(C11);
		return short_answer(r1);
	case 17:
	case 18:
		L(C12); f->offset = (uint64)a * BLOCK; f->length = 0; f->multi = index == 18U; f->state = DATA;
		return (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_SHORT, .has_index = TRUE, .words = {r1},
			.data = ATHRILL_SD_DATA_READ };
	case 24:
	case 25:
		L(C13); f->offset = (uint64)a * BLOCK; f->length = 0; f->multi = index == 25U; f->state = RCV;
		return (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_SHORT, .has_index = TRUE, .words = {r1},
			.data = ATHRILL_SD_DATA_WRITE };
	default:
		L(C14);
		return none;
	}
}

static unsigned block_at(const F *f, uint64 offset)
{
	if (offset < FIRST * BLOCK) {
		return (unsigned)offset / BLOCK;
	}
	PART_CHECK(offset >= f->size - LAST * BLOCK && offset < f->size, "image range");
	return FIRST + (unsigned)(offset - (f->size - LAST * BLOCK)) / BLOCK;
}

static uint8 *block(F *f, uint64 offset)
{
	unsigned i = block_at(f, offset);
	return i < FIRST ? f->disk.first + i * BLOCK : f->disk.last + (i - FIRST) * BLOCK;
}

static uint64 read_data(F *f, unsigned n, std_bool failed)
{
	uint8 data[2 * BLOCK] = {0};
	if (f->length) {
		L(D01);
		unsigned take = n < f->length ? n : f->length;
		memcpy(data, f->reg + f->pos, take);
		f->pos += take;
		f->length -= take;
	} else {
		L(D02);
		if (failed && f->offset < f->size) {
			L(D05);
		} else {
			for (unsigned i = 0; i < n && f->offset + i < f->size; i++) {
				uint64 at = f->offset + i;
				data[i] = block(f, at)[at % BLOCK];
			}
		}
		f->offset += n;
	}
	return checksum(data, n);
}

static uint64 write_data(F *f, unsigned n, uint8 seed)
{
	uint8 data[2 * BLOCK];
	fill(data, n, seed);
	L(D03);
	uint64 offset = f->offset;
	f->offset += n;
	for (unsigned i = 0; i < n && offset + i < f->size; i++) {
		uint64 at = offset + i;
		block(f, at)[at % BLOCK] = data[i];
	}
	unsigned bytes = changed(offset, n, f->size);
	if (!bytes) {
		return checksum(data, 0);
	}
	L(D04);
	uint64 first = offset / BLOCK * BLOCK;
	for (unsigned i = 0; i < bytes; i += BLOCK) {
		unsigned number = block_at(f, first + i);
		if (!f->written[number]) {
			f->written[number] = TRUE;
			f->blocks_written++;
		}
	}
	return checksum(block(f, first), bytes);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	if (!f->size && e->op != COMMAND && e->op != RESET) {
		/* C01 keeps X at power-on */
		if (e->op == DONE) {
			f->absent_done |= (known & N8) != 0U;
			return 0;
		}
		f->absent_offset += (known & N8) ? e->a : 0U;
		return checksum((uint8[2 * BLOCK]){0}, e->op == READ ? (unsigned)e->a : 0);
	}
	switch (e->op) {
	case COMMAND: {
		AthrillSdResponse r = command(f, (unsigned)e->a, (uint32)e->b);
		if (r.data != ATHRILL_SD_DATA_NONE) {
			f->start_offset = f->offset;
			f->switching = e->a == 6U;
		}
		return answer(&r);
	}
	case READ:
		return read_data(f, (unsigned)e->a, e->b != 0U);
	case WRITE:
		return write_data(f, (unsigned)e->a, (uint8)e->b);
	case DONE:
		L(D06);
		if (!f->multi) {
			f->state = TRAN;
		}
		return 0;
	default:
		L(Z01);
		f->state = IDLE;
		f->app = f->high_speed = f->multi = FALSE;
		f->rca = 0;
		f->length = f->pos = 0;
		f->offset = f->start_offset = 0;
		f->switching = FALSE;
		f->absent_offset = 0;
		f->absent_done = FALSE;
		return 0;
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .size = size_of(config) };
	if (f->size) {
		base(&f->disk);
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

/* The parts of the image that events reach, in units of a snapshot: the first two and the last */
static uint64 page_number(const F *f, unsigned i)
{
	return i < 2U ? i : f->size / PAGE - 1U;
}

/* TRUE: it is in written */
static std_bool page(const F *f, unsigned i, uint8 *data)
{
	const unsigned in_page = PAGE / BLOCK;
	unsigned from = i < 2U ? i * in_page : FIRST, n = i < 2U ? in_page : LAST;
	std_bool written = FALSE;
	memset(data, 0, PAGE);
	memcpy(data + PAGE - n * BLOCK, i < 2U ? f->disk.first + i * PAGE : f->disk.last, n * BLOCK);
	for (unsigned k = from; k < from + n; k++) {
		written |= f->written[k];
	}
	return written;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	(void)clock;
	PART_CHECK(V("state") <= RCV && (V("rca") == 0 || V("rca") == RCA), "range");
	PART_CHECK(V("reg_pos") + V("reg_len") <= sizeof(f->reg), "C02");
	/* N8 moves the state and the offset without a card */
	PART_CHECK(f->size || ((V("state") == IDLE || f->absent_done) && !V("app_cmd") && !V("high_speed") && !V("rca") &&
		!V("reg_len") && !V("reg_pos") && V("offset") == f->absent_offset && !V("multi")), "C01");
	PART_CHECK(V("size") == f->size, "C05");
	/* C03 has no alignment rule. C04 has one place for each block. */
	unsigned count = 0;
	for (unsigned i = 0; i < PART_COUNT(f->written); i++) {
		PART_CHECK(!f->written[i] || f->size, "C01");
		count += f->written[i];
	}
	PART_CHECK(count == f->blocks_written, "C04");
	PART_CHECK(V("count") <= f->size / PAGE, "C04");
	uint64 next = 0;
	uint8 data[PAGE];
	unsigned pages = 0;
	for (unsigned i = 0; i < PAGES; i++) {
		pages += page(f, i, data);
	}
	for (unsigned i = 0; i < pages; i++) {
		char name[16];
		snprintf(name, sizeof(name), "unit[%u]", i);
		uint64 number = part_value(saved, name);
		PART_CHECK(number >= next && number < f->size / PAGE, "C04");
		next = number + 1U;
	}
#undef V
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "size", f->size);
	part_x(to, "state", f->absent_done ? TRAN : f->state);
	part_x(to, "app_cmd", f->app);
	part_x(to, "high_speed", f->high_speed);
	part_x(to, "rca", f->rca);
	part_x(to, "offset", f->offset + f->absent_offset);
	if (f->length) {
		part_x_bytes(to, "reg", f->reg, sizeof(f->reg));
	} else {
		part_x_any(to, "reg");
	}
	part_x(to, "reg_len", f->length);
	part_x(to, "reg_pos", f->pos);
	part_x(to, "multi", f->multi);
	/* written */
	uint8 data[PAGE];
	unsigned count = 0;
	for (unsigned i = 0; i < PAGES; i++) {
		count += page(f, i, data);
	}
	part_x(to, "count", count);
	for (unsigned i = 0; i < PAGES; i++) {
		if (page(f, i, data)) {
			part_x(to, "unit", page_number(f, i));
			part_x_bytes(to, "data", data, sizeof(data));
		}
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned commands[] = {0, 1, 2, 3, 3, 5, 6, 6, 7, 7, 8, 9, 12, 13, 16, 17, 18, 18, 24, 25, 25, 55, 55, 55};
	static const unsigned apps[] = {6, 13, 17, 23, 41, 41, 42, 51, 51, 55};
	static const uint32 switches[] = {0, 1, 15, 0x80000000, 0x80000001, 0x8000000f, 0x123456, 0xffffff};
	static const unsigned lengths[] = {1, 2, 7, 8, 32, 32, 64, 256, 256, 512, 512, 512, 1024};
	const F *f = context;
	unsigned kind = part_random(random, 100), n = PART_PICK(random, lengths);
	uint32 byte = part_random(random, 256);
	if (kind < 3U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (f->app && kind < 85U) {
		unsigned index = PART_PICK(random, apps);
		return (PartEvent){COMMAND, index, index == 17U ? byte % 10U : byte};
	}
	if (kind < 12U) {
		return (PartEvent){DONE, 0, 0};
	}
	if (f->high_speed && !f->length && kind < 35U) {
		return (PartEvent){COMMAND, 6, 15};
	}
	std_bool writing = f->state == RCV || (f->state != DATA && kind < 18U);
	if (kind < 70U && (f->offset != FIRST * BLOCK || (f->length && !writing)) &&
			(f->state == DATA || f->state == RCV || kind < 25U)) {
		if (f->offset < FIRST * BLOCK && f->offset + n > FIRST * BLOCK) {
			n = (unsigned)(FIRST * BLOCK - f->offset);
		}
		if (writing) {
			return (PartEvent){WRITE, n, byte};
		}
		if (f->switching && f->length == 64U) {
			n = 32;
		}
		return (PartEvent){READ, n, 0};
	}
	unsigned index = PART_PICK(random, commands);
	uint32 a = byte;
	if (index == 6U) {
		a = PART_PICK(random, switches);
	} else if (index == 7U) {
		a = (byte % 3U == 0U ? 0U : byte % 3U == 1U ? RCA : 1U) << 16;
	} else if (index == 8U) {
		a = 0xdead0000U | byte;
	} else if (index == 17U || index == 18U || index == 24U || index == 25U) {
		unsigned end = f->size / BLOCK;
		const uint32 blocks[] = {0, 1, 3, 5, 9, end - 2U, end - 1U, end, UINT32_MAX};
		a = PART_PICK(random, blocks);
	}
	return (PartEvent){COMMAND, index, a};
}

/* F01 to F08. The high bits of a response give its kind, index flag and direction. */

#define C_(index, arg, value) {0, {COMMAND, index, arg}, value, ""}
#define R1(value) (0x500000000LL | (value))
#define IN(value) (0xd00000000LL | (value))
#define OUT(value) (0x1500000000LL | (value))
#define R_(n, sum) {0, {READ, n, 0}, (int64_t)(sum), ""}
#define W_(n, seed, sum) {0, {WRITE, n, seed}, (int64_t)(sum), ""}
#define DONE_ {0, {DONE, 0, 0}, 0, ""}
#define RESET_ {0, {RESET, 0, 0}, 0, ""}
#define CID {0, {COMMAND, 2, 0}, 0x200415441LL, "w1414025804 w268435456 w16886529"}
#define CSD {0, {COMMAND, 9, 0x12340000}, 0x2400e0032LL, "w1499004928 w32640 w171966465"}
#define START C_(0, 0, 0), C_(8, 0x1aa, R1(0x1aa)), C_(55, 0, R1(0x120)), C_(41, 0x40ff8000, 0x1c0ff8000LL), \
	CID, C_(3, 0, R1(0x12340500)), CSD, C_(7, 0x12340000, R1(0x700)), C_(13, 0x12340000, R1(0x900))

/* FNV-1a of the bytes, including the rest of a block after a partial write */
#define EMPTY 0xcbf29ce484222325ULL
#define ZERO 0x7da144b97d054b25ULL
#define B1 0x433327a89fdf0725ULL
#define B9 0xda813ca1f4de9325ULL
#define B10 0xf29a99043dbbeb25ULL
#define B20 0x2ddba69157417c25ULL
#define B30 0x4b07885bcaf93325ULL
#define HALF 0x0ad7124fdaf9ea25ULL
#define WHOLE 0x75c0e631ebcf3c25ULL

static const PartStep f01[] = {START};
static const PartStep f02[] = {C_(55, 0, R1(0x120)), C_(13, 0, IN(0x120)), R_(64, 0x07a366e05d5d88a5ULL), DONE_,
	C_(55, 0, R1(0x920)), C_(17, 0, IN(0x900)), R_(BLOCK, B1), DONE_};
static const PartStep f03[] = {C_(24, 3, OUT(0x100)), W_(BLOCK, 10, B10), DONE_, C_(17, 3, IN(0x900)), R_(BLOCK, B10), DONE_,
	C_(25, 4, OUT(0x900)), W_(BLOCK, 20, B20), DONE_, W_(BLOCK, 30, B30), DONE_, C_(12, 0, R1(0xd00)),
	C_(18, 4, IN(0x900)), R_(BLOCK, B20), DONE_, R_(BLOCK, B30), DONE_, C_(12, 0, R1(0xb00))};
static const PartStep f04[] = {C_(55, 0, R1(0x120)), C_(51, 0, IN(0x120)), R_(8, 0x0b98467ffc8d38d0ULL), DONE_,
	C_(55, 0, R1(0x920)), C_(13, 0, IN(0x920)), R_(64, 0x07a366e05d5d88a5ULL), DONE_,
	C_(55, 0, R1(0x920)), C_(6, 2, R1(0x920)), C_(6, 1, IN(0x900)), R_(64, 0xf65fe8353fab509aULL), DONE_,
	C_(6, 0x80000001, IN(0x900)), R_(64, 0xf65fe8353fab509aULL), DONE_,
	C_(6, 15, IN(0x900)), R_(32, 0x43bc4c09f147039aULL), R_(32, 0x0c8210784d8af5a5ULL), DONE_};
static const PartStep f05[] = {C_(7, 0x43210000, 0), C_(5, 0, 0), C_(1, 0, 0), C_(16, BLOCK, R1(0x700))};
static const PartStep f06[] = {C_(17, 1023, IN(0x100)), R_(BLOCK, B9), DONE_, C_(17, 1024, IN(0x900)), R_(BLOCK, ZERO), DONE_,
	C_(24, 1024, OUT(0x900)), W_(BLOCK, 10, EMPTY), DONE_, C_(17, 1023, IN(0x900)), R_(BLOCK, B9), DONE_};

#define WRITES C_(24, 3, OUT(0x100)), W_(BLOCK, 10, B10), DONE_, C_(24, 9, OUT(0x900)), W_(BLOCK, 20, B20), DONE_, \
	C_(24, 1023, OUT(0x900)), W_(BLOCK, 9, B9), DONE_
#define READS C_(17, 3, IN(0x900)), R_(BLOCK, B10), DONE_, C_(17, 9, IN(0x900)), R_(BLOCK, B20), DONE_, \
	C_(17, 1023, IN(0x900)), R_(BLOCK, B9), DONE_
static const PartStep f07[] = {WRITES, READS};
static const PartStep f08[] = {WRITES, RESET_, C_(13, 0, R1(0x100)), START, READS};
static const PartStep split[] = {C_(25, 3, OUT(0x100)), W_(BLOCK, 30, B30), DONE_, W_(256, 40, HALF), W_(256, 41, WHOLE),
	DONE_, C_(12, 0, R1(0xd00)), C_(18, 3, IN(0x900)), R_(BLOCK, B30), DONE_, R_(BLOCK, WHOLE), DONE_, C_(12, 0, R1(0xb00))};
static const PartStep absent[] = {C_(55, 0, 0), C_(41, 0, 0), C_(17, 0, 0), R_(BLOCK, ZERO), W_(BLOCK, 10, EMPTY),
	DONE_, C_(13, 0, 0), RESET_};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", IMAGE, f01), PART_SCRIPT("F02", IMAGE, f02), PART_SCRIPT("F03", IMAGE, f03),
	PART_SCRIPT("F04", IMAGE, f04), PART_SCRIPT("F05", IMAGE, f05), PART_SCRIPT("F06", IMAGE, f06),
	PART_SCRIPT("F07", IMAGE, f07), PART_SCRIPT("F08", IMAGE, f08), PART_SCRIPT("S02, S03", IMAGE, split),
	PART_SCRIPT("C01", ABSENT, absent)
};

/* F07 and F08. Even the write that leaves the bytes alone must leave a mark. */
static void check_written(const PartStep *steps, size_t count)
{
	F f;
	start(&f, IMAGE);
	for (size_t i = 0; i < count; i++) {
		formula(&f, &steps[i].event, 0, 0);
	}
	TEST_CHECK(f.blocks_written == 3U && f.written[3] && f.written[9] && f.written[FIRST + 1]);
}

/* A run without snapshots: the same answers, and what was written is in the image (ADV-SDMMC-B006) */
static void check_direct(const PartScript *script)
{
	F f;
	start(&f, script->config);
	World *w = open_card(script->config, TRUE);
	for (size_t i = 0; i < script->count; i++) {
		TEST_CHECK(formula(&f, &script->steps[i].event, 0, N8) == apply(w, &script->steps[i].event, 0));
	}
	if (w->size) {
		Image image;
		get_image(w, &image);
		TEST_CHECK(memcmp(&image, &f.disk, sizeof(image)) == 0);
	}
	close_world(w);
}

static uint64 read_block(World *w, uint32 number)
{
	AthrillSdResponse r;
	TEST_CHECK(w->ops->command(w->card, 17, number, &r) == 0);
	return apply(w, &(PartEvent){READ, BLOCK, 0}, 0);
}

static void write_block(World *w, uint32 number, uint8 seed)
{
	AthrillSdResponse r;
	TEST_CHECK(w->ops->command(w->card, 24, number, &r) == 0);
	apply(w, &(PartEvent){WRITE, BLOCK, seed}, 0);
}

static void more(void)
{
	check_written(f07, PART_COUNT(f07));
	check_written(f08, PART_COUNT(f08));
	for (size_t i = 0; i < PART_COUNT(scripts); i++) {
		check_direct(&scripts[i]);
	}
	/* D05: the program goes on, but its state cannot be saved any more */
	for (unsigned direct = 0; direct < 2U; direct++) {
		static const PartEvent steps[] = {{COMMAND, 24, 0}, {WRITE, BLOCK, 10}, {DONE, 0, 0},
			{COMMAND, 17, 0}, {READ, BLOCK, 1}, {DONE, 0, 0}, {COMMAND, 17, 0}, {READ, BLOCK, 0}};
		F f;
		start(&f, IMAGE);
		World *w = open_card(IMAGE, direct);
		for (size_t i = 0; i < PART_COUNT(steps); i++) {
			TEST_CHECK(formula(&f, &steps[i], 0, 0) == apply(w, &steps[i], 0));
		}
		TEST_CHECK(part_save(w) == NULL);
		close_world(w);
	}
	/* S09 */
	World *first = open_card(IMAGE, FALSE), *a = open_card(IMAGE, FALSE), *b = open_card(IMAGE, FALSE);
	write_block(first, 9, 10);
	PartX *saved = part_save(first);
	TEST_CHECK(saved != NULL);
	part_load(a, saved);
	part_load(b, saved);
	write_block(a, 9, 20);
	write_block(b, 3, 30);
	TEST_CHECK(read_block(first, 9) == B10 && read_block(first, 3) == ZERO);
	TEST_CHECK(read_block(a, 9) == B20 && read_block(a, 3) == ZERO);
	TEST_CHECK(read_block(b, 9) == B10 && read_block(b, 3) == B30);
	part_free(saved);
	close_world(first);
	close_world(a);
	close_world(b);
}

/* S01 to S07. S08 is in tests/test_disk_changes.c, S09 above. */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->app)
AT(s02, f->state == RCV && f->multi && f->offset == f->start_offset + BLOCK + BLOCK / 2 && last->op == WRITE)
AT(s03, f->state == DATA && f->multi && f->offset == f->start_offset + BLOCK && last->op == READ)
AT(s04, f->switching && f->length == 32 && last->op == READ)
AT(s05, last->op == COMMAND && last->a == 24 && f->state == RCV)
AT(s06, last->op == COMMAND && last->a == 0 && f->blocks_written)
AT(s07, last->op == WRITE && f->blocks_written >= 2U)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static const PartKnown known_bugs[] = {{"N8", "hakoniwalab/athrill-device#274"}};

/* What the conditions have to see */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(absent_card, !f->size && !f->absent_done && !f->absent_offset)
WHEN(present, f->size != 0)
WHEN(no_register, f->size && !f->length && !f->pos)
WHEN(full_register, f->length == 64)
WHEN(read_register, f->pos == 64)
WHEN(two_pages, f->written[3] && f->written[9])

static const PartBad bad[] = {
	{"C01", "state", TRAN, absent_card},
	{"C01", "app_cmd", 1, absent_card},
	{"C01", "high_speed", 1, absent_card},
	{"C01", "rca", RCA, absent_card},
	{"C01", "offset", 1, absent_card},
	{"C01", "reg_len", 1, absent_card},
	{"C01", "reg_pos", 1, absent_card},
	{"C01", "multi", 1, absent_card},
	{"C02", "reg_len", 65, no_register},
	{"C02", "reg_pos", 65, no_register},
	{"C02", "reg_pos", 1, full_register},
	{"C02", "reg_len", 1, read_register},
	{"C05", "size", 0, present},
	{"C05", "size", UNIT, absent_card},
	{"C04", "count", 2 * UNIT / PAGE + 1, present},
	{"C04", "unit", 1, two_pages},
	{"C04", "unit", 2 * UNIT / PAGE, two_pages},
	{"range", "state", 7, present},
	{"range", "rca", 1, present}
};

/* The two checks of a number are written twice. Without both of them, or without the order, a second save or a read
 * leaves the marks: tried by taking them out of disk_changes.c. */
static const PartNeedless needless[] = {
	{"limit count", "a second look at the same number refuses it too"},
	{"limit unit", "a second look at the same number refuses it too"},
	{"refuse invalid disk unit order or number", "the function returns there, so switching off the refusal alone loads nothing"},
	{"refuse SD card image missing or wrong size", "another size is another card (S08). Reads and writes stay inside the image"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0};
	static const char *const checks[] = {"size", NULL};
	static const PartCheck check = {
		.name = "sd-card", .configs = 3, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known_bugs,
		.known_count = PART_COUNT(known_bugs), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless,
		.needless_count = PART_COUNT(needless), .checks = checks, .more = more, .runs = 12, .steps = 120
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
