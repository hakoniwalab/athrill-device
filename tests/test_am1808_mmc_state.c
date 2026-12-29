/* The MMC host and its SD card share a transfer. SPDX-License-Identifier: MIT */
#include "models/am1808_mmc.h"
#include "models/sdcard_card.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#define rmdir _rmdir
#else
#include <unistd.h>
#endif

enum {
	BASE = 0x01c40000, CTL = 0, CLK = 4, ST0 = 8, ST1 = 12, IM = 16,
	TOR = 20, TOD = 24, BLEN = 28, NBLK = 32, NBLC = 36, DRR = 40, DXR = 44,
	CMD = 48, ARG = 52, RSP67 = 68, DRSP = 72, SDIOCTL = 100, SDIOST = 104,
	SDIOIEN = 108, SDIOIST = 112, SHORT = 0x280, DATA = 0xa000, WRITE = 0x800,
	DMA = 0x10000, SIZE = 512 * 1024
};

static const AthrillDeviceModelOps *host = &athrill_device_am1808_mmc_model;
static const AthrillDeviceModelOps *disk = &athrill_device_sdcard_model;
static const char *modern = "DEVICE_CONFIG_SDCARD_IMAGE";
static const char *legacy = "DEVICE_CONFIG_STM32_SDCARD_IMAGE";

typedef struct {
	uint64 clock;
	unsigned calls;
	uint64 trace[256];
} Bus;

typedef struct {
	Mmc *mmc;
	SdCardModel *card;
	const AthrillSdCardOps *ops;
	const char *key, *path;
	char directory[32];
	std_bool loading, restoring;
	Bus bus;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->loading);
	return t;
}

static void record(Target *t, uint32 call)
{
	TEST_CHECK(t->bus.calls < sizeof(t->bus.trace) / sizeof(t->bus.trace[0]));
	t->bus.trace[t->bus.calls++] = (t->bus.clock << 32) | call;
}

static uint64 now(void *context)
{
	return target(context)->bus.clock;
}

static uint64 rate(void *context)
{
	(void)target(context);
	return 5;
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static const char *changes_directory(void *context)
{
	return target(context)->directory;
}

static sint32 config(void *context, const char *key, const char **value)
{
	Target *t = target(context);
	if (!t->key || strcmp(key, t->key)) {
		return -1;
	}
	*value = t->path;
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	record(target(context), 0x10000 | (line.value << 1) | high);
	return 0;
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	TEST_CHECK(!strcmp(name, "tx") || !strcmp(name, "rx"));
	record(target(context), 0x20000 | (strcmp(name, "tx") ? 2 : 0) | high);
	return 0;
}

static void wake(void *context)
{
	record(target(context), 0x30000);
}

static sint32 window(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0);
	*address = BASE;
	*size = 0x1000;
	return 0;
}

static sint32 frequency(void *context, uint32 index, uint64 *hz)
{
	(void)target(context);
	TEST_CHECK(index == 0);
	*hz = 3;
	return 0;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	(void)name;
	line->value = 16 + index;
	return 0;
}

static sint32 provide(void *context, const void *ops, void *instance)
{
	Target *t = target(context);
	TEST_CHECK(instance == t->card);
	t->ops = ops;
	return 0;
}

static sint32 command(void *context, uint32 index, uint32 arg, AthrillSdResponse *answer)
{
	Target *t = target(context);
	record(t, 0x40000 | index);
	return t->ops->command(t->card, index, arg, answer);
}

static sint32 read_data(void *context, uint8 *data, uint32 length)
{
	Target *t = target(context);
	record(t, 0x50000 | length);
	return t->ops->read(t->card, data, length);
}

static sint32 write_data(void *context, const uint8 *data, uint32 length)
{
	Target *t = target(context);
	record(t, 0x60000 | length);
	return t->ops->write(t->card, data, length);
}

static sint32 done(void *context)
{
	Target *t = target(context);
	record(t, 0x70000);
	return t->ops->transfer_done(t->card);
}

static sint32 get_card(void *context, const void **ops, void **instance)
{
	static const AthrillSdCardOps card_ops = {command, read_data, write_data, done};
	*ops = &card_ops;
	*instance = target(context);
	return 0;
}

static void start(Target *t, const char *key, const char *path, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = { .get_reg = window };
	static const AthrillDeviceNode node = { .ops = &node_ops };
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .time_now = now, .time_frequency_hz = rate,
		.irq_set = irq, .host_value = config, .restoring = restoring,
		.changes_directory = changes_directory
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = get_irq, .get_fixed_clock = frequency, .request_tick = wake,
		.sd_card_provide = provide, .get_sd_card = get_card, .dma_request = dma
	};
	AthrillDeviceCreateArgs create = { &ops, t, &node };
	AthrillDeviceConnectArgs connect = { &resources, t };
	void *instance;
	strcpy(t->directory, "mmc-changes-XXXXXX");
#ifdef _WIN32
	TEST_CHECK(!_mktemp_s(t->directory, sizeof(t->directory)) && !_mkdir(t->directory));
#else
	TEST_CHECK(mkdtemp(t->directory));
#endif
	t->key = key;
	t->path = path;
	t->restoring = restore;
	TEST_CHECK(host->create(&create, &instance) == 0);
	t->mmc = instance;
	TEST_CHECK(host->connect(t->mmc, &connect) == 0);
	TEST_CHECK(disk->create(&create, &instance) == 0);
	t->card = instance;
	TEST_CHECK(disk->connect(t->card, &connect) == 0);
	TEST_CHECK(disk->reset(t->card) == 0 && host->reset(t->mmc) == 0);
	TEST_CHECK(sdcard_present(&t->card->card) == (path != NULL));
}

static void stop(Target *t)
{
	host->destroy(t->mmc);
	disk->destroy(t->card);
	if (t->key) {
		char file[128];
		snprintf(file, sizeof(file), "%s/%s", t->directory, t->key);
		TEST_CHECK(!remove(file));
	}
	TEST_CHECK(!rmdir(t->directory));
}

static void compare(Target *a, Target *b)
{
	const Mmc *x = a->mmc, *y = b->mmc;
	const SdcardType *p = &a->card->card, *q = &b->card->card;
	TEST_CHECK(a->bus.clock == b->bus.clock && a->bus.calls == b->bus.calls);
	TEST_CHECK(!memcmp(a->bus.trace, b->bus.trace, a->bus.calls * sizeof(uint64)));
	TEST_CHECK(!memcmp(x->registers, y->registers, sizeof(x->registers)));
	TEST_CHECK(x->stopped == y->stopped && x->argument == y->argument);
	TEST_CHECK(x->command.phase == y->command.phase && x->command.due == y->command.due);
	TEST_CHECK(x->command.rest == y->command.rest && x->data.rest == y->data.rest);
	TEST_CHECK(x->data.phase == y->data.phase && x->data.due == y->data.due);
	TEST_CHECK(x->response.kind == y->response.kind && x->response.data == y->response.data);
	TEST_CHECK(x->response.has_index == y->response.has_index);
	TEST_CHECK(!memcmp(x->response.words, y->response.words, sizeof(x->response.words)));
	TEST_CHECK(x->used == y->used && !memcmp(x->fifo, y->fifo, x->used));
	TEST_CHECK(x->block_length == y->block_length && x->remaining == y->remaining);
	TEST_CHECK(x->chunk == y->chunk && x->requested == y->requested);
	TEST_CHECK(x->writing == y->writing && x->streaming == y->streaming);
	TEST_CHECK(x->dma == y->dma && x->waiting == y->waiting);
	TEST_CHECK(p->size == q->size && p->state == q->state && p->rca == q->rca);
	TEST_CHECK(p->app_cmd == q->app_cmd && p->high_speed == q->high_speed);
	TEST_CHECK(p->offset == q->offset && p->multi == q->multi);
	TEST_CHECK(p->reg_pos == q->reg_pos && p->reg_len == q->reg_len);
	TEST_CHECK(!memcmp(p->reg, q->reg, sizeof(p->reg)));
}

static void refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	*(std_bool *)context = TRUE;
}

static uint64 invalid_value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	(void)context;
	(void)type;
	(void)field;
	(void)most;
	if (!strcmp(name, "data.phase")) {
		return PAYLOAD;
	}
	if (!strcmp(name, "remaining")) {
		return 32;
	}
	if (!strcmp(name, "reg_len") || !strcmp(name, "reg_pos") ||
	    !strcmp(name, "chunk") || !strcmp(name, "block_length")) {
		return 64;
	}
	return !strcmp(name, "writing");
}

static void ignore_bytes(void *context, const char *name, void *data, uint64 size)
{
	(void)context;
	(void)name;
	(void)data;
	(void)size;
}

static void invalid_states(void)
{
	Target t = {0};
	std_bool refused = FALSE;
	AthrillStateIo io = {
		.mode = ATHRILL_STATE_CHECK, .context = &refused, .value = invalid_value,
		.bytes = ignore_bytes, .refuse = refuse
	};
	start(&t, NULL, NULL, TRUE);
	t.loading = TRUE;
	/* A register cursor past the end and a burst larger than what is left. */
	disk->state->fields(t.card, &io);
	TEST_CHECK(refused);
	refused = FALSE;
	host->state->fields(t.mmc, &io);
	TEST_CHECK(refused);
	stop(&t);
}

static void restore(Target *a, Target *b)
{
	start(b, a->key, a->path, TRUE);
	b->bus = a->bus;
	a->loading = b->loading = TRUE;
	state_check(disk->state, a->card, b->card);
	state_check(host->state, a->mmc, b->mmc);
	a->loading = b->loading = b->restoring = FALSE;
	compare(a, b);
}

typedef struct {
	enum { W, R, EDGE, DELAY } op;
	unsigned reg;
	uint32 value;
} Step;

#define NEXT {EDGE, 0, 0}

static const Step absent[] = {
	{W, CLK, 0x100}, {W, TOR, 7}, {W, CMD, SHORT | 8}, {DELAY, 0, 20},
	{W, CLK, 0}, {DELAY, 0, 400}, {R, ST1, 0x26}, {W, CLK, 0x100},
	NEXT, {W, CLK, 0}, {DELAY, 0, 77}, {W, CLK, 0x100}, NEXT,
	{R, ST0, 0x210}, {R, ST0, 0x200}, {W, CMD, 0}, NEXT, {R, ST0, 0x204}
};

static const Step commands[] = {
	{W, CLK, 0x100}, {W, IM, 4}, {W, ARG, 0x1aa}, {W, CMD, SHORT | 8},
	{W, ARG, 0}, NEXT, {W, CLK, 0}, {DELAY, 0, 55}, {W, CLK, 0x100},
	NEXT, {R, RSP67, 0x1aa}, {R, ST0, 0x204}, {W, CMD, 0x480 | 2}, NEXT, NEXT,
	{R, RSP67, 0x00415441}, {W, CMD, SHORT | 3}, NEXT, NEXT,
	{W, ARG, 0x12340000}, {W, CMD, SHORT | 7}, NEXT, NEXT,
	{W, CMD, SHORT | 55}, NEXT, NEXT, {W, BLEN, 8}, {W, NBLK, 1},
	{W, CMD, SHORT | DATA | 51}, NEXT, NEXT, NEXT, {R, DRR, 0x3502}, {R, DRR, 0}, NEXT,
	{W, BLEN, 64}, {W, ARG, 0x80000001}, {W, CMD, SHORT | DATA | 6}, NEXT, NEXT,
	NEXT, {R, DRR, 0x01006400}, NEXT, NEXT,
	{W, TOD, 9}, {W, CMD, SHORT | DATA | 13}, NEXT, NEXT, NEXT,
	{R, ST0, 0x100d}, {R, ST0, 0}
};

#define BURST \
	{W, DXR, 1}, {W, DXR, 2}, {W, DXR, 3}, {W, DXR, 4}, \
	{W, DXR, 5}, {W, DXR, 6}, {W, DXR, 7}, {W, DXR, 8}

static const Step blocks[] = {
	{W, CLK, 0x100}, {W, CTL, 4}, {W, FIFOCTL, 2}, {W, BLEN, 512}, {W, NBLK, 2},
	{W, IM, 0x203}, {W, ARG, 1}, {W, CMD, SHORT | DATA | WRITE | DMA | 25}, NEXT, NEXT,
	{R, ST0, 0x204}, {W, DXR, 0x03020100}, {W, DXR, 0x07060504},
	{W, DXR, 0x0b0a0908}, {W, DXR, 0x0f0e0d0c}, {W, DXR, 0x13121110},
	{W, DXR, 0x17161514}, {W, DXR, 0x1b1a1918}, {W, DXR, 0x1f1e1d1c},
	NEXT, {W, CLK, 0}, {DELAY, 0, 100}, {W, CLK, 0x100},
	BURST, NEXT, BURST, NEXT, BURST, NEXT, BURST, NEXT, BURST, NEXT,
	BURST, NEXT, BURST, NEXT, BURST, NEXT, BURST, NEXT, BURST, NEXT,
	BURST, NEXT, BURST, NEXT, BURST, NEXT, BURST, NEXT, BURST, NEXT,
	NEXT, {R, ST1, 0x25}, NEXT, {R, NBLC, 1},
	{W, DXR, 0x12345678}, {W, DXR, 2}, {W, DXR, 3}, {W, DXR, 4},
	{W, DXR, 5}, {W, DXR, 6}, {W, DXR, 7}, {W, DXR, 8}, NEXT,
	{W, CMD, SHORT | 12}, NEXT, NEXT, {R, NBLC, 1}, {W, FIFOCTL, 1},
	{W, FIFOCTL, 6}, {W, BLEN, 64}, {W, CMD, SHORT | DATA | WRITE | DMA | 25}, NEXT, NEXT,
	BURST, {W, DXR, 9}, {W, DXR, 10}, {W, DXR, 11}, {W, DXR, 12},
	{W, DXR, 13}, {W, DXR, 14}, {W, DXR, 15}, {W, DXR, 16}, NEXT, NEXT,
	{R, ST1, 0x25}, NEXT, {R, DRSP, 5}, {R, NBLC, 1},
	{W, FIFOCTL, 1}, {W, FIFOCTL, 4}, {W, SDIOCTL, 1}, {W, SDIOIEN, 2},
	{W, CMD, SHORT | DATA | DMA | 18}, NEXT, NEXT, NEXT,
	{R, DRR, 1}, {R, DRR, 2}, NEXT, NEXT, {R, SDIOST, 5}, {R, SDIOIST, 2},
	{W, SDIOIST, 2}, {W, SDIOCTL, 0}, {W, FIFOCTL, 1}, {W, FIFOCTL, 4},
	NEXT, {R, DRR, 1}, NEXT, {R, NBLC, 0}, {W, CMD, SHORT | 12}, NEXT, NEXT,
	{W, FIFOCTL, 1}, {W, FIFOCTL, 0}, {W, CMD, SHORT | DATA | 0x1000 | 18},
	NEXT, NEXT, NEXT, NEXT, {R, NBLC, 0xffff}, {W, CMD, SHORT | 12}, NEXT, NEXT
};

static uint64 tick(Target *t)
{
	AthrillDeviceTickResult result;
	TEST_CHECK(host->tick(t->mmc, t->bus.clock, &result) == 0);
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static uint64 step(Target *t, const Step *s)
{
	uint64 value;
	switch (s->op) {
	case W:
		TEST_CHECK(host->mmio->write(t->mmc, BASE + s->reg, 4, s->value) == 0);
		break;
	case R:
		TEST_CHECK(host->mmio->read(t->mmc, BASE + s->reg, 4, &value) == 0);
		if (value != s->value) {
			fprintf(stderr, "MMC register %x at %llu gave %llx, expected %x\n",
				s->reg, (unsigned long long)t->bus.clock, (unsigned long long)value, s->value);
		}
		TEST_CHECK(value == s->value);
		break;
	case EDGE:
		value = tick(t);
		TEST_CHECK(value != ATHRILL_DEVICE_NO_EVENT && value > 0);
		t->bus.clock += value;
		break;
	case DELAY:
		t->bus.clock += s->value;
		break;
	}
	return tick(t);
}

static void check_image(Target *a, Target *b, std_bool written)
{
	uint8 x[4096], y[4096];
	for (unsigned i = 0; i < SIZE; i += sizeof(x)) {
		a->card->card.offset = b->card->card.offset = i;
		sdcard_read(&a->card->card, x, sizeof(x));
		sdcard_read(&b->card->card, y, sizeof(y));
		TEST_CHECK(!memcmp(x, y, sizeof(x)));
		if (!i && written) {
			TEST_CHECK(x[512] == 1 && x[512 + 60] == 16 && x[1020] == 8);
			TEST_CHECK(!memcmp(x + 1024, (uint8[]){0x78, 0x56, 0x34, 0x12}, 4));
		}
	}
}

static void run(const Step *steps, unsigned count, const char *key)
{
	for (unsigned cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		char path[] = "mmc-image-XXXXXX";
		struct stat before, after;
		if (key) {
			int fd = mkstemp(path);
			TEST_CHECK(fd >= 0 && !close(fd));
			FILE *file = fopen(path, "wb");
			TEST_CHECK(file && !fseek(file, SIZE - 1, SEEK_SET));
			TEST_CHECK(fputc(0, file) == 0 && !fclose(file));
			TEST_CHECK(!stat(path, &before));
		}
		start(&a, key, key ? path : NULL, FALSE);
		for (unsigned i = 0; i < cut; i++) {
			step(&a, &steps[i]);
		}
		restore(&a, &b);
		for (unsigned i = cut; i < count; i++) {
			uint64 interval = step(&a, &steps[i]);
			TEST_CHECK(step(&b, &steps[i]) == interval);
			compare(&a, &b);
		}
		if (key) {
			check_image(&a, &b, steps == blocks);
			TEST_CHECK(!stat(path, &after) && before.st_mtime == after.st_mtime);
			FILE *file = fopen(path, "rb");
			TEST_CHECK(file);
			uint8 data[4096], zeros[4096] = {0};
			for (unsigned i = 0; i < SIZE; i += sizeof(data)) {
				TEST_CHECK(fread(data, 1, sizeof(data), file) == sizeof(data));
				TEST_CHECK(!memcmp(data, zeros, sizeof(data)));
			}
			TEST_CHECK(!fclose(file));
		}
		stop(&a);
		stop(&b);
		if (key) {
			TEST_CHECK(!remove(path));
		}
	}
}

static void changes(void)
{
	char path[] = "mmc-image-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0);
#ifdef _WIN32
	TEST_CHECK(!_chsize_s(fd, SIZE));
#else
	TEST_CHECK(!ftruncate(fd, SIZE));
#endif
	TEST_CHECK(!close(fd));
	Target a = {0}, b = {0}, c = {0};
	start(&a, modern, path, FALSE);
	SdcardType *card = &a.card->card;
	SdcardResponse response;
	uint8 data[512];
	memset(data, 0xa5, sizeof(data));
	sdcard_command(card, 24, 7, &response);
	sdcard_write(card, data, 256);
	restore(&a, &b);
	card = &b.card->card;
	sdcard_write(card, data + 256, 256);
	sdcard_command(card, 24, SIZE / 512 - 1, &response);
	sdcard_write(card, data, sizeof(data));
	TEST_CHECK(!disk->reset(b.card) && card->state == 0 && card->offset == 0);
	restore(&b, &c);
	check_image(&b, &c, FALSE);
	card = &c.card->card;
	sdcard_command(card, 17, 7, &response);
	uint8 readback[1024];
	sdcard_read(card, readback, sizeof(readback));
	TEST_CHECK(!memcmp(readback, data, 512) && !memcmp(readback + 512, (uint8[512]){0}, 512));
	sdcard_command(card, 17, SIZE / 512 - 1, &response);
	sdcard_read(card, readback, 512);
	TEST_CHECK(!memcmp(readback, data, 512));
	stop(&a);
	stop(&b);
	stop(&c);
	TEST_CHECK(!remove(path));
}

int main(void)
{
	invalid_states();
	changes();
	run(absent, sizeof(absent) / sizeof(absent[0]), NULL);
	run(commands, sizeof(commands) / sizeof(commands[0]), legacy);
	run(blocks, sizeof(blocks) / sizeof(blocks[0]), modern);
	return 0;
}
