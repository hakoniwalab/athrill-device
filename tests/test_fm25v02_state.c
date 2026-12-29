/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#include <unistd.h>

enum { SIZE = 32768 };
static const AthrillDeviceModelOps *model = &athrill_device_fm25v02_model;

typedef struct {
	void *chip;
	const char *path;
	std_bool restoring, checking;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static sint32 setting(void *context, const char *key, const char **value)
{
	Host *h = host(context);
	TEST_CHECK(!strcmp(key, "DEVICE_CONFIG_STM32_FRAM_FILE"));
	*value = h->path;
	return h->path ? 0 : -1;
}

static const char *changes(void *context)
{
	(void)host(context);
	return TEST_TMP_DIR;
}

static void start(Host *h, std_bool restore)
{
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.host_value = setting, .restoring = restoring, .changes_directory = changes
	};
	h->restoring = restore;
	AthrillDeviceCreateArgs create = {&target, h, NULL};
	TEST_CHECK(model->create(&create, &h->chip) == 0);
	TEST_CHECK(model->reset(h->chip) == 0);
}

static void save(Host *h, StateBuffer *buffer)
{
	AthrillStateIo io = state_io(buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h->chip, &io);
}

static void compare(Host *a, Host *b)
{
	StateBuffer first = {0}, second = {0};
	save(a, &first);
	save(b, &second);
	TEST_CHECK(first.size == second.size && !memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

static void create_file(char *path, uint8 fill)
{
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0 && close(fd) == 0);
	FILE *file = fopen(path, "wb");
	TEST_CHECK(file);
	uint8 data[SIZE];
	memset(data, fill, sizeof(data));
	TEST_CHECK(fwrite(data, 1, sizeof(data), file) == SIZE);
	TEST_CHECK(fclose(file) == 0);
}

static void read_file(const char *path, uint8 *data)
{
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file);
	TEST_CHECK(fread(data, 1, SIZE, file) == SIZE && fgetc(file) == EOF && !ferror(file));
	TEST_CHECK(fclose(file) == 0);
}

static void restore(Host *a, Host *b)
{
	start(b, TRUE);
	a->checking = b->checking = TRUE;
	state_check(model->state, a->chip, b->chip);
	a->checking = b->checking = b->restoring = FALSE;
}

static void finish(Host *a, Host *b)
{
	model->destroy(a->chip);
	model->destroy(b->chip);
	if (a->path) {
		/* The run never writes the image. */
		uint8 first[SIZE], second[SIZE];
		read_file(a->path, first);
		read_file(b->path, second);
		for (unsigned i = 0; i < SIZE; i++) {
			TEST_CHECK(first[i] == 0 && second[i] == 0x5a);
		}
		TEST_CHECK(remove(a->path) == 0 && remove(b->path) == 0);
	}
}

typedef struct {
	enum { SELECT, BYTE, DESELECT, RESET } op;
	uint8 mosi, miso;
} Step;

#define B(v) {BYTE, v, 0}
#define R(v) {BYTE, 0, v}
#define CMD(v) {SELECT, 0, 0}, B(v)
#define END {DESELECT, 0, 0}
#define SEND(v) CMD(v), END
#define STATUS(v) CMD(5), R(v), R(v), END

static const Step steps[] = {
	CMD(2), B(0), B(1), B(0xaa), END, STATUS(0),
	CMD(0), B(6), END, STATUS(2),
	CMD(1), B(0xff), B(0), END, STATUS(0x8c),
	SEND(6), STATUS(0x8e), SEND(4), STATUS(0x8c),
	CMD(0x9f), R(0x7f), R(0x7f), R(0x7f), R(0x7f), R(0x7f), R(0x7f),
	R(0xc2), R(0x22), R(0x08), R(0), END,
	CMD(0x77), B(6), END, STATUS(0x8c),
	SEND(6), CMD(2), B(0xff), B(0xfe), B(0x11), B(0x22), B(0x33), END,
	STATUS(0x8c), CMD(3), B(0x7f), B(0xfe), R(0x11), R(0x22), R(0x33), R(0), END,
	CMD(0x0b), B(0x7f), B(0xff), B(0x11), R(0x22), R(0x33), R(0), END,
	SEND(6), CMD(2), B(0x10), B(5), B(0xa1), B(0xa2), {RESET, 0, 0}, END,
	CMD(3), B(0x10), B(5), R(0xa1), R(0xa2), END,
	SEND(6), CMD(2), B(0x11), B(4), B(0x1a), B(0x0a)
};

static uint8 step(Host *h, Step s)
{
	const AthrillDeviceSpiPeripheralOps *spi = model->spi;
	uint8 reply = 0;
	switch (s.op) {
	case SELECT:
	case DESELECT:
		spi->set_chip_select(h->chip, s.op == SELECT);
		break;
	case BYTE:
		reply = spi->exchange_byte(h->chip, s.mosi);
		TEST_CHECK(reply == s.miso);
		break;
	case RESET:
		TEST_CHECK(model->reset(h->chip) == 0);
		break;
	}
	return reply;
}

static void replay(std_bool files)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		char first[] = TEST_TMP_DIR "/fm25v02-a-XXXXXX";
		char second[] = TEST_TMP_DIR "/fm25v02-b-XXXXXX";
		if (files) {
			create_file(first, 0);
			create_file(second, 0x5a);
			a.path = first;
			b.path = second;
		}
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		restore(&a, &b);
		for (size_t i = cut; i < count; i++) {
			uint8 reply = step(&a, steps[i]);
			TEST_CHECK(step(&b, steps[i]) == reply);
			compare(&a, &b);
		}
		finish(&a, &b);
	}
}

/* No file, an empty one and a restore all leave the disk of the host alone. */
static void missing(void)
{
	char path[] = TEST_TMP_DIR "/image-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0 && close(fd) == 0);
	for (int empty = 1; empty >= 0; empty--) {
		Host h = {.path = path};
		start(&h, FALSE);
		StateBuffer image = {0};
		save(&h, &image);
		for (unsigned i = 0; i < SIZE; i++) {
			TEST_CHECK(image.data[i] == 0);
		}
		free(image.data);
		model->destroy(h.chip);
		FILE *file = fopen(path, "rb");
		TEST_CHECK((file != NULL) == empty);
		if (file) {
			TEST_CHECK(fgetc(file) == EOF && fclose(file) == 0 && remove(path) == 0);
		}
	}
}

static void limits(void)
{
	Host h = {0};
	start(&h, TRUE);
	h.checking = TRUE;
	StateBuffer before = {0}, image = {0}, after = {0};
	save(&h, &before);
	save(&h, &image);
	TEST_CHECK(image.size == SIZE + 10);
	memset(image.data, 0xff, image.size);
	image.data[SIZE + 1] = 3;
	image.data[SIZE + 8] = 0;
	image.data[SIZE + 9] = 0;
	for (int invalid = 0; invalid <= 1; invalid++) {
		image.data[SIZE + 6] = invalid ? 0 : 0xff;
		image.data[SIZE + 7] = invalid ? 0x80 : 0x7f;
		image.expect_refusal = invalid;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.chip, &io);
		TEST_CHECK(image.refused == invalid && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(before.data, after.data, before.size));
	}
	image.data[SIZE + 6] = 0xff;
	image.data[SIZE + 7] = 0x7f;
	AthrillStateIo io = state_io(&image, ATHRILL_STATE_LOAD);
	model->state->fields(h.chip, &io);
	h.checking = FALSE;
	step(&h, (Step)R(0xff));
	step(&h, (Step)B(6));
	save(&h, &after);
	TEST_CHECK(after.data[SIZE + 2] == 1 && after.data[SIZE + 6] == 6 && after.data[SIZE + 7] == 0);
	free(before.data);
	free(image.data);
	free(after.data);
	model->destroy(h.chip);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	replay(FALSE);
	replay(TRUE);
	missing();
	limits();
	return 0;
}
