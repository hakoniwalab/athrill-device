/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#include <unistd.h>

enum { SIZE = 8192 };
static const AthrillDeviceModelOps *model = &athrill_device_eeprom_24lc64_model;

typedef struct {
	void *chip;
	const char *path;
	std_bool restoring, checking;
	uint64 now;
	unsigned calls;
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
	TEST_CHECK(!strcmp(key, "DEVICE_CONFIG_EEPROM_TEST"));
	*value = h->path;
	return h->path ? 0 : -1;
}

static uint64 now(void *context)
{
	Host *h = host(context);
	h->calls++;
	return h->now;
}

static uint64 frequency(void *context)
{
	(void)host(context);
	return 1000001;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "athrill,eeprom"));
	*data = "TEST";
	*size = sizeof("TEST");
	return 0;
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
		.host_value = setting, .restoring = restoring, .changes_directory = changes, .time_now = now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_property = property
	};
	AthrillDeviceNode node = {.path = "/eeprom", .ops = &ops, .context = h};
	h->restoring = restore;
	AthrillDeviceCreateArgs create = {&target, h, &node};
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
	b->now = a->now;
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
			TEST_CHECK(first[i] == 0xff && second[i] == 0x5a);
		}
		TEST_CHECK(remove(a->path) == 0 && remove(b->path) == 0);
	}
}

typedef struct {
	enum { WRITE, READ, BYTE, REPLY, STOP, CLOCK, RESET } op;
	uint64 value;
	unsigned calls;
} Step;

#define W(v) {BYTE, v, 0}
#define R(v) {REPLY, v, 0}
#define SET(a, b) {WRITE, TRUE, 0}, W(a), W(b)
#define GET {READ, TRUE, 0}
#define END {STOP, 0, 0}
#define COMMIT {STOP, 0, 1}
#define AT(t) {CLOCK, t, 0}

static const Step steps[] = {
	W(5), R(0xff), SET(0xe2, 0x3e), W(0x11), W(0x12), W(0x34), W(0x56),
	AT(10), COMMIT, {READ, FALSE, 1}, AT(5010), {WRITE, FALSE, 1}, END,
	AT(5011), {READ, TRUE, 1}, R(0xff), END,
	SET(2, 0x3e), GET, R(0x11), R(0x12), R(0xff), END,
	SET(2, 0x20), GET, R(0x34), R(0x56), R(0xff), END,
	SET(2, 0x20), W(0xa1), GET, R(0x56), END,
	{WRITE, TRUE, 0}, W(7), END, GET, R(0xff), END,
	SET(0xff, 0xff), W(0x1a), W(0x0a), COMMIT,
	AT(10011), AT(10012), AT(11000), {WRITE, TRUE, 1}, W(0x1f), W(0xff),
	GET, R(0x1a), R(0xff), END, SET(0x1f, 0xe0), GET, R(0x0a), END,
	SET(0, 1), W(0x55), COMMIT, {RESET, 0, 0}, GET, R(0xff), R(0x55), END,
	SET(0, 1), W(0x77), {RESET, 0, 0}, GET, R(0xff), R(0x55), END,
	AT(UINT64_MAX - 100), SET(0, 0x1f), W(0xff), COMMIT,
	AT(4899), {READ, FALSE, 1}, AT(4900), {READ, TRUE, 1}, R(0xff), END,
	SET(0, 0x1e), W(0x90), W(0x91), W(0x92), W(0x93), COMMIT
};

static unsigned step(Host *h, Step s)
{
	const AthrillDeviceI2cPeripheralOps *bus = model->i2c;
	h->calls = 0;
	switch (s.op) {
	case WRITE:
	case READ:
		TEST_CHECK(bus->start(h->chip, s.op == READ) == (std_bool)s.value);
		break;
	case BYTE:
		bus->write_byte(h->chip, (uint8)s.value);
		break;
	case REPLY:
		TEST_CHECK(bus->read_byte(h->chip) == s.value);
		break;
	case STOP:
		bus->stop(h->chip);
		break;
	case CLOCK:
		h->now = s.value;
		break;
	case RESET:
		TEST_CHECK(model->reset(h->chip) == 0);
		break;
	}
	TEST_CHECK(h->calls == s.calls);
	return h->calls;
}

static void replay(std_bool files)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		char first[] = TEST_TMP_DIR "/eeprom_24lc64-a-XXXXXX";
		char second[] = TEST_TMP_DIR "/eeprom_24lc64-b-XXXXXX";
		if (files) {
			create_file(first, 0xff);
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
			unsigned calls = step(&a, steps[i]);
			TEST_CHECK(step(&b, steps[i]) == calls);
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
			TEST_CHECK(image.data[i] == 0xff);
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
	TEST_CHECK(image.size == SIZE + 9);
	memset(image.data, 0xff, image.size);
	image.data[SIZE + 1] = 0x1f;
	image.data[SIZE + 2] = 0;
	image.data[SIZE + 3] = 0;
	image.data[SIZE + 8] = 0;
	for (unsigned i = 0; i < 3; i++) {
		image.data[SIZE + 2] = i == 1;
		image.data[SIZE + 8] = i == 2 ? 2 : 0;
		image.expect_refusal = i != 0;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.chip, &io);
		TEST_CHECK(image.refused == image.expect_refusal && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(before.data, after.data, before.size));
	}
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
