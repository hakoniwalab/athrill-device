/* SPDX-License-Identifier: MIT */
/* The steps run as the model behaves today: the differences are in issue #322. */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum { BASE = 0x40003000, KR = 0, PR = 4, RLR = 8, SR = 12, WINR = 16 };
enum { UNLOCK = 0x5555, START = 0xcccc, FEED = 0xaaaa };
static const AthrillDeviceModelOps *model = &athrill_device_stm32_iwdg_model;

typedef struct {
	void *device;
	uint64 clock;
	std_bool restoring, checking, reset_enabled;
	char calls[4];
	unsigned count;
} Host;

static Host *host(void *context)
{
	Host *h = context;
	TEST_CHECK(!h->checking);
	return h;
}

static Host *record(void *context, char call)
{
	Host *h = host(context);
	TEST_CHECK(h->count < sizeof(h->calls) - 1);
	h->calls[h->count++] = call;
	h->calls[h->count] = 0;
	return h;
}

static std_bool restoring(void *context)
{
	return host(context)->restoring;
}

static uint64 now(void *context)
{
	return record(context, 'C')->clock;
}

static uint64 frequency(void *context)
{
	(void)host(context);
	return 32000;
}

static void wake(void *context)
{
	record(context, 'W');
}

static void request_reset(void *context, uint32 reason)
{
	TEST_CHECK(reason == 0);
	record(context, 'R');
}

static sint32 setting(void *context, const char *name, const char **value)
{
	TEST_CHECK(!strcmp(name, "DEVICE_CONFIG_IWDG_RESET"));
	if (!host(context)->reset_enabled) {
		return -1;
	}
	*value = "1";
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)host(context);
	TEST_CHECK(index == 0);
	*address = BASE;
	*size = 0x400;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)host(context);
	TEST_CHECK(!strcmp(name, "clock-frequency") && index == 0);
	*value = 32000;
	return 0;
}

static void start(Host *h, std_bool enabled, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.restoring = restoring, .time_now = now, .time_frequency_hz = frequency,
		.host_value = setting, .request_system_reset = request_reset
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .request_tick = wake
	};
	AthrillDeviceNode node = {.path = "/iwdg", .matched_compatible = "st,stm32-watchdog",
		.ops = &node_ops, .context = h};
	AthrillDeviceCreateArgs create = {&target, h, &node};
	AthrillDeviceConnectArgs connect = {&resources, h};
	h->restoring = restore;
	h->reset_enabled = enabled;
	TEST_CHECK(model->create(&create, &h->device) == 0);
	TEST_CHECK(model->connect(h->device, &connect) == 0);
	TEST_CHECK(model->reset(h->device) == 0);
	TEST_CHECK(h->count == 0);
}

static uint64 read_at(Host *h, uint32 offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(h->device, BASE + offset, 4, &value) == 0);
	return value;
}

static void write_at(Host *h, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(h->device, BASE + offset, 4, value) == 0);
}

static uint64 tick(Host *h)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(model->tick(h->device, h->clock, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

typedef struct {
	uint64 clock;
	enum { WRITE, READ, TICK, EXPIRE } op;
	uint32 offset;
	uint64 value;
} Step;

#define W(t, r, v) {t, WRITE, r, v}
#define R(t, r, v) {t, READ, r, v}
#define T(t, n) {t, TICK, 0, n}
#define HIT(t) {t, EXPIRE, 0, ATHRILL_DEVICE_NO_EVENT}
#define NONE ATHRILL_DEVICE_NO_EVENT

static void step(Host *h, Step s)
{
	h->clock = s.clock;
	h->count = 0;
	h->calls[0] = 0;
	const char *calls = "";
	switch (s.op) {
	case WRITE:
		write_at(h, s.offset, (uint32)s.value);
		calls = s.offset == KR && (s.value == START || s.value == FEED) ? "WC" : "W";
		break;
	case READ:
		TEST_CHECK(read_at(h, s.offset) == s.value);
		break;
	case EXPIRE:
	case TICK:
		TEST_CHECK(tick(h) == s.value);
		if (s.op == EXPIRE && h->reset_enabled) {
			calls = "R";
		}
		break;
	}
	TEST_CHECK(!strcmp(h->calls, calls));
}

static void save(Host *h, StateBuffer *buffer)
{
	AthrillStateIo io = state_io(buffer, ATHRILL_STATE_SAVE);
	model->state->fields(h->device, &io);
}

static void compare(Host *a, Host *b)
{
	for (uint32 offset = KR; offset <= WINR; offset += 4) {
		TEST_CHECK(read_at(a, offset) == read_at(b, offset));
	}
	StateBuffer first = {0}, second = {0};
	save(a, &first);
	save(b, &second);
	TEST_CHECK(first.size == second.size && !memcmp(first.data, second.data, first.size));
	free(first.data);
	free(second.data);
}

static void run(const Step *steps, size_t count, std_bool enabled)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Host a = {0}, b = {0};
		start(&a, enabled, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, steps[i]);
		}
		start(&b, enabled, TRUE);
		b.clock = a.clock;
		a.checking = b.checking = TRUE;
		state_check(model->state, a.device, b.device);
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, steps[i]);
			step(&b, steps[i]);
			TEST_CHECK(!strcmp(a.calls, b.calls));
			compare(&a, &b);
		}
		model->destroy(a.device);
		model->destroy(b.device);
	}
}

static const Step countdown[] = {
	T(0, NONE), W(0, KR, FEED), T(1, NONE),
	W(2, KR, UNLOCK), W(2, RLR, 7), W(2, KR, START), T(2, 32),
	W(3, PR, 3), W(3, RLR, 1), W(3, WINR, 2),
	R(3, PR, 0), R(3, RLR, 7), R(3, WINR, 4095),
	W(10, KR, UNLOCK), W(10, PR, 1), T(10, 24),
	W(11, WINR, 3), R(11, WINR, 3), T(11, 23),
	W(12, RLR, 1), R(12, PR, 1), R(12, RLR, 1), T(12, 22),
	W(13, KR, FEED), T(13, 16), W(14, RLR, 5), R(14, RLR, 1),
	T(28, 1), HIT(29), T(30, NONE), W(31, KR, FEED), T(32, NONE),
	W(33, KR, START), T(48, 1), HIT(50), T(51, NONE)
};

static const Step tie[] = {
	W(0, KR, UNLOCK), W(0, RLR, 7), W(0, KR, START), T(31, 1),
	W(32, KR, FEED), T(32, 32), HIT(64), W(64, KR, FEED), T(64, NONE)
};

static const Step late[] = {
	W(0x100000000ULL, KR, START), T(0x100003fffULL, 1), HIT(0x100004001ULL)
};

static void limits(void)
{
	Host h = {0};
	start(&h, TRUE, TRUE);
	write_at(&h, KR, START);
	write_at(&h, KR, UNLOCK);
	h.count = 0;
	h.checking = TRUE;
	StateBuffer before = {0}, image = {0}, after = {0};
	save(&h, &before);
	save(&h, &image);
	TEST_CHECK(image.size == 3 * 4 + 3 + 8);
	for (size_t i = 12; i < 15; i++) {
		image.data[i] = 2;
		image.expect_refusal = 1;
		AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
		model->state->fields(h.device, &io);
		TEST_CHECK(image.refused && image.position == image.size);
		save(&h, &after);
		TEST_CHECK(after.size == before.size && !memcmp(after.data, before.data, before.size));
		image.data[i] = before.data[i];
	}
	memset(image.data, 0xff, image.size);
	image.data[12] = 0;
	image.data[13] = 1;
	image.data[14] = 0;
	image.expect_refusal = 0;
	AthrillStateIo io = state_io(&image, ATHRILL_STATE_CHECK);
	model->state->fields(h.device, &io);
	TEST_CHECK(!image.refused && image.position == image.size);
	save(&h, &after);
	TEST_CHECK(!memcmp(after.data, before.data, before.size));
	io = state_io(&image, ATHRILL_STATE_LOAD);
	model->state->fields(h.device, &io);
	h.checking = FALSE;
	TEST_CHECK(tick(&h) == UINT64_MAX);
	h.clock = UINT64_MAX - 1;
	TEST_CHECK(tick(&h) == 1);
	TEST_CHECK(h.count == 0);
	free(before.data);
	free(image.data);
	free(after.data);
	model->destroy(h.device);
}

int main(void)
{
	TEST_CHECK(model->state && model->state->version == 1);
	run(countdown, sizeof(countdown) / sizeof(countdown[0]), FALSE);
	run(countdown, sizeof(countdown) / sizeof(countdown[0]), TRUE);
	run(tie, sizeof(tie) / sizeof(tie[0]), TRUE);
	run(late, sizeof(late) / sizeof(late[0]), TRUE);
	limits();
	return 0;
}
