/* SPDX-License-Identifier: MIT */
/* The shared code of the UART models alone, against what its header says. */
#include <stdio.h>

static int warnings;	/* and every other line for the user */
#define fprintf(...) (warnings++, (fprintf)(__VA_ARGS__))
#include "athrill_uart_common.h"
#undef fprintf
#include "athrill_uart_state.h"
#include "test_check.h"

#include <string.h>

enum { PLACES = 5, CHIP_BYTES = 64 };

static AthrillUartFixed fixed;

static AthrillUartInput take(AthrillUartLine *line, uint64 now);
static void write_file(const char *path, const char *mode, const char *text);

/* ---- what the machine and the other end have seen ---- */

static struct {
	uint64 now;
	uint64 hz, own_hz;
	std_bool interrupt, chip, bus, active, old_bus, flow_chip;
	sint32 irq_calls;
	std_bool irq;
	char console[64], sent[64], submitted[64];
	uint32 console_count, sent_count, submitted_count, channel;
	uint64 from, length;
	uint16 word;
	uint32 size;
	AthrillDeviceBusSerial serial;
	uint32 bus_state, bus_states;
	sint32 rts_calls, dma_calls, ticks, batches;
	char dma_name[8];
	std_bool dma_high;
	const char *file, *prompt, *typed;
	uint64 typed_at, since;
	AthrillUartEntries entries;
	sint32 (*chip_receive)(void *, uint8), (*console_receive)(void *, uint8);
	void *chip_context, *console_context;
	const AthrillDeviceBusListenerOps *listener;
	void *bus_context;
	AthrillDeviceUartFlow *flow;
	uint16 got[16];
	uint64 got_at;
	uint32 got_count;
	std_bool refuse, cts;
	sint32 cts_calls;
	const uint32 *peer_line;
	uint32 peer_cells;
	std_bool two_chips;
	uint64 frame_start;
	std_bool says_null;
} world;

static uint64 time_now(void *target) { (void)target; return world.now; }
static uint64 frequency(void *target) { (void)target; return world.hz; }
static void end_batch(void *target) { (void)target; world.batches++; }
static void request_tick(void *context) { TEST_CHECK(context == &world); world.ticks++; }

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value == 7U);
	world.irq = high;
	world.irq_calls++;
	return 0;
}

static std_bool irq_is_active(void *target, AthrillDeviceIrqLine line)
{
	(void)target;
	(void)line;
	return world.active;
}

static sint32 console_write(void *target, uint32 channel, uint8 data)
{
	(void)target;
	world.channel = channel;
	world.console[world.console_count++] = (char)data;
	return world.refuse ? -1 : 0;
}

static std_bool console_read(void *target, uint32 channel, uint64 since, uint8 *data)
{
	(void)target;
	(void)channel;
	world.since = since;
	if (world.typed == NULL || *world.typed == '\0' || world.typed_at < since) {
		return FALSE;
	}
	*data = (uint8)*world.typed++;
	return TRUE;
}

static sint32 host_value(void *target, const char *key, const char **value)
{
	const char *part = key + sizeof("DEVICE_CONFIG_") - 1U, *kind = part + strlen(fixed.name);

	(void)target;
	TEST_CHECK(strncmp(key, "DEVICE_CONFIG_", sizeof("DEVICE_CONFIG_") - 1U) == 0);
	TEST_CHECK(strncmp(part, fixed.name, strlen(fixed.name)) == 0);
	*value = strcmp(kind, "_RX_FILE") == 0 ? world.file : strcmp(kind, "_RX_PROMPT") == 0 ? world.prompt : NULL;
	return *value != NULL || world.says_null ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "athrill,peer-line") == 0 && index < world.peer_cells) {
		*value = world.peer_line[index];
		return 0;
	}
	if (strcmp(name, "clock-frequency") != 0 || index != 0U || world.own_hz == 0U) {
		return -1;
	}
	*value = (uint32)world.own_hz;
	return 0;
}

static sint32 fixed_clock(void *context, uint32 index, uint64 *hz)
{
	(void)context;
	*hz = 1843200U;
	return index == 0U ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	TEST_CHECK(context == &world);
	(void)name;
	line->value = 7U;
	return (world.interrupt && index == 0U) ? 0 : -1;
}

static sint32 chip_byte(void *instance, uint8 data)
{
	TEST_CHECK(instance == &world);
	world.sent[world.sent_count++] = (char)data;
	return 0;
}

static void bind_flow(void *child, AthrillDeviceUartFlow *flow)
{
	TEST_CHECK(child == &world && flow != NULL);
	world.flow = flow;
}

static void rts_changed(void *child)
{
	TEST_CHECK(child == &world);
	world.rts_calls++;
}

static const AthrillDeviceUartFlowOps flow_chip = {
	.uart = { ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceUartFlowOps), chip_byte },
	.bind = bind_flow, .rts_changed = rts_changed
};
static const AthrillDeviceUartPeripheralOps plain_chip = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceUartPeripheralOps), chip_byte
};

static sint32 get_chip(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	TEST_CHECK(context == &world);
	*ops = &plain_chip;		/* what comes with a -1 means nothing */
	*instance = NULL;
	if (!world.chip || index > (world.two_chips ? 1U : 0U)) {
		return -1;
	}
	*ops = world.flow_chip ? &flow_chip.uart : &plain_chip;
	*instance = &world;
	return 0;
}

static sint32 chip_listen(void *context, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)context;
	world.chip_receive = receive;
	world.chip_context = instance;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)context;
	world.channel = channel;
	world.console_receive = receive;
	world.console_context = instance;
	return 0;
}

static sint32 dma_request(void *context, const char *name, std_bool high)
{
	(void)context;
	(void)snprintf(world.dma_name, sizeof(world.dma_name), "%s", name);
	world.dma_high = high;
	world.dma_calls++;
	return 0;
}

static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops,
	void *instance)
{
	(void)context;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_SERIAL);
	world.listener = ops;
	world.bus_context = instance;
	return world.bus ? 1 : 0;
}

static uint64 bus_submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	(void)context;
	world.size = frame->size;
	world.word = (uint16)(frame->data[0] | (frame->size > 1U ? frame->data[1] << 8U : 0U));
	world.from = from;
	world.length = length;
	world.serial = frame->as.serial;
	world.submitted[world.submitted_count++] = (char)frame->data[0];
	return 1U;
}

static uint64 bus_frame_start(void *context)
{
	(void)context;
	return world.frame_start;
}

static void bus_set_state(void *context, uint32 state)
{
	(void)context;
	world.bus_state = state;
	world.bus_states++;
}

static std_bool receive(void *instance, uint16 word, uint64 now)
{
	TEST_CHECK(instance == &fixed);
	if (world.refuse) {
		return FALSE;
	}
	world.got[world.got_count++] = word;
	world.got_at = now;
	return TRUE;
}

static void cts(void *instance, std_bool ready)
{
	TEST_CHECK(instance == &fixed);
	world.cts = ready;
	world.cts_calls++;
}

static AthrillDeviceTargetOps target;
static AthrillDeviceResourceOps resources;

static void new_world(void)
{
	memset(&world, 0, sizeof(world));
	world.hz = 1000000U;
	world.own_hz = 48000000U;
	world.interrupt = TRUE;
	world.frame_start = ATHRILL_DEVICE_NO_EVENT;
	fixed = (AthrillUartFixed){ .rx_capacity = PLACES, .tx_capacity = PLACES, .console = ATHRILL_UART_WRITTEN,
		.chip = ATHRILL_UART_ENDS, .bus = ATHRILL_UART_BEGINS, .dma = TRUE, .flow = TRUE,
		.needs_interrupt = ATHRILL_UART_REQUIRED, .needs_clock = ATHRILL_UART_OPTIONAL, .name = "TEST" };
	target = (AthrillDeviceTargetOps){ .abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set,
		.irq_is_active = irq_is_active, .console_write = console_write, .console_read = console_read,
		.end_batch = end_batch, .host_value = host_value };
	resources = (AthrillDeviceResourceOps){ .abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_uart_peripheral = get_chip, .uart_listen = chip_listen, .console_listen = console_listen,
		.request_tick = request_tick, .dma_request = dma_request, .bus_connect = bus_connect,
		.bus_submit = bus_submit, .bus_set_state = bus_set_state,
		.bus_frame_start = bus_frame_start };
}

static sint32 try_connect(AthrillUartLine *line, AthrillUartNeed console, AthrillUartNeed chip)
{
	static const AthrillDeviceNodeOps node_ops = { .abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(node_ops), .get_u32 = get_u32 };
	static const AthrillDeviceNode node = { .path = "/uart", .ops = &node_ops };
	static const AthrillUartEntries entries = { receive, cts };
	const AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	const AthrillDeviceConnectArgs connect = { .resources = &resources, .context = &world };
	const AthrillUartPeers peers = { console, 3U, chip };

	memset(line, 0, sizeof(*line));
	TEST_CHECK(athrill_uart_line_create(line, &fixed, &create) == 0);
	return athrill_uart_line_connect(line, &connect, &peers, &entries, &fixed);
}

static void start(AthrillUartLine *line, AthrillUartNeed console, AthrillUartNeed chip)
{
	TEST_CHECK(try_connect(line, console, chip) == 0);
	TEST_CHECK(athrill_uart_line_reset(line) == 0);
}

/* ---- 2. Time ---- */

static void times(void)
{
	const AthrillClockRate slow = { 1000U }, fast = { 4000000000ULL };

	TEST_CHECK(athrill_uart_clocks(slow, 0U, 3U, 7U, ATHRILL_UART_ROUND_UP) == 0U);
	for (uint64 units = 0U; units < 40U; units++) {
		for (uint32 scale = 1U; scale < 12U; scale++) {
			for (uint64 hz = 1U; hz < 12U; hz++) {
				const uint64 parts = units * slow.hz, whole = scale * hz;

				TEST_CHECK(athrill_uart_clocks(slow, units, scale, hz, ATHRILL_UART_ROUND_DOWN) == parts / whole);
				TEST_CHECK(athrill_uart_clocks(slow, units, scale, hz, ATHRILL_UART_ROUND_UP) ==
					(parts + whole - 1U) / whole);
			}
		}
	}
	/* units * rate is above 2^64: (2^40 * 2016 + 1) units of 1 / 2016 at 4 GHz, over 1 GHz */
	const uint64 many = ((1ULL << 31) * 2016U) + 1U;
	TEST_CHECK(athrill_uart_clocks(fast, many, 2016U, 1000000000U, ATHRILL_UART_ROUND_DOWN) == (4ULL << 31));
	TEST_CHECK(athrill_uart_clocks(fast, many, 2016U, 1000000000U, ATHRILL_UART_ROUND_UP) == (4ULL << 31) + 1U);
	TEST_CHECK(athrill_uart_after(5U, 6U) == 11U);
	TEST_CHECK(athrill_uart_after(UINT64_MAX - 6U, 6U) == UINT64_MAX);
	TEST_CHECK(athrill_uart_after(UINT64_MAX - 5U, 6U) == UINT64_MAX);
	TEST_CHECK(athrill_uart_after(7U, UINT64_MAX) == UINT64_MAX);
}

/* ---- 3. and 4. The queues, against a plain list ---- */

static uint32 seed = 1U;

static uint32 any(uint32 below)
{
	seed = seed * 1103515245U + 12345U;
	return (seed >> 16) % below;
}

typedef struct {
	uint16 word[PLACES];
	uint32 count;
} List;

static uint16 first(List *list)
{
	uint16 word = list->word[0];

	list->count--;
	memmove(&list->word[0], &list->word[1], list->count * sizeof(list->word[0]));
	return word;
}

static void receiving(AthrillUartLossShownBy loss)
{
	uint16 places[PLACES + 1];
	AthrillUartRx rx = { .characters = places };
	List list = { {0}, 0U };
	std_bool lost = FALSE, waiting = FALSE;
	uint64 now = 0U, at = 0U;

	places[PLACES] = 0xbeefU;
	fixed.loss = loss;
	athrill_uart_rx_reset(&rx);
	for (uint32 i = 0U; i < 200000U; i++) {
		const uint32 level = 1U + any(PLACES), room = any(PLACES + 1U), clear = any(PLACES + 1U);

		now += any(4U);
		switch (any(8U)) {
		case 0: case 1: case 2: {
			const AthrillUartWhenFull how = (AthrillUartWhenFull)any(3U);
			const uint16 word = (uint16)any(512U), bits = loss == ATHRILL_UART_NEXT_CHARACTER ? 0x800U : 0U;
			const AthrillUartRxPut put = athrill_uart_rx_put(&rx, &fixed, word, room, level, how, bits);

			if (list.count < room) {
				const uint16 kept = word | ((lost && loss == ATHRILL_UART_NEXT_CHARACTER) ? bits : 0U);
				list.word[list.count++] = kept;
				lost = loss == ATHRILL_UART_NEXT_CHARACTER ? FALSE : lost;
				TEST_CHECK(put.taken && !put.lost && put.reached == (list.count == level));
			} else if (how == ATHRILL_UART_REFUSE) {
				TEST_CHECK(!put.taken && !put.lost && !put.reached);
			} else {
				const std_bool replaced = how == ATHRILL_UART_REPLACE_LAST && room != 0U && list.count != 0U;
				TEST_CHECK(put.lost && put.taken == replaced && !put.reached);
				if (replaced) {
					/* what a replaced character carries is checked in full() */
					list.word[list.count - 1U] = places[(rx.head + rx.count - 1U) % PLACES];
					TEST_CHECK((list.word[list.count - 1U] & 0x1ffU) == word);
				}
				lost = rx.lost;
			}
			break;
		}
		case 3: case 4: {
			const std_bool empty = list.count == 0U;
			const uint16 word = empty ? 0U : first(&list);
			const AthrillUartRxTake take = athrill_uart_rx_take(&rx, &fixed, clear);

			TEST_CHECK(take.was_empty == empty && take.word == word && take.empty == (list.count == 0U));
			TEST_CHECK(take.below == (list.count < clear));
			waiting = waiting && list.count != 0U;
			break;
		}
		case 5: {
			const uint64 clocks = any(6U);

			athrill_uart_rx_wait(&rx, now, clocks);
			waiting = list.count != 0U && clocks != 0U;
			at = now + clocks;
			break;
		}
		case 6:
			TEST_CHECK(athrill_uart_rx_timeout(&rx, now) == (waiting && now >= at));
			waiting = waiting && now < at;
			break;
		default:
			if (any(4U) == 0U) {
				athrill_uart_rx_clear(&rx);
				list.count = 0U;
				waiting = FALSE;
			} else if (loss == ATHRILL_UART_FLAG) {
				TEST_CHECK(athrill_uart_rx_seen_loss(&rx) == lost);
				lost = FALSE;
			}
			break;
		}
		TEST_CHECK(rx.count == list.count && rx.lost == lost && rx.waiting == waiting);
		TEST_CHECK(places[PLACES] == 0xbeefU);
	}
}

static void full(void)
{
	uint16 places[PLACES];
	AthrillUartRx rx = { .characters = places };
	AthrillUartRxPut put;

	fixed.loss = ATHRILL_UART_FLAG;
	athrill_uart_rx_reset(&rx);
	TEST_CHECK(!athrill_uart_rx_seen_loss(&rx));
	(void)athrill_uart_rx_put(&rx, &fixed, 1U, 2U, 1U, ATHRILL_UART_LOSE_NEW, 0U);
	(void)athrill_uart_rx_put(&rx, &fixed, 2U, 2U, 1U, ATHRILL_UART_LOSE_NEW, 0U);
	put = athrill_uart_rx_put(&rx, &fixed, 3U, 2U, 1U, ATHRILL_UART_REFUSE, 0U);
	TEST_CHECK(!put.taken && !put.lost && !athrill_uart_rx_seen_loss(&rx));
	put = athrill_uart_rx_put(&rx, &fixed, 4U, 2U, 1U, ATHRILL_UART_REPLACE_LAST, 0U);
	TEST_CHECK(put.taken && put.lost);
	athrill_uart_rx_clear(&rx);
	TEST_CHECK(athrill_uart_rx_seen_loss(&rx) && !athrill_uart_rx_seen_loss(&rx));
	fixed.loss = ATHRILL_UART_NEXT_CHARACTER;
	(void)athrill_uart_rx_put(&rx, &fixed, 1U, 1U, 1U, ATHRILL_UART_LOSE_NEW, 0x800U);
	(void)athrill_uart_rx_put(&rx, &fixed, 2U, 1U, 1U, ATHRILL_UART_LOSE_NEW, 0x800U);
	TEST_CHECK(athrill_uart_rx_take(&rx, &fixed, 0U).word == 1U);
	(void)athrill_uart_rx_put(&rx, &fixed, 3U, 1U, 1U, ATHRILL_UART_LOSE_NEW, 0x800U);
	TEST_CHECK(athrill_uart_rx_take(&rx, &fixed, 0U).word == 0x803U);
	athrill_uart_rx_wait(&rx, UINT64_MAX - 1U, 5U);
	TEST_CHECK(!rx.waiting);
}

static void sending(AthrillUartOnTheLine place)
{
	uint16 places[PLACES + 1];
	AthrillUartTx tx = { .characters = places };
	List list = { {0}, 0U };	/* what waits, never the one on the line */
	std_bool on_line = FALSE;
	uint16 going = 0U;
	uint64 now = 0U, at = 0U;

	places[PLACES] = 0xbeefU;
	fixed.on_the_line = place;
	athrill_uart_tx_reset(&tx);
	for (uint32 i = 0U; i < 200000U; i++) {
		const uint32 inside = (place == ATHRILL_UART_IN_QUEUE && on_line) ? 1U : 0U;
		const uint32 level = any(PLACES), room = any(PLACES + 1U);

		now += any(4U);
		switch (any(8U)) {
		case 0: case 1: case 2: {
			const uint16 word = (uint16)any(512U);
			const AthrillUartWhenFull how = any(2U) ? ATHRILL_UART_LOSE_NEW : ATHRILL_UART_REPLACE_LAST;
			const AthrillUartTxPut put = athrill_uart_tx_put(&tx, &fixed, word, room, level, how);

			if (list.count + inside < room) {
				list.word[list.count++] = word;
				TEST_CHECK(put.taken && !put.lost);
			} else {
				const std_bool replaced = how == ATHRILL_UART_REPLACE_LAST && room != 0U && list.count != 0U;
				TEST_CHECK(put.lost && put.taken == replaced);
				if (replaced) {
					list.word[list.count - 1U] = word;
				}
			}
			TEST_CHECK(put.above == (list.count + inside > level));
			break;
		}
		case 3: case 4:
			TEST_CHECK(athrill_uart_tx_can_begin(&tx) == (!on_line && list.count != 0U));
			if (!on_line && list.count != 0U) {
				const uint64 clocks = any(5U);
				const AthrillUartTxBegin begin = athrill_uart_tx_begin(&tx, &fixed, now, clocks);

				going = first(&list);
				on_line = TRUE;
				at = now + clocks;
				TEST_CHECK(begin.word == going && begin.empty == (list.count == 0U));
			}
			break;
		case 5: case 6: {
			const AthrillUartTxEnd end = athrill_uart_tx_end(&tx, &fixed, now, level);

			TEST_CHECK(end.ended == (on_line && now >= at));
			if (end.ended) {
				on_line = FALSE;
				TEST_CHECK(end.word == going && end.at == at && end.empty == (list.count == 0U));
				if (place == ATHRILL_UART_IN_QUEUE) {
					TEST_CHECK(end.at_level == (list.count == level || list.count == 0U));
				}
			}
			break;
		}
		default:
			switch (any(6U)) {
			case 0:
				athrill_uart_tx_clear_waiting(&tx);
				list.count = 0U;
				break;
			case 1:
				athrill_uart_tx_stop(&tx, &fixed);
				on_line = FALSE;
				break;
			default:
				if (on_line) {
					at = now + 3U;
					athrill_uart_tx_restart(&tx, now, 3U);
				}
				break;
			}
			break;
		}
		TEST_CHECK(tx.sending == on_line);
		TEST_CHECK(tx.count == list.count + ((place == ATHRILL_UART_IN_QUEUE && on_line) ? 1U : 0U));
		TEST_CHECK(places[PLACES] == 0xbeefU);
	}
}

/* A tick that comes late finds each end at its own time. */
/* the software clears the queue: the same as a reset, but the ring goes on where it was */
static void cleared(void)
{
	uint16 places[PLACES];
	AthrillUartTx tx = { .characters = places };

	fixed.on_the_line = ATHRILL_UART_IN_QUEUE;
	athrill_uart_tx_reset(&tx);
	for (uint32 i = 0U; i < 2U * PLACES; i++) {
		(void)athrill_uart_tx_put(&tx, &fixed, (uint16)i, PLACES, 0U, ATHRILL_UART_LOSE_NEW);
		(void)athrill_uart_tx_put(&tx, &fixed, 99U, PLACES, 0U, ATHRILL_UART_LOSE_NEW);
		(void)athrill_uart_tx_begin(&tx, &fixed, 0U, 10U);
		if (i & 1U) {
			TEST_CHECK(athrill_uart_tx_end(&tx, &fixed, 10U, 0U).word == i);
		}
		athrill_uart_tx_clear(&tx);
		TEST_CHECK(!tx.count && !tx.sending && tx.head == ((i + 1U) / 2U) % PLACES);
		TEST_CHECK(!athrill_uart_tx_can_begin(&tx) && !athrill_uart_tx_end(&tx, &fixed, 10U, 0U).ended);
	}
}

static void late(void)
{
	uint16 places[PLACES];
	AthrillUartTx tx = { .characters = places };

	athrill_uart_tx_reset(&tx);
	for (uint16 i = 0U; i < 3U; i++) {
		(void)athrill_uart_tx_put(&tx, &fixed, i, PLACES, 0U, ATHRILL_UART_LOSE_NEW);
	}
	(void)athrill_uart_tx_begin(&tx, &fixed, 100U, 10U);
	for (uint16 i = 0U; i < 3U; i++) {
		const AthrillUartTxEnd end = athrill_uart_tx_end(&tx, &fixed, 1000U, 0U);

		TEST_CHECK(end.ended && end.word == i && end.at == 110U + (10U * i));
		if (athrill_uart_tx_can_begin(&tx)) {
			(void)athrill_uart_tx_begin(&tx, &fixed, end.at, 10U);
		}
	}
	TEST_CHECK(!athrill_uart_tx_end(&tx, &fixed, 1000U, 0U).ended);
}

/* ---- 5. The other end ---- */

static void who_is_there(void)
{
	AthrillUartLine line;

	new_world();
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	TEST_CHECK(!athrill_uart_line_has_chip(&line) && !athrill_uart_line_has_bus(&line));
	TEST_CHECK(!athrill_uart_line_has_console(&line) && world.console_receive == NULL);
	athrill_uart_line_destroy(&line);

	new_world();
	world.chip = TRUE;
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	TEST_CHECK(!athrill_uart_line_has_chip(&line) && athrill_uart_line_has_console(&line) && world.channel == 3U);
	athrill_uart_line_destroy(&line);
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_OPTIONAL);
	TEST_CHECK(athrill_uart_line_has_chip(&line) && athrill_uart_line_has_console(&line));
	athrill_uart_line_destroy(&line);

	new_world();
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED) == -1);
	athrill_uart_line_destroy(&line);
	world.interrupt = FALSE;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED) == -1);
	athrill_uart_line_destroy(&line);
	fixed.needs_interrupt = ATHRILL_UART_OPTIONAL;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	TEST_CHECK(world.irq_calls == 0);
	athrill_uart_line_destroy(&line);

	new_world();
	world.own_hz = 0U;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_OPTIONAL);	/* the clock is not missed */
	TEST_CHECK(athrill_uart_line_own_hz(&line) == 0U);
	athrill_uart_line_destroy(&line);
	world.chip = TRUE;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_OPTIONAL) == -1);
	athrill_uart_line_destroy(&line);
	world.chip = FALSE;
	world.bus = TRUE;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED) == -1);
	athrill_uart_line_destroy(&line);
	world.bus = FALSE;
	fixed.needs_clock = ATHRILL_UART_REQUIRED;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED) == -1);
	athrill_uart_line_destroy(&line);

	new_world();
	world.bus = TRUE;
	world.chip = TRUE;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED) == -1);	/* they exclude each other */
	athrill_uart_line_destroy(&line);
	fixed.bus = ATHRILL_UART_NEVER;			/* a part without a bus does not look for one */
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED);
	TEST_CHECK(!athrill_uart_line_has_bus(&line) && athrill_uart_line_has_chip(&line));
	athrill_uart_line_destroy(&line);

	new_world();
	resources.console_listen = NULL;
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	athrill_uart_line_destroy(&line);
}

static void moments(void)
{
	AthrillUartLine line;
	const AthrillUartFormat format = { 9600U, 8U, ATHRILL_UART_EVEN, 2U, FALSE, 100U };

	new_world();
	world.chip = TRUE;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_OPTIONAL);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, 'a', 10U, 0U);
	TEST_CHECK(world.console_count == 1U && world.channel == 3U && world.sent_count == 0U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 'a', 10U, 100U);
	TEST_CHECK(world.console_count == 1U && world.sent_count == 0U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_ENDS, 'a', 110U, 100U);
	TEST_CHECK(world.console_count == 1U && world.sent_count == 1U && world.sent[0] == 'a');
	AthrillUartFormat narrow = format;
	narrow.data_bits = 5U;
	narrow.baud = 4800U;
	athrill_uart_line_format(&line, &narrow);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_ENDS, 0xe3U, 120U, 0U);
	TEST_CHECK((uint8)world.sent[1] == 0xe3U);
	athrill_uart_line_destroy(&line);

	new_world();
	world.bus = TRUE;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	TEST_CHECK(athrill_uart_line_has_bus(&line));
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 'b', 20U, 100U);
	TEST_CHECK(world.submitted_count == 0U);		/* no speed yet */
	athrill_uart_line_format(&line, &format);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, 'b', 20U, 0U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 'b', 20U, 100U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_ENDS, 'b', 120U, 100U);
	TEST_CHECK(world.submitted_count == 1U && world.from == 20U && world.length == 100U && world.console_count == 1U);
	TEST_CHECK(world.serial.baud == 9600U && world.serial.data_bits == 8U && world.serial.parity == 2U &&
		world.serial.stop_half_bits == 2U);
	athrill_uart_line_format(&line, &narrow);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, 0xe3U, 130U, 0U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 0xe3U, 130U, 10U);
	TEST_CHECK((uint8)world.console[1] == 0xe3U && world.submitted[1] == 3);
	athrill_uart_line_destroy(&line);

	new_world();
	world.bus = TRUE;
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);	/* an optional console is not there with a bus */
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, 'c', 20U, 0U);
	TEST_CHECK(!athrill_uart_line_has_console(&line) && world.console_count == 0U);
	athrill_uart_line_destroy(&line);
}

/* A bus takes the low byte first, and a second one only for nine bits. */
static void nine_bits(void)
{
	AthrillUartFormat format = { 9600U, 9U, ATHRILL_UART_NO_PARITY, 2U, FALSE, 100U };
	AthrillUartLine line;
	AthrillDeviceBusFrame frame = {0};
	const uint8 data[] = { 0xe5U, 0xffU };

	new_world();
	world.bus = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	TEST_CHECK(world.bus_states == 0U && athrill_uart_line_baud(&line) == 0U);
	frame.data = data;
	for (uint8 bits = 7U; bits <= 9U; bits++) {
		format.data_bits = bits;
		athrill_uart_line_format(&line, &format);
		TEST_CHECK(athrill_uart_line_baud(&line) == 0U);	/* only a chip is given a speed */
		athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 0x7e5U, 10U, 100U);
		TEST_CHECK(world.size == (bits == 9U ? 2U : 1U));
		TEST_CHECK(world.word == (bits == 9U ? 0x1e5U : bits == 8U ? 0xe5U : 0x65U));
		athrill_uart_line_listen(&line, TRUE, 0U);
		frame.as.serial = (AthrillDeviceBusSerial){ .baud = 9600U, .data_bits = bits, .stop_half_bits = 2U };
		world.got_count = 0U;
		for (frame.size = 0U; frame.size <= 2U; frame.size++) {
			world.listener->received(world.bus_context, 70U, &frame);
			TEST_CHECK(world.got_count == frame.size);
			if (frame.size != 0U) {
				TEST_CHECK(world.got[frame.size - 1U] == (bits == 9U && frame.size == 2U ? 0x1e5U : 0xe5U));
			}
		}
	}
	athrill_uart_line_destroy(&line);
	new_world();
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(world.bus_states == 0U);				/* no bus to tell */
	athrill_uart_line_written(&line, &fixed, 'a', 1U);
	TEST_CHECK(world.console_count == 0U && world.sent_count == 0U && world.submitted_count == 0U);
	athrill_uart_line_destroy(&line);
	fixed.console = ATHRILL_UART_ENDS;				/* and one that looks at another moment */
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_written(&line, &fixed, 'a', 1U);
	TEST_CHECK(world.console_count == 0U);
	athrill_uart_line_destroy(&line);
}

/* An operation is used from the runtime on that has it, and the line does without it before. */
static void older_runtimes(void)
{
	const AthrillUartFormat format = { 9600U, 8U, ATHRILL_UART_NO_PARITY, 2U, FALSE, 100U };
	const uint32 newest = ATHRILL_DEVICE_ABI_MINOR;
	static const char path[] = "athrill_uart_common_old";
	static const uint32 minors[] = { 1U, 2U, 9U, 10U, 12U, 13U, 14U, 16U, 17U, 18U, 19U, 24U, 25U, 26U, 27U };
	AthrillUartLine line;

	for (uint32 i = 0U; i < sizeof(minors) / sizeof(minors[0]); i++) {
		const uint32 minor = minors[i];

		TEST_CHECK(minor <= newest);
		new_world();				/* with a terminal */
		target.abi_minor = resources.abi_minor = minor;
		start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
		TEST_CHECK((world.console_receive != NULL) == (minor >= 17U));
		TEST_CHECK(athrill_uart_line_has_console(&line));
		athrill_uart_line_listen(&line, TRUE, 0U);
		TEST_CHECK(athrill_uart_line_can_type(&line) == (minor >= 25U));
		athrill_uart_line_dma(&line, &fixed, TRUE, TRUE);
		TEST_CHECK(world.dma_calls == (minor >= 14U));
		athrill_uart_line_end_batch(&line);
		athrill_uart_line_request_tick(&line);
		TEST_CHECK(world.batches == (minor >= 10U) && world.ticks == (minor >= 19U));
		athrill_uart_line_destroy(&line);

		new_world();				/* with a chip */
		target.abi_minor = resources.abi_minor = minor;
		world.chip = TRUE;
		TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED) == (minor >= 13U ? 0 : -1));
		athrill_uart_line_destroy(&line);

		new_world();				/* with a bus */
		target.abi_minor = resources.abi_minor = minor;
		world.bus = TRUE;
		start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
		TEST_CHECK(athrill_uart_line_has_bus(&line) == (minor >= 27U));
		athrill_uart_line_format(&line, &format);
		athrill_uart_line_listen(&line, TRUE, 0U);
		athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 'a', 0U, 100U);
		TEST_CHECK(world.bus_states == (minor >= 27U) && world.submitted_count == (minor >= 27U));
		athrill_uart_line_destroy(&line);

		new_world();				/* the clock of the resources */
		target.abi_minor = resources.abi_minor = minor;
		world.own_hz = 0U;
		resources.get_fixed_clock = fixed_clock;
		start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
		TEST_CHECK(athrill_uart_line_own_hz(&line) == (minor >= 27U ? 1843200U : 0U));
		athrill_uart_line_destroy(&line);
	}
	write_file(path, "wb", "a");
	for (uint32 minor = 1U; minor <= 2U; minor++) {
		new_world();
		fixed.input_file = ATHRILL_UART_ONCE;
		world.file = path;
		target.abi_minor = minor;
		start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
		athrill_uart_line_listen(&line, TRUE, 0U);
		TEST_CHECK(take(&line, 0U).taken == (minor == 2U));
		athrill_uart_line_destroy(&line);
	}
	(void)remove(path);
	new_world();					/* the start of a character on the bus, from 32 on */
	resources.abi_minor = 32U;
	world.bus = TRUE;
	world.frame_start = 49U;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_format(&line, &format);
	athrill_uart_line_listen(&line, TRUE, 50U);
	const uint8 data = 'x';
	const AthrillDeviceBusFrame frame = { .data = &data, .size = 1U,
		.as.serial = { .baud = 9600U, .data_bits = 8U, .stop_half_bits = 2U } };
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 0U);
	athrill_uart_line_destroy(&line);
}

static sint32 try_create(AthrillUartLine *line, const AthrillDeviceNode *node, const AthrillDeviceTargetOps *ops)
{
	const AthrillDeviceCreateArgs create = { .node = node, .target_ops = ops };

	memset(line, 0, sizeof(*line));
	return athrill_uart_line_create(line, &fixed, &create);
}

/* What the line cannot do without, and what it can */
static void missing(void)
{
	static const AthrillDeviceNodeOps none = { .abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(none) };
	static const AthrillDeviceNode bare = { .path = "/uart", .ops = &none };
	static const AthrillUartEntries nothing = {0};
	const AthrillUartPeers peers = { ATHRILL_UART_OPTIONAL, 0U, ATHRILL_UART_UNUSED };
	const AthrillDeviceConnectArgs connect = { .resources = &resources, .context = &world };
	AthrillUartLine line;

	new_world();
	TEST_CHECK(try_create(&line, NULL, NULL) == -1);
	target.time_now = NULL;
	TEST_CHECK(try_create(&line, NULL, &target) == -1);
	new_world();
	target.time_frequency_hz = NULL;
	TEST_CHECK(try_create(&line, NULL, &target) == -1);
	new_world();
	target.irq_set = NULL;
	TEST_CHECK(try_create(&line, NULL, &target) == -1);
	fixed.needs_interrupt = ATHRILL_UART_OPTIONAL;
	TEST_CHECK(try_create(&line, NULL, &target) == 0);
	TEST_CHECK(athrill_uart_line_cts(&line));
	TEST_CHECK(athrill_uart_line_connect(&line, &connect, &peers, &nothing, &fixed) == 0);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);		/* nobody to tell */
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(world.console_receive(world.console_context, 'x') == -1);	/* a part that receives nothing */
	athrill_uart_line_destroy(&line);

	for (uint32 i = 0U; i < 2U; i++) {				/* without a node, or with one that says nothing */
		new_world();
		TEST_CHECK(try_create(&line, i ? &bare : NULL, &target) == 0);
		TEST_CHECK(athrill_uart_line_connect(&line, &connect, &peers, &nothing, &fixed) == 0);
		TEST_CHECK(athrill_uart_line_own_hz(&line) == 0U);
		athrill_uart_line_destroy(&line);
	}
	new_world();
	fixed.needs_interrupt = ATHRILL_UART_OPTIONAL;			/* but there is one */
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	TEST_CHECK(world.irq);
	athrill_uart_line_destroy(&line);
	new_world();
	fixed.needs_interrupt = ATHRILL_UART_UNUSED;			/* not looked for */
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	TEST_CHECK(world.irq_calls == 0);
	athrill_uart_line_destroy(&line);
	new_world();
	target.console_write = NULL;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED) == -1);
	athrill_uart_line_destroy(&line);
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	TEST_CHECK(!athrill_uart_line_has_console(&line));
	athrill_uart_line_destroy(&line);
	fixed.console = ATHRILL_UART_NEVER;				/* only types */
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_destroy(&line);
}

/* The terminal, a debugger and the file each with a time of its own */
static void who_waits_for_whom(void)
{
	static const char path[] = "athrill_uart_common_order";
	AthrillUartLine line;
	AthrillUartRx rx = {0};
	AthrillUartTx tx = {0};

	write_file(path, "wb", "a\nb");
	new_world();
	fixed.input_file = ATHRILL_UART_ONCE;
	fixed.typed = ATHRILL_UART_IN_TURN;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 5U).word == 'a');
	(void)world.console_receive(world.console_context, 'd');	/* the debugger waits for the file too */
	TEST_CHECK(!take(&line, 14U).taken && take(&line, 15U).word == 'd' && take(&line, 15U).word == '\n');
	athrill_uart_line_listen(&line, FALSE, 16U);
	athrill_uart_line_listen(&line, TRUE, 17U);			/* both begin anew */
	TEST_CHECK(take(&line, 17U).word == 'b');
	athrill_uart_line_destroy(&line);

	new_world();							/* the prompt is gone after a reset without it */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = ">";
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	world.prompt = NULL;
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 0U).word == 'a' && take(&line, 10U).word == '\n' && take(&line, 20U).word == 'b');
	athrill_uart_line_destroy(&line);

	new_world();							/* once: only the time of the file counts */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = ">";
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.typed = "t";
	TEST_CHECK(take(&line, 0U).word == 't');
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, '>', 2U, 10U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 3U) == 9U);
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "");
	new_world();							/* grows: a key holds back both */
	fixed.input_file = ATHRILL_UART_GROWS;
	fixed.typed = ATHRILL_UART_IN_TURN;
	fixed.file_poll = 100U;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!take(&line, 0U).taken);
	write_file(path, "ab", "a");
	world.typed = "t";
	TEST_CHECK(take(&line, 20U).word == 't');
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 20U) == 10U);
	(void)world.console_receive(world.console_context, 'd');
	TEST_CHECK(!take(&line, 29U).taken && take(&line, 95U).word == 'd');
	TEST_CHECK(!take(&line, 104U).taken && take(&line, 105U).word == 'a');
	athrill_uart_line_destroy(&line);
	(void)remove(path);

	write_file(path, "wb", "ab");
	new_world();							/* hold only makes it later */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 5U).word == 'a');
	athrill_uart_line_hold(&line, 7U);
	TEST_CHECK(!take(&line, 14U).taken && take(&line, 15U).word == 'b');
	athrill_uart_line_destroy(&line);

	new_world();							/* the file waits for a prompt, the debugger only for itself */
	fixed.input_file = ATHRILL_UART_ONCE;
	fixed.typed = ATHRILL_UART_IN_TURN;
	world.file = path;
	world.prompt = ">";
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	(void)world.console_receive(world.console_context, 'd');
	(void)world.console_receive(world.console_context, 'e');
	TEST_CHECK(take(&line, 0U).word == 'd' && !take(&line, 9U).taken && take(&line, 10U).word == 'e');
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 19U) == 1U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 20U) == ATHRILL_DEVICE_NO_EVENT);
	athrill_uart_line_destroy(&line);
	(void)remove(path);

	new_world();							/* the terminal leaves with the time of its key */
	fixed.typed = ATHRILL_UART_IN_TURN;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.typed = "t";
	TEST_CHECK(take(&line, 0U).word == 't');
	athrill_uart_line_leave_terminal(&line);
	(void)world.console_receive(world.console_context, 'd');
	TEST_CHECK(take(&line, 1U).word == 'd');
	athrill_uart_line_destroy(&line);
}

/* After a reset nothing is left of what was before. */
static void begins_again(void)
{
	static const char path[] = "athrill_uart_common_again";
	const AthrillUartFormat format = { 9600U, 8U, ATHRILL_UART_NO_PARITY, 2U, TRUE, 100U };
	AthrillUartLine line;
	AthrillDeviceBusFrame frame = {0};
	const uint8 data = 'x';

	new_world();
	world.chip = TRUE;
	world.flow_chip = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED);
	athrill_uart_line_format(&line, &format);
	world.flow->set_cts(world.flow->controller, FALSE);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	athrill_uart_line_dma(&line, &fixed, TRUE, TRUE);
	athrill_uart_line_dma(&line, &fixed, FALSE, TRUE);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	TEST_CHECK(athrill_uart_line_baud(&line) == 0U && world.flow->baud == 0U && athrill_uart_line_cts(&line));
	world.irq_calls = world.dma_calls = 0;
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	athrill_uart_line_dma(&line, &fixed, TRUE, TRUE);
	athrill_uart_line_dma(&line, &fixed, FALSE, TRUE);
	TEST_CHECK(world.irq_calls == 1 && world.irq && world.dma_calls == 2);
	athrill_uart_line_destroy(&line);

	new_world();
	world.bus = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_format(&line, &format);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);		/* and so without a speed */
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_BEGINS, 'a', 0U, 100U);
	frame.data = &data;
	frame.size = 1U;
	frame.as.serial = (AthrillDeviceBusSerial){ .baud = 9600U, .data_bits = 8U, .stop_half_bits = 2U };
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.submitted_count == 0U && world.got_count == 0U);
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a");
	new_world();							/* the times of the file and the terminal */
	fixed.typed_since = ATHRILL_UART_FIRST_START;
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_hold(&line, 50U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 0U).word == 'a');
	world.file = NULL;
	athrill_uart_line_hold(&line, 50U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.typed = "t";
	TEST_CHECK(take(&line, 0U).word == 't');
	athrill_uart_line_destroy(&line);

	new_world();							/* half a prompt, and a key that was held back */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = ">!";
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_written(&line, &fixed, '>', 0U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_written(&line, &fixed, '!', 0U);
	TEST_CHECK(!take(&line, 0U).taken);
	athrill_uart_line_written(&line, &fixed, '>', 0U);
	athrill_uart_line_written(&line, &fixed, '!', 0U);
	TEST_CHECK(take(&line, 0U).word == 'a');
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a\nb");
	new_world();
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = ">";
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_written(&line, &fixed, '>', 0U);
	TEST_CHECK(take(&line, 0U).word == 'a' && take(&line, 10U).word == '\n');
	world.typed = "h";
	TEST_CHECK(!take(&line, 10U).taken && *world.typed == '\0');	/* held until 20 */
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!take(&line, 30U).taken);
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "");
	new_world();							/* when to look at the file again */
	fixed.input_file = ATHRILL_UART_GROWS;
	fixed.file_poll = 1000U;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!take(&line, 0U).taken);
	write_file(path, "wb", "a");
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 1U).word == 'a');
	athrill_uart_line_destroy(&line);
	(void)remove(path);
}

/* The names of the input file and its prompt come from the name of the part. */
static void names(void)
{
	static const char path[] = "athrill_uart_common_names";
	char name[107];
	AthrillUartLine line;

	write_file(path, "wb", "a");
	memset(name, 'N', sizeof(name));
	for (uint32 length = 102U; length <= 106U; length++) {		/* 127 characters of a key at most */
		name[length] = '\0';
		new_world();
		fixed.input_file = ATHRILL_UART_ONCE;
		fixed.name = name;
		world.file = path;
		TEST_CHECK(try_connect(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED) == 0);
		TEST_CHECK(athrill_uart_line_reset(&line) == (length <= 103U ? 0 : -1));
		world.file = NULL;
		TEST_CHECK(athrill_uart_line_reset(&line) == (length <= 105U ? 0 : -1));
		athrill_uart_line_destroy(&line);
		name[length] = 'N';
	}
	(void)remove(path);
	new_world();
	fixed.input_file = ATHRILL_UART_ONCE;
	world.says_null = TRUE;						/* there is a key without a value */
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_destroy(&line);
}

/* written is show at this moment of the clock, for everyone who wants it then */
static void written(void)
{
	static const char path[] = "athrill_uart_common_prompt";
	static const AthrillDeviceUartPeripheralOps deaf = { ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
		sizeof(AthrillDeviceUartPeripheralOps), NULL };
	const AthrillUartFormat format = { 9600U, 5U, ATHRILL_UART_NO_PARITY, 2U, FALSE, 100U };
	AthrillUartLine line;

	new_world();
	world.chip = TRUE;
	fixed.chip = ATHRILL_UART_WRITTEN;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_OPTIONAL);
	athrill_uart_line_written(&line, &fixed, 0xe3U, 100U);
	TEST_CHECK(world.console_count == 1U && world.sent_count == 1U && (uint8)world.sent[0] == 0xe3U);
	line.chip_ops = &deaf;
	athrill_uart_line_written(&line, &fixed, 'a', 100U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, 'b', 0U, 100U);
	TEST_CHECK(world.console_count == 3U && world.sent_count == 1U);
	athrill_uart_line_destroy(&line);

	new_world();
	world.bus = TRUE;
	world.now = 70U;
	fixed.bus = ATHRILL_UART_WRITTEN;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_written(&line, &fixed, 0xe3U, 100U);
	TEST_CHECK(world.console_count == 1U && world.submitted_count == 0U);	/* no speed yet */
	athrill_uart_line_format(&line, &format);
	athrill_uart_line_written(&line, &fixed, 0xe3U, 100U);
	TEST_CHECK((uint8)world.console[1] == 0xe3U && world.submitted_count == 1U && world.submitted[0] == 3);
	TEST_CHECK(world.from == 70U && world.length == 100U);
	fixed.bus = ATHRILL_UART_BEGINS;
	athrill_uart_line_written(&line, &fixed, 'a', 100U);
	TEST_CHECK(world.submitted_count == 1U && world.console_count == 3U);
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a\nb");
	new_world();
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = ">%20";
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	for (uint32 i = 0U; i < 2U; i++) {				/* each line waits for the prompt */
		TEST_CHECK(!take(&line, 40U + 100U * i).taken);
		world.now = 50U + 100U * i;
		athrill_uart_line_written(&line, &fixed, '>', 7U);
		TEST_CHECK(!take(&line, world.now + 10U).taken);
		world.now += 10U;
		athrill_uart_line_written(&line, &fixed, ' ', 7U);
		TEST_CHECK(!take(&line, world.now + 6U).taken && take(&line, world.now + 7U).word == 'a' + i);
		TEST_CHECK(i || take(&line, world.now + 17U).word == '\n');
	}
	athrill_uart_line_destroy(&line);
	(void)remove(path);
}

/* who can type: nobody, the terminal, the file until its end, a debugger that waits */
static void who_can_type(void)
{
	static const char path[] = "athrill_uart_common_types";
	AthrillUartLine line;

	new_world();
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!athrill_uart_line_can_type(&line));
	athrill_uart_line_destroy(&line);

	new_world();
	fixed.typed = ATHRILL_UART_IN_TURN;
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	TEST_CHECK(!athrill_uart_line_can_type(&line));
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(athrill_uart_line_can_type(&line));
	athrill_uart_line_destroy(&line);

	new_world();
	target.console_read = NULL;
	fixed.typed = ATHRILL_UART_IN_TURN;
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!athrill_uart_line_can_type(&line));
	TEST_CHECK(world.console_receive(world.console_context, 'd') == 0 && athrill_uart_line_can_type(&line));
	TEST_CHECK(take(&line, 0U).word == 'd' && !athrill_uart_line_can_type(&line));
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a");
	new_world();
	target.console_read = NULL;
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(athrill_uart_line_can_type(&line) && take(&line, 0U).word == 'a');
	TEST_CHECK(!take(&line, 10U).taken && !athrill_uart_line_can_type(&line));
	athrill_uart_line_destroy(&line);
	(void)remove(path);

	new_world();
	resources.console_listen = NULL;		/* an optional console where nobody types only shows */
	start(&line, ATHRILL_UART_OPTIONAL, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_written(&line, &fixed, 'a', 10U);
	TEST_CHECK(!athrill_uart_line_can_type(&line) && world.console_count == 1U);
	athrill_uart_line_destroy(&line);
}

static void from_outside(void)
{
	AthrillUartLine line;
	const AthrillUartFormat format = { 9600U, 8U, ATHRILL_UART_NO_PARITY, 2U, FALSE, 100U };
	AthrillDeviceBusFrame frame = {0};
	uint8 data = 'x';

	new_world();
	world.chip = TRUE;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_OPTIONAL);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.now = 44U;
	TEST_CHECK(world.chip_receive(world.chip_context, 0xfeU) == 0 && world.got_count == 1U);
	TEST_CHECK(world.got[0] == 0xfeU && world.got_at == 44U);
	TEST_CHECK(world.console_receive(world.console_context, 'k') == 0 && world.got_count == 2U);
	world.refuse = TRUE;
	TEST_CHECK(world.chip_receive(world.chip_context, 1U) == -1);
	TEST_CHECK(world.console_receive(world.console_context, 1U) == -1);
	world.refuse = FALSE;
	athrill_uart_line_listen(&line, FALSE, 50U);
	TEST_CHECK(world.chip_receive(world.chip_context, 2U) == -1 && world.console_receive(world.console_context, 2U) == -1);
	athrill_uart_line_destroy(&line);

	new_world();
	world.bus = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_format(&line, &format);
	frame.data = &data;
	frame.size = 1U;
	frame.as.serial = (AthrillDeviceBusSerial){ .baud = 9600U, .data_bits = 8U, .parity = 0U, .stop_half_bits = 2U };
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 0U);		/* the receiver is off */
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_listen(&line, TRUE, 1U);
	TEST_CHECK(world.bus_states == 1U && world.bus_state == ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 1U && world.got[0] == 'x' && world.got_at == 70U);
	frame.as.serial.baud = 9800U;			/* 2 % */
	world.listener->received(world.bus_context, 80U, &frame);
	TEST_CHECK(world.got_count == 2U);
	frame.as.serial.baud = 19200U;
	warnings = 0;
	world.listener->received(world.bus_context, 90U, &frame);
	world.listener->received(world.bus_context, 91U, &frame);
	TEST_CHECK(world.got_count == 2U && warnings == 1);		/* says it once, and again after a reset */
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_format(&line, &format);
	athrill_uart_line_listen(&line, TRUE, 92U);
	world.listener->received(world.bus_context, 93U, &frame);
	TEST_CHECK(world.got_count == 2U && warnings == 2);
	athrill_uart_line_listen(&line, FALSE, 95U);
	TEST_CHECK(world.bus_state == 0U);
	athrill_uart_line_destroy(&line);
}

static AthrillUartInput take(AthrillUartLine *line, uint64 now)
{
	return athrill_uart_line_take(line, &fixed, now, 10U);
}

static void terminal(void)
{
	AthrillUartLine line;

	new_world();
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 50U);
	world.typed = "ab";
	world.typed_at = 49U;
	TEST_CHECK(!take(&line, 60U).taken && world.since == 50U);	/* typed before the receiver was on */
	world.typed_at = 50U;
	AthrillUartInput input = take(&line, 60U);
	TEST_CHECK(input.taken && input.word == 'a');
	TEST_CHECK(!take(&line, 69U).taken);
	input = take(&line, 70U);
	TEST_CHECK(input.taken && input.word == 'b');
	athrill_uart_line_listen(&line, TRUE, 90U);			/* no change: the keys since 50 count */
	world.typed = "c";
	TEST_CHECK(take(&line, 90U).taken);
	athrill_uart_line_hold(&line, 200U);
	world.typed = "d";
	TEST_CHECK(!take(&line, 199U).taken && take(&line, 200U).taken);
	athrill_uart_line_listen(&line, FALSE, 201U);
	athrill_uart_line_listen(&line, TRUE, 202U);
	world.typed = "e";
	world.typed_at = 202U;
	TEST_CHECK(take(&line, 202U).taken);				/* not 10 clocks after the last one */
	athrill_uart_line_destroy(&line);

	new_world();
	fixed.typed_since = ATHRILL_UART_FIRST_START;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 50U);
	world.typed = "ab";
	world.typed_at = 51U;
	TEST_CHECK(take(&line, 52U).word == 'a');
	athrill_uart_line_listen(&line, FALSE, 53U);
	athrill_uart_line_listen(&line, TRUE, 54U);
	TEST_CHECK(!take(&line, 61U).taken && take(&line, 62U).word == 'b' && world.since == 50U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 65U);
	TEST_CHECK(!take(&line, 65U).taken && world.since == 65U);
	athrill_uart_line_destroy(&line);

	new_world();					/* a target without console_read */
	target.abi_minor = 24U;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.typed = "a";
	TEST_CHECK(!take(&line, 60U).taken);
	athrill_uart_line_destroy(&line);
}

static void write_file(const char *path, const char *mode, const char *text)
{
	FILE *output = fopen(path, mode);

	TEST_CHECK(output != NULL);
	fputs(text, output);
	fclose(output);
}

static void files(void)
{
	static const char path[] = "athrill_uart_common_input";
	AthrillUartLine line;
	AthrillUartRx rx = {0};
	AthrillUartTx tx = {0};

	write_file(path, "wb", "ab");
	new_world();					/* once */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.typed = "t";
	TEST_CHECK(take(&line, 0U).word == 'a' && !take(&line, 9U).taken);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 4U) == 6U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, FALSE, 4U) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(take(&line, 10U).word == 'b');
	write_file(path, "ab", "c");
	(void)take(&line, 20U);
	(void)take(&line, 30U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);	/* from the start again */
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 40U).word == 'a');
	athrill_uart_line_hold(&line, 70U);
	TEST_CHECK(!take(&line, 69U).taken && take(&line, 70U).word == 'b');
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a");
	new_world();					/* at the end the terminal goes on */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	world.typed = "t";
	TEST_CHECK(take(&line, 0U).word == 'a');
	uint64 now = 10U;
	while (!take(&line, now).taken) {
		TEST_CHECK(++now < 20U);
	}
	TEST_CHECK(*world.typed == '\0');
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a");
	new_world();					/* grows */
	fixed.input_file = ATHRILL_UART_GROWS;
	fixed.file_poll = 1000U;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(take(&line, 0U).word == 'a' && !take(&line, 10U).taken);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 10U) == 1000U);
	write_file(path, "ab", "b");
	TEST_CHECK(!take(&line, 1009U).taken);
	world.typed = "t";
	TEST_CHECK(take(&line, 1009U).word == 't');
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 1009U) == 10U);
	TEST_CHECK(!take(&line, 1010U).taken && take(&line, 1019U).word == 'b');
	athrill_uart_line_destroy(&line);

	write_file(path, "wb", "a\nb\n");
	new_world();					/* a line waits for the prompt */
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = "%3E ";
	fixed.typed_since = ATHRILL_UART_FIRST_START;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!take(&line, 10U).taken);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, '>', 20U, 10U);
	TEST_CHECK(!take(&line, 40U).taken);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, ' ', 50U, 10U);
	world.typed = "tk";
	athrill_uart_line_listen(&line, FALSE, 51U);
	athrill_uart_line_listen(&line, TRUE, 52U);
	TEST_CHECK(!take(&line, 59U).taken && *world.typed == 't');
	TEST_CHECK(take(&line, 60U).word == 'a');
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, '>', 65U, 10U);
	TEST_CHECK(take(&line, 70U).word == '\n');
	TEST_CHECK(!take(&line, 70U).taken && *world.typed == 'k');
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 70U) == 10U);
	world.refuse = TRUE;
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, ' ', 75U, 10U);
	TEST_CHECK(!take(&line, 80U).taken && take(&line, 85U).word == 'b');
	TEST_CHECK(take(&line, 95U).word == '\n' && !take(&line, 95U).taken);
	TEST_CHECK(take(&line, 105U).word == 't');
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, '>', 106U, 10U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, ' ', 107U, 10U);
	TEST_CHECK(!take(&line, 115U).taken && take(&line, 117U).word == 'k');
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 120U);
	world.typed = "xy";
	world.typed_at = 120U;
	TEST_CHECK(take(&line, 120U).word == 'x');
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, '>', 121U, 10U);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, ' ', 122U, 10U);
	TEST_CHECK(take(&line, 132U).word == 'a' && take(&line, 142U).word == '\n');
	TEST_CHECK(!take(&line, 142U).taken && *world.typed == '\0');
	athrill_uart_line_leave_terminal(&line);
	world.typed = "z";
	TEST_CHECK(!take(&line, 152U).taken && *world.typed == 'z');
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 142U) == ATHRILL_DEVICE_NO_EVENT);
	athrill_uart_line_show(&line, &fixed, ATHRILL_UART_WRITTEN, '!', 153U, 10U);
	TEST_CHECK(world.console[world.console_count - 1U] == '!');
	athrill_uart_line_destroy(&line);

	world.prompt = "%4";				/* a wrong code */
	TEST_CHECK(try_connect(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED) == 0);
	TEST_CHECK(athrill_uart_line_reset(&line) == -1);
	athrill_uart_line_destroy(&line);
	(void)remove(path);
	world.prompt = NULL;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED) == 0);
	TEST_CHECK(athrill_uart_line_reset(&line) == -1);
	athrill_uart_line_destroy(&line);
	fixed.input_file = ATHRILL_UART_GROWS;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_destroy(&line);
	world.bus = TRUE;				/* not asked for with a bus */
	fixed.input_file = ATHRILL_UART_ONCE;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	athrill_uart_line_destroy(&line);
}

/* A prompt as it is written: each code is told from one that differs in one digit */
static void prompts(void)
{
	static const char path[] = "athrill_uart_common_codes";
	static const uint8 bytes[] = { 0x01U, 0x09U, 0x0aU, 0x0fU, 0x10U, 0x90U, 0xa0U, 0xf0U, 0xbcU, 0x5eU, 'g' };
	static const char *const wrong[] = { "", "%", "%2", "a%", "%zz", "%2z", "%z2", "%/0", "%:0", "%@0", "%G0", "%0/", "%0:", "%0@", "%0G", "%0a" };
	enum { COUNT = sizeof(bytes) };
	char longest[65 + 1];
	AthrillUartLine line;

	write_file(path, "wb", "k");
	new_world();
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	world.prompt = "%01%09%0A%0F%10%90%A0%F0%BC%5Eg";
	for (uint32 other = 0U; other <= COUNT; other++) {
		world.console_count = 0U;
		start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
		athrill_uart_line_listen(&line, TRUE, 0U);
		for (uint32 i = 0U; i < COUNT; i++) {
			TEST_CHECK(!take(&line, 100U).taken);
			athrill_uart_line_written(&line, &fixed, i == other ? bytes[i] ^ 1U : bytes[i], 0U);
		}
		TEST_CHECK(take(&line, 100U).taken == (other == COUNT));
		athrill_uart_line_destroy(&line);
	}
	for (uint32 i = 0U; i < sizeof(wrong) / sizeof(wrong[0]); i++) {
		world.prompt = wrong[i];
		TEST_CHECK(try_connect(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED) == 0);
		TEST_CHECK(athrill_uart_line_reset(&line) == -1);
		athrill_uart_line_destroy(&line);
	}
	memset(longest, 'p', sizeof(longest));
	for (uint32 length = 64U; length <= 65U; length++) {		/* 64 characters at most */
		longest[length] = '\0';
		world.prompt = longest;
		world.console_count = 0U;
		TEST_CHECK(try_connect(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED) == 0);
		TEST_CHECK(athrill_uart_line_reset(&line) == (length == 64U ? 0 : -1));
		if (length == 64U) {
			athrill_uart_line_listen(&line, TRUE, 0U);
			for (uint32 i = 0U; i < 64U; i++) {
				TEST_CHECK(!take(&line, 100U).taken);
				athrill_uart_line_written(&line, &fixed, 'p', 0U);
			}
			TEST_CHECK(take(&line, 100U).word == 'k');
		}
		athrill_uart_line_destroy(&line);
		longest[length] = 'p';
	}
	(void)remove(path);
}

static void flow(void)
{
	AthrillUartLine line;

	new_world();
	world.chip = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_OPTIONAL);	/* a chip that knows no RTS and CTS */
	TEST_CHECK(athrill_uart_line_cts(&line));
	athrill_uart_line_rts(&line, TRUE);
	athrill_uart_line_destroy(&line);
	world.flow_chip = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_OPTIONAL);
	TEST_CHECK(world.flow != NULL && !world.flow->rts);
	world.rts_calls = 0;
	athrill_uart_line_rts(&line, TRUE);
	athrill_uart_line_rts(&line, TRUE);
	TEST_CHECK(world.rts_calls == 1 && world.flow->rts && athrill_uart_line_rts_level(&line));
	TEST_CHECK(athrill_uart_line_reset(&line) == 0 && world.rts_calls == 1 && athrill_uart_line_rts_level(&line));
	athrill_uart_line_rts(&line, FALSE);
	TEST_CHECK(world.rts_calls == 2 && !athrill_uart_line_rts_level(&line));
	athrill_uart_line_rts(&line, TRUE);
	athrill_uart_line_rts_reset(&line);
	TEST_CHECK(world.rts_calls == 3 && !athrill_uart_line_rts_level(&line));
	world.flow->set_cts(world.flow->controller, TRUE);
	TEST_CHECK(athrill_uart_line_cts(&line) && world.cts && world.cts_calls == 1);
	world.flow->set_cts(world.flow->controller, FALSE);
	TEST_CHECK(!athrill_uart_line_cts(&line) && !world.cts && world.cts_calls == 2);
	world.rts_calls = 0;
	world.flow = NULL;
	athrill_uart_line_destroy(&line);	/* the chip is gone already, so nothing is called */
	TEST_CHECK(world.flow == NULL && world.rts_calls == 0);
}

static const AthrillUartFormat chip_format = { 9600U, 8U, ATHRILL_UART_NO_PARITY, 2U, FALSE, 100U };

static void chip_in_turn(void)
{
	AthrillUartLine line;
	AthrillUartFormat format = chip_format;
	AthrillUartRx rx = {0};
	AthrillUartTx tx = {0};
	AthrillUartInput input;

	new_world();
	fixed.chip_sends = ATHRILL_UART_IN_TURN;
	world.chip = TRUE;
	world.flow_chip = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED);
	athrill_uart_line_format(&line, &format);
	TEST_CHECK(athrill_uart_line_baud(&line) == format.baud && world.flow->baud == format.baud);
	TEST_CHECK(world.chip_receive(world.chip_context, 'x') == 0 && !athrill_uart_line_arriving(&line));
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!athrill_uart_line_arrived(&line, 5000U).taken);		/* the receiver was off */
	world.now = 1000U;
	world.ticks = 0;
	TEST_CHECK(world.chip_receive(world.chip_context, 0xfeU) == 0 && world.ticks >= 1);
	TEST_CHECK(athrill_uart_line_arriving(&line) && world.got_count == 0U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, FALSE, FALSE, 1000U) == 100U);
	world.now = 1030U;
	TEST_CHECK(world.chip_receive(world.chip_context, 'b') == 0);
	TEST_CHECK(!athrill_uart_line_arrived(&line, 1099U).taken);
	input = athrill_uart_line_arrived(&line, 1100U);
	TEST_CHECK(input.taken && input.word == 0xfeU && input.at == 1100U);
	TEST_CHECK(athrill_uart_line_arriving(&line) && !athrill_uart_line_arrived(&line, 1199U).taken);
	format.clocks = 50U;				/* for those that begin later */
	athrill_uart_line_format(&line, &format);
	world.now = 1250U;				/* the end of 'b' is over and not taken yet */
	TEST_CHECK(world.chip_receive(world.chip_context, 'c') == 0);
	input = athrill_uart_line_arrived(&line, 1400U);
	TEST_CHECK(input.taken && input.word == 'b' && input.at == 1200U);
	input = athrill_uart_line_arrived(&line, 1400U);
	TEST_CHECK(input.taken && input.word == 'c' && input.at >= 1250U && input.at <= 1300U);
	TEST_CHECK(!athrill_uart_line_arrived(&line, 1400U).taken && !athrill_uart_line_arriving(&line));
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 1400U) == ATHRILL_DEVICE_NO_EVENT);

	world.now = 2000U;				/* one on the line and 1024 behind it, twice around */
	for (uint32 turn = 0U; turn < 2U; turn++) {
		for (uint32 i = 0U; i < 1025U; i++) {
			TEST_CHECK(world.chip_receive(world.chip_context, (uint8)(i * 7U)) == 0);
		}
		TEST_CHECK(world.chip_receive(world.chip_context, 1U) == -1);
		for (uint32 i = 0U; i < 1025U; i++) {
			input = athrill_uart_line_arrived(&line, UINT64_MAX - 1U);
			TEST_CHECK(input.taken && input.word == (uint8)(i * 7U) && input.at == world.now + (50U * (i + 1U)));
		}
		TEST_CHECK(!athrill_uart_line_arrived(&line, UINT64_MAX - 1U).taken);
		world.now += 100000U;
	}
	(void)world.chip_receive(world.chip_context, 1U);
	(void)world.chip_receive(world.chip_context, 2U);
	athrill_uart_line_listen(&line, FALSE, world.now);		/* also what is on its way */
	athrill_uart_line_listen(&line, TRUE, world.now);
	TEST_CHECK(!athrill_uart_line_arriving(&line) && !athrill_uart_line_arrived(&line, UINT64_MAX - 1U).taken);
	(void)world.chip_receive(world.chip_context, 3U);
	TEST_CHECK(athrill_uart_line_arrived(&line, UINT64_MAX - 1U).word == 3U);
	TEST_CHECK(!athrill_uart_line_arrived(&line, UINT64_MAX - 1U).taken);
	(void)world.chip_receive(world.chip_context, 1U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0 && !athrill_uart_line_arriving(&line));
	athrill_uart_line_destroy(&line);
}

static struct {
	uint64 values[1028];
	uint32 at;
	std_bool refused;
} kept;

static uint64 keep(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	uint32 size = type == ATHRILL_STATE_TYPE_U64 ? 8U : type == ATHRILL_STATE_TYPE_U32 ? 4U : 1U;
	uint64 *value = &kept.values[kept.at];

	TEST_CHECK(kept.at < 1028U);
	TEST_CHECK(!strcmp(name, kept.at < 3U ? ((const char *const[]){"arrival_end", "arrival", "waiting_count"})[kept.at] : "waiting"));
	kept.at++;
	if (*(AthrillStateMode *)context == ATHRILL_STATE_SAVE) {
		*value = 0U;
		memcpy(value, field, size);
	}
	kept.refused |= *value > most;
	return *value > most ? 0U : *value;
}

static void refuse(void *context, const char *reason)
{
	(void)context;
	TEST_CHECK(reason && *reason);
	kept.refused = TRUE;
}

static std_bool arrivals(AthrillUartLine *line, AthrillStateMode mode)
{
	AthrillStateIo io = { .abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = mode, .context = &mode,
		.value = keep, .refuse = refuse };

	kept.at = 0U;
	kept.refused = FALSE;
	athrill_uart_line_arrivals_state(line, &io);
	return !kept.refused;
}

/* All places, also when they go around the end of the ring. */
static void chip_in_turn_saved(void)
{
	AthrillUartLine line;

	new_world();
	fixed.chip_sends = ATHRILL_UART_IN_TURN;
	world.chip = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED);
	athrill_uart_line_format(&line, &chip_format);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(arrivals(&line, ATHRILL_STATE_SAVE) && kept.at == 3U && !kept.values[0] && !kept.values[1] && !kept.values[2]);
	kept.values[1] = 1U;
	TEST_CHECK(!arrivals(&line, ATHRILL_STATE_CHECK));		/* something, and nothing on the line */
	for (uint32 i = 0U; i < 700U; i++) {
		TEST_CHECK(world.chip_receive(world.chip_context, 0U) == 0);
	}
	while (athrill_uart_line_arrived(&line, UINT64_MAX - 1U).taken) {
	}
	for (uint32 i = 0U; i < 1025U; i++) {
		TEST_CHECK(world.chip_receive(world.chip_context, (uint8)((i * 7U) ^ (i >> 8))) == 0);
	}
	TEST_CHECK(arrivals(&line, ATHRILL_STATE_SAVE) && kept.at == 1027U && kept.values[2] == 1024U);
	kept.values[2] = 1025U;
	TEST_CHECK(!arrivals(&line, ATHRILL_STATE_CHECK));
	kept.values[2] = 1024U;
	kept.values[0] = 0U;
	TEST_CHECK(!arrivals(&line, ATHRILL_STATE_CHECK));
	kept.values[0] = world.now + 30U;				/* another end than it would have by itself */
	athrill_uart_line_listen(&line, FALSE, world.now);
	athrill_uart_line_listen(&line, TRUE, world.now);
	TEST_CHECK(arrivals(&line, ATHRILL_STATE_CHECK) && !athrill_uart_line_arriving(&line));
	TEST_CHECK(arrivals(&line, ATHRILL_STATE_LOAD));
	for (uint32 i = 0U; i < 1025U; i++) {
		AthrillUartInput input = athrill_uart_line_arrived(&line, UINT64_MAX - 1U);

		TEST_CHECK(input.taken && input.word == (uint8)((i * 7U) ^ (i >> 8)) && input.at == world.now + 30U + 100U * i);
	}
	TEST_CHECK(!athrill_uart_line_arrived(&line, UINT64_MAX - 1U).taken);
	athrill_uart_line_destroy(&line);
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	if (strcmp(name, "athrill,peer-line") != 0 || world.peer_line == NULL) {
		return -1;
	}
	*data = world.peer_line;
	*size = world.peer_cells * 4U;
	return 0;
}

static sint32 create_with(const uint32 *cells, uint32 count, std_bool sized)
{
	AthrillUartLine line = {0};
	const AthrillDeviceNodeOps node_ops = { .abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(node_ops),
		.get_property = sized ? get_property : NULL, .get_u32 = get_u32 };
	const AthrillDeviceNode node = { .path = "/uart", .ops = &node_ops };
	const AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	sint32 result;

	world.peer_line = cells;
	world.peer_cells = count;
	result = athrill_uart_line_create(&line, &fixed, &create);
	athrill_uart_line_destroy(&line);
	return result;
}

static void chip_with_a_line_of_its_own(void)
{
	static const uint32 good[] = { 420000U, 8U, 0U, 1U, 0U, 0U };
	static const uint32 bad[][5] = { { 0U, 8U, 0U, 1U, 0U }, { 9600U, 9U, 0U, 1U, 0U }, { 9600U, 6U, 0U, 1U, 0U },
		{ 9600U, 8U, 3U, 1U, 0U }, { 9600U, 8U, 0U, 3U, 0U }, { 9600U, 8U, 0U, 0U, 0U }, { 9600U, 8U, 0U, 1U, 2U } };
	static const AthrillUartFormat right = { 420000U, 8U, ATHRILL_UART_NO_PARITY, 2U, FALSE, 10U };
	AthrillUartFormat format;
	AthrillUartLine line;

	new_world();
	for (uint32 sized = 0U; sized < 2U; sized++) {
		TEST_CHECK(create_with(good, 5U, sized) == 0 && create_with(NULL, 0U, sized) == 0);
		TEST_CHECK(create_with(good, 4U, sized) == -1 && create_with(good, 6U, sized) == -1);
	}
	TEST_CHECK(create_with(good, 0U, TRUE) == -1);
	TEST_CHECK(create_with((const uint32[]){ 9600U, 7U, 2U, 2U, 1U }, 5U, TRUE) == 0);
	for (uint32 i = 0U; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(create_with(bad[i], 5U, TRUE) == -1);
	}
	new_world();
	world.peer_line = good;
	world.peer_cells = 5U;
	world.chip = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_REQUIRED);
	athrill_uart_line_listen(&line, TRUE, 0U);
	for (uint32 i = 0U; i < 10U; i++) {
		const std_bool arrives = i < 3U;
		const uint32 before = world.got_count;

		format = right;
		format.baud = i == 1U ? 407400U : i == 2U ? 432600U : i == 3U ? 407399U : i == 4U ? 432601U :
			i == 5U ? 0U : 420000U;
		format.data_bits = i == 6U ? 7U : 8U;
		format.parity = i == 7U ? ATHRILL_UART_EVEN : ATHRILL_UART_NO_PARITY;
		format.stop_half_bits = i == 8U ? 4U : 2U;
		format.inverted = i == 9U;
		athrill_uart_line_format(&line, &format);
		TEST_CHECK(world.chip_receive(world.chip_context, 'x') == 0);
		TEST_CHECK(world.got_count - before == (arrives ? 1U : 0U));
	}
	athrill_uart_line_destroy(&line);

	for (uint32 i = 0U; i < 12U; i++) {		/* without get_u32: the bytes of the Devicetree */
		const uint32 baud = 1U << (4U + 8U * (i / 3U) % 32U);
		const uint8 bytes[] = { (uint8)(baud >> 24), (uint8)(baud >> 16), (uint8)(baud >> 8), (uint8)baud,
			0, 0, 0, 8, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1 };
		const AthrillDeviceNodeOps node_ops = { .abi_major = ATHRILL_DEVICE_ABI_MAJOR,
			.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(node_ops), .get_property = get_property };
		const AthrillDeviceNode node = { .path = "/uart", .ops = &node_ops };
		const AthrillDeviceConnectArgs connect = { .resources = &resources, .context = &world };
		const AthrillUartEntries entries = { receive, cts };
		const AthrillUartPeers peers = { ATHRILL_UART_UNUSED, 0U, ATHRILL_UART_REQUIRED };

		new_world();
		fixed.needs_clock = ATHRILL_UART_UNUSED;
		world.chip = TRUE;
		world.peer_line = (const uint32 *)(const void *)bytes;
		world.peer_cells = 5U;
		TEST_CHECK(try_create(&line, &node, &target) == 0);
		TEST_CHECK(athrill_uart_line_connect(&line, &connect, &peers, &entries, &fixed) == 0);
		TEST_CHECK(athrill_uart_line_reset(&line) == 0);
		athrill_uart_line_listen(&line, TRUE, 0U);
		format = right;
		format.inverted = TRUE;
		format.baud = i % 3U == 0U ? baud : i % 3U == 1U ? baud / 2U : baud * 2U;
		athrill_uart_line_format(&line, &format);
		TEST_CHECK(world.chip_receive(world.chip_context, 'x') == 0 && world.got_count == (i % 3U == 0U));
		format.inverted = FALSE;
		athrill_uart_line_format(&line, &format);
		TEST_CHECK(world.chip_receive(world.chip_context, 'x') == 0 && world.got_count == (i % 3U == 0U));
		athrill_uart_line_destroy(&line);
	}

	new_world();
	world.chip = TRUE;
	world.two_chips = TRUE;
	TEST_CHECK(try_connect(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_OPTIONAL) == -1);
	athrill_uart_line_destroy(&line);
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_destroy(&line);
}

static void bus_began_before(void)
{
	AthrillUartLine line;
	AthrillDeviceBusFrame frame = {0};
	uint8 data = 'x';

	new_world();
	world.bus = TRUE;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	athrill_uart_line_format(&line, &chip_format);
	athrill_uart_line_listen(&line, TRUE, 50U);
	frame.data = &data;
	frame.size = 1U;
	frame.as.serial = (AthrillDeviceBusSerial){ .baud = 9600U, .data_bits = 8U, .stop_half_bits = 2U };
	world.frame_start = 49U;
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 0U);
	world.frame_start = 50U;
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 1U);
	world.frame_start = ATHRILL_DEVICE_NO_EVENT;
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 2U);
	resources.struct_size = offsetof(AthrillDeviceResourceOps, bus_frame_start);
	resources.abi_minor = 31U;
	world.frame_start = 0U;
	world.listener->received(world.bus_context, 70U, &frame);
	TEST_CHECK(world.got_count == 3U);
	resources.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	resources.struct_size = sizeof(resources);
	athrill_uart_line_destroy(&line);
}

static void debugger_in_turn(void)
{
	static const char path[] = "athrill_uart_common_typed";
	AthrillUartLine line;
	AthrillUartRx rx = {0};
	AthrillUartTx tx = {0};

	write_file(path, "wb", "f");
	new_world();
	fixed.typed = ATHRILL_UART_IN_TURN;
	fixed.input_file = ATHRILL_UART_ONCE;
	world.file = path;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	TEST_CHECK(world.console_receive(world.console_context, 'd') == 0);	/* before the receiver is on */
	TEST_CHECK(!take(&line, 0U).taken);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 0U) == 1U);
	world.typed = "t";
	AthrillUartInput input = take(&line, 3U);
	TEST_CHECK(input.taken && input.word == 'd' && input.at == 3U && world.got_count == 0U);
	TEST_CHECK(take(&line, 3U).word == 'f' && !take(&line, 12U).taken);
	world.ticks = 0;
	TEST_CHECK(world.console_receive(world.console_context, 'e') == 0 && world.ticks >= 1);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 3U) == 10U);
	TEST_CHECK(!take(&line, 12U).taken && take(&line, 13U).word == 'e');
	TEST_CHECK(!take(&line, 22U).taken && take(&line, 23U).word == 't');
	(void)remove(path);
	athrill_uart_line_destroy(&line);

	new_world();
	fixed.typed = ATHRILL_UART_IN_TURN;
	start(&line, ATHRILL_UART_REQUIRED, ATHRILL_UART_UNUSED);
	for (uint32 i = 0U; i < 1024U; i++) {
		TEST_CHECK(world.console_receive(world.console_context, (uint8)i) == 0);
	}
	TEST_CHECK(world.console_receive(world.console_context, 1U) == -1);
	athrill_uart_line_listen(&line, TRUE, 0U);
	athrill_uart_line_listen(&line, FALSE, 0U);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 0U) == 1U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, FALSE, 0U) == ATHRILL_DEVICE_NO_EVENT);
	for (uint32 i = 0U; i < 1024U; i++) {
		TEST_CHECK(take(&line, 10U * i).word == (uint8)i);
	}
	TEST_CHECK(!take(&line, 20000U).taken);
	(void)world.console_receive(world.console_context, 1U);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0);
	athrill_uart_line_listen(&line, TRUE, 0U);
	TEST_CHECK(!take(&line, 0U).taken);
	athrill_uart_line_destroy(&line);
}

/* ---- 6. What the machine is told ---- */

static void told(void)
{
	AthrillUartLine line;
	AthrillUartRx rx = {0};
	AthrillUartTx tx = {0};

	new_world();
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	TEST_CHECK(!world.irq);
	world.irq_calls = 0;
	athrill_uart_line_interrupt(&line, &fixed, FALSE);
	TEST_CHECK(world.irq_calls == 0);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	athrill_uart_line_interrupt(&line, &fixed, 6U);		/* the line is high already */
	TEST_CHECK(world.irq_calls == 1 && world.irq);
	athrill_uart_line_interrupt(&line, &fixed, FALSE);
	TEST_CHECK(world.irq_calls == 2 && !world.irq);
	athrill_uart_line_interrupt(&line, &fixed, TRUE);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0 && !world.irq);
	athrill_uart_line_dma(&line, &fixed, TRUE, FALSE);
	TEST_CHECK(world.dma_calls == 0);
	athrill_uart_line_dma(&line, &fixed, TRUE, TRUE);
	athrill_uart_line_dma(&line, &fixed, TRUE, TRUE);
	TEST_CHECK(world.dma_calls == 1 && world.dma_high && strcmp(world.dma_name, "rx") == 0);
	athrill_uart_line_dma(&line, &fixed, FALSE, TRUE);
	TEST_CHECK(world.dma_calls == 2 && strcmp(world.dma_name, "tx") == 0);
	athrill_uart_line_request_tick(&line);
	athrill_uart_line_end_batch(&line);
	TEST_CHECK(world.ticks >= 1 && world.batches == 1);
	TEST_CHECK(athrill_uart_line_cpu_rate(&line).hz == 1000000U && athrill_uart_line_own_hz(&line) == 48000000U);

	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 5U) == ATHRILL_DEVICE_NO_EVENT);
	tx.sending = TRUE;
	tx.ends_at = 30U;
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 5U) == 25U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, FALSE, TRUE, 5U) == ATHRILL_DEVICE_NO_EVENT);
	rx.waiting = TRUE;
	rx.timeout_at = 20U;
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 5U) == 15U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 20U) == 1U);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 500U) == 1U);
	athrill_uart_line_destroy(&line);

	new_world();
	fixed.interrupt = ATHRILL_UART_AGAIN_WHILE_HIGH;
	start(&line, ATHRILL_UART_UNUSED, ATHRILL_UART_UNUSED);
	TEST_CHECK(world.irq_calls == 0);
	athrill_uart_line_interrupt(&line, &fixed, 0U);
	athrill_uart_line_interrupt(&line, &fixed, 1U);
	athrill_uart_line_interrupt(&line, &fixed, 1U);
	TEST_CHECK(world.irq_calls == 2);
	rx.waiting = tx.sending = FALSE;
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 5U) == 1U);	/* until the handler ends */
	world.active = TRUE;
	athrill_uart_line_interrupt(&line, &fixed, 1U);
	TEST_CHECK(world.irq_calls == 2);
	athrill_uart_line_interrupt(&line, &fixed, 5U);		/* a new cause */
	TEST_CHECK(world.irq_calls == 3);
	athrill_uart_line_interrupt(&line, &fixed, 4U);
	TEST_CHECK(world.irq_calls == 3);
	athrill_uart_line_interrupt(&line, &fixed, 1U);		/* gone, and there again */
	TEST_CHECK(world.irq_calls == 4 && world.irq);
	athrill_uart_line_interrupt(&line, &fixed, 0U);
	TEST_CHECK(world.irq_calls == 4 && world.irq);
	TEST_CHECK(athrill_uart_next_event(&rx, &tx, &line, &fixed, TRUE, TRUE, 5U) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(athrill_uart_line_reset(&line) == 0 && world.irq_calls == 4);
	athrill_uart_line_interrupt(&line, &fixed, 1U);
	TEST_CHECK(world.irq_calls == 5);
	athrill_uart_line_destroy(&line);
}

/* What the DMA does with a request may ask again, in the same or the other direction. */
static struct {
	AthrillUartLine *line;
	char log[32];
	sint32 more;
	std_bool other;
} pulse;

static sint32 dma_pulsed(void *context, const char *name, std_bool high)
{
	TEST_CHECK(context == &world);
	(void)snprintf(pulse.log + strlen(pulse.log), sizeof(pulse.log) - strlen(pulse.log), "%c%c", name[0], high ? '+' : '-');
	if (high && pulse.more > 0) {
		const std_bool receives = name[0] == 'r';

		pulse.more--;
		athrill_uart_line_dma_pulse(pulse.line, &fixed, pulse.other ? !receives : receives);
		athrill_uart_line_dma_pulse(pulse.line, &fixed, pulse.other ? !receives : receives);
	}
	return 0;
}

static sint32 get_dmas(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	*data = "";
	*size = 0U;
	return strcmp(name, "dmas") == 0 ? 0 : -1;
}

static void pulses(void)
{
	static const struct {
		std_bool kind, node, can;
		sint32 more;
		std_bool other;
		const char *log;
	} cases[] = {
		{ TRUE, TRUE, TRUE, 0, FALSE, "r+r-t+t-" },
		{ TRUE, TRUE, TRUE, 1, FALSE, "r+r-r+r-t+t-" },		/* two at once are one more */
		{ TRUE, TRUE, TRUE, 1, TRUE, "r+t+t-t+t-r-t+t-" },
		{ FALSE, TRUE, TRUE, 0, FALSE, "" },
		{ TRUE, FALSE, TRUE, 0, FALSE, "" },
		{ TRUE, TRUE, FALSE, 0, FALSE, "" },
	};
	static const AthrillUartEntries entries = { receive, cts };
	const AthrillUartPeers peers = { ATHRILL_UART_UNUSED, 0U, ATHRILL_UART_UNUSED };

	for (unsigned i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
		const AthrillDeviceNodeOps ops = { .abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
			.struct_size = sizeof(ops), .get_property = cases[i].node ? get_dmas : NULL, .get_u32 = get_u32 };
		const AthrillDeviceNode node = { .path = "/uart", .ops = &ops };
		const AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
		const AthrillDeviceConnectArgs connect = { .resources = &resources, .context = &world };
		AthrillUartLine line = {0};

		new_world();
		fixed.dma = cases[i].kind;
		resources.dma_request = cases[i].can ? dma_pulsed : NULL;
		memset(&pulse, 0, sizeof(pulse));
		pulse.line = &line;
		TEST_CHECK(athrill_uart_line_create(&line, &fixed, &create) == 0);
		TEST_CHECK(athrill_uart_line_connect(&line, &connect, &peers, &entries, &fixed) == 0);
		TEST_CHECK(athrill_uart_line_reset(&line) == 0 && pulse.log[0] == '\0');
		pulse.more = cases[i].more;
		pulse.other = cases[i].other;
		athrill_uart_line_dma_pulse(&line, &fixed, TRUE);
		athrill_uart_line_dma_pulse(&line, &fixed, FALSE);
		TEST_CHECK(strcmp(pulse.log, cases[i].log) == 0);
		athrill_uart_line_destroy(&line);
	}
}

/* Nothing has come for a while. It does not matter whether the characters were read. */
static void quiet(void)
{
	AthrillUartQuiet line = {0};

	TEST_CHECK(!athrill_uart_quiet_over(&line, UINT64_MAX));
	TEST_CHECK(athrill_uart_quiet_next(&line, 7U, 100U) == 7U);
	TEST_CHECK(athrill_uart_quiet_next(&line, ATHRILL_DEVICE_NO_EVENT, 100U) == ATHRILL_DEVICE_NO_EVENT);

	athrill_uart_quiet_wait(&line, 100U, 20U);
	TEST_CHECK(athrill_uart_quiet_next(&line, ATHRILL_DEVICE_NO_EVENT, 105U) == 15U);
	TEST_CHECK(athrill_uart_quiet_next(&line, 7U, 105U) == 7U);
	TEST_CHECK(athrill_uart_quiet_next(&line, 7U, 115U) == 5U);
	TEST_CHECK(athrill_uart_quiet_next(&line, 7U, 120U) == 1U);	/* a late tick */
	TEST_CHECK(!athrill_uart_quiet_over(&line, 119U));
	athrill_uart_quiet_wait(&line, 119U, 20U);			/* another character */
	TEST_CHECK(!athrill_uart_quiet_over(&line, 138U));
	TEST_CHECK(athrill_uart_quiet_over(&line, 139U));
	TEST_CHECK(!athrill_uart_quiet_over(&line, 140U));		/* once */
	TEST_CHECK(athrill_uart_quiet_next(&line, 7U, 140U) == 7U);

	athrill_uart_quiet_wait(&line, 200U, 20U);
	athrill_uart_quiet_stop(&line);					/* the receiver is switched off */
	TEST_CHECK(!athrill_uart_quiet_over(&line, UINT64_MAX));
	athrill_uart_quiet_wait(&line, 200U, 20U);
	athrill_uart_quiet_wait(&line, 210U, 0U);			/* not any more */
	TEST_CHECK(!athrill_uart_quiet_over(&line, UINT64_MAX));
	athrill_uart_quiet_wait(&line, 10U, UINT64_MAX);		/* too far */
	TEST_CHECK(line.quiet_at == UINT64_MAX && !athrill_uart_quiet_over(&line, UINT64_MAX - 1U));
}

int main(void)
{
	new_world();
	times();
	quiet();
	receiving(ATHRILL_UART_FLAG);
	receiving(ATHRILL_UART_NEXT_CHARACTER);
	full();
	sending(ATHRILL_UART_APART);
	sending(ATHRILL_UART_IN_QUEUE);
	late();
	cleared();
	who_is_there();
	moments();
	written();
	who_can_type();
	from_outside();
	terminal();
	files();
	prompts();
	nine_bits();
	older_runtimes();
	missing();
	who_waits_for_whom();
	begins_again();
	names();
	chip_in_turn();
	chip_in_turn_saved();
	chip_with_a_line_of_its_own();
	bus_began_before();
	debugger_in_turn();
	flow();
	told();
	pulses();
	return 0;
}
