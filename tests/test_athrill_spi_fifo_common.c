/* SPDX-License-Identifier: MIT */
/* The shared SPI master with a layout of its own, so that no address or bit of a real part can hide in the C. */
#include "athrill_spi_fifo_impl.h"
#include "test_check.h"

enum {
	VERID = 0x7c, PARAM = 0x78, CR = 0x20, SR = 0x04, IER = 0x08, DER = 0x0c, CFGR0 = 0x24, CFGR1 = 0x10, DMR0 = 0x14,
	DMR1 = 0x18, CCR = 0x1c, FCR = 0x28, FSR = 0x2c, TCR = 0x30, TDR = 0x34, RSR = 0x38, RDR = 0x3c, HOLE = 0x40,
	MEN = 4, RST = 8, RTF = 1, RRF = 2, TDF = 16, RDF = 32, WCF = 1, FCF = 2, TCF = 4, MBF = 64, TDDE = 2, RDDE = 1,
	MASTER = 32, TXWATER = 0xf0, RXWATER = 0xf, TXCOUNT = 0x1f00, RXCOUNT = 0x1f, FRAMESZ = 0xff00, SOF = 2, RXEMPTY = 1,
	POLARITY = 1, MASK = 2, CPOL = 1, DEPTH = 5, BASE = 0x5000
};

static const AthrillSpiLayout layout = {
	.window = 0x100, .minimum_region = 0x80, .depth = DEPTH, .verid = VERID, .param = PARAM, .cr = CR, .sr = SR, .ier = IER,
	.der = DER, .cfgr0 = CFGR0, .cfgr1 = CFGR1, .dmr0 = DMR0, .dmr1 = DMR1, .ccr = CCR, .fcr = FCR, .fsr = FSR, .tcr = TCR,
	.tdr = TDR, .rsr = RSR, .rdr = RDR, .men = MEN, .rst = RST, .rtf = RTF, .rrf = RRF, .tdf = TDF, .rdf = RDF, .wcf = WCF,
	.fcf = FCF, .tcf = TCF, .mbf = MBF, .tdde = TDDE, .rdde = RDDE, .master = MASTER, .txwater = TXWATER, .rxwater = RXWATER,
	.txcount = TXCOUNT, .rxcount = RXCOUNT, .framesz = FRAMESZ, .sof = SOF, .rxempty = RXEMPTY,
	.reset = {[VERID / 4] = 0x1234, [TCR / 4] = 0x1f00},
	.keep = {[CR / 4] = MEN | RST, [SR / 4] = WCF | FCF | TCF, [IER / 4] = 0xff, [DER / 4] = TDDE | RDDE,
		[CFGR1 / 4] = MASTER | POLARITY, [CCR / 4] = UINT32_MAX, [FCR / 4] = TXWATER | RXWATER, [TCR / 4] = FRAMESZ | CPOL},
	.refuse = {[CFGR1 / 4] = MASK, [TCR / 4] = MASK}
};

typedef struct {
	AthrillSpiFifo *s;
	uint8 out[64];
	uint32 sent, ticks, raised, connects, selected;
	std_bool rx, tx, irq, handling;
	char told[32];
	uint32 tells, take, give;
	std_bool no_line, no_chips;
} Host;

static Host host;

/* The chips of this test: each byte goes back turned over. */
uint8 spi_bus_exchange_at(SpiBus *bus, uint8 mosi, uint64 now)
{
	TEST_CHECK(bus == &host.s->bus && now == 99U && host.sent < sizeof(host.out));
	host.out[host.sent++] = mosi;
	return (uint8)~mosi;
}

sint32 spi_bus_connect(SpiBus *bus, const AthrillDeviceConnectArgs *args)
{
	TEST_CHECK(bus && args);
	host.connects++;
	return host.no_chips ? -1 : 0;
}

void spi_bus_destroy(SpiBus *bus) { (void)bus; host.connects--; }
void spi_bus_reset(SpiBus *bus) { (void)bus; host.selected = 0; }
void spi_bus_state(SpiBus *bus, const AthrillStateIo *io) { (void)bus; (void)io; }
void spi_bus_loaded(SpiBus *bus) { (void)bus; host.selected = 2; }

static uint32 peek(uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!athrill_spi_read(host.s, BASE + offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static sint32 poke(uint32 offset, uint32 value)
{
	return athrill_spi_write(host.s, BASE + offset, 4, value);
}

static void note(char what)
{
	if (host.tells < sizeof(host.told) - 1U) {
		host.told[host.tells++] = what;
	}
}

/* As a DMA controller that moves a word inside the call. */
static sint32 request(void *context, const char *name, std_bool high)
{
	(void)context;
	if (!strcmp(name, "rx")) {
		TEST_CHECK(host.rx != high);
		host.rx = high;
		note(high ? 'R' : 'r');
		if (high && host.take) {
			host.take--;
			(void)peek(RDR);
		}
	} else {
		TEST_CHECK(!strcmp(name, "tx") && host.tx != high);
		host.tx = high;
		note(high ? 'T' : 't');
		if (high && host.give) {
			host.give--;
			TEST_CHECK(!poke(TDR, 0x40));
		}
	}
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	TEST_CHECK(line.value == 5U);
	host.irq = high;
	host.raised += high ? 1U : 0U;
	note(high ? 'I' : 'i');
	return 0;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	TEST_CHECK(line.value == 5U);
	return host.handling;
}

static uint64 now(void *context) { (void)context; return 99; }
static void wake(void *context) { (void)context; host.ticks++; }

static sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && !n);
	line->value = 5;
	return host.no_line ? -1 : 0;
}

static sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	(void)context;
	*base = BASE;
	*size = 0x80;
	return n ? -1 : 0;
}

static void start(void)
{
	static const AthrillDeviceNodeOps node_ops = {.get_reg = region};
	static const AthrillDeviceNode node = {.ops = &node_ops};
	static const AthrillDeviceTargetOps target = {.irq_set = irq, .irq_is_active = active, .time_now = now};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .dma_request = request, .request_tick = wake
	};
	AthrillDeviceCreateArgs create = {&target, NULL, &node};
	AthrillDeviceConnectArgs connect = {&resources, NULL};
	void *instance;
	host = (Host){0};
	TEST_CHECK(!athrill_spi_create(&create, &instance, sizeof(AthrillSpiFifo), &layout));
	host.s = instance;
	TEST_CHECK(!athrill_spi_reset(host.s));
	host.no_line = TRUE;
	TEST_CHECK(athrill_spi_connect(host.s, &connect) == -1);
	host.no_line = FALSE;
	host.no_chips = TRUE;
	TEST_CHECK(athrill_spi_connect(host.s, &connect) == -1);
	host.no_chips = FALSE;
	TEST_CHECK(!athrill_spi_connect(host.s, &connect) && !athrill_spi_reset(host.s));
	host.connects = 1;
}

static void stop(void)
{
	athrill_spi_destroy(host.s);
	TEST_CHECK(!host.connects);
}

static void master(uint32 bits)
{
	TEST_CHECK(!poke(CFGR1, MASTER) && !poke(TCR, (bits - 1U) << 8) && !poke(CR, MEN));
}

static void controls(void)	/* Z01 A02 W01 W02 W04 */
{
	TEST_CHECK(peek(VERID) == 0x1234U && peek(TCR) == 0x1f00U && !peek(HOLE) && !peek(0xfc));
	TEST_CHECK(!poke(VERID, 0) && peek(VERID) == 0x1234U && !poke(HOLE, 7) && !peek(HOLE) && !poke(0xfc, 7) && !peek(0xfc));
	TEST_CHECK(poke(CR, MEN) == -1 && !peek(CR));
	TEST_CHECK(poke(CFGR1, MASTER | MASK) == -1 && !peek(CFGR1));
	master(8);
	TEST_CHECK(poke(CFGR1, POLARITY) == -1 && peek(CFGR1) == MASTER && !poke(CFGR1, MASTER | POLARITY));
	TEST_CHECK(!poke(CCR, 77) && !poke(DER, TDDE) && host.tx);
	TEST_CHECK(!poke(CR, MEN | RST) && peek(CR) == (MEN | RST) && !peek(CCR) && !peek(CFGR1) && !peek(DER) && !host.tx);
	TEST_CHECK(peek(TCR) == 0x1f00U && !poke(CCR, 5) && !peek(CCR) && !poke(TCR, MASK) && !poke(TDR, 1));
	TEST_CHECK(peek(SR) == TDF && !peek(FSR) && !host.sent && poke(CR, MEN) == -1 && !poke(CR, 0));
	TEST_CHECK(!poke(TCR, 0xf00 | CPOL) && peek(TCR) == (0xf00U | CPOL) && poke(TCR, MASK) == -1);
	for (uint32 size = 0; size < 256U; size++) {
		TEST_CHECK(poke(TCR, size << 8) == (size < 32U && size % 8U == 7U ? 0 : -1));
	}
}

static void exchange(void)	/* W03 W06 E01 R01 A01 */
{
	uint64 value;
	TEST_CHECK(!poke(TDR, 0x99) && !host.sent && peek(SR) == 0 && !poke(CR, RTF) && peek(SR) == TDF);
	TEST_CHECK(peek(RSR) == RXEMPTY && !peek(RDR));
	TEST_CHECK(!poke(CFGR1, MASTER) && !poke(CR, MEN));
	TEST_CHECK(!poke(TDR, 0x01020304) && host.sent == 4U && !memcmp(host.out, "\1\2\3\4", 4));
	TEST_CHECK(peek(SR) == (TDF | RDF | WCF | FCF | TCF) && peek(RSR) == SOF && peek(FSR) == 1U);
	TEST_CHECK(!poke(SR, WCF) && peek(SR) == (TDF | RDF | FCF | TCF) && !poke(SR, FCF | TCF) && peek(SR) == (TDF | RDF));
	TEST_CHECK(peek(RDR) == 0xfefdfcfbU && peek(SR) == TDF);
	TEST_CHECK(!poke(TCR, 0xf00) && !poke(TDR, 0xaaaa1122) && host.sent == 6U && peek(RDR) == 0xeeddU);
	TEST_CHECK(!poke(TCR, 0x1700) && !athrill_spi_write(host.s, BASE + TDR, 2, 0x777755aaU) && host.sent == 9U);
	TEST_CHECK(!memcmp(host.out + 6, "\0\x55\xaa", 3));
	TEST_CHECK(!athrill_spi_read(host.s, BASE + RDR, 2, &value) && value == 0xaa55U && peek(RSR) == RXEMPTY);
	TEST_CHECK(!athrill_spi_write(host.s, BASE + TDR, 1, 0x77aaU) && host.sent == 12U && host.out[10] == 0U);
	TEST_CHECK(!athrill_spi_read(host.s, BASE + RDR, 1, &value) && value == 0x55U && peek(RSR) == RXEMPTY);
	TEST_CHECK(athrill_spi_write(host.s, BASE + SR, 2, 0) == -1 && athrill_spi_read(host.s, BASE + TDR + 1, 1, &value) == -1);
	TEST_CHECK(athrill_spi_read(host.s, BASE + 0x100, 4, &value) == -1 && athrill_spi_read(host.s, BASE - 4, 4, &value) == -1);
}

static void waiting(void)	/* S01 W05 W06 C02, and RTF RRF with words in both */
{
	master(8);
	TEST_CHECK(!poke(FCR, 0x10 | 4));
	for (uint32 n = 0; n < DEPTH; n++) {
		TEST_CHECK(!(peek(SR) & RDF) && !poke(TDR, n));
	}
	TEST_CHECK((peek(SR) & (TDF | RDF | MBF)) == (TDF | RDF) && !poke(SR, TCF | WCF | FCF));
	TEST_CHECK(!poke(TDR, 0x10) && peek(SR) == (TDF | RDF | MBF) && !poke(TCR, 0xf00 | CPOL));
	TEST_CHECK(peek(SR) == (RDF | MBF) && peek(TCR) == 0x700U && !poke(TDR, 0x2021) && !poke(TCR, 0x700) && !poke(TDR, 0x30));
	TEST_CHECK(peek(FSR) == (5U << 8 | 5U) && !poke(TDR, 0x66) && !poke(TCR, 0x1f00) && peek(FSR) == (5U << 8 | 5U));
	TEST_CHECK(host.sent == 5U && peek(RDR) == 0xffU && host.sent == 6U && peek(TCR) == (0xf00U | CPOL));
	TEST_CHECK((peek(SR) & (WCF | TCF)) == WCF && peek(FSR) == (3U << 8 | 5U));
	TEST_CHECK(peek(RDR) == 0xfeU && host.sent == 8U && peek(TCR) == 0x700U);
	TEST_CHECK(!(peek(SR) & TCF) && peek(RDR) == 0xfdU && host.sent == 9U && (peek(SR) & TCF));
	TEST_CHECK(peek(RDR) == 0xfcU && peek(RDR) == 0xfbU && peek(RDR) == 0xefU && peek(RDR) == 0xdfdeU && peek(RDR) == 0xcfU);
	TEST_CHECK(!memcmp(host.out + 5, "\x10\x20\x21\x30", 4) && peek(RSR) == RXEMPTY);
	for (uint32 n = 0; n < DEPTH + 2U; n++) {
		TEST_CHECK(!poke(TDR, n));
	}
	TEST_CHECK(!poke(CR, 0) && !(peek(SR) & MBF) && peek(RDR) == 0xffU && peek(FSR) == (2U << 8 | 4U));
	TEST_CHECK(!poke(CR, MEN) && peek(FSR) == (1U << 8 | 5U));
	TEST_CHECK(!poke(CR, MEN | RTF) && peek(CR) == MEN && peek(FSR) == 5U && !poke(CR, MEN | RRF) && !peek(FSR));
	for (uint32 n = 0; n < DEPTH + 2U; n++) {
		TEST_CHECK(!poke(TDR, n));
	}
	TEST_CHECK(!poke(CR, MEN | RRF) && peek(FSR) == 2U);
	TEST_CHECK(!poke(TCR, 0xf00) && peek(TCR) == 0xf00U);
	/* A command at the end of the line, with room for more words. */
	TEST_CHECK(!poke(CR, RTF | RRF) && !poke(TDR, 0x0102) && !poke(TCR, 0x700));
	for (uint32 n = 2; n < DEPTH; n++) {
		TEST_CHECK(peek(FSR) == n << 8 && !poke(TCR, 0x700));
	}
	TEST_CHECK(peek(FSR) == DEPTH << 8 && !poke(TCR, 0x1f00) && peek(TCR) == 0xf00U && !poke(CR, MEN));
	TEST_CHECK(peek(TCR) == 0x700U && peek(FSR) == 1U && peek(RDR) == 0xfefdU);
	/* A software reset with words in both. */
	for (uint32 n = 0; n < DEPTH + 2U; n++) {
		TEST_CHECK(!poke(TDR, n));
	}
	TEST_CHECK(!poke(CR, RST) && !peek(FSR) && !poke(CR, 0) && !peek(FSR));
}

static uint64 tick(void)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!athrill_spi_tick(host.s, 0, &result));
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void telling(void)	/* C03 T01 I01 */
{
	master(8);
	TEST_CHECK(!poke(DER, TDDE | RDDE) && !poke(IER, RDF) && !strcmp(host.told, "T") && !host.ticks);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!poke(TDR, 1) && !strcmp(host.told, "TRI") && host.ticks == 1U);
	TEST_CHECK(tick() == 1U && host.raised == 2U);
	host.handling = TRUE;
	TEST_CHECK(tick() == 1U && host.raised == 2U);
	TEST_CHECK(peek(RDR) == 0xfeU && !strcmp(host.told, "TRIIri") && tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!peek(RDR) && host.tells == 6U);
	TEST_CHECK(!poke(TDR, 1) && !athrill_spi_reset(host.s) && !host.rx && !host.tx && !host.irq);
	/* A controller that moves words inside the call. All of them pass, and the levels are right at the end. */
	master(8);
	host.take = 9;
	host.give = 1;
	TEST_CHECK(!poke(DER, TDDE | RDDE) && host.tx && !host.rx && !host.give && host.take == 8U && !peek(FSR));
	TEST_CHECK(!poke(TDR, 3) && !host.rx && host.take == 7U && !peek(FSR));
}

static void restored(void)	/* B01: the levels of C03 are known again, and nobody is told */
{
	for (uint32 n = 0; n < 8U; n++) {
		uint32 der = (n & 1U ? TDDE : 0U) | (n & 2U ? RDDE : 0U);
		master(8);
		TEST_CHECK(!poke(TDR, 1) && !poke(DER, der) && !poke(IER, n & 4U ? RDF : 0));
		host.s->tx_told = !host.tx;
		host.s->rx_told = !host.rx;
		host.s->irq_told = !host.irq;
		host.s->tx.head = host.s->rx.head = 1;
		uint32 tells = host.tells;
		athrill_spi_loaded(host.s);
		TEST_CHECK(host.s->tx_told == host.tx && host.s->rx_told == host.rx && host.s->irq_told == host.irq);
		TEST_CHECK(host.tx == (n & 1U) && host.rx == ((n & 2U) >> 1) && host.irq == ((n & 4U) >> 2));
		TEST_CHECK(!host.s->tx.head && !host.s->rx.head && host.tells == tells && host.selected == 2U);
		TEST_CHECK(!athrill_spi_reset(host.s) && !host.selected && !peek(CR) && !peek(FSR));
	}
}

static void refused(void)	/* what the node or the target does not have */
{
	static const AthrillDeviceNodeOps node_ops = {.get_reg = region};
	static const AthrillDeviceNode node = {.ops = &node_ops};
	static const AthrillDeviceTargetOps target = {.irq_set = irq, .irq_is_active = active, .time_now = now};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .dma_request = request, .request_tick = wake
	};
	AthrillSpiLayout deep = layout;
	AthrillDeviceCreateArgs create = {NULL, NULL, &node};
	void *instance;
	TEST_CHECK(athrill_spi_create(&create, &instance, sizeof(AthrillSpiFifo), &layout) == -1);
	create.target_ops = &target;
	deep.depth = ATHRILL_SPI_DEPTH + 1U;
	TEST_CHECK(athrill_spi_create(&create, &instance, sizeof(AthrillSpiFifo), &deep) == -1);
	for (uint32 n = 0; n < 5U; n++) {
		AthrillDeviceTargetOps ops = target;
		AthrillDeviceResourceOps has = resources;
		AthrillDeviceConnectArgs connect = {&has, NULL};
		if (n == 0U) {
			ops.time_now = NULL;
		} else if (n == 1U) {
			ops.irq_set = NULL;
		} else if (n == 2U) {
			ops.irq_is_active = NULL;
		} else if (n == 3U) {
			has.dma_request = NULL;
		} else {
			has.request_tick = NULL;
		}
		create.target_ops = &ops;
		TEST_CHECK(!athrill_spi_create(&create, &instance, sizeof(AthrillSpiFifo), &layout));
		TEST_CHECK(athrill_spi_connect(instance, &connect) == -1);
		host.connects++;
		athrill_spi_destroy(instance);
	}
}

int main(void)
{
	void (*const tests[])(void) = {controls, exchange, waiting, telling, restored, refused};
	for (uint32 i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
		start();
		tests[i]();
		stop();
	}
	return 0;
}
