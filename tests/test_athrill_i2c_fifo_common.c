/* SPDX-License-Identifier: MIT */
/* The shared I2C master with a layout of its own, so that no address or bit of a real part can hide in the C. */
#include "athrill_i2c_fifo_impl.h"
#include "state_image.h"

enum {
	VERID = 0x7c, PARAM = 0x78, CR = 0x20, SR = 0x04, IER = 0x08, DER = 0x0c, CFGR0 = 0x24, CFGR1 = 0x10, CFGR2 = 0x14,
	CFGR3 = 0x18, DMR = 0x1c, CCR0 = 0x28, CCR1 = 0x2c, FCR = 0x30, FSR = 0x34, TDR = 0x38, RDR = 0x3c, HOLE = 0x40,
	MEN = 4, RST = 8, RTF = 1, RRF = 2, TDF = 16, RDF = 32, EPF = 1, SDF = 2, NDF = 4, FEF = 8, MBF = 64, BBF = 128,
	TDDE = 2, RDDE = 1, PRESCALE = 0x30, AUTOSTOP = 1, IGNACK = 2, MASK = 4, FILTSCL = 0xf0, CLKLO = 0xf, CLKHI = 0xf00,
	TXWATER = 0xf0, RXWATER = 0xf, TXCOUNT = 0x700, RXCOUNT = 7, RXEMPTY = 0x800, DEPTH = 3, BASE = 0x5000,
	SEND = 0, RECEIVE = 0x100, STOP = 0x200, DISCARD = 0x300, START = 0x400, START_NACK = 0x500,
	PERIOD = 21	/* clocks of the target, with the settings of begin() */
};

static const AthrillI2cLayout layout = {
	.window = 0x100, .minimum_region = 0x80, .depth = DEPTH, .verid = VERID, .param = PARAM, .cr = CR, .sr = SR, .ier = IER,
	.der = DER, .cfgr0 = CFGR0, .cfgr1 = CFGR1, .cfgr2 = CFGR2, .cfgr3 = CFGR3, .dmr = DMR, .ccr0 = CCR0, .ccr1 = CCR1,
	.fcr = FCR, .fsr = FSR, .tdr = TDR, .rdr = RDR, .men = MEN, .rst = RST, .rtf = RTF, .rrf = RRF, .tdf = TDF, .rdf = RDF,
	.epf = EPF, .sdf = SDF, .ndf = NDF, .fef = FEF, .mbf = MBF, .bbf = BBF, .tdde = TDDE, .rdde = RDDE, .prescale = PRESCALE,
	.autostop = AUTOSTOP, .ignack = IGNACK, .filtscl = FILTSCL, .clklo = CLKLO, .clkhi = CLKHI, .txwater = TXWATER,
	.rxwater = RXWATER, .txcount = TXCOUNT, .rxcount = RXCOUNT, .rxempty = RXEMPTY,
	.reset = {[VERID / 4] = 0x1234, [CCR1 / 4] = 5},
	.keep = {[CR / 4] = MEN | RST, [SR / 4] = EPF | SDF | NDF | FEF, [IER / 4] = 0xff, [DER / 4] = TDDE | RDDE,
		[CFGR1 / 4] = PRESCALE | AUTOSTOP | IGNACK, [CFGR2 / 4] = FILTSCL, [CCR0 / 4] = CLKLO | CLKHI, [CCR1 / 4] = 0xff,
		[FCR / 4] = TXWATER | RXWATER},
	.refuse = {[CFGR1 / 4] = MASK}
};

typedef struct {
	AthrillI2cFifo *b;
	uint64 now;
	char log[1024];
	std_bool times;		/* the log says when */
	std_bool dma, irq, handling, deaf, old_chip, no_line, start_again;
	uint32 wakes, raised, next_byte;
	uint16 give[8];		/* as a DMA: words for TDR, then to the reading side */
	uint32 gives, given, takes, taken;
	uint16 last;		/* a word for TDR before the last byte is taken */
	uint8 got[32];
} Host;

static Host host;

static void note(const char *what, uint32 value)
{
	size_t end = strlen(host.log);
	int n = host.times ? snprintf(host.log + end, sizeof(host.log) - end, "%llu", (unsigned long long)host.now) : 0;
	n += snprintf(host.log + end + (size_t)n, sizeof(host.log) - end - (size_t)n, what, value);
	TEST_CHECK(end + (size_t)n < sizeof(host.log) - 1U);
	strcat(host.log, " ");
}

static void said(const char *what)
{
	if (strcmp(host.log, what)) {
		fprintf(stderr, "want %s\ngot  %s\n", what, host.log);
	}
	TEST_CHECK(!strcmp(host.log, what));
	host.log[0] = 0;
}

static std_bool chip_start(void *instance, std_bool read)
{
	note(read ? "r%x" : "w%x", *(uint8 *)instance);
	return !host.deaf;
}

static void chip_write(void *instance, uint8 data) { (void)instance; note("=%x", data); }
static void chip_stop(void *instance) { note("p%x", *(uint8 *)instance); }

static uint8 chip_read(void *instance)
{
	(void)instance;
	note("?%x", host.next_byte);
	return (uint8)host.next_byte++;
}

static sint32 find(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	static uint8 addresses[2] = {0x21, 0x22};
	static const AthrillDeviceI2cPeripheralOps chip = {
		.struct_size = sizeof(chip), .start = chip_start, .write_byte = chip_write, .read_byte = chip_read, .stop = chip_stop
	};
	static const AthrillDeviceI2cPeripheralOps whole = {.struct_size = sizeof(whole)};
	(void)context;
	for (uint32 i = 0; i < 2U; i++) {
		if (addresses[i] == address) {
			*ops = host.old_chip ? &whole : &chip;
			*instance = &addresses[i];
			return 0;
		}
	}
	return -1;
}

static uint32 peek(uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!athrill_i2c_read(host.b, BASE + offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static sint32 poke(uint32 offset, uint32 value)
{
	return athrill_i2c_write(host.b, BASE + offset, 4, value);
}

/* As a DMA controller: writes, one narrow write that turns the request round, and then reads. */
static sint32 request(void *context, const char *name, std_bool high)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "rx-tx") && host.dma != high);
	host.dma = high;
	note(high ? "D" : "d", 0);
	if (!high && host.start_again) {
		host.start_again = FALSE;
		TEST_CHECK(!poke(CR, 0) && !poke(TDR, 7));
	}
	while (host.dma && host.given < host.gives) {
		TEST_CHECK(!athrill_i2c_write(host.b, BASE + TDR, 2, host.give[host.given++]));
		if (host.given == host.gives && host.takes) {
			TEST_CHECK(!athrill_i2c_write(host.b, BASE + DER, 1, RDDE));
		}
	}
	while (host.dma && host.given == host.gives && host.taken < host.takes) {
		uint64 value;
		if (host.taken + 1U == host.takes && host.last) {
			TEST_CHECK(!poke(TDR, host.last));
		}
		TEST_CHECK(!athrill_i2c_read(host.b, BASE + RDR, 1, &value));
		host.got[host.taken++] = (uint8)value;
	}
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	TEST_CHECK(line.value == 5U);
	host.irq = high;
	host.raised += high ? 1U : 0U;
	return 0;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	TEST_CHECK(line.value == 5U);
	return host.handling;
}

static uint64 now(void *context) { (void)context; return host.now; }
static uint64 frequency(void *context) { (void)context; return 300; }
static void wake(void *context) { (void)context; host.wakes++; }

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

static sint32 clock_of(void *context, const char *name, uint32 index, uint32 *value)
{
	TEST_CHECK(!strcmp(name, "clock-frequency") && !index);
	*value = *(uint32 *)context;
	return 0;
}

static AthrillI2cFifo *make(uint32 clock)
{
	static const AthrillDeviceNodeOps node_ops = {.get_reg = region, .get_u32 = clock_of};
	static const AthrillDeviceTargetOps target = {
		.irq_set = irq, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .dma_request = request, .request_tick = wake, .get_i2c_peripheral = find
	};
	AthrillDeviceNode node = {.ops = &node_ops, .context = &clock};
	AthrillDeviceCreateArgs create = {&target, NULL, &node};
	AthrillDeviceConnectArgs connect = {&resources, NULL};
	void *instance = NULL;
	if (athrill_i2c_create(&create, &instance, sizeof(AthrillI2cFifo), &layout)) {
		return NULL;
	}
	TEST_CHECK(!athrill_i2c_reset(instance));
	host.no_line = TRUE;
	TEST_CHECK(athrill_i2c_connect(instance, &connect) == -1);
	host.no_line = FALSE;
	TEST_CHECK(!athrill_i2c_connect(instance, &connect) && !athrill_i2c_reset(instance));
	return instance;
}

static uint64 tick(void)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!athrill_i2c_tick(host.b, host.now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

/* As a CPU that sleeps from event to event. */
static void run(void)
{
	for (uint64 next = tick(); next != ATHRILL_DEVICE_NO_EVENT && host.now < 100000U; next = tick()) {
		host.now += next;
	}
}

static void begin(uint32 settings)
{
	free(host.b);
	host = (Host){0};
	host.b = make(100);
	TEST_CHECK(!poke(CCR0, 0x102) && !poke(CFGR1, settings) && !poke(CR, MEN));
	host.times = TRUE;
}

static void controls(void)	/* Z01 A01 A02 W01 W02 W03 W04 W06 */
{
	uint64 value = 73;
	TEST_CHECK(!make(0));
	TEST_CHECK(peek(VERID) == 0x1234U && peek(CCR1) == 5U && !peek(HOLE) && !peek(0xfc) && !peek(TDR) && peek(RDR) == RXEMPTY);
	TEST_CHECK(!poke(VERID, 0) && peek(VERID) == 0x1234U && !poke(HOLE, 7) && !peek(HOLE) && !poke(0xfc, 7) && !peek(0xfc));
	TEST_CHECK(poke(CFGR1, AUTOSTOP | MASK) == -1 && !peek(CFGR1) && !poke(CFGR1, 0xffffff00U | IGNACK) && peek(CFGR1) == IGNACK);
	TEST_CHECK(!poke(TDR, 0x5ff) && peek(FSR) == 0x100U && poke(TDR, 0x600) == -1 && poke(TDR, 0xfe00) == -1 && peek(FSR) == 0x100U && peek(SR) == 0);
	TEST_CHECK(!poke(TDR, 0xfffff800U) && peek(FSR) == 0x200U && host.b->tx.words[1] == 0U);
	TEST_CHECK(!poke(CCR1, 77) && !poke(DER, TDDE | RDDE) && !host.dma && !poke(CR, RTF) && host.dma && !peek(CR));
	TEST_CHECK(!athrill_i2c_write(host.b, BASE + DER, 1, 0xff01) && peek(DER) == RDDE && !host.dma);
	TEST_CHECK(!athrill_i2c_write(host.b, BASE + DER, 2, 0xff02) && peek(DER) == TDDE && host.dma);
	TEST_CHECK(athrill_i2c_write(host.b, BASE + SR, 2, 0) == -1 && athrill_i2c_read(host.b, BASE + TDR + 1, 1, &value) == -1);
	TEST_CHECK(athrill_i2c_write(host.b, BASE + DER, 8, 0) == -1 && athrill_i2c_read(host.b, BASE + CR, 1, &value) == -1);
	TEST_CHECK(athrill_i2c_read(host.b, BASE + 0x100, 4, &value) == -1 && athrill_i2c_read(host.b, BASE - 4, 4, &value) == -1);
	TEST_CHECK(athrill_i2c_read(host.b, BASE, 4, NULL) == -1 && value == 73U);
	TEST_CHECK(!poke(CR, MEN | RST) && peek(CR) == (MEN | RST) && peek(CCR1) == 5U && !peek(CFGR1) && !peek(DER) && !host.dma);
	TEST_CHECK(!poke(CCR1, 9) && peek(CCR1) == 5U && !poke(CFGR1, MASK) && !poke(TDR, START) && peek(SR) == TDF);
	TEST_CHECK(!poke(CR, 0) && !peek(CR) && !peek(FSR));
}

static void full(void)		/* W05 C02, the order, and RTF */
{
	TEST_CHECK(!poke(FCR, 0x12) && peek(SR) == TDF && !poke(TDR, 1) && peek(SR) == TDF && !poke(TDR, 2) && !peek(SR));
	TEST_CHECK(!poke(TDR, 3) && !poke(TDR, 4) && peek(FSR) == 0x300U && !poke(CR, RTF) && !peek(FSR) && peek(SR) == TDF);
	TEST_CHECK(!poke(TDR, STOP) && !poke(TDR, 0x77) && !poke(CR, MEN) && peek(SR) == (TDF | FEF) && !peek(FSR));
	host.log[0] = 0;
}

static void write_and_read(void)	/* N01 N02 O01 I01: a register of a chip, with a START in the middle */
{
	begin(0);
	TEST_CHECK(!poke(IER, SDF) && !poke(TDR, START | 0x42) && peek(SR) == (TDF | MBF | BBF) && !poke(TDR, 0x99) &&
		!poke(TDR, START | 0x43) && !poke(TDR, RECEIVE | 1) && host.wakes == 1U && !host.irq);
	run();
	said("210w21 399=99 609r21 798?0 987?1 ");
	TEST_CHECK(peek(SR) == (TDF | RDF | EPF | MBF | BBF) && peek(FSR) == 2U && !poke(SR, EPF) && !poke(TDR, STOP));
	TEST_CHECK(!host.irq && tick() == PERIOD);
	host.now += PERIOD;
	TEST_CHECK(tick() == 1U && host.irq && host.raised == 2U && peek(SR) == (TDF | RDF | EPF | SDF));
	said("1008p21 ");
	host.handling = TRUE;
	TEST_CHECK(tick() == 1U && host.raised == 2U && !poke(SR, SDF) && !host.irq && tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!peek(RDR) && peek(RDR) == 1U && peek(RDR) == RXEMPTY);
}

/* As the driver does it: commands by DMA, then the same request for what comes back. */
static void with_dma(std_bool late)
{
	static const uint16 words[] = {START | 0x42, 0x10, START | 0x43, RECEIVE | 4};
	begin(AUTOSTOP | IGNACK);
	host.times = !late;
	host.gives = 4;
	host.takes = 5;
	memcpy(host.give, words, sizeof(words));
	TEST_CHECK(!poke(DER, TDDE));
	if (late) {
		host.now = 90000;
		(void)peek(SR);
		said("D d w21 D d =10 D d r21 ?0 D d ?1 D d ?2 D d ?3 D d ?4 D d p21 ");
	} else {
		run();
		said("0D 0d 210w21 210D 210d 399=10 399D 399d 609r21 798?0 798D 798d 987?1 987D 987d 1176?2 1176D 1176d 1365?3 1365D 1365d "
		     "1554?4 1554D 1554d 1575p21 ");
	}
	TEST_CHECK(host.taken == 5U && !memcmp(host.got, "\0\1\2\3\4", 5) && peek(SR) == (TDF | EPF | SDF));
}

static void no_answer(void)	/* C04 U2 U3: nobody there, a chip that refuses, and one that takes no single bytes */
{
	for (uint32 way = 0; way < 4U; way++) {
		begin(way == 3U ? IGNACK : 0);
		host.times = FALSE;
		host.deaf = way == 1U || way == 3U;
		host.old_chip = way == 2U;
		TEST_CHECK(!poke(TDR, START | (way ? 0x42 : 0x50)) && !poke(TDR, 7) && !poke(TDR, RECEIVE));
		run();
		said(host.deaf ? "w21 " : "");
		if (way == 3U) {
			TEST_CHECK(peek(SR) == (TDF | RDF | NDF | MBF | BBF) && peek(RDR) == 0xffU);
			continue;
		}
		TEST_CHECK(peek(SR) == (NDF | EPF | SDF) && peek(FSR) == 0x200U && host.now == 11U * PERIOD);
		host.deaf = host.old_chip = FALSE;
		TEST_CHECK(!poke(SR, NDF) && peek(SR) == (EPF | SDF | FEF) && peek(FSR) == 0x100U);
	}
	begin(0);
	TEST_CHECK(!poke(TDR, START_NACK | 0x50) && !poke(TDR, START_NACK | 0x44));
	run();
	said("420w22 441p22 ");
	TEST_CHECK(peek(SR) == (TDF | NDF | EPF | SDF));
}

static void turned_round(void)	/* U10, another chip without a STOP, and bytes that are thrown away */
{
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x42) && !poke(TDR, START | 0x45) && !poke(TDR, DISCARD | 1) && !poke(TDR, RECEIVE));
	run();
	said("210w21 420p21 420r22 609?0 798?1 987?2 ");
	TEST_CHECK(peek(RDR) == 2U && peek(SR) == (TDF | EPF | MBF | BBF) && !poke(TDR, 1));
	run();
	said("1197p22 ");
	TEST_CHECK(peek(SR) == (TDF | EPF | SDF | NDF));
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x42) && !poke(TDR, RECEIVE));
	run();
	TEST_CHECK(peek(RDR) == 0xffU && peek(SR) == (TDF | MBF | BBF));
}

static void waiting(void)	/* a full `rx` stops the wires, RRF and the water marks */
{
	begin(0);
	TEST_CHECK(!poke(FCR, 2) && !poke(TDR, START | 0x43) && !poke(TDR, RECEIVE | 7));
	run();
	TEST_CHECK(peek(FSR) == 3U && (peek(SR) & RDF) && !peek(RDR) && !(peek(SR) & RDF) && tick() == 9U * PERIOD);
	host.now += 9U * PERIOD;
	TEST_CHECK(peek(FSR) == 3U && peek(SR) & RDF && !poke(CR, MEN | RRF) && !peek(FSR));
	run();
	TEST_CHECK(peek(FSR) == 3U && peek(RDR) == 4U && peek(RDR) == 5U);
	run();
	TEST_CHECK(peek(RDR) == 6U && peek(RDR) == 7U && peek(RDR) == RXEMPTY);
}

static void cut(void)		/* U5 U6 and a reset in the middle */
{
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x42) && !poke(TDR, 1) && !poke(CR, 0));
	run();
	said("210w21 ");
	TEST_CHECK(peek(FSR) == 0x100U && !poke(CR, MEN));
	run();
	said("399=1 ");
	TEST_CHECK(!poke(TDR, 2) && !poke(CR, RST) && !peek(FSR));
	said("399p21 ");
	TEST_CHECK(peek(SR) == TDF && tick() == ATHRILL_DEVICE_NO_EVENT);
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x42) && !poke(DER, TDDE) && !poke(IER, TDF) && host.irq);
	run();
	host.log[0] = 0;
	TEST_CHECK(!athrill_i2c_reset(host.b) && !host.irq && !host.dma && !peek(CR));
	said("100000p21 100000d ");
}

static void periods(void)	/* N02 */
{
	static const uint32 rows[][4] = {	/* CCR0, CFGR1, CFGR2, clocks of an address */
		{0x102, 0, 0, 210}, {0x103, 0, 0, 240}, {0x202, 0, 0, 240}, {0x102, 0, 0x10, 240}, {0x102, 0x10, 0x10, 360},
		{0x102, 0x20, 0x30, 720}
	};
	for (uint32 i = 0; i < 6U; i++) {
		begin(rows[i][1]);
		TEST_CHECK(!poke(CCR0, rows[i][0]) && !poke(CFGR2, rows[i][2]) && !poke(TDR, START));
		TEST_CHECK(tick() == rows[i][3]);
	}
	free(host.b);
	host = (Host){0};
	host.b = make(7);	/* 20 x 300 / 7 clocks are not whole */
	TEST_CHECK(!poke(CR, MEN) && !poke(CCR0, 0) && !poke(TDR, START));
	TEST_CHECK(tick() == 1715U);
}

static void reading(uint32 bytes)	/* one byte is there, and the next on its way */
{
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x43) && !poke(TDR, RECEIVE | (bytes - 1U)));
	host.now = 19U * PERIOD;
	(void)tick();
	TEST_CHECK(peek(FSR) == 1U);
	host.log[0] = 0;
}

static void told_last(void)	/* W01: who is told of a reset finds all of it done, and what it writes then stays */
{
	AthrillI2cFifo *before = host.b;
	host.b = make(100);
	TEST_CHECK(!poke(DER, TDDE) && host.dma);
	host.start_again = TRUE;
	TEST_CHECK(!poke(CR, RST | RTF | RRF) && !host.dma && !host.start_again);
	TEST_CHECK(!peek(CR) && peek(FSR) == 0x100U);
	free(host.b);
	host.b = before;
}

static void left_over(void)	/* what a STOP, a reset, RST and an error leave behind */
{
	reading(5);
	TEST_CHECK(!poke(CR, MEN) && peek(FSR) == 1U && !athrill_i2c_reset(host.b));
	said("399p21 ");
	TEST_CHECK(!peek(FSR) && !poke(CR, MEN) && tick() == ATHRILL_DEVICE_NO_EVENT && !athrill_i2c_reset(host.b));
	said("");
	TEST_CHECK(!poke(CCR0, 0x102) && !poke(CR, MEN) && !poke(TDR, START | 0x42) && !poke(TDR, STOP));
	run();
	said("609w21 630p21 ");
	TEST_CHECK(!athrill_i2c_reset(host.b));
	said("");
	reading(5);
	TEST_CHECK(!poke(CR, MEN | RST) && !poke(CR, MEN) && !peek(FSR) && peek(SR) == TDF);
	reading(5);
	TEST_CHECK(!poke(TDR, START | 0x50) && !poke(SR, 0));
	host.b->regs[SR / 4] |= FEF;
	run();
	said("588?1 609p21 ");
	TEST_CHECK(!poke(SR, FEF | EPF | SDF) && tick() == 10U * PERIOD);
}

static void in_time(void)	/* A03 T01 I01 */
{
	reading(2);
	TEST_CHECK(!poke(DER, RDDE) && host.dma);
	host.now += 9U * PERIOD + 5U;
	TEST_CHECK(!poke(CFGR1, AUTOSTOP) && peek(FSR) == 2U && tick() == PERIOD);	/* a write looks first what is over */
	begin(AUTOSTOP);
	host.takes = 1;
	host.last = START | 0x44;
	TEST_CHECK(!poke(DER, RDDE) && !poke(TDR, START | 0x43) && !poke(TDR, RECEIVE));
	host.now = 10U * PERIOD;
	TEST_CHECK(tick() == 9U * PERIOD);
	host.now += 9U * PERIOD;
	TEST_CHECK(tick() == 1U && tick() == 10U * PERIOD);	/* the DMA had its turn, and was before the STOP */
	said("210r21 399?0 399D 399d ");
	begin(0);
	TEST_CHECK(!poke(DER, RDDE) && !poke(TDR, START | 0x43) && !poke(TDR, RECEIVE) && host.wakes == 1U);
	host.now = 19U * PERIOD;
	TEST_CHECK(tick() == 1U && tick() == ATHRILL_DEVICE_NO_EVENT && host.dma && host.wakes == 2U);
	TEST_CHECK(!poke(IER, RDF) && host.irq && host.wakes == 3U && !poke(IER, 0) && host.wakes == 3U);
}

static std_bool pass(StateImage *image, AthrillStateMode mode)
{
	AthrillStateIo io = state_image_io(image, mode);
	uint32 told = host.wakes + host.raised;
	size_t length = strlen(host.log);
	athrill_i2c_state_arrays(host.b, &io);
	if (mode == ATHRILL_STATE_LOAD) {
		athrill_i2c_loaded(host.b);
	}
	TEST_CHECK(told == host.wakes + host.raised && length == strlen(host.log));
	return !image->refused;
}

/* Cut at each clock, and go on with another one that was made new. */
static void saved(void)		/* B01 */
{
	static char whole[1024];
	for (uint64 at = 0; at <= 9U * PERIOD * 8U; at += at ? PERIOD : 1U) {
		StateImage image = {0};
		begin(0);
		host.times = FALSE;
		TEST_CHECK(!poke(IER, RDF) && !poke(DER, RDDE) && !poke(TDR, START | 0x42) && !poke(TDR, 0x99) &&
			!poke(TDR, START | 0x43) && !poke(TDR, RECEIVE | 2));
		host.dma = FALSE;
		if (at) {
			for (host.now = at; host.b->due <= at && host.b->step;) {
				(void)tick();
			}
			TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE));
			free(host.b);
			std_bool dma = host.dma, high = host.irq;
			host.dma = host.irq = FALSE;
			host.b = make(100);
			host.dma = dma;
			host.irq = high;
			TEST_CHECK(pass(&image, ATHRILL_STATE_LOAD));
		}
		host.handling = TRUE;
		while (tick() != ATHRILL_DEVICE_NO_EVENT && host.now < 2000U) {
			host.now += host.b->step ? host.b->due - host.now : 2000U;
		}
		TEST_CHECK(peek(FSR) == 3U && !peek(RDR) && peek(RDR) == 1U && peek(RDR) == 2U && !host.irq && !host.dma);
		TEST_CHECK(!poke(TDR, STOP));
		host.now += PERIOD;
		TEST_CHECK(peek(SR) == (TDF | EPF | SDF));
		if (!at) {
			strcpy(whole, host.log);
			TEST_CHECK(strstr(whole, "w21 =99 r21 ?0 D ?1 ?2 d p21 "));
		}
		said(whole);
	}
}

static void refused(void)	/* C05 */
{
	StateImage image = {0};
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x43) && !poke(TDR, RECEIVE | 7));
	host.now = 10U * PERIOD;
	(void)tick();
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE));
	uint32 step = state_image_find(&image, "step", 0), left = state_image_find(&image, "left", 0);
	TEST_CHECK(image.words[step] == ATHRILL_I2C_RECEIVE && image.words[left] == 8U && pass(&image, ATHRILL_STATE_CHECK));
	static const struct { const char *name; uint64 value; std_bool ok; } rows[] = {
		{"left", 256, TRUE}, {"left", 257, FALSE}, {"step", ATHRILL_I2C_STOP, FALSE}, {"step", ATHRILL_I2C_STEPS, FALSE},
		{"address", 0x7f, TRUE}, {"address", 0x80, FALSE}, {"due", UINT64_MAX, TRUE}, {"discard", 2, FALSE},
		{"tx.count", DEPTH + 1, FALSE}, {"rx.count", DEPTH + 1, FALSE}, {"regs[n]", 0x10, FALSE}
	};
	for (uint32 i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
		StateImage changed = image;
		changed.words[state_image_find(&image, rows[i].name, 0)] = rows[i].value;
		TEST_CHECK(pass(&changed, ATHRILL_STATE_CHECK) == rows[i].ok);
	}
	image.words[step + 5U] = image.words[step + 4U] = 0;	/* not started */
	TEST_CHECK(!strcmp(image.names[step + 4U], "started") && !pass(&image, ATHRILL_STATE_CHECK));
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x43) && !poke(TDR, RECEIVE | 7));
	run();
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE) && image.words[state_image_find(&image, "rx.count", 0)] == DEPTH);
	step = state_image_find(&image, "step", 0);
	memmove(&image.words[step + 2U], &image.words[step + 1U], 8U * sizeof(uint64));
	image.words[step] = ATHRILL_I2C_RECEIVE;
	TEST_CHECK(!pass(&image, ATHRILL_STATE_CHECK));
	image.words[step + 3U] = TRUE;
	TEST_CHECK(pass(&image, ATHRILL_STATE_CHECK));
	image.words[step + 2U] = 0;
	memmove(&image.words[step + 3U], &image.words[step + 4U], 4U * sizeof(uint64));
	TEST_CHECK(!pass(&image, ATHRILL_STATE_CHECK));
}

static void over_another(void)	/* an image does not mix with what was there */
{
	StateImage quiet = {0}, image = {0};
	begin(0);
	TEST_CHECK(pass(&quiet, ATHRILL_STATE_SAVE));
	quiet.words[state_image_find(&quiet, "step", 0)] = ATHRILL_I2C_SEND;
	memmove(&quiet.words[quiet.cursor], &quiet.words[quiet.cursor - 2U], 2U * sizeof(uint64));
	TEST_CHECK(!pass(&quiet, ATHRILL_STATE_CHECK) && pass(&quiet, ATHRILL_STATE_SAVE));
	reading(3);
	TEST_CHECK(!poke(IER, RDF) && !poke(DER, RDDE) && host.irq);
	host.log[0] = 0;
	TEST_CHECK(pass(&quiet, ATHRILL_STATE_LOAD) && tick() == ATHRILL_DEVICE_NO_EVENT && !athrill_i2c_reset(host.b));
	said("");
	reading(3);
	host.now += 9U * PERIOD;
	StateImage address = {0};
	begin(0);
	TEST_CHECK(!poke(TDR, START | 0x42) && pass(&address, ATHRILL_STATE_SAVE));
	uint32 word = state_image_find(&address, "word", 0);
	for (uint32 command = 0; command < 6U; command++) {
		address.words[word] = command << 8;
		TEST_CHECK(pass(&address, ATHRILL_STATE_CHECK) == (command >= 4U));
	}
	reading(3);
	host.now += 9U * PERIOD;
	TEST_CHECK(peek(FSR) == 2U && pass(&image, ATHRILL_STATE_SAVE) && !peek(RDR));
	TEST_CHECK(pass(&image, ATHRILL_STATE_LOAD) && !peek(RDR) && peek(RDR) == 1U && peek(RDR) == RXEMPTY);
}

int main(void)
{
	host.b = make(100);
	controls();
	full();
	write_and_read();
	with_dma(FALSE);
	with_dma(TRUE);
	no_answer();
	turned_round();
	waiting();
	cut();
	periods();
	told_last();
	left_over();
	in_time();
	saved();
	refused();
	over_another();
	free(host.b);
	return 0;
}
