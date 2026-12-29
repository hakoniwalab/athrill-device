/* SPDX-License-Identifier: MIT */
/*
 * A whole Pixhawk 4 board, twice: one runtime ticks every model every time,
 * the other only as their contracts ask (docs/design/tick-skip.md). Both get
 * the same random driving of the IMUs, the magnetometer, the SD card, the GPS
 * receiver and the watchdog through their registers. Every value read, every
 * interrupt with its time and every tick's result must be the same.
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <stdint.h>
#include <string.h>
#include <unistd.h>

#define SPI1	0x40013000U
#define GPIOF	0x40021400U
#define GPIOG	0x40021800U
#define I2C3	0x40005c00U
#define SDMMC1	0x40012c00U
#define IWDG	0x40003000U
#define USART1	0x40011000U
#define EXTI	0x40013c00U
#define SYSCFG	0x40013800U

#define CPU_HZ		216000000U
#define WINDOWS		256U
#define EVENTS		65536U
#define CARD_BYTES	(1024U * 1024U)
#define SCRIPTS		48U
#define STEPS		400U

typedef struct {
	uint64 address;
	uint64 size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

typedef struct {
	uint64 time;
	uint32 line;
	uint32 asserted;
} IrqEvent;

typedef struct {
	Window windows[WINDOWS];
	uint32 window_count;
	uint64 now;
	std_bool active[256];
	IrqEvent irq[EVENTS];
	uint32 irq_count;
	uint32 end_batches;
	char card[256];
	AthrillDeviceRuntime *runtime;
	AthrillDeviceTickResult tick;
} Target;

static Target every, skipping;
static uint64 now;
static uint64 random_state;
static uint32 script, step;
static uint32 seen_lines[256];
static uint32 sd_reads;

static void mismatch(const char *what)
{
	fprintf(stderr, "tick-skip-board mismatch: %s; script=%u step=%u\n", what, script, step);
	exit(EXIT_FAILURE);
}

static uint32 random_u32(void)
{
	random_state ^= random_state >> 12;
	random_state ^= random_state << 25;
	random_state ^= random_state >> 27;
	return (uint32)((random_state * UINT64_C(2685821657736338717)) >> 32);
}

/* ---- the target ---- */

static sint32 mmio_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	Target *t = context;
	if (t->window_count >= WINDOWS) {
		return -1;
	}
	t->windows[t->window_count] = (Window){ address, size, ops, instance };
	token->value = ++t->window_count;
	return 0;
}

static void mmio_unregister(void *context, AthrillDeviceMmioToken token)
{
	(void)context;
	(void)token;
}

static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)context;
	if (spec->cell_count == 0U) {
		return -1;
	}
	line->value = spec->cells[0];
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	Target *t = context;
	if (t->irq_count >= EVENTS) {
		return -1;
	}
	t->irq[t->irq_count++] = (IrqEvent){ t->now, (uint32)line.value, asserted };
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	return ((Target *)context)->active[line.value & 255U];
}

static uint64 time_now(void *context)
{
	return ((Target *)context)->now;
}

static uint64 time_frequency_hz(void *context)
{
	(void)context;
	return CPU_HZ;
}

static sint32 dma_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceDmaChannel *channel)
{
	(void)context;
	channel->value = spec->cells[0];
	return 0;
}

static sint32 dma_request(void *context, AthrillDeviceDmaChannel channel, std_bool asserted)
{
	(void)context;
	(void)channel;
	(void)asserted;
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	(void)context;
	(void)address;
	memset(data, 0, size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	(void)context;
	(void)address;
	(void)data;
	(void)size;
	return 0;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	if (strcmp(key, "DEVICE_CONFIG_STM32_SDCARD_IMAGE") == 0) {
		*value = ((Target *)context)->card;
		return 0;
	}
	return -1;
}

static sint32 console_write(void *context, uint32 channel, uint8 data)
{
	(void)context;
	(void)channel;
	(void)data;
	return 0;
}

static void end_batch(void *context)
{
	((Target *)context)->end_batches++;
}

static const AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps),
	.mmio_register = mmio_register,
	.mmio_unregister = mmio_unregister,
	.irq_resolve = irq_resolve,
	.irq_set = irq_set,
	.irq_is_active = irq_is_active,
	.time_now = time_now,
	.time_frequency_hz = time_frequency_hz,
	.dma_resolve = dma_resolve,
	.dma_request = dma_request,
	.memory_read = memory_read,
	.memory_write = memory_write,
	.host_value = host_value,
	.console_write = console_write,
	.end_batch = end_batch,
};

static void make_card(Target *t, const char *name)
{
	static uint8 block[CARD_BYTES];
	FILE *file;
	uint32 i;
	for (i = 0U; i < CARD_BYTES; i++) {
		block[i] = (uint8)(i * 7U + (i >> 9));
	}
	(void)snprintf(t->card, sizeof(t->card), TEST_TMP_DIR "/athrill-tick-skip-board-%ld-%s.img", (long)getpid(), name);
	file = fopen(t->card, "wb");
	TEST_CHECK(file != NULL && fwrite(block, 1U, CARD_BYTES, file) == CARD_BYTES);
	TEST_CHECK(fclose(file) == 0);
}

static void build(Target *t, const char *name, std_bool skip)
{
	AthrillDeviceHostValue opt_in = { ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1" };
	/* the CPU's own, as the STM32 target says */
	static const char *const own[] = { "arm,cortex-m7", "arm,v7m-nvic", "arm,armv7m-systick",
		"arm,armv7m-mpu", "arm,armv7m-dwt", "arm,dtcm" };
	AthrillDeviceBuildOptions options;
	make_card(t, name);
	memset(&options, 0, sizeof(options));
	options.dtb_path = PIXHAWK4_DTB;
	options.maximum_dtb_size = 1024U * 1024U;
	options.target_compatibles = own;
	options.target_compatible_count = sizeof(own) / sizeof(own[0]);
	options.host_values = &opt_in;
	options.host_value_count = skip ? 1U : 0U;
	TEST_CHECK(athrill_device_build(&options, &target_ops, t, &t->runtime) == 0);
}

/* ---- the same to both ---- */

static uint32 access_one(Target *t, uint32 address, uint32 size, std_bool write, uint32 value)
{
	uint32 i;
	for (i = 0U; i < t->window_count; i++) {
		const Window *w = &t->windows[i];
		if (address >= w->address && address < w->address + w->size) {
			uint64 result = 0U;
			sint32 rc = write ? w->ops->write(w->instance, address, size, value)
				: w->ops->read(w->instance, address, size, &result);
			if (rc != 0) {
				mismatch("register access refused");
			}
			return (uint32)result;
		}
	}
	mismatch("no register there");
	return 0U;
}

static void compare(void)
{
	if (every.irq_count != skipping.irq_count ||
	    memcmp(every.irq, skipping.irq, every.irq_count * sizeof(every.irq[0])) != 0) {
		mismatch("interrupts or their times");
	}
	if (every.end_batches != skipping.end_batches) {
		mismatch("batch ends");
	}
}

static void wr(uint32 address, uint32 value)
{
	(void)access_one(&every, address, 4U, TRUE, value);
	(void)access_one(&skipping, address, 4U, TRUE, value);
}

static void wr8(uint32 address, uint32 value)
{
	(void)access_one(&every, address, 1U, TRUE, value);
	(void)access_one(&skipping, address, 1U, TRUE, value);
}

static uint32 rd_size(uint32 address, uint32 size)
{
	uint32 a = access_one(&every, address, size, FALSE, 0U);
	if (a != access_one(&skipping, address, size, FALSE, 0U)) {
		mismatch("a register's value");
	}
	return a;
}

static uint32 rd(uint32 address)
{
	return rd_size(address, 4U);
}

static void tick_at(uint64 time)
{
	now = time;
	every.now = time;
	skipping.now = time;
	if (athrill_device_tick(every.runtime, time, &every.tick) != 0 ||
	    athrill_device_tick(skipping.runtime, time, &skipping.tick) != 0) {
		mismatch("tick failed");
	}
	if (every.tick.next_event_interval != skipping.tick.next_event_interval) {
		mismatch("the next event");
	}
	if (every.tick.can_skip != skipping.tick.can_skip) {
		mismatch("can_skip");
	}
	compare();
}

/* a short while passes, or up to (often exactly) the next event */
static void pass(uint32 r)
{
	uint64 next = every.tick.next_event_interval;
	uint64 clocks = 1U + (r % 4000U);
	if ((r & 0x70000000U) != 0U && next != ATHRILL_DEVICE_NO_EVENT && next != 0U && next < CPU_HZ) {
		clocks = next + ((r >> 26) & 1U);
	}
	tick_at(now + clocks);
}

/* ---- drivers ---- */

typedef enum { ICM20689, BMI055_GYRO, BMI055_ACCEL } SpiChip;

static uint8 spi_byte(uint32 value)
{
	wr8(SPI1 + 0x0cU, value);
	return (uint8)rd_size(SPI1 + 0x0cU, 1U);
}

static void spi_select(SpiChip chip, std_bool selected)
{
	uint32 bit = (chip == ICM20689) ? 2U : (chip == BMI055_GYRO) ? 4U : 10U;
	wr(((chip == BMI055_ACCEL) ? GPIOG : GPIOF) + 0x18U, selected ? (1U << (bit + 16U)) : (1U << bit));
}

static void spi_write(SpiChip chip, uint8 address, uint8 value)
{
	spi_select(chip, TRUE);
	(void)spi_byte(address);
	(void)spi_byte(value);
	spi_select(chip, FALSE);
}

static void spi_read(SpiChip chip, uint8 address, uint32 count)
{
	spi_select(chip, TRUE);
	(void)spi_byte(0x80U | address);
	while (count-- != 0U) {
		(void)spi_byte(0U);
	}
	spi_select(chip, FALSE);
}

static void imu(uint32 r)
{
	static const uint8 icm[][2] = {
		{ 0x6b, 0x01 }, { 0x6b, 0x41 }, { 0x6b, 0x80 }, { 0x38, 0x01 }, { 0x38, 0x01 }, { 0x38, 0x00 },
		{ 0x37, 0x80 }, { 0x37, 0x00 }, { 0x19, 0x00 }, { 0x19, 0x07 }, { 0x1a, 0x00 }, { 0x1a, 0x03 },
		{ 0x1b, 0x18 }, { 0x1d, 0x08 }, { 0x23, 0x78 }, { 0x23, 0x00 }, { 0x6a, 0x40 }, { 0x6a, 0x44 }
	};
	static const uint8 gyro[][2] = {
		{ 0x15, 0x40 }, { 0x15, 0x00 }, { 0x18, 0x04 }, { 0x1e, 0x80 }, { 0x3d, 0x00 }, { 0x3d, 0x08 },
		{ 0x3e, 0x40 }, { 0x3e, 0x80 }, { 0x3e, 0x00 }, { 0x10, 0x00 }, { 0x10, 0x05 }, { 0x13, 0x80 }, { 0x14, 0xb6 }
	};
	static const uint8 accel[][2] = {
		{ 0x17, 0x40 }, { 0x17, 0x00 }, { 0x1a, 0x02 }, { 0x30, 0x00 }, { 0x30, 0x04 }, { 0x3e, 0x40 },
		{ 0x3e, 0x80 }, { 0x3e, 0x00 }, { 0x10, 0x0f }, { 0x10, 0x0a }, { 0x13, 0x80 }, { 0x14, 0xb6 }
	};
	uint32 i = r >> 8;
	switch (r % 6U) {
	case 0U: i %= sizeof(icm) / 2U; spi_write(ICM20689, icm[i][0], icm[i][1]); break;
	case 1U: i %= sizeof(gyro) / 2U; spi_write(BMI055_GYRO, gyro[i][0], gyro[i][1]); break;
	case 2U: i %= sizeof(accel) / 2U; spi_write(BMI055_ACCEL, accel[i][0], accel[i][1]); break;
	case 3U: spi_read(ICM20689, (i & 1U) ? 0x74U : 0x72U, 2U + (i % 12U)); break;
	case 4U: spi_read(BMI055_GYRO, (i & 1U) ? 0x3fU : 0x0eU, 1U + (i % 6U)); break;
	default: spi_read(BMI055_ACCEL, (i & 1U) ? 0x3fU : 0x0eU, 1U + (i % 6U)); break;
	}
}

/* The IST8310 at 0x0e, one register access at a time, its event interrupt enabled or not. */
static void magnetometer(uint32 r)
{
	switch (r % 8U) {
	case 0U: wr(I2C3 + 0x00U, 1U | ((r >> 8) & 0xfeU)); break;	/* PE and random interrupt enables */
	case 1U: wr(I2C3 + 0x04U, (0x0eU << 1) | (1U << 16) | (1U << 13)); break;	/* write 1 byte */
	case 2U: wr(I2C3 + 0x28U, (r & 0x100U) ? 0x0aU : 0x00U); break;
	case 3U: wr(I2C3 + 0x04U, (0x0eU << 1) | (1U << 10) | ((1U + ((r >> 8) % 6U)) << 16) | (1U << 13)); break;
	case 4U: (void)rd(I2C3 + 0x24U); break;
	case 5U: (void)rd(I2C3 + 0x18U); break;
	case 6U: wr(I2C3 + 0x1cU, 0x3f38U); break;
	default: wr(I2C3 + 0x04U, (0x0eU << 1) | (1U << 14)); break;	/* STOP */
	}
}

static void sd_command(uint32 index, uint32 argument, uint32 response)
{
	wr(SDMMC1 + 0x38U, 0x004005ffU);
	wr(SDMMC1 + 0x08U, argument);
	wr(SDMMC1 + 0x0cU, index | (response << 6) | (1U << 10));
}

static void sd_start(void)
{
	uint32 rca;
	wr(SDMMC1 + 0x00U, 3U);
	wr(SDMMC1 + 0x04U, 1U << 8);
	sd_command(0U, 0U, 0U);
	sd_command(8U, 0x1aaU, 1U);
	sd_command(55U, 0U, 1U);
	sd_command(41U, 0x40100000U, 1U);
	sd_command(2U, 0U, 3U);
	sd_command(3U, 0U, 1U);
	rca = rd(SDMMC1 + 0x14U) & 0xffff0000U;
	sd_command(7U, rca, 1U);
}

/* A block read or written through the FIFO register, by pieces; random interrupt masks. */
static void sd_card(uint32 r)
{
	uint32 i;
	switch (r % 8U) {
	case 0U:
	case 1U:
		wr(SDMMC1 + 0x24U, 0xffffffffU);
		wr(SDMMC1 + 0x28U, 512U);
		wr(SDMMC1 + 0x2cU, (9U << 4) | (1U << 1) | 1U);
		sd_command(17U, (r >> 8) % 1024U, 1U);
		break;
	case 2U:
		wr(SDMMC1 + 0x28U, 512U);
		sd_command(24U, (r >> 8) % 1024U, 1U);
		wr(SDMMC1 + 0x2cU, (9U << 4) | 1U);
		for (i = 0U; i < 128U; i++) {
			wr(SDMMC1 + 0x80U, r + i);
		}
		break;
	case 3U:
	case 4U:
		for (i = 0U; i < 40U; i++) {
			if ((rd(SDMMC1 + 0x34U) & (1U << 21)) != 0U) {
				(void)rd(SDMMC1 + 0x80U);
				sd_reads++;
			}
		}
		break;
	case 5U: wr(SDMMC1 + 0x3cU, (r >> 8) & 0x2085feU); break;
	case 6U: wr(SDMMC1 + 0x38U, 0x004005ffU); break;
	default:
		if ((r & 0xf00U) == 0U) {
			wr(SDMMC1 + 0x2cU, 0U);	/* give the transfer up */
		}
		break;
	}
}

/* A UBX frame to the receiver, a character per frame time. */
static void gps(uint32 r)
{
	uint8 frame[6U + 6U + 2U] = { 0xb5, 0x62, 0x06, 0, 0, 0 };
	uint32 length, i;
	uint8 a = 0U, b = 0U;
	if ((r & 3U) != 0U) {
		frame[3] = 0x01;	/* CFG-MSG: NAV-PVT or NAV-DOP on or off */
		length = 3U;
		frame[6] = 0x01;
		frame[7] = (r & 0x100U) ? 0x07 : 0x04;
		frame[8] = (uint8)((r >> 9) & 1U);
	} else {
		static const uint32 period[] = { 1U, 2U, 5U, 0U };
		frame[3] = 0x08;	/* CFG-RATE */
		length = 6U;
		frame[6] = (uint8)period[(r >> 8) & 3U];
		frame[8] = 1U;
	}
	frame[4] = (uint8)length;
	for (i = 2U; i < 6U + length; i++) {
		a = (uint8)(a + frame[i]);
		b = (uint8)(b + a);
	}
	frame[6U + length] = a;
	frame[7U + length] = b;
	for (i = 0U; i < 8U + length; i++) {
		wr(USART1 + 0x28U, frame[i]);
		tick_at(now + 6000U);
	}
}

static void watchdog(uint32 r)
{
	switch (r % 4U) {
	case 0U: wr(IWDG, (r & 0x100U) ? 0xccccU : 0xaaaaU); break;
	case 1U: wr(IWDG, 0x5555U); wr(IWDG + 0x04U, (r >> 8) & 1U); break;
	case 2U: wr(IWDG, 0x5555U); wr(IWDG + 0x08U, 1U + ((r >> 8) & 31U)); break;
	default: (void)rd(IWDG + 0x0cU); break;
	}
}

static void restart(void)
{
	uint32 i;
	for (i = 0U; i < 2U; i++) {
		Target *t = (i == 0U) ? &every : &skipping;
		t->irq_count = 0U;
		t->end_batches = 0U;
		t->now = 0U;
		memset(t->active, 0, sizeof(t->active));
		TEST_CHECK(athrill_device_reset(t->runtime) == 0);
	}
	tick_at(0U);
	spi_select(ICM20689, FALSE);			/* the chip selects: high, then outputs */
	spi_select(BMI055_GYRO, FALSE);
	spi_select(BMI055_ACCEL, FALSE);
	wr(GPIOF, (1U << 4) | (1U << 8));
	wr(GPIOG, 1U << 20);
	wr(SPI1, (1U << 6) | (1U << 2) | (3U << 8));	/* enabled, master, software NSS */
	wr(SPI1 + 0x04U, (7U << 8) | (1U << 12));	/* 8 bits */
	wr(SYSCFG + 0x0cU, 1U);				/* EXTI 4: port B */
	wr(SYSCFG + 0x14U, 0x1100U);			/* EXTI 14, 15: port B */
	wr(EXTI + 0x08U, 0xc010U);
	wr(EXTI + 0x0cU, 0xc010U);
	wr(EXTI, 0xc010U);
	wr(USART1 + 0x0cU, 216U);			/* 1 Mbaud */
	wr(USART1, 0x2dU);				/* UE RE TE RXNEIE */
	sd_start();
}

int main(void)
{
	uint32 i, lines = 0U;
	build(&every, "every", FALSE);
	build(&skipping, "skipping", TRUE);
	random_state = UINT64_C(0x6a09e667f3bcc909);
	for (script = 0U; script < SCRIPTS; script++) {
		restart();
		for (step = 0U; step < STEPS; step++) {
			uint32 r = random_u32();
			uint32 choice = r % 32U;
			r = random_u32();
			if (choice < 12U) {
				pass(r);
			} else if (choice < 19U) {
				imu(r);
			} else if (choice < 23U) {
				magnetometer(r);
			} else if (choice < 27U) {
				sd_card(r);
			} else if (choice < 28U) {
				gps(r);
			} else if (choice < 30U) {
				watchdog(r);
			} else {
				/* I2C3 event, SDMMC1, EXTI4, EXTI15_10: a handler starts or ends */
				static const uint32 handlers[] = { 49U, 73U, 10U, 40U };
				uint32 line = handlers[(r & 1U) | ((r >> 1) & 2U)];
				every.active[line] = (r >> 1) & 1U;
				skipping.active[line] = every.active[line];
			}
			if ((r & 0x1000000U) != 0U) {
				(void)rd_size(USART1 + 0x24U, 4U);
				wr(EXTI + 0x14U, 0xc010U);
			}
			compare();
		}
		for (i = 0U; i < every.irq_count; i++) {
			seen_lines[every.irq[i].line & 255U]++;
		}
	}
	/* the test would say nothing if the chips had not worked */
	for (i = 0U; i < 256U; i++) {
		lines += (seen_lines[i] != 0U) ? 1U : 0U;
	}
	printf("tick-skip-board: %u scripts of %u steps, interrupts: EXTI4 %u, EXTI15_10 %u, USART1 %u, SDMMC1 %u, "
		"I2C3 %u; %u words from the card: ok\n", SCRIPTS, STEPS, seen_lines[10], seen_lines[40], seen_lines[37],
		seen_lines[49], seen_lines[72] + seen_lines[73], sd_reads);
	TEST_CHECK(seen_lines[10] != 0U && seen_lines[40] != 0U && seen_lines[37] != 0U && seen_lines[49] != 0U &&
		seen_lines[72] + seen_lines[73] != 0U && sd_reads != 0U && lines >= 5U);
	athrill_device_destroy(every.runtime);
	athrill_device_destroy(skipping.runtime);
	(void)unlink(every.card);
	(void)unlink(skipping.card);
	return EXIT_SUCCESS;
}
