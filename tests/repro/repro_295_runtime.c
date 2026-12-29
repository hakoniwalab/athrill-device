/* Issue 295: the GPIO and the terminal with the device runtime. SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "test_check.h"
#include "repro.h"

#define GPIO "/gpio@3f200000"
#define GPIO_BASE 0x3F200000U
#define PIN 4U
#define FSEL0 (GPIO_BASE + 0x00U)
#define SET0 (GPIO_BASE + 0x1CU)
#define CLR0 (GPIO_BASE + 0x28U)
#define LEV0 (GPIO_BASE + 0x34U)
#define PL011 0x3F201000U
#define AUX 0x3F215000U

typedef struct {
	uint64 address;
	uint64 size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Window;

static Window windows[8];
static uint32 window_count;
static AthrillDeviceRuntime *runtime;
static uint64 now;
static const char *keys = "";

static sint32 mmio_register(void *context, uint64 address, uint64 size, const AthrillDeviceMmioOps *ops, void *instance,
	AthrillDeviceMmioToken *token)
{
	(void)context;
	TEST_CHECK(window_count < 8U);
	windows[window_count] = (Window){ address, size, ops, instance };
	token->value = ++window_count;
	return 0;
}
static void mmio_unregister(void *context, AthrillDeviceMmioToken token) { (void)context; (void)token; }
static const Window *window(uint64 address)
{
	uint32 i;

	for (i = 0U; i < window_count; i++) {
		if ((address >= windows[i].address) && (address < (windows[i].address + windows[i].size))) {
			return &windows[i];
		}
	}
	TEST_CHECK(FALSE);
	return NULL;
}
static uint32 rd(uint64 address)
{
	const Window *w = window(address);
	uint64 value = 0U;

	TEST_CHECK(w->ops->read(w->instance, address, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint64 address, uint32 value)
{
	const Window *w = window(address);

	TEST_CHECK(w->ops->write(w->instance, address, 4U, value) == 0);
}
static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}
static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)context; (void)line; (void)asserted;
	return 0;
}
static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line) { (void)context; (void)line; return FALSE; }
static uint64 time_now(void *context) { (void)context; return now; }
static uint64 time_frequency_hz(void *context) { (void)context; return 1152000U; }
static void end_batch(void *context) { (void)context; }
static sint32 console_write(void *context, uint32 channel, uint8 data)
{
	(void)context; (void)channel; (void)data;
	return 0;
}
/* The host's terminal: what was typed, for the one that asks first */
static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *data)
{
	(void)context; (void)since;
	if ((channel != 0U) || (*keys == '\0')) {
		return FALSE;
	}
	*data = (uint8)*keys++;
	return TRUE;
}

static void set_up(const char *dtb)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(AthrillDeviceTargetOps), .mmio_register = mmio_register,
		.mmio_unregister = mmio_unregister, .irq_resolve = irq_resolve, .irq_set = irq_set,
		.irq_is_active = irq_is_active, .time_now = time_now, .time_frequency_hz = time_frequency_hz,
		.end_batch = end_batch, .console_write = console_write, .console_read = console_read,
	};
	AthrillDeviceBuildOptions options = { .dtb_path = dtb };

	TEST_CHECK(athrill_device_build(&options, &ops, NULL, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
}

static void drive(std_bool level)
{
	TEST_CHECK(athrill_device_gpio_drive(runtime, GPIO, PIN, level) == 0);
}
static uint32 level(void) { return (rd(LEV0) >> PIN) & 1U; }

/* The program drives the pin high and makes it an input; then the outside makes it high. */
static int output_then_input(void)
{
	uint32 control;

	set_up(REPRO_DTB_DIR "/repro-gpio.dtb");
	drive(TRUE);
	control = level();
	drive(FALSE);
	TEST_CHECK(control == 1U && level() == 0U);	/* without the output it works */
	wr(SET0, 1U << PIN);
	wr(FSEL0, 1U << (3U * PIN));
	wr(FSEL0, 0U);
	drive(TRUE);
	return repro_result(level() == 0U, "the outside is high, GPLEV has %u (without the output before: %u)", level(), control);
}

/* The outside is high, the program drives low, the machine is reset; then the outside is low. */
static int high_at_reset(void)
{
	uint32 at_reset;

	set_up(REPRO_DTB_DIR "/repro-gpio.dtb");
	drive(TRUE);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(level() == 1U);
	drive(FALSE);
	TEST_CHECK(level() == 0U);			/* a reset alone is no problem */
	drive(TRUE);
	wr(FSEL0, 1U << (3U * PIN));
	wr(CLR0, 1U << PIN);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	at_reset = level();
	drive(FALSE);
	return repro_result(level() == 1U, "GPLEV %u after the reset, and %u after the outside went low", at_reset, level());
}

static int terminal(const char *dtb)
{
	char pl011[8] = {0};
	char mini[8] = {0};
	uint32 a = 0U;
	uint32 b = 0U;
	uint32 i;

	set_up(dtb);
	wr(PL011 + 0x2CU, 0x70U);
	wr(PL011 + 0x30U, 0x301U);
	wr(AUX + 0x04U, 1U);
	wr(AUX + 0x4CU, 3U);
	keys = "abcdef";
	for (i = 1U; i < 40U; i++) {
		AthrillDeviceTickResult result = {0};

		now = i * 1000U;
		TEST_CHECK(athrill_device_tick(runtime, now, &result) == 0);
		while ((rd(AUX + 0x54U) & 1U) != 0U) {
			mini[a++] = (char)rd(AUX + 0x40U);
		}
		while ((rd(PL011 + 0x18U) & 0x10U) == 0U) {
			pl011[b++] = (char)rd(PL011);
		}
	}
	return repro_result(a != 0U && b != 0U, "typed \"abcdef\": the PL011 has \"%s\", the mini UART \"%s\"", pl011, mini);
}
static int aux_node_first(void) { return terminal(REPRO_DTB_DIR "/repro-aux-pl011.dtb"); }
static int pl011_node_first(void) { return terminal(REPRO_DTB_DIR "/repro-pl011-aux.dtb"); }

static const ReproCase cases[] = {
	{ "output-then-input", output_then_input }, { "high-at-reset", high_at_reset },
	{ "aux-node-first", aux_node_first }, { "pl011-node-first", pl011_node_first }
};
REPRO_MAIN(cases)
