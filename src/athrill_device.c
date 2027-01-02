/*
 * Devicetree-built device graph.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "bus_ports.h"
#include "libfdt.h"
#include "models/models.h"
#include "models/xhci.h"
#include "models/am1808_serial.h"
#include "athrill_protocol_uart.h"
#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
#include "models/screen_vnc.h"
#endif
#include "models/stm32_uart_tcp.h"
#include "models/stm32_uart_udp.h"
#include "sha256.h"

#include <ctype.h>
#include <dlfcn.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEFAULT_MAX_DTB (16U * 1024U * 1024U)
#define MAX_PATH_LENGTH 1024U
#define MAX_MMIO_WINDOWS 8U
#define ERROR_TEXT_SIZE 256U

/* A dmas tuple as dma_request uses it: its name (in the DTB), its provider
 * and the request line handed to a provider model. */
typedef struct {
	const char *name;
	uint32 provider;	/* node index + 1 */
	AthrillDeviceDmaRequestLine line;
} DmaTuple;

typedef struct NodeRecord NodeRecord;
typedef struct PluginRecord PluginRecord;
#ifdef ATHRILL_DEVICE_TICK_SKIP
static void add_tick_dependent(NodeRecord *provider, const NodeRecord *consumer);
#endif

typedef struct {
	uint64 address;
	uint64 size;
	AthrillDeviceMmioToken token;
	std_bool registered;
} MmioWindow;

struct NodeRecord {
	struct AthrillDeviceRuntime *runtime;
	/* the contract its last tick reported (ABI 1.19); NONE: not ticked again */
	uint32 tick_contract;
	/* DEADLINE: the time of the event it reported (UINT64 max: none), and
	 * whether it asked for a tick since (request_tick) */
	uint64 tick_due;
	std_bool tick_requested;
#ifdef ATHRILL_DEVICE_TICK_SKIP
	/* the models that read this one (a PWM consumer of this timer): asked
	 * for a tick whenever this one is ticked or asks for a tick */
	uint32 *tick_dependents;
	uint32 tick_dependent_count;
#endif
	int offset;
	int parent_index;
	uint32 preorder;
	uint32 phandle;
	char *path;
	const char *matched;
	const AthrillDeviceModelOps *model;
	const char *provider_name;
	void *instance;
	NodeRecord *bus;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceTargetOps *child_target_ops;
	void *child_target;
	AthrillDeviceNode public_node;
	uint8 *dependencies;
	uint32 dependency_count;
	MmioWindow windows[MAX_MMIO_WINDOWS];
	uint32 window_count;
	AthrillDeviceSpiEndpoint spi_endpoint;
	AthrillDeviceI2cEndpoint i2c_endpoint;
	AthrillDeviceUartEndpoint uart_endpoint;
	AthrillDeviceUsbDevice *usb_device;
	uint32 usb_port;
	AthrillDeviceDmaChannel *dma_channels;
	uint32 dma_channel_count;
	std_bool enabled;
	std_bool structural;
	std_bool created;
	std_bool spi_bound;
	std_bool i2c_bound;
	std_bool i2c_native;	/* bound to an athrill-device controller model */
	std_bool spi_native;
	std_bool uart_native;
	/* a native UART controller: the receiver of its children's bytes */
	sint32 (*uart_receive)(void *instance, uint8 data);
	void *uart_receive_instance;
	/* An optional line sharing a native UART's console. */
	/* ABI 1.14: the DMA provider model of a node with #dma-cells */
	const AthrillDeviceDmaProviderOps *dma_provider;
	void *dma_provider_instance;
	/* ABI 1.14: the node's dmas tuples, decoded once (dma_request) */
	DmaTuple *dma_tuples;
	uint32 dma_tuple_count;
	std_bool dma_tuples_decoded;
	/* ABI 1.15: the SD card operations a card model offers */
	const void *sd_card_ops;
	void *sd_card_instance;
	const void *pci_function_ops;
	void *pci_function_instance;
	/* ABI 1.20: the ESC fault operations a fault model offers */
	const AthrillDeviceEscFaultOps *esc_fault_ops;
	void *esc_fault_instance;
	/* ABI 1.21: the motor state a value source offers */
	const AthrillDeviceMotorStatusOps *motor_status_ops;
	void *motor_status_instance;
	/* ABI 1.22: the sample periods a value source takes */
	const AthrillDeviceSamplePeriodOps *sample_period_ops;
	void *sample_period_instance;
	/* ABI 1.26: the voltages a value source offers */
	const AthrillDeviceAnalogInputOps *analog_input_ops;
	const AthrillDeviceEv3InputOps *ev3_input_ops;
	void *ev3_input_instance;
	void *analog_input_instance;
	const AthrillDeviceInputOps *input_ops;
	void *input_instance;
	const AthrillDeviceRangeScanOps *range_scan_ops;
	void *range_scan_instance;
	std_bool uart_bound;
	/* ABI 1.27: its port in the runtime's bus_ports */
	std_bool bus_connected;
	uint32 bus_port;
};

struct PluginRecord {
	void *handle;
	const AthrillDevicePlugin *plugin;
	const char *configured_compatible;
};

typedef struct {
	AthrillDeviceGpioLine line;
	AthrillDeviceGpioEdge callback;
	void *instance;
	uint32 owner;	/* node index of the watcher */
	std_bool level;	/* last published level; FALSE until the first change */
} GpioWatch;

#define CONSOLE_CHANNELS 4U

#define RUNTIME_GPIO_LINE_CACHE	64U	/* a power of two */

typedef struct {
	uint64 handle;
	std_bool level;
	std_bool outside;		/* what it was driven to last: an output can hide it */
	std_bool pulls;			/* its controller tells a low drive from a pull-down */
	AthrillDeviceGpioEdge follower;	/* told when an output changes the level */
	void *follower_instance;
} RuntimeGpioLine;

typedef struct {
	uint64 handle;
	AthrillDeviceGpioEdge callback;
	void *instance;
} RuntimeGpioSubscriber;

struct AthrillDeviceRuntime {
	AthrillDeviceUartLinks *uart_links;
	struct Stm32ExtiFabric *exti_fabrics;
	BusPorts bus_ports;
	uint8 *dtb;
	uint32 dtb_size;
	char hash[65];
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	NodeRecord *nodes;
	uint32 node_count;
	uint32 *order;
	uint32 order_count;
	uint32 *tick_order;
	uint32 tick_order_count;
	PluginRecord *plugins;
	uint32 plugin_count;
	/* model-to-model GPIO (watch_gpio / publish_gpio_outputs) */
	GpioWatch *gpio_watches;
	uint32 gpio_watch_count;
	/* ABI 1.16: the GPIO lines and their subscribers */
	RuntimeGpioLine *gpio_lines;
	uint32 gpio_line_count;
	/* gpio_line_of's last finds, by handle: a sensor drives its line on
	 * every tick, and the lines are searched in order otherwise. Indexes,
	 * not pointers: gpio_lines grows. */
	struct {
		uint64 handle;
		uint32 index;
	} gpio_line_cache[RUNTIME_GPIO_LINE_CACHE];
	RuntimeGpioSubscriber *gpio_subscribers;
	uint32 gpio_subscriber_count;
	/* ABI 1.17: the console input's receivers by channel */
	sint32 (*console_receive[CONSOLE_CHANNELS])(void *instance, uint8 data);
	void *console_instance[CONSOLE_CHANNELS];
	NodeRecord *console_listener[CONSOLE_CHANNELS];
#ifdef ATHRILL_DEVICE_TICK_SKIP
	/* the host value ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE was 1: the contracts are used */
	std_bool tick_skip;
	/* tick_order without the NONE nodes (they are not ticked again until a reset); rebuilt when a node
	 * becomes NONE or at a reset */
	uint32 *tick_active;
	uint32 tick_active_count;
	std_bool tick_active_valid;
#endif
	/* every model reported a contract and none asked for a tick since: before tick_quiet_due (UINT64
	 * max: no event at all) a round would skip all of them */
	std_bool tick_quiet;
	uint64 tick_quiet_due;
};

static void error_line(const char *code, const char *path,
                       const char *property, const char *reason)
{
	printf("DEVICE_TREE_ERROR code=%s node=%s property=%s reason=%s\n",
	       code, path != NULL ? path : "-", property != NULL ? property : "-",
	       reason != NULL ? reason : "-");
}

static void fprint_escaped(FILE *stream, const char *value)
{
	const unsigned char *p = (const unsigned char *)value;
	while (*p != 0U) {
		if (*p >= 0x21U && *p <= 0x7eU && *p != '\\' && *p != '=') {
			fputc(*p, stream);
		} else {
			fprintf(stream, "\\x%02x", *p);
		}
		p++;
	}
}

/*
 * A table is accepted when its major matches and it is large enough to hold
 * every field this library reads. Minor versions only append fields, so the
 * size decides: a table built against an older minor is accepted unless that
 * table itself grew since (hakoniwalab/athrill-device#52). The minor is not
 * compared; a bump of one table does not refuse the binaries of the others.
 */
static int abi_header_ok(uint32 major, uint32 minor, uint32 size,
                         uint32 needed)
{
	(void)minor;
	return major == ATHRILL_DEVICE_ABI_MAJOR && size >= needed;
}

static int target_abi_header_ok(uint32 major, uint32 minor, uint32 size)
{
	/* Keep the existing target ABI prefix. ABI 1.25's terminal read is optional. */
	return abi_header_ok(major, minor, size, offsetof(AthrillDeviceTargetOps, console_read));
}

static sint32 noop_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	(void)args;
	*instance = calloc(1U, 1U);
	return *instance != NULL ? 0 : -1;
}

static void noop_destroy(void *instance)
{
	free(instance);
}
static sint32 noop_reset(void *instance)
{
	(void)instance;
	return 0;
}
static sint32 noop_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;	/* ABI 1.19: this tick never does anything */
	return 0;
}

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
} AdapterInstance;

static sint32 adapter_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	AdapterInstance *adapter = calloc(1U, sizeof(*adapter));
	if (adapter == NULL) {
		return -1;
	}
	adapter->target_ops = args->target_ops;
	adapter->target = args->target;
	adapter->node = args->node;
	*instance = adapter;
	return 0;
}

/* Attach a named target adapter at its DT node. */
static sint32 adapter_connect_named(void *instance,
	const AthrillDeviceConnectArgs *args, const char *adapter_name)
{
	AdapterInstance *adapter = instance;
	(void)args;
	if (adapter->target_ops->model_adapter_connect == NULL) {
		return -1;
	}
	return adapter->target_ops->model_adapter_connect(adapter->target,
		adapter->node, adapter_name);
}

typedef struct {
	uint64 value;
	const AthrillDeviceNode *node;
} TestMmio;
static sint32 test_mmio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	TestMmio *mmio = calloc(1U, sizeof(TestMmio));
	*instance = mmio;
	if (mmio != NULL) {
		mmio->node = args->node;
	}
	return *instance != NULL ? 0 : -1;
}
static sint32 test_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	TestMmio *mmio = instance;
	(void)address;
	if (size != 1U && size != 2U && size != 4U && size != 8U) {
		return -1;
	}
	*value = mmio->value;
	return 0;
}
static sint32 test_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	TestMmio *mmio = instance;
	(void)address;
	if (size != 1U && size != 2U && size != 4U && size != 8U) {
		return -1;
	}
	mmio->value = value;
	return 0;
}
static const AthrillDeviceMmioOps test_mmio_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), test_mmio_read, test_mmio_write
};

static sint32 test_mmio_connect(void *instance,
	const AthrillDeviceConnectArgs *args)
{
	TestMmio *mmio = instance;
	const void *property;
	uint32 size, value;
	AthrillDeviceIrqLine irq;
	AthrillDeviceGpioLine gpio;
	AthrillDeviceDmaChannel dma;
	AthrillDeviceSpiEndpoint spi;
	AthrillDeviceI2cEndpoint i2c;
	AthrillDeviceUartEndpoint uart;
	if (mmio->node->ops->get_property(mmio->node->context,
		"athrill,test-resources", &property, &size) == 0 &&
	    (args->resources->get_interrupt(args->context, "irq", 0U, &irq) != 0 ||
	     args->resources->get_gpio(args->context, "test-gpios", 0U, &gpio) != 0 ||
	     args->resources->get_dma(args->context, "rx", 0U, &dma) != 0)) {
		return -1;
	}
	if (mmio->node->ops->get_u32(mmio->node->context,
		"athrill,test-spi-child", 0U, &value) == 0 &&
	    args->resources->get_spi_child(args->context, value, &spi) != 0) {
		return -1;
	}
	if (mmio->node->ops->get_u32(mmio->node->context,
		"athrill,test-i2c-child", 0U, &value) == 0 &&
	    args->resources->get_i2c_child(args->context, (uint16)value,
		&i2c) != 0) {
		return -1;
	}
	if (mmio->node->ops->get_u32(mmio->node->context,
		"athrill,test-uart-child", 0U, &value) == 0 &&
	    args->resources->get_uart_child(args->context, value, &uart) != 0) {
		return -1;
	}
	return 0;
}

static void test_spi_select(void *instance, std_bool asserted)
{
	(void)instance;
	(void)asserted;
}

static uint8 test_spi_exchange(void *instance, uint8 mosi)
{
	(void)instance;
	return mosi;
}

static sint32 test_i2c_transfer(void *instance,
	AthrillDeviceI2cMessage *messages, uint32 count)
{
	(void)instance;
	(void)messages;
	(void)count;
	return 0;
}

static sint32 test_uart_receive(void *instance, uint8 data)
{
	(void)instance;
	(void)data;
	return 0;
}

static const AthrillDeviceSpiPeripheralOps test_spi_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), test_spi_select, test_spi_exchange
};
static const AthrillDeviceI2cPeripheralOps test_i2c_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceI2cPeripheralOps), test_i2c_transfer
};
static const AthrillDeviceUartPeripheralOps test_uart_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceUartPeripheralOps), test_uart_receive
};

static const AthrillDeviceModelOps structural_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "structural", "1", NULL,
	noop_create, noop_destroy, NULL, NULL, NULL, NULL, NULL, noop_reset, noop_tick
};
static const AthrillDeviceModelOps test_mmio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "test-mmio", "1", NULL,
	test_mmio_create, noop_destroy, &test_mmio_ops, NULL, NULL, NULL,
	test_mmio_connect, noop_reset, noop_tick
};
static const AthrillDeviceStateOps test_peripheral_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "test-peripheral", 0
};
static const AthrillDeviceModelOps test_peripheral_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "test-peripheral", "1", NULL,
	noop_create, noop_destroy, NULL, &test_spi_ops, &test_i2c_ops,
	&test_uart_ops, NULL, noop_reset, noop_tick, NULL, NULL, &test_peripheral_state
};

#define NAMED_ADAPTER(variable, name, adapter_name) \
	static sint32 variable##_connect(void *instance, \
		const AthrillDeviceConnectArgs *args) \
	{ \
		return adapter_connect_named(instance, args, adapter_name); \
	} \
	static const AthrillDeviceModelOps variable = { \
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, \
		sizeof(AthrillDeviceModelOps), name, "1", NULL, \
		adapter_create, noop_destroy, NULL, NULL, NULL, NULL, \
		variable##_connect, \
		noop_reset, noop_tick \
	}


static const char *const structural_compatibles[] = {
	"holybro,pixhawk4", "holybro,pixhawk6c", "holybro,pixhawk6x",
	"openhwgroup,erbium",
	"simple-bus", "simple-mfd", "syscon", "fixed-clock",
	"zephyr,memory-region", "zephyr,memory-attr", "mmio-sram",
	"st,stm32f7-pinctrl", "st,stm32-pinctrl", "st,stm32-reset",
	"st,stm32-rcc", "st,stm32-rcc-rctl",
	"st,stm32-nv-flash", "soc-nv-flash", "st,stm32-nvm-otp",
	"fixed-layout", "usb-nop-xceiv", "st,stm32-smbus",
	/* Zephyr board descriptions without registers of their own: flash
	 * partitions, LEDs on GPIOs or PWM, the Arduino header, the
	 * clock sources and PLLs (RCC registers), the ADC's internal channels */
	"zephyr,mapped-partition", "fixed-partitions", "gpio-leds", "pwm-leds",
	"arduino-header-r3", "st,stm32-hse-clock",
	"st,stm32fx-pll-clock", "st,stm32h7-pll-clock", "st,stm32-vref",
	"st,stm32-vbat", "st,stm32-temp-cal",
	/* the nucleo boards (Zephyr's board files) */
	"st,stm32f767zi-nucleo", "st,stm32h743zi-nucleo",
	/* the SoC nodes: their blocks are their children's models */
	"st,stm32f765", "st,stm32f767", "st,stm32f7", "st,stm32h743", "st,stm32h7",
	"espressif,esp32c3", "espressif,esp32s3", "nxp,imxrt1064"
};

/* FMUv5 registrations are deliberately per model; there is no catch-all. */
static const char *const stm32f7_gpio_compatibles[] = { "st,stm32-gpio" };
static const char *const stm32f7_exti_compatibles[] = { "st,stm32-exti" };
static const char *const stm32_syscfg_compatibles[] = {
	"st,stm32f7-syscfg", "st,stm32h7-syscfg"
};
static const char *const stm32_dma_compatibles[] = { "st,stm32-dma-v1" };
static const char *const stm32f7_spi_compatibles[] = { "st,stm32-spi-fifo", "st,stm32-spi" };
static const char *const stm32f7_i2c_compatibles[] = { "st,stm32-i2c-v2" };
static const char *const stm32_adc_compatibles[] = { "athrill,stm32h7-adc", "athrill,stm32f7-adc" };
static const char *const stm32f7_timer_compatibles[] = { "st,stm32-timers" };
static const char *const stm32f7_pwm_compatibles[] = { "st,stm32-pwm" };
static const char *const stm32f7_uart_compatibles[] = { "st,stm32-usart", "st,stm32-uart" };
static const char *const stm32_sdmmc_compatibles[] = { "st,stm32-sdmmc" };
/* Register blocks (src/models/register_block.c): start-up registers (clock,
 * power, flash, RTC, ADC, RNG, USB OTG, watchdog), their read rules in the
 * Devicetree. */
static const char *const register_block_compatibles[] = {
	"athrill,register-block", "st,stm32f4-rcc", "st,stm32h7-rcc",
	"st,stm32h7-pwr", "st,stm32-flash-controller", "st,stm32f7-flash-controller",
	"st,stm32h7-flash-controller", "zephyr,flash-controller",
	"st,stm32-rtc", "st,stm32-adc", "st,stm32f4-adc", "st,stm32-rng",
	"zephyr,entropy", "st,stm32-otgfs", "zephyr,crc",
	"openhwgroup,erbium-mram-controller"
};
/* AM1808 */
static const char *const am1808_pruss_compatibles[] = { "ti,am1808-pruss" };
static const char *const am1808_mcasp_compatibles[] = { "ti,am1808-mcasp" };
static const char *const am1808_timer_compatibles[] = { "ti,da830-timer" };
static const char *const am1808_uart_compatibles[] = { "ti,da830-uart" };
static const char *const am1808_gpio_compatibles[] = { "ti,dm6441-gpio" };
static const char *const am1808_edma_compatibles[] = { "ti,edma3-tpcc" };
static const char *const am1808_spi_compatibles[] = { "ti,da830-spi" };
static const char *const am1808_mmc_compatibles[] = { "ti,da830-mmc" };
static const char *const am1808_ehrpwm_compatibles[] = { "ti,am1808-ehrpwm" };
static const char *const am1808_ecap_compatibles[] = { "ti,am1808-ecap" };
static const char *const st7586s_compatibles[] = { "sitronix,st7586s" };
static const char *const am1808_control_compatibles[] = {
	"ti,da850-psc0", "ti,da850-psc1", "ti,da850-pll0", "ti,da850-pll1",
	"ti,da850-syscfg0", "ti,da850-syscfg1"
};
/* RISC-V (Erbium) */
static const char *const riscv_mtimer_compatibles[] = { "riscv,machine-timer" };
static const char *const test_watchdog_compatibles[] = { "athrill,test-wdog" };
static const char *const stm32_iwdg_compatibles[] = { "st,stm32-watchdog" };
static const char *const shakti_uart_compatibles[] = { "openhwgroup,shakti-uart-v1" };
/* ESP32-C3 */
static const char *const esp32c3_uart_compatibles[] = { "espressif,esp32c3-uart" };
static const char *const esp32c3_flash_compatibles[] = { "espressif,esp32c3-flash" };
static const char *const esp32s3_flash_compatibles[] = { "espressif,esp32s3-flash" };
static const char *const esp32c3_sha_compatibles[] = { "espressif,esp32c3-sha" };
static const char *const esp32s3_sha_compatibles[] = { "espressif,esp32s3-sha" };
static const char *const esp32c3_systimer_compatibles[] = { "espressif,esp32c3-systimer" };
static const char *const esp32c3_rtc_cntl_compatibles[] = { "espressif,esp32c3-rtc-cntl" };
static const char *const esp32s3_rtc_cntl_compatibles[] = { "espressif,esp32s3-rtc-cntl" };
static const char *const esp32c3_system_compatibles[] = { "espressif,esp32c3-system" };
static const char *const esp32s3_system_compatibles[] = { "espressif,esp32s3-system" };
static const char *const esp32c3_gpio_compatibles[] = { "espressif,esp32c3-gpio" };
static const char *const esp32c3_spi_compatibles[] = { "espressif,esp32c3-spi" };
static const char *const esp32c3_gdma_compatibles[] = { "espressif,esp32c3-gdma" };
static const char *const esp32s3_gpio_compatibles[] = { "espressif,esp32s3-gpio" };
static const char *const esp32s3_spi_compatibles[] = { "espressif,esp32s3-spi" };
static const char *const esp32s3_gdma_compatibles[] = { "espressif,esp32s3-gdma" };
static const char *const esp32c3_saradc_compatibles[] = { "espressif,esp32c3-saradc" };
static const char *const esp32s3_sens_adc_compatibles[] = { "espressif,esp32s3-sens-adc" };
static const char *const esp32c3_ledc_compatibles[] = { "espressif,esp32c3-ledc" };
static const char *const esp32s3_ledc_compatibles[] = { "espressif,esp32s3-ledc" };
static const char *const esp32_i2c_compatibles[] = { "espressif,esp32c3-i2c", "espressif,esp32s3-i2c" };
static const char *const esp32_vhci_compatibles[] = { "athrill,esp32-vhci" };
static const char *const esp32_wifi_compatibles[] = { "espressif,esp32c3-wifi", "espressif,esp32s3-wifi" };
static const char *const esp32c3_timg_compatibles[] = { "espressif,esp32c3-timg" };
static const char *const esp32s3_uart_compatibles[] = { "espressif,esp32s3-uart" };
static const char *const esp32s3_systimer_compatibles[] = { "espressif,esp32s3-systimer" };
static const char *const esp32s3_timg_compatibles[] = { "espressif,esp32s3-timg" };
/* Armv8-A (Raspberry Pi 4) */
static const char *const pl011_uart_compatibles[] = { "arm,pl011" };
static const char *const bcm7271_uart_compatibles[] = { "brcm,bcm7271-uart" };
static const char *const nxp_lpuart_compatibles[] = { "nxp,lpuart" };
static const char *const nxp_imx_edma_compatibles[] = { "nxp,imx-edma" };
static const char *const nxp_flexio_compatibles[] = { "nxp,imx-flexio" };
static const char *const nxp_flexcan_compatibles[] = { "nxp,imx-flexcan" };
static const char *const nxp_imx_adc_compatibles[] = { "nxp,imx-adc" };
static const char *const nxp_lpi2c_compatibles[] = { "nxp,lpi2c" };
static const char *const nxp_lpspi_compatibles[] = { "nxp,lpspi" };
static const char *const nxp_usdhc_compatibles[] = { "nxp,imx-usdhc" };
static const char *const nxp_imx_gpio_compatibles[] = { "nxp,imx-gpio" };
static const char *const nxp_imx_gpt_compatibles[] = { "nxp,imx-gpt" };
static const char *const nxp_imx_qtimer_compatibles[] = { "nxp,imx-qtimer" };
static const char *const aux_compatibles[] = { "brcm,bcm2835-aux" };
static const char *const bt_compatibles[] = { "brcm,bcm43438-bt" };
static const char *const bcm2835_gpio_compatibles[] = { "brcm,bcm2711-gpio", "brcm,bcm2835-gpio" };
static const char *const brcmstb_gpio_compatibles[] = { "brcm,brcmstb-gpio" };
static const char *const brcmstb_rescal_compatibles[] = { "brcm,bcm7216-pcie-sata-rescal" };
static const char *const brcmstb_reset_compatibles[] = { "brcm,brcmstb-reset" };
static const char *const bcm2712_pcie_compatibles[] = { "brcm,bcm2712-pcie" };
static const char *const rp1_compatibles[] = { "pci1de4,1" };
static const char *const rp1_gpio_compatibles[] = { "raspberrypi,rp1-gpio" };
static const char *const rp1_pwm_compatibles[] = { "raspberrypi,rp1-pwm" };
static const char *const bcm2712_mip_compatibles[] = { "brcm,bcm2712-mip" };
static const char *const bcm2835_spi_compatibles[] = { "brcm,bcm2835-spi" };
static const char *const bcm2835_pwm_compatibles[] = { "brcm,bcm2835-pwm" };
static const char *const bcm2835_i2c_compatibles[] = { "brcm,bcm2835-i2c" };
static const char *const dw_i2c_compatibles[] = { "snps,designware-i2c" };
static const char *const dw_ssi_compatibles[] = { "snps,dw-apb-ssi" };
static const char *const dw_axi_dmac_compatibles[] = { "snps,axi-dma-1.01a" };
static const char *const bcm2835_mailbox_compatibles[] = { "brcm,bcm2835-mbox" };
static const char *const bcm2835_dma_compatibles[] = { "brcm,bcm2835-dma" };
static const char *const bcm2835_sdhost_compatibles[] = { "brcm,bcm2835-sdhost" };
static const char *const bcm2835_sdhci_compatibles[] = { "brcm,bcm2835-sdhci" };
static const char *const bcm2711_emmc2_compatibles[] = { "brcm,bcm2711-emmc2" };
static const char *const bcm2712_sdhci_compatibles[] = { "brcm,bcm2712-sdhci" };
static const char *const sdio_card_compatibles[] = { "athrill,sdio-card" };
static const char *const bcm2835_usb_compatibles[] = { "brcm,bcm2835-usb" };
static const char *const xhci_compatibles[] = { "generic-xhci" };
static const char *const dwc3_compatibles[] = { "snps,dwc3" };
static const char *const usb_acm_compatibles[] = { "athrill,usb-serial" };
static const char *const raspimouse_pulse_counter_compatibles[] = { "athrill,raspimouse-pulse-counter" };
static const char *const virtio_net_compatibles[] = { "virtio,mmio" };
static const char *const cadence_gem_compatibles[] = { "cdns,macb", "cdns,gem" };
static const char *const virtio_block_compatibles[] = { "athrill,virtio-block" };
static const char *const bcm2835_pm_compatibles[] = { "brcm,bcm2835-pm" };
static const char *const stm32_bxcan_compatibles[] = { "st,stm32-bxcan" };
static const char *const stm32_fdcan_compatibles[] = { "st,stm32h7-fdcan" };
static const char *const mcp2515_compatibles[] = { "microchip,mcp2515" };
static const char *const w5500_compatibles[] = { "wiznet,w5500" };
static const char *const mcp3204_compatibles[] = { "microchip,mcp3204" };
static const char *const ads7957_compatibles[] = { "ti,ads7957" };
static const char *const ev3_ports_compatibles[] = { "athrill,ev3-ports" };
static const char *const ev3_input_compatibles[] = { "athrill,ev3-input" };
static const char *const ev3_uart_compatibles[] = {
	"lego,ev3-color-sensor", "lego,ev3-ultrasonic-sensor", "lego,ev3-gyro-sensor",
	"athrill,ev3-serial-port"
};
static const char *const raspimouse_light_sensors_compatibles[] = { "athrill,raspimouse-light-sensors" };
static const char *const icm20689_compatibles[] = { "invensense,icm20689" };
static const char *const adis16470_compatibles[] = { "adi,adis16470" };
static const char *const fm25v02_compatibles[] = { "infineon,fm25xxx", "ramtron,fm25v02a" };
static const char *const eeprom_24lc64_compatibles[] = { "microchip,24lc64" };
static const char *const ina228_compatibles[] = { "ti,ina228" };
static const char *const ist8310_compatibles[] = { "isentek,ist8310" };
static const char *const bmm150_compatibles[] = { "bosch,bmm150" };
static const char *const bosch_bmp388_compatibles[] = { "bosch,bmp388" };
static const char *const ms5611_compatibles[] = { "meas,ms5611" };
static const char *const icp201xx_compatibles[] = { "invensense,icp201xx" };
static const char *const ublox_m8_compatibles[] = { "u-blox,m8" };
static const char *const crsf_receiver_compatibles[] = { "athrill,crsf-receiver" };
static const char *const mavlink_scenario_compatibles[] = { "athrill,mavlink-scenario" };
static const char *const sdcard_compatibles[] = { "zephyr,sdmmc-disk" };
static const char *const pwm_actuator_compatibles[] = { "athrill,pwm-actuator-map" };
static const char *const pwm_beeper_compatibles[] = { "pwm-beeper" };
static const char *const bench_sensor_compatibles[] = { "athrill,bench-sensor-source" };
static const char *const esc_fault_bypass_compatibles[] = { "athrill,esc-fault-bypass" };
static const char *const gpio_keys_compatibles[] = { "gpio-keys" };
static const char *const gpio_high_compatibles[] = { "athrill,gpio-high" };
static const char *const dshot_esc_compatibles[] = { "athrill,dshot-esc" };
static const char *const esc_fault_schedule_compatibles[] = { "athrill,esc-fault-schedule" };
static const char *const stm32h7_spi_compatibles[] = { "st,stm32h7-spi" };
static const char *const stm32h7_dmamux_compatibles[] = { "st,stm32-dmamux" };
static const char *const bmi055_accel_compatibles[] = { "bosch,bma280" };
static const char *const bmi055_gyro_compatibles[] = { "bosch,bmg160" };
static const char *const bosch_bmi088_accel_compatibles[] = { "bosch,bmi088-accel" };
static const char *const bosch_bmi088_gyro_compatibles[] = { "bosch,bmi088-gyro" };
static const char *const icm42688p_compatibles[] = {
	"invensense,icm42688", "invensense,icm4268x"
};
static const char *const icm45686_compatibles[] = {
	"invensense,icm45686"
};
static const char *const iim42652_compatibles[] = { "invensense,iim42652" };
static const char *const test_compatibles[] = {
	"athrill,test-mmio", "athrill,test-spi-controller",
	"athrill,test-i2c-controller", "athrill,test-uart-controller"
};
static const char *const test_peripheral_compatibles[] = {
	"athrill,test-peripheral"
};

static const AthrillDeviceModelRegistration builtin_models[] = {
	{ structural_compatibles, sizeof(structural_compatibles) / sizeof(structural_compatibles[0]), &structural_model },
	{ stm32f7_gpio_compatibles, 1U, &athrill_device_stm32_gpio_model },
	{ stm32f7_exti_compatibles, 1U, &athrill_device_stm32_exti_model },
	{ stm32_syscfg_compatibles, 2U, &athrill_device_stm32_syscfg_model },
	{ stm32_dma_compatibles, 1U, &athrill_device_stm32_dma_model },
	{ stm32f7_spi_compatibles, 2U, &athrill_device_stm32_spi_model },
	{ stm32f7_i2c_compatibles, 1U, &athrill_device_stm32_i2c_model },
	{ stm32_adc_compatibles, 2U, &athrill_device_stm32_adc_model },
	{ stm32f7_timer_compatibles, 1U, &athrill_device_stm32_tim_model },
	{ stm32f7_pwm_compatibles, 1U, &structural_model },
	{ stm32f7_uart_compatibles, 2U, &athrill_device_stm32_uart_model },
	{ stm32_sdmmc_compatibles, 1U, &athrill_device_stm32_sdmmc_model },
	{ register_block_compatibles, sizeof(register_block_compatibles) / sizeof(register_block_compatibles[0]), &athrill_device_register_block_model },
	{ am1808_pruss_compatibles, 1U, &athrill_device_am1808_pruss_model },
	{ am1808_mcasp_compatibles, 1U, &athrill_device_am1808_mcasp_model },
	{ am1808_timer_compatibles, 1U, &athrill_device_am1808_timer_model },
	{ am1808_uart_compatibles, 1U, &athrill_device_am1808_uart_model },
	{ am1808_gpio_compatibles, 1U, &athrill_device_am1808_gpio_model },
	{ am1808_edma_compatibles, 1U, &athrill_device_am1808_edma_model },
	{ am1808_spi_compatibles, 1U, &athrill_device_am1808_spi_model },
	{ am1808_mmc_compatibles, 1U, &athrill_device_am1808_mmc_model },
	{ st7586s_compatibles, 1U, &athrill_device_st7586s_model },
	{ am1808_control_compatibles, 6U, &athrill_device_am1808_control_model },
	{ am1808_ehrpwm_compatibles, 1U, &athrill_device_am1808_ehrpwm_model },
	{ am1808_ecap_compatibles, 1U, &athrill_device_am1808_ecap_model },
	{ riscv_mtimer_compatibles, 1U, &athrill_device_riscv_mtimer_model },
	{ test_watchdog_compatibles, 1U, &athrill_device_test_watchdog_model },
	{ stm32_iwdg_compatibles, 1U, &athrill_device_stm32_iwdg_model },
	{ shakti_uart_compatibles, 1U, &athrill_device_shakti_uart_model },
	{ esp32c3_uart_compatibles, 1U, &athrill_device_esp32c3_uart_model },
	{ esp32c3_flash_compatibles, 1U, &athrill_device_esp32c3_flash_model },
	{ esp32s3_flash_compatibles, 1U, &athrill_device_esp32s3_flash_model },
	{ esp32c3_sha_compatibles, 1U, &athrill_device_esp32c3_sha_model },
	{ esp32s3_sha_compatibles, 1U, &athrill_device_esp32s3_sha_model },
	{ esp32c3_systimer_compatibles, 1U, &athrill_device_esp32c3_systimer_model },
	{ esp32c3_rtc_cntl_compatibles, 1U, &athrill_device_esp32c3_rtc_cntl_model },
	{ esp32s3_rtc_cntl_compatibles, 1U, &athrill_device_esp32s3_rtc_cntl_model },
	{ esp32c3_system_compatibles, 1U, &athrill_device_esp32c3_system_model },
	{ esp32s3_system_compatibles, 1U, &athrill_device_esp32s3_system_model },
	{ esp32c3_gpio_compatibles, 1U, &athrill_device_esp32c3_gpio_model },
	{ esp32c3_spi_compatibles, 1U, &athrill_device_esp32c3_spi_model },
	{ esp32c3_gdma_compatibles, 1U, &athrill_device_esp32c3_gdma_model },
	{ esp32s3_gpio_compatibles, 1U, &athrill_device_esp32s3_gpio_model },
	{ esp32s3_spi_compatibles, 1U, &athrill_device_esp32s3_spi_model },
	{ esp32s3_gdma_compatibles, 1U, &athrill_device_esp32s3_gdma_model },
	{ esp32c3_saradc_compatibles, 1U, &athrill_device_esp32c3_saradc_model },
	{ esp32s3_sens_adc_compatibles, 1U, &athrill_device_esp32s3_sens_adc_model },
	{ esp32c3_ledc_compatibles, 1U, &athrill_device_esp32c3_ledc_model },
	{ esp32s3_ledc_compatibles, 1U, &athrill_device_esp32s3_ledc_model },
	{ esp32_i2c_compatibles, 2U, &athrill_device_esp32_i2c_model },
	{ esp32_vhci_compatibles, 1U, &athrill_device_esp32_vhci_model },
	{ esp32_wifi_compatibles, 2U, &athrill_device_esp32_wifi_model },
	{ esp32c3_timg_compatibles, 1U, &athrill_device_esp32c3_timg_model },
	{ esp32s3_uart_compatibles, 1U, &athrill_device_esp32s3_uart_model },
	{ esp32s3_systimer_compatibles, 1U, &athrill_device_esp32s3_systimer_model },
	{ esp32s3_timg_compatibles, 1U, &athrill_device_esp32s3_timg_model },
	{ pl011_uart_compatibles, 1U, &athrill_device_pl011_uart_model },
	{ bcm7271_uart_compatibles, 1U, &athrill_device_bcm7271_uart_model },
	{ nxp_lpuart_compatibles, 1U, &athrill_device_nxp_lpuart_model },
	{ nxp_imx_edma_compatibles, 1U, &athrill_device_nxp_imx_edma_model },
	{ nxp_flexio_compatibles, 1U, &athrill_device_nxp_flexio_model },
	{ nxp_flexcan_compatibles, 1U, &athrill_device_nxp_flexcan_model },
	{ nxp_imx_adc_compatibles, 1U, &athrill_device_nxp_imx_adc_model },
	{ nxp_lpi2c_compatibles, 1U, &athrill_device_nxp_lpi2c_model },
	{ nxp_lpspi_compatibles, 1U, &athrill_device_nxp_lpspi_model },
	{ nxp_usdhc_compatibles, 1U, &athrill_device_nxp_usdhc_model },
	{ nxp_imx_gpio_compatibles, 1U, &athrill_device_nxp_imx_gpio_model },
	{ nxp_imx_gpt_compatibles, 1U, &athrill_device_nxp_imx_gpt_model },
	{ nxp_imx_qtimer_compatibles, 1U, &athrill_device_nxp_imx_qtimer_model },
	{ aux_compatibles, 1U, &athrill_device_bcm2835_aux_model },
	{ bt_compatibles, 1U, &athrill_device_bcm_bt_model },
	{ virtio_net_compatibles, 1U, &athrill_device_virtio_net_model },
	{ cadence_gem_compatibles, 2U, &athrill_device_cadence_gem_model },
	{ virtio_block_compatibles, 1U, &athrill_device_virtio_block_model },
	{ bcm2835_gpio_compatibles, 2U, &athrill_device_bcm2835_gpio_model },
	{ brcmstb_gpio_compatibles, 1U, &athrill_device_brcmstb_gpio_model },
	{ brcmstb_rescal_compatibles, 1U, &athrill_device_brcmstb_rescal_model },
	{ brcmstb_reset_compatibles, 1U, &athrill_device_brcmstb_reset_model },
	{ bcm2712_pcie_compatibles, 1U, &athrill_device_bcm2712_pcie_model },
	{ rp1_compatibles, 1U, &athrill_device_rp1_model },
	{ rp1_gpio_compatibles, 1U, &athrill_device_rp1_gpio_model },
	{ rp1_pwm_compatibles, 1U, &athrill_device_rp1_pwm_model },
	{ bcm2712_mip_compatibles, 1U, &athrill_device_bcm2712_mip_model },
	{ bcm2835_spi_compatibles, 1U, &athrill_device_bcm2835_spi_model },
	{ bcm2835_pwm_compatibles, 1U, &athrill_device_bcm2835_pwm_model },
	{ bcm2835_i2c_compatibles, 1U, &athrill_device_bcm2835_i2c_model },
	{ dw_i2c_compatibles, 1U, &athrill_device_dw_i2c_model },
	{ dw_ssi_compatibles, 1U, &athrill_device_dw_ssi_model },
	{ dw_axi_dmac_compatibles, 1U, &athrill_device_dw_axi_dmac_model },
	{ bcm2835_mailbox_compatibles, 1U, &athrill_device_bcm2835_mailbox_model },
	{ bcm2835_dma_compatibles, 1U, &athrill_device_bcm2835_dma_model },
	{ bcm2835_sdhost_compatibles, 1U, &athrill_device_bcm2835_sdhost_model },
	{ bcm2835_sdhci_compatibles, 1U, &athrill_device_bcm2835_sdhci_model },
	{ bcm2711_emmc2_compatibles, 1U, &athrill_device_bcm2711_emmc2_model },
	{ bcm2712_sdhci_compatibles, 1U, &athrill_device_bcm2712_sdhci_model },
	{ sdio_card_compatibles, 1U, &athrill_device_sdio_card_model },
	{ bcm2835_usb_compatibles, 1U, &athrill_device_bcm2835_usb_model },
	{ xhci_compatibles, 1U, &athrill_device_xhci_model },
	{ dwc3_compatibles, 1U, &athrill_device_dwc3_model },
	{ usb_acm_compatibles, 1U, &athrill_device_usb_acm_model },
	{ raspimouse_pulse_counter_compatibles, 1U, &athrill_device_raspimouse_pulse_counter_model },
	{ bcm2835_pm_compatibles, 1U, &athrill_device_bcm2835_pm_model },
	{ stm32_bxcan_compatibles, 1U, &athrill_device_stm32_bxcan_model },
	{ stm32_fdcan_compatibles, 1U, &athrill_device_stm32_fdcan_model },
	{ mcp2515_compatibles, 1U, &athrill_device_mcp2515_model },
	{ w5500_compatibles, 1U, &athrill_device_w5500_model },
	{ mcp3204_compatibles, 1U, &athrill_device_mcp3204_model },
	{ ads7957_compatibles, 1U, &athrill_device_ads7957_model },
	{ ev3_ports_compatibles, 1U, &athrill_device_ev3_ports_model },
	{ ev3_input_compatibles, 1U, &athrill_device_ev3_input_model },
	{ ev3_uart_compatibles, 4U, &athrill_device_ev3_uart_sensor_model },
	{ raspimouse_light_sensors_compatibles, 1U, &athrill_device_raspimouse_light_sensors_model },
	{ adis16470_compatibles, 1U, &athrill_device_adis16470_model },
	{ icm20689_compatibles, 1U, &athrill_device_icm20689_model },
	{ fm25v02_compatibles, 2U, &athrill_device_fm25v02_model },
	{ eeprom_24lc64_compatibles, 1U, &athrill_device_eeprom_24lc64_model },
	{ ina228_compatibles, 1U, &athrill_device_ina228_model },
	{ ist8310_compatibles, 1U, &athrill_device_ist8310_model },
	{ bmm150_compatibles, 1U, &athrill_device_bmm150_model },
	{ bosch_bmp388_compatibles, 1U, &athrill_device_bosch_bmp388_model },
	{ ms5611_compatibles, 1U, &athrill_device_ms5611_model },
	{ icp201xx_compatibles, 1U, &athrill_device_icp201xx_model },
	{ ublox_m8_compatibles, 1U, &athrill_device_ublox_m8_model },
	{ crsf_receiver_compatibles, 1U, &athrill_device_crsf_receiver_model },
	{ mavlink_scenario_compatibles, 1U, &athrill_device_mavlink_scenario_model },
	{ sdcard_compatibles, 1U, &athrill_device_sdcard_model },
	{ pwm_actuator_compatibles, 1U, &athrill_device_pwm_actuator_model },
	{ pwm_beeper_compatibles, 1U, &athrill_device_pwm_beeper_model },
	{ bench_sensor_compatibles, 1U, &athrill_device_bench_sensor_model },
	{ gpio_keys_compatibles, 1U, &athrill_device_gpio_keys_model },
	{ gpio_high_compatibles, 1U, &athrill_device_gpio_high_model },
	{ esc_fault_bypass_compatibles, 1U, &athrill_device_esc_fault_bypass_model },
	{ dshot_esc_compatibles, 1U, &athrill_device_dshot_esc_model },
	{ esc_fault_schedule_compatibles, 1U, &athrill_device_esc_fault_schedule_model },
	{ stm32h7_spi_compatibles, 1U, &athrill_device_stm32h7_spi_model },
	{ stm32h7_dmamux_compatibles, 1U, &athrill_device_stm32_dmamux_model },
	{ bmi055_accel_compatibles, 1U, &athrill_device_bmi055_model },
	{ bmi055_gyro_compatibles, 1U, &athrill_device_bmi055_model },
	{ bosch_bmi088_accel_compatibles, 1U, &athrill_device_bosch_bmi088_accel_model },
	{ bosch_bmi088_gyro_compatibles, 1U, &athrill_device_bosch_bmi088_gyro_model },
	{ icm42688p_compatibles, 2U, &athrill_device_icm42688p_model },
	{ icm45686_compatibles, 1U, &athrill_device_icm45686_model },
	{ iim42652_compatibles, 1U, &athrill_device_iim42652_model },
	{ test_compatibles, 4U, &test_mmio_model },
	{ test_peripheral_compatibles, 1U, &test_peripheral_model }
};

static const AthrillDeviceModelOps *builtin_for(const char *compatible,
        const char **provider)
{
	uint32 i, j;
	for (i = 0U; i < sizeof(builtin_models) / sizeof(builtin_models[0]); i++) {
		for (j = 0U; j < builtin_models[i].compatible_count; j++) {
			if (strcmp(compatible, builtin_models[i].compatibles[j]) == 0) {
				*provider = "builtin";
				return builtin_models[i].ops;
			}
		}
	}
	return NULL;
}

static int string_property_valid(const char *value, int length)
{
	int offset = 0;
	if (value == NULL || length <= 0) {
		return 0;
	}
	while (offset < length) {
		const char *end = memchr(value + offset, 0, (size_t)(length - offset));
		if (end == NULL || end == value + offset) {
			return 0;
		}
		offset = (int)(end - value) + 1;
	}
	return offset == length;
}

static int status_enabled(const void *dtb, int offset, int *valid)
{
	const char *status;
	int len;
	status = fdt_getprop(dtb, offset, "status", &len);
	if (status == NULL) {
		*valid = 1;
		return 1;
	}
	if (!string_property_valid(status, len) || memchr(status, 0, (size_t)len) == NULL) {
		*valid = 0;
		return 0;
	}
	*valid = 1;
	return strcmp(status, "okay") == 0 || strcmp(status, "ok") == 0;
}

static char *copy_path(const void *dtb, int offset)
{
	char path[MAX_PATH_LENGTH];
	size_t length;
	char *copy;
	if (fdt_get_path(dtb, offset, path, sizeof(path)) != 0) {
		return NULL;
	}
	length = strlen(path) + 1U;
	copy = malloc(length);
	if (copy != NULL) {
		memcpy(copy, path, length);
	}
	return copy;
}

static int node_index_by_offset(const AthrillDeviceRuntime *runtime, int offset)
{
	uint32 i;
	for (i = 0U; i < runtime->node_count; i++)
		if (runtime->nodes[i].offset == offset) {
			return (int)i;
		}
	return -1;
}

static int node_index_by_phandle(const AthrillDeviceRuntime *runtime, uint32 phandle)
{
	uint32 i;
	for (i = 0U; i < runtime->node_count; i++)
		if (runtime->nodes[i].phandle == phandle) {
			return (int)i;
		}
	return -1;
}

static sint32 node_get_property(void *context, const char *name,
                                const void **data, uint32 *size)
{
	NodeRecord *node = context;
	int length;
	const void *value = fdt_getprop(node->runtime->dtb, node->offset, name, &length);
	if (value == NULL || length < 0) {
		return -1;
	}
	*data = value;
	*size = (uint32)length;
	return 0;
}

static sint32 node_get_u32(void *context, const char *name, uint32 index,
                           uint32 *value)
{
	const fdt32_t *cells;
	uint32 size;
	if (node_get_property(context, name, (const void **)&cells, &size) != 0 ||
	    size % 4U != 0U || index >= size / 4U) {
		return -1;
	}
	*value = fdt32_to_cpu(cells[index]);
	return 0;
}

static sint32 node_get_u64(void *context, const char *name, uint32 index,
                           uint64 *value)
{
	const fdt32_t *cells;
	uint32 size, base = index * 2U;
	if (node_get_property(context, name, (const void **)&cells, &size) != 0 ||
	    size % 8U != 0U || base + 1U >= size / 4U) {
		return -1;
	}
	*value = ((uint64)fdt32_to_cpu(cells[base]) << 32) |
	         fdt32_to_cpu(cells[base + 1U]);
	return 0;
}

static sint32 node_get_string(void *context, const char *name, uint32 index,
                              const char **value)
{
	const char *strings;
	uint32 size, at = 0U, current = 0U;
	if (node_get_property(context, name, (const void **)&strings, &size) != 0 ||
	    !string_property_valid(strings, (int)size)) {
		return -1;
	}
	while (at < size) {
		if (current == index) {
			*value = strings + at;
			return 0;
		}
		at += (uint32)strlen(strings + at) + 1U;
		current++;
	}
	return -1;
}

/* ABI 1.18: the decoded register windows (validate_and_create fills them
 * before any model is created). */
static sint32 node_get_reg(void *context, uint32 index, uint64 *address,
                           uint64 *size)
{
	NodeRecord *node = context;
	if (index >= node->window_count || address == NULL || size == NULL) {
		return -1;
	}
	*address = node->windows[index].address;
	*size = node->windows[index].size;
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceNodeOps), node_get_property, node_get_u32,
	node_get_u64, node_get_string, node_get_reg
};

const AthrillDeviceNode *athrill_device_next_child(const AthrillDeviceNode *parent, uint32 *cursor)
{
	if (parent->ops != &node_ops) {
		return NULL;
	}
	NodeRecord *record = parent->context;
	while (*cursor < record->runtime->node_count) {
		NodeRecord *child = &record->runtime->nodes[(*cursor)++];
		if (child->enabled && child->parent_index == (int)(parent->id - 1U)) {
			return &child->public_node;
		}
	}
	return NULL;
}

struct Stm32ExtiFabric **athrill_device_exti_fabrics(const AthrillDeviceNode *node)
{
	if (node->ops != &node_ops) {
		return NULL;
	}
	NodeRecord *record = node->context;
	return &record->runtime->exti_fabrics;
}

AthrillDeviceUartLinks *athrill_device_uart_links(const AthrillDeviceNode *node)
{
	if (node->ops != &node_ops) {
		return NULL;
	}
	NodeRecord *record = node->context;
	return record->runtime->uart_links;
}

static int target_owns(const AthrillDeviceBuildOptions *options,
                       const char *compatible)
{
	uint32 i;
	for (i = 0U; i < options->target_compatible_count; i++)
		if (strcmp(compatible, options->target_compatibles[i]) == 0) {
			return 1;
		}
	return 0;
}

static const AthrillDeviceModelOps *plugin_for(AthrillDeviceRuntime *runtime,
        const char *compatible, const char **provider)
{
	uint32 i, j, k;
	for (i = 0U; i < runtime->plugin_count; i++) {
		const AthrillDevicePlugin *plugin = runtime->plugins[i].plugin;
		if (strcmp(runtime->plugins[i].configured_compatible, compatible) != 0) {
			continue;
		}
		for (j = 0U; j < plugin->model_count; j++) {
			for (k = 0U; k < plugin->models[j].compatible_count; k++) {
				if (strcmp(plugin->models[j].compatibles[k], compatible) == 0) {
					*provider = plugin->plugin_name;
					return plugin->models[j].ops;
				}
			}
		}
	}
	return NULL;
}

static int model_ops_valid(const AthrillDeviceModelOps *ops)
{
	return ops != NULL && abi_header_ok(ops->abi_major, ops->abi_minor,
	                                    ops->struct_size, offsetof(AthrillDeviceModelOps, state)) &&
	       ops->model_name != NULL && ops->model_name[0] != 0 &&
	       ops->model_version != NULL && ops->model_version[0] != 0 &&
	       ops->create != NULL && ops->destroy != NULL &&
	       (ops->values == NULL ||
	        (abi_header_ok(ops->values->abi_major, ops->values->abi_minor,
	         ops->values->struct_size,
	         offsetof(AthrillDeviceValueProviderOps, actuator_output) +
	         sizeof(ops->values->actuator_output)) &&
	         ops->values->sensor_sample != NULL &&
	         ops->values->gps_sample != NULL &&
	         ops->values->actuator_output != NULL));
}

static int load_plugins(AthrillDeviceRuntime *runtime,
                        const AthrillDeviceBuildOptions *options)
{
	uint32 i, j;
	const char *independent = NULL;
	if (runtime->target_ops->host_value != NULL) {
		(void)runtime->target_ops->host_value(runtime->target, ATHRILL_DEVICE_INDEPENDENT_HOST_VALUE, &independent);
	}
	if (options->plugin_count == 0U) {
		return 0;
	}
	runtime->plugins = calloc(options->plugin_count, sizeof(*runtime->plugins));
	if (runtime->plugins == NULL) {
		return -1;
	}
	for (i = 0U; i < options->plugin_count; i++) {
		const AthrillDevicePlugin *plugin;
		const char *provider = NULL;
		void *handle;
		if (options->plugins[i].compatible == NULL || options->plugins[i].library_path == NULL) {
			error_line("plugin-config", "/", "DEVICE_CONFIG_DEVICE_PLUGIN", "empty-mapping");
			return -1;
		}
		if (builtin_for(options->plugins[i].compatible, &provider) != NULL) {
			error_line("plugin-override", "/", options->plugins[i].compatible, "built-in-compatible");
			return -1;
		}
		for (j = 0U; j < i; j++)
			if (strcmp(options->plugins[j].compatible,
			           options->plugins[i].compatible) == 0) {
				error_line("plugin-duplicate", "/", options->plugins[i].compatible, "duplicate-compatible");
				return -1;
			}
		handle = dlopen(options->plugins[i].library_path, RTLD_NOW | RTLD_LOCAL);
		if (handle == NULL) {
			error_line("plugin-open", "/", options->plugins[i].compatible, dlerror());
			return -1;
		}
		if (independent != NULL && strcmp(independent, "1") == 0) {
			const uint32 *capability = (const uint32 *)dlsym(handle, ATHRILL_DEVICE_MULTI_INSTANCE_SYMBOL);
			if (capability == NULL || *capability != 1U) {
				fprintf(stderr, "ERROR: DEVICE_CONFIG_DEVICE_PLUGIN_%u is unavailable for multiple machines\n", i);
				dlclose(handle);
				return -1;
			}
		}
		plugin = (const AthrillDevicePlugin *)dlsym(handle, "athrill_device_plugin_v1");
		if (plugin == NULL || plugin->magic != ATHRILL_DEVICE_PLUGIN_MAGIC ||
		    !abi_header_ok(plugin->abi_major, plugin->abi_minor, plugin->struct_size,
		                   sizeof(AthrillDevicePlugin)) || plugin->plugin_name == NULL ||
		    plugin->plugin_version == NULL || plugin->models == NULL || plugin->model_count == 0U) {
			dlclose(handle);
			error_line("plugin-abi", "/", options->plugins[i].compatible, "invalid-plugin-v1");
			return -1;
		}
		for (j = 0U; j < plugin->model_count; j++) {
			if (plugin->models[j].compatibles == NULL || plugin->models[j].compatible_count == 0U ||
			    !model_ops_valid(plugin->models[j].ops)) {
				dlclose(handle);
				error_line("plugin-model", "/", options->plugins[i].compatible, "invalid-model");
				return -1;
			}
		}
		runtime->plugins[i].handle = handle;
		runtime->plugins[i].plugin = plugin;
		runtime->plugins[i].configured_compatible = options->plugins[i].compatible;
		runtime->plugin_count++;
		if (plugin_for(runtime, options->plugins[i].compatible, &provider) == NULL) {
			error_line("plugin-compatible", "/", options->plugins[i].compatible, "not-exported");
			return -1;
		}
	}
	return 0;
}

static int load_dtb(const char *path, uint32 limit, uint8 **data, uint32 *size)
{
	FILE *file;
	long length;
	uint8 *buffer;
	size_t got;
	if (path == NULL || path[0] == 0) {
		return -1;
	}
	file = fopen(path, "rb");
	if (file == NULL) {
		error_line("open", "/", "dtb", strerror(errno));
		return -1;
	}
	if (fseek(file, 0, SEEK_END) != 0 || (length = ftell(file)) < 0 ||
	    fseek(file, 0, SEEK_SET) != 0) {
		fclose(file);
		error_line("read", "/", "dtb", "seek-failed");
		return -1;
	}
	if (length == 0 || (unsigned long)length > limit) {
		fclose(file);
		error_line("size", "/", "dtb", "outside-limit");
		return -1;
	}
	buffer = malloc((size_t)length + 8U);
	if (buffer == NULL) {
		fclose(file);
		return -1;
	}
	/* malloc alignment is sufficient for libfdt. */
	got = fread(buffer, 1U, (size_t)length, file);
	if (got != (size_t)length || fgetc(file) != EOF || ferror(file)) {
		free(buffer);
		fclose(file);
		error_line("read", "/", "dtb", "short-read");
		return -1;
	}
	fclose(file);
	*data = buffer;
	*size = (uint32)length;
	return 0;
}

static int inventory_nodes(AthrillDeviceRuntime *runtime,
                           const AthrillDeviceBuildOptions *options)
{
	int offset = -1, depth = 0, valid;
	uint32 count = 0U, i;
	while ((offset = fdt_next_node(runtime->dtb, offset, &depth)) >= 0) {
		count++;
	}
	if (count == 0U) {
		return -1;
	}
	runtime->nodes = calloc(count, sizeof(*runtime->nodes));
	if (runtime->nodes == NULL) {
		return -1;
	}
	runtime->node_count = count;
	offset = -1;
	depth = 0;
	i = 0U;
	while ((offset = fdt_next_node(runtime->dtb, offset, &depth)) >= 0) {
		NodeRecord *node = &runtime->nodes[i];
		int parent_offset;
		node->runtime = runtime;
		node->offset = offset;
		node->preorder = i;
		node->path = copy_path(runtime->dtb, offset);
		if (node->path == NULL) {
			return -1;
		}
		node->enabled = status_enabled(runtime->dtb, offset, &valid) ? TRUE : FALSE;
		if (!valid) {
			error_line("property", node->path, "status", "invalid-string");
			return -1;
		}
		node->phandle = fdt_get_phandle(runtime->dtb, offset);
		parent_offset = fdt_parent_offset(runtime->dtb, offset);
		node->parent_index = parent_offset >= 0 ? node_index_by_offset(runtime, parent_offset) : -1;
		if (node->parent_index >= 0 && !runtime->nodes[node->parent_index].enabled) {
			node->enabled = FALSE;
		}
		node->public_node.id = i + 1U;
		node->public_node.path = node->path;
		node->public_node.ops = &node_ops;
		node->public_node.context = node;
		i++;
	}
	for (i = 0U; i < count; i++) {
		uint32 j;
		if (runtime->nodes[i].phandle == 0U) {
			continue;
		}
		for (j = 0U; j < i; j++)
			if (runtime->nodes[j].phandle == runtime->nodes[i].phandle) {
				error_line("phandle", runtime->nodes[i].path, "phandle", "duplicate");
				return -1;
			}
	}
	(void)options;
	return 0;
}

/* A mailbox without framebuffer memory has no display. */
static int validate_screens(const AthrillDeviceRuntime *runtime)
{
	const char *screen = NULL;
	for (uint32 i = 0; i < runtime->node_count; i++) {
		const NodeRecord *node = &runtime->nodes[i];
		if (node->model != &athrill_device_st7586s_model &&
		    (node->model != &athrill_device_bcm2835_mailbox_model ||
		     !fdt_getprop(runtime->dtb, node->offset, "athrill,framebuffer-memory", NULL))) {
			continue;
		}
		if (screen) {
			fprintf(stderr, "Only one screen per board: %s and %s\n", screen, node->path);
			return -1;
		}
		screen = node->path;
	}
	return 0;
}

/* [ADV-DT-001] reject enabled compatible nodes that have no selected model */
static int select_models(AthrillDeviceRuntime *runtime,
                         const AthrillDeviceBuildOptions *options)
{
	uint32 i;
	for (i = 0U; i < runtime->node_count; i++) {
		NodeRecord *node = &runtime->nodes[i];
		const char *list;
		int length, at;
		if (!node->enabled) {
			continue;
		}
		list = fdt_getprop(runtime->dtb, node->offset, "compatible", &length);
		if (list == NULL) {
			node->structural = TRUE;
			continue;
		}
		if (!string_property_valid(list, length)) {
			error_line("property", node->path, "compatible", "invalid-string-list");
			return -1;
		}
		for (at = 0; at < length; at += (int)strlen(list + at) + 1) {
			const char *provider = NULL;
			const AthrillDeviceModelOps *model = plugin_for(runtime, list + at, &provider);
			if (model == NULL) {
				model = builtin_for(list + at, &provider);
			}
			if (model != NULL) {
				node->model = model;
				node->matched = list + at;
				node->provider_name = provider;
				break;
			}
			if (target_owns(options, list + at)) {
				node->structural = TRUE;
				node->matched = list + at;
				node->provider_name = "target";
				break;
			}
		}
		const AthrillDeviceTargetOps *ops = runtime->target_ops;
		if (node->model == NULL && !node->structural &&
		    ops->struct_size >= offsetof(AthrillDeviceTargetOps, owns_node) + sizeof(ops->owns_node) &&
		    ops->owns_node != NULL && ops->owns_node(runtime->target, &node->public_node)) {
			node->structural = TRUE;
			node->matched = list;
			node->provider_name = "target";
		}
		if (node->model == NULL && !node->structural && node->parent_index < 0) {
			node->structural = TRUE;
		}
		if (node->model == NULL && !node->structural &&
		    fdt_getprop(runtime->dtb, node->offset, "athrill,structural", NULL) != NULL) {
			node->structural = TRUE;
		}
		if (node->model == NULL && !node->structural) {
			if (strstr(list, "hakoniwa,sensor-instance") != NULL) {
				fprintf(stderr, "ERROR: sensor-host path=%s missing plugin; add: "
					"DEVICE_CONFIG_DEVICE_PLUGIN_1 hakoniwa%%2Csensor-instance="
					"<same library as DEVICE_CONFIG_DEVICE_PLUGIN_0>\n",
					node->path);
				return -1;
			}
			error_line("unmodelled", node->path, "compatible", "enabled-node");
			return -1;
		}
		node->public_node.matched_compatible = node->matched;
		if (node->model != NULL && !model_ops_valid(node->model)) {
			error_line("model-abi", node->path, "compatible", "invalid-model-ops");
			return -1;
		}
	}
	return 0;
}

static int sensor_host_configured(const AthrillDeviceBuildOptions *options)
{
	uint32 i;
	for (i = 0U; i < options->host_value_count; i++) {
		if (options->host_values[i].key != NULL &&
		    options->host_values[i].value != NULL &&
		    options->host_values[i].value[0] != 0 &&
		    strcmp(options->host_values[i].key,
		    "HAKO_SENSOR_DEVICE_SENSORS") == 0) {
			return 1;
		}
	}
	return 0;
}

static int sensor_chip_model(const AthrillDeviceModelOps *model)
{
	return model == &athrill_device_adis16470_model ||
		model == &athrill_device_bmi055_model ||
		model == &athrill_device_bosch_bmi088_accel_model ||
		model == &athrill_device_bosch_bmi088_gyro_model ||
		model == &athrill_device_icm42688p_model ||
		model == &athrill_device_icm45686_model ||
		model == &athrill_device_icm20689_model ||
		model == &athrill_device_ist8310_model ||
		model == &athrill_device_bmm150_model ||
		model == &athrill_device_ms5611_model ||
		model == &athrill_device_bosch_bmp388_model ||
		model == &athrill_device_icp201xx_model ||
		model == &athrill_device_ublox_m8_model;
}

static const NodeRecord *value_source_provider(const NodeRecord *node)
{
	const fdt32_t *cell;
	int length;
	int provider;
	cell = fdt_getprop(node->runtime->dtb, node->offset,
		"value-source", &length);
	if (cell == NULL || length != (int)sizeof(*cell)) {
		return NULL;
	}
	provider = node_index_by_phandle(node->runtime,
		fdt32_to_cpu(*cell));
	return provider >= 0 ? &node->runtime->nodes[provider] : NULL;
}

/* [ADV-SENSOR-HOST-001] [ADV-SENSOR-HOST-002] The sensor-host configuration
 * and the board wiring must describe the same per-chip pipeline. */
static int validate_sensor_host_wiring(AthrillDeviceRuntime *runtime,
	const AthrillDeviceBuildOptions *options)
{
	uint32 i;
	uint32 instance_count = 0U;
	uint32 instance_sources = 0U;
	for (i = 0U; i < runtime->node_count; i++) {
		const NodeRecord *node = &runtime->nodes[i];
		if (node->enabled && node->matched != NULL &&
		    strcmp(node->matched, "hakoniwa,sensor-instance") == 0) {
			instance_count++;
		}
	}
	for (i = 0U; i < runtime->node_count; i++) {
		const NodeRecord *node = &runtime->nodes[i];
		const NodeRecord *provider;
		if (!node->enabled || !sensor_chip_model(node->model)) {
			continue;
		}
		provider = value_source_provider(node);
		if (provider == NULL || provider->matched == NULL) {
			continue;
		}
		if (strcmp(provider->matched, "hakoniwa,sensor-instance") == 0) {
			instance_sources++;
		}
		else if (instance_count != 0U &&
		         strcmp(provider->matched, "hakoniwa,sensor-device") == 0) {
			fprintf(stderr, "ERROR: sensor-host chip %s value-source points to "
				"hakoniwa,sensor-device while hakoniwa,sensor-instance nodes exist\n",
				node->path);
			return -1;
		}
	}
	if (sensor_host_configured(options) && instance_sources == 0U) {
		fprintf(stderr, "ERROR: sensor-host HAKO_SENSOR_DEVICE_SENSORS is set, "
			"but no sensor chip value-source points to hakoniwa,sensor-instance\n");
		return -1;
	}
	return 0;
}

static int add_dependency(NodeRecord *node, uint32 provider)
{
	if (provider == node->preorder) {
		return -1;
	}
	if (node->dependencies[provider] == 0U) {
		node->dependencies[provider] = 1U;
		node->dependency_count++;
	}
	return 0;
}

static int provider_cells(AthrillDeviceRuntime *runtime, int provider,
                          const char *cell_property)
{
	const fdt32_t *p;
	int len;
	p = fdt_getprop(runtime->dtb, runtime->nodes[provider].offset, cell_property, &len);
	if (p == NULL || len != 4) {
		return -1;
	}
	return (int)fdt32_to_cpu(*p);
}

static const char *node_first_compatible(const NodeRecord *node)
{
	const char *compatible;
	int length;
	compatible = fdt_getprop(node->runtime->dtb, node->offset,
		"compatible", &length);
	return string_property_valid(compatible, length) ? compatible : NULL;
}

static int fill_provider(AthrillDeviceRuntime *runtime, int provider,
	uint32 cell_count, AthrillDeviceSpecifier *spec)
{
	NodeRecord *provider_node;
	if (provider < 0 || (uint32)provider >= runtime->node_count ||
	    !runtime->nodes[provider].enabled ||
	    cell_count > ATHRILL_DEVICE_MAX_SPEC_CELLS || spec == NULL) {
		return -1;
	}
	provider_node = &runtime->nodes[provider];
	memset(spec, 0, sizeof(*spec));
	spec->provider = provider_node->public_node.id;
	spec->provider_path = provider_node->path;
	spec->provider_compatible = node_first_compatible(provider_node);
	spec->cell_count = cell_count;
	return 0;
}

static int fill_specifier(AthrillDeviceRuntime *runtime, int provider,
	const fdt32_t *cells, uint32 cell_count, AthrillDeviceSpecifier *spec)
{
	if (fill_provider(runtime, provider, cell_count, spec) != 0) {
		return -1;
	}
	for (uint32 i = 0U; i < cell_count; i++) {
		spec->cells[i] = fdt32_to_cpu(cells[i]);
	}
	return 0;
}

static int decode_specifier(NodeRecord *node, const char *property,
	const char *cell_property, uint32 wanted, AthrillDeviceSpecifier *spec)
{
	AthrillDeviceRuntime *runtime = node->runtime;
	const fdt32_t *cells;
	int length, at = 0;
	uint32 current = 0U;
	cells = fdt_getprop(runtime->dtb, node->offset, property, &length);
	if (cells == NULL || length <= 0 || length % 4 != 0) {
		return -1;
	}
	while (at < length / 4) {
		int provider = node_index_by_phandle(runtime, fdt32_to_cpu(cells[at++]));
		int count;
		if (fdt32_to_cpu(cells[at - 1]) == 0 && strcmp(property, "io-channels") == 0) {
			if (current++ == wanted) {
				memset(spec, 0, sizeof(*spec));
				return 0;
			}
			continue;
		}
		if (provider < 0 || !runtime->nodes[provider].enabled) {
			return -1;
		}
		count = provider_cells(runtime, provider, cell_property);
		if (count < 0 || count > (int)ATHRILL_DEVICE_MAX_SPEC_CELLS ||
		    at + count > length / 4) {
			return -1;
		}
		if (current == wanted) {
			return fill_specifier(runtime, provider, cells + at,
				(uint32)count, spec);
		}
		current++;
		at += count;
	}
	return -1;
}

static int string_list_index(NodeRecord *node, const char *property,
	const char *name, uint32 fallback, uint32 *index)
{
	const char *list;
	int length, at;
	uint32 current = 0U;
	if (name == NULL || name[0] == 0) {
		*index = fallback;
		return 0;
	}
	list = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (!string_property_valid(list, length)) {
		return -1;
	}
	for (at = 0; at < length; at += (int)strlen(list + at) + 1) {
		if (strcmp(list + at, name) == 0) {
			*index = current;
			return 0;
		}
		current++;
	}
	return -1;
}

/* [ADV-DMA-005] decode each consumer DMA request against its controller */
static int decode_dma_specifier(NodeRecord *node, uint32 index,
	AthrillDeviceSpecifier *spec)
{
	const char *names;
	int length, at;
	uint32 current = 0U;

	if (decode_specifier(node, "dmas", "#dma-cells", index, spec) != 0) {
		return -1;
	}
	spec->index = index;
	spec->name = "";
	names = fdt_getprop(node->runtime->dtb, node->offset, "dma-names",
		&length);
	if (names == NULL) {
		return 0;
	}
	if (!string_property_valid(names, length)) {
		return -1;
	}
	for (at = 0; at < length; at += (int)strlen(names + at) + 1) {
		if (current == index) {
			spec->name = names + at;
			return 0;
		}
		current++;
	}
	return -1;
}

static int inherited_phandle_provider(NodeRecord *node, const char *property)
{
	AthrillDeviceRuntime *runtime = node->runtime;
	int current = (int)node->preorder;
	while (current >= 0) {
		const fdt32_t *p;
		int length;
		p = fdt_getprop(runtime->dtb, runtime->nodes[current].offset,
			property, &length);
		if (p != NULL) {
			if (length != 4) {
				return -1;
			}
			return node_index_by_phandle(runtime, fdt32_to_cpu(*p));
		}
		current = runtime->nodes[current].parent_index;
	}
	return -1;
}

static sint32 resolve_interrupt(NodeRecord *node, const AthrillDeviceSpecifier *spec,
	AthrillDeviceIrqLine *line)
{
	const NodeRecord *provider = &node->runtime->nodes[spec->provider - 1U];

	if (node->bus == NULL && provider->child_target_ops != NULL) {
		return provider->child_target_ops->irq_resolve(provider->child_target, spec, line);
	}
	return node->target_ops->irq_resolve != NULL ?
		node->target_ops->irq_resolve(node->target, spec, line) : -1;
}

static sint32 resource_resolve_interrupt(void *context, uint32 phandle, const uint32 *cells,
	uint32 cell_count, AthrillDeviceIrqLine *line)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	AthrillDeviceSpecifier spec;
	int provider = node_index_by_phandle(runtime, phandle);

	if (phandle == 0U || provider < 0 || cells == NULL || line == NULL ||
	    cell_count > ATHRILL_DEVICE_MAX_SPEC_CELLS ||
	    provider_cells(runtime, provider, "#interrupt-cells") != (int)cell_count) {
		return -1;
	}
	if (fill_provider(runtime, provider, cell_count, &spec) != 0) {
		return -1;
	}
	memcpy(spec.cells, cells, cell_count * sizeof(*cells));
	return resolve_interrupt(node, &spec, line);
}

static sint32 resource_get_interrupt(void *context, const char *name,
	uint32 index, AthrillDeviceIrqLine *line)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	AthrillDeviceSpecifier spec;
	const fdt32_t *cells;
	uint32 wanted;
	int length, provider, count;
	if (line == NULL || string_list_index(node, "interrupt-names", name,
		index, &wanted) != 0) {
		return -1;
	}
	if (fdt_getprop(runtime->dtb, node->offset,
		"interrupts-extended", NULL) != NULL) {
		if (decode_specifier(node, "interrupts-extended", "#interrupt-cells",
			wanted, &spec) != 0) {
			return -1;
		}
	} else {
		cells = fdt_getprop(runtime->dtb, node->offset, "interrupts", &length);
		provider = inherited_phandle_provider(node, "interrupt-parent");
		if (cells == NULL || provider < 0 || !runtime->nodes[provider].enabled ||
		    (count = provider_cells(runtime, provider, "#interrupt-cells")) <= 0 ||
		    count > (int)ATHRILL_DEVICE_MAX_SPEC_CELLS || length <= 0 ||
		    length % (count * 4) != 0 || wanted >= (uint32)(length / (count * 4)) ||
		    fill_specifier(runtime, provider, cells + wanted * (uint32)count,
			(uint32)count, &spec) != 0) {
			return -1;
		}
	}
	return resolve_interrupt(node, &spec, line);
}

/* ---- ABI 1.16: GPIO lines (ported from athrill-target-stm32's
 * device_tree.c line table: the same line identity and order) ---- */

/* The unit address of a node path (".../gpio@40020000"). */
static sint32 path_unit_address(const char *path, uint32 *address)
{
	const char *at;
	char *end;
	unsigned long value;
	if (path == NULL || (at = strrchr(path, '@')) == NULL || at[1] == 0) {
		return -1;
	}
	value = strtoul(at + 1, &end, 16);
	if (*end != 0 || value > 0xffffffffUL) {
		return -1;
	}
	*address = (uint32)value;
	return 0;
}

/* A line is the controller's unit address and the pin (cells[0]); the
 * flags cell describes the consumer, not the line. */
static uint64 gpio_handle(const char *provider_path, AthrillDeviceNodeId provider, uint32 pin)
{
	uint32 address;
	uint64 value;
	if (path_unit_address(provider_path, &address) == 0) {
		value = ((uint64)address << 16) ^ pin;
	} else {
		value = ((uint64)provider << 32) ^ pin;
	}
	return value != 0U ? value : 1U;
}

static RuntimeGpioLine *gpio_line_of(AthrillDeviceRuntime *runtime, uint64 handle,
	std_bool create)
{
	RuntimeGpioLine *grown;
	uint32 i;
	uint32 slot = (uint32)((handle ^ (handle >> 16) ^ (handle >> 32)) & (RUNTIME_GPIO_LINE_CACHE - 1U));

	if ((runtime->gpio_line_cache[slot].handle == handle) &&
	    (runtime->gpio_line_cache[slot].index < runtime->gpio_line_count) &&
	    (runtime->gpio_lines[runtime->gpio_line_cache[slot].index].handle == handle)) {
		return &runtime->gpio_lines[runtime->gpio_line_cache[slot].index];
	}
	for (i = 0U; i < runtime->gpio_line_count; i++) {
		if (runtime->gpio_lines[i].handle == handle) {
			runtime->gpio_line_cache[slot].handle = handle;
			runtime->gpio_line_cache[slot].index = i;
			return &runtime->gpio_lines[i];
		}
	}
	if (!create) {
		return NULL;
	}
	grown = realloc(runtime->gpio_lines, (runtime->gpio_line_count + 1U) * sizeof(*grown));
	if (grown == NULL) {
		return NULL;
	}
	runtime->gpio_lines = grown;
	grown[runtime->gpio_line_count].handle = handle;
	grown[runtime->gpio_line_count].level = FALSE;
	grown[runtime->gpio_line_count].outside = FALSE;
	grown[runtime->gpio_line_count].pulls = FALSE;
	grown[runtime->gpio_line_count].follower = NULL;
	grown[runtime->gpio_line_count].follower_instance = NULL;
	return &grown[runtime->gpio_line_count++];
}

static std_bool gpio_has_pulls(const AthrillDeviceModelOps *model)
{
	return model == &athrill_device_rp1_gpio_model ||
		model == &athrill_device_esp32c3_gpio_model ||
		model == &athrill_device_esp32s3_gpio_model;
}

static sint32 runtime_gpio_resolve(AthrillDeviceRuntime *runtime,
	const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	RuntimeGpioLine *g;

	if (spec == NULL || line == NULL || spec->cell_count == 0U) {
		return -1;
	}
	line->value = gpio_handle(spec->provider_path, spec->provider, spec->cells[0]);
	g = gpio_line_of(runtime, line->value, TRUE);
	if (g == NULL) {
		return -1;
	}
	if (spec->provider > 0U && spec->provider <= runtime->node_count
	    && gpio_has_pulls(runtime->nodes[spec->provider - 1U].model)) {
		g->pulls = TRUE;
	}
	return 0;
}

static sint32 runtime_gpio_drive(AthrillDeviceRuntime *runtime,
	AthrillDeviceGpioLine line, std_bool level)
{
	RuntimeGpioLine *g = gpio_line_of(runtime, line.value, FALSE);
	uint32 i;
	if (g == NULL) {
		return -1;
	}
	if (g->level == level && g->outside == level && (level || !g->pulls)) {
		return 0;
	}
	g->level = level;
	g->outside = level;
	for (i = 0U; i < runtime->gpio_subscriber_count; i++) {
		if (runtime->gpio_subscribers[i].handle == line.value) {
			runtime->gpio_subscribers[i].callback(runtime->gpio_subscribers[i].instance,
				level);
		}
	}
	return 0;
}

static sint32 resource_gpio_resolve(void *context, const AthrillDeviceSpecifier *spec,
	AthrillDeviceGpioLine *line)
{
	NodeRecord *node = context;
	return runtime_gpio_resolve(node->runtime, spec, line);
}

static sint32 resource_gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	NodeRecord *node = context;
	return runtime_gpio_drive(node->runtime, line, level);
}

static sint32 resource_gpio_read(void *context, AthrillDeviceGpioLine line, std_bool *level)
{
	NodeRecord *node = context;
	RuntimeGpioLine *g = gpio_line_of(node->runtime, line.value, FALSE);
	if (g == NULL || level == NULL) {
		return -1;
	}
	*level = g->level;
	return 0;
}

static sint32 resource_gpio_subscribe(void *context, AthrillDeviceGpioLine line,
	AthrillDeviceGpioEdge callback, void *instance)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	RuntimeGpioSubscriber *grown;
	if (callback == NULL || gpio_line_of(runtime, line.value, FALSE) == NULL) {
		return -1;
	}
	grown = realloc(runtime->gpio_subscribers,
		(runtime->gpio_subscriber_count + 1U) * sizeof(*grown));
	if (grown == NULL) {
		return -1;
	}
	runtime->gpio_subscribers = grown;
	grown[runtime->gpio_subscriber_count].handle = line.value;
	grown[runtime->gpio_subscriber_count].callback = callback;
	grown[runtime->gpio_subscriber_count].instance = instance;
	runtime->gpio_subscriber_count++;
	return 0;
}

/* ABI 1.17: a model takes the host's console input of a channel. */
static sint32 resource_console_listen(void *context, uint32 channel,
	sint32 (*receive)(void *instance, uint8 data), void *instance)
{
	NodeRecord *node = context;
	NodeRecord *previous;
	if (channel >= CONSOLE_CHANNELS || receive == NULL) {
		return -1;
	}
	/* The last listener owns the input even when every model is ticked. */
	previous = node->runtime->console_listener[channel];
	if (previous != NULL && previous->model == &athrill_device_pl011_uart_model) {
		athrill_device_pl011_release_console(previous->instance);
	}
	node->runtime->console_receive[channel] = receive;
	node->runtime->console_instance[channel] = instance;
	node->runtime->console_listener[channel] = node;
	return 0;
}

/* [ADV-GPIO-002] resolve the indexed GPIO tuple used for SPI chip select */
static sint32 resource_get_gpio(void *context, const char *property,
	uint32 index, AthrillDeviceGpioLine *line)
{
	NodeRecord *node = context;
	AthrillDeviceSpecifier spec;
	if (property == NULL || line == NULL ||
	    decode_specifier(node, property, "#gpio-cells", index, &spec) != 0) {
		return -1;
	}
	return runtime_gpio_resolve(node->runtime, &spec, line);
}

/* [ADV-SPI-006] decode a named DMA tuple through the public target resolver */
/* [ADV-UART-006] decode a named DMA tuple through the public target resolver */
static sint32 resource_get_dma(void *context, const char *name, uint32 index,
	AthrillDeviceDmaChannel *channel)
{
	NodeRecord *node = context;
	AthrillDeviceSpecifier spec;
	uint32 wanted;
	if (channel == NULL || string_list_index(node, "dma-names", name, index,
		&wanted) != 0 || decode_dma_specifier(node, wanted, &spec) != 0 ||
	    node->runtime->target_ops->dma_resolve == NULL) {
		return -1;
	}
	if (wanted < node->dma_channel_count) {
		*channel = node->dma_channels[wanted];
		return 0;
	}
	return node->runtime->target_ops->dma_resolve(node->runtime->target,
		&spec, channel);
}

static sint32 resource_get_pwm(void *context, const char *property,
	uint32 index, AthrillDevicePwmChannel *channel)
{
	NodeRecord *node = context;
	NodeRecord *provider, *timer;
	AthrillDeviceSpecifier spec;
	if (property == NULL || channel == NULL ||
	    decode_specifier(node, property, "#pwm-cells", index, &spec) != 0 ||
	    spec.provider == 0U || spec.provider > node->runtime->node_count ||
	    spec.cell_count == 0U) {
		return -1;
	}
	provider = &node->runtime->nodes[spec.provider - 1U];
	/* A controller may own the PWM specifier itself or expose a child. */
	timer = provider;
	if (provider->model == NULL || provider->model->pwm == NULL) {
		if (provider->parent_index < 0) {
			return -1;
		}
		timer = &node->runtime->nodes[provider->parent_index];
	}
	if (!provider->enabled || !timer->enabled || !timer->created ||
	    timer->model->pwm == NULL) {
		return -1;
	}
	channel->ops = timer->model->pwm;
	channel->instance = timer->instance;
	channel->channel = spec.cells[0];
#ifdef ATHRILL_DEVICE_TICK_SKIP
	add_tick_dependent(timer, node);	/* node samples the timer's PWM */
#endif
	return 0;
}

static NodeRecord *phandle_provider(NodeRecord *node, const char *property)
{
	const fdt32_t *cell;
	int length;
	int provider_index;

	if (!property) {
		return NULL;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 ||
	    (provider_index = node_index_by_phandle(node->runtime, fdt32_to_cpu(*cell))) < 0) {
		return NULL;
	}
	NodeRecord *provider = &node->runtime->nodes[provider_index];

	return provider->enabled && provider->created && provider->model ? provider : NULL;
}

static sint32 resource_get_value_source(void *context, const char *property,
	AthrillDeviceValueSource *source)
{
	NodeRecord *provider = phandle_provider(context, property);

	if (!source || !provider || !provider->model->values) {
		return -1;
	}
	source->ops = provider->model->values;
	source->instance = provider->instance;
	return 0;
}

static sint32 resource_get_reset_controller(void *context, const char *property,
	AthrillDeviceResetController *out)
{
	NodeRecord *provider = phandle_provider(context, property);

	if (!out || !provider || provider->model->abi_minor < 38U ||
	    provider->model->struct_size < offsetof(AthrillDeviceModelOps, reset_controller) +
	                                   sizeof(provider->model->reset_controller)) {
		return -1;
	}
	const AthrillDeviceResetControllerOps *ops = provider->model->reset_controller;

	if (!ops || !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size, sizeof(*ops)) ||
	    ops->abi_minor < 38U || !ops->request) {
		return -1;
	}
	out->ops = ops;
	out->instance = provider->instance;
	return 0;
}

/* [ADV-SPI-002] expose only enabled children successfully bound to this controller */
static sint32 resource_get_spi_child(void *context, uint32 index,
	AthrillDeviceSpiEndpoint *endpoint)
{
	NodeRecord *node = context;
	uint32 i;
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		const fdt32_t *reg;
		int length;
		reg = fdt_getprop(node->runtime->dtb, child->offset, "reg", &length);
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->spi_bound && reg != NULL && length == 4 &&
		    fdt32_to_cpu(*reg) == index) {
			*endpoint = child->spi_endpoint;
			return 0;
		}
	}
	return -1;
}

/* [ADV-I2C-002] expose only enabled children bound at this controller address */
static sint32 resource_get_i2c_child(void *context, uint16 address,
	AthrillDeviceI2cEndpoint *endpoint)
{
	NodeRecord *node = context;
	uint32 i;
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		const fdt32_t *reg;
		int length;
		reg = fdt_getprop(node->runtime->dtb, child->offset, "reg", &length);
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->i2c_bound && reg != NULL && length == 4 &&
		    fdt32_to_cpu(*reg) == address) {
			*endpoint = child->i2c_endpoint;
			return 0;
		}
	}
	return -1;
}

/* The child of a native I2C controller at an address, for the controller. */
static sint32 resource_get_i2c_peripheral(void *context, uint16 address,
	const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	NodeRecord *node = context;
	uint32 i;
	if (ops == NULL || instance == NULL) {
		return -1;
	}
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		const fdt32_t *reg;
		int length;
		reg = fdt_getprop(node->runtime->dtb, child->offset, "reg", &length);
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->i2c_native && reg != NULL && length == 4 &&
		    fdt32_to_cpu(*reg) == address) {
			*ops = child->model->i2c;
			*instance = child->instance;
			return 0;
		}
	}
	return -1;
}

/* The child of a native SPI controller at a chip select, for the controller. */
static sint32 resource_get_spi_peripheral(void *context, uint32 chip_select,
	const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	NodeRecord *node = context;
	uint32 i;
	if (ops == NULL || instance == NULL) {
		return -1;
	}
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		const fdt32_t *reg;
		int length;
		reg = fdt_getprop(node->runtime->dtb, child->offset, "reg", &length);
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->spi_native && reg != NULL && length == 4 &&
		    fdt32_to_cpu(*reg) == chip_select) {
			*ops = child->model->spi;
			*instance = child->instance;
			return 0;
		}
	}
	return -1;
}

static sint32 resource_watch_gpio(void *context, AthrillDeviceGpioLine line,
	AthrillDeviceGpioEdge callback, void *instance)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	GpioWatch *grown;
	if (callback == NULL) {
		return -1;
	}
	grown = realloc(runtime->gpio_watches,
		(runtime->gpio_watch_count + 1U) * sizeof(*grown));
	if (grown == NULL) {
		return -1;
	}
	runtime->gpio_watches = grown;
	grown[runtime->gpio_watch_count].line = line;
	grown[runtime->gpio_watch_count].callback = callback;
	grown[runtime->gpio_watch_count].instance = instance;
	grown[runtime->gpio_watch_count].owner = node->preorder;
	grown[runtime->gpio_watch_count].level = FALSE;
	runtime->gpio_watch_count++;
	return 0;
}

/* One follower per line: the interrupt controller that senses outputs too. */
sint32 athrill_device_gpio_follow_output(const AthrillDeviceNode *node, AthrillDeviceGpioLine line,
	AthrillDeviceGpioEdge callback, void *instance)
{
	RuntimeGpioLine *g;
	if (node->ops != &node_ops) {
		return -1;
	}
	g = gpio_line_of(((NodeRecord *)node->context)->runtime, line.value, FALSE);
	if (g == NULL || g->follower != NULL) {
		return -1;
	}
	g->follower = callback;
	g->follower_instance = instance;
	return 0;
}

static sint32 resource_publish_gpio_outputs(void *context,
	const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	uint32 i, w;
	if (lines == NULL || count == 0U || count > 32U) {
		return -1;
	}
	for (i = 0U; i < count; i++) {
		std_bool level = ((levels >> i) & 1U) != 0U;
		RuntimeGpioLine *g = gpio_line_of(runtime, lines[i].value, FALSE);
		/* an output's level, as the target's line table kept it (its
		 * subscribers are told only of driven inputs) */
		if (g != NULL && g->level != level) {
			AthrillDeviceGpioEdge follower = g->follower;
			void *instance = g->follower_instance;
			g->level = level;
			if (follower != NULL) {
				follower(instance, level);
			}
		}
		for (w = 0U; w < runtime->gpio_watch_count; w++) {
			GpioWatch *watch = &runtime->gpio_watches[w];
			if (watch->line.value == lines[i].value && watch->level != level) {
				watch->level = level;
				watch->callback(watch->instance, level);
			}
		}
	}
	return 0;
}

/* The index-th child of a native UART controller, for the controller. */
static sint32 resource_get_uart_peripheral(void *context, uint32 index,
	const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	NodeRecord *node = context;
	uint32 i, current = 0U;
	if (ops == NULL || instance == NULL) {
		return -1;
	}
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->uart_native) {
			const AthrillDeviceUartLineOps *line = athrill_device_uart_line_ops(child->model->uart);
			if (line && !line->line_state(child->instance).baud) {
				continue;
			}
			if (current == index) {
				*ops = child->model->uart;
				*instance = child->instance;
				return 0;
			}
			current++;
		}
	}
	return -1;
}

static sint32 resource_uart_listen(void *context,
	sint32 (*receive)(void *instance, uint8 data), void *instance)
{
	NodeRecord *node = context;
	if (receive == NULL) {
		return -1;
	}
	node->uart_receive = receive;
	node->uart_receive_instance = instance;
	return 0;
}

/* A UART child's byte to its controller: the controller model, or the target. */
static sint32 resource_uart_send(void *context, uint8 data)
{
	NodeRecord *node = context;
	NodeRecord *parent;
	if (node->uart_native && node->parent_index >= 0) {
		parent = &node->runtime->nodes[node->parent_index];
		if (parent->model == &athrill_device_am1808_mcasp_model) {
			return node->uart_receive(node->uart_receive_instance, data);
		}
		return parent->uart_receive != NULL ?
			parent->uart_receive(parent->uart_receive_instance, data) : -1;
	}
	return node->runtime->target_ops->uart_send_from_node != NULL ?
		node->runtime->target_ops->uart_send_from_node(node->runtime->target,
			node->public_node.id, data) : -1;
}

sint32 athrill_uart_peer_set_baud(const AthrillDeviceNode *node, uint32 baud)
{
	const NodeRecord *peer;
	if (!node || node->ops != &node_ops) {
		return -1;
	}
	peer = node->context;
	if (!peer->uart_native || peer->parent_index < 0 ||
	    peer->runtime->nodes[peer->parent_index].model != &athrill_device_am1808_mcasp_model) {
		return -1;
	}
	return mcasp_baud(peer->uart_receive_instance, baud);
}

static int specifier_count(NodeRecord *node, const char *property,
	const char *cell_property, uint32 *result);
static int native_controller(const NodeRecord *controller);

static std_bool has_dma_stream(const AthrillDeviceDmaProviderOps *ops)
{
	return ops != NULL && ops->struct_size >= offsetof(AthrillDeviceDmaProviderOps, stream) + sizeof(ops->stream) &&
	       ops->stream != NULL;
}

/* ABI 1.14: a DMA controller or request router model takes its lines. */
static sint32 resource_dma_provide(void *context,
	const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || !abi_header_ok(ops->abi_major, ops->abi_minor,
	    ops->struct_size, offsetof(AthrillDeviceDmaProviderOps, stream)) ||
	    (ops->request == NULL && !has_dma_stream(ops)) ||
	    fdt_getprop(node->runtime->dtb, node->offset, "#dma-cells", NULL) == NULL ||
	    node->dma_provider != NULL) {
		return -1;
	}
	node->dma_provider = ops;
	node->dma_provider_instance = instance;
	return 0;
}

/* ABI 1.14: a requester's request named name, on every dmas tuple of that
 * name: to the provider model, else to the target. */
/* The node's dmas tuples, decoded from the DTB at the first request: a
 * request changes on every frame of a DMA transfer, so it must not read the
 * DTB each time. */
static sint32 decode_dma_tuples(NodeRecord *node)
{
	AthrillDeviceSpecifier spec;
	uint32 count, index, i;
	if (node->dma_tuples_decoded) {
		return 0;
	}
	if (specifier_count(node, "dmas", "#dma-cells", &count) != 0) {
		return -1;
	}
	node->dma_tuples = count != 0U ? calloc(count, sizeof(*node->dma_tuples)) : NULL;
	if (count != 0U && node->dma_tuples == NULL) {
		return -1;
	}
	for (index = 0U; index < count; index++) {
		DmaTuple *t = &node->dma_tuples[index];
		if (decode_dma_specifier(node, index, &spec) != 0 ||
		    spec.provider == 0U || spec.provider > node->runtime->node_count) {
			return -1;
		}
		t->name = spec.name;
		t->provider = spec.provider;
		t->line.requester = node->public_node.id;
		t->line.index = index;
		t->line.cell_count = spec.cell_count;
		for (i = 0U; i < spec.cell_count && i < ATHRILL_DEVICE_MAX_SPEC_CELLS; i++) {
			t->line.cells[i] = spec.cells[i];
		}
	}
	node->dma_tuple_count = count;
	node->dma_tuples_decoded = TRUE;
	return 0;
}

static sint32 resource_dma_request(void *context, const char *name,
	std_bool asserted)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	uint32 index, matched = 0U;
	sint32 result = 0;
	if (name == NULL || name[0] == 0 || decode_dma_tuples(node) != 0) {
		return -1;
	}
	for (index = 0U; index < node->dma_tuple_count; index++) {
		const DmaTuple *t = &node->dma_tuples[index];
		NodeRecord *provider;
		if (strcmp(t->name, name) != 0) {
			continue;
		}
		matched++;
		provider = &runtime->nodes[t->provider - 1U];
		if (provider->dma_provider != NULL) {
			if (provider->dma_provider->request == NULL ||
			    provider->dma_provider->request(provider->dma_provider_instance,
			    &t->line, asserted) != 0) {
				result = -1;
			}
		} else if (runtime->target_ops->dma_request != NULL &&
		           index < node->dma_channel_count) {
			if (runtime->target_ops->dma_request(runtime->target,
			    node->dma_channels[index], asserted) != 0) {
				result = -1;
			}
		}
	}
	return matched != 0U ? result : -1;
}

/* Resolve the whole name before moving any bytes. */
static sint32 resource_dma_stream(void *context, const char *name, void *data,
	uint32 length, std_bool to_memory, std_bool last)
{
	NodeRecord *node = context;
	const DmaTuple *match = NULL;

	if (name == NULL || name[0] == 0 || decode_dma_tuples(node) != 0) {
		return -1;
	}
	for (uint32 i = 0; i < node->dma_tuple_count; i++) {
		const DmaTuple *tuple = &node->dma_tuples[i];

		if (strcmp(tuple->name, name) == 0) {
			if (match != NULL) {
				return -1;
			}
			match = tuple;
		}
	}
	if (match == NULL) {
		return -1;
	}
	NodeRecord *provider = &node->runtime->nodes[match->provider - 1U];

	if (!has_dma_stream(provider->dma_provider)) {
		return -1;
	}
	return provider->dma_provider->stream(provider->dma_provider_instance, &match->line,
		data, length, to_memory, last);
}

/* ABI 1.14: for a request router, its index-th dma-masters entry. */
static sint32 resource_get_dma_master(void *context, uint32 index,
	const AthrillDeviceDmaProviderOps **ops, void **instance,
	AthrillDeviceNodeId *master, uint32 *request_count)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	const fdt32_t *masters, *requests;
	int length, found;
	NodeRecord *record;
	if (ops == NULL || instance == NULL) {
		return -1;
	}
	masters = fdt_getprop(runtime->dtb, node->offset, "dma-masters", &length);
	if (masters == NULL || length <= 0 || length % 4 != 0 ||
	    index >= (uint32)length / 4U) {
		return -1;
	}
	found = node_index_by_phandle(runtime, fdt32_to_cpu(masters[index]));
	if (found < 0) {
		return -1;
	}
	record = &runtime->nodes[found];
	if (!record->enabled || record->dma_provider == NULL) {
		return -1;
	}
	requests = fdt_getprop(runtime->dtb, record->offset, "dma-requests", &length);
	if (request_count != NULL) {
		if (requests == NULL || length != 4) {
			return -1;
		}
		*request_count = fdt32_to_cpu(*requests);
	}
	if (master != NULL) {
		*master = record->public_node.id;
	}
	*ops = record->dma_provider;
	*instance = record->dma_provider_instance;
	return 0;
}

/* [ADV-SD-004] ABI 1.15: a card model offers its card to its controller. */
static sint32 resource_sd_card_provide(void *context, const void *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || node->sd_card_ops != NULL || node->parent_index < 0) {
		return -1;
	}
	node->sd_card_ops = ops;
	node->sd_card_instance = instance;
	fprintf(stderr, "DEVICE_SD_CARD controller=%s card=%s\n",
		node->runtime->nodes[node->parent_index].path, node->path);
	return 0;
}

/* ABI 1.15: for a controller, the card of an enabled child. */
static sint32 resource_get_sd_card(void *context, const void **ops, void **instance)
{
	NodeRecord *node = context;
	uint32 i;
	if (ops == NULL || instance == NULL) {
		return -1;
	}
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->sd_card_ops != NULL) {
			*ops = child->sd_card_ops;
			*instance = child->sd_card_instance;
			return 0;
		}
	}
	return -1;
}

/* The parent connects first. Reserve its single link when the child connects. */
static sint32 resource_pci_function_provide(void *context, const void *ops, void *instance)
{
	NodeRecord *node = context;
	NodeRecord *parent;

	if (node->parent_index < 0 || ops == NULL || instance == NULL) {
		return -1;
	}
	parent = &node->runtime->nodes[node->parent_index];
	if (parent->pci_function_ops != NULL) {
		return -1;
	}
	parent->pci_function_ops = ops;
	parent->pci_function_instance = instance;
	return 0;
}

static sint32 resource_get_pci_function(void *context, const void **ops, void **instance)
{
	NodeRecord *node = context;

	if (ops == NULL || instance == NULL || node->pci_function_ops == NULL) {
		return -1;
	}
	*ops = node->pci_function_ops;
	*instance = node->pci_function_instance;
	return 0;
}

/* ABI 1.20: a fault model offers its operations (once, from connect). */
static sint32 resource_esc_fault_provide(void *context,
	const AthrillDeviceEscFaultOps *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || node->esc_fault_ops != NULL ||
	    !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size,
	                   sizeof(AthrillDeviceEscFaultOps)) ||
	    ops->command == NULL || ops->telemetry == NULL) {
		return -1;
	}
	node->esc_fault_ops = ops;
	node->esc_fault_instance = instance;
	fprintf(stderr, "DEVICE_ESC_FAULT provider=%s\n", node->path);
	return 0;
}

/* ABI 1.20: for an ESC, the fault model its phandle property names. */
static sint32 resource_get_esc_fault(void *context, const char *property,
	const AthrillDeviceEscFaultOps **ops, void **instance)
{
	NodeRecord *node = context;
	const fdt32_t *cell;
	NodeRecord *provider;
	int length;
	int provider_index;
	if (property == NULL || ops == NULL || instance == NULL) {
		return -1;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 ||
	    (provider_index = node_index_by_phandle(node->runtime,
		fdt32_to_cpu(*cell))) < 0) {
		return -1;
	}
	provider = &node->runtime->nodes[provider_index];
	if (!provider->enabled || provider->esc_fault_ops == NULL) {
		return -1;
	}
	*ops = provider->esc_fault_ops;
	*instance = provider->esc_fault_instance;
	return 0;
}

/* ABI 1.21: a value source offers its motors' state (once, from connect). */
static sint32 resource_motor_status_provide(void *context,
	const AthrillDeviceMotorStatusOps *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || node->motor_status_ops != NULL ||
	    !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size,
	                   sizeof(AthrillDeviceMotorStatusOps)) ||
	    ops->motor_status == NULL) {
		return -1;
	}
	node->motor_status_ops = ops;
	node->motor_status_instance = instance;
	fprintf(stderr, "DEVICE_MOTOR_STATUS provider=%s\n", node->path);
	return 0;
}

/* ABI 1.21: for a consumer, the motor state of the node its property names. */
static sint32 resource_get_motor_status(void *context, const char *property,
	const AthrillDeviceMotorStatusOps **ops, void **instance)
{
	NodeRecord *node = context;
	const fdt32_t *cell;
	NodeRecord *provider;
	int length;
	int provider_index;
	if (property == NULL || ops == NULL || instance == NULL) {
		return -1;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 ||
	    (provider_index = node_index_by_phandle(node->runtime,
		fdt32_to_cpu(*cell))) < 0) {
		return -1;
	}
	provider = &node->runtime->nodes[provider_index];
	if (!provider->enabled || provider->motor_status_ops == NULL) {
		return -1;
	}
	*ops = provider->motor_status_ops;
	*instance = provider->motor_status_instance;
	return 0;
}

/* ABI 1.22: a value source takes chips' sample periods (once, from connect). */
static sint32 resource_sample_period_provide(void *context,
	const AthrillDeviceSamplePeriodOps *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || node->sample_period_ops != NULL ||
	    !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size,
	                   sizeof(AthrillDeviceSamplePeriodOps)) ||
	    ops->sample_period == NULL) {
		return -1;
	}
	node->sample_period_ops = ops;
	node->sample_period_instance = instance;
	return 0;
}

/* ABI 1.22: for a chip, the sample-period table of the node its property names. */
static sint32 resource_get_sample_period(void *context, const char *property,
	const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	NodeRecord *node = context;
	const fdt32_t *cell;
	NodeRecord *provider;
	int length;
	int provider_index;
	if (property == NULL || ops == NULL || instance == NULL) {
		return -1;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 ||
	    (provider_index = node_index_by_phandle(node->runtime,
		fdt32_to_cpu(*cell))) < 0) {
		return -1;
	}
	provider = &node->runtime->nodes[provider_index];
	if (!provider->enabled || provider->sample_period_ops == NULL) {
		return -1;
	}
	*ops = provider->sample_period_ops;
	*instance = provider->sample_period_instance;
	return 0;
}

/* ABI 1.26: a value source offers voltages (once, from connect). */
static sint32 resource_analog_input_provide(void *context,
	const AthrillDeviceAnalogInputOps *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || node->analog_input_ops != NULL ||
	    !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size,
	                   sizeof(AthrillDeviceAnalogInputOps)) ||
	    ops->analog_input == NULL) {
		return -1;
	}
	node->analog_input_ops = ops;
	node->analog_input_instance = instance;
	return 0;
}

/* ABI 1.26: for an A/D converter, the voltages of the node its property names. */
static sint32 resource_get_analog_input(void *context, const char *property,
	const AthrillDeviceAnalogInputOps **ops, void **instance)
{
	NodeRecord *node = context;
	const fdt32_t *cell;
	NodeRecord *provider;
	int length;
	int provider_index;
	if (property == NULL || ops == NULL || instance == NULL) {
		return -1;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 ||
	    (provider_index = node_index_by_phandle(node->runtime,
		fdt32_to_cpu(*cell))) < 0) {
		return -1;
	}
	provider = &node->runtime->nodes[provider_index];
	if (!provider->enabled || provider->analog_input_ops == NULL) {
		return -1;
	}
	*ops = provider->analog_input_ops;
	*instance = provider->analog_input_instance;
	return 0;
}

static sint32 resource_get_analog_channel(void *context, uint32 index, uint32 *channel,
	const AthrillDeviceAnalogInputOps **ops, void **instance)
{
	NodeRecord *node = context;
	AthrillDeviceSpecifier spec;
	if (!channel || !ops || !instance) {
		return -1;
	}
	if (decode_specifier(node, "io-channels", "#io-channel-cells", index, &spec) != 0) {
		return 1;
	}
	if (!spec.provider) {
		*ops = NULL;
		*instance = NULL;
		*channel = 0;
		return 0;
	}
	NodeRecord *provider = &node->runtime->nodes[spec.provider - 1];
	if (spec.cell_count != 1) {
		return -1;
	}
	*channel = spec.cells[0];
	*ops = provider->analog_input_ops;
	*instance = provider->analog_input_instance;
	return 0;
}

static sint32 resource_ev3_input_provide(void *context, const AthrillDeviceEv3InputOps *ops,
	void *instance)
{
	NodeRecord *node = context;
	if (!ops || node->ev3_input_ops || ops->abi_major != ATHRILL_DEVICE_ABI_MAJOR ||
	    ops->abi_minor < 35 || ops->struct_size < offsetof(AthrillDeviceEv3InputOps, next_change) ||
	    !ops->sample_at) {
		return -1;
	}
	node->ev3_input_ops = ops;
	node->ev3_input_instance = instance;
	return 0;
}

static sint32 resource_get_ev3_input(void *context, const char *property,
	const AthrillDeviceEv3InputOps **ops, void **instance)
{
	NodeRecord *node = context;
	if (!property || !ops || !instance || strcmp(property, "value-source") != 0) {
		return -1;
	}
	const NodeRecord *provider = value_source_provider(node);
	if (!provider || !provider->enabled || !provider->ev3_input_ops) {
		return -1;
	}
	*ops = provider->ev3_input_ops;
	*instance = provider->ev3_input_instance;
	return 0;
}

static sint32 resource_input_provide(void *context,
	const AthrillDeviceInputOps *ops, void *instance)
{
	NodeRecord *node = context;

	if (ops == NULL || node->input_ops != NULL ||
	    !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size,
	                   sizeof(AthrillDeviceInputOps)) ||
	    ops->key == NULL || ops->pointer == NULL) {
		return -1;
	}
	node->input_ops = ops;
	node->input_instance = instance;
	return 0;
}

static sint32 resource_get_input(void *context, const char *property,
	const AthrillDeviceInputOps **ops, void **instance)
{
	NodeRecord *node = context;
	const fdt32_t *cell;
	NodeRecord *provider;
	int length;
	int index;

	if (property == NULL || ops == NULL || instance == NULL) {
		return -1;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 || fdt32_to_cpu(*cell) == 0U) {
		return -1;
	}
	index = node_index_by_phandle(node->runtime, fdt32_to_cpu(*cell));
	if (index < 0) {
		return -1;
	}
	provider = &node->runtime->nodes[index];
	if (!provider->enabled || provider->input_ops == NULL) {
		return -1;
	}
	*ops = provider->input_ops;
	*instance = provider->input_instance;
	return 0;
}

/* ABI 1.28: a value source offers the scans of a LiDAR (once, from connect). */
static sint32 resource_range_scan_provide(void *context,
	const AthrillDeviceRangeScanOps *ops, void *instance)
{
	NodeRecord *node = context;
	if (ops == NULL || node->range_scan_ops != NULL ||
	    !abi_header_ok(ops->abi_major, ops->abi_minor, ops->struct_size,
	                   sizeof(AthrillDeviceRangeScanOps)) ||
	    ops->range_scan == NULL) {
		return -1;
	}
	node->range_scan_ops = ops;
	node->range_scan_instance = instance;
	return 0;
}

/* ABI 1.28: for the model of a LiDAR, the scans of the node its property names. */
static sint32 resource_get_range_scan(void *context, const char *property,
	const AthrillDeviceRangeScanOps **ops, void **instance)
{
	NodeRecord *node = context;
	const fdt32_t *cell;
	NodeRecord *provider;
	int length;
	int provider_index;
	if (property == NULL || ops == NULL || instance == NULL) {
		return -1;
	}
	cell = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cell == NULL || length != 4 ||
	    (provider_index = node_index_by_phandle(node->runtime,
		fdt32_to_cpu(*cell))) < 0) {
		return -1;
	}
	provider = &node->runtime->nodes[provider_index];
	if (!provider->enabled || provider->range_scan_ops == NULL) {
		return -1;
	}
	*ops = provider->range_scan_ops;
	*instance = provider->range_scan_instance;
	return 0;
}

/* [ADV-UART-002] expose only enabled children bound to this controller */
/* SPI children have a chip select instead of a memory window. Use the
 * controller's address and the select in a separate address space. The
 * only child of a UART and the ports of a USB host have their own spaces. */
static int port_address(NodeRecord *node, uint64 *address)
{
	if (node->window_count != 0U) {
		*address = node->windows[0].address;
		return 0;
	}
	if (node->spi_bound) {
		const NodeRecord *parent = &node->runtime->nodes[node->parent_index];
		uint32 select;

		if (parent->window_count != 0U && parent->windows[0].address < (1ULL << 46) &&
		    node_get_u32(node, "reg", 0U, &select) == 0 && select <= UINT16_MAX) {
			*address = (1ULL << 63) | (parent->windows[0].address << 16) | select;
			return 0;
		}
	}
	if (node->usb_device != NULL) {
		const NodeRecord *parent = &node->runtime->nodes[node->parent_index];

		if (parent->window_count != 0U && parent->windows[0].address < (1ULL << 58)) {
			*address = (1ULL << 61) | (parent->windows[0].address << 3) | (node->usb_port - 1U);
			return 0;
		}
	}
	if (node->uart_bound) {
		const NodeRecord *parent = &node->runtime->nodes[node->parent_index];

		if (parent->window_count != 0U && parent->windows[0].address < (1ULL << 62)) {
			*address = (1ULL << 62) | parent->windows[0].address;
			return 0;
		}
	}
	return -1;
}

static sint32 resource_get_usb_child(void *context, uint32 port, AthrillDeviceUsbDevice **device)
{
	NodeRecord *node = context;

	for (uint32 i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];

		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->usb_device != NULL && child->usb_port == port) {
			*device = child->usb_device;
			return 0;
		}
	}
	return -1;
}

/* ABI 1.27: the node's port on the bus that its athrill,bus names. */
static sint32 resource_bus_connect(void *context, AthrillDeviceBusKind kind,
	const AthrillDeviceBusListenerOps *listener, void *instance)
{
	NodeRecord *node = context;
	BusPorts *ports = &node->runtime->bus_ports;
	uint64 address;
	const char *name;
	int length;

	name = fdt_getprop(node->runtime->dtb, node->offset, "athrill,bus", &length);
	if (name == NULL || ports->bus.ops == NULL) {
		return 0;
	}
	if (!string_property_valid(name, length) || (int)strlen(name) + 1 != length || name[0] == 0) {
		error_line("bus", node->path, "athrill,bus", "expected-one-name");
		return -1;
	}
	if (listener == NULL || listener->received == NULL || port_address(node, &address) != 0 || node->bus_connected ||
	    ports->rate.hz == 0U) {
		error_line("bus", node->path, "athrill,bus", "model-does-not-fit");
		return -1;
	}
	if (athrill_bus_ports_open(ports, name, address, kind, listener, instance, &node->bus_port) != 0) {
		return -1;
	}
	node->bus_connected = TRUE;
	return 1;
}

static uint64 resource_bus_submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;

	return athrill_bus_ports_submit(&runtime->bus_ports, node->bus_port,
		runtime->target_ops->time_now(runtime->target), from, length, frame);
}

static void resource_bus_cancel(void *context, uint64 request)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;
	BusPorts *ports = &runtime->bus_ports;
	const uint64 now = runtime->target_ops->time_now(runtime->target);

	ports->bus.ops->cancel(ports->ports[node->bus_port].port, athrill_clock_to_time(ports->rate, now), request);
}

static void resource_bus_set_state(void *context, uint32 state)
{
	NodeRecord *node = context;
	AthrillDeviceRuntime *runtime = node->runtime;

	athrill_bus_ports_set_state(&runtime->bus_ports, node->bus_port,
		runtime->target_ops->time_now(runtime->target), state);
}

/* ABI 1.29: the speed of the node's bus. */
static uint64 resource_bus_bits_per_second(void *context)
{
	NodeRecord *node = context;

	return athrill_bus_ports_bits_per_second(&node->runtime->bus_ports, node->bus_port);
}

/* ABI 1.32: when the frame that the node's listener is being given started. */
static uint64 resource_bus_frame_start(void *context)
{
	NodeRecord *node = context;

	return node->bus_connected ? athrill_bus_ports_frame_start(&node->runtime->bus_ports, node->bus_port) :
		ATHRILL_DEVICE_NO_EVENT;
}

/* ABI 1.27: the rate of a clock that has a clock-frequency. */
static sint32 resource_get_fixed_clock(void *context, uint32 index, uint64 *frequency_hz)
{
	NodeRecord *node = context;
	AthrillDeviceSpecifier spec;
	uint32 value;

	if (frequency_hz == NULL || decode_specifier(node, "clocks", "#clock-cells", index, &spec) != 0 ||
	    node_get_u32(&node->runtime->nodes[spec.provider - 1U], "clock-frequency", 0U, &value) != 0) {
		return -1;
	}
	*frequency_hz = value;
	return 0;
}

static sint32 resource_get_uart_child(void *context, uint32 index,
	AthrillDeviceUartEndpoint *endpoint)
{
	NodeRecord *node = context;
	uint32 i, current = 0U;
	for (i = 0U; i < node->runtime->node_count; i++) {
		NodeRecord *child = &node->runtime->nodes[i];
		if (child->enabled && child->parent_index == (int)node->preorder &&
		    child->uart_bound) {
			if (current == index) {
				*endpoint = child->uart_endpoint;
				return 0;
			}
			current++;
		}
	}
	return -1;
}

#ifdef ATHRILL_DEVICE_TICK_SKIP
/* node's dependents are ticked at the next tick (or later in this one) */
static void request_dependents(NodeRecord *node)
{
	uint32 i;

	for (i = 0U; i < node->tick_dependent_count; i++) {
		node->runtime->nodes[node->tick_dependents[i]].tick_requested = TRUE;
		node->runtime->tick_quiet = FALSE;
	}
}

/* consumer reads provider's state (resource_get_pwm): a dependent of provider */
static void add_tick_dependent(NodeRecord *provider, const NodeRecord *consumer)
{
	uint32 index = (uint32)(consumer - provider->runtime->nodes);
	uint32 *grown;
	uint32 i;

	for (i = 0U; i < provider->tick_dependent_count; i++) {
		if (provider->tick_dependents[i] == index) {
			return;
		}
	}
	grown = realloc(provider->tick_dependents, (provider->tick_dependent_count + 1U) * sizeof(uint32));
	if (grown == NULL) {
		return;
	}
	provider->tick_dependents = grown;
	provider->tick_dependents[provider->tick_dependent_count++] = index;
}
#endif

/* ABI 1.19: the model asks for a tick at the next athrill_device_tick. */
static void resource_request_tick(void *context)
{
#ifdef ATHRILL_DEVICE_TICK_SKIP
	NodeRecord *node = context;

	node->tick_requested = TRUE;
	node->runtime->tick_quiet = FALSE;
	request_dependents(node);
#else
	(void)context;
#endif
}

static sint32 resource_watch_gpio_drive(void *context, const char *property, uint32 index,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	NodeRecord *node = context;
	AthrillDeviceSpecifier spec;
	if (!property || decode_specifier(node, property, "#gpio-cells", index, &spec) != 0 ||
	    !spec.cell_count || !spec.provider || spec.provider > node->runtime->node_count) {
		return -1;
	}
	NodeRecord *provider = &node->runtime->nodes[spec.provider - 1];
	if (!provider->created || provider->model != &athrill_device_am1808_gpio_model) {
		return -1;
	}
	return am1808_gpio_watch(provider->instance, spec.cells[0], changed, listener);
}

static const AthrillDeviceResourceOps resource_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceResourceOps), resource_get_interrupt,
	resource_get_gpio, resource_get_dma, resource_get_spi_child,
	resource_get_i2c_child, resource_get_uart_child, resource_get_pwm,
	resource_get_value_source, resource_get_i2c_peripheral,
	resource_get_spi_peripheral, resource_watch_gpio,
	resource_publish_gpio_outputs, resource_get_uart_peripheral,
	resource_uart_listen, resource_uart_send, resource_dma_provide,
	resource_dma_request, resource_get_dma_master, resource_sd_card_provide,
	resource_get_sd_card, resource_gpio_resolve, resource_gpio_drive,
	resource_gpio_read, resource_gpio_subscribe, resource_console_listen,
	resource_request_tick, resource_esc_fault_provide, resource_get_esc_fault,
	resource_motor_status_provide, resource_get_motor_status,
	resource_sample_period_provide, resource_get_sample_period,
	resource_analog_input_provide, resource_get_analog_input,
	resource_bus_connect, resource_bus_submit, resource_bus_set_state,
	resource_get_fixed_clock, resource_range_scan_provide,
	resource_get_range_scan, resource_bus_bits_per_second,
	resource_input_provide, resource_get_input, resource_bus_cancel,
	resource_bus_frame_start, resource_get_analog_channel,
	resource_ev3_input_provide, resource_get_ev3_input,
	resource_watch_gpio_drive, resource_pci_function_provide,
	resource_get_pci_function, resource_resolve_interrupt, resource_get_reset_controller,
	resource_dma_stream, resource_get_usb_child
};

static int add_spec_dependencies(AthrillDeviceRuntime *runtime, NodeRecord *node,
                                 const char *property, const char *cell_property)
{
	const fdt32_t *cells;
	int length, at = 0;
	cells = fdt_getprop(runtime->dtb, node->offset, property, &length);
	if (cells == NULL) {
		return 0;
	}
	if (length <= 0 || length % 4 != 0) {
		error_line("specifier", node->path, property, "invalid-length");
		return -1;
	}
	while (at < length / 4) {
		uint32 phandle = fdt32_to_cpu(cells[at++]);
		int provider = node_index_by_phandle(runtime, phandle), count;
		if (!phandle && strcmp(property, "io-channels") == 0) {
			continue;
		}
		if (provider < 0 || !runtime->nodes[provider].enabled) {
			error_line("specifier", node->path, property, "missing-provider");
			return -1;
		}
		count = provider_cells(runtime, provider, cell_property);
		if (count < 0 || count > (int)ATHRILL_DEVICE_MAX_SPEC_CELLS || at + count > length / 4) {
			error_line("specifier", node->path, property, "invalid-provider-cells");
			return -1;
		}
		if (add_dependency(node, (uint32)provider) != 0) {
			error_line("dependency", node->path, property, "self-reference");
			return -1;
		}
		at += count;
	}
	return 0;
}

static int add_phandle_dependency(AthrillDeviceRuntime *runtime,
	NodeRecord *node, const char *property)
{
	const fdt32_t *cell;
	int length;
	int provider;
	cell = fdt_getprop(runtime->dtb, node->offset, property, &length);
	if (cell == NULL) {
		return 0;
	}
	provider = length == 4 ? node_index_by_phandle(runtime,
		fdt32_to_cpu(*cell)) : -1;
	if (provider < 0 || !runtime->nodes[provider].enabled) {
		error_line("specifier", node->path, property, "missing-provider");
		return -1;
	}
	if (add_dependency(node, (uint32)provider) != 0) {
		error_line("dependency", node->path, property, "self-reference");
		return -1;
	}
	return 0;
}

static int property_ends_with(const char *name, const char *suffix)
{
	size_t n = strlen(name), s = strlen(suffix);
	return n >= s && strcmp(name + n - s, suffix) == 0;
}

static int node_has_compatible(const NodeRecord *node, const char *wanted)
{
	const char *list;
	int length, at;
	list = fdt_getprop(node->runtime->dtb, node->offset, "compatible", &length);
	if (!string_property_valid(list, length)) {
		return 0;
	}
	for (at = 0; at < length; at += (int)strlen(list + at) + 1)
		if (strcmp(list + at, wanted) == 0) {
			return 1;
		}
	return 0;
}

static std_bool is_esp32_spi(const NodeRecord *node)
{
	return node->model == &athrill_device_esp32c3_spi_model ||
		node->model == &athrill_device_esp32s3_spi_model;
}

static int is_spi_controller(const NodeRecord *node)
{
	return is_esp32_spi(node) || node_has_compatible(node, "st,stm32h7-spi") ||
		node_has_compatible(node, "st,stm32-spi-fifo") ||
		node_has_compatible(node, "st,stm32-spi") ||
		node_has_compatible(node, "brcm,bcm2835-spi") ||
		node_has_compatible(node, "snps,dw-apb-ssi") ||
		node_has_compatible(node, "ti,da830-spi") ||
		node_has_compatible(node, "nxp,lpspi") ||
		node_has_compatible(node, "athrill,test-spi-controller");
}

static int is_i2c_controller(const NodeRecord *node)
{
	return node_has_compatible(node, "st,stm32-i2c-v2") ||
		node_has_compatible(node, "brcm,bcm2835-i2c") ||
		node_has_compatible(node, "snps,designware-i2c") ||
		node_has_compatible(node, "espressif,esp32c3-i2c") ||
		node_has_compatible(node, "nxp,lpi2c") ||
		node_has_compatible(node, "athrill,test-i2c-controller");
}

static int is_uart_controller(const NodeRecord *node)
{
	return node_has_compatible(node, "st,stm32-usart") ||
		node_has_compatible(node, "st,stm32-uart") ||
		node_has_compatible(node, "arm,pl011") ||
		node_has_compatible(node, "brcm,bcm7271-uart") ||
		node_has_compatible(node, "nxp,lpuart") ||
		node_has_compatible(node, "ti,da830-uart") ||
		node_has_compatible(node, "ti,am1808-mcasp") ||
		node_has_compatible(node, "athrill,test-uart-controller");
}

static std_bool has_child_target(const NodeRecord *node)
{
	const AthrillDeviceModelOps *model = node->model;

	return model != NULL && model->struct_size >= offsetof(AthrillDeviceModelOps, child_target) +
		sizeof(model->child_target) && model->child_target != NULL;
}

static int build_dependencies(AthrillDeviceRuntime *runtime)
{
	static const struct {
		const char *property;
		const char *cells;
	} specs[] = {
		{"clocks", "#clock-cells"}, {"resets", "#reset-cells"}, {"dmas", "#dma-cells"},
		{"pwms", "#pwm-cells"}, {"interrupts-extended", "#interrupt-cells"},
		{"phys", "#phy-cells"}, {"io-channels", "#io-channel-cells"},
		{"cs-gpios", "#gpio-cells"}, {"cd-gpios", "#gpio-cells"},
		{"int-gpios", "#gpio-cells"}, {"reset-gpios", "#gpio-cells"},
		{"a0-gpios", "#gpio-cells"}
	};
	uint32 i, j;
	for (i = 0U; i < runtime->node_count; i++) {
		NodeRecord *node = &runtime->nodes[i];
		if (!node->enabled) {
			continue;
		}
		node->dependencies = calloc(runtime->node_count, 1U);
		if (node->dependencies == NULL) {
			return -1;
		}
		/* Parents precede children in the tree and in construction order. */
		if (node->parent_index >= 0) {
			NodeRecord *parent = &runtime->nodes[node->parent_index];

			node->bus = has_child_target(parent) ? parent : parent->bus;
			if (add_dependency(node, (uint32)node->parent_index) != 0) {
				return -1;
			}
		}
		for (j = 0U; j < sizeof(specs) / sizeof(specs[0]); j++)
			if (add_spec_dependencies(runtime, node, specs[j].property, specs[j].cells) != 0) {
				return -1;
			}
		if (add_phandle_dependency(runtime, node, "value-source") != 0 ||
		    add_phandle_dependency(runtime, node, "athrill,reset-controller") != 0 ||
		    add_phandle_dependency(runtime, node, "fault-model") != 0 ||
		    add_phandle_dependency(runtime, node, "athrill,screen-input") != 0) {
			return -1;
		}
		{
			int property_offset;
			for (property_offset = fdt_first_property_offset(runtime->dtb,
				node->offset); property_offset >= 0;
				property_offset = fdt_next_property_offset(runtime->dtb,
					property_offset)) {
				const struct fdt_property *property;
				const char *name;
				property = fdt_get_property_by_offset(runtime->dtb,
					property_offset, NULL);
				if (property == NULL) {
					return -1;
				}
				name = fdt_string(runtime->dtb,
					(int)fdt32_to_cpu(property->nameoff));
				if (name != NULL && property_ends_with(name, "-gpios") &&
				    add_spec_dependencies(runtime, node, name,
					"#gpio-cells") != 0) {
					return -1;
				}
			}
		}
		/* interrupt-parent is one phandle, inherited resources are resolved later. */
		{
			const fdt32_t *p;
			int len, provider;
			p = fdt_getprop(runtime->dtb, node->offset, "interrupt-parent", &len);
			if (fdt_getprop(runtime->dtb, node->offset, "interrupts", NULL) != NULL) {
				provider = inherited_phandle_provider(node, "interrupt-parent");
				if ((p != NULL && len != 4) || provider < 0 ||
				    !runtime->nodes[provider].enabled) {
					error_line("specifier", node->path, "interrupt-parent", "missing-provider");
					return -1;
				}
				if (add_dependency(node, (uint32)provider) != 0) {
					return -1;
				}
			}
		}
	}
	return 0;
}

/* [ADV-DT-002] instantiate enabled modeled nodes once in stable graph order */
static int stable_topological_sort(AthrillDeviceRuntime *runtime)
{
	uint8 *done;
	uint32 completed = 0U, i, j;
	runtime->order = calloc(runtime->node_count, sizeof(*runtime->order));
	done = calloc(runtime->node_count, 1U);
	if (runtime->order == NULL || done == NULL) {
		free(done);
		return -1;
	}
	while (completed < runtime->node_count) {
		int found = -1;
		for (i = 0U; i < runtime->node_count; i++) {
			NodeRecord *node = &runtime->nodes[i];
			int ready = 1;
			if (done[i] || !node->enabled) {
				continue;
			}
			for (j = 0U; j < runtime->node_count; j++)
				if (node->dependencies != NULL && node->dependencies[j] && !done[j] && runtime->nodes[j].enabled) {
					ready = 0;
					break;
				}
			if (ready) {
				found = (int)i;
				break;
			}
		}
		if (found < 0) {
			/* Disabled nodes are not part of the graph. */
			for (i = 0U; i < runtime->node_count; i++)
				if (!done[i] && !runtime->nodes[i].enabled) {
					done[i] = 1U;
					completed++;
				}
			if (completed == runtime->node_count) {
				break;
			}
			for (i = 0U; i < runtime->node_count; i++)
				if (!done[i] && runtime->nodes[i].enabled) {
					break;
				}
			error_line("dependency-cycle", i < runtime->node_count ? runtime->nodes[i].path : "/",
			           "phandle", "cycle");
			free(done);
			return -1;
		}
		done[found] = 1U;
		completed++;
		if (runtime->nodes[found].model != NULL) {
			runtime->order[runtime->order_count++] = (uint32)found;
		}
	}
	free(done);
	return 0;
}

static int tick_before_value_source(const AthrillDeviceRuntime *runtime,
	const NodeRecord *node, uint32 source_index)
{
	const fdt32_t *source;
	int length;
	int provider;

	if (fdt_getprop(runtime->dtb, node->offset,
	    "athrill,tick-before-value-source", NULL) == NULL) {
		return 0;
	}
	source = fdt_getprop(runtime->dtb, node->offset, "value-source",
		&length);
	if (source == NULL || length != (int)sizeof(*source)) {
		return 0;
	}
	provider = node_index_by_phandle(runtime, fdt32_to_cpu(*source));
	return provider >= 0 && (uint32)provider == source_index;
}

static int build_tick_order(AthrillDeviceRuntime *runtime)
{
	uint8 *added;
	uint32 i, j;

	runtime->tick_order = calloc(runtime->order_count,
		sizeof(*runtime->tick_order));
	added = calloc(runtime->order_count, 1U);
	if (runtime->tick_order == NULL || added == NULL) {
		free(added);
		return -1;
	}
	for (i = 0U; i < runtime->order_count; i++) {
		uint32 source_index = runtime->order[i];
		for (j = 0U; j < runtime->order_count; j++) {
			NodeRecord *candidate =
				&runtime->nodes[runtime->order[j]];
			if (!added[j] && tick_before_value_source(runtime,
			    candidate, source_index)) {
				runtime->tick_order[runtime->tick_order_count++] =
					runtime->order[j];
				added[j] = 1U;
			}
		}
		if (!added[i]) {
			runtime->tick_order[runtime->tick_order_count++] =
				source_index;
			added[i] = 1U;
		}
	}
	free(added);
	return runtime->tick_order_count == runtime->order_count ? 0 : -1;
}

static int cells_value(const fdt32_t *cells, uint32 count, uint64 *value)
{
	uint32 i;
	uint64 result = 0U;
	/* Only PCI addresses have three cells. The first holds space and flags. */
	if (count > 3U) {
		return -1;
	}
	for (i = count == 3U ? 1U : 0U; i < count; i++) {
		result = (result << 32) | fdt32_to_cpu(cells[i]);
	}
	*value = result;
	return 0;
}

static uint32 inherited_cells(AthrillDeviceRuntime *runtime, int node_index,
                              const char *property, uint32 fallback)
{
	int current = node_index, len;
	const fdt32_t *p;
	while (current >= 0) {
		p = fdt_getprop(runtime->dtb, runtime->nodes[current].offset, property, &len);
		if (p != NULL && len == 4) {
			return fdt32_to_cpu(*p);
		}
		current = runtime->nodes[current].parent_index;
	}
	return fallback;
}

static uint32 string_list_count(const char *list, int length)
{
	uint32 count = 0U;
	int at;
	if (!string_property_valid(list, length)) {
		return UINT32_MAX;
	}
	for (at = 0; at < length; at += (int)strlen(list + at) + 1) {
		count++;
	}
	return count;
}

static int specifier_count(NodeRecord *node, const char *property,
	const char *cell_property, uint32 *result)
{
	const fdt32_t *cells;
	int length, at = 0;
	uint32 count = 0U;
	cells = fdt_getprop(node->runtime->dtb, node->offset, property, &length);
	if (cells == NULL) {
		*result = 0U;
		return 0;
	}
	if (length <= 0 || length % 4 != 0) {
		return -1;
	}
	while (at < length / 4) {
		int provider = node_index_by_phandle(node->runtime,
			fdt32_to_cpu(cells[at++]));
		int cells_count;
		if (provider < 0 || !node->runtime->nodes[provider].enabled ||
		    (cells_count = provider_cells(node->runtime, provider,
			cell_property)) < 0 ||
		    cells_count > (int)ATHRILL_DEVICE_MAX_SPEC_CELLS ||
		    at + cells_count > length / 4) {
			return -1;
		}
		at += cells_count;
		count++;
	}
	*result = count;
	return 0;
}

/* [ADV-DT-004] resolve every adapter interrupt through the public target API */
static int resolve_adapter_interrupts(NodeRecord *node)
{
	const fdt32_t *cells;
	uint32 count = 0U, index;
	int length, provider, provider_cell_count;

	if (node->model->create != adapter_create) {
		return 0;
	}
	if (fdt_getprop(node->runtime->dtb, node->offset,
		"interrupts-extended", NULL) != NULL) {
		if (specifier_count(node, "interrupts-extended", "#interrupt-cells",
			&count) != 0) {
			return -1;
		}
	} else {
		cells = fdt_getprop(node->runtime->dtb, node->offset, "interrupts",
			&length);
		if (cells == NULL) {
			return 0;
		}
		provider = inherited_phandle_provider(node, "interrupt-parent");
		provider_cell_count = provider_cells(node->runtime, provider,
			"#interrupt-cells");
		if (provider < 0 || provider_cell_count <= 0 || length <= 0 ||
		    length % (provider_cell_count * 4) != 0) {
			return -1;
		}
		count = (uint32)(length / (provider_cell_count * 4));
	}
	for (index = 0U; index < count; index++) {
		AthrillDeviceIrqLine line;
		if (resource_get_interrupt(node, NULL, index, &line) != 0) {
			return -1;
		}
	}
	return 0;
}

static int validate_named_specifiers(NodeRecord *node, const char *property,
	const char *cell_property, const char *names_property)
{
	const char *names;
	int names_length;
	uint32 specs, names_count;
	if (specifier_count(node, property, cell_property, &specs) != 0) {
		error_line("specifier", node->path, property, "invalid-list");
		return -1;
	}
	names = fdt_getprop(node->runtime->dtb, node->offset, names_property,
		&names_length);
	if (names == NULL) {
		return 0;
	}
	names_count = string_list_count(names, names_length);
	if (names_count == UINT32_MAX || names_count != specs) {
		error_line("specifier", node->path, names_property,
			"name-count-mismatch");
		return -1;
	}
	return 0;
}

static int validate_interrupt_names(NodeRecord *node)
{
	const char *names;
	const fdt32_t *interrupts;
	int names_length, interrupts_length, provider, cells;
	uint32 count, names_count;
	if (fdt_getprop(node->runtime->dtb, node->offset,
		"interrupts-extended", NULL) != NULL) {
		return validate_named_specifiers(node, "interrupts-extended",
			"#interrupt-cells", "interrupt-names");
	}
	names = fdt_getprop(node->runtime->dtb, node->offset,
		"interrupt-names", &names_length);
	if (names == NULL) {
		return 0;
	}
	interrupts = fdt_getprop(node->runtime->dtb, node->offset,
		"interrupts", &interrupts_length);
	provider = inherited_phandle_provider(node, "interrupt-parent");
	if (interrupts == NULL || provider < 0 ||
	    (cells = provider_cells(node->runtime, provider,
		"#interrupt-cells")) <= 0 ||
	    interrupts_length <= 0 || interrupts_length % (cells * 4) != 0) {
		error_line("specifier", node->path, "interrupts", "invalid-list");
		return -1;
	}
	count = (uint32)(interrupts_length / (cells * 4));
	names_count = string_list_count(names, names_length);
	if (names_count == UINT32_MAX || names_count != count) {
		error_line("specifier", node->path, "interrupt-names",
			"name-count-mismatch");
		return -1;
	}
	return 0;
}

static int validate_bus_addresses(AthrillDeviceRuntime *runtime,
	NodeRecord *controller)
{
	uint32 i, j;
	int spi = is_spi_controller(controller);
	int i2c = is_i2c_controller(controller);
	if (!spi && !i2c) {
		return 0;
	}
	for (i = 0U; i < runtime->node_count; i++) {
		NodeRecord *a = &runtime->nodes[i];
		const fdt32_t *areg;
		int alength;
		uint32 address;
		if (!a->enabled || a->parent_index != (int)controller->preorder ||
		    fdt_getprop(runtime->dtb, a->offset, "compatible", NULL) == NULL) {
			continue;
		}
		areg = fdt_getprop(runtime->dtb, a->offset, "reg", &alength);
		if (areg == NULL || alength != 4) {
			error_line("bus-address", a->path, "reg", "expected-one-cell");
			return -1;
		}
		address = fdt32_to_cpu(*areg);
		if (i2c && address > 0x7fU) {
			error_line("bus-address", a->path, "reg", "not-7-bit");
			return -1;
		}
		if (spi && fdt_getprop(runtime->dtb, a->offset,
			"spi-max-frequency", NULL) == NULL) {
			error_line("bus-address", a->path, "spi-max-frequency", "missing");
			return -1;
		}
		for (j = 0U; j < i; j++) {
			NodeRecord *b = &runtime->nodes[j];
			const fdt32_t *breg;
			int blength;
			if (!b->enabled || b->parent_index != (int)controller->preorder) {
				continue;
			}
			breg = fdt_getprop(runtime->dtb, b->offset, "reg", &blength);
			if (breg != NULL && blength == 4 &&
			    fdt32_to_cpu(*breg) == address) {
				error_line("bus-address", a->path, "reg", "duplicate");
				return -1;
			}
		}
	}
	return 0;
}

static std_bool pci_bus(const NodeRecord *node)
{
	int length;
	const char *type = fdt_getprop(node->runtime->dtb, node->offset, "device_type", &length);

	return type != NULL && length == 4 && memcmp(type, "pci", 4U) == 0;
}

static int validate_common_properties(AthrillDeviceRuntime *runtime)
{
	uint32 i;
	for (i = 0U; i < runtime->node_count; i++) {
		NodeRecord *node = &runtime->nodes[i];
		int property_offset;
		if (!node->enabled) {
			continue;
		}
		for (property_offset = fdt_first_property_offset(runtime->dtb,
			node->offset); property_offset >= 0;
			property_offset = fdt_next_property_offset(runtime->dtb,
				property_offset)) {
			const struct fdt_property *property;
			const char *name;
			int length;
			property = fdt_get_property_by_offset(runtime->dtb,
				property_offset, &length);
			if (property == NULL) {
				return -1;
			}
			name = fdt_string(runtime->dtb,
				(int)fdt32_to_cpu(property->nameoff));
			if (name == NULL) {
				return -1;
			}
			if (name[0] == '#' && property_ends_with(name, "-cells")) {
				uint32 value;
				if (length != 4) {
					error_line("property", node->path, name, "expected-u32");
					return -1;
				}
				value = fdt32_to_cpu(*(const fdt32_t *)property->data);
				if ((strcmp(name, "#address-cells") == 0 && value > 2U &&
				     (value != 3U || !pci_bus(node))) ||
				    (strcmp(name, "#size-cells") == 0 && value > 2U) ||
				    value > ATHRILL_DEVICE_MAX_SPEC_CELLS) {
					error_line("property", node->path, name, "unsupported-cell-count");
					return -1;
				}
			}
			if ((strcmp(name, "phandle") == 0 ||
			     strcmp(name, "linux,phandle") == 0) && length != 4) {
				error_line("property", node->path, name, "expected-u32");
				return -1;
			}
		}
		if (node->parent_index >= 0) {
			const void *reg;
			const void *ranges;
			int length;
			uint32 address_cells, size_cells, tuple;
			reg = fdt_getprop(runtime->dtb, node->offset, "reg", &length);
			if (reg != NULL) {
				address_cells = inherited_cells(runtime, node->parent_index,
					"#address-cells", 2U);
				size_cells = inherited_cells(runtime, node->parent_index,
					"#size-cells", 1U);
				tuple = address_cells + size_cells;
				if (address_cells > 3U || size_cells > 2U || tuple == 0U ||
				    length <= 0 || length % 4 != 0 ||
				    (uint32)length / 4U % tuple != 0U) {
					error_line("property", node->path, "reg", "invalid-tuples");
					return -1;
				}
			}
			ranges = fdt_getprop(runtime->dtb, node->offset, "ranges", &length);
			if (ranges != NULL && length != 0) {
				uint32 parent_cells;
				address_cells = inherited_cells(runtime, (int)i,
					"#address-cells", 2U);
				parent_cells = inherited_cells(runtime, node->parent_index,
					"#address-cells", 2U);
				size_cells = inherited_cells(runtime, (int)i,
					"#size-cells", 1U);
				tuple = address_cells + parent_cells + size_cells;
				if (tuple == 0U || length < 0 || length % 4 != 0 ||
				    (uint32)length / 4U % tuple != 0U) {
					error_line("property", node->path, "ranges", "invalid-tuples");
					return -1;
				}
			}
		}
		if (validate_named_specifiers(node, "dmas", "#dma-cells",
			"dma-names") != 0 || validate_interrupt_names(node) != 0 ||
		    validate_bus_addresses(runtime, node) != 0) {
			return -1;
		}
	}
	return 0;
}

static int translate_address(NodeRecord *node, uint64 *address, uint64 size)
{
	AthrillDeviceRuntime *runtime = node->runtime;
	int bus = node->parent_index;

	while (bus >= 0 && runtime->nodes[bus].parent_index >= 0) {
		NodeRecord *bus_node = &runtime->nodes[bus];
		int parent = bus_node->parent_index;
		const fdt32_t *ranges;
		int length;
		uint32 child_ac, parent_ac, size_cells, tuple, at;
		if (bus_node == node->bus) {
			break;
		}
		ranges = fdt_getprop(runtime->dtb, bus_node->offset, "ranges", &length);
		if (ranges == NULL || length == 0) {
			bus = parent;
			continue;
		}
		child_ac = inherited_cells(runtime, bus, "#address-cells", 2U);
		parent_ac = inherited_cells(runtime, parent, "#address-cells", 2U);
		size_cells = inherited_cells(runtime, bus, "#size-cells", 1U);
		tuple = child_ac + parent_ac + size_cells;
		if (child_ac > 3U || parent_ac > 3U || size_cells > 2U ||
		    tuple == 0U || length < 0 || length % 4 != 0 ||
		    (uint32)length / 4U % tuple != 0U) {
			return -1;
		}
		for (at = 0U; at < (uint32)length / 4U; at += tuple) {
			uint64 child_base, parent_base, range_size, delta;
			if (cells_value(ranges + at, child_ac, &child_base) != 0 ||
			    cells_value(ranges + at + child_ac, parent_ac,
				&parent_base) != 0 ||
			    cells_value(ranges + at + child_ac + parent_ac,
				size_cells, &range_size) != 0 || *address < child_base) {
				continue;
			}
			delta = *address - child_base;
			if (delta <= range_size && size <= range_size - delta) {
				if (parent_base > UINT64_MAX - delta ||
				    parent_base + delta > UINT64_MAX - size) {
					return -1;
				}
				*address = parent_base + delta;
				break;
			}
		}
		if (at >= (uint32)length / 4U) {
			return -1;
		}
		bus = parent;
	}
	return 0;
}

/* [ADV-DT-003] derive a model's only MMIO windows from its translated reg */
static int reg_windows(AthrillDeviceRuntime *runtime, NodeRecord *node,
                       uint64 addresses[MAX_MMIO_WINDOWS], uint64 sizes[MAX_MMIO_WINDOWS], uint32 *count)
{
	const fdt32_t *reg;
	int len;
	uint32 ac, sc, tuple, i;
	if (node->parent_index < 0) {
		*count = 0U;
		return 0;
	}
	reg = fdt_getprop(runtime->dtb, node->offset, "reg", &len);
	if (reg == NULL) {
		*count = 0U;
		return 0;
	}
	ac = inherited_cells(runtime, node->parent_index, "#address-cells", 2U);
	sc = inherited_cells(runtime, node->parent_index, "#size-cells", 1U);
	if (ac > 3U || sc > 2U || ac + sc == 0U || len <= 0 || len % 4 != 0) {
		return -1;
	}
	tuple = ac + sc;
	if ((uint32)len / 4U % tuple != 0U || (uint32)len / 4U / tuple > MAX_MMIO_WINDOWS) {
		return -1;
	}
	*count = (uint32)len / 4U / tuple;
	for (i = 0U; i < *count; i++) {
		if (cells_value(reg + i * tuple, ac, &addresses[i]) != 0 ||
		    cells_value(reg + i * tuple + ac, sc, &sizes[i]) != 0 || sizes[i] == 0U ||
		    addresses[i] > UINT64_MAX - sizes[i] ||
		    translate_address(node, &addresses[i], sizes[i]) != 0) {
			return -1;
		}
	}
	return 0;
}

static int check_overlap(const NodeRecord *node, uint32 order)
{
	const AthrillDeviceRuntime *runtime = node->runtime;

	for (uint32 i = 0U; i < order; i++) {
		const NodeRecord *other = &runtime->nodes[runtime->order[i]];

		if (other->target_ops != node->target_ops || other->target != node->target) {
			continue;
		}
		for (uint32 j = 0U; j < node->window_count; j++) {
			const MmioWindow *a = &node->windows[j];

			for (uint32 k = 0U; k < other->window_count; k++) {
				const MmioWindow *b = &other->windows[k];

				if (a->address < b->address + b->size && b->address < a->address + a->size) {
					error_line("overlap", node->path, "reg", "mmio-window");
					return -1;
				}
			}
		}
	}
	return 0;
}

static int create_node(NodeRecord *node, uint32 order)
{
	AthrillDeviceCreateArgs args;

	node->target_ops = node->bus ? node->bus->child_target_ops : node->runtime->target_ops;
	node->target = node->bus ? node->bus->child_target : node->runtime->target;
	if (node->window_count != 0U && check_overlap(node, order) != 0) {
		return -1;
	}
	args = (AthrillDeviceCreateArgs){node->target_ops, node->target, &node->public_node};
	if (node->model->create(&args, &node->instance) != 0 || node->instance == NULL) {
		error_line("create", node->path, "compatible", node->model->model_name);
		return -1;
	}
	node->created = TRUE;
	if (has_child_target(node) &&
	    (node->model->child_target(node->instance, &node->child_target_ops, &node->child_target) != 0 ||
	     node->child_target_ops == NULL ||
	     !target_abi_header_ok(node->child_target_ops->abi_major, node->child_target_ops->abi_minor,
	                           node->child_target_ops->struct_size) ||
	     node->child_target_ops->irq_resolve == NULL)) {
		error_line("child-target", node->path, "compatible", node->model->model_name);
		return -1;
	}
	return 0;
}

static int validate_and_create(AthrillDeviceRuntime *runtime)
{
	uint32 oi, wi;
	/* Validate model properties and the MMIO tuples before creating anything. */
	for (oi = 0U; oi < runtime->order_count; oi++) {
		NodeRecord *node = &runtime->nodes[runtime->order[oi]];
		uint64 addresses[MAX_MMIO_WINDOWS], sizes[MAX_MMIO_WINDOWS];
		uint32 count = 0U;
		char error[ERROR_TEXT_SIZE] = {0};
		if (node->model->validate != NULL &&
		    node->model->validate(&node->public_node, error, sizeof(error)) != 0) {
			error_line("model-validate", node->path, "-", error);
			return -1;
		}
		if (node->model->mmio != NULL) {
			if (!abi_header_ok(node->model->mmio->abi_major, node->model->mmio->abi_minor,
			                   node->model->mmio->struct_size, sizeof(AthrillDeviceMmioOps)) ||
			    reg_windows(runtime, node, addresses, sizes, &count) != 0 || count == 0U) {
				error_line("reg", node->path, "reg", "invalid-mmio-window");
				return -1;
			}
			for (wi = 0U; wi < count; wi++) {
				node->windows[wi].address = addresses[wi];
				node->windows[wi].size = sizes[wi];
			}
			node->window_count = count;
		}
	}
	for (oi = 0U; oi < runtime->order_count; oi++) {
		if (create_node(&runtime->nodes[runtime->order[oi]], oi) != 0) {
			return -1;
		}
	}
	return 0;
}

/* [ADV-SPI-001] bind each SPI child at its reg and matching cs-gpios index */
/* [ADV-SPI-002] bind the controller's exact enabled SPI child inventory */
/* [ADV-I2C-001] bind each I2C child only at its 7-bit reg address */
/* [ADV-I2C-002] bind the controller's exact enabled I2C child inventory */
/* [ADV-UART-001] bind each UART child only to its parent controller */
/* [ADV-UART-002] bind the controller's exact enabled UART child inventory */
/* A controller that is an athrill-device model: its bus children are bound
 * to it, not to the target. Not native: the TO BE REMOVED target adapters,
 * and the athrill,test-*-controller models that test that target bridge. */
static int native_controller(const NodeRecord *controller)
{
	return controller->model != NULL && controller->model->create != adapter_create &&
	       controller->model != &test_mmio_model;
}

/* Another child of this native controller already has that address. */
static int i2c_address_taken(const AthrillDeviceRuntime *runtime,
	const NodeRecord *controller, uint32 address)
{
	uint32 i;
	for (i = 0U; i < runtime->node_count; i++) {
		const NodeRecord *child = &runtime->nodes[i];
		const fdt32_t *reg;
		int length;
		reg = fdt_getprop(runtime->dtb, child->offset, "reg", &length);
		if (child->i2c_native && child->parent_index == (int)controller->preorder &&
		    reg != NULL && length == 4 && fdt32_to_cpu(*reg) == address) {
			return 1;
		}
	}
	return 0;
}

static int bind_usb_child(NodeRecord *node)
{
	NodeRecord *parent = node->parent_index < 0 ? NULL : &node->runtime->nodes[node->parent_index];
	const fdt32_t *reg;
	int length;
	AthrillDeviceUsbDevice *other;

	if (parent == NULL || (parent->model != &athrill_device_xhci_model &&
	    parent->model != &athrill_device_dwc3_model)) {
		error_line("usb-bind", node->path, "compatible", "expected generic-xhci or snps,dwc3 parent");
		return -1;
	}
	reg = fdt_getprop(node->runtime->dtb, node->offset, "reg", &length);
	if (reg == NULL || length != 4 || !fdt32_to_cpu(*reg) || fdt32_to_cpu(*reg) > XHCI_PORTS) {
		error_line("usb-bind", node->path, "reg", "expected one USB port number from 1 to 8");
		return -1;
	}
	node->usb_port = fdt32_to_cpu(*reg);
	if (resource_get_usb_child(parent, node->usb_port, &other) == 0) {
		error_line("usb-bind", node->path, "reg", "duplicate USB port");
		return -1;
	}
	node->usb_device = node->model->usb_device(node->instance);
	if (node->usb_device == NULL || !node->usb_device->reset || !node->usb_device->address ||
	    !node->usb_device->setup || !node->usb_device->in || !node->usb_device->out) {
		error_line("usb-bind", node->path, "-", "invalid-child");
		return -1;
	}
	fprintf(stderr, "DEVICE_USB_CHILD controller=");
	fprint_escaped(stderr, parent->path);
	fprintf(stderr, " child=");
	fprint_escaped(stderr, node->path);
	fprintf(stderr, " port=%u\n", (unsigned)node->usb_port);
	return 0;
}

static int bind_bus_children(AthrillDeviceRuntime *runtime)
{
	uint32 oi;
	for (oi = 0U; oi < runtime->order_count; oi++) {
		NodeRecord *node = &runtime->nodes[runtime->order[oi]];
		NodeRecord *parent;
		const fdt32_t *reg;
		int length;
		if (node->model->abi_minor >= 42U &&
		    node->model->struct_size >= offsetof(AthrillDeviceModelOps, usb_device) + sizeof(node->model->usb_device) &&
		    node->model->usb_device != NULL) {
			if (bind_usb_child(node) != 0) {
				return -1;
			}
			continue;
		}
		if (node->parent_index < 0) {
			continue;
		}
		parent = &runtime->nodes[node->parent_index];
		reg = fdt_getprop(runtime->dtb, node->offset, "reg", &length);
		if (is_spi_controller(parent) && node->model->spi != NULL &&
		    native_controller(parent)) {
			/* A hardware chip select needs no GPIO tuple. */
			AthrillDeviceSpecifier gpio = {0};
			std_bool hardware_cs = node_has_compatible(parent, "ti,da830-spi") &&
				fdt_getprop(runtime->dtb, parent->offset, "cs-gpios", NULL) == NULL;
			if (is_esp32_spi(parent) && reg != NULL && length == 4) {
				uint32 number = fdt32_to_cpu(*reg);
				uint32 count;

				/* GPIO entries override the first lines of the controller. */
				if (number >= 8 || specifier_count(parent, "cs-gpios", "#gpio-cells", &count) != 0 ||
				    (number >= count && number >= 6)) {
					error_line("spi-bind", node->path, "reg", "invalid-chip-select");
					return -1;
				}
				hardware_cs = number >= count;
			}
			if (!abi_header_ok(node->model->spi->abi_major,
				node->model->spi->abi_minor, node->model->spi->struct_size,
				sizeof(AthrillDeviceSpiPeripheralOps)) ||
			    reg == NULL || length != 4 ||
			    (!hardware_cs && decode_specifier(parent, "cs-gpios", "#gpio-cells",
				fdt32_to_cpu(*reg), &gpio) != 0)) {
				error_line("spi-bind", node->path, "cs-gpios", "missing-index");
				return -1;
			}
			node->spi_endpoint.value = (uint64)node->preorder + 1U;
			node->spi_native = TRUE;
			node->spi_bound = TRUE;
			{
				uint32 c;
				fprintf(stderr, "DEVICE_SPI_CHILD controller=");
				fprint_escaped(stderr, parent->path);
				fprintf(stderr, " child=");
				fprint_escaped(stderr, node->path);
				fprintf(stderr, " chip_select=%u cs=", (unsigned)fdt32_to_cpu(*reg));
				fprint_escaped(stderr, gpio.provider_path != NULL ? gpio.provider_path : "-");
				for (c = 0U; c < gpio.cell_count; c++) {
					fprintf(stderr, "%s%u", c == 0U ? " cells=" : ",", (unsigned)gpio.cells[c]);
				}
				fputc('\n', stderr);
			}
		} else if (is_spi_controller(parent) && node->model->spi != NULL) {
			AthrillDeviceSpecifier gpio, *gpio_ptr = NULL;
			uint32 chip_select;
			if (!abi_header_ok(node->model->spi->abi_major,
				node->model->spi->abi_minor, node->model->spi->struct_size,
				sizeof(AthrillDeviceSpiPeripheralOps)) ||
			    reg == NULL || length != 4 ||
			    (runtime->target_ops->spi_bind_node == NULL &&
			     runtime->target_ops->spi_bind == NULL)) {
				error_line("spi-bind", node->path, "reg", "invalid-child");
				return -1;
			}
			chip_select = fdt32_to_cpu(*reg);
			if (fdt_getprop(runtime->dtb, parent->offset, "cs-gpios", NULL) != NULL) {
				if (decode_specifier(parent, "cs-gpios", "#gpio-cells",
					chip_select, &gpio) != 0) {
					error_line("spi-bind", node->path, "cs-gpios", "missing-index");
					return -1;
				}
				gpio_ptr = &gpio;
			}
			if ((runtime->target_ops->spi_bind_node != NULL ?
			     runtime->target_ops->spi_bind_node(runtime->target,
				&parent->public_node, chip_select, gpio_ptr, node->model->spi,
				node->instance, &node->spi_endpoint) :
			     runtime->target_ops->spi_bind(runtime->target,
				parent->public_node.id, chip_select, gpio_ptr, node->model->spi,
				node->instance, &node->spi_endpoint)) != 0) {
				error_line("spi-bind", node->path, "reg", "target-rejected");
				return -1;
			}
			node->spi_bound = TRUE;
		} else if (is_i2c_controller(parent) && node->model->i2c != NULL &&
			   native_controller(parent)) {
			/* The controller is an athrill-device model: it calls the child
			 * itself (get_i2c_peripheral); the target is not involved. */
			if (!abi_header_ok(node->model->i2c->abi_major,
				node->model->i2c->abi_minor, node->model->i2c->struct_size,
				sizeof(AthrillDeviceI2cPeripheralOps)) ||
			    reg == NULL || length != 4 || fdt32_to_cpu(*reg) > 0x7fU ||
			    i2c_address_taken(runtime, parent, fdt32_to_cpu(*reg))) {
				error_line("i2c-bind", node->path, "reg", "invalid-child");
				return -1;
			}
			node->i2c_endpoint.value = (uint64)node->preorder + 1U;
			node->i2c_native = TRUE;
			node->i2c_bound = TRUE;
		} else if (is_i2c_controller(parent) && node->model->i2c != NULL) {
			uint32 address;
			if (!abi_header_ok(node->model->i2c->abi_major,
				node->model->i2c->abi_minor, node->model->i2c->struct_size,
				sizeof(AthrillDeviceI2cPeripheralOps)) ||
			    reg == NULL || length != 4 ||
			    (runtime->target_ops->i2c_bind_node == NULL &&
			     runtime->target_ops->i2c_bind == NULL)) {
				error_line("i2c-bind", node->path, "reg", "invalid-child");
				return -1;
			}
			address = fdt32_to_cpu(*reg);
			if (address > 0x7fU ||
			    (runtime->target_ops->i2c_bind_node != NULL ?
			     runtime->target_ops->i2c_bind_node(runtime->target,
				&parent->public_node, (uint16)address, node->model->i2c,
				node->instance, &node->i2c_endpoint) :
			     runtime->target_ops->i2c_bind(runtime->target,
				parent->public_node.id, (uint16)address, node->model->i2c,
				node->instance, &node->i2c_endpoint)) != 0) {
				error_line("i2c-bind", node->path, "reg", "target-rejected");
				return -1;
			}
			node->i2c_bound = TRUE;
		} else if (is_uart_controller(parent) && node->model->uart != NULL &&
			   native_controller(parent)) {
			/* The controller is an athrill-device model: it calls the child
			 * (get_uart_peripheral) and the child sends through uart_send. */
			if (!abi_header_ok(node->model->uart->abi_major,
				node->model->uart->abi_minor, node->model->uart->struct_size,
				sizeof(AthrillDeviceUartPeripheralOps))) {
				error_line("uart-bind", node->path, "-", "invalid-child");
				return -1;
			}
			node->uart_endpoint.value = (uint64)node->preorder + 1U;
			if (parent->model == &athrill_device_am1808_mcasp_model &&
			    mcasp_attach(parent->instance, &node->public_node, node->model->uart,
				node->instance, &node->uart_receive, &node->uart_receive_instance)) {
				error_line("uart-bind", node->path, "athrill,axr", "invalid serial peer");
				return -1;
			}
			node->uart_native = TRUE;
			node->uart_bound = TRUE;
			fprintf(stderr, "DEVICE_UART_CHILD controller=");
			fprint_escaped(stderr, parent->path);
			fprintf(stderr, " child=");
			fprint_escaped(stderr, node->path);
			fputc('\n', stderr);
		} else if (is_uart_controller(parent) && node->model->uart != NULL) {
			if (!abi_header_ok(node->model->uart->abi_major,
				node->model->uart->abi_minor, node->model->uart->struct_size,
				sizeof(AthrillDeviceUartPeripheralOps)) ||
			    (runtime->target_ops->uart_bind_nodes == NULL &&
			     runtime->target_ops->uart_bind == NULL) ||
			    (runtime->target_ops->uart_bind_nodes != NULL ?
			     runtime->target_ops->uart_bind_nodes(runtime->target,
				&parent->public_node, &node->public_node, node->model->uart,
				node->instance, &node->uart_endpoint) :
			     runtime->target_ops->uart_bind(runtime->target,
				parent->public_node.id, node->model->uart, node->instance,
				&node->uart_endpoint)) != 0) {
				error_line("uart-bind", node->path, "-", "target-rejected");
				return -1;
			}
			node->uart_bound = TRUE;
		}
	}
	return 0;
}

/* [ADV-SPI-006] resolve every SPI DMA tuple in order with its dma-names entry */
/* [ADV-UART-006] resolve every UART DMA tuple in order with its dma-names entry */
static int resolve_node_dmas(NodeRecord *node)
{
	const char *names;
	int names_length;
	uint32 count, index;

	if (specifier_count(node, "dmas", "#dma-cells", &count) != 0) {
		return -1;
	}
	if (count == 0U) {
		return 0;
	}
	node->dma_channels = calloc(count, sizeof(*node->dma_channels));
	if (node->dma_channels == NULL) {
		return -1;
	}
	names = fdt_getprop(node->runtime->dtb, node->offset, "dma-names",
		&names_length);
	if (names != NULL && (!string_property_valid(names, names_length) ||
	    string_list_count(names, names_length) != count)) {
		return -1;
	}
	/* By tuple index, not by name: a name appears once per stream its
	 * request reaches (dma-names "tx", "rx", "tx"), and a lookup by name
	 * would give every later tuple of a name the first one's channel.
	 * decode_dma_specifier still reports each tuple's own name. */
	for (index = 0U; index < count; index++) {
		AthrillDeviceSpecifier spec;
		if (decode_dma_specifier(node, index, &spec) != 0) {
			return -1;
		}
		/* ABI 1.14: a tuple whose provider is an athrill-device model is
		 * that model's request line (dma_request); the target need not
		 * know it. */
		if (resource_get_dma(node, NULL, index,
			&node->dma_channels[index]) != 0 &&
		    !(spec.provider != 0U && spec.provider <= node->runtime->node_count &&
		      native_controller(&node->runtime->nodes[spec.provider - 1U]))) {
			return -1;
		}
		node->dma_channel_count++;
	}
	return 0;
}

static int register_and_connect(AthrillDeviceRuntime *runtime)
{
	uint32 oi, wi;
	void *syscfg = NULL;
	for (oi = 0U; oi < runtime->order_count; oi++) {
		NodeRecord *node = &runtime->nodes[runtime->order[oi]];
		if (node->model == &athrill_device_am1808_control_model &&
		    node_has_compatible(node, "ti,da850-syscfg0")) {
			syscfg = node->instance;
		}
		for (wi = 0U; wi < node->window_count; wi++) {
			if (node->target_ops->mmio_register == NULL ||
			    node->target_ops->mmio_register(node->target,
			                                       node->windows[wi].address, node->windows[wi].size,
			                                       node->model->mmio,
			                                       node->instance,
			                                       &node->windows[wi].token) != 0) {
				error_line("mmio-register", node->path, "reg", "target-rejected");
				return -1;
			}
			node->windows[wi].registered = TRUE;
		}
	}
	if (bind_bus_children(runtime) != 0) {
		return -1;
	}
	for (oi = 0U; oi < runtime->order_count; oi++) {
		NodeRecord *node = &runtime->nodes[runtime->order[oi]];
		if (resolve_adapter_interrupts(node) != 0) {
			error_line("interrupt-resolve", node->path, "interrupts",
				"target-rejected");
			return -1;
		}
		if (resolve_node_dmas(node) != 0) {
			error_line(is_uart_controller(node) ? "uart-dma-resolve" :
				is_spi_controller(node) ? "spi-dma-resolve" : "dma-resolve",
				node->path, "dmas",
				"target-rejected");
			return -1;
		}
		if (node->model == &athrill_device_am1808_mcasp_model) {
			uint32 phandle;
			if (node_get_u32(node, "athrill,pruss", 0, &phandle) == 0) {
				int index = node_index_by_phandle(runtime, phandle);
				if (index < 0 || !runtime->nodes[index].created ||
				    runtime->nodes[index].model != &athrill_device_am1808_pruss_model ||
				    am1808_link_serial(runtime->nodes[index].instance, node->instance)) {
					error_line("connect", node->path, "athrill,pruss", "invalid PRUSS link");
					return -1;
				}
			}
		}
		if (node->model->connect != NULL) {
			AthrillDeviceConnectArgs args = {&resource_ops, node};
			if (node->model->connect(node->instance, &args) != 0) {
				error_line("connect", node->path, "-", node->model->model_name);
				return -1;
			}
		}
		if ((node->model == &athrill_device_am1808_ehrpwm_model ||
		     node->model == &athrill_device_am1808_ecap_model) &&
		    am1808_pwm_bind(node->instance, syscfg) != 0) {
			error_line("connect", node->path, "athrill,pinmux", "invalid-syscfg");
			return -1;
		}
		if (runtime->bus_ports.bus.ops != NULL && !node->bus_connected &&
		    fdt_getprop(runtime->dtb, node->offset, "athrill,bus", NULL) != NULL) {
			error_line("bus", node->path, "athrill,bus", "model-has-no-port");
			return -1;
		}
	}
	return athrill_device_reset(runtime);
}

#ifdef ATHRILL_DEVICE_TICK_SKIP
/* Tick skipping on: the host value ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE is "1". */
static std_bool tick_skip_requested(const AthrillDeviceBuildOptions *options)
{
	uint32 i;

	for (i = 0U; i < options->host_value_count; i++) {
		if ((options->host_values[i].key != NULL) && (options->host_values[i].value != NULL)
		    && (strcmp(options->host_values[i].key, ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE) == 0)
		    && (strcmp(options->host_values[i].value, "1") == 0)) {
			return TRUE;
		}
	}
	return FALSE;
}
#endif

static void log_runtime(AthrillDeviceRuntime *runtime,
                        const AthrillDeviceBuildOptions *options)
{
	uint32 i;
	uint32 ticked;
	printf("DEVICE_TREE sha256=%s size=%u\n", runtime->hash, runtime->dtb_size);
	for (i = 0U; i < options->host_value_count; i++) {
		fprintf(stderr, "DEVICE_TREE_HOST sha256=%s key=", runtime->hash);
		fprint_escaped(stderr, options->host_values[i].key);
		fprintf(stderr, " value=");
		fprint_escaped(stderr, options->host_values[i].value);
		fputc('\n', stderr);
	}
	for (i = 0U; i < runtime->order_count; i++) {
		NodeRecord *node = &runtime->nodes[runtime->order[i]];
		fprintf(stderr, "DEVICE_MODEL path=");
		fprint_escaped(stderr, node->path);
		fprintf(stderr, " compatible=");
		fprint_escaped(stderr, node->matched != NULL ? node->matched : "-");
		fprintf(stderr, " provider=");
		fprint_escaped(stderr, node->provider_name);
		fprintf(stderr, " model=");
		fprint_escaped(stderr, node->model->model_name);
		fprintf(stderr, " version=");
		fprint_escaped(stderr, node->model->model_version);
		fputc('\n', stderr);
	}
	/* The order athrill_device_tick() calls the models' tick hooks in
	 * (models whose tick does nothing are left out). */
	for (i = 0U, ticked = 0U; i < runtime->tick_order_count; i++) {
		NodeRecord *node = &runtime->nodes[runtime->tick_order[i]];
		if (!node->created || node->model->tick == NULL ||
		    node->model->tick == noop_tick) {
			continue;
		}
		fprintf(stderr, "DEVICE_TICK index=%u path=", ticked++);
		fprint_escaped(stderr, node->path);
		fputc('\n', stderr);
	}
}

static void destroy_uart_links(AthrillDeviceUartLinks *links)
{
	if (links == NULL) {
		return;
	}
	for (uint32 i = 0U; i < 8U; i++) {
		stm32_uart_tcp_close(links->tcp[i]);
		stm32_uart_udp_close(links->udp[i]);
	}
	free(links);
}

/* [ADV-DT-005] build the same stable graph and description from identical input */
sint32 athrill_device_build(const AthrillDeviceBuildOptions *options,
                            const AthrillDeviceTargetOps *target_ops, void *target,
                            AthrillDeviceRuntime **result)
{
	return athrill_device_rebuild(NULL, options, target_ops, target, result);
}

sint32 athrill_device_rebuild(AthrillDeviceRuntime *old_runtime,
                            const AthrillDeviceBuildOptions *options,
                            const AthrillDeviceTargetOps *target_ops, void *target,
                            AthrillDeviceRuntime **result)
{
	AthrillDeviceRuntime *runtime;
	AthrillDeviceUartLinks *links = NULL;
	uint8 digest[32];
	uint32 i;
	if (old_runtime != NULL && old_runtime->target == target) {
		links = old_runtime->uart_links;
		old_runtime->uart_links = NULL;
	}
	athrill_device_destroy(old_runtime);
	if (result == NULL) {
		destroy_uart_links(links);
		return -1;
	}
	*result = NULL;
	if (options == NULL || target_ops == NULL ||
	    !target_abi_header_ok(target_ops->abi_major, target_ops->abi_minor,
	                          target_ops->struct_size)) {
		error_line("target-abi", "/", "target-ops", "unsupported");
		destroy_uart_links(links);
		return -1;
	}
	runtime = calloc(1U, sizeof(*runtime));
	if (runtime == NULL) {
		destroy_uart_links(links);
		return -1;
	}
	runtime->uart_links = links != NULL ? links : calloc(1U, sizeof(*links));
	if (runtime->uart_links == NULL) {
		free(runtime);
		return -1;
	}
	runtime->target_ops = target_ops;
	runtime->target = target;
	athrill_bus_ports_init(&runtime->bus_ports, &options->bus,
		target_ops->time_frequency_hz != NULL && target_ops->time_now != NULL ? target_ops->time_frequency_hz(target) : 0U);
	if (load_dtb(options->dtb_path,
	             options->maximum_dtb_size != 0U ? options->maximum_dtb_size : DEFAULT_MAX_DTB,
	             &runtime->dtb, &runtime->dtb_size) != 0) {
		goto fail;
	}
	{
		int check = fdt_check_full(runtime->dtb, runtime->dtb_size);
		if (check != 0) {
			error_line("libfdt", "/", "dtb", fdt_strerror(check));
			goto fail;
		}
		if (fdt_totalsize(runtime->dtb) != runtime->dtb_size) {
			error_line("size", "/", "dtb", "trailing-or-truncated");
			goto fail;
		}
	}
	athrill_sha256(runtime->dtb, runtime->dtb_size, digest);
	for (i = 0U; i < 32U; i++) {
		sprintf(runtime->hash + i * 2U, "%02x", digest[i]);
	}
	runtime->hash[64] = 0;
	if (load_plugins(runtime, options) != 0 || inventory_nodes(runtime, options) != 0 ||
	    select_models(runtime, options) != 0 ||
	    validate_screens(runtime) != 0 ||
	    validate_sensor_host_wiring(runtime, options) != 0 ||
	    build_dependencies(runtime) != 0 ||
	    validate_common_properties(runtime) != 0 ||
	    stable_topological_sort(runtime) != 0 || build_tick_order(runtime) != 0 ||
	    validate_and_create(runtime) != 0 ||
	    register_and_connect(runtime) != 0) {
		goto fail;
	}
	log_runtime(runtime, options);
#ifdef ATHRILL_DEVICE_TICK_SKIP
	runtime->tick_skip = tick_skip_requested(options);
	if (runtime->tick_skip) {
		fprintf(stderr, "INFO: device tick skipping on (models that report a tick contract)\n");
	}
#endif
	*result = runtime;
	return 0;
fail:
	athrill_device_destroy(runtime);
	return -1;
}

sint32 athrill_device_reset(AthrillDeviceRuntime *runtime)
{
	uint32 i;
	if (runtime == NULL) {
		return -1;
	}
	for (i = 0U; i < runtime->gpio_watch_count; i++) {
		runtime->gpio_watches[i].level = FALSE;
	}
	if (runtime->bus_ports.count != 0U) {
		athrill_bus_ports_reset(&runtime->bus_ports, runtime->target_ops->time_now(runtime->target));
	}
	for (i = 0U; i < runtime->order_count; i++) {
		NodeRecord *node = &runtime->nodes[runtime->order[i]];
		if (node->created && node->model->reset != NULL && node->model->reset(node->instance) != 0) {
			error_line("reset", node->path, "-", node->model->model_name);
			return -1;
		}
#ifdef ATHRILL_DEVICE_TICK_SKIP
		node->tick_contract = ATHRILL_DEVICE_TICK_EVERY;	/* reported again by its next tick */
		node->tick_requested = FALSE;
#endif
	}
#ifdef ATHRILL_DEVICE_TICK_SKIP
	runtime->tick_active_valid = FALSE;
	runtime->tick_quiet = FALSE;
#endif
	return 0;
}

static sint32 tick_one(NodeRecord *node, uint64 now,
	AthrillDeviceTickResult *result)
{
	AthrillDeviceTickResult one;

	if (!node->created || node->model->tick == NULL) {
		return 0;
	}
#ifdef ATHRILL_DEVICE_TICK_SKIP
	if (node->runtime->tick_skip) {
		if (node->tick_contract == ATHRILL_DEVICE_TICK_NONE) {
			return 0;	/* its tick does nothing: as if ticked */
		}
		if ((node->tick_contract == ATHRILL_DEVICE_TICK_DEADLINE) && !node->tick_requested
		    && (now < node->tick_due)) {
			/* as if ticked: nothing happens, its event is still that far away */
			if ((node->tick_due != ATHRILL_DEVICE_NO_EVENT)
			    && ((node->tick_due - now) < result->next_event_interval)) {
				result->next_event_interval = node->tick_due - now;
			}
			return 0;
		}
		node->tick_requested = FALSE;	/* a request made during this tick counts for the next */
	}
#endif
	one.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	one.can_skip = TRUE;
	one.contract = ATHRILL_DEVICE_TICK_EVERY;
	if (node->model->tick(node->instance, now, &one) != 0) {
		return -1;
	}
#ifdef ATHRILL_DEVICE_TICK_SKIP
	if (node->runtime->tick_skip) {
		request_dependents(node);	/* its state may have moved: its readers look again */
	}
	/* NONE also needs no event; NONE and DEADLINE need nothing busy; else EVERY */
	if ((one.contract == ATHRILL_DEVICE_TICK_NONE) && one.can_skip
	    && (one.next_event_interval == ATHRILL_DEVICE_NO_EVENT)) {
		node->tick_contract = ATHRILL_DEVICE_TICK_NONE;
		node->runtime->tick_active_valid = FALSE;
	} else if ((one.contract == ATHRILL_DEVICE_TICK_DEADLINE) && one.can_skip) {
		node->tick_contract = ATHRILL_DEVICE_TICK_DEADLINE;
		if ((one.next_event_interval == ATHRILL_DEVICE_NO_EVENT)
		    || (one.next_event_interval > (ATHRILL_DEVICE_NO_EVENT - now))) {
			node->tick_due = ATHRILL_DEVICE_NO_EVENT;
		} else {
			node->tick_due = now + one.next_event_interval;
		}
	} else {
		node->tick_contract = ATHRILL_DEVICE_TICK_EVERY;
		node->runtime->tick_quiet = FALSE;
	}
#endif
	if (one.next_event_interval < result->next_event_interval) {
		result->next_event_interval = one.next_event_interval;
	}
	if (!one.can_skip) {
		result->can_skip = FALSE;
	}
	return 0;
}

#ifdef ATHRILL_DEVICE_TICK_SKIP
static void tick_active_build(AthrillDeviceRuntime *runtime)
{
	uint32 i;

	if (runtime->tick_active == NULL) {
		runtime->tick_active = calloc(runtime->tick_order_count + 1U, sizeof(uint32));
		if (runtime->tick_active == NULL) {
			return;
		}
	}
	runtime->tick_active_count = 0U;
	for (i = 0U; i < runtime->tick_order_count; i++) {
		const NodeRecord *node = &runtime->nodes[runtime->tick_order[i]];

		if (node->created && (node->model->tick != NULL) && (node->tick_contract != ATHRILL_DEVICE_TICK_NONE)) {
			runtime->tick_active[runtime->tick_active_count++] = runtime->tick_order[i];
		}
	}
	runtime->tick_active_valid = TRUE;
}
#endif

/* X of docs/design/state/runtime.md. The device tree gives the lines, watches and ports in the same order again. */
static void runtime_fields(AthrillDeviceRuntime *runtime, const AthrillStateIo *io)
{
	for (uint32 i = 0U; i < runtime->gpio_line_count; i++) {
		ATHRILL_STATE_BOOL(io, runtime, gpio_lines[i].level);
		ATHRILL_STATE_BOOL(io, runtime, gpio_lines[i].outside);
	}
	for (uint32 i = 0U; i < runtime->gpio_watch_count; i++) {
		ATHRILL_STATE_BOOL(io, runtime, gpio_watches[i].level);
	}
	for (uint32 i = 0U; i < runtime->bus_ports.count; i++) {
		ATHRILL_STATE_U64(io, runtime, bus_ports.ports[i].line_busy_until);
	}
#ifdef ATHRILL_DEVICE_TICK_SKIP
	/* A part whose tick is left out keeps an old clock. It must be left out after a restore too. */
	for (uint32 i = 0U; runtime->tick_skip && i < runtime->node_count; i++) {
		if (ATHRILL_STATE_U32(io, runtime, nodes[i].tick_contract, UINT32_MAX) == ATHRILL_DEVICE_TICK_DEADLINE) {
			ATHRILL_STATE_U64(io, runtime, nodes[i].tick_due);
			ATHRILL_STATE_BOOL(io, runtime, nodes[i].tick_requested);
		}
	}
#endif
}

static void model_state(NodeRecord *node, const AthrillStateParts *parts)
{
	const AthrillDeviceModelOps *model = node->model;
	const AthrillDeviceStateOps *state = NULL;

	if (model->abi_minor >= 36U && model->struct_size >= offsetof(AthrillDeviceModelOps, child_target)) {
		state = model->state;
	}
	if (state == NULL || state->abi != ATHRILL_STATE_ABI || state->struct_size < sizeof(*state) ||
	    (state->version != 0U && (state->type == NULL || !state->type[0] || state->fields == NULL))) {
		char reason[ERROR_TEXT_SIZE];
		snprintf(reason, sizeof(reason), "model %s has no snapshot support", model->model_name);
		parts->refuse(parts->context, "device", node->path, reason);
		return;
	}
	if (state->version == 0U) {
		return;
	}
	if (parts->mode == ATHRILL_STATE_LOADED) {
		if (state->loaded != NULL) {
			state->loaded(node->instance);
		}
	} else {
		const AthrillStateIo *io = parts->begin(parts->context, "device", node->path,
			state->type, state->version);
		if (io != NULL) {
			if (parts->mode == ATHRILL_STATE_ASK && state->ask != NULL) {
				state->ask(node->instance, io);
			}
			state->fields(node->instance, io);
			parts->end(parts->context);
		}
	}
	if (state->parts != NULL) {
		state->parts(node->instance, parts);
	}
}

void athrill_device_state(AthrillDeviceRuntime *runtime, const AthrillStateParts *parts)
{
	if (runtime == NULL) {
		return;
	}
	if (parts->abi != ATHRILL_STATE_ABI) {
		parts->refuse(parts->context, "board", "", "athrill3 and the devices have different versions of athrill_state.h");
		return;
	}
	if (parts->mode != ATHRILL_STATE_LOADED) {
		const AthrillStateIo *io = parts->begin(parts->context, "board", "", "athrill-device", 2U);
		if (io != NULL) {
			runtime_fields(runtime, io);
			parts->end(parts->context);
		}
	}
	for (uint32 i = 0U; i < runtime->order_count; i++) {
		NodeRecord *node = &runtime->nodes[runtime->order[i]];
		if (node->created && node->model != &structural_model) {
			model_state(node, parts);
		}
	}
}

static sint32 tick_models(AthrillDeviceRuntime *runtime, uint64 now, AthrillDeviceTickResult *result)
{
	uint32 i;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
#ifdef ATHRILL_DEVICE_TICK_SKIP
	if (runtime->tick_skip) {
		if (runtime->tick_quiet && (now < runtime->tick_quiet_due)) {
			if (runtime->tick_quiet_due != ATHRILL_DEVICE_NO_EVENT) {
				result->next_event_interval = runtime->tick_quiet_due - now;
			}
			return 0;
		}
		if (!runtime->tick_active_valid) {
			tick_active_build(runtime);
		}
		if (runtime->tick_active_valid) {
			runtime->tick_quiet = TRUE;	/* until a model is EVERY or asks for a tick */
			/* the same order without the NONE nodes, which tick_one() would pass over */
			for (i = 0U; i < runtime->tick_active_count; i++) {
				if (tick_one(&runtime->nodes[runtime->tick_active[i]], now, result) != 0) {
					runtime->tick_quiet = FALSE;
					return -1;
				}
			}
			runtime->tick_quiet_due = (result->next_event_interval == ATHRILL_DEVICE_NO_EVENT) ?
				ATHRILL_DEVICE_NO_EVENT : (now + result->next_event_interval);
			return 0;
		}
	}
#endif
	for (i = 0U; i < runtime->tick_order_count; i++) {
		NodeRecord *node = &runtime->nodes[runtime->tick_order[i]];
		if (tick_one(node, now, result) != 0) {
			return -1;
		}
	}
	return 0;
}

sint32 athrill_device_tick(AthrillDeviceRuntime *runtime, uint64 now,
                           AthrillDeviceTickResult *result)
{
	uint64 next;
	if (runtime == NULL || result == NULL) {
		return -1;
	}
	if (runtime->bus_ports.count == 0U) {
		return tick_models(runtime, now, result);
	}
	athrill_bus_ports_deliver(&runtime->bus_ports, now);
	if (tick_models(runtime, now, result) != 0) {
		return -1;
	}
	next = athrill_bus_ports_next(&runtime->bus_ports, now);
	if (next < result->next_event_interval) {
		result->next_event_interval = next;
	}
	return 0;
}

#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
sint32 athrill_device_test_open_panel(AthrillDeviceRuntime *runtime, NetSocket socket)
{
	for (uint32 i = 0; i < runtime->node_count; i++) {
		NodeRecord *node = &runtime->nodes[i];
		if (node->created && node->model == &athrill_device_st7586s_model) {
			return st7586s_test_open_screen(node->instance, socket);
		}
	}
	return -1;
}
#endif

void athrill_device_finish(AthrillDeviceRuntime *runtime)
{
	static const struct {
		const AthrillDeviceModelOps *model;
		void (*finish)(void *);
	} outputs[] = {
		{ &athrill_device_st7586s_model, st7586s_finish },
		{ &athrill_device_pwm_beeper_model, pwm_beeper_finish }
	};
	uint32 i, j;
	if (runtime == NULL) {
		return;
	}
	if (runtime->bus_ports.count != 0U) {
		athrill_bus_ports_close(&runtime->bus_ports, runtime->target_ops->time_now(runtime->target));
	}
	for (i = 0; i < runtime->node_count; i++) {
		NodeRecord *node = &runtime->nodes[i];
		for (j = 0; node->created && j < sizeof(outputs) / sizeof(outputs[0]); j++) {
			if (node->model == outputs[j].model) {
				outputs[j].finish(node->instance);
			}
		}
	}
	for (i = 0; i < runtime->plugin_count; ++i) {
		PluginRecord *plugin = &runtime->plugins[i];
		void (*finish)(const AthrillDeviceModelOps *, void *) =
			(void (*)(const AthrillDeviceModelOps *, void *))dlsym(plugin->handle, ATHRILL_DEVICE_FINISH_SYMBOL);
		if (finish == NULL) {
			continue;
		}
		for (j = 0; j < runtime->node_count; ++j) {
			NodeRecord *node = &runtime->nodes[j];
			if (node->created && node->matched != NULL &&
				strcmp(node->matched, plugin->configured_compatible) == 0) {
				finish(node->model, node->instance);
			}
		}
	}
}

void athrill_device_destroy(AthrillDeviceRuntime *runtime)
{
	uint32 i, j;
	if (runtime == NULL) {
		return;
	}
	if (runtime->order != NULL)
		for (i = runtime->order_count; i > 0U; i--) {
			NodeRecord *node = &runtime->nodes[runtime->order[i - 1U]];
			for (j = node->window_count; j > 0U; j--)
				if (node->windows[j - 1U].registered &&
				    node->target_ops->mmio_unregister != NULL) {
					node->target_ops->mmio_unregister(node->target, node->windows[j - 1U].token);
				}
			if (node->created && node->model != NULL &&
			    node->model->destroy != NULL) {
				node->model->destroy(node->instance);
			}
		}
	athrill_bus_ports_free(&runtime->bus_ports);
	destroy_uart_links(runtime->uart_links);
	if (runtime->plugins != NULL)
		for (i = runtime->plugin_count; i > 0U;
		     i--)
			if (runtime->plugins[i - 1U].handle != NULL) {
				dlclose(runtime->plugins[i - 1U].handle);
			}
	if (runtime->nodes != NULL)
		for (i = 0U; i < runtime->node_count; i++) {
#ifdef ATHRILL_DEVICE_TICK_SKIP
			free(runtime->nodes[i].tick_dependents);
#endif
			free(runtime->nodes[i].dma_channels);
			free(runtime->nodes[i].dma_tuples);
			free(runtime->nodes[i].dependencies);
			free(runtime->nodes[i].path);
		}
	free(runtime->plugins);
	free(runtime->gpio_watches);
	free(runtime->gpio_lines);
	free(runtime->gpio_subscribers);
	free(runtime->order);
	free(runtime->tick_order);
#ifdef ATHRILL_DEVICE_TICK_SKIP
	free(runtime->tick_active);
#endif
	free(runtime->nodes);
	free(runtime->dtb);
	free(runtime);
}

/* A chip address such as the RP1's can exceed 32 bits. Use the same
 * provider ID as gpio_resolve when the unit address does not fit.
 */
static uint64 host_gpio_handle(const AthrillDeviceRuntime *runtime, const char *path, uint32 pin)
{
	uint32 address;

	if (path_unit_address(path, &address) != 0) {
		for (uint32 i = 0U; i < runtime->node_count; i++) {
			const NodeRecord *node = &runtime->nodes[i];

			if (strcmp(node->path, path) == 0) {
				return gpio_handle(path, node->public_node.id, pin);
			}
		}
	}
	return gpio_handle(path, 0U, pin);
}

/* ABI 1.16: a level driven onto a GPIO line from outside the models. */
sint32 athrill_device_gpio_drive(AthrillDeviceRuntime *runtime,
	const char *provider_path, uint32 pin, std_bool level)
{
	AthrillDeviceGpioLine line;
	if (runtime == NULL || provider_path == NULL) {
		return -1;
	}
	line.value = host_gpio_handle(runtime, provider_path, pin);
	return runtime_gpio_drive(runtime, line, level);
}

sint32 athrill_device_gpio_level(AthrillDeviceRuntime *runtime,
	const char *provider_path, uint32 pin, std_bool *level)
{
	RuntimeGpioLine *g;
	if (runtime == NULL || provider_path == NULL || level == NULL) {
		return -1;
	}
	g = gpio_line_of(runtime, host_gpio_handle(runtime, provider_path, pin), FALSE);
	if (g == NULL) {
		return -1;
	}
	*level = g->level;
	return 0;
}

sint32 athrill_device_target_node_u32(AthrillDeviceRuntime *runtime,
                                      const char *compatible, const char *property,
                                      uint32 index, uint32 *value)
{
	uint32 i;
	if (runtime == NULL || compatible == NULL || property == NULL || value == NULL) {
		return -1;
	}
	for (i = 0U; i < runtime->node_count; i++) {
		const NodeRecord *node = &runtime->nodes[i];
		const fdt32_t *cells;
		const char *list;
		int length, at;
		std_bool found = FALSE;
		if (!node->enabled) {
			continue;
		}
		list = fdt_getprop(runtime->dtb, node->offset, "compatible", &length);
		if (!string_property_valid(list, length)) {
			continue;
		}
		for (at = 0; at < length && !found; at += (int)strlen(list + at) + 1) {
			found = (strcmp(list + at, compatible) == 0) ? TRUE : FALSE;
		}
		if (!found) {
			continue;
		}
		cells = fdt_getprop(runtime->dtb, node->offset, property, &length);
		if (cells == NULL || length < 0 || (uint32)length / 4U <= index) {
			return -1;
		}
		*value = fdt32_to_cpu(cells[index]);
		return 0;
	}
	return -1;
}

/* ABI 1.17: a debugger character to the console listener. */
sint32 athrill_device_console_input(AthrillDeviceRuntime *runtime, uint32 channel,
	uint8 data)
{
	if (runtime == NULL || channel >= CONSOLE_CHANNELS ||
	    runtime->console_receive[channel] == NULL) {
		return -1;
	}
	return runtime->console_receive[channel](runtime->console_instance[channel], data);
}

sint32 athrill_device_console_arrived(AthrillDeviceRuntime *runtime, uint32 channel)
{
	if (runtime == NULL || channel >= CONSOLE_CHANNELS ||
	    runtime->console_listener[channel] == NULL) {
		return -1;
	}
	resource_request_tick(runtime->console_listener[channel]);
	return 0;
}
