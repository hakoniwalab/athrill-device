/* SPDX-License-Identifier: MIT */
#include <stddef.h>
#include "athrill_device_if.h"
#include "athrill_protocol_i2c.h"
#include "athrill_protocol_spi.h"
#include "athrill_protocol_uart.h"

#include "test_check.h"
#include "state_check.h"
#include "ethernet_link.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern const AthrillDeviceModelOps athrill_device_stm32_tim_model;

typedef struct {
	uint64 addresses[16];
	uint64 sizes[16];
	const AthrillDeviceMmioOps *ops;
	void *instance;
	uint32 registered;
	uint32 irq_resolved;
	uint32 gpio_resolved;
	AthrillDeviceGpioEdge gpio_edges[192];
	void *gpio_edge_instances[192];
	std_bool gpio_levels[192];
	uint32 gpio_driven;
	uint32 irq_set_count;
	uint64 last_irq;
	uint64 clock;
	uint64 frequency;
	float32 actuator_values[16];
	uint32 actuator_count;
	uint32 dma_resolved;
	uint32 spi_bound;
	const AthrillDeviceSpiPeripheralOps *spi_ops;
	void *spi_instance;
	uint32 i2c_bound;
	const AthrillDeviceI2cPeripheralOps *i2c_ops;
	void *i2c_instance;
	uint32 uart_bound;
	const AthrillDeviceUartPeripheralOps *uart_ops;
	void *uart_instance;
	AthrillDeviceNodeId uart_peripheral;
	AthrillUartProtocol *uart_protocol;
	uint64 uart_time;
	uint8 uart_output[256];
	uint32 uart_output_count;
	std_bool checking;
} TestTarget;

typedef struct {
	AthrillChannel *channel;
	AthrillSpiProtocol *protocol;
} TestSpiConnection;

typedef struct {
	AthrillChannel *channel;
	AthrillI2cProtocol *protocol;
	uint64 time;
} TestI2cConnection;

typedef struct {
	AthrillChannel *channel;
	AthrillUartProtocol *protocol;
} TestUartConnection;

static sint32 uart_child_receive(void *context, uint8 data,
	uint64 completion_time)
{
	TestTarget *target = context;
	(void)completion_time;
	return target->uart_ops->receive_byte(target->uart_instance, data);
}

static sint32 uart_owner_receive(void *context, uint8 data,
	uint64 completion_time)
{
	TestTarget *target = context;
	(void)completion_time;
	TEST_CHECK(target->uart_output_count < sizeof(target->uart_output));
	target->uart_output[target->uart_output_count++] = data;
	return 0;
}

static void uart_connect(TestTarget *target, TestUartConnection *connection)
{
	AthrillChannelConfig config;
	AthrillUartTiming timing = {1000000U, 100000U, 8U, 1U, FALSE};
	memset(&config, 0, sizeof(config));
	config.peripheral_width = 1U;
	config.memory_width = 1U;
	config.capacity = 1U;
	config.threshold = 1U;
	config.burst = 1U;
	config.count_kind = ATHRILL_CHANNEL_COUNT_SELECTION;
	config.directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE;
	TEST_CHECK(athrill_channel_create(&config, &connection->channel) == 0);
	TEST_CHECK(athrill_uart_protocol_create(connection->channel, &timing,
		uart_child_receive, target, uart_owner_receive, target,
		&connection->protocol) == 0);
	TEST_CHECK(athrill_uart_open(connection->protocol, 0U) == 0);
	target->uart_protocol = connection->protocol;
	target->uart_time = 1U;
}

static void uart_transfer(TestTarget *target, uint8 data)
{
	uint64 completion;
	TEST_CHECK(athrill_uart_send_to_child(target->uart_protocol, data,
		target->uart_time++, &completion) == 0);
}

static void uart_disconnect(TestTarget *target,
	TestUartConnection *connection)
{
	TEST_CHECK(athrill_uart_close(connection->protocol,
		target->uart_time++) == 0);
	target->uart_protocol = NULL;
	athrill_uart_protocol_destroy(connection->protocol);
	athrill_channel_destroy(connection->channel);
}

static std_bool i2c_child_start(void *context, std_bool read,
	std_bool repeated, uint64 time)
{
	TestTarget *target = context;
	(void)repeated;
	(void)time;
	TEST_CHECK(target->i2c_ops->start != NULL);
	return target->i2c_ops->start(target->i2c_instance, read);
}

static std_bool i2c_child_write(void *context, uint8 data, uint64 time)
{
	TestTarget *target = context;
	(void)time;
	TEST_CHECK(target->i2c_ops->write_byte != NULL);
	target->i2c_ops->write_byte(target->i2c_instance, data);
	return TRUE;
}

static sint32 i2c_child_read(void *context, uint8 *data,
	std_bool master_ack, uint64 time)
{
	TestTarget *target = context;
	(void)master_ack;
	(void)time;
	TEST_CHECK(target->i2c_ops->read_byte != NULL);
	*data = target->i2c_ops->read_byte(target->i2c_instance);
	return 0;
}

static void i2c_child_stop(void *context, uint64 time)
{
	TestTarget *target = context;
	(void)time;
	TEST_CHECK(target->i2c_ops->stop != NULL);
	target->i2c_ops->stop(target->i2c_instance);
}

static const AthrillI2cChildOps i2c_child_ops = {
	i2c_child_start, i2c_child_write, i2c_child_read, i2c_child_stop
};

static void i2c_connect(TestTarget *target, uint16 address,
	TestI2cConnection *connection)
{
	AthrillChannelConfig config;
	memset(&config, 0, sizeof(config));
	config.peripheral_width = 1U;
	config.memory_width = 1U;
	config.capacity = 1U;
	config.threshold = 1U;
	config.burst = 1U;
	config.selection.kind = ATHRILL_CHANNEL_SELECT_ADDRESS;
	config.selection.value = address;
	config.count_kind = ATHRILL_CHANNEL_COUNT_SELECTION;
	config.directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE;
	TEST_CHECK(athrill_channel_create(&config, &connection->channel) == 0);
	TEST_CHECK(athrill_i2c_protocol_create(connection->channel, &i2c_child_ops,
		target, &connection->protocol) == 0);
	connection->time = 1U;
}

static sint32 i2c_transfer_messages(TestI2cConnection *connection,
	uint16 address, AthrillDeviceI2cMessage *messages, uint32 count)
{
	uint32 message, byte;
	for (message = 0U; message < count; message++) {
		AthrillDeviceI2cMessage *current = &messages[message];
		if (athrill_i2c_start(connection->protocol, address, current->read,
			connection->time++) != 1) {
			return -1;
		}
		for (byte = 0U; byte < current->size; byte++) {
			if (current->read) {
				if (athrill_i2c_read(connection->protocol,
					&current->data[byte], byte + 1U < current->size,
					connection->time++) != 0) {
					return -1;
				}
			} else {
				std_bool ack;
				if (athrill_i2c_write(connection->protocol,
					current->data[byte], &ack,
					connection->time++) != 0 || !ack) {
					return -1;
				}
			}
		}
		if (current->stop && athrill_i2c_stop(connection->protocol,
			connection->time++) != 0) {
			return -1;
		}
	}
	return 0;
}

static void i2c_disconnect(TestI2cConnection *connection)
{
	athrill_i2c_protocol_destroy(connection->protocol);
	athrill_channel_destroy(connection->channel);
}

static void spi_child_select(void *context, uint64 time)
{
	TestTarget *target = context;
	(void)time;
	target->spi_ops->set_chip_select(target->spi_instance, TRUE);
}

static sint32 spi_child_exchange(void *context, uint8 transmitted,
	uint8 *received, uint64 time)
{
	TestTarget *target = context;
	(void)time;
	*received = target->spi_ops->exchange_byte(target->spi_instance,
		transmitted);
	return 0;
}

static void spi_child_deselect(void *context, uint64 time)
{
	TestTarget *target = context;
	(void)time;
	target->spi_ops->set_chip_select(target->spi_instance, FALSE);
}

static const AthrillSpiChildOps spi_child_ops = {
	spi_child_select, spi_child_exchange, spi_child_deselect
};

static void spi_connect(TestTarget *target, uint32 chip_select,
	TestSpiConnection *connection)
{
	AthrillChannelConfig config;
	memset(&config, 0, sizeof(config));
	config.peripheral_width = 1U;
	config.memory_width = 1U;
	config.capacity = 1U;
	config.threshold = 1U;
	config.burst = 1U;
	config.selection.kind = ATHRILL_CHANNEL_SELECT_CHIP;
	config.selection.value = chip_select;
	config.count_kind = ATHRILL_CHANNEL_COUNT_SELECTION;
	config.directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE;
	TEST_CHECK(athrill_channel_create(&config, &connection->channel) == 0);
	TEST_CHECK(athrill_spi_protocol_create(connection->channel, &spi_child_ops,
		target, &connection->protocol) == 0);
	TEST_CHECK(athrill_spi_select(connection->protocol, chip_select, 1U) == 1);
}

static uint8 spi_transfer(TestSpiConnection *connection, uint8 transmitted,
	uint64 time)
{
	uint8 received;
	TEST_CHECK(athrill_spi_exchange(connection->protocol, transmitted, &received,
		time) == 0);
	return received;
}

static void spi_disconnect(TestSpiConnection *connection, uint64 time)
{
	TEST_CHECK(athrill_spi_deselect(connection->protocol, time) == 0);
	athrill_spi_protocol_destroy(connection->protocol);
	athrill_channel_destroy(connection->channel);
}

static sint32 mmio_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance,
	AthrillDeviceMmioToken *token)
{
	TestTarget *target = context;
	TEST_CHECK(target->registered < 16U);
	target->addresses[target->registered] = address;
	target->sizes[target->registered] = size;
	target->ops = ops;
	target->instance = instance;
	target->registered++;
	token->value = target->registered;
	return 0;
}

static void mmio_unregister(void *context, AthrillDeviceMmioToken token)
{
	TestTarget *target = context;
	(void)token;
	target->registered--;
}

static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec,
	AthrillDeviceIrqLine *line)
{
	TestTarget *target = context;
	TEST_CHECK(spec->cell_count == 1U);
	target->irq_resolved++;
	line->value = spec->cells[0];
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line,
	std_bool asserted)
{
	TestTarget *target = context;
	TEST_CHECK(asserted);
	target->irq_set_count++;
	target->last_irq = line.value;
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	(void)line;
	return FALSE;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line,
	std_bool level)
{
	TestTarget *target = context;
	uint32 pin = (uint32)line.value - 1U;
	TEST_CHECK(pin < 192U);
	target->gpio_levels[pin] = level;
	target->gpio_driven++;
	if (target->gpio_edges[pin] != NULL) {
		target->gpio_edges[pin](target->gpio_edge_instances[pin], level);
	}
	return 0;
}

static sint32 gpio_outputs(void *context, const AthrillDeviceGpioLine *lines,
	uint32 count, uint32 levels)
{
	TestTarget *target = context;
	uint32 index;
	for (index = 0U; index < count; index++) {
		uint32 pin = (uint32)lines[index].value - 1U;
		std_bool level = (levels & (1U << index)) != 0U;
		if (pin >= 192U) {
			return -1;
		}
		if (target->gpio_levels[pin] != level &&
		    gpio_drive(context, lines[index], level) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 gpio_subscribe(void *context, AthrillDeviceGpioLine line,
	AthrillDeviceGpioEdge callback, void *instance)
{
	TestTarget *target = context;
	uint32 pin = (uint32)line.value - 1U;
	TEST_CHECK(pin < 192U && callback != NULL);
	target->gpio_edges[pin] = callback;
	target->gpio_edge_instances[pin] = instance;
	return 0;
}

static sint32 gpio_resolve(void *context, const AthrillDeviceSpecifier *spec,
	AthrillDeviceGpioLine *line)
{
	TestTarget *target = context;
	TEST_CHECK(spec->cell_count == 2U);
	target->gpio_resolved++;
	line->value = target->gpio_resolved;
	return 0;
}

static sint32 dma_resolve(void *context, const AthrillDeviceSpecifier *spec,
	AthrillDeviceDmaChannel *channel)
{
	TestTarget *target = context;
	TEST_CHECK(spec->cell_count == 1U && spec->cells[0] == 9U);
	target->dma_resolved++;
	channel->value = spec->cells[0];
	return 0;
}

static sint32 spi_bind(void *context, AthrillDeviceNodeId controller,
	uint32 chip_select, const AthrillDeviceSpecifier *gpio,
	const AthrillDeviceSpiPeripheralOps *ops, void *instance,
	AthrillDeviceSpiEndpoint *endpoint)
{
	TestTarget *target = context;
	(void)controller;
	(void)gpio;
	(void)ops;
	(void)instance;
	TEST_CHECK(chip_select == 0U);
	target->spi_bound++;
	endpoint->value = 101U;
	return 0;
}

static sint32 spi_bind_node(void *context,
	const AthrillDeviceNode *controller, uint32 chip_select,
	const AthrillDeviceSpecifier *gpio,
	const AthrillDeviceSpiPeripheralOps *ops, void *instance,
	AthrillDeviceSpiEndpoint *endpoint)
{
	TestTarget *target = context;
	(void)gpio;
	TEST_CHECK(controller != NULL && strstr(controller->path, "spi@") != NULL);
	TEST_CHECK(chip_select == 0U);
	target->spi_bound++;
	target->spi_ops = ops;
	target->spi_instance = instance;
	endpoint->value = 104U;
	return 0;
}

static sint32 i2c_bind(void *context, AthrillDeviceNodeId controller,
	uint16 address, const AthrillDeviceI2cPeripheralOps *ops, void *instance,
	AthrillDeviceI2cEndpoint *endpoint)
{
	TestTarget *target = context;
	(void)controller;
	(void)ops;
	(void)instance;
	TEST_CHECK(address == 0x0EU);
	target->i2c_bound++;
	endpoint->value = 102U;
	return 0;
}

static sint32 i2c_bind_node(void *context,
	const AthrillDeviceNode *controller, uint16 address,
	const AthrillDeviceI2cPeripheralOps *ops, void *instance,
	AthrillDeviceI2cEndpoint *endpoint)
{
	TestTarget *target = context;
	TEST_CHECK(controller != NULL && strstr(controller->path, "i2c@") != NULL);
	TEST_CHECK(address == 0x0eU);
	target->i2c_bound++;
	target->i2c_ops = ops;
	target->i2c_instance = instance;
	endpoint->value = 105U;
	return 0;
}

static sint32 uart_bind(void *context, AthrillDeviceNodeId controller,
	const AthrillDeviceUartPeripheralOps *ops, void *instance,
	AthrillDeviceUartEndpoint *endpoint)
{
	TestTarget *target = context;
	(void)controller;
	(void)ops;
	(void)instance;
	target->uart_bound++;
	endpoint->value = 103U;
	return 0;
}

static sint32 uart_bind_nodes(void *context,
	const AthrillDeviceNode *controller, const AthrillDeviceNode *peripheral,
	const AthrillDeviceUartPeripheralOps *ops, void *instance,
	AthrillDeviceUartEndpoint *endpoint)
{
	TestTarget *target = context;
	TEST_CHECK(controller != NULL && strstr(controller->path, "uart@") != NULL);
	TEST_CHECK(peripheral != NULL);
	target->uart_bound++;
	target->uart_ops = ops;
	target->uart_instance = instance;
	target->uart_peripheral = peripheral->id;
	endpoint->value = 106U;
	return 0;
}

static sint32 uart_send_from_node(void *context,
	AthrillDeviceNodeId peripheral, uint8 data)
{
	TestTarget *target = context;
	uint64 completion;
	TEST_CHECK(peripheral == target->uart_peripheral);
	if (target->uart_protocol != NULL) {
		return athrill_uart_send_from_child(target->uart_protocol, data,
			target->uart_time++, &completion);
	}
	TEST_CHECK(target->uart_output_count < sizeof(target->uart_output));
	target->uart_output[target->uart_output_count++] = data;
	return 0;
}

static uint64 time_frequency(void *context)
{
	TestTarget *target = context;
	TEST_CHECK(!target->checking);
	return target->frequency != 0U ? target->frequency : 216000000U;
}

static uint64 time_now(void *context)
{
	TEST_CHECK(!((TestTarget *)context)->checking);
	return ((TestTarget *)context)->clock;
}

static sint32 actuator_output(void *context, const float32 *values,
	uint32 count)
{
	TestTarget *target = context;
	TEST_CHECK(count <= 16U);
	memcpy(target->actuator_values, values, count * sizeof(*values));
	target->actuator_count = count;
	return 0;
}

static sint32 sensor_sample(void *context, AthrillDeviceSensorSample *sample)
{
	(void)context;
	memset(sample, 0, sizeof(*sample));
	sample->magnetic_field[0] = -0.05F;
	sample->magnetic_field[1] = 0.2F;
	sample->magnetic_field[2] = -0.4F;
	return 0;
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
	.spi_bind = spi_bind,
	.i2c_bind = i2c_bind,
	.uart_bind = uart_bind,
	.gpio_resolve = gpio_resolve,
	.gpio_drive = gpio_drive,
	.gpio_subscribe = gpio_subscribe,
	.gpio_outputs = gpio_outputs,
	.dma_resolve = dma_resolve,
	.time_frequency_hz = time_frequency,
	.spi_bind_node = spi_bind_node,
	.i2c_bind_node = i2c_bind_node,
	.uart_bind_nodes = uart_bind_nodes,
	.uart_send_from_node = uart_send_from_node,
	.actuator_output = actuator_output,
	.sensor_sample = sensor_sample,
};

static void path(char *buffer, size_t size, const char *name)
{
	snprintf(buffer, size, "%s/%s", TEST_DTB_DIR, name);
}

static int build(const char *dtb, const AthrillDevicePluginPath *plugins,
	uint32 plugin_count, const AthrillDeviceTargetOps *ops,
	TestTarget *target, AthrillDeviceRuntime **runtime)
{
	AthrillDeviceBuildOptions options;
	memset(&options, 0, sizeof(options));
	options.dtb_path = dtb;
	options.plugins = plugins;
	options.plugin_count = plugin_count;
	options.maximum_dtb_size = 1024U * 1024U;
	return athrill_device_build(&options, ops, target, runtime);
}

static sint32 mip_irq(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	TestTarget *target = context;

	TEST_CHECK(spec->provider == 2U && strcmp(spec->provider_path, "/gic") == 0);
	TEST_CHECK(strcmp(spec->provider_compatible, "arm,gic-v3") == 0);
	TEST_CHECK(spec->cell_count == 3U && spec->cells[0] == 0U && spec->cells[2] == 1U);
	TEST_CHECK(spec->cells[1] == 100U + target->irq_resolved);
	target->irq_resolved++;
	line->value = spec->cells[1];
	return 0;
}

static sint32 rp1_message(void *context, uint64 address, const void *data, uint32 size)
{
	TestTarget *target = context;
	const uint8 *bytes = data;

	TEST_CHECK(address == 0x3020U && size == 4U);
	TEST_CHECK(bytes[0] == target->last_irq && bytes[1] == 0U && bytes[2] == 0U && bytes[3] == 0U);
	target->irq_set_count++;
	return 0;
}

static void pci_write(TestTarget *target, uint64 address, uint32 value)
{
	TEST_CHECK(target->ops->write(target->instance, address, 4U, value) == 0);
}

static void enable_rp1(TestTarget *target, uint32 vector)
{
	const uint64 entry = 0x80000000U + 16U * vector;
	const uint64 cfg = 0x80400000U + 0x108008U + 4U * vector;
	uint64 value;

	target->last_irq = vector;
	TEST_CHECK(target->registered == 2U && target->irq_resolved == 0U);
	pci_write(target, 0x5064U, 4U);
	TEST_CHECK(target->ops->read(target->instance, 0x9000U, 4U, &value) == 0 && value == 0x00011DE4U);
	pci_write(target, 0x500CU, 0x80000000U);
	pci_write(target, 0x5070U, 0x80F08000U);
	pci_write(target, 0x502CU, 0x101CU);
	pci_write(target, 0x50ACU, 0x3001U);
	pci_write(target, 0x1020U, 0x80F08000U);
	pci_write(target, 0x1004U, 6U);
	pci_write(target, 0x9010U, 0x80000000U);
	pci_write(target, 0x9014U, 0x80400000U);
	pci_write(target, 0x9004U, 6U);
	pci_write(target, entry, 0x1020U);
	pci_write(target, entry + 8U, vector);
	pci_write(target, entry + 12U, 0U);
	pci_write(target, 0x90B0U, 0x80000000U);
	pci_write(target, cfg, 9U);
}

static void test_rp1_uart(void)
{
	const uint64 cfg = 0x80400000U + 0x108008U + 4U * 25U;
	const uint64 uart = 0x80430000U;
	AthrillDeviceTargetOps ops = target_ops;
	AthrillDeviceRuntime *runtime = NULL;
	TestTarget target = {0};
	char dtb[1024];
	uint64 value;

	ops.memory_write = rp1_message;
	path(dtb, sizeof(dtb), "rp1-uart.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &target, &runtime) == 0);
	enable_rp1(&target, 25U);
	pci_write(&target, uart + 0x30U, 0x301U);
	pci_write(&target, uart + 0x38U, 0x20U);
	pci_write(&target, uart, 'A');
	TEST_CHECK(target.irq_set_count == 1U);
	pci_write(&target, cfg + 0x800U, 4U);
	TEST_CHECK(target.irq_set_count == 2U);
	pci_write(&target, uart + 0x44U, 0x20U);
	pci_write(&target, cfg + 0x800U, 4U);
	TEST_CHECK(target.irq_set_count == 2U);
	pci_write(&target, 0x5064U, 0U);
	pci_write(&target, 0x5064U, 4U);
	pci_write(&target, 0x9014U, 0x80400000U);
	pci_write(&target, 0x9004U, 6U);
	TEST_CHECK(target.ops->read(target.instance, uart + 0x38U, 4U, &value) == 0 && value == 0x20U);
	TEST_CHECK(target.ops->read(target.instance, cfg, 4U, &value) == 0 && value == 0U);
	athrill_device_destroy(runtime);
	TEST_CHECK(target.registered == 0U);
}

static void test_pci(void)
{
	TestTarget target = {0};
	AthrillDeviceRuntime *runtime = NULL;
	AthrillDeviceTargetOps ops = target_ops;
	char dtb[1024];
	uint64 value;

	path(dtb, sizeof(dtb), "pci-ranges.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 1U && target.addresses[0] == 0x8140U && target.sizes[0] == 0x20U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	memset(&target, 0, sizeof(target));
	path(dtb, sizeof(dtb), "pcie-rp1.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 2U && target.addresses[1] == 0x80000000U);
	TEST_CHECK(target.ops->write(target.instance, 0x5064U, 4U, 4U) == 0);
	TEST_CHECK(target.ops->read(target.instance, 0x9000U, 4U, &value) == 0 && value == 0x00011DE4U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	memset(&target, 0, sizeof(target));
	ops.irq_resolve = mip_irq;
	path(dtb, sizeof(dtb), "mip.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &target, &runtime) == 0);
	TEST_CHECK(target.irq_resolved == 2U);
	athrill_device_destroy(runtime);
}

static void check_pwm_timing(TestTarget *target, uint32 pulse_us,
	uint64 target_frequency)
{
	AthrillDevicePwmSample sample;
	const AthrillDevicePwmProviderOps *pwm =
		athrill_device_stm32_tim_model.pwm;
	TEST_CHECK(pwm != NULL && pwm->sample != NULL);
	TEST_CHECK(pwm->sample(target->instance, 1U, &sample) == 0);
	TEST_CHECK(sample.enabled);
	TEST_CHECK(sample.high_clocks ==
		target_frequency * (uint64)pulse_us / 1000000U);
	TEST_CHECK(sample.period_clocks ==
		target_frequency * 20000U / 1000000U);
}

static void expect_failure(const char *name, TestTarget *target)
{
	char dtb[1024];
	AthrillDeviceRuntime *runtime = NULL;
	path(dtb, sizeof(dtb), name);
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, target, &runtime) != 0);
	TEST_CHECK(runtime == NULL && target->registered == 0U);
}

typedef struct {
	StateBuffer buffers[8];
	AthrillStateIo io;
	AthrillStateMode mode;
	uint32 count, refused;
	const char *rp1_child;
	const char *const *types;
} Parts;

static const AthrillStateIo *begin(void *context, const char *kind, const char *name,
	const char *type, uint32 version)
{
	Parts *p = context;
	if (p->count == 0U) {
		TEST_CHECK(version == 2U);
		TEST_CHECK(!strcmp(kind, "board") && !strcmp(name, "") && !strcmp(type, "athrill-device"));
	} else if (p->types) {
		TEST_CHECK(p->count < 8U && !strcmp(kind, "device") && !strcmp(type, p->types[p->count]));
		TEST_CHECK(version == (p->count == 2U ? 3U : !strcmp(type, "raspberrypi,rp1-gpio") ? 2U : 1U));
	} else if (p->rp1_child) {
		const char *const types[] = {"", "brcm,bcm2712-pcie", "pci1de4,1", p->rp1_child};

		TEST_CHECK(p->count < 4U && !strcmp(kind, "device") && !strcmp(type, types[p->count]));
		TEST_CHECK(version == (p->count == 2U ? 3U : !strcmp(type, "raspberrypi,rp1-gpio") ? 2U : 1U));
	} else {
		TEST_CHECK(p->count == 1U && !strcmp(kind, "device") && !strcmp(name, "/uart@9000000"));
		TEST_CHECK(!strcmp(type, "arm,pl011") && version == 2U);
	}
	p->io = state_io(&p->buffers[p->count++], p->mode);
	return &p->io;
}

static void end(void *context)
{
	Parts *p = context;
	StateBuffer *b = &p->buffers[p->count - 1U];
	TEST_CHECK(b->position == b->size);
}

static void refuse(void *context, const char *kind, const char *name, const char *reason)
{
	Parts *p = context;
	TEST_CHECK(!strcmp(kind, "device") && !strcmp(name, "/device@1000"));
	TEST_CHECK(strstr(reason, "test-plugin-model") != NULL);
	p->refused++;
}

static void snapshot(AthrillDeviceRuntime *runtime, Parts *p, AthrillStateMode mode, uint32 count)
{
	AthrillStateParts parts = {ATHRILL_STATE_ABI, sizeof(AthrillStateParts), mode, p, begin, end, NULL, refuse, NULL};
	p->count = 0U;
	p->mode = mode;
	athrill_device_state(runtime, &parts);
	TEST_CHECK(p->count == count);
}

static const AthrillStateIo *no_part(void *context, const char *kind, const char *name, const char *type, uint32 version)
{
	(void)context; (void)kind; (void)name; (void)type; (void)version;
	TEST_CHECK(0);
	return NULL;
}

static void other_abi(void *context, const char *kind, const char *name, const char *reason)
{
	TEST_CHECK(!strcmp(kind, "board") && !strcmp(name, "") && strstr(reason, "athrill_state.h") != NULL);
	++*(uint32 *)context;
}

static sint32 uart_irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	TestTarget *target = context;
	TEST_CHECK(!target->checking && line.value == 3U);
	target->last_irq = level;
	return 0;
}

static sint32 uart_console(void *context, uint32 channel, uint8 data)
{
	(void)context; (void)channel; (void)data;
	TEST_CHECK(0);
	return -1;
}

static void uart_batch(void *context)
{
	TEST_CHECK(!((TestTarget *)context)->checking);
}

static void test_state(void)
{
	char dtb[1024];
	AthrillDeviceTargetOps ops = target_ops;
	AthrillDeviceRuntime *a, *b;
	TestTarget original = {0}, restored = {0};
	Parts p = {0};
	std_bool level;
	uint64 value;

	ops.irq_set = uart_irq;
	ops.console_write = uart_console;
	ops.end_batch = uart_batch;
	path(dtb, sizeof(dtb), "state.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &original, &a) == 0);
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &restored, &b) == 0);
	TEST_CHECK(athrill_device_gpio_drive(a, "/gpio@40020000", 4U, FALSE) == 0);
	TEST_CHECK(original.ops->write(original.instance, 0x9000030U, 4U, 0x301U) == 0);
	TEST_CHECK(athrill_device_console_input(a, 0U, 'x') == 0);
	{
		uint32 refused = 0U;
		AthrillStateParts old = {ATHRILL_STATE_ABI - 1U, sizeof(old), ATHRILL_STATE_ASK, &refused, no_part, NULL, NULL,
			other_abi, NULL};
		athrill_device_state(a, &old);
		TEST_CHECK(refused == 1U);
	}
	snapshot(a, &p, ATHRILL_STATE_ASK, 2U);
	snapshot(a, &p, ATHRILL_STATE_SAVE, 2U);
	restored.checking = TRUE;
	snapshot(b, &p, ATHRILL_STATE_CHECK, 2U);
	TEST_CHECK(athrill_device_gpio_level(b, "/gpio@40020000", 4U, &level) == 0 && level);
	snapshot(b, &p, ATHRILL_STATE_LOAD, 2U);
	snapshot(b, &p, ATHRILL_STATE_LOADED, 0U);
	restored.checking = FALSE;
	TEST_CHECK(!p.refused);
	TEST_CHECK(athrill_device_gpio_level(b, "/gpio@40020000", 4U, &level) == 0 && !level);
	TEST_CHECK(restored.ops->read(restored.instance, 0x9000000U, 4U, &value) == 0 && value == 'x');
	athrill_device_destroy(a);
	athrill_device_destroy(b);
	free(p.buffers[0].data);
	free(p.buffers[1].data);
}

static uint32 pci_read(TestTarget *target, uint64 address)
{
	uint64 value;

	TEST_CHECK(target->ops->read(target->instance, address, 4U, &value) == 0);
	return (uint32)value;
}

#define GEM 0x80500000U
#define GEM_ACK (0x80508808U + 4U * 6U)
#define GEM_RAM 0x4000U
#define TX_RING 0x10U
#define RX_RING 0x20U
#define TX_DATA 0x101U
#define RX_DATA 0x800U
#define FRAME_SIZE 60U

/* As in tests/state/cadence_gem.c, the cable is outside the saved machine. */
struct EthernetLink {
	uint8 incoming[FRAME_SIZE];
	uint8 outgoing[FRAME_SIZE];
	uint32 pending;
	uint32 sent;
};

static EthernetLink cable;

EthernetLink *ethernet_link_open(uint32 port)
{
	TEST_CHECK(port == 5555U);
	cable = (EthernetLink){0};
	return &cable;
}

void ethernet_link_close(EthernetLink *link)
{
	TEST_CHECK(link == &cable);
}

std_bool ethernet_link_is_up(EthernetLink *link)
{
	return link == &cable;
}

uint32 ethernet_link_receive(EthernetLink *link, uint8 frame[ETHERNET_FRAME_MAX])
{
	uint32 size = link->pending;

	memcpy(frame, link->incoming, size);
	link->pending = 0U;
	return size;
}

void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size)
{
	TEST_CHECK(size == FRAME_SIZE);
	memcpy(link->outgoing, frame, size);
	link->sent++;
}

typedef struct {
	TestTarget target;
	uint8 ram[4096];
} GemTarget;

static sint32 gem_host(void *context, const char *key, const char **value)
{
	(void)context;
	if (strcmp(key, "DEVICE_CONFIG_ETHERNET_TCP_PORT") != 0) {
		return -1;
	}
	*value = "5555";
	return 0;
}

static sint32 gem_read(void *context, uint64 address, void *data, uint32 size)
{
	GemTarget *g = context;

	TEST_CHECK(address >= GEM_RAM && address - GEM_RAM + size <= sizeof(g->ram));
	memcpy(data, g->ram + (address - GEM_RAM), size);
	return 0;
}

static sint32 gem_write(void *context, uint64 address, const void *data, uint32 size)
{
	GemTarget *g = context;

	if (address == 0x3020U) {
		return rp1_message(&g->target, address, data, size);
	}
	TEST_CHECK(address >= GEM_RAM && address - GEM_RAM + size <= sizeof(g->ram));
	memcpy(g->ram + (address - GEM_RAM), data, size);
	return 0;
}

static void put_word(GemTarget *g, uint32 offset, uint32 value)
{
	for (uint32 i = 0U; i < 4U; i++) {
		g->ram[offset + i] = (uint8)(value >> (8U * i));
	}
}

static AthrillDeviceRuntime *open_gem(GemTarget *g, const AthrillDeviceTargetOps *ops)
{
	AthrillDeviceRuntime *runtime;
	char dtb[1024];

	path(dtb, sizeof(dtb), "rp1-gem.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, ops, &g->target, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	return runtime;
}

static void gem_poll(AthrillDeviceRuntime *runtime, TestTarget *target)
{
	AthrillDeviceTickResult tick;

	target->clock += time_frequency(target) / 10000U;
	TEST_CHECK(athrill_device_tick(runtime, target->clock, &tick) == 0);
}

static void start_gem(GemTarget *g)
{
	TestTarget *target = &g->target;

	/* Inbound BAR 2 maps PCI 0x10_00000000 to the target's RAM. */
	pci_write(target, 0x5034U, 0x1CU);
	pci_write(target, 0x5038U, 0x10U);
	pci_write(target, 0x50B4U, GEM_RAM | 1U);
	/* Use the low alias for TX and the full address for RX. */
	put_word(g, TX_RING, TX_DATA);
	put_word(g, TX_RING + 4U, (1U << 30) | (1U << 15) | FRAME_SIZE);
	put_word(g, RX_RING, RX_DATA | 2U);
	put_word(g, RX_RING + 8U, 0x10U);
	pci_write(target, GEM + 0x18U, RX_RING);
	pci_write(target, GEM + 0x4D4U, 0x10U);
	pci_write(target, GEM + 0x1CU, TX_RING);
	pci_write(target, GEM + 0x10U, (1U << 30) | (24U << 16));
	pci_write(target, GEM + 0x04U, (1U << 17) | (1U << 4));	/* strip FCS, accept all */
	pci_write(target, GEM + 0x28U, (1U << 7) | (1U << 1));
	pci_write(target, GEM, 0x1CU);
}

static void gem_transmit(GemTarget *g)
{
	for (uint32 i = 0U; i < FRAME_SIZE; i++) {
		g->ram[TX_DATA + i] = (uint8)i;
	}
	pci_write(&g->target, GEM, 0x1CU | (1U << 9));
	TEST_CHECK(g->ram[TX_RING + 7U] == 0xC0U && g->target.irq_set_count == 1U);
	TEST_CHECK(cable.sent == 1U && memcmp(cable.outgoing, g->ram + TX_DATA, FRAME_SIZE) == 0);
	pci_write(&g->target, GEM_ACK, 4U);
	TEST_CHECK(g->target.irq_set_count == 2U);
	pci_write(&g->target, GEM + 0x24U, 1U << 7);
	pci_write(&g->target, GEM_ACK, 4U);
	TEST_CHECK(g->target.irq_set_count == 2U);
}

static void gem_receive(AthrillDeviceRuntime *runtime, GemTarget *g, uint8 first)
{
	for (uint32 i = 0U; i < FRAME_SIZE; i++) {
		cable.incoming[i] = (uint8)(first + i);
	}
	cable.pending = FRAME_SIZE;
	gem_poll(runtime, &g->target);
	TEST_CHECK(cable.pending == 0U);
}

static void test_rp1_gem(void)
{
	AthrillDeviceTargetOps ops = target_ops;
	GemTarget original = {0}, restored = {0};
	Parts p = { .rp1_child = "cdns,gem" };
	AthrillDeviceRuntime *a, *b;

	ops.host_value = gem_host;
	ops.memory_read = gem_read;
	ops.memory_write = gem_write;
	a = open_gem(&original, &ops);
	enable_rp1(&original.target, 6U);
	start_gem(&original);
	gem_poll(a, &original.target);
	gem_transmit(&original);
	gem_receive(a, &original, 0x40U);
	TEST_CHECK(original.target.irq_set_count == 3U && original.ram[RX_RING] == 3U);
	for (uint32 i = 0U; i < FRAME_SIZE; i++) {
		TEST_CHECK(original.ram[RX_DATA + i] == 0x40U + i);
	}
	/* The single descriptor still belongs to software. The second frame must wait. */
	gem_receive(a, &original, 0x80U);
	TEST_CHECK(pci_read(&original.target, GEM + 0x20U) & 1U);
	TEST_CHECK(original.target.irq_set_count == 3U && original.ram[RX_DATA] == 0x40U);
	snapshot(a, &p, ATHRILL_STATE_SAVE, 4U);
	athrill_device_destroy(a);
	b = open_gem(&restored, &ops);
	restored.target.last_irq = 6U;
	restored.target.clock = original.target.clock;
	memcpy(restored.ram, original.ram, sizeof(restored.ram));
	snapshot(b, &p, ATHRILL_STATE_CHECK, 4U);
	snapshot(b, &p, ATHRILL_STATE_LOAD, 4U);
	snapshot(b, &p, ATHRILL_STATE_LOADED, 0U);
	TEST_CHECK(restored.target.irq_set_count == 0U);
	pci_write(&restored.target, GEM_ACK, 4U);
	TEST_CHECK(restored.target.irq_set_count == 1U);
	pci_write(&restored.target, GEM + 0x24U, 1U << 1);
	pci_write(&restored.target, GEM_ACK, 4U);
	TEST_CHECK(restored.target.irq_set_count == 1U);
	put_word(&restored, RX_RING, RX_DATA | 2U);
	gem_poll(b, &restored.target);
	TEST_CHECK(restored.target.irq_set_count == 2U && restored.ram[RX_RING] == 3U);
	for (uint32 i = 0U; i < FRAME_SIZE; i++) {
		TEST_CHECK(restored.ram[RX_DATA + i] == 0x80U + i);
	}
	athrill_device_destroy(b);
	for (uint32 i = 0U; i < 4U; i++) {
		free(p.buffers[i].data);
	}
}

typedef struct {
	TestTarget spi;
	TestTarget gpio;
} SsiTarget;

static sint32 ssi_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	SsiTarget *target = context;

	if (address == 0x2000U) {
		mmio_register(&target->gpio, address, size, ops, instance, token);
		token->value = 2U;
		return 0;
	}
	return mmio_register(&target->spi, address, size, ops, instance, token);
}

static void ssi_unregister(void *context, AthrillDeviceMmioToken token)
{
	SsiTarget *target = context;

	mmio_unregister(token.value == 2U ? &target->gpio : &target->spi, token);
}

static sint32 ssi_irq(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	TestTarget *target = context;

	TEST_CHECK(line.value == 7U && asserted == (target->irq_set_count % 2U == 0U));
	target->irq_set_count++;
	return 0;
}

static void test_dw_ssi(void)
{
	static const uint32 expected[] = {0x123U, 0x456U, 0x789U, 0xABCU};
	AthrillDeviceTargetOps ops = target_ops;
	SsiTarget board = { .spi.frequency = 1000000U };
	TestTarget *target = &board.spi;
	AthrillDeviceRuntime *runtime;
	char dtb[1024];
	const uint64 base = 0x1000U;
	const uint64 data = base + 0x60U;
	const uint64 gpio = 0x2000U;

	ops.mmio_register = ssi_register;
	ops.mmio_unregister = ssi_unregister;
	ops.irq_set = ssi_irq;
	path(dtb, sizeof(dtb), "dw-ssi.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, target, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(target->registered == 1U && board.gpio.registered == 1U && target->spi_bound == 0U);
	pci_write(&board.gpio, gpio + 0x1CU, 1U);
	pci_write(&board.gpio, gpio, 1U);
	pci_write(target, base, 7U);
	pci_write(target, base + 0x14U, 2U);
	pci_write(target, base + 0x1CU, 2U);
	pci_write(target, base + 0x2CU, 16U);
	pci_write(target, base + 8U, 1U);

	/* One chip select and one receive interrupt per three-byte conversion. */
	for (uint32 channel = 0U; channel < 4U; channel++) {
		pci_write(&board.gpio, gpio + 0x28U, 1U);
		pci_write(target, base + 0x10U, 0U);
		pci_write(target, data, 6U);
		pci_write(target, data, channel << 6);
		pci_write(target, data, 0U);
		TEST_CHECK(pci_read(target, base + 0x20U) == 3U);
		TEST_CHECK(target->irq_set_count == 2U * channel);
		pci_write(target, base + 0x10U, 1U);
		TEST_CHECK(pci_read(target, base + 0x30U) == 16U);
		TEST_CHECK(target->irq_set_count == 2U * channel + 1U);
		TEST_CHECK(pci_read(target, data) == 0U);
		TEST_CHECK(pci_read(target, data) == expected[channel] >> 8);
		TEST_CHECK(pci_read(target, data) == (expected[channel] & 0xFFU));
		TEST_CHECK(pci_read(target, base + 0x30U) == 0U);
		TEST_CHECK(target->irq_set_count == 2U * channel + 2U);
		pci_write(&board.gpio, gpio + 0x1CU, 1U);
	}
	athrill_device_destroy(runtime);
}

#define RP1_SPI 0x80450000U
#define RP1_DMA 0x80588000U
#define SPI_DATA 0xC040050060ULL
#define SPI_TX 0x200U
#define SPI_RX 0x300U
#define SPI_FRAMES 100U

static sint32 spi_dma_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceDmaChannel *channel)
{
	(void)context;
	TEST_CHECK(spec->cell_count == 1U && (spec->cells[0] == 7U || spec->cells[0] == 8U));
	channel->value = spec->cells[0];
	return 0;
}

static void spi_list(GemTarget *g, uint32 channel, uint32 line, std_bool transmit)
{
	uint32 list = channel * 128U;
	uint32 base = RP1_DMA + (channel + 1U) * 0x100U;

	/* Two 64-byte items per channel, with a fixed DR and a moving buffer. */
	for (uint32 i = 0U; i < 2U; i++) {
		uint64 buffer = (transmit ? SPI_TX : SPI_RX) + i * 50U;
		uint64 item[8] = {
			transmit ? buffer : SPI_DATA, transmit ? SPI_DATA : buffer, 49U,
			i ? 0U : list + 64U, (i ? 0xC000000000000000ULL : 0x8000000000000000ULL) |
				(transmit ? 1U << 6 : 1U << 4)
		};

		memcpy(g->ram + list + i * 64U, item, sizeof(item));
	}
	pci_write(&g->target, base + 0x20U, 15U | (line << (transmit ? 11U : 4U)));
	pci_write(&g->target, base + 0x24U, transmit ? 1U : 2U);
	pci_write(&g->target, base + 0x28U, list);
	pci_write(&g->target, base + 0x80U, UINT32_MAX);
	pci_write(&g->target, base + 0x90U, 2U);
}

static void start_spi_dma(GemTarget *g, std_bool waiting)
{
	TestTarget *target = &g->target;

	enable_rp1(target, 17U);
	pci_write(target, 0x5034U, 0x1CU);
	pci_write(target, 0x5038U, 0x10U);
	pci_write(target, 0x50B4U, GEM_RAM | 1U);
	/* Drive GPIO 0 low for the whole conversion. */
	pci_write(target, 0x804D0004U, 5U);
	pci_write(target, 0x804F0004U, 0x48U);
	pci_write(target, 0x804E0000U, 0U);
	pci_write(target, 0x804E0004U, 1U);
	g->ram[SPI_TX + 97U] = 6U;
	g->ram[SPI_TX + 98U] = 0x40U;
	memset(g->ram + SPI_RX, 0xFF, SPI_FRAMES);
	spi_list(g, 0U, 7U, TRUE);
	spi_list(g, 1U, 8U, FALSE);
	pci_write(target, RP1_SPI, 7U);
	pci_write(target, RP1_SPI + 0x14U, 2U);
	pci_write(target, RP1_SPI + 0x50U, 31U);
	pci_write(target, RP1_SPI + 0x54U, 31U);
	pci_write(target, RP1_SPI + 8U, 1U);
	pci_write(target, RP1_SPI + 0x10U, waiting ? 0U : 1U);
	pci_write(target, RP1_SPI + 0x4CU, 3U);
	pci_write(target, RP1_DMA + 0x10U, 3U);
	pci_write(target, RP1_DMA + 0x18U, 0x303U);
}

static void check_spi_dma(GemTarget *g)
{
	TestTarget *target = &g->target;
	uint8 expected[SPI_FRAMES] = { [98] = 4U, [99] = 0x56U };

	TEST_CHECK(pci_read(target, RP1_SPI + 0x20U) == 0U && pci_read(target, RP1_SPI + 0x24U) == 0U);
	TEST_CHECK((pci_read(target, RP1_SPI + 0x34U) & 14U) == 0U);
	TEST_CHECK(pci_read(target, RP1_DMA + 0x18U) == 0U);
	TEST_CHECK(pci_read(target, RP1_DMA + 0x188U) == 2U && pci_read(target, RP1_DMA + 0x288U) == 2U);
	TEST_CHECK(target->irq_set_count == 1U);
	for (uint32 i = 0U; i < SPI_FRAMES; i++) {
		TEST_CHECK(g->ram[SPI_RX + i] == expected[i]);
	}
}

static void test_rp1_spi_dma(void)
{
	static const char *const types[] = {
		"", "brcm,bcm2712-pcie", "pci1de4,1", "raspberrypi,rp1-gpio", "snps,axi-dma-1.01a",
		"snps,dw-apb-ssi", "athrill,raspimouse-light-sensors", "microchip,mcp3204"
	};
	Parts p = { .types = types };
	GemTarget live = {0}, waiting = {0}, restored = {0};
	AthrillDeviceTargetOps ops = target_ops;
	AthrillDeviceRuntime *runtime;
	char dtb[1024];

	path(dtb, sizeof(dtb), "rp1-ssi-dma.dtb");
	ops.dma_resolve = spi_dma_resolve;
	ops.memory_read = gem_read;
	ops.memory_write = gem_write;
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &live.target, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	start_spi_dma(&live, FALSE);
	check_spi_dma(&live);
	athrill_device_destroy(runtime);

	TEST_CHECK(build(dtb, NULL, 0U, &ops, &waiting.target, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	start_spi_dma(&waiting, TRUE);
	TEST_CHECK(pci_read(&waiting.target, RP1_SPI + 0x20U) == 32U);
	TEST_CHECK(pci_read(&waiting.target, RP1_DMA + 0x130U) == 32U && waiting.target.irq_set_count == 0U);
	snapshot(runtime, &p, ATHRILL_STATE_SAVE, 8U);
	athrill_device_destroy(runtime);

	TEST_CHECK(build(dtb, NULL, 0U, &ops, &restored.target, &runtime) == 0);
	restored.target.last_irq = 17U;
	memcpy(restored.ram, waiting.ram, sizeof(restored.ram));
	snapshot(runtime, &p, ATHRILL_STATE_CHECK, 8U);
	snapshot(runtime, &p, ATHRILL_STATE_LOAD, 8U);
	snapshot(runtime, &p, ATHRILL_STATE_LOADED, 0U);
	TEST_CHECK(restored.target.irq_set_count == 0U && pci_read(&restored.target, RP1_SPI + 0x20U) == 32U);
	pci_write(&restored.target, RP1_SPI + 0x10U, 1U);
	check_spi_dma(&restored);
	athrill_device_destroy(runtime);
	for (uint32 i = 0U; i < 8U; i++) {
		free(p.buffers[i].data);
	}
}

static void test_dw_i2c(void)
{
	TestTarget target = { .frequency = 1000000U };
	AthrillDeviceRuntime *runtime;
	char dtb[1024];
	const uint64 base = 0x1000U;
	const uint64 data = base + 0x10U;

	path(dtb, sizeof(dtb), "dw-i2c.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	TEST_CHECK(target.registered == 1U && target.i2c_bound == 0U);
	pci_write(&target, base + 0x30U, 0x40U);
	pci_write(&target, base, 0x265U);
	pci_write(&target, base + 4U, 0x50U);
	pci_write(&target, base + 0x6CU, 1U);

	/* Write a page at 0x120 and wait for the chip's 5 ms write cycle. */
	pci_write(&target, data, 1U);
	pci_write(&target, data, 0x20U);
	for (uint32 i = 0U; i < 32U; i++) {
		pci_write(&target, data, (0x80U + i) | (i == 31U ? 0x200U : 0U));
	}
	TEST_CHECK(target.irq_set_count == 0U);
	target.clock += 5000U;

	/* Set the pointer and read across the page boundary in one transfer. */
	pci_write(&target, data, 1U);
	pci_write(&target, data, 0x20U);
	pci_write(&target, data, 0x500U);
	for (uint32 i = 1U; i < 40U; i++) {
		pci_write(&target, data, i == 39U ? 0x300U : 0x100U);
	}
	TEST_CHECK(pci_read(&target, base + 0x74U) == 8U);
	TEST_CHECK(pci_read(&target, base + 0x78U) == 32U);
	for (uint32 i = 0U; i < 40U; i++) {
		uint32 expected = i < 32U ? 0x80U + i : 0xFFU;
		TEST_CHECK(pci_read(&target, data) == (expected | (i == 0U ? 0x800U : 0U)));
	}
	TEST_CHECK(pci_read(&target, base + 0x70U) == 6U);
	TEST_CHECK(target.irq_set_count == 0U);

	pci_write(&target, base + 0x6CU, 0U);
	pci_write(&target, base + 4U, 0x51U);
	pci_write(&target, base + 0x6CU, 1U);
	pci_write(&target, data, 0x300U);
	TEST_CHECK(pci_read(&target, base + 0x80U) == 1U);
	TEST_CHECK(pci_read(&target, base + 0x2CU) == 0x40U);
	TEST_CHECK(target.irq_set_count == 1U && target.last_irq == 7U);
	athrill_device_destroy(runtime);
}

static void test_rp1_gpio(void)
{
	const char *gpio = "/pcie@1000/rp1@0/gpio@c0400d0000";
	const uint64 io = 0x804D0000U;
	const uint64 rio = 0x804E0000U;
	const uint64 pads = 0x804F0000U;
	const uint64 ctrl = io + 8U * 12U + 4U;
	const uint64 ack = 0x80508808U;
	const uint64 raw = 0x80508108U;
	const uint32 bit = 1U << 12;
	AthrillDeviceTargetOps ops = target_ops;
	AthrillDeviceRuntime *a, *b;
	TestTarget original = {0}, restored = {0};
	Parts p = { .rp1_child = "raspberrypi,rp1-gpio" };
	char dtb[1024];
	std_bool level;

	ops.memory_write = rp1_message;
	path(dtb, sizeof(dtb), "rp1-gpio.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &original, &a) == 0);
	enable_rp1(&original, 0U);
	TEST_CHECK(athrill_device_gpio_level(a, gpio, 12U, &level) == 0 && level);
	TEST_CHECK(athrill_device_gpio_level(a, gpio, 8U, &level) == 0 && level);
	TEST_CHECK(athrill_device_gpio_level(a, gpio, 54U, &level) == -1);
	/* An external low on an already low pin must still defeat a later pull-up. */
	TEST_CHECK(athrill_device_gpio_drive(a, gpio, 10U, FALSE) == 0);
	pci_write(&original, pads + 4U * 11U, 0x48U);
	TEST_CHECK(athrill_device_gpio_level(a, gpio, 10U, &level) == 0 && !level);
	TEST_CHECK(pci_read(&original, io + 8U * 10U) == 0x04400000U);
	pci_write(&original, ctrl, 5U);
	pci_write(&original, rio + 4U, bit);
	pci_write(&original, pads + 4U * 13U, 0x46U);
	TEST_CHECK(athrill_device_gpio_level(a, gpio, 12U, &level) == 0 && !level);
	pci_write(&original, rio + 0x2000U, bit);
	TEST_CHECK(athrill_device_gpio_level(a, gpio, 12U, &level) == 0 && level);
	TEST_CHECK((pci_read(&original, ctrl - 4U) & 0x02200000U) == 0x02200000U);
	TEST_CHECK(pci_read(&original, io + 0x100U) == 0U && original.irq_set_count == 0U);
	pci_write(&original, ctrl + 0x2000U, 1U << 21);
	TEST_CHECK(pci_read(&original, io + 0x100U) == bit && pci_read(&original, raw) == 0U);
	pci_write(&original, io + 0x11CU, bit);
	TEST_CHECK(pci_read(&original, raw) == 1U && original.irq_set_count == 1U);

	/* Save the pending acknowledgement, the driving pad and pin 8's pull-up together. */
	snapshot(a, &p, ATHRILL_STATE_SAVE, 4U);
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &restored, &b) == 0);
	snapshot(b, &p, ATHRILL_STATE_CHECK, 4U);
	snapshot(b, &p, ATHRILL_STATE_LOAD, 4U);
	snapshot(b, &p, ATHRILL_STATE_LOADED, 0U);
	TEST_CHECK(restored.irq_set_count == 0U && pci_read(&restored, raw) == 1U);
	TEST_CHECK(pci_read(&restored, rio + 8U) == bit);
	TEST_CHECK(athrill_device_gpio_level(b, gpio, 8U, &level) == 0 && level);
	pci_write(&restored, ack, 4U);
	TEST_CHECK(restored.irq_set_count == 1U);
	pci_write(&restored, ctrl + 0x2000U, 1U << 28);
	TEST_CHECK(pci_read(&restored, raw) == 0U && pci_read(&restored, io + 0x124U) == 0U);
	pci_write(&restored, ack, 4U);
	TEST_CHECK(restored.irq_set_count == 1U);
	TEST_CHECK(athrill_device_gpio_drive(b, gpio, 12U, FALSE) == 0);
	TEST_CHECK(athrill_device_gpio_level(b, gpio, 12U, &level) == 0 && level);
	pci_write(&restored, rio + 4U, 0U);
	TEST_CHECK(athrill_device_gpio_level(b, gpio, 12U, &level) == 0 && !level);
	athrill_device_destroy(a);
	athrill_device_destroy(b);
	for (uint32 i = 0U; i < 4U; i++) {
		free(p.buffers[i].data);
	}
}

static void pwm_pin(AthrillDeviceRuntime *runtime, TestTarget *target, uint64 clock, std_bool expected)
{
	const char *gpio = "/pcie@1000/rp1@0/gpio@c0400d0000";
	AthrillDeviceTickResult tick;
	std_bool level;

	target->clock = clock;
	TEST_CHECK(athrill_device_tick(runtime, clock, &tick) == 0);
	TEST_CHECK(athrill_device_gpio_level(runtime, gpio, 18U, &level) == 0 && level == expected);
	TEST_CHECK(((pci_read(target, 0x804E0008U) >> 18) & 1U) == expected);
}

static void restore_pwm(const char *dtb, const AthrillDeviceTargetOps *ops, AthrillDeviceRuntime *live,
	uint64 clock, std_bool high)
{
	static const char *const types[] = {
		"", "brcm,bcm2712-pcie", "pci1de4,1", "raspberrypi,rp1-pwm", "raspberrypi,rp1-gpio"
	};
	Parts p = { .types = types };
	TestTarget target = { .clock = clock };
	AthrillDeviceRuntime *runtime;

	snapshot(live, &p, ATHRILL_STATE_SAVE, 5U);
	TEST_CHECK(build(dtb, NULL, 0U, ops, &target, &runtime) == 0);
	snapshot(runtime, &p, ATHRILL_STATE_CHECK, 5U);
	snapshot(runtime, &p, ATHRILL_STATE_LOAD, 5U);
	snapshot(runtime, &p, ATHRILL_STATE_LOADED, 0U);
	pwm_pin(runtime, &target, clock, high);
	if (high) {
		pwm_pin(runtime, &target, 53999U, TRUE);
		pwm_pin(runtime, &target, 54000U, FALSE);
	}
	pwm_pin(runtime, &target, 215999U, FALSE);
	pwm_pin(runtime, &target, 216000U, TRUE);
	pwm_pin(runtime, &target, 270000U, FALSE);
	athrill_device_destroy(runtime);
	for (uint32 i = 0U; i < 5U; i++) {
		free(p.buffers[i].data);
	}
}

static void test_rp1_pwm(void)
{
	const uint64 pwm = 0x80498000U;
	const uint64 ctrl = 0x804D0004U + 8U * 18U;
	AthrillDeviceTargetOps ops = target_ops;
	TestTarget target = {0};
	AthrillDeviceRuntime *runtime;
	char dtb[1024];

	ops.memory_write = rp1_message;
	path(dtb, sizeof(dtb), "rp1-pwm.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &ops, &target, &runtime) == 0);
	enable_rp1(&target, 0U);
	pci_write(&target, 0x804F0004U + 4U * 18U, 0x46U);
	pci_write(&target, ctrl, 3U);
	pci_write(&target, pwm + 0x34U, 1U);
	pci_write(&target, pwm + 0x38U, 50000U);
	pci_write(&target, pwm + 0x40U, 12500U);
	pci_write(&target, pwm, 0x80000004U);
	pwm_pin(runtime, &target, 27000U, TRUE);
	restore_pwm(dtb, &ops, runtime, target.clock, TRUE);
	pwm_pin(runtime, &target, 53999U, TRUE);
	pwm_pin(runtime, &target, 54000U, FALSE);
	pwm_pin(runtime, &target, 135000U, FALSE);
	restore_pwm(dtb, &ops, runtime, target.clock, FALSE);
	pwm_pin(runtime, &target, 215999U, FALSE);
	pwm_pin(runtime, &target, 216000U, TRUE);
	pci_write(&target, 0x804E0004U, 1U << 18);
	pci_write(&target, ctrl, 5U);
	pwm_pin(runtime, &target, 220000U, FALSE);
	pci_write(&target, ctrl, 3U);
	pwm_pin(runtime, &target, 230000U, TRUE);
	pci_write(&target, pwm + 0x34U, 9U);
	pci_write(&target, pwm, 0x80000004U);
	pwm_pin(runtime, &target, 230000U, FALSE);
	pwm_pin(runtime, &target, 269999U, FALSE);
	pwm_pin(runtime, &target, 270000U, TRUE);
	pwm_pin(runtime, &target, 432000U, FALSE);
	athrill_device_destroy(runtime);
}

int main(int argc, char **argv)
{
	char dtb[1024];
	TestTarget target;
	AthrillDeviceRuntime *runtime = NULL;
	AthrillDeviceTickResult tick;
	uint64 value;
	AthrillDevicePluginPath plugins[2];
	AthrillDeviceTargetOps bad_ops = target_ops;
	static const char *const negative_dtbs[] = {
		"overlap.dtb", "missing-provider.dtb", "disabled-provider.dtb",
		"duplicate-phandle.dtb", "cycle.dtb", "duplicate-spi.dtb",
		"duplicate-i2c.dtb", "bad-reg.dtb", "overflow-reg.dtb",
		"bad-three-cells.dtb", "bad-four-cells.dtb", "mip-unknown.dtb", "mip-wrong-cells.dtb",
		"rp1-outside.dtb", "rp1-bad-irq.dtb", "rp1-bad-provider.dtb",
		"overflow-ranges.dtb", "truncated.dtb", "bad-string-offset.dtb",
	};
	uint32 i;
	if (argc == 2 && !strcmp(argv[1], "dw-ssi")) {
		test_dw_ssi();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "dw-i2c")) {
		test_dw_i2c();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "rp1-pwm")) {
		test_rp1_pwm();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "rp1-gpio")) {
		test_rp1_gpio();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "rp1-gem")) {
		test_rp1_gem();
		return 0;
	}
	if (argc == 2 && !strcmp(argv[1], "rp1-ssi-dma")) {
		test_rp1_spi_dma();
		return 0;
	}
	TEST_CHECK(argc == 7);
	test_state();
	test_pci();
	test_rp1_uart();

	memset(&target, 0, sizeof(target));
	path(dtb, sizeof(dtb), "valid.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 1U && target.addresses[0] == 0x1000U &&
		target.sizes[0] == 0x100U);
	TEST_CHECK(target.ops->write(target.instance, target.addresses[0], 4U,
		0x12345678U) == 0);
	TEST_CHECK(target.ops->read(target.instance, target.addresses[0], 4U,
		&value) == 0 && value == 0x12345678U);
	TEST_CHECK(athrill_device_tick(runtime, 1U, &tick) == 0 && tick.can_skip);
	athrill_device_destroy(runtime);
	runtime = NULL;

	/* ABI 1.16: the GPIO lines live in the runtime; a level from outside
	 * goes through athrill_device_gpio_drive, a line's level is read back
	 * with athrill_device_gpio_level */
	path(dtb, sizeof(dtb), "gpio.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 1U && target.addresses[0] == 0x40020000U &&
		target.sizes[0] == 0x400U);
	/* PA4 an output (MODER), driven high (ODR): its line reads high */
	TEST_CHECK(target.ops->write(target.instance, 0x40020000U, 4U, 1U << 8) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40020014U, 4U, 1U << 4) == 0);
	{
		std_bool level = FALSE;
		TEST_CHECK(athrill_device_gpio_level(runtime, "/gpio@40020000", 4U, &level) == 0 && level);
	}
	/* PA2 driven high from outside: IDR shows it */
	TEST_CHECK(athrill_device_gpio_drive(runtime, "/gpio@40020000", 2U, TRUE) == 0);
	TEST_CHECK(target.ops->read(target.instance, 0x40020010U, 4U,
		&value) == 0 && (value & (1U << 2)) != 0U);
	/* a pin of no controller */
	TEST_CHECK(athrill_device_gpio_drive(runtime, "/gpio@40020400", 2U, TRUE) != 0);
	athrill_device_destroy(runtime);
	runtime = NULL;

	path(dtb, sizeof(dtb), "exti.dtb");
	target.irq_resolved = 0U;
	target.irq_set_count = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	/* [ADV-DT-003.T1] EXTI owns only the window declared by its reg. */
	TEST_CHECK(target.registered == 1U &&
		target.addresses[0] == 0x40013c00U &&
		target.sizes[0] == 0x400U && target.irq_resolved == 7U);
	/* The reset-default route for line 4 is GPIOA; enable and drive PA4 high. */
	TEST_CHECK(target.ops->write(target.instance, 0x40013c00U, 4U, 1U << 4) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40013c08U, 4U, 1U << 4) == 0);
	TEST_CHECK(athrill_device_gpio_drive(runtime, "/gpio@40020000", 4U, TRUE) == 0);
	TEST_CHECK(target.irq_set_count == 1U && target.last_irq == 10U);
	TEST_CHECK(target.ops->read(target.instance, 0x40013c14U, 4U,
		&value) == 0 && (value & (1U << 4)) != 0U);
	/* the same level again: no edge */
	TEST_CHECK(athrill_device_gpio_drive(runtime, "/gpio@40020000", 4U, TRUE) == 0);
	TEST_CHECK(target.irq_set_count == 1U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	target.irq_resolved = 0U;

	path(dtb, sizeof(dtb), "timer-pwm.dtb");
	/* [ADV-PWM-002.T1] F765 TIM4: 108 MHz timer, PSC=107, ARR=19999. */
	target.registered = 0U;
	target.irq_resolved = 0U;
	target.actuator_count = 0U;
	target.clock = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 1U && target.irq_resolved == 1U);
	TEST_CHECK(target.ops->write(target.instance, 0x40000828U, 4U, 107U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x4000082cU, 4U, 19999U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40000834U, 4U, 1000U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40000818U, 4U, 6U << 4) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40000820U, 4U, 1U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40000814U, 4U, 1U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40000800U, 4U, 1U) == 0);
	check_pwm_timing(&target, 1000U, 216000000U);
	TEST_CHECK(target.ops->write(target.instance, 0x40000834U, 4U, 1500U) == 0);
	check_pwm_timing(&target, 1500U, 216000000U);
	TEST_CHECK(athrill_device_tick(runtime, 1U, &tick) == 0);
	/* no value-source here: the outputs reach no sink (the target's
	 * actuator operation is gone with its sensor source) */
	TEST_CHECK(target.actuator_count == 0U);
	TEST_CHECK(target.ops->write(target.instance, 0x40000834U, 4U, 2000U) == 0);
	check_pwm_timing(&target, 2000U, 216000000U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	target.irq_resolved = 0U;

	path(dtb, sizeof(dtb), "timer-h7-pwm.dtb");
	/* [ADV-PWM-002.T1] H743 TIM1: 240 MHz timer, PSC=239, ARR=19999. */
	target.registered = 0U;
	target.irq_resolved = 0U;
	target.actuator_count = 0U;
	target.clock = 0U;
	target.frequency = 480000000U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 1U && target.irq_resolved == 4U);
	TEST_CHECK(target.ops->write(target.instance, 0x40010028U, 4U, 239U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x4001002cU, 4U, 19999U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40010034U, 4U, 1000U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40010018U, 4U, 6U << 4) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40010020U, 4U, 1U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40010014U, 4U, 1U) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40010044U, 4U, 1U << 15) == 0);
	TEST_CHECK(target.ops->write(target.instance, 0x40010000U, 4U, 1U) == 0);
	check_pwm_timing(&target, 1000U, 480000000U);
	TEST_CHECK(target.ops->write(target.instance, 0x40010034U, 4U, 1500U) == 0);
	check_pwm_timing(&target, 1500U, 480000000U);
	TEST_CHECK(athrill_device_tick(runtime, 1U, &tick) == 0);
	/* no value-source here: the outputs reach no sink (the target's
	 * actuator operation is gone with its sensor source) */
	TEST_CHECK(target.actuator_count == 0U);
	TEST_CHECK(target.ops->write(target.instance, 0x40010034U, 4U, 2000U) == 0);
	check_pwm_timing(&target, 2000U, 480000000U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	target.irq_resolved = 0U;
	target.frequency = 216000000U;

	path(dtb, sizeof(dtb), "gps.dtb");
	target.uart_bound = 0U;
	target.uart_output_count = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.uart_bound == 1U && target.uart_ops != NULL);
	{
		TestUartConnection connection;
		static const uint8 poll[] = {
			0xb5U, 0x62U, 0x0aU, 0x04U, 0U, 0U, 0x0eU, 0x34U
		};
		uart_connect(&target, &connection);
		for (i = 0U; i < sizeof(poll); i++) {
			uart_transfer(&target, poll[i]);
		}
		TEST_CHECK(target.uart_output_count > 6U);
		TEST_CHECK(target.uart_output[0] == 0xb5U &&
			target.uart_output[1] == 0x62U &&
			target.uart_output[2] == 0x0aU &&
			target.uart_output[3] == 0x04U);
		uart_disconnect(&target, &connection);
	}
	athrill_device_destroy(runtime);
	runtime = NULL;
	target.uart_bound = 0U;
	TEST_CHECK(target.registered == 0U);

	path(dtb, sizeof(dtb), "order.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.registered == 2U && target.addresses[0] == 0x3000U &&
		target.addresses[1] == 0x2000U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(target.registered == 0U);

	path(dtb, sizeof(dtb), "resources.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	/* the GPIO tuple resolves in the runtime (ABI 1.16), not the target */
	TEST_CHECK(target.irq_resolved == 1U && target.gpio_resolved == 0U &&
		target.dma_resolved == 1U);
	athrill_device_destroy(runtime);
	runtime = NULL;

	path(dtb, sizeof(dtb), "wiring.dtb");
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.spi_bound == 1U && target.i2c_bound == 1U &&
		target.uart_bound == 1U);
	athrill_device_destroy(runtime);
	runtime = NULL;

	path(dtb, sizeof(dtb), "fram.dtb");
	target.spi_bound = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.spi_bound == 1U && target.spi_ops != NULL);
	{
		TestSpiConnection connection;
		spi_connect(&target, 0U, &connection);
		TEST_CHECK(spi_transfer(&connection, 0x9fU, 2U) == 0U);
		for (i = 0U; i < 6U; i++) {
			TEST_CHECK(spi_transfer(&connection, 0U, 3U + i) == 0x7fU);
		}
		TEST_CHECK(spi_transfer(&connection, 0U, 9U) == 0xc2U);
		spi_disconnect(&connection, 10U);

		spi_connect(&target, 0U, &connection);
		TEST_CHECK(spi_transfer(&connection, 0x06U, 11U) == 0U);
		spi_disconnect(&connection, 12U);
		spi_connect(&target, 0U, &connection);
		TEST_CHECK(spi_transfer(&connection, 0x05U, 13U) == 0U);
		TEST_CHECK(spi_transfer(&connection, 0U, 14U) == 0x02U);
		spi_disconnect(&connection, 15U);
	}
	athrill_device_destroy(runtime);
	runtime = NULL;

	path(dtb, sizeof(dtb), "imu.dtb");
	target.spi_bound = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.spi_bound == 1U && target.spi_ops != NULL);
	{
		TestSpiConnection connection;
		spi_connect(&target, 0U, &connection);
		TEST_CHECK(spi_transfer(&connection, 0xf5U, 2U) == 0U);
		TEST_CHECK(spi_transfer(&connection, 0U, 3U) == 0x98U);
		spi_disconnect(&connection, 4U);
	}
	athrill_device_destroy(runtime);
	runtime = NULL;

	path(dtb, sizeof(dtb), "magnetometer.dtb");
	target.i2c_bound = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.i2c_bound == 1U && target.i2c_ops != NULL);
	{
		TestI2cConnection connection;
		uint8 command[2];
		uint8 result[7];
		AthrillDeviceI2cMessage messages[2] = {
			{command, 1U, FALSE, FALSE},
			{result, 1U, TRUE, TRUE},
		};
		i2c_connect(&target, 0x0eU, &connection);
		command[0] = 0U;
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 2U) == 0);
		TEST_CHECK(result[0] == 0x10U);

		command[0] = 0x0dU;
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 2U) == 0);
		TEST_CHECK(result[0] == 0U);

		command[0] = 0x0aU;
		command[1] = 1U;
		messages[0].size = 2U;
		messages[0].stop = TRUE;
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 1U) == 0);
		target.clock += time_frequency(&target) * 5U / 1000U;	/* the measurement */
		command[0] = 0x02U;
		messages[0].size = 1U;
		messages[0].stop = FALSE;
		messages[1].size = sizeof(result);
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 2U) == 0);
		TEST_CHECK((result[0] & 1U) != 0U);
		/* the bench source's constant field (0.21, 0, 0.43) gauss at
		 * 0.003 gauss per count: X 70, Y 0, Z -143 (the chip's Z is up) */
		TEST_CHECK(result[1] == 0x46U && result[2] == 0x00U);
		TEST_CHECK(result[3] == 0x00U && result[4] == 0U);
		TEST_CHECK(result[5] == 0x71U && result[6] == 0xffU);

		command[0] = 0x0dU;
		command[1] = 0xd0U;
		messages[0].size = 2U;
		messages[0].stop = TRUE;
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 1U) == 0);
		command[0] = 0x0dU;
		messages[0].size = 1U;
		messages[0].stop = FALSE;
		messages[1].size = 1U;
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 2U) == 0);
		TEST_CHECK(result[0] == 0x50U);
		command[0] = 0x0aU;
		command[1] = 1U;
		messages[0].size = 2U;
		messages[0].stop = TRUE;
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 1U) == 0);
		target.clock += time_frequency(&target) * 5U / 1000U;	/* the measurement */
		command[0] = 0x02U;
		messages[0].size = 1U;
		messages[0].stop = FALSE;
		messages[1].size = sizeof(result);
		TEST_CHECK(i2c_transfer_messages(&connection, 0x0eU,
			messages, 2U) == 0);
		/* the same field in the high-resolution mode (X and Z 1320 counts
		 * per gauss): X 277, Y 0, Z -568 */
		TEST_CHECK(result[1] == 0x15U && result[2] == 0x01U);
		TEST_CHECK(result[3] == 0x00U && result[4] == 0U);
		TEST_CHECK(result[5] == 0xc8U && result[6] == 0xfdU);
		i2c_disconnect(&connection);
	}
	athrill_device_destroy(runtime);
	runtime = NULL;

	path(dtb, sizeof(dtb), "barometer.dtb");
	target.spi_bound = 0U;
	TEST_CHECK(build(dtb, NULL, 0U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(target.spi_bound == 1U && target.spi_ops != NULL);
	{
		TestSpiConnection connection;
		spi_connect(&target, 0U, &connection);
		TEST_CHECK(spi_transfer(&connection, 0xa2U, 2U) == 0U);
		TEST_CHECK(spi_transfer(&connection, 0U, 3U) == 0x9cU);
		TEST_CHECK(spi_transfer(&connection, 0U, 4U) == 0xbfU);
		spi_disconnect(&connection, 5U);
	}
	athrill_device_destroy(runtime);
	runtime = NULL;

	for (i = 0U; i < sizeof(negative_dtbs) / sizeof(negative_dtbs[0]); i++) {
		expect_failure(negative_dtbs[i], &target);
	}

	path(dtb, sizeof(dtb), "plugin.dtb");
	plugins[0].compatible = "vendor,plugin";
	plugins[0].library_path = argv[1];
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) == 0);
	Parts current = {0};
	snapshot(runtime, &current, ATHRILL_STATE_ASK, 1U);
	TEST_CHECK(current.refused == 0U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	plugins[0].library_path = argv[2];
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) != 0);
	/* [#52] a plugin built against an older minor, its tables unchanged */
	plugins[0].library_path = argv[3];
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) == 0);
	athrill_device_destroy(runtime);
	runtime = NULL;
	plugins[0].library_path = argv[4];
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(athrill_device_tick(runtime, 1U, &tick) == 0);
	Parts legacy = {0};
	snapshot(runtime, &legacy, ATHRILL_STATE_ASK, 1U);
	TEST_CHECK(legacy.refused == 1U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	plugins[0].library_path = argv[5];
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) == 0);
	Parts previous = {0};
	snapshot(runtime, &previous, ATHRILL_STATE_ASK, 1U);
	TEST_CHECK(previous.refused == 0U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	plugins[0].library_path = argv[6];
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) == 0);
	Parts abi138 = {0};
	snapshot(runtime, &abi138, ATHRILL_STATE_ASK, 1U);
	TEST_CHECK(abi138.refused == 0U);
	athrill_device_destroy(runtime);
	runtime = NULL;
	plugins[0].compatible = "athrill,test-mmio";
	plugins[0].library_path = argv[1];
	path(dtb, sizeof(dtb), "valid.dtb");
	TEST_CHECK(build(dtb, plugins, 1U, &target_ops, &target, &runtime) != 0);

	plugins[0].compatible = "vendor,plugin";
	plugins[1] = plugins[0];
	path(dtb, sizeof(dtb), "plugin.dtb");
	TEST_CHECK(build(dtb, plugins, 2U, &target_ops, &target, &runtime) != 0);

	bad_ops.abi_major = 2U;
	TEST_CHECK(build(dtb, NULL, 0U, &bad_ops, &target, &runtime) != 0);
	bad_ops = target_ops;
	bad_ops.struct_size = sizeof(AthrillDeviceTargetOps) - 1U;
	TEST_CHECK(build(dtb, NULL, 0U, &bad_ops, &target, &runtime) != 0);
	/* [#52] a target table without the 1.10 fields is still refused; with
	 * them, an older minor number is accepted */
	path(dtb, sizeof(dtb), "valid.dtb");
	bad_ops = target_ops;
	bad_ops.abi_minor = 9U;
	bad_ops.struct_size = (uint32)offsetof(AthrillDeviceTargetOps, console_write);
	TEST_CHECK(build(dtb, NULL, 0U, &bad_ops, &target, &runtime) != 0);
	bad_ops.struct_size = sizeof(AthrillDeviceTargetOps);
	TEST_CHECK(build(dtb, NULL, 0U, &bad_ops, &target, &runtime) == 0);
	athrill_device_destroy(runtime);
	runtime = NULL;
	puts("device tree framework tests passed");
	return 0;
}
