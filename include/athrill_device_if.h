/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_IF_H
#define ATHRILL_DEVICE_IF_H

#include <stddef.h>

/*
 * Athrill targets provide std_types.h.  The standalone definition is useful
 * for consumers which build this library before selecting an Athrill target.
 */
#ifdef ATHRILL_DEVICE_STANDALONE_TYPES
#include <stdint.h>
typedef uint8_t uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
typedef uint64_t uint64;
typedef int32_t sint32;
typedef float float32;
typedef int std_bool; /* same size as Athrill std_types.h */
#ifndef TRUE
#define TRUE ((std_bool)1U)
#endif
#ifndef FALSE
#define FALSE ((std_bool)0U)
#endif
#else
#include "std_types.h"
#endif

#include "athrill_device_bus.h"
#include "athrill_state.h"

#define ATHRILL_DEVICE_ABI_MAJOR       1U
#define ATHRILL_DEVICE_ABI_MINOR       42U
#define ATHRILL_DEVICE_NO_EVENT        ((uint64)-1)
#define ATHRILL_DEVICE_MAX_SPEC_CELLS  8U
#define ATHRILL_DEVICE_PLUGIN_MAGIC    0x41544450U /* "ATDP" */

typedef uint32 AthrillDeviceNodeId;

typedef struct {
	uint64 value;
} AthrillDeviceMmioToken;
typedef struct {
	uint64 value;
} AthrillDeviceIrqLine;
typedef struct {
	uint64 value;
} AthrillDeviceGpioLine;
typedef struct {
	uint64 value;
} AthrillDeviceSpiEndpoint;
typedef struct {
	uint64 value;
} AthrillDeviceI2cEndpoint;
typedef struct {
	uint64 value;
} AthrillDeviceUartEndpoint;
typedef struct {
	uint64 value;
} AthrillDeviceDmaChannel;

typedef struct {
	std_bool enabled;
	uint64 period_clocks;
	uint64 high_clocks;
} AthrillDevicePwmSample;

/*
 * Added in ABI 1.20: a PWM period callback. The provider calls it at the
 * start of every period of the watched channel (the update event, when the
 * period's shadow values are loaded), in period order, with the period's
 * sample and the target clock at which it started. periods > 1 reports
 * that many consecutive identical periods, the first at time, each
 * sample->period_clocks after the previous. The call may come late (when
 * the provider catches up); time is still exact. It is made while the
 * provider is advancing: the listener must not access the provider.
 */
typedef void (*AthrillDevicePwmPeriodCallback)(void *listener, uint32 channel,
	uint64 time, uint64 periods, const AthrillDevicePwmSample *sample);

typedef void (*AthrillDevicePwmChangeCallback)(void *listener, uint32 channel,
	uint64 time, const AthrillDevicePwmSample *sample);

typedef struct AthrillDevicePwmProviderOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*sample)(void *instance, uint32 channel,
	                 AthrillDevicePwmSample *sample);
	/* Added in ABI 1.20: call callback(listener, ...) at every period of
	 * channel (one listener per channel; NULL callback stops). -1 for a
	 * channel the provider does not have. Check struct_size first. */
	sint32 (*watch)(void *instance, uint32 channel,
	                AthrillDevicePwmPeriodCallback callback, void *listener);
	/* ABI 1.35. Check abi_minor, struct_size and the function pointer.
	 * Count high target clocks in [from, to), since reset and through
	 * time_now. A disconnected pin contributes zero. A stopped counter
	 * holds its last level. Return -1 for an unavailable interval. */
	sint32 (*high_time)(void *instance, uint32 channel, uint64 from,
	                    uint64 to, uint64 *high_clocks);
	/* ABI 1.35. One listener per channel, NULL removes it. Report active
	 * configuration changes at their effective time, including shadow
	 * transfers and pin selection. No initial callback or periodic calls.
	 * As with watch, a callback must not re-enter the provider. */
	sint32 (*watch_changes)(void *instance, uint32 channel,
	                        AthrillDevicePwmChangeCallback callback, void *listener);
	/* ABI 1.35. At a shared-time boundary, count [from, to) without
	 * calling the target. The conductor supplies the stopping clock
	 * as to. Return -1 if a pending hardware event precedes it. */
	sint32 (*high_time_at_boundary)(void *instance, uint32 channel, uint64 from,
	                                uint64 to, uint64 *high_clocks);
} AthrillDevicePwmProviderOps;

typedef struct {
	const AthrillDevicePwmProviderOps *ops;
	void *instance;
	uint32 channel;
} AthrillDevicePwmChannel;

typedef struct {
	AthrillDeviceNodeId provider;
	const char *provider_path;
	const char *provider_compatible;
	uint32 cell_count;
	uint32 cells[ATHRILL_DEVICE_MAX_SPEC_CELLS];
	/* Added in ABI 1.9; DMA consumer tuple metadata (name is "" if absent). */
	uint32 index;
	const char *name;
} AthrillDeviceSpecifier;

typedef struct AthrillDeviceNodeOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*get_property)(void *node_context, const char *name,
	                       const void **data, uint32 *size);
	sint32 (*get_u32)(void *node_context, const char *name, uint32 index,
	                  uint32 *value);
	sint32 (*get_u64)(void *node_context, const char *name, uint32 index,
	                  uint64 *value);
	sint32 (*get_string)(void *node_context, const char *name, uint32 index,
	                     const char **value);
	/* Added in ABI 1.18: the node's index-th register window as the
	 * runtime maps it (reg decoded with the parent's #address-cells and
	 * #size-cells and ranges up to the nearest child target); -1 past the last window or for a
	 * node without registers. Check struct_size before calling. */
	sint32 (*get_reg)(void *node_context, uint32 index, uint64 *address,
	                  uint64 *size);
} AthrillDeviceNodeOps;

typedef struct {
	AthrillDeviceNodeId id;
	const char *path;
	const char *matched_compatible;
	const AthrillDeviceNodeOps *ops;
	void *context;
} AthrillDeviceNode;

typedef struct AthrillDeviceMmioOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*read)(void *instance, uint64 address, uint32 size,
	               uint64 *value);
	sint32 (*write)(void *instance, uint64 address, uint32 size,
	                uint64 value);
} AthrillDeviceMmioOps;

typedef struct AthrillDeviceSpiPeripheralOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	void (*set_chip_select)(void *instance, std_bool asserted);
	uint8 (*exchange_byte)(void *instance, uint8 mosi);
} AthrillDeviceSpiPeripheralOps;

typedef struct {
	uint8 *data;
	uint32 size;
	std_bool read;
	std_bool stop;
} AthrillDeviceI2cMessage;

typedef struct AthrillDeviceI2cPeripheralOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*transfer)(void *instance, AthrillDeviceI2cMessage *messages,
	                   uint32 message_count);
	/* Optional byte-level contract for register-accurate controllers (ABI 1.5). */
	std_bool (*start)(void *instance, std_bool read);
	void (*write_byte)(void *instance, uint8 data);
	uint8 (*read_byte)(void *instance);
	void (*stop)(void *instance);
} AthrillDeviceI2cPeripheralOps;

typedef struct AthrillDeviceUartPeripheralOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*receive_byte)(void *instance, uint8 data);
} AthrillDeviceUartPeripheralOps;

/* ABI 1.35. Optional UART line state. A zero baud means disconnected.
 * During a break the transmitter holds the line low. */
typedef struct {
	uint32 baud;
	std_bool break_active;
} AthrillDeviceUartLine;

/* The existing four-wire flow interface is the prefix of a line-aware
 * peripheral. A controller can read line_state without binding flow. */
typedef struct {
	void *controller;
	void (*set_cts)(void *controller, std_bool ready);
	uint32 baud;
	std_bool rts;
} AthrillDeviceUartFlow;

typedef struct {
	AthrillDeviceUartPeripheralOps uart;
	void (*bind)(void *child, AthrillDeviceUartFlow *flow);
	void (*rts_changed)(void *child);
} AthrillDeviceUartFlowOps;

typedef struct {
	AthrillDeviceUartFlowOps flow;
	AthrillDeviceUartLine (*line_state)(void *child);
} AthrillDeviceUartLineOps;

static inline const AthrillDeviceUartLineOps *athrill_device_uart_line_ops(
	const AthrillDeviceUartPeripheralOps *ops)
{
	if (!ops || ops->abi_minor < 35 || ops->struct_size < sizeof(AthrillDeviceUartLineOps)) {
		return NULL;
	}
	const AthrillDeviceUartLineOps *line = (const AthrillDeviceUartLineOps *)ops;
	return line->line_state ? line : NULL;
}

/* A robot supplies one physical sample at the requested machine clock.
 * Touch indices follow the configured touch sensors in input port order.
 * Light is in percent, RGB in [0,1], distance in metres (+inf for no echo),
 * angle in degrees and rate in degrees per second. */
typedef struct {
	std_bool touch[2];
	double reflected, ambient, red, green, blue;
	double distance, angle, rate;
} AthrillDeviceEv3Sample;

typedef struct {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*sample_at)(void *instance, uint64 clock, AthrillDeviceEv3Sample *sample);
	/* Optional. First change strictly after clock, or NO_EVENT. */
	uint64 (*next_change)(void *instance, uint64 clock);
	/* Optional supply voltage in millivolts. Check struct_size before use. */
	uint32 (*battery_mv)(void *instance);
} AthrillDeviceEv3InputOps;

typedef void (*AthrillDeviceGpioEdge)(void *instance, std_bool level);

/*
 * Added in ABI 1.14; DMA request lines between models.
 *
 * A request line is one tuple of a requester's dmas: the requester (a
 * peripheral, or a request router such as a DMAMUX passing a request on),
 * the tuple's index in its dmas, and the tuple's cells in the provider's
 * #dma-cells format. A router passes on the cells its master reads: the
 * stream (or channel) first, then the request selection (0 when the
 * router has made the selection).
 */
typedef struct {
	AthrillDeviceNodeId requester;
	uint32 index;
	uint32 cell_count;
	uint32 cells[ATHRILL_DEVICE_MAX_SPEC_CELLS];
} AthrillDeviceDmaRequestLine;

typedef struct AthrillDeviceDmaProviderOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	/* The line is now asserted (TRUE) or not. A request is a level: the
	 * provider is told each change, and a line stays as it was last told. */
	sint32 (*request)(void *instance, const AthrillDeviceDmaRequestLine *line,
	                  std_bool asserted);
	/* ABI 1.40. Either request or stream (or both) must be present.
	 * Return the bytes moved, or -1 for a wrong line. With to_memory,
	 * last marks the end of the transfer. */
	sint32 (*stream)(void *instance, const AthrillDeviceDmaRequestLine *line,
	                 void *data, uint32 length, std_bool to_memory, std_bool last);
} AthrillDeviceDmaProviderOps;

typedef struct {
	float32 acceleration[3];
	float32 angular_velocity[3];
	float32 magnetic_field[3];
	float32 pressure_hpa;
	float32 temperature_c;
} AthrillDeviceSensorSample;

typedef struct {
	sint32 latitude_deg_e7;
	sint32 longitude_deg_e7;
	sint32 altitude_mm;
	uint32 horizontal_accuracy_cm;
	uint32 vertical_accuracy_cm;
	uint32 speed_cm_s;
	sint32 velocity_north_cm_s;
	sint32 velocity_east_cm_s;
	sint32 velocity_down_cm_s;
	uint32 course_cdeg;
	uint32 fix_type;
	uint32 satellites;
	uint64 time_usec;
} AthrillDeviceGpsSample;

typedef struct AthrillDeviceValueProviderOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*sensor_sample)(void *instance,
	                       AthrillDeviceSensorSample *sample);
	sint32 (*gps_sample)(void *instance, AthrillDeviceGpsSample *sample);
	sint32 (*actuator_output)(void *instance, const float32 *values,
	                         uint32 count);
	/* Added in ABI 1.24: the time-resolved sensor sample. A sample retained
	 * exactly at time is returned unchanged; strictly between two retained
	 * samples, every float field is linearly interpolated by time. Before
	 * the oldest retained sample returns -1, and at or after the newest
	 * returns that newest sample unchanged. Optional; consumers check
	 * abi_minor and struct_size before calling. */
	sint32 (*sensor_sample_at)(void *instance, uint64 time,
	                          AthrillDeviceSensorSample *sample);
} AthrillDeviceValueProviderOps;

typedef struct {
	const AthrillDeviceValueProviderOps *ops;
	void *instance;
} AthrillDeviceValueSource;

/*
 * Added in ABI 1.20: the fault-injection entry point of an ESC model.
 * An ESC names a fault model with a phandle property (its binding says
 * which, e.g. "fault-model"); with none it behaves as the bypass: every
 * command and every telemetry answer passes unchanged.
 *
 * command: called for every frame the ESC received, valid or not, before
 * its value reaches the motor. telemetry: called before the ESC sends a
 * telemetry answer. The fault model sets *action; on REPLACE it has
 * rewritten the struct, which the ESC then uses as if it had been
 * received (command) or measured (telemetry). time is the target's clock
 * (time_now). motor is the ESC's own channel index (its binding).
 */
typedef enum {
	ATHRILL_DEVICE_ESC_FAULT_PASS = 0,	/* unchanged */
	ATHRILL_DEVICE_ESC_FAULT_DROP = 1,	/* as if never received / never sent */
	ATHRILL_DEVICE_ESC_FAULT_REPLACE = 2	/* the struct as rewritten */
} AthrillDeviceEscFaultAction;

typedef struct {
	uint16 frame;			/* the 16 bits as received, first bit in bit 15 */
	std_bool valid;			/* bit period, pulse widths and CRC all correct */
	uint16 value;			/* 11 bits: 0 stop, 1..47 command, 48..2047 throttle */
	std_bool telemetry_request;
} AthrillDeviceEscCommand;

typedef struct {
	float32 temperature_c;
	float32 voltage_v;
	float32 current_a;
	float32 consumption_mah;
	float32 erpm;			/* electrical revolutions per minute */
} AthrillDeviceEscTelemetry;

typedef struct AthrillDeviceEscFaultOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*command)(void *instance, uint32 motor, uint64 time,
	                  AthrillDeviceEscCommand *command,
	                  AthrillDeviceEscFaultAction *action);
	sint32 (*telemetry)(void *instance, uint32 motor, uint64 time,
	                    AthrillDeviceEscTelemetry *telemetry,
	                    AthrillDeviceEscFaultAction *action);
} AthrillDeviceEscFaultOps;

/*
 * Added in ABI 1.21: the state of the motors a value source drives (its
 * actuator outputs), as its physics last left them, for an ESC's
 * telemetry. motor is the actuator output index (the order of the values
 * actuator_output takes). -1 when the source has no state for that motor
 * now (no physics, or not that many motors): the ESC then uses its own
 * model. rpm: mechanical revolutions per minute; current_a: 0 with
 * has_current FALSE when the physics has no current model; voltage_v: the
 * supply the motor is driven with; duty: the command the motor ran with.
 */
typedef struct {
	float32 rpm;
	float32 current_a;
	float32 voltage_v;
	float32 duty;
	std_bool has_current;
} AthrillDeviceMotorStatus;

typedef struct AthrillDeviceMotorStatusOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*motor_status)(void *instance, uint32 motor,
	                       AthrillDeviceMotorStatus *status);
} AthrillDeviceMotorStatusOps;

/*
 * Added in ABI 1.22: a chip tells its value source the period at which it now
 * produces samples of one kind, its output data rate as the firmware programmed it
 * (docs/sensor-host.md, Chip rates). It is called when the chip starts producing
 * samples and each time the period changes while it does. kind is one of
 * ATHRILL_DEVICE_SAMPLE_*; period_ns is 0 for a reserved register setting. The
 * source checks the period against what it can give (e.g. the sensor adapter's
 * period); the return value is informational (-1: not checked).
 */
#define ATHRILL_DEVICE_SAMPLE_ACCEL 0U
#define ATHRILL_DEVICE_SAMPLE_GYRO  1U
#define ATHRILL_DEVICE_SAMPLE_PRESSURE 2U
#define ATHRILL_DEVICE_SAMPLE_MAG   3U

typedef struct AthrillDeviceSamplePeriodOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*sample_period)(void *instance, uint32 kind, uint64 period_ns);
} AthrillDeviceSamplePeriodOps;

/*
 * Added in ABI 1.26: the voltages on the inputs of an A/D converter, given by
 * what is wired to them. -1 for an input that has nothing on it. Integers, so
 * that a conversion is the same on every host.
 */
typedef struct AthrillDeviceAnalogInputOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*analog_input)(void *instance, uint32 channel, uint32 *microvolts);
} AthrillDeviceAnalogInputOps;

/*
 * Added in ABI 1.30. Called on the CPU thread. Keyboard usages are from
 * HID page 7. The pointer's origin is at the top left, x and y are in
 * 0..32767, bits 0..2 are left, right and middle, and wheel is relative
 * (positive up).
 */
typedef struct AthrillDeviceInputOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	void (*key)(void *instance, uint8 usage, std_bool pressed);
	void (*pointer)(void *instance, sint32 x, sint32 y, uint8 buttons, sint32 wheel);
} AthrillDeviceInputOps;

/*
 * Added in ABI 1.28: one scan of a LiDAR, with the fields and units of LidarScan
 * in hakoniwa-sensor-adapter: metres and radians in the sensor's axes, x forward,
 * y left, z up. A 2D LiDAR has a vertical_count of 1.
 */
typedef struct {
	uint64 sequence;	/* 0 for the first scan, then one more for each */
	uint64 sample_time_ns;	/* in the world's time */
	uint32 horizontal_count;
	uint32 vertical_count;
	float32 angle_min;	/* about the z axis, 0 is forward, positive to the left */
	float32 angle_increment;
	float32 vertical_angle_min;	/* the lowest row, positive up */
	float32 vertical_angle_increment;
	float32 range_min;
	float32 range_max;
} AthrillDeviceRangeScan;

/*
 * The scan with this number: 1 when it was copied, 0 when it is not there yet, and
 * -1 when it is gone or ranges has no room for vertical_count * horizontal_count
 * distances. They are in rows, the lowest first, with infinity for nothing within
 * the range. The world may belong to another machine of the process.
 */
typedef struct AthrillDeviceRangeScanOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*range_scan)(void *instance, uint64 sequence, AthrillDeviceRangeScan *scan,
	                     float32 *ranges, uint32 capacity);
} AthrillDeviceRangeScanOps;

/*
 * Required interface: what athrill-device needs from the host. The target
 * implements it and the models call it; models never call the target or
 * the Athrill core directly.
 *
 * Only the CPU-side services stay (marked REQUIRED). The operations marked
 * TO BE REMOVED exist only because some models still live in the target
 * (SPI, UART, I2C, DMA, GPIO bridging, the target's sensor source); they go
 * when those models move to athrill-device (hakoniwalab/athrill-device#13).
 * Marks only: the layout and the ABI are unchanged.
 */
typedef struct AthrillDeviceTargetOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	/* ---- REQUIRED: MMIO regions, IRQ, time, clock, memory ---- */
	sint32 (*mmio_register)(void *target, uint64 address, uint64 size,
	                        const AthrillDeviceMmioOps *ops, void *instance,
	                        AthrillDeviceMmioToken *token);
	void (*mmio_unregister)(void *target, AthrillDeviceMmioToken token);
	sint32 (*irq_resolve)(void *target, const AthrillDeviceSpecifier *spec,
	                      AthrillDeviceIrqLine *line);
	sint32 (*irq_set)(void *target, AthrillDeviceIrqLine line,
	                  std_bool asserted);
	std_bool (*irq_is_active)(void *target, AthrillDeviceIrqLine line);
	uint64 (*time_now)(void *target);
	uint64 (*time_frequency_hz)(void *target);
	sint32 (*clock_frequency_hz)(void *target, AthrillDeviceNodeId node,
	                             const char *clock_name, uint64 *frequency);
	sint32 (*memory_read)(void *target, uint64 address, void *data,
	                      uint32 size);
	sint32 (*memory_write)(void *target, uint64 address, const void *data,
	                       uint32 size);
	/* ---- TO BE REMOVED: bridges to bus and DMA models in the target ----
	 * The GPIO operations are also called by the GPIO, EXTI and chip models
	 * of athrill-device today: the target keeps the GPIO line table because
	 * its SPI chip selects share the lines. With the models moved, the table
	 * lives in athrill-device and those calls change too. */
	sint32 (*spi_bind)(void *target, AthrillDeviceNodeId controller,
	                   uint32 chip_select, const AthrillDeviceSpecifier *cs_gpio,
	                   const AthrillDeviceSpiPeripheralOps *ops, void *instance,
	                   AthrillDeviceSpiEndpoint *endpoint);
	sint32 (*spi_set_chip_select)(void *target,
	                              AthrillDeviceSpiEndpoint endpoint, std_bool asserted);
	sint32 (*spi_exchange_byte)(void *target,
	                            AthrillDeviceSpiEndpoint endpoint, uint8 mosi, uint8 *miso);
	sint32 (*i2c_bind)(void *target, AthrillDeviceNodeId controller,
	                   uint16 address, const AthrillDeviceI2cPeripheralOps *ops,
	                   void *instance, AthrillDeviceI2cEndpoint *endpoint);
	sint32 (*i2c_transfer)(void *target, AthrillDeviceI2cEndpoint endpoint,
	                       AthrillDeviceI2cMessage *messages, uint32 message_count);
	sint32 (*uart_bind)(void *target, AthrillDeviceNodeId controller,
	                    const AthrillDeviceUartPeripheralOps *ops, void *instance,
	                    AthrillDeviceUartEndpoint *endpoint);
	sint32 (*uart_to_peripheral)(void *target,
	                             AthrillDeviceUartEndpoint endpoint, uint8 data);
	sint32 (*uart_to_controller)(void *target,
	                             AthrillDeviceUartEndpoint endpoint, uint8 data);
	sint32 (*gpio_resolve)(void *target, const AthrillDeviceSpecifier *spec,
	                       AthrillDeviceGpioLine *line);
	sint32 (*gpio_read)(void *target, AthrillDeviceGpioLine line,
	                    std_bool *level);
	sint32 (*gpio_drive)(void *target, AthrillDeviceGpioLine line,
	                     std_bool level);
	sint32 (*gpio_subscribe)(void *target, AthrillDeviceGpioLine line,
	                         AthrillDeviceGpioEdge callback, void *instance);
	sint32 (*dma_resolve)(void *target, const AthrillDeviceSpecifier *spec,
	                      AthrillDeviceDmaChannel *channel);
	sint32 (*dma_request)(void *target, AthrillDeviceDmaChannel channel,
	                      std_bool asserted);

	/*
	 * TO BE REMOVED: transitional migration hook for a named built-in adapter.  It lets a
	 * target place an existing stateful model behind this ABI while that model
	 * is moved out of the target.  The compatible is exact and adapters are
	 * registered individually; this is not an unmodelled-node fallback.
	 */
	sint32 (*model_adapter_connect)(void *target,
	                               const AthrillDeviceNode *node,
	                               const char *adapter_name);

	/* Added in ABI 1.2; node-aware bus binding and host-only values. */
	/* TO BE REMOVED: bridge to the SPI model in the target */
	sint32 (*spi_bind_node)(void *target,
	                       const AthrillDeviceNode *controller,
	                       uint32 chip_select,
	                       const AthrillDeviceSpecifier *cs_gpio,
	                       const AthrillDeviceSpiPeripheralOps *ops,
	                       void *instance,
	                       AthrillDeviceSpiEndpoint *endpoint);
	/* REQUIRED: host-only configuration values */
	sint32 (*host_value)(void *target, const char *key, const char **value);
	/* Added in ABI 1.3; common physical sample consumed by sensor chips. */
	/* TO BE REMOVED: the target's sensor source; chips use value sources
	 * (ABI 1.8, get_value_source) of athrill-device models instead */
	sint32 (*sensor_sample)(void *target, AthrillDeviceSensorSample *sample);
	/* Added in ABI 1.4. */
	/* TO BE REMOVED: bridge to the I2C model in the target */
	sint32 (*i2c_bind_node)(void *target,
	                       const AthrillDeviceNode *controller,
	                       uint16 address,
	                       const AthrillDeviceI2cPeripheralOps *ops,
	                       void *instance,
	                       AthrillDeviceI2cEndpoint *endpoint);
	/* Added in ABI 1.6. */
	/* TO BE REMOVED: bridges to the UART model and the sensor source in the target */
	sint32 (*uart_bind_nodes)(void *target,
	                         const AthrillDeviceNode *controller,
	                         const AthrillDeviceNode *peripheral,
	                         const AthrillDeviceUartPeripheralOps *ops,
	                         void *instance,
	                         AthrillDeviceUartEndpoint *endpoint);
	sint32 (*uart_send_from_node)(void *target,
	                             AthrillDeviceNodeId peripheral, uint8 data);
	sint32 (*gps_sample)(void *target, AthrillDeviceGpsSample *sample);
	/* Added in ABI 1.7; board actuator output produced from DT PWM channels. */
	/* TO BE REMOVED: the target's sensor source (actuator sink) */
	sint32 (*actuator_output)(void *target, const float32 *values,
	                         uint32 count);
	/* Added in ABI 1.7; atomic MCU GPIO bank output (distinct from input drive). */
	/* TO BE REMOVED: bridge to the SPI chip selects in the target */
	sint32 (*gpio_outputs)(void *target, const AthrillDeviceGpioLine *lines,
	                      uint32 count, uint32 levels);
	/* Added in ABI 1.10. */
	/* REQUIRED: one byte of firmware console output to the host's console
	 * (Athrill's debugger serial); channel 0 is the console. */
	sint32 (*console_write)(void *target, uint32 channel, uint8 data);
	/* REQUIRED (host hook): end the CPU's current batch of instructions now.
	 * A model calls it on an access whose effect the next instruction must
	 * see at once, e.g. a data register that consumes a stream or a register
	 * that changes the machine state. */
	void (*end_batch)(void *target);
	/* Added in ABI 1.23 (host hook): request a full system reset of the
	 * emulated MCU, as a hardware watchdog (IWDG) timeout does. The target
	 * reboots every core from the vector table at the next clock, as at
	 * power-on; `reason` is a model-defined code for the cause (0 = watchdog)
	 * kept for diagnostics and a future reset-reason register. A model MUST
	 * check target_ops->abi_minor >= 23 before calling; when the field is
	 * absent the model has no reset capability and must not dereference it. */
	void (*request_system_reset)(void *target, uint32 reason);
	/* Optional, added in ABI 1.25. On the CPU thread, discard terminal bytes
	 * stamped before since and consume the oldest remaining byte. Return TRUE
	 * and set data if a byte was read, or FALSE if none is available. The UART
	 * passes its receiver start clock as since. Check abi_minor, struct_size
	 * and the callback before calling. Channel 0 is the console. */
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
	/* ABI 1.34. Claim a node that has no model, such as the CPU or its
	 * interrupt controller. */
	std_bool (*owns_node)(void *target, const AthrillDeviceNode *node);
	/* ABI 1.35. This MMIO read has no side effects and its value stays
	 * fixed until the next event or a write. Check minor, size and hook. */
	void (*stable_read)(void *target);
	/* ABI 1.36. The machine is being restored. */
	std_bool (*restoring)(void *target);
	/* ABI 1.36. Private directory for changes to disks, or NULL without snapshots. */
	const char *(*changes_directory)(void *target);
	/* ABI 1.38. Optional. Restart the CPU alone, without resetting devices.
	 * Check minor, struct_size and pointer before calling. */
	void (*request_cpu_reset)(void *target, uint32 reason);
	/* ABI 1.39. Optional. Set the CPU frequency in Hz from the next instruction.
	 * May be called at the end of build, on reset, after restore or in an MMIO
	 * write. Check minor, struct_size and pointer. The target timebase is separate. */
	void (*set_cpu_clock)(void *target, uint64 hz);
	/* ABI 1.41. Optional. Restart one core, without the others and the devices,
	 * at the next clock. Check minor, struct_size and pointer. */
	void (*request_core_reset)(void *target, uint32 core, uint32 reason);
	/* ABI 1.41. Optional. Hold a core before its next instruction, or let it go
	 * on. Called for changes, also on reset, and for every core after restore.
	 * A reset of a core or of the machine does not end it. Check minor,
	 * struct_size and pointer. */
	void (*set_core_stall)(void *target, uint32 core, std_bool stall);
} AthrillDeviceTargetOps;

typedef struct {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	/* The cause is a code of this controller. Return -1 for an unknown code. */
	sint32 (*request)(void *instance, uint32 cause);
} AthrillDeviceResetControllerOps;

typedef struct {
	const AthrillDeviceResetControllerOps *ops;
	void *instance;
} AthrillDeviceResetController;

/*
 * Added in ABI 1.27: a device that has a port on a bus between machines
 * (docs/device-bus.md), in clocks of its own machine. Both are called in the
 * machine's thread, before the models' ticks of the clock now.
 */
typedef struct {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	/* The frame and its data are valid during the call only. */
	void (*received)(void *instance, uint64 now, const AthrillDeviceBusFrame *frame);
	/* NULL: the model does not want to know. */
	void (*send_event)(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind kind);
} AthrillDeviceBusListenerOps;

/* A transaction returns the number of bytes acknowledged (including zero),
 * or one of these handshakes. The host has already checked the address. */
#define ATHRILL_DEVICE_USB_NAK (-1)
#define ATHRILL_DEVICE_USB_STALL (-2)

typedef struct AthrillDeviceUsbDevice AthrillDeviceUsbDevice;
struct AthrillDeviceUsbDevice {
	void (*reset)(AthrillDeviceUsbDevice *device);
	uint8 (*address)(const AthrillDeviceUsbDevice *device);
	sint32 (*setup)(AthrillDeviceUsbDevice *device, const uint8 data[8]);
	sint32 (*in)(AthrillDeviceUsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms);
	sint32 (*out)(AthrillDeviceUsbDevice *device, uint8 endpoint, const uint8 *data, uint32 size, uint64 ms);
};

typedef struct AthrillDeviceResourceOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	sint32 (*get_interrupt)(void *context, const char *name, uint32 index,
	                        AthrillDeviceIrqLine *line);
	sint32 (*get_gpio)(void *context, const char *property, uint32 index,
	                   AthrillDeviceGpioLine *line);
	sint32 (*get_dma)(void *context, const char *name, uint32 index,
	                  AthrillDeviceDmaChannel *channel);
	sint32 (*get_spi_child)(void *context, uint32 index,
	                        AthrillDeviceSpiEndpoint *endpoint);
	sint32 (*get_i2c_child)(void *context, uint16 address,
	                        AthrillDeviceI2cEndpoint *endpoint);
	sint32 (*get_uart_child)(void *context, uint32 index,
	                         AthrillDeviceUartEndpoint *endpoint);
	/* Added in ABI 1.7. */
	sint32 (*get_pwm)(void *context, const char *property, uint32 index,
	                  AthrillDevicePwmChannel *channel);
	/* Added in ABI 1.8; typed model-to-model sensor/actuator values. */
	sint32 (*get_value_source)(void *context, const char *property,
	                          AthrillDeviceValueSource *source);
	/* Added in ABI 1.11; for an I2C controller that is an athrill-device
	 * model: the child at a 7-bit address, called by the controller itself
	 * (no target bridge). -1 when no enabled child is at that address. */
	sint32 (*get_i2c_peripheral)(void *context, uint16 address,
	                             const AthrillDeviceI2cPeripheralOps **ops,
	                             void **instance);
	/* Added in ABI 1.12; for an SPI controller that is an athrill-device
	 * model: the child whose reg is chip_select (its cs-gpios index). */
	sint32 (*get_spi_peripheral)(void *context, uint32 chip_select,
	                             const AthrillDeviceSpiPeripheralOps **ops,
	                             void **instance);
	/* Added in ABI 1.12; model-to-model GPIO. watch_gpio calls callback
	 * with the new level whenever a GPIO output model changes that line;
	 * publish_gpio_outputs is how a GPIO output model reports a bank (the
	 * watchers first, then the target's gpio_outputs, as before). */
	sint32 (*watch_gpio)(void *context, AthrillDeviceGpioLine line,
	                     AthrillDeviceGpioEdge callback, void *instance);
	sint32 (*publish_gpio_outputs)(void *context,
	                               const AthrillDeviceGpioLine *lines,
	                               uint32 count, uint32 levels);
	/* Added in ABI 1.13; UART lines between athrill-device models. For a
	 * UART controller model: its index-th child (get_uart_peripheral) and
	 * the receiver of the bytes its children send (uart_listen). For a
	 * child: send a byte to its controller (uart_send; a controller that is
	 * not a model gets it through the target's uart_send_from_node). */
	sint32 (*get_uart_peripheral)(void *context, uint32 index,
	                              const AthrillDeviceUartPeripheralOps **ops,
	                              void **instance);
	sint32 (*uart_listen)(void *context,
	                      sint32 (*receive)(void *instance, uint8 data),
	                      void *instance);
	sint32 (*uart_send)(void *context, uint8 data);
	/* Added in ABI 1.14; DMA request lines between models.
	 * dma_provide: a DMA controller or request router model (a node with
	 * #dma-cells) takes the lines of the dmas tuples that name it; called
	 * from connect. dma_request: for a requester, set its request named
	 * name to asserted on every dmas tuple of that name (a request reaches
	 * each stream its tuples name); a tuple whose provider is not a model
	 * goes to the target's dma_request. -1 when no tuple has that name.
	 * get_dma_master: for a request router, the index-th entry of its
	 * dma-masters and that master's dma-requests (its stream count). */
	sint32 (*dma_provide)(void *context, const AthrillDeviceDmaProviderOps *ops,
	                      void *instance);
	sint32 (*dma_request)(void *context, const char *name, std_bool asserted);
	sint32 (*get_dma_master)(void *context, uint32 index,
	                         const AthrillDeviceDmaProviderOps **ops,
	                         void **instance, AthrillDeviceNodeId *master,
	                         uint32 *request_count);
	/* Added in ABI 1.15; an SD card and its controller, both models.
	 * ops is a const AthrillSdCardOps * (athrill_protocol_sd.h).
	 * sd_card_provide: a card model (a child of its controller's node)
	 * offers its card operations; called from connect.
	 * get_sd_card: for a controller, the card of an enabled child; -1 when
	 * none. Children connect after their controller: call it from reset. */
	sint32 (*sd_card_provide)(void *context, const void *ops, void *instance);
	sint32 (*get_sd_card)(void *context, const void **ops, void **instance);
	/* Added in ABI 1.16; the GPIO lines live in the runtime (before, in the
	 * target's line table). A line is a pin of a GPIO controller node:
	 * gpio_resolve gives the line of a specifier (provider node or path,
	 * cells[0] the pin; get_gpio resolves a property's tuples the same
	 * way); gpio_drive sets the level a chip or the board drives onto a
	 * line and tells its subscribers (changes only), in subscription order;
	 * gpio_read gives that level; gpio_subscribe registers a callback for
	 * the changes (the GPIO model's inputs, the EXTI's edges). */
	sint32 (*gpio_resolve)(void *context, const AthrillDeviceSpecifier *spec,
	                       AthrillDeviceGpioLine *line);
	sint32 (*gpio_drive)(void *context, AthrillDeviceGpioLine line, std_bool level);
	sint32 (*gpio_read)(void *context, AthrillDeviceGpioLine line, std_bool *level);
	sint32 (*gpio_subscribe)(void *context, AthrillDeviceGpioLine line,
	                         AthrillDeviceGpioEdge callback, void *instance);
	/* Added in ABI 1.17; the host's console input (Athrill's debugger
	 * serial): the model that is console channel's receiver gets each
	 * character athrill_device_console_input hands the runtime; receive
	 * returns -1 when it cannot take one (its input queue is full). The
	 * last listener of a channel takes it and is woken by
	 * athrill_device_console_arrived when terminal input is available. */
	sint32 (*console_listen)(void *context, uint32 channel,
	                         sint32 (*receive)(void *instance, uint8 data),
	                         void *instance);
	/* Added in ABI 1.19: a model that reported ATHRILL_DEVICE_TICK_DEADLINE
	 * asks to be ticked at the next athrill_device_tick (something changed
	 * when its next event is or what its tick would do). Does nothing in a
	 * runtime without tick skipping. Check struct_size before calling. */
	void (*request_tick)(void *context);
	/* Added in ABI 1.20; ESC fault models (AthrillDeviceEscFaultOps).
	 * esc_fault_provide: a fault model offers its operations; called from
	 * connect. get_esc_fault: for an ESC, the fault model its phandle
	 * property names (connected before it); -1 when the property is absent
	 * or names no fault model, and the ESC then bypasses.
	 * Check struct_size before calling. */
	sint32 (*esc_fault_provide)(void *context,
	                            const AthrillDeviceEscFaultOps *ops,
	                            void *instance);
	sint32 (*get_esc_fault)(void *context, const char *property,
	                        const AthrillDeviceEscFaultOps **ops,
	                        void **instance);
	/* Added in ABI 1.21; motor state (AthrillDeviceMotorStatusOps).
	 * motor_status_provide: a value source offers its motors' state; called
	 * from connect. get_motor_status: for a consumer, the motor state of
	 * the node its phandle property names (e.g. its value-source);
	 * -1 when that node offers none. Check struct_size before calling. */
	sint32 (*motor_status_provide)(void *context,
	                               const AthrillDeviceMotorStatusOps *ops,
	                               void *instance);
	sint32 (*get_motor_status)(void *context, const char *property,
	                           const AthrillDeviceMotorStatusOps **ops,
	                           void **instance);
	/* Added in ABI 1.22; sample periods (AthrillDeviceSamplePeriodOps).
	 * sample_period_provide: a value source takes chips' sample periods; called
	 * from connect. get_sample_period: for a chip, the table of the node its
	 * phandle property names (its value-source); -1 when that node takes none.
	 * Check struct_size before calling. */
	sint32 (*sample_period_provide)(void *context,
	                                const AthrillDeviceSamplePeriodOps *ops,
	                                void *instance);
	sint32 (*get_sample_period)(void *context, const char *property,
	                            const AthrillDeviceSamplePeriodOps **ops,
	                            void **instance);
	/* Added in ABI 1.26; analog inputs (AthrillDeviceAnalogInputOps).
	 * analog_input_provide: a value source offers voltages; called from
	 * connect. get_analog_input: for an A/D converter, the voltages of the
	 * node its phandle property names (its value-source); -1 when that node
	 * offers none. Check struct_size before calling. */
	sint32 (*analog_input_provide)(void *context,
	                               const AthrillDeviceAnalogInputOps *ops,
	                               void *instance);
	sint32 (*get_analog_input)(void *context, const char *property,
	                           const AthrillDeviceAnalogInputOps **ops,
	                           void **instance);
	/* Added in ABI 1.27; a port on a bus between machines.
	 * bus_connect: from connect; the bus is the one that the node's
	 * athrill,bus names. 1: connected; 0: the node has no athrill,bus, or
	 * the run has no buses, and the model works as without one; -1: an
	 * error, which was told. After a reset the port's state is 0.
	 * bus_submit: a frame that may start at clock from and takes length
	 * clocks. Returns the number of the request.
	 * bus_set_state: ATHRILL_DEVICE_BUS_CAN_RECEIVE and so on, from now on.
	 * Check struct_size before calling. */
	sint32 (*bus_connect)(void *context, AthrillDeviceBusKind kind,
	                      const AthrillDeviceBusListenerOps *listener, void *instance);
	uint64 (*bus_submit)(void *context, uint64 from, uint64 length,
	                     const AthrillDeviceBusFrame *frame);
	void (*bus_set_state)(void *context, uint32 state);
	/* Added in ABI 1.27: the clock-frequency of the index-th clock in the
	 * node's clocks; -1 when that clock has none. */
	sint32 (*get_fixed_clock)(void *context, uint32 index, uint64 *frequency_hz);
	/* Added in ABI 1.28; scans of a LiDAR (AthrillDeviceRangeScanOps).
	 * range_scan_provide: a value source offers scans; called from connect.
	 * get_range_scan: for the model of a LiDAR, the scans of the node its
	 * phandle property names (its value-source); -1 when that node offers
	 * none. Check struct_size before calling. */
	sint32 (*range_scan_provide)(void *context,
	                             const AthrillDeviceRangeScanOps *ops,
	                             void *instance);
	sint32 (*get_range_scan)(void *context, const char *property,
	                         const AthrillDeviceRangeScanOps **ops,
	                         void **instance);
	/* Added in ABI 1.29: the speed of the bus after bus_connect returned 1.
	 * Check struct_size before calling. */
	uint64 (*bus_bits_per_second)(void *context);
	/* Added in ABI 1.30. From connect, offer an input destination once
	 * or get the one named by a single phandle. -1 if unavailable.
	 * Check struct_size before calling. */
	sint32 (*input_provide)(void *context, const AthrillDeviceInputOps *ops,
	                        void *instance);
	sint32 (*get_input)(void *context, const char *property,
	                    const AthrillDeviceInputOps **ops, void **instance);
	/* Added in ABI 1.31. Cancel a booking on this node's port at the current clock.
	 * A frame already on the line still gets its end event. */
	void (*bus_cancel)(void *context, uint64 request);
	/* Added in ABI 1.32, for a bus of any kind. Only inside received() of this
	 * node's listener: when the frame that is being given started on the
	 * line, as a clock of this machine like now: the last one that does not
	 * begin after the start. now is the arrival, later by the length, the
	 * delay of the bus and the wait for the end of its cycle. A receiver
	 * that began to listen at a later clock did not see the frame's start.
	 * ATHRILL_DEVICE_NO_EVENT: not known, as outside received(), without a
	 * bus, or when the sender has no common time with this machine.
	 * Check struct_size before calling. */
	uint64 (*bus_frame_start)(void *context);
	/* ABI 1.35. Resolve one io-channels tuple. An empty slot returns
	 * success with NULL ops. A missing tuple returns 1, an invalid one -1. */
	sint32 (*get_analog_channel)(void *context, uint32 index, uint32 *channel,
	                             const AthrillDeviceAnalogInputOps **ops, void **instance);
	sint32 (*ev3_input_provide)(void *context, const AthrillDeviceEv3InputOps *ops,
	                            void *instance);
	sint32 (*get_ev3_input)(void *context, const char *property,
	                        const AthrillDeviceEv3InputOps **ops, void **instance);
	/* ABI 1.35. Observe the controller's drive on a GPIO property tuple.
	 * One listener per pin. Called immediately and on changes, including
	 * release. When output is false, level is false. Check struct_size. */
	sint32 (*watch_gpio_drive)(void *context, const char *property, uint32 index,
	                          void (*changed)(void *instance, std_bool output, std_bool level),
	                          void *instance);
	/* ABI 1.37. A PCI function offers its operations from connect.
	 * The root takes its single enabled child's operations after connect. */
	sint32 (*pci_function_provide)(void *context, const void *ops, void *instance);
	sint32 (*get_pci_function)(void *context, const void **ops, void **instance);
	/* Resolve a provider phandle and cells in host byte order. */
	sint32 (*resolve_interrupt)(void *context, uint32 phandle, const uint32 *cells,
	                            uint32 cell_count, AthrillDeviceIrqLine *line);
	/* ABI 1.38. Resolve a single phandle to an enabled, created controller. */
	sint32 (*get_reset_controller)(void *context, const char *property,
	                               AthrillDeviceResetController *out);
	/* ABI 1.40. Move up to length bytes on the single dmas tuple named name.
	 * -1 unless exactly one tuple matches and its model provides stream. */
	sint32 (*dma_stream)(void *context, const char *name, void *data,
	                     uint32 length, std_bool to_memory, std_bool last);
	/* ABI 1.42. From connect: the enabled USB child at this port, or -1 if absent. */
	sint32 (*get_usb_child)(void *context, uint32 port, AthrillDeviceUsbDevice **device);
} AthrillDeviceResourceOps;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
} AthrillDeviceCreateArgs;

typedef struct {
	const AthrillDeviceResourceOps *resources;
	void *context;
} AthrillDeviceConnectArgs;

/*
 * Added in ABI 1.19: how a model's tick behaves, which it reports in each
 * tick's result (the runtime presets EVERY, so a model that does not know
 * the field keeps today's behaviour). A runtime built with tick skipping
 * (ATHRILL_DEVICE_TICK_SKIP) and asked for it at run time
 * (ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE) uses it; any other runtime ticks
 * every model every time. docs/design/tick-skip.md.
 */
#define ATHRILL_DEVICE_TICK_EVERY      0U	/* a tick may do something at any time */
#define ATHRILL_DEVICE_TICK_NONE       1U	/* a tick never does anything, never reports an event */
/* before the time of the event it reported, a tick does nothing observable
 * unless the model asked for one since (request_tick) */
#define ATHRILL_DEVICE_TICK_DEADLINE   2U
#define ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE "DEVICE_CONFIG_DEVICE_TICK_SKIP"
/* Optional numeric host value used when binding local model ports. */
#define ATHRILL_DEVICE_MACHINE_INDEX_HOST_VALUE "ATHRILL_MACHINE_INDEX"
#define ATHRILL_DEVICE_INDEPENDENT_HOST_VALUE "ATHRILL_MACHINE_INDEPENDENT"
#define ATHRILL_DEVICE_STOP_REQUESTED_HOST_VALUE "ATHRILL_MACHINE_STOP_REQUESTED"

typedef struct {
	uint64 next_event_interval;
	std_bool can_skip;
	/* ABI 1.19: ATHRILL_DEVICE_TICK_EVERY (preset), _NONE or _DEADLINE */
	uint32 contract;
} AthrillDeviceTickResult;

typedef struct AthrillDeviceStateOps {
	uint32 abi;
	uint32 struct_size;
	const char *type;
	uint32 version;		/* 0: the model has no state. fields is NULL then */
	/* On asking only, before fields. NULL: it can always be saved. It may finish work that a thread of its own
	 * has begun, but uses no result of it. */
	void (*ask)(void *instance, const AthrillStateIo *io);
	void (*fields)(void *instance, const AthrillStateIo *io);
	/* All parts have their values. Makes what follows from the model's own, and opens its outputs. Calls no
	 * other model. */
	void (*loaded)(void *instance);
	/* For a model that has more than itself, as a world or noise: gives further parts. */
	void (*parts)(void *instance, const AthrillStateParts *parts);
} AthrillDeviceStateOps;

typedef struct AthrillDeviceModelOps {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	const char *model_name;
	const char *model_version;
	sint32 (*validate)(const AthrillDeviceNode *node, char *error,
	                   uint32 error_size);
	sint32 (*create)(const AthrillDeviceCreateArgs *args, void **instance);
	void (*destroy)(void *instance);
	const AthrillDeviceMmioOps *mmio;
	const AthrillDeviceSpiPeripheralOps *spi;
	const AthrillDeviceI2cPeripheralOps *i2c;
	const AthrillDeviceUartPeripheralOps *uart;
	sint32 (*connect)(void *instance, const AthrillDeviceConnectArgs *args);
	sint32 (*reset)(void *instance);
	sint32 (*tick)(void *instance, uint64 now,
	               AthrillDeviceTickResult *result);
	/* Added in ABI 1.7; optional provider implemented by timer models. */
	const AthrillDevicePwmProviderOps *pwm;
	/* Added in ABI 1.8; optional sensor/GPS source and actuator sink. */
	const AthrillDeviceValueProviderOps *values;
	/* ABI 1.36. NULL or a smaller struct_size: snapshots are not supported. */
	const AthrillDeviceStateOps *state;
	/* ABI 1.37. Optional target for descendants, available after create. */
	sint32 (*child_target)(void *instance, const AthrillDeviceTargetOps **ops, void **target);
	/* ABI 1.38. Optional provider for athrill,reset-controller. */
	const AthrillDeviceResetControllerOps *reset_controller;
	/* ABI 1.42. Optional, for a model that is a USB device. */
	AthrillDeviceUsbDevice *(*usb_device)(void *instance);
} AthrillDeviceModelOps;

typedef struct {
	const char *const *compatibles;
	uint32 compatible_count;
	const AthrillDeviceModelOps *ops;
} AthrillDeviceModelRegistration;

typedef struct {
	uint32 magic;
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	const char *plugin_name;
	const char *plugin_version;
	const AthrillDeviceModelRegistration *models;
	uint32 model_count;
} AthrillDevicePlugin;

typedef struct {
	const char *compatible;
	const char *library_path;
} AthrillDevicePluginPath;

typedef struct {
	const char *key;
	const char *value;
} AthrillDeviceHostValue;

/* What Athrill's athrill_machine_device_bus() gives the target. */
typedef struct {
	const AthrillDeviceBusOps *ops;
	AthrillDeviceBus *bus;
	uint32 machine;
} AthrillDeviceMachineBus;

typedef struct {
	const char *dtb_path;
	const AthrillDevicePluginPath *plugins;
	uint32 plugin_count;
	const char *const *target_compatibles;
	uint32 target_compatible_count;
	uint32 maximum_dtb_size;
	/* Host-only values are not part of the DTB; they are logged with its hash. */
	const AthrillDeviceHostValue *host_values;
	uint32 host_value_count;
	/* Added in ABI 1.27: the buses between machines; all zero without them. */
	AthrillDeviceMachineBus bus;
} AthrillDeviceBuildOptions;

typedef struct AthrillDeviceRuntime AthrillDeviceRuntime;

sint32 athrill_device_build(const AthrillDeviceBuildOptions *options,
                            const AthrillDeviceTargetOps *target_ops, void *target,
                            AthrillDeviceRuntime **runtime);
/* Destroy the old graph (if any) and build its replacement, preserving
 * host connections for the same target. Always consumes old_runtime.
 * Returns 0 with the new runtime, or -1 with *runtime set to NULL on failure. */
sint32 athrill_device_rebuild(AthrillDeviceRuntime *old_runtime,
                            const AthrillDeviceBuildOptions *options,
                            const AthrillDeviceTargetOps *target_ops, void *target,
                            AthrillDeviceRuntime **runtime);
sint32 athrill_device_reset(AthrillDeviceRuntime *runtime);
void athrill_device_state(AthrillDeviceRuntime *runtime, const AthrillStateParts *parts);
sint32 athrill_device_tick(AthrillDeviceRuntime *runtime, uint64 now,
                           AthrillDeviceTickResult *result);
/* Optional plugin exports: a uint32 value of 1 declares independent machine
 * support; a process_state_v1 value of 1 requires the same plugin binary
 * across machines sharing process state. finish_v1 is called for each of that
 * plugin's model instances at the end of an independent machine's run. */
#define ATHRILL_DEVICE_MULTI_INSTANCE_SYMBOL "athrill_device_plugin_multi_instance_v1"
#define ATHRILL_DEVICE_PROCESS_STATE_SYMBOL "athrill_device_plugin_process_state_v1"
#define ATHRILL_DEVICE_FINISH_SYMBOL "athrill_device_plugin_finish_v1"
void athrill_device_finish(AthrillDeviceRuntime *runtime);
void athrill_device_destroy(AthrillDeviceRuntime *runtime);
/* Added in ABI 1.16: a level driven from outside the models (a host or a
 * test) onto pin of the GPIO controller node at provider_path, and the
 * level of such a line; -1 when that controller has no such line. */
sint32 athrill_device_gpio_drive(AthrillDeviceRuntime *runtime,
                                 const char *provider_path, uint32 pin, std_bool level);
sint32 athrill_device_gpio_level(AthrillDeviceRuntime *runtime,
                                 const char *provider_path, uint32 pin, std_bool *level);
/* Added in ABI 1.17: a character of debugger input (channel 0
 * is the console) to its listener; -1 when there is none or it is full. */
sint32 athrill_device_console_input(AthrillDeviceRuntime *runtime, uint32 channel,
                                    uint8 data);
/* Added in ABI 1.25. After stamping terminal bytes, the target calls this
 * on the CPU thread to request a tick for the channel's console listener.
 * The listener can then pull input with console_read. Returns 0 on success
 * or -1 when the channel has no listener or the arguments are invalid. */
sint32 athrill_device_console_arrived(AthrillDeviceRuntime *runtime, uint32 channel);
/* A 32-bit cell of a property of the first enabled node with the
 * compatible (for a target's own nodes, e.g. the NVIC's line count);
 * -1 when there is no such node, property or cell. */
sint32 athrill_device_target_node_u32(AthrillDeviceRuntime *runtime,
                                      const char *compatible, const char *property,
                                      uint32 index, uint32 *value);

#endif /* ATHRILL_DEVICE_IF_H */
