# Design: the C interface of athrill-device-bus

Status: built for serial lines, Ethernet and CAN. For serial lines: the bus (`src/bus`), the device runtime (`src/bus_ports.c`), `stm32_uart` and
`pl011_uart`. The rules (DB-..) are in [device-bus.md](../device-bus.md). Issue:
hakoniwalab/athrill-device#227.

## Overview

| Between | Interface | Time |
|---|---|---|
| Host (`athrill3`) and bus | `AthrillDeviceBusModule` in [athrill_device_bus.h](../../include/athrill_device_bus.h) | `AthrillSimTime` |
| Machine and bus | `AthrillDeviceBusOps` in the same file | `AthrillSimTime` |
| Device model and device runtime | An addition to `athrill_device_if.h`, below | Clocks |

The bus is a shared library of this repository. `athrill3` loads it once and gives it to every machine. Athrill's core
only gets the places at which the bus is called.

## One cycle

```text
 machines               conductor              bus
 submit, cancel, ... --------------------->  kept for each port
 advance(kT) ------->  all have come
                       work(kT) ----------->  decides, fills the queues of the ports
                       <--------------------  returns
 <------- may go on
 next_event, take <------------------------  each machine from the queues of its own ports
```

No lock is needed with a common time: a machine touches its own ports only, from its own thread, and `work()` runs while
all of them wait. Without a common time (DB-30) the machines do not wait, and `work()` is not called: a sender puts its
frame into the other port's queue itself, under a lock of the bus.

## The device model's side

Added at the end of the device resources in `athrill_device_if.h`, with ABI 1.27. Older models do not notice.

```c
typedef struct {
	uint32 abi_major;
	uint32 abi_minor;
	uint32 struct_size;
	/* now: the clock of the event. A frame's data is valid during the call only. */
	void (*received)(void *instance, uint64 now, const AthrillDeviceBusFrame *frame);
	/* NULL: the model does not want to know. */
	void (*send_event)(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind kind);
} AthrillDeviceBusListenerOps;

/* From connect. 1: connected. 0: there is no bus, the model works as without one. -1: it does not fit. */
sint32 (*bus_connect)(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener,
	void *instance);
/* from: the clock at which the frame may start; length: clocks. Returns the number of the request. */
uint64 (*bus_submit)(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame);
void (*bus_set_state)(void *context, uint32 state);
```

ABI 1.32 adds `bus_frame_start(context)`, for use inside `received`: the clock at which the frame started. The bus
decides at the start who receives a frame (DB-14), but a receiver that stops and begins to listen again, or wakes up
during the frame, has not seen all of it and must drop it. `now` minus the length is not the start, as the delay and the
end of a bus cycle are in between.

ABI 1.29 adds `bus_bits_per_second`. ABI 1.31 adds `bus_cancel(context, request)`, which passes the
current clock and request to the existing bus operation. A chip on SPI has no memory window. Its port address
uses bit 63, the controller's 32-bit address in bits 47–16 and the chip select in bits 15–0.

A UART connects, submits a character when it goes into the shift register, and puts what it receives into its receive
register. The device runtime does the rest for all models:

- turns clocks into time and back (DB-22: the first clock that is not before the time)
- reports the next event of a port as a deadline of the machine
- tells the bus about a reset and the end of the machine
- reads `athrill,bus` and opens the port; a device whose model has no port is an error
- gives the length to the bus so that a frame which follows without a pause starts exactly at the end of the one before

`athrill3` applies `--bus`. The target gives the runtime what `athrill_machine_device_bus()` returns, in the build
options.

## In Athrill's core

| File | Change |
|---|---|
| `athrill_time_module.h` | `set_boundary(conductor, work, context)`: called once when all machines have reached a boundary, before any may go on (DB-20) |
| `athrill_cpu_module.h` | `set_device_bus(machine, ops, bus)`, before `start`, like `set_time_gate` |
| `athrill3` | `--device-bus <library>`, `--bus-config <json>`, and `--bus <name>=<other name>` for a machine |

## Decisions

1. **A device does not see lives of a port (DB-03).** Numbers of requests are never used again, and the bus drops the
   send events of an older life. It does so in `reset()`, not at the next boundary: otherwise a "sent" for 16 us,
   decided at 10 us, would reach a device that was reset at 12 us.
2. **A port outlives a reset.** The STM32 target builds all its devices anew at a system reset. A second `open` of the
   same device gives the same port.
3. **`submit` has two times**: when the device tells it, and from when the frame may start. So a frame booked for later
   can be cancelled before. Only the second counts for the order of time (DB-04).
4. **Told too late is counted (DB-27).** A device's tick may come after the boundary, for a frame that could have
   started before it.
5. **Receptions and send events are in one queue for each port.** So their order (DB-23) is made in one place.

## Tried

Before the bus was built, a small one behind this interface, not part of this repository, ran on Athrill's conductor
with `set_boundary` added. The machines were threads with nothing but a clock.

- The example of DB-22, a receiver that ends, priorities of CAN, frames across a boundary, cancel and reset.
- 1099 events of four CAN ports, 30 more runs each with a cycle of 40 us and of 1000 us: every run gave the same record.
- Cycles of 5, 10, 20, 40 and 47 us, with a shortest frame of 47 us: the same arrivals and results. 1000 us: others.
- ThreadSanitizer found nothing.

The tests in this repository are `tests/test_device_bus.cpp`, by the numbers of the rules, and
`tests/test_device_bus_uart.cpp`, two machines with their UARTs. Not tried: the receivers on Ethernet.

## Steps

1. Core: `set_boundary`, `set_device_bus`, the options. Without a bus nothing changes.
2. Here: the bus with serial, and its tests.
3. Here: the device runtime, `stm32_uart` and `pl011_uart`; the STM32 and Armv8-A targets hand the bus over.
4. The reference flight of two machines on the bus.
