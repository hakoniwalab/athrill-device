# athrill-device-bus: a communication bus with virtual time

Status: built for serial lines (`stm32_uart`, `pl011_uart`), Ethernet (`virtio_net`, `cadence_gem`), CAN (`mcp2515`)
and radio (`bcm_bt` and `esp32_vhci`). The C interface is
described in [its design](design/device-bus-interface.md). Issue: hakoniwalab/athrill-device#227.

## What it is

**athrill-device-bus is a communication bus with virtual time. It carries what devices of different machines send to
each other, in one form for every kind of line.**

![Two machines, the bus and the conductor](images/device-bus.svg)

| Part | Does |
|---|---|
| Device | Registers, interrupts, FIFOs. It asks to send, and takes what arrives. It does not know who or how many the others are |
| **Bus** | Decides the order, the priority, the receivers and the time of arrival |
| Conductor | Keeps the clocks of all machines together |

It is not the `bus.h` of Athrill's core, which is between a CPU and its memory.

Not in it:

- Lines inside a machine (SPI, I2C, a GPS on a UART). They stay parent and child in the Devicetree. SPI and I2C read the
  answer while they send, so a bus that delivers once per cycle cannot carry them.
- Congestion at the receiver of an Ethernet switch.
- Waveforms, voltages, and what happens in the middle of a frame.

## Words

- **Port**: one device on a bus. Ports are numbered in the order of `--machine`, and inside a machine by the address of
  the device.
- **Frame**: one unit on the bus. For a serial line, one character.
- **Cycle** `T`: how often the bus works. **Boundary**: T, 2T, 3T, ...
- **Time**: nanoseconds since the start (`AthrillSimTime`). Clocks are not passed on, as machines have different
  frequencies.

## What is passed

The device books. The bus decides when a frame starts and ends, as on a CAN bus only the arbitration can tell.

| Operation | From, to | Content |
|---|---|---|
| Register port | device to bus, before the start | bus, machine, address of the device, kind |
| Submit | device to bus | the time from which it may be sent; its length, the time it occupies the line; the frame |
| Cancel | device to bus | time; which request |
| Port state | device to bus | time; reset, end of the machine, can receive, can acknowledge (CAN), later the link state |
| Receive | bus to device | start, end and arrival time; the sending port; the frame |
| Send event | bus to the sender | time; started, sent, nobody acknowledged, arbitration lost, or cancelled; which request |

- **DB-01** Everything a device tells the bus has a virtual time, also a cancel, a reset and the end of a machine. The
  bus applies it at that time, not when the host's thread came to it.
- **DB-02** All that a port tells has one sequence number, from 0.
- **DB-03** A reset starts a new life of a port. The bus drops the send events of requests of an older life, so that
  they cannot change the registers. A sequence number is never used again, also not after a reset.
  This holds from the moment of the reset, not from the next boundary, and also for events that are in the queue.
- **DB-04** For a request, the time that counts for the order is the one from which it may be sent, not the one at which
  the device told it. For everything else it is the time at which it was told. Example: at 18 us a device tells that a
  frame could start at 12 us, and a port changed its state at 15 us. The frame starts first, with the state of 12 us.
  This is the order between ports, and between a frame and other things. On a serial line the requests of one port stay
  in the order in which they were told, as the characters in a FIFO: a request for 5 us that is told after one for
  100 us goes after it.

A device calculates the length from the speed in its registers. A device without such a register (`virtio_net`), or that does not follow it (`cadence_gem`), takes
the speed of the bus from the configuration.

## Rules of the line

The cycle does not appear here.

- **DB-10** A frame does not start before the time of its request, nor while another frame occupies the line.
- **DB-11** end = start + length. arrival = end + delay.
- **DB-12** Frames from one port to another arrive in the order in which they were sent.
- **DB-13** What is told for a time `t` is applied before a frame starts at `t`. So a cancel at `t` still stops a frame
  that would start at `t`, and all requests at `t` take part in the same arbitration.
- **DB-14** Who receives and who acknowledges a frame is decided when it starts, from the state of the ports at that
  time. What happens to them during the frame does not change it. So a model that stopped listening, woke up or began
  anew during the frame asks `bus_frame_start` (ABI 1.32) in `received` and drops a frame that it has not heard whole.
- **DB-15** When a machine is reset or ends, its requests that have not started are cancelled. A frame that has started
  arrives.
- **DB-16** When a machine ends, its ports leave the bus at that virtual time. The others do not wait for it.
- **DB-17** Nothing is dropped silently. What cannot be delivered is counted, by reason.

## How the bus works

The cycle appears only here. At each boundary `kT` the bus works once:

1. All machines reach `kT` and wait, or have ended.
2. The bus takes what was told for times before `kT` (what is for exactly `kT` waits for the next boundary), in the
   order: time, port, sequence number.
3. It applies the rules of the line and of the kind of bus, in the order of time.
4. It puts the receptions and send events into the queues of the ports, also those that lie in the future.
5. Only then the machines may go on.

- **DB-20** The order of these steps is guaranteed: no machine passes `kT` before the bus has finished.
- **DB-21** The bus only decides frames that start before `kT`. What waits for a later start stays open, as a request
  with a higher priority may still come.
- **DB-22** An event is handed over at the boundary at which it was decided, with its own time. The device takes that
  time as its next deadline, and sees the event at the first clock that is not before it. If the time is already over at
  the boundary, it sees it at the boundary.
- **DB-23** Events for the same time are given in the order: time, sending port, sequence number.
- **DB-24** Every run gives the same clocks and the same order, also when the delay is shorter than the cycle. It does
  not depend on the speed of threads or on the host.
- **DB-25** The cycle is not a unit of time. Start, end and arrival are kept in nanoseconds and are not rounded to it.
- **DB-26** A frame that crosses a boundary occupies the line in the next cycle too.
- **DB-27** A device may tell after a boundary that a frame could have started before it. The bus does not go back: the
  boundary is the time of the request then, and it is counted. The same holds for a time before the port's last reset.

Example: cycle 10 us, a request at 1 us, length 15 us, delay 0. The bus decides it at 10 us, and hands over a reception
for 16 us. The receiver sees it at 16 us, not at 20 us.

### What the cycle decides

The cycle is fixed, and it alone decides how exact the times are. The order, and that every run is the same, do not
depend on it.

- **DB-28** A device sees a frame at its arrival, or at the boundary at which it was decided, whichever is later. So a
  frame is seen at most one cycle late.
- **DB-29** When the cycle is no longer than the shortest frame and the delay together, every frame is seen exactly at
  its arrival: what starts in a cycle does not arrive before the boundary at which it is decided.

Example of the first: cycle 10 ms, delay 0, a frame from 5 ms to 7 ms. It is seen at 10 ms.

On a serial line every character is a frame. With a long cycle and no delay, all characters of a cycle are seen together
at its end, and the receiver's FIFO may overflow. A delay as long as the cycle keeps their distances: they only come
later. The defaults, 1 ms for both, are of this kind.

The results of sending (sent, nobody acknowledged) have no delay. They are exact when the cycle is no longer than the
shortest frame. "Started" and "cancelled" are known at the boundary in any case.

### Without a common time

When waiting is off (`--max-delay-usec 0`), or the other side cannot wait (TCP, UDP, real hardware):

- **DB-30** What arrives is given at once. Neither time nor cycle is used; times are only for records. The sender still
  gets its send events at its own time. The device runtime hands waiting frames to a model one after the other, each
  for its length on the line, so that they do not overrun a receiver.
- **DB-31** What is kept for a port has a limit, both what arrives and its send events. Beyond it, they are dropped and
  counted.

DB-24 does not hold then. Which of the two a bus uses is decided at the start and does not change.

## Kinds of bus

| | serial | ethernet | can |
|---|---|---|---|
| Ports | 2 | 2 or more | 2 or more |
| A frame occupies | its direction | its port, in the direction of sending | the whole bus |
| Goes to | the other port | the destination port, or all others for unknown or group addresses | all but the sender |
| Content | 5 to 9 data bits, speed and format, break | MAC addresses to payload | ID, kind (standard, extended, remote, FD), data |
| Send events | sent | sent | started, sent, nobody acknowledged, arbitration lost |

- **DB-40** serial: the sender's speed and format come with the character. What a difference does is up to the receiving
  device. The UART models lose the character when the speeds differ by more than 3 %, or the data bits or the parity
  differ, and give a warning with both settings.
- Ethernet: at each start the bus learns the source MAC address unless it is a group address. The last sender wins.
  A reset or the end of a machine clears its addresses. A frame shorter than 14 bytes takes its time on the line and
  gets "sent", but the bus counts it and passes it to no port.
- **DB-48** serial: the line can be cut and joined at virtual times that are chosen before the run ([below](#cutting-a-serial-line)),
  in both directions or in one. A character that starts at or after a cut and before the next join is lost. A change at `t`
  is applied before a character that starts at `t`, as in DB-13. Both ends and all machines see it at the same virtual time.
- **DB-49** serial: a character that has started before the cut arrives whole, and one that has started before the join is
  lost whole. This is DB-14: who receives a frame is decided when it starts. A broken character is not modelled.
- **DB-50** serial: the sender does not know. A character that is lost takes its time on the line and gives "sent". The other
  end sees an idle line, no break and no error. What is lost is counted at the sender as "lost by a cut", and not also as
  "nobody there" or "other not receiving".
- **DB-51** serial: cutting a line that is cut, or joining one that is joined, does nothing. It needs a common time.
- **DB-41** can: when the line becomes free, the request with the highest priority among those waiting at that moment is
  sent. Sorting all requests of a cycle would be wrong.
- **DB-42** can: the priority is that of the bits in the arbitration field, in the order on the line, and not of the ID
  as a number. With the same 11 bits, a standard frame goes before an extended one, and a data frame before a remote
  frame.
- **DB-43** can: a request that lost gets the event "arbitration lost" at the start of the frame that won. Then it
  stays, and competes again when the line is free. A request marked as single shot does not: it is over. Controllers
  have such a mode, for example NART of the bxCAN in the STM32.
- **DB-44** can: a frame is "sent" if at least one other port can acknowledge when it starts. To be able to receive is
  not enough: a controller that only listens does not acknowledge. Otherwise the event is "nobody acknowledged", and the
  sending device decides whether to try again.
- **DB-45** can: when two ports compete with the same arbitration field, the lower port goes first, and it is counted
  and warned about. On a real bus this is an error of the design, and the frames would destroy each other unless they
  are equal. This is not modelled.

A CAN port may have one or all of its waiting requests on the bus. Of these it offers the one with the highest priority
by DB-42, as a controller can drive only one frame at a time. Requests with equal arbitration fields go in the order in
which they were told. A controller that sends in another order than that of the priority gives its requests one at a time.
Only the offered request can lose: the others get no event. The bus counts lost arbitrations (one for each port and
start), equal fields of two ports and unacknowledged transmissions separately.
How long a frame is on the line and which one wins comes from [athrill_can_frame.h](../include/athrill_can_frame.h) and
`src/can_frame.c`. They need nothing else of athrill-device, so a target with CAN controllers of its own can use them.
With no common time, the lock orders submissions immediately and the bus keeps a single end time for the line.
The sender still gets the start and the result at their times. The receivers get the frame immediately (DB-30).

### Radio

All ports on a radio bus are on one air. Added in ABI 1.33.

- **DB-46** radio: every port has a line of its own, and a frame goes to all other ports that listen when it starts. So
  frames of two ports at once do not disturb each other. Collisions, lost frames and distance are not modelled.
- **DB-47** radio: it needs a common time, and `cycle_us` and `delay_us` are at most 5000 together. Otherwise the run does
  not start. Two radios agree on the time of their next meeting, and have to hear of it before.

The bus does not know what is in a frame, not even the channel. The devices decide what they hear, from
`bus_frame_start`. What they send is in [bluetooth.md](bluetooth.md).

Later: CTS and RTS and the link state of Ethernet.

## One bus for all machines

Each CPU module has a core of its own, and so its own copy of everything in it. Therefore:

- The buses live once, in the host, beside the conductor.
- A machine and a bus talk through queues only. The bus never calls a device, and no thread changes a device of another
  machine.
- A port is known in the whole process by its machine and the address of its device.

## Configuration

One JSON file defines the buses:

```json
{
  "buses": [
    { "name": "telem1", "type": "serial", "cycle_us": 1000, "delay_us": 1000 },
    { "name": "can1",   "type": "can",    "cycle_us": 40, "delay_us": 0, "bits_per_second": 500000 },
    { "name": "lan",    "type": "ethernet", "cycle_us": 1000, "delay_us": 0, "speed_mbps": 1000 }
  ]
}
```

The defaults are 1000 for `cycle_us`, `delay_us` and `speed_mbps`; for a radio `delay_us` is 0. `speed_mbps` is for Ethernet only. For CAN, `bits_per_second` defaults to 500000 and applies only to a device without its own speed.
The MCP2515 uses its oscillator and CNF registers. The user chooses
the cycle; the bus does not guess or adapt it. The conductor's window must divide every cycle, or the run does not
start.

The Devicetree of a machine has only the name:

```dts
&uart4 { athrill,bus = "telem1"; };
```

Devices with the same name are on the same bus. Without the JSON file nothing is connected, so the same Devicetree also
runs alone.

Start `athrill3` with the library and the file. The library is built with this repository, as
`athrill_device_bus.so`:

```bash
athrill3 --device-bus athrill_device_bus.so --bus-config buses.json --machine ... --machine ...
```

Several machines with the same Devicetree get other names at the start:

```text
--machine --bus telem1=drone1-telem1 ...
--machine --bus telem1=drone2-telem1 ...
```

The run does not start with: a name that is not in the JSON, a device of another kind, a third port on a serial bus, or
a new name for one that the Devicetree does not have. A bus with a single port gives a warning.

### Cutting a serial line

The bus names a second file, relative to the directory of the first:

```json
{ "name": "telem1", "type": "serial", "cycle_us": 1000, "delay_us": 1000, "faults": "telem1-faults.json" }
```

```json
{
  "faults": [
    { "at_us": 36000000, "action": "cut" },
    { "at_us": 40000000, "action": "join", "from_port": 0 }
  ]
}
```

| Entry | Meaning |
|---|---|
| `at_us` | the virtual time in us, up to 1000000000 (1000 s). The entries are in the order of time; equal times are allowed and go in the order of the file |
| `action` | `cut` or `join` |
| `from_port` | only what this port sends, 0 or 1. Without it both directions. Ports are numbered as in "Words" |

In the example port 0 is heard again after 40 s, and port 1 is not. An empty list is valid. Without `"faults"` the bus works
as before, and its report at the end of the run is the same.

The times are in a file of their own because a snapshot is only restored with the same bus configuration. The list may be
another one: so one snapshot can go on with a cut and without it. What is before the snapshot has happened already. If the
new list says something else about the line at that time, the restore is refused. To use this, the first run needs
`"faults"` too, with an empty list.

### Choosing a cycle

Start from the shortest period of the applications that use the bus, whatever its kind. Take a shorter one if they send
more in a cycle than the device has mailboxes, answer from the receive interrupt, or need many round trips. A shorter
cycle is slower to run.

For a serial line, make the delay at least as long as the cycle (DB-29).

## Devices

Without the JSON file every device works as before, and all reference records stay the same. With a port on a bus, a
device books its frame with the length:

| Device | On a bus |
|---|---|
| `stm32_uart` | Built. Books a character at the start of its frame in the shift register. No child in the Devicetree, no TCP or UDP link |
| `pl011_uart` | Built. Books a character when it is written. Neither console nor input file. Needs the `clock-frequency` of its clock |
| `athrill,usb-serial` | Built. Books a frame for each byte of a USB packet. Listens while configured and DTR is on. After a USB reset it does not listen; what is booked still goes. Without a bus it drops the bytes |
| `shakti_uart` | Later |
| `mcp2515` | Built. Normal mode receives and acknowledges. Listen-only receives, sleep monitors for wake-up, and loopback stays inside the chip. |
| `bcm_bt`, `esp32_vhci` | Built. Bluetooth LE: advertising, scanning and one connection. Without a bus nobody is there |
| `virtio_net` | Built. The link is up from the start. A notify books a frame at bus speed. The TCP port is ignored |
| `cadence_gem` | Built. As `virtio_net`; a write that starts the transmitter books the frames |

The time on Ethernet includes 8 bytes of preamble, at least 60 bytes for the frame, 4 for the check sequence and 12
for the gap. The receiver gets the frame as the driver gave it. At arrival the driver must be ready and have a free
buffer. The device counts lost frames, including those over 1518 bytes, and warns once.

A character that arrives while the receiver has no room is lost, as on the chip, and the overrun flag is set. The
`stm32_uart` holds one character, and 16 with the FIFO of the H7; the `pl011_uart` holds its FIFO. So software that
reads too late shows here as on the board.

A console UART on a bus keeps its output on the console. The input of the console, the input file and
`DEVICE_CONFIG_STM32_UART_TX_INSTANT` are not used there.

The transmit FIFO of the `pl011_uart` is always empty, on a bus too. Software that writes faster than the line is not
held up: its characters wait on the bus, and arrive at the speed of the line.

Lines to other programs (TCP, UDP), consoles and log files are not changed.

## Steps

1. serial: `stm32_uart` and `pl011_uart` (done), then `shakti_uart`
2. ethernet: `virtio_net`, `cadence_gem` (done)
3. can: `mcp2515` (done)

## Saving and restoring

A snapshot has the buses too, also with frames on the line. The run goes on as if it had not been interrupted
([specification](design/state/device-bus.md)). It needs a common time.

## Tests

- Without the JSON file, all tests and reference records are the same as before.
- Each rule above has a test with its number.
- Every run gives the same record: two machines on a serial bus, and `ping` and TCP between two Linux machines.
- The CAN tests cover DB-41 through DB-45, cancellation, resets, closure and operation without a common time.
  The randomized test compares all event times, request numbers, senders, kinds and IDs at 40 µs and 1 ms.
- A cut: DB-48 to DB-51 one by one, the same record for a whole run with a list and for a snapshot that goes on with this list, and no
  difference between the two orders of the threads.
- With shorter and shorter cycles the record approaches one answer, and does not change any more below the shortest
  frame, as long as no software reacts to "started" or "cancelled". If it does, the cycle has leaked into the rules of
  the line.
