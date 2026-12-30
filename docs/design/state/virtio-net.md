# virtio network card

Code: `src/models/virtio_net.c`, `virtio_mmio.c`. The cable is `ethernet_link.c`, a bus [between machines](device-bus.md). Document: VIRTIO 1.2 of
OASIS, sections 2.7, 4.2 and 5.1. Tests: `tests/state/virtio_net.c`, `virtio_formula.h`, `tests/test_virtio_net.c`.

The registers and queues are those of the [virtio disk](virtio-block.md): the lines V there. Queue 0 receives, queue 1 sends. The card has no
frame of its own: they are in the guest's memory, in the cable, or on the bus.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `mac` | `local-mac-address` | 6 bytes |
| `way` | the configuration | a bus; else a cable, with `DEVICE_CONFIG_ETHERNET_TCP_PORT`; else none |
| `every` | the target's rate | clocks of 100 us, rounded down, at least 1 |
| `speed` | the bus | bits in a second |
| events | CPU, bus, runtime | read, write, a frame of the bus, tick, reset |

`offered` : VERSION_1 (32), MAC (5), STATUS (16). The kind of device is 1.

## 2. Hidden state X

X of the virtio disk without `disk`, for two queues, and:

| Name | Type | Meaning |
|---|---|---|
| `up` | bit | there is a link, as the driver knows it |
| `poll` | u64 | the next look at the cable. No meaning without one |
| `lost` | u64 | frames of the bus that were lost, for a note |

### Conditions

| | |
|---|---|
| C01 to C03 | those of the disk, for both queues |
| C04 | `poll` is not later than `every` from now |
| C05 | without a cable `up` is that there is a bus |

### What F needs in addition

The frames in the cable are the host's, and whether somebody is at its other end.

## 3. F

`rx`, `tx` are the queues 0 and 1. A frame has 12 bytes in front. `t` is the clock.

```text
Z01  reset : as V01. up := there is a bus, poll := 0
C01  the configuration : mac, then up. Others 0
S01  queue 0 is notified : nothing
S02  queue 1 is notified : one chain after the other, while it works and tx is ready
S03  its bytes, which must only be read, as many as fit into 12 + 1518. On a bus one more, so that too long stays too long
S04  not all there, a wrong chain, or below 12 bytes : V18
S05  the chain goes back with 0 bytes, then -> cable the bytes behind the 12, if somebody is there
S06  or -> bus the same, from t on. Its length is that of 24 + max(60, bytes) bytes at speed, rounded up
P01  tick without a cable : no next one
P02  t >= poll : poll := t + every, then P03, T01 or T02. The next tick is at poll
P03  up is not as the cable : it changes, generation += 1. With DRIVER_OK bits 1 := 1 and the line
T01  no DRIVER_OK : all frames of the cable are lost
T02  else while it works and rx is ready : V17. Without a chain or a frame it ends, and the frames wait
T03  the next frame of the cable : T04
T04  12 bytes, all 0 but byte 10 = 1, and the frame go into the chain, which must only be written. It goes back with their number
T05  no room for all of it, or a wrong chain : V18
B01  on a bus : it starts or stops to work -> the bus is told whether the card receives
B02  a frame of the bus : T04
B03  it does not work, rx is not ready or has no chain, or the frame is over 1518 : lost, with a note for the first
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | the configuration, the cable is plugged in and pulled | known at the next look, with an interrupt once the driver is there |
| F02 | sent in one and two pieces, and with nobody there | the chain comes back in any case |
| F03 | received | at the next look, with the 12 bytes |
| F04 | frames before the driver, without a queue, without room | lost, then they wait |
| F05, F06 | wrong chains, wrong queues | it needs a reset |
| F07 | a bus | the length on the line, a frame at once, one lost, the bus is told |
| F08 | a bus, wrong chains | the bus is told that nothing is received any more |
| F09, F10 | no cable, a slow clock | |

### Goes on the same

Each script and the random runs, restored after each step and at these moments. The test keeps the guest's memory and the cable.

| | |
|---|---|
| S01, S02 | frames wait in the cable, and chains to send for the notification |
| S03 | the cable has changed, the card has not looked yet |
| S04 | both interrupts |
| S05 | on a bus, the ring has gone round |
| S06 | it needs a reset |

### Nothing too much, and broken values

Without any one of the values of X but `lost`, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`VirtioNet`: X `link_up`, `next_poll`, `lost`, and what [virtio disk](virtio-block.md) says of the registers. `packet` is only used within a call.

### Existing bugs

N1 of the disk: a size written to a queue that is ready is not checked again here.

## 6. Decisions

The cable is outside, as that of the W5500. A save tells that it is there. A restore opens the port again and waits for a new client, as if the
cable had been pulled and plugged in. The driver is told with an interrupt. Frames that waited in the cable are lost. On a bus nothing is outside.
