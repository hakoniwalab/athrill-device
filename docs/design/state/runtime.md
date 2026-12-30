# The runtime of a board

Code: `src/athrill_device.c` and `src/bus_ports.c`. It makes the parts of a board from the device tree, and at run time it passes on
what they tell each other. This is level 4 of the [README](README.md).

Sources: `docs/device-tree-design.md`, `docs/device-bus.md`, `docs/design/tick-skip.md`. There is no manual. Numbers below have the prefix
`ADV-RUNTIME-`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| models, `order`, `tick_order` | device tree | the parts, and in which order they are reset and ticked |
| lines | device tree | each line that a part names in a `gpios` property or gets with `gpio_resolve` |
| subscribers of l | parts | who hears of a line that is driven from outside the controller, in the order of registration |
| watches | parts | (line, who) that hear of an output of the controller, in the order of registration |
| follower of l | the STM32H7's interrupt controller | hears of a change of an output, as its pins sense outputs too. At most one for a line |
| ports | device tree | connections to the buses between machines |
| `skip` | host | ticks that by a part's promise do nothing are left out. Without it `promise`, `until` and `asked` do not exist |
| events | parts, machine | drive, publish, read, ask for a tick, tick, reset |
| `frame` | bus module | the next frame or notice of a port up to a clock |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `line[l]` | bit | the level of line l, whoever gave it last |
| `outside[l]` | bit | the level that l was driven to last |
| `told[w]` | bit | the level that watch w was told last |
| `busy[p]` | clock | buses without a common time: the line of port p carries a character until then |
| `promise[n]` | none, until, always | what part n said of its next ticks: they never do anything, they do nothing until a clock, they may do something |
| `until[n]` | clock | with `until`: that clock, or never |
| `asked[n]` | bit | with `until`: the part wants its next tick all the same |

`told[w]` is not always the level of its line: a line can also be driven, and a reset clears only `told`.

No condition: every value is possible.

### Worked out, never saved

```text
interval   = the least of the parts' next events and of the ports' next frames
can_skip   = all parts can skip
the quiet time and the list of active parts are found again at the next tick
```

## 3. F

```text
D: drive(l, v)
D01  line[l] = v and outside[l] = v : nothing
D02  line[l] := v, outside[l] := v;  -> each subscriber of l (v)

P: publish(l1..ln, v1..vn), for each i from 1
P01  line[li] := vi;  if it changed and li has a follower -> follower (vi)
P02  for each watch w of li, told[w] != vi : told[w] := vi;  -> w (vi)

Q: read(l)
Q01  -> line[l].  An unknown line is refused

Z: reset at T
Z01  told := 0.  line and outside stay: whoever drives it says when it changes
Z02  -> reset to each port;  then to each part in order.  One that fails ends it
Z03  promise := always, asked := 0 of each part that was reset

K: part n asks for a tick
K01  asked[n] := 1, and of each part that reads a wave of n

T: tick at T
T01  for each port p in order, while T >= busy[p] and a frame or notice is there :
T02      a frame without a time : busy[p] := T + its length in clocks, rounded up
T03      -> received, or the notice, to the part of p
T04  for each part n in tick_order :
T05      skip and (promise[n] = none, or promise[n] = until, asked[n] = 0, T < until[n]) : left out, its event is at until[n]
T07      else asked[n] := 0;  -> tick.  One that fails ends it.  promise[n], until[n] := what it says.  Parts that read its waves ask (K01)
T06  -> interval and can_skip.  A frame that waits : not before busy[p], at least 1
```

A receiver may drive or publish again at once. The change made first stands before anybody hears of it.

T05 changes nothing that a program sees. But a part that is left out keeps the clock of its last tick, and saves it. Ticked once more after a
restore, it would save another one than the board that went on. So what the parts promised is part of X.

## 4. Test specifications

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | D01, D02, Q01 | drive high twice, low, with two subscribers | each hears high and low once, the first one first |
| F02 | P01, P02 | two lines, three watches, two of them on one line. The same levels twice | a watch hears each change once, in the order of lines, then of registration |
| F03 | D02, P02 | publish high, drive low, publish high | the watch hears one high only |
| F04 | Z01, Z02, P02 | publish high, reset, publish high | the watch hears high again. The line is high in between |
| F05 | T01-T04, T06 | two frames without a time wait on a port | the second comes when the first has ended. The interval says when |
| F06 | T04-T07, K01 | parts with an event, with none, and one that is busy | the least interval, no skip |
| F08 | D01, D02, P01 | publish high, drive high twice, publish low, drive high, publish low, reset, drive low | each hears high once, once more after the publish, and low |
| F07 | Q01, Z02, Z03, T04, T07 | an unknown line; a part that fails | refused; an error, and later parts are not called |

### 2. Goes on the same

| Test | Moment | What has to follow |
|---|---|---|
| S01 | a line driven high | the same level is not told again |
| S02 | a watch was told high, the line is low | publish high is not told, low is |
| S03 | after a reset, the line still high | publish high is told |
| S04 | a character is on the line of a port, the next waits | it comes when the line is free |
| S06 | an output is high, outside is low | high from outside is told |
| S05 | a part has reported a due time far ahead, with skipping on | the part is left out until then, and its event comes at that clock |

### 3. Nothing too much

| Left out | At | What differs |
|---|---|---|
| `line` | S01 | told again, and read as low |
| `outside` | S06 | told once too often, or not at all |
| `told` | S02 | told again |
| `busy` | S04 | the next character comes at once |
| `promise`, `until` | S05 | the part is ticked, and its last clock is a later one |
| `asked` | a part that asked, before its tick | it is left out, and its event comes late |

### 4. Survives broken values

Levels are bits. `busy` and `until` only delay, and an unknown `promise` counts as always. Nothing has to be refused. A file with another number
of values does not fit and is refused by the host.

## 5. Comparison with the code

| Member | Class | |
|---|---|---|
| `RuntimeGpioLine.level` | X | `line` |
| `RuntimeGpioLine.outside` | X | `outside` |
| `RuntimeGpioLine.pulls` | P | whether the controller tells a low drive from a pull-down: the RP1's |
| `RuntimeGpioLine.follower`, `follower_instance` | P | made by `connect` |
| `GpioWatch.level` | X | `told` |
| `BusPort.line_busy_until` | X | `busy` |
| `BusPort.frame_start` | not state | set only while a frame is given |
| `NodeRecord.tick_contract`, `tick_due`, `tick_requested` | X | `promise`, `until`, `asked` |
| `tick_quiet`, `tick_quiet_due` | worked out | no part has to be ticked until then: found again at the next tick |
| `tick_active`, `tick_active_count`, `tick_active_valid` | worked out | made at the next tick |
| `gpio_line_cache` | worked out | where a line was found last |
| `NodeRecord.dma_tuples` | worked out | read from the device tree when first used |
| all others | P | made from the device tree and by `connect` |

The bus module saves what waits on a bus. The levels of interrupt lines belong to the interrupt controller.

### Checked by running

`tests/state/runtime.c`: a board of three parts and two ports, F01 to F08 and six other scripts with their expected values, and 12 random runs of
80 events. Built with and without skipping, and with it switched off by the host.

| Test | Result |
|---|---|
| 1. next X, calls, values read | equal in all |
| 2. saved and put into a new board | equal in all. S01 to S05 were all met |
| 3. one member left out | each of the 12 values makes runs differ, `busy` and `until` in the fewest: 2 of 25 |
| 4. broken values | 400, all accepted: no harm |

The follower of P01 is not part of this test, as only the STM32H7's interrupt controller has one. `tests/test_stm32_pins.c` checks it there.

### Open

| | Code | Question |
|---|---|---|
| O1 | `athrill_device_reset` | `line` stays at a reset. If a part that drove a line high does not say low at its own reset, a reader sees the old level. Is any such part on a board? |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| what the parts promised | save it, tick all parts once more after a restore, or tick all before a save | save it. One tick more changes no result but the clocks that the parts save, so two snapshots of the same moment would differ. A tick before a save would touch the run |
| names and numbers of lines | save and compare them, or not | not. The host compares the device tree, and the same tree gives the same lines |
| O1 | see there | as the code does |

For a line with `pulls`, D01 also passes on a low drive of a line that is low: it can
take the place of a pull-down. The controller ([RP1 GPIO](rp1-gpio.md) or [ESP32-C3 and ESP32-S3 GPIO](esp32-gpio.md)) keeps that difference
in its own state. The others are not told, as the EXTI of the STM32 would take it for an edge.

A line changes only together with F. The open points are in hakoniwalab/athrill-device#293.
