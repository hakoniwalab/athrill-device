# System timer of the ESP32-C3 and ESP32-S3

Code: `src/models/esp32c3_systimer.c`. Manual: "ESP32-C3 Technical Reference Manual" 1.4 (TRM), chapter 10; offsets, writable bits and reset values:
Espressif's `esp32c3.svd`. Tests: `tests/state/esp32c3_systimer.c`, `tests/test_esp32c3_systimer.c`.
For the ESP32-S3: its TRM 1.8, chapter 11, `esp32s3.svd`, `tests/state/esp32s3_systimer.c` and `tests/test_esp32s3_parts.c`. The text describes the ESP32-C3;
[section 6](#6-the-esp32-s3) has what is different.

Two counters of 52 bits and three comparators, each with its interrupt.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x100 bytes or more |
| `irq?[3]` | `interrupts` | the lines of the comparators. A node without the property has none |
| `hz` | `clock-frequency` | counts in a second, 16 MHz on the chip |
| `rate` | the target | clocks in a second |
| events | CPU | read, write, reset, tick |

## 2. Hidden state X

`n` is a counter, 0 or 1; `x` a comparator, 0 to 2. Numbers of 52 bits: + and - are modulo 2^52.

| Name | Type | Meaning |
|---|---|---|
| `conf` | bits 0xFFC00001 | CONF. Bit 30 - n: counter n runs. Bit 24 - x: comparator x works |
| `load[n]` | u52 | UNITn_LOAD_HI and LO |
| `kept[n]` | u52 | UNITn_VALUE_HI and LO |
| `off[n]` | u52 | counter n runs: its value less `ticks`. It stands: its value |
| `target[x]` | u52 | TARGETx_HI and LO |
| `tconf[x]` | bits 0xC3FFFFFF | TARGETx_CONF. 25:0 period, 30 period mode, 31 the counter |
| `alarm[x]` | u52 | the count that comparator x waits for |
| `step[x]` | u26 | the period that counts now |
| `armed[x]` | bit | an alarm is still to come |
| `ena`, `raw` | 3 bits | interrupts switched on, and seen |
| `date` | u32 | DATE |
| `irq` | 3 bits | the lines, as told last |

### Worked out

```text
ticks(t)   = floor(t * hz / rate) mod 2^52
count(n,t) = conf[30 - n] ? off[n] + ticks(t) : off[n]
unit(x)    = tconf[x] 31
due(x,t)   = armed[x] and conf[24 - x] and count(unit(x),t) - alarm[x] < 2^51 - 1
```

### Conditions

| | |
|---|---|
| C01 | `irq` = `raw & ena` |
| C02 | an armed comparator in period mode has `step` > 0 |

## 3. F

```text
Z01  reset : conf := 0x46000000, date := 0x2006171, all else 0, irq := 0 -> the lines that were high. Counter 0 begins at 0
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
Q01  read UNITn_OP : bit 29, always. VALUE_HI and LO : kept.  INT_RAW : raw.  INT_ST : raw & ena.  A register of X : its value
Q02  read COMPx_LOAD, UNITn_LOAD, INT_CLR and any other place : 0
W01  write CONF : for a counter that stops off := count(n,t), for one that starts off := off - ticks(t). conf := v & 0xFFC00001.
     For a comparator that begins to work B01
W02  write UNITn_OP with bit 30 : kept[n] := count(n,t)
W03  write UNITn_LOAD_HI, LO, TARGETx_HI, LO : the half of load or target. HI has 20 bits
W04  write UNITn_LOAD with bit 0 : count(n) becomes load[n]
W05  write TARGETx_CONF : tconf. If bit 30 went from 0 to 1 : B01. From 1 to 0 : alarm[x] := target[x], armed[x] := 0
W06  write COMPx_LOAD with bit 0 : step[x] := tconf[x] 25:0. alarm[x] := target[x], armed[x] := 1. In period mode B01
W07  write INT_ENA : ena := v 2:0.  INT_RAW, INT_CLR : raw := raw without the bits of v.  DATE : date := v
W08  write any other place : nothing
B01  comparator x begins, in period mode only : alarm[x] := count(unit(x),t) + step[x], armed[x] := step[x] > 0
T01  after each write, and at each tick : for x = 0, 1, 2 with due(x,t) : raw[x] := 1. In target mode armed[x] := 0.
     In period mode alarm[x] := alarm[x] + step[x] * (floor((count - alarm[x]) / step[x]) + 1)
T02  irq := raw & ena -> each line that changed. After a write and a reset, not at a tick: -> the end of the batch
T03  the next tick : the first clock t' > t at which due(x,t') of some x becomes true, for those whose counter runs
```

A tick can come late, after a batch: T01 then counts the periods that went by as one alarm. Until it comes a read, and a snapshot, find the state of before.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register | the bits of X |
| F03 | counter 0 read after 1 us, 1 s and 1 day; at rates 160 MHz, 100 MHz, 1 MHz and 3 Hz | floor(t * hz / rate) |
| F04 | a counter stopped, started, loaded while it runs and while it stands | goes on from there |
| F05 | target ahead, now, just passed, 2^51 - 2 and 2^51 - 1 passed | at that clock; at once; at once; at once; after the counter went around |
| F06 | target reached, interrupt cleared | not again until COMPx_LOAD |
| F07 | period 1, 160000, 2^26 - 1; cleared each time and late | every period from the start, without drift |
| F08 | period 0 | nothing |
| F09 | the period changed without COMPx_LOAD, then with it | the old one, then the new one |
| F10 | the order of FreeRTOS: period, load, mode, work, interrupt; and with work first | the first alarm one period after the last of load, mode and work |
| F11 | counter 1 chosen, counter 0 standing | only counter 1 counts |
| F12 | counter loaded past an alarm in period mode | one alarm, the next one a period on the grid |
| F13 | interrupts off, on with `raw` 1, cleared by INT_RAW and by INT_CLR | the lines |
| F14 | no lines | it works |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: a counter that stands, one alarm to come and one passed, a period under way, `raw` with `ena` 0.

## 5. Comparison with the code

X as in 2. `t * hz` does not fit into 64 bits after some hours: the product is worked out in parts.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | B01 | The TRM calls the count at the start t1, not which write sets it. F: the last of load, mode and work |
| O2 | T01 | In period mode with a counter that went back. F: the alarm stays where it was |
| O3 | W05 | What a comparator does after period mode was left. F: nothing until COMPx_LOAD |

### Simplifications

- The counters run on in the clock's average, not 1/3 and 1/2 of the crystal in turn.
- VALUE_VALID is always 1. Loading and latching take no time.
- The CPU is never stalled, so the stall bits are only kept. So is CLK_EN.

## 6. The ESP32-S3

Compatible and saved type `espressif,esp32s3-systimer`. X and F are the same, but

```text
Z01  date := 0x2012251
Q01  read REAL_TARGETx_LO and HI, 0x74 + 8 * x and 0x78 + 8 * x : alarm[x]. Here the low half comes first
```

F15: `alarm` in target mode, before and after COMPx_LOAD, and in period mode after each alarm.
