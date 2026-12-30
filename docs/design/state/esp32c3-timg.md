# Timer group of the ESP32-C3 and ESP32-S3

Code: `src/models/esp32c3_timg.c`. Manual: "ESP32-C3 Technical Reference Manual" 1.4 (TRM), chapters 11 and 12; offsets, writable bits and reset values:
Espressif's `esp32c3.svd`. Tests: `tests/state/esp32c3_timg.c`, `tests/test_esp32c3_timg.c`.
For the ESP32-S3: its TRM 1.8, chapters 12 and 13, `esp32s3.svd`, `tests/state/esp32s3_timg.c` and `tests/test_esp32s3_parts.c`. The text describes the
ESP32-C3; [section 6](#6-the-esp32-s3) has what is different.

A timer of 54 bits, a watchdog with four stages, and a counter that measures the slow clock with the crystal. The chip has two groups.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x100 bytes or more |
| `irq?[2]` | `interrupts` | the lines of the timer and of the watchdog. A node without the property has none |
| `apb`, `xtal` | `athrill,clock-frequencies`, first two | clocks for timer and watchdog, in Hz |
| `slow[0..2]` | the same, the other three | what can be measured: slow clock, fast clock / 256, 32 kHz crystal. 0: not there |
| `boot` | `athrill,flash-boot-protection`, a flag | the watchdog runs after a reset, until the program stops it. Group 0 has it |
| `rate` | the target | clocks in a second |
| controller, causes | `athrill,reset-controller`, `athrill,reset-causes` | Optional pair. One phandle and two nonzero codes in CPU, core order |
| events | CPU | read, write, reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `conf` | bits 0xFFFFE600 | T0CONFIG: 9 crystal, 10 alarm on, 28:13 divider, 29 load at an alarm, 30 counts up, 31 runs |
| `val`, `at` | u54, u64 | the timer had the value `val` at the clock `at`. `at` has no meaning while it stands |
| `kept` | u54 | T0HI and T0LO |
| `alarm`, `load` | u54 | T0ALARMHI and LO, T0LOADHI and LO |
| `wconf` | bits 0xFFBFF000 | WDTCONFIG0: 14 boot protection, 21 crystal, stages 0 to 3 at 30:29, 28:27, 26:25, 24:23, 31 runs |
| `pre` | u16 | WDTCONFIG1 31:16 |
| `hold[4]` | u32 | WDTCONFIG2 to 5 |
| `key` | u32 | WDTWPROTECT |
| `stage`, `from` | u2, u64 | the stage of the watchdog, and the clock at which it began. `from` has no meaning while the watchdog stands |
| `waiting` | bool | A linked watchdog has requested a core reset and stands until it comes |
| `past` | u32 | counts of the stage before `from`, from before a pause |
| `cali` | bits 0xFFFF7000 | RTCCALICFG: 12 again and again, 14:13 which clock, 30:16 how many of its periods, 31 start |
| `limit` | bits 0xFFFFFFF8 | RTCCALICFG2 |
| `value` | u25 | RTCCALICFG1 31:7 |
| `ends`, `mode` | u64, 0..3 | the measurement: 0 none, 1 under way until `ends`, 2 over, 3 given up. `ends` has a meaning in 1 only |
| `ena`, `raw` | 2 bits | interrupts switched on, and seen: 0 timer, 1 watchdog |
| `clk` | bits 0xE0000000 | REGCLK: 29 the watchdog has its clock, 30 the timer |
| `date` | u28 | NTIMG_DATE |
| `irq` | 2 bits | the lines, as told last |

### Worked out

```text
n(t, since, f, d) = floor((t - since) * f / (d * rate))        counts since a clock, and at(k) the first clock at which it is k
d0     = conf 28:13, 0 counts as 65536, 1 as 2.   f0 = conf 9 ? xtal : apb
runs   = conf 31 and clk 30
now(t) = runs ? val +- n(t, at, f0, d0), + with conf 30 : val            modulo 2^54
due(t) = runs and conf 10 and ((conf 30 ? now - alarm : alarm - now) mod 2^54) < 2^53
dw     = pre, 0 counts as 65536.   fw = wconf 21 ? xtal : apb
wruns  = not waiting and (wconf 31 or (boot and wconf 14)) and clk 29
act(k) = wconf's two bits for stage k: 0 nothing, 1 interrupt, 2 CPU reset, 3 core reset. With boot and wconf 14, and not wconf 31, stage 0 has 3
c1     = floor(cali 30:16 * xtal / slow[cali 14:13])           for a clock that is there
```

### Conditions

| | |
|---|---|
| C01 | `irq` = `raw & ena` |
| C02 | `at` with `runs`, `from` with `wruns`, are not in the future |
| C03 | `waiting` requires a controller |

## 3. F

```text
Z01  reset : conf := 0x60002000, wconf := 0x4C000, pre := 1, hold := 0x18CBA80, 0x7FFFFFF, 0xFFFFF, 0xFFFFF, key := 0x50D83AA1, cali := 0x13000,
     limit := 0xFFFFFF98, clk := 0x60000000, date := 0x2006191, from := t, mode := 2, value := c1, all else 0. irq := 0 -> the lines that were high
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
Q01  read T0LO, T0HI : kept.  T0UPDATE : 0.  INT_RAW : raw.  INT_ST : raw & ena
Q02  read RTCCALICFG : cali, bit 15 is 1 in mode 2.  RTCCALICFG1 : value * 128, bit 0 is 1 in mode 2 with cali 12.  RTCCALICFG2 : limit, bit 0 is 1 in mode 3
Q03  read a register of X : its value.  Any other place : 0
W01  write T0CONFIG : if v has bit 12, or differs from conf in bits 31, 30, 28:13 or 9 : val := now(t), at := t. Then conf := v & 0xFFFFE600.
     Otherwise the divider goes on where it is, so an alarm that is switched on again and again does not drift
W02  write T0UPDATE : kept := now(t).  T0LOAD : val := load, at := t
W03  write T0ALARMLO, HI, T0LOADLO, HI : the half of alarm or load. HI has 22 bits
W04  write REGCLK : if bit 30 changes, val := now(t), at := t. The watchdog as in W05. clk := v & 0xE0000000
W05  write WDTCONFIG0, 1 : past := past + n(t, from, fw, dw) if wruns, from := t. Then the bits. If wruns was false and is true now, stage := 0, past := 0
W06  write WDTCONFIG2 to 5 : hold.  WDTFEED : stage := 0, past := 0, from := t
W07  W05 and W06 do nothing unless key = 0x50D83AA1.  write WDTWPROTECT : key := v
W08  write RTCCALICFG : cali := v & 0xFFFF7000. M01 if bit 31 went from 0 to 1. If bits 31 and 12 are 0, mode := 0. If bit 31 is 0 and bit 12 is 1, mode := 2, value := c1
W09  write RTCCALICFG2 : limit := v & 0xFFFFFFF8. In mode 1, or with cali 12, and c1 > limit 31:7 : mode := 3
W10  write INT_ENA : ena := v 1:0.  INT_CLR : raw := raw without the bits of v.  NTIMG_DATE : date.  Any other place : nothing
M01  a measurement : without the clock, or with c1 > limit 31:7, mode := 1, ends := t + limit 31:7 periods of the crystal, and value := 0;
     else mode := 1, ends := t + c1 periods of the crystal, value := c1
T01  after each write, and at each tick, due(t) : raw 0 := 1, conf 10 := 0. With conf 29 val := load and at := the clock at which it became due,
     which is t for an alarm that this write switched on or changed
T02  wruns, past + n(t, from, fw, dw) >= hold[stage] : act(stage): 1: raw 1 := 1. 2, 3: with controller, ask for the corresponding code.
     Stop at the first reset action, even on a late tick. After 2 the next stage begins at t, as a CPU reset does not reset the group. After 3 waiting := 1. A rejected code releases waiting. Without a controller ask for one system reset with reason 0 per update.
     from := the clock at which that was so, past := 0, stage := stage + 1, after 3 comes 0. Again, while it is so. hold 0 counts as 1
T03  mode 1, t >= ends : mode := 2, or 3 if value = 0
T04  irq := raw & ena -> each line that changed. After a write or reset end the batch. A linked reset request ends it through the controller, including at a tick
T05  the next tick : the first clock at which T01, T02 for a stage with an action, or T03 does something
```

A tick can come late, after a batch. Until it comes a read, and a snapshot, find the state of before.
`value` 0 stands for a measurement that will be given up; `c1` is never 0 with a clock below that of the crystal and at least one period.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register | the bits of X |
| F03 | the timer up and down, from both clocks, dividers 2, 80, 0 and 1, with its clock off, stopped and on again | the count |
| F04 | T0LO and HI without and with T0UPDATE | the old value, the new one |
| F05 | alarm ahead, now, passed by 2^53 - 1 and by 2^53, up and down | at its time; at once; at once; after going around |
| F06 | after an alarm: conf 10, a second one without switching on | 0, none |
| F07 | load at an alarm, 1000 periods, each switched on again late, in the middle of a count | no drift from the late tick |
| F08 | watchdog: key wrong, each action in each stage, nothing in a stage, fed, paused by its clock, hold 0 | F |
| F09 | watchdog after a reset with and without `boot`, bit 14 cleared | the machine is reset after hold[0]; never |
| F10 | measuring each of the three clocks, one that is not there, a limit that is too small | value and time; given up |
| F11 | again and again: the state after a reset, limit made 1, then a single measurement | valid; given up; valid |
| F12 | the lines | F |
| F13 | no lines, a target that cannot reset its machine | it works; the reset is told once in the log and nothing else happens |
| F14 | long stages, made short when 2^32 - 1 counts have gone by; no tick for 8 * 10^18 clocks; all with resets | one reset, at once |
| F15 | Linked group, two reset stages reached on one late tick, feed, restore, reset | First cause only. The next stage after a CPU reset, stopped until reset after a core reset |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: the timer up and down, standing, with an alarm on; each stage of the watchdog, paused or waiting for reset; a measurement
under way that will end well, and one that will not.

## 5. Comparison with the code

Snapshot version 2 adds `waiting`. Products of clocks and frequencies are worked out in parts, they do not fit into 64 bits.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | M01 | How far RTC_CALI_VALUE has counted when it is given up. F: 0 |
| O2 | Z01, W08 | When the first of the measurements that go on again and again is over. F: at once |
| O3 | W05 | Whether a watchdog that is switched on begins anew. F: yes |
| O4 | T02 | What the watchdog does after its CPU reset. F: it goes on with the next stage |

### Simplifications

- When a prescaler is changed, the part of a count that has gone by is lost. At an alarm with load, the part of a clock.
- WDT_CONF_UPDATE_EN is not needed: the configuration counts at once.
- A standalone group asks for a full reset for either action. A linked group uses the [RTC controller](esp32c3-rtc-cntl.md). Group 0 supplies 0B and 07, group 1 supplies 11 and 08. The reset lengths are storage only.
- `apb` does not follow the clock that the program chooses in the SYSTEM registers.

## 6. The ESP32-S3

Compatible and saved type `espressif,esp32s3-timg`. The differences:

- **Two timers.** The second one has the registers 0x24 to 0x44, in the order of 0x00 to 0x20, and its own `conf`, `val`, `at`, `kept`, `alarm` and `load`,
  saved after those of the first. W01 to W03 and T01 hold for each.
- **Interrupts:** 0 the first timer, 1 the second, 2 the watchdog; so `ena`, `raw` and `irq` have 3 bits and `interrupts` three lines.
- **The clocks are always there:** `runs` = `conf` 31, `wruns` without `clk` 29. REGCLK keeps bit 31 and is 0 after a reset. W04 is `clk := v & 0x80000000`.
- **T0CONFIG and T1CONFIG have no bit 12:** W01 looks at the other bits only.
- **The watchdog counts `apb` only:** WDTCONFIG0 has the bits 0xFF9FF000.
- `date` is 0x2003071 after a reset.

F16: both timers at once, up and down, from both clocks, each with its alarm; bit 12 written; the second one stopped, and loaded at an alarm.
S: both run with different counts, the second with an alarm on.
