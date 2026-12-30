# RTC controller of the ESP32-C3 and ESP32-S3

Code in `src/models/esp32c3_rtc_cntl.c`. Sources are the ESP32-C3 Technical
Reference Manual 1.4, table 6.1-1, sections 9.3.2–3, chapter 9 registers and
section 12.2.2, with offsets, masks and defaults from `esp32c3.svd`.
Tests in `tests/state/esp32c3_rtc_cntl.c` and `tests/test_esp32c3_rtc_cntl.c`.
For the ESP32-S3: its TRM 1.8, chapters 7, 10 and 13, `esp32s3.svd`, `tests/state/esp32s3_rtc_cntl.c`
and `tests/test_esp32s3_parts.c`. The text describes the ESP32-C3. [Section 6](#6-the-esp32-s3) has what is different.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base, size` | `reg` | At least 0x200 bytes |
| `clocks[3]` | `athrill,clock-frequencies` | RC slow, 32 kHz, divided RC fast in Hz. Zero means absent |
| `line` | `interrupts` | Optional, one source for all enabled events |
| `rate` | target | Positive clocks per second |
| events | CPU, target, other devices | Read, write, tick, reset, request a cause |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `reg[128]` | u32 words | Stored SVD fields, including two 48-bit samples, cause, RAW and ENA. Unused words are zero |
| `val, at` | u48, u64 | Counter at target clock `at` |
| `phase` | 0 to rate − 1 | Fraction of a slow tick in units of 1/rate |
| `alarm` | bool | Main timer alarm armed |
| `stage, past` | 0..3, u64 | RWDT stage and elapsed slow ticks in it |
| `pending` | cause or 0 | Core, system or chip reset awaiting the runtime |
| `irq` | bool | Last interrupt level |
| `sleep_warned` | bool | Sleep diagnostic already issued |

The snapshot uses version 1. The static register table lists each retained
word's reset value and mask. A second table locates CLK_CONF, the watchdog,
ENA aliases and the second sample. The target and resource links are P.
The missing-hook diagnostic may repeat after a restore.

### Worked out

```text
level   CPU     0B 0C 0D 11
        core    03 05 07 08 09 14 15 16 17
        system  0F 10 12 13
        chip    01
hz      clocks[CLK_CONF 31:30], zero for selector 3
elapsed floor(((t - at) * hz + phase) / rate)
dist    (SLP_TIMER1 15:0 : SLP_TIMER0 - val) mod 2^48
runs    WDTCONFIG0 bit 31 or bit 12
hold(k) WDTCONFIG[k+1] times 2 for k = 0, otherwise the register value. Zero counts as one
act(k)  WDTCONFIG0 bits 30:28, 27:25, 24:22, 21:19 for k = 0..3
        0 off, 1 interrupt, 2 CPU, 3 core, 4 system. CPU needs bit 11. Bit 12 forces action 4 in stage 0
```

### Conditions

| | |
|---|---|
| C01 | `at` is at most the machine clock, `val` and `phase` in range |
| C02 | `irq` equals whether RAW and ENA have a common set bit |
| C03 | The cause is known. A pending cause has level core or higher |
| C04 | `past < hold(stage)`. A stopped watchdog has zero stage and past |
| C05 | An armed alarm has positive distance |

Restore checks masks, ranges and the relations within X. The machine clock
is external to the part, so the test checks the clock bound separately.

## 3. F

```text
Z01  reset : use pending, or 01 if empty. Chip starts val and phase at 0, at := t.
     For other levels advance the timer through t. Chip and system restore the SVD image,
     disarm the alarm and start stage 0 with past := 0. Boot protection is on.
Z02  core reset : retain RTC registers and watchdog position. For every reset record the cause,
     clear pending, apply T04 and end the batch.
A01  an unaligned, non-word or out-of-window access : return -1
Q01  read : ST = RAW & ENA. Read stored words, zero elsewhere. Report a stable read when supported.
R01  request : unknown code returns -1. Otherwise end the batch. A pending reset of equal or
     greater level wins. In the absence of the target hook log once and queue nothing.
R02  CPU : record the cause immediately and request_cpu_reset(cause) if available
R03  core, system or chip : remember the cause and request_system_reset(cause) if available
W01  OPTIONS0 : retain the writable fields. Bit 31 asks for 03, otherwise bit 5 asks for 0C.
     Reset strobes read zero. APP fields have no effect on the CPU.
W02  SLP_TIMER1 : set high threshold bits and arm from bit 16. A match on writing either half fires at once.
W03  TIME_UPDATE : keep bits 29:27. Bit 31 copies sample 0 to sample 1 and takes val as sample 0.
W04  WDTCONFIG0..4 and WDTFEED : require key 50D83AA1. A feed or a change of running state
     sets stage and past to zero. Shortening a hold to past or less makes it due now.
W05  ENA replaces, W1TS sets, W1TC clears. CLR removes selected RAW bits.
W06  other writes : replace writable fields only. First SLEEP_EN logs once.
T01  tick or before a write : if armed and elapsed >= dist, set RAW bit 10 and disarm.
     val := (val + elapsed) mod 2^48, phase := ((t - at) * hz + phase) mod rate, at := t
T02  while running and without pending reset, add elapsed to past. Each completed stage
     consumes its hold and advances to the next modulo four. Action 1 sets RAW bit 3.
T03  first reset action asks for 0D, 09 or 10. Stop processing the late tick at that stage.
     Start the next stage at zero. While a reset is pending the watchdog waits.
T04  irq := (RAW & ENA) != 0. Tell the line on changes. A write ends the batch and requests
     a tick. Apply the alarm and watchdog tests again after a write with zero elapsed.
T05  next event : first alarm or active stage. For k more ticks the delay is
     ceil((k * rate - phase) / hz). No event for an absent clock or an unreachable deadline.
```

## 4. Tests

| | Case | Expected |
|---|---|---|
| F01–03 | Every word, masks, access sizes, software resets | Defaults, stored bits, read and batch hooks |
| F04–05 | Both orders of competing requests, every cause, successive resets | First strongest cause, correct callback and retention |
| F06–07 | Two samples, fractional clock changes, missing clocks, wrap and alarm | Continuous time, single interrupt and correct aliases |
| F08 | Five actions in each of four stages | Correct deadline, output and cause |
| F09–10 | Wrong key, feed, clock switch, boot twice, late tick and shortened holds | Correct stage and first reset |
| F11 | No line | Status remains readable |

The state test restores at each scripted step, including an armed alarm, a
fractional tick and a pending reset. It compares the formula, model and
restored model, omits each live field in turn and tries broken values.
The runtime tests also cover absent hooks, malformed links and both timer groups.

## 5. Comparison with the code

The clock conversion divides products in parts. Complete watchdog laps
without a reset can be skipped after the first lap sets the interrupt bit.
The register image includes fixed zero slots for unused addresses.

### Open

| | Choice |
|---|---|
| O1 | An absent or reserved source pauses both counters. A switch preserves fractional progress. Only the selector changes the frequency. |
| O2 | An alarm uses forward modular distance, including across wrap. Writing the high half replaces the arm bit. Equality fires immediately. |
| O3 | Zero hold takes one tick. The stage 0 shift uses eFuse delay selector zero. Reserved actions are off. Any unlocked feed write counts, following section 12.2.2.1. |
| O4 | Boot protection overrides the programmed stage 0 action until bit 12 clears. A late reset discards excess ticks. A pending reset pauses RWDT. A shortened hold during that wait leaves at most hold minus one elapsed ticks. |
| O5 | CPU requests finish at the target call. A pending stronger request suppresses a weaker one. The CPU cause is visible even with a missing hook. Simultaneous software strobes select core. Cause 0F uses system scope. |
| O6 | A backwards target clock rebases the counter. The timer and watchdog share the slow tick phase. Updates precede writes. |
| O7 | A missing target hook logs once per instance. Register-only fields use SVD masks, with zero for unspecified defaults and unused addresses. |

### Simplifications

The super watchdog never expires. Its key and configuration are storage.
Brown-out, sleep, 32 kHz watchdog, power and stall controls are registers
only. The three automatic time triggers are stored. Only the software
trigger takes samples. Reset widths and secondary reset flags have no
modelled effects.

## 6. The ESP32-S3

Compatible and saved type `espressif,esp32s3-rtc-cntl`. The differences:

- **Other places:** CLK_CONF 0x74, WDTCONFIG0 to 4 from 0x98, WDTFEED 0xAC, WDTWPROTECT 0xB0, the second sample
  0xEC and 0xF0, ENA_W1TS 0x138, ENA_W1TC 0x13C. The table of reset values and masks is `s3_registers`, from the SVD.
- **The watchdog is open after a reset:** the SVD gives WDTWPROTECT the key as its reset value.
- **Two causes:** RESET_STATE 5:0 for core 0 and 11:6 for core 1. A core, system or chip reset puts its cause into both,
  a CPU reset (R02) only into that of the core. C03 holds for both.
- **Core 1 and the stalls** (TRM 10, registers OPTIONS0 and SW_CPU_STALL), with the hooks of ABI 1.41. Without a hook a reset
  logs once and a stall is only kept:

```text
held(0) = OPTIONS0 3:2 = 2 and SW_CPU_STALL 31:26 = 21h        held(1) = OPTIONS0 1:0 = 2 and SW_CPU_STALL 25:20 = 21h
R04  reset of core 1 with cause c : end the batch. Without a pending reset record c in RESET_STATE 11:6 and
     request_core_reset(1, c)
W01  OPTIONS0 bit 4 : R04(0C), after what bits 31 and 5 ask for
T02  action 2 is there with WDTCONFIG0 bit 11 or 10. T03 : bit 11 asks for 0D, bit 10 for R04(0D)
O01  after a write and after a reset : for each core whose held changed, set_core_stall(core, held)
     after a restore : for both cores
```

Tests F12 (reset of core 1, both, with a pending reset, by the watchdog) and F13 (each half of the code, both cores, resets).

| | Choice |
|---|---|
| O8 | A stall and the registers behind it outlive a core reset, as other RTC registers do. A stronger reset clears them |
| O9 | A core that is reset while it is stalled stands before its first instruction. SYSTEM stalls core 1 too, see [Control of core 1](esp32s3-core1.md): the core runs when neither holds it |
| O10 | One write with bits 4 and 5 resets both cores. A pending reset of core level or more suppresses that of core 1 |
