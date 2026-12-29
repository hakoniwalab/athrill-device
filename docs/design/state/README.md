# State specifications

Status: the form is decided; the parts are added group by group. No model was changed.

A state specification says what a part does next, as formulas. What has to be saved to go on with a simulation later
follows from them: it is what stands on the right side and is not given from elsewhere.

```text
next X, outputs = F(X, P, T)
```

| | Meaning | Who has it after a restore |
|---|---|---|
| **X** | the hidden state: the smallest set of values without which the next step is not decided | the snapshot |
| **P** | parameters: settings of the board, and what comes in: register accesses, lines, bytes | the normal start gives the settings; the other parts, restored too, give the same inputs |
| **T** | the clock of the event | the machine's clock |

| Specification | Part | Why it is hard |
|---|---|---|
| [16550 UART](uart-16550.md) | `uart_16550.c`, `am1808_uart.c` | small, with time, queues, latches and lines |
| [SD memory card](sd-card.md) | `sdcard_card.c`, `sdcard.c` | its contents are state too, and larger than all the rest |
| [SD host of the BCM2711](bcm2711-emmc2.md) | `bcm2711_emmc2.c`, `protocol_sd.c` | transfers that wait halfway; no time |
| [Timer64P of the AM1808](am1808-timer.md) | `am1808_timer.c` | time that is counted by division, and a watchdog |
| [ADS7957](ads7957.md) | `ads7957.c` | an SPI device whose commands act one or two frames later |
| [Channel and SPI frame](channel.md) | `channel.c`, `protocol_spi.c` | shared: a part that owns one saves it among its own values |
| [SPI bus](spi-bus.md) | `spi_bus.c` | shared by the SPI controllers: which chip gets a byte |
| [SPI controller of the AM1808](am1808-spi.md) | `am1808_spi.c` | a word under way, one behind it, and DMA that answers within the call |
| [Interrupt controller of the AM1808](aintc.md) | `aintc.c` | nesting levels and held numbers; no time |
| [Lines and ticks of a board](runtime.md) | `athrill_device.c` | the order within one clock, levels of lines, ticks to come |
| [EV3 robot side](ev3-body.md) | `ev3_body.c`, `ev3_motors.c`, `ev3_runtime.c` | a part with a world of its own, which may be steps ahead of the board |
| [PRU subsystem of the AM1808](am1808-pruss.md) | `am1808_pruss.c`, `pru_core.c`, `pru_decode.c` | two processors in a part, the order within one clock, a wait that is skipped |
| [EDMA3](am1808-edma.md) | `am1808_edma.c` | work that a write starts and that ends within the call |
| [MMC/SD host](am1808-mmc.md) | `am1808_mmc.c` | two paths with their own time, a FIFO and settings taken at the start |
| [eHRPWM](am1808-ehrpwm.md) | `am1808_ehrpwm.c`, `am1808_pwm.c` | an output whose past is still asked for |
| [eCAP](am1808-ecap.md) | `am1808_ecap.c`, `am1808_pwm.c` | the same, with one channel |
| [ST7586S](st7586s.md) | `st7586s.c`, `screen_input.c` | a display with a viewer, whose session ends with a restore |
| [GPIO of the AM1808](am1808-gpio.md) | `am1808_gpio.c`, `athrill_device.c` | levels from outside, which a line keeps |
| [GPIO keys](gpio-keys.md) | `gpio_keys.c` | keys that several viewers press |
| [Start-up registers of the AM1808](am1808-control.md) | `am1808_control.c`, `am1808_pwm.c` | many registers with little behind them |
| [Register block](register-block.md) | `register_block.c` | registers that only keep what is written |
| [PWM beeper](pwm-beeper.md) | `pwm_beeper.c` | a sound file that is being written |
| [McASP of the AM1808](am1808-mcasp.md) | `am1808_mcasp.c` | bits in time, with edges between two processors |
| [EV3 ports](ev3-ports.md) | `ev3_ports.c`, `ev3_config.c` | no state of its own: levels and voltages from the settings |
| [EV3 UART sensors](ev3-uart-sensor.md) | `ev3_uart_sensor.c` | a talk of many steps, with values that a script changes |
| [DMA of the STM32](stm32-dma.md) | `stm32_dma.c`, `protocol_dma.c`, `channel.c` | settings taken at the start, and requests that are served within a call |
| [DMAMUX of the STM32H7](stm32-dmamux.md) | `stm32_dmamux.c` | it passes on only changes, so it has to know what it said last |
| [SDMMC of the STM32](stm32-sdmmc.md) | `stm32_sdmmc.c`, `stm32h7_sdmmc.c`, `protocol_sd.c` | two hosts in one part, and data on the way to the card |

## Four levels

Nothing is written twice. A level refers to the lines of the one above it.

| Level | What it has | Its X |
|---|---|---|
| 1. Communication | SPI, I2C, UART, SD, DMA, channel | the byte under way, when it ends |
| 2. Type | what similar parts have in common: SPI controllers, timers, IMUs, ... | queues, due times |
| 3. Part | only what differs from its type; a part without a type has all of F | what the differences need |
| 4. Connection | the runtime of a board, and the bus between boards: order within one clock, lines, ticks to come | due ticks and levels of lines |

A value under way belongs to level 1 only where the code of the part uses the shared code for it. The AM1808's UART times its
characters itself, so they are X of its type.

## How to read a formula

- One block for each event: a register access, a due time, a change of a line. Each line has a number, and tests refer
  to it.
- `x := v` is the next value. What is not named stays as it is. Lines of a block apply from top to bottom.
- `-> name(value)` is an output. A receiver may access the part at once, as a DMA controller does. So the order of the lines
  counts, and the state before an output is complete. An interrupt line is only noted by the interrupt controller: nobody
  accesses a part from `-> irq`.
- F is applied at each clock that is due. The runtime does this, and a snapshot is taken only after it.
- `[a, b]` is a sequence, oldest first, `|q|` its length. A ring buffer's read position is not part of the
  specification.
- A name in *Worked out* is a function of X and P. It is never saved.

## What every specification has

1. P, X with types and ranges, the conditions between the values, and what is worked out.
2. F.
3. Test specifications.
4. The comparison with the code. Each member of the model's structs is one of:
   **X**, **P**, **worked out** (not saved), **missing in F** (F was corrected; it says where),
   or **not in the specification**.
5. The findings, in the three lists below.
6. Decisions: what was considered, what was decided and why, and the issue that follows it.

**F says what is right, not what the code does.** It comes from the manual and from this project's documents. The [SD card](sd-card.md)
is the only exception: there the code is the specification. Where the code differs, F is not bent:

| List | When | What follows |
|---|---|---|
| Existing bugs | a source says clearly something else than the code | the code is corrected. Its test fails until then |
| Open | the source is missing, not clear, or against what chips are known to do | F has what the code does, marked. A better source or a chip decides |
| Simplifications | less than the real part, on purpose | they are part of the specification. What nobody has ever written down is confirmed or becomes a bug |

Every existing bug and every open point has an issue, and the specification names it. The issue is where the work is followed. The
reason for F stays here, also after the issue is closed. A decision looks at what runs: a system that boots, or a chip,
counts more than one sentence of a manual. Bugs are corrected on their own, not together with saving and restoring.

Behaviour that is only in the code belongs into one of the three. A state is saved as the code has it, bugs included: a restored
machine has to go on as the one that was saved. So a part is complete for the behaviour of today's model, not for that of the manual, and its
open issues are named beside it. If a correction needs further values, they are added to X, the version of the part's saved state goes up,
and a file with the older version is refused. The decisions of the specification list these values.

The conditions of X stay in the specification even if a restore does not look at them. The test checks them on everything that is
saved, so that a mistake when saving shows.

## Tests that every part has

`A` is a model that runs through a scenario. `S` is a moment of it.

| Test | Method | Passes when |
|---|---|---|
| **1. As F says** | Give X, P and the event. The expected values come from the formula and the cited manual, not from the code | next X and the outputs are equal |
| **2. Goes on the same** | At `S` put X of `A` into a new `B`, made and reset as at a normal start. No output is allowed meanwhile. Give both the same further events | after each event the outputs, their order and clocks, the register values and X are equal |
| **3. Nothing too much** | As 2, but leave one member of X at its reset value | the comparison fails at the moment named for the member, or the restore is refused. If neither happens, the member is not state, or a moment is missing |
| **4. Survives broken values** | Change one to three of the saved values, restore, and give further events. With the address and undefined behaviour sanitizers | the restore refuses, or the part goes on without an access outside its arrays, an endless loop or a crash. With each check of the state function switched off alone, there is such harm |

A damaged file is refused as a whole, by its checksum. A mistake when saving is found by test 2 and the conditions. So a part refuses only
what would do harm. A check without harm goes, or the test's table says why it stays.

Test 2 runs at every step of the scenario. The moments listed in each specification have to be among them.

One tool runs them for all parts: `tests/state/part_check.c`. A part gives F, its events, the moments and the conditions as tables,
and `tests/state/uart_16550.c` is an example. The members of X come from the model's own state function. The tool also runs random events. A
part is complete when

1. every line of F was applied,
2. every moment was met,
3. every member of X, when left out, made a difference or was refused,
4. broken values did no harm, and each check of the state function was needed for it (`tests/state/state_checks.py`).

An existing bug has a switch with the number of its issue. The formula then takes the code's way, and the tool tells when the bug no
longer shows. `tests/state/check_lines.py` compares the numbers of the lines in the document and in the test.

## A proposal for the YAML files

`docs/spec/` is generated from `spec/` by `tools/spec_doc.py`. These samples are written by hand, so they stand here until
the form is decided. Then:

- `spec/state/<part>.yaml` has one part each. `spec/models/` stays as it is: it describes a class of devices in abstract terms
  for a firmware, while X belongs to one implementation with its queues and latches.
- `tools/spec_doc.py` gets one more function and writes `docs/spec/state-<part>.md`, with the layout of these samples.
- F is a literal block. It is for people and for the author of the tests. No tool interprets it.

```yaml
part: uart-16550
prefix: ADV-16550            # line D03 is ADV-16550-D03, a test ADV-16550-S01
sources: [SPRUH82C 31.2 and 31.3]
parameters:
  - {name: uart_hz, from: clock-frequency, meaning: input clock of the baud generator}
state:
  - {name: tx_due, type: u64, range: "0, or not before now", meaning: when the shifter is empty, member: Uart16550.tx_due}
  - {name: rx, type: "bytes, at most 16", meaning: received and not read, member: [Uart16550.rx.bytes, Uart16550.rx.count]}
conditions:
  - {id: C02, rule: "tx_due != 0 => tx_on"}
worked_out:
  - {name: irq, rule: "id(X) != NONE", member: Uart16550.irq_level}
events:
  - name: The clock reaches T
    f: |
      D01  while tx_due != 0 and tx_due <= T:
      D02      t := tx_due;  tx_due := 0
tests:
  - {id: S01, kind: continue, covers: [D01, D02], moment: ..., expect: ...}
drop:
  - {state: tx_due, moment: S01, differs: the character arrives at another clock}
code:
  - {member: Uart16550.irq, class: parameter, note: made by connect}
```

A check can then compare without understanding F:

| Check | Fails when |
|---|---|
| lines and tests | a line of F has no test, or a test names a line that does not exist |
| X and `drop` | a member of X has no test 3 |
| `code` and the compiler's list of members | a member of a struct is in no class |
| `state` and the members the model saves | the two sets differ |
| `worked_out` and the list of members not saved | a reason differs |

The last three can use the list that the snapshot work makes from the compiler, so a member is described once.
