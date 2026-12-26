# Design: ticking only the models that need it (tick skip)

Status: experiment. Off by default: a build option and a run-time option are both needed.

## Why

Today `athrill_device_tick()` ticks every model of the board each time the target calls it. The target calls it:

- after every batch of instructions;
- after a device register access, which ends the batch.

Measured on the Pixhawk 4 board (39 ticked models), Athrill STM32 with its JIT:

| Firmware | Share of the emulation thread in device ticks |
|---|---|
| PX4 fmu-v5 bench | about 15% |
| ArduCopter (run-full) | about 32% |

Of the ArduCopter share, the loop over the models alone is about 12%. These are host-time shares from `sample`.

Most of these ticks do nothing:

- **The batches are short.** The target ticks about every 620 clocks on average. The models report their next event about 51,000 clocks ahead on average. Most batches end at a register access, not at a device event.
- **Many models never need a tick.** The 11 GPIO ports' tick returns "no event" and does nothing else.
- **A timer or UART tick before its next event changes nothing observable.** Its registers are computed from the clock when they are read.

## What changes

### 1. The model declares how its tick behaves (ABI 1.19)

`AthrillDeviceTickResult` gains a field:

```c
uint32 contract;   /* ATHRILL_DEVICE_TICK_EVERY (0, preset by the runtime), _NONE or _DEADLINE */
```

It is reported in every tick's result, not in `AthrillDeviceModelOps`. The reason is ABI compatibility:

- The ABI check accepts a model table only if its `struct_size` is at least the runtime's size. A new field in the model table would refuse every model built against an older header.
- The tick result is the runtime's own structure. The runtime presets `EVERY`, so a model that does not know the field keeps today's behaviour.

| Value | Meaning | The runtime |
|---|---|---|
| `ATHRILL_DEVICE_TICK_EVERY` (0) | As today: the tick may do something at any time. | Ticks it every time, as today. |
| `ATHRILL_DEVICE_TICK_NONE` | The tick never does anything. The model also reports no event and is never busy. | Does not tick it again until a reset. |
| `ATHRILL_DEVICE_TICK_DEADLINE` | Before the time of the event it last reported, a tick does nothing observable, unless the model asked for a tick since (see 2). | Ticks it when that time has come or after it asked; otherwise skips it, and still reports the remaining interval to the target. |

Rules:

- A model that reports `can_skip = FALSE`, or `NONE` together with an event, is treated as `EVERY`.
- After `athrill_device_reset()`, every model is `EVERY` again until its next tick reports otherwise.

### 2. A `DEADLINE` model asks for a tick when something changes it (ABI 1.19)

`AthrillDeviceResourceOps` gains `request_tick(context)`.

- A `DEADLINE` model calls it from every entry that can change when its next event is, or what its tick would do. For example: a register write, a byte arriving from its bus, a GPIO edge, a DMA request, a value set from outside.
- The runtime then ticks the model at the next `athrill_device_tick()`.
- Adopting `DEADLINE` is a review of all of the model's entries. A model that cannot be reviewed stays `EVERY`.

### 3. Where it is switched on

| Level | Switch | Effect when absent |
|---|---|---|
| Build | `ATHRILL_DEVICE_TICK_SKIP` (CMake option `ATHRILL_DEVICE_ENABLE_TICK_SKIP`, OFF) | The runtime code is today's code. The contract field and `request_tick` exist, but the runtime never reads them; `request_tick` does nothing. |
| Run | the host value `DEVICE_CONFIG_DEVICE_TICK_SKIP` = `1` (`ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE`), which the target passes in `AthrillDeviceBuildOptions.host_values` from its configuration | Every model is ticked, as today. |

### 4. A model that reads another model's state is ticked with it

A model that reads a timer's PWM output through `resource_get_pwm()` becomes that timer's dependent. Whenever the timer is really ticked, or asks for a tick, the runtime asks for a tick of its dependents too. A dependent later in the tick order is then ticked in the same `athrill_device_tick()`; one earlier, at the next one.

An STM32 timer in one-pulse mode (`CR1_OPM`) stays `EVERY`: its counter stops by itself at an update, which a PWM reader sees, but which is an event only with its interrupt enabled.

The update of a timer changes its PWM in a second way: a preloaded register (`CCRx` with `OCxPE`, `ARR` with `ARPE`, `PSC`) reaches its shadow there, without an interrupt. While a preload register waits for its update, the timer reports that update as its next event. The runtime then ticks the timer at the update, and its PWM dependents with it.

This was found after step 4 was merged. PX4 on the Pixhawk 6C, flying the in-process Hakoniwa aircraft, writes its motor duties to preloaded `CCRx`. With tick skip, the actuator map kept the old duty until the next register write. The first actuator sample after arming then differed from the reference, at 50.012 virtual s. The earlier verification did not see it, because no output it compared depends on the PWM.

The tick order and the `DEVICE_TICK` start-up lines do not change. Skipping a model does not change the order in which the others are ticked.

## Order of adoption

| Step | Models | Contract | Why first |
|---|---|---|---|
| 1 | GPIO ports, other models whose tick is empty | `NONE` | Nothing to review: the tick has no body. |
| 2 | STM32 timers | `DEADLINE` | 8 nodes. Counter state is already computed from the clock on read. |
| 3 | STM32 UARTs without a TCP link | `DEADLINE` | 7 nodes. A UART linked over TCP polls the host on every tick, so it stays `EVERY`. |
| 4 | PWM actuator map | `DEADLINE`, no event of its own | It only samples its timers' PWM outputs. The runtime ticks it whenever one of those timers was ticked or asked for a tick (see 4). |

Each step is a separate commit, measured and verified on its own.

## How it is verified

**The same results.** Each workload is run with the option on and off. The run's output must be byte-identical, and so must the executed instruction count and the final state.

| Workload | Output compared |
|---|---|
| PX4 fmu-v5 bench | console |
| PX4 SIH | its recorded run |
| ArduCopter run-full, idle executed and spin-halt | MAVLink bytes |
| Zephyr samples on the NUCLEO boards | console |
| athrill-device's own tests | the tests, run with the build option on and off |

**Per-model tests.** For every `DEADLINE` model, a test drives it through its entries and compares two schedules. One ticks every time; the other ticks only as the runtime would. The registers read back, the interrupts raised and the reported intervals must match. These tests are a candidate task for Codex.

**Speed.** The measurement is the same as for the JIT. For ArduCopter: the RTF over virtual 20 to 80 s. For PX4: the 12e9-clock bench.

## What does not change

- The model ABI for models that do nothing new: the new field is in the runtime's tick result, which old models never write.
- Targets that do not pass the run-time option.
- The default build.

## Measured

### Step 1 (GPIO ports `NONE`)

Athrill STM32 with its JIT, the same binary, the option off and on.

| Workload | Off | On | Output |
|---|---|---|---|
| PX4 fmu-v5 bench, 12e9 clocks | 19.90–20.13 s | 19.56–19.71 s | console and final state identical |
| ArduCopter run-full, 80 virtual s | 41.12 s | 40.57 s | MAVLink bytes, steps, final PC identical |

### Steps 2 and 3 (STM32 timers and UARTs `DEADLINE`)

Each model reports `DEADLINE` only when skipping its tick provably changes nothing.

**STM32 timer**
- Reports `DEADLINE` when no interrupt line is high.
- A high line must be ticked: it is pended again once its handler is no longer active, which the CPU decides.
- Asks for a tick on every register write.

**STM32 UART**
- Reports `DEADLINE` when:
  - it is not linked over TCP (that link is polled every tick);
  - no interrupt line is high;
  - nothing is being sent: the end of a frame writes the console or file and moves the DMA requests at a time that is reported as an event only when its interrupt is enabled.
- Asks for a tick on every register access and on input from its chip or the debugger.
  The target requests a tick via `athrill_device_console_arrived` after stamping new terminal input.

Athrill STM32 with its JIT, the same binary, the option off and on:

| Workload | Off | On | Output |
|---|---|---|---|
| PX4 fmu-v5 bench, 12e9 clocks | 20.38 s | 18.55–18.62 s | console and final state identical |
| ArduCopter run-full, spin-halt, 20 / 80 virtual s | 9.74 / 41.27 s (RTF 1.90) | 8.76 / 37.18 s (RTF 2.11) | MAVLink bytes, steps, final PC identical |
| ArduCopter run-full, idle loop executed, 40 virtual s | 22.40 s | 19.52 s | MAVLink bytes, steps, final PC identical |

athrill-device ctest: 661/661 with the build option ON and OFF.

### Further verification

Option off vs on, Athrill STM32 + JIT.

**PX4 SIH scenario** (take-off, hover, land; 16e9 clocks)
- The console, the steps (2,904,097,144), the F-RAM and the SD card image with its ULog are identical.
- They are also identical to the run without the JIT and to the published reference: F-RAM `86dab857...`, SD `84cbe953...`.

**Zephyr on NUCLEO-F767ZI and NUCLEO-H743ZI**
- hello_world, synchronization, philosophers: console, steps and final PC identical.
- philosophers ran 56.5 → 48.5 s on the F767ZI and 135.2 → 123.2 s on the H743ZI.

**Tests** (`tests/test_tick_skip.c`, written by Codex)
- **`tick-skip-directed`:** a runtime with an STM32 TIM2, USART1 and GPIOA, driven with and without skipping. After every step it compares MMIO reads, the IRQ log with times, every tick's interval and `can_skip`, the console and file bytes, and the DMA requests.
- **`tick-skip-random`:** 1,024 scripts, seed `0x91f3d4c2a7865b0d`.
- **`tick-skip-contract`:** a test model checks the runtime's rules.
- **`tick-skip-pwm`:** a timer with a preloaded PWM channel and its actuator map, on a board of their own. New duties are written between updates, and the actuator trace is compared after every tick. It fails when the timer does not report the update of a pending preload.
- These six mutations each make a test fail:
  - the timer reports `DEADLINE` with a line high;
  - the timer does not ask for a tick on a write;
  - the UART reports `DEADLINE` while sending;
  - the UART does not ask for a tick on an RDR read;
  - the runtime does not report a skipped model's remaining interval;
  - the runtime clears the request after the tick instead of before.
- ctest passes 664/664 with the build option ON and OFF.

### Step 4 (PWM actuator map) and the whole result

Athrill STM32 on one Mac, nothing else running, 2 runs each (the spread was at most 2.3%). The same binary in three configurations: (1) no JIT, no tick skip; (2) JIT; (3) JIT and tick skip. Real-time factor (virtual time / host time):

| Workload | Virtual time | (1) | (2) | (3) | Output in all three |
|---|---|---|---|---|---|
| PX4 fmu-v5 bench | 55.6 s | 1.80 | 2.87 | 3.19 | console and final state identical |
| PX4 SIH scenario | 74.1 s | 1.96 | 3.32 | 3.52 | F-RAM, SD image and steps identical (the published reference) |
| ArduCopter run-full, spin-halt | 80 s | 1.28 | 1.95 | 2.30 | MAVLink bytes and steps identical |
| ArduCopter run-full, idle loop executed | 80 s | 1.19 | 1.75 | 2.15 | MAVLink bytes and steps identical |
| Zephyr philosophers, NUCLEO-F767ZI | 30 s | 0.51 | 0.52 | 0.63 | console and steps identical |

Tick skip alone, (2) to (3), is 11% for the PX4 bench and 18 to 23% for ArduCopter. With step 4, ArduCopter spin-halt gains 15% from tick skip, against 10% after step 3.

athrill-device ctest: 664/664 with the build option ON and OFF.

### Step 5 (the rest of the Pixhawk 4 board, and quiet rounds)

A count over 24 virtual seconds of PX4 flying with its sensors showed 8.9 million rounds. Twelve models reported no contract, so each was called in every round: 114 million calls.

These models now report a contract:

| Model | Contract | Asks for a tick |
|---|---|---|
| MS5611, IST8310 | `NONE` | – |
| ICM-20689, BMI055 | `DEADLINE`: the next data-ready pulse | on a register write from the SPI bus |
| u-blox M8 | `DEADLINE`: the next measurement | after a UBX message, which may change a rate |
| STM32 IWDG | `DEADLINE`: the underflow | on a register write |
| STM32 I2C | `DEADLINE` without an event while no enabled flag is set; `EVERY` while one is | on every register access |
| STM32F7 SDMMC | `DEADLINE`: the end of the transfer, while no enabled flag is set; `EVERY` while one is | on every register access |
| Hakoniwa sensor device | `DEADLINE`: the time of the sample it holds; `EVERY` while it waits for one | – |

The STM32H7 SDMMC and the chips of the other boards report nothing yet and stay `EVERY`.

**Quiet rounds.** When every model reported a contract in a round and none asked for a tick since, the runtime keeps the earliest of their times. Until then a round returns at once, with the remaining interval, instead of passing over each model.

The same flight then made 8.4 million calls. In 18% of the rounds nothing was looked at. Most of the others had a UART that was sending, which is still `EVERY`.

**Test** (`tests/test_tick_skip_board.c`, `tick-skip-board`): the whole Pixhawk 4 board, twice, one ticking everything and one skipping. Both get the same 48 random scripts of 400 steps through the registers of the SPI, I2C, SDMMC, USART, IWDG, GPIO and EXTI blocks. Values read, interrupts with their times and every tick's result must be the same. Ten mutations (a model that does not ask, a high line reported as `DEADLINE`, a quiet round kept after a request or with an `EVERY` model) each make it fail. The Hakoniwa sensor device is not on that board: the flights below cover it.
