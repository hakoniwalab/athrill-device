# State specifications

Status: saving and restoring works for the EV3 board (`lego-ev3`), Pixhawk 4 and Pixhawk 6C, and for the
Raspberry Pi Zero 2 W without USB, Bluetooth, Wi-Fi and virtio, and for the buses between machines. The form of the saved files may still change.
How to save, and the interface for a model: [Saving and restoring a device model](../snapshot.md).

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

## The parts

New here? Read this page up to *How to read a formula*, then [the UART](uart-16550.md): a small part that has everything.

### The board, and what parts share

| Specification | Part | Why it is hard |
|---|---|---|
| [Lines and ticks of a board](runtime.md) | `athrill_device.c` | the order within one clock, levels of lines, ticks to come |
| [Buses between machines](device-bus.md) | `device_bus.cpp` | frames on the line, answers still to come, and what a machine told after the bus worked last |
| [Channel and SPI frame](channel.md) | `channel.c`, `protocol_spi.c` | shared: a part that owns one saves it among its own values |
| [SPI bus](spi-bus.md) | `spi_bus.c` | shared by the SPI controllers: which chip gets a byte |
| [16550 UART](uart-16550.md) | `uart_16550.c`, `am1808_uart.c`, `bcm7271_uart.c` | time, queues, latches and lines on the AM1808 and BCM2712 |
| [SD memory card](sd-card.md) | `sdcard_card.c`, `sdcard.c` | its contents are state too, and larger than all the rest |

### Processor chip of the EV3 (AM1808)

| Specification | Part | Why it is hard |
|---|---|---|
| [Interrupt controller of the AM1808](aintc.md) | `aintc.c` | nesting levels and held numbers; no time |
| [Start-up registers of the AM1808](am1808-control.md) | `am1808_control.c`, `am1808_pwm.c` | many registers with little behind them |
| [Register block](register-block.md) | `register_block.c` | registers that only keep what is written |
| [Timer64P of the AM1808](am1808-timer.md) | `am1808_timer.c` | time that is counted by division, and a watchdog |
| [EDMA3](am1808-edma.md) | `am1808_edma.c` | work that a write starts and that ends within the call |
| [GPIO of the AM1808](am1808-gpio.md) | `am1808_gpio.c`, `athrill_device.c` | levels from outside, which a line keeps |
| [SPI controller of the AM1808](am1808-spi.md) | `am1808_spi.c` | a word under way, one behind it, and DMA that answers within the call |
| [MMC/SD host](am1808-mmc.md) | `am1808_mmc.c` | two paths with their own time, a FIFO and settings taken at the start |
| [PRU subsystem of the AM1808](am1808-pruss.md) | `am1808_pruss.c`, `pru_core.c`, `pru_decode.c` | two processors in a part, the order within one clock, a wait that is skipped |
| [McASP of the AM1808](am1808-mcasp.md) | `am1808_mcasp.c` | bits in time, with edges between two processors |
| [eHRPWM](am1808-ehrpwm.md) | `am1808_ehrpwm.c`, `am1808_pwm.c` | an output whose past is still asked for |
| [eCAP](am1808-ecap.md) | `am1808_ecap.c`, `am1808_pwm.c` | the same, with one channel |

### What the EV3 has around it

| Specification | Part | Why it is hard |
|---|---|---|
| [ST7586S](st7586s.md) | `st7586s.c`, `screen_input.c` | a display with a viewer, whose session ends with a restore |
| [GPIO keys](gpio-keys.md) | `gpio_keys.c` | keys that several viewers press |
| [PWM beeper](pwm-beeper.md) | `pwm_beeper.c` | a sound file that is being written |
| [ADS7957](ads7957.md) | `ads7957.c` | an SPI device whose commands act one or two frames later |
| [EV3 ports](ev3-ports.md) | `ev3_ports.c`, `ev3_config.c` | no state of its own: levels and voltages from the settings |
| [EV3 UART sensors](ev3-uart-sensor.md) | `ev3_uart_sensor.c` | a talk of many steps, with values that a script changes |
| [EV3 robot side](ev3-body.md) | `ev3_body.c`, `ev3_motors.c`, `ev3_runtime.c` | a part with a world of its own, which may be steps ahead of the board |

### Processor chips of the flight controllers (STM32F7, STM32H7)

| Specification | Part | Why it is hard |
|---|---|---|
| [Independent watchdog](stm32-iwdg.md) | `stm32_iwdg.c` | small: a clock that is only state while the watchdog counts |
| [GPIO port](stm32-gpio.md) | `stm32_gpio.c` | small: the registers, and what comes from outside for each pin, also while the pin drives |
| [External interrupts](stm32-exti.md) | `stm32_exti.c` | small: the registers. Whether an interrupt is high is worked out |
| [System configuration](stm32-syscfg.md) | `stm32_exti.c` | small: 256 words, four of them shared with the external interrupts |
| [ADC](stm32-adc.md) | `stm32_adc.c` | small: the registers and three messages. A conversion ends in the write that starts it |
| [I2C](stm32-i2c.md) | `stm32_i2c.c`, `protocol_i2c.c` | which chip is being spoken to, how many bytes are left, and bytes kept for chips that take whole messages |
| [SPI, F7](stm32-spi.md) | `stm32_spi.c` | what has been received and not read. A frame ends in the write that starts it |
| [SPI, H7](stm32h7-spi.md) | `stm32h7_spi.c` | the same, and how many frames of a transfer are left |
| [TIM](stm32-tim.md) | `stm32_tim.c` | the counter at the clock it was last worked out, the values that count now beside those that wait, and a DMA burst under way |
| [UART](stm32-uart.md) | `stm32_uart.c` | when the character on the line has left, the one behind it, received bytes that wait, and how far an input file has been read |
| [DMA](stm32-dma.md) | `stm32_dma.c`, `protocol_dma.c`, `channel.c` | settings taken at the start, and requests that are served within a call |
| [DMAMUX](stm32-dmamux.md) | `stm32_dmamux.c` | it passes on only changes, so it has to know what it said last |
| [SDMMC](stm32-sdmmc.md) | `stm32_sdmmc.c`, `stm32h7_sdmmc.c`, `protocol_sd.c` | two hosts in one part, and data on the way to the card |
| [FDCAN](stm32-fdcan.md) | `stm32_fdcan.c`, `stm32_fdcan_filter.c`, `can_frame.c` | frames that wait, are booked on a bus or on their way, and what the bus answers later |

### What the flight controllers have around it

| Specification | Part | Why it is hard |
|---|---|---|
| [IST8310](ist8310.md) | `ist8310.c`, `mount_rotation.c` | small: registers. A magnetometer that measures once for each command |
| [Bosch BMI088](bosch-bmi088.md) | `bosch_bmi088_accel.c`, `bosch_bmi088_gyro.c`, `athrill_imu_impl.h` | two chips: registers, the samples in the FIFO, the transaction, and the filter |
| [Bosch BMP388](bosch-bmp388.md) | `bosch_bmp388.c` | small: registers, and a measurement that runs |
| [MS5611](ms5611.md) | `ms5611.c` | small: a barometer whose words depend on the temperature it measured before |
| [FM25V02](fm25v02.md) | `fm25v02.c` | small: an F-RAM. All of its contents are saved |
| [24LC64](eeprom-24lc64.md) | `eeprom_24lc64.c` | small: an EEPROM with a page that waits for the stop |
| [Bench sensor](bench-sensor.md) | `bench_sensor.c` | small: a still vehicle on a bench. Only the seed of its noise is state |
| [Motor output](pwm-actuator.md) | `pwm_actuator.c` | small: pulses to commands. It tells only what changed |
| [u-blox M8](ublox-m8.md) | `ublox_m8.c` | small: a GNSS receiver. Half a message, and what it sends by itself |
| [DShot ESC](dshot-esc.md) | `dshot_esc.c` | small: up to eight motors. Half a frame, and the charge |
| [IMU filter](imu-filter.md) | `imu_filter.c` | small: the filters in the three IMUs, worked out only when somebody reads |
| [ICM-20689](icm20689.md) | `icm20689.c` | medium: an IMU with a FIFO. The frames are not there before they are read |
| [ICM-42688-P, IIM-42652](icm42688p.md) | `icm42688p.c` | medium: the same with five banks, two stages of filters and frames of two sizes |
| [INA228](ina228.md) | `ina228.c`, `battery_source.c` | small: a power monitor. It measures by itself, but only when somebody looks |
| [ICM-45686](icm45686.md) | `icm45686.c` | medium: an IMU whose frames of 20 bytes are made when somebody looks |
| [BMI055](bmi055.md) | `bmi055.c` | medium: two chips, each with a FIFO of whole frames |

### Raspberry Pi Zero 2 W

The SD card, the console, GPIO, I2C, SPI, PWM and the mini UART, and two chips on SPI for CAN and Ethernet. With USB, Bluetooth, Wi-Fi or virtio on
it, the board cannot be saved yet.

| Specification | Part | Why it is hard |
|---|---|---|
| [PL011 UART](pl011-uart.md) | `pl011_uart.c` | two queues and a timeout, and four kinds of other ends: a chip, a terminal, a file, a bus |
| [GPIO](bcm2835-gpio.md) | `bcm2835_gpio.c` | what comes from outside, also under a pin that drives |
| [DMA](bcm2835-dma.md) | `bcm2835_dma.c`, `protocol_dma.c` | a chain of blocks that waits for a request in the middle |
| [SDHOST](bcm2835-sdhost.md) | `bcm2835_sdhost.c`, `protocol_sd.c` | the data of a transfer that is only half done |
| [Mailbox and firmware](bcm2835-mailbox.md) | `bcm2835_mailbox.c`, `screen_input.c` | many small settings that the firmware remembers |
| [Power management](bcm2835-pm.md) | `bcm2835_pm.c` | small: a watchdog and registers |
| [PWM](bcm2835-pwm.md) | `bcm2835_pwm.c`, `mark_space.c` | edges between two clocks, which must not drift |
| [I2C](bcm2835-i2c.md) | `bcm2835_i2c.c` | a STOP that waits, and the chip under way |
| [SPI](bcm2835-spi.md) | `bcm2835_spi.c`, `spi_bus.c` | two FIFOs, one waits for the other, and a DMA that answers within a request |
| [NXP LPUART](nxp-lpuart.md) | `nxp_lpuart.c` | two queues, a character on the line, idle detection and DMA requests |
| [NXP i.MX eDMA](nxp-imx-edma.md) | `nxp_imx_edma.c` | 32 transfer descriptors, a request multiplexer, and 17 interrupt lines |
| [NXP i.MX ADC](nxp-imx-adc.md) | `nxp_imx_adc.c` | a conversion or a calibration that runs, and its result |
| [NXP FlexIO](nxp-flexio.md) | `nxp_flexio.c` | the word of each transmitter on its way out, and the pulse that the word before left open |
| [NXP FlexCAN](nxp-flexcan.md) | `nxp_flexcan.c` | the frame that is at the bus or on the line, the locked mailbox and the frame that waits for it |
| [NXP LPI2C](nxp-lpi2c.md) | `nxp_lpi2c.c` | what is on the wires and until when, commands that wait, and one DMA request for both directions |
| [NXP USDHC](nxp-usdhc.md) | `nxp_usdhc.c` | a transfer that waits in the middle of a block, for the processor or for the command that ends it |
| [NXP LPSPI](nxp-lpspi.md) | `nxp_lpspi.c`, `spi_bus.c` | two FIFOs of words and commands, one waits for the other, and DMA requests that are answered within the call |
| [NXP i.MX GPT](nxp-imx-gpt.md) | `nxp_imx_gpt.c` | a free-running 32-bit counter, three compares and a rollover interrupt |
| [NXP i.MX QTimer](nxp-imx-qtimer.md) | `nxp_imx_qtimer.c` | four 16-bit counters with alternating compares, reload and PWM samples |
| [NXP i.MX GPIO](nxp-imx-gpio.md) | `nxp_imx_gpio.c` | 32 pins, a latch, sampled inputs, detection modes and pending interrupts |
| [mini UART](bcm2835-aux.md) | `bcm2835_aux.c` | two queues, and a terminal that is asked for its keys |
| [CAN MCP2515](mcp2515.md) | `mcp2515.c` | a chip on SPI: a frame that is with the bus, and an instruction half read |
| [USB of the BCM2835](bcm2835-usb.md) | `bcm2835_usb.c`, `usb_input.c` | a request half done by a keyboard, and reports that wait |
| [SDHCI of the BCM2835](bcm2835-sdhci.md) | `bcm2835_sdhci.c`, `protocol_sd.c` | a transfer half done, and a wait for an answer |
| [Wi-Fi chip](sdio-card.md) | `sdio_card.c`, `brcm_*.c`, `sdpcm.c`, `bcdc.c`, `virtual_ap.c` | a transfer, a scan, a connection. One with a cable ends |
| [Bluetooth chip](bcm-bt.md) | `bcm_bt.c`, `bcm_bt_patch.c`, `h4.c`, `hci*.c`, `le_*.c` | BCM43430A1 and BCM4345C0, packets on a UART and a connection between two machines |
| [virtio disk](virtio-block.md) | `virtio_block.c`, `virtio_mmio.c` | queues in the guest's memory, and an image that is only read |
| [virtio network card](virtio-net.md) | `virtio_net.c`, `virtio_mmio.c` | the same queues, with a cable of the host or a bus |
| [Ethernet W5500](w5500.md) | `w5500.c` | a chip on SPI with two buffers, and a cable of the host |

### ESP32-C3 and ESP32-S3

| Specification | Part | Why it is hard |
|---|---|---|
| [UART](esp32c3-uart.md) | `esp32c3_uart.c` | two queues, a character on the line and a receive timeout |
| [SPI flash](esp32c3-flash.md) | `esp32c3_flash.c`, `spi_nor.c` | the chip contents and the table that maps them into target memory |
| [SHA](esp32c3-sha.md) | `esp32c3_sha.c`, `sha256.c` | the message block and the hash between blocks |
| [System timer](esp32c3-systimer.md) | `esp32c3_systimer.c` | two counters and three comparators with exact deadlines |
| [System registers](esp32c3-system.md) | `esp32c3_system.c` | CPU clock selection and the last effective rate |
| [RTC controller](esp32c3-rtc-cntl.md) | `esp32c3_rtc_cntl.c` | reset causes, clock changes, an alarm and the RTC watchdog |
| [Timer group](esp32c3-timg.md) | `esp32c3_timg.c` | a 54-bit timer, a four-stage watchdog and a clock measurement |
| [Interrupt controller](esp32c3-intmtx.md) | `esp32c3_intmtx.c` | shared inputs, latched rises and priority selection |
| [GPIO](esp32-gpio.md) | `esp32_gpio.c` | the matrix, outside drives, interrupt latches and strapping levels until the first access |
| [SPI](esp32-spi.md) | `esp32_spi.c`, `spi_bus.c` | one deadline for a transaction, with a clock gate, a frame held open and DMA in both directions |
| [GDMA](esp32-gdma.md) | `esp32_gdma.c` | descriptors in memory, partially moved buffers and timed copies |
| [ADC](esp32-adc.md) | `esp32_adc.c` | two conversions with separate deadlines and voltages sampled at completion |
| [LEDC](esp32-ledc.md) | `esp32_ledc.c` | four fractional timers, channel settings that wait for an overflow and fades |
| [I2C](esp32-i2c.md) | `esp32_i2c.c` | a command list, two RAMs and a transfer that can wait for the clock or hold the bus across END |
| [Bluetooth LE](esp32-vhci.md) | `esp32_vhci.c`, `bt_radio.c`, `h4.c`, `hci*.c`, `le_*.c` | H4 packets over registers, with a radio bus or alone |
| [Wi-Fi](esp32-wifi.md) | `esp32_wifi.c`, `wifi_ap.c`, `virtual_ap.c` | an access point with its queue. A restore cuts a cable of the host. Every line says how it is known |
| [Echo host](echo-host.md) | `echo_host.c` | TCP connections of a computer behind the access point |

### ESP32-S3

Its UARTs, system timer, timer groups, flash, RTC controller and SHA accelerator are in the specifications of the ESP32-C3, each with a section on the differences.

| Specification | Part | Why it is hard |
|---|---|---|
| [Interrupt matrix](esp32s3-intmtx.md) | `esp32s3_intmtx.c` | 99 sources, a table for each of two cores |
| [Control of core 1](esp32s3-core1.md) | `esp32s3_core1.c` | reset, clock and stall make three states of a core |

### Raspberry Pi 4

What it has beside the parts of the Zero 2 W. Its interrupt controller and its timers belong to the cores, in the target's repository.

| Specification | Part | Why it is hard |
|---|---|---|
| [SD host of the BCM2711](bcm2711-emmc2.md) | `bcm2711_emmc2.c`, `protocol_sd.c` | transfers that wait halfway, for the program or for the next address; no time |
| [A/D converter MCP3204](mcp3204.md) | `mcp3204.c` | small: a command that lies across bytes |
| [Pulse counter of the Raspberry Pi Mouse](raspimouse-pulse-counter.md) | `raspimouse_pulse_counter.c` | small: a register's number that waits for its value |
| [Light sensors of the Raspberry Pi Mouse](raspimouse-light-sensors.md) | `raspimouse_light_sensors.c` | small: four LEDs |

### Raspberry Pi 5

| Specification | Part | Why it is hard |
|---|---|---|
| [GPIO of the BCM2712](brcmstb-gpio.md) | `brcmstb_gpio.c` | a latch and an external level for each pin, with gaps between banks |
| [PCIe and SATA calibration of the BCM2712](brcmstb-rescal.md) | `brcmstb_reset.c` | START and CTRL, with immediate completion |
| [Reset lines of the BCM2712](brcmstb-reset.md) | `brcmstb_reset.c` | asserted lines in each bank |
| [PCIe of the BCM2712](bcm2712-pcie.md) | `bcm2712_pcie.c` | bridge configuration, windows and link |
| [RP1](rp1.md) | `rp1.c`, `pci_config.c` | configuration, MSI-X and RAM |
| [RP1 GPIO](rp1-gpio.md) | `rp1_gpio.c` | alternate signals, outside drives, pulls and latched edges |
| [RP1 PWM](rp1-pwm.md) | `rp1_pwm.c`, `mark_space.c` | staged controls and four independent periods |
| [DesignWare SPI](dw-ssi.md) | `dw_ssi.c`, `spi_bus.c` | two frame FIFOs, a clock gated by SER and BAUDR, and GPIO chip selects |
| [DesignWare AXI DMA](dw-axi-dmac.md) | `dw_axi_dmac.c` | linked blocks, partial items and requests that change during a move |
| [DesignWare I2C](dw-i2c.md) | `dw_i2c.c` | two FIFOs, a command waiting for room and a repeated START |
| [MSI controller of the BCM2712](bcm2712-mip.md) | `bcm2712_mip.c` | pending messages, masks and the choice of edge or level |
| [SD host of the BCM2712](bcm2711-emmc2.md) | `bcm2711_emmc2.c`, `protocol_sd.c` | transfers that wait halfway and 128 configuration words |
| [Ethernet MAC Cadence GEM, with a PHY](cadence-gem.md) | `cadence_gem.c`, `ethernet_phy.c` | rings in the guest's memory, and a frame that waits for room in them |
| [USB host controller xHCI, also inside a DWC3](xhci.md) | `xhci.c`, `dwc3.c`, `usb_input.c` | command and transfer rings, events waiting for room, and interrupt endpoints with separate deadlines |
| [USB serial adapter](usb-acm.md) | `usb_acm.c` | a control transfer, characters booked on a bus and an empty packet that may still be due |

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
   **X**, **P**, **worked out** (not saved) or **not state**.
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
