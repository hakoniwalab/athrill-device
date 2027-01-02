# Adding a board from a Devicetree

Athrill uses a compiled Devicetree blob (DTB) to describe device instances,
addresses, and wiring. The DTB contains structure and static configuration;
the C models selected by each node's `compatible` property contain behaviour.
The graph is validated and built once at startup, so Devicetree is not parsed
in the instruction loop.

Every board is built only from its DTB; no target builds a board in C code.
The STM32 target runs Pixhawk 4 (`boards/pixhawk4/`), Pixhawk 6C
(`boards/pixhawk6c/`), NUCLEO-F767ZI (`boards/nucleo-f767zi/`) and
NUCLEO-H743ZI (`boards/nucleo-h743zi/`), and the RISC-V target runs Erbium
(`boards/erbium/`). Every peripheral of those boards is an athrill-device
model; the targets keep only the CPU's architectural devices (section 4).

The STM32 boards share Athrill's per-family facts (start-up read rules of the
register blocks, the NVIC line count) in `boards/stm32-athrill/stm32f7-athrill.dtsi`
and `stm32h7-athrill.dtsi`. The NUCLEO boards include Zephyr's own board DTS
unchanged, so a Zephyr application built for that board runs on the board
Athrill builds from the same description; peripherals without a model are
switched off in the Athrill layer (see each board README).

This guide uses Pixhawk 6C as the running example. Its files in
`boards/pixhawk6c/` are the result of the steps below and can be compared
with a new board at each step.

## 1. Choose and record the SoC source

Prefer an existing public SoC DTSI over creating one. For STM32F765 and
STM32H743, use Zephyr's `stm32f765Xi.dtsi` and `stm32h743Xi.dtsi`. Pin the
Zephyr revision rather than following a branch; the existing boards use
`f3fc249035296b87c75fa808b3abf78829fe9378`.

Zephyr's DTSI files, bindings, and Devicetree headers are Apache-2.0. An
external checkout is only a build input, but the board README must still name
the revision and licence. If any Zephyr file is copied or modified in this
repository, retain its copyright, Apache-2.0 notice, and attribution.

Create `boards/pixhawk6c/README.md`, `boards/pixhawk6c/pixhawk6c.dts`, and,
after compilation, `boards/pixhawk6c/pixhawk6c.dtb`. Start the DTS with an MIT
SPDX line, a comment naming the included Zephyr DTSI and revision, and the
public board-definition files used for wiring facts. Include the H743 DTSI as
`st/h7/stm32h743Xi.dtsi`.

If there is no usable public DTSI, write the smallest SoC DTSI that describes
the devices required by the board. Keep register behaviour and bit-field
definitions in C models, not in Devicetree.

When an SVD is the only usable source:

1. Use the silicon vendor's official SVD and verify its redistribution terms.
   For STM32, the SVDs in the official Open-CMSIS-Pack device-family packs are
   Apache-2.0; pin the pack and file versions and retain their notices.
2. Generate only structural facts such as peripheral instances, `reg` ranges,
   interrupt numbers, and reset values needed by a model. Review the generated
   DTSI against the reference manual.
3. Keep the SVD's copyright and Apache-2.0 notice with bundled SVD-derived
   data. Do not use an STM32 SVD from a collection whose licence restricts it
   to ST tools.
4. Treat the generator as an MIT project tool. A generated DTSI does not make
   register behaviour data-driven; the C model remains the implementation.

## 2. Write the board layer

The SoC DTSI owns on-chip instances: buses, peripheral MMIO ranges, interrupts,
clocks, resets, GPIO controllers, and DMA controllers. The board DTS enables
the instances that are connected on the board and adds off-chip devices and
board wiring.

Use the board's own public definition as the source of truth. For Pixhawk 6C,
the PX4 FMUv6C `spi.cpp`, `i2c.cpp`, `timer_config.cpp`, sensor startup file,
board defaults, and `board.h` establish the V6C00 baseline. PX4's board files
are BSD-3-Clause: hardware facts may be recorded in the MIT DTS, but cite the
exact source files and retain notices for any copied material. Choose one
hardware revision explicitly instead of combining alternative sensor sets.

ArduPilot `hwdef.dat` is GPL. A local importer may read a user's local copy to
cross-check a board, but do not commit the input, generated output, copied
comments, or other material derived from it. Do not reuse ArduPilot's
generator code in this repository.

Apply these placement rules:

| Information | Where it belongs |
| --- | --- |
| On-chip bus controller, MMIO range, IRQ, clock, reset, and DMA controller | SoC DTSI; the board DTS normally only sets `status = "okay"` and adds board connections |
| SPI chip | Child of its SPI controller; `reg` is the zero-based chip-select index and selects the same entry in the parent's `cs-gpios` list |
| I2C chip | Child of its I2C controller; `reg` is its 7-bit bus address |
| UART peer such as a GPS | Child of the UART controller; it has no chip-select or I2C address |
| Device interrupt or data-ready line | The binding's GPIO or `interrupts` property, referring to the actual provider and line |
| DMA request | Consumer's `dmas` specifiers, with matching `dma-names`; the specifier cells follow the DMA provider binding |
| Host files, Hakoniwa asset/channel names, trace paths, and TCP ports | `device_config.txt`, never the DTS |
| Ordered actuator outputs | One `athrill,pwm-actuator-map` node whose `pwms` list is in firmware output order; node declaration order is irrelevant |

For the Pixhawk 6C V6C00 baseline, this gives three children below SPI1
(BMI055 accelerometer on CS 0, BMI055 gyroscope on CS 1, and ICM-42688-P on
CS 2), the F-RAM below SPI2, MS5611 and IST8310 below I2C4, GPS below USART1,
the SD card below SDMMC2, and eight ordered PWM references to TIM1, TIM4, and
TIM5. Record mounting orientation and interrupt GPIOs on the corresponding
chip nodes, not on the bus.

For the MCP2515, use the SPI child at the chip select connected to the device. For example, on the Zero 2 W
the second entry in `cs-gpios` is GPIO 7. GPIO 24 carries INT. The clock has no argument cells.

```dts
can_osc: can-osc {
    compatible = "fixed-clock";
    #clock-cells = <0>;
    clock-frequency = <16000000>;
};

&spi0 {
    cs-gpios = <&gpio 8 1>, <&gpio 7 1>;
    mcp2515@1 {
        compatible = "microchip,mcp2515";
        reg = <1>;
        spi-max-frequency = <10000000>;
        clocks = <&can_osc>;
        int-gpios = <&gpio 24 1>;
        athrill,bus = "can1";
    };
};
```

The loader ignores disabled nodes and nodes without a `compatible` property.
It also knows a limited set of structural compatibles and target-owned Arm
architectural nodes. If an enabled topology-only node has another compatible,
mark it with the boolean `athrill,structural` property and explain why in a
comment. Never use that property to hide a functional device whose model is
missing: every enabled functional node must resolve to a built-in model, an
explicit plugin, or a target-owned architectural device.

Sensor chips and the ordered PWM output read and write physical values
through an explicit `value-source` phandle; nothing reaches them through the
target. The base board declares two sources at board scope: an
`athrill,bench-sensor-source` node (a board at rest and level, or with the
acceleration of `athrill,acceleration-mm-per-s2 = <x y z>`, forward, right and
down), which the sensor chips and the
`athrill,pwm-actuator-map` node point at, and a `hakoniwa,sensor-device` node
with `status = "disabled"`. A second DTS (`<board>-hakoniwa.dts`) includes
the base, enables the Hakoniwa node, and points the same consumers at it. Each
of those consumers also carries the boolean `athrill,tick-before-value-source`
property, so it ticks before the source and reads the previously latched
value. The base board then runs without the Hakoniwa plugin (SIH and bench
runs), and the Hakoniwa board needs it (section 4). Link, channel, and trace
settings stay in `device_config.txt`.

## 3. Compile and identify the DTB

Run the following commands from the athrill-device repository root in a Linux
environment with GNU `cpp`, `dtc` 1.7.x, Git, and `sha256sum`. They fetch the
pinned full Zephyr tree as an ignored build input. The board DTS must already
exist at `boards/pixhawk6c/pixhawk6c.dts`.

```bash
set -eu
ROOT=$PWD
ZEPHYR_REV=f3fc249035296b87c75fa808b3abf78829fe9378
ZEPHYR=$ROOT/build/zephyr

if [ ! -d "$ZEPHYR/.git" ]; then
  git clone --filter=blob:none https://github.com/zephyrproject-rtos/zephyr.git "$ZEPHYR"
fi
git -C "$ZEPHYR" fetch --depth=1 origin "$ZEPHYR_REV"
git -C "$ZEPHYR" checkout --detach FETCH_HEAD
test "$(git -C "$ZEPHYR" rev-parse HEAD)" = "$ZEPHYR_REV"
```

Preprocess the DTS and compile the exact result that will be committed. For a
RISC-V board, replace the `dts/arm` include with `dts/riscv`:

```bash
set -eu
ROOT=$PWD
BOARD=pixhawk6c
ZEPHYR=$ROOT/build/zephyr

mkdir -p "$ROOT/build/devicetree"
cpp -nostdinc -undef -D__DTS__ -x assembler-with-cpp -P \
  -I "$ZEPHYR/dts" \
  -I "$ZEPHYR/dts/arm" \
  -I "$ZEPHYR/dts/common" \
  -I "$ZEPHYR/include" \
  "$ROOT/boards/$BOARD/$BOARD.dts" \
  "$ROOT/build/devicetree/$BOARD.pre.dts"

dtc -I dts -O dtb \
  -o "$ROOT/boards/$BOARD/$BOARD.dtb" \
  "$ROOT/build/devicetree/$BOARD.pre.dts"

sha256sum "$ROOT/boards/$BOARD/$BOARD.dtb"
```

The preprocessed source is disposable build output. Commit the source DTS and
the DTB under `boards/pixhawk6c/`, and copy the printed SHA-256 into that
directory's README. Rebuild from a clean checkout and require the same hash.
A changed hash is a reviewable board-description change even when no C source
changed.

## 4. Resolve every `compatible`

The loader chooses the first exact registered string in a node's ordered
`compatible` list. It never guesses from the node name. The production
registry accepts the following strings; test-only `athrill,test-*` entries are
not board interfaces.

| Kind | Registered compatible strings |
| --- | --- |
| Board and SoC roots (structural) | `holybro,pixhawk4`; `holybro,pixhawk6c`; `holybro,pixhawk6x`; `st,stm32f767zi-nucleo`; `st,stm32h743zi-nucleo`; `openhwgroup,erbium`; `st,stm32f765`; `st,stm32f767`; `st,stm32f7`; `st,stm32h743`; `st,stm32h7` |
| Structural nodes | `simple-bus`; `simple-mfd`; `syscon`; `fixed-clock`; `zephyr,memory-region`; `zephyr,memory-attr`; `mmio-sram`; `st,stm32f7-pinctrl`; `st,stm32-pinctrl`; `st,stm32-reset`; `st,stm32-rcc`; `st,stm32-rcc-rctl`; `st,stm32-nv-flash`; `soc-nv-flash`; `st,stm32-nvm-otp`; `fixed-layout`; `usb-nop-xceiv`; `st,stm32-smbus`; `st,stm32-pwm`; Zephyr's description-only nodes `zephyr,mapped-partition`; `fixed-partitions`; `gpio-leds`; `pwm-leds`; `arduino-header-r3`; `st,stm32-hse-clock`; `st,stm32fx-pll-clock`; `st,stm32h7-pll-clock`; `st,stm32-vref`; `st,stm32-vbat`; `st,stm32-temp-cal` |
| STM32 on-chip models | `st,stm32-gpio`; `st,stm32-exti`; `st,stm32f7-syscfg`; `st,stm32h7-syscfg`; `st,stm32-dma-v1`; `st,stm32-dmamux`; `st,stm32-spi-fifo`; `st,stm32-spi`; `st,stm32h7-spi`; `st,stm32-i2c-v2`; `st,stm32-timers`; `st,stm32-usart`; `st,stm32-uart`; `st,stm32-sdmmc` |
| Input lines held high ([`gpios`](configuration.md#input-lines-held-high)) | `athrill,gpio-high` |
| STM32 ADC (immediate software conversion of SQ1, pin voltages on the first ADC only) | `athrill,stm32h7-adc`; `athrill,stm32f7-adc` |
| Register blocks (start-up registers whose read rules are in the DTS) | `athrill,register-block`; `st,stm32f4-rcc`; `st,stm32h7-rcc`; `st,stm32h7-pwr`; `st,stm32-flash-controller`; `st,stm32f7-flash-controller`; `st,stm32h7-flash-controller`; `zephyr,flash-controller`; `st,stm32-rtc`; `st,stm32-adc`; `st,stm32f4-adc`; `st,stm32-rng`; `zephyr,entropy`; `st,stm32-otgfs`; `st,stm32-watchdog`; `zephyr,crc`; `openhwgroup,erbium-mram-controller` |
| GPIO buttons | `gpio-keys` with `gpios`, `linux,code` and `label` per child. Point the display's `athrill,screen-input` at the keys for [VNC input](configuration.md#vnc-screen). |
| Buzzer | `pwm-beeper` with one `pwms` reference and optional `enable-gpios` for the amplifier. See [Buzzer](configuration.md#buzzer). |
| AM1808 on-chip models | `ti,da830-timer` (Timer64P), `ti,da830-uart` (16550 with FIFO and flow control), `ti,dm6441-gpio` (nine banks), `ti,da850-psc0`, `ti,da850-psc1`, `ti,da850-pll0`, `ti,da850-pll1`, `ti,da850-syscfg0`, `ti,da850-syscfg1` |
| AM1808 DMA and serial buses | `ti,edma3-tpcc` (EDMA3 channel controller), `ti,da830-spi` (SPI master), `ti,da830-mmc` (MMC/SD host), `sitronix,st7586s` (SPI display) |
| RISC-V (Erbium) on-chip models | `riscv,machine-timer`; `openhwgroup,shakti-uart-v1` |
| NXP i.MX UART | `nxp,lpuart` needs `reg` (at least 0x30 bytes), `interrupts` and `clock-frequency` or `clocks`. `athrill,console` makes it the terminal. A chip on it is a child node. For DMA, give the optional `dmas` tuples the names `tx` and `rx` in `dma-names`. See [LPUART behavior](design/state/nxp-lpuart.md). |
| NXP i.MX GPT | `nxp,imx-gpt` needs a word-aligned `reg` (at least 0x28 bytes), one interrupt and the peripheral frequency in Hz (1 to 4000000000) in `clock-frequency` or the first of `clocks`. See [counter and interrupt behavior](design/state/nxp-imx-gpt.md). |
| NXP i.MX eDMA | `nxp,imx-edma` takes two word-aligned `reg` regions, eDMA (at least 0x1400 bytes) and DMAMUX (at least 0x80 bytes). Give 17 interrupts in order, one for each pair of channels n and n + 16, then the error line. Use `#dma-cells = <1>` for a source from 0 to 127 or `<2>` for a channel followed by the source. The multiplexer selects the channel. See [transfers and requests](design/state/nxp-imx-edma.md). |
| NXP i.MX ADC | `nxp,imx-adc` needs a word-aligned `reg` (at least 0x5c bytes), one interrupt and `clock-frequency`, the IPG clock in Hz. `athrill,adc-channel-microvolts` gives pairs of a channel, 0 to 15, and the voltage at its pin after any divider; other channels have 0 V. `athrill,adc-reference-microvolt` is 3300000 without it. Software starts each conversion, and other settings are refused. See [conversions, calibration and time](design/state/nxp-imx-adc.md). |
| NXP i.MX FlexIO | `nxp,imx-flexio` needs a word-aligned `reg` (at least 0x7a0 bytes), one interrupt and `clock-frequency`, the clock of the part in Hz. With `#pwm-cells = <1>`, pin n is PWM channel n for `athrill,dshot-esc`. It works as eight transmitters, and other settings are refused. See [words, pins and time](design/state/nxp-flexio.md). |
| NXP i.MX FlexCAN | `nxp,imx-flexcan` needs a word-aligned `reg` (at least 0xc08 bytes), one interrupt and `clock-frequency`, the clock of the part in Hz. `athrill,bus` puts it on a [CAN bus](device-bus.md) between machines. It has up to 64 mailboxes for classic and CAN FD frames; the receive FIFO and DMA are refused. See [mailboxes, locks and errors](design/state/nxp-flexcan.md). |
| NXP LPI2C | `nxp,lpi2c` needs a word-aligned `reg` (at least 0x74 bytes), one interrupt and `clock-frequency`, the clock of the part in Hz. For DMA, give one `dmas` tuple the name `rx-tx` in `dma-names`. It works as a master, and other settings are refused. Chips need `reg`, their address of 7 bits. See [commands, time and errors](design/state/nxp-lpi2c.md). |
| NXP USDHC | `nxp,imx-usdhc` needs a word-aligned `reg` (at least 0xd0 bytes) and one interrupt. The card is a child with `zephyr,sdmmc-disk`. With `detect-cd` the controller shows the card in PRES_STATE, without it that bit stays 0. Settings that it does not support are refused. See [commands, DMA and what is left out](design/state/nxp-usdhc.md). |
| NXP LPSPI | `nxp,lpspi` needs a word-aligned `reg` (at least 0x78 bytes), one interrupt and `cs-gpios` with one line for each child. For DMA, give the optional `dmas` tuples the names `rx` and `tx` in `dma-names`. It works as a master, and other settings are refused. See [transfers, FIFOs and requests](design/state/nxp-lpspi.md). |
| NXP i.MX QTimer | `nxp,imx-qtimer` needs a word-aligned `reg` (at least 0x7a bytes), one interrupt and the bus frequency in Hz (1 to 4000000000) in `clock-frequency` or the first of `clocks`. Set `#pwm-cells` for PWM samples on channels 0 to 3. See [counter and output behavior](design/state/nxp-imx-qtimer.md). |
| NXP i.MX GPIO | `nxp,imx-gpio` needs `reg` (at least 0x90 bytes) and two interrupts for pins 0–15 and 16–31. GPIO6–9 can each use a single combined interrupt. See [pin and interrupt behavior](design/state/nxp-imx-gpio.md). |
| ESP32-C3 on-chip models | `espressif,esp32c3-uart` requires APB, fast and crystal clocks in Hz in `athrill,clock-frequencies` and transmit and receive queue limits in `athrill,fifo-limits`. Use `<512 256>` for UART0 and `<384 128>` for UART1. Both limits must be positive multiples of 128, up to 512 for transmit and 256 for receive. `athrill,console-channel` and `interrupts` are optional. |
| ESP32-C3 SPI flash | `espressif,esp32c3-flash` needs SPI1, SPI0, cache and table in `reg`, a 64 KiB aligned `athrill,window`, a power of two `size` from 64 KiB to 16 MiB, and three byte values in `jedec-id`. See [SPI flash](configuration.md#spi-flash) for `athrill,flash`. |
| ESP32-C3 system timer | `espressif,esp32c3-systimer` needs a `reg` window of at least 0x100 bytes and a positive `clock-frequency` in Hz. Optional `interrupts` gives three lines in comparator order. |
| ESP32-C3 system registers | `espressif,esp32c3-system` uses `reg = <0x600c0000 0x28>, <0x600c0038 0xfc8>` and two positive `athrill,clock-frequencies` in Hz for the crystal and RC_FAST. See [CPU clock](configuration.md#esp32-c3-and-esp32-s3-cpu-clock). `espressif,esp32s3-system` takes the same with `reg = <0x600c0008 0x28>, <0x600c0040 0xfc0>`. |
| ESP32-C3 RTC controller | `espressif,esp32c3-rtc-cntl` needs at least 0x200 bytes in `reg` and three `athrill,clock-frequencies` in Hz for the slow RC, 32 kHz crystal and divided fast RC clocks. Zero marks an absent clock. Optional `interrupts` gives one line. |
| ESP32-C3 and ESP32-S3 GPIO | `espressif,esp32c3-gpio` or `espressif,esp32s3-gpio` takes two `reg` windows in order, GPIO (0x1000 bytes) and IO MUX (0x100 bytes), with `#gpio-cells = <2>`. Give the CPU interrupt and, on the S3, an optional NMI. Pair up to 32 numbers in `athrill,output-signals` with the lines in `athrill,output-gpios`. See [ESP32 GPIO](design/state/esp32-gpio.md). |
| ESP32-C3 and ESP32-S3 SPI | Use `espressif,esp32c3-spi` or `espressif,esp32s3-spi` with one `reg` window of at least 0x100 bytes, `athrill,clock-frequencies = <40000000 80000000>` (crystal and PLL) and an optional interrupt. Give the children `#address-cells = <1>` and `#size-cells = <0>` on the controller, a chip select in each `reg` and `spi-max-frequency`. Entries in `cs-gpios` override the corresponding lines 0 to 5. For GDMA, name the optional streams `tx` and `rx` in `dma-names` with their tuples in `dmas`. See [ESP32 SPI](design/state/esp32-spi.md). |
| ESP32-C3 and ESP32-S3 GDMA | `espressif,esp32c3-gdma` or `espressif,esp32s3-gdma` takes a `reg` window of at least 0x400 or 0x410 bytes, `#dma-cells = <1>` and `athrill,clock-frequencies = <80000000>`. Give all three interrupts on the C3 or all ten on the S3 (five in, then five out), or omit them. A peripheral names its streams in `dma-names` and gives its peripheral number in each `dmas` tuple. See [ESP32 GDMA](design/state/esp32-gdma.md). |
| ESP32-C3 and ESP32-S3 ADC | Use `espressif,esp32c3-saradc` with at least 0x400 bytes in `reg`, `athrill,clock-frequencies = <80000000 240000000>` for APB and PLL, and optionally one interrupt. Use `espressif,esp32s3-sens-adc` with 0x40 bytes and `athrill,clock-frequencies = <17500000>` for RTC_FAST_CLK. In `io-channels`, give the first converter’s inputs followed by the second’s (5 then 1 on C3, 10 then 10 on S3). A zero cell leaves a slot empty. `athrill,full-scale-microvolt` gives the voltage of a full scale at each of the four attenuations, if not the manual's. See [ESP32 ADC](design/state/esp32-adc.md). |
| ESP32-C3 and ESP32-S3 LEDC | `espressif,esp32c3-ledc` or `espressif,esp32s3-ledc` takes a `reg` window of at least 0x100 bytes, `athrill,clock-frequencies = <80000000 17500000 40000000>` (APB, fast oscillator, crystal), `#gpio-cells = <2>`, `#pwm-cells = <3>` and an optional interrupt. Use channel numbers 0 to 5 on the C3 or 0 to 7 on the S3 for the GPIO matrix and `pwms`. See [ESP32 LEDC](design/state/esp32-ledc.md). |
| ESP32-C3 and ESP32-S3 I2C | Use `espressif,esp32c3-i2c` or, on the S3, `"espressif,esp32s3-i2c", "espressif,esp32c3-i2c"`. Give a `reg` window of at least 0x200 bytes, `athrill,clock-frequencies = <40000000 17500000>` for the crystal and fast oscillator, and optionally one interrupt. Put the chips at their 7-bit addresses under the controller with `#address-cells = <1>` and `#size-cells = <0>`. See [ESP32 I2C](design/state/esp32-i2c.md). |
| ESP32-C3 and ESP32-S3 Bluetooth LE | Enable `&bluetooth` for `athrill,esp32-vhci` at `reg = <0x600f0000 0x28>`. This device does not exist on either chip. Set `local-bd-address` to six bytes in address order and `athrill,bus` to the name of a radio bus. Both are optional. See [Bluetooth](bluetooth.md). |
| ESP32-C3 and ESP32-S3 Wi-Fi | Include `boards/esp32c3/esp32c3-wifi.dtsi` or `boards/esp32s3/esp32s3-wifi.dtsi` and set properties of its node `wifi`. `athrill,ssid` names an access point. It has no password, so take the password out of the program's Wi-Fi settings. Without `athrill,ssid` no network is found. `athrill,channel` is 1 to 13, 6 by default. `athrill,echo-host` puts a computer behind it that gives an address and returns data on port 7. `DEVICE_CONFIG_WIFI_TCP_PORT` puts a cable of the host there instead, for `tools/ethernet_user.py`. See [ESP32 Wi-Fi](design/state/esp32-wifi.md). |
| ESP32-C3 timer group | `espressif,esp32c3-timg` needs a `reg` window of at least 0x100 bytes and five `athrill,clock-frequencies` in Hz. Give APB, crystal, slow clock, fast clock / 256 and 32 kHz crystal in order. Zero marks an absent slow source. Optional `interrupts` gives timer and watchdog lines. `athrill,flash-boot-protection` starts the watchdog at reset. For cause reporting add both `athrill,reset-controller` and `athrill,reset-causes` in CPU, core order. |
| ESP32-S3 on-chip models | `espressif,esp32s3-uart`, `espressif,esp32s3-systimer` and `espressif,esp32s3-timg` take the properties of the ESP32-C3's. The UART's limits are `<1024 512>`, `<896 384>` and `<768 256>` for UART0 to 2. A timer group has three lines: both timers, then the watchdog. `espressif,esp32s3-flash`, `espressif,esp32s3-rtc-cntl` and `espressif,esp32s3-sha` take the properties of the ESP32-C3's, too; the table of the flash needs 0x800 bytes and its window has 32 MiB. |
| ESP32-C3 SHA | `espressif,esp32c3-sha` needs a `reg` window of at least 0x100 bytes. It processes one block per write to START or CONTINUE. |
| Armv8-A on-chip models | `arm,pl011`; `brcm,bcm2711-gpio` and `brcm,bcm2835-gpio` (functions and levels of the pins, and events where the node has `interrupts`; no pull resistors); `brcm,brcmstb-gpio` (levels of the pins; no events); `raspberrypi,rp1-gpio` (54 pins with pulls and bank interrupts, see [RP1 GPIO](design/state/rp1-gpio.md)); `raspberrypi,rp1-pwm` (four trailing-edge channels, see [RP1 PWM](design/state/rp1-pwm.md)); `brcm,bcm2835-spi` (SPI 0; chips selected by `cs-gpios`; DMA where the node has `dmas`); `snps,dw-apb-ssi` (SPI master with 32 frames per FIFO, one interrupt and chips selected by `cs-gpios`, see [DesignWare SPI](design/state/dw-ssi.md)); `brcm,bcm2835-i2c`; `snps,designware-i2c` (7-bit master with 32 entries in each FIFO, one interrupt and byte-level I2C children, see [DesignWare I2C](design/state/dw-i2c.md)); `brcm,bcm2835-pwm` with its clock (mark-space mode only; its outputs reach the pins through the GPIO node's `athrill,alternate-gpios`); `brcm,bcm2835-dma` (no 2D mode); `brcm,bcm2835-sdhost`, `brcm,bcm2711-emmc2` and `brcm,bcm2712-sdhci` with a `zephyr,sdmmc-disk` below them; `brcm,bcm2835-usb` (DWC2 host with [optional USB input](#raspberry-pi-usb)); `brcm,bcm2835-mbox` (the properties that the Raspberry Pi's firmware gives: the board, clocks, power, and the GPIO expander, `vcgencmd` and an [optional display](#raspberry-pi-mailbox)); `brcm,bcm2835-pm` (the watchdog, which restarts the computer and switches it off); `virtio,mmio` (a network card, whatever the board: [its cable](configuration.md#network-card)); `cdns,macb` and `cdns,gem` (the Ethernet MAC Cadence GEM with a gigabit PHY: one queue, 32-bit and 64-bit descriptors, no checksums or time stamps by the device; the PHY answers on MDIO at `athrill,phy-address`, 1 if not given, as `athrill,phy-id`, a BCM54213PE if not given; [its cable](configuration.md#network-card)) |
| DesignWare AXI DMA | `snps,axi-dma-1.01a` with `dma-channels` from 1 to 8, a `reg` window of at least 0x100 bytes plus 0x100 per channel, one level interrupt and `#dma-cells = <1>`. The cell selects request 0 to 63. See [DesignWare AXI DMA](design/state/dw-axi-dmac.md). |
| BCM2712 Bluetooth | Give `brcm,bcm7271-uart` a 0x20 byte `reg` window, one level interrupt and a 96 MHz `clock-frequency` or fixed clock in `clocks`. Its `brcm,bcm43438-bt` child takes `shutdown-gpios` and `athrill,chip = <43455>` for BCM4345C0. The default is 43430 (BCM43430A1). See [16550 UART](design/state/uart-16550.md) and [Bluetooth](design/state/bcm-bt.md). |
| BCM2712 PCIe | `brcm,bcm2712-pcie` with a `pci1de4,1` child for the RP1. See [BCM2712 PCIe](#bcm2712-pcie). |
| BCM2712 resets and MSI | `brcm,bcm7216-pcie-sata-rescal` (immediate calibration, 0x10 bytes); `brcm,brcmstb-reset` (32 lines per 0x18 bytes, with no effect on other models); `brcm,bcm2712-mip` (one 0xC0 byte `reg` window, `msi-ranges = <&gic 0 first 1 count>`, optional `brcm,msi-offset` defaulting to zero). Give it 1 to 64 messages with offset + count at most 64. Message m goes to SPI first + m. |
| Off-chip chip models | `invensense,icm20689`; `invensense,icm42688`; `invensense,icm4268x`; `bosch,bma280` (BMI055 accelerometer); `bosch,bmg160` (BMI055 gyroscope); `bosch,bmi088-accel` and `bosch,bmi088-gyro` ([two nodes with one `int-gpios` each](design/state/bosch-bmi088.md)); `infineon,fm25xxx`; `ramtron,fm25v02a`; `microchip,24lc64` ([image settings](configuration.md#i2c-eeprom)); `ti,ina228` (I2C power monitor at 0x40–0x4F, with fixed inputs or motor voltage and current from its `value-source`); `isentek,ist8310`; `meas,ms5611`; `bosch,bmp388` ([registers and measurements](design/state/bosch-bmp388.md)); `u-blox,m8`; `zephyr,sdmmc-disk` ([image settings](configuration.md#sd-card)); `wiznet,w5500` (an Ethernet chip on SPI, as a network card without the chip's own TCP/IP: [its cable](configuration.md#network-card)); `microchip,mcp2515` ([CAN](configuration.md#can)); `microchip,mcp3204` (its `value-source` gives the voltages, `athrill,vref-microvolt` the reference); `athrill,raspimouse-pulse-counter` (counts the edges of `pulse-gpios`) |
| Virtual disk | `athrill,virtio-block` with `virtio,mmio` as the second compatible ([image settings](configuration.md#virtual-disk)) |
| Value sources and sinks | `athrill,bench-sensor-source`; `athrill,pwm-actuator-map`; `athrill,raspimouse-light-sensors` (the voltages of the Raspberry Pi Mouse's distance sensors: fixed by the node, or from the analog inputs of its `value-source`) |
| Plugin (not built in) | `hakoniwa,sensor-device` (STM32 boards) and `hakoniwa,sensor-registers` (Erbium), from the `board/common/` library (`libhako_sensor_device`) |
| STM32 target-owned architectural nodes | `arm,cortex-m7`; `arm,v7m-nvic`; `arm,armv7m-systick`; `arm,armv7m-mpu`; `arm,armv7m-dwt`; `arm,dtcm` |
| ARM926 target-owned architectural nodes | `arm,arm926ej-s`, `ti,cp-intc` (use the target's [AINTC library](../include/athrill_aintc.h)) |
| ESP32-C3 target-owned interrupt controller | `espressif,esp32c3-intmtx` (use the target's [interrupt matrix library](../include/athrill_esp32c3_intmtx.h)) |
| ESP32-S3 target-owned interrupt controller | `espressif,esp32s3-intmtx` (use the target's [interrupt matrix](../include/athrill_esp32s3_intmtx.h) and [control of core 1](../include/athrill_esp32s3_core1.h) libraries) |
| RISC-V target-owned architectural nodes | `riscv`; `riscv,cpu-intc`; `sifive,plic-1.0.0` |

### BCM2712 PCIe

Use `device_type = "pci"`, `#address-cells = <3>`, `#size-cells = <2>` and
`num-lanes = <4>` on the root. For PCI addresses in `reg` and `ranges`,
the first cell carries space and flags. The last two give the 64-bit address.

A real Devicetree gives only the root's registers in `reg`. In the board
description for Athrill, give those 0x9310 bytes first and add a second
`reg` tuple for the CPU aperture of the outbound windows. Use the CPU
address and length from the board's PCI memory range, in the parent bus's
address and size cells. This lets the runtime register CPU accesses to
the aperture with the root model. The driver programs the PCI addresses.

Put RP1 peripherals under the `pci1de4,1` function. Give it two address
cells, one size cell and two interrupt cells. Use chip addresses in `reg`
and point `interrupt-parent` at the RP1. The first interrupt cell selects
vector 0 through 60. The model ignores the second cell. BAR 1 covers
0xC040000000 through 0xC0403FFFFF and follows the guest's PCI configuration.
The RP1 needs no `ranges`. This example puts the PL011 on vector 25 and
the Cadence GEM on vector 6. The GPIO node routes channel 2 of a 50 MHz
PWM controller to pin 18 when FUNCSEL is 3. Each line in
`athrill,alternate-gpios` has a pin and function pair in `athrill,alternate-pins`.
The PWM node needs one window of at least 0x64 bytes, a positive
`clock-frequency` in Hz and two GPIO cells.

```dts
rp1: rp1@0 {
	compatible = "pci1de4,1";
	reg = <0x10000 0 0 0 0>;
	#address-cells = <2>;
	#size-cells = <1>;
	interrupt-controller;
	#interrupt-cells = <2>;

	gpio: gpio@c0400d0000 {
		compatible = "raspberrypi,rp1-gpio";
		reg = <0xc0 0x400d0000 0xc000>,
		      <0xc0 0x400e0000 0xc000>,
		      <0xc0 0x400f0000 0xc000>;
		gpio-controller;
		#gpio-cells = <2>;
		interrupt-parent = <&rp1>;
		interrupts = <0 4>, <1 4>, <2 4>;
		athrill,alternate-gpios = <&pwm 2 0>;
		athrill,alternate-pins = <18 3>;
	};

	pwm: pwm@c040098000 {
		compatible = "raspberrypi,rp1-pwm";
		reg = <0xc0 0x40098000 0x1000>;
		clock-frequency = <50000000>;
		gpio-controller;
		#gpio-cells = <2>;
	};

	serial@c040030000 {
		compatible = "arm,pl011";
		reg = <0xc0 0x40030000 0x1000>;
		interrupt-parent = <&rp1>;
		interrupts = <25 4>;
	};

	ethernet@c040100000 {
		compatible = "raspberrypi,rp1-gem", "cdns,macb";
		reg = <0xc0 0x40100000 0x4000>;
		interrupt-parent = <&rp1>;
		interrupts = <6 4>;
	};
};
```

The GPIO windows give IO_BANK, SYS_RIO and PADS in that order. The three
interrupts serve pins 0–27, 28–33 and 34–53 respectively. A consumer can
use `gpios = <&gpio 12 0>` for pin 12. Set FUNCSEL to 5 for SYS_RIO and clear
OD in PADS to allow the pad to drive. Set IE to sense the pin.

For the GEM's descriptors and buffers, the RP1 uses the Raspberry Pi 5
`dma-ranges` directly. It adds 0x10_00000000 to addresses below that base
and passes addresses from 0x10_00000000 through 0x1F_FFFFFFFF unchanged.
Enable bus mastering on both the RP1 and the root and program the root's
inbound window for the PCI addresses in use. See [the network cable](configuration.md#network-card).

The driver enables MSI-X and programs the vector's table entry in BAR 0.
For a level interrupt, set bits 0 and 3 in BAR 1 at offset 0x108008 + 4n.
Clear the peripheral's cause before writing bit 2 to the SET alias at
0x108808 + 4n. A high input at acknowledgement sends another message.
See the [RP1 model](design/state/rp1.md) for details.

### AM1808

The [SoC description](../boards/ti-am1808/am1808.dtsi) uses one interrupt cell
per input. The target supplies `irq_resolve` and `irq_set` and owns an
`AthrillAintc` instance. Pass the input number and level to
`athrill_aintc_set_line`. Use byte offsets from the controller base for
register accesses. Sample FIQ and IRQ after input changes and MMIO accesses.

Give each timer and UART a fixed clock in `clocks` or a local
`clock-frequency`. Timer interrupts are ordered by half, then CMP0 through
CMP7 when connected. For a shared interrupt, name the first entry
`combined` and follow it with the compare inputs. A UART child can use
`UartFlowOps` for CTS and RTS. For DMA, name the two `dmas` entries `rx`
and `tx`. The GPIO controller needs nine bank interrupts in ascending order.
The optional `athrill,pull-up` list contains pin numbers 0 through 143.
Set `athrill,enabled-modules` on each PSC to list the modules the boot loader
has enabled in addition to those enabled at reset.

Use one DMA cell for the event number on `ti,edma3-tpcc`. List completion
interrupts in region order, starting at region 0, followed by the error
interrupt. The AM1808 routes only region 0 to the ARM. DRAE gates both
shadow accesses and completion pulses. The transfer controller windows use
register blocks with idle status.

Give each SPI controller a clock, one interrupt and `rx` and `tx` DMA tuples.
Use `#address-cells = <1>` and `#size-cells = <0>` for children. Each child
needs a chip select in `reg` and a `spi-max-frequency` property. With
`cs-gpios` the GPIO selects the child. Without it, SPIDAT1 drives the select.
The ST7586S needs `width`, `height`, `a0-gpios` and `reset-gpios`. An optional
`column-offset` counts groups of three pixels before the first visible column.

Give `ti,da830-mmc` a function clock, MMC and SDIO interrupts in that order,
and `rx` and `tx` DMA tuples. Put a `zephyr,sdmmc-disk` child below it for
[image-backed SDHC storage](configuration.md#sd-card). The controller uses
the programmed clock divider and bus width. Each 32- or 64-byte FIFO burst
has its own deadline. A short final burst also requests service. MMCST0
reads clear the event flags and retain the two FIFO readiness flags.
The card provides no CRC errors, removal events or SDIO functions.

For revision 2 or later, set `athrill,kick-disabled` on SYSCFG0. The default
models the protected variant with the two unlock keys.

For an active-low status bit, `athrill,read-invert = <offset mask>` in a
register block flips the indicated bits after the copy, follow, clear and set
rules.

### Virtual disks

Give each virtual disk its own register window, interrupt and name. Use 1 to 16
ASCII letters, digits or underscores for the name. Add the empty property
`read-only` to protect the image. Keep the host path in the configuration.

```dts
disk@a000200 {
    compatible = "athrill,virtio-block", "virtio,mmio";
    reg = <0 0xa000200 0 0x200>;
    interrupts = <0 17 4>;
    athrill,disk = "root";
};
```

An enabled node whose own compatible has no model can still be kept in two
ways, both visible in the DTS. Put `athrill,register-block` first in its
`compatible` list and give its start-up read rules, as the Athrill layers do
for `st,stm32-lpuart`, `st,stm32-bxcan`, `st,stm32h7-fdcan` and `st,stm32-bdma`;
or, for a node without registers of its own, add the empty property
`athrill,structural`. Otherwise switch it off with `status = "disabled"`; an
enabled node that matches nothing stops the start-up with
`DEVICE_TREE_ERROR code=unmodelled`.

### Raspberry Pi Wi-Fi

Put an `athrill,sdio-card` child under the SDIO controller. The default chip
is the BCM43430 on the Raspberry Pi Zero 2 W. For a Raspberry Pi 4 or 5,
select the CYW43455 with a single decimal cell.

```dts
wifi {
    compatible = "athrill,sdio-card";
    athrill,chip = <43455>;
};
```

The only supported values are `43430` and `43455`. The chip determines
the RAM layout, boot sequence and snapshot version. See the
[SDIO card specification](design/state/sdio-card.md).

### Raspberry Pi mailbox

On the `brcm,bcm2835-mbox` node, give the firmware the revision, the Arm's
memory range and any clocks the guest uses. Each clock takes four cells
in the order id, initial rate, minimum and maximum, with rates in Hz.
This example gives a Zero 2 W 448 MiB of its 512 MiB for the Arm and
reserves the next 16 MiB for the screen.

```dts
athrill,board-revision = <0x902120>;
athrill,arm-memory = <0x00000000 0x1c000000>;
athrill,clock-rates = <3 600000000 600000000 1000000000>;
athrill,framebuffer-memory = <0x1c000000 0x01000000>;
athrill,framebuffer-size = <1280 720>;
```

Include the reserved range in the target's RAM and keep it outside
`athrill,arm-memory`. The framebuffer uses a physical address below 1 GiB.
Choose a base that meets the guest's alignment request. The firmware returns
that address with the GPU alias `0xc0000000` and the number of bytes in use.
Allow space for the entire virtual height, including any extra pages. Pitch
is the virtual row size rounded up to a multiple of four bytes.

Omit `athrill,framebuffer-memory` for zero displays. With it there is one
display, number and id 0. The optional `athrill,framebuffer-size` sets the
initial and maximum physical dimensions, 1280 by 720 by default. The initial
format is 32-bit RGB with alpha ignored. The guest can choose 16-bit 565,
24-bit or 32-bit pixels and RGB or BGR order. In RGB order, red occupies the
high five bits of a 16-bit word or the first byte of a 24- or 32-bit pixel.
The guest can pan within the virtual buffer. Overscan leaves black margins.
Use an allocation tag in the same message as a change to the allocated
buffer's size. An allocation tag's value below 0xc0000000 is the alignment.
From 0xc0000000 it is the bus address of memory that the guest provides, as
Raspberry Pi's Linux driver does. See [screen configuration](configuration.md#vnc-screen)
for the optional viewer.

The property channel also answers `vcgencmd` with or without a framebuffer.
`measure_clock` uses the current clock rates. `get_mem arm` uses the Arm range
and `get_mem gpu` gives the remainder of the memory indicated by the revision.
`measure_temp`, `measure_volts` and `get_throttled` report fixed model values.
Use `commands` for the list and `version` to identify the model.

The tag layouts follow the [Mailbox property interface](https://github.com/raspberrypi/firmware/wiki/Mailbox-property-interface).
See also [Raspberry Pi revision codes](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#raspberry-pi-revision-codes).

### xHCI and DWC3 USB hosts

Use `generic-xhci` for an xHCI host with a register window of at least 0x1000 bytes.
Use `snps,dwc3` for the same host with DWC3 global registers and a window of at least
0xD000 bytes. Give the node one level interrupt. The controller uses guest memory
addresses directly for its rings, contexts and buffers.

The default is one USB 2 port and no USB 3 ports. Set `athrill,usb2-ports` and
`athrill,usb3-ports` as single cells for other counts. There must be at least one
USB 2 port and at most eight ports in total. USB 2 ports come first.
The boolean `athrill,usb-input` attaches a full-speed keyboard and absolute pointer
to port 1. See the [xHCI state specification](design/state/xhci.md) for the supported
commands and transfers.

A child of either host can be a full-speed USB serial adapter (CDC ACM). Give each
child a different USB 2 port number in one cell of `reg`, starting at 1. The adapter
listens on the [serial bus](device-bus.md) while configured and DTR is on.

```dts
usb@100000 {
	compatible = "generic-xhci";
	reg = <0x100000 0x1000>;
	interrupts = <9>;
	#address-cells = <1>;
	#size-cells = <0>;
	athrill,usb2-ports = <2>;
	athrill,usb-input;

	serial@2 {
		compatible = "athrill,usb-serial";
		reg = <2>;
		athrill,bus = "robot";
	};
};
```

### Raspberry Pi USB

Use `brcm,bcm2835-usb` for the DWC2 host. On the Zero 2 W the register
window is 0x10000 bytes at CPU address 0x3f980000. Give the node one
interrupt using the board's interrupt controller. The host uses buffer DMA
and maps bus address 0xc0000000 to the start of physical memory.

The port is empty by default. To attach the full-speed keyboard and absolute
pointer, add the boolean property to the existing controller node in the
board DTS.

```dts
&usb {
    status = "okay";
    athrill,usb-input;
};

&mailbox {
    athrill,screen-input = <&usb>;
};
```

The device has a boot keyboard on interface 0 (interrupt IN endpoint 0x81)
and a pointer on interface 1 (0x82). The optional mailbox property connects
the [VNC viewer](configuration.md#vnc-screen) to this controller.
Use the mailbox label from your board DTS.

The host completes DMA transfers when the channel is enabled. A port reset
starts the frame clock when the driver releases reset with power on. Masking
SOF removes its tick deadline. Slave FIFO mode and isochronous transfers
halt the channel and print a warning once per controller.

### Add a missing built-in chip model

A chip model implements the chip, not the controller that carries it. Add a
source file under `src/models/` containing its reset state, register or command
state machine, and datasheet-visible output formatting. Export only the
appropriate peripheral operations from `AthrillDeviceModelOps` and keep
target-private headers and STM32 controller register bits out of the model.

Use the common channel engine and the SPI, I2C, UART, or DMA protocol plug-in
for selection, byte movement, buffering, completion time, and notifications.
For example, an SPI chip handles select, exchange, and deselect events; it does
not decode STM32 SPI registers or own a FIFO that duplicates the channel
engine. A sensor chip reads the typed sample source and converts values into
the chip's register layout; physical sensor simulation remains outside the
chip.

Declare the model in `src/models/models.h`, add its source to `CMakeLists.txt`,
and add its exact public compatible string to the built-in registry in
`src/athrill_device.c`. Reuse an existing vendor binding when it describes the
same part. Otherwise add an Athrill binding with the real vendor prefix; do not
label one part as a similar but different chip.

Test reset values, identity registers, read/write masks, command sequencing,
and one representative sample-to-register conversion. Test the bus protocol
through the channel engine separately from the chip register tests.

A new model can also be saved and restored. The test `state-coverage` fails
until all of this is there, and names what is missing:

1. **The specification**, `docs/design/state/<name>.md`: what the model does
   next, `next X, outputs = F(X, P, T)`, from the manual and not from the code.
   Where no manual is public, the comment at the top of the code is the source,
   and the specification says so.
   See [State specifications](design/state/README.md) for the form, and add a
   row with the source file to its table.
   [The watchdog](design/state/stm32-iwdg.md) is a small one to start from.
2. **The saved state**: the values of X, in the model's `.state`. See
   [Saving and restoring a device model](design/snapshot.md). A model without
   state says so with version 0, and needs neither specification nor test.
   Two lists go with it, and `python3 tools/state_fields.py` names what they
   lack: `docs/spec/state-versions.txt` has the saved members in their order,
   and `docs/spec/state-not-saved.txt` each other member with a reason.
3. **The test**, `tests/state/<name>.c`, with `_` for each `-`, added to the
   list of parts in `CMakeLists.txt`, which registers it as
   `state-spec-<name>`. Next to the list, `state_model_<name>` names the
   sources of the model, for the second test `state-broken-<name>`: it restores
   states with broken values, and looks whether each check in the model is of
   use. One that is not needs a reason in `needless`. See
   [Tests that every part has](design/state/README.md#tests-that-every-part-has)
   and `tests/state/stm32_iwdg.c`. A UART with generated tests has
   `uart-snapshot-<model>` instead.

Models that do not have all three yet are in `docs/spec/state-missing.txt`. Do
not add new ones; take a model out when it is done. The same file has the
boards declared complete: no model on them may be missing. Saving the CPU and a
whole run are tested in the target's repository.

The test sees only that the three are there. Whether the specification is right,
somebody has to check against the manual. It does not see plugins, nor models
that settings add at the start.

### Extend the target ABI

Append new operations at the end of the table and increment the ABI minor.
ABI 1.41 adds the optional `request_core_reset` and `set_core_stall`, see
[the design](device-tree-design.md).
ABI 1.39 adds the optional `set_cpu_clock(void *target, uint64 hz)` to
`AthrillDeviceTargetOps`. Check the minor version, the structure size through
the end of the field and the pointer before calling it. The model may call it
at the end of a successful build, on reset, after restore or during an MMIO
write. The rate applies from the next instruction. The target's timebase
continues at `time_frequency_hz`.

### Supply a model plugin

A plugin library exports the single data symbol `athrill_device_plugin_v1` as
an `AthrillDevicePlugin`. Its registrations use the same model operations as a
built-in. The library name is not searched implicitly: map each compatible to
one library with a contiguous, zero-based
`DEVICE_CONFIG_DEVICE_PLUGIN_<n>` entry in `device_config.txt`. Enumeration
stops at the first missing index.

The configured value has the form
`compatible=library-path`. Write the compatible's comma as `%2C`, because the
Athrill configuration tokenizer treats a literal comma as a field separator.
The loader checks the plugin magic, ABI, structure
sizes, names, versions, callbacks, and exported compatible. A plugin cannot
replace a built-in compatible, and two plugins cannot claim the same
compatible. Keep the library loaded for the lifetime of every model instance.

The Hakoniwa sensor library still also exports the legacy EXDEV ABI. A board
built from its DTB does not use it: map `hakoniwa,sensor-device` with a plugin
entry and add no `DEV` line.

## 5. Run the board

`DEVICE_CONFIG_DEVICE_TREE` in `device_config.txt` names the DTB. The path and
all host-resource paths are resolved from Athrill's working directory. Without
the key no board devices are built: the STM32 target stops with an error if
`DEVICE_CONFIG_STM32_BOARD` is set, and the RISC-V target runs only the hart,
its local interrupts, and the PLIC.

Host-only values such as file paths, TCP ports, and Hakoniwa asset and channel
names remain outside the DTB. Each target reads its own keys from
`device_config.txt` and hands them to the models; the keys are listed in the
target's configuration reference (athrill-target-stm32 and
athrill-target-riscv `docs/configuration.md`).

The following is a complete board-selection portion for the Pixhawk 4 base
DTB (PX4 SIH and bench runs) when Athrill starts in the athrill-device
repository root:

```text
DEVICE_CPU_FREQ 216
DEVICE_CONFIG_STM32_BOOT_ADDR 0x08008000
DEVICE_CONFIG_STM32_BOARD fmu-v5
DEVICE_CONFIG_DEVICE_TREE boards/pixhawk4/pixhawk4.dtb
DEVICE_CONFIG_STM32_FRAM_FILE fram.bin
DEVICE_CONFIG_STM32_SDCARD_IMAGE sd.img
DEVICE_CONFIG_STM32_ACTUATOR_FILE actuators.txt
```

On STM32, `DEVICE_CONFIG_STM32_BOARD` selects only the SoC profile: `fmu-v5`
for STM32F7 and `fmu-v6c` for STM32H7. The devices and wiring come from the
DTB. Pixhawk 6C uses `fmu-v6c` with `boards/pixhawk6c/pixhawk6c.dtb`.
The NUCLEO boards run Zephyr applications without this key; their complete
`device_config.txt` and memory map are written by athrill-target-stm32
`examples/zephyr/run.sh`.

A Hakoniwa run uses the `-hakoniwa` DTB, the plugin mapping from section 4,
and the `HAKO_SENSOR_DEVICE_*` keys described in this repository's
`docs/configuration.md`. Erbium uses `boards/erbium/erbium.dtb`; its UART
input file and TCP port are the RISC-V target's `DEVICE_CONFIG_ERBIUM_*` keys.

On successful startup, Athrill prints one graph line with the DTB's SHA-256
and size. The checked-in blobs produce:

| DTB | Startup line |
| --- | --- |
| `boards/pixhawk4/pixhawk4.dtb` | `DEVICE_TREE sha256=8f74cfa490e65ea82cfa160cf61a5a9fca7853b2b6ad7f9c1ef57c54698f75b4 size=26732` |
| `boards/pixhawk4/pixhawk4-hakoniwa.dtb` | `DEVICE_TREE sha256=2c0dfcc6102752ba0b0c7c0f53d1653ce0b8ecdc8b395c8aecd79b9be21a5f18 size=26845` |
| `boards/pixhawk4/pixhawk4-hakoniwa-dshot.dtb` | `DEVICE_TREE sha256=136059ed6dbb3ae74a9444044cd196e547678b17f6bdcc3ca63a035596957838 size=27173` |
| `boards/pixhawk4/pixhawk4-hakoniwa-dshot-asset.dtb` | `DEVICE_TREE sha256=9f90732e622c208d03eccaff354ad554ff4196df76c9d2c4a5cd1ca38a48179d size=27157` |
| `boards/pixhawk6c/pixhawk6c.dtb` | `DEVICE_TREE sha256=b7d74b33a3351da5466a888562e65ae9ed1f27c273e1d57a9d8acc97a9f7e435 size=31479` |
| `boards/pixhawk6c/pixhawk6c-hakoniwa.dtb` | `DEVICE_TREE sha256=65bbe933c5fa9170ebf2680e6a38f925e92b46d71774b5356829c1a3ba1e8fa2 size=31592` |
| `boards/pixhawk6c/pixhawk6c-hakoniwa-dshot.dtb` | `DEVICE_TREE sha256=861cab02e664725abf220108e3d99be9d577ccce80bda1daa3bf646f6ce0c235 size=31920` |
| `boards/nucleo-f767zi/nucleo-f767zi.dtb` | `DEVICE_TREE sha256=ac788811a44db3b79de4a07d370ebfc2b2e640828b5d5b411c5535e942a3cc30 size=29779` |
| `boards/nucleo-h743zi/nucleo-h743zi.dtb` | `DEVICE_TREE sha256=f14668b555edd421fe21b99294b854a47c676fd7d19c1f7730de2102b6f10c0f size=34742` |
| `boards/erbium/erbium.dtb` | `DEVICE_TREE sha256=74d0308a9d6ded43a601f10e6b6be893b77acb5bee4a89259b111a15ee1afda8 size=1969` |
| `boards/erbium/erbium-hakoniwa.dtb` | `DEVICE_TREE sha256=1f27925e82d2a2441860445af2747aff41544a94dd7376e30305f16dcbd8176f size=2097` |

Each present host-only value is then logged as
`DEVICE_TREE_HOST sha256=... key=... value=...`, followed by one stable
`DEVICE_MODEL` line per instantiated model with its path, matched compatible,
provider, model name, and version. Require the startup hash to equal both the
board README and a fresh `sha256sum` of the file. A mismatch means the run did
not use the reviewed DTB.

## 6. Check the board

Do not accept a new board because it merely boots. Check it from allocation to
flight:

1. Generate board-allocation expectations from the reviewed board definition
   and keep them as a board test. Assert every enabled MMIO range and IRQ, each
   SPI chip-select and I2C address, every DMA request, GPIO line, UART child,
   SD host, and ordered PWM channel. Keep the expected hardware facts visible
   in the test so it can catch an incorrect DTS rather than reproducing it.
   Pixhawk 6C tests must include H7 TIM15, TIM16, and TIM17 IRQs 116, 117, and
   118.
2. Run the framework and protocol tests:

   ```bash
   set -eu
   cmake -S . -B build-test -DCMAKE_BUILD_TYPE=Debug
   cmake --build build-test -j
   ctest --test-dir build-test --output-on-failure
   ```

3. Add representative chip tests. Check identification and reset registers,
   one write/read sequence, interrupt behaviour, and a known physical sample
   encoded into the datasheet register format. For Pixhawk 6C, cover the
   ICM-42688-P and both BMI055 dies as well as H7-only SPI, DMAMUX/BDMA, and
   SDMMC v2 front ends.
4. If the board replaces an existing implementation (the Pixhawk boards
   replaced C-built boards, and Erbium replaced the RISC-V target's C
   devices), run the same firmware with the same host configuration, initial
   F-RAM, SD image, and sensor input on both. Compare instruction counts, console output, trace records, F-RAM,
   the complete SD image, and flight logs. For Pixhawk 6C, require the
   60-virtual-second in-process PIL trace to be identical for PX4 and
   ArduCopter and report the first differing record if it is not.
5. Boot each supported firmware and then fly the full Hakoniwa scenario. Check
   sensor and GPS timing, arming, actuator ordering, takeoff, hover, landing,
   and deterministic reruns.

A board pull request should contain the DTS, rebuilt DTB, board README with
the pinned upstream revision and SHA-256, provenance and licence notes, any
new bindings or models, and the allocation and representative-behaviour
tests. Its description should state what the code does and report the exact
test, equivalence, boot, and flight results. Include the firmware revisions,
DTB hash, model versions, host inputs, instruction counts, and artifact hashes
needed to reproduce the comparison. Do not rely on private paths, unpublished
sources, or tracking references.
