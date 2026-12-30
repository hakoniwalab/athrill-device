# ESP32-S3

Espressif's ESP32-S3 with a terminal on UART0, for the Xtensa target of Athrill.
The chip's mask ROM loads a program from the flash and starts it. The ROM is Espressif's and not part of this repository; the target's README says how to get it.
The official image of AtomVM 0.6.6, made with ESP-IDF, runs `hello_world`. Programs that start at the reset vector run, too, with both cores.
How to start: [README of athrill-target-xtensa](https://github.com/hakoniwalab/athrill-target-xtensa#readme).

| File | What it is |
|---|---|
| `esp32s3.dtsi` | the chip: addresses from the ESP32-S3 Technical Reference Manual 1.8 |
| `esp32s3-registers.dtsi` | register blocks that only keep what is written |
| `esp32s3.dts` | the board |
| `esp32s3-wifi.dtsi`, `esp32s3-wifi.dts` | Wi-Fi, and a board with an access point |
| `esp32s3.dtb`, `esp32s3-wifi.dtb` | the boards for Athrill |

`device_config.txt`:

```text
DEVICE_CONFIG_DEVICE_TREE <path>/esp32s3.dtb
DEVICE_CONFIG_FLASH_main <image, at most 8 MiB>
DEVICE_CPU_FREQ 240
DEBUG_FUNC_ENABLE_SKIP_CLOCK 1
```

Without `DEVICE_CONFIG_FLASH_main` the flash is empty. The CPU, its memory with 32 MiB at 0x42000000 for the window of the flash, the registers of the interrupt matrix and the control of core 1 are the target's.

## What is there

| Part | |
|---|---|
| [UART0, UART1, UART2](../../docs/design/state/esp32c3-uart.md#7-the-esp32-s3) | FIFOs, baud rate, interrupts |
| [Interrupt matrix](../../docs/design/state/esp32s3-intmtx.md) | 99 sources, 32 interrupts for each core |
| [Control of core 1](../../docs/design/state/esp32s3-core1.md) | reset, clock and stall. Core 1 waits after a reset until core 0 starts it |
| [System timer](../../docs/design/state/esp32c3-systimer.md#6-the-esp32-s3) | two counters, three alarms |
| [Timer groups](../../docs/design/state/esp32c3-timg.md#6-the-esp32-s3) | two timers and a watchdog in each, measurement of the slow clocks |
| [GPIO](../../docs/design/state/esp32-gpio.md) | 45 pins with pulls, open drain, interrupts, the GPIO matrix and the IO MUX |
| [LEDC](../../docs/design/state/esp32-ledc.md) | eight PWM channels, with fades. The GPIO matrix puts them on pins |
| [DMA](../../docs/design/state/esp32-gdma.md) | five channels in each direction: copies in memory, and the streams of the parts that name it in `dmas` |
| [SPI2](../../docs/design/state/esp32-spi.md) | the master, with DMA. Chips are children of the node `spi2`. Without one a read gives FF |
| [ADC](../../docs/design/state/esp32-adc.md) | single conversions of a voltage that another model gives, `io-channels` of the node `adc`. Without one an input has 0 V |
| [I2C0, I2C1](../../docs/design/state/esp32-i2c.md) | the masters, for chips that are children of the nodes `i2c0` and `i2c1`. Their signals are not on the pins |
| [Flash](../../docs/design/state/esp32c3-flash.md#6-the-esp32-s3) | 8 MiB behind SPI1, and a window of 32 MiB through the address table. There is no cache |
| [RTC controller](../../docs/design/state/esp32c3-rtc-cntl.md#6-the-esp32-s3) | reset causes, the slow timer with its alarm, the RTC watchdog, registers that keep their value over a core reset |
| [Wi-Fi](../../docs/design/state/esp32-wifi.md) | only with `esp32s3-wifi.dtb`: an access point without a password, see below |
| [SHA](../../docs/design/state/esp32c3-sha.md#6-the-esp32-s3) | SHA-1, SHA-224 and SHA-256, without DMA |
| [System registers](../../docs/design/state/esp32c3-system.md#6-the-esp32-s3) | CPU clock selection and divider. Clocks, resets and power of the peripherals keep what is written and change nothing |

Each specification says what is not modelled. eFuses, RTC GPIO and I2C, APB_CTRL, SPI3, USB, the memory protection, the stack guard, the continuous conversions of the ADC, the touch sensor, the analog registers and those of the radio are register blocks. Every other register is missing: an access to it stops the simulator with the address.

## Wi-Fi

**This Wi-Fi has no password, by design. Take the password out of the Wi-Fi settings of your program**, and it joins. With AtomVM:

```erlang
network:start([{sta, [{ssid, <<"myssid">>}, {psk, <<>>}]}])
```

Keep the empty `psk`: AtomVM v0.6.6 crashes at the start of Wi-Fi if it is missing. If a program still has a password, it does not join, and the simulator says so.

Use `esp32s3-wifi.dtb` instead of `esp32s3.dtb`. The access point, the computer behind it and a cable to the host are those of the
[ESP32-C3](../esp32c3/README.md#wi-fi).

## Making the DTB

From the top directory, with GNU `cpp` and `dtc` 1.7.x:

```sh
mkdir -p build
cpp -nostdinc -undef -x assembler-with-cpp boards/esp32s3/esp32s3.dts > build/esp32s3.pre.dts
dtc -I dts -O dtb -o boards/esp32s3/esp32s3.dtb build/esp32s3.pre.dts
```

The same with `esp32s3-wifi`.
