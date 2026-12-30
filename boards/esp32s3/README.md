# ESP32-S3

Espressif's ESP32-S3 with a terminal on UART0, for the Xtensa target of Athrill.
Programs that start at the reset vector run on it with both cores. The chip's mask ROM and the flash are not there yet, so no image of ESP-IDF starts.
How to start: [README of athrill-target-xtensa](https://github.com/hakoniwalab/athrill-target-xtensa#readme).

| File | What it is |
|---|---|
| `esp32s3.dtsi` | the chip: addresses from the ESP32-S3 Technical Reference Manual 1.8 |
| `esp32s3.dts` | the board |
| `esp32s3.dtb` | the same for Athrill |

`device_config.txt`:

```text
DEVICE_CONFIG_DEVICE_TREE <path>/esp32s3.dtb
DEVICE_CPU_FREQ 240
DEBUG_FUNC_ENABLE_SKIP_CLOCK 1
```

The CPU, its memory, the registers of the interrupt matrix and the control of core 1 are the target's.

## What is there

| Part | |
|---|---|
| [UART0, UART1, UART2](../../docs/design/state/esp32c3-uart.md#7-the-esp32-s3) | FIFOs, baud rate, interrupts |
| [Interrupt matrix](../../docs/design/state/esp32s3-intmtx.md) | 99 sources, 32 interrupts for each core |
| [Control of core 1](../../docs/design/state/esp32s3-core1.md) | reset, clock and stall. Core 1 waits after a reset until core 0 starts it |
| [System timer](../../docs/design/state/esp32c3-systimer.md#6-the-esp32-s3) | two counters, three alarms |
| [Timer groups](../../docs/design/state/esp32c3-timg.md#6-the-esp32-s3) | two timers and a watchdog in each, measurement of the slow clocks |

Each specification says what is not modelled. Every other register is missing: an access to it stops the simulator with the address.

## Making the DTB

From the top directory, with GNU `cpp` and `dtc` 1.7.x:

```sh
mkdir -p build
cpp -nostdinc -undef -x assembler-with-cpp boards/esp32s3/esp32s3.dts > build/esp32s3.pre.dts
dtc -I dts -O dtb -o boards/esp32s3/esp32s3.dtb build/esp32s3.pre.dts
```
