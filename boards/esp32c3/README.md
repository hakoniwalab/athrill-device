# ESP32-C3

A first description of Espressif's ESP32-C3 for the RISC-V target of Athrill, built with `-DRISCV_XLEN=32 -DRISCV_ESP32C3=ON`. It is under
construction: only the two UARTs are here. There is no interrupt controller, timer, GPIO, flash or radio yet, so ESP-IDF programs do not start.

| File | What it is |
|---|---|
| `esp32c3.dtsi` | the chip: addresses from the ESP32-C3 Technical Reference Manual 1.4 |
| `esp32c3.dts` | a board with a terminal on UART0 |
| `esp32c3.dtb` | the same for Athrill |

The CPU is the target's. The RAM is in `memory.txt`. SRAM 1 is there twice, as on the chip: Athrill makes one memory of the two.

```text
RAM, 0x4037C000, 400, X
RAM, 0x3FC80000, 384
```

`device_config.txt`:

```text
DEVICE_CONFIG_DEVICE_TREE <path>/esp32c3.dtb
DEVICE_CPU_FREQ 160
```

The UART: [its specification](../../docs/design/state/esp32c3-uart.md), with what is not modelled.

## Making the DTB

From the top directory, with GNU `cpp` and `dtc` 1.7.x:

```sh
mkdir -p build
cpp -nostdinc -undef -x assembler-with-cpp boards/esp32c3/esp32c3.dts > build/esp32c3.pre.dts
dtc -I dts -O dtb -o boards/esp32c3/esp32c3.dtb build/esp32c3.pre.dts
```
