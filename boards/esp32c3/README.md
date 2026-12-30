# ESP32-C3

Espressif's ESP32-C3 with 4 MB of flash and a terminal on UART0, for the RISC-V target of Athrill built with `-DRISCV_XLEN=32 -DRISCV_ESP32C3=ON`.
The chip's own mask ROM, the ESP-IDF v5.4.1 bootloader and the official image of AtomVM v0.6.6 run on it unchanged and print `hello_world`.
How to start: [README of athrill-target-riscv](https://github.com/hakoniwalab/athrill-target-riscv#esp32-c3-cpu).

| File | What it is |
|---|---|
| `esp32c3.dtsi` | the chip: addresses from the ESP32-C3 Technical Reference Manual 1.4 |
| `esp32c3-registers.dtsi` | system registers and blocks that keep what is written |
| `esp32c3.dts` | the board |
| `esp32c3.dtb` | the same for Athrill |
| `esp32c3-wifi.dtsi` | Wi-Fi, for a board that wants it |
| `esp32c3-wifi.dts`, `esp32c3-wifi.dtb` | the board with Wi-Fi beside an access point |

`device_config.txt`:

```text
DEVICE_CONFIG_DEVICE_TREE <path>/esp32c3.dtb
DEVICE_CONFIG_FLASH_main <path>/flash.bin
DEVICE_CPU_FREQ 160
DEBUG_FUNC_ENABLE_SKIP_CLOCK 1
```

The CPU, its memory and the interrupt matrix's registers are the target's.

## What is there

| Part | |
|---|---|
| [UART0, UART1](../../docs/design/state/esp32c3-uart.md) | FIFOs, baud rate, interrupts |
| [Flash](../../docs/design/state/esp32c3-flash.md) | a SPI NOR chip, SPI1, the cache registers and the MMU. The image is read from a file, and writes stay in memory |
| [Interrupt matrix](../../docs/design/state/esp32c3-intmtx.md) | 62 sources, 31 interrupts with priorities |
| [System timer](../../docs/design/state/esp32c3-systimer.md) | the tick of FreeRTOS and `esp_timer` |
| [System registers](../../docs/design/state/esp32c3-system.md) | CPU clock selection and divider |
| [RTC controller](../../docs/design/state/esp32c3-rtc-cntl.md) | 48-bit timer, alarm, RTC watchdog and reset causes |
| [Timer groups](../../docs/design/state/esp32c3-timg.md) | timers, watchdogs, measurement of the slow clocks |
| [SHA](../../docs/design/state/esp32c3-sha.md) | without DMA |
| [GPIO](../../docs/design/state/esp32-gpio.md) | 22 pins with pulls, open drain, interrupts, the GPIO matrix and the IO MUX. GPIO 9 is high at the reset: start from the flash |
| [LEDC](../../docs/design/state/esp32-ledc.md) | six PWM channels, with fades. The GPIO matrix puts them on pins |
| [DMA](../../docs/design/state/esp32-gdma.md) | copies in memory, and the streams of the parts that name it in `dmas` |
| [SPI2](../../docs/design/state/esp32-spi.md) | the master, with DMA. Chips are children of the node `spi2`. Without one a read gives FF |
| [ADC](../../docs/design/state/esp32-adc.md) | single conversions of a voltage that another model gives, `io-channels` of the node `adc`. Without one an input has 0 V |
| [I2C](../../docs/design/state/esp32-i2c.md) | the master, for chips that are children of the node `i2c0`. Its two signals are not on the pins |

The CPU starts at 20 MHz from the 40 MHz crystal. Firmware can select the
divided crystal, the divided 17.5 MHz RC_FAST clock or the PLL at 80 or
160 MHz. The optional ABI 1.39 target hook applies the rate from the next
instruction. `DEVICE_CPU_FREQ` sets the timebase.

The timer groups route their watchdog resets through RTC_CNTL. CPU restarts
need the target's ABI 1.38 hook. Core resets keep RTC registers. The RTC
timer continues through CPU, core and system resets.

A button is a `gpio-keys` node with `gpios = <&gpio 9 1>`, as on the [EV3](../lego-ev3/README.md#buttons). GPIO 4 to 7 belong to JTAG after a reset, on the
chip as here: AtomVM needs `gpio:init/1` before it uses them.

## Wi-Fi

**This Wi-Fi has no password, by design. Take the password out of the Wi-Fi settings of your program**, and it joins. With AtomVM:

```erlang
network:start([{sta, [{ssid, <<"myssid">>}, {psk, <<>>}]}])
```

Keep the empty `psk`: AtomVM v0.6.6 crashes at the start of Wi-Fi if it is missing. If a program still has a password, it does not join, and the simulator says so.

`esp32c3-wifi.dtb` has an access point `myssid` on channel 6, without a password. A small computer behind it gives the address 192.168.77.2 and returns what it gets by
ping, and on port 7 of UDP and TCP. All of it is in the simulation, so each run is the same. Name, channel and that computer are in
`esp32c3-wifi.dts`.

To reach the host instead, add this line to `device_config.txt`, and run `tools/ethernet_user.py 127.0.0.1:7760` beside it. Then keep the time of the host, `DEBUG_FUNC_REAL_TIME 1`,
or the answers seem late to the program.

```text
DEVICE_CONFIG_WIFI_TCP_PORT 7760
```

The registers of the radio are not in any manual. The model knows what one program does with them, and
[its specification](../../docs/design/state/esp32-wifi.md) says for each line how it is known, and what is a guess. There is no 802.11n, and the chip cannot be
an access point. The model says so once if a program tries.

## What is not there

- **RTC**: sleep, brown-out and the 32 kHz watchdog are registers only. The super watchdog never expires.
- **Wi-Fi**, unless the board has it: below. **Bluetooth**, the PLL, RMT, TWAI, I2S, USB, AES, RSA and HMAC.
- **Memory protection** by the SENSITIVE registers is kept, not enforced.

Some addresses are not in the manual: ESP-IDF switches the radio off and sets the PLL through them. That such a register only keeps its value is a guess.
The eFuses say chip v0.3 and hold a MAC address made up here, 02:00:00:00:00:01, and :10 with Wi-Fi.

## Making the DTB

From the top directory, with GNU `cpp` and `dtc` 1.7.x:

```sh
mkdir -p build
cpp -nostdinc -undef -x assembler-with-cpp boards/esp32c3/esp32c3.dts > build/esp32c3.pre.dts
dtc -I dts -O dtb -o boards/esp32c3/esp32c3.dtb build/esp32c3.pre.dts
```
