# AM1808 board

This board is compatible with LEGO(R) MINDSTORMS(R) EV3; LEGO is a trademark of the LEGO Group, which does not sponsor this.

`ev3.dtb` was built from this directory with dtc 1.7.2 and
`dtc -I dts -O dtb -o ev3.dtb ev3.dts`:

```text
29b3203338e51fb1530bda5f902cb366646c4c8ff8e98666a0277727be3fb81b  ev3.dtb
```

The board includes [am1808.dtsi](../ti-am1808/am1808.dtsi). The ARM926 target
owns the CPU, the three memory regions and the interrupt controller. It
resolves each interrupt specifier to an AINTC input and samples FIQ and IRQ
through [athrill_aintc.h](../../include/athrill_aintc.h).

The assumed boot loader enables SPI0, ARM RAM, the CPU, DDR, UART1 and shared RAM.
The board uses a 300 MHz CPU, 24 MHz for timers 0 and 1, and 150 MHz for SYSCLK2
and ASYNC3. UART1 carries console channel 0. The image starts at 0xc0008000
in the 64 MiB DDR region. The other memory regions are 128 KiB of shared RAM
and 8 KiB of local RAM for the high vectors.

EDMA0 has two event queues and EDMA1 has one. Both provide 128 PaRAM sets.
The ARM receives region 0 completion and channel-controller error pulses on
inputs 11 and 12 for EDMA0 and 93 and 94 for EDMA1. The transfer controller
windows report idle. SPI0 uses SYSCLK2 and SPI1 uses ASYNC3. The SPI1 receive
and transmit events use EDMA0 channels 18 and 19.

The 178 × 128 ST7586S panel is on SPI1. The assumed wiring uses GP2[11] for
data/command, GP2[12] for active-low chip select and GP5[0] for active-low reset.
The board test exercises those pins through the GPIO registers. The program
uses them to initialize the panel and draw the console at 10 MHz.
Set [DEVICE_CONFIG_LCD_FILE](../../docs/configuration.md#am1808-lcd) to save
the display as a PGM. The [VNC screen](../../docs/configuration.md#vnc-screen)
shows the same pixels at four times the size by default.

MMCSD0 uses SYSCLK2, interrupts 16 and 17 and EDMA0 channels 16 (receive)
and 17 (transmit). MMCSD1 is disabled. Set
[DEVICE_CONFIG_SDCARD_IMAGE](../../docs/configuration.md#sd-card) to a writable
whole-card image. The board models no card-detect line. Without an image
the card gives no response.

The board selects the revision 2.2 SYSCFG behavior, with the kicker disabled
(SPRUH82C 10.2.2 and 10.5.4). USB, PWM and capture use register
blocks. USB reports completion of a controller soft reset on the first read.

## Input ports

An ADS7957 on SPI0 reads the ports' pins, the motor detection and the battery.
Ports 1 and 2 use UART1 and UART0. The kernel's own PRU program drives McASP
serializers as the UARTs of ports 3 (AXR4, AXR2) and 4 (AXR3, AXR1).
`DEVICE_CONFIG_EV3_SENSOR_1` to `_4` select `none`, `touch_1`, `touch_2`,
`colour`, `gyro` or `ultrasonic`. `DEVICE_CONFIG_EV3_MOTOR_A` to `_D` select
`none`, `large` or `medium`. `DEVICE_CONFIG_EV3_BATTERY_MV` is 8000 by default.
Without a robot, `DEVICE_CONFIG_EV3_INPUT_EVENTS` gives the values as
`<ms>:<name>:<value>` separated by commas, with the names `touch_1`, `touch_2`,
`reflected`, `ambient`, `red`, `green`, `blue`, `distance_mm`, `angle` and `rate`.

## Buttons

The display's `athrill,screen-input` points to `gpio-keys`. Each button drives
its GPIO input high when pressed and low when released. Use the labels below
in `DEVICE_CONFIG_BUTTON_EVENTS`.

| Viewer key | Label | GPIO | Line | Linux code |
| --- | --- | --- | ---: | ---: |
| Left arrow | left | GP6[6] | 102 | 105 |
| Right arrow | right | GP7[12] | 124 | 106 |
| Up arrow | up | GP7[15] | 127 | 103 |
| Down arrow | down | GP7[14] | 126 | 108 |
| Enter | centre | GP1[13] | 29 | 28 |
| Esc | back | GP6[10] | 106 | 1 |

Hold Back to open the kernel console. Hold Back, Left and Right together
to switch the brick off.
