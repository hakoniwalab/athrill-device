# AM1808 board

This board is compatible with LEGO(R) MINDSTORMS(R) EV3; LEGO is a trademark of the LEGO Group, which does not sponsor this.

`ev3.dtb` was built from this directory with dtc 1.7.2 and
`dtc -I dts -O dtb -o ev3.dtb ev3.dts`:

```text
ca8aedaf1eec9c369716bb67561299c1a5bacc311a63b44457e9c59baae35c9b  ev3.dtb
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
The board test exercises those pins through the GPIO registers. The wiring
and the 10 MHz child frequency limit still need checking against the program.
Set [DEVICE_CONFIG_LCD_FILE](../../docs/configuration.md#am1808-lcd) to save
the display as a PGM.

MMCSD0 reports an empty FIFO and a response timeout for commands expecting
a card. MMCSD0, McASP, USB, PRUSS, PWM and capture use register blocks.
