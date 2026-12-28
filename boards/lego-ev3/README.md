# AM1808 board

This board is compatible with LEGO(R) MINDSTORMS(R) EV3; LEGO is a trademark of the LEGO Group, which does not sponsor this.

`ev3.dtb` was built from this directory with dtc 1.7.2 and
`dtc -I dts -O dtb -o ev3.dtb ev3.dts`:

```text
05d4c436ecb8c36dc25ddae05b8ea2dd921e02429c396f9d31b683e8ce2bec5b  ev3.dtb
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

The EDMA3, SPI, MMCSD, McASP, USB, PRUSS, PWM and capture windows provide
register storage only. The board can support kernel start-up register accesses.
LCD transfers and SD card detection need further device models.
