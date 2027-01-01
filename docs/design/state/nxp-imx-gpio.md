# NXP i.MX GPIO

The i.MX RT1064 GPIO controller (`nxp,imx-gpio`) has 32 pins per node.
Code in `src/models/nxp_imx_gpio.c`. Tests in `tests/gpio/gen/nxp_imx_gpio_snapshot.h` and `tests/gpio/gen/nxp_imx_gpio_glue.h`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause) and NuttX's `imxrt_gpio.c`, `imxrt_gpioirq.c` and RT106x GPIO and memory map headers (Apache-2.0).

## 1. Connections

P01. The first `reg` starts on a word boundary and covers at least 0x90 bytes. Each node supplies pins 0–31, with the pin in the first GPIO cell. The controller uses physical levels.

P02. Interrupt index 0 covers pins 0–15 and index 1 covers pins 16–31. GPIO6–9 at 0x42000000, 0x42004000, 0x42008000 and 0x4200c000 may each have a single interrupt covering all 32 pins. The board supplies the interrupt numbers.

## 2. State

The external sample, output latch, output enables, pending bits, interrupt mask, ICR1, ICR2 and EDGE_SEL are eight 32-bit words. The effective levels, detection masks and asserted lines follow from those words and the connections.

## 3. Rules

| Rule | Offset | Operation |
|---|---|---|
| A01 | 0x0000–0x3fff | Only aligned 32-bit accesses succeed. Outside the window, a bad size or an unaligned address returns -1. |
| A02 | gaps | Reads return zero. Writes have no effect. |
| Z01 | reset | Clear all registers and pending bits, release outputs and lower interrupts. Keep the external sample. |
| D01 | 0x00 DR | A write replaces the latch. A read gives the pin levels. |
| D02 | 0x04 GDIR | A one drives the latch bit. A zero selects the external sample. |
| D03 | 0x08 PSR | Read the pin levels. Ignore writes. |
| D04 | 0x84 DR_SET | Set latch bits selected by ones. |
| D05 | 0x88 DR_CLEAR | Clear latch bits selected by ones. |
| D06 | 0x8c DR_TOGGLE | Invert latch bits selected by ones. |
| D07 | write-only aliases | Reads return zero. All latch writes include pins currently configured as inputs. |
| E01 | 0x0c ICR1 | Use two bits per pin in ascending order, starting with pin 0 in bits 1–0. |
| E02 | 0x10 ICR2 | The same for pins 16–31. |
| E03 | 0x1c EDGE_SEL | A one selects both edges for that pin and overrides its ICR field. |
| E04 | ICR codes | 0 selects low, 1 high, 2 rising and 3 falling. |
| E05 | events | Compare levels before and after a change for edges. Latch matching edges and active levels in ISR. Configuration changes preserve pending bits. |
| I01 | 0x14 IMR | A one enables delivery. Each line is high whenever any of its pins has both IMR and ISR set. |
| I02 | 0x18 ISR | Read pending bits. Write ones to clear. A still-active level sets its bit again immediately. |
| I03 | delivery | Report changes immediately. While high, check again each clock and raise the line again when the handler is inactive. Request a tick when a line rises. With both lines low there is no deadline. |
| O01 | pins | Publish changed outputs and direction changes together. An external drive under an output updates the sample and republishes the driven level. |
| B01 | restore | Restore the eight words and rebuild detection and interrupt conditions without issuing new events. |

## 4. Open points and choices

| | Open point | Choice |
|---|---|---|
| U1 | DR reads on inputs | Return the sampled level, following the NuttX input path. PSR always gives the effective level. |
| U2 | Sampling and pad contention | Use instantaneous digital levels. The latch wins while driving. There is no pad multiplexer, pull or synchronizer delay. |
| U3 | Masked detection and level timing | Collect events independently of IMR. Evaluate levels after each effective input change and register write, including a clear. Reset itself creates no events. |
| U4 | Interrupts on output pins | Use the same level changes as for inputs, including direction changes. |
| U5 | Subword accesses and alias reads | Accept only words, as used by the driver. Read write-only aliases as zero. |
| U6 | Shared interrupt across fast banks | Each node reports its own condition on the supplied line. The target handles shared delivery. Individual GPIO1 interrupts and extra GPIO blocks are outside this model. |
| U7 | Window beyond the last register | Use the 16 KiB spacing from the memory map. The bus limits accesses to the region supplied by the board. |
