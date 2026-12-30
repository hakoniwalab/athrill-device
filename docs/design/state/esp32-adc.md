# A/D converters of the ESP32-C3 and the ESP32-S3

Code: `src/models/esp32_adc.c`. Manuals: "ESP32-C3 Technical Reference Manual" 1.4, chapter 34, and "ESP32-S3 Technical Reference Manual" 1.8,
chapter 39 (TRM); offsets, writable bits and reset values: Espressif's `esp32c3.svd` and `esp32s3.svd`.
Tests: `tests/state/esp32_adc.c`, `tests/test_esp32_adc.c`.

Two converters of 12 bits. A program starts one conversion and waits for its end. On the ESP32-C3 it does so in the block APB_SARADC, on the
ESP32-S3 in the block SENS. Scanning with a timer and DMA is not there.

## 1. Parameters P

| Name | From | ESP32-C3 | ESP32-S3 |
|---|---|---|---|
| chip | `compatible` | `espressif,esp32c3-saradc` | `espressif,esp32s3-sens-adc` |
| `base` | `reg` | APB_SARADC, 0x400 bytes or more | SENS, 0x40 bytes, SAR_READER1_CTRL to SAR_POWER_XPD_SAR |
| `irq?` | `interrupts` | a node without the property has none | none |
| channels | chip | converter 0: 0 to 4, converter 1: 0 | 0 to 9 each |
| `in[u][c]` | `io-channels` | tuple c for converter 0, 5 for converter 1. An empty slot, missing tuple or failed input: 0 V | tuple 10 u + c, same zero rule |
| `src` | `athrill,clock-frequencies` | APB and PLL in Hz, 80000000 and 240000000 | RTC_FAST_CLK, 17500000 |
| `full[a]` | `athrill,full-scale-microvolt`, four values or no property | the voltage that is 4096 at the attenuation a: 1100000 1466667 2200000 4400000 without it, TRM: Vref / k | the same |
| `rate` | the target | clocks in a second | |

`u` is a converter, 0 or 1; `v(u,c)` the voltage of its input in microvolts, asked for when a conversion ends.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `kept[]` | u32 | the registers of table K |
| `raw`, `ena` | bits 0xFC000000 | ESP32-C3: interrupts seen and switched on. Else 0 |
| `data[u]` | u17, on the ESP32-S3 u16 | the last result |
| `done[u]` | bit | ESP32-S3: DONE_SAR. Else 0 |
| `due[u]` | u64 | the clock at which the conversion ends, 0 without one |
| `chan[u]`, `att[u]` | u4, u2 | of the conversion under way, else 0 |
| `irq` | bit | the line, as told last |

Table K is every register of the block that the SVD has as writable, with its bits and reset value, except INT_ENA, INT_CLR and the parts below. A write
to one of them has no other effect than Q01 shows, except:

| ESP32-C3 | | ESP32-S3 | |
|---|---|---|---|
| ONETIME_SAMPLE 0x20 | 24:23 attenuation, 28:25 channel, 29 START, 30 converter 1, 31 converter 0 | MEASn_CTRL2 0xC, 0x30 | 15:0 data, 16 DONE, 17 START, 18 START_FORCE, 30:19 EN_PAD, 31 EN_PAD_FORCE |
| CTRL 0x0 | 14:7 SAR_CLK_DIV | ATTENn 0x14, 0x38 | 2 bits for each channel |
| CTRL2 0x4 | 9, 10 invert the data of converter 0, 1 | READERn_CTRL 0x0, 0x24 | 7:0 SAR_CLK_DIV, 28 or 29 invert |
| CLKM_CONF 0x54 | 7:0 NUM, 13:8 B, 19:14 A, 22:21 CLK_SEL | | |

Table K in saved order:

| ESP32-C3 offset | Mask | Reset | ESP32-S3 offset | Mask | Reset |
|---|---|---|---|---|---|
| 0x00 | 0xD883FFC3 | 0x40038240 | 0x00 | 0x37FC00FF | 0x20040002 |
| 0x04 | 0x01FFF7FF | 0x0000A1FE | 0x08 | 0xFF000000 | 0 |
| 0x08 | 0xFC000000 | 0 | 0x0C | 0xFFFE0000 | 0 |
| 0x0C | 0x00FFFFFF | 0x00FF0808 | 0x10 | 0x80000000 | 0 |
| 0x18 | 0x00FFFFFF | 0 | 0x14 | 0xFFFFFFFF | 0xFFFFFFFF |
| 0x1C | 0x00FFFFFF | 0 | 0x18 | 0xFFFFFFFF | 0x000A000A |
| 0x20 | 0xFF800000 | 0x1A000000 | 0x1C | 0xFFFF007F | 0x000A0000 |
| 0x24 | 0x00001FFC | 0x00000900 | 0x20 | 0x0FFFFFFF | 0x007338F3 |
| 0x28 | 0x83FC0000 | 0x03740000 | 0x24 | 0x67FF00FF | 0x40050002 |
| 0x34 | 0x7FFFFFEF | 0x0003FFED | 0x2C | 0xFFFFFFF8 | 0x07020200 |
| 0x38 | 0x7FFFFFEF | 0x0003FFED | 0x30 | 0xFFFE0000 | 0 |
| 0x3C | 0xC8000000 | 0 | 0x34 | 0xF0000000 | 0 |
| 0x50 | 0xC000FFFF | 0x000000FF | 0x38 | 0xFFFFFFFF | 0xFFFFFFFF |
| 0x54 | 0x007FFFFF | 4 | 0x3C | 0xE0000000 | 0 |
| 0x58 | 0x007FE000 | 0x00018000 |  |  | |
| 0x5C | 0x0000FFFF | 0x00004002 |  |  | |
| 0x60 | 0x0001FFFF | 0x00008000 |  |  | |
| 0x3FC | 0xFFFFFFFF | 0x02007171 |  |  | |

### Worked out

```text
code(u)   = min(4095, v(u, chan) * 4096 / full[att])            rounded down; 0 for a channel that is not there; 4095 - code when inverted
sar(u)    = ESP32-C3 : the clock of CLKM_CONF / max(SAR_CLK_DIV, 2).  ESP32-S3 : src / max(SAR_CLK_DIV, 2)
            CLKM : CLK_SEL 1 : PLL / (NUM + 1 + B / A), B / A = 0 for A = 0.  Else APB
length(u) = ceil(25 * rate / sar(u))                            TRM: 25 clocks a sample
```

### Conditions

| | |
|---|---|
| C01 | each value has only its bits, `data` <= 4095 |
| C02 | `irq` = (`raw & ena` <> 0) |
| C03 | `due[u]` = 0 : `chan`, `att` = 0. ESP32-S3: `due[u]` > 0 : `done[u]` = 0 |
| C04 | what the other chip has only is 0 |

## 3. F

```text
Z01  reset : kept as table K, all else 0. irq := 0 -> the line if it was high
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
A02  before a read and a write : T01
Q01  read table K : the register. ESP32-C3 : INT_ENA 0x40, INT_RAW 0x44, INT_ST 0x48 = raw & ena, 1_DATA 0x2C, 2_DATA 0x30 = data. ESP32-S3 : DONE and data in
     MEASn_CTRL2. Other places : 0
W01  write table K : its bits
W02  ESP32-C3, ONETIME_SAMPLE : START from 0 to 1 : for each u that bit 31 - u chooses G01(u, 28:25, 24:23)
W03  ESP32-S3, MEASn_CTRL2 : START from 0 to 1 and START_FORCE : c := the lowest bit of EN_PAD, 15 without one. G01(u, c, 2 bits of ATTENn at 2 c)
W04  INT_ENA : its bits.  INT_CLR : raw := raw without the bits of v.  Then I01
G01  for a unit u, a channel c and an attenuation a, written G01(u,c,a) : chan, att := c, a. done := 0. due := min(2^64 - 1, t + length(u)). A conversion under way is given up
T01  for each u with 0 < due <= t : data := code(u). due, chan, att := 0. ESP32-C3 : raw (31 - u) := 1. ESP32-S3 : done := 1. Then I01
I01  irq := (raw & ena <> 0) -> the line if it changed and there is a line; in a write with a line change -> the end of the batch once, after the write
T02  the next tick : the smaller due, or none
```

A program that waits in a loop for DONE sees it by A02, without a tick in between.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside, all bits into each register, both chips | X |
| F02 | 0, half, full and more than full at each attenuation, inverted, with the TRM's `full` and with others | code |
| F03 | the end of a conversion at rates 160 and 240 MHz with three dividers | at its clock, not one earlier |
| F04 | both converters at once, each with its channel; an empty input; a channel that is not there | two results; 0; 0 |
| F05 | START written as 1 again, and 0 and 1 while it converts | nothing; from the beginning |
| F06 | the voltage changes while it converts | the one at the end |
| F07 | the interrupt, cleared, switched on late | the line |
| F08 | a tick that comes late, and a read before it | the same data |
| F09 | reset while it converts | nothing comes |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: one and both converters under way, a result that is not read, the interrupt high.

## 5. Comparison with the code

X as in 2.

In `Esp32Adc`, `chip`, `base`, `size`, `src`, `rate`, `has_line` and `inputs` give P. The target, resource and line links
come from the start. The runtime keeps the next tick. A new deadline asks it to tick again.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | code | The chip's curve bends near the ends, and its calibration is in the eFuses. F: a straight line. The TRM's end differs from the one that ESP-IDF expects of a chip with empty eFuses: hence `full` in P |
| O2 | W03 | More than one bit in EN_PAD. F: the lowest |
| O3 | Q01 | Bits 16:12 of the ESP32-C3's data. F: 0 |

### Simplifications

- Scanning: pattern table, timer, filters, thresholds and DMA are only kept, with a message when the timer is switched on. ESP-IDF's bootloader switches it on at each start, as a source of random numbers. It takes no samples from here, so that message is harmless.
- The temperature sensor, the arbiter and the converter's power are only kept.
