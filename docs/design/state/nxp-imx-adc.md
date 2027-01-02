# NXP i.MX ADC

The A/D converter of the i.MX RT1064 (`nxp,imx-adc`), started by software: one conversion for each write of HC0, as PX4 and NuttX do.
Code in `src/models/nxp_imx_adc.c`, which gives the addresses, bits and numbers, and `src/models/athrill_adc_impl.h`, which does the work.
Tests in `tests/test_nxp_imx_adc.c` and `tests/adc/`, and for the shared code `tests/test_athrill_adc_common.c`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause), NuttX's `imxrt_adc_ver1.h` and `.c` (Apache-2.0) and PX4's ADC driver (`imxrt/adc/adc.cpp`, BSD-3-Clause).
The reference manual was not used. What these leave open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` 0 | starts on a word boundary, at least 0x5c bytes |
| P02 `irq` | `interrupts` | one line. Required |
| P03 clock | `clock-frequency` | the IPG clock in Hz. Required, not 0 |
| P04 reference | `athrill,adc-reference-microvolt` | 1000000 to 5000000, 3300000 without it |
| P05 inputs | `athrill,adc-channel-microvolts` | pairs of a channel, 0 to 15, and the voltage at its pin in microvolts, after any divider. Each channel at most once. A channel that is not named has 0 V |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `regs` | 12 x u32 | what the registers keep, in the order of their addresses: HC0 to HC7, CFG, GC, CV, CAL. GC is without the bit CAL |
| `failed` `done` | bool | GS.CALF and HS.COCO0 |
| `data` | u32, 0 to 4095 | R0 |
| `busy` | 0 to 2 | 0 nothing, 1 a conversion, 2 a calibration |
| `due` | u64, only if `busy` is not 0 | when it is over, in clocks of the target |

| Condition | |
|---|---|
| C01 | CFG has ADICLK 0 or 1, MODE 0 to 2, REFSEL 0 and ADTRG 0. GC has DMAEN, ACFE and ADCO 0. HC0 has ADCH 0 to 15, 25 or 31 |
| C02 | refused in an image: a bit that the table of chapter 3 does not keep, CAL in GC, a register that breaks C01, `done` while `busy` is not 0, and `busy` 1 with ADCH 31 |
| C03 | the interrupt line is high exactly while `done` and HC0.AIEN are both 1 |

## 3. Behaviour F

| Register | At | Keeps |
|---|---|---|
| HC0 to HC7 | 0x00 + 4n | ADCH 0 to 4, AIEN 7 |
| HS | 0x20 | nothing. Reads COCO0 in bit 0, the others as 0. A write has no effect |
| R0 | 0x24 | `data`. A write has no effect |
| R1 to R7 | 0x28 to 0x40 | nothing, read as 0. A write has no effect |
| CFG | 0x44 | ADICLK 0 and 1, MODE 2 and 3, ADLSMP 4, ADIV 5 and 6, ADLPC 7, ADSTS 8 and 9, ADHSC 10, REFSEL 11 and 12, ADTRG 13, AVGS 14 and 15, OVWREN 16 |
| GC | 0x48 | ADACKEN 0, DMAEN 1, ACREN 2, ACFGT 3, ACFE 4, AVGE 5, ADCO 6. CAL 7 reads as 1 while a calibration runs |
| GS | 0x4c | reads ADACT 0, 1 while `busy` is not 0, and CALF 1. AWKST 2 reads as 0 |
| CV | 0x50 | 0 to 11, 16 to 27 |
| OFS | 0x54 | nothing, reads as 0 |
| CAL | 0x58 | 0 to 3 |

The numbers after a name are its bits. Other bits of a write are ignored. After a reset HC0 to HC7 are 0x1f, CFG is 0x200, and everything else is 0.

```text
Z01  reset from outside : the values after a reset, nothing runs, I02
A01  aligned accesses of 4 bytes at the addresses of the table.  Others return -1 and change nothing
A02  before each access that A01 takes, also one that is refused later : H01 up to now, I02.  After it, also after a read : I02
R01  a read of R0 gives `data`, and then `done` := 0
W01  write HC0 : if C01 would not hold, it returns -1 and changes nothing.  Else E01, keep the bits, `done` := 0,
     and with an ADCH other than 31 a conversion begins : `busy` := 1, `due` := now + T01
W02  write HC1 to HC7, CV, CAL : keep the bits
W03  write CFG : if C01 would not hold, it returns -1 and changes nothing.  Else E01 and keep the bits
W04  write GC : if C01 would not hold, it returns -1 and changes nothing.  Else E01 and keep the bits but CAL,
     and with CAL a calibration begins : `done` := 0, `busy` := 2, `due` := now + T02
W05  write GS : a 1 in bit 1 clears CALF.  What runs goes on
W06  write OFS : a 1 in the bits 0 to 12 returns -1 and changes nothing
E01  what runs is given up : `busy` := 0.  A calibration that is given up sets CALF.  R0 and `done` stay
T01  a conversion takes 3 + n * (b + s) clocks of the converter.  n is 4, 8, 16, 32 for AVGS 0 to 3 with AVGE 1, and 1 with AVGE 0.
     b is 17, 21, 25 for MODE 0 to 2.  s is 3, 5, 7, 9 for ADSTS 0 to 3 with ADLSMP 0, and 13, 17, 21, 25 with ADLSMP 1
T02  a calibration takes 10000 clocks of the converter
T03  the clock of the converter is P03 divided by 1 or 2 for ADICLK 0 and 1, and by 1, 2, 4, 8 for ADIV 0 to 3.
     A time is in whole clocks of the target, rounded up
H01  if `busy` is not 0 and `due` is not after now : `data` := V01 after a conversion and 0 after a calibration, `done` := 1, `busy` := 0
V01  with m = 256, 1024, 4096 for MODE 0 to 2 : channel 25 gives m - 1.  Another gives its voltage * m / P04, rounded down, at most m - 1
I01  a tick : H01, I02.  While the interrupt line is high, it is raised again when no handler is active, also in the tick where I02 has told it, and the next tick is 1 clock later.
     Else the next tick is at `due`, or there is none.  The contract is a deadline
I02  when C03 changed, the line is told
B01  restore : X.  Nobody is told.  The level that was told is C03
```

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | How long a calibration takes | T02. The number is ours. Software that waits for the end sees no difference |
| U2 | How long a conversion takes beyond the time for the sample, which the register description gives | T01. The numbers are ours. PX4 gives up after 30 microseconds, and its conversions take about 1.3, or 5.2 with four samples |
| U3 | What a write to a register does to a conversion that runs | HC0, CFG and GC give it up, the others do not touch it |
| U4 | What clears COCO0 | A read of R0, a write of HC0 and the start of a calibration |
| U5 | R0 and COCO0 after a calibration | 0 and 1. PX4 and NuttX ask for COCO0 |
| U6 | CALF | Only a calibration that is given up sets it. None fails by itself |
| U7 | CAL after a calibration | As before. There is no error to correct |
| U8 | OVWREN, ADLPC, ADHSC, ADACKEN, ACREN, ACFGT, CV | Kept, no effect |

## 5. Left out

Start by hardware and with it HC1 to HC7 and the ADC_ETC, conversions without an end, comparing, DMA, the asynchronous clock, an offset, and the internal channels other than 25.
A program that asks for one of them by HC0, CFG, GC or OFS gets a bus fault at that access.
