# NXP i.MX GPT

The general purpose timer of the i.MX RT1064 (`nxp,imx-gpt`): a 32-bit counter with three compare channels and one interrupt.
Code in `src/models/nxp_imx_gpt.c`. Tests in `tests/timer/gen/nxp_imx_gpt_snapshot.h` and `tests/timer/gen/nxp_imx_gpt_glue.h`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause), NuttX's `imxrt_gpt.h` (Apache-2.0) and PX4's high-resolution timer for this chip (`hrt.c`, BSD-3-Clause).
The reference manual was not used. What these leave open is in chapter 4.

It counts in free-run mode from the peripheral clock. What it leaves out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` | starts on a word boundary, a window of 0x4000 bytes, at least 0x28 |
| P02 `irq` | `interrupts` | index 0, one line for all causes. Required |
| P03 `hz` | `clock-frequency`, else the first of `clocks` | the peripheral clock as it reaches the timer, after the chip's own dividers. 1 Hz to 4 GHz. Required |
| P04 `rate` | the target | clocks of the machine in a second |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `cr` `pr` `ir` `ocr1` `ocr2` `ocr3` | u32 | what the registers keep |
| `status` | 6 bits | OF1, OF2, OF3, IF1, IF2, ROV. IF1 and IF2 stay 0 |
| `count` | u32 | the counter |
| `phase` | below PRESCALER + 1 | input clocks since the last count |
| `last` | u64 | input clocks since the start of the machine that are accounted for |

The level of the interrupt line follows from `status` and `ir`.

| Condition | |
|---|---|
| C01 | the interrupt is asked for exactly while `status & ir` is not 0 |
| C02 | `phase` is not above PRESCALER. An image that breaks it is refused |
| C03 | the timer runs if EN is 1, CLKSRC is 1 and FRR is 1 |
| C04 | while EN is 0 and ENMOD is 1, `count` and `phase` are 0 |

## 3. Behaviour F

`T` is the clock of the machine. `input(T)` is T in input clocks, rounded down. Each access and each tick does N01 to N05 first.

```text
Z01  reset : cr, pr, ir, status, count, phase := 0.  ocr1, ocr2, ocr3 := 0xffffffff.  last := input(T).  I01
A01  only aligned 32-bit accesses inside the window succeed.  Others return -1 and change nothing
A02  a word without a register reads as 0.  A write there has no effect
A03  icr1 and icr2 read as 0
N01  elapsed = input(T) - last, or 0 if T is earlier.  last := last + elapsed
N02  not C03 : nothing else happens
N03  the steps of the counter = (phase + elapsed) / (PRESCALER + 1).  phase := the remainder
N04  the counter takes the values count + 1 ... count + steps, modulo 2^32.  count := the last one
N05  OFn := 1 if one of these values is OCRn.  ROV := 1 if one of them is 0.  Masked causes are recorded too.  I01
W01  write CR : keep bits 0 to 10, 16 to 28.  FO1 to FO3 and the others read as 0
W02  write CR with EN 0 and ENMOD 1 : count := 0, phase := 0.  With ENMOD 0 both stay
W03  write CR with SWR 1 : as Z01, and SWR reads as 0.  The other bits of that write are lost
W04  write PR : keep bits 0 to 15.  If PRESCALER changes, phase := 0
W05  write SR : each 1 clears its flag.  I01
W06  write IR : keep bits 0 to 5.  I01
W07  write OCRn : keep the word.  A value equal to count does not match until the counter comes to it again
W08  CNT, ICR1 and ICR2 : writes have no effect
I01  the line follows C01 at once.  While it is high, it is raised again on each tick when no handler is active
D01  the next event of a tick : the first machine clock at which a count sets a flag that is 0 and has its bit in ir.
     1 while the line is high.  None if neither applies.  The contract is a deadline
D02  each write asks for a tick, so a new deadline counts at once
B01  restore : the words of X.  Nothing happens at the restore itself
```

With 16 MHz and PRESCALER 15 the counter counts microseconds: after n microseconds CNT is n, and OCR1 = 1000 raises the interrupt at the first machine clock that is not before 1 ms.

PX4's `hrt.c`, unchanged, gets its interrupts at the requested microsecond with this timer, also past the end of the 32-bit counter. A start of the whole of PX4 has not been tried.

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | What one match looks like when OCRn is written with the present count | No match until the counter reaches the value again (W07). The driver always writes a later value |
| U2 | What SWR keeps | Nothing. All registers take their reset values (W03). The driver does not use it |
| U3 | The prescaler while the timer is stopped or changed | It keeps its phase with ENMOD 0, and starts anew when PRESCALER changes (W02, W04) |
| U4 | The delay between the clock domains | None. A write works at once, and CNT is exact |
| U5 | When OFn rises within a count | With the count that reaches OCRn, not one later |
| U6 | The enable with EN 0 and ENMOD 1 | The counter is 0 for as long as it is disabled, as the register description says. Nothing clears it at the enable itself |

## 5. Left out

| | |
|---|---|
| restart mode (FRR 0) | the counter stands still |
| other clock sources (CLKSRC not 1) | the bits are kept. The counter stands still |
| EN_24M, PRESCALER24M | the bits are kept and change nothing with CLKSRC 1 |
| input capture, output pins, FO1 to FO3 | the mode bits are kept. Nothing is captured or driven |
| WAITEN, DOZEEN, STOPEN, DBGEN | the bits are kept. The counter runs on in those states |
| the clock controller | a changed divider does not change `hz` |
