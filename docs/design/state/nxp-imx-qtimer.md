# NXP i.MX QTimer

The quad timer of the i.MX RT1064 (`nxp,imx-qtimer`): four separate 16-bit counters with two compare values each, an output, and one interrupt for all.
Code in `src/models/nxp_imx_qtimer.c`.

Sources are the NXP RT1064 register description (`MIMXRT1064.xml`, BSD-3-Clause), NuttX's `imxrt_tmr.h` (Apache-2.0) and the start-up code of PX4's MR-Tropic board (`timer_config.cpp`, BSD-3-Clause).
The reference manual was not used. What these leave open is in chapter 4. What is left out is in chapter 5.

## 1. Connections P

| Name | From | Meaning |
|---|---|---|
| P01 `base` | `reg` | starts on a word boundary, a window of 0x4000 bytes, at least 0x7a |
| P02 `irq` | `interrupts` | index 0, one line for all. Required |
| P03 `hz` | `clock-frequency`, else the first of `clocks` | the peripheral bus clock. 1 Hz to 4 GHz. Required |
| P04 `rate` | the target | clocks of the machine in a second |
| P05 outputs | `#pwm-cells` | the node is a PWM provider. Its channels 0 to 3 are the four outputs |

## 2. Hidden state X

For each of the four counters:

| Name | Type | Meaning |
|---|---|---|
| `comp1` `comp2` `capt` `load` `hold` `ctrl` `sctrl` `cmpld1` `cmpld2` `csctrl` `filt` `dma` | u16 | what the registers keep. `sctrl` has TCF and TOF, `csctrl` has TCF1 and TCF2 |
| `count` | u16 | the counter |
| `phase` | below the divider | bus clocks since the last count |
| `oflag` | bit | the output flag |
| `matched` | bit | the count is a match that has not been left yet |

For all of them:

| Name | Type | Meaning |
|---|---|---|
| `enbl` | 4 bits | ENBL |
| `last` | u64 | bus clocks since the start of the machine that are accounted for |

| Condition | |
|---|---|
| C01 | the interrupt is asked for exactly while one counter has TCF and TCFIE, TOF and TOFIE, TCF1 and TCF1EN, or TCF2 and TCF2EN |
| C02 | `phase` is below the divider of its counter. An image that breaks it is refused |
| C03 | a counter runs if its bit in ENBL is 1, CM is 1, PCS is 8 to 15, DIR is 0 and ONCE is 0 |
| C04 | the divider is 1, 2, 4 ... 128 for PCS 8, 9, 10 ... 15, else 1 |
| C05 | the compare value in use is COMP1. With OUTMODE 4 it is COMP1 while `oflag` is 0 and COMP2 while it is 1 |

## 3. Behaviour F

`T` is the clock of the machine. `input(T)` is T in bus clocks, rounded down. Each access and each tick does N01 to N07 first, for each counter on its own.

```text
Z01  reset : every register := its value in the register description, which is 0 but for ENBL 15.  count, phase, oflag, matched := 0.  last := input(T).  I01
A01  only aligned 16-bit accesses inside the window succeed.  Others return -1 and change nothing
A02  an address without a register reads as 0.  A write there has no effect.  ENBL is there once, at 0x1e
N01  elapsed = input(T) - last, or 0 if T is earlier.  last := last + elapsed
N02  not C03 : nothing else happens to this counter
N03  steps = (phase + elapsed) / divider.  phase := the remainder
N04  one step : if matched and LENGTH is 1, count := LOAD.  Else count := count + 1, modulo 2^16, and TOF := 1 if that is 0.
     matched := 0
N05  the new count is the compare value in use : a match.  matched := 1, TCF := 1, and TCF1 := 1 with COMP1 or TCF2 := 1 with COMP2
N06  a match with OUTMODE 3 or 4 : oflag := not oflag.  So with OUTMODE 4 the other value is in use from then on
N07  a match with COMP1 : if CL1 is 1, COMP1 := CMPLD1.  If CL2 is 1, COMP2 := CMPLD2.  A match with COMP2 : the same with CL1 2 and CL2 2
W01  write COMP1, COMP2, CAPT, LOAD, HOLD, CMPLD1, CMPLD2 : keep the word
W02  write CNTR : count := the word.  phase stays.  It is no match, even if it is the compare value in use.  matched := 0
W03  write CTRL : keep the word.  If the divider changes, phase := 0.  oflag stays
W04  write SCTRL : keep bits 0, 1, 3 to 7, 9, 10, 12, 14.  TCF and TOF stay 1 only if they were 1 and the word has a 1 there.  FORCE, INPUT and IEF read as 0
W05  write CSCTRL : keep bits 0 to 3, 6, 7, 10 to 15.  TCF1 and TCF2 as TCF in W04.  UP reads as 0
W06  write FILT : keep bits 0 to 10.  Write DMA : keep bits 0 to 2.  Write ENBL : keep bits 0 to 3
W07  read CNTR : count.  Read CSCTRL : bit 8 is oflag
W08  after each write : I01, D02
I01  the line follows C01 at once.  While it is high, it is raised again on each tick when no handler is active
D01  the next event of a tick : the first machine clock at which a match or a rollover sets a flag that is 0 and has its enable.
     1 while the line is high.  None if neither applies.  The contract is a deadline.  A change of an output alone is never an event
D02  each write asks for a tick, so a new deadline counts at once
O01  sample of output n : on if OEN is 1, C03 holds and OUTMODE is 3 or 4.  With span(c) = ((c - LOAD) modulo 2^16) + 1 steps with LENGTH 1 :
     low for span(COMP1) and high for span(COMP2) with OUTMODE 4, and both for span(COMP1) with OUTMODE 3.
     With LENGTH 0 : OUTMODE 4 is high for COMP2 - COMP1 modulo 2^16 and low for the rest of 2^16, or 2^16 each if they are equal.  OUTMODE 3 has 2^16 each
O02  OPS 1 swaps high and low.  Both are given in clocks of the machine : the period rounded to the nearest, and high too
O03  a sample changes nothing, and uses the compare values in force now, before a preload that waits for its match
B01  restore : the words of X.  Nothing happens at the restore itself
```

PX4 uses counter 0 of QTimer 3 with 144 MHz, COMP1 4, COMP2 3, LOAD 0, LENGTH 1 and OUTMODE 4. It counts 0 to 4 and 0 to 3 in turn, nine clocks in all: 16 MHz, high for four of nine.

How many matches lie in a long time does not matter for the work: the counters repeat themselves, and whole repetitions are taken out at once.

## 4. What the sources leave open

| | Open point | Choice |
|---|---|---|
| U1 | When a match counts: with the count that reaches the value, or with the next one | With the count that reaches it (N05). The reload is one step later (N04), as the drivers' "value - 1" needs |
| U2 | Which of the two values OUTMODE 4 takes first | COMP1 while the output flag is 0. The register description names COMP1 first |
| U3 | What a 1 written to a flag does | Nothing. A 0 clears it. The register description only says that it can be read and written |
| U4 | TCF2 when counting up without OUTMODE 4 | It is not set. Only the value in use matches |
| U5 | The bus clock divider | Each counter has its own, and it starts anew when it changes |
| U6 | What a write of LOAD or COMP does to a counter that stands at the compare value | The reload takes LOAD as it is at that step. Whether it reloads was decided by the match |
| U7 | CL1 and CL2 with 3 | No preload |

## 5. Left out

| | |
|---|---|
| counting down, once, edges, gated, quadrature, triggered and cascaded counting, and inputs as a clock | the bits are kept. The counter stands still |
| OUTMODE 0, 1, 2, 5, 6, 7 | the counter counts and matches. The output flag stays |
| FORCE, EEOF, MSTR, COINIT, FAULT, ALT_LOAD, TCI, ROC, DBG_EN | nothing happens. FORCE reads as 0, the others are kept |
| capture, the input pins and their filter, HOLD as a copy of the counters, DMA | the registers only keep what is written |
| UP | reads as 0 |
| the way of an output to another part | not connected yet. It can be read as a PWM output (O01) |
