# STM32 external interrupts (EXTI)

Code: `src/models/stm32_exti.c`. Manuals: RM0410, 11 and 7.2 (F7) and RM0433, 20 and 12.3 (H7).
Board rules: `docs/spec/model-gpio-exti.md`, ADV-GPIO-B004 to B006. The words that choose the ports belong to the
[SYSCFG](stm32-syscfg.md), and the lines from the ports to the [board](runtime.md).
Tests: `tests/state/stm32_exti.c` and `tests/test_stm32_gpio_state.c`.

An edge on a chosen pin, or the software, makes a line pending. A pending line that is not masked holds its interrupt high.
Nothing takes time.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip` | first `reg` of `st,stm32-exti` | F7: 0x40013C00, H7: 0x58000000. No other base is taken |
| `irq[g]` | the node's interrupts | `line0` to `line4`, `line5-9`, `line10-15`: g = 0..6 |
| `route` | the words EXTICR1 to 4 of the SYSCFG | shared with it, at 0x40013808 (F7) or 0x58000408 (H7) |
| `served[g]` | target, `irq_is_active` | the CPU is in the handler of irq[g]. Looked at while the interrupt is high |
| events | CPU, DMA | read or write in the block of the EXTI, or of EXTICR1 to 4 if the board sends these here |
| events | board | pin n of port p gets the level d: from outside, or from the port itself |
| events | board | reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `rise, fall` | 25 bits each | RTSR and FTSR |
| `im, em` | 25 bits (F7), 32 (H7) | IMR and EMR |
| `pend` | 25 bits | PR |
| `sw` | 25 bits | F7: SWIER. H7: always 0 |
| `extra` | 25 bits each | the other words of the block: they keep what is written |
| `route` | 16 bits, 4 words | EXTICR1 to 4, four bits per line: the port |

### Conditions

| | |
|---|---|
| C01 | the values fit their bits |
| C02 | F7: `sw` has no bit that `pend` has not |
| C03 | H7: `sw` = 0 |

### Worked out, never saved

```text
group(n)  = n for 0..4;  5 for 5..9;  6 for 10..15.  Lines from 16 up have no interrupt here
high[g]   = there is an n in 0..15 with group(n) = g, and pend[n] and im[n]
```

`high` is what each interrupt line was told last. This holds between any two calls, so it is found again after a restore.

## 3. F

Offsets and masks are hex.

| | RTSR | FTSR | SWIER | IMR | EMR | PR | IMR after a reset |
|---|---|---|---|---|---|---|---|
| F7 | 08 | 0C | 10 | 00 | 04 | 14 | 0 |
| H7 | 00 | 04 | 08 | 80 | 84 | 88 | FFC00000 |

RM0410 11.9, RM0433 20.6.

```text
Z01  start : another base, a target without irq_set or irq_is_active, a missing interrupt or line : refused.  route := 0;  Z02
Z02  reset : rise, fall, em, pend, sw, extra := 0;  im := the value above.  route stays.  tell
Z03  reset of the SYSCFG : route := 0.  Nothing is told, and pend stays

A01  offset outside 0..AB (EXTICR: 0..F), size not 1, 2 or 4, or a read without a result slot : return -1, nothing else
A02  r := offset & ~3;  shift := 8 * (offset & 3)
A03  read : the result is the word at r, >> shift
A04  write, F7, or 4 bytes : v := the value, repeated to fill the word;  lanes := FFFFFFFF
A05  write, H7, 1 or 2 bytes : v := value << shift;  lanes := the bytes of the access.  merge(y) := (y & ~lanes) | v

Q01  RTSR, FTSR, SWIER, IMR, EMR, PR : rise, fall, sw, im, em, pend
Q02  another word of the block : its extra
Q03  EXTICR : route

P01  write EXTICR : route := merge(route) & FFFF
P02  write another word : extra := merge(extra) & 1FFFFFF

M01  write IMR : im := merge(im), on the F7 & 1FFFFFF;  tell
M02  write EMR : em := merge(em), on the F7 & 1FFFFFF;  tell
T01  write RTSR or FTSR : it := merge(it) & 1FFFFFF
T02                       F7 : nothing more
T03                       H7 : pend loses the bits that changed;  tell
W01  write SWIER : fresh := v & 1FFFFFF
W02                F7 : fresh loses the bits that sw has;  sw := sw | fresh
W03                pend := pend | fresh;  tell
W04  write PR : pend loses the bits of v
W05             sw loses them too;  tell

E01  pin n of port p gets the level d : route[n] is not p : nothing
E02      d = 1 and rise[n] = 0, or d = 0 and fall[n] = 0 : nothing
E03      pend[n] := 1;  tell
E04  the port drives it itself : H7 as E01, F7 nothing

I01  tell, for g = 0..6 :
I02      high[g], and it was low, or not served[g] : -> irq[g] high
I03      not high[g], and it was high : -> irq[g] low

D01  tick, some high[g] : tell.  Contract EVERY
D02  tick, none : contract DEADLINE
```

After any call that leaves an interrupt high, the board is asked for a tick. A handler that ends without clearing the line is so
entered again (I02, ADV-GPIO-B005).

RM0410 2.1.2 gives A04, 11.9.5 and 11.9.6 give W02 and W05. RM0433 20.6.21 gives T03, 20.6.19 the IMR after a reset, 11.3.8 E04.
RM0410 6.3.8 needs an input pin.

## 4. Test specifications

Each test runs on both chips. Compare the results, X, and every call to an interrupt.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, Q01–Q03 | read all, write all ones to all, EXTICR4 1234, reset, read all | the values after a reset both times. All seven high in order, then low in order by the reset. EXTICR4 stays |
| F02 | E01–E03, I01–I03 | line 5 from port C, rising: raise B5, C5, lower C5, clear. Then falling | B5 does nothing. High once by C5, low by PR. Then high by the fall |
| F03 | M01, E03, W04 | an edge with the line masked, then IMR on, off, on, PR | pending while masked. High, low, high, low |
| F04 | W01–W05, I02, D01, D02 | lines 5 and 9 by software, their handler begins, PR for 5, the handler ends, tick, PR for 9 | high once. Nothing by the first PR. High again at the tick after the handler. Low by the last PR. SWIER reads 220, 200, 0 on the F7, 0 on the H7 |
| F05 | W01–W05 | SWIER masked, then IMR. SWIER again, SWIER 0, PR, SWIER. An edge, then SWIER of the same line | F7: SWIER keeps the bit until PR clears it, and a second request does nothing. An edge leaves SWIER at 0. H7: SWIER reads 0 |
| F06 | T01–T03 | line 1 pending, its handler running. RTSR with the same value, FTSR with another line, then with line 1 | F7: stays pending. H7: the last write clears it, low |
| F07 | E04 | the port itself drives A0 high | H7: pending and high. F7: nothing |
| F08 | Z03, P01, E01 | line 15 from port B through the SYSCFG, raise B15, reset of the SYSCFG, clear, raise B15 and A15. Line 8 from port code F, then K | stays pending through the reset. Then only A15 counts. K8 only with code A |
| F09 | A03–A05, M01, M02 | bytes and halfwords in RTSR, FTSR and EXTICR. All ones in IMR (F7), bit 31 in IMR and EMR (H7). Line 17 by software | F7: a byte fills the word. H7: its own bytes change. 25 bits on the F7, bit 31 stays on the H7. Pending without an interrupt |
| F10 | A01 | wrong sizes and offsets, no result slot | −1, nothing changed |
| F11 | P02, Q02 | write and read every other word | each keeps 25 bits |

### 2. Goes on the same

Put X into a fresh part at any moment. What `served` is comes from the CPU. No interrupt is told while X is put back. These moments
have to come up in the random runs:

| Moment | |
|---|---|
| S01 | an edge came while its line was masked |
| S02 | an interrupt is high and its handler is running |
| S03 | the handler has ended, the line is still pending, and the tick has not come |
| S04 | F7: one line was requested by software, another by a pin |
| S05 | H7: bits above 24 are set in IMR and EMR |
| S06 | the port was changed while a line is pending |
| S07 | two lines of one interrupt are pending |
| S08 | a reset of the SYSCFG while an interrupt is high |
| S09 | a reset |

### 3. Nothing too much

Each word of `regs` and of `route` is left out one at a time.

| Left out | What differs |
|---|---|
| `rise, fall` | an edge is missed or counts wrongly |
| `im, pend` | an interrupt is not high, or stays so |
| `em, extra` | their own words. Nothing else uses them |
| `sw` | F7: SWIER, and whether the next request counts |
| `route` | the edges of another port count |

### 4. Survives broken values

Nothing is refused. No value sizes an array, divides or drives a loop, and a port code without a port matches no pin.

## 5. Comparison with the code

| Member | Class | How to get it |
|---|---|---|
| `Stm32Exti.regs[43]` | X | the six words above at their offsets, the others are `extra` |
| `Stm32ExtiFabric.syscfg[2..5]` | X | `route`. The SYSCFG saves them too: a board can have one of the two only |
| `asserted` | worked out | `high`. `exti_loaded` finds it again, without telling the interrupts |
| `irqs, resources, context, target_ops, target, node` | P | `exti_create`, `exti_connect` |
| `exti_base, exticr_base, gpio_base, imr, emr, rtsr, ftsr, swier, pr, mask_bits, imr_reset` | P | `exti_create`, from the base |
| `fabric`, and its `owner, exticr_base, references, next` | P | `fabric_acquire`: one for the EXTI and the SYSCFG of a board |
| `inputs[][]` | P | `exti_create`: what the board hands back with an edge |

The interrupt lines belong to the target, which saves them.

### Existing bugs

None are known. The ones in #283 and #308 are corrected.

### Open

These are to be decided in #308.

| | Lines | Question and choice |
|---|---|---|
| O1 | E03, W03 | A masked line becomes pending too, as ADV-GPIO-B005 and B006 say. RM0433 20.5 and table 151 set the pending bit of the H7 only with the mask open, and 20.5.5 asks for a chosen edge before a request by software |
| O2 | E01 | Pins K8 to K15 count, although the chips do not have them |
| O3 | Z02, P02 | H7: lines from 32 up are plain words. They begin at 0, but the manual gives their masks other values (20.6), and a write to their SWIER or PR does nothing |
| O4 | T01, W01, W04 | H7: bits 22 to 24 of RTSR, FTSR, SWIER and PR can be set. They are reserved |
| O5 | A04, A05 | An access of 4 bytes at an odd offset changes the whole word at r, unshifted. The H7 allows only words, but shorter ones work here |
| O6 | E01, P01 | Choosing a port whose pin is already high gives no edge. The manuals do not say what the edge detector sees then |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No events for the CPU, no wake-up, no filter, nothing for the D3 domain. EMR is only stored | board rules, Out of scope |
| L2 | No interrupt from the lines above 15 | board rules, Out of scope |
| L3 | A change comes at the clock of the call. An edge during a write to RTSR or FTSR cannot happen (RM0410 11.9.3, RM0433 20.6.1) | board rules, Timing |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `high` | Save what the interrupts were told | Work it out. Every way that changes `pend` or `im` tells at once |
| `route` | Save it with the SYSCFG only | Save it with both. A board can have an EXTI without a SYSCFG, and both hold the same value |
| `served` | Save it | It is the CPU's. The question is asked again at the next tick |
