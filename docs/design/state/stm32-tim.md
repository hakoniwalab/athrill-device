# STM32 timers

Code: `src/models/stm32_tim.c`. Manuals: RM0410, 25 to 28 (F7) and RM0433, 38 to 42 (H7). Sections are quoted for one timer of the F7. The
others have the same ones.
Board rules: `docs/spec/model-timer.md`, ADV-TIM-B001 to B009, and `docs/spec/items-pwm.md`, ADV-PWM-001 to 003.
Tests: `tests/state/stm32_tim.c` and `tests/test_stm32_tim_state.c`.

A timer does nothing at each count. It works out at the next access or tick what has happened since the last one. F counts one by one.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes. It says which timer this is |
| `h7` | `athrill,stm32h7-timer` | the timers of the H7, else of the F7 |
| `kind, pins, bits` | tables in the code | what the timer has, below. `top` is the highest count, FFFF or FFFFFFFF |
| `d` | the same | the CPU clocks for one clock of the timer: 1 for TIM1 and 8 to 11 of the F7, else 2 (B009) |
| `line[g]` | `interrupts` | TIM1 and 8: `up, cc, trgcom, brk`. The others have one for all |
| `watch[i]` | who asks for it | a listener for the periods of a pin (ADV-PWM-003). A reset keeps it |
| events | CPU, DMA, board | read, write, tick, reset, `sample(i)`, `watch(i)`. **The DMA answers a request within the call that tells it**, with writes of its own |
| `handler[g]` | CPU | the interrupt is being handled |

| Kind | Timers | Pins | Bits |
|---|---|---|---|
| A | 1, 8 | 4 | 16 |
| G | 2 and 5, 3 and 4 | 4 | 32, 16 |
| B | 6, 7 | none | 16 |
| J | 9 and 12 of the F7, 12 of the H7 | 2 | 16 |
| K | 10, 11, 13, 14 of the F7, 13, 14 of the H7 | 1 | 16 |
| H | 15, and 16 and 17 of the H7 | 2, 1 | 16 |

The bits that a word has. A write leaves the others. "–" is none:

| | CR1 | CR2 | SMCR | DIER | CCER | RCR | BDTR | DCR |
|---|---|---|---|---|---|---|---|---|
| A | BFF | F57FFD | 1FFF7 | 7FFF | 33BFFF | FFFF | 3FFFFFF | 1F1F |
| G | BFF | F8 | 1FFF7 | 5F5F | BBBB | – | – | 1F1F |
| B | 88F | 70 | – | 101 | – | – | – | – |
| J | B8F | –, H7 F0 | 100F7 | 47 | BB | – | – | – |
| K | B8F | – | – | 3 | B | – | – | – |
| 15 | B8F | 7FD | 100F7 | 63E7 | BF | FF | FFFFF | 1F1F |
| 16, 17 | B8F | 30D | – | 3A3 | F | FF | FFFFF | 1F1F |

SMCR has 300000 more on the H7, if there is one. CCMR1 and CCMR2: 0101FFFF for two pins, 100FF for one. PSC: FFFF. ARR and CCR1 to 4: `top`. A also
has CCMR3 0101FCFC, CCR5 E000FFFF and CCR6 FFFF. OR of the F7: C00, C0 and 3 for TIM2, 5 and 11. AF1: 301 and AF2: 301 for A of the F7, 3CF07
and F07 for A of the H7. AF1 of the H7: 3C000 for G, F07 for H. TISEL of the H7: F for each pin, at bit 8i.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `r[j]` | u32 each | the words at 00 to 5C that a program can write, and SR. ARR, PSC and CCRi are what was written, not what counts |
| `cnt` | 0..top | the counter |
| `down` | bit | the direction now. B has none |
| `a, p, c[i]` | as ARR, PSC, CCRi | the values that count now |
| `rep` | 0..FFFF | wraps or turns before the next update. A only |
| `last` | clock | up to where the time has been counted |
| `rest` | 0..step − 1 | CPU clocks of the count that is under way at `last` |
| `seen` | bits | `level` at the last tick. A new flag gives an interrupt even while the handler of another one is active |
| `index` | 0..31 | which word DMAR stands for. Not for B |
| `left` | 0..32 | accesses to DMAR that the DMA still has to make for this update |

### Conditions

| | |
|---|---|
| C01 | `cnt` and `a` are at most `top`. `cnt` can be above `a` |
| C02 | `last` is not later than now, and `rest` < `step` |
| C03 | `left` is not 0 only with UDE |
| C04 | `index` is at most 31 |
| C05 | the request for the DMA, as told last, is `left` > 0 |

### Worked out, never saved

```text
CR1   CEN, UDIS, URS, OPM, DIR, CMS, ARPE, UIFREMAP = bits 0,1,2,3,4,6:5,7,11
SR    UIF, CCiIF, COMIF, TIF, BIF, B2IF, CCiOF = bits 0,i,5,6,7,8,8+i          BDTR  MOE = bit 15
DIER  the same bits enable the flags 0 to 7.  Bit 7 also B2IF.  UDE = bit 8    DCR   DBA, DBL = bits 4:0,12:8
CCMR  a byte for each pin: CCiS = bits 1:0, OCiPE = bit 3, OCiM = bits 6:4, and as its highest bit 16 or 24 of the word
CCER  four bits for each pin: CCiE, CCiP = bits 0,1
step    = d * (p + 1)          centre = CMS != 0          out(i) = CCiS = 0
level   = the enabled flags of SR, 0 to 8
asks    = UDE and not UDIS and left = 0
waiting = a != ARR or p != PSC or a c[i] != CCRi
```

### What F needs in addition

CCiOF and B2IF in SR, `rep` for H, the bits of the table that the code does not have, and AF1, AF2 and TISEL.

## 3. F

For address `A`, size `z` and value `w`: `d = A - base`, `j = d & ~3`, `s = 8 * (d & 3)`, `mask = ((1 << 8z) - 1) << s`, cut to 32 bits,
`v = w << s`.

Reset and accesses, RM0410 25.4 and 26.3.16:

```text
Z01  reset : every word := 0, but ARR := top and AF1, AF2 := 1 where they have bit 0.  a, p, c, rep := the words;  the rest of X := 0
M01  d outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1;  stop here
M02  before each access : D01 to D04 up to now
M03  read : R01 to R04;  return it >> s
M04  write : V01 to V09.  Then B02, and ask for a tick
R01  read CR1 : the word, with DIR = down
R02  read CNT : cnt.  With UIFREMAP its bit 31 is UIF
R03  read CCRi of an input : the word;  CCiIF := 0
R04  read another word : the word.  EGR and what is not there : 0.  DMAR : B03 to B05
V01  write SR : SR := SR & (v | ~mask).  EGR : G01 to G07 with v & mask.  DMAR : B03 to B05
V02  write CNT : cnt := (cnt & ~mask) | (v & mask), at most top.  rest stays
V03  write another word : its bits in mask, as the table says.  CCRi of an input : nothing
V04      DCR : index := 0
V05      CR1, mask has DIR, the timer has it, and v has CMS = 0 : down := DIR of v
V06      CCMR : CCiS stays while CCiE is 1
V07      DIER with UDE = 0 : left := 0;  a request that is due is dropped, and one that is high goes low
V08      ARR or CR1, with ARPE = 0 : a := ARR
V09      CCRi or its CCMR, with OCiPE = 0 : c[i] := CCRi
```

Time, RM0410 25.3.1, 25.3.2, ADV-TIM-B001, B009:

```text
D01  now later than last : x := now - last + rest;  last := now
D02  while CEN and x >= step : x := x - step, one count at now - x : D03.  At a wrap or a turn then P04, if there was an update, and B02
D03      K01 to K06
D04  rest := x, or 0 without CEN
K01  a = 0 : nothing
K02  centre, down : cnt > 0 : cnt := cnt - 1, C01.  cnt = 0 now : a turn : down := 0, U01
K03  centre, up : cnt < a : cnt := cnt + 1, C01.  cnt >= a now : a turn : C02, cnt := a, down := 1, U01
K04  edge : up, cnt not a and not top : cnt := cnt + 1, C01.  Down, cnt > 0 : cnt := cnt - 1, C01
K05      else a wrap : C02, U01
K06      then cnt := a if down, else 0, with the new a;  C01
C01  for each output with c[i] = cnt : CCiIF := 1.  With CMS 1 only on the way down, with CMS 2 only on the way up
C02  for each output with c[i] > a : CCiIF := 1.  Not with CMS 1
```

Updates and what software asks for, RM0410 25.3.3, 25.4.1, 25.4.5, 25.4.6, 25.4.15, ADV-TIM-B002, B003:

```text
U01  a wrap or a turn : UDIS : nothing.  Else U02 or U03
U02      rep > 0 : rep := rep - 1
U03      else : a, p, c := the words;  rep := RCR for A and H;  UIF := 1;  B01
U04      OPM : CEN := 0
G01  UG : not UDIS : a, p, c, rep := the words;  not URS : UIF := 1
G02      always : cnt := a if down and not centre, else 0;  rest := 0
G03      not UDIS : not URS : B01.  OPM : CEN := 0.  P04 at last
G04  CCiG : CCiIF := 1
G05      an input : CCiIF was 1 : CCiOF := 1.  CCRi := cnt
G06  TG : A, G, J and 15 : TIF := 1
G07  A and H : COMG : COMIF := 1.  BG : BIF := 1, MOE := 0.  A : B2G : B2IF := 1, MOE := 0
```

The DMA, RM0410 25.3.27, 25.4.21, 25.4.22, ADV-TIM-B008:

```text
B01  asks : left := DBL + 1, and the request is due
B02  a request is due and is not high : -> high.  The DMA may make accesses within it
B03  DMAR : the word at 4 * (DBA + index);  index := index + 1, or 0 after DBL
B04      a timer without DCR, DMAR itself, or no word there : 0, or nothing is written.  Else read or write it as above
B05      then left > 0 : left := left - 1.  It is 0 now : -> low
```

Interrupts, ADV-TIM-B006, and the tick, `docs/design/tick-skip.md`:

```text
T01  tick : no CEN, seen = 0 and no enabled flag : last := now, rest stays.  No tick is needed until a write.  Stop here
T02      D01 to D04
I01      fresh := level and not seen;  seen := level.  The groups are UIF, then CC1IF to CC4IF, then COMIF and TIF, then BIF and B2IF
I02      a group with a flag in level : one of them is fresh, or handler is not active : -> its line high
T03      the next event : CEN, a > 0, and asks, or one of bits 0 to 4 of DIER, or not UDIS and (waiting or a watch) : the next wrap or turn
T04          or before it, for a pin with CCiIE, cnt = c[i] on the way
T05      a tick is needed at that clock, or at every clock with seen != 0 or OPM
```

PWM, RM0410 25.3.11, ADV-TIM-B004:

```text
P01  sample, watch : i is not a pin, or there is no place for the result : return -1.  watch : D01 to D04 first.  sample : not
P02  sample : off, if no CEN, not out(i), OCiM not 6 or 7, no CCiE, or A or H without MOE
P03      else : edge   : a period of a + 1 counts, c[i] of them high, one more if down, at most all
                centre : a period of 2a counts, 2 * min(c[i], a) of them high
                OCiM 7 turns it round, and CCiP too.  A count has step CPU clocks
P04  a period begins : for each pin with a watch : -> its clock, and P01 to P03
```

**For today's code:**

| | |
|---|---|
| N1 | a call, or what follows a wrap, begins edge, down, with cnt = 0: each output gets CCiIF |
| N2 | G01 does not look at UDIS |
| N4 | T03 does not look at a watch. P01 changes the watch without D01 to D04 |
| N5 | no C02 |
| N6 | no R03, no G05. CCRi of an input is written |
| N7 | no V06 |
| N8 | no OPM in G03 |
| N11 | G06 for all but B. G07 for A only, without B2G, and MOE stays |
| N12 | AF1, AF2 and TISEL are not there. OR has 32 bits, on the H7 too |
| N13, N14 | H, J and K have the bits of G, but only the CCRi of their pins. `rep` = 0 for H |
| N15 | CR2 of A 3F7FFFD, CCER of A 3BFFF, SMCR 1FFF7 |
| N16 | V08 and V09 only for a write to ARR and CCRi themselves |
| N18 | no count more on the way down |

N3 and N17 belong to a call that takes n > 2a counts at once with centre, without OPM, a watch, `asks` or `waiting`. N3: each output with
c[i] <= a gets CCiIF. N17: if cnt > a on the way down, whole periods are left out before the counter has come down to a.

## 4. Test specifications

TIM1, 2, 3, 6, 9 and 11 of the F7, TIM1, 2, 12, 15 and 16 of the H7. A DMA that writes to DMAR or to CCR1, up to so many items for a request.
Compare the results, X, and everything that the CPU, the DMA and the listeners are told, in order. A listener may be told of equal periods at
once: they are compared one by one.

### 1. As F says

ARR 4, CCR1 2 and PSC 0 if nothing else is said. "Clear" writes 0 to SR.

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, R04 | a reset while it counts down. Each word. Then CEN | 0, but ARR FFFF and AF1, AF2 1. It counts from 0 |
| F02 | M01, M03, R02, V02, V03 | TIM2: a word, then bytes and a halfword in it. Wrong sizes and places. CNT with its bit 31, with and without UIFREMAP | the bytes at their places. −1, nothing changed. Bit 31 is UIF only in what is read |
| F03 | D01–D04, C01, T03–T05, K04–K06 | TIM2, PSC 2, CC1IE, reads and ticks | a count each 6 clocks, 2 at 12. The next tick in 6, then 18 |
| F04 | D04, T01 | PSC 3. Stop after 6 clocks. A tick or a read before the next start | the part of a count stays after a tick, and goes with an access |
| F05 | V03, U03, P03, P04, T03 | ARR, PSC and CCR1 with preload in the middle of a period, and a watch | the words are read back, the old period ends at 5. The next has 8 counts of 2 clocks, 3 high |
| F06 | V05, V08, V09 | the preload is switched off while a value waits | it counts at once |
| F07 | V02, V08, K01 | write CNT, CCR1 and ARR without preload in a period. ARR 0 for a long time | they count at once. With ARR 0 it stands still |
| F08 | K04, K05 | TIM3, CNT 4 and CCR1 6 above ARR 2 | up to FFFF, then 0 |
| F09 | G01–G03, B01, B02 | UG with URS, without, and with UDIS, while PSC waits | a new period at once. No UIF and no DMA with URS. With UDIS only cnt and `rest` go to 0 |
| F10 | U01, U04, G03, T01, T05 | OPM with UDIS, without, and UG with OPM | it stops at the first update, also at that of UG |
| F11 | C01, C02, V01 | CCR above ARR, 0 and 4. Clear one flag. Write CNT = CCR1 | the first is set at the wrap. An equal value by a write sets nothing |
| F12 | K04–K06, C01, C02, T03, T04 | down: CCR 2, 4, 9 and 1. CNT 0 with CC1IE | 4 after the wrap. No false flag from 0 on |
| F13 | K02, K03, R01, V05 | CMS 1, CCR 4, 9 and 0. DIR is written. One read after 33 counts | DIR shows the way. Only what is met on the way down |
| F14 | K02, K03, C01, C02 | the same with CMS 2 and 3, CNT above ARR | on the way up, or both. From above ARR it turns at the next count |
| F15 | K02 | CMS 1, down, CNT 9 above ARR, 100 counts in one read | 3, as with a read at each clock |
| F16 | U02, U03 | RCR 2, and 0 while it counts, up and with CMS 3 | the third wrap or turn is an update |
| F17 | U02, G07, P02 | TIM15 with RCR 2, without and with MOE, then BG | the same. No PWM without MOE |
| F18 | R03, V03, V06, G04, G05 | an input. Change CC1S with CC1E. Write CCR1. CC1G once, twice | CC1S stays. CCR1 takes cnt. A read clears CC1IF, a second capture sets CC1OF |
| F19 | G06, G07, I01, I02 | TG, COMG, BG and B2G | the lines trgcom and brk. BG and B2G clear MOE |
| F20 | G06, I02 | TIM11: the same bits, UG, CC1G and CC2G | only UIF and CC1IF. One line, told for each group |
| F21 | I01, I02 | UIF and CC1IF with active and inactive handlers, one more flag, clear | a new flag is told also to an active handler, an old one only when it is not |
| F22 | P01–P03 | mode 1 and 2, CC1P, the edges of CCR1, other modes, no CC1E, no MOE, a wrong pin | 0, 4, 5 of 5, turned round, off, −1 |
| F23 | P03 | mode 1 with CMS 3, and down | 4 of 8, then 1, 3 and 5 of 5 |
| F24 | P01, P04, T03 | watches, UG in a stopped timer and with UDIS, four periods in one tick, the last one when the watch ends | one call for each period, with its clock. The tick is due at the wrap |
| F25 | B01–B05, V04 | DBA 13, DBL 3, four preloaded pins, a DMA that writes four words at each update | the request falls after the fourth. The new widths count one period later |
| F26 | B01–B05, V07 | the same with a DMA that takes only two, then a write to DCR, then the CPU, then UDE = 0 | `left` stays, no second request. The CPU's accesses count too |
| F27 | B03, B04, R03 | TIM2: DMAR at itself, at the end, at CCMR1 with an input, at DCR | nothing, 0, the flag is cleared, `index` begins again |
| F28 | B04, V03 | TIM6: UDE, DMAR, and words that it does not have | the request stays high, DMAR is nowhere |
| F29 | V03 | nine timers: write each word with all bits | the table of masks |
| F30 | P03, P04 | 50 Hz, 1000, 1500 and 2000 µs at 216 MHz | 216000, 324000 and 432000 of 4320000 clocks |

### 2. Goes on the same

Put X into a fresh part at any moment. Nobody is told anything while X is put back. These moments have to come up in the random runs:

| Moment | |
|---|---|
| S01 | in the middle of a count |
| S02 | counts are due that nobody has asked for |
| S03 | stopped with `rest` > 0 |
| S04 | values wait for the next update |
| S05 | on the way down |
| S06 | cnt is above `a` |
| S07 | in the middle of the repetitions |
| S08 | in the middle of a burst |
| S09 | a burst has moved some words, and `index` is 0 again |
| S10 | the first interrupt is high and its handler is active |
| S11 | `seen` is not `level` |
| S12 | one count before a wrap |
| S13 | `a` = 0 with `rest` > 0 |

### 3. Nothing too much

Each value of X is left out, one at a time, and each word on its own.

### 4. Survives broken values

`rest` >= `step` is refused. The other values only lead to other counts and flags.

## 5. Comparison with the code

`timer_fields` saves X, `timer_loaded` works out the rest.

| Member | Class | How to get it |
|---|---|---|
| `TimType.regs[j]` | X | `r[j]`, those that `writable` lets through, and SR. DIR in CR1 is only what was written |
| the other `regs` | not state | always 0 |
| `cnt, down, arr, psc, ccr, rep` | X | `cnt, down, a, p, c, rep`. `rep` is 0 for all but A, `down` for B |
| `last_clock, remainder` | X | `last, rest` |
| `asserted` | X | `seen` |
| `dma_index, burst_left` | X | `index, left` |
| `up_level` | worked out | `left` > 0 |
| `up_raise` | not state | 0 between two calls |
| `updates` | not state | compared only within one call |
| `watch_callback, watch_listener, watched` | P | the board connects them again |
| `number, base, kind, bits, channels, divider`, the lines, `target`, `resources`, `node` | P | |
| `irq_update, irq_cc, irq_trg_com, irq_brk` | not state | nobody reads them |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `segment` compares 0 to FFFFFFFF when it starts at 0 on the way down. #282 | C01, K05. RM0410 25.4.5 | F12: false flags, only if it was read at 0 | no |
| N2 | `generate` loads and sets UIF with UDIS. #282 | G01. RM0410 25.4.1 | F09 | no |
| N3 | `skip_periods` compares 0 to `a` in both directions. #282 | C01. RM0410 25.4.1, CMS | F13, F14: a flag that comes only with a late read | no |
| N4 | `timer_tick` and `timer_pwm_watch` forget the watch. #282 | T03, P01. ADV-PWM-003 | F24: with tick skip the periods come late, or go to the new listener | no |
| N5 | A compare value above ARR sets no flag. #319 | C02. RM0410 25.4.5 | F11, F12, F14 | no |
| N6 | An input takes no edge, CCxG, CCRx and CCxIF work as with an output. #319 | R03, V03, G05. RM0410 25.3.7, 25.4.5, 25.4.16, ADV-TIM-B007 | F18. The edge is not in F, as no board gives one | no |
| N7 | CCxS changes with CCxE. #319 | V06. RM0410 25.4.8 | F18 | no |
| N8 | `generate` does not stop in one-pulse mode. #319 | G03. RM0410 25.4.1, ADV-TIM-B003 | F10 | no |
| N9 | `timer_pwm_sample` gives the period that has just begun. #319 | not in F (O9): ADV-TIM-B005 wants the last complete one | the actuator map sees a new width one period early | yes: the last complete period |
| N10 | Only an access to DMAR counts as a transfer. #319 | not in F: a timer is not told that the DMA has served it. ADV-DMA-B001 | F28: a stream that writes to CCRx itself moves all its items at once | perhaps |
| N11 | BG leaves MOE, B2G does nothing, TG works in timers without it. #319 | G06, G07. RM0410 25.4.6 and 25.4.20 | F17, F19, F20: the outputs go on | yes: B2IF |
| N12 | AF1, AF2 and TISEL are missing, OR has every bit. #319 | V03. RM0410 25.4.26 and 26.4.22, RM0433 38.4.30 | F29 | yes: three words |
| N13 | TIM15 to 17 have no RCR and BDTR. #319 | U03, P02, V03. RM0433 41 | F17, F29: the updates come too often, PWM without MOE | yes: two words, `rep` |
| N14 | TIM9 to 14 have the words and bits of G. #319, #326 for CR2 | V03. RM0410 27.4 and 27.5 | F29: DMA requests, counting down | yes: fewer words |
| N15 | Bit 17 of CR2, bit 20 of CCER, bits 20 and 21 of SMCR. #319 | V03. RM0410 25.4.2 and 25.4.11, RM0433 38.4.3 | F29 | no |
| N16 | A waiting value stays when its preload is switched off. #326 | V08, V09. RM0410 25.3.1 | F06 | no |
| N17 | `skip_periods` leaves out periods though cnt is above ARR. #326 | K02 | F15: 5 instead of 3. The count depends on how often it is read | no |
| N18 | `timer_pwm_sample` counts CCR on the way down. #326 | P03. RM0410 25.3.11: high while CNT <= CCR | F23: 0, 2, 4 | no |

### Open

These are to be decided in #319.

| | Lines | Question and choice |
|---|---|---|
| O1 | Z01 | ARR after a reset: `top`, as the text says. The register maps show 0 |
| O2 | M03, V03 | The value of a read is shifted, but not cut to its size. A byte can be written, though the manual has halfwords and words |
| O4 | K03, D04, V02 | cnt above ARR counts to `top`, in centre it jumps to ARR. A write to CNT and a stop with a tick keep the part of a count |
| O5 | D02, G02 | UG that the DMA writes within the count of an older clock: the counter begins at 0, but the time since then is not lost |
| O6 | C01, G02, V02 | Which value sets CCxIF: not that of a write or of UG, nor that of a turn with cnt already there. UG on the way down in centre: cnt = 0, so the next count turns again, with one more update |
| O7 | G01 | URS stops UIF and the DMA, but not the loading. RM0410 27.5.1 can be read otherwise |
| O8 | I02 | The line is never told to be low. It is the CPU that asks |
| O9 | P02, P04 | The width of a period that is cut, by UG, a stop or MOE = 0, and that with ARR = 0 |
| O10 | B03, B05 | An access of the CPU to DMAR counts as one of the DMA. A write to DCR sets `index` back, not `left`. DBL above 17 works |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | The clocks are those of PX4 and STM32Cube. RCC does not change them, and does not stop a timer | ADV-TIM-B009, a comment in the code |
| L2 | No encoder, slave, trigger, break pin, dead time, lock, complementary or toggled outputs, no pins 5 and 6. Their bits are only stored | board rules, Out of scope |
| L3 | Only the update asks for the DMA | board rules, dma |
| L4 | OCxCE is stored also in timers without it, and as part of the filter of an input everywhere | stated only here |
| L5 | A compare interrupt asks for a tick also on the way that CMS leaves out | a comment in the code. The tick does nothing then |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| F | the formula of the code, with whole periods at once | one count after the other. It finds N1, N3 and N17, which come from the skipping |
| `last` | save only the clocks to the next event | save it. `sample` does not count, so what is not counted yet can be seen |
| `left`, `index` | one of them | both. The CPU, and a write to DCR, change them apart |
| N9, N10 | put them into F | not yet. O9 has to be decided first, and the DMA would need a call for the end of a transfer |
