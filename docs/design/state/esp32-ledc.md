# LED PWM controller of the ESP32-C3 and the ESP32-S3

Code: `src/models/esp32_ledc.c`. Manuals: "ESP32-C3 Technical Reference Manual" 1.4, chapter 32, and "ESP32-S3 Technical Reference Manual" 1.8,
chapter 35 (TRM); offsets, writable bits and reset values: Espressif's `esp32c3.svd` and `esp32s3.svd`.
Tests: `tests/state/esp32_ledc.c`, `tests/test_esp32_ledc.c`.

Four timers with a fractional divider, and channels that compare with one of them. A channel gives its level to a line, from where the
[GPIO](esp32-gpio.md) matrix takes it to a pin, and its pulses to `pwms` of a motor or a buzzer.

## 1. Parameters P

| Name | From | ESP32-C3 | ESP32-S3 |
|---|---|---|---|
| chip | `compatible` | `espressif,esp32c3-ledc` | `espressif,esp32s3-ledc` |
| `N` channels | chip | 6 | 8 |
| `IM` interrupts: bit t timer t; 4 + n end of a fade; 4 + `N` + n overflows counted | chip | 16 bits | 20 bits |
| DATE after reset | chip | 0x19061700 | 0x19040200 |
| `base` | `reg` | a window of 0x100 bytes or more | the same |
| `irq?` | `interrupts` | a node without the property has none | the same |
| `src[1..3]` | `athrill,clock-frequencies` | APB, fast oscillator, crystal in Hz: 80000000 17500000 40000000 | the same |
| `rate` | the target | clocks in a second | |

`#gpio-cells = <2>`: channel n gives its level on the line n. `#pwm-cells = <3>`: channel, period in nanoseconds, flags; the period is the program's.
`t` is a timer, 0 to 3; `n` a channel; `m` the clock of an event.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `conf0[n]` | bits 0xFFEF, on the ESP32-S3 0x2FFEF | 1:0 TIMER_SEL, 2 SIG_OUT_EN, 3 IDLE_LV, 14:5 OVF_NUM, 15 OVF_CNT_EN |
| `hpoint[n]`, `duty[n]`, `conf1[n]` | u14, u19, u32 | as written. conf1: 9:0 SCALE, 19:10 CYCLE, 29:20 NUM, 30 INC, 31 START |
| `tconf[t]` | bits 0x1FFFFFF | 3:0 DUTY_RES, 21:4 CLK_DIV, 22 PAUSE, 23 RST, 24 TICK_SEL |
| `raw`, `ena` | bits `IM` | |
| `conf`, `date` | bits 0x80000003, u32 | CONF: 1:0 the clock |
| `res[t]`, `div[t]` | u4, u18 | DUTY_RES and CLK_DIV that count now |
| `tnew[t]` | bit | `tconf` waits for the next overflow |
| `start[t]`, `rest[t]` | u64 | runs: when its count was 0, and the parts of a clock beyond, in 1 / hz(t) clocks. Stands: 0 |
| `cursor[t]` | u14 | runs: the last count through which events have been served in this period. Stands: 0 |
| `stood[t]` | u14 | stands: its count. Runs: 0 |
| `new[n]` | bit | the channel's registers wait for the next overflow |
| `sel[n]`, `on[n]`, `h[n]` | u2, bit, u14 | TIMER_SEL, SIG_OUT_EN, HPOINT that work now |
| `now[n]` | u19 | the duty now, sixteenths in 3:0 |
| `fade[n]`, `cycles[n]`, `steps[n]` | bit, u10, u10 | a fade is under way: overflows until its next step, steps left. 0 without one |
| `turn[n]` | u4 | which of 16 periods this one is |
| `count[n]` | u10 | overflows counted |
| `high[n]` | bit | the comparator's output |
| `level[n]` | bit | the line, as told last |
| `irq` | bit | the interrupt, as told last |
| `told` | bit | the message about a short period has been made since reset |

### Worked out

```text
hz(t)     = 256 * src[CONF 1:0]                        0 when CONF 1:0 = 0
runs(t)   = hz(t) > 0 and not PAUSE and not RST and res[t] in 1..14 and div[t] >= 256
P(t)      = 2^res[t]                                   counts of a period
when(t,c) = the clock start[t] + ceil((c * div[t] * rate + rest[t]) / hz(t))        the count becomes c
cnt(t,m)  = runs : the largest c with when(t,c) <= m, reduced modulo P(t) even across overflows not yet served.  Stands : stood[t]
L(n)      = h[n] + now[n] 18:4 + (turn[n] < now[n] 3:0)         the count at which the channel goes low
width(n)  = L(n) - h[n]
tells(n)  = the line shows the edges: the period of its timer is 100 clocks or more
out(n)    = not on[n] : IDLE_LV.  Else high[n]
quiet(t)  = no channel with sel = t has on, a fade or OVF_CNT_EN, none with sel = t or TIMER_SEL = t has new, not tnew[t], and raw t = 1
```

### Conditions

| | |
|---|---|
| C01 | each value has only its bits |
| C02 | `irq` = (`raw & ena` <> 0). `level[n]` = out(n) when tells(n) or its timer stands |
| C03 | a timer that runs has `stood` = 0, `rest` < hz; a running timer has `cursor` < P(t). A timer that stands has `start`, `rest`, `cursor` = 0 and `stood` < 2^14 |
| C04 | without a fade `cycles`, `steps` = 0; with one both are > 0 |
| C05 | `new[n]` only while the timer TIMER_SEL of `conf0[n]` runs, `tnew[t]` only while t runs |

## 3. F

```text
Z01  reset : conf1 := 0x40000000, tconf := 0x800000, date as the chip, all else 0 -> the lines that were high, the interrupt if it was high
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
A02  before a write : T01 for all that is due up to m
Q01  read CHn_CONF0 0x14 n, HPOINT + 4, DUTY + 8, CONF1 + 0xC, TIMERt_CONF 0xA0 + 8 t, INT_RAW 0xC0, INT_ENA 0xC8, CONF 0xD0, DATE 0xFC : the register
Q02  read CHn_DUTY_R + 0x10 : now[n].  TIMERt_VALUE 0xA4 + 8 t : cnt(t,m).  INT_ST 0xC4 : raw & ena.  Other places : 0
W01  write CHn_CONF0 : its bits. Bit 16 : count[n] := 0. IDLE_LV works at once: O01. Bit 4, PARA_UP : new[n] := 1.
     If then new[n] and runs(TIMER_SEL) is false : U01 at once
W02  write HPOINT, DUTY, CONF1, INT_ENA, DATE : its bits.  INT_CLR 0xCC, INT_RAW : raw := raw without the bits of v
W03  write TIMERt_CONF : its bits. V01. Bit 25, PARA_UP : tnew[t] := 1. If then runs(t) is false U02 at once
W04  write CONF : its bits. V01 for each t
V01  the timer t began or ceased to run, or its clock changed : the count goes on from cnt before. RST = 1 : the count is 0.
     A timer that begins at a count c that does not fit in P(t) begins at 0. Stands: start, rest, cursor := 0.
     On starting or changing clock while running, count c begins at m with no fraction. Work back c counts for start and rest,
     using u64 wrap for a zero before clock 0. Set cursor to c and do its edges.
     A timer that ceases to run : U01 for the channels that wait for it, and U02 if tnew.  In each case then O01 for each n with sel = t
U01  channel n takes its registers : new := 0. sel, on, h, now := as written. If START : with NUM = 0 E01, else fade := 1, cycles := max(CYCLE, 1), steps := NUM. Else fade, cycles, steps := 0. O01
U02  timer t takes its registers : tnew := 0. res, div := as written. The count goes on as in V01, then O01 for each n with sel = t. At overflow the new count is 0 and the exact boundary keeps its fraction.
T01  the next event of all timers that run, the lowest timer first at the same clock, up to m :
     when(t,c) for c after cursor for a channel with sel = t, on : at c = h[n], if width > 0 : high := 1. At c = L(n) : high := 0. Each only for c < P(t). O01. Set cursor to c.
     when(t,P) : the overflow : start, rest := the whole clocks and fraction of the exact boundary, cursor := 0. raw t := 1. U02 if tnew.
          For each n with sel = t, or new and TIMER_SEL = t, in order :
               OVF_CNT_EN and sel = t : count = OVF_NUM : raw (4 + N + n) := 1, count := 0. Else count one more, mod 2^10
               new : U01, turn := 0. Else turn one more, mod 16, and with a fade : cycles one less; at 0 : now := now +- 16 SCALE (INC : +), mod 2^19,
                    steps one less, cycles := max(CYCLE, 1); at 0 steps : E01
          then the edges of count 0 for channels now on t
     a channel that is not on : high := 0 at its overflow, then O01
E01  the fade is over : fade, cycles, steps := 0. START of conf1[n] := 0. raw (4 + n) := 1
O01  tells(n) or its timer stands : level[n] := out(n) -> the line n if it changed, each at its clock's event.  Else level[n] := 0, a message if not told, then told := 1
I01  after an event and a write : irq := (raw & ena <> 0) -> the line if it changed and there is one; in such a write -> the end of the batch
T02  the next tick : the next event of T01. A timer with quiet(t) has none: its periods pass together, start and rest as if they had come one by one, including turn and high of the idle channels
R01  the sample for pwms of channel n : timer runs and on : period = P div rate / hz, high = min(width, max(P - h, 0)) div rate / hz, both in clocks, rounded down.
     high = the period when L >= P and h = 0. Not running, not on or a period of 0 clocks : not enabled
```

R01's channel is the consumer's. A change of `now`, `on`, `h`, the fractional width or the timer reaches it when it takes effect.
For a transfer at overflow this is the clock of the overflow, even when the tick comes late.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside; all bits into each register, both chips | X |
| F02 | 5 kHz with 13 bits from APB, 50 Hz with 14 bits from the crystal, rates 160 and 240 MHz; 6 bits with the divider 259 from APB, periods of 129.5 and 194.25 clocks | each edge at its clock over 1000 periods, no drift |
| F03 | duty 0, 1, half, 2^res, more; hpoint 0, middle, beyond the period | low; pulses; high |
| F04 | sixteenths 1, 5, 15 | that many of 16 periods are one count longer |
| F05 | duty, hpoint, timer and on changed with and without PARA_UP | at the next overflow; not |
| F06 | PARA_UP on a timer that stands; stop with an idle level 1 | at once |
| F07 | a fade up of 3 steps of 5 in 2 cycles, one down, NUM 0, one that is replaced on the way | `now` after each overflow, the interrupt |
| F08 | the divider changed while it runs, with PARA_UP | the new period after the next overflow |
| F09 | PAUSE, RST, the clock off and on | the count stays, is 0, goes on |
| F10 | raw t set again after a clear; OVF_NUM 0 and 4, OVF_CNT_RESET | in the next period; each and every fifth overflow |
| F11 | a timer that nobody uses for 1 s, then a channel | no event, and the phase is right |
| F12 | a period of 99 and of 100 clocks | no edges, a message once; edges |
| F13 | two channels on one timer, one on two in turn | same phase |
| F14 | the sample for `pwms` | F02's, F03's |
| F15 | a tick that comes late by several periods | edges in order, as on time |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: in a pulse, in a fade, with registers that wait, a timer that stands at a count, a fraction, the
interrupt high, a channel in the middle of sixteen periods.

## 5. Comparison with the code

X as in 2. The cursor distinguishes a served edge from one still due at the same clock. The short-period message needs its own latch.

On the first advance after loading, an active timer whose overflow is more than a millisecond behind starts again at count 0.
This bounds the work if a broken start would otherwise make the part replay a long history of edges. Quiet timers keep their phase.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | T01 | Which of 16 periods are longer. F: the first ones |
| O2 | U01 | The duty is taken with PARA_UP also when START is 0 |
| O3 | W01 | PARA_UP while the timer stands. F: at once, as nothing would come |
| O4 | E01 | START falls when the fade is over |
| O5 | V01 | A pause keeps the fraction of the divider's clock. F: it begins again |

### Simplifications

- The divider gives the mean, not A and A + 1 clocks in turn.
- A line does not show pulses of a period below 100 clocks: a camera's clock would stop the CPU at every edge. `pwms` has the sample.
- Light sleep, TICK_SEL and OVF_CNT_RESET_ST are only kept.
