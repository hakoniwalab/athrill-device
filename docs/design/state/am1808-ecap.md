# AM1808 eCAP

Code: `am1808_ecap.c`, `am1808_pwm.c` and `am1808_pwm.h` in `src/models`.
Manual: AM1808 Technical Reference Manual, SPRUH82C, 15.2 and 15.4. Data sheet: SPRS653E, 3.7.9 and
6.28. Numbers below have the prefix `ADV-ECAP-`.

One set of X for each of the three modules. This covers the timer in both modes, the APWM pin and the
three timer events. Capture sources can be forced by software.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `i` | board | 0, 1 or 2. Base `0x01F06000 + i*0x1000`, IRQ `69 + i` |
| `clock` | machine and module rates | machine clocks per ASYNC3 clock. Both rates are positive, their ratio is a whole number in 1..0xFFFFFFFF |
| `mux` | SYSCFG | pin selected for ECAPi_APWMi |
| events | processor, DMA, board | reads, writes, reset, changes of route |
| events | runtime | clock T, tick, PWM calls, listener and context for each channel, if any |

See TRM Tables 6-9, 10-23, 10-24, 11-1 and data sheet Table 6-122. For 0, 1, 2 use
`PINMUX2[31:28] = 2`, `PINMUX1[31:28] = 4`, `PINMUX1[3:0] = 4` respectively.
The board gives the base, IRQ lines and one `athrill,pinmux` triple per channel
(register, field from the low end, value). The module rate comes from `clock-frequency`,
fixed clock 0 or the target clock lookup, in that order. The model uses the ratio at
connect. It does no time or rounding conversion (`am1808.h:60-77`, `am1808_pwm.c:12-51`).
SYSCFG feeds the route at reset and on changes (`am1808_control.c:23-38,159-177,302-306`).
There is no external sync event in this model. The gate is always on.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `n, phase` | u32 each | any | TSCTR at the last processed edge or write, CTRPHS |
| `p, c, sp, sc` | u32 each | any | CAP1 to CAP4, active period and compare, their shadows |
| `ctl1` | u16 | any | ECCTL1, including input settings |
| `ctl2` | u16 | bits in 0x06F7 | ECCTL2 without the commands |
| `en, flags` | u8 each | bits in 0xFE | ECEINT and source bits of ECFLG |
| `int` | bool | | ECFLG bit 0 |
| `wrap` | bool | | a transfer left the old count in TSCTR, zero comes next |
| `start` | u64 | through T | start of the current span of output |
| `first`, `next` | u64 each | running only | first edge of the span and next edge the model has yet to process |
| `base` | bool | | raw level at start, before any edge in this span |
| `past` | sequence | 0..4096 spans | old output, oldest first, as lengths and high clocks per channel |
| `warn` | bool | | warnings already printed, kept across reset |

### Conditions

- The four CAP words can be set in either mode. There is no bound on c in terms of p.
  A write can leave n above p. A stop holds n and the level. ECCTL1[13:9] divides input
  events only (15.2.2.1).
- In F, enabled flags imply INT after I. In the code a clear can leave them set with INT
  off. INT can also stay set with no source flags. In the code ctl1 has only bits in 0xC1FF.
- A set wrap requires APWM and no tick yet in this span. It can survive a stop or a
  change of CAP1. Even n = p does not prove a transfer took place.
- The old spans are nonempty and meet end to end at `start`. Each stores the set of high clocks
  relative to its start, e.g. as runs with a repeat count. A disconnected channel has the
  empty set. The current span may be empty. The oldest start is inclusive.
- During a run, `start < first <= start + step`, `next = first + ticks * step` and
  `ticks >= 0`. The last processed edge, if any, is at or before T. A tick can leave
  `next <= T` if no deadline was reached. Any due time is after T at a settled snapshot.
  Use clocks with room for the next edge, T+1 and the period products. A deadline at or
  beyond 2^64−1 is absent. The code uses unsigned 64-bit arithmetic.

### Worked out, never saved

```text
running, sync, pwm, pol = ctl2 bits 4,5,9,10
O, P, C = 0x20, 0x40, 0x80              overflow, period, compare
ECFLG   = flags | int
ready   = (flags & en) != 0 and not int
selected = mux and pwm
step    = clock
length  = p + 1                          full APWM cycle, up to 2^32
active  = min(c,length)                  active edges per full cycle
L       = pwm and (wrap or n <= p) ? length : 2^32
origin  = wrap ? 0 : (n + 1 - ticks) mod L
ticks  = running ? (next - first) / step : 0
oldest = start - sum of the lengths in past
dist(a) = (a + L - origin) mod L         distance in edges from first
```

The following rules give the span in the code, including its faults. Use them for test 2.
For test 1 use the corrected events in F. At each commit, plan a repeating list of
actions at phases 0 through L−1. The first edge uses `origin`. Sort by distance, drop
keeps, and merge ties by the priority below. At time t in the span, take `base` and
apply the actions at `first + (dist(a) + j*L)*step <= t` for j = 0,1,... in time order.
Call this raw result `raw(t)`. With the timer stopped it is just `base`.

In APWM set the raw level to (c != 0) at phase 0, clear at c if 0 < c <= p.
There are no actions in capture mode. High means `selected and (raw xor pol)`. In a steady APWM cycle the first active counts have raw 1.
For a sample the high time is `step * (pol ? length-active : active)` in that cycle.
H04 also covers a long count past p.

For the code's deadline take the earliest of these times at or after next, or none
if stopped. Use `hit(a) = next + ((a-origin-ticks) mod L)*step`.

- APWM with n > p and no wrap: hit(0).
- APWM with p != sp or c != sc: hit(p).
- With INT clear and the source enabled: hit(p) for P in APWM, hit(c) for C in APWM
  if c <= p, hit(0) for O if L = 2^32.

At each processed edge the code uses `a = (origin+ticks) mod L`, sets n to a and
clears wrap. In APWM it sets P at a = p and C at a = c <= p. For L = 2^32 it
sets O at a = 0. It checks I only if there is a hit. At a deadline only, if APWM
and a = p, set wrap and transfer both words. This also applies to an IRQ deadline
with equal shadows. The return of the transfer is whether either word changed.
A batch gives the union of the flags over its edges. See `am1808_ecap.c:43-125`.

## 3. F

Each block runs in order. For an edge, T in the IRQ rule is the edge clock, even
when catching up. IRQ means a rise then a fall. Use the rules marked
Open for cases the sources leave in doubt. Section 5 gives the exact way to keep the
code's state for test 2, even where a test of F fails.

### Clock, bus and PWM calls

These rules apply to both parts. A span starts on reset, a handled write, a change of SYSCFG
inputs or a due transfer. The PWM interface uses machine clocks and channel 1 only.
See `athrill_device_if.h:65-69,84-113` and `am1808_pwm.h:10-24`.

```text
U01  tick at T : if due <= T do U02. Return DEADLINE and due - T, or 2^64-1 if absent
U02  through T : while due <= T, advance through due, transfer and do B at due
U03              advance through T. If running and next <= T, take 1 + floor((T-next)/step)
                 edges in order, adding step to next for each. Else no step
U04  bus : reject with -1 outside 0x1000 bytes from base, a null read result,
           size other than 1,2,4 or crossing a 4-byte boundary.
           For a write at offset 0x34 or above return 0 now, even for REVID.
           Else U02, then R or V
U05  read the addressed bytes, little endian. A write merges them with the read word,
     works low half first on touched halves only, then does B once.
U06  SYSCFG : if gate and routes are unchanged stop. Else U02 with old P,
              take the new P and do B with no changed bits. Before reset just take P
B01  at t : if t > start append [start,t) to past, dropping the oldest if over 4096
B02  start := t. If running starts or its step changes, next := t + step.
     If still running at the same step keep next. Set first := next when running
B03  take the new base from the level after the event. Plan the new span and its due
B04  in channel order, for a listener, report (channel,t,sample) if selection changes
     or if selected and (running changes or (running and this channel is marked))
B05  request a tick if the hook exists
H01  all PWM calls : bad channel or null result pointer where required : -1
H02  watch_changes : U02, replace the listener in P (null removes it), no first call
H03  sample : U02, return (0,0,0) if unselected or stopped
H04  else : starting at base apply one full pass of L edges. Measure high time h in
     the next pass of L*step clocks, each edge holding for step. If the raw level
     ends where it began that pass, return (1,L*step,h). Else add the next pass
     and return (1,2*L*step,total high)
H05  high_time(from,to) : if to > T return -1. Else U02 then H06
H06  high_time_at_boundary(from,to) : no update. If from < oldest, to < from or
     due < to return -1. Else return the number of high clocks in [from,to)
     from past and the current span. Off counts as low. Equal ends give 0
```

Success gives 0 and the result where asked. A listener cannot call back into the part.
The separate period watch is absent. B04 is for changes, even if the sample is the
same. A stop holds the last level for H06. A change at t counts from t if a new span starts there. The new span begins at the match,
with the last level of the old period. See Q02.

### Counter and interrupt

The raw level q is the level held at the time of the event. Use it for the rest of
the event and as the new base in B. The pin is off unless selected. In a whole period
the raw level is `n < c`. A write can break this rule (Q01). The clock of a match is
the edge that reaches the count. The last count still gets a full clock at the old
level. See 15.2.2.4 to 15.2.2.8, Figures 15-8 and 15-9, Tables 15-21 and 15-23.

```text
I01  ready : int := 1; -> irq(69+i) at T

D01  not running : hold n and q, stop
D02  last := pwm and (wrap or n = p);  old := n
D03  n := last ? 0 : (n+1) mod 2^32;  wrap := 0
D04  old = 0xFFFFFFFF and n = 0 : flags := flags | O
D05  pwm and n = 0 : q := (c != 0)
D06  pwm and n = c and c <= p : q := 0;  flags := flags | C
D07  pwm and n = p : flags := flags | P;  wrap := 1
D08  if any flag hit : I
D09  if pwm and n = p : mark channel 1 if p != sp or c != sc;  p := sp;  c := sc
```

The match uses the old words. A wrap after a transfer takes precedence over a test of
the new p. A period hit sets P even with the enable off. In capture mode the counter
runs through all 32 bits. Q02 covers a first zero, a stopped match, the extra flag at
the largest period and the exact time of the load. A load with different words always needs a deadline.
With equal words the code sets wrap only at a deadline, as set out in section 2. A normal period hit with
no transfer still sets P. The flag check at that hit comes before the load.

### Register reads and writes

Offsets are hex. See 15.4 and Tables 15-13 to 15-26. For CAP words use the whole
merged value. Commands read zero. Unlisted reads give zero and unlisted writes
have no register effect.

```text
R01  00 TSCTR, 04 CTRPHS, 08 CAP1, 0C CAP2, 10 CAP3, 14 CAP4 : n,phase,p,c,sp,sc
R02  28 ECCTL1, 2A ECCTL2, 2C ECEINT, 2E ECFLG : ctl1,ctl2,en,ECFLG
R03  30 ECCLR, 32 ECFRC : 0
R04  5C REVID : 0x44D22100

V01  TSCTR : n := v; wrap := 0
V02  CTRPHS : phase := v
V03  CAP1 : p := v; pwm : sp := p
V04  CAP2 : c := v; pwm : sc := c
V05  CAP3 : sp := v
V06  CAP4 : sc := v
V07  ECCTL1 : ctl1 := v
V08  ECCTL2 : ctl2 := v & 0x06F7; v bit 8 and sync : n := phase; wrap := 0
V09  ECEINT : en := v & 0xFE; I
V10  ECCLR : flags := flags & ~v; v bit 0 : int := 0; I
V11  ECFRC : flags := flags | (v & 0xFE); I
V12  ECFLG, REVID : no change
V13  after a write, not pwm : wrap := 0
V14  entry to APWM : sp := p; sc := c                                      Open Q01
V15  pwm and (entry or TSCTR write or SWSYNC command or CAP2 write at n = 0) :
         q := (n < c)                                                      Open Q01
V16  if not pwm and (running or ctl1 bit 8) and not warn :
         -> capture warning; warn := 1
V17  mark channel 1 if CAP1 or CAP2 changed in APWM, or pwm or pol changed
Z01  reset : clear X except warn. ctl2 := 2; start := T; -> irq low; B with no changed bits
```

V10 takes all the clears together before I. A force can set any source bit, even in
the other mode (Q05). RE-ARM has no capture sequence here. The software sync uses
the new enable, even when stopped. With sync off the command still runs V15. A write
to CAP2 away from zero holds q until an edge changes it. A stopped change of polarity
changes the sense of q. See Q01 and Q03. In test 2 use the code’s reset of ctl2 to zero,
the 0xC1FF mask in V07 and no I in V10.

## 4. Test specifications

Use module 1, clock = 1, mux on unless stated. Start at T = 0. Each row starts
from reset. For APWM set bit 9 first, then CAP1 and CAP2. Unless stated, start
at count 0 and set RUN at 0. The first step is at 1. Read after the edge at
each named clock. A trace of one period covers [0,p+1). Check the return codes,
the IRQ pulse order and the change calls as well as the words. Differences from
F are in section 6.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, D01, R01-R04, V12, U04-U05 | reset, wait, write all ones to ECFLG and REVID, read all | ECCTL2 2, REVID 0x44D22100, other words 0. Off, no pulse. Code gives ECCTL2 0 |
| F02 | V01, V03-V08, V13, V16, D02-D04, R01-R02 | capture, write CAP1..4 = 2,1,7,5, ECCTL1 = 0x3E00, run 4 clocks, reset and run again | counts 1,2,3,4, CAP words unchanged, no flags or level. ECCTL1 0x3E00. One warning across both runs. Code reads 0 |
| F03 | V01, V09, D02-D04, D08, I01 | capture, O enabled, TSCTR 0xFFFFFFFE, run two edges | 0xFFFFFFFF then 0, ECFLG 0 then 0x21, pulse 70 at 2 |
| F04 | V03-V04, V08, V14-V15, D02-D09, H03-H06 | APWM 4, try c = 0,1,2,4,5,6. Repeat with pol set | 00000,10000,11000,11110,11111,11111, then inverses. Samples (1,5,h) with h = 0,1,2,4,5,5 then 5,4,3,1,0,0. At 5 flags 0xC0 for c <= 4, else 0x40 |
| F05 | V05-V06, D07-D09, R01, B01-B05 | APWM 4,2. At 1 write CAP3 = 6 and CAP4 = 3. Watch, tick at 4 and read at 4,5,8 | at 4 count 4, flags 0xC0, CAP words 6,3,6,3. Call (1,4,(1,7,3)). At 5 count 0, at 8 count 3. [5,12) is 1110000 |
| F06 | V03-V06, U05, R01 | stopped in APWM, shadows 9,8 then active 5,3. Write 0x1234 to upper half of CAP2, then 0xAB to its low byte | 5,3,5,3 then 5,0x123400AB,5,0x123400AB |
| F07 | D06-D09, V09-V10, I01 | APWM 4,2, enable P and C. Read at 2 and 4. Clear 0x81 then 0x41 at 4 | 0x81 then 0xC1, one pulse at 2. Clear gives pulse at 4 and 0x41, then 0 and silence. Code gives 0x40 on first clear |
| F08 | V09-V11, R02-R03, I01 | stopped, force 0xFE, enable 0x04, clear 4 alone, force C, clear all | 0xFE,0xFF with one pulse,0xFB,0xFB,0. Both commands read 0. No count change |
| F09 | V10-V11, I01 | enable P and C, force both, clear INT twice, clear 0xC1 | 0xC1 and one pulse on each of the first three writes, then 0 and silence. Code pulses only on force |
| F10 | U06, B04, H02-H06, D06 | APWM 4,2, mux off. Watch. Select at 1, deselect at 2, select at 3 | calls at 1,2,3 with (1,5,2), (0,0,0), (1,5,2). High time [0,5) is 1. C set at 2 even with mux off |
| F11 | V02, V08, V15, R02 | stopped, phase 17, write 0x100 then 0x120 to ECCTL2 | count 0 then 17, bit 8 reads 0 both times |
| F12 | V08, D01, U03, H03-H06 | APWM 4,2 stop at 1, restart at 4, read at 5 | count 1 and high over [1,4), sample (0,0,0) while stopped. At 5 count 2 and low. High time [0,6) is 5 |
| F13 | U01-U03, H05-H06, B05 | clock = 3, APWM 4,2, enable C. Tick at 2, ask at boundary through 6 then 7, tick at 6. Read at 8 | interval 4, high time 6 then -1. Pulse at 6, then no due. At 8 count 2, high time [0,8) is 6. Request a tick on each commit |
| F14 | V01, V04, V08, V14-V15, V17, H02-H04 | capture write 4,2,7,5, enter APWM and run. At 1 write CAP2 = 1, then 3 at 2, then TSCTR = 1, invert | entry copies 4,2 into shadows. High at 1, still high at 2, high on count write, low on inversion. For a visible hold, instead write CAP2 = 4 at 1 and = 1 at 2. At 2 raw is still high, sample (1,5,1) |
| F15 | U04-U05, H01-H02, H05-H06 | try sizes 0,3, half at byte 3, offset 0x1000, null result, channels 0,2, reversed range and future end in H05. Remove listener | -1 for each invalid call. Removal succeeds. No later call. A word write 0x02103E00 at 28 gives ECCTL1 0x3E00, ECCTL2 0x210. Code gives 0 and 0x210 |
| F16 | B01-B03, H06, U05 | stopped selected APWM 4,2 at 0. Write phase once per clock 1..4097. Ask [0,1), [1,4097), [4097,4097) | -1,4096,0. Reset at 4097 makes [1,2) unavailable |
| F17 | D03-D09, U02, V01, V08 | APWM p = 0xFFFFFFFF, c = 1, start at 0xFFFFFFFE with P and O enabled. Read at 1 and 2 | count 0xFFFFFFFF then 0, flags 0x41 then 0x61, pulse at 1. With O alone the pulse is at 2. Code uses the same clocks here |
| F18 | V10-V11, V13, D02-D05, H04 | capture, enable and force P. Clear all. Enter APWM 4,2, write TSCTR 0xFFFFFFFF, run one edge | pulse on force, then flags 0. At 1 count 0, flag O, high. A stop or exit from APWM retains CAP words |
| F19 | U01-U03, B01-B04, H02, H06 | APWM 4,2. At 1 write CAP3 = 1, CAP4 = 0. Catch up at 8 | call at 4, sample (1,2,0). Counts at 4,5,6,7,8 are 4,0,1,0,1. High time [0,8) is 2 |
| F20 | U01-U03, D03-D09, H04 | APWM 4,2, write TSCTR 7, enable O, run one edge. Then write TSCTR 0xFFFFFFFF and run one edge | at 1 n = 8, low. After the write and step n = 0, high, one pulse, flags 0x21. Before the wrap the sample is (1,4294967296,2) |

### 2. Goes on the same

At every step, restore X into a fresh reset part with the same P and clock. Catch
all outputs, reads, times and X after every further event. Use the code's results
on both sides, including the faults. Restore itself gives no output. Include these
moments.

| Test | Moment | What has to follow, once |
|---|---|---|
| S01 | F05 at 1 after CAP3 only, then after CAP4 | compare at 2, transfer at 4, new compare at 8 |
| S02 | F19 at 4 just after transfer, with old n = 4 and new p = 1 | zero at 5, next period at 6 |
| S03 | F03 at 1 | overflow and pulse at 2 |
| S04 | F07 at 2 and 4 | no further pulse before clear. Code gives 0x40 after the first clear |
| S05 | F08 before enable | the enable gives one pulse |
| S06 | F08 after enabling, clear all sources alone | INT stays set. Force 4, then clear INT alone. Code gives 4 without a pulse |
| S07 | F10 at 3 | low on selection, high at 5. Old high time still 1 |
| S08 | F12 stopped, then restarted at 4 | held high and fall at 5 |
| S09 | F11 after writing phase | load 17 only when enabled |
| S10 | F13 after a read at 4. No commit since 0 | first 3, next 6, n = 1. Compare at 6 and high time 6 |
| S11 | F16 after the ring wraps, then after reset | oldest 1, then 4097 |
| S12 | F02 after the first warning | no new warning on the second run |
| S13 | F14 in the hold case, stop at 2 | high despite n = 2 and c = 1 |
| S14 | clock = 3, APWM 4,2. At 3 write CAP2 = 1, then read at 9 | base high, first 6, next 12, n = 3. The old fall is skipped, high time [3,9) is 6 |

### 3. Nothing too much: leave one out

Repeat test 2, dropping one value at a time to its reset value. Compare the first
difference, including X. For a missing time use the reset clock of the scenario.

| Left out | At | What differs |
|---|---|---|
| `n` | S03 | no wrap on the next edge |
| `phase` | S09 | load 0 |
| `p, c` | S01 after both writes | CAP1 or CAP2, period or compare |
| `sp, sc` | S01 after both writes | new period or high time at 4 |
| `ctl1` | F02 after write | ECCTL1. Use 0x0101 too so the code has a nonzero word |
| `ctl2` | S08 restarted | no count or output |
| `en` | S03 | no pulse |
| `flags` | S05 | no pulse on enable |
| `int` | S06 | force 4 sends a pulse |
| `wrap` | S02 | next count 5 instead of 0 |
| `start` | S08 stopped | wrong time of the last span break, hence wrong oldest time |
| `first` | S14 | a reset clock of 0 violates start < first. If used, it adds a false fall at 3, giving 0 instead of 6 in [3,9) |
| `next` | S10 | a reset clock fails next >= first. The next compare must be at 6 |
| `base` | S13 | H06 gives 0 instead of 1 for [2,3) |
| `past` | S11 before reset | [1,4097) fails instead of 4096. At S07 dropping the high span loses the one high clock |
| `warn` | S12 | second warning |

## 5. Comparison with the code

`Ecap` in `am1808_ecap.c:16-20`. The offsets here are hex. F's reset and full
ECCTL1 mask are the right ones. For test 2 use the actual reset and mask.

| Member | Class | How |
|---|---|---|
| `pwm` | by member | shared part below |
| `reg` at 00..14 | X | n, phase, p, c, sp, sc |
| `reg` at 28..2E | X | ctl1, ctl2, en, flags and int. Pack low half first, `am1808_ecap.c:22-41,163-185` |
| other `reg` | worked out | 0 except REVID = 0x44D22100, `am1808_ecap.c:140-146,196-224` |
| `warned` | X | warn, `am1808_ecap.c:226-230` |
| `wrap` | X | wrap, `am1808_ecap.c:58-59,104-105,117-124,171-174,209-211,243-245` |

### The shared part

`Am1808Pwm`, `PwmFunctions`, `PwmWave`, `PwmEdge` (`am1808_pwm.h:10-47`).
Here and below a bare line number in this table refers to `am1808_pwm.c`.

| Member | Class | How |
|---|---|---|
| `device` and its `node, target_ops, target, resources, context, base` | P | `am1808.h:8-15,41-58` |
| `functions` and its `plan, advance, transfer`, `channels, mux, irq, clock` | P | create and connect, 12-51 |
| `gate, selected` | P | U06, 256-277. Gate is always on for one channel |
| `callback, listener` | P | H02, 343-354. Bind the same receiver on restore |
| `running, step` | worked out | the formulas in section 2, 216-223 |
| `next` | X | while running. When stopped the old value is unused, 187-192,216-220 |
| `ticks, due` | worked out | section 2. Use the earliest deadline from the next edge, 108-116,187-213 |
| `level` | worked out | `ticks ? raw(next-step) : base`, 187-202,225-237 |
| `before` | worked out | scratch. At a due edge t it is `raw(t-1)` before transfer, 195-198. No use between calls |
| `wave.start, wave.first, wave.level` | X | `start, first, base` (first only when running), 225-237 |
| `wave.step, wave.running, wave.selected, wave.inverted` | worked out | step, running, selected and pol respectively, 229-237 |
| `wave.period, wave.phase` | worked out | L and origin above. Both 0 when stopped |
| `wave.edges, wave.count` | worked out | list above and its size. Each `PwmEdge.phase` is the distance from origin. `action` gives the winning code per channel, default keep, 81-106 |
| `history` | X | `past`. For each old wave, use its start, first, step, period, edges, count, level, selected, running and inverted as in H06. Its phase is already folded into the distances. Only the high clocks in its own span matter, 120-166,238-244,302-329 |
| `history_count, history_next` | worked out | length of past and that length mod 4096 with the oldest in slot 0. Ignore unused slots and unused channels |
| `reset_time` | worked out | oldest. A full ring can have lost the true reset time. Both lower bounds are checked, so the later one suffices, 59-64,305-310 |

A restore can use the original wave records as a packed form of the high sets. It need
only give the same sums for all subranges. A run of identical spans still needs its
breaks for the next eviction. Rebuild the current wave without a commit, pulse, tick
request or call to a listener. Do not advance to T just to take X.

### Was missing in F after the first draft from the manual

| Line | What was missing |
|---|---|
| U01-U03, B01-B03 | The clock ratio, edge times, skipped steps and deadlines. A change of step starts a fresh interval. `am1808_pwm.c:41-51,187-244,280-289` |
| U04-U06 | Bus size, byte merge, half order and route changes. `am1808.h:86-107`, `am1808_pwm.c:256-278`, `am1808_ecap.c:150-161,189-225` |
| B04-B05, H01-H06 | The actual outputs and queries. A flip can double the period. The last 4096 spans and the current one serve old reads. `am1808_pwm.c:118-185,245-253,291-364` |
| D03-D09, V15 | The last count, the held raw bit and the zero that follows a load. The period hit is at p, not a second hit at zero. `am1808_ecap.c:58-79,84-124,236-239`, 15.2.2.7-8 |
| V07, V09-V11 | ECCTL1 includes PRESCALE. Even without capture input the four force and enable bits are visible. Tables 15-20, 15-22 to 15-25, `am1808_ecap.c:166-185` |
| V14, V16-V17 | Entry copies CAP words. A warning survives reset. The changed bit comes from the active words and mode. `am1808_ecap.c:140-146,212-245` |

### Checked by hand

The tests above are specifications. The numbers use the edge rules and the
half-open clock ranges. They were then run, see below.

## 6. Findings

### Existing bugs

F gives the required result. Tests for these differences fail on the code as it stands.

| | Code | F and source | Seen by a program |
|---|---|---|---|
| B1 | ECCTL2 cleared on reset, `am1808_ecap.c:140-146` | Z01, Figure 15-24 | read 0 instead of 2. STOP_WRAP starts at event 1 instead of 2 |
| B2 | ECCTL1 masked with 0xC1FF, `am1808_ecap.c:166-168` | V07, Table 15-20, bits 13:9 | 0x3E00 reads back as 0. Only the input filter would use it |
| B3 | ECCLR only clears, `am1808_ecap.c:32-41,180-185` | V10, I01, 15.2.2.6, Figure 15-8 and Table 15-24 bit 0 | F07 loses pulse 70 at 4. F09 loses both repeats. An enabled flag can wait for another hit or write |

### Open

F uses the code here.

| | Code | Question |
|---|---|---|
| Q01 | `am1808_ecap.c:209-215,231-244`, V14-V15 | Figures 15-9 and 15-14 cover steady periods. Do entry, TSCTR, a sync command with sync off, or a compare write change the output at once? Does entry copy the words? 15.2.2.8 describes the copy on a write in APWM only |
| Q02 | `am1808_ecap.c:58-81,89-124`, D03-D09 | Tables 15-21 and 15-23 leave the first zero, equal shadows and the precise load edge in doubt. The code sets C at zero only on a step to zero. It sets O at zero for a 2^32 span, even after a period match. No repeated stopped match. A shorter new p may leave n above it until zero |
| Q03 | `am1808_ecap.c:169-175,200-225`, V08 | Tables 15-15 and 15-21 do not fix the delay or a tie with a stop or edge. The code loads at the write after any due edge. No queued command |
| Q04 | `am1808_ecap.c:150-161,189-225`, `am1808.h:86-107`, U04-U05 | 15.4 gives layout. Do byte and paired writes work this way? The code merges a whole CAP word before copying it. A write to REVID skips even the update |
| Q05 | `am1808_ecap.c:32-41,176-185,200-201`, V10-V11 | Table 15-25 allows all forces, Table 15-23 limits the events by mode. A force works in either mode. A clear at a match comes after the match |
| Q06 | `am1808_pwm.c:245-253`, `am1808_ecap.c:212-245`, B04, V17 | Does a TSCTR or phase jump count as a configuration change for a listener? The interface at `athrill_device_if.h:104-108` does not say. The code gives no call for the jump alone |

### Simplifications

| | What | Source |
|---|---|---|
| N01 | No capture edges, sequence, RE-ARM action or input filter. Force still works | warning in `am1808_ecap.c:226-230` |
| N02 | No sync input or output path. Only the local command works | written nowhere until now. Confirm against 15.2.2.4 and Table 15-21 |
| N90 | One fixed rate. No pad delay, debug halt or clock tree changes. No period watch. The PWM calls use the change and high time interface | `am1808_control.c:142-145` for fixed clocks. `am1808_pwm.c:356-364` for the calls. The other limits were written nowhere until now |

## 7. Decisions

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| B1-B3 | use the code's mask, reset and clear or the register rules | use Figures 15-8, 15-24 and Tables 15-20, 15-24. The rules cover the exact bits and the pulse | not opened |
| Q01-Q05 | use a steady waveform or keep the last edge and the code's order | keep the edge and the order for now. A chip trace with writes at a match can settle the timing | not opened |
| Q06 | report a jump or only a change of settings | keep the code's calls pending a rule for phase changes | not opened |
| N01-N02 | add input and sync paths or limit the model | limit it to the timer and APWM. The warning states the capture limit. Confirm sync | none |
| N90 | clock and pad model or fixed clock and logical output | fixed clock and logical output. The provider gives clock counts. Confirm the limits above | none |

### What a correction adds to X

The state is saved as the model has it today. When one of these points is corrected, the values are added and the version of the part's saved
state goes up. A file with the older version is refused.

| | Added | Why not now |
|---|---|---|
| N01 | the capture sequence, its divider and the filter | left out on purpose |
| N02 | sync on its way in or out | left out on purpose |
| Q03 | perhaps a command that waits | it acts at once until a chip shows something else |

None of the other points adds a value.

### Checked by running

`tests/state/am1808_ecap.c` applied all 49 lines of F, 18 moments, 45 saved values: every line was used, every moment was met, and each value made a difference
when left out. With broken values the restore took 1,373 of 2,000 states, and none did harm.
