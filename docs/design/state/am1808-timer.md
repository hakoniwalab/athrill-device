# AM1808 Timer64P

Manual: SPRUH82C, 11.3 and chapter 30. Data sheet: SPRS653E, 6.4.1, 6.30 and tables 6-6 and
6-129. Numbers below have the prefix `ADV-TIMER64-`.

The board guide (`docs/adding-a-board.md`, 4, AM1808) gives the fixed clock and the order of
the lines for `ti,da830-timer`. This covers the three general-purpose modes and the watchdog.
On the chip only Timer64P1 has a watchdog. The tests use that timer for watchdog mode except in F32.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `hz` | `clock-frequency`, else fixed clock 0, else target clock | timer clocks per second, positive u64 |
| `machine_hz` | target at reset | clocks of T per second, positive u64 |
| `watchdog` | chip | true for Timer64P1, the only timer with a watchdog (SPRS653E 6.30) |
| `base` | first `reg` | word aligned, size at least 0x80 |
| `lines` | `interrupts`, `interrupt-names` | 12 then 34, or one line if the first name is `combined`. Then a prefix of CMP0 through CMP7 |
| `reset_hook` | target | ABI minor at least 23, struct long enough for `request_system_reset` and that call present |
| `tick_hook` | resources | `request_tick` present |
| events | machine | reset, tick, read or write at T. The order of calls at one T is given |

The chip uses inputs 21, 22 and 23, 24 for timers 0 and 1. Timers 2 and 3 use 68 and 96
for the shared lines and 74 to 81 and 82 to 89 for the compares (table 11-1).
The board gives the links. A pulse means `irq_set(line, 1)` then `irq_set(line, 0)`.

## 2. Hidden state X

The first table is the state of the code, bugs included. The second gives the extra state
for F once the bugs are fixed.

| Name | Type | Range | Meaning |
|---|---|---|---|
| `tim[h]` | u32 | any, h = 12, 34 | TIM12, TIM34 |
| `prd[h]` | u32 | any | PRD12, PRD34 |
| `rel[h]` | u32 | any | REL12, REL34 |
| `cmp[i]` | u32 | any, i = 0..7 | CMP0 to CMP7, even with no line |
| `tcr` | u32 | mask 0x04C03FFE | TCR controls |
| `tgcr` | u16 | mask 0xFF1F | TGCR, including TDDR34 |
| `ctl` | u32 | mask 0x00070007 | INTCTLSTAT enables and period flags |
| `wd` | u16 | 0, 0x4000, 0x8000 | WDTCR, off, enabled or timed out |
| `key` | bool | 0 or 1 | waiting for DA7E |
| `aux[j]` | u32 | any, j = 1..3 | words at 04, 08, 0C |
| `last` | u64 | see C05 | source edges already taken, needed if the count can lag or the clock math can wrap |

| Extra for F | Type | Range | Meaning |
|---|---|---|---|
| `cap[h]` | u32 | any | CAP12, CAP34 |
| `high` | u32 or empty | any | TIM34 sampled by a wide TIM12 read |
| `wave` | u8 | 0..4 | pulse clocks left or the clock bit |
| `pre` | bool | 0 or 1 | first watchdog key given, still waiting to start |
| `lock` | bool | 0 or 1 | timeout before reset, even if the flag is cleared |

### Conditions

| | |
|---|---|
| C01 | A mask gives all bits that may be set. In the code EVTINTSTAT12 and 34 are always 0. The other bits of `ctl` may be set even with PLUSEN off |
| C02 | `key` implies WDEN. WDEN implies watchdog mode and both reset bits set. In F, `pre` implies `key` and `lock` implies WDEN clear |
| C03 | A write can put a count above its limit. A count at the limit is valid for a whole count step. TDDR34 may start above PSC34 |
| C04 | In F, CP12 gives `wave <= 1`. In pulse mode `wave <= PWID12 + 1` while the setting is fixed. `high` may differ from TIM34 |
| C05 | At a settled T, `last = edges(T)`. With skipped ticks, `last <= edges(T)` on the normal clock grid. The count and divider are as of `last`. After a wrap of the clock products (N28) `last` can exceed `edges(T)` |
| C06 | No part of an IRQ pulse or of a call is saved. The target owns the pending IRQs and reset request. The runtime owns its tick requests and due times |

### Worked out, never saved

Fields are those of tables 30-17 to 30-19 and 30-24. `x34:x12` means `(x34 << 32) | x12`.
A write to a pair writes both words. Use full precision unless a width is given.

```text
wide, split, dog, chain = TIMMODE = 0, 1, 2, 3 respectively
pair = wide or dog
halves = split ? [12, 34] : [12]
n, p, r for 12 = pair ? (tim34:tim12, prd34:prd12, rel34:rel12) : (tim12, prd12, rel12)
n, p, r for 34 = tim34, prd34, rel34                    split only
width = pair ? 64 : 32
step(x,w) = (x + 1) mod 2^w
M = 2^64 - 1
edges(T) = floor(T * hz / machine_hz)
at(k) = ceil(k * machine_hz / hz)                       k >= 1
phase(T) = (T * hz) mod machine_hz
e[12] = dog ? (WDEN and not pre ? 1 : 0) :
        (TIM12RS and (split or TIM34RS) and not CLKSRC12 ? ENAMODE12 : 0)
e[34] = split and TIM34RS ? ENAMODE34 : 0
go(h) = e[h] != 0 and (n != p or (p != 0 and e[h] != 1))
busy = any go(h) or WDEN
read_reset(h) = split and PLUSEN and READRSTMODEh
route(h) = combined if wired, else the line for h
match_irq(h) = not PLUSEN or PRDINTENh
TCR = tcr | (wave != 0)
TGCR = tgcr
WDTCR = wd
INTCTLSTAT = ctl
pending(h) = PLUSEN and PRDINTENh and PRDINTSTATh
active(line) = any pending(h) for h routed to line, including 34 outside split
```

`n, p, r` and `e` in a rule for h refer to that half. Use mode 3 with PLUSEN set
(30.1.5.1). For mode 3 without it, see N25. The fixed grid starts at zero. Neither
a reset nor a write starts a new grid. A tick reports the first clock of the next event
as a distance from T, or `M` for none. A tick request asks for a new check on the next
runtime tick. The two hooks are outputs of this part.

## 3. F

### On a tick or a bus call

Offsets are in hex. `a` is the byte address, `s` the size. A call acts at the clock of
the target. At a settled clock the advance takes no more edges. The tests use word
accesses unless marked. See N27 for other sizes.

```text
B01  bus and (a outside [base, base+0x1000) or s not in {1,2,4} or (a mod 4) + s > 4
              or read with no result slot) : -> error -1; stop
B02  for k = last+1 through edges(T) : D at at(k)
B03  last := edges(T)
B04  tick : -> DEADLINE, interval from N; stop
B05  bus : o := 4 * floor((a-base)/4); b := 8 * (a mod 4); m := (2^(8*s)-1) << b
B06  read : R; -> (word >> b) & (m >> b); stop
B07  write : clear := (data << b) & m; v := (old word & ~m) | clear
B08  o = 00 or o >= 80 : stop
B09  before := active for each period line; V
B10  o in {24,44} : for each period line newly active since before : -> pulse(line)
B11  if tick_hook : -> request_tick
```

A valid bus call returns success. `old word` is the value before any read side effect.
In B02 the machine may have more than one edge at T. A skip is safe only up to the
next event. In F, marks at the same T keep their source edge order.

### One source edge

See 30.1.5.4, figures 30-5 and 30-7, tables 30-17 and 30-18. The tests of the divider
use its old value. `A` may stop its own block. `W` ends the edge on timeout.

```text
D01  hits := {}; matches := {}; due12 := go(12); due34 := go(34) if split else false
D02  not CP12 and wave > 0 : wave := wave - 1
D03  due12 and not chain : A(12)
D04  due12 and chain and tim34 != prd34 : tim34 := step(tim34,32)
D05  due12 and chain and tim34 = prd34 : tim34 := 0; A(12)
D06  due34 and TDDR34 != PSC34 : TDDR34 := step(TDDR34,4)
D07  due34 and TDDR34 = PSC34 : TDDR34 := 0; A(34)
D08  for i in matches in rising order, if wired : -> pulse(CMPi)
D09  for h in hits in order 12, 34, if match_irq(h) : -> pulse(route(h))
```

D04 and D05 are alternatives, as are D06 and D07. For a shared line with PLUSEN,
send just one pulse if both halves qualify on this edge. Without PLUSEN send both.
See N16 for the order and the shared line.

### A count step for h

See 30.1.5.4, 30.1.5.5.1, 30.1.8, 30.1.10 and 30.1.11. The normal period is
`p + 1` count steps. In chain mode the period hit is for 12. The divider alone
does not send one.

```text
A01  n = p : n := 0
             if e[h] = 3 : p := r; if chain : prd34 := rel34
A02          if h = 12 and CP12 : wave := 1 - wave
A03          stop A
A04  n := step(n,width)
A05  h = 12 and CP12 and n = 0 : wave := 1 - wave
A06  h = 12 and split and PLUSEN and n != 0 : matches := {i where cmp[i] = n}
A07  n != p : stop A
A08  dog : W; stop D
A09  hits := hits union {h}
A10  PLUSEN : PRDINTSTATh := 1; CAP for this count := n
A11  h = 12 and not CP12 : wave := PWID12 + 1
A12  e[h] = 1 : stop at this count; go(h) is now false
```

In A01 both period writes are inside the mode 3 test. In chain mode it changes both limits
(30.1.5.4.2.1.1 and .2). In A10 CAP is `cap34:cap12` in wide mode, else `cap[h]`.
See N23 for the other half. The flag is set even on a masked hit. A06 uses the
nonzero rule in 30.1.5.4.2.2. A compare alone changes no count or flag.

### The next tick

The next tick covers a period hit, a wired compare or a reload. A period hit
includes a masked hit or a watchdog timeout. For F, take the first such edge
after T.

```text
N01  for h in halves with go(h) : d := 2^width
N02      distance(x) := x-n if x > n else (p-n+1+x if n <= p else d-n+x)
N03      j := 1 if e[h] = 3 and n = p else distance(p)
N04      if split and h = 12 and PLUSEN :
             for wired i : x := cmp[i]
                 if x > 0 and (x <= p or (n > p and x > n)) : j := min(j,distance(x))
N05      if chain : q := prd34+1; a0 := tim34; f := 2^32
         else if h = 34 : q := PSC34+1; a0 := TDDR34; f := 16
         else : q := 1; a0 := 0; f := 1
N06      k := last + j*q - a0 + (f if a0 >= q else 0)
N07  interval := least of M and all at(k)-T with at(k) <= M
```

For `n > p`, a compare above p can occur before overflow if it is above n.
A compare above p at or below n cannot occur before the next period hit.
A zero limit with a nonzero count can be reached by overflow. At `n = p = 0`
the counter stays put. N03 takes the next reload even when no IRQ is enabled.

### Register reads

See table 30-8, 30.1.5.4.1.2, 30.1.5.4.2.2.6 and tables 30-9 to 30-25.

```text
R01  00           : word := 0x4472020C
R02  10, wide     : high := tim34; word := tim12
R03  14, wide     : word := high if set else tim34
R04  10,14, other : word := tim[h]
R05                 if read_reset(h) : tim[h] := 0
R06                     if e[h] in {2,3} : cap[h] := word; if e[h] = 3 : prd[h] := rel[h]
R07                     if tick_hook : -> request_tick
R08  18,1C        : word := prd[h]
R09  20,24,28,44  : word := TCR, TGCR, WDTCR, INTCTLSTAT respectively
R10  34,38        : word := rel[h]
R11  3C,40        : word := PLUSEN ? cap[h] : 0
R12  60+4*i       : word := cmp[i]
R13  04,08,0C     : word := aux[o/4]
R14  other        : word := 0
```

R05 sends no pulse. In a stopped or one-shot half only the count clears.
TDDR34 stays as it was and is outside CAP34. R03 uses the same sample until
the next R02. See N19 for a first read or a mode change.
The gaps at 2C, 30 and 48 through 5C read zero.

### Register writes

See 30.1.5.5.2, 30.1.7.1 and tables 30-13 to 30-25. Test `busy` before the write.
The active timer protects both count and period words, the controls except ENAMODE
and the global controls except the reset bits. A low reset bit holds its count.

```text
V01  10,14        : if not busy : tim[h] := v
V02  18,1C        : if not busy : prd[h] := v
V03  20           : if WDEN : stop V
                    mask := busy ? 0x00C000C0 : 0x04C03FFE
V04                 tcr := (tcr & ~mask) | (v & mask)
V05                 if CP12 : wave := (wave != 0)
V06  24           : if WDEN : stop V
V07                 mask := busy ? 3 : 0xFF1F
V08                 tgcr := (tgcr & ~mask) | (v & mask)
V09                 for h with TIMhRS = 0 : ENAMODEh := 0; if h = 34 : TDDR34 := 0
V10  28           : K
V11  34,38        : if not WDEN : rel[h] := v
V12  3C,40        : if not WDEN and PLUSEN : cap[h] := v
V13  44           : ctl := (v & 0x00050005) | (ctl & 0x00020002 & ~clear)
V14  60+4*i       : if not WDEN : cmp[i] := v
V15  04,08,0C     : if not WDEN : aux[o/4] := v
V16  other        : no change
```

V13 clears only the flags written with a 1. A full write back of a word read
from 44 can clear a second flag. The unused event flags stay 0. B10 models a late enable as a rising edge.
For writes to
a stopped half while the other runs, see N21.

### Watchdog

See 30.1.6, figure 30-10 and table 30-19. The first key arms the watchdog.
The second starts it from zero. After that it counts even while waiting for
the second key of a service. A bad key in service or a period hit calls W.

```text
K01  if clear & 0x8000 : WDFLAG := 0
K02  if not watchdog or not dog or (tgcr & 3) != 3 or lock : stop K
K03  k := v >> 16
K04  if not WDEN and (not bit14(v) or k != 0xA5C6) : stop K
K05  if not WDEN : wd := 0x4000; pre := 1
K06  if k = 0xA5C6 : key := 1; stop K
K07  if k = 0xDA7E and key and (not pre or bit14(v)) : key := 0; pre := 0; n := 0; stop K
K08  if pre and k = 0xDA7E : stop K
K09  W
W01  wd := 0x8000; key := 0; pre := 0; lock := 1; tim12 := 0; tim34 := 0
W02  if reset_hook : -> request_system_reset(0)
W03  else : -> diagnostic, watchdog timed out without a reset hook
```

The target takes the reset on the next clock (`athrill_device_if.h`, ABI 1.23).
The watchdog has no separate wired line here. The timeout flag can be seen before
reset. See N26 for the key and flag rules outside a normal service.

### Hardware reset

```text
Z01  all X := 0; high := empty; last := edges(T)
Z02  -> irq_set(line,0) for each period line in order, once if shared
```

## 4. Test specifications

Start at reset, `hz = machine_hz`, both hooks present. Unless stated, set TGCR
with both reset bits high, then set counts, limits, and other words with the
timer stopped. Enable last at 0. A read at T follows the edges at T. Use separate
lines unless stated. Unnamed words are zero. `mode` means ENAMODE. A hit with
PLUSEN sends a period pulse only with the period enable set. `none` for an interval
means `M`. Check all X after each call, including the clock, and all output calls
in order. The table gives the points to check in particular.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01-Z02, B01-B09, B11, R01, R08-R14 | Reset at 9. Read all words, write REVID and 2C, 30, 48, 5C, 80. Try size 3, size 2 at 13, offset 1000 and a null read | `last=9`, two low calls. REVID stays 0x4472020C, all other reads 0. Only the four gap writes ask for a tick. Invalid calls give -1 and no advance. Tick at 9 gives DEADLINE, none |
| F02 | D01-D03, D09, A01-A04, A07, A09, A11, N01-N03, N05-N07, R09 | Wide, limit 2, mode 2, PLUSEN off. Tick at 0 through 3 | Intervals 2, 1, 3, 2. Counts 1, 2, 0 at 1, 2, 3. Pulse 12 at 2. TCR 0x81 at 2, 0x80 at 3 |
| F03 | R02-R03, A04, A07 | Wide, mode 2, start 7:0xFFFFFFFE, limit 9:0. Read 10 at 1, 14 twice at 2, then both | 0xFFFFFFFF, 7, 7, then 0 and 8. No pulse. At 2 the interval is 4294967296 |
| F04 | D04-D05, A04, A07, A09, N05-N07 | Chain, TIM34 = 200, PRD34 = 202, TIM12 = 3, PRD12 = 4, mode 2 | Interval 3 at 0. TIM34 = 201, 202, 0. TIM12 = 3, 3, 4. Pulse 12 at 3 |
| F05 | D06-D07, A01-A04, R04, R09, N05-N07 | Split, 34 only, TDDR34 = 1, PSC34 = 2, TIM34 = 15, PRD34 = 16, mode 2 | Interval 2 at 0. Divider 2, 0, 1, 2, 0. TIM34 = 16 at 2, 0 at 5. Pulse 34 at 2. TGCR = 0x2207 at 1 |
| F06 | A06-A11, D08-D09, N04, V13-V14 | Split, PLUSEN, mode 2 on 12, limit 3, CMP0 = CMP2 = 2, CMP1 = 0, CMP3 = 3, period enabled. Four CMP lines. Tick at 0, 2, 3, 4 | Intervals 2, 1, 3, 2. CMP0 then CMP2 at 2. CMP3 then 12 at 3. No CMP at 4. `ctl` 1 through 2, then 3. CAP12 = 3 |
| F07 | D07-D09, A09-A10, B10, R09, V13 | Split, PLUSEN, both limits 2, both modes 2, PSC34 = 0, both period enables, shared line. Write 0x00010003 just after 2 | One shared pulse at 2, `ctl` 0x00030003. Then 0x00030001, no new pulse. At 5 one more pulse, `ctl` 0x00030003. Both CAPs = 2 |
| F08 | A01, A04, A09-A11, N03, V11, R08, R10 | Split, PLUSEN, 12 limit 3, mode 3, period enabled. Write REL12 = 5 at 1 | Count and limit 3 at 3, interval 1. At 4 count 0, limit 5. Pulses at 3 and 9 |
| F09 | R04-R07, R08, R11, V11 | As F08 with READRSTMODE12, read 10 at 2 | Returns 2, CAP12 = 2, count 0, limit 5, tick request, no pulse. Next hit at 7 |
| F10 | A04-A05, A07-A12, N02 | Split, mode 1 on 12, start 0xFFFFFFFE, limit 1, CP12 = 1 | Interval 3 at 0. Counts 0xFFFFFFFF, 0, 1, 1. TSTAT12 goes high at 2. Pulse 12 at 3 only, then none due |
| F11 | V01-V09, V12, V14, R11-R12 | Split, PLUSEN, write CAP34 = 6 and CMP7 = 9. Run 12 mode 2, limit 5. At 1 write 8 to 10, 9 to 18, 0xB0 to 20, 3 to 24, then 0x16 to 24 | CAP34 and CMP7 read back. Before the last write, TIM12 = 1, PRD12 = 5, TCR = 0x80, TGCR = 0x17. Then TGCR = 0x16, TCR = 0. At 2 count 1. Release with 0x17 and enable again. At 3 count 2 |
| F12 | D02, A01-A03, A11, R09 | Split, mode 2 on 12, limit 5. First PWID12 = 2, then fresh with CP12 = 1 | Pulse bit high at 5, 6, 7, low at 8. Clock bit toggles at 6 and 12. Both runs send 12 at 5 and 11 |
| F13 | B02-B04, N07 | `hz=2`, `machine_hz=5`, split, 12 limit 2, mode 2. Read at every T through 13 | Edges at 3, 5, 8, 10, 13. Counts 1, 2, 0, 1, 2 there. Pulses at 5 and 13. Tick intervals at 0, 4, 5 are 5, 1, 8 |
| F14 | D08, A06, A10, R11 | As F06 with no CMP lines. Repeat with CMP0 alone at 2 and the other CMPs zero | No CMP pulse. CAP12 = 3 at 3. First interval 3 in both runs. CMP0 still reads 2 |
| F15 | D01, D03, N01 | Wide, mode 2, start and limit 0. Then fresh with only TIM12RS and limit 4 | Count stays 0 and no pulse or deadline in either run |
| F16 | B02, D01-D03, D09, N07 | Split, 12 limit 2, mode 2, PLUSEN off. `machine_hz=1`, first `hz=3` then 6. Tick at 1 and 2 | Counts 0, 0. One pulse at each T for 3, two for 6. Next interval 1 in both runs |
| F17 | A10, B10, V13, R09 | Split, PLUSEN, both limits 2, both modes 2, only 34 enabled in 44. At 2 write 0x00010001, then 0x00030003 | Only 34 pulses at the hit. `ctl` 0x00030002. Enabling 12 sends a pulse on 12, `ctl` 0x00030003. Last write clears both flags, leaving 0x00010001 |
| F18 | D06-D07, N05-N07, R04-R07 | Split, 34 mode 2, PSC34 = 1, TDDR34 = 3, limit 2. Then fresh with PLUSEN, mode 3, READRSTMODE34, PSC34 = 2, limit 4, REL34 = 2. Read 14 at 4 | First interval 17. Divider 15 at 12, 0 at 13, 1 at 14, 0 at 15 with count 1, hit at 17. Second read gives 1, CAP34 = 1, count 0, limit 2, divider 1. Hit at 9 |
| F19 | A01, D04-D05, N03, V11 | Chain, PLUSEN, mode 3, limits 1 and 1, reloads 2 and 2. Write REL34 at 3 | Hit at 2. At 4 both counts 0, both limits 2. Next hit at 10. At 7 TIM12 = 1 |
| F20 | B05-B11, R13-R14, V13-V16 | Write 0x11223344 to each of 04, 08, 0C. Write 0xABCD at 05, read byte 06. In F07 just after 2 write byte 3 at 44 | 04 = 0x11ABCD44, byte 0xAB. Other two words unchanged. `ctl` 0x00030001, upper flag stays set. Each write asks for a tick |
| F21 | K01-K07, R09, V06, V10 | Watchdog, TGCR = 0xB, limit 5, start 2. Write 0xA5C64000 at 0, try to change TGCR, TIM12 and PRD12. Write 0xDA7E4000 at 4, 0xA5C64000 at 6 and again at 7, 0xDA7E4000 at 8 | At 4 before the second key, count 2 and no deadline. Then 0. At 8 before service, count 4. After service count 0, WDEN set, key clear, interval 5. No reset |
| F22 | A08, K03-K09, W01-W03, Z01-Z02 | As F21 with both keys at 4. Let it expire. Repeat with a bad key 0x12344000 at 6, then without a reset hook. Also try DA7E alone after activation | Timeout at 9, or at 6 on a bad key. Count 0, `wd` 0x8000, key clear. One reset request with reason 0, or one diagnostic without the hook. No period pulse. At hardware reset all clear |
| F23 | K01-K05, K08, V10 | Try the first key in GP mode, then in dog mode with just one reset bit high. With both high try 0, then 0xA5C64000, then 0xDA7E0000. After F22 timeout write 0x8000 then 0xA5C64000 before reset | First three writes leave WDEN clear. DA7E without WDEN leaves the watchdog pre-active. After timeout the flag clears, count stays 0 and WDEN stays clear |
| F24 | D09, V03-V05, V07-V09, B10 | Split, both modes 2, limits 1, shared line, PLUSEN off. Then fresh with 12 only, limit 2, CP12, stop at 3 by writing 8, then write 0 | Two pulses at 1 in the first run. In the second, at 3 the count is 0 and the bit high. On stopping it stays high. After writing 0 it lasts one more edge |
| F25 | R02-R03, R04-R07, V11, A10 | Wide, PLUSEN, mode 3, start 1:1, limit 1:2, reload 2:3. Read 14 before 10. Then fresh split mode 2 on 12 with READRSTMODE12 but PLUSEN off, read 10 at 1 with limit 4 | First read 1. At 1 CAP pair 1:2. At 2 count 0 and limit 2:3. Second run returns 1 and keeps count 1, no request |
| F26 | N01-N07, B04 | Wide mode 2, limit `M`, start `M-1`. Also chain with both limits 0xFFFFFFFF, initial counts 0. Tick at 0 and at 1 | Wide interval 1 then none, pulse at 1. Chain interval 18446744069414584320 then 18446744069414584319. No pulse yet |
| F27 | B01-B11, R04-R07, V13 | Split, PLUSEN, 12 mode 2, limit 4, READRSTMODE12. Read a byte at 10 at 2. Repeat without a tick hook. Then try an invalid read of size 4 at 11 | Returns 2, CAP12 = 2, count 0. Request only with the hook. Invalid read has no effect |
| F28 | A06, N02-N04 | Split, PLUSEN, 12 mode 2, start 8, limit 3, CMP0 = 9, CMP1 = 6, two CMP lines | Interval 1. CMP0 at 1, no CMP1. At 1 interval 4294967290. At 4294967291 the count is 3 |
| F29 | D01-D09, A01-A03, A06-A10, N03-N06 | Split, PLUSEN, both limits 1, both modes 3, both reloads 0, both period enables. Tick at 1, 2, 3 | At 1 pulse 12 then 34, flags both set, interval 1. At 2 both counts and limits 0, none due. At 3 still 0 |
| F30 | B02-B04, N07 | Split, mode 2 on 12, limit 4. Tick at 0, skip at 1 and 2, read at 2 before a new tick | At 2 before read, stored count 0 and `last=0`. Read gives 2 and sets `last=2`. Interval 2, then pulse at 4 |
| F31 | B02, D03, D07-D09, A01-A04 | Split, both modes 2, limits 3 on 12 and 1 on 34, `hz=4`. Tick at 1 | Pulses 34, 12, 34 in that order, both counts 0, interval 1 |
| F32 | K02, W01-W02 | On timer 0 use TGCR 0xB, limit 2, and both keys at 0 as in F21. Tick at 2 | No WDEN, count 0, no request for a reset |
| F33 | R04-R07, V01, V04 | Split, PLUSEN, stopped 12 with count 3 and READRSTMODE12. Repeat in mode 1 with count 3, limit 5. Read 10 at 0 | Returns 3, clears the count, no capture or pulse. Tick request in both runs |
| F34 | D06-D07, A12, N05-N07 | Split, 34 mode 1, PSC34 = 2, limit 1, `hz=5`. Tick at 1 | One pulse at 1, count 1, divider 0, none due. Repeat at `hz=7` with the same result |
| F35 | N02-N07, B04 | Chain, both limits 0xFFFFFFFF, both counts at limit, mode 2. Also try TDDR34 = 3 and PSC34 = 0 in split mode 2 on 34 with limit 2 | Chain interval none. Split interval 15, hit at 15 |

### 2. Goes on the same

Run at every step. Restore at the same machine clock with no output. Keep the target
and runtime state too. Compare all further calls, values, clocks and X. Include both
tick schedules in F30. A restored machine has to go on as the saved one, also where the code has a bug.

| Test | Moment | What follows |
|---|---|---|
| S01 | F03 after the carry before reading 14 | F gives the old high word, then the new pair |
| S02 | F04 at 2 | Divider clears and 12 hits at 3 |
| S03 | F05 at 1 | 34 hits at 2 and wraps at 5 |
| S04 | F06 before 2 and after 2 | The two compares once, then compare and period together |
| S05 | F07 before and after writing 44 | Both flags keep their own values. The pulse at 2 is past |
| S06 | F08 at 3 | The new limit takes effect at 4 |
| S07 | F09 just after reading 10 | CAP12 remains 2, no extra interrupt |
| S08 | F10 at 3 and 4 | The one-shot stays stopped |
| S09 | F12 at 6 in pulse mode, 7 in clock mode | Pulse ends at 8 or clock bit flips at 12 |
| S10 | F13 at 4 and 5 | Hit at 5 only once. Next edge at 8 |
| S11 | F11 at 2 before release | Held value, then the next count |
| S12 | F25 after setting both reload words | At 2 the new limit is 2:3 |
| S13 | F16 at 1 | Only the pulses at 2 follow |
| S14 | F20 after the three full writes | Read all three words, then make the partial write |
| S15 | F21 after the first key, then after the key at 6. Also run with both first keys at 4, one after the other | In F the count holds before activation. In service the count runs. With both first keys at 4 the next DA7E clears the count in both paths. If only the first key is given at 4, the code counts from there (N11) and resets at 7 |
| S16 | F22 before reset, then F23 after clearing the flag | Read 28, then try to arm again before reset |
| S17 | F30 at 2 before the read, with tick skip | The read catches up two edges |
| S18 | F06 with each CMP word in turn set to 2, before 2. Repeat with no CMP lines | Read that word. With all eight lines wired its pulse comes at 2 |
| S19 | F21 with the key pair together at 4, just after activation | The watchdog runs and expires at 9 without service |
| S20 | F31 just after 1, F34 after the hit | Next pulse order at 2, or no new hit and the same divider |

### 3. Nothing too much: leave one out

Use the reset value at the save clock. For a stored count behind T, dropping `last`
means using `edges(T)`. Read the named words before another write to them.

| Left out | At | What differs |
|---|---|---|
| `tim[12]` | S02 | At 3 count 1 instead of 4, no hit |
| `tim[34]` | S02 | At 3 divider 1 instead of 0, no hit |
| `prd[12]` | S02 | At 3 count 4 but no hit |
| `prd[34]` | S02 | F gives divider 203 at 3, no hit. Code gives 0 and 206 count steps |
| `rel[12]`, `rel[34]` | S12, each in turn | New limit 2:0 or 0:3 |
| `cmp[i]` | S18, each in turn | Word 0 instead of 2. With lines, its pulse at 2 is lost |
| `tcr` | S06 | No wrap at 4 |
| `tgcr` | S03 | No hit at 2. With just TDDR34 dropped the hit moves to 4 |
| `ctl` | S05 before the write | Read 0 instead of 0x00030003 |
| `wd` | S19, also S16 before flag clear | No timeout at 9, or no flag at 28 |
| `key` | S15 with both first keys at 4. Save at 6, then give DA7E at 7 | Timeout instead of service |
| `aux[j]` | S14, each in turn | The word reads 0 instead of 0x11223344 |
| `last` | S17 | Read gives 0 instead of 2 |
| `cap[12]`, `cap[34]` | S07, S05 before the write | F only. Read 0 instead of 2 |
| `high` | S01 | F only. R03 gives 8 instead of 7 |
| `wave` | S09 | F only. TSTAT12 is low too early or flips the wrong way |
| `pre` | S15 after the first key at 0 | F only. The timer runs and times out at 3 |
| `lock` | S16 after flag clear | F only. WDEN sets again |

## 5. Comparison with the code

`Timer` in `models/am1808_timer.c:14-22`, `Am1808Device` in `models/am1808.h:8-15`
and `AthrillClockRate` in `include/athrill_clock_rate.h:27-30`. Bare line numbers below
refer to `am1808_timer.c`. The index is the byte offset divided by four.

| Member | Class | Meaning |
|---|---|---|
| `device` and its `node, target_ops, target, resources, context, base` | P | create and connect (`:374-390`, `am1808.h:41-58`) |
| `rate`, `rate.hz`, `hz` | P | `machine_hz` at reset, `hz` at connect (`:389-391, 411-415`, `am1808.h:60-77`) |
| `period[2], compare[8]` | P | `lines`. Unused slots are zero from `calloc` (`:376, 390-405`) |
| `combined, compare_count` | worked out | first name equals `combined`, and length of the wired CMP prefix, at most 8 (`:393-404`) |
| `last` | X when lag or wrap is possible, worked out otherwise | `edges(T)` on the normal grid if settled. Otherwise save the source edge index with the raw words (`:253-262, 415`) |
| `reg[0]` | worked out | 0x4472020C (`:354-355, 416-417`) |
| `reg[1..3]` | X | `aux[1..3]`, all bits (`:319, 366-368`) |
| `reg[4..7]` | X | `tim[12], tim[34], prd[12], prd[34]` (`:10, 41-54`) |
| `reg[8], reg[9]` | X | `tcr, tgcr`. TSTAT12 always 0 in the code (`:79, 333, 368`) |
| `reg[10], service_key` | X | `wd, key` (`:109-111, 122-142, 418`). WDKEY reads 0 |
| `reg[11..12], reg[15..16], reg[18..23]` | worked out | all 0 from reset. No write path (`:319, 358-369, 416`). This includes the missing CAPs |
| `reg[13..14]` | X | `rel[12], rel[34]` (`:10, 183-186, 366-368`) |
| `reg[17]` | X | `ctl`. Only the two period flags can be set (`:172, 364`) |
| `reg[24..31]` | X | `cmp[0..7]` (`:10, 193, 280, 366-368`) |

The code needs neither an extra prescale fraction nor a pending reload. The count
at the limit and mode 3 imply the reload on the next step. The two dividers are
TIM34 and TDDR34 (`:57-80, 233-244, 275-277`). The code's driven period levels
are `active(line)`, and the CMP levels are low between calls (`:83-103, 167-176,
190-195, 343, 365, 419`). A restore must not drive the lines. The AINTC has its own
levels and pending bits (`src/aintc.c:41-54`). `Am1808DmaEvent` is unused here.

**When to keep last.** The state guide takes a snapshot after due events. If the
timer itself has been advanced to T, the normal grid fixes `last`. A runtime with
tick skip can pass over this timer before its deadline (`src/athrill_device.c:3966-3980`).
Its count then still belongs to an earlier edge. Keep `last` with those words.
For example, at T = 2 the same count 0 can be from a start at 0 with two skipped
ticks or a start at 2. The next read gives 2 or 0. No extra time value is needed
for a stopped timer on the normal grid. Use `last = edges(T)` there. The runtime's
own request and deadline are outside this part (`src/athrill_device.c:2635-2643,
3997-4004`). Do not run a tick just to fill a gap. The code can give a different
result when a span is split, as in F18 and F31.

### Was missing in F after the first draft from the manual

| Lines | What changed |
|---|---|
| B01-B11, R13-R14, V15-V16 | The code accepts subword calls and has three more writable words. Gaps are zero. A valid access first settles time. Even an ignored write can ask for a tick (`:311-325, 346-371`, `am1808.h:79-106`) |
| B02-B04, N01-N07 | A fixed clock starts at zero. The code reports a deadline and can be skipped. The active count alone cannot give the time of a skipped tick (`:253-307`, `athrill_clock_rate.h:32-43`) |
| A01, A06 | Chain reload changes both limits (30.1.5.4.2.1.1). The nonzero compare rule is in 30.1.5.4.2.2, before figure 30-6 |
| A05, A10 | Table 30-17 also calls for a toggle on reaching zero by overflow. A masked hit sets the period flag in the code (`:171-173`) |
| V09 | Reset holds the count (30.1.7.1). The draft test stopped short of reading it after release |
| A08, K01-K09, W01-W03 | The watchdog has its own count rules, key state and reset output (30.1.6, figure 30-10, `:106-142`). Only timer 1 has this use on the chip |
| Z02, D08-D09, B10 | The order of line calls, the distinction between pulses and levels, and a late enable (`:83-103, 167-176, 190-195, 343, 365, 419`) |
| S01, S07, S09, S15-S17 | `high, cap, wave` are needed for F only. The draft left out the code's key, watchdog word, auxiliary words and possible clock lag |

### Checked by running

`tests/state/am1808_timer.c`: F01 to F35 and further moments with their expected values, 51 in all, and 60 random runs. The clock products do
not wrap (N28).

| Test | Result |
|---|---|
| 1. next X, outputs, values read | equal in all, with the code's way in N1 to N14 and N33. Each of the 15 alone makes runs differ |
| 2. saved and put into a new model | equal in all. S01 to S20 were all met |
| 3. one member left out | each of the 22 members of the code's X makes runs differ, the words of `reg` one by one |
| conditions on what is saved | C01, C02, C04 and C05 always hold |
| 4. broken values | 2000, all accepted: no harm. The state function has no check, and needs none |

An earlier program with 200 other random runs found N33, the wrap of N28 and the late calls of N10.

### Existing bugs: the code differs from F

The tests of these rules fail until the code is fixed. The last column gives
the result of the code. A bare line number is in `models/am1808_timer.c`.

| | Code | F and its source | Seen by the program |
|---|---|---|---|
| N1 | `:318-319` reads the live high word | R02-R03, 30.1.5.4.1.2. A low read must take a sample | F03 gives 0xFFFFFFFF then 8, a pair one full low-word turn too high |
| N2 | `:167-176, 224-226, 320-323, 366-369, 416` never writes CAP, even on a bus write | A10, R05, V12, 30.1.5.4.3, tables 30-22 and 30-23 | F06, F07, F09 and F25 read 0 for every capture. F11 reads 0 instead of the written 6 |
| N3 | `:320-324` clears on the read-reset bit alone and leaves PRD alone | R05-R07, 30.1.5.1 and 30.1.5.4.2.2.6. PLUSEN is required. Mode 3 reloads | F09 gives 2 but leaves limit 3, so the next hit is at 5. F18 keeps 4 and hits at 15. F25 clears the count and asks for a tick even with PLUSEN off |
| N4 | `:319, 368, 416` keeps TSTAT12 zero | D02, A02, A05, A11, 30.1.10 and table 30-17 | F02 reads 0x80 at 2. F10 and F12 never see a high bit |
| N5 | `:333-342, 366-368` accepts active writes to TIM, PRD and all TCR and TGCR controls | V01-V08, 30.1.5.5.2 | F11 changes the running count to 8, limit to 9, TCR to 0xB0 and TGCR to 3. The mode changes to wide |
| N6 | `:334-339` zeros TIM on a low reset bit | V09, 30.1.7.1 | In F11 omit the four protected writes to isolate this. At 2 TIM12 is 0, then 1 at 3. The same applies to 34 |
| N7 | `:145-159, 190-196, 278-283` includes a zero CMP | A06, N04, 30.1.5.4.2.2 | F06 sends CMP1 at 4. At 3 the interval is 1 instead of 3. Unused zero words can fire on every wrap |
| N8 | `:94-103, 171-173, 343, 365` holds an enabled period line high until the flag or enable clears | D09, 11.3 and 11.3.1, 30.1.8 and 30.1.11. Each hit gives a pulse | In F07 clear the AINTC pending bit after 2. The shared input stays high after the write, so the hit at 5 cannot set the bit again (`src/aintc.c:41-54, 230-234`). With separate lines the same loss occurs if software leaves the flag set |
| N9 | `:209-212, 286-290` divides an initial value above the limit as if it contained whole ticks | D06-D07, N06, table 30-18 and 30.1.5.4.2.2.1. The next tick follows equality | F18 first interval 1. At 1 the code takes two count steps and hits, divider 0. In F35 the split interval wraps to `M`, so a skipped tick can miss the hit entirely |
| N10 | `:190-197, 200-250, 253-262` sends at most one pulse per match word per call and takes all of 12 first | B02, D08-D09, 30.1.5.4 and 30.1.8. Each match counts. `docs/design/tick-skip.md`, sections 1 and 2, requires quiet skips | F16 with 6 sends one pulse per T. F31 gives 12 then 34, losing one pulse and reversing the first two. A call that is late also compares with the old period for all of its span, and with counts that are never reached: TIM12 = 0xFFFFFFFF, PRD12 = 1 and CMP0 = 2 send CMP0 after three edges |
| N11 | `:31-32, 129-139, 203-207` counts as soon as WDEN sets, and accepts the second key with WDEN clear in the write | K05-K08, 30.1.6.3 and figure 30-10. Activation needs the second key with WDEN set | F21 times out at 3 before activation. F23 starts counting after 0xDA7E0000 |
| N12 | `:109-111, 122-135` allows rearming after timeout | K02, W01, 30.1.6.4 | In F23 the last write sets 0x4000 and waits for DA7E, even before hardware reset |
| N13 | `:125-135, 385-405` permits watchdog mode on any timer | K02, SPRS653E 6.30 gives this use only to timer 1 | F32 starts a watchdog on timer 0 and can reset the target |
| N14 | `:209-219, 227-229` keeps a remainder if the span gives exactly the final number of whole steps | D06-D07, A12, table 30-18. The divider stops on the hit | F34 with 5 leaves TDDR34 = 2. With 7 the code clips the step count and clears the divider. F gives 0 in both cases |
| N33 | `:122-125, 357` tests the flag bit in the word merged with the old value | B07, K01, table 30-19: writing 1 clears WDFLAG | after a timeout, 0x1234 written to the upper halfword at 2A clears the flag |

### Open: the source is not clear enough to call it a bug

F uses the code's rule here. The entries also give the limits of the tests.

| | Code and line of F | Question |
|---|---|---|
| N15 | `:253-262, 311-319, 346-357, 415`, B02. Fixed grid, edges first, no new phase at enable | The guide gives a rate only. What is the first edge on a chip, and which side of an edge takes a bus call? |
| N16 | `:171-175, 190-195, 221-226, 259-261`, D08-D09. CMP order first, then 12 and 34. Two plain pulses on a shared input, one rising edge with PLUSEN | Table 11-1 gives the links. It gives no order or rule for two simultaneous hits. A single shared pulse may be enough |
| N17 | `:94-103, 171-173, 333-343, 362-365`, A10, B10, V13. Masked hits set flags. Enabling a pending flag can raise the line. Enables and flags are accessible with PLUSEN off | 30.1.5.1 and 30.1.11 leave the effect of a late enable and access with PLUSEN off unclear. Table 30-24 speaks of a match and of an interrupt |
| N18 | `:203-207, 227-229, 268-272`, `go` and A12. Mode 1 holds at equality, keeps ENAMODE and can start again only away from equality. Zero count and limit stop even after reload | 30.1.5.4 gives the stop but no clear rule for the bit or a fresh enable right at a nonzero limit |
| N19 | `:318-319`, R03. Use live TIM34 before a sample. Keep a sample across mode changes in F | 30.1.5.4.1.2 gives only the low-first read. The code has no latch to test across a change |
| N20 | `:320-323`, R05. No change to TDDR34. With PLUSEN and a stopped or one-shot half the code clears TIM on read | 30.1.5.4.2.2.6 says to restart in continuous mode. Table 30-17 says reset on read. The effect outside continuous mode and the fate of the divider need a chip check |
| N21 | `:333-342, 366-368`, V03-V09. The code allows writes to the stopped half, clears ENAMODE and TDDR34 with their reset bits low | 30.1.5.5.2 lists all protected words. The split case and what else reset clears are unclear. F protects the listed words while either half runs |
| N22 | `:183-186, 233-244`, A01. Use the REL words at wrap, including a write between hit and wrap | 30.1.5.4.2.1.1 names both words. Figure 30-4 lacks a clear REL34 path. The last safe write clock is unclear |
| N23 | `:166-176, 320-323`, A10, R05. The code leaves both CAPs at zero | 30.1.5.4.3 names both. In F the pair is captured in wide mode, just the affected half in split and chain. With PLUSEN off, F reads zero and ignores writes. A chip check is needed for the other half and access with PLUSEN off |
| N24 | `:319, 368`, D02, A02, A05, A11, V05. The code has no wave state | Table 30-17 gives the width and the zero toggle. Table 30-6 uses the period word itself. F uses the count cycle, restarts a long pulse at each hit and lets it run out on stop. The effect of switching CP12 is uncertain |
| N25 | `:31-38, 203-206, 236-238`, `e`, A01. Mode 3 reloads even without PLUSEN | 30.1.5.1 rules out the feature without PLUSEN. It gives no fallback mode for an illegal setting |
| N26 | `:120-142, 330-331, 366-368`, K01-K09. A repeated A5C6 keeps the key pending. A lone DA7E in active mode times out. Wrong first keys are ignored. WDKEY reads zero | Figure 30-10 and 30.1.6.3 differ in detail on stray keys. Table 30-19 gives no key readback rule. The effect of flag-only writes while active is also unclear |
| N27 | `:311-324, 346-370`, `am1808.h:86-106`, B01-B11. A byte or halfword inside one word uses little-endian lanes, even at an odd offset. A partial read can reset the whole count. Gaps read zero | Table 30-8 gives word offsets only. It does not say what a narrow access does or whether reserved bits read back |
| N28 | `:145-159, 210-212, 286-305`, N02. A full 64-bit turn has distance 0. Overlarge products can give no deadline or wrap | The clock header (`:9-11`) sets a bound on products. The guide gives no limits on the two rates. The code has no check for a wrapped E or H: with `hz = 3` and `machine_hz = 1` a due event gives no deadline, and `last` stays behind |

### Simplifications: intended, and part of this specification

| | What | Source |
|---|---|---|
| N29 | Fixed clock only. CLKSRC12 stops 12 or the joined count. No external edges, pin gate, input capture or pin drive. The control bits can still be stored | `docs/adding-a-board.md`, AM1808, for the fixed clock. The rest is written nowhere until now (`:34-38, 368, 423-432`) |
| N30 | EMUMGT and both GPIO words are plain storage. No debug stop, power stop, pin mode or pin interrupt. No DMA events. EVTINTSTAT stays zero | written nowhere until now (`:167-176, 319, 364-368, 423-432`). Compare 30.1.9, 30.1.12-13 and tables 30-10 to 30-12 |
| N31 | No watchdog reset without the target hook. The model prints a diagnostic instead. No separate watchdog IRQ output | `athrill_device_if.h:625-632` for the hook. The IRQ omission is written nowhere until now (`:106-117`) |
| N32 | The timer can take many steps by division. The divider ticks on the clock after a match. A chain reload finishes the old period first | comments at `:57, 179-180, 200`. The speedup must still give all the pulses in F |

## 6. Decisions

What was considered where F could have been written in another way. A line changes only together with F.

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| N1 to N14, N33 | F as the code, or as the manual | as the manual, which is clear. Before N5 and N6 are corrected, the systems that run on this timer have to boot with the change: they may write to a running timer without knowing that a chip ignores it | #276 |
| N8 | a level until the flag is cleared, or one pulse for each hit | a pulse: 11.3 says that the interrupts of the chip are pulses | #276 |
| N9, N10, N14 | a fast way that may differ in rare cases, or one that never differs | never. Skipping is for speed only | #276 |
| N15 to N28 | a guess from the manual, or as the code | as the code, until a chip tells | #276 |
| X | only what the code has, or also what F needs | both, in two tables. **Correcting N1, N2, N4, N11 or N12 adds members to X**, so the version of the saved state goes up with them | none |

### What a correction adds to X

The state is saved as the model has it today. When one of these points is corrected, the values are added and the version of the part's saved
state goes up. A file with the older version is refused: the new values cannot be worked out from it.

| | Added | Why not now |
|---|---|---|
| N1 | `high`: the upper word held by a read of the lower one. N19 decides its value before the first read | the bug is corrected on its own |
| N2 | `cap`: two registers. N23 decides which halves a capture takes | as N1 |
| N4 | `wave`: the clocks left of the output's pulse. N24 decides its exact shape | as N1 |
| N11 | `pre`: the watchdog waits for its second key. N26 decides about stray keys | as N1 |
| N12 | `lock`: the watchdog stays off after a timeout | as N1 |
| N15 | perhaps the phase of the first edge after enabling | the fixed grid is used until a chip shows something else |
| N18 | perhaps a mark that a one-shot has ended | it stops at its limit, as in F, until a chip shows something else |
| N22 | perhaps the reload value taken at the match | it is taken at the turn, as in F, until a chip shows something else |
| N29, N30 | the levels of the pins, the edge detectors, and what a debug or power stop holds | left out on purpose: the board descriptions connect none of these pins |

None of the other points adds a value.
