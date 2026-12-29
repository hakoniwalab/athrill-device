# AM1808 eHRPWM

Code: `am1808_ehrpwm.c`, `am1808_pwm.c` and `am1808_pwm.h` in `src/models`.
Manual: AM1808 Technical Reference Manual, SPRUH82C, 16.2 and 16.4. Data sheet: SPRS653E,
3.7.10 and 6.29. Numbers below have the prefix `ADV-EHRPWM-`.

One set of X for each of the two modules. This covers the time base, the actions on A and B,
the event interrupt and software trips. The two IRQ lines are separate. The model leaves the trip logic out.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `i` | board | 0 or 1. Base `0x01F00000 + i*0x2000`, event IRQ `63+2*i`, trip IRQ `64+2*i` |
| `clock` | machine and module rates | machine clocks per ASYNC3 clock. Both rates are positive, their ratio is a whole number in 1..0xFFFFFFFF |
| `mux[x]`, `gate` | SYSCFG | x = A or B. TBCLKSYNC (CFGCHIP1 bit 12) lets the time base run |
| events | processor, DMA, board | reads, writes, reset, changes of route or gate |
| events | runtime | clock T, tick, PWM calls, listener and context for each channel, if any |

See TRM Tables 6-9, 10-25, 10-27, 10-46, 11-1 and data sheet Table 6-125. Use PINMUX3
for 0 and PINMUX5 for 1, fields 3:0 for A and 7:4 for B, each set to 2. Gate starts off.
The board gives the base, IRQ lines and one `athrill,pinmux` triple per channel
(register, field from the low end, value). The module rate comes from `clock-frequency`,
fixed clock 0 or the target clock lookup, in that order. The model uses the ratio at
connect. It does no time or rounding conversion (`am1808.h:60-77`, `am1808_pwm.c:12-51`).
SYSCFG feeds the route at reset and on changes (`am1808_control.c:23-38,159-177,302-306`).
Only local software sync is used.

## 2. Hidden state X

| Name | Type | Range | Meaning |
|---|---|---|---|
| `tb` | u16 | bits in 0xFFBF | TBCTL without SWFSYNC |
| `phase` | u16 | any | TBPHS for a local software sync |
| `sync` | bool | | a local load awaits a TBCLK edge |
| `n` | u16 | any | TBCNT at the last processed edge or write |
| `up` | bool | | direction of the count, needed on the two slopes and for TBSTS |
| `max` | bool | | CTRMAX, set at 0xFFFF in F. See B1 |
| `p`, `sp` | u16 each | any | active and shadow TBPRD |
| `cc` | u8 | bits in 0x5F | the writable fields of CMPCTL |
| `c[x]`, `sc[x]` | u16 each | any | active and shadow CMPx, for each `x = A, B` |
| `full[x]` | bool each | | a shadow write waits for a load |
| `aq[x]` | u16 each | 0..0xFFF | AQCTLx, six actions for output x |
| `sf` | u8 | bits in 0xDB | AQSFRC without the two one-time commands |
| `f`, `sh` | u8 each | 0..15 | force in use and last word written |
| `shot[x]` | u8 each | 0..3 | pending one-time action, 0 if none |
| `sel` | u8 | 0..15 | ETSEL, event and enable |
| `k` | u8 | 0..3 | ETPS interrupt period |
| `m` | u8 | 0..3 | ETPS event count, including a full count that waits |
| `ei` | bool | | ETFLG bit 0, interrupt flag, also set by ETFRC |
| `tz` | u8 | 0..15 | TZCTL, what a trip does to each output in F |
| `te` | u8 | bits in 6 | TZEINT, the two enables in F |
| `fresh` | bool | | first running edge at zero still to come |
| `delay` | bool | | apply sh on the next edge |
| `spill` | bool | | the current span uses the long count past p, see C04 |
| `extra` | u16 each | | storage words in R10. For the code add the three holes in C05 |
| `tf, ti, cycle` | u8, bool, bool | tf bits in 6 | trip flags, INT and held CBC in F |
| `tripword` | six u16 | code only | raw trip words in C05 in place of tz, te, tf, ti and cycle |
| `start` | u64 | through T | start of the current span of output |
| `first`, `next` | u64 each | running only | first edge of the span and next edge the model has yet to process |
| `base[x]` | bool each | | raw level at start, before any edge in this span |
| `past` | sequence | 0..4096 spans | old output, oldest first, as lengths and high clocks per channel |
| `warn` | u8, bits in 15 | | warnings already printed, kept across reset |

### Conditions

- C01. A shadow need not match the active word. A write fills a compare shadow even
  with the same value. The next write replaces it. A count or compare may exceed p.
- C02. With steady BOTH and p > 0, up is set at zero, clear at the top. STOP holds
  the last direction. The command bit of SWFSYNC always reads 0.
- C03. The code can keep m > k after an ETPS write. If k > 0 and m >= k, then ei
  is set or the enable is off. The count can be nonzero with k = 0. Delay can stay
  when a later write makes sh equal to f again. A pending shot or sync can wait across a stop.
- C04. Fresh matters only at n = 0. A new span with n > p uses the long count.
  In BOTH, after a step this can leave n <= p and up clear. Keep spill in that
  case to mark the long span. Even when 2*p = 65536 its extra deadline matters.
  Set spill to 0 in other cases. A new plan uses the count afresh.
- C05. In F, cycle can outlast the CBC flag, and ti can outlast the source flags.
  The code has no trip latches. It stores the six raw halfwords at 24,28,2A,2C,2E,30
  in place of the trip state. It also keeps raw words at 0C,26,3E. These extra bits
  are needed only for the code's readback faults.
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
mode       = [UP, DOWN, BOTH, STOP][tb[1:0]]
div        = (1 << tb[12:10]) * [1,2,4,6,8,10,12,14][tb[9:7]]
immP       = tb bit 3
imm[A,B]   = cc bits 4, 6
load[A,B]  = cc[1:0], cc[3:2]
reload     = sf[7:6]
due(j)     = [Z, P, Z or P, false][j]
Z, P       = n = 0, n = p
TBSTS      = (max << 2) | up         no external sync here
CMPCTL     = cc | (full[A] << 8) | (full[B] << 9)
ETPS       = (m << 2) | k
ETFLG      = ei
TZFLG      = tf | ti
pending    = k != 0 and m >= k
field(w,x) = (w >> (x = A ? 0 : 2)) & 3
act(v,b)   = [b, 0, 1, 1-b][v]       keep, low, high, flip
once[A,B]  = sf[1:0], sf[4:3]
force(x)   = field(f,x)              1 low, 2 high, 0 or 3 off
pick       = [none,Z,P,none,CAU,CAD,CBU,CBD][sel & 7]
running    = gate and mode != STOP
step       = clock * div
selected[x] = mux[x]                      in the code
normal     = mode = BOTH and p != 0 ? 2*p : p+1
L          = n > p or spill ? 65536 : normal       while running
pos        = mode = DOWN ? L-1-n : mode = BOTH and not up and n ? L-n : n
origin     = ticks ? (pos+1-ticks) mod L :
             fresh ? 0 : (n > p and mode != DOWN ? n+1 : pos+1) mod L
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

For the code, at phase a the counter is a in UP, L−1−a in DOWN, and in BOTH
it is L−a if a >= p and a != 0, else a. The L−a case counts down.
For a new span starting above p the first phase is based on n even if up is clear.
When a batch has already run, pos is the phase of the last processed edge.

Use the action table in A. In the code put Z at z = (DOWN ? p : 0) and P at
b = (DOWN ? 0 : p). For each compare use v = min(c[x],p). In UP use v only
if c[x] <= p. In DOWN use p−v. In BOTH use v on the way up and 2*p−v on the
way down, using 0 for both when v = 0. At zero the down actions have lower
priority than Z. At the top the up actions have lower priority than P. For p = 0
in BOTH, the code adds down actions for zero compares, then up actions for all,
then Z, P and down actions for nonzero compares. Last non-keep wins. A force in
use suppresses all actions on its output. The raw level in this case is the one
held at the start of the span.

For the code's deadline take the earliest of the following at or after next,
or none if stopped. Let `hit(a) = next + ((a-origin-ticks) mod L)*step`.

- Next for sync, delay or either shot. For n > p or spill take hit(0): the long
  span ends when the count is 0.
- Hit(z) for a different period shadow in shadow mode. For each full compare
  shadow in shadow mode, take hit(z), hit(b) or both as chosen by load. For
  f != sh without delay do the same for reload. Code 3 gives no such time.
- With k nonzero, enabled and ei clear, take the phase a of pick as above, ignoring
  action fields. A direction not used or a reserved pick gives no time. Use
  `hit(a) + max(0,k-m-1)*L*step`.

These rules are from `am1808_ehrpwm.c:27-202`. The code can use a single batch
for many edges. In a batch of d edges from phase s, the number of hits at a is
zero if `r = (a-s) mod L` is at least d, else `1+floor((d-r-1)/L)`. Use the
last phase for n and up. When L = 65536 the code sets max on a hit at phase
0 in DOWN or 65535 otherwise. For a selected event with k nonzero and hits,
set m to min(k,m+hits) and check I. See `am1808_ehrpwm.c:215-247`.

## 3. F

Each block runs in order. For an edge, T in the IRQ rule is the edge clock, even
when catching up. IRQ means a rise then a fall. Use the rules marked
Open for cases the sources leave in doubt. Section 5 gives the exact way to keep the
code's state for test 2, even where a test of F fails.

### Clock, bus and PWM calls

These rules apply to both parts. A span starts on reset, a write, a change of SYSCFG
inputs or a due transfer. The PWM interface uses machine clocks and channels 1 for A and 2 for B.
See `athrill_device_if.h:65-69,84-113` and `am1808_pwm.h:10-24`.

```text
U01  tick at T : if due <= T do U02. Return DEADLINE and due - T, or 2^64-1 if absent
U02  through T : while due <= T, advance through due, transfer and do B at due
U03              advance through T. If running and next <= T, take 1 + floor((T-next)/step)
                 edges in order, adding step to next for each. Else no step
U04  bus : reject with -1 outside 0x2000 bytes from base, a null read result,
           size other than 1,2,4 or crossing a 4-byte boundary. Else U02, then R or V
U05  read the addressed bytes, little endian. A write merges them with the read word,
     works low half first on touched halves only, then does B once. The write uses the old read values for untouched bytes.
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
same. A stop holds the last level for H06. A change at t counts from t if a new span starts there. See B04 and V23 for change marks.

### Time base, actions and interrupts

At the start of an event q is the raw level just before it. Use the new q for B.
The event at an edge uses the count reached on that edge. With a fresh start
in UP or BOTH the first count is 0. In DOWN it is p. With p = 4 the cycles
are 0,1,2,3,4 and 4,3,2,1,0 and 0,1,2,3,4,3,2,1. See 16.2.3.3 to 16.2.3.5,
Figure 16-6 and Tables 16-52 to 16-55. A gate restart or new divider starts
a full interval (Q01). For STOP and sync see Q02.

```text
E01  k != 0 : m := min(k,m+1)
E02  I
I01  pending and sel bit 3 and not ei : m := 0; ei := 1; -> irq(63+2*i) at T
J01  (tf & te) != 0 and not ti : ti := 1; -> irq(64+2*i) at T

D01  not running : hold n, up, q and commands, stop
D02  fresh : n := (mode = DOWN ? p : 0); fresh := 0; go to D06
D03  mode = UP   : n := n = p ? 0 : (n+1) mod 65536
D04  mode = DOWN : n := n = 0 ? p : (n-1) mod 65536
D05  mode = BOTH : n := p = 0 ? 0 : (n + (n = 0 or up ? 1 : -1)) mod 65536
D06  up := mode = UP or (mode = BOTH and (n = 0 or (n != p and up)))
D07  n = 0xFFFF : max := 1
D08  hits := the true members of {Z,P}; for each x with n = c[x] add CxU if up, else CxD
     in BOTH at Z or P, for each x with n = c[x] add both signs (Q04)
D09  pick in hits : E
D10  sync : sync := 0; n := phase; up := mode = UP or (mode = BOTH and tb bit 13);
            keep q and pending forces; mark both changed; end this edge
D11  Z : cycle := 0
D12  L; A
D13  for each x with shot[x] != 0 : q[x] := act(shot[x],old q[x]); shot[x] := 0
D14  for each x with force(x) in {1,2} : q[x] := force(x)-1
```

E counts even when disabled or blocked. It holds one full count until I sends
a pulse (16.2.9.3, Tables 16-79 to 16-82). J uses the source flags, 16.2.8.4
and Figure 16-38. The code can count an event of the old timer even on a sync
edge. In the cases of Q02 and Q04 use the phase and hit rules of section 2.
In particular, for BOTH with p = 0 use a single phase at zero. Above the top
use the long count. In ordinary steps after a mode change use the next count
from the one already there. For a step in a long span use the phase rule in
section 2 in place of D03-D06. For the code’s max test see B1.

### L: loads

Use Z and P as they were at D08. In the code a transfer only runs at a due
edge, after the old actions and E. At other edges the active values stay.
A due sync returns before the other loads. See Q03.

```text
L01  Z and not immP : p := sp
L02  for each x, not imm[x] and due(load[x]) : c[x] := sc[x]; full[x] := 0
L03  delay : f := sh; delay := 0
L04  reload != 3 and due(reload) : delay := (f != sh)
```

A compare load can be frozen with mode 3. For continuous force, 3 is direct.
The force takes effect on the next TBCLK after a direct write or a shadow
load, Tables 16-64 and 16-65. For a tie at a load, use the new words for A.
The code tests the old ones for E. With DOWN, old p = n = 0 and a new period,
the code also sets n to the new p. See 16.2.3.3.1, 16.2.4.3 and 16.2.5.4.

### A: the actions at one count

Tables 16-9 to 16-12 give the order for each output. Read each row from first to last. A
software action has first call. For a count event, use the first action that applies on that
output. A field of zero leaves that event out. The two rows for BOTH use the direction at
the turn, so a compare at the top can have both signs.

| Mode | First to last |
|---|---|
| UP | software, P, CBU, CAU, Z |
| DOWN | software, Z, CBD, CAD, P |
| BOTH, up | software, CBU, CAU, Z, CBD, CAD |
| BOTH, down | software, CBD, CAD, P, CBU, CAU |

```text
A01  actions := count events at n with the new words and direction as in D08
A02  for each x, mode = UP and c[x] > p : remove CxU from actions
A03  for each x, P and mode = DOWN and c[x] >= p : add CxD to actions
A04  for each x, P and mode = BOTH and c[x] >= p : add both CxU and CxD to actions
A05  BOTH and Z : for each x with c[x] = 0 add CxD to actions (Q04)
A06  for each x, e := first count event in the row in actions with a(x,e) != 0
A07  for each x, e exists : q[x] := act(a(x,e), q[x])
```

A02 to A05 apply to the actions only. The event counter takes the equalities and direction
in D08 (16.2.9.3, Figure 16-41 and Table 16-79). D13 and D14 take priority over A.
A one-time command acts once, without a direction test (V10). See Q04 for ET at a turn
and Q05 for a tie between the two kinds of software action.

### Register reads

Offsets in hex. See Tables 16-1, 16-52 to 16-87 and data sheet Table 6-125.
Unlisted locations read zero except 0C,26,3E (Q09). The storage words in R10 have no effect
on the timer here. For the code keep the whole 16 bits of each.

```text
R01  00 TBCTL, 02 TBSTS, 06 TBPHS, 08 TBCNT : tb, TBSTS, phase, n
R02  0A TBPRD : immP ? p : sp
R03  0E CMPCTL : CMPCTL
R04  12 CMPA, 14 CMPB : imm[x] ? c[x] : sc[x]
R05  16 AQCTLA, 18 AQCTLB, 1A AQSFRC : aq[A], aq[B], sf
R06  1C AQCSFRC : sh
R07  28 TZCTL, 2A TZEINT, 2C TZFLG : tz, te, TZFLG
R08  32 ETSEL, 34 ETPS, 36 ETFLG : sel, ETPS, ei
R09  2E TZCLR, 30 TZFRC, 38 ETCLR, 3A ETFRC : 0
R10  04 TBPHSHR, 10 CMPAHR, 1E DBCTL, 20 DBRED, 22 DBFED, 24 TZSEL,
     3C PCCTL, 1040 HRCNFG, 0C,26,3E : extra at that offset
```

### Register writes

Use the merged 16-bit word v. A command acts on a one. A read-only bit ignores
writes. See Tables 16-52 to 16-87.

```text
V01  TBCTL : tb := v & 0xFFBF; v bit 6 and tb[5:4] = 0 and tb bit 2 : sync := 1
V02  TBSTS : v bit 2 : max := 0
V03  TBPHS : phase := v
V04  TBCNT : n := v; fresh := not running and n = 0
V05  TBPRD : immP : p := v; else sp := v
V06  CMPCTL : cc := v & 0x5F
V07  CMPx : imm[x] : c[x] := v; else sc[x] := v, full[x] := 1
V08  AQCTLx : aq[x] := v & 0xFFF
V09  AQSFRC : sf := v & 0xDB
V10           for each x with v bit 2 (A) or bit 5 (B) set for that x : shot[x] := once[x]
V11  AQCSFRC : sh := v & 15; reload = 3 : delay := (f != sh)
V12  ETSEL : sel := v & 15; I
V13  ETPS : k := v & 3; I                                                  Open Q06
V14  ETCLR : clear ei if v bit 0; I
V15  ETFRC : v bit 0 and k != 0 : ei := 1; sel bit 3 : -> irq(63+2*i) at T  Open Q07
V16  TZCTL : tz := v & 15
V17  TZEINT : te := v & 6; J
V18  TZFRC : tf := tf | (v & 6); v bit 1 : cycle := 1; J
V19  TZCLR : tf := tf & ~v; v bit 0 : ti := 0; J
V20  ETFLG, TZFLG : no change
V21  extra : store v masked by offset in R10 order :
         0xFF00, 0xFF00, 0x3F, 0x3FF, 0x3FF, 0x101, 0x7FF, 0xF
     0C,26,3E : store the whole word (Q09)
V22  for a first use of a stored-only feature : -> warning; set its bit in warn
V23  changed bits for B : union of marks in the bus write or transfer, as below
Z01  reset : clear X except warn; tb := 0x83; up := 1; fresh := 1; start := T;
            -> event irq low; B with no marks; -> trip irq low
```

V10 queues the action for the next step (Q05). A new command for the same pin
replaces the old one, even with a keep. A direct force write updates the
read word now. A later write before the step can replace the word even if it
is now a shadow (Q03). V13 keeps m, V15 leaves it alone and can pulse with
ei already set. See Q06 and Q07.

For V22 use mask 1 for HRCNFG with either low bit set, 2 for DBCTL with either
low bit set, 4 for PCCTL bit 0, 8 for a nonzero TZSEL, TZEINT or TZFRC write.
In the code the last warning means all trip words are stored only. The masks
for the extra words follow Tables 16-67 to 16-70, 16-72 and 16-85 to 16-87.
There is one trip input per module (data sheet Table 3-12).

In F a trip acts at once even if stopped. A one-shot holds until clear.
A cycle trip lets go at zero even if its flag stays set. Clearing CBC early
does not release the pins (Table 16-75). The drive for each selected pin is
q unless cycle or OST holds, then `[off,1,0,q][field(tz,x)]`. Off is high
impedance and gives zero high time. For a trip apply B at the write and
when the trip lets go. Clear all named bits before J. See 16.2.8.3-4,
Figures 16-37 and 16-38, Tables 16-73 to 16-77.

For V23 mark both on a change of mode or divider, a TBCNT write, a changed
direct period, a sync load, a different period loaded or an applied delay.
For a changed direct compare or different compare loaded mark the name of
the compare. Mark the output on a changed AQCTLx or a shot. In F a changed compare marks
each output using that compare as well as its own channel. For AQCTLx compare
only the stored fields. Mark changes of trip drive as well. The code marks just
the named compare even if the other pin uses it. In a transfer the code
replays A from the level before the edge on both outputs if a period,
compare or delay changed. Its phase for this replay is p−n in DOWN and n
otherwise. It then takes D13 and D14. See B2 and Q03.

For test 2 use the raw storage for all trip words and extra words, with no
trip action or J. Use the phase rules of section 2 for D and A, including the
code’s max test and event phase. Use the code’s marks only. Do L and consume
shots only at a deadline. The code tests the unmasked v against the old AQCTLx
for a mark in V08. A write to an unused bit can therefore give a call (B6).

## 4. Test specifications

Use module 0, clock = 1, gate and both muxes on unless stated. Each test
starts from reset. Set the period and compares direct, divide by 1 and
start at T = 0 unless the row says otherwise. Do not write TBCNT for a
fresh start. Edge 1 is at T = 1. Traces list the count and level just after
each edge. A pulse gives one rise and fall. The expected results are for F.
Section 6 gives the differences in the code.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, R01-R10, D01, U01, U06 | reset, gate off, wait and read all | TBCTL 0x83, TBSTS 1, other words 0, both IRQs low, no step, no due |
| F02 | V01, V05, D01-D08, U02-U03 | p = 4, run UP, DOWN and BOTH from reset. Freeze at 2 | cycles as in section 3. Lengths 5,5,8. At top in BOTH up = 0, at zero up = 1. Freeze holds 2 |
| F03 | U01-U03, U06, B02, V01, D02 | gate off, HSPCLKDIV 3, CLKDIV 2, p = 4 UP. Enable at 0. Read at 23,24,48. Disable at 50, re-enable at 55 | /6 times /4 = 24. Counts 0,0,1. Next edge 79, count 2. Both fields 7 give 1792. With clock = 3 first step at 5376 |
| F04 | V01, V03, D09-D10, R01, B04 | BOTH p = 5, phase 3, write PHSEN and SWFSYNC with SYNCOSEL 0, PHSDIR 0. Repeat with PHSDIR 1, then SYNCOSEL 1 | bit 6 reads 0. At 1 load 3, at 2 count 2 or 4. With SYNCOSEL 1 no load. A sync load marks both |
| F05 | V02, V04, D03, D07, R01 | UP p = 0xFFFF, write count 0xFFFE while running. Read at 1,2, clear TBSTS with 4 | counts 0xFFFF,0, TBSTS 5,5 then 1 |
| F06 | V05-V07, R02-R04, L01-L02, D04, D12 | DOWN p = 4, compares 1,3. Switch to shadows with A on P, B on Z. Write period 6, A twice ending at 3, B 2 | reads 6,3,2, CMPCTL 0x301. A clears at 1, B at 5. At 6 count 6. Matches at 3,2 in the new cycle |
| F07 | V06-V07, L02, R03-R04 | UP p = 4, active compares 1,3. Write equal shadows, A frozen, B on either end. Then set A to either end | CMPCTL 0x30B, then 0x10B at 1. Set A to either at 2, then 0x0A at 5 |
| F08 | V07-V08, A01, A06-A07, H03-H06 | UP 4, compares 2,3. Both set on Z. A clears on CBU, B flips on CAU | A 11100, B 11000 on edges 1..5. Samples (1,5,3), (1,5,2). High times [1,6) are 3,2 |
| F09 | A01-A03, A06-A07 | UP, both compares 0, Z sets both. A sets on CAU and clears on CBU. B flips on CAU, CBU off. Repeat at p = 4 with P setting both. DOWN with both at 0 and both down actions clearing | at zero A clears, B flips. At the top both set. DOWN at zero sets both |
| F10 | D05-D06, A04-A07 | BOTH 4, CAU clears, CAD sets. Try compare A = 0,2,4. At top also try CBU set and CBD clear with B at 4. At zero try CAD alone | steady A 00000000,11000011,11111111. At top CBD wins. At zero with CAD alone it sets (Q04) |
| F11 | A02-A04, D08-D09, E01 | both compares 7, p = 4, set on the matching compare. Select CAU in UP, CAD in DOWN, then each sign in BOTH, k = 1, enabled | UP no action. DOWN sets at top. BOTH can take either sign there, down first. No equality for ET. Code pulses at 1 in DOWN, 5 in BOTH |
| F12 | V09-V11, R05-R06, D13-D14, L03-L04 | UP 4. Start A low, B high by shots at 1. At 1 set A and flip B by shots (0x3E). At 2 set reload to 3 or 1 and write force 9 | commands read 0. At 2 A,B = 1,0. Direct gives 0,1 at 3. Shadow loads at 5, gives 0,1 at 6. Read AQCSFRC 9 from the write |
| F13 | V09-V11, L03-L04, D13-D14 | UP 4. Try reload on Z and either end, from a write at 2. Try force codes 0 and 3 with Z set and CAU clear at 2. Issue a flip then a keep shot before one edge | load at 6 or 5, effect at 7 or 6. Both off codes give 11000. Keep cancels the pending flip |
| F14 | V12-V14, D09, E01-E02, I01, R08 | select Z, enable, k = 3, UP 4, no pin action. Give 7 zeros then clear INT | counts 1,2,0,1,2,3,3. Pulses at 11 and on clear at 31. Count 0 and flag 1 |
| F15 | V12-V13, E01-E02, I01 | select CAD in BOTH 4 with compare 2, k = 2, enable off. Run three cycles, enable at 24 | CAD at 7,15,23. Count 2, no pulse until 24, then one and count 0 |
| F16 | V13, V15, R09 | k = 0 force INT. Then k = 2 enable, force twice, disable and clear, force again | no effect at 0. Two pulses, count 0, flag 1. Last force sets flag with no pulse. Command reads 0 (Q07) |
| F17 | V16-V20, J01, R07, R09, D11 | set A low B high on trip, enable both, force OST and CBC, clear INT alone, run through zero, clear all | pins 0,1, flags 7, pulse 64. Another on first clear. OST holds through zero. Flags 0 after last clear, commands read 0 |
| F18 | V18-V19, D11, H06 | UP 4 with both high. Force CBC at 2, trip drives low. Clear CBC at 3, run through zero. Repeat without early clear | low [2,6), high from 6. Without early clear CBC still set at 6 |
| F19 | V16-V20, J01, U06 | force OST with interrupts off, A open, B unchanged. Write TZFLG, enable OST, deselect and select B | flags 4 then 5, pulse 64 on enable. A off. B off while away, then its present level |
| F20 | V01, V04, V07, R01, R04, D01 | stop at 2, write TBCNT 3 and direct compares 1,4, wait | count 3 at once and held, compares 1,4 |
| F21 | D08-D09, A06-A07, I01 | UP 4, both compares 2. A sets on CAU, clears on CBU. B flips on CAU. Select CAU, enable, k = 1 | at 3 A clears, B flips once. Pulse 63 despite CBU winning on A |
| F22 | V05-V07, L01-L02, R02-R04 | UP 5, compares 2,3. At count 1 write shadows 7,4,1, both loads on zero | old matches at 3,4, top at 6. At 7 both full bits clear. New matches at 8,11, top at 14 |
| F23 | U04-U05, R10, V21-V22 | write valid bits of all extra words, enable each warning twice, reset, repeat. Write 32 bits 0x00031200 at 10 with A shadowed | extra reads equal writes. Four warnings total. CMPAHR 0x1200, CMPA 3, full A set. Write a single byte to upper CMPAHR, full unchanged |
| F24 | U04-U05, H01-H02, H05-H06 | size 3, half at byte 3, offset 0x2000, null read or sample, channel 0 or 3, reversed range, future end in H05. Remove listener | invalid calls -1, removal 0, no more calls. A word at 00 writes TBCTL before TBSTS |
| F25 | B01-B05, H02-H06, U06 | UP 4, A flips on Z only, B stays low. Watch both, start at 0. Read at 10, deselect A at 11 | calls A then B at 0 with (1,10,5), (1,5,0). [0,10) high 5, [1,11) high 5. A call at 11 with (0,0,0). No periodic calls |
| F26 | U01-U03, B01-B05, H05-H06 | UP 4, A set on Z, clear on CAU at 2. Watch A. At 2 write shadow A = 3 on Z. Boundary reads through 6 and 7, then tick at 8 | due 6. High time 2 then -1. Call at 6 with (1,5,3), count 2 at 8, high time [0,8) = 4. Request tick on each commit |
| F27 | D05-D07, R01 | BOTH, p = 32768, read at 65536. Repeat with p = 65535 at 65536 | first n = 1, TBSTS 0. Second n = 65535, TBSTS 4. Code gives 4 then 0 |
| F28 | V07, V23, B04 | F08 watch B only. At 1 change direct compare A from 2 to 3 | call (2,1,(1,5,3)). Code gives no call |
| F29 | B01, H06, V03 | stopped, write phase once per clock 1..4097 | oldest 1. [0,1) fails, [1,4097) gives 0, [4097,4097) gives 0 |
| F30 | V13, E01, I01, R08 | k = 3, select Z, disable. After two zeros write k = 0, then enable and write k = 2 | ETPS 0x08 then 0x02, one pulse on last write. With k = 1 instead, code also pulses (Q06) |
| F31 | D03-D06, D10, L01-L02, A01-A07 | UP 4, A 2, set on Z, clear on CAU. At 2 change to shadow A = 0 on zero. Enable Z IRQ for the next zero | at 6 new CAU clears instead of Z setting, full clears, one pulse. Repeat with sync due at 6: old Z pulse, phase loads, no shadow load or action (Q02-Q03) |
| F32 | R07, R09, R10, V16-V21 | stopped, write 1,6,7,1,6 to TZCTL, TZEINT, TZFLG, TZCLR, TZFRC, then write 1 to TZSEL. Write 0xFFFF to DBRED and HRCNFG | trip reads 1,6,7,0,0,1 with one pulse on force. Code reads 1,6,7,1,6,1 with no pulse. DBRED 0x3FF, HRCNFG 15. Code reads 0xFFFF for both |
| F33 | U04-U05, R10, V08, V21, V23, B04 | write 0x1234 at 0C,26,3E. While running, watch A and write the same AQCTLA with bit 15 set | holes read 0x1234. AQCTLA reads only its low 12 bits. No call in F. The code gives one extra call |
| F34 | D08-D09, E01-E02, I01, A05 | BOTH 4, CMPA 0, select CAD, enable k = 1. Repeat with CMPA 4 and CAU | pulses at 1 and 5 respectively (Q04) |

### 2. Goes on the same

At each step restore X into a new reset part with the same P and clock. Compare
all outputs, times, order, reads and X after each event. Use the code on both
sides, including its faults. Restore gives no output. Include the following.

| Test | Moment | What has to follow, once |
|---|---|---|
| S01 | F03 after 23 clocks | zero at 24, one at 48 |
| S02 | F10 at 2 on each slope | next count 3 or 1, then the right turn |
| S03 | F06 before the first load, then between loads | the separate clears and new top at 6 |
| S04 | F07 after the equal writes | full bits stay until the chosen loads |
| S05 | F12 after the shadow write, at 5 and 6 | delay at 5, force at 6 |
| S06 | F14 after two zeros, then with full count and INT set | pulse on the third, then on clear |
| S07 | F15 with full count and no enable | one pulse on enable |
| S08 | F18 before and after zero | F releases at zero, code has stored command only |
| S09 | F17 before clear | F gives another pulse. Code reads raw TZFRC 6 |
| S10 | F04 before the first edge | phase load once |
| S11 | F08 at 2, deselect both | select again at 2, both high. B falls at 3, A at 4 |
| S12 | F05 after leaving the maximum | CTRMAX still 1 |
| S13 | F12 just after both shots are queued at 1 | both actions at 2 |
| S14 | F08 at 2, write TBCNT 0 while running, then stop and restart at 2 | next count 1. With a second write of 0 while stopped it is 0 |
| S15 | BOTH p = 4, write n = 65530 while running, read at 2 | phase 65532, n = 4 down, next n = 3 and long span ends at 6, with n = 0 |
| S16 | F25 read at 6 | first 1, next 7, n = 0, high time [0,6) is 5 |
| S17 | F29 after eviction | oldest 1, then 2 on the next write |
| S18 | F23 before reset and after it | no repeat warnings |
| S19 | F17 with CBC only, clear source but keep INT in F | cycle stays until zero, INT stays until clear |
| S20 | F08 with clock = 3. Use compare A = 0 and output B set on Z only. At 4 change AQCTLB to CAU clear only, read at 10 | first 6, next 12, n = 2. B stays high over [4,10) |

### 3. Nothing too much: leave one out

Repeat test 2 with one member at its reset value. Compare X as well as the
external results. For an omitted time use the reset clock of the scenario.

| Left out | At | What differs |
|---|---|---|
| `tb` | S01 | count stays frozen |
| `phase, sync` | S10 | load 0 or no load |
| `n, up` | S02 on the way down | wrong count or next step up |
| `max` | S12 | TBSTS |
| `p, sp` | S03 before load | old top or new top |
| `cc` | S03 | CMPCTL and A load |
| `c[x], sc[x]` | S03 before load | old match or next match, for each x |
| `full[x]` | S04 | CMPCTL bit 8 or 9 |
| `aq[x]` | S11 | the next action on x |
| `sf` | S05 before load | reload at zero instead of top |
| `f, sh` | S05 after 6 for f, before 5 for sh | add Z set on A and clear on B at 6. Without f the next Z gives 1,0. Without sh no force loads |
| `shot[x]` | S13 | A stays low or B stays high |
| `delay` | S05 at 5 | no force at 6 |
| `fresh` | S14 after the first restart | reset fresh = 1 gives count 0 instead of 1 |
| `spill` | S15 | the long span ends at 6. Without spill the sample period is 8 instead of 65536 and the deadline is lost |
| `sel, k, m` | S06 after two zeros | ETSEL, period or count. Third zero misses its pulse |
| `ei` | S06 with INT set | ETFLG and the wait for clear |
| `tz, te, tf, ti, cycle` | S09, S19, F18 | in F, wrong pin, enable, flag, repeated pulse or early release |
| `tripword` | F32 in the code | drop each raw word in turn. Its read gives 0 |
| `extra` | S18 before reset | each storage word reads 0. Also write and read 0x1234 at 0C,26,3E in the code |
| `start` | S11 | wrong span break and oldest time |
| `first` | S20 | a reset clock fails the time check. With first = 0 the extra phase 0 at 3 would clear B in [4,10) |
| `next` | S16 | reset clock fails next >= first. Next must be 7 |
| `base[x]` | S11 after selecting again at 2 | high time [2,3) drops from 1 to 0 on x |
| `past` | S17, S11 | old range unavailable. In S11 lose the high clock in [1,2) |
| `warn` | S18 | missing bit gives a second warning |

## 5. Comparison with the code

`Ehrpwm` in `am1808_ehrpwm.c:18-25`. Registers in the table are 16-bit
words at the hex offsets shown. For test 2 preserve the raw storage,
including bits that F would mask. Use the code's long span, transfer,
deadline and phase rules in section 2.

| Member | Class | How |
|---|---|---|
| `pwm` | by member | shared part below |
| `trip_irq` | P | second IRQ resource, `am1808_ehrpwm.c:336-343,355-356` |
| `reg` at 00,02,06,08 | X | tb, TBSTS packed from max and up, phase, n. Bit 1 of TBSTS always 0. `am1808_ehrpwm.c:215-236,345-354,414-431` |
| `reg` at 0A,0E,12,14 | X | sp, CMPCTL packed from cc and full, sc[A], sc[B]. `am1808_ehrpwm.c:269-286,368-374,432-453` |
| `reg` at 16,18,1A,1C | X | aq[A], aq[B], sf, sh. `am1808_ehrpwm.c:455-473` |
| `reg` at 32,34,36 | X | sel, ETPS packed from k and m, ei. `am1808_ehrpwm.c:204-213,237-245,474-495` |
| `reg` at 38,3A | worked out | always zero, `am1808_ehrpwm.c:348,482-493` |
| other `reg` | X | raw words at 04,0C,10,1E,20,22,24,26,28,2A,2C,2E,30,3C,3E. The holes and command echoes are needed only for readback. `am1808_ehrpwm.c:360-375,496-505` |
| `high_resolution` | X | extra at 1040, `am1808_ehrpwm.c:362-363,403-408` |
| `period, compare, force` | X | p, c[A], c[B], f, `am1808_ehrpwm.c:269-294,432-452` |
| `warned, one_shot, sync, force_pending` | X | warn, shot, sync, delay, `am1808_ehrpwm.c:178-180,261-268,287-294,310-315,391-396,415-417,460-473` |
| `down` | worked out | not up. Both change together, `am1808_ehrpwm.c:224-236,264-265,350-354` |
| `started, first` | X | one bit fresh = (n = 0 and not started). Restore started = not fresh, first = running and fresh. When stopped, plan sets first again on start if fresh. At nonzero n neither bit matters: the next step sets started, and a write to n sets both anew. `am1808_ehrpwm.c:151-155,173-177,222-224,426-430` |

The code has no tf, ti or cycle. It uses a raw trip word for each of the six
addresses in C05. Spill records the long plan, needed only for the count past the top. A new plan clears it.
Do not run plan as if there had been a new write: this
can lose the length, the first edge or a part of the history.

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
| `wave.step, wave.running, wave.selected, wave.inverted` | worked out | step, running, selected[x] and false respectively, 229-237 |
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
| U04-U06 | Bus size, byte merge, half order and route changes. `am1808.h:86-107`, `am1808_pwm.c:256-278`, `am1808_ehrpwm.c:360-388,510-531` |
| B04-B05, H01-H06 | The actual outputs and queries. A flip can double the period. The last 4096 spans and the current one serve old reads. `am1808_pwm.c:118-185,245-253,291-364` |
| D02-D08, D10, V04 | The fresh edge, which count a read sees, sync at a match and the long span. `am1808_ehrpwm.c:147-180,215-236,254-268,426-431` |
| A05, L01-L04 | The code also offers the down action at zero. At a transfer it can use new compares, and continuous force has a separate wait bit. `am1808_ehrpwm.c:77-113,269-318` |
| V10-V11, D13-D14 | Pending shots and the word read while a force waits. One command per output. `am1808_ehrpwm.c:310-318,360-375,460-473` |
| R10, V21-V22 | Storage and warnings, even across reset. `am1808_ehrpwm.c:345-356,391-408,496-505` |
| V19 | Clearing CBC early leaves the pin latch alone until zero. Table 16-75 and Figure 16-37 settle this part of the old question |

### Checked by hand

The tests above are specifications. The numbers use the edge rules and the
half-open clock ranges. They were then run, see below.

## 6. Findings

### Existing bugs

F gives the required result. Tests for these differences fail on the code as it stands.

| | Code | F and source | Seen by a program |
|---|---|---|---|
| B1 | Max tested by length and phase, `am1808_ehrpwm.c:218-236` | D07, Table 16-53 bit 2, Figure 16-6 | F27 sets CTRMAX at count 1 with p = 32768, misses it at 65535 with p = 65535 |
| B2 | A change of compare x marks only x, `am1808_ehrpwm.c:277-284,443-452`, `am1808_pwm.c:245-251` | B04, V23, Tables 16-62 and 16-63, `athrill_device_if.h:104-108` | F28 changes B from 2 to 3 high clocks but its listener gets nothing. The same holds for a shadow load |
| B3 | ET uses the clamped compare in DOWN and BOTH, `am1808_ehrpwm.c:50-59,126-145,194-200,237-245` | D08-D09, 16.2.9.3, Figure 16-41, Table 16-79. Table 16-12 is for AQ | F11 sends an event IRQ at the top for a compare of 7 with p = 4, though the counter never reaches 7 |
| B4 | TZFLG, TZCLR and TZFRC are plain storage, `am1808_ehrpwm.c:360-375,494-505` | R07-R09, V18-V20, Tables 16-75 to 16-77 | A write of 7 to TZFLG reads back as 7. A force of 6 reads back as 6 and leaves the flag word alone. Only the code needs saved copies of the command words |
| B5 | No masks on stored-only words, `am1808_ehrpwm.c:360-375,403-408,496-505` | R07, R10, V16-V17, V21, Tables 16-67 to 16-70, 16-73 to 16-74 and 16-85 to 16-87. Reserved fields read zero | DBRED written 0xFFFF reads 0xFFFF instead of 0x3FF. HRCNFG reads 0xFFFF instead of 15. TZCTL and TZEINT also keep all bits. The spare bits are state only for this fault |
| B6 | The mark uses the unmasked write, `am1808_ehrpwm.c:455-459`, `am1808_pwm.c:245-251` | V08, V23, Tables 16-62 and 16-63, `athrill_device_if.h:104-108` | In F33 the listener gets an extra call even though the active setting and sample are unchanged |

### Open

F uses the code here, except where the feature is absent.

| | Code | Question |
|---|---|---|
| Q01 | `am1808_pwm.c:216-223,256-277`, `am1808_ehrpwm.c:147-177` | 16.2.3.4 and Table 10-46 require alignment but give no fraction to keep on a stop or divider change. The code starts a new interval, catches up through T before a write, and uses fresh for the first edge |
| Q02 | `am1808_ehrpwm.c:147-180,215-245,254-268,414-430` | STOP holds all steps and pending commands. Sync counts old ET hits but discards the old pin action and skips loads. The text in 16.2.3.3.2 about ignoring TBPHS in single directions conflicts with Table 16-54. The code loads it in either. A jump past the top also needs a chip check |
| Q03 | `am1808_ehrpwm.c:161-193,269-309,432-452,460-473` | 16.2.5.4 warns of an extra cycle. The code uses new actions on a changed load edge, keeps shadows and full bits on mode switches, and can leave a stale compare until another due transfer if full is clear. For p = 0 in BOTH it uses one phase. Should a second force write replace a pending one? |
| Q04 | `am1808_ehrpwm.c:77-113,126-144` | Table 16-9 repeats CBU. The code takes both signs at zero and top for AQ and ET. Does ET see both signs at a turn? Does CAD act at zero when CAU is off? Figure 16-21 and its text disagree. Use the action fields and priority table |
| Q05 | `am1808_ehrpwm.c:178-180,310-318,345-355,460-473` | Tables 16-64 and 16-65 give the force rules but leave the first level, the one-time edge and ties open. The code starts low, queues a shot, and continuous force wins and replaces the held level |
| Q06 | `am1808_ehrpwm.c:204-213,237-245,478-481` | 16.2.9.3 clears m on a period write. Table 16-80 can send a pulse on an equal count and leaves a smaller period undefined. The code keeps m and checks I even on a smaller nonzero period |
| Q07 | `am1808_ehrpwm.c:486-493` | 16.2.9.3 counts a force and ignores it at k = 0. Table 16-83 sets INT regardless of enable. The code ignores it at zero and otherwise sets INT without counting, pulsing even with INT already set if enabled |
| Q08 | `am1808_ehrpwm.c:496-505` | The trip logic is absent. Tables 16-75 and 16-76 describe a repeat on clear, Figure 16-38 gates it by the enable. F uses the enable. A force exactly on zero needs a chip check |
| Q09 | `am1808_ehrpwm.c:360-388,496-505,510-531` | Table 16-1 gives halfword layout, not bus order or values for holes. The code merges bytes, writes low half first, and stores 0C,26,3E. For these holes use the code’s readback in F |

### Simplifications

| | What | Source |
|---|---|---|
| N01 | Dead band, chopper and high resolution are stored only. No trip input, trip action or trip IRQ. The trip tests give the required behavior if implemented | warning text and conditions in `am1808_ehrpwm.c:391-408,496-505`. The model's header names 16.2.3-5 and 16.4 |
| N02 | No external or chained sync. Only local SWFSYNC | written nowhere until now. Confirm against 16.2.3.3.2 and Table 16-52 |
| N90 | One fixed rate. No pad delay, debug halt or clock tree changes. No period watch. The PWM calls use the change and high time interface | `am1808_control.c:142-145` for fixed clocks. `am1808_pwm.c:356-364` for the calls. The other limits were written nowhere until now |

## 7. Decisions

| | Considered | Decided, and why | Issue |
|---|---|---|---|
| B1-B3 | phase shortcuts or the actual count and affected pin | use the count for max and ET and the pin for change reports. The manual separates ET from AQ | not opened |
| B4-B5 | keep raw storage or follow the register fields | use the register fields. The stored-only limit explains missing actions but does not require false command reads | not opened |
| B6 | report raw writes or active changes | compare the masked action word. The interface reports changes of active settings | not opened |
| Q01-Q05 | infer edge order from steady traces or use the code | keep the code's edge order for now. Check a chip at a turn, a load and a change of clock | not opened |
| Q06-Q07 | counter text or register tables | keep the code's rules until a chip or erratum settles the conflict | not opened |
| Q08 | repeat regardless of enable or gate it | use Figure 16-38 for the missing trip logic, pending a chip check | not opened |
| Q09 | assume bus rules from the layout or use the code | use the code for bus order and keep the three stored words | not opened |
| N01-N02 | model all submodules or keep the stated limits | keep the stored-only limits, with the trip rules here for reference. Confirm the sync limit | none |
| N90 | clock and pad model or fixed clock and logical output | fixed clock and logical output. The provider gives clock counts. Confirm the limits above | none |

### What a correction adds to X

The state is saved as the model has it today. When one of these points is corrected, the values are added and the version of the part's saved
state goes up. A file with the older version is refused.

| | Added | Why not now |
|---|---|---|
| B4 | `tz, te, tf, ti, cycle` in place of the raw trip words | the bug is corrected on its own |
| N01 | the state of dead band, chopper and high resolution | left out on purpose |
| N02 | sync on its way in or out | left out on purpose |
| Q01 | perhaps the fraction of an interrupted interval | it starts anew until a chip shows something else |

None of the other points adds a value.

### Checked by running

`tests/state/am1808_ehrpwm.c` applied all 80 lines of F, 29 moments, 62 saved values: every line was used, every moment was met, and each value made a difference
when left out. With broken values the restore took 1,479 of 2,000 states, and none did harm.
