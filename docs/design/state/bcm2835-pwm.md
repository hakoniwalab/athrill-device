# PWM controller of the BCM2835

Code: `src/models/bcm2835_pwm.c` and `src/models/mark_space.c`. Manual: Broadcom "BCM2711 ARM Peripherals", chapter 8 (the controller) and 5.4 (its clock). Tests:
`tests/state/bcm2835_pwm.c`, `tests/test_bcm2835_pwm.c`.

Two channels that are high for DAT of each RNG clocks. Their clock comes from a divider in the clock manager. What the manual leaves open is
chosen in the comment at the top of the code.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base`, `cm` | `reg` | the controller, 0x28 bytes, and the two registers of its clock, 8 bytes |
| `source[i]` | `athrill,clock-sources` | the frequency of each source 0..15, 0 without one |
| `rate` | the target | clocks in a second |
| events | CPU, runtime | read, write, reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `ctl` | bits in 0xBFBF | CTL. A channel has a byte: PWEN 0, MODE 1, SBIT 3, POLA 4, USEF 5, MSEN 7 |
| `dmac` | u32 | DMAC, only kept |
| `cc`, `div` | bits in 0x73F, u24 | the clock's CTL and DIV without the password |
| `told` | bit | the note about another mode was made. It stays over a reset |
| `rng[i]`, `dat[i]` | u32, i = 0..1 | as written |
| `len[i]`, `mark[i]` | u32 | of the period under way |
| `high[i]` | bit | before POLA |
| `start[i]` | rational | the clock at which the period under way began. The code has whole clocks and a fraction in parts of `hz` |

`len`, `mark` and `high` have a meaning only while the channel sends, `start` only while it moves.

### Worked out

| | |
|---|---|
| `hz` | G01 to G04 |
| `sends(i)` | PWEN and MSEN without MODE and USEF |
| `steady(i)` | `mark[i] = 0` or `mark[i] >= len[i]` |
| `moves(i)` | `hz` is not 0, `sends(i)` and not `steady(i)` |

### Conditions

| | |
|---|---|
| C01 | a channel that sends is high only if `mark` and `len` are not 0 |
| C02 | it is low only after the mark, or if one of them is 0 |
| C03 | `start[i] <= T` |
| C04 | the fraction of `start[i]` is below 1 |
| C05 | the bits of `ctl`, `cc` and `div` are those above |

### What F needs in addition

Nothing. The pins keep their level.

## 3. F

`D` is the place in a window, `z` the size, `w` the value, `T` the clock. *Show i*: E01, E02.

```text
Z01  reset : ctl, cc, div := 0, dmac := 0x707, rng[i] := 0x20, dat[i] := 0. Show both
A01  z is not 4, D not a multiple of 4 or outside both windows : return -1
G01  ENAB = 0 or KILL = 1 : hz = 0
G02  MASH = 0 : the fraction of div counts as 0
G03  the divisor is below 1 : hz = 0
G04  hz = floor(source[SRC] / divisor)
Q01  read CTL, DMAC, RNG, DAT : as kept. RNG and DAT are the written ones
Q02  read STA : EMPT1, and STA1, STA2 for a channel that sends while hz is not 0
Q03  read the clock's CTL : cc, and BUSY if ENAB = 1 and KILL = 0
Q04  read the clock's DIV : div
Q05  read another place : 0
W01  each write first does the edges until T. Write CTL : ctl := its bits. A channel that sends now and did not : E03. Else show it
W02  a channel with PWEN does not send : a note, once
W03  write DMAC, RNG, DAT : kept
W04  it was RNG or DAT of a channel that sends and is steady : E03
W05  write the clock without 0x5A in bits 31:24 : nothing
W06  write the clock : cc or div := its bits
W07  hz is another one then, and not 0 : E03 for each channel that sends
E01  sends(i) : -> the pin is high[i], inverted with POLA
E02  else : -> the pin is SBIT
E03  start : start[i] := T, len[i] := rng[i], mark[i] := dat[i], high[i] := both are not 0. Show i
E04  moves(i), high, and mark[i] / hz seconds since start[i] are over : high[i] := 0. Show i
E05  moves(i), low, and len[i] / hz are over : start[i] += len[i] / hz, then as E03 without a new start
D01  tick : the edges until T, channel 0 first. The next tick at the first edge to come, at a whole clock, rounded up
```

Edges follow each other without losing a part of a clock. While `hz = 0` a level stays as it is.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset | the values of Z01, both pins low |
| F02 | sizes, places outside, bits that are not there, FIFO and STA | -1, or nothing |
| F03 | 3 of 10 | the edges at 3, 10, 13, 20 |
| F04 | RNG and DAT during a period | from the next period on |
| F05 | DAT 0, DAT as RNG, RNG 0 | a steady level, and a new value applies at once |
| F06 | POLA and SBIT, also changed on the way | the pin at once |
| F07 | the clock stops, starts, is written again, gets another divider | it stays, begins anew, goes on, begins anew |
| F08 | password, all bits, a source that is not there, a divisor below 1 | nothing, kept, stopped |
| F09 | 54 MHz / 2.5, with MASH and without | 12.5 clocks a period, rounded up at each edge. 27 MHz |
| F10 | the other modes | SBIT, and one note |
| F11 | both channels | each its own edges |
| F12 | more than one edge in a clock | all of them, in order |
| F13 | a write at the clock of an edge, before the tick | the edge first. Also with a runtime that cannot be asked for a tick |
| F14 | RNG 2^32 - 1 at 300 MHz | exact to the clock |

### Goes on the same

Each script and the random runs, restored after each event and at these moments:

| | |
|---|---|
| S01, S02 | while it is high, low |
| S03 | at the clock of an edge, before the tick |
| S04 | new RNG or DAT wait for the end of the period |
| S05 | stopped while high |
| S06 | a period that began between two clocks |
| S07 | steady and high |
| S08 | both channels move |

### Nothing too much, and broken values

Without any one of the values of X, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Bcm2835Pwm`: X `ctl`, `dmac`, `clock_ctl`, `clock_div`, `told_unsupported`, and in each channel’s `wave` the fields `rng`, `dat`, `period`, `mark`, `high`, `start`,
`start_fraction`. Worked out after loading: `clock_hz`, `sending`.

### Existing bugs

None found.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | W01, E03 | The manual does not say what a channel shows that is switched on without a clock. F: the first level of a period |
| O2 | W07 | Nor what a new divider does to a period under way. The manual asks to stop the clock first. F: it begins anew |

### Simplifications

No FIFO, serialiser and the other PWM mode. The clock is on and off at once, FLIP is only kept.

## 6. Decisions

A broken `start` far in the past would make the first tick send all edges since then. The code looks at it once, before the first edges after a
restore, and begins the period anew if it is more than a second off. A run that was saved as it should be never meets this.
