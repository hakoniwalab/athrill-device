# STM32 GPIO port

Code: `src/models/stm32_gpio.c`. Manuals: RM0410, 6.3 and 6.4 (F7) and RM0433, 11.3 and 11.4 (H7).
Board rules: `docs/spec/model-gpio-exti.md`, ADV-GPIO-B001 to B004. The lines between the parts, who listens to them and in which
order belong to the board: [runtime](runtime.md), D, P and Q.
Tests: `tests/state/stm32_gpio.c` and `tests/test_stm32_gpio_state.c`.

A port has 16 pins. Nothing in it takes time: it changes only in a call.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | first `reg` of `st,stm32-gpio` | 0x40020000 (F7) or 0x58020000 (H7), plus 0x400 for each port from A to K (RM0410 table 1, RM0433 table 8) |
| `line[n]` | board, at connect | the line of pin n, resolved and subscribed to in the order 0..15 |
| events | CPU, DMA | read or write: address, size in bytes, value |
| events | board | input of pin n becomes b, reset, tick |

All levels are those of the pin. Whoever drives or listens deals with active low.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `mode, speed, pull` | u32 each | MODER, OSPEEDR and PUPDR, two bits per pin |
| `kind` | u32 | OTYPER, with the reserved bits (O1) |
| `out` | u16 | ODR, also for pins that do not drive |
| `lock` | u32 | LCKR, with the reserved bits (O1) |
| `af` | u64 | AFRL, then AFRH, four bits per pin |
| `in` | u16 | the last level that came from outside for each pin. A reset keeps it |

### Conditions

| | |
|---|---|
| C01 | `out` and `in` have 16 bits |

`in` is not the level of the line. While a pin drives, its line has the level of `out`, and `in` keeps what the outside gives.

### Worked out, never saved

```text
m[n]     = bits 2n+1..2n of mode     0 input, 1 output, 2 alternate, 3 analog
drives   = the pins with m[n] = 1
pin[n]   = m[n] = 1 ? out[n] : in[n]
IDR      = pin[n] for each n, but 0 where m[n] = 3
```

RM0410 6.3.9 to 6.3.12, RM0433 11.3.9 to 11.3.13.

## 3. F

Offsets and masks are hex. A call runs to its end before the next one. Whoever hears of a change can read the port at once and
finds it already changed.

```text
Z01  start : a base that is no port, a line that cannot be resolved or a board without a way to publish : refused.  in := 0;  Z02
Z02  reset : mode, speed, pull := the row below;  kind, out, lock, af := 0.  in stays          N1, N2
Z03          tell the pins that drove before
Z04  tick : nothing.  No event, can be skipped, contract NONE

I01  input of pin n becomes b : in[n] := b

A01  offset outside 0..3FF, size not 1, 2 or 4, or a read without a result slot : return -1, nothing else
A02  r := offset & ~3;  shift := 8 * (offset & 3);  lanes := the bytes of the access, those past the word r cut off
A03  write : v := (value << shift) & lanes;  merge(y) := (y & ~lanes) | v
W01  00 MODER   : mode := merge(mode);  W14
W02  04 OTYPER  : kind := merge(kind)
W03  08 OSPEEDR : speed := merge(speed)
W04  0C PUPDR   : pull := merge(pull)
W05  10 IDR     : nothing
W06  14 ODR     : out := merge(out) & FFFF;  W13
W07  18 BSRR    : out := out without v >> 16
W08               then out := out with v & FFFF, so that setting wins;  W13
W09  1C LCKR    : lock := merge(lock)
W10  20 AFRL    : af low := merge(af low)
W11  24 AFRH    : af high := merge(af high)
W12  28..3FC    : nothing
W13  tell the pins that drive and whose out changed
W14  tell the pins that began to drive or ended it

Q01  10 IDR     : y := IDR
Q02  18, 28..3FC : y := 0
Q03  the others : y := the word that W01..W11 wrote
Q04  the result is y >> shift.  The bus takes the bytes it asked for

N01  tell pins : if there are any, -> publish all in one call, from pin 0 up, each with its pin[n]
```

The words after a reset, RM0410 6.4.1 to 6.4.4 and RM0433 11.4.1 to 11.4.4:

| Port | MODER, F7 | MODER, H7 | OSPEEDR | PUPDR |
|---|---|---|---|---|
| A | A8000000 | ABFFFFFF | 0C000000 | 64000000 |
| B | 00000280 | FFFFFEBF | 000000C0 | 00000100 |
| C to K | 0 | FFFFFFFF | 0 | 0 |

A pin that ends driving gives its line back: it is told with `in[n]`.

**For today's code** Z02 takes the F7's MODER for the H7 too (N1), and 0 for the OSPEEDR of port A (N2).

## 4. Test specifications

F7 port C and word accesses unless stated. Compare the results, X, and what is published: how many pins, which, their levels, and
IDR as a listener reads it at that moment.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01–Z04, W01–W11, Q02, Q03, N01 | ports A, B and C of the F7, A, B and K of the H7: read all words, write all of them with pins 8 to 15 as outputs and high, reset, read again, tick | the row of the port both times. The reset tells pins 8 to 15 low, in one call |
| F02 | Z02, Z03, I01, Q01 | pins 3 and 11 high from outside, reset, pin 3 becomes an output. The same on the H7, there with MODER 0 at the end | IDR 808 before and after the reset, then pin 3 told low, IDR 800. H7: 0 while the pins are analog, then 808 (N1: 808 at once) |
| F03 | W01, W05, W06, W13, W14 | ODR 8 as input, write IDR, MODER 40 twice | nothing told by ODR, IDR 0. Pin 3 told high once, IDR 8 |
| F04 | W07, W08, W13, Q02 | pins 0 to 3 outputs, ODR 5, BSRR 00070006 twice, then 00040000 | pins 0 and 2 high. Then 0 low and 1 high, 2 stays: set wins. Nothing the second time. Then 2 low |
| F05 | W07, W08 | pin 15 output, BSRR 80008000 twice, then 80000000 | high once, then low |
| F06 | W02–W04, Q03 | type, speed and pull 1, 3, 9, pin 1 high from outside, ODR 1, MODER 1 | all read back and change no level. IDR 2, 2, then 3 |
| F07 | W09 | the lock sequence, two reads, MODER 1, LCKR 0 | reads 10001 twice. MODER still changes (L2). Then 0 |
| F08 | W10, W11, Q01 | AFRL 70000000, AFRH 9, pins 7 and 8 alternate and high, then pin 8 analog | IDR 180, then 80 |
| F09 | I01, W14, N01 | pin 1 output and low, high from outside, MODER 0, low from outside | IDR 0. Then told high, IDR 2. Then 0 |
| F10 | I01, W13 | pin 0 output, pin 5 high from outside, ODR 1, pin 5 low | only pin 0 is told. IDR 21, then 1 |
| F11 | Z02, Z03 | pin 0 output and high, reset. Pin 0 high from outside, output low, reset twice | told low by the reset. Then told high, IDR 1, and nothing the second time |
| F12 | A01–A03, W02, W09, W12, Q02, Q04 | wrong sizes and offsets, no result slot. OTYPER 12345678, byte AB at 5. LCKR 80000001. Offsets 28 and 3FC | −1 and nothing changed. OTYPER 1234AB78, a byte read at 5 gives 1234AB. LCKR as written. 0 |
| F13 | A02, A03, W06, W08 | ODR 1234, byte 56 at 15, halfword 10 at 1A, halfword ABCD at 17, ODR FFFF0001 | 5634, 5624, 5624, 1 |

A start with a wrong base, with a line that cannot be resolved or without a way to publish fails.

### 2. Goes on the same

Put X into a fresh port at any moment and give both the same calls. Nothing is told while X is put back. These moments have to come
up in the random runs:

| Moment | |
|---|---|
| S01 | ODR was written, and it has ones for pins that do not drive |
| S02 | BSRR was written, with pins that drive |
| S03 | type, speed and pull are not 0 |
| S04 | LCKR was written |
| S05 | both words of alternate functions are not 0, and a pin is alternate |
| S06 | the outside gives a pin that drives another level than its own |
| S07 | a reset, with an input that is high |
| S08 | OTYPER or LCKR has reserved bits set |

### 3. Nothing too much

Leave out one value at a time, also one word of `gpio.regs` at a time.

| Left out | What differs |
|---|---|
| `mode` | IDR, and the pins that later writes tell |
| `out` | ODR, IDR, and what the next BSRR changes |
| `kind, speed, pull, lock, af` | their own registers. Nothing else uses them |
| `in` | IDR of the inputs, and the level that is told when a pin ends driving |

### 4. Survives broken values

Nothing is refused. No value sizes an array, divides or drives a loop. C01 finds a mistake when saving.

## 5. Comparison with the code

| Member of `Stm32GpioInstance` | Class | How to get it |
|---|---|---|
| `gpio.regs[0,1,2,3,5,7,8,9]` | X | `mode, kind, speed, pull, out, lock`, `af` low and high |
| `gpio.regs[4,6]` | worked out | always 0: a read of IDR is worked out, one of BSRR gives 0 |
| `gpio.inputs` | X | `in` |
| `gpio.base, node, resources, resource_context, lines[]` | P | `gpio_create`, `gpio_connect` |
| `gpio.target_ops, target` | P | `gpio_create`, not used |
| `inputs[].gpio, pin` | P | `gpio_create`: what the board hands back with an input |

The levels of the lines, what each listener was told last, and the chip select that follows from it are saved by the board, the
interrupt controller and the bus. `athrill,gpio-high` (`src/models/gpio_high.c`) drives its lines at each reset (ADV-GPIO-B007) and
has no state.

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `gpio_reset` gives the ports of the H7 the MODER of the F7. #283 | Z02, RM0433 11.4.1 | F01: MODER reads A8000000, 280 and 0. A pin that is not set up reads its level instead of 0 | no |
| N2 | `gpio_reset` leaves the OSPEEDR of port A at 0. #326 | Z02, RM0410 6.4.3 and the same register in RM0433 | F01: OSPEEDR reads 0. No level depends on it | no |

### Open

O1 and O2 are in #308. The others are to be decided in #326.

| | Lines | Question and choice |
|---|---|---|
| O1 | W02, W09, Q03 | The reserved bits of OTYPER and LCKR are kept and read back. The manuals only tell the software to leave them at their reset value |
| O2 | all | Port K has 16 pins here. The chips have K0 to K7 |
| O3 | W13 | An output that is driven from outside too: IDR reads `out`, but the line takes the level that came last. A write to ODR that gives the line the level it already has is then no edge for the interrupt controller of the H7 |
| O4 | A02, W09 | A halfword at an odd offset, and an access across the end of a word. The part in the first word counts. The manuals allow aligned accesses only |
| O5 | N01 | One write that ends one chip select and begins another tells the lower pin first, whichever that is. On the chip both change at once |
| O6 | Z01 | `in` begins at 0. A line that is driven before the port is connected is not seen until it changes |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | Pull, open drain, speed and the number of the alternate function are stored and have no effect | `pin_config` in the board rules |
| L2 | The lock does not lock | board rules, Out of scope |
| L3 | IDR shows a level at once, not at the next clock of the bus | board rules, Timing |
| L4 | No analog levels, and a port works without its clock being enabled | stated only here |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `in` | Save the levels of the lines only | Save `in`. A pin that drives hides what comes from outside, and that comes back when the pin ends driving (F09) |
| `kind, lock` | Save the bits that exist | Save the whole words: the program can read the others back (O1) |
| Restore | Publish the pins again | Say nothing. The board restores the lines and what each listener was told |
