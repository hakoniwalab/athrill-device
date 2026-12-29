# GPIO of the BCM2835 and the BCM2711

Code: `src/models/bcm2835_gpio.c`. Manuals: BCM2835 ARM Peripherals, 6, and BCM2711 ARM Peripherals, 5.
Tests: `tests/state/bcm2835_gpio.c`, `tests/test_bcm2835_gpio.c`.

54 or 58 pins in two banks of 32. Each has a function: input, output, or the signal of another part.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0xA0 bytes, 0xF4 for the BCM2711 |
| `N` | `compatible` | 54 pins, or 58 for the BCM2711 |
| `R` | `interrupts` | up to four: pins 0..27, 28..45, 46 and above, all pins |
| `signal[i]` | `athrill,alternate-pins`, `athrill,alternate-gpios` | a pin and the function that shows this signal on it |
| events | CPU, others | read, write, reset, the level of a pin from outside, the level of a signal |

There is no time.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `fsel[i]` | u30, i = 0..5 | GPFSELi, three bits for each pin |
| `set[b]` | u32, b = 0, 1 | what GPSET and GPCLR left, also for pins that are no outputs |
| `in[b]` | u32 | the level from outside, also of pins that drive |
| `on[k]` | u32, k = 0..16 | the enabled events, the words 0x4C to 0x8C with the holes between them |
| `seen[b]` | u32 | GPEDS |
| `pud[i]` | u32, i = 0..2 | GPPUD, GPPUDCLK0, GPPUDCLK1. BCM2835 only |
| `pull[i]` | u32, i = 0..3 | GPIO_PUP_PDN_CNTRL_REG. BCM2711 only |
| `sig[i]` | bit | the level of each signal |
| `told` | bit | the note of W06 was made |

### Conditions

| | |
|---|---|
| C01 | `fsel[i]` is below 2^30 |
| C02 | `in` has only pins that are there |
| C03 | an interrupt is high exactly if a bit of `seen` in its pins is 1 |

### Worked out

`irq[i]` by C03. The code saves it all the same, to compare.

### What F needs in addition

Nothing. The runtime has the level of each line (see [runtime](runtime.md)); it passes on only changes.

## 3. F

`D = A - base`. `f(p)` is the function of pin `p`. Banks are written as one word of 64 bits here.

```text
Z01  reset : fsel, set, seen, on, pud := 0, pull := the values of the BCM2711's manual.  in, sig and told stay.  Then E04
A01  z is not 4, D outside the window or not a multiple of 4 : return -1
H01  level(p) of a pin that nobody drives : in[p]
H02  f(p) = 1, an output : set[p]
H03  f(p) is the function of the signal i on this pin : sig[i].  This goes before H02
H04  publish a bank : -> each pin of it that is driven, with its level
Q01  read GPFSEL : fsel
Q02  read GPLEV : level of each pin
Q03  read GPEDS : seen
Q04  read 0x4C to 0x8C : on
Q05  read the pulls of this chip : pud or pull
Q06  read the rest : 0
W01  write GPFSELi : fsel[i] := bits 29:0.  Publish the bank or both banks that it is about
W02  write GPSET : set := set | w.  Publish the bank
W03  write GPCLR : set := set & ~w.  Publish the bank
W04  write GPEDS : seen := seen & ~w.  Then E03, E04
W05  write 0x4C to 0x8C : on := w.  With interrupts, then E03, E04
W06  the same without interrupts and w not 0 : a note, once
W07  write the pulls of this chip : pud or pull := w
E01  a pin from outside changes : in[p] := the new level.  Without interrupts nothing else
E02  level(p) changed by that : up GPREN or GPAREN, down GPFEN or GPAFEN set seen[p].  Then E03, E04
E03  seen := seen | (GPHEN & level) | (GPLEN & ~level)
E04  irq[i] by C03.  -> irq i if it changed
G01  the level of the signal i : sig[i] := it
G02  its pin shows it : -> the pin
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset and wrong accesses, both chips | 0, the pulls of the BCM2711, -1 |
| F02 | GPSET before the pin is an output | it shows when it becomes one |
| F03 | GPFSEL3 | tells pins of both banks |
| F04 | a signal, its function chosen before and after | shown only then |
| F05 | edges on pin 0 and 33 | one bit, two interrupts, cleared by GPEDS |
| F06 | levels | come again as long as the level is there |
| F07 | an input that changes while the pin drives | no event. The level is there when it is an input again |
| F08 | reset | levels from outside and of signals stay |
| F09 | no interrupts | one note, no events |
| F10 | the pulls and the holes | read as written |

### Goes on the same

| | |
|---|---|
| S01 | `set` of a pin that is no output |
| S02 | an interrupt is high |
| S03 | a signal is high that no pin shows |
| S04 | an input level under an output |
| S05 | after the note |

### Nothing too much, and broken values

Each word is left out by itself. Any value of X can be written by a program or comes from outside, so broken ones do no harm.

## 5. Comparison with the code

`Bcm2835Gpio`: X `fsel`, `set`, `driven` (`in`), `events` (`on`), `detected` (`seen`), `pud`, `pull`, `told_events`, `signals[].level`.
Worked out `irq_levels`. All others are P. `Pin` is P.

### Existing bugs

None that this part can settle alone, see O1.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | E01 | The runtime keeps one level for a line, whether this part or somebody else gave it. If an output was high, and outside then goes high too, there is no change to tell, and `in` stays low. #279 has the same root |
| O2 | E03 | The levels are looked at after a change from outside and after a write of GPEDS or an enable, not after GPSET, GPCLR or GPFSEL. A pin that watches its own output sees the event late |
| O3 | G01, Z01 | After a reset of the whole board a signal can stay high here while its part is low, as only changes are told |
| O4 | E03 | A bit of GPLEN for a pin that does not exist is an event at once |

### Simplifications

The asynchronous edges are the same as the others. The pulls are kept and pull nothing.

## 6. Decisions

O1 to O4: F is as the code, so that the state is what the code needs. If O1 is settled, `in` gets a source of its own and X may grow.
