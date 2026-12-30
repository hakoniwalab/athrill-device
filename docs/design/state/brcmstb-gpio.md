# GPIO of the BCM2712

Code: `src/models/brcmstb_gpio.c`. The header gives the register description from OpenBSD
`sys/dev/fdt/bcmstbgpio.c` (ISC). There is no public BCM2712 manual.
Tests: `tests/state/brcmstb_gpio.c`, `tests/test_brcmstb_gpio.c`.

The first GPIO block of the Raspberry Pi 5 carries the SD slot's card detect and power lines.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base`, `size` | `reg` | a word-aligned window with room for all banks |
| `N`, `width[b]` | `brcm,gpio-bank-widths` | one bank per cell, 1 to 32 pins in each |
| `pin`, `flags` | `#gpio-cells = <2>` | pin number 32 × b + bit, bit 0 of flags means active low to the consumer |
| events | CPU, others | read, write, reset, the level of a pin from outside |

There is no time.

## 2. Hidden state X

For each bank b = 0..N−1 the words have `width[b]` bits.

| Name | Type | Meaning |
|---|---|---|
| `word0[b]` | u32 | the word at 0x00 |
| `latch[b]` | u32 | what DATA last set, also for inputs |
| `in[b]` | u32 | levels from outside, also while the pins drive |
| `dir[b]` | u32 | IODIR, one for an input |
| `ec[b]`, `ei[b]`, `mask[b]`, `level[b]` | u32 | event polarity, both edges, enable and level |
| `told` | bit | the note of W05 was made for this controller |

### Conditions

| | |
|---|---|
| C01 | every word of a bank has zeros above its last pin |
| C02 | a nonzero `mask` in any bank implies `told` |

### Worked out

`valid[b]` = 2^width[b] − 1. The pins that drive are `valid[b] & ~dir[b]`. DATA is the word of levels from H01 and H02.

### What F needs in addition

The [runtime](runtime.md) keeps the level of each line and what each watcher was told. It gives the controller
changes from outside and tells watchers of changes to published levels.

## 3. F

`D = A - base`, `b = floor(D / 0x20)`, `r = D mod 0x20`. The words below are those of b unless stated otherwise.

```text
Z01  reset : in every bank dir := valid, word0, latch, ec, ei, mask, level := 0.  in and told stay
A01  z is not 4, A is unaligned or D outside 0..0x20*N-1 : return -1
E01  outside gives a pin its level : in[bit] := that level
H01  dir[bit] = 1 : the level of this pin is in[bit]
H02  dir[bit] = 0 : the level of this pin is latch[bit]
H03  publish b : -> all outputs of b in pin order with their levels, if any
Q01  read DATA at 0x04 : the levels of the pins
Q02  read STAT at 0x1C : 0
Q03  read 0x00, IODIR at 0x08, EC at 0x0C, EI at 0x10, MASK at 0x14, LEVEL at 0x18 : the word there
W01  write : w := w & valid
W02  write STAT : clear the bits set in w.  There are none to clear
W03  write DATA or IODIR : if w differs from latch or dir respectively, set that word to w, then H03
W04  write 0x00, EC, EI, MASK or LEVEL : set that word to w
W05  write MASK with w nonzero and told = 0 : told := 1, -> a note on stderr
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, wrong sizes, unaligned and out of range accesses | inputs, zero levels, −1 for bad accesses, no tick due |
| F02 | write DATA before selecting two outputs with an input between | both outputs show the latch, the input follows the line. Unchanged words give no publication |
| F03 | drive an output from outside, release it, reset | the external level shows when the pin becomes an input and survives reset |
| F04 | first and last pins of a full second bank | pins 32 and 63 drive, the first bank stays as it was |
| F05 | writes beyond the width, event settings, an edge and a clear | only existing bits stay, STAT stays zero, one note across banks and reset |
| F06 | the words that keep their values in the second bank | read back independently of the first bank |

### Goes on the same

| | |
|---|---|
| S01 | a latch set while every pin is an input |
| S02 | a high external level hidden by a low output |
| S03 | the note has been given and both masks are zero |

### Nothing too much, and broken values

Each word of each bank and the note are left out separately. C01 and C02 are checked on saved values.
The bank count and pin limits come from the node, so even broken words cannot select a line outside a bank.

## 5. Comparison with the code

`BrcmstbGpio` has X `told_events` and, in each `Bank`, `word0`, `latch`, `driven` (in), `direction` (dir),
`ec`, `ei`, `mask` and `level`. The base, bank count and node are P. The bank's `valid` is worked out from P.
The pins, lines, resources and resource context are connections made at start. Each `Pin` points to its bank
and holds the bit for its line.

### Existing bugs

None known.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | Z01 | Reset values are undocumented. All pins start as inputs so the controller leaves the external lines alone |
| O2 | Q03, W04 | The purpose of 0x00 is unknown. It keeps the written bits for existing pins |
| O3 | E01, H03 | The runtime has one level per line. If an outside drive matches the last output, there is no change to tell the controller. See #279 |

### Simplifications

The first block on the Raspberry Pi 5 has no interrupt. The SD slot needs the pin levels. The model keeps EC,
EI, MASK and LEVEL, gives one warning on enabling events and leaves STAT at zero. It generates no events.

## 6. Decisions

O1 and O2 are choices, as nothing public says more. A board reset clears the registers and keeps
the last external levels and the warning, as for the BCM2835 GPIO. O3 uses the same runtime lines. The controller
publishes physical levels so that a consumer can apply the active-low flag once.
