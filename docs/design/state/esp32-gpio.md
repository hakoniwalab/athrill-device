# GPIO of the ESP32-C3 and the ESP32-S3

Code: `src/models/esp32_gpio.c`. Manuals: "ESP32-C3 Technical Reference Manual" 1.4, chapter 5, and "ESP32-S3 Technical Reference Manual" 1.8,
chapter 6 (TRM); offsets: Espressif's `esp32c3.svd` and `esp32s3.svd`. Tests: `tests/state/esp32_gpio.c`, `tests/test_esp32_gpio.c`.

The GPIO matrix and the IO MUX: which signal is on a pin, its pulls, its level, and an interrupt for its edges and levels.
One model, and a table with what differs between the chips.

## 1. Parameters P

| Name | From | ESP32-C3 | ESP32-S3 |
|---|---|---|---|
| chip | `compatible` | `espressif,esp32c3-gpio` | `espressif,esp32s3-gpio` |
| `base[2]` | `reg` | GPIO, 0x1000 bytes. IO MUX, 0x100 bytes | the same |
| `irq[]` | `interrupts` | one line: the CPU's | two: the CPU's and the NMI. The second may be missing |
| events | CPU, lines | read, write, reset, a pin driven from outside, a signal of a peripheral | the same |

The pins are the lines `<&gpio pin flags>`, `#gpio-cells = <2>`. Signals of other models come to the matrix by their number:

```text
athrill,output-signals = <45 46>;                     peripheral output signals, as numbered in the TRM
athrill,output-gpios = <&ledc 0 0>, <&ledc 1 0>;      the lines on which other models give them
```

Both are optional and have as many entries as the other, 32 at most. A signal is there once.

### The table of the chips

| Name | ESP32-C3 | ESP32-S3 |
|---|---|---|
| `pins` | 0 to 21 | 0 to 21, 26 to 48 |
| `K` bits kept in OUT, ENABLE and STATUS of bank 0, 1 | 0x03FFFFFF, no bank 1 | 0xFFFFFFFF, 0x003FFFFF |
| `PN` registers PINn, FUNCn_OUT_SEL | 22 | 49 |
| `SN` registers FUNCn_IN_SEL, and signals | 128 | 256 |
| `w` bits of IN_SEL's register | 7 | 8 |
| `q` bits of OUT_SEL. `SIMPLE` = 2^q / 2 | 8, 128 | 9, 256 |
| `strap` bits of STRAP: pins | 0: 2, 2: 8, 3: 9 | 2: 46, 3: 0, 4: 45, 5: 3 |
| `F0` pins whose IO MUX function 0 is the GPIO, too | 0 to 3, 8 to 11, 18, 19 | 0 to 21, 33 to 38, 45, 46 |
| `SD` channels of the modulator | 4 | 8 |
| reset of PIN_CTRL and its bits, IO MUX | 0x7FF of 0xFFF | 0x2000 of 0xFFFF |
| DATE of GPIO, IO MUX, modulator | 0x2006130, 0x2006050, 0x2006230 | 0x1907040, 0x1907160, 0x1802260 |
| after reset, IE and WPU | 6, 9, 12 to 17, 20 | 0, 26 to 32, 39, 44 |
| after reset, IE and WPD | none | 45, 46 |
| after reset, IE only | 2 to 5, 7, 8, 10 | 1 to 3, 9 to 14, 17, 18, 33 to 38, 40 to 42, 47, 48 |
| after reset, WPU only | 21 | 43 |
| after reset, FUN_DRV 3. All others have 2 | 18, 19 | 19, 20 |

## 2. Hidden state X

`p` is a pin, `b` = p / 32 its bank, `i` = p mod 32 its bit.

| Name | Type | Meaning |
|---|---|---|
| `out[b]`, `enable[b]`, `status[b]` | bits `K[b]` | OUT, ENABLE, STATUS |
| `pin[p]` | bits 0x3FF9F | PINn. 2 open drain, 9:7 INT_TYPE, 13 the CPU's interrupt, 14 the NMI |
| `in_sel[s]` | `w` bits | FUNCs_IN_SEL_CFG |
| `out_sel[p]` | `q` + 3 bits | FUNCp_OUT_SEL_CFG: OUT_SEL, then INV, OEN_SEL, OEN_INV |
| `mux[p]` | u16 | IO MUX: 7 WPD, 8 WPU, 9 IE, 11:10 DRV, 14:12 MCU_SEL |
| `kept[]` | u32 | registers that only keep what is written, table K |
| `outside[p]` | 0, 1, 2 | nobody drives the pin from outside; low; high |
| `signal[j]` | bit | the level of the j-th entry of `athrill,output-signals`, as told last |
| `level[b]` | bits of `pins` | the levels on the pins |
| `strap` | bits of `strap` | STRAP |
| `irq[]` | bits | the lines as told last; one on the ESP32-C3 |
| `open` | bit | the CPU did not use the registers since the reset: STRAP still follows the pins |

Table K, offsets from the GPIO's base, reset 0 where nothing is said:

| Register | Offset | Bits | Reset |
|---|---|---|---|
| BT_SELECT | 0x0 | all | |
| SDIO_SELECT | 0x1C | 0xFF | |
| CLOCK_GATE | 0x62C | 0x1 | 1 |
| DATE | 0x6FC | 0x0FFFFFFF | table of the chips |
| SIGMADELTAn, n < `SD` | 0xF00 + 4n | 0xFFFF | 0xFF00 |
| SIGMADELTA_CG | 0xF20 | 0x80000000 | |
| SIGMADELTA_MISC | 0xF24 | 0xC0000000 | |
| SIGMADELTA_VERSION | 0xF28 | 0x0FFFFFFF | table of the chips |
| PIN_CTRL, in the IO MUX | 0x0 | table of the chips | table of the chips |
| DATE, in the IO MUX | 0xFC | 0x0FFFFFFF | table of the chips |

### Worked out

```text
matrix(p)  = MCU_SEL = 1, or MCU_SEL = 0 and p in F0
sel(p)     = OUT_SEL of out_sel[p]
data(p)    = (sel(p) = SIMPLE ? out[b] i : signal[j]) xor OUT_INV            where the j-th signal has the number sel(p)
oe(p)      = matrix(p) and (sel(p) = SIMPLE ? enable[b] i xor OEN_INV :
             there is such a j and (OEN_SEL ? enable[b] i : 1) xor OEN_INV)    a signal without a model never drives
drives(p)  = oe(p) and not (pin[p] 2 and data(p))                            open drain: only a low level
L(p)       = drives(p) ? data(p) : outside[p] <> 0 ? outside[p] = 2 : WPU
in(p)      = mux[p] 9 and level(p)
want(p)    = INT_TYPE 4 : not in(p).   5 : in(p).   others : 0
cpu[b]     = the bits p of status[b] with pin[p] 13.       nmi[b] : with pin[p] 14
straps     = the bits of `strap`, each the level of its pin
```

With both pulls on, the pin is high. OEN_INV acts also where a signal is always enabled, and not where the matrix is not on the pin or the signal has no model.

### Conditions

| | |
|---|---|
| C01 | each word has only its bits, `outside` <= 2 |
| C02 | `level` p = L(p) |
| C03 | `status` has the bit of each p with want(p) |
| C04 | with `open`, `strap` = straps |
| C05 | `irq[0]` = some `cpu[b]` <> 0, `irq[1]` = some `nmi[b]` <> 0 |

## 3. F

```text
Z01  reset : mux as the table says, out_sel[p] := SIMPLE, kept as table K, all other registers 0, open := 1. outside and signal stay.
     level := L, strap := straps -> all pins are published, each bank in one call. irq := 0 -> the lines that were high
A01  an access of a size other than 4, or not aligned, or outside of both windows : return -1
A02  any other access, before what it does : open := 0
Q01  read OUT, ENABLE, STATUS at 0x04, 0x20, 0x44, of bank 1 at 0x10, 0x2C, 0x50 : the word
Q02  read STRAP 0x38 : strap.  IN 0x3C, IN1 0x40 : the bits in(p) of the pins
Q03  read CPU_INT 0x5C, CPU_INT1 0x68 : cpu.  CPU_NMI_INT 0x60, CPU_NMI_INT1 0x6C : nmi, on both chips.  STATUS_NEXT 0x14C, STATUS_NEXT1 0x150 : want
Q04  read PINn 0x74 + 4n, FUNCn_IN_SEL 0x154 + 4n, FUNCn_OUT_SEL 0x554 + 4n, IO MUX 4 + 4p, table K : the register
Q05  read any other place, a register of bank 1 where there is none, the IO MUX of 22 to 25 : 0
W01  write OUT, ENABLE, STATUS : the word.  W1TS, 4 further : its bits to 1.  W1TC, 8 further : to 0. Then S01 for the pins that changed
W02  write a register of Q04 : its bits. Then S01 for its pin
W03  write any other place : nothing
E01  a pin is driven from outside : outside[p] := 1 or 2. S01 for the pin -> it is published even if its level stays
E02  a signal changes : signal[j]. S01 for the pins with sel(p) = its number
S01  level p := L(p) for these pins, all before anything else is told. For a pin with old and new in(p) :
     status p := 1 if INT_TYPE is 1 and in(p) went up, 2 and it went down, 3 and it changed.
     Then for each pin of the chip : status p := 1 if want(p)
     -> the pins whose level changed are published, those of one write and one bank in one call
     -> irq[] := as C05, the lines that changed; then, if one did in a write : -> the end of the batch
     with open : strap := straps
T01  a tick does nothing, and none is asked for
```

The runtime keeps what a line was told last, and has to tell a low level from outside also when the line was low before, for a pin with a pull-up:
the same as for the RP1 ([runtime](runtime.md)).

A read never ends the CPU's batch. A write that moves a pin does not either, only one that changes an interrupt.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets of both windows, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register, both chips | the bits of X |
| F03 | an output on every pin through W1TS and W1TC, with one write for several pins | published once, in one call, after all levels are right |
| F04 | MCU_SEL 0, 1 and 2 on a pin of `F0` and on another | the matrix drives, or lets go |
| F05 | open drain, high and low, with nothing, a pull, and a level from outside | L |
| F06 | OUT_INV, OEN_SEL, OEN_INV, with SIMPLE, a signal with a model, one without | L |
| F07 | one signal on three pins, and taken away | all three follow, then none |
| F08 | pulls: none, up, down, both; IE off | levels; IN reads 0, the pin keeps its level |
| F09 | each INT_TYPE, an edge up, an edge down, by outside and by the pin's own output, by IE | STATUS |
| F10 | level types: cleared while the level is there, and after | STATUS again at once; stays 0 |
| F11 | STATUS set by hand, INT_ENA 13 and 14 switched | CPU_INT, NMI, both lines. On the ESP32-C3 no second line |
| F12 | low from outside under a high output, then the output off | low |
| F13 | STRAP: nothing connected; a level from outside before the first access, and after | 8; seen; not seen |
| F14 | the ESP32-S3's bank 1, pins 32 and 48; 22 to 25 | as bank 0; no pin |
| F15 | the ends of the batch | only where an interrupt line changed in a write |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: an interrupt that is high, a low level hidden by an output, a pin held by its pull,
a signal that is high on a pin and one that no pin shows, `open` with a level from outside on a strapping pin.

## 5. Comparison with the code

X as in 2. The lines, the table and the signals' numbers are P.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | Z01 | Pads after the reset: the TRM's list of pins and its register say different things (0xB00 for all in the ESP32-C3's register). F: the list |
| O2 | L | Both pulls. The TRM does not say. F: high |
| O3 | L | A signal without a model here: the pin does not drive, so that a pull or the outside decides. On the chip it drives |
| O4 | S01 | Whether the edge detector sees the pin's own output. F: yes, as it sits behind the pad's input |
| O5 | A02 | The chip takes the strapping levels at the reset. Parts of the board say their level only while the machine resets. F: until the first access |
| O6 | table | PIN_CTRL of the ESP32-S3: 0x2000 in the TRM, 0x7FF in the SVD. F: the TRM |

### Simplifications

- Synchronizer and filter take no time.
- Only kept: sleep mode's half of the IO MUX, drive strength, wake-up, the sigma-delta modulator, the input half of the matrix.
- Not there: the pins' hold function, signals that go from pin to pin (97 to 100, on the ESP32-S3 208 to 212), pins moved by CPU instructions,
  the USB pins' own pull-up, the RTC IO MUX of the ESP32-S3.
