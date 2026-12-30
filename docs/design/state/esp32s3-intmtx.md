# Interrupt matrix of the ESP32-S3

Code: `src/esp32s3_intmtx.c`. Like the [ESP32-C3's](esp32c3-intmtx.md) it is not a device of the board description's runtime: the Xtensa target owns one,
gives it the levels of the sources and the register accesses, and takes the lines of both cores after each.

Manual: "ESP32-S3 Technical Reference Manual" 1.8 (TRM), chapter 9 and 17.3; offsets and reset values: Espressif's `esp32s3.svd`.
Tests: `tests/state/esp32s3_intmtx.c`, `tests/test_esp32s3_intmtx.c`.

Each core has a table of its own that leads each of 99 sources to one of its 32 interrupts. Which of them are switched on, their priorities, and
the memory of a rise belong to the core, not to this part. There is no time in it: T is not used.

## 1. Parameters P

| From | Event |
|---|---|
| processor | read or write of a register |
| the board's parts | the level of source s, 0..98 |
| machine | reset |

Two windows: `M`, the interrupt matrix, 0x1000 bytes, of which 0x800 for each core; `S`, 16 bytes, the four registers CPU_INTR_FROM_CPU_0 to 3,
which the chip has among its SYSTEM registers. A program raises the sources 79 to 82 with them.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `src` | 99 bits | the last level of each source. Bits 79 to 82 are the registers of `S` |
| `map[c]` | 99 u5 | where source s leads in core c |
| `gate[c]` | bit | CLOCK_GATE bit 0 |
| `date[c]` | u28 | DATE |

### Conditions

None: each value goes with each other one.

### Worked out, never saved

```text
lines(c, i) = i is not 6, 7, 11, 15, 16 or 29, and src[s] for any s with map[c][s] = i
```

The six are interrupts that the core makes itself. A source that leads there reaches nobody: this is how a program switches it off.

## 3. F

`D` is the offset, `v` the value, in `M` `c` = D / 0x800 and `d` = D % 0x800.

```text
Z01  reset : X := 0, but map := 16, gate := 1, date := 0x2012300
A01  an access of a size other than 4, or not aligned, or outside of the windows : return -1
L01  source s, not 79..82, gets a level : src[s] := it
Q01  read M d = 4 * s, s < 99 : map[c][s]
Q02  read M d = 0x18C + 4 * n, n < 4 : src from 32 * n on
Q03  read M d = 0x19C : gate[c].  0x7FC : date[c]
Q04  read S 4 * n : src[79 + n]
Q05  read any other place : 0
W01  write M d = 4 * s, s < 99 : map[c][s] := v 4:0
W02  write M d = 0x19C : gate[c] := v bit 0.  0x7FC : date[c] := v 27:0
W03  write S 4 * n : src[79 + n] := v bit 0
W04  write any other place : nothing
O01  after each event -> lines
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register | the bits of X |
| F03 | each of the 99 sources to an interrupt of core 1 | its status bit in both cores, the line in core 1 only |
| F04 | two sources to one interrupt, one falls | the line stays until both are low |
| F05 | a source to each of the 32 interrupts | the line, but none for the six |
| F06 | the map changes while the source is high | the old line falls, the new one rises |
| F07 | one source to different interrupts of the two cores | both lines |
| F08 | the four registers for the program | sources 79 to 82 |
| F09 | a value of its own in each register, then all read | they do not touch each other |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md): each script and random runs, restored after each step; without any one value of X some run goes on differently;
2000 states with broken values do no harm.

## 5. Comparison with the code

X as in 2, without anything worked out.

### Open

None.

### Simplifications

- CLOCK_GATE is only kept.
- The masking of the NMI by the world controller (TRM 16.6) is not there.
