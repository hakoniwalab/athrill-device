# Control of core 1 of the ESP32-S3

Code: `src/esp32s3_core1.c`. Two of the chip's SYSTEM registers, with which core 0 starts and stops core 1. The Xtensa target owns them, as it does the
[interrupt matrix](esp32s3-intmtx.md), and does with its core what `mode` says after each access.

Manual: "ESP32-S3 Technical Reference Manual" 1.8 (TRM), chapter 17.3.6 and registers 17.1 and 17.2; reset values: Espressif's `esp32s3.svd`.
Tests: `tests/state/esp32s3_core1.c`.

## 1. Parameters P

| From | Event |
|---|---|
| processor | read or write of a register, in a window of 8 bytes |
| machine | reset |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `control` | 3 bits | CORE_1_CONTROL_0: 0 stalled, 1 has its clock, 2 is held in reset |
| `message` | u32 | CORE_1_CONTROL_1. The mask ROM takes the address where core 1 begins from it |

### Conditions

None.

### Worked out, never saved

```text
mode = reset   if control bit 2;    else runs   if control = 2;    else stands
```

In `reset` the core is as after the start of the machine. In `stands` nothing in it changes.

## 3. F

`D` is the offset, `v` the value.

```text
Z01  reset : control := 4, message := 0
A01  an access of a size other than 4, or D not 0 or 4 : return -1
Q01  read 0 : control.  4 : message
W01  write 0 : control := v 2:0.  4 : message := v
O01  after each event -> mode
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes | X as in Z01, -1 |
| F02 | all values of `control` | `mode` |
| F03 | all bits into both registers | the bits of X |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md).

## 5. Comparison with the code

X as in 2.

### Open

None in these registers. What CCOUNT does while the core stands belongs to the target.

### Simplifications

- "Will finish the on-going task" (TRM, of a stall): the core stands before its next instruction.
