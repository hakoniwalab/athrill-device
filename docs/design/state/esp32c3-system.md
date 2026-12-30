# System registers of the ESP32-C3

Code in `src/models/esp32c3_system.c`. The ESP32-C3 Technical Reference
Manual 1.4 gives the clock table in section 6.2.4.1, tables 6.2-1 and 6.2-2.
Registers 16.8 and 16.10 and `esp32c3.svd` give the fields. The reset image
and access rules come from the board's former register block.
Tests in `tests/state/esp32c3_system.c` and `tests/test_esp32c3_system.c`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | Two windows at base and base + 0x38, of size 0x28 and 0xfc8 |
| `clocks[2]` | `athrill,clock-frequencies` | Crystal and RC_FAST in Hz. Both positive |
| target | ABI 1.39 | Optional `set_cpu_clock` and the required `end_batch` |
| events | CPU, runtime | Read, write, build, reset, restore |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `reg` | 1020 u32 words | Stored words in ascending address order, skipping the interrupt controller |
| `hz` | u32 | With the hook, the last selected CPU rate, retained across reserved selections |

Snapshot version 1. A restore may repeat the diagnostic. The target and
the clock inputs come from P.

### Worked out

`source` is SYSCLK_CONF bits 11:10, `divisor` is bits 9:0 plus one.
`period` is CPU_PER_CONF bits 1:0. Bit 2 selects the PLL frequency.

| Source | PLL | Period | Hz |
|---|---|---|---|
| 0 | either | any | floor(crystal / divisor) |
| 1 | 320 or 480 MHz | 0 | 80000000 |
| 1 | 320 or 480 MHz | 1 | 160000000 |
| 2 | either | any | floor(RC_FAST / divisor) |

### Conditions

| | |
|---|---|
| C01 | SYSCLK_CONF bits 31:12 are zero |
| C02 | With the hook and a row in the table, `hz` equals its result |

## 3. F

```text
Z01  build or reset
     Clear the words and set these offset/value pairs in hex.
     04 c0   08 c    0c 1    10 f9c1e06f   14 200    1c 1fe
     20 ff   24 2001001      38 1          3c 1      40 5
     48 7ff00000             54 1          58 1      5c 3
     60 3    64 3    68 3    ffc 2007150
     hz := floor(crystal / 2). Report hz once.
A01  Reject sizes other than 1, 2 or 4, or an access outside either window.
Q01  Read the addressed lanes of the aligned word, low byte first.
W01  Store the bytes in address order, least significant first.
W02  Preserve SYSCLK_CONF bits 31:12. Evaluate the table after the whole write.
W03  If the rate changes, set hz, report it once and end the batch.
W04  Otherwise keep hz and continue the batch.
     After restore report the saved hz once, after all parts have loaded.
```

Without the hook only the register image is kept. The new rate
applies from the next instruction. The target timebase continues at its
original frequency.

## 4. Tests

| | Case | Expected |
|---|---|---|
| F01 | Source and period changes, reserved selections, reset | Table rates and one notification per change |
| F02 | Both windows, the gap, partial writes and read-only bits | Register block access rules and C01 |

The state test compares the formula, the model and the restored model,
including a restore after each scripted event. It omits the register image
and the rate in turn and tries broken values. The runtime test compares all
1020 reset words with the original register block and exercises all rows at
divider counts 0, 1, 2 and 1023. It checks callbacks at build, reset and
restore, alternate inputs, invalid properties and absent or older hooks.

## 5. Comparison with the code

The register array uses the offset divided by four as its index. Four slots
for the interrupt controller are skipped in the snapshot. The build ends
with a reset. The loaded callback reports the rate after the load pass.

### Open

| | Choice |
|---|---|
| O1 | Source 3 and PLL periods 2 and 3 retain the preceding rate. The first such selection warns once per instance with a clock hook. |
| O2 | The crystal frequency field and bit 19 retain the board's zero reset value. Other system fields keep their written values. |

The PLL setting selects a table row. The model treats PLL switching as
instantaneous.

## 6. The ESP32-S3

Compatible and saved type `espressif,esp32s3-system`. The rates are from the ESP32-S3 Technical Reference Manual 1.8, tables 7.2-1 and 7.2-2, the
reset values from `esp32s3.svd`. The differences:

- **Eight bytes later:** the target has the two registers at the start, which control core 1. `base` is 0x600C0008, the windows have the sizes 0x28 and
  0xFC0, and `reg` has 1018 words. From there on the offsets are the ones above.
- **240 MHz:** source 1 with period 2, but only while bit 2 of CPU_PER_CONF selects the PLL's 480 MHz. Otherwise it is O1.
- **Reset values:** 14 is 600, and FF4 is 2101220 in the place of FFC.
- Both cores run at the same rate.
