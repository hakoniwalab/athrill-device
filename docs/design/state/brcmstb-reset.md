# Reset lines of the BCM2712

Code: `src/models/brcmstb_reset.c` for `brcm,brcmstb-reset`. The header gives the register description
from OpenBSD `sys/dev/fdt/bcmstbreset.c` (ISC). There is no public BCM2712 manual.
Tests: `tests/state/brcmstb_reset.c`, `tests/test_brcmstb_reset.c`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base`, `N` | `reg` | a word-aligned window of 0x18 × N bytes, N ≥ 1 |
| events | CPU | read, write, reset |

There is no time.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `asserted[b]` | u32 | one bit per asserted line of bank b, 0 ≤ b < N |

Every bit is a line. Every combination is possible.

## 3. F

`D = A - base`, `b = floor(D / 0x18)`, `r = D mod 0x18`. The written word is w.

```text
Z01  reset : asserted[b] := 0 for every bank
A01  z is not 4, A is unaligned or D outside 0..0x18*N-1 : return -1
Q01  read STATUS at r = 0x08 : asserted[b]
Q02  read any other word : 0
W01  write SET at r = 0x00 : asserted[b] := asserted[b] | w
W02  write CLEAR at r = 0x04 : asserted[b] := asserted[b] & ~w
W03  write any other word : nothing
```

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | reset, bad accesses and tick | zero words, −1 for bad accesses, no tick due |
| F02 | set and clear different bits in two banks | only selected lines change. SET and CLEAR read zero |
| F03 | write STATUS and spare words, reset both banks | the writes have no effect. Reset clears all lines |
| S01 | save with lines asserted in both banks | the restored banks retain the lines until cleared or reset |

The test leaves out the word of each bank separately. The bank count comes from the node.

## 5. Comparison with the code

`BrcmstbReset` holds the words of X after `base` and `bank_count` from P. No existing bugs are known.

### Simplifications

Assumed: SET and CLEAR read zero, STATUS reads the asserted lines and reset deasserts every line.
The lines have no effect on other models here.

## 6. Decisions

The driver selects a bank and writes a mask. One word per bank records the result of successive writes
and gives the status of all 32 lines together.
