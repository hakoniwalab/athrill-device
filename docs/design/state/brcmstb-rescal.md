# PCIe and SATA calibration of the BCM2712

Code: `src/models/brcmstb_reset.c` for `brcm,bcm7216-pcie-sata-rescal`. The header gives the register
description from OpenBSD `sys/dev/fdt/bcmstbrescal.c` (ISC). There is no public BCM2712 manual.
Tests: `tests/state/brcmstb_rescal.c`, `tests/test_brcmstb_rescal.c`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a word-aligned window of 0x10 bytes |
| events | CPU | read, write, reset |

There is no time.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `start` | u32 | START, including the request in bit 0 |
| `ctrl` | u32 | CTRL |

Every pair of words is possible. STATUS is worked out from START.

## 3. F

`D = A - base`. The written word is w.

```text
Z01  reset : start, ctrl := 0
A01  z is not 4, A is unaligned or D outside 0..0xF : return -1
Q01  read START at 0x00 or CTRL at 0x04 : the word there
Q02  read STATUS at 0x08 : start & 1
Q03  read 0x0C : 0
W01  write START or CTRL : set the word there to w
W02  write STATUS or 0x0C : nothing
```

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | reset, bad accesses and tick | zero words, −1 for bad accesses, no tick due |
| F02 | set START bit 0, poll, then clear the bit | STATUS is one until the clear. Both registers keep all bits |
| F03 | write STATUS and the spare word, then reset with START set | writes have no effect. Reset clears both registers |
| S01 | save between setting and clearing START with CTRL set | the restored poll reads one. Clearing START ends the request |

The test leaves out START and CTRL separately. All values fit their words.

## 5. Comparison with the code

`Rescal` holds both words and the base from P. No existing bugs are known.

### Simplifications

Assumed: calibration completes immediately. STATUS bit 0 follows START bit 0, the other bits read zero
and writes to STATUS do nothing. The word at 0x0C reads zero and ignores writes.

## 6. Decisions

The driver sets START, waits for STATUS and clears START. The first poll can complete the wait, so the
model needs neither a timer nor a separate result to save.
