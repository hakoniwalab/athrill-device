# STM32 system configuration (SYSCFG)

Code: `src/models/stm32_exti.c`, `syscfg_*`. Manuals: RM0410, 7.2 (F7) and RM0433, 12.3 (H7).
Tests: `tests/state/stm32_syscfg.c`.

A block of 256 words that keep what is written. The [EXTI](stm32-exti.md) looks at four of them, EXTICR1 to 4.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `chip` | first `reg` of `st,stm32-syscfg` | F7: 0x40013800, H7: 0x58000400. No other base is taken |
| events | CPU, DMA, machine | read, write, reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `word[0..255]` | u32 each | 2 to 5 are EXTICR1 to 4, with 16 bits |

### Conditions

| | |
|---|---|
| C01 | `word[2..5]` have 16 bits |

## 3. F

```text
Z01  start and reset : every word := 0.  Another base is refused
Z02  tick : nothing.  No event, can be skipped, contract NONE

A01  offset outside 0..3FF, size not 1, 2 or 4, or a read without a result slot : return -1, nothing else
A02  r := offset / 4;  shift := 8 * (offset & 3)
A03  write, F7, or 4 bytes : v := the value, repeated to fill the word;  lanes := FFFFFFFF
A04  write, H7, 1 or 2 bytes : v := value << shift;  lanes := the bytes of the access

P01  write : word[r] := (word[r] & ~lanes) | v
P02          r in 2..5 : & FFFF
Q01  read : the result is word[r] >> shift
```

RM0410 2.1.2 gives A03.

## 4. Test specifications

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, P02, Q01 | FFFF3210, 7654, A98 and FEDC to EXTICR1 to 4, read, reset, read, tick | 3210 and the others as written, then 0 |
| F02 | A02–A04, P01 | F7: byte 21 at 8, halfword 4321 at E, byte 5 at 0. H7: 1234ABCD at 8, byte 21 at 9, a halfword at A, a halfword at 3, a word at 1 | F7: 2121, 4321, 05050505. H7: 21CD twice, the upper byte of word 0 only, and the word as it is |
| F03 | A01 | the last word, then wrong sizes and offsets and no result slot | DEADBEEF, −1 for the others |
| F04 | P01, Q01 | write and read each word | each keeps its own value |

### 2. Goes on the same

S01: EXTICR1 and EXTICR4 are not 0, and a word was just written.

### 3. Nothing too much

Each word is left out, one at a time: it reads 0.

### 4. Survives broken values

Nothing is refused. The words are not used for anything but the comparison with a port in the EXTI.

## 5. Comparison with the code

| Member | Class | How to get it |
|---|---|---|
| `Stm32ExtiFabric.syscfg[256]` | X | `word`. The EXTI saves 2 to 5 too |
| `Stm32Syscfg.base, fabric` | P | `syscfg_create` |

### Existing bugs

None are known.

### Open

The access of 4 bytes at an odd offset: [EXTI](stm32-exti.md), O5, in #308.

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No effect of the words outside EXTICR: no remap, no lock, no analog switch. Reserved words keep what is written | stated only here |

## 6. Decisions

One block of words for both chips, as the program can read back all of them.
