# STM32H743 DMAMUX1

Code: `src/models/stm32_dmamux.c`. Manual: RM0433, 17. Board rules: `docs/spec/model-dma-controller.md`, ADV-DMA-B002, `docs/spec/items-dma.md`,
ADV-DMA-005, and `spec/semantics/st-stm32-dmamux.yaml`. See [DMA](stm32-dma.md).
Tests: `tests/state/stm32_dmamux.c`, `tests/test_stm32_dmamux.c`, `tests/test_stm32_dma_state.c`.

For each stream of DMA1 and DMA2 it chooses the request that is passed on. It remembers the requests that nobody has chosen too.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes |
| `N` | `dma-channels` | 16 channels |
| `id` | bindings | where a channel's register is and which bits of it are the number: 4 * c and bits 6:0 |
| `masters` | `dma-masters` | in order, each with its count. DMA1 and DMA2, eight each. They can come later than the first request |
| `links` | `dmas` of the others | who has which number, RM0433 tables 124 and 125 |
| events | CPU, others | read, write, reset, the level of a request. **The DMA answers a high level within the call**, and the part that it accesses can change its requests |

There is no tick, and nothing depends on the clock.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `word[i]` | u32 | the words 0..255 of the window as they were written, without CFR. 0 to 15 are CxCR, 64 to 71 RGxCR |
| `word[32]` | u32 | CSR (N31) |
| `high[i]` | bit, i = 0..127 | the last level that was told for this number, also if no channel has it. 0: N32 |

### Conditions

| | |
|---|---|
| C01 | what each channel has passed on is out(c) |

### Worked out, never saved

```text
id(c)  = word[c] & 0x7F
out(c) = id(c) is not 0, and high[id(c)]
```

A DMA keeps the level that it was told. After a reset of the mux alone, or if the DMA was not there, the two differ, and stay so.

### What F needs in addition

Nothing. F does not need `word[32]` and `high[0]`.

## 3. F

For address `A`, size `z` and value `w`: `D = A - base`, `j = D & ~3`, `b = 8 * (D & 3)`, `mask = ((1 << 8z) - 1) << b`, cut to 32 bits.
CSR is at 80 and CFR at 84.

Registers, RM0433 17.6:

```text
Z11  reset : X := 0.  Nobody is told
V10  D outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1
V11  read : word[j / 4] >> b.  CSR and CFR are 0
V12  write CFR : the bits of CSR that are 1 in w << b & mask go.  Nothing else
V13  write another word, but CSR : word := (word & ~mask) | (w << b & mask)
V14  after V13, and after a write of CSR : U13
```

Requests, RM0433 15.3.4, 17.4.3, 17.4.4, ADV-DMA-005, B002:

```text
U11  no line, fewer than 2 cells, or a number above 255 : return -1
U12  a request : high[number] := level.  The numbers 128 to 255 are not kept.  Then U13
U13  for c = 0 to N - 1 : out(c) has changed since it was last passed on : U14 or U15
U14  no DMA has this channel yet : it counts as passed on, and is not told again later
U15  -> DMA : stream c - the first channel of this DMA, channel 0, the level.  What it returns does not matter
U16  an answer within U15 is served at once, with a U13 of its own.  Then U13 goes on with the levels of now
```

## 4. Test specifications

### 1. As F says

| Test | Lines | Do | Then |
|---|---|---|---|
| F31 | Z11, V11 to V13 | all valid bits of C15CR and RG7CR, CSR := FFFF, CFR := 5. Reset | they read back, CSR and CFR 0. All 0 after the reset |
| F32 | V13, U15 | word, half and byte writes of C8CR, 37 is high | 050003A5, and channel 8 rises |
| F33 | V11, V13 | a value into each word | they read back |
| F34 | U12, U15 | C7 := 37, C8 := 38. 38 high twice, low, 37 high | channel 8 rises once and falls, channel 7 rises |
| F35 | V14, U13 | 37 is high. C0 := 37, 127, 37. 37 low | rise, fall, rise, fall |
| F36 | U12, U13 | all numbers are high, C0 takes one after the other | each of them rises |
| F37 | U16 | C0 := 38, C9 := 37. The answer to channel 0 raises 37, the one to channel 9 lowers it | 0 rises, 9 rises, 9 falls |
| F38 | U13, U16 | C0 and C8 := 37. The answer to 8 lowers it | 0 rises, 8 rises, 0 falls, 8 falls |
| F39 | V10, U11 | bad accesses and requests. Number 255 | -1. 255 does nothing |
| F40 | V14, U13 | 37 and 38 are high. C3 := 37, then 38. Both fall | one rise, one fall |
| F41 | U13 to U15 | number 0 after a reset. DMA2 comes after the request. A DMA that refuses | nothing for 0. No second try, but a fall is told |
| F42 | Z11 | 37 is high on channel 0, reset, C0 := 37 | no fall, no rise until 37 is told again |

### 2. Goes on the same

| Test | Moment | Then |
|---|---|---|
| S31 | a request is passed on | its fall |
| S32 | all words have a value | they read back |
| S33 | a request that nobody has chosen | it rises when it is chosen |
| S34 | the DMA was not there | nothing is told again |
| S35 | CSR has bits (N31) | CFR clears some of them |
| S36 | number 0 is high (N32) | it falls on all channels |
| S37 | one number on two channels | both fall |

### 3. Nothing too much

| Left out | Then |
|---|---|
| `regs`, each of the 255 words | a wrong readback or number |
| `requested`, each of the 128 | no rise when it is chosen |

## 5. Comparison with the code

| Member | Class | Meaning |
|---|---|---|
| `base, channels, id, irq, resources, context` | P | the line is never used |
| `id_offset, id_shift, id_mask` | P | from the bindings. Shift and mask are those of the last channel. They are the same for all 16 |
| `regs` | X | `word`. The one of CFR is always 0 |
| `requested` | X | `high`. Above `id_mask` nothing is read, and nothing is saved |
| `passed` | worked out | out(c) |
| `masters, master_count, masters_complete` | worked out | looked up again when they are needed |

### Existing bugs

The toggles of the test. The formula with all of them set is the code.

| | Code | F and source | Seen by the program | X may change | Issue |
|---|---|---|---|---|---|
| N31 | CSR keeps what is written to it | V13, 17.6.3: read-only | F31: flags that never were | yes, one word fewer | #281 |
| N32 | number 0 is a request like the others | out(c), 17.4.4: 0 chooses none | F41: such a request would start all channels after a reset. No board has one | yes, `high[0]` | #311 |

### Open

F does what the code does.

| | Question | X may change | Issue |
|---|---|---|---|
| O31 | Reserved bits, and words that are not there, keep what is written. The generator's status and clear registers too, without a generator | fewer bits | #311 |
| O32 | A channel gets another number while its stream is on. 17.4.3 gives only the order for a start. The new level counts at once, without a fall between two highs | no | #311 |
| O33 | A request before the DMA is connected, and a reset of the mux alone: the DMA is not told again. A board connects all first and resets all at once | perhaps | #281 |
| O34 | Two parts with one number: the last level counts. 17.4.4 forbids it for a program | only if shared | #281 |
| O35 | A read of CFR gives 0. 17.6.5 describes only writes | no | #311 |

### Simplifications

| | What | Written in |
|---|---|---|
| L31 | No synchronisation, no request generator, no overrun, so the interrupt never comes | the comment in `Stm32Dmamux`, `spec/semantics/st-stm32-dmamux.yaml` |
| L32 | An access to the part stands for the acknowledge | `athrill_device_if.h`, ABI 1.14 |

## 6. Decisions

A line changes only together with F. #281 also asked about `id_shift` and `id_mask` of the last channel: no bug, all 16 have the same field.

### Checked by running

`tests/state/stm32_dmamux.c` compares F with the code in 8 runs and 14 scripts, and a restored part with one that was not interrupted. Each of
the 383 values is needed, and 800 saves with broken values do no harm. The mux together with two DMAs is in `tests/test_stm32_dma_state.c`.
