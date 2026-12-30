# SDHOST of the BCM2835

Code: `src/models/bcm2835_sdhost.c`, `protocol_sd.c`. Manual: none that is public, so F is the comment at the top of the code and what the code does.
Tests: `tests/state/bcm2835_sdhost.c`, `tests/test_bcm2835_sdhost.c`.

It passes commands to a card, and the data of a transfer word by word to the processor or a DMA. For the card see [SD memory card](sd-card.md).

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x54 bytes |
| `card` | `athrill,card` | a card, or an empty slot |
| `dma` | `dmas` | a request goes to a DMA |
| events | CPU, DMA, others | read, write, reset. **The DMA accesses the data within its request** |

There is no time.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `cmd` `arg` `tout` `cdiv` `vdd` `edm` `hcfg` `hbct` `hblc` | u32 | the registers. `cdiv` has 11 bits, `vdd` one |
| `rsp[i]` | u32, i = 0..3 | the last answer |
| `hsts` | u32 | the errors and interrupts, bits 10:3 |
| `dir` | none, in, out | the transfer that goes on |
| `size`, `pos` | u32 | its bytes, and those that are done |
| `data` | bytes | in: those from `pos` on. Out: those before it |
| `permit` | bit | in `protocol_sd.c`, see [SD memory card](sd-card.md) |

### Conditions

| | |
|---|---|
| C01 | without a transfer `size` and `pos` are 0. Else `pos` < `size`, and both are multiples of 4 |
| C02 | the request to the DMA is high exactly during a transfer |
| C03 | the interrupt is by I01 |
| C04 | during a transfer `hbct` is not 0 |

### Worked out

The levels of the interrupt and the request. The code saves them to compare.

### What F needs in addition

Nothing. The card keeps its own state.

## 3. F

`D = A - base`. `end` is that the card is told that the data is over.

```text
Z01  reset : all := 0, no transfer.  Then I01, I02
A01  z is not 4, D outside 0..0x53 or not a multiple of 4 : return -1
Q01  read SDRSP0 to 3 : rsp
Q02  read SDCMD, SDARG, SDTOUT, SDCDIV, SDVDD, SDHCFG, SDHBCT, SDHBLC : the register
Q03  read SDHSTS : hsts, bit 0 during a transfer
Q04  read SDEDM : edm, the state in 3:0, the words that wait in 8:4, at most 16
Q05  read the rest : 0
W01  write SDCMD : cmd := w without bits 15 and 14.  With bit 15 then C01
W02  write SDARG, SDTOUT, SDHCFG, SDHBCT, SDHBLC : the register := w
W03  write SDCDIV, SDVDD : 11 bits, 1 bit
W04  write SDHSTS : hsts := hsts without the bits 10:3 of w
W05  write SDEDM : edm := bits 18:9.  With bit 19, 4 or 3 the transfer is dropped
C01  a command : the transfer before is dropped, without a word to the card
C02  a card is there : -> the command w[5:0] with arg.  63 is not passed on
C03  rsp := 0.  A short answer goes into rsp[0]
C04  a long one into rsp[3] to rsp[0]
C05  no answer, and one was expected (bit 10 is 0) : bit 14 of cmd and bit 6 of hsts := 1
C06  an answer, and cmd and the card agree on the direction of data : S01
C07  bit 11 of cmd with bit 10 of hcfg : bit 10 of hsts := 1
S01  hbct * hblc is 0 or above 32 bits, or hbct no multiple of 4 : bit 3 of hsts := 1, no transfer
S02  in : <- all of the data from the card.  It fails : the same
S03  dir, size := hbct * hblc, pos := 0
D01  read or write SDDATA in the right direction : the word at pos.  Otherwise 0, or nothing
D02  after it, pos := pos + 4
D03  pos is a multiple of hbct : hblc := hblc - 1.  With bit 8 of hcfg, bit 8 of hsts := 1
D04  the last word, out : -> all of the data to the card.  It fails : bit 3 of hsts := 1
D05  it did not fail : -> end
D06  no transfer any more
I01  -> irq : bit 10 or 8 of hsts, or a transfer with bit 4 of hcfg.  Only changes, after each write, read of data and reset
I02  -> request to the DMA : during a transfer.  Only changes.  The DMA's accesses are served within it, each with D01 to D06
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | registers, wrong accesses | as Q01 to W05 |
| F02 | short and long answers, none expected | |
| F03 | no answer, an empty slot, command 63 | bit 14 and bit 6 |
| F04 | two blocks in | the count of words and blocks, and the end |
| F05 | two blocks out | the card gets them in one piece |
| F06 | the three interrupts | |
| F07 | sizes that cannot be, the wrong direction | no transfer |
| F08 | a card that fails | bit 3, no end |
| F09 | dropped by a command, SDEDM, reset | the request goes too |
| F10 | the DMA takes all words, or one | within the request |
| F11 | SDHBCT and SDHBLC changed during a transfer | they count from then on, the size stays |
| F12 | 512 bytes | at most 16 words show |

### Goes on the same

| | |
|---|---|
| S01 | in the middle of data from the card |
| S02 | in the middle of data to the card |
| S03 | before the first word to it |
| S04 | after a command without an answer |
| S05 | an interrupt is high without a transfer |
| S06 | SDHBCT changed in between |

### Nothing too much, and broken values

Without `size` the state is refused, by C01. C01 and C04 are checked before anything is changed: without the checks there is an access outside the
data, or a division by 0.

## 5. Comparison with the code

`Bcm2835Sdhost`: X `cmd`, `arg`, `tout`, `cdiv`, `rsp`, `hsts`, `vdd`, `edm`, `hcfg`, `hbct`, `hblc`, `direction` (`dir`), `size`,
`position` (`pos`), `data`. Worked out `irq_level`, `dma_level`. P the others. `card` is made anew at reset, and its `permit` is saved.

### Existing bugs

| | Code | F | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `next_word` divides by SDHBCT without a check | none, the test never writes 0 there | 0 written during a transfer: the program ends at the next word. A state in between is refused by C04 | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | D03 | Whether SDHBCT and SDHBLC count at the start only. F: as the code. SDHBLC then can go below 0 |
| O2 | S03 | A size up to 4 GiB is taken, and as much memory |

### Simplifications

The data of a transfer is read from the card at its start, and written at its end. Speed, waits and checksums are not there.

## 6. Decisions

Only the half of the data that is still needed is saved. What the card does after a dropped transfer is the card's.
