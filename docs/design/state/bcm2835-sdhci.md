# SDHCI of the BCM2835, for the Wi-Fi chip

Code: `src/models/bcm2835_sdhci.c`, `protocol_sd.c`. Manual: Broadcom "BCM2835 ARM Peripherals", chapter 5. Tests: `tests/state/bcm2835_sdhci.c`,
`tests/test_bcm2835_sdhci.c`, `tests/test_sdhci_dma.c`.

It passes commands to a card, and the data of a transfer word by word to the processor or a DMA. On the Raspberry Pi Zero 2 W the card is the
[Wi-Fi chip](sdio-card.md). A command and its data take no time. Only the wait for a card that does not answer does.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x100 bytes |
| `card` | a child node | a card, or an empty slot |
| `dma` | `dmas` | a request goes to a DMA |
| `rate` | the target | clocks in a second |
| `mhz` | the clock | of the interface |
| events | CPU, DMA, card, runtime | read, write, a level of DAT1, tick, reset. **The DMA accesses the data within its request** |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `block` `arg` `cmd` `rsp[4]` `control` `clocks` `cmd12` | u32 | the registers 004 to 01C, 028, 02C, 03C |
| `present` | u32 | 024: 0 a command waits, 1 data are under way, 8 and 10 the program can write, 9 and 11 it can read |
| `status`, `enable`, `signal` | u32 | the interrupts, those that are seen, and those that reach the CPU |
| `dat1` | bit | the card asks for an interrupt, as last told |
| `late` | clock | the end of the wait for an answer, 0 for none |
| `size`, `pos`, `piece` | u32 | the bytes of the transfer, those that are done, and those of a block |
| `in` | bit | from the card |
| `data` | bytes | in: those from `pos` on. Out: those before it |
| `permit` | bit | in `protocol_sd.c`: no other command came since the transfer began |

### Conditions

| | |
|---|---|
| C01 | without a transfer `size` and `pos` are 0. Else `pos` < `size`, a multiple of `piece` |
| C02 | the request to the DMA is high exactly during a transfer |
| C03 | the interrupt is by I02 |
| C04 | bit 1 of `present` is a transfer |
| C05, C06 | bit 0 of `present` is `late` other than 0, at most 100 us and a clock from now |
| C07 | bit 8 of `status` is by I01 |

### Worked out

The levels of the interrupt and of the request. The code saves them to compare.

### What F needs in addition

Nothing. The card keeps its own state.

## 3. F

`D = A - base`, `T` the clock. *Tell b* is I03. `end` is that the card is told that the data is over.

```text
Z01  reset : Z02, no permit. dat1 := what the card says, then I01
Z02  02C bit 24 : the registers := 0, present := 0x01FF0000, then Z03 and Z04
Z03  02C bit 25 : no late, present bit 0 := 0, status bits 0 and 19:16 := 0. Then I01
Z04  02C bit 26 : D06 without its error, status bits 1, 4, 5 and 26:20 := 0. Then I01
A01  z is not 4, D over 0xFF or no multiple of 4 : return -1
A02  the card tells DAT1 : dat1, I01
I01  status bit 8 := dat1 and enable bit 8. Bit 15 := any of bits 19:16 and 26:20
I02  the interrupt := any of status and signal. -> the CPU if it changed
I03  tell b : status gets b as far as enable has it, I01
Q01  read 010 to 01C : rsp
Q02  read 020 : D02. 040 : 0x01240000 + mhz << 8. 0FC : 0x99020000. The other registers as kept, the rest 0
W01  02C : Z02 to Z04. Without bit 24 clocks := v 23:0, bit 1 as bit 0
W02  030 : status := status without v, I01
W03  034, 038 : enable, signal, I01
W04  004, 008, 028, 03C : as written
W05  what cannot be written : tell bit 19
C01  00C while a command waits, or with bit 21 during a transfer : tell bit 19, nothing else
C02  else cmd := v, -> card v 29:24 with arg
C03  no answer, but one is expected (v 17:16) : present bit 0 := 1, late := T + rate / 10000 + 1
C04  an answer ends the permit. Of another kind, or without an index where v bit 20 looks at it : tell bit 19
C05  rsp := the answer. With bit 21 then S01 to S03. At the end tell bit 0
C06  bit 21, but the card has no data : D05
C07  v 17:16 is 3, without data : tell bit 1
S01  the blocks (one without bit 1) are none or over 512, a block has no bytes or over 2048, or bit 4 is not the card's direction : D05
S02  in, and the card has no data to give : D05
S03  a transfer : size, piece, in, permit := 1, present bit 1 := 1, D01, -> DMA the request
D01  the program can move a block : present bits 9 and 11 for in, 8 and 10 for out. Without cmd bit 0 tell bit 5 or 4
D02  020 without a transfer, or in the other direction : D05
D03  up to 4 bytes, not over the end of the block, or with cmd bit 0 of the transfer. Other bits are 0
D04  the last one : out, -> card the data. Then end, D06 without its error, tell bit 1
D05  no permit, or the card does not take them : D06
D06  no transfer, present bits 1, 11:8 := 0, -> DMA no request. An error : tell bit 20
U01  tick, T >= late : no late, present bit 0 := 0, tell bit 16
U02  the next tick is at late
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | the registers, wrong accesses, the reset | |
| F02 | answers of each kind, and wrong ones | C04, C05, C07 |
| F03 | nobody answers, another command meanwhile, a reset | bit 16 after 100 us |
| F04, F05, F06 | two blocks of 6 bytes to the processor, to the card by the DMA, a DMA that works within the request | |
| F07 | wrong sizes and directions, a card with an error | bit 20 |
| F08 | another command during a transfer | the data are refused at the end |
| F09 | the card's interrupt | stays until the card takes it back |

### Goes on the same

Each script and the random runs, restored after each step and at these moments. The test keeps the card.

| | |
|---|---|
| S01, S02, S06 | a transfer half done, in, out and with a DMA |
| S03 | within the wait for an answer |
| S04 | a transfer without permit |
| S05 | the card's interrupt is up |

### Nothing too much, and broken values

Without any one of the values of X some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Host`: X `reg` without the constant ones, `level`, `dat1`, `dreq`, `deadline`, `length`, `position`, `block_size`, `reading`, `buffer`.
`AthrillSdProtocol`: `permit` from `pending` and `data_moved`.

### Existing bugs

None was found.
