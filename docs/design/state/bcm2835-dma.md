# DMA controller of the BCM2835

Code: `src/models/bcm2835_dma.c`, `protocol_dma.c`. Manual: BCM2835 ARM Peripherals, 4.
Tests: `tests/state/bcm2835_dma.c`, `tests/test_bcm2835_dma.c`.

16 channels, each with a chain of control blocks in memory. A block is moved at once, up to where a peripheral has no request.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of at least 0xF00 bytes |
| `irq[c]` | `interrupts` | one for a channel. Several channels can have the same. Those above the count have none |
| events | CPU, others | read, write, reset, the level of a request. **A peripheral can change its request within an access** |

There is no time.

## 2. Hidden state X

For each channel `c`:

| Name | Type | Meaning |
|---|---|---|
| `cs` | u32 | ACTIVE, END, INT, ERROR and the bits that are only kept |
| `at` | u32 | CONBLK_AD |
| `block` | 6 u32 | TI, source, destination, length, stride, next: as they are now. The length has 30 bits |
| `loaded` | bit | `block` is the one at `at` |
| `debug` | u32 | the errors |

And once: `enable` u32, `requested` u32, a bit for each peripheral, `told` bit, the note about 2D.

### Conditions

| | |
|---|---|
| C01 | the interrupt line of a channel is as its INT |
| C02 | a length is below 2^30 |
| C03 | only channels with an interrupt have a line |

### Worked out

`irq_levels`, by C01. The code saves it to compare. `working` is 1 only within a call.

### What F needs in addition

Nothing. Memory belongs to the machine.

## 3. F

`D = A - base`, `c = D / 0x100`. ACTIVE is bit 0 of CS, END 1, INT 2, ERROR 8.

```text
Z01  reset : all channels := 0, enable := 0x7FFF.  requested and told stay
A01  z is not 4, D outside 0..0xFFF or not a multiple of 4 : return -1
H01  bus address to address : 0x7E?????? is the peripherals' 0x3F??????, else bits 29:0
I01  -> irq : INT of any channel that has it.  Only changes
Q01  read ENABLE : enable
Q02  read INT_STATUS : INT of each channel
Q03  read CS : cs, with PAUSED if not ACTIVE, with DREQ if ACTIVE and R holds for the block
Q04  read TI to NEXTCONBK : block
Q05  read CONBLK_AD, DEBUG : at, debug
Q06  read the rest : 0
W01  write CS : END and INT go where w has 1.  The kept bits := those of w.  ACTIVE := 0
W02  write CS with bit 31 : the channel := 0, and nothing of W01
W03  then with ABORT and loaded : at := next of the block, loaded := 0
W04  then with ACTIVE and at not 0 : ACTIVE := 1.  In all cases I01, then D01
W05  write CONBLK_AD : at := w, loaded := 0
W06  write NEXTCONBK : next of the block := w.  TI to STRIDE cannot be written
W07  write ENABLE : enable := w.  Then D01
E03  write DEBUG : debug := debug & ~w.  ERROR goes if nothing is left
R01  a request comes : requested, then D01
R02  a request goes : only noted
R03  a request within D01 : D01 goes on with it, there is no second one within it
D01  as long as any channel gets something done : each channel that is ACTIVE, from 0 to 15, as far as it can
D02  not loaded : read 32 bytes at H01(at) into the block, loaded := 1
D03  a move : read 4 bytes, or what is left, at H01(source).  With SRC_IGNORE 0 without a read
D04  then the length goes down, and the source goes on if SRC_INC
D05  then write them at H01(destination), if not DEST_IGNORE.  The destination goes on if DEST_INC
D06  a block with SRC_DREQ or DEST_DREQ waits, if the peripheral PERMAP has no request
D07  length 0 : END := 1, INT := 1 if INTEN, at := next, loaded := 0.  Then I01
D08  at is 0 then : ACTIVE := 0
D09  the channel's bit of enable is 0 : it waits (N2)
E01  an access fails, or E02 : ACTIVE := 0, ERROR := 1, bit 2 of debug := 1
E02  the block has TDMODE : a note, once.  loaded := 0 (N1).  Then E01
```

A register or a peripheral that is not moved on gets the whole 4 bytes.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, wrong accesses, ACTIVE without a block | nothing starts |
| F02 | a block of 6 bytes | 4 and 2, END and INT, each cleared by a 1 |
| F03 | a peripheral with requests for two words, two blocks | it waits, goes on, and ends |
| F04 | paused by ACTIVE 0, then another block | the old one is forgotten |
| F05 | two channels, one interrupt | low when both are clear |
| F06 | ABORT, and NEXTCONBK of a block that waits | the next one, or the end |
| F07 | wrong addresses of the block, the source, the destination | ERROR, and what was done is counted |
| F08 | TDMODE | an error each time, one note |
| F09 | ENABLE | the channel waits for its bit |
| F10 | a move that makes a request for another channel | served in the same call |
| F11 | a request before the start, and over a reset | stays |
| F12 | a ring | goes round as long as there are requests |
| F13 | all channels, all registers | each has its own |

### Goes on the same

| | |
|---|---|
| S01 | half a block, waiting |
| S02 | ACTIVE, and the next block not read yet (another block was given) |
| S03 | a shared interrupt is high because of the other channel |
| S04 | after an error |
| S05 | a request that nobody waits for |
| S06 | a paused block |
| S07 | after the note |

### Nothing too much, and broken values

Each value of each channel is left out by itself. Broken blocks move something else, within what the machine lets a DMA access.

## 5. Comparison with the code

`Bcm2835Dma`: X `channels`, `enable`, `requested`, `told_2d`. Worked out `irq_levels`, `working`. P the others.
`Channel`: X `cs`, `block_address`, `block`, `loaded`, `debug`. P `irq`. `ControlBlock`: X.

### Existing bugs

| | Code | F | What a program sees | X may change |
|---|---|---|---|---|
| N1 | the refused 2D block stays loaded | E02 | the next ACTIVE moves it as one of one dimension | no |
| N2 | `enable` is only kept | D09 | a channel that is switched off works | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | D01 | A ring without a request never ends, and the simulation stops there. The chip would go on beside the processors. See L1 |
| O2 | D09 | Whether a channel that is switched off waits, or forgets its block. F: it waits |

### Simplifications

| | |
|---|---|
| L1 | a move takes no time |
| L2 | no 2D, no bursts, no waits, no lite channels with 16 bits of length |

## 6. Decisions

The block is saved as it is now, not read again: a program can change the memory behind it.
