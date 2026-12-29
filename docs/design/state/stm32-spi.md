# STM32F7 SPI

Code: `src/models/stm32_spi.c`. The chips and their selects are in [spi-bus.md](spi-bus.md), the H7 in [stm32h7-spi.md](stm32h7-spi.md).
Manual: RM0410, 35. Board rules: `docs/spec/model-spi-controller.md`, ADV-SPI-B001 to B011.
Tests: `tests/state/stm32_spi.c` and `tests/test_stm32_spi_state.c`.

The part is a master with both directions. **A frame takes no time** (B002 to B004): its answer is there when the write to DR ends. So
nothing is ever under way between two accesses.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes |
| `irq` | `interrupts` | one line |
| `bus` | children, `cs-gpios` | the chips. A GPIO selects each of them, never the SPI (B011) |
| events | CPU, DMA, GPIO | read, write, reset, a pin. **The DMA answers a request within the call that tells it**, with accesses of its own |
| replies | chips | one byte for each byte |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `c1, c2, crc, rxcrc, txcrc, i2s, pre` | u32 | the words at 00, 04, 10, 14, 18, 1C and 20 |
| `q` | 0..4 bytes | what has been received and not read, the oldest first |
| `sent_t` | bit | the level of the request for sending, as told last. It can differ from what I03 gives (N17) |
| `bus` | | X of spi-bus.md |

### Conditions

| | |
|---|---|
| C01 | SPE = 0: `q` is empty (N2) |
| C02 | the request for receiving, as told last, is what I02 gives |

### Worked out, never saved

```text
CR1  SPE, LSBFIRST = bits 6,7
CR2  RXDMAEN, TXDMAEN, ERRIE, RXNEIE, TXEIE, DS, FRXTH = bits 0,1,5,6,7,11:8,12
n = DS + 1, the bits of a frame, 8 for DS < 3        g = 1 byte if n <= 8, else 2
need = 1 if g = 1 and FRXTH, else 2
SR   RXNE, TXE, OVR, FRLVL, FTLVL = bits 0,1,6,10:9,12:11
     RXNE = length(q) >= need      TXE = length(ahead) <= 2      FRLVL, FTLVL = the lengths, at most 3
high = (TXEIE and TXE) or (RXNEIE and RXNE) or (ERRIE and OVR)
```

### What F needs in addition

| Name | Type | Meaning |
|---|---|---|
| `ahead` | 0..4 bytes | written before SPE, and sent with it (N3) |
| `OVR, seen` | bits | a frame was lost. DR has been read since (N7) |
| `line` | bit | the interrupt line, as told last. It is `high` (N8) |

## 3. F

`d = A - base`, `j = d & ~3`, `s = 8 * (d & 3)`, `mask = ((1 << 8z) - 1) << s`, cut to 32 bits. `old` is the word before a write.

Reset and accesses, RM0410 35.9:

```text
Z01  reset : c2 := 700h, crc := 7, pre := 2, the other words := 0;  q, ahead := empty;  sent_t, OVR, seen := 0
Z02      every chip is released (spi-bus.md, G07).  Then I01, but the DMA is not told
M01  d outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1;  stop here
M02  a read : M03, R01 to R03.  A write : V01 to V03, W01.  Then M04
M03      -> end the batch, before the effect
M04  after the effect : I01, I02, I03
V01  write SR, 14, 18 or past 20 : nothing
V02  write to another word but DR : word := (old & ~mask) | ((w << s) & mask)
V03      CR2 with DS < 3 : DS := 7
V04      CR1 with SPE = 0 : nothing more.  q stays
V05      CR1, SPE goes to 1 : W06 for each g bytes of ahead;  ahead := empty
R01  read SR : return SR.  OVR and seen : both := 0
R02  read DR : seen := OVR;  take one byte of q, or two if z >= 2 or g = 2, the first is the low one.  0 for each that is missing
R03  read another word : return it >> s, 0 past 20
```

A frame, RM0410 35.5.6, 35.5.9 and 35.5.11, ADV-SPI-B002, B003, B006:

```text
W01  write DR : k = 2 bytes if z >= 2 or g = 2, else 1.  The low bytes of w, whatever s is
W02      SPE : W03 for each g bytes, the low ones first.  No SPE : append them to ahead, while there is room
W03  frame(x) : the low n bits of x, turned round if LSBFIRST.  g bytes, the high one first : -> bus (spi-bus.md, G05)
             y := the answers in the same order, the low n bits, turned back
W04      OVR, or no room for g bytes in q : OVR := 1;  y is lost
W05      else append y to q, its low byte first
W06  a frame that waited for SPE : W03
```

What the others are told, RM0410 35.5.9 and 35.6, ADV-SPI-B007 and B008:

```text
I01  high is not line : line := high;  -> the interrupt line
I02  RXDMAEN and RXNE changed : -> the request for receiving.  The DMA may make accesses within it
I03  then : TXDMAEN and TXE is not sent_t : sent_t := it;  -> the request for sending, with accesses in the same way
```

**For today's code** (N2 to N18): V04 empties `q`. W02 drops what is written without SPE. W03 takes all 8g bits and never turns them. V03 is
left out, and n is worked out as above. W04 drops the bytes without room one by one, without OVR. I01 is left out. I03 is worked out
before I02 is told. 14 and 18 are written like the others.

## 4. Test specifications

Two chips behind GPIO pins. Chip 0 answers `b xor A5h`, chip 1 `b xor 5Ah`. A DMA that writes up to so many items while it is asked and
reads whatever is there. In one mode a received item makes it clear RXDMAEN and TXDMAEN.
Compare the results, X, and everything that the chips, the CPU and the DMA are told, in order.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, R03 | a frame, then a reset with the chip selected | the reset values, SR 2, the chip is released |
| F02 | M01–M03, V01, V02, R03 | a word, then bytes and a halfword in it, over its end. Wrong sizes and places. Write SR and past 20 | the bytes at their places. −1, nothing changed |
| F03 | W01–W03, W05, R02 | no SPE. Nobody selected, then chip 0, then chip 1 with a word access | FFh from nobody. Two frames for a halfword and for a word. 0 from the empty DR |
| F04 | R01, I02, I03 | FRXTH 0 and 1, with RXDMAEN, frames of 8 and 16 bits | RXNE and the request from two bytes, or from one. FRLVL counts |
| F05 | W03 | 1234h with 16 bits and 12h with 8, without and with LSBFIRST | 12 34, then 2C 48. The answers fit |
| F06 | W03 | 4 and 12 bits with the other bits set, then 12 bits with LSBFIRST | the unused bits are 0 on the bus and in DR |
| F07 | V03 | DS 1, 2 and 3 | 7, 7, 3 |
| F08 | V04 | a byte is there, SPE = 0, SPE = 1 | it can still be read |
| F09 | V05, W02, W06, I03 | TXDMAEN first, five items, then SPE | four are taken and wait: SR 1800h. SPE sends them, then the fifth |
| F10 | V05, W06 | 16 bits before SPE: a halfword, a byte, one too many, then SPE | FTLVL 2, 3. Two frames |
| F11 | W04, R01, R02 | five bytes without a read. SR twice, DR, a byte, SR twice, a byte | OVR stays until DR and then SR is read. What came with OVR is lost |
| F12 | W04 | three bytes in `q`, a frame of two | the whole frame is lost |
| F13 | I01, Z02 | ERRIE, RXNEIE, TXEIE one after the other | the line follows. A reset sets it low |
| F14 | I02, I03 | a received item clears both enables | the request for sending is not left high |
| F15 | I02, I03 | three items with both directions, then the enables one by one | each write is followed by its read. TXE keeps the request high until TXDMAEN is clear |
| F16 | V01, V02 | write 14, 18, 1C, 20 | 14 and 18 stay 0 |
| F17 | W01, R02 | DR + 1, + 2 and + 3 | as DR |

### 2. Goes on the same

Put X into a fresh part at any moment. Nobody is told anything while X is put back. These moments have to come up in the random runs:

| Moment | |
|---|---|
| S01 | `q` is full |
| S02 | an odd number of bytes with frames of two |
| S03 | bytes in `q` and no chip selected |
| S04 | both requests are high |
| S05 | `sent_t` is not what I03 gives |
| S06 | a chip is selected, has had bytes, and `q` is empty |
| S07 | the request for sending is high without SPE |

### 3. Nothing too much

Each value of X is left out, one at a time, and each word on its own.

### 4. Survives broken values

More than four bytes in `q` are refused.

## 5. Comparison with the code

`spi_fields` saves X, `spi_loaded` works out the rest.

| Member | Class | How to get it |
|---|---|---|
| `SpiType.regs[0,1,4..8]` | X | the words |
| `regs[2,3]` | not state | SR and DR are never stored |
| `rx, rx_count` | X | `q`. `rx_head` is 0 after loading |
| `tx_request` | X | `sent_t` |
| `rx_request` | worked out | I02. Nothing changes `q` or RXDMAEN after it was told |
| `bus` | X | spi-bus.md |
| `base, irq, resources, context` | P | |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N2 | `spi_write_value` empties `q` with SPE = 0. #316 | V04. RM0410 35.5.9 | F08: 0 | no |
| N3 | `transmit` drops what comes before SPE. #316 | W02, V05. RM0410 35.5.9: TXDMAEN is set before SPE | F09: the DMA ends, but nothing was sent | yes: `ahead` |
| N4 | LSBFIRST is ignored. #283 | W03. RM0410 35.5.6 | F05 | no |
| N5 | The unused bits of a frame are kept. #316 | W03. RM0410 35.9.4 | F06 | no |
| N6 | DS < 3 can be read back. #316 | V03. RM0410 35.9.2 | F07 | no |
| N7 | A full `q` drops bytes without a sign. #283 | W04, R01, R02. RM0410 35.5.11, ADV-SPI-B006 | F11, F12: half a frame, no OVR | yes: `OVR, seen` |
| N8 | There is no interrupt. #283 | I01. RM0410 35.6, ADV-SPI-B007 | F13: a driver with interrupts waits for ever | no |
| N16 | LDMA_TX and LDMA_RX do nothing. #316 | not in F: RM0410 35.5.9 | an odd number of bytes with packing sends one too many | yes: which item is the last |
| N17 | `update_requests` works out both requests before it tells the first. #316 | I03. RM0410 35.5.9, ADV-SPI-B008 | F14: the request for sending stays high | no. `sent_t` is then not needed |
| N18 | 14 and 18 can be written. #316 | V01. RM0410 35.9.6 and 35.9.7 | F16 | no |

### Open

These are to be decided in #316.

| | Lines | Question and choice |
|---|---|---|
| O2 | W02 | How much fits before SPE, and what happens to the rest. F: four bytes, the rest is lost. It is the same for the CPU and the DMA |
| O3 | W01–W03, R02 | A frame that does not fill its bytes reaches a chip with zeros above. An access to DR at another offset, or too short for a frame, works as one at DR |
| O9 | Z02, G05 | A reset of the SPI alone does not tell the DMA. A chip select that changes within a frame would split it |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No time for a frame, so BSY is always 0. The clock settings are only stored | ADV-SPI-B003, B004 |
| L2 | No slave, single direction, TI mode, I2S, CRC, NSS or mode fault. MSTR is only stored | board rules, Out of scope |
| L3 | Reserved bits keep what is written | stated only here |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| F7 and H7 | one document | two. Only the bus is the same, and the test of a part has one X |
| `sent_t` | work it out | save it. With N17 it can differ (S05), and the DMA would not be told the next change |
