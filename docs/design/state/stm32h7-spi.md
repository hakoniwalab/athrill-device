# STM32H7 SPI

Code: `src/models/stm32h7_spi.c`. The chips and their selects are in [spi-bus.md](spi-bus.md), the F7 in [stm32-spi.md](stm32-spi.md).
Manual: RM0433, 50. Board rules: `docs/spec/model-spi-controller.md`, ADV-SPI-B001 to B011.
Tests: `tests/state/stm32h7_spi.c`, `tests/test_stm32_spi_state.c`, `tests/test_h7_spi_frames.c` and `tests/test_h7_spi_eot.c`.

The part is a master with both directions. **A frame takes no time** (B002 to B004): its answer is there when the write to TXDR ends. What
remains between two accesses is the count of a transfer.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | one window of 0x400 bytes, one of the six SPIs |
| `N` | `targets/stm32/config/stm32_spi_config.h` | the bytes of the receive FIFO: 16 for SPI1 to 3, 8 for SPI4 to 6 (RM0433, table 422) |
| `irq` | `interrupts` | one line |
| `bus` | children, `cs-gpios` | the chips. A GPIO selects each of them, never the SPI (B011) |
| events | CPU, DMA, GPIO | read, write, reset, a pin. **The DMA answers a request within the call that tells it**, with accesses of its own |
| replies | chips, CPU | one byte for each byte, whether the interrupt is being handled |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `c1, tsize, f1, f2, ier` | u32 | the words at 00, 04, 08, 0C and 10 |
| `poly, txcrc, rxcrc, udr, i2s` | u32 | the words at 40, 44, 48, 4C and 50 |
| `gap` | u32 each | the words at 1C, 24, 28, 2C, 34, 38 and 3C, which the manual does not have |
| `q` | 0..N bytes | what has been received and not read, the oldest first |
| `left` | 0..65535 | the frames left of the transfer, CTSIZE |
| `EOT, TXTF, SUSP` | bits | flags of SR |
| `sent_t` | bit | the level of the request for sending, as told last. It can differ from what I03 gives (N17) |
| `bus` | | X of spi-bus.md |

### Conditions

| | |
|---|---|
| C01 | CSUSP is 0. SPE = 0: CSTART and `left` are 0 |
| C02 | `left` is at most 65535. While it is not 0, EOT and TXTF are 0 (N15) |
| C03 | the request for receiving, as told last, is what I02 gives |
| C04 | the interrupt line, as told last, is what I01 gives |

### Worked out, never saved

```text
CR1   SPE, CSTART, CSUSP, IOLOCK = bits 0,9,10,16         CR2  TSIZE = bits 15:0
CFG1  DSIZE, FTHLV, RXDMAEN, TXDMAEN = bits 4:0,8:5,14,15  CFG2  LSBFRST = bit 23
n = DSIZE + 1, the bits of a frame      g = (n + 7) / 8, its bytes      p = FTHLV + 1, the frames of a packet
SR    RXP, TXP, DXP, EOT, TXTF, OVR, SUSP, TXC, RXPLVL, RXWNE, CTSIZE = bits 0,1,2,3,4,6,11,12,14:13,15,31:16
      RXP = length(q) / g >= p      TXP = N / g >= p      DXP = RXP and TXP
      TXC = EOT, or TSIZE = 0       CTSIZE = left         divisions round down
      RXWNE = length(q) >= 4        RXPLVL = 0 with RXWNE or g > 2, else length(q) / g
IER   each bit 0 to 10 enables the same bit of SR.  Bit 3 also enables SUSP and TXC
high = one of them is set
```

### What F needs in addition

| Name | Type | Meaning |
|---|---|---|
| `OVR` | bit | a frame was lost (N7) |

## 3. F

`d = A - base`, `j = d & ~3`, `s = 8 * (d & 3)`, `mask = ((1 << 8z) - 1) << s`, cut to 32 bits. `old` is the word before a write,
`v = (old & ~mask) | ((w << s) & mask)`.

Reset and accesses, RM0433 50.11:

```text
Z01  reset : f1 := 70007h, poly := 107h, the other words := 0;  q := empty;  left, all flags, sent_t := 0
Z02      every chip is released (spi-bus.md, G07).  Then I01, but the DMA is not told
M01  d outside 0..0x3FF, z not 1,2,4 or no place for the result : return -1;  stop here
M02  a read : M03, R01 to R03.  A write : M04, V01, V02.  Then M05
M03      -> end the batch, before the effect
M04  write TXDR : W01
M05  after the effect : I01, I02, I03
V01  write IFCR : each of EOT, TXTF, OVR, SUSP with its bit in w := 0
V02  write SR, RXDR, 44, 48 or past 50 : nothing.  Another word : word := v, after V03 to V05.  Then CR1 : V06 to V10
V03      SPE : only RXDMAEN and TXDMAEN of CFG1 change, and nothing in CFG2, 40 and 4C.  IOLOCK : nothing in CFG2
V04      CFG1 : DSIZE < 3 : DSIZE := 3.  SPI4 to 6 : bit 4 := 0
V05      IER : bits 1 and 2 can be set, but not cleared
V06      CR1 : IOLOCK stays as it was while SPE was 1, and is 0 when SPE goes to 0
V07      CR1, SPE = 0 : q := empty;  left, OVR, CSTART, CSUSP := 0;  stop here
V08      CR1, CSTART was 1 : it stays 1
V09      CR1, CSTART goes to 1 : left := TSIZE
V10      CR1, CSUSP : SUSP := 1;  left, CSTART, CSUSP := 0
R01  read SR : return SR
R02  read RXDR : take z bytes of q, the first is the low one.  0 for each that is missing.  z = 4 and g = 3 : three bytes
R03  read another word : return it >> s, 0 for IFCR, TXDR and past 50
```

A frame, RM0433 50.4.8, 50.4.11, 50.4.13 and 50.5.2, ADV-SPI-B001 to B003, B006:

```text
W01  write TXDR : SPE = 0 : nothing.  The low bytes of w count, whatever s is
W02      W03 for each g bytes of the z, the low ones first.  z = 4 and g = 3 : one frame.  Else, if z is no multiple of g : each byte alone
W03  frame(x) : the low n bits of x, turned round if LSBFRST.  Its bytes, the high one first : -> bus (spi-bus.md, G05)
             y := the answers in the same order, the low n bits, turned back
W04      OVR, or no room for y in q : OVR := 1;  y is lost
W05      else append y to q, its low byte first
E01  after W02, CSTART and left > 0 : left := left - max(1, z / g), at least 0
E02      left = 0 : EOT, TXTF := 1;  CSTART := 0;  bits 1 and 2 of IER := 0
```

What the others are told, RM0433 50.4.14 and 50.7, ADV-SPI-B007 and B008:

```text
I01  high changed : -> the interrupt line
I02  RXDMAEN and RXP changed : -> the request for receiving.  The DMA may make accesses within it
I03  then : TXDMAEN and CSTART and TXP is not sent_t : sent_t := it;  -> the request for sending, with accesses in the same way
```

So the request for sending rises with CSTART, and falls with the end of the count, with CSUSP and with SPE = 0.

**For today's code** (N1 to N18): W01 also sends without SPE. A frame has 8g bits, and 24 bits go as four bytes. V03 to V06 and V08 are left
out, and E02 leaves IER. W04 drops the bytes without room one by one, without OVR. V09 clears EOT and TXTF. RXP = `q` is not empty, TXP = 1,
and DXP, RXWNE and RXPLVL are 0. R02 fills with FF. 44 and 48 are written like the others. I03 takes TXDMAEN from before I02. In place of I01:
high = IER bit 3 and (EOT or SUSP or TXC), only after a write. While it is so, the line is told to be high when it was not so before, or when its
handler is not active. The line is never told to be low.

## 4. Test specifications

Two chips behind GPIO pins. Chip 0 answers `b xor A5h`, chip 1 `b xor 5Ah`. A DMA that writes up to so many items while it is asked and
reads whatever is there. In one mode a received item makes it clear RXDMAEN and TXDMAEN. SPI1 has 16 bytes, SPI4 has 8.
Compare the results, X, and everything that the chips, the CPU and the DMA are told, in order.

### 1. As F says

| Test | Lines | Stimulus | Expected |
|---|---|---|---|
| F01 | Z01, Z02, R03 | a frame, then a reset with the chip selected | the reset values, SR 1002h, the chip is released |
| F02 | M01–M03, V02, R03 | a word, then bytes and a halfword in it, over its end. Wrong sizes and places. Write SR, RXDR and past 50 | the bytes at their places. −1, nothing changed |
| F03 | W01, W03, W05, R01, R02 | TXDR without SPE, with SPE to nobody, to chip 0 | nothing, FFh, two frames. RXPLVL 3. 0 from the empty RXDR |
| F04 | M04, E01, E02, W02 | TSIZE 2, 16 bits, one word | AB CD 12 34. EOT, TXTF and TXC, CSTART is 0 |
| F05 | W03 | 32 bits, without and with LSBFRST, 16 bits with it | the high byte first, or the bits turned round |
| F06 | W02, W03, R02 | 4, 12 and 24 bits with the other bits set | the unused bits are 0. 24 bits are one frame of three bytes |
| F07 | V04 | DSIZE 0, 31 and 17 on SPI4, 1 and 31 on SPI1 | 3, 15, 3, then 3, 31 |
| F08 | V01, V08, V09, E02 | TSIZE 3. Write CSTART = 0 in the middle. A new start without IFCR. Four bytes in one access | it goes on. EOT and TXTF stay until IFCR. The count ends at 0 |
| F09 | V07, V10, V01 | CSUSP in a transfer, CSUSP with CSTART, SPE = 0, CSTART without SPE | SUSP, `left` 0. The byte stays until SPE = 0, SUSP also after it |
| F10 | E01, E02 | frames before CSTART, and after the count | they are sent and not counted |
| F11 | W04, V01, V07 | SPI4, nine bytes. Read, a byte, read, clear OVR, a byte | OVR and what came with it is lost. IFCR or SPE = 0 clears it |
| F12 | R01, I02 | packets of two bytes with RXDMAEN and the interrupt for DXP | RXP, DXP and the request with the second byte. RXPLVL shows the first |
| F13 | R01, V05 | SPI4 with packets of five and of four frames of 16 bits | TXP only when a packet fits |
| F14 | V05, E02, I01 | clear bits 1 and 2 of IER in a transfer | they stay until its end |
| F15 | I01, Z02 | EOTIE with and without the handler active, TSIZE 0 and 2, SUSP, a reset | the line is told once each time that it changes |
| F16 | I02, I03, V09, V10 | both requests, TSIZE 3, five items. CSTART, the end, a new start, CSUSP, SPE = 0 | no item before CSTART and none after the third. The request falls each time |
| F17 | I02, I03 | a received item clears both enables | the request for sending is not left high |
| F18 | V03, V06 | IOLOCK, then SPE, and writes to CFG1, CFG2, 40 and 4C | only the two DMA bits of CFG1 change. SPE going to 0 clears IOLOCK |
| F19 | V02 | write 44, 48, 4C, 50, 1C, 3C | 44 and 48 stay 0 |
| F20 | V01, W01, W02, R02 | IFCR, SR, TXDR and RXDR at other offsets, a byte with frames of 16 bits | as at offset 0. The byte goes alone |

### 2. Goes on the same

Put X into a fresh part at any moment. Nobody is told anything while X is put back. These moments have to come up in the random runs:

| Moment | |
|---|---|
| S01 | `q` is full |
| S02 | in the middle of a count |
| S03 | TXTF without EOT |
| S04 | EOT without TXTF |
| S05 | SUSP and bytes in `q` |
| S06 | `sent_t` is not what I03 gives |
| S07 | the interrupt is high and its handler is active |
| S08 | both requests are high |
| S09 | EOT with SPE = 0 |
| S10 | a transfer without an end, TSIZE = 0 |

### 3. Nothing too much

Each value of X is left out, one at a time, and each word on its own.

### 4. Survives broken values

More than N bytes in `q` are refused. `left` is not: a larger number only makes the transfer longer.

## 5. Comparison with the code

`spi_fields` saves X, `spi_loaded` works out the rest.

| Member | Class | How to get it |
|---|---|---|
| `H7SpiType.regs` | X | the words, without the four below |
| `regs[5,6,8,12]` | not state | SR, IFCR, TXDR and RXDR are never stored |
| `rx, count` | X | `q`. `head` is 0 after loading |
| `remaining, eot, txtf, susp` | X | `left, EOT, TXTF, SUSP` |
| `tx_request` | X | `sent_t` |
| `rx_request` | worked out | I02. Nothing changes `q` or RXDMAEN after it was told |
| `irq_level` | worked out | `high` of today's code. Only a write changes it |
| `bus` | X | spi-bus.md |
| `base, fifo_bytes, irq, resources, context` | P | |

### Existing bugs

| | Code | F and source | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `spi_write_value` sends without SPE. #316 | W01. ADV-SPI-B001, RM0433 50.11.1 | F03: a chip gets a byte too early | no |
| N5 | The unused bits are kept, and 24 bits go as four bytes. #316 | W02, W03. RM0433 50.4.13 | F06 | no |
| N6 | A DSIZE that the chip does not have is used. #316 | V04. RM0433 50.4.8 and 50.11.3 | F07 | no |
| N7 | A full `q` drops bytes without a sign. #283 | W04. RM0433 50.5.2, ADV-SPI-B006 | F11: no OVR | yes: `OVR` |
| N8 | Only bit 3 of IER does something. #283 | I01. RM0433 50.7, ADV-SPI-B007 | F12, F14: a driver with other interrupts waits for ever | no |
| N9 | The interrupt line never goes low. #316 | I01. ADV-SPI-B007 | F15: a target that holds the level enters the handler for ever | no |
| N10 | FTHLV is ignored. #283 | RXP, TXP. RM0433 50.4.11, ADV-SPI-B009 | F12, F13: a DMA can take half a packet | no |
| N11 | DXP, RXWNE and RXPLVL are 0. #316 | SR. RM0433 50.11.6 | F03, F12: a driver can miss the last bytes | no |
| N12 | An empty RXDR gives FF. #316 | R02. RM0433 50.4.11 and 50.4.13 | F03 | no |
| N13 | CFG1, CFG2, 40 and 4C change with SPE, IOLOCK does nothing. #316 | V03, V06. RM0433 50.11.1, 50.11.3 and 50.11.4 | F18 | no |
| N14 | CSTART can be cleared, bits 1 and 2 of IER too, and they stay after the count. #316 | V05, V08, E02. RM0433 50.11.1 and 50.11.5 | F08, F14: the count stops | no |
| N15 | A new start clears EOT and TXTF. #316 | V09. RM0433 50.11.6 and 50.11.7 | F08 | no |
| N17 | `update_requests` takes CFG1 before it tells the request for receiving. #316 | I03. ADV-SPI-B008 | F17: the request for sending stays high | no. `sent_t` is then not needed |
| N18 | 44 and 48 can be written. #316 | V02. RM0433 50.11.11 and 50.11.12 | F19 | no |

ADV-SPI-B010 says that the count is not kept and that EOT is always set. F and the code follow the manual. #316 has the correction.

### Open

These are to be decided in #316.

| | Lines | Question and choice |
|---|---|---|
| O1 | W01, E01 | Frames without CSTART and past TSIZE are sent, as ADV-SPI-B002 and B010 say. RM0433 50.4.11 and 50.11.1 let them wait |
| O3 | V01, W01–W03, R02 | A frame that does not fill its bytes reaches a chip with zeros above. IFCR, TXDR and RXDR work the same at each offset. An access too short for a frame, which the manual forbids, sends its bytes |
| O4 | R01 | RM0433 50.4.13 says that RXP is not set when EOT is. F: only the bytes in `q` count. TXP stays after TXTF |
| O5 | V02, V03 | What a write to a locked word does: nothing. TSIZE can be written with SPE, and counts from the next start |
| O6 | I02 | The last bytes of a transfer, when they are less than a packet, raise no request for receiving. RM0433 50.4.14 has one for them |
| O7 | V07, V10 | CTSIZE is 0 after CSUSP and SPE = 0. CSUSP also sets SUSP without a transfer |
| O8 | TXC, I01 | With TSIZE = 0 there is no EOT, but TXC, which EOTIE enables too |
| O9 | Z02, G05 | A reset of the SPI alone does not tell the DMA. A chip select that changes within a frame would split it |
| O10 | P | A CPU without `irq_is_active` can be connected. The second high would be a call of NULL |

### Simplifications

| | What | Source |
|---|---|---|
| L1 | No time for a frame. The clock settings are only stored | ADV-SPI-B003, B004 |
| L2 | No slave, single direction, TI mode, I2S, CRC, SS or mode fault, MASRX or TSER. MASTER is only stored | board rules, Out of scope |
| L3 | Reserved bits and the words of `gap` keep what is written | stated only here |

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| `gap` | leave it out | save it. A program can read it back |
| `irq_level` | save it | work it out. A read cannot change it today, and with N9 corrected it is what I01 gives |
