# DesignWare SPI master

Code: `src/models/dw_ssi.c` and [spi_bus.c](spi-bus.md). Tests: `tests/test_dw_ssi.c`,
`tests/state/dw_ssi.c` and the `dw-ssi` case of `tests/test_device_tree.c`.

Sources: Raspberry Pi pico-sdk `regs/ssi.h` (4.01, BSD-3-Clause), RP1 Peripherals 3.6
(4.02a) and Zephyr `spi_dw.c` (Apache-2.0).

The master has one data line in each direction. Each FIFO holds 32 frames. An exchange takes
no time. The GPIO lines select the chip and SER lets the controller send frames.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| window | `reg` | base and size, at least 0x100 bytes |
| line | `interrupts` | one level interrupt |
| bus | children and `cs-gpios` | the chip at each index, see [SPI bus](spi-bus.md) |
| DMA | `dmas` and `dma-names` | optional request lines named `tx` and `rx` |
| events | CPU, GPIO, runtime | read, write, chip select, reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| registers | bits in the masks below | values kept for readback and control |
| `flags` | bits 1, 2, 3 | TX overflow, RX underflow, RX overflow |
| `tx`, `rx` | 0 to 32 words each | live frames, oldest first |
| `irq_level` | bit | level last sent to the target |
| `tx_request`, `rx_request` | bits | levels last sent to the DMA |
| `warnings` | bits 0 to 6 | size, TMOD 2, TMOD 3, FRF, SPI_FRF, SRL, DMA in that order. These survive reset |
| `bus` | | selection and progress of each chip, see [SPI bus](spi-bus.md) |

| Offset | Register | Mask | Reset |
|---|---|---|---|
| 00 | CTRLR0 | 0x017FFFFF | 0 |
| 04 | CTRLR1 | 0xFFFF | 0 |
| 08 | SSIENR | 1 | 0 |
| 0C | MWCR | 7 | 0 |
| 10 | SER | 0xFFFF | 0 |
| 14 | BAUDR | 0xFFFF | 0 |
| 18, 1C | TXFTLR, RXFTLR | 31 | 0 |
| 2C | IMR | 0x3F | 0 |
| 4C | DMACR | 3 | 0 |
| 50, 54 | DMATDLR, DMARDLR | 0xFF | 0 |
| F0 | RX_SAMPLE_DLY | 0xFF | 0 |
| F4 | SPI_CTRLR0 | 0xFF07FB3F | 0x03000000 |
| F8 | TXD_DRIVE_EDGE | 0xFF | 0 |

CTRLR0 holds DFS in 3:0, FRF in 5:4, SCPH in 6, SCPOL in 7, TMOD in 9:8, SRL in 11,
DFS_32 in 20:16, SPI_FRF in 22:21 and SSTE in 24. Each bit of SER stands for a chip.

### Conditions

| | After each access |
|---|---|
| C01 | Only the bits above are present in the registers, flags and warnings |
| C02 | Without `dmas`, DMACR nonzero implies that the DMA warning was given |
| C03 | With SSIENR clear both FIFOs are empty |
| C04 | A nonempty TX FIFO waits for SER or BAUDR |
| C05 | The saved line agrees with ISR |
| C06 | The saved requests agree with R01 and R02, or are both low without `dmas` |

The chip keeps its own state. The bus supplies its answer for each byte.

## 3. F

D is the byte offset in the window, z the access size and w the low z bytes written,
extended with zeros to a word. DR accepts accesses from 0x60 through 0xEC inclusive.
Each access moves one frame. A valid access or reset ends with I01, then R01 and R02
when the node has `dmas`. A pin change follows the bus rules. A tick has no effect
and asks for no next event.

```text
Z01  reset : registers as above, flags := 0, tx and rx := empty. Deselect the chips. I01
A01  z outside 1, 2, 4, unaligned, outside the window or z below 4 outside DR : return -1
Q01  read DR with rx nonempty : take its oldest frame and return the low z bytes
Q02  read DR with rx empty : set flag 2 and return 0
Q03  read TXFLR 20 or RXFLR 24 : count of tx or rx. SR 28 : bits 1 to 4 for tx not full, tx empty, rx not empty, rx full
Q04  read RISR 34 : flags, bit 0 if enabled and tx count <= TXFTLR, bit 4 if rx count > RXFTLR. ISR 30 : RISR and IMR
Q05  read TXOICR 38, RXOICR 3C, RXUICR 40, MSTICR 44 or ICR 48 : clear bits 1, 3, 2, 5 or all flags respectively. Return 0
Q06  read IDR 58 or VERSION 5C : 0x51535049 or 0x3430322A
Q07  other reads : the kept value or 0
W01  write DR while disabled : discard w
W02  write DR while tx full : set flag 1, discard w
W03  other write to DR : append w to tx. E01
W04  write TXFTLR or RXFTLR with w >= 32 : ignore
W05  other write to a kept register : keep w and its mask. For SSIENR, SER, BAUDR or CTRLR0 try E01
W06  SSIENR becomes 0 : empty both FIFOs, keep flags
W07  DMACR becomes nonzero without dmas : warn once about DMA
E01  enabled, SER and BAUDR nonzero, tx nonempty : take its oldest frame. Try E02 to E05, then repeat E01
E02  size outside 8, 16, 24, 32, TMOD 2 or 3, or FRF, SPI_FRF or SRL nonzero : warn once for each used, drop frame
E03  TMOD 1 : exchange and discard the answer
E04  TMOD 0 and rx full : exchange, discard the answer and set flag 3
E05  TMOD 0 and room in rx : exchange and append the answer to rx
I01  irq_level := ISR nonzero. Tell the target if it changed
R01  rx_request := RDMAE and rx nonempty. Tell "rx" if it changed
R02  tx_request := TDMAE and SSIENR and tx count <= DMATDLR and tx count < 32
     In TMOD 0 with RDMAE, also require tx count + rx count < 32. Tell "tx" if it changed
```

RDMAE and TDMAE are bits 0 and 1 of DMACR. The DMA can access DR during a request.
The controller updates the FIFO counts and remembers each level before calling the DMA.
It calculates the TX request after the RX call returns, using the current counts.

Size is one plus DFS_32 when that field is nonzero, otherwise one plus DFS. Exchange the low
bits of the frame one byte at a time, most significant byte first. Assemble the answer in the
same order. An unselected bus gives 0xFF per byte. A warning sets its bit and prints one line
only on the first use. Writes to other offsets have no effect.

## 4. Test specifications

| | What | Expected |
|---|---|---|
| F01 | reset, invalid accesses, masks, thresholds and DMA | reset values, -1, retained bits, old thresholds and one warning |
| F02 | waiting for SER and BAUDR, two chips, four frame sizes and TMOD 1 | byte order, answers, discarded reply and all ones without a chip |
| F03 | change thresholds and masks, disable, read empty | level changes, empty queues and separate underflow clear |
| F04 | unsupported settings together and separately | one warning per setting, no exchange, then a normal transfer |
| F05 | 33 writes with SER zero, then release and send one more | both overflows, underflow, individual clears, all 32 answers in order |
| F06 | DMA with a waiting frame, then immediate moves in both directions | threshold changes, one reply below DMARDLR, requests cleared on reset |

The unit tests check byte and halfword DR accesses with 32-bit frames, invalid sizes
and alignment, and the TX limit with frames in both FIFOs. A DMA moving 100 bytes
within the calls checks each reply. The [RP1 runtime test](rp1.md) uses two DMA channels
and resumes with a full TX FIFO.

The runtime test selects the MCP3204 through a GPIO. Each of the four channels gets one
three-byte transfer. The third answer raises the interrupt and the first read lowers it.
The returned codes are 0x123, 0x456, 0x789 and 0xABC.

### Goes on the same

Restore after each script event and during random runs, including these moments.

| | Moment |
|---|---|
| S01 | frames waiting for SER |
| S02 | RX entries |
| S03 | conversation with the selected chip |
| S04, S05, S06 | TX overflow, RX underflow, RX overflow |
| S07 | interrupt high |
| S08 | all warnings given |
| S09 | both DMA requests high |

Omit each controller value in turn, including each FIFO entry. The restore must be refused
or a run must differ. The common bus has the exceptions listed in [SPI bus](spi-bus.md).
The broken-value test tries 2000 damaged states for refusal or safe continuation.

## 5. Comparison with the code

`DwSsi` saves the lower-case names of the kept registers, `flags`, `irq_level`, `warnings`,
`tx_request`, `rx_request`,
the counts and live entries of `tx` and `rx`, and the bus. The heads start at zero on load.
Create and connect supply the window, node, target, line and DMA connections. Loading makes no edge, callback
or bus operation.

### Simplifications

BUSY stays zero. SCPH, SCPOL, SSTE, CTRLR1, MWCR, DMARDLR and the three registers
from 0xF0 are kept for readback. There is no master
collision to set bit 5.

## 6. Decisions

The following are assumptions.

- Each FIFO holds 32 frames. Threshold writes of 32 or more leave the old value in place.
- DMA moves 8-bit frames with one byte per access. RX requests cover even a single frame
  below DMARDLR so the last bytes reach memory.
- With both requests enabled in TMOD 0, the combined limit reserves space for every answer.
  An instantaneous TX channel can otherwise fill RX before that channel gets its turn.
- BAUDR zero stops the clock. Any nonzero SER lets it run. The GPIO lines choose the chip.
- A disabled controller ignores DR writes. Disabling empties both FIFOs and keeps the latched bits.
- DFS_32 takes precedence when nonzero, with DFS used otherwise. A waiting word keeps all 32
  bits until exchange, when the current format determines which bits go on the wire.
- IDR uses the RP2040 value 0x51535049. VERSION is 0x3430322A, the string "402*" for 4.02a.
