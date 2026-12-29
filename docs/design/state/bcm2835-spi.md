# SPI controller 0 of the BCM2835

Code: `src/models/bcm2835_spi.c`, and `src/models/spi_bus.c`, whose specification is [spi-bus.md](spi-bus.md). Manual: Broadcom "BCM2711 ARM
Peripherals", chapter 9. Tests: `tests/state/bcm2835_spi.c`, `tests/test_bcm2835_spi.c`.

Two FIFOs of 64 bytes, and a byte that is exchanged as soon as it can be. The chips are selected by GPIO lines, and their data goes by hand or
by two channels of the DMA.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x18 bytes |
| `chips` | the node's children, `cs-gpios` | the bus, see spi-bus.md |
| `dma` | `dmas` | the node has channels "tx" and "rx" |
| events | CPU, DMA, GPIO, runtime | read, write, a chip select, reset, tick |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `cs` | bits in 0x03E03FCF | CS without the CLEAR bits and the flags. TA 7, DMAEN 8, INTD 9, INTR 10 are used |
| `clk`, `dlen`, `ltoh`, `dc` | u16, u16, u4, u32 | as written |
| `t`, `r` | 0..64 bytes each | the FIFOs, the oldest byte first |
| `lt`, `lr` | u16 | with DMA: bytes still to be written to `t`, still to be read from `r` |
| `irq`, `at`, `ar` | bits | the interrupt and both requests to the DMA, as told last |
| `told` | bit | the note about DMA without `dmas` was made. It stays over a reset |
| `bus` | | see spi-bus.md |

### Conditions

After each access:

| | |
|---|---|
| C01 | TA = 1 : `t` is empty or `r` is full |
| C02 | `irq` is as I01 says |
| C03 | `at` and `ar` are as R03 and R02 say |
| C04 | `lt` and `lr` are not above `dlen` |
| C05 | only the bits above in `cs` |

### What F needs in addition

The chips keep their own state. The DMA can access the FIFO within a request.

## 3. F

`D` is the offset, `z` the size, `w` the value. `on` = `dma` and DMAEN. *Go*: E01, I01, R01 to R03, in this order.

```text
Z01  reset : cs := 0x1000, ltoh := 1, dc := 0x30201020, clk, dlen, lt, lr := 0, t, r := empty. No chip is selected. Go
A01  z is not 4, D outside or not a multiple of 4 : return -1
Q01  read CLK, DLEN, LTOH, DC : as kept
Q02  read CS : cs, DONE = TA and t is empty, RXD = r is not empty, TXD = t is not full, RXR = TA and r has 48 bytes or more, RXF = r is full
Q03  read FIFO, not on : the oldest byte of r, taken out, or 0 without one. Go
Q04  read FIFO, on : up to 4 bytes of r, the oldest in bits 7:0. lr is less by as many, not below 0. Go
W01  write CS : after W02 and W03, cs := its bits. Go
W02  CLEAR 4 : t := empty
W03  CLEAR 5 : lr is less by the bytes in r, not below 0. r := empty
W04  DMAEN = 1 and not dma : a note, once
W05  write FIFO, not on : t takes bits 7:0, or they are lost if t is full. Go
W06  write FIFO, on : t takes min(4, lt) bytes, from bits 7:0 on. What finds no room is lost. lt is less by all of them. Go
W07  write CLK, DLEN, LTOH, DC : its bits are kept. DLEN also gives lt and lr, and then go
E01  TA = 1, t not empty, r not full : -> the oldest byte of t to the selected chip. r takes its answer, 0xFF without a chip. Again
I01  irq := INTD and DONE, or INTR and RXR. -> the line if it changed
R01  not dma : no requests
R02  ar := on, TA, r not empty, and r has 4 bytes or at least lr. -> "rx" if it changed
R03  then at := on, TA, lt is not 0, and t has room for 4 bytes. -> "tx" if it changed
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, sizes, places outside | the values of Z01, -1, the chip is deselected |
| F02 | all bits into each register | those that are there |
| F03 | bytes with one chip, the other one, and nobody | the answers in order, then 0xFF |
| F04 | written before TA, TA off on the way, CLEAR | they wait, and are gone |
| F05 | INTD | on with DONE, off without TA and at a reset |
| F06 | 64 received, 65 more | they wait, the last one is lost, each byte read lets one go. INTR at 48 |
| F07 | a DMA with 10 bytes | three words each way |
| F08 | each request | on and off as R02 and R03 say, a last word of 2 bytes |
| F09 | DMAEN without `dmas` | one note, and single bytes |
| F10 | a DMA that reads late | "tx" ends while there is no room for a word |

### Goes on the same

Each script and the random runs, restored after each step and at these moments:

| | |
|---|---|
| S01 | bytes wait, as nothing more can be received |
| S02 | bytes in both FIFOs, TA off |
| S03 | chip 1 is selected, some bytes received |
| S04, S05 | with a request of "tx" only, with "rx" in the middle of a transfer |
| S06, S07 | with the interrupt, after the note |
| S08 | more bytes in the FIFO than the DMA wants |

### Nothing too much, and broken values

Without any one of the values of X, some run goes on differently, but for those of the bus that spi-bus.md names. 2000 states with broken values do
no harm.

## 5. Comparison with the code

`Bcm2835Spi`: X `irq_level`, `cs`, `clk`, `dlen`, `ltoh`, `dc`, `tx` and `rx` (count and bytes), `told_dma`, `tx_left`, `rx_left`, `tx_request`,
`rx_request`, `bus`. The heads of the FIFOs start at 0 again.

### Existing bugs

None found.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | W06 | The manual does not say whether a byte that finds no room counts for DLEN. F: yes. A DMA that follows the request never does this |

### Simplifications

No time: CLK, LTOH and DC are only kept. The controller's own chip selects (CS, CSPOL, ADCS), CPHA, CPOL, LEN and REN are kept without effect.
With DMAEN = 1 and TA = 0 the first word is data here. The chip takes DLEN and the low bits of CS from it.

## 6. Decisions

`irq`, `at` and `ar` follow from the rest. They are saved as they are what others were told, and are compared.
