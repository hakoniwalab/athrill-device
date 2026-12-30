# General SPI controllers of the ESP32-C3 and the ESP32-S3

Code: `src/models/esp32_spi.c`, and `src/models/spi_bus.c`, whose specification is [spi-bus.md](spi-bus.md). Manuals: "ESP32-C3 Technical
Reference Manual" 1.4, chapter 27, and "ESP32-S3 Technical Reference Manual" 1.8, chapter 30 (TRM); offsets, writable bits and reset values:
Espressif's `esp32c3.svd` and `esp32s3.svd`. Tests: `tests/state/esp32_spi.c`, `tests/test_esp32_spi.c`.

A master that sends a command, an address, waiting clocks and data as one transaction, from and to a buffer of 64 bytes. The flash controllers
SPI0 and SPI1 are other devices.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| chip | `compatible` | `espressif,esp32c3-spi` or `espressif,esp32s3-spi`: table K |
| `base` | `reg` | one aligned window of 0x100 bytes or more |
| `irq?` | `interrupts` | the line. A node without the property has none |
| `src[2]` | `athrill,clock-frequencies` | two positive frequencies, crystal and PLL in Hz, 40000000 and 80000000 on the chips |
| `rate` | the target | clocks in a second |
| `tx?`, `rx?` | `dmas`, `dma-names` | the DMA controller's streams named `tx` and `rx`, each optional and at most once, see [esp32-gdma.md](esp32-gdma.md) |
| `chips` | the node's children, `cs-gpios` | the bus, see spi-bus.md. The controller's own lines are 0 to 5. A GPIO entry takes precedence at its index. The shared master bus looks up indices 0 to 7 |

### Table K

The masks and reset values of the kept registers are in hexadecimal. The S3 column gives only differences from the C3.

| Offset | Register | C3 mask | C3 reset | S3 mask | S3 reset |
|---|---|---|---|---|---|
| 00 | CMD | 0003ffff | 0 | | |
| 04 | ADDR | ffffffff | 0 | | |
| 08 | CTRL | 063cc368 | 003c0000 | 07bdc7e8 | |
| 0c | CLOCK | 803fffff | 80003043 | | |
| 10 | USER | ff02b3e9 | 800000c0 | ff02f3f9 | |
| 14 | USER1 | ffff00ff | b8410007 | | |
| 18 | USER2 | f800ffff | 78000000 | | |
| 1c | MS_DLEN | 0003ffff | 0 | | |
| 20 | MISC | e0801fff | 3e | e18f1fff | |
| 24 | DIN_MODE | 000100ff | 0 | 0001ffff | |
| 28 | DIN_NUM | 000000ff | 0 | 0000ffff | |
| 2c | DOUT_MODE | 0000000f | 0 | 000001ff | |
| 30 | DMA_CONF | 183c0000 | 0 | | |
| e0 | SLAVE | 17c00f0f | 02800000 | | |
| e4 | SLAVE1 | ffffffff | 0 | | |
| e8 | CLK_GATE | 00000007 | 0 | | |
| f0 | DATE | 0fffffff | 02007220 | | 02101190 |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `kept[]` | u32 | every register that the SVD has as writable, with its bits and reset value, but for W0 to W15, the interrupts and the bits that start something |
| `raw`, `ena` | bits 0x1FFFFF | interrupts |
| `w[64]` | bytes | W0 to W15, bits 7:0 of W0 first |
| `due` | u64 | the clock at which the transaction ends, 0 without one |
| `held` | bit | a transaction waits for the module's clock |
| `irq` | bit | the interrupt level, also worked out without a line |
| `bus` | | see spi-bus.md |

### Worked out

```text
clock     = CLK_GATE 0 and 1                              the registers' clock is always there
f         = src[CLK_GATE 2] / (CLK_EQU_SYSCLK ? 1 : (CLKCNT_N + 1) (CLKDIV_PRE + 1))    keep the fraction
bits      = DATA_BITLEN + 1                               of MS_DLEN
lanes(p)  = OPI_MODE : 8 for all, else QPI_MODE : 4 for all. Else the first of OCT : 8, QUAD : 4, DUAL : 2 for p, else 1
            p is FCMD, FADDR, FWRITE or FREAD. OCT and OPI_MODE are on the ESP32-S3 only
length    = in SPI clocks : CS_SETUP ? CS_SETUP_TIME + 1 : 0, + CS_HOLD ? CS_HOLD_TIME + 1 : 0, + 1
            + USR_COMMAND : (COMMAND_BITLEN + 1) / lanes, + USR_ADDR : (ADDR_BITLEN + 1) / lanes, + USR_DUMMY : DUMMY_CYCLELEN + 1
            + data : DOUTDIN and (USR_MOSI or USR_MISO) : bits. Else USR_MOSI : bits / lanes, + USR_MISO : bits / lanes.       each division up
clocks    = ceil(length * rate / f)
cs        = the levels of the lines 0 to 5 : 0 for a line whose CSn_DIS is 0 and (due > 0 or CS_KEEP_ACTIVE). Else 1
order(b)  = b with its bits turned round when WR_BIT_ORDER (sent) or RD_BIT_ORDER (received) is not 0, else b
```

### Conditions

| | |
|---|---|
| C01 | each value has only its bits |
| C02 | `irq` = (`raw & ena` <> 0) |
| C03 | not both `held` and `due` > 0 |
| C04 | the bus has the levels `cs` on the controller lines. GPIO chips follow G02 and G07 |

## 3. F

```text
Z01  reset : as the SVD has it, all else 0. bus : G07. irq := 0 -> the line if it was high
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
A02  before a read and a write : T01
Q01  read a register that is kept, W0 + 4n at 0x98, INT_RAW 0x3C, INT_ENA 0x34 : its value. INT_ST 0x40 : raw & ena
Q02  read CMD : kept, USR 24 = held or due > 0, UPDATE 23 = 0.  Other places, and bits that only start something : 0
W01  write a register that is kept, or Wn : its bits. INT_ENA : its bits. INT_CLR 0x38 : raw := raw without the bits of v. ESP32-C3 INT_RAW : raw := v & 0x1FFFFF, as ESP-IDF's driver clears TRANS_DONE. ESP32-S3 INT_SET 0x44 : raw := raw or (v & 0x1FFFFF). Other writes have no effect
W02  write SLAVE with SOFT_RESET : a transaction is given up : held, due := 0
W03  write CMD with USR while not held and due = 0 : with SLAVE MODE = 1 a message once, nothing else. Else B01
W04  write CLK_GATE while held and clock : held := 0, B02
W05  after each write : the levels cs -> bus G01. Then I01
B01  without clock held := 1. Else B02
B02  due := min(t + clocks, UINT64_MAX). The levels cs with the transaction running -> bus G01
T01  0 < due <= t : the bytes, all at due :
     USR_COMMAND : COMMAND_VALUE 7:0, then 15:8, as many as COMMAND_BITLEN + 1 bits need
     USR_ADDR : ADDR 31:24, 23:16, 15:8, 7:0, as many as ADDR_BITLEN + 1 bits need
     USR_DUMMY : (DUMMY_CYCLELEN + 1) lanes / 8 bytes of 0, rounded up, with FREAD lanes for USR_MISO, FWRITE lanes otherwise
     n := bits / 8, rounded down. DOUTDIN and (USR_MOSI or USR_MISO) : for k < n : r := the bus's answer to order(sent(k)) ; with USR_MISO got(k) := order(r)
     else USR_MOSI : for k < n : order(sent(k)) -> the bus.  Then USR_MISO : for k < n : got(k) := order(the answer to 0)
     with DMA_TX_ENA of DMA_CONF sent(k) comes from the stream tx instead of w. A missing stream has no bytes. With fewer bytes : raw 1 := 1, the rest is its last byte, 0 without any
     with DMA_RX_ENA got(k) goes to the stream rx instead of w, byte n - 1 as the last one of a transfer. A missing stream takes no bytes. If it takes fewer : raw 0 := 1, the rest is lost
     due := 0. raw 12 := 1 (TRANS_DONE). The levels cs -> bus G01. I01
     sent(k)   = with USR_MOSI w[HIGHPART ? 32 + k mod 32 : k mod 64] as at due before any replies, else 0.   got(k) : w[MISO's HIGHPART ? 32 + k mod 32 : k mod 64]
I01  irq := (raw & ena <> 0) -> the line if present and changed; once at the end of a write that changed the line -> the end of the batch
T02  the next tick : due, or none
```

What is sent is what the registers hold at the end of the transaction. A program must not change them on the way.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside, all bits into each register, both chips | X |
| F02 | both directions at once, 1, 4 and 64 bytes, at 1, 10 and 40 MHz, rates 160 and 240 MHz | the bytes, TRANS_DONE at its clock |
| F03 | command, address of 24 bits, 8 waiting clocks, then 32 bytes in | the order on the wire, one frame |
| F04 | half duplex out and then in, in one transaction | the same |
| F05 | 2 and 4 lanes | the same bytes in less time |
| F06 | HIGHPART each way, 66 bytes | places that are used again |
| F07 | LSB first each way | turned round |
| F08 | lines 0 to 5, a `cs-gpios` chip, none | one frame; 0xFF |
| F09 | CS_KEEP_ACTIVE over two transactions, then off | one frame, and its end |
| F10 | USR while one runs; SOFT_RESET on the way; reset | nothing; no bytes; no bytes |
| F11 | the module's clock off at the start | begins with the clock |
| F13 | DMA each way and both: 3 bytes, 64, 4096 + 5; tx too short, empty, no stream; rx too short, too long | the bytes, raw 0 and 1, the last one |
| F12 | the interrupt, a late tick, and a read of CMD before it; a write of INT_RAW and INT_SET, both chips | the line; the same data |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: a transaction under way, one that is held, a frame that is kept open, the
interrupt high, a result that is not read.

## 5. Comparison with the code

X as in 2. The chip table, window, clocks, line and resource links are P. The bus saves its own state. The transfer uses
a temporary copy of the registers and two 64-byte arrays. A snapshot is taken between events.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | T01 | Command and address with a number of bits that is not a multiple of 8. F: whole bytes, keeping the high bits of the last byte and putting 0 in the rest, as the chips here know only bytes |
| O2 | T01 | Bits of the data beyond a whole byte are lost, as the TRM says |
| O3 | cs | MASTER_CS_POL. F: only kept, a line that selects is low |

### Simplifications

- SPI3 of the ESP32-S3 is the same model. The chip's SPI3 has the lines 0 to 2 only, no 8 lanes and no segmented transfers (TRM 30.9). A program that
  uses them on SPI3 is not stopped.

- Segmented transfers, a list of transactions with their registers in memory, give a message once and only the first part goes.
- Slave mode, the timing registers and the polarities are only kept. All bytes go at the end of the transaction.
