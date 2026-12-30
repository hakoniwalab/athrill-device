# DMA controller (GDMA) of the ESP32-C3 and the ESP32-S3

Code: `src/models/esp32_gdma.c`. Manuals: "ESP32-C3 Technical Reference Manual" 1.4, chapter 2, and "ESP32-S3 Technical Reference Manual" 1.8,
chapter 3 (TRM); offsets, writable bits and reset values: Espressif's `esp32c3.svd` and `esp32s3.svd`.
Tests: `tests/state/esp32_gdma.c`, `tests/test_esp32_gdma.c`.

Pairs of channels, one out of memory and one into memory, that follow lists of descriptors. A peripheral gives the time: it asks for its bytes when it
has sent them, and gives those that it received. Only a copy from memory to memory has a time of its own.

## 1. Parameters P

| Name | From | ESP32-C3 | ESP32-S3 |
|---|---|---|---|
| chip | `compatible` | `espressif,esp32c3-gdma` | `espressif,esp32s3-gdma` |
| `N` pairs | chip | 3 | 5 |
| `base` | `reg` | a window of 0x400 bytes or more | 0x410 bytes or more |
| `irq?[]` | `interrupts` | one line a pair | the `N` lines into memory, then the `N` out of memory |
| events' bits | chip | table B | table B |
| places for data | chip | 0x3FC80000 to 0x3FCDFFFF | 0x3FC88000 to 0x3FCFFFFF, 0x3C000000 to 0x3DFFFFFF |
| `ahb` | `athrill,clock-frequencies` | 80000000 | 80000000 |
| `rate` | the target | clocks in a second | |

`#dma-cells = <1>`: the peripheral's number of TRM table 2.4-1 and 3.4-1. A stream with a different cell count or a reserved or invalid number returns -1.
A node without `interrupts` has no lines; else all of them are there.

Table B, the bits of the interrupt registers. The ESP32-C3 has one group of registers for a pair, the ESP32-S3 one for each direction.

| Event | ESP32-C3 | ESP32-S3 |
|---|---|---|
| in: DONE, SUC_EOF, DSCR_ERR, DSCR_EMPTY | 0, 1, 5, 7 | in 0, 1, 3, 4 |
| out: DONE, EOF, DSCR_ERR, TOTAL_EOF | 3, 4, 6, 8 | out 0, 1, 2, 3 |
| never here: errors of UHCI, full and empty FIFOs | 2, 9 to 12 | in 2, 5 to 9; out 4 to 7 |

`n` is a pair, `d` a direction, in or out; `c` the channel (d, n).

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `kept[]` | u32 | every register that the SVD has as writable, with its bits and reset value, but for the interrupts of table B, the bits 23:21 (in) and 22:20 (out) of LINK that start something, and POP and PUSH. On the S3 the external memory rejection enable is kept, with no rejection event here |
| `raw[g]`, `ena[g]` | bits of table B and those that never come | for each group g of interrupt registers |
| `runs[c]` | bit | the channel is at the descriptor `desc` |
| `desc[c]` | u32 | the descriptor at which it is, or, standing, the last one that it finished. 0: none |
| `pos[c]` | u12 | bytes of this descriptor's buffer that are over. 0 while it stands |
| `bf0[c]`, `bf1[c]`, `next[c]` | u32 | DSCR_BF0, DSCR_BF1, DSCR: the descriptor taken last, the one before, the one after |
| `eof[c]`, `bfr[n]` | u32 | SUC_EOF_DES_ADDR or OUT_EOF_DES_ADDR; OUT_EOF_BFR_DES_ADDR |
| `due[n]` | u64 | a copy from memory to memory: the clock at which its descriptor is over, 0 without one |
| `irq[g]` | bit | the line, as told last |

A descriptor's three words are in the machine's memory and not state here:
word 0 = 31 owner, 30 eof, 23:12 length, 11:0 size; word 1 = the buffer; word 2 = the next descriptor or 0.

### Conditions

| | |
|---|---|
| C01 | each value has only its bits |
| C02 | `irq[g]` = (`raw[g] & ena[g]` <> 0) |
| C03 | `runs[c]` : `desc[c]` <> 0. Not `runs[c]` : `pos[c]` = 0 |
| C04 | `due[n]` > 0 just when MEM_TRANS_EN of n and both of its channels run |

## 3. F

```text
Z01  reset : kept as the SVD has it, all else 0 -> the lines that were high
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
A02  before a read and a write : T01
Q01  read a register that is kept : its value, LINK with PARK (in 24, out 23) = not runs. RAW, ENA, ST = raw & ena
Q02  read DSCR, DSCR_BF0, DSCR_BF1, the EOF addresses : as in X. STATE : desc 17:0. Status of a FIFO : its reset value. Other places : 0
W01  write a register that is kept : its bits.  ENA : its bits.  CLR and RAW : raw := raw without the bits of v.  Then I01
W02  write CONF0 with RST : runs, desc, pos := 0
W03  write LINK, in this order : STOP : runs, pos := 0, desc := 0.  START : L01(0x3FC00000 + ADDR).
     RESTART while not runs and desc <> 0 : w := word 2 of desc; next := w; w <> 0 : L01(w). If word 2 cannot be read : X01
W04  after W02, W03 and a write of CONF0 : for the pair : if both run and MEM_TRANS_EN : M01(t) only if due = 0. Else due := 0
L01  the channel c takes the descriptor at a, written L01(a) : bf1 := bf0. bf0 := a. runs := 1, desc := a, pos := 0. next := word 2. It fails, X01, when
     its words cannot be read (then next := 0), or CHECK_OWNER and not owner, or its buffer is not in the places for data
X01  a wrong descriptor : raw DSCR_ERR := 1. runs, desc, pos := 0. A failed read of word 2 or write of word 0 also ends the channel here
P01  the peripheral p wants up to k bytes out of memory : c := the lowest out channel that runs, has PERI_OUT_SEL = p, and whose pair has not MEM_TRANS_EN.
     None : return 0. Else until k bytes are there or c stands :
          the bytes from buffer + pos, as many as are wanted and as length - pos allows; pos goes on. They cannot be read : X01
          pos > length : X01 before moving bytes. pos = length : D01
     return how many
D01  the descriptor of an out channel is over : raw DONE := 1. eof : raw EOF := 1, bfr := eof[c], eof[c] := desc.
     OUT_AUTO_WRBACK and not LOOP_TEST : its owner := 0 in memory. next := word 2.
     next = 0 : runs, pos := 0, and with eof raw TOTAL_EOF := 1.  Else L01(next)
P02  the peripheral p gives k bytes, the last ones of a transfer or not : c as in P01 among the in channels.  None : return 0. Else until all are taken or c stands :
          the bytes to buffer + pos, as many as there are and as size - pos allows; pos goes on. They cannot be written : X01
          pos > size : X01 before moving bytes. pos = size, or none are left and they are the last ones : E01
     bytes left as c stands : raw DSCR_EMPTY := 1.  Return how many it took
E01  the descriptor of an in channel is over : word 0 := size, length := pos, eof := (none are left and they are the last ones), owner := LOOP_TEST ? as it was : 0.
     raw DONE := 1. With eof : raw SUC_EOF := 1, eof[c] := desc.  next := word 2.  next = 0 : runs, pos := 0. Else L01(next)
M01  the copy of the descriptor at which the out channel is begins at s, written M01(s) : due := s + ceil(max(length, 4) * rate / (4 * ahb)),
     at most 2^64 - 1. If the descriptor cannot be read : X01 on out, due := 0
T01  for the lowest due, the lowest n first, up to t : s := due. The rest of the out descriptor's bytes as in P01, to the in channel of the pair as in P02, the last
     ones if the descriptor has eof. Then both run : M01(s). Else due := 0. At the last representable clock, leave a new deadline at that clock for the next call
G01  a list whose descriptors have no bytes : after 4096 consecutive empty descriptors of one channel in one P01, P02 or T01, if it still runs : X01
I01  irq := (raw & ena <> 0) for each group -> the lines that changed; in a write -> the end of the batch
T02  the next tick : the lowest due, or none
```

P01, P02 and T01 end with I01. Words and bytes are read when they are needed: a program must not change a descriptor under way but for word 2.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside, all bits into each register, both chips | X |
| F02 | out: one descriptor in one piece, in three; three descriptors in one piece; more than there is | the bytes, DONE, EOF, TOTAL_EOF at the right ones |
| F03 | in: exactly full; shorter, the last ones; over two descriptors; more than there is room | word 0 of each, SUC_EOF, DSCR_EMPTY |
| F04 | RESTART while it runs, after its end, with word 2 still 0 | goes on; goes on; nothing |
| F05 | wrong owner, wrong buffer, memory that is not there: at the first and at the second descriptor | X01 |
| F06 | OUT_AUTO_WRBACK, LOOP_TEST each way | the owner |
| F07 | two channels with the same peripheral, none, one that stands | the lowest; 0; 0 |
| F08 | memory to memory: two descriptors to one, one to two, no room | the bytes, the clocks, the events |
| F09 | STOP, RST, reset on the way | it stands |
| F10 | a ring of descriptors without bytes | X01, and an end |
| F11 | each interrupt switched on, cleared, on both chips | the right line |
| F12 | a tick that comes late over several descriptors | as on time |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: in the middle of a descriptor each way, standing after a list, a copy under way, an interrupt high.

## 5. Comparison with the code

X as in 2.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | P01 | Two channels with the same peripheral: the TRM forbids it. F: the lowest |
| O2 | D01 | DONE and EOF of an out channel come when the peripheral has sent the bytes. The chip fills its FIFO before |
| O3 | L01 | The upper bits of a descriptor's address. TRM: descriptors are in internal memory. F: 0x3FC |
| O4 | T01 | The time of a copy. F: a word a clock of the AHB |

### Simplifications

- The FIFOs, their status, POP and PUSH, bursts, priorities and weights are only kept.
- A peripheral that gives no bytes yet to the controller (`SHA`, `AES`, `ADC`, I2S, UHCI) does not reach it.
