# I2C controller of the ESP32-C3 and the ESP32-S3

Code: `src/models/esp32_i2c.c`. Manuals: "ESP32-C3 Technical Reference Manual" 1.4, chapter 28, and "ESP32-S3 Technical Reference Manual" 1.8,
chapter 27 (TRM); offsets, writable bits and reset values: Espressif's `esp32c3.svd` and `esp32s3.svd`, which are the same for I2C.
Tests: `tests/state/esp32_i2c.c`, `tests/test_esp32_i2c.c`.

A master that works off a list of eight commands, with one RAM of 32 bytes for each direction. A byte takes its time on the wire.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x200 bytes or more |
| `irq?` | `interrupts` | the line. A node without the property has none |
| `src[2]` | `athrill,clock-frequencies` | crystal and fast oscillator in Hz, 40000000 and 17500000 on the chips |
| `rate` | the target | clocks in a second |
| `chips` | the node's children | at each 7-bit address nobody, or a chip that takes single bytes. One that takes only whole messages is nobody |
| events | CPU, runtime | read, write, reset, tick |

`compatible` is `espressif,esp32c3-i2c`, on the ESP32-S3 `espressif,esp32s3-i2c`, `espressif,esp32c3-i2c`.

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `kept[]` | u32 | table K |
| `cmd[8]` | bits 0x80003FFF | 31 done, 13:11 op code, 10 the ACK level to send, 9 the level expected, 8 check it, 7:0 number of bytes |
| `raw`, `ena` | bits 0x3FFFF | interrupts seen, and switched on |
| `tx[32]`, `rx[32]` | bytes | the two RAMs |
| `tx_r`, `rx_r` | 0 to 31 | the place that is read next |
| `tx_n`, `rx_n` | 0 to 32 | bytes in the FIFO |
| `resp` | bit | RESP_REC: the level of the last ACK received |
| `busy` | bit | between a START and its STOP |
| `state` | idle, run, nack | run: a step is under way. nack: the STOP after a missing ACK is |
| `at`, `moved` | 0 to 7, 0 to 255 | the command under way, and its bytes that are over. 0 while idle |
| `due` | u64 | the clock at which the step ends. 0 while idle or without a clock |
| `held` | bit | a step waits for the clock |
| `addr` | bit | the next byte written is an address |
| `chip` | address or nobody | who answered |
| `reading` | bit | what the chip was asked for |
| `irq` | bit | the line, as told last |

Table K, reset 0 where nothing is said:

| Register | Offset | Bits | Reset | | Register | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|---|
| SCL_LOW_PERIOD | 0x0 | 0x1FF | | | SCL_RSTART_SETUP | 0x44 | 0x1FF | 8 |
| CTR | 0x4 | 0x73DF | 0x20B | | SCL_STOP_HOLD | 0x48 | 0x1FF | 8 |
| TO | 0xC | 0x3F | 0x10 | | SCL_STOP_SETUP | 0x4C | 0x1FF | 8 |
| SLAVE_ADDR | 0x10 | 0x80007FFF | | | FILTER_CFG | 0x50 | 0x3FF | 0x300 |
| FIFO_CONF | 0x18 | 0x7FFF | 0x408B | | CLK_CONF | 0x54 | 0x3FFFFF | 0x200000 |
| SDA_HOLD | 0x30 | 0x1FF | | | SCL_ST_TIME_OUT | 0x78 | 0x1F | 0x10 |
| SDA_SAMPLE | 0x34 | 0x1FF | | | SCL_MAIN_ST_TIME_OUT | 0x7C | 0x1F | 0x10 |
| SCL_HIGH_PERIOD | 0x38 | 0xFFFF | | | SCL_SP_CONF | 0x80 | 0xFE | |
| SCL_START_HOLD | 0x40 | 0x1FF | 8 | | SCL_STRETCH_CONF | 0x84 | 0x37FF | |
| | | | | | DATE | 0xF8 | all | 0x20070201 |

### Worked out

```text
op(k)      = cmd[k] 13:11        6 RSTART, 1 WRITE, 3 READ, 2 STOP, 4 END
bit        = (SCL_LOW_PERIOD + 1) + (SCL_HIGH_PERIOD 15:9 + 1) + (SCL_HIGH_PERIOD 8:0 + 1)             in SCLK
length     = state = nack : (SCL_STOP_SETUP + 1) + (SCL_STOP_HOLD + 1)
             RSTART : (SCL_RSTART_SETUP + 1) + (SCL_START_HOLD + 1).   WRITE, READ : 9 bit.   STOP : as nack.   END : SCL_LOW_PERIOD + 1
             any other op code : 1, so that each step ends at a later clock than it begins
clocks(n)  = ceil(n * (NUM + 1 + A / B) * rate / src[SEL])         with NUM, A, B, SEL of CLK_CONF, A / B = 0 for B = 0
clock      = CLK_CONF 21 (SCLK_ACTIVE)
wm         = FIFO_CONF 14 and (bit 0 : rx_n > FIFO_CONF 4:0.  bit 1 : tx_n < FIFO_CONF 9:5)
nonfifo    = FIFO_CONF 10
```

### Conditions

| | |
|---|---|
| C01 | each value has only its bits; `tx_n`, `rx_n` <= 32 |
| C02 | `raw` has the bits of `wm` |
| C03 | `irq` = (`raw & ena` <> 0) |
| C04 | idle : `due`, `at`, `moved`, `held` = 0. Not idle : `held` or `due` > 0, not both |
| C05 | nack : `busy`. Not `busy` : no `chip`, not `addr`. Without a `chip` `reading` = 0 |
| C06 | `moved` = 0 unless `state` = run |
| C07 | with a `chip`, `chips` has one there |

## 3. F

```text
Z01  reset : kept as table K, all else 0, raw := 2. -> STOP to a chip under way. irq := 0 -> the line if it was high
A01  an access of a size other than 4, or not aligned, or outside of the window : return -1
A02  before a write : all steps that are due, T01
Q01  read table K, COMDn 0x58 + 4n, INT_RAW 0x20, INT_ENA 0x28 : the register. INT_STATUS 0x2C : raw & ena. INT_CLR and other places : 0
Q02  read SR 0x8 : resp 0, busy 4, rx_n 13:8, 3 at 15:14, tx_n 23:18
Q03  read FIFO_ST 0x14 : rx_r 4:0, (rx_r + rx_n) mod 32 at 9:5, tx_r 14:10, (tx_r + tx_n) mod 32 at 19:15
Q04  read DATA 0x1C : with rx_n > 0 rx[rx_r], rx_r one further, rx_n one less. Else 0, raw 12 := 1. Then I01. With nonfifo 0, and nothing happens
Q05  read 0x100 + 4n, 0x180 + 4n, n < 32 : tx[n], rx[n]
W01  write a register of table K : its bits
W02  write CTR : bit 10, FSM_RST : N01. Then bit 5, TRANS_START : G01
W03  write FIFO_CONF : bit 12 : rx_r, rx_n := 0. Bit 13 : tx_r, tx_n := 0
W04  write DATA : without nonfifo : with tx_n < 32 the byte behind the last one, tx_n one more. Else raw 11 := 1, the byte is lost
W05  write 0x100 + 4n : tx[n] := the byte
W06  write COMDn : its bits. INT_ENA : its bits. INT_CLR : raw := raw without the bits of v
W07  write CLK_CONF : with held and clock : held := 0, due := t + clocks(length)
W08  write any other place : nothing. After each write I01
N01  -> STOP to the chip if there is one. chip := nobody, reading, busy, addr := 0, state := idle, at, moved, due, held := 0
G01  with MS_MODE = 0 (CTR 4) : nothing, and a message once. Else, if idle : at, moved := 0, state := run, L01(t). If not idle : nothing
L01  the step at `at` begins at a clock s, written L01(s) : with clock due := s + clocks(length), without held := 1, due := 0
T01  while not idle, not held and due <= t : s := due, the step ends:
     nack : E02, state := idle
     RSTART : raw 15, raw 9 := 1. busy, addr := 1. Next
     WRITE : without nonfifo and with tx_n = 0 : raw 6 := 1, N01. Else a byte d := tx[tx_r], tx_r one further, tx_n one less without nonfifo.
          with addr : addr := 0. An old chip at another address than d 7:1 : -> STOP to it. chip := nobody, reading := 0.
               -> START to the chip at d 7:1, for reading if d 0. If it answers chip := it, reading := d 0. If it does not and was the chip before : -> STOP to it
               resp := it did not answer
          else : with a chip and not reading : -> the byte. resp := 0. Without : resp := 1
          raw 4 := 1. moved one more
          with cmd 8 and resp <> cmd 9 : raw 10 := 1. cmd 31 := 1. busy : state := nack, at, moved := 0, L01(s). Not busy : N01
          else with moved >= cmd 7:0 : next. Else L01(s)
     READ : a byte d : from the chip with a chip and reading, else 0xFF. raw 4 := 1.
          with nonfifo rx[rx_r] := d, rx_r one further. Else with rx_n < 32 behind the last one, rx_n one more. Else lost, raw 2 := 1
          moved one more. With moved >= cmd 7:0 : next. Else L01(s)
     STOP : E02. cmd 31 := 1. state := idle, at := 0
     END : raw 3 := 1, cmd 31 := 1, state := idle, at := 0. The chip and busy stay
     any other op code : N01
     next : cmd 31 := 1. moved := 0. at = 7 : N01. Else at one more, L01(s)
E02  -> STOP to the chip if there is one. chip := nobody. reading, busy, addr := 0. raw 7 := 1
I01  raw := raw or wm. irq := (raw & ena <> 0) -> the line if it changed; after a write that changed it -> the end of the batch.
     After T01 also
T02  the next tick : due, or none while idle or held. After a write that changed due the runtime is asked for a tick
```

`moved` = 0 with a number of bytes of 0 moves one byte.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | X as in Z01, -1 |
| F02 | all bits into each register | the bits of X |
| F03 | START, address, 3 bytes, STOP at 100 and 400 kbit/s, with a fractional divider, at rates 160 and 240 MHz | each byte at its clock; the chip hears START, bytes, STOP; TRANS_COMPLETE |
| F04 | a register read of 6 bytes: START, address, register, START, address, READ 5 with ACK, READ 1 without, STOP | no STOP between; the bytes in RX |
| F05 | nobody there, checked and not checked; a chip that is there with the expected level 1 | NACK, STOP, TRANS_COMPLETE; goes on |
| F06 | a write in two sequences with END between, 40 bytes in all | END_DETECT, one START, one STOP |
| F07 | two STARTs to the same chip, and to another | no STOP, a STOP between |
| F08 | TX empty, 33 bytes into TX, a read of 33, a read of an empty RX | raw 6, 11, 2, 12 |
| F09 | the watermarks, cleared while they hold and after | raw at once; not |
| F10 | both RAMs directly, and a transfer with nonfifo | bytes and places |
| F11 | FSM_RST and reset in each kind of step | STOP to the chip, idle |
| F12 | clock off before the START, and switched on | begins then |
| F13 | the list without STOP or END, an unknown op code | idle |
| F14 | TRANS_START while a step is under way, and in slave mode | nothing |
| F15 | ticks late by several steps | the same as on time, each step from the end of the one before |

### Goes on the same, nothing too much, and broken values

As in [the README](README.md). States that a restore has to meet: in the middle of a write and of a read, before the STOP, held by END, in the STOP after a missing
ACK, a step that waits for the clock, an interrupt that is high, a repeated START.

## 5. Comparison with the code

X as in 2. The chip is looked up again by its address after loading.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | T01 WRITE | An empty TX FIFO: "unpredictable" in the TRM. F: the interrupt, and the controller stops without a STOP on the wire |
| O2 | T01 WRITE | After a missing ACK the TRM says "a STOP condition". F: it takes the time of a STOP and sets TRANS_COMPLETE, too |
| O3 | T01 READ | What a read without a chip gives. F: 0xFF, the pull-ups |
| O4 | W01 | Settings work at once, not with CONF_UPGATE |

### Simplifications

- Slave mode, general call, 10-bit addresses of chips, arbitration, clock stretching and so all timeouts are not there.
- LSB first is only kept. SCL_RST_SLV_EN sends no pulses and reads 0.
- No pin moves, and a chip is found by the board's tree, not by the GPIO matrix: a program that chose wrong pins still finds its chip.
