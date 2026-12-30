# UART of the ESP32-C3 and ESP32-S3

Code: `src/models/esp32c3_uart.c`. Manual: Espressif "ESP32-C3 Technical Reference Manual" 1.4 (TRM), chapter 26. Offsets, writable bits and reset
values: Espressif's `esp32c3.svd`. Tests: `tests/state/esp32c3_uart.c`, `tests/test_esp32c3_uart.c`.
For the ESP32-S3: its TRM 1.8, chapter 26, `esp32s3.svd`, `tests/state/esp32s3_uart.c` and `tests/test_esp32s3_parts.c`. The text describes the ESP32-C3;
[section 7](#7-the-esp32-s3) has what is different.

Two queues between the CPU and a terminal, and one character on the transmit line. UART0 and UART1
are the same part. The state has version 2: version 1 had no `since` and `next_in`.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x84 bytes or more |
| `irq?` | `interrupts` | the line. A node without the property has none |
| `apb`, `fast`, `xtal` | `athrill,clock-frequencies` | the three clocks that CLK_CONF can choose, in Hz |
| `tx_most`, `rx_most` | `athrill,fifo-limits` | how long the queues can be made: 512 and 256 for UART0, 384 and 128 for UART1 (TRM 26.4.2). A multiple of 128, not above 512 and 256 |
| `channel?` | `athrill,console-channel` | the terminal. Without it, what is sent goes nowhere and nothing comes |
| `pull` | channel and target | a channel is present and the target provides `console_read` in the ABI 1.25 or later table, within its size |
| `rate` | the target | clocks in a second |
| events | CPU, terminal | read, write, reset, tick, a character delivered directly, or typed input waiting at the target |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `ena`, `raw` | u20 | interrupts switched on, and seen |
| `reg` | the bits of table K | the registers that only keep what is written |
| `tx`, `rx` | 0..512 and 0..256 characters | the oldest first |
| `busy` | bit | a character is on the line |
| `out` | u8 | that character. No meaning if not `busy` |
| `tx_end` | u64 | when it has left. No meaning if not `busy` |
| `quiet` | bit | the receiver waits for its timeout |
| `quiet_at` | u64 | when it is over. No meaning if not `quiet` |
| `irq` | bit | the line, as told last |
| `since` | u64 | the clock at which the receiver last came on or was reset |
| `next_in` | u64 | the earliest clock for the next typed character |

Without `pull`, both clocks are 0 and have no meaning.

Table K, with the writable bits and the value after a reset:

| | Offset | Bits | Reset | | Offset | Bits | Reset |
|---|---|---|---|---|---|---|---|
| CLKDIV | 0x14 | 0xF00FFF | 0x2B6 | IDLE_CONF | 0x48 | 0xFFFFF | 0x40100 |
| RX_FILT | 0x18 | 0x1FF | 8 | RS485_CONF | 0x4C | 0x3FF | 0 |
| CONF0 | 0x20 | 0x1FFFFFFF | 0x1000001C | AT_CMD_PRECNT | 0x50 | 0xFFFF | 0x901 |
| CONF1 | 0x24 | 0x3FFFFF | 0xC060 | AT_CMD_POSTCNT | 0x54 | 0xFFFF | 0x901 |
| FLOW_CONF | 0x34 | 0x3F | 0 | AT_CMD_GAPTOUT | 0x58 | 0xFFFF | 0xB |
| SLEEP_CONF | 0x38 | 0x3FF | 0xF0 | AT_CMD_CHAR | 0x5C | 0xFFFF | 0x32B |
| SWFC_CONF0 | 0x3C | 0x1FFFF | 0x26E0 | MEM_CONF | 0x60 | 0xFFFFFFE | 0xA0012 |
| SWFC_CONF1 | 0x40 | 0x1FFFF | 0x2200 | CLK_CONF | 0x78 | 0xFFFFFFF | 0x3701000 |
| TXBRK_CONF | 0x44 | 0xFF | 0xA | DATE | 0x7C | all | 0x2008270 |
| | | | | ID | 0x80 | 0x7FFFFFFF | 0x40000500 |

### Worked out

| Name | Value |
|---|---|
| `tx_room`, `rx_room` | 128 * MEM_CONF 6:4, at most `tx_most`. 128 * MEM_CONF 3:1, at most `rx_most` |
| `source` | CLK_CONF 21:20 = 1 `apb`, 2 `fast`, 3 `xtal`, 0 none |
| `sends` | CLK_CONF 22 and 24 are 1, 23 and 26 are 0, and there is a `source` |
| `receives` | CLK_CONF 22 and 25 are 1, 23 and 27 are 0, and there is a `source` |
| `listening` | `receives` and CONF0 17 is 0 |
| `ready` | `pull`, `listening` and `|rx| < rx_room` |
| `bit(n)` | n / 2 bits on the line, in clocks, rounded up, at least 1: `n * d * (a * (N + 1) + b) / (32 * a * source)` seconds, with `d` = 16 * CLKDIV 11:0 + CLKDIV 23:20 (0 counts as 1), `N` = CLK_CONF 19:12, `a` = CLK_CONF 11:6, `b` = CLK_CONF 5:0. With CLK_CONF 11:6 = 0 `a` is 1 and `b` is 0 |
| `character` | `bit(2 * (6 + CONF0 3:2 + CONF0 bit 1) + s)`, with `s` = 2, 2, 3, 4 for CONF0 5:4 = 0 to 3 |

### Conditions

| | |
|---|---|
| C01 | `irq` is as I02 says |
| C02 | `tx` is not longer than `tx_most`, `rx` not longer than `rx_most` |
| C03 | `raw` has bit 0 if I01 asks for it, and bit 1 likewise |
| C04 | with `busy`, `sends` false or `tx_end` not in the past |
| C05 | with `quiet`, `rx` is not empty and `quiet_at` is not in the past |
| C06 | `tx` is empty if CONF0 18 is 1, `rx` if CONF0 17 is 1 |
| C07 | `tx` is empty if `sends` and not `busy`. `busy` is 0 if CLK_CONF 23 or 26 is 1 |
| C08 | With `pull`, `since <= t` and `since <= next_in`. Otherwise both are 0 |

## 3. F

`D` is the offset, `z` the size, `w` the value, `t` the clock.

```text
Z01  reset : ena := 0, raw := 2, reg := table K, tx, rx := empty, busy, quiet := 0. With pull, since := t, next_in := t. I02
A01  z is not 4, D not a multiple of 4 or above 0x80 : return -1
Q01  read 0x00 : the oldest of rx, taken out, or 0 without one. If rx is empty now, quiet := 0. I01
Q02  read INT_RAW : raw. INT_ST : raw & ena. INT_ENA : ena. INT_CLR : 0
Q03  read STATUS : 9:0 |rx|, 25:16 |tx|, and 0xE000C000, the levels of quiet lines
Q04  read LOWPULSE, HIGHPULSE, POSPULSE, NEGPULSE : 0xFFF. RXD_CNT, MEM_TX_STATUS : 0. MEM_RX_STATUS : 0x80100
Q05  read FSM_STATUS : bits 7:4 are 1 if busy, else 0. Bits 3:0 are 0
Q06  read a register of table K : reg
Q07  read INT_RAW, INT_ST, STATUS, FSM_STATUS : -> stable read. Only a write or an event changes them
W01  write 0x00 : tx takes w 7:0. It is lost if tx has tx_room characters or CONF0 18 is 1. T03
W02  write INT_RAW or INT_CLR : raw := raw without the bits of w
W03  write INT_ENA : ena := w 19:0
W04  write CONF0 : reg. With bit 18 tx := empty. With bit 17 rx := empty, quiet := 0
W05  write CLK_CONF : reg. If CLK_CONF 23 or 26 is 1 now, busy := 0. If sends was false and is true now and busy, tx_end := t + character. T03
W06  write any other register of table K : reg. ID bit 31 is not kept: a value counts at once, so an update is always over
W07  write STATUS, LOWPULSE, HIGHPULSE, RXD_CNT, MEM_TX_STATUS, MEM_RX_STATUS, FSM_STATUS, POSPULSE, NEGPULSE, INT_ST : nothing
W08  after each write I01
R01  a character comes directly, not listening : it is not taken
R02  rx has rx_room characters or more : it is not taken, raw bit 4 := 1. I01
R03  else rx takes it. quiet := 1, quiet_at := t + bit(2 * MEM_CONF 25:16). I01
R04  after a write, with pull, listening became true : since := t, next_in := t. Ask for a tick
R05  tick, ready, t >= next_in : call console_read(target, channel, since, &data). If one comes, R03, next_in := t + character
T01  tick, busy, sends, t >= tx_end : -> out to the terminal. busy := 0. If tx is empty raw bit 14 := 1. T03, I01
T02  tick, quiet, t >= quiet_at : quiet := 0. With CONF1 21 raw bit 8 := 1. I01
T03  sends, not busy, tx not empty : out := the oldest of tx, taken out. busy := 1, tx_end := t + character
T04  the next tick : the earliest of tx_end with busy and sends, quiet_at with quiet, and T05
T05  ready and next_in > t : at next_in
I01  |rx| > CONF1 8:0 : raw bit 0 := 1. |tx| < CONF1 17:9 : raw bit 1 := 1. I02
I02  irq := raw & ena is not 0. -> the line if it changed. -> the end of the batch
```

At the same clock T01 comes before T02, then R05. The target discards bytes stamped before
`since` and returns the oldest remaining byte. A full queue leaves typed characters waiting at
the target. This sets no RXFIFO_OVF. R02 applies to direct input.

The runtime asks for a tick on reset and on `athrill_device_console_arrived`. A FIFO read or
an increase in `rx_room` that makes `ready` true asks for a tick too. Clearing CONF0 17 after
a queue reset uses R04. A tick that comes early keeps the deadline. A late tick starts the
next interval at its own clock. A change of baud rate affects the interval set by the next
fetch. Deadlines saturate at the largest u64.

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, all offsets, sizes, places outside | table K, `raw` 2, -1 |
| F02 | all bits into each register | the writable ones |
| F03 | one character out at 115200 bit/s from 80 MHz and from 40 MHz | after 10 bits. FSM_STATUS until then. TX_DONE |
| F04 | three characters out | one after the other. The number in STATUS does not have the one on the line |
| F05 | 5 to 8 bits, parity, 1, 1.5 and 2 stop bits, fraction of CLKDIV, the divider of CLK_CONF | the time |
| F06 | 130 characters written at once | 1 on the line, 128 wait, the last one is lost |
| F07 | larger queues by MEM_CONF, one of size 0 | 256, 512; nothing gets in. With UART1's limits 384 and 128 |
| F08 | TXFIFO_EMPTY: cleared below and at the threshold | it comes back at once below it, and stays away at it |
| F09 | RXFIFO_FULL at the threshold and one more | only with one more. Cleared after reading |
| F10 | one direct character too many in | it is lost, RXFIFO_OVF |
| F11 | timeout: with one character, begun anew by the next, `rx` read empty before, switched off | once, at its time, or not |
| F12 | queue resets kept at 1, then 0 | nothing gets in until 0 |
| F13 | the core held in reset with a character on the line, clocks off and on again | that character is lost, those in `tx` leave later; with clocks off it takes its whole time again |
| F14 | INT_RAW and INT_CLR written, INT_ENA | the line follows |
| F15 | no terminal, no interrupt line | it works, and sends nowhere |
| F16 | the ID register's update bit | 0 when read |
| F17 | three typed together, at 115200 and 921600 bit/s, every clock, at deadlines and late | first at arrival, one per character time. A rate change leaves the current deadline in place |
| F18 | clocks off, core or receiver held in reset, CONF0 17, reset | discard earlier stamps, take a byte stamped at or after the start |
| F19 | 128 in `rx`, two waiting, a read then more room by MEM_CONF | one more after each change, all in order, RXFIFO_OVF clear |
| F20 | typed bytes at the threshold and above, then silence | RXFIFO_FULL above the threshold, RX_TIMEOUT after the last byte |
| F21 | UART1 without a channel, ABI 1.24, a short table, a null hook | no polls, the original ticks and direct input |

### Goes on the same

Each script and the random runs, restored after each step and at these moments:

| | |
|---|---|
| S01 | in the middle of a character, `tx` empty |
| S02 | in the middle of a character, others wait |
| S03 | a character on the line with the clock off |
| S04 | characters wait and the core is held in reset |
| S05 | `rx` is full and one was lost |
| S06 | the timeout runs |
| S07 | the timeout was seen, characters are still there |
| S08 | the interrupt is high, and an interrupt seen is not switched on |
| S09 | queues larger than after a reset |
| S10 | between typed characters, with more waiting at the target |
| S11 | the receiver has just come on, with an older byte waiting |

### Nothing too much, and broken values

Without any one of the values of X, some run goes on differently. 2000 states with broken values do no harm.

## 5. Comparison with the code

`Uart`: X as in 2. The heads of the queues start at 0 again. Everything else is P.

### Existing bugs

None known.

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | I01 | The TRM says when RXFIFO_FULL and TXFIFO_EMPTY become high, not whether they come back after being cleared while the condition still holds. F: they do |
| O2 | Q05 | The TRM does not give the numbers of the states of the transmitter. F: 1 |
| O3 | R03 | From when the timeout counts. F: from the end of the last character |
| O4 | W05 | What a stopped clock does to the character on the line. F: it begins again |
| O5 | A01 | What the chip does with an access of one or two bytes. F: an error, so that it is seen |

### Simplifications

- Break, IrDA, RS485, loopback, automatic baud rate, AT command and wake-up detection, hardware and software flow control and inverted lines are only
  kept in their registers. Parity only takes time.
- TX_IDLE_NUM, a pause between transfers, is not there.
- Direct input takes no time. Typed input takes effect on the fetch, with a character time before the next fetch. Neither has line errors.
- Both UARTs share 512 bytes of memory on the chip. Here each has its own, and a queue that is made larger does not take the other's.
- The clock and reset bits for the UARTs in the SYSTEM registers do nothing here.
- A value for the core's clock domain counts at once, not only after ID bit 31 (REG_UPDATE) was written.
- MEM_TX_STATUS and MEM_RX_STATUS do not follow the queues. There is no GDMA.

## 6. Decisions

`irq` follows from the rest. It is saved as it is what the interrupt controller was told, and is compared.

`since` identifies which stamps the target can still deliver. `next_in` keeps the interval already
set, even after a baud change. Both belong in the UART snapshot. The target owns the waiting
characters. The UART asks only when it can accept one, so back pressure needs no extra byte in X.

## 7. The ESP32-S3

Compatible and saved type `espressif,esp32s3-uart`. It has three UARTs. X and F are the same with these values:

| | ESP32-C3 | ESP32-S3 |
|---|---|---|
| `tx_most`, `rx_most` | UART0 512, 256; UART1 384, 128 | UART0 1024, 512; UART1 896, 384; UART2 768, 256 (TRM 26.4.2). MEM_CONF cannot ask for more than 896 |
| shared memory | 512 bytes | 1024 bytes |
| thresholds in CONF1, I01 | 8:0 and 17:9 | 9:0 and 19:10 |
| timeout switched on, T02 | CONF1 21 | CONF1 23 |
| length of the timeout, R03 | MEM_CONF 25:16 | MEM_CONF 26:17 |
| CONF1: bits, reset | 0x3FFFFF, 0xC060 | 0xFFFFFF, 0x18060 |
| SWFC_CONF0: bits, reset | 0x1FFFF, 0x26E0 | 0x3FFFF, 0x4CE0 |
| SWFC_CONF1: bits, reset | 0x1FFFF, 0x2200 | 0x3FFFF, 0x4400 |
| MEM_CONF: bits, reset | 0xFFFFFFE, 0xA0012 | 0x1FFFFFFE, 0x140012 |
| MEM_RX_STATUS, Q04 | 0x80100 | 0x100200 |
| the end of the batch, I02 | whenever the line is worked out | after a write, a reset and a read that makes `ready` true. A program that waits for STATUS or reads the queue does not end it otherwise |
