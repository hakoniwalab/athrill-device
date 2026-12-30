# PL011 UART

Code: `src/models/pl011_uart.c`. Manual: Arm PrimeCell UART (PL011), DDI 0183, 2 and 3. How the console and the input file work is in the comment at
the top of the code. Tests: `tests/state/pl011_uart.c`, `tests/test_pl011_state.c`, `tests/test_pl011_uart.c`.

Two queues, a timeout and flow control. What is at the other end differs: a chip on the board, the terminal, a file, or another machine.

## 1. Parameters P

| Name | From | Meaning |
|---|---|---|
| `base` | `reg` | a window of 0x1000 bytes |
| `id` | `arm,primecell-periphid` | the identification. Before r1p5 `N` = 16, else 32 |
| `hz` | `clock-frequency` or `clocks` | of the UART, for a chip and a bus |
| `rate` | the target | clocks in a second |
| `chip` | `athrill,private-uart` and a child | with it no console, no file, no bus |
| `bus` | `athrill,bus` | another machine. No console and no file |
| `file`, `prompt` | configuration keys | what is typed, and after which output each line of it |
| events | CPU, others | read, write, reset, tick, a character from the chip, debugger or bus, CTS, a key |

## 2. Hidden state X

| Name | Type | Meaning |
|---|---|---|
| `ilpr` `ibrd` `fbrd` `lcr` `cr` `ifls` `imsc` `ris` `dmacr` `rsr` | u32 | the registers |
| `rx` | up to `N` | characters, bit 11 with an overrun |
| `lost` | bit | a character was lost, the next one says so |
| `wait`, `wait_end` | bit, u64 | the receive timeout |
| `tx` | up to `N` | characters for the chip |
| `tx_end` | u64 | when the first of them has left. 0: it has not begun |
| `baud`, `rts`, `cts` | u32, bits | what the chip was told, and what it says |
| `started`, `since` | bit, u64 | the receiver was on once, and when first |
| `next_key`, `held`, `key` | u64, bit, u8 | the terminal: not before, and a key taken that has to wait |
| `reading`, `pos` | bit, u64 | the file is open, and how far |
| `typing`, `next_char` | bit, u64 | a line of it is under way |
| `sent` | 64 bytes | the last output, for the prompt |
| `told_on`, `warned` | bits | what the bus was told, and a note |

### Conditions

| | |
|---|---|
| C01 | the interrupt is high exactly if `ris & imsc` is not 0 |
| C02 | `rx` and `tx` are not longer than the depth |
| C03 | `tx_end` only with a character in `tx` |
| C04 | `tx` is empty without a chip |
| C05 | `typing` only while `reading` |
| C06 | `wait` only with a character in `rx` |
| C07 | `rts` is by S01 |
| C08 | `told_on` : there is a bus and the receiver is on |
| C09 | a character in `rx` has no error but OE |

### Worked out

The interrupt, `rts` and `told_on`. The code saves them to compare, and with the file a checksum of what was read of it.

### What F needs in addition

The keys that were typed and not taken are the runtime's, and characters on the bus are the bus's.

## 3. F

`T` is the clock. `depth` is `N` if FEN is 1, else 1. The receiver is on if UARTEN and RXE are 1, the transmitter if UARTEN and TXE are.

```text
Z01  reset : cr := 0x300, ifls := 0x12, all else := 0, the file from its start.  typing if there is a file without a prompt.  -> irq low
A01  the size is not 1, 2 or 4, or it is outside the window or over the end of a word : return -1
A02  a smaller access is part of its word.  The rest of it is written as 0
A03  after each write, and each read of DR : -> end of the batch
C01  the clocks of n bits, with a chip and ibrd not 0 : n * (64 * ibrd + fbrd) * rate / (4 * hz), rounded up
C02  else those at 115200 baud, rounded down
Q01  read 0xFE0 to 0xFFC : id and the cell's identification, a byte each
Q02  read DR : R06
Q03  read FR : CTS, TXFE, BUSY and TXFF by tx, RXFE and RXFF by rx
Q04  read MIS : ris & imsc
Q05  read the others : the register, or 0
W01  write DR : T01 to T07
W02  write RSR : rsr := 0
W03  write LCR_H with another FEN : rx and tx := empty, RX and RT of ris := 0, wait := 0
W04  write LCR_H with a chip : baud := that of ibrd, fbrd.  Then T08
W05  write CR, the receiver is on for the first time : started := 1, since := T.  In all cases B03, then T08
W06  write the others : the bits that are there
W07  write IMSC with a chip and tx empty, TX was 0 and is 1 : TX of ris := 1
W08  write ICR : ris := ris & ~w.  After any write S01, I01
T01  the transmitter is off : lost
T02  without a chip and a bus : -> console
T03  bus, ibrd is not 0 : -> bus, the bits of a character, T and how long, and the settings
T04  after T02 and T03 : TX of ris := 1.  Then I01, P01
T05  chip : into tx.  Then T08, I01
T06  tx is full : lost
T07  tx is longer than its trigger now : TX of ris := 0.  The trigger is 0 if FEN is 0 (N1)
T08  tx_end is 0, tx is not empty, the transmitter is on, ibrd is not 0, and cts is 1 or CTSEn 0 : tx_end := T + C01 of a character
T09  tick, T >= tx_end : the first of tx goes, -> chip.  TX of ris := 1 if tx is at its trigger or empty.  Then I01, T08
T10  cts changes : CTS of ris := 1.  Then I01, T08
R01  a character, the receiver is off : lost
R02  rx is full : lost.  lost := 1, OE of ris and rsr := 1.  Then I01
R03  else into rx, with OE if lost.  lost := 0
R04  rx has reached its trigger : RX of ris := 1
R05  wait := 1, wait_end := T + 32 bits.  Then S01, I01
R06  read DR, rx is not empty : the first one goes.  rsr := its errors.  RX of ris := 0 below the trigger
R07  rx is empty then : RT of ris := 0, wait := 0.  Then I01
R08  tick, wait and T >= wait_end : wait := 0, RT of ris := 1.  Then I01
S01  chip : -> rts, if it changed.  The receiver is on, and rx is below its trigger if RTSEn, else RTS of cr
I01  -> irq by C01.  Only changes
P01  reading and a prompt : the output goes into sent
P02  its end is the prompt, and not typing : typing := 1, next_char := T + 10 bits
P03  tick, typing, the receiver is on with room, T >= next_char : the next byte of the file, R03.  next_char := T + 10 bits
P04  it ended a line, and there is a prompt : typing := 0
P05  the file is over : reading := 0, typing := 0
K01  tick, not typing, the receiver is on with room, T >= next_key : a key typed after since, R03.  next_key := T + 10 bits
K02  T is before next_char : held := 1, next_key := next_char, and it comes then
B01  from the bus, the settings are the same within 3 % : R01
B02  they are not : a note, once
B03  the receiver was switched : -> bus
D01  tick : the next one at the earliest of wait_end, tx_end, next_char and next_key, if they count
```

## 4. Test specifications

### As F says

| | What | Expected |
|---|---|---|
| F01 | reset, masks, identification | |
| F02 | sizes and places | -1, or part of a word |
| F03 | output to the console | an interrupt for each. Lost while off |
| F04 | 8 of 16 characters, then a pause | RX, then RT after 32 bits |
| F05 | an overrun | OE in the next character |
| F06 | two characters to a chip, that is not ready at first | 160 clocks each |
| F07 | 17 into 16 | the last is lost. TX at 8 |
| F08 | the FIFO off, switched on with one waiting | it is gone |
| F09 | RTS by hand and by the trigger | |
| F10 | a clock that does not divide | rounded up |
| F11 | keys before the receiver was on, one after the other | the first is not there |
| F12 | the file, then a key | |
| F13 | the file with a prompt | a line for each |
| F14 | the bus | settings, a note, on and off |
| F15 | 32 characters | |
| F16 | RX cleared by hand | not again before the next trigger |
| F17 | the prompt after the end of the file | nothing |

### Goes on the same

| | |
|---|---|
| S01 | two characters for the chip, one on the line |
| S02 | the chip is not ready |
| S03 | characters, and the timeout to come |
| S04 | after an overrun |
| S05 | a key that waits for the file |
| S06 | in the middle of the file |
| S07 | half a prompt |
| S08 | after the file |
| S09 | after the note, on the bus |

### Nothing too much, and broken values

Without `pos` the state is refused, as the checksum of the file does not fit. The positions of the two rings in their arrays are saved, and nobody
sees them. Queues that are too long, a `tx_end` without `tx`, and `typing` without a file are refused.

## 5. Comparison with the code

`Pl011`: X as in 2. `overrun` is `lost`, `timeout_armed` and `timeout_clock` the wait, `next_terminal`, `terminal_pending`, `terminal_byte` the
keys, `tx_due` is `tx_end`, `flow.baud` and `flow.rts` go to the chip. `Pl011Input`: X, with the checksum. Worked out `irq_level`, `flow.rts`,
`bus_receiving`. Not state: `head`, `tx_head`. P: the others, `prompt` too.

### Existing bugs

| | Code | F | What a program sees | X may change |
|---|---|---|---|---|
| N1 | `trigger` is 1 for both queues while the FIFO is off | T07 | with a chip, TX stays although the one place is taken | no |

### Open

| | Lines | Question and choice |
|---|---|---|
| O1 | Z01 | A key that was held is lost at a reset of the machine |
| O2 | W07 | The manual gives TX only for a change of the queue. The code raises it when it is enabled, for programs that wait for the first one |
| O3 | A02 | What a small write does to the rest of the word |
| O4 | S01 | A chip without a function for RTS cannot be connected: the code calls it without a look |

### Simplifications

To the console and a bus the characters leave at once, so the transmitter is always empty. Input has 115200 baud there whatever the divisors say.
New divisors count at once, not at the next write of LCR_H. No DMA, no loopback, no breaks, no errors but the overrun.

## 6. Decisions

| | Considered | Decided, and why |
|---|---|---|
| file | Refuse to save while it is open, as before | Save how far it was read. With it the first bytes have to be the same, the rest can be another |
| `next_char` after the file | Clear it | Keep it: the first key waits for it |
| `prompt` | Save it | It is a setting. The new run gives it |
